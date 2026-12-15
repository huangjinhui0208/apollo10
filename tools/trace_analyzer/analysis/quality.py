"""Data quality: trace coverage, anomalies, optional fusion-bridge debug."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.analysis.trace_link import (
    build_fusion_bridge_debug,
    build_fusion_bridge_quality,
)
from trace_analyzer.config import (
    DATA_TS_REQUIRED_MODULES,
    FUSION_OUTPUT_CHANNEL,
    INPUT_SEQ_REQUIRED_MODULES,
)
from trace_analyzer.model.ids import ZERO_ID, coerce_id_str, id_set, is_nonzero_id


def analyze_trace_coverage(messages: pd.DataFrame) -> pd.DataFrame:
    cols = [
        "module",
        "edge",
        "rows",
        "trace_nonzero_ratio",
        "data_ts_nonzero_ratio",
        "trace_valid_true_ratio",
    ]
    if messages.empty:
        return pd.DataFrame(columns=cols)

    rows: list[dict] = []
    for (module, edge), grp in messages.groupby(["module", "edge"], sort=True):
        rows.append(
            {
                "module": module,
                "edge": edge,
                "rows": len(grp),
                "trace_nonzero_ratio": round(float(is_nonzero_id(grp["trace_id"]).mean()), 4),
                "data_ts_nonzero_ratio": round(float((grp["data_ts_ns"] != 0).mean()), 4),
                "trace_valid_true_ratio": round(float(grp["trace_valid"].mean()), 4),
            }
        )
    return pd.DataFrame(rows)


def analyze_trace_coverage_by_channel(
    messages: pd.DataFrame,
    modules: list[str] | None = None,
) -> pd.DataFrame:
    cols = [
        "module",
        "edge",
        "channel",
        "rows",
        "trace_nonzero_ratio",
        "data_ts_nonzero_ratio",
    ]
    if messages.empty:
        return pd.DataFrame(columns=cols)

    df = messages
    if modules:
        df = df[df["module"].isin(modules)]

    rows: list[dict] = []
    for (module, edge, channel), grp in df.groupby(["module", "edge", "channel"], sort=True):
        rows.append(
            {
                "module": module,
                "edge": edge,
                "channel": channel,
                "rows": len(grp),
                "trace_nonzero_ratio": round(float(is_nonzero_id(grp["trace_id"]).mean()), 4),
                "data_ts_nonzero_ratio": round(float((grp["data_ts_ns"] != 0).mean()), 4),
            }
        )
    return pd.DataFrame(rows)


def _aggregate_anomalies(raw: pd.DataFrame) -> pd.DataFrame:
    if raw.empty:
        return raw
    keys = ["rule", "module", "edge", "channel", "severity"]
    rows: list[dict] = []
    for key, grp in raw.groupby(keys):
        rule, module, edge, channel, severity = key
        rows.append(
            {
                "rule": rule,
                "module": module,
                "edge": edge,
                "channel": channel,
                "severity": severity,
                "count": len(grp),
                "sample_trace_id": str(grp["trace_id"].iloc[0]),
                "sample_detail": str(grp["detail"].iloc[0]),
            }
        )
    return pd.DataFrame(rows).sort_values(["count", "rule"], ascending=[False, True])


def detect_anomalies(
    events: pd.DataFrame,
    messages: pd.DataFrame,
    fusion: pd.DataFrame,
    handoff_detail: pd.DataFrame,
    handoff_unmatched: pd.DataFrame,
    control_detail: pd.DataFrame,
    fusion_quality: pd.DataFrame,
    events_trace_ids: set[str] | None = None,
    aggregate: bool = True,
) -> tuple[pd.DataFrame, pd.DataFrame]:
    rows: list[dict] = []

    def add(
        rule: str,
        trace_id: str,
        module: str,
        detail: str,
        severity: str = "warn",
        edge: str = "",
        channel: str = "",
    ):
        rows.append(
            {
                "rule": rule,
                "trace_id": trace_id,
                "module": module,
                "edge": edge,
                "channel": channel,
                "detail": detail,
                "severity": severity,
            }
        )

    if not messages.empty:
        bad = messages[(~is_nonzero_id(messages["trace_id"])) & (messages["trace_valid"])]
        for _, r in bad.head(100).iterrows():
            add(
                "trace_id_zero_but_valid",
                "0",
                r["module"],
                "trace_valid=true but trace_id=0",
                edge=str(r["edge"]),
                channel=str(r["channel"]),
            )

        for module in INPUT_SEQ_REQUIRED_MODULES:
            ins = messages[
                (messages["module"] == module)
                & (messages["edge"] == "in")
                & (messages["input_seq"] == 0)
            ]
            for _, r in ins.head(50).iterrows():
                add(
                    "edge_in_input_seq_zero",
                    str(r["trace_id"]),
                    module,
                    "input_seq=0",
                    edge="in",
                    channel=str(r["channel"]),
                )

        for module in DATA_TS_REQUIRED_MODULES:
            bad_ts = messages[(messages["module"] == module) & (messages["data_ts_ns"] == 0)]
            for _, r in bad_ts.head(50).iterrows():
                add(
                    "data_ts_ns_zero",
                    str(r["trace_id"]),
                    module,
                    "data_ts_ns=0",
                    edge=str(r["edge"]),
                    channel=str(r["channel"]),
                )

    if not handoff_unmatched.empty:
        for reason, grp in handoff_unmatched.groupby("reason"):
            add(
                f"handoff_unmatched_{reason}",
                str(grp["trace_id"].iloc[0]),
                str(grp["edge_name"].iloc[0]),
                f"count={len(grp)}",
            )

    if not control_detail.empty and "total_ms" in control_detail.columns:
        lat = control_detail["total_ms"]
        p99 = float(lat.quantile(0.99)) if len(lat) > 1 else float(lat.max())
        thr = p99 * 2 if p99 > 0 else float("inf")
        for _, r in control_detail[control_detail["total_ms"] > thr].head(20).iterrows():
            add(
                "control_cycle_spike",
                str(r.get("trace_id", "0")),
                "control",
                f"proc_id={r['proc_id']} total_ms={r['total_ms']:.3f}",
            )

    if not fusion.empty and not messages.empty:
        fusion_ids = id_set(fusion, "fusion_trace_id")
        pred_in_obs = id_set(
            messages[
                (messages["module"] == "prediction")
                & (messages["edge"] == "in")
                & (messages["channel"] == FUSION_OUTPUT_CHANNEL)
            ],
            "trace_id",
        )
        missing = sorted(fusion_ids - pred_in_obs)
        if missing:
            add(
                "fusion_trace_missing_prediction_input",
                missing[0],
                "perception.multi_sensor_fusion",
                f"count={len(missing)}",
                channel=FUSION_OUTPUT_CHANNEL,
            )

        if events_trace_ids is None:
            events_trace_ids = id_set(events, "trace_id")
        parent_ids = id_set(fusion, "parent_trace_id")
        missing_parents = sorted(parent_ids - events_trace_ids)
        if missing_parents:
            add(
                "parent_trace_missing_events",
                missing_parents[0],
                "perception",
                f"count={len(missing_parents)}",
            )

        is_main = fusion["is_main_sensor"].astype(str).isin(("1", "True", "true", "1.0"))
        main_per_fusion = fusion[is_main].groupby("fusion_trace_id").size()
        parents_per_fusion = fusion.groupby("fusion_trace_id")["parent_trace_id"].nunique()
        no_main = sum(1 for fid in parents_per_fusion.index if int(main_per_fusion.get(fid, 0)) == 0)
        if no_main > 0:
            add(
                "fusion_without_main_sensor",
                "0",
                "perception.multi_sensor_fusion",
                f"count={no_main}",
            )

    raw = pd.DataFrame(
        columns=["rule", "trace_id", "module", "edge", "channel", "detail", "severity"]
    )
    if rows:
        raw = pd.DataFrame(rows).sort_values(["severity", "rule"], ascending=[True, True])
    agg = _aggregate_anomalies(raw) if aggregate else raw
    return raw, agg


def build_fusion_parent_quality(
    fusion: pd.DataFrame,
    messages: pd.DataFrame | None = None,
    trace_link: pd.DataFrame | None = None,
) -> pd.DataFrame:
    """Phase 2: parents-per-fusion, main-sensor coverage, message_context v3 parent fields."""
    cols = ["metric", "value"]
    if fusion.empty:
        return pd.DataFrame(columns=cols)

    bridge = fusion[
        is_nonzero_id(fusion["fusion_trace_id"]) & is_nonzero_id(fusion["parent_trace_id"])
    ]
    if bridge.empty:
        return pd.DataFrame(columns=cols)

    parents_per_fusion = bridge.groupby("fusion_trace_id")["parent_trace_id"].nunique()
    is_main = bridge["is_main_sensor"].astype(str).isin(("1", "True", "true", "1.0"))
    main_per_fusion = bridge[is_main].groupby("fusion_trace_id").size()

    rows: list[dict] = [
        {"metric": "fusion_frames", "value": int(parents_per_fusion.shape[0])},
        {"metric": "avg_parents_per_fusion", "value": round(float(parents_per_fusion.mean()), 3)},
        {"metric": "max_parents_per_fusion", "value": int(parents_per_fusion.max())},
    ]

    no_main = 0
    multi_main = 0
    for fid in parents_per_fusion.index:
        cnt = int(main_per_fusion.get(fid, 0))
        if cnt == 0:
            no_main += 1
        elif cnt > 1:
            multi_main += 1
    rows.append({"metric": "fusion_without_main_sensor", "value": no_main})
    rows.append({"metric": "fusion_multi_main_sensor", "value": multi_main})

    if messages is not None and not messages.empty:
        if "primary_parent_trace_id" in messages.columns:
            outs = messages[messages["edge"] == "out"]
            if not outs.empty:
                has_pp = is_nonzero_id(outs["primary_parent_trace_id"])
                rows.append(
                    {
                        "metric": "output_primary_parent_ratio",
                        "value": round(float(has_pp.mean()), 4),
                    }
                )
            if "parent_trace_count" in messages.columns:
                pc = pd.to_numeric(messages["parent_trace_count"], errors="coerce").fillna(0)
                rows.append(
                    {
                        "metric": "rows_parent_trace_count_gt0_ratio",
                        "value": round(float((pc > 0).mean()), 4),
                    }
                )

        if trace_link is not None and not trace_link.empty and "primary_parent_trace_id" in messages.columns:
            plan_out = messages[
                (messages["module"] == "planning") & (messages["edge"] == "out")
            ]
            if not plan_out.empty and "primary_parent_trace_id" in plan_out.columns:
                primary_from_link = {
                    coerce_id_str(r["fusion_trace_id"]): coerce_id_str(r["primary_parent_trace_id"])
                    for _, r in trace_link.drop_duplicates("fusion_trace_id").iterrows()
                    if coerce_id_str(r.get("primary_parent_trace_id", ZERO_ID)) != ZERO_ID
                }
                match = 0
                checked = 0
                for _, r in plan_out.iterrows():
                    fid = coerce_id_str(r["trace_id"])
                    msg_pp = coerce_id_str(r["primary_parent_trace_id"])
                    exp = primary_from_link.get(fid, ZERO_ID)
                    if exp == ZERO_ID:
                        continue
                    checked += 1
                    if msg_pp == exp:
                        match += 1
                if checked > 0:
                    rows.append(
                        {
                            "metric": "planning_output_primary_parent_match_ratio",
                            "value": round(match / checked, 4),
                        }
                    )

    return pd.DataFrame(rows)


def build_quality_report(
    events: pd.DataFrame,
    messages: pd.DataFrame,
    fusion: pd.DataFrame,
    *,
    handoff_detail: pd.DataFrame | None = None,
    handoff_unmatched: pd.DataFrame | None = None,
    control_cycle: pd.DataFrame | None = None,
    e2e_frame: pd.DataFrame | None = None,
    trace_link: pd.DataFrame | None = None,
    include_debug: bool = False,
) -> dict[str, pd.DataFrame]:
    out: dict[str, pd.DataFrame] = {
        "trace_coverage": analyze_trace_coverage(messages),
        "trace_coverage_by_channel": analyze_trace_coverage_by_channel(
            messages,
            modules=[
                "prediction",
                "planning",
                "control",
                "perception.multi_sensor_fusion",
            ],
        ),
    }

    out["fusion_parent_quality"] = build_fusion_parent_quality(
        fusion, messages, trace_link=trace_link
    )

    fq = pd.DataFrame()
    if include_debug:
        fq = build_fusion_bridge_quality(fusion, messages, events)
        out["fusion_bridge_quality"] = fq
        out["fusion_bridge_debug"] = build_fusion_bridge_debug(fusion, messages, events)

    raw, agg = detect_anomalies(
        events,
        messages,
        fusion,
        handoff_detail if handoff_detail is not None else pd.DataFrame(),
        handoff_unmatched if handoff_unmatched is not None else pd.DataFrame(),
        control_cycle if control_cycle is not None else pd.DataFrame(),
        fq,
        events_trace_ids=id_set(events, "trace_id"),
    )
    out["anomalies_raw"] = raw
    out["anomalies"] = agg

    if e2e_frame is not None and not e2e_frame.empty:
        inc = e2e_frame[~e2e_frame["complete_path"].astype(str).isin(("1", "True", "true"))]
        out["incomplete_e2e_frames"] = inc

    return out
