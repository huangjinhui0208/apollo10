"""trace_link_table: parent_trace_id ↔ fusion_trace_id (multi-parent / span links)."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.analysis.trace_anchor_util import (
    add_full_ms,
    build_anchor_index,
    lookup_anchor,
    pipeline_ms_from_mono,
)
from trace_analyzer.config import FUSION_MODULE, SENSOR_KIND_MODULE, SENSOR_SCHED_PHASE
from trace_analyzer.model.ids import ZERO_ID, coerce_id_str, is_nonzero_id


TRACE_LINK_COLS = [
    "run_id",
    "fusion_trace_id",
    "parent_trace_id",
    "primary_parent_trace_id",
    "sensor",
    "sensor_kind",
    "is_main_sensor",
    "sensor_origin_module",
    "sensor_origin_phase",
    "sensor_origin_ns",
    "anchor_ingress_ms",
    "fusion_input_ns",
    "fusion_output_ns",
    "sensor_ts_ns",
    "fusion_data_ts_ns",
    "sensor_to_fusion_ms",
    "to_fusion_pipeline_ms",
    "to_fusion_full_ms",
    "origin_missing",
]


def _sensor_origin_bounds(
    events: pd.DataFrame,
    parent_trace_id: str,
    sensor_kind: str,
) -> tuple[str, str, int]:
    """Return (module, enter_phase, sensor_origin_ns) from events."""
    module = SENSOR_KIND_MODULE.get(sensor_kind, "")
    if not module or events.empty:
        return "", "", 0
    enter_ph = SENSOR_SCHED_PHASE.get(module, "proc_enter")
    sub = events[
        (events["module"] == module)
        & (events["trace_id"].astype(str) == parent_trace_id)
    ]
    if sub.empty:
        return module, enter_ph, 0
    mono = pd.to_numeric(sub["mono_ns"], errors="coerce")
    enters = mono[sub["phase"] == enter_ph]
    if enters.empty:
        enters = mono
    if enters.empty:
        return module, enter_ph, 0
    return module, enter_ph, int(enters.min())


def _fusion_bounds(
    events: pd.DataFrame,
    fusion_trace_id: str,
) -> tuple[int, int]:
    if events.empty:
        return 0, 0
    sub = events[
        (events["module"] == FUSION_MODULE)
        & (events["trace_id"].astype(str) == fusion_trace_id)
    ]
    if sub.empty:
        return 0, 0
    mono = pd.to_numeric(sub["mono_ns"], errors="coerce")
    proc_enter = mono[sub["phase"] == "proc_enter"]
    tick = mono[sub["phase"] == "tick"]
    out = mono[sub["phase"] == "output_pub"]
    if not proc_enter.empty:
        fusion_in = int(proc_enter.min())
    elif not tick.empty:
        fusion_in = int(tick.min())
    else:
        fusion_in = int(mono.min()) if len(mono) else 0
    fusion_out = int(out.max()) if not out.empty else fusion_in
    if fusion_out < fusion_in:
        fusion_out = fusion_in
    return fusion_in, fusion_out


def _build_sensor_origin_index(events: pd.DataFrame) -> dict[tuple[str, str], int]:
    """Pre-index sensor callback origins once for all fusion links.

    The previous implementation filtered the complete events table once for
    every fusion-input row.  Internal PNC tracing substantially increases the
    number of unrelated events, making that O(links * events) scan dominate the
    whole analysis even though only sensor-origin modules are relevant here.
    """
    if events.empty:
        return {}
    modules = set(SENSOR_KIND_MODULE.values())
    sub = events.loc[
        events["module"].isin(modules),
        ["module", "phase", "trace_id", "mono_ns"],
    ].copy()
    if sub.empty:
        return {}
    sub = sub[is_nonzero_id(sub["trace_id"])]
    if sub.empty:
        return {}
    sub["_trace_id"] = sub["trace_id"].map(coerce_id_str)
    sub["_mono_ns"] = pd.to_numeric(sub["mono_ns"], errors="coerce")
    sub = sub[sub["_mono_ns"].notna()]
    if sub.empty:
        return {}

    fallback = sub.groupby(["module", "_trace_id"])["_mono_ns"].min()
    out = {
        (str(module), str(trace_id)): int(mono_ns)
        for (module, trace_id), mono_ns in fallback.items()
    }

    expected_phase = sub["module"].map(
        lambda module: SENSOR_SCHED_PHASE.get(str(module), "proc_enter")
    )
    exact = sub[sub["phase"] == expected_phase].groupby(
        ["module", "_trace_id"]
    )["_mono_ns"].min()
    for (module, trace_id), mono_ns in exact.items():
        out[(str(module), str(trace_id))] = int(mono_ns)
    return out


def _build_fusion_bounds_index(
    events: pd.DataFrame,
) -> dict[str, tuple[int, int]]:
    """Pre-index fusion enter/output bounds once for all fusion links."""
    if events.empty:
        return {}
    sub = events.loc[
        events["module"] == FUSION_MODULE,
        ["phase", "trace_id", "mono_ns"],
    ].copy()
    if sub.empty:
        return {}
    sub = sub[is_nonzero_id(sub["trace_id"])]
    if sub.empty:
        return {}
    sub["_trace_id"] = sub["trace_id"].map(coerce_id_str)
    sub["_mono_ns"] = pd.to_numeric(sub["mono_ns"], errors="coerce")
    sub = sub[sub["_mono_ns"].notna()]
    if sub.empty:
        return {}

    fallback = sub.groupby("_trace_id")["_mono_ns"].min()
    proc_enter = sub[sub["phase"] == "proc_enter"].groupby("_trace_id")[
        "_mono_ns"
    ].min()
    tick = sub[sub["phase"] == "tick"].groupby("_trace_id")["_mono_ns"].min()
    output = sub[sub["phase"] == "output_pub"].groupby("_trace_id")[
        "_mono_ns"
    ].max()

    out: dict[str, tuple[int, int]] = {}
    for trace_id, fallback_ns in fallback.items():
        fusion_in = int(
            proc_enter.get(trace_id, tick.get(trace_id, fallback_ns))
        )
        fusion_out = int(output.get(trace_id, fusion_in))
        if fusion_out < fusion_in:
            fusion_out = fusion_in
        out[str(trace_id)] = (fusion_in, fusion_out)
    return out


def _primary_parent_by_fusion(bridge: pd.DataFrame) -> dict[str, str]:
    """Map fusion_trace_id -> parent_trace_id of is_main_sensor row."""
    out: dict[str, str] = {}
    if bridge.empty:
        return out
    normalized = bridge[[
        "fusion_trace_id", "parent_trace_id", "is_main_sensor"
    ]].copy()
    normalized["_fusion_id"] = normalized["fusion_trace_id"].map(coerce_id_str)
    normalized["_parent_id"] = normalized["parent_trace_id"].map(coerce_id_str)
    main = normalized[
        normalized["is_main_sensor"].astype(str).isin(
            ("1", "True", "true", "1.0")
        )
    ]
    for fid, grp in main.groupby("_fusion_id", sort=False):
        out[str(fid)] = str(grp.iloc[0]["_parent_id"])
    for fid, grp in normalized.groupby("_fusion_id", sort=False):
        out.setdefault(str(fid), str(grp.iloc[0]["_parent_id"]))
    return out


def build_trace_link_table(
    fusion: pd.DataFrame,
    events: pd.DataFrame,
    anchors: pd.DataFrame | None = None,
) -> pd.DataFrame:
    """
    One row per parent_trace_id → fusion_trace_id link (fusion_inputs + event bounds).
    """
    if fusion.empty:
        return pd.DataFrame(columns=TRACE_LINK_COLS)

    bridge = fusion[is_nonzero_id(fusion["parent_trace_id"]) & is_nonzero_id(fusion["fusion_trace_id"])].copy()
    if bridge.empty:
        return pd.DataFrame(columns=TRACE_LINK_COLS)

    primary_map = _primary_parent_by_fusion(bridge)
    anchor_index = build_anchor_index(anchors) if anchors is not None else {}
    sensor_origin_index = _build_sensor_origin_index(events)
    fusion_bounds_index = _build_fusion_bounds_index(events)
    rows: list[dict] = []
    for _, link in bridge.iterrows():
        parent_id = coerce_id_str(link["parent_trace_id"])
        fusion_id = coerce_id_str(link["fusion_trace_id"])
        if parent_id == ZERO_ID or fusion_id == ZERO_ID:
            continue

        sensor_kind = str(link.get("sensor_kind", "") or "")
        sensor = str(link.get("sensor", "") or "")
        mod = SENSOR_KIND_MODULE.get(sensor_kind, "")
        enter_ph = SENSOR_SCHED_PHASE.get(mod, "proc_enter") if mod else ""
        sensor_origin_ns = sensor_origin_index.get((mod, parent_id), 0)
        anchor = lookup_anchor(anchor_index, parent_id)
        anchor_preproc_ns = int(anchor.get("preproc_enter_ns", 0) or 0)
        anchor_ingress_ms = float(anchor.get("ingress_ms", 0.0) or 0.0)
        if anchor_preproc_ns > 0:
            sensor_origin_ns = anchor_preproc_ns

        fusion_in_ns, fusion_out_ns = fusion_bounds_index.get(fusion_id, (0, 0))

        sensor_ts = int(pd.to_numeric(link.get("sensor_ts_ns", 0), errors="coerce") or 0)
        frame_time = int(pd.to_numeric(link.get("frame_time_ns", 0), errors="coerce") or 0)

        origin_missing = int(sensor_origin_ns <= 0)
        stf_ms = float("nan")
        if sensor_origin_ns > 0 and fusion_out_ns >= sensor_origin_ns:
            stf_ms = round((fusion_out_ns - sensor_origin_ns) / 1e6, 3)

        to_fusion_pipeline_ms = float("nan")
        to_fusion_full_ms = float("nan")
        if anchor_preproc_ns > 0 and fusion_out_ns >= anchor_preproc_ns:
            to_fusion_pipeline_ms = pipeline_ms_from_mono(fusion_out_ns, anchor_preproc_ns)
            to_fusion_full_ms = add_full_ms(to_fusion_pipeline_ms, anchor_ingress_ms)

        rows.append(
            {
                "run_id": str(link.get("run_id", "") or ""),
                "fusion_trace_id": fusion_id,
                "parent_trace_id": parent_id,
                "primary_parent_trace_id": primary_map.get(fusion_id, ZERO_ID),
                "sensor": sensor,
                "sensor_kind": sensor_kind,
                "is_main_sensor": link.get("is_main_sensor", ""),
                "sensor_origin_module": mod,
                "sensor_origin_phase": enter_ph,
                "sensor_origin_ns": sensor_origin_ns,
                "anchor_ingress_ms": anchor_ingress_ms if anchor_preproc_ns > 0 else float("nan"),
                "fusion_input_ns": fusion_in_ns,
                "fusion_output_ns": fusion_out_ns,
                "sensor_ts_ns": sensor_ts,
                "fusion_data_ts_ns": frame_time,
                "sensor_to_fusion_ms": stf_ms,
                "to_fusion_pipeline_ms": to_fusion_pipeline_ms,
                "to_fusion_full_ms": to_fusion_full_ms,
                "origin_missing": origin_missing,
            }
        )

    if not rows:
        return pd.DataFrame(columns=TRACE_LINK_COLS)

    df = pd.DataFrame(rows).drop_duplicates(
        subset=["fusion_trace_id", "parent_trace_id", "sensor"], keep="first"
    )
    return df[TRACE_LINK_COLS].sort_values(
        ["sensor_kind", "sensor_origin_ns"], na_position="last"
    ).reset_index(drop=True)


# --- fusion bridge quality (debug; formerly fusion_bridge.py) ---

from trace_analyzer.config import FUSION_OUTPUT_CHANNEL  # noqa: E402
from trace_analyzer.model.ids import id_set  # noqa: E402


def _msg_trace_set(
    messages: pd.DataFrame,
    module: str,
    edge: str | None = None,
    channel: str | None = None,
) -> set[str]:
    if messages.empty:
        return set()
    m = messages[messages["module"] == module]
    if edge:
        m = m[m["edge"] == edge]
    if channel:
        m = m[m["channel"] == channel]
    m = m[is_nonzero_id(m["trace_id"])]
    return id_set(m, "trace_id")


def build_fusion_bridge_debug(
    fusion: pd.DataFrame,
    messages: pd.DataFrame,
    events: pd.DataFrame,
) -> pd.DataFrame:
    cols = [
        "fusion_trace_id",
        "in_fusion_output_message_context",
        "in_prediction_input_any",
        "in_prediction_input_obstacles",
        "in_planning_input",
        "in_control_input",
        "parent_count",
        "parent_in_events_count",
    ]
    if fusion.empty:
        return pd.DataFrame(columns=cols)

    link = build_trace_link_table(fusion, events)
    fusion_ids = sorted(id_set(link, "fusion_trace_id"))
    event_trace_ids = id_set(events, "trace_id")
    fusion_out = _msg_trace_set(messages, FUSION_MODULE, "out", FUSION_OUTPUT_CHANNEL)
    pred_in_any = _msg_trace_set(messages, "prediction", "in")
    pred_in_obs = _msg_trace_set(messages, "prediction", "in", FUSION_OUTPUT_CHANNEL)
    plan_in = _msg_trace_set(messages, "planning", "in")
    ctrl_in = _msg_trace_set(messages, "control", "in")

    rows: list[dict] = []
    for fid in fusion_ids:
        parents = link.loc[link["fusion_trace_id"] == fid, "parent_trace_id"]
        parent_in_events = sum(1 for p in parents if p in event_trace_ids)
        rows.append(
            {
                "fusion_trace_id": fid,
                "in_fusion_output_message_context": fid in fusion_out,
                "in_prediction_input_any": fid in pred_in_any,
                "in_prediction_input_obstacles": fid in pred_in_obs,
                "in_planning_input": fid in plan_in,
                "in_control_input": fid in ctrl_in,
                "parent_count": int(parents.nunique()),
                "parent_in_events_count": parent_in_events,
            }
        )
    return pd.DataFrame(rows)


def build_trace_link_summary(trace_link: pd.DataFrame) -> pd.DataFrame:
    cols = ["metric", "value"]
    if trace_link.empty:
        return pd.DataFrame(columns=cols)
    per_fusion = trace_link.groupby("fusion_trace_id")["parent_trace_id"].nunique()
    rows = [
        {"metric": "link_rows", "value": len(trace_link)},
        {"metric": "unique_fusion_traces", "value": int(trace_link["fusion_trace_id"].nunique())},
        {"metric": "unique_parent_traces", "value": int(trace_link["parent_trace_id"].nunique())},
        {
            "metric": "avg_parents_per_fusion",
            "value": round(float(per_fusion.mean()), 3) if len(per_fusion) else 0,
        },
        {"metric": "max_parents_per_fusion", "value": int(per_fusion.max()) if len(per_fusion) else 0},
        {
            "metric": "fusions_with_primary_parent",
            "value": int(
                trace_link.loc[
                    trace_link["primary_parent_trace_id"].astype(str) != ZERO_ID,
                    "fusion_trace_id",
                ].nunique()
            ),
        },
    ]
    missing_origin = int(
        (pd.to_numeric(trace_link["sensor_origin_ns"], errors="coerce").fillna(0) <= 0).sum()
    )
    rows.append({"metric": "missing_sensor_origin_ns", "value": missing_origin})
    return pd.DataFrame(rows)


def build_fusion_bridge_quality(
    fusion: pd.DataFrame,
    messages: pd.DataFrame,
    events: pd.DataFrame,
) -> pd.DataFrame:
    link = build_trace_link_table(fusion, events)
    if link.empty:
        return pd.DataFrame(columns=["metric", "value"])

    fusion_ids = id_set(link, "fusion_trace_id")
    parent_ids = id_set(link, "parent_trace_id")
    event_trace_ids = id_set(events, "trace_id")
    pred_in_obs = _msg_trace_set(messages, "prediction", "in", FUSION_OUTPUT_CHANNEL)
    plan_in = _msg_trace_set(messages, "planning", "in")
    ctrl_in = _msg_trace_set(messages, "control", "in")
    fusion_out = _msg_trace_set(messages, FUSION_MODULE, "out", FUSION_OUTPUT_CHANNEL)

    n = max(len(fusion_ids), 1)
    return pd.DataFrame(
        [
            {"metric": "fusion_trace_count", "value": len(fusion_ids)},
            {"metric": "parent_trace_count", "value": len(parent_ids)},
            {
                "metric": "fusion_in_prediction_input_obstacles_ratio",
                "value": round(sum(1 for f in fusion_ids if f in pred_in_obs) / n, 4),
            },
            {
                "metric": "fusion_in_planning_input_ratio",
                "value": round(sum(1 for f in fusion_ids if f in plan_in) / n, 4),
            },
            {
                "metric": "fusion_in_control_input_ratio",
                "value": round(sum(1 for f in fusion_ids if f in ctrl_in) / n, 4),
            },
            {
                "metric": "parent_in_events_ratio",
                "value": round(sum(1 for p in parent_ids if p in event_trace_ids) / max(len(parent_ids), 1), 4),
            },
        ]
    )
