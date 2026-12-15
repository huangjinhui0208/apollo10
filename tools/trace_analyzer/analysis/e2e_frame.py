"""e2e_frame_table: sensor-origin lifecycle, handoff, reaction time / data lifetime.

Latency semantics (do not confuse with FRAME_STATISTICS cur_latency):
- module RT: mono_ns enter/exit pairs only (see module_phase).
- data_age_ms / lifetime_full_ms: ingress_ms + one mono pipeline span.
- Never sum per-stage cur_latency values; each is already cumulative
  sensor wall-clock age at that stage exit (sensor_data_age_at_stage_exit_ms).
"""

from __future__ import annotations

import pandas as pd

from trace_analyzer.analysis.trace_anchor_util import add_full_ms, build_anchor_index, lookup_anchor
from trace_analyzer.config import CHANNEL_EDGES
from trace_analyzer.model.ids import ZERO_ID, coerce_id_str, is_nonzero_id

HANDOFF_EDGE_NAMES = [e["name"] for e in CHANNEL_EDGES]


def safe_ns_diff(end_ns, start_ns) -> float:
    e = int(end_ns) if pd.notna(end_ns) and str(end_ns) not in ("", "0") else 0
    s = int(start_ns) if pd.notna(start_ns) and str(start_ns) not in ("", "0") else 0
    if e <= 0 or s <= 0 or e < s:
        return float("nan")
    return (e - s) / 1e6


def pick_handoff_per_trace(handoff: pd.DataFrame) -> pd.DataFrame:
    if handoff.empty:
        return handoff
    h = handoff.copy()
    h["handoff_ns"] = pd.to_numeric(h["mono_ns_dst"], errors="coerce") - pd.to_numeric(
        h["mono_ns_src"], errors="coerce"
    )
    h = h.sort_values(["trace_id", "edge_name", "handoff_ns"])
    return h.drop_duplicates(subset=["trace_id", "edge_name"], keep="first")


def build_message_handoff(messages: pd.DataFrame) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    """Inter-module handoff from message_context (mono_ns only)."""
    from trace_analyzer.analysis.message_handoff import analyze_message_handoff

    detail, unmatched, stats = analyze_message_handoff(messages)
    return detail, unmatched, stats


E2E_FRAME_COLS = [
    "run_id",
    "sensor_kind",
    "sensor",
    "parent_trace_id",
    "fusion_trace_id",
    "sensor_origin_ns",
    "ingress_ms",
    "fusion_input_ns",
    "fusion_output_ns",
    "prediction_input_ns",
    "prediction_output_ns",
    "planning_input_ns",
    "planning_output_ns",
    "first_control_consume_ns",
    "first_control_output_ns",
    "last_control_output_ns",
    "reaction_time_ms",
    "reaction_pipeline_ms",
    "reaction_full_ms",
    "first_output_latency_ms",
    "data_lifetime_ms",
    "lifetime_pipeline_ms",
    "lifetime_full_ms",
    "data_age_ms",
    "to_fusion_pipeline_ms",
    "to_fusion_full_ms",
    "control_reuse_count",
    "complete_path",
    "missing_stage",
]

E2E_SUMMARY_COLS = [
    "scope",
    "metric",
    "count",
    "p50_ms",
    "p90_ms",
    "p99_ms",
    "max_ms",
]


def _pick_control_row(
    usage: pd.DataFrame,
    fusion_trace_id: str,
    planning_out_ns: int,
) -> pd.Series | None:
    if usage.empty:
        return None
    sub = usage[usage["fusion_trace_id"].astype(str) == fusion_trace_id]
    if sub.empty:
        return None
    if planning_out_ns > 0:
        after = sub[sub["first_control_consume_ns"] >= planning_out_ns]
        if not after.empty:
            sub = after
    return sub.sort_values("first_control_consume_ns").iloc[0]


def _missing_stages(row: dict) -> str:
    checks = [
        ("sensor_origin", row.get("sensor_origin_ns", 0)),
        ("fusion_output", row.get("fusion_output_ns", 0)),
        ("prediction_in", row.get("prediction_input_ns", 0)),
        ("prediction_out", row.get("prediction_output_ns", 0)),
        ("planning_in", row.get("planning_input_ns", 0)),
        ("planning_out", row.get("planning_output_ns", 0)),
        ("control_consume", row.get("first_control_consume_ns", 0)),
        ("control_first_out", row.get("first_control_output_ns", 0)),
        ("control_last_out", row.get("last_control_output_ns", 0)),
    ]
    missing = [name for name, v in checks if not v or int(v) <= 0]
    return ",".join(missing)


def _handoff_map(handoff: pd.DataFrame, fusion_trace_id: str) -> dict:
    sub = handoff[handoff["trace_id"].astype(str) == fusion_trace_id]
    return {str(r["edge_name"]): r for _, r in sub.iterrows()}


def build_e2e_frame_table(
    trace_link: pd.DataFrame,
    messages: pd.DataFrame,
    control_usage: pd.DataFrame,
    handoff_detail: pd.DataFrame | None = None,
    anchors: pd.DataFrame | None = None,
) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    """
    One row per trace_link (sensor-origin frame).

    Pipeline (mono): reaction_pipeline_ms, lifetime_pipeline_ms
    Full (with trace_anchor ingress): reaction_full_ms, lifetime_full_ms
    """
    if trace_link.empty:
        empty = pd.DataFrame(columns=E2E_FRAME_COLS)
        return empty, build_e2e_summary(empty), pd.DataFrame(), pd.DataFrame()

    if handoff_detail is None:
        handoff_detail, handoff_unmatched, _ = build_message_handoff(messages)
    else:
        handoff_unmatched = pd.DataFrame()

    handoff = pick_handoff_per_trace(handoff_detail) if not handoff_detail.empty else pd.DataFrame()
    usage = control_usage
    anchor_index = build_anchor_index(anchors) if anchors is not None else {}

    rows: list[dict] = []
    for _, link in trace_link.iterrows():
        parent_id = coerce_id_str(link["parent_trace_id"])
        fusion_id = coerce_id_str(link["fusion_trace_id"])
        if parent_id == ZERO_ID or fusion_id == ZERO_ID:
            continue

        sensor_origin_ns = int(link.get("sensor_origin_ns", 0) or 0)
        anchor = lookup_anchor(anchor_index, parent_id)
        ingress_ms = float(link.get("anchor_ingress_ms", anchor.get("ingress_ms", 0.0)) or 0.0)
        if ingress_ms == 0.0:
            ingress_ms = float(anchor.get("ingress_ms", 0.0) or 0.0)
        fusion_in_ns = int(link.get("fusion_input_ns", 0) or 0)
        fusion_out_ns = int(link.get("fusion_output_ns", 0) or 0)
        to_fusion_pipeline_ms = link.get("to_fusion_pipeline_ms", float("nan"))
        to_fusion_full_ms = link.get("to_fusion_full_ms", float("nan"))

        pred_in = pred_out = plan_in = plan_out = 0
        if not handoff.empty:
            hmap = _handoff_map(handoff, fusion_id)
            p2p = hmap.get("perception_to_prediction")
            p2plan = hmap.get("prediction_to_planning")
            plan2ctrl = hmap.get("planning_to_control")
            if p2p is not None:
                if fusion_out_ns <= 0:
                    fusion_out_ns = int(p2p["mono_ns_src"])
                pred_in = int(p2p["mono_ns_dst"])
            if p2plan is not None:
                pred_out = int(p2plan["mono_ns_src"])
                plan_in = int(p2plan["mono_ns_dst"])
            if plan2ctrl is not None:
                plan_out = int(plan2ctrl["mono_ns_src"])

        ctrl = _pick_control_row(usage, fusion_id, plan_out)
        first_consume = int(ctrl["first_control_consume_ns"]) if ctrl is not None else 0
        first_out = int(ctrl["first_control_output_ns"]) if ctrl is not None else 0
        last_out = int(ctrl["last_control_output_ns"]) if ctrl is not None else 0
        reuse = int(ctrl["control_reuse_count"]) if ctrl is not None else 0

        reaction_ms = safe_ns_diff(first_consume, sensor_origin_ns)
        first_out_ms = safe_ns_diff(first_out, sensor_origin_ns)
        lifetime_ms = safe_ns_diff(last_out, sensor_origin_ns)
        reaction_full_ms = add_full_ms(reaction_ms, ingress_ms)
        lifetime_full_ms = add_full_ms(lifetime_ms, ingress_ms)

        row = {
            "run_id": str(link.get("run_id", "") or ""),
            "sensor_kind": str(link.get("sensor_kind", "") or ""),
            "sensor": str(link.get("sensor", "") or ""),
            "parent_trace_id": parent_id,
            "fusion_trace_id": fusion_id,
            "sensor_origin_ns": sensor_origin_ns,
            "ingress_ms": round(ingress_ms, 3) if ingress_ms > 0 else float("nan"),
            "fusion_input_ns": fusion_in_ns,
            "fusion_output_ns": fusion_out_ns,
            "prediction_input_ns": pred_in,
            "prediction_output_ns": pred_out,
            "planning_input_ns": plan_in,
            "planning_output_ns": plan_out,
            "first_control_consume_ns": first_consume,
            "first_control_output_ns": first_out,
            "last_control_output_ns": last_out,
            "reaction_time_ms": round(reaction_ms, 3) if pd.notna(reaction_ms) else float("nan"),
            "reaction_pipeline_ms": round(reaction_ms, 3) if pd.notna(reaction_ms) else float("nan"),
            "reaction_full_ms": reaction_full_ms,
            "first_output_latency_ms": round(first_out_ms, 3) if pd.notna(first_out_ms) else float("nan"),
            "data_lifetime_ms": round(lifetime_ms, 3) if pd.notna(lifetime_ms) else float("nan"),
            "lifetime_pipeline_ms": round(lifetime_ms, 3) if pd.notna(lifetime_ms) else float("nan"),
            "lifetime_full_ms": lifetime_full_ms,
            "data_age_ms": lifetime_full_ms,
            "to_fusion_pipeline_ms": to_fusion_pipeline_ms,
            "to_fusion_full_ms": to_fusion_full_ms,
            "control_reuse_count": reuse,
            "complete_path": 0,
            "missing_stage": "",
        }
        row["missing_stage"] = _missing_stages(row)

        has_handoff = all(
            edge in _handoff_map(handoff, fusion_id) for edge in HANDOFF_EDGE_NAMES
        ) if not handoff.empty else False
        complete = (
            not row["missing_stage"]
            and has_handoff
            and pd.notna(reaction_ms)
            and reaction_ms > 0
            and pd.notna(lifetime_ms)
            and lifetime_ms > 0
            and first_consume >= sensor_origin_ns > 0
            and last_out >= first_consume
        )
        row["complete_path"] = int(complete)
        rows.append(row)

    if not rows:
        empty = pd.DataFrame(columns=E2E_FRAME_COLS)
        return empty, build_e2e_summary(empty), handoff_detail, handoff_unmatched

    frame = pd.DataFrame(rows)[E2E_FRAME_COLS].sort_values("sensor_origin_ns").reset_index(drop=True)
    return frame, build_e2e_summary(frame), handoff_detail, handoff_unmatched


def build_e2e_summary(
    e2e_frame: pd.DataFrame,
    *,
    steady_after_s: float | None = None,
) -> pd.DataFrame:
    """Aggregate E2E metrics; optional steady window via relative_s filter."""
    if e2e_frame.empty:
        return pd.DataFrame(columns=E2E_SUMMARY_COLS)

    scopes: list[tuple[str, pd.DataFrame]] = [("all", e2e_frame)]
    if steady_after_s is not None and "relative_s" in e2e_frame.columns:
        steady = e2e_frame[
            pd.to_numeric(e2e_frame["relative_s"], errors="coerce") >= steady_after_s
        ]
        if not steady.empty and len(steady) < len(e2e_frame):
            scopes.append(("steady", steady))

    rows: list[dict] = []

    def _agg(scope: str, metric_col: str, frame: pd.DataFrame, *, complete_only: bool = True) -> dict:
        if complete_only:
            subset = frame[frame["complete_path"].astype(str).isin(("1", "True", "true"))]
        else:
            subset = frame
        s = pd.to_numeric(subset[metric_col], errors="coerce").dropna()
        s = s[s > 0]
        if s.empty:
            return {
                "scope": scope,
                "metric": metric_col,
                "count": 0,
                "p50_ms": float("nan"),
                "p90_ms": float("nan"),
                "p99_ms": float("nan"),
                "max_ms": float("nan"),
            }
        return {
            "scope": scope,
            "metric": metric_col,
            "count": len(s),
            "p50_ms": round(float(s.quantile(0.50)), 3),
            "p90_ms": round(float(s.quantile(0.90)), 3),
            "p99_ms": round(float(s.quantile(0.99)), 3),
            "max_ms": round(float(s.max()), 3),
        }

    for scope, frame in scopes:
        metric_cols = (
            "ingress_ms",
            "reaction_time_ms",
            "reaction_pipeline_ms",
            "reaction_full_ms",
            "first_output_latency_ms",
            "data_age_ms",
            "data_lifetime_ms",
            "lifetime_pipeline_ms",
            "lifetime_full_ms",
            "to_fusion_pipeline_ms",
            "to_fusion_full_ms",
        )
        for col in metric_cols:
            if col not in frame.columns and col == "data_age_ms" and "lifetime_full_ms" in frame.columns:
                tmp = frame.copy()
                tmp["data_age_ms"] = tmp["lifetime_full_ms"]
                rows.append(_agg(scope, col, tmp))
            elif col not in frame.columns and col in ("reaction_pipeline_ms", "lifetime_pipeline_ms"):
                alias = "reaction_time_ms" if col == "reaction_pipeline_ms" else "data_lifetime_ms"
                if alias in frame.columns:
                    tmp = frame.copy()
                    tmp[col] = tmp[alias]
                    rows.append(_agg(scope, col, tmp))
            elif col in frame.columns:
                rows.append(_agg(scope, col, frame, complete_only=(col != "ingress_ms")))

        total = len(frame)
        comp = frame[frame["complete_path"].astype(str).isin(("1", "True", "true"))]
        comp_n = len(comp)
        rows.append(
            {
                "scope": scope,
                "metric": "complete_path_ratio",
                "count": comp_n,
                "p50_ms": round(comp_n / total, 4) if total else float("nan"),
                "p90_ms": float("nan"),
                "p99_ms": float("nan"),
                "max_ms": float("nan"),
            }
        )
        if "control_reuse_count" in comp.columns:
            rc = pd.to_numeric(comp["control_reuse_count"], errors="coerce").dropna()
            if not rc.empty:
                rows.append(
                    {
                        "scope": scope,
                        "metric": "control_reuse_count",
                        "count": len(rc),
                        "p50_ms": round(float(rc.quantile(0.50)), 3),
                        "p90_ms": round(float(rc.quantile(0.90)), 3),
                        "p99_ms": round(float(rc.quantile(0.99)), 3),
                        "max_ms": round(float(rc.max()), 3),
                    }
                )

    return pd.DataFrame(rows)[E2E_SUMMARY_COLS]


def build_sensor_e2e_view(e2e_frame: pd.DataFrame) -> pd.DataFrame:
    """Sensor-origin view (alias of e2e_frame_table)."""
    return e2e_frame.copy()


def build_public_e2e_view(e2e_frame: pd.DataFrame) -> pd.DataFrame:
    """Fusion-output-origin view: one row per fusion_trace_id."""
    if e2e_frame.empty:
        return e2e_frame
    return e2e_frame.drop_duplicates(subset=["fusion_trace_id"], keep="first").reset_index(drop=True)
