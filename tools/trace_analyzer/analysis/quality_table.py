"""Unified quality_table with pass/warn/fail gates (SOP §3.6)."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.analysis.control_reuse import count_unused_planning
from trace_analyzer.config import QUALITY_THRESHOLDS, STARTUP_UNSTABLE_DURATION_S

QUALITY_TABLE_COLS = ["metric_name", "metric_value", "threshold", "status", "notes"]


def _status(value: float, warn: float, fail: float, *, higher_is_bad: bool = True) -> str:
    if pd.isna(value):
        return "warn"
    if higher_is_bad:
        if value >= fail:
            return "fail"
        if value >= warn:
            return "warn"
        return "pass"
    if value <= fail:
        return "fail"
    if value <= warn:
        return "warn"
    return "pass"


def build_quality_table(
    *,
    messages: pd.DataFrame,
    e2e_frame: pd.DataFrame,
    handoff: pd.DataFrame,
    module_phase: pd.DataFrame,
    trace_link: pd.DataFrame,
    control_usage: pd.DataFrame,
    drop_event: pd.DataFrame,
    origin_ns: int,
) -> pd.DataFrame:
    rows: list[dict] = []

    def add(name: str, value: float, threshold: str, status: str, notes: str):
        rows.append(
            {
                "metric_name": name,
                "metric_value": round(float(value), 4) if pd.notna(value) else float("nan"),
                "threshold": threshold,
                "status": status,
                "notes": notes,
            }
        )

    thr = QUALITY_THRESHOLDS

    # trace_coverage
    if not messages.empty:
        cov = float((messages["trace_id"].astype(str) != "0").mean())
    else:
        cov = 0.0
    add(
        "trace_coverage",
        cov,
        f">={thr['trace_coverage_pass']}",
        _status(cov, thr["trace_coverage_warn"], thr["trace_coverage_pass"], higher_is_bad=False),
        "message_context trace_id non-zero ratio",
    )

    # complete_path_ratio
    if not e2e_frame.empty:
        comp_ratio = float(e2e_frame["complete_path"].astype(str).isin(("1", "True", "true")).mean())
        missing_top = ""
        inc = e2e_frame[~e2e_frame["complete_path"].astype(str).isin(("1", "True", "true"))]
        if not inc.empty and "missing_stage" in inc.columns:
            top = inc["missing_stage"].str.split(",").explode().value_counts().head(3)
            missing_top = "; ".join(f"{k}:{v}" for k, v in top.items())
    else:
        comp_ratio = 0.0
        missing_top = ""
    add(
        "complete_path_ratio",
        comp_ratio,
        f">={thr['complete_path_pass']}",
        _status(comp_ratio, thr["complete_path_warn"], thr["complete_path_pass"], higher_is_bad=False),
        missing_top or "e2e complete_path=1 ratio",
    )

    # handoff_unmatched_rate
    if not handoff.empty:
        unmatched_mask = handoff["matched"].astype(str).isin(("0", "False", "false"))
        unmatched_rate = float(unmatched_mask.mean())
        reason_col = (
            handoff["unmatched_reason"]
            if "unmatched_reason" in handoff.columns
            else handoff.get("reason", "")
        )
        neg_mask = unmatched_mask & (reason_col.astype(str) == "timestamp_order_error")
        neg_count = int(neg_mask.sum())
        neg_rate = float(neg_mask.mean())
    else:
        unmatched_rate = 0.0
        neg_count = 0
        neg_rate = 0.0
    add(
        "handoff_unmatched_rate",
        unmatched_rate,
        f"<={thr['handoff_unmatched_warn']}",
        _status(unmatched_rate, thr["handoff_unmatched_warn"], thr["handoff_unmatched_fail"]),
        "unmatched / total handoff rows",
    )
    add(
        "negative_handoff_count",
        float(neg_count),
        "info",
        "pass" if neg_count == 0 else "warn",
        "unmatched rows with timestamp_order_error (dst mono_ns < src)",
    )
    add(
        "negative_handoff_rate",
        neg_rate,
        "info",
        "pass" if neg_rate == 0.0 else "warn",
        "timestamp_order_error / total handoff rows",
    )

    # phase_pair_fallback_ratio
    if not module_phase.empty:
        fallback = float((module_phase["pair_method"] == "time_window").mean())
    else:
        fallback = 0.0
    add(
        "phase_pair_fallback_ratio",
        fallback,
        f"<={thr['phase_fallback_warn']}",
        _status(fallback, thr["phase_fallback_warn"], thr["phase_fallback_fail"]),
        "module_phase paired via time_window",
    )

    # origin_missing_ratio
    if not trace_link.empty and "origin_missing" in trace_link.columns:
        origin_miss = float(trace_link["origin_missing"].astype(str).isin(("1", "True", "true")).mean())
    else:
        origin_miss = 0.0
    add(
        "origin_missing_ratio",
        origin_miss,
        f"<={thr['origin_missing_warn']}",
        _status(origin_miss, thr["origin_missing_warn"], thr["origin_missing_fail"]),
        "trace_link rows without sensor_origin_ns",
    )

    unused_n, plan_n = count_unused_planning(messages, control_usage)
    unused_ratio = unused_n / plan_n if plan_n else 0.0
    add(
        "unused_planning_ratio",
        unused_ratio,
        "<=0.05",
        _status(unused_ratio, 0.05, 0.15),
        f"{unused_n}/{plan_n} planning outputs never consumed by control",
    )

    # startup_unstable_duration_s
    startup_dur = STARTUP_UNSTABLE_DURATION_S
    if not drop_event.empty and origin_ns > 0:
        startup_drops = drop_event[drop_event["is_startup"].astype(str).isin(("1", "True", "true"))]
        if not startup_drops.empty:
            startup_dur = float(startup_drops["relative_s"].max())
    add(
        "startup_unstable_duration_s",
        startup_dur,
        f"<={thr['startup_duration_warn']}s",
        _status(startup_dur, thr["startup_duration_warn"], thr["startup_duration_fail"]),
        "configured or inferred startup window",
    )

    # missing_stage_topk (informational)
    add(
        "missing_stage_topk",
        comp_ratio,
        "info",
        "pass" if missing_top else "warn",
        missing_top or "no incomplete frames",
    )

    return pd.DataFrame(rows)[QUALITY_TABLE_COLS]
