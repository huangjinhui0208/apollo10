"""drop_event_table — lean drop detection (4 rules, all traceable to raw tables)."""

from __future__ import annotations

import numpy as np
import pandas as pd

from trace_analyzer.config import (
    BREAK_STAGE_ORDER,
    DROP_RULE_CONFIG,
    STARTUP_UNSTABLE_DURATION_S,
)
from trace_analyzer.analysis.periods import period_for
from trace_analyzer.model.ids import ZERO_ID, coerce_id_str

DROP_EVENT_COLS = [
    "drop_event_id",
    "drop_type",
    "break_stage",
    "anchor_trace_id",
    "parent_trace_id",
    "break_ns",
    "last_good_ns",
    "resume_ns",
    "gap_ms",
    "expected_period_ms",
    "missed_period_count",
    "evidence_type",
    "evidence_detail",
    "relative_s",
    "is_startup",
]

PLANNING_CHANNEL = "/apollo/planning"


def _gap_fields(last_good_ns: int, resume_ns: int, expected_ms: float) -> tuple[float, int]:
    if last_good_ns <= 0 or resume_ns <= last_good_ns:
        return float("nan"), 0
    gap_ms = (resume_ns - last_good_ns) / 1e6
    missed = max(0, int(gap_ms / expected_ms) - 1) if expected_ms > 0 else 0
    return round(gap_ms, 3), missed


def _rel_s(ns: int, origin_ns: int) -> float:
    if origin_ns <= 0 or ns <= 0:
        return float("nan")
    return round((ns - origin_ns) / 1e9, 3)


def _in_startup(relative_s: float) -> bool:
    return not pd.isna(relative_s) and float(relative_s) < STARTUP_UNSTABLE_DURATION_S


def _handoff_drops(
    handoff: pd.DataFrame,
    origin_ns: int,
    event_id: int,
    periods: dict[str, float],
) -> tuple[list[dict], int]:
    """hard_drop: upstream out exists, downstream in missing."""
    rows: list[dict] = []
    if handoff.empty:
        return rows, event_id

    unmatched = handoff[handoff["matched"].astype(str).isin(("0", "False", "false"))]
    reasons = DROP_RULE_CONFIG["hard_drop"]["handoff_reasons"]
    for _, r in unmatched.iterrows():
        reason = str(r.get("unmatched_reason", ""))
        if reason not in reasons:
            continue
        break_ns = int(pd.to_numeric(r.get("mono_ns_src", 0), errors="coerce") or 0)
        edge = str(r.get("edge_name", ""))
        break_stage = DROP_RULE_CONFIG["edge_to_break_stage"].get(edge, edge)
        tid = coerce_id_str(r.get("trace_id", ZERO_ID))
        rel = _rel_s(break_ns, origin_ns)
        expected = period_for(break_stage, periods)
        rows.append(
            {
                "drop_event_id": event_id,
                "drop_type": "hard_drop",
                "break_stage": break_stage,
                "anchor_trace_id": tid,
                "parent_trace_id": ZERO_ID,
                "break_ns": break_ns,
                "last_good_ns": 0,
                "resume_ns": 0,
                "gap_ms": float("nan"),
                "expected_period_ms": expected,
                "missed_period_count": 0,
                "evidence_type": reason,
                "evidence_detail": f"{edge} out without matching in; trace={tid}; {reason}",
                "relative_s": rel,
                "is_startup": int(_in_startup(rel)),
            }
        )
        event_id += 1
    return rows, event_id


def _parent_missing_drops(
    trace_link: pd.DataFrame,
    origin_ns: int,
    event_id: int,
    periods: dict[str, float],
) -> tuple[list[dict], int]:
    rows: list[dict] = []
    if trace_link.empty:
        return rows, event_id

    missing = trace_link[trace_link["origin_missing"].astype(str).isin(("1", "True", "true"))]
    expected = period_for("sensor_to_fusion", periods)
    for _, r in missing.iterrows():
        parent_id = coerce_id_str(r.get("parent_trace_id", ZERO_ID))
        fusion_id = coerce_id_str(r.get("fusion_trace_id", ZERO_ID))
        break_ns = int(pd.to_numeric(r.get("fusion_output_ns", 0), errors="coerce") or 0)
        rel = _rel_s(break_ns, origin_ns)
        rows.append(
            {
                "drop_event_id": event_id,
                "drop_type": "parent_missing",
                "break_stage": "sensor_to_fusion",
                "anchor_trace_id": fusion_id,
                "parent_trace_id": parent_id,
                "break_ns": break_ns,
                "last_good_ns": 0,
                "resume_ns": 0,
                "gap_ms": float("nan"),
                "expected_period_ms": expected,
                "missed_period_count": 0,
                "evidence_type": "origin_missing",
                "evidence_detail": (
                    f"parent {parent_id} ({r.get('sensor_kind', '')}) "
                    f"has no sensor_origin_ns for fusion {fusion_id}"
                ),
                "relative_s": rel,
                "is_startup": int(_in_startup(rel)),
            }
        )
        event_id += 1
    return rows, event_id


def _soft_drop_stale_consume(
    messages: pd.DataFrame,
    origin_ns: int,
    event_id: int,
    periods: dict[str, float],
) -> tuple[list[dict], int]:
    """
    soft_drop: new planning published, control keeps consuming an older trace
    before switching to the new one (SOP §5.1).
    """
    rows: list[dict] = []
    if messages.empty:
        return rows, event_id

    plan = messages[
        (messages["module"] == "planning")
        & (messages["edge"] == "out")
        & (messages["channel"] == PLANNING_CHANNEL)
    ].sort_values("mono_ns")
    ctrl = messages[
        (messages["module"] == "control")
        & (messages["edge"] == "in")
        & (messages["channel"].str.contains("/apollo/planning", na=False))
    ].sort_values("mono_ns")
    if plan.empty or ctrl.empty:
        return rows, event_id

    stale_n_thr = DROP_RULE_CONFIG["soft_drop"]["stale_control_cycles"]
    expected = period_for("control_consume_or_reuse", periods)
    seen: set[tuple[str, int]] = set()

    ctrl_mono = pd.to_numeric(ctrl["mono_ns"], errors="coerce").astype(np.int64).values
    ctrl_tid = ctrl["trace_id"].astype(str).values

    for _, prow in plan.iterrows():
        tid_new = coerce_id_str(prow["trace_id"])
        if tid_new == ZERO_ID:
            continue
        t_pub = int(prow["mono_ns"])
        i0 = int(np.searchsorted(ctrl_mono, t_pub, side="left"))
        if i0 >= len(ctrl_mono):
            continue

        match = np.where(ctrl_tid[i0:] == tid_new)[0]
        if len(match) == 0:
            continue
        i_self = i0 + int(match[0])
        t_consume = int(ctrl_mono[i_self])
        if t_consume <= t_pub:
            continue

        between_tid = ctrl_tid[i0:i_self]
        stale_count = int(np.sum(between_tid != tid_new))
        if stale_count < stale_n_thr:
            continue

        key = (tid_new, t_pub)
        if key in seen:
            continue
        seen.add(key)

        old_tid = str(between_tid[between_tid != tid_new][0])
        gap_ms, missed = _gap_fields(t_pub, t_consume, expected)
        rel = _rel_s(t_pub, origin_ns)
        rows.append(
            {
                "drop_event_id": event_id,
                "drop_type": "soft_drop",
                "break_stage": "control_consume_or_reuse",
                "anchor_trace_id": tid_new,
                "parent_trace_id": ZERO_ID,
                "break_ns": t_pub,
                "last_good_ns": t_pub,
                "resume_ns": t_consume,
                "gap_ms": gap_ms,
                "expected_period_ms": expected,
                "missed_period_count": missed,
                "evidence_type": "stale_reuse",
                "evidence_detail": (
                    f"planning {tid_new} published; control kept {old_tid} "
                    f"for {stale_count} cycles; switch after {gap_ms:.1f}ms"
                ),
                "relative_s": rel,
                "is_startup": int(_in_startup(rel)),
            }
        )
        event_id += 1
    return rows, event_id


def _replace_drop_seq(
    messages: pd.DataFrame,
    origin_ns: int,
    event_id: int,
    periods: dict[str, float],
) -> tuple[list[dict], int]:
    """replace_drop: input_seq jump on planning/control in edges."""
    rows: list[dict] = []
    if messages.empty:
        return rows, event_id

    for module, break_stage in (
        ("planning", "prediction_to_planning"),
        ("control", "planning_to_control"),
    ):
        ins = messages[
            (messages["module"] == module)
            & (messages["edge"] == "in")
            & (pd.to_numeric(messages["input_seq"], errors="coerce").fillna(0) > 0)
        ].sort_values("mono_ns")
        if len(ins) < 2:
            continue

        seqs = pd.to_numeric(ins["input_seq"], errors="coerce").astype(int).values
        monos = pd.to_numeric(ins["mono_ns"], errors="coerce").astype(int).values
        expected = period_for(break_stage, periods)
        for i in range(1, len(seqs)):
            if seqs[i] - seqs[i - 1] <= 1:
                continue
            break_ns = int(monos[i])
            last_good = int(monos[i - 1])
            gap_ms, missed = _gap_fields(last_good, break_ns, expected)
            rel = _rel_s(break_ns, origin_ns)
            tid = coerce_id_str(ins.iloc[i]["trace_id"])
            rows.append(
                {
                    "drop_event_id": event_id,
                    "drop_type": "replace_drop",
                    "break_stage": break_stage,
                    "anchor_trace_id": tid,
                    "parent_trace_id": ZERO_ID,
                    "break_ns": break_ns,
                    "last_good_ns": last_good,
                    "resume_ns": break_ns,
                    "gap_ms": gap_ms,
                    "expected_period_ms": expected,
                    "missed_period_count": max(0, int(seqs[i] - seqs[i - 1]) - 1),
                    "evidence_type": "seq_skip",
                    "evidence_detail": f"{module} seq {seqs[i-1]}->{seqs[i]}",
                    "relative_s": rel,
                    "is_startup": int(_in_startup(rel)),
                }
            )
            event_id += 1
    return rows, event_id


def build_drop_event_table(
    *,
    handoff: pd.DataFrame,
    trace_link: pd.DataFrame,
    messages: pd.DataFrame,
    origin_ns: int,
    periods: dict[str, float],
) -> pd.DataFrame:
    """Four rules: handoff break, parent missing, stale consume, seq skip."""
    rows: list[dict] = []
    event_id = 1

    part, event_id = _handoff_drops(handoff, origin_ns, event_id, periods)
    rows.extend(part)
    part, event_id = _parent_missing_drops(trace_link, origin_ns, event_id, periods)
    rows.extend(part)
    part, event_id = _soft_drop_stale_consume(messages, origin_ns, event_id, periods)
    rows.extend(part)
    part, event_id = _replace_drop_seq(messages, origin_ns, event_id, periods)
    rows.extend(part)

    if not rows:
        return pd.DataFrame(columns=DROP_EVENT_COLS)
    return pd.DataFrame(rows)[DROP_EVENT_COLS].sort_values(
        ["relative_s", "drop_event_id"], na_position="last"
    ).reset_index(drop=True)


def build_drop_position_summary(drop_event: pd.DataFrame, *, exclude_startup: bool = True) -> pd.DataFrame:
    cols = ["break_stage", "drop_count", "share", "avg_gap_ms", "missed_period_sum", "top_drop_type"]
    if drop_event.empty:
        return pd.DataFrame(columns=cols)

    df = drop_event
    if exclude_startup:
        df = df[~df["is_startup"].astype(str).isin(("1", "True", "true"))]
    if df.empty:
        return pd.DataFrame(columns=cols)

    total = len(df)
    rows: list[dict] = []
    for stage in BREAK_STAGE_ORDER:
        grp = df[df["break_stage"] == stage]
        if grp.empty:
            continue
        gap = pd.to_numeric(grp["gap_ms"], errors="coerce").dropna()
        rows.append(
            {
                "break_stage": stage,
                "drop_count": len(grp),
                "share": round(len(grp) / total, 4),
                "avg_gap_ms": round(float(gap.mean()), 3) if not gap.empty else float("nan"),
                "missed_period_sum": int(
                    pd.to_numeric(grp["missed_period_count"], errors="coerce").fillna(0).sum()
                ),
                "top_drop_type": str(grp["drop_type"].value_counts().index[0]),
            }
        )
    return pd.DataFrame(rows)
