"""Normalize and link low-rate Control timer runtime diagnostics."""

from __future__ import annotations

import math
from typing import Any

import pandas as pd


REQUIRED_COLUMNS = {
    "event_id",
    "trace_id",
    "proc_id",
    "phase",
    "start_mono_ns",
    "end_mono_ns",
    "wall_ns",
    "thread_cpu_ns",
    "mutex_lock_wall_ns",
    "cv_notify_ns",
    "voluntary_context_switches",
    "involuntary_context_switches",
    "cpu_start",
    "cpu_end",
    "overrun_ns",
    "rate_rebased",
    "pid",
    "tid",
}

NUMERIC_COLUMNS = sorted(
    REQUIRED_COLUMNS - {"phase", "rate_rebased", "trace_id"}
)


def _as_bool(series: pd.Series) -> pd.Series:
    return series.astype(str).str.lower().isin(("1", "true", "yes"))


def _classification(row: pd.Series) -> str:
    if row["phase"] != "cyber_taskmanager_notify_task_slow":
        return "rate_overrun"
    wall = int(row["wall_ns"])
    if wall <= 0:
        return "invalid_wall_time"
    cpu_ratio = int(row["thread_cpu_ns"]) / wall
    if int(row["involuntary_context_switches"]) > 0 and cpu_ratio < 0.5:
        return "involuntary_preemption_supported"
    if int(row["voluntary_context_switches"]) > 0 and cpu_ratio < 0.5:
        mutex_ratio = int(row["mutex_lock_wall_ns"]) / wall
        if mutex_ratio >= 0.5:
            return "mutex_block_supported"
        return "voluntary_block_supported"
    if cpu_ratio >= 0.7:
        return "on_cpu_execution_dominant"
    if cpu_ratio < 0.3:
        return "off_cpu_unclassified"
    return "mixed_or_unclassified"


def build_control_timer_diagnostics(raw: pd.DataFrame) -> pd.DataFrame:
    if raw.empty:
        return pd.DataFrame()
    missing = sorted(REQUIRED_COLUMNS - set(raw.columns))
    if missing:
        raise ValueError(
            "control_timer_diagnostics missing columns: " + ",".join(missing)
        )

    out = raw.copy()
    out["trace_id"] = out["trace_id"].astype(str)
    for column in NUMERIC_COLUMNS:
        out[column] = pd.to_numeric(out[column], errors="raise").astype("int64")
    out["rate_rebased"] = _as_bool(out["rate_rebased"])
    for column in (
        "wall_ns",
        "thread_cpu_ns",
        "mutex_lock_wall_ns",
        "cv_notify_ns",
        "overrun_ns",
    ):
        metric_name = column[:-3] if column.endswith("_ns") else column
        out[metric_name + "_ms"] = out[column] / 1e6
    out["thread_cpu_ratio"] = out["thread_cpu_ns"].div(
        out["wall_ns"].where(out["wall_ns"] > 0)
    )
    out["cpu_migrated"] = (
        (out["cpu_start"] >= 0)
        & (out["cpu_end"] >= 0)
        & (out["cpu_start"] != out["cpu_end"])
    )
    out["evidence_class"] = out.apply(_classification, axis=1)
    return out.sort_values(["start_mono_ns", "event_id"], kind="stable").reset_index(
        drop=True
    )


def _unique_phase_ns(group: pd.DataFrame, phase: str) -> int | None:
    values = group.loc[group["phase"] == phase, "mono_ns"]
    if len(values) != 1:
        return None
    return int(values.iloc[0])


def _build_fire_rows(events: pd.DataFrame) -> list[dict[str, Any]]:
    if events.empty:
        return []
    control = events[events["module"].astype(str) == "control"].copy()
    control["mono_ns"] = pd.to_numeric(control["mono_ns"], errors="coerce")
    control = control.dropna(subset=["mono_ns"])
    timer_phases = {
        "cyber_timer_due",
        "cyber_timer_async_enqueue_enter",
        "cyber_timer_async_enqueue_exit",
        "cyber_timer_callback_enter",
        "cyber_timer_callback_exit",
    }
    timer = control[control["phase"].isin(timer_phases)].copy()
    timer["trace_id"] = timer["trace_id"].astype(str)
    fires: list[dict[str, Any]] = []
    for fire_id, group in timer.groupby("trace_id", sort=False):
        if fire_id in ("", "0"):
            continue
        due_ns = _unique_phase_ns(group, "cyber_timer_due")
        enqueue_enter_ns = _unique_phase_ns(
            group, "cyber_timer_async_enqueue_enter"
        )
        enqueue_exit_ns = _unique_phase_ns(group, "cyber_timer_async_enqueue_exit")
        callback_enter_ns = _unique_phase_ns(group, "cyber_timer_callback_enter")
        callback_exit_ns = _unique_phase_ns(group, "cyber_timer_callback_exit")
        if None in (
            due_ns,
            enqueue_enter_ns,
            enqueue_exit_ns,
            callback_enter_ns,
            callback_exit_ns,
        ):
            continue
        proc_enter = control[
            (control["phase"] == "proc_enter")
            & (control["mono_ns"] >= callback_enter_ns)
            & (control["mono_ns"] <= callback_exit_ns)
        ]
        if len(proc_enter) != 1:
            continue
        proc_id = str(proc_enter.iloc[0]["proc_id"])
        proc_enter_ns = int(proc_enter.iloc[0]["mono_ns"])
        proc_exit = control[
            (control["phase"] == "proc_exit")
            & (control["proc_id"].astype(str) == proc_id)
            & (control["mono_ns"] >= proc_enter_ns)
            & (control["mono_ns"] <= callback_exit_ns)
        ]
        if len(proc_exit) != 1:
            continue
        fires.append(
            {
                "fire_id": fire_id,
                "due_ns": due_ns,
                "enqueue_ms": (enqueue_exit_ns - enqueue_enter_ns) / 1e6,
                "proc_id": proc_id,
                "proc_enter_ns": proc_enter_ns,
                "callback_total_ms":
                    (int(proc_exit.iloc[0]["mono_ns"]) - proc_enter_ns) / 1e6,
            }
        )
    return sorted(fires, key=lambda row: int(row["due_ns"]))


def build_control_timer_evidence(
    events: pd.DataFrame,
    diagnostics: pd.DataFrame,
    *,
    period_anomaly_ms: float = 14.0,
) -> pd.DataFrame:
    if diagnostics.empty:
        return pd.DataFrame()
    fires = _build_fire_rows(events)
    fire_index = {row["fire_id"]: i for i, row in enumerate(fires)}
    rows: list[dict[str, Any]] = []
    linked = diagnostics[diagnostics["trace_id"].astype(str) != "0"]
    for fire_id, group in linked.groupby("trace_id", sort=False):
        index = fire_index.get(str(fire_id))
        if index is None:
            continue
        current = fires[index]
        next_fire = fires[index + 1] if index + 1 < len(fires) else None
        notify = group[
            group["phase"] == "cyber_taskmanager_notify_task_slow"
        ].sort_values("wall_ns", ascending=False)
        rate = group[group["phase"] == "cyber_timingwheel_rate_overrun"]
        slowest = notify.iloc[0] if not notify.empty else None
        rate_row = rate.iloc[-1] if not rate.empty else None
        next_period_ms = (
            (next_fire["proc_enter_ns"] - current["proc_enter_ns"]) / 1e6
            if next_fire is not None
            else math.nan
        )
        rows.append(
            {
                "source_fire_id": str(fire_id),
                "source_due_ns": current["due_ns"],
                "source_enqueue_ms": current["enqueue_ms"],
                "source_callback_total_ms": current["callback_total_ms"],
                "slow_notify_worker_index": (
                    int(slowest["proc_id"]) if slowest is not None else -1
                ),
                "slow_notify_wall_ms": (
                    float(slowest["wall_ms"]) if slowest is not None else math.nan
                ),
                "slow_notify_thread_cpu_ms": (
                    float(slowest["thread_cpu_ms"])
                    if slowest is not None
                    else math.nan
                ),
                "slow_notify_mutex_lock_wall_ms": (
                    float(slowest["mutex_lock_wall_ms"])
                    if slowest is not None
                    else math.nan
                ),
                "slow_notify_voluntary_cs": (
                    int(slowest["voluntary_context_switches"])
                    if slowest is not None
                    else 0
                ),
                "slow_notify_involuntary_cs": (
                    int(slowest["involuntary_context_switches"])
                    if slowest is not None
                    else 0
                ),
                "slow_notify_evidence_class": (
                    str(slowest["evidence_class"])
                    if slowest is not None
                    else "none"
                ),
                "rate_overrun_ms": (
                    float(rate_row["overrun_ms"])
                    if rate_row is not None
                    else math.nan
                ),
                "rate_rebased": (
                    bool(rate_row["rate_rebased"])
                    if rate_row is not None
                    else False
                ),
                "next_fire_id": (
                    next_fire["fire_id"] if next_fire is not None else ""
                ),
                "next_due_period_ms": (
                    (next_fire["due_ns"] - current["due_ns"]) / 1e6
                    if next_fire is not None
                    else math.nan
                ),
                "next_control_period_ms": next_period_ms,
                "next_callback_total_ms": (
                    next_fire["callback_total_ms"]
                    if next_fire is not None
                    else math.nan
                ),
                "next_period_anomaly": (
                    next_period_ms > period_anomaly_ms
                    if not math.isnan(next_period_ms)
                    else False
                ),
            }
        )
    return pd.DataFrame(rows).sort_values("source_due_ns", kind="stable").reset_index(
        drop=True
    ) if rows else pd.DataFrame()
