"""Strict alignment of Apollo Control callbacks with ``perf sched timehist``.

This module intentionally accepts only the kernel-filtered v2 capture format.
It never estimates a clock offset: both inputs must use CLOCK_MONOTONIC_RAW.
"""

from __future__ import annotations

import csv
import math
import re
import shutil
import subprocess
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, Iterator, List, Optional, Sequence, Tuple


REQUIRED_CAPTURE_METADATA = {
    "perf_clock": "CLOCK_MONOTONIC_RAW",
    "apollo_trace_clock": "CLOCK_MONOTONIC_RAW",
    "capture_status": "complete",
    "script_exit_code": "0",
}
ACCEPTED_RECORD_SCOPES = {
    "kernel_filtered_control_workers",
    "kernel_filtered_control_workers_and_timer",
    "shared_pnc_window",
}
ACCEPTED_CAPTURE_FORMATS = {"2", "3"}

CYBER_TIMER_EVENT_PHASES = {
    "cyber_timer_due",
    "cyber_timer_async_enqueue_enter",
    "cyber_timer_async_enqueue_exit",
    "cyber_timer_callback_enter",
    "cyber_timer_callback_exit",
    "cyber_taskmanager_queue_enqueue_enter",
    "cyber_taskmanager_queue_enqueue_exit",
    "cyber_taskmanager_notify_tasks_enter",
    "cyber_taskmanager_notify_tasks_exit",
    "cyber_taskmanager_notify_task_enter",
    "cyber_taskmanager_notify_task_exit",
}


@dataclass(frozen=True)
class ControlCallback:
    proc_id: int
    tid: int
    proc_enter_ns: int
    proc_exit_ns: int
    period_ms: float = math.nan
    previous_exit_gap_ms: float = math.nan

    @property
    def callback_ms(self) -> float:
        return (self.proc_exit_ns - self.proc_enter_ns) / 1e6


@dataclass(frozen=True)
class SchedSlice:
    tid: int
    cpu: int
    start_ns: int
    end_ns: int
    wait_ms: float
    sched_delay_ms: float
    run_ms: float
    state: str


@dataclass(frozen=True)
class Wakeup:
    target_tid: int
    timestamp_ns: int
    source: str


@dataclass(frozen=True)
class CyberTimerFire:
    fire_id: int
    timer_id: int
    timer_tid: int
    due_ns: int
    enqueue_enter_ns: int
    enqueue_exit_ns: int
    callback_enter_ns: int
    callback_exit_ns: int
    due_period_ms: float = math.nan
    queue_enqueue_enter_ns: Optional[int] = None
    queue_enqueue_exit_ns: Optional[int] = None
    notify_tasks_enter_ns: Optional[int] = None
    notify_tasks_exit_ns: Optional[int] = None
    notify_task_count: int = 0
    notify_task_total_ms: float = math.nan
    notify_task_max_ms: float = math.nan


_SCHED_ROW_RE = re.compile(
    r"^\s*(?P<time>\d+\.\d+)\s+\[(?P<cpu>\d+)\].*?"
    r"(?P<comm>[^\s\[]+)\[(?P<tid>\d+)/(?P<pid>\d+)\]\s+"
    r"(?P<wait>\d+\.\d+)\s+(?P<delay>\d+\.\d+)\s+"
    r"(?P<run>\d+\.\d+)\s+(?P<state>\S+)"
)
_WAKEUP_TARGET_RE = re.compile(
    r"awakened:\s+[^\s\[]+\[(?P<tid>\d+)/(?P<pid>\d+)\]"
)


def read_metadata(path: Path) -> Dict[str, str]:
    metadata: Dict[str, str] = {}
    with path.open("r", encoding="utf-8", errors="replace") as stream:
        for raw_line in stream:
            line = raw_line.replace("\x00", "").strip()
            if not line or "=" not in line:
                continue
            key, value = line.split("=", 1)
            metadata[key.strip()] = value.strip()
    return metadata


def validate_capture_metadata(metadata: Dict[str, str]) -> List[str]:
    errors = []
    capture_format = metadata.get("capture_format_version")
    if capture_format not in ACCEPTED_CAPTURE_FORMATS:
        errors.append(
            "capture_format_version: expected one of "
            f"{sorted(ACCEPTED_CAPTURE_FORMATS)!r}, got {capture_format!r}"
        )
    for key, expected in REQUIRED_CAPTURE_METADATA.items():
        actual = metadata.get(key)
        if actual != expected:
            errors.append(f"{key}: expected {expected!r}, got {actual!r}")
    record_scope = metadata.get("record_scope")
    if record_scope not in ACCEPTED_RECORD_SCOPES:
        errors.append(
            f"record_scope: expected one of {sorted(ACCEPTED_RECORD_SCOPES)!r}, "
            f"got {record_scope!r}"
        )
    return errors


def _control_event_file(trace_dir: Path) -> Path:
    matches = sorted((trace_dir / "events").glob("control.*.csv"))
    if len(matches) != 1:
        raise ValueError(
            f"expected exactly one Control event file under {trace_dir / 'events'}, "
            f"found {len(matches)}"
        )
    return matches[0]


def load_control_callbacks(trace_dir: Path) -> Tuple[List[ControlCallback], Dict[str, int]]:
    phases: Dict[int, Dict[str, List[Tuple[int, int]]]] = defaultdict(
        lambda: defaultdict(list)
    )
    with _control_event_file(trace_dir).open(newline="") as stream:
        for row in csv.DictReader(stream):
            phase = row.get("phase", "")
            if phase not in ("proc_enter", "proc_exit"):
                continue
            proc_id = int(row["proc_id"])
            phases[proc_id][phase].append((int(row["mono_ns"]), int(row["tid"])))

    callbacks = []
    duplicate_or_ambiguous = 0
    missing_enter = 0
    missing_exit = 0
    negative_duration = 0
    for proc_id, frame in phases.items():
        enters = frame.get("proc_enter", [])
        exits = frame.get("proc_exit", [])
        if not enters:
            missing_enter += 1
            continue
        if not exits:
            missing_exit += 1
            continue
        if len(enters) != 1 or len(exits) != 1:
            duplicate_or_ambiguous += 1
            continue
        enter_ns, tid = enters[0]
        exit_ns, exit_tid = exits[0]
        if exit_ns < enter_ns:
            negative_duration += 1
            continue
        if exit_tid != tid:
            duplicate_or_ambiguous += 1
            continue
        callbacks.append(ControlCallback(proc_id, tid, enter_ns, exit_ns))

    callbacks.sort(key=lambda row: row.proc_enter_ns)
    with_periods = []
    for index, callback in enumerate(callbacks):
        if index == 0:
            with_periods.append(callback)
            continue
        previous = callbacks[index - 1]
        with_periods.append(
            ControlCallback(
                proc_id=callback.proc_id,
                tid=callback.tid,
                proc_enter_ns=callback.proc_enter_ns,
                proc_exit_ns=callback.proc_exit_ns,
                period_ms=(callback.proc_enter_ns - previous.proc_enter_ns) / 1e6,
                previous_exit_gap_ms=(
                    callback.proc_enter_ns - previous.proc_exit_ns
                )
                / 1e6,
            )
        )
    quality = {
        "proc_ids_seen": len(phases),
        "complete_callbacks": len(with_periods),
        "missing_enter": missing_enter,
        "missing_exit": missing_exit,
        "duplicate_or_ambiguous": duplicate_or_ambiguous,
        "negative_duration": negative_duration,
    }
    return with_periods, quality


def load_cyber_timer_fires(
    trace_dir: Path,
) -> Tuple[List[CyberTimerFire], Dict[str, object]]:
    """Load the Control-only Cyber TimingWheel handoff events.

    ``fire_id`` is assigned on the TimingWheel thread.  It is intentionally
    independent of Control's ``proc_id``; the analyzer joins the two streams
    monotonically at the callback-enter boundary.
    """
    phases: Dict[int, Dict[str, List[Tuple[int, int, int]]]] = defaultdict(
        lambda: defaultdict(list)
    )
    with _control_event_file(trace_dir).open(newline="") as stream:
        for row in csv.DictReader(stream):
            phase = row.get("phase", "")
            if phase not in CYBER_TIMER_EVENT_PHASES:
                continue
            try:
                fire_id = int(row["trace_id"])
                timestamp_ns = int(row["mono_ns"])
                tid = int(row["tid"])
                timer_id = int(row["proc_id"])
            except (KeyError, TypeError, ValueError):
                continue
            if fire_id == 0:
                continue
            phases[fire_id][phase].append((timestamp_ns, tid, timer_id))

    required = (
        "cyber_timer_due",
        "cyber_timer_async_enqueue_enter",
        "cyber_timer_async_enqueue_exit",
        "cyber_timer_callback_enter",
        "cyber_timer_callback_exit",
    )
    fires: List[CyberTimerFire] = []
    missing = 0
    duplicate = 0
    invalid_threads = 0
    optional_invalid = 0
    for fire_id, phase_rows in phases.items():
        if any(len(phase_rows.get(phase, [])) != 1 for phase in required):
            if any(not phase_rows.get(phase) for phase in required):
                missing += 1
            else:
                duplicate += 1
            continue
        due_ns, due_tid, timer_id = phase_rows["cyber_timer_due"][0]
        enqueue_enter_ns, enqueue_enter_tid, enqueue_enter_timer_id = phase_rows[
            "cyber_timer_async_enqueue_enter"
        ][0]
        enqueue_exit_ns, enqueue_exit_tid, enqueue_exit_timer_id = phase_rows[
            "cyber_timer_async_enqueue_exit"
        ][0]
        callback_enter_ns, _, callback_enter_timer_id = phase_rows[
            "cyber_timer_callback_enter"
        ][0]
        callback_exit_ns, _, callback_exit_timer_id = phase_rows[
            "cyber_timer_callback_exit"
        ][0]
        if (
            due_tid != enqueue_enter_tid
            or due_tid != enqueue_exit_tid
            or timer_id != enqueue_enter_timer_id
            or timer_id != enqueue_exit_timer_id
            or timer_id != callback_enter_timer_id
            or timer_id != callback_exit_timer_id
            or enqueue_exit_ns < enqueue_enter_ns
            or callback_exit_ns < callback_enter_ns
            or callback_enter_ns < due_ns
        ):
            invalid_threads += 1
            continue
        optional_bounds: Dict[str, Optional[int]] = {}
        optional_phases = (
            ("queue_enqueue", "cyber_taskmanager_queue_enqueue"),
            ("notify_tasks", "cyber_taskmanager_notify_tasks"),
        )
        for field_prefix, phase_prefix in optional_phases:
            enter_rows = phase_rows.get(f"{phase_prefix}_enter", [])
            exit_rows = phase_rows.get(f"{phase_prefix}_exit", [])
            if not enter_rows and not exit_rows:
                optional_bounds[f"{field_prefix}_enter_ns"] = None
                optional_bounds[f"{field_prefix}_exit_ns"] = None
                continue
            if len(enter_rows) != 1 or len(exit_rows) != 1:
                optional_invalid += 1
                optional_bounds[f"{field_prefix}_enter_ns"] = None
                optional_bounds[f"{field_prefix}_exit_ns"] = None
                continue
            enter_ns, enter_tid, enter_timer_id = enter_rows[0]
            exit_ns, exit_tid, exit_timer_id = exit_rows[0]
            if (
                enter_tid != due_tid
                or exit_tid != due_tid
                or enter_timer_id != timer_id
                or exit_timer_id != timer_id
                or exit_ns < enter_ns
            ):
                optional_invalid += 1
                optional_bounds[f"{field_prefix}_enter_ns"] = None
                optional_bounds[f"{field_prefix}_exit_ns"] = None
                continue
            optional_bounds[f"{field_prefix}_enter_ns"] = enter_ns
            optional_bounds[f"{field_prefix}_exit_ns"] = exit_ns
        notify_task_metrics: Dict[str, object] = {
            "notify_task_count": 0,
            "notify_task_total_ms": math.nan,
            "notify_task_max_ms": math.nan,
        }
        notify_task_enters = phase_rows.get(
            "cyber_taskmanager_notify_task_enter", []
        )
        notify_task_exits = phase_rows.get(
            "cyber_taskmanager_notify_task_exit", []
        )
        if notify_task_enters or notify_task_exits:
            enters_by_worker: Dict[int, List[Tuple[int, int]]] = defaultdict(list)
            exits_by_worker: Dict[int, List[Tuple[int, int]]] = defaultdict(list)
            for timestamp_ns, phase_tid, worker_index in notify_task_enters:
                enters_by_worker[worker_index].append((timestamp_ns, phase_tid))
            for timestamp_ns, phase_tid, worker_index in notify_task_exits:
                exits_by_worker[worker_index].append((timestamp_ns, phase_tid))
            durations_ms = []
            worker_indices = set(enters_by_worker) | set(exits_by_worker)
            for worker_index in worker_indices:
                enters = enters_by_worker.get(worker_index, [])
                exits = exits_by_worker.get(worker_index, [])
                if len(enters) != 1 or len(exits) != 1:
                    optional_invalid += 1
                    continue
                enter_ns, enter_tid = enters[0]
                exit_ns, exit_tid = exits[0]
                if enter_tid != due_tid or exit_tid != due_tid or exit_ns < enter_ns:
                    optional_invalid += 1
                    continue
                durations_ms.append((exit_ns - enter_ns) / 1e6)
            if durations_ms:
                notify_task_metrics = {
                    "notify_task_count": len(durations_ms),
                    "notify_task_total_ms": sum(durations_ms),
                    "notify_task_max_ms": max(durations_ms),
                }
        fires.append(
            CyberTimerFire(
                fire_id=fire_id,
                timer_id=timer_id,
                timer_tid=due_tid,
                due_ns=due_ns,
                enqueue_enter_ns=enqueue_enter_ns,
                enqueue_exit_ns=enqueue_exit_ns,
                callback_enter_ns=callback_enter_ns,
                callback_exit_ns=callback_exit_ns,
                **optional_bounds,
                **notify_task_metrics,
            )
        )

    fires.sort(key=lambda row: row.due_ns)
    with_periods: List[CyberTimerFire] = []
    for index, fire in enumerate(fires):
        previous = fires[index - 1] if index else None
        due_period_ms = (
            (fire.due_ns - previous.due_ns) / 1e6 if previous else math.nan
        )
        with_periods.append(
            CyberTimerFire(
                **{
                    **fire.__dict__,
                    "due_period_ms": due_period_ms,
                }
            )
        )
    quality: Dict[str, object] = {
        "cyber_timer_fires_seen": len(phases),
        "cyber_timer_fires_complete": len(with_periods),
        "cyber_timer_fires_missing_phase": missing,
        "cyber_timer_fires_duplicate_phase": duplicate,
        "cyber_timer_fires_invalid": invalid_threads,
        "cyber_timer_optional_phase_invalid": optional_invalid,
        "cyber_timer_tids": ",".join(
            str(tid) for tid in sorted({row.timer_tid for row in with_periods})
        ),
    }
    return with_periods, quality


def attach_cyber_timer_fires(
    samples: Sequence[Dict[str, object]],
    fires: Sequence[CyberTimerFire],
    *,
    anomaly_ms: float,
    timer_slices: Optional[Sequence[SchedSlice]] = None,
    dispatch_late_ms: float = 1.0,
    callback_entry_late_ms: float = 1.0,
    match_window_ms: float = 50.0,
    nominal_period_ms: float = 10.0,
) -> Dict[str, object]:
    """Attach one TimingWheel fire to each Control callback monotonically."""
    fire_times = [row.callback_enter_ns for row in fires]
    used_fire_ids = set()
    matched = 0
    anomaly_classified = 0
    due_late_explained_by_previous_enqueue = 0
    previous_by_fire_id = {
        fire.fire_id: fires[index - 1] if index else None
        for index, fire in enumerate(fires)
    }
    timer_slices = timer_slices or []
    timer_slice_starts = [row.start_ns for row in timer_slices]

    def duration_ms(start_ns: Optional[int], end_ns: Optional[int]) -> float:
        if start_ns is None or end_ns is None:
            return math.nan
        return (end_ns - start_ns) / 1e6

    for sample in samples:
        sample.update(
            {
                "cyber_timer_fire_id": "",
                "cyber_timer_id": "",
                "cyber_timer_tid": "",
                "cyber_timer_due_ns": "",
                "cyber_timer_due_period_ms": math.nan,
                "cyber_timer_enqueue_ms": math.nan,
                "cyber_taskmanager_queue_enqueue_ms": math.nan,
                "cyber_taskmanager_notify_tasks_ms": math.nan,
                "cyber_taskmanager_notify_task_count": 0,
                "cyber_taskmanager_notify_task_total_ms": math.nan,
                "cyber_taskmanager_notify_task_max_ms": math.nan,
                "cyber_timer_dispatch_to_worker_ms": math.nan,
                "cyber_timer_callback_to_proc_ms": math.nan,
                "cyber_previous_fire_id": "",
                "cyber_previous_enqueue_ms": math.nan,
                "cyber_previous_queue_enqueue_ms": math.nan,
                "cyber_previous_notify_tasks_ms": math.nan,
                "cyber_previous_notify_task_count": 0,
                "cyber_previous_notify_task_total_ms": math.nan,
                "cyber_previous_notify_task_max_ms": math.nan,
                "cyber_previous_enqueue_timer_run_ms": math.nan,
                "cyber_previous_enqueue_timer_not_running_ms": math.nan,
                "cyber_previous_enqueue_timer_run_ratio": math.nan,
                "cyber_previous_enqueue_timer_max_sched_delay_ms": math.nan,
                "cyber_previous_enqueue_timer_execution": "not_available",
                "cyber_previous_enqueue_explains_due_lateness": False,
                "cyber_timer_trace_matched": False,
                "cyber_pre_proc_classification": "cyber_trace_not_available",
            }
        )
        proc_enter_ns = int(sample["proc_enter_ns"])
        index = bisect_right(fire_times, proc_enter_ns) - 1
        fire = None
        while index >= 0:
            candidate = fires[index]
            if candidate.fire_id not in used_fire_ids:
                if proc_enter_ns - candidate.callback_enter_ns <= int(
                    round(match_window_ms * 1e6)
                ):
                    fire = candidate
                break
            index -= 1
        if fire is None:
            continue
        used_fire_ids.add(fire.fire_id)
        matched += 1
        enqueue_ms = (fire.enqueue_exit_ns - fire.enqueue_enter_ns) / 1e6
        queue_enqueue_ms = duration_ms(
            fire.queue_enqueue_enter_ns, fire.queue_enqueue_exit_ns
        )
        notify_tasks_ms = duration_ms(
            fire.notify_tasks_enter_ns, fire.notify_tasks_exit_ns
        )
        dispatch_ms = (fire.callback_enter_ns - fire.due_ns) / 1e6
        callback_to_proc_ms = (proc_enter_ns - fire.callback_enter_ns) / 1e6
        previous_fire = previous_by_fire_id.get(fire.fire_id)
        previous_enqueue_ms = (
            (previous_fire.enqueue_exit_ns - previous_fire.enqueue_enter_ns) / 1e6
            if previous_fire is not None
            else math.nan
        )
        previous_queue_enqueue_ms = (
            duration_ms(
                previous_fire.queue_enqueue_enter_ns,
                previous_fire.queue_enqueue_exit_ns,
            )
            if previous_fire is not None
            else math.nan
        )
        previous_notify_tasks_ms = (
            duration_ms(
                previous_fire.notify_tasks_enter_ns,
                previous_fire.notify_tasks_exit_ns,
            )
            if previous_fire is not None
            else math.nan
        )
        previous_notify_task_count = (
            previous_fire.notify_task_count if previous_fire is not None else 0
        )
        previous_notify_task_total_ms = (
            previous_fire.notify_task_total_ms
            if previous_fire is not None
            else math.nan
        )
        previous_notify_task_max_ms = (
            previous_fire.notify_task_max_ms
            if previous_fire is not None
            else math.nan
        )
        previous_timer_run_ms = math.nan
        previous_timer_not_running_ms = math.nan
        previous_timer_run_ratio = math.nan
        previous_timer_max_sched_delay_ms = math.nan
        previous_timer_execution = "not_applicable"
        if previous_fire is not None:
            previous_timer_run_ms, previous_timer_max_sched_delay_ms = (
                _timer_run_coverage(
                    timer_slices,
                    timer_slice_starts,
                    previous_fire.enqueue_enter_ns,
                    previous_fire.enqueue_exit_ns,
                )
            )
            if not math.isnan(previous_timer_run_ms):
                previous_timer_run_ratio = min(
                    1.0, previous_timer_run_ms / previous_enqueue_ms
                )
                previous_timer_not_running_ms = max(
                    0.0, previous_enqueue_ms - previous_timer_run_ms
                )
                previous_timer_execution = (
                    "timer_running"
                    if previous_timer_run_ratio >= 0.90
                    else "timer_not_running"
                )
        due_excess_ms = fire.due_period_ms - nominal_period_ms
        previous_enqueue_explains = bool(
            not math.isnan(previous_enqueue_ms)
            and not math.isnan(due_excess_ms)
            and previous_enqueue_ms >= max(5.0, due_excess_ms + 1.0)
        )
        if not bool(sample["period_anomaly"]):
            cyber_classification = "not_period_anomaly"
        elif math.isnan(fire.due_period_ms):
            cyber_classification = "cyber_first_fire_no_period"
        elif fire.due_period_ms > anomaly_ms:
            cyber_classification = (
                "cyber_previous_enqueue_blocks_timing_wheel"
                if previous_enqueue_explains
                else "cyber_timing_wheel_due_late"
            )
        elif enqueue_ms > dispatch_late_ms:
            cyber_classification = "cyber_timer_enqueue_slow"
        elif dispatch_ms > dispatch_late_ms:
            cyber_classification = "cyber_task_dispatch_late"
        elif callback_to_proc_ms > callback_entry_late_ms:
            cyber_classification = "cyber_component_entry_late"
        else:
            cyber_classification = "cyber_timer_path_on_time"
        if bool(sample["period_anomaly"]):
            anomaly_classified += 1
            due_late_explained_by_previous_enqueue += int(
                previous_enqueue_explains
            )
        sample.update(
            {
                "cyber_timer_fire_id": fire.fire_id,
                "cyber_timer_id": fire.timer_id,
                "cyber_timer_tid": fire.timer_tid,
                "cyber_timer_due_ns": fire.due_ns,
                "cyber_timer_due_period_ms": fire.due_period_ms,
                "cyber_timer_enqueue_ms": enqueue_ms,
                "cyber_taskmanager_queue_enqueue_ms": queue_enqueue_ms,
                "cyber_taskmanager_notify_tasks_ms": notify_tasks_ms,
                "cyber_taskmanager_notify_task_count": fire.notify_task_count,
                "cyber_taskmanager_notify_task_total_ms": fire.notify_task_total_ms,
                "cyber_taskmanager_notify_task_max_ms": fire.notify_task_max_ms,
                "cyber_timer_dispatch_to_worker_ms": dispatch_ms,
                "cyber_timer_callback_to_proc_ms": callback_to_proc_ms,
                "cyber_previous_fire_id": (
                    previous_fire.fire_id if previous_fire is not None else ""
                ),
                "cyber_previous_enqueue_ms": previous_enqueue_ms,
                "cyber_previous_queue_enqueue_ms": previous_queue_enqueue_ms,
                "cyber_previous_notify_tasks_ms": previous_notify_tasks_ms,
                "cyber_previous_notify_task_count": previous_notify_task_count,
                "cyber_previous_notify_task_total_ms": previous_notify_task_total_ms,
                "cyber_previous_notify_task_max_ms": previous_notify_task_max_ms,
                "cyber_previous_enqueue_timer_run_ms": previous_timer_run_ms,
                "cyber_previous_enqueue_timer_not_running_ms": (
                    previous_timer_not_running_ms
                ),
                "cyber_previous_enqueue_timer_run_ratio": (
                    previous_timer_run_ratio
                ),
                "cyber_previous_enqueue_timer_max_sched_delay_ms": (
                    previous_timer_max_sched_delay_ms
                ),
                "cyber_previous_enqueue_timer_execution": (
                    previous_timer_execution
                ),
                "cyber_previous_enqueue_explains_due_lateness": (
                    previous_enqueue_explains
                ),
                "cyber_timer_trace_matched": True,
                "cyber_pre_proc_classification": cyber_classification,
            }
        )
    match_rate = matched / len(samples) if samples else 0.0
    return {
        "cyber_timer_callback_matches": matched,
        "cyber_timer_callback_match_rate": match_rate,
        "cyber_timer_period_anomalies_classified": anomaly_classified,
        "cyber_timer_unmatched_fires": len(fires) - len(used_fire_ids),
        "cyber_due_late_explained_by_previous_enqueue": (
            due_late_explained_by_previous_enqueue
        ),
    }


def _seconds_to_ns(value: str) -> int:
    whole, fraction = value.split(".", 1)
    return int(whole) * 1_000_000_000 + int((fraction + "000000000")[:9])


def _iter_timehist_lines(path: Path, allowed: Optional[set]) -> Iterator[str]:
    """Use grep as a fast prefilter for oversized captures when available."""
    grep = shutil.which("grep")
    if allowed and grep:
        pattern = r"\[(" + "|".join(str(tid) for tid in sorted(allowed)) + r")/"
        process = subprocess.Popen(
            [grep, "-E", pattern, str(path)],
            stdout=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        assert process.stdout is not None
        try:
            for line in process.stdout:
                yield line
        finally:
            process.stdout.close()
            return_code = process.wait()
        if return_code not in (0, 1):
            raise RuntimeError(f"grep prefilter failed with exit code {return_code}")
        return

    with path.open("r", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            yield line


def load_timehist(
    path: Path,
    allowed_tids: Optional[Iterable[int]] = None,
) -> Tuple[Dict[int, List[SchedSlice]], Dict[int, List[Wakeup]], int, int]:
    slices: Dict[int, List[SchedSlice]] = defaultdict(list)
    wakeups: Dict[int, List[Wakeup]] = defaultdict(list)
    allowed = set(allowed_tids) if allowed_tids is not None else None
    allowed_marker_re = (
        re.compile(r"\[(?:" + "|".join(str(tid) for tid in sorted(allowed)) + r")/")
        if allowed
        else None
    )
    first_ns: Optional[int] = None
    last_ns: Optional[int] = None

    for line in _iter_timehist_lines(path, allowed):
        stripped = line.lstrip()
        if not stripped or not stripped[0].isdigit():
            continue
        first_token = stripped.split(None, 1)[0]
        try:
            timestamp_ns = _seconds_to_ns(first_token)
        except (ValueError, IndexError):
            continue
        first_ns = timestamp_ns if first_ns is None else min(first_ns, timestamp_ns)
        last_ns = timestamp_ns if last_ns is None else max(last_ns, timestamp_ns)

        # A v2 capture is already kernel-filtered. This extra cheap guard keeps
        # analysis fast if an incorrectly auto-detected high-rate timer TID was
        # included in an older v2 capture.
        if allowed_marker_re is not None and not allowed_marker_re.search(line):
            continue

        if "awakened:" in line:
            match = _WAKEUP_TARGET_RE.search(line)
            if match:
                target_tid = int(match.group("tid"))
                if allowed is not None and target_tid not in allowed:
                    continue
                prefix = line.split("awakened:", 1)[0].rstrip()
                source = prefix.split()[-1] if prefix.split() else "unknown"
                wakeups[target_tid].append(Wakeup(target_tid, timestamp_ns, source))
            continue

        match = _SCHED_ROW_RE.match(line)
        if not match:
            continue
        tid = int(match.group("tid"))
        if allowed is not None and tid not in allowed:
            continue
        run_ms = float(match.group("run"))
        end_ns = _seconds_to_ns(match.group("time"))
        start_ns = end_ns - int(round(run_ms * 1e6))
        slices[tid].append(
            SchedSlice(
                tid=tid,
                cpu=int(match.group("cpu")),
                start_ns=start_ns,
                end_ns=end_ns,
                wait_ms=float(match.group("wait")),
                sched_delay_ms=float(match.group("delay")),
                run_ms=run_ms,
                state=match.group("state"),
            )
        )

    if first_ns is None or last_ns is None:
        raise ValueError(f"no sched rows found in {path}")
    for tid in slices:
        slices[tid].sort(key=lambda row: row.start_ns)
    for tid in wakeups:
        wakeups[tid].sort(key=lambda row: row.timestamp_ns)
    return slices, wakeups, first_ns, last_ns


def _find_slice(
    rows: Sequence[SchedSlice],
    starts: Sequence[int],
    event_ns: int,
    tolerance_ns: int,
) -> Optional[SchedSlice]:
    index = bisect_right(starts, event_ns + tolerance_ns) - 1
    for candidate in range(index - 2, index + 3):
        if 0 <= candidate < len(rows):
            row = rows[candidate]
            if row.start_ns - tolerance_ns <= event_ns <= row.end_ns + tolerance_ns:
                return row
    return None


def _nearest_wakeup(
    rows: Sequence[Wakeup],
    timestamps: Sequence[int],
    expected_ns: int,
    tolerance_ns: int,
) -> Optional[Wakeup]:
    index = bisect_left(timestamps, expected_ns)
    candidates = [rows[i] for i in (index - 1, index) if 0 <= i < len(rows)]
    if not candidates:
        return None
    result = min(candidates, key=lambda row: abs(row.timestamp_ns - expected_ns))
    if abs(result.timestamp_ns - expected_ns) > tolerance_ns:
        return None
    return result


def _timer_run_coverage(
    rows: Sequence[SchedSlice],
    starts: Sequence[int],
    start_ns: int,
    end_ns: int,
) -> Tuple[float, float]:
    """Return observed timer CPU time and max sched delay in an interval.

    ``perf sched timehist`` represents each running interval by its end time
    and run duration. The capture is filtered to the timer TID, so uncovered
    wall time is reported as *not observed running*, rather than silently
    attributed to Cyber or to the OS.
    """
    if end_ns <= start_ns or not rows:
        return math.nan, math.nan
    index = bisect_right(starts, start_ns) - 1
    if index < 0:
        index = 0
    elif rows[index].end_ns <= start_ns:
        index += 1

    covered_ns = 0
    max_sched_delay_ms = math.nan
    while index < len(rows) and rows[index].start_ns < end_ns:
        row = rows[index]
        overlap_start_ns = max(start_ns, row.start_ns)
        overlap_end_ns = min(end_ns, row.end_ns)
        if overlap_end_ns > overlap_start_ns:
            covered_ns += overlap_end_ns - overlap_start_ns
            max_sched_delay_ms = (
                row.sched_delay_ms
                if math.isnan(max_sched_delay_ms)
                else max(max_sched_delay_ms, row.sched_delay_ms)
            )
        index += 1
    return covered_ns / 1e6, max_sched_delay_ms


def align_control_callbacks(
    callbacks: Sequence[ControlCallback],
    slices: Dict[int, List[SchedSlice]],
    wakeups: Dict[int, List[Wakeup]],
    perf_start_ns: int,
    perf_end_ns: int,
    *,
    anomaly_ms: float = 14.0,
    runnable_delay_ms: float = 1.0,
    entry_proximity_ms: float = 0.25,
    match_tolerance_us: float = 5.0,
    minimum_match_rate: float = 0.95,
    timer_tid: Optional[int] = None,
    nominal_period_ms: float = 10.0,
    timer_late_threshold_ms: float = 3.0,
) -> Tuple[List[Dict[str, object]], Dict[str, object]]:
    tolerance_ns = int(round(match_tolerance_us * 1e3))
    overlap = [
        row
        for row in callbacks
        if perf_start_ns + tolerance_ns <= row.proc_enter_ns <= perf_end_ns - tolerance_ns
    ]
    samples: List[Dict[str, object]] = []
    matched_count = 0
    slice_starts = {
        tid: [sched_slice.start_ns for sched_slice in rows]
        for tid, rows in slices.items()
    }
    wakeup_timestamps = {
        tid: [wakeup.timestamp_ns for wakeup in rows]
        for tid, rows in wakeups.items()
    }
    timer_starts = slice_starts.get(timer_tid, []) if timer_tid else []
    for callback in overlap:
        sched_slice = _find_slice(
            slices.get(callback.tid, []),
            slice_starts.get(callback.tid, []),
            callback.proc_enter_ns,
            tolerance_ns,
        )
        sample: Dict[str, object] = {
            "proc_id": callback.proc_id,
            "tid": callback.tid,
            "proc_enter_ns": callback.proc_enter_ns,
            "proc_exit_ns": callback.proc_exit_ns,
            "period_ms": callback.period_ms,
            "previous_exit_gap_ms": callback.previous_exit_gap_ms,
            "callback_ms": callback.callback_ms,
            "period_anomaly": bool(
                not math.isnan(callback.period_ms) and callback.period_ms > anomaly_ms
            ),
            "sched_matched": sched_slice is not None,
            "cpu": "",
            "sched_slice_start_ns": "",
            "sched_slice_end_ns": "",
            "sched_delay_ms": math.nan,
            "run_age_at_proc_enter_ms": math.nan,
            "wakeup_ns": "",
            "wakeup_source": "",
            "classification": "unmatched_sched_slice",
            "timer_tid": timer_tid or "",
            "expected_timer_fire_ns": "",
            "nearest_timer_run_ns": "",
            "timer_expected_delay_ms": math.nan,
            "timer_runs_in_period": 0,
            "timer_max_run_gap_ms": math.nan,
            "pre_proc_classification": (
                "timer_not_captured" if not timer_tid else "not_period_anomaly"
            ),
        }
        if (
            timer_tid
            and timer_starts
            and bool(sample["period_anomaly"])
            and not math.isnan(callback.period_ms)
        ):
            previous_enter_ns = callback.proc_enter_ns - int(
                round(callback.period_ms * 1e6)
            )
            expected_fire_ns = previous_enter_ns + int(
                round(nominal_period_ms * 1e6)
            )
            nearest_index = bisect_left(timer_starts, expected_fire_ns)
            nearest_candidates = [
                timer_starts[index]
                for index in (nearest_index - 1, nearest_index)
                if 0 <= index < len(timer_starts)
            ]
            nearest_timer_ns = (
                min(nearest_candidates, key=lambda value: abs(value - expected_fire_ns))
                if nearest_candidates
                else None
            )
            begin = bisect_left(timer_starts, previous_enter_ns)
            end = bisect_right(timer_starts, callback.proc_enter_ns)
            period_timer_runs = timer_starts[begin:end]
            gap_points = [previous_enter_ns, *period_timer_runs, callback.proc_enter_ns]
            max_gap_ms = max(
                (right - left) / 1e6
                for left, right in zip(gap_points, gap_points[1:])
            )
            expected_delay_ms = (
                (nearest_timer_ns - expected_fire_ns) / 1e6
                if nearest_timer_ns is not None
                else math.nan
            )
            timer_late = (
                nearest_timer_ns is None
                or abs(expected_delay_ms) > timer_late_threshold_ms
                or max_gap_ms > timer_late_threshold_ms * 2.0
            )
            sample.update(
                {
                    "expected_timer_fire_ns": expected_fire_ns,
                    "nearest_timer_run_ns": nearest_timer_ns or "",
                    "timer_expected_delay_ms": expected_delay_ms,
                    "timer_runs_in_period": len(period_timer_runs),
                    "timer_max_run_gap_ms": max_gap_ms,
                    "pre_proc_classification": (
                        "timer_thread_late_candidate"
                        if timer_late
                        else "timer_active_control_late_after_tick"
                    ),
                }
            )
        if sched_slice is not None:
            matched_count += 1
            run_age_ms = (callback.proc_enter_ns - sched_slice.start_ns) / 1e6
            expected_wakeup_ns = sched_slice.start_ns - int(
                round(sched_slice.sched_delay_ms * 1e6)
            )
            wakeup = _nearest_wakeup(
                wakeups.get(callback.tid, []),
                wakeup_timestamps.get(callback.tid, []),
                expected_wakeup_ns,
                max(tolerance_ns * 4, 20_000),
            )
            if sched_slice.sched_delay_ms >= runnable_delay_ms and run_age_ms <= entry_proximity_ms:
                classification = "os_runnable_delay_candidate"
            elif run_age_ms > entry_proximity_ms:
                classification = "worker_already_running_before_proc_enter"
            else:
                classification = "no_large_sched_delay_at_entry"
            sample.update(
                {
                    "cpu": sched_slice.cpu,
                    "sched_slice_start_ns": sched_slice.start_ns,
                    "sched_slice_end_ns": sched_slice.end_ns,
                    "sched_delay_ms": sched_slice.sched_delay_ms,
                    "run_age_at_proc_enter_ms": run_age_ms,
                    "wakeup_ns": wakeup.timestamp_ns if wakeup else "",
                    "wakeup_source": wakeup.source if wakeup else "",
                    "classification": classification,
                }
            )
        samples.append(sample)

    match_rate = matched_count / len(overlap) if overlap else 0.0
    attribution_allowed = bool(overlap) and match_rate >= minimum_match_rate
    if not attribution_allowed:
        for sample in samples:
            sample["classification"] = "quality_gate_failed_no_attribution"
    quality: Dict[str, object] = {
        "callbacks_in_perf_window": len(overlap),
        "matched_callbacks": matched_count,
        "match_rate": match_rate,
        "minimum_match_rate": minimum_match_rate,
        "attribution_allowed": attribution_allowed,
        "period_anomalies_in_window": sum(
            bool(row["period_anomaly"]) for row in samples
        ),
        "matched_period_anomalies": sum(
            bool(row["period_anomaly"]) and bool(row["sched_matched"])
            for row in samples
        ),
        "perf_start_ns": perf_start_ns,
        "perf_end_ns": perf_end_ns,
        "perf_span_s": (perf_end_ns - perf_start_ns) / 1e9,
        "match_tolerance_us": match_tolerance_us,
        "timer_tid": timer_tid or "",
        "timer_capture_available": bool(timer_tid and timer_starts),
        "timer_classified_period_anomalies": sum(
            str(row["pre_proc_classification"])
            in {
                "timer_thread_late_candidate",
                "timer_active_control_late_after_tick",
            }
            for row in samples
        ),
    }
    return samples, quality


def _quantile(values: Sequence[float], quantile: float) -> float:
    ordered = sorted(value for value in values if not math.isnan(value))
    if not ordered:
        return math.nan
    position = (len(ordered) - 1) * quantile
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    return ordered[lower] * (upper - position) + ordered[upper] * (position - lower)


def _format_metric(values: Sequence[float]) -> str:
    valid = [value for value in values if not math.isnan(value)]
    if not valid:
        return "n=0"
    return (
        f"n={len(valid)}, p50={_quantile(valid, 0.50):.3f} ms, "
        f"p95={_quantile(valid, 0.95):.3f} ms, "
        f"p99={_quantile(valid, 0.99):.3f} ms, max={max(valid):.3f} ms"
    )


def _write_csv(path: Path, rows: Sequence[Dict[str, object]]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def write_control_sched_report(
    output_dir: Path,
    metadata: Dict[str, str],
    callback_quality: Dict[str, int],
    samples: Sequence[Dict[str, object]],
    alignment_quality: Dict[str, object],
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    anomalies = [row for row in samples if bool(row["period_anomaly"])]
    quality_rows = [
        {"metric": key, "value": value}
        for key, value in {**callback_quality, **alignment_quality}.items()
    ]
    _write_csv(output_dir / "control_sched_quality.csv", quality_rows)
    _write_csv(output_dir / "control_sched_samples.csv", samples)
    _write_csv(output_dir / "control_sched_anomalies.csv", anomalies)

    classifications = Counter(str(row["classification"]) for row in anomalies)
    pre_proc_classifications = Counter(
        str(row["pre_proc_classification"]) for row in anomalies
    )
    cyber_pre_proc_classifications = Counter(
        str(row["cyber_pre_proc_classification"]) for row in anomalies
    )
    callback_values = [float(row["callback_ms"]) for row in samples]
    period_values = [float(row["period_ms"]) for row in samples]
    delay_values = [
        float(row["sched_delay_ms"])
        for row in samples
        if bool(row["sched_matched"])
    ]
    cyber_due_period_values = [
        float(row["cyber_timer_due_period_ms"])
        for row in samples
        if bool(row["cyber_timer_trace_matched"])
    ]
    cyber_dispatch_values = [
        float(row["cyber_timer_dispatch_to_worker_ms"])
        for row in samples
        if bool(row["cyber_timer_trace_matched"])
    ]
    cyber_previous_enqueue_values = [
        float(row["cyber_previous_enqueue_ms"])
        for row in samples
        if bool(row["cyber_timer_trace_matched"])
        and not math.isnan(float(row["cyber_previous_enqueue_ms"]))
    ]
    cyber_previous_enqueue_timer_run_values = [
        float(row["cyber_previous_enqueue_timer_run_ms"])
        for row in samples
        if bool(row["cyber_timer_trace_matched"])
        and not math.isnan(float(row["cyber_previous_enqueue_timer_run_ms"]))
    ]
    cyber_previous_notify_task_max_values = [
        float(row["cyber_previous_notify_task_max_ms"])
        for row in samples
        if bool(row["cyber_timer_trace_matched"])
        and not math.isnan(float(row["cyber_previous_notify_task_max_ms"]))
    ]
    cyber_enqueue_execution = Counter(
        str(row["cyber_previous_enqueue_timer_execution"])
        for row in anomalies
        if bool(row["cyber_previous_enqueue_explains_due_lateness"])
    )
    lines = [
        "# Control Scheduler Alignment",
        "",
        f"Quality gate: **{'pass' if alignment_quality['attribution_allowed'] else 'fail'}**",
        "Cyber timer gate: **{}**".format(
            "pass"
            if alignment_quality.get("cyber_attribution_allowed", False)
            else "fail"
        ),
        "",
        f"- capture_format_version: {metadata.get('capture_format_version', '')}",
        f"- perf_clock: {metadata.get('perf_clock', '')}",
        f"- worker_count: {metadata.get('worker_count', '')}",
        f"- timer_tid: {metadata.get('timer_tid', '')}",
        f"- cyber_timer_trace: {metadata.get('control_timer_trace', 'optional')}",
        f"- cyber_timer_trace_present: {alignment_quality.get('cyber_timer_trace_present', False)}",
        f"- cyber_timer_tids: {alignment_quality.get('cyber_timer_tids', '')}",
        f"- cyber_timer_tid_matches_capture: {alignment_quality.get('cyber_timer_tid_matches_capture', False)}",
        f"- cyber_attribution_allowed: {alignment_quality.get('cyber_attribution_allowed', False)}",
        f"- callbacks_in_perf_window: {alignment_quality['callbacks_in_perf_window']}",
        f"- matched_callbacks: {alignment_quality['matched_callbacks']}",
        f"- match_rate: {float(alignment_quality['match_rate']):.4%}",
        f"- period_anomaly_threshold_ms: {alignment_quality.get('period_anomaly_threshold_ms', '')}",
        f"- period_anomalies_in_window: {alignment_quality['period_anomalies_in_window']}",
        "",
        "## Metrics",
        "",
        f"- callback_total: {_format_metric(callback_values)}",
        f"- proc_enter period: {_format_metric(period_values)}",
        f"- sched runnable delay at proc_enter: {_format_metric(delay_values)}",
        f"- Cyber TimingWheel due period: {_format_metric(cyber_due_period_values)}",
        f"- Previous TimingWheel Async enqueue: {_format_metric(cyber_previous_enqueue_values)}",
        "- Previous enqueue timer observed-running time: "
        f"{_format_metric(cyber_previous_enqueue_timer_run_values)}",
        "- Previous enqueue max single TaskManager notify: "
        f"{_format_metric(cyber_previous_notify_task_max_values)}",
        f"- Cyber due-to-worker dispatch: {_format_metric(cyber_dispatch_values)}",
        "",
        "## Anomaly classification",
        "",
    ]
    if classifications:
        lines.extend(f"- {key}: {value}" for key, value in sorted(classifications.items()))
    else:
        lines.append("- none")
    lines += ["", "## Cyber timer classification", ""]
    if cyber_pre_proc_classifications:
        lines.extend(
            f"- {key}: {value}"
            for key, value in sorted(cyber_pre_proc_classifications.items())
        )
    else:
        lines.append("- none")
    lines += ["", "## Pre-proc timer classification", ""]
    if pre_proc_classifications:
        lines.extend(
            f"- {key}: {value}"
            for key, value in sorted(pre_proc_classifications.items())
        )
    else:
        lines.append("- none")
    lines += ["", "## Previous enqueue execution state", ""]
    if cyber_enqueue_execution:
        lines.extend(
            f"- {key}: {value}"
            for key, value in sorted(cyber_enqueue_execution.items())
        )
    else:
        lines.append("- none")
    lines += [
        "",
        "## Attribution boundary",
        "",
        "- `os_runnable_delay_candidate` means the callback entered immediately after a sched-in with a large wakeup-to-run delay.",
        "- `worker_already_running_before_proc_enter` stops at the Cyber executor boundary; it does not identify the queued coroutine.",
        "- `timer_thread_late_candidate` means the 2 ms timing-wheel thread itself was not observed on schedule near the expected Control fire time.",
        "- `timer_active_control_late_after_tick` means the timing-wheel thread was active, so the remaining boundary is timing-wheel dispatch or TaskManager queueing.",
        "- `cyber_previous_enqueue_blocks_timing_wheel` means the previous Control fire spent enough synchronous time in cyber::Async submission to explain the following late due point.",
        "- `timer_running` means perf observed the TimingWheel thread on CPU for at least 90% of that previous enqueue window; the delay is not an OS deschedule of that thread. `timer_not_running` is an observation boundary, not by itself an OS-root-cause claim.",
        "- `cyber_timing_wheel_due_late` means the Control task itself reached the TimingWheel late, but its preceding enqueue did not explain the lateness.",
        "- `cyber_timer_enqueue_slow` means the TimingWheel spent excessive time inside cyber::Async submission.",
        "- `cyber_task_dispatch_late` means the task was due but reached a worker late; this is the Cyber executor or OS scheduling boundary.",
        "- `cyber_component_entry_late` means the worker entered the timer callback but Control::Proc began late.",
        "- A failed quality gate forbids per-frame OS attribution.",
        "- perf capture is diagnostic observer data and must not be merged into baseline latency statistics.",
        "",
    ]
    (output_dir / "summary.md").write_text("\n".join(lines), encoding="utf-8")


def analyze_control_sched(
    trace_dir: Path,
    sched_dir: Path,
    *,
    anomaly_ms: float = 14.0,
    runnable_delay_ms: float = 1.0,
    minimum_match_rate: float = 0.95,
) -> Tuple[Path, Dict[str, object]]:
    metadata = read_metadata(sched_dir / "metadata.txt")
    metadata_errors = validate_capture_metadata(metadata)
    if metadata_errors:
        detail = "; ".join(metadata_errors)
        raise ValueError(
            "control sched capture is not safe for strict alignment: " + detail
        )

    callbacks, callback_quality = load_control_callbacks(trace_dir)
    cyber_fires, cyber_fire_quality = load_cyber_timer_fires(trace_dir)
    callback_tids = {row.tid for row in callbacks}
    timer_tid_text = metadata.get("timer_tid", "").strip()
    timer_tid = int(timer_tid_text) if timer_tid_text else None
    allowed_tids = set(callback_tids)
    if timer_tid:
        allowed_tids.add(timer_tid)
    slices, wakeups, perf_start_ns, perf_end_ns = load_timehist(
        sched_dir / "control_timehist.txt", allowed_tids=allowed_tids
    )
    samples, alignment_quality = align_control_callbacks(
        callbacks,
        slices,
        wakeups,
        perf_start_ns,
        perf_end_ns,
        anomaly_ms=anomaly_ms,
        runnable_delay_ms=runnable_delay_ms,
        minimum_match_rate=minimum_match_rate,
        timer_tid=timer_tid,
    )
    cyber_match_quality = attach_cyber_timer_fires(
        samples,
        cyber_fires,
        anomaly_ms=anomaly_ms,
        timer_slices=slices.get(timer_tid, []) if timer_tid else [],
    )
    trace_requirement = metadata.get("control_timer_trace", "optional").strip()
    traced_timer_tids = {fire.timer_tid for fire in cyber_fires}
    trace_timer_tid_matches_capture = (
        not traced_timer_tids
        or (timer_tid is not None and traced_timer_tids == {timer_tid})
    )
    cyber_trace_present = bool(cyber_fires)
    cyber_attribution_allowed = (
        cyber_trace_present
        and float(cyber_match_quality["cyber_timer_callback_match_rate"])
        >= minimum_match_rate
        and trace_timer_tid_matches_capture
        and bool(alignment_quality["timer_capture_available"])
    )
    if trace_requirement == "required" and not cyber_attribution_allowed:
        for sample in samples:
            if bool(sample["period_anomaly"]):
                sample["cyber_pre_proc_classification"] = (
                    "cyber_trace_quality_gate_failed"
                )
    alignment_quality.update(cyber_fire_quality)
    alignment_quality.update(cyber_match_quality)
    alignment_quality.update(
        {
            "period_anomaly_threshold_ms": anomaly_ms,
            "cyber_timer_trace_required": trace_requirement == "required",
            "cyber_timer_trace_present": cyber_trace_present,
            "cyber_timer_tid_matches_capture": trace_timer_tid_matches_capture,
            "cyber_attribution_allowed": cyber_attribution_allowed,
        }
    )
    output_dir = sched_dir / "analysis"
    write_control_sched_report(
        output_dir, metadata, callback_quality, samples, alignment_quality
    )
    return output_dir, alignment_quality
