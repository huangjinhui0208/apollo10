#!/usr/bin/env python3

"""Targeted Control-period / Nsight scheduler correlation for one linked run."""

import argparse
import bisect
import csv
import json
import re
import sqlite3
import statistics
from collections import Counter, defaultdict
from pathlib import Path


TID_MASK = (1 << 24) - 1
CLOCK_SYNC_PREFIX = "APOLLO_CLOCK_SYNC"


def percentile(values, q):
    if not values:
        return None
    values = sorted(values)
    return values[int((len(values) - 1) * q)]


def read_json(path):
    with open(path, "r", encoding="utf-8") as stream:
        return json.load(stream)


def load_control_events(path):
    phase_counts = Counter()
    phase_by_trace = defaultdict(dict)
    proc_enters = []
    minimum = None
    maximum = None
    with open(path, "r", encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            timestamp = int(row["mono_ns"])
            trace_id = int(row["trace_id"])
            proc_id = int(row["proc_id"])
            # Timer/Cyber events carry the fire identity in trace_id, whereas
            # callback/business events carry the same identity in proc_id.
            fire_id = trace_id if trace_id != 0 else proc_id
            phase = row["phase"]
            phase_counts[phase] += 1
            minimum = timestamp if minimum is None else min(minimum, timestamp)
            maximum = timestamp if maximum is None else max(maximum, timestamp)
            # Keep the first timestamp for a phase/trace identity. Repeated phases
            # are retained as a list so diagnostics do not silently overwrite them.
            existing = phase_by_trace[fire_id].get(phase)
            if existing is None:
                phase_by_trace[fire_id][phase] = [timestamp]
            else:
                existing.append(timestamp)
            if phase == "proc_enter":
                proc_enters.append((timestamp, fire_id))
    proc_enters.sort()
    return phase_counts, phase_by_trace, proc_enters, minimum, maximum


def load_timer_phase_points(path, timer_tid, phase="cyber_timer_due"):
    """Load one independent application timestamp per timer firing.

    ``cyber_timer_due`` is emitted by the TimingWheel thread itself, so its
    timestamp must fall in a same-TID Nsight running segment.  Unlike the
    thresholded diagnostic rows, these points exist during quiet captures too.
    """
    points = []
    with open(path, "r", encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            if row["phase"] != phase or int(row["tid"]) != timer_tid:
                continue
            points.append(int(row["mono_ns"]))
    return points


def load_diagnostics(paths, target_pid):
    rows = []
    health = []
    for path in paths:
        with open(path, "r", encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                pid = int(row["pid"])
                if pid != target_pid:
                    continue
                parsed = dict(row)
                for key in (
                    "trace_id", "proc_id", "start_mono_ns", "end_mono_ns",
                    "wall_ns", "thread_cpu_ns", "mutex_lock_wall_ns",
                    "cv_notify_ns", "voluntary_context_switches",
                    "involuntary_context_switches", "cpu_start", "cpu_end",
                    "overrun_ns", "rate_rebased", "pid", "tid",
                ):
                    parsed[key] = int(row[key])
                rows.append(parsed)
    rows.sort(key=lambda row: (row["start_mono_ns"], row["event_id"]))
    return rows, health


def load_health(paths):
    result = []
    numeric = {
        "pid", "primary_queue_capacity", "written_records", "overflow_records",
        "allocation_failures", "truncated_records", "max_pending_records",
        "io_errors", "run_wall_ns", "writer_thread_cpu_ns",
        "enqueue_sample_stride", "enqueue_sample_count",
        "enqueue_sample_total_ns", "enqueue_sample_max_ns",
    }
    for path in paths:
        with open(path, "r", encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                for key in numeric:
                    row[key] = int(row[key])
                result.append(row)
    return result


def load_timer_state_episodes(path):
    if not path.exists() or path.stat().st_size == 0:
        return []
    integer_fields = {
        "out_raw_ns", "in_raw_ns", "duration_ns", "cpu_out", "cpu_in",
        "switch_to_pid", "switch_to_prio", "resume_from_pid",
        "resume_from_prio", "waking_raw_ns", "waking_waker_pid",
        "waking_waker_tid", "waking_cpu", "waking_target_cpu",
        "wakeup_raw_ns", "wakeup_waker_pid", "wakeup_waker_tid",
        "wakeup_cpu", "wakeup_target_cpu", "sleep_to_waking_ns",
        "runnable_to_in_ns", "syscall_nr", "syscall_enter_raw_ns",
        "futex_op_raw",
    }
    boolean_fields = {"futex_private", "futex_realtime"}
    rows = []
    with open(path, "r", encoding="utf-8", newline="") as stream:
        for raw in csv.DictReader(stream):
            row = dict(raw)
            for key in integer_fields:
                value = row.get(key, "")
                row[key] = int(value) if value not in ("", None) else None
            for key in boolean_fields:
                value = row.get(key, "")
                row[key] = (
                    value.lower() == "true" if value not in ("", None)
                    else None
                )
            rows.append(row)
    return rows


class ClockMapper:
    def __init__(
        self, connection, before, after, samples=None,
        sync_samples_path=None,
    ):
        self.before_realtime = int(before["realtime_ns"])
        self.after_realtime = int(after["realtime_ns"])
        self.before_offset = int(before["monotonic_raw_ns"]) - self.before_realtime
        self.after_offset = int(after["monotonic_raw_ns"]) - self.after_realtime
        self.samples = sorted(samples or [], key=lambda row: row["realtime_ns"])
        self.session_start = int(connection.execute(
            "SELECT utcEpochNs FROM TARGET_INFO_SESSION_START_TIME LIMIT 1"
        ).fetchone()[0])
        self.analysis_start = int(connection.execute(
            "SELECT startTime FROM ANALYSIS_DETAILS LIMIT 1"
        ).fetchone()[0])
        self.sync_anchors = self._load_sync_anchors(
            connection, sync_samples_path
        )
        self.sync_relative = [
            row["relative_ns"] for row in self.sync_anchors
        ]
        self.sync_slope = None
        self.sync_intercept = None
        self.sync_residuals = []
        if len(self.sync_anchors) >= 2:
            x_mean = sum(self.sync_relative) / len(self.sync_relative)
            y_mean = sum(
                row["raw_ns"] for row in self.sync_anchors
            ) / len(self.sync_anchors)
            denominator = sum(
                (value - x_mean) ** 2 for value in self.sync_relative
            )
            if denominator > 0:
                self.sync_slope = sum(
                    (row["relative_ns"] - x_mean)
                    * (row["raw_ns"] - y_mean)
                    for row in self.sync_anchors
                ) / denominator
                self.sync_intercept = y_mean - self.sync_slope * x_mean
                self.sync_residuals = [
                    abs(
                        row["raw_ns"]
                        - (
                            self.sync_intercept
                            + self.sync_slope * row["relative_ns"]
                        )
                    )
                    for row in self.sync_anchors
                ]

    @staticmethod
    def _load_sync_anchors(connection, samples_path):
        if samples_path is None or not Path(samples_path).exists():
            return []
        tables = {
            row[0]
            for row in connection.execute(
                "SELECT name FROM sqlite_master WHERE type='table'"
            )
        }
        if "NVTX_EVENTS" not in tables:
            return []
        samples = {}
        with open(samples_path, "r", encoding="utf-8") as stream:
            for line in stream:
                if line.strip():
                    row = json.loads(line)
                    samples[int(row["seq"])] = row
        anchors = []
        for relative_ns, text in connection.execute(
            "SELECT start, text FROM NVTX_EVENTS "
            "WHERE text LIKE ? ORDER BY start",
            (CLOCK_SYNC_PREFIX + " seq=%",),
        ):
            match = re.search(r"\bseq=(\d+)\b", text or "")
            if not match:
                continue
            sample = samples.get(int(match.group(1)))
            if sample is None:
                continue
            anchors.append({
                "relative_ns": int(relative_ns),
                "raw_ns": (
                    int(sample["raw_before_ns"])
                    + int(sample["raw_after_ns"])
                ) // 2,
                "sample_span_ns": int(sample["sample_span_ns"]),
            })
        return anchors

    def has_direct_sync(self):
        return self.sync_slope is not None

    def direct_relative_to_raw(self, relative_ns):
        return int(round(
            self.sync_intercept + self.sync_slope * relative_ns
        ))

    def event_realtime(self, relative_ns):
        return self.session_start + self.analysis_start + int(relative_ns)

    def realtime_to_raw(self, realtime_ns):
        if len(self.samples) >= 2:
            if realtime_ns <= self.samples[0]["realtime_ns"]:
                row = self.samples[0]
                return realtime_ns + row["monotonic_raw_ns"] - row["realtime_ns"]
            if realtime_ns >= self.samples[-1]["realtime_ns"]:
                row = self.samples[-1]
                return realtime_ns + row["monotonic_raw_ns"] - row["realtime_ns"]
            for left, right in zip(self.samples, self.samples[1:]):
                if left["realtime_ns"] <= realtime_ns <= right["realtime_ns"]:
                    left_offset = left["monotonic_raw_ns"] - left["realtime_ns"]
                    right_offset = right["monotonic_raw_ns"] - right["realtime_ns"]
                    fraction = (
                        (realtime_ns - left["realtime_ns"])
                        / (right["realtime_ns"] - left["realtime_ns"])
                    )
                    offset = left_offset + fraction * (right_offset - left_offset)
                    return int(round(realtime_ns + offset))
        span = self.after_realtime - self.before_realtime
        if span <= 0:
            return realtime_ns + self.before_offset
        fraction = (realtime_ns - self.before_realtime) / span
        offset = self.before_offset + fraction * (self.after_offset - self.before_offset)
        return int(round(realtime_ns + offset))

    def relative_to_raw(self, relative_ns):
        if self.has_direct_sync():
            return self.direct_relative_to_raw(relative_ns)
        return self.realtime_to_raw(self.event_realtime(relative_ns))

    def describe(self):
        if self.has_direct_sync():
            max_span = max(
                row["sample_span_ns"] for row in self.sync_anchors
            )
            return {
                "method": "nvtx_direct_affine",
                "sync_marker_count": len(self.sync_anchors),
                "max_anchor_sample_span_ns": max_span,
                "affine_residual_p95_ns": percentile(
                    self.sync_residuals, 0.95
                ),
                "affine_residual_max_ns": max(self.sync_residuals),
                "estimated_uncertainty_ns": int(
                    max_span // 2 + max(self.sync_residuals)
                ),
                "clock_slope_raw_per_nsys": self.sync_slope,
                "analysis_start_raw_ns": self.relative_to_raw(0),
            }
        return {
            "method": "dense_piecewise_linear" if len(self.samples) >= 2 else "two_anchor_affine",
            "before_offset_ns": self.before_offset,
            "after_offset_ns": self.after_offset,
            "offset_drift_ns": self.after_offset - self.before_offset,
            "anchor_span_ns": self.after_realtime - self.before_realtime,
            "dense_sample_count": len(self.samples),
            "analysis_start_raw_ns": self.relative_to_raw(0),
        }


def load_timer_segments(connection, mapper, timer_tid):
    events = connection.execute(
        """
        SELECT start, isSchedIn, cpu
        FROM SCHED_EVENTS
        WHERE (globalTid & ?) = ?
        ORDER BY start, isSchedIn
        """,
        (TID_MASK, timer_tid),
    ).fetchall()
    running = []
    off_cpu = []
    previous = None
    for relative_ns, is_in, cpu in events:
        raw_ns = mapper.relative_to_raw(relative_ns)
        current = (relative_ns, raw_ns, int(is_in), int(cpu))
        if previous is not None and previous[2] != current[2]:
            segment = {
                "start_relative_ns": previous[0],
                "end_relative_ns": current[0],
                "start_raw_ns": previous[1],
                "end_raw_ns": current[1],
                "duration_ns": current[1] - previous[1],
                "cpu_out": previous[3],
                "cpu_in": current[3],
            }
            if previous[2] == 1:
                running.append(segment)
            else:
                off_cpu.append(segment)
        previous = current
    return events, running, off_cpu


def calibrate_timer_clock(diagnostics, off_cpu_segments, timer_tid):
    """Estimate a relative shift from distinctive long waits on the same TID."""
    slow = [
        row for row in diagnostics
        if row["phase"] == "cyber_taskmanager_notify_task_slow"
        and row["tid"] == timer_tid
        and row["wall_ns"] >= 4_000_000
    ]
    gaps = [row for row in off_cpu_segments if row["duration_ns"] >= 4_000_000]
    candidates = []
    used = set()
    for row in slow:
        best = None
        best_index = None
        for index, gap in enumerate(gaps):
            if index in used:
                continue
            start_delta = row["start_mono_ns"] - gap["start_raw_ns"]
            duration_delta = row["wall_ns"] - gap["duration_ns"]
            if abs(start_delta) > 30_000_000 or abs(duration_delta) > 2_000_000:
                continue
            score = abs(start_delta) + abs(duration_delta)
            if best is None or score < best[0]:
                best = (score, start_delta, duration_delta, row, gap)
                best_index = index
        if best is not None:
            used.add(best_index)
            candidates.append(best)
    if not candidates:
        return 0, {"valid": False, "matched_pairs": 0, "stable_pairs": 0, "shift_ns": 0}
    initial = int(statistics.median(item[1] for item in candidates))
    stable = [item for item in candidates if abs(item[1] - initial) <= 500_000]
    if len(stable) < 3:
        return 0, {
            "valid": False,
            "method": "same-TID long-wait matching rejected: no stable offset cluster",
            "matched_pairs": len(candidates),
            "stable_pairs": len(stable),
            "shift_ns": 0,
            "candidate_start_deltas_ns": sorted(item[1] for item in candidates),
        }
    shift = int(statistics.median(item[1] for item in stable))
    residuals = [abs(item[1] - shift) for item in stable]
    details = {
        "valid": True,
        "method": "median start delta of same-TID waits >=4 ms with duration delta <=2 ms",
        "matched_pairs": len(candidates),
        "stable_pairs": len(stable),
        "shift_ns": shift,
        "residual_p50_ns": int(statistics.median(residuals)) if residuals else None,
        "residual_max_ns": max(residuals) if residuals else None,
        "examples": [
            {
                "notify_start_ns": item[3]["start_mono_ns"],
                "notify_wall_ms": item[3]["wall_ns"] / 1e6,
                "nsys_gap_start_before_shift_ns": item[4]["start_raw_ns"],
                "nsys_gap_ms": item[4]["duration_ns"] / 1e6,
                "start_delta_ns": item[1],
                "duration_delta_ns": item[2],
            }
            for item in stable[:5]
        ],
    }
    return shift, details


def shift_segments(segments, shift_ns):
    for segment in segments:
        segment["start_raw_ns"] += shift_ns
        segment["end_raw_ns"] += shift_ns


def validate_timer_endpoint_alignment(
        diagnostics, running_segments, timer_tid, shift_ns=0,
        tolerance_ns=500_000, timer_phase_points=None):
    """Check that same-thread timestamps land on Nsight running segments.

    Diagnostic start/end timestamps are captured while the TimingWheel thread is
    executing. A clock mapping that places most endpoints off CPU is unsuitable
    for per-event correlation even if its wall-clock anchors look precise.
    """
    starts = [row["start_raw_ns"] + shift_ns for row in running_segments]
    ends = [row["end_raw_ns"] + shift_ns for row in running_segments]

    if not starts:
        return {
            "valid": False,
            "method": "same-TID timer points inside Nsight running segments",
            "tolerance_ns": tolerance_ns,
            "diagnostic_rows": 0,
            "timer_phase_points": 0,
            "endpoint_samples": 0,
            "start_matches": 0,
            "end_matches": 0,
            "both_matches": 0,
            "timer_phase_matches": 0,
            "start_match_ratio": 0.0,
            "end_match_ratio": 0.0,
            "both_match_ratio": 0.0,
            "timer_phase_match_ratio": 0.0,
            "shift_ns": shift_ns,
        }

    coverage_start = min(starts) - tolerance_ns
    coverage_end = max(ends) + tolerance_ns
    rows = [
        row for row in diagnostics
        if row["tid"] == timer_tid
        and coverage_start <= row["start_mono_ns"]
        and row["end_mono_ns"] <= coverage_end
    ]
    phase_points = [
        point for point in (timer_phase_points or [])
        if coverage_start <= point <= coverage_end
    ]

    def point_matches(point_ns):
        index = bisect.bisect_right(starts, point_ns + tolerance_ns) - 1
        while index >= 0 and starts[index] <= point_ns + tolerance_ns:
            if ends[index] >= point_ns - tolerance_ns:
                return True
            if ends[index] < point_ns - tolerance_ns:
                break
            index -= 1
        return False

    start_matches = sum(point_matches(row["start_mono_ns"]) for row in rows)
    end_matches = sum(point_matches(row["end_mono_ns"]) for row in rows)
    both_matches = sum(
        point_matches(row["start_mono_ns"])
        and point_matches(row["end_mono_ns"])
        for row in rows
    )
    count = len(rows)
    start_ratio = start_matches / count if count else 0.0
    end_ratio = end_matches / count if count else 0.0
    both_ratio = both_matches / count if count else 0.0
    phase_matches = sum(point_matches(point) for point in phase_points)
    phase_count = len(phase_points)
    phase_ratio = phase_matches / phase_count if phase_count else 0.0

    # Prefer the unconditional due points.  Fall back to thresholded diagnostic
    # intervals for old captures that predate cyber_timer_due logging.  When at
    # least ten diagnostic intervals are present, require those endpoints to
    # agree as an additional guard instead of hiding a contradictory signal.
    if phase_count:
        enough_samples = phase_count >= 10
        primary_ratio_ok = phase_ratio >= 0.80
    else:
        enough_samples = count >= 10
        primary_ratio_ok = (
            start_ratio >= 0.80
            and end_ratio >= 0.80
            and both_ratio >= 0.70
        )
    diagnostics_ok = count < 10 or (
        start_ratio >= 0.80
        and end_ratio >= 0.80
        and both_ratio >= 0.70
    )
    return {
        "valid": bool(enough_samples and primary_ratio_ok and diagnostics_ok),
        "method": (
            "same-TID timer due points and diagnostic endpoints inside "
            "Nsight running segments"
        ),
        "tolerance_ns": tolerance_ns,
        "diagnostic_rows": count,
        "timer_phase_points": phase_count,
        "endpoint_samples": phase_count + 2 * count,
        "start_matches": start_matches,
        "end_matches": end_matches,
        "both_matches": both_matches,
        "timer_phase_matches": phase_matches,
        "start_match_ratio": start_ratio,
        "end_match_ratio": end_ratio,
        "both_match_ratio": both_ratio,
        "timer_phase_match_ratio": phase_ratio,
        "shift_ns": shift_ns,
    }


def thread_names(connection):
    names = {}
    for global_tid, value in connection.execute(
        """
        SELECT ThreadNames.globalTid, StringIds.value
        FROM ThreadNames JOIN StringIds ON ThreadNames.nameId = StringIds.id
        """
    ):
        names[int(global_tid)] = value
    return names


def occupant_summary(connection, mapper, names, segment, relative_shift_ns=0):
    cpu = segment["cpu_out"]
    start_relative = segment["start_relative_ns"]
    end_relative = segment["end_relative_ns"]
    padding = 5_000_000
    rows = connection.execute(
        """
        SELECT start, isSchedIn, globalTid
        FROM SCHED_EVENTS
        WHERE cpu = ? AND start BETWEEN ? AND ?
        ORDER BY start, isSchedIn
        """,
        (cpu, max(0, start_relative - padding), end_relative + padding),
    ).fetchall()
    active = {}
    totals = Counter()
    for relative_ns, is_in, global_tid in rows:
        global_tid = int(global_tid)
        raw_ns = mapper.relative_to_raw(relative_ns) + relative_shift_ns
        if int(is_in) == 1:
            active[global_tid] = raw_ns
        else:
            begin = active.pop(global_tid, None)
            if begin is None:
                continue
            overlap = max(0, min(raw_ns, segment["end_raw_ns"]) - max(begin, segment["start_raw_ns"]))
            if overlap:
                totals[global_tid] += overlap
    result = []
    for global_tid, duration_ns in totals.most_common(5):
        result.append({
            "global_tid": global_tid,
            "tid": global_tid & TID_MASK,
            "name": names.get(global_tid, ""),
            "duration_ms": duration_ns / 1e6,
        })
    return result


def first_timestamp(phases, name):
    values = phases.get(name)
    return values[0] if values else None


def overlap_ns(left_start, left_end, right_start, right_end):
    return max(0, min(left_end, right_end) - max(left_start, right_start))


def select_timer_state_for_interval(episodes, start_ns, end_ns):
    """Select scheduler evidence for one exact application interval.

    An anomaly window may contain the tail of the current firing as well as
    the source interval from the previous firing.  Selecting the longest
    episode in that broad window can therefore attach a current-frame Notify
    wait to a preceding Rate::Sleep() overshoot.  Match against the exact
    application interval and rank by overlap first, then boundary proximity.
    """
    if start_ns is None or end_ns is None or end_ns <= start_ns:
        return [], None, 0
    matches = []
    for row in episodes:
        if row["in_raw_ns"] is None:
            continue
        overlap = overlap_ns(
            start_ns, end_ns, row["out_raw_ns"], row["in_raw_ns"]
        )
        if overlap <= 0:
            continue
        boundary_error = (
            abs(row["out_raw_ns"] - start_ns)
            + abs(row["in_raw_ns"] - end_ns)
        )
        matches.append((overlap, boundary_error, row))
    if not matches:
        return [], None, 0
    overlap, _, selected = max(
        matches,
        key=lambda item: (item[0], -item[1], -item[2]["duration_ns"]),
    )
    return [item[2] for item in matches], selected, overlap


def timer_state_payload(prefix, episodes, selected, overlap):
    """Return namespaced scheduler fields without conflating trace stages."""
    waker_comm = None
    waker_pid = None
    waker_tid = None
    if selected is not None:
        waker_comm = (
            selected["waking_waker_comm"] or selected["wakeup_waker_comm"]
        )
        waker_pid = (
            selected["waking_waker_pid"] or selected["wakeup_waker_pid"]
        )
        waker_tid = (
            selected["waking_waker_tid"] or selected["wakeup_waker_tid"]
        )
    return {
        prefix + "_episode_count": len(episodes),
        prefix + "_overlap_ms": overlap / 1e6 if selected else None,
        prefix + "_duration_ms": (
            selected["duration_ns"] / 1e6 if selected else None
        ),
        prefix + "_prev_state": selected["prev_state"] if selected else None,
        prefix + "_syscall": selected["syscall_name"] if selected else None,
        prefix + "_futex_command": (
            selected["futex_command"] if selected else None
        ),
        prefix + "_futex_uaddr": selected["futex_uaddr"] if selected else None,
        prefix + "_waker_comm": waker_comm,
        prefix + "_waker_pid": waker_pid,
        prefix + "_waker_tid": waker_tid,
        prefix + "_sleep_to_waking_ms": (
            selected["sleep_to_waking_ns"] / 1e6
            if selected and selected["sleep_to_waking_ns"] is not None
            else None
        ),
        prefix + "_runnable_to_in_ms": (
            selected["runnable_to_in_ns"] / 1e6
            if selected and selected["runnable_to_in_ns"] is not None
            else None
        ),
        prefix + "_cpu_out": selected["cpu_out"] if selected else None,
        prefix + "_cpu_in": selected["cpu_in"] if selected else None,
        prefix + "_waking_target_cpu": (
            selected["waking_target_cpu"] if selected else None
        ),
        prefix + "_switch_to_comm": (
            selected["switch_to_comm"] if selected else None
        ),
        prefix + "_resume_from_comm": (
            selected["resume_from_comm"] if selected else None
        ),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace-dir", required=True)
    parser.add_argument("--nsys-dir", required=True)
    parser.add_argument("--period-threshold-ms", type=float, default=14.0)
    parser.add_argument("--top", type=int, default=20)
    args = parser.parse_args()

    trace_dir = Path(args.trace_dir).resolve()
    nsys_dir = Path(args.nsys_dir).resolve()
    manifest = {}
    with open(nsys_dir / "capture_manifest.txt", "r", encoding="utf-8") as stream:
        for line in stream:
            if "=" in line:
                key, value = line.rstrip().split("=", 1)
                manifest[key] = value
    control_pid = int(manifest["control_pid"])
    timer_tid = int(manifest["timer_tid"])
    event_path = trace_dir / "events" / "control.{}.csv".format(control_pid)
    if not event_path.exists():
        raise RuntimeError("missing Control event file: {}".format(event_path))

    phase_counts, phase_by_trace, proc_enters, trace_min, trace_max = load_control_events(event_path)
    timer_due_points = load_timer_phase_points(event_path, timer_tid)
    diagnostics = load_diagnostics(
        sorted((trace_dir / "control_timer_diagnostics").glob("*.csv")), control_pid
    )[0]
    health = load_health(sorted((trace_dir / "trace_health").glob("*.csv")))

    connection = sqlite3.connect(
        "file:{}?mode=ro".format((nsys_dir / "context_switch_only.sqlite").resolve()),
        uri=True,
    )
    clock_samples = []
    samples_path = nsys_dir / "clock_samples.jsonl"
    if samples_path.exists():
        with open(samples_path, "r", encoding="utf-8") as stream:
            clock_samples = [json.loads(line) for line in stream if line.strip()]
    mapper = ClockMapper(
        connection,
        read_json(nsys_dir / "clock_before.json"),
        read_json(nsys_dir / "clock_after.json"),
        clock_samples,
        nsys_dir / "clock_sync_samples.jsonl",
    )
    sched_events, running_segments, off_cpu_segments = load_timer_segments(
        connection, mapper, timer_tid
    )
    if mapper.has_direct_sync():
        candidate_shift_ns = 0
        relative_calibration = {
            "valid": False,
            "method": "disabled: direct NVTX clock synchronization",
            "matched_pairs": 0,
            "stable_pairs": 0,
            "shift_ns": 0,
        }
    else:
        candidate_shift_ns, relative_calibration = calibrate_timer_clock(
            diagnostics, off_cpu_segments, timer_tid
        )
    endpoint_candidates = [
        validate_timer_endpoint_alignment(
            diagnostics, running_segments, timer_tid, shift_ns=0,
            timer_phase_points=timer_due_points,
        )
    ]
    if (
        not mapper.has_direct_sync()
        and relative_calibration.get("valid")
        and candidate_shift_ns != 0
    ):
        endpoint_candidates.append(validate_timer_endpoint_alignment(
            diagnostics, running_segments, timer_tid,
            shift_ns=candidate_shift_ns,
            timer_phase_points=timer_due_points,
        ))
    endpoint_alignment = max(
        endpoint_candidates,
        key=lambda row: (
            row["valid"], row["both_match_ratio"],
            row["start_match_ratio"] + row["end_match_ratio"],
        ),
    )
    relative_shift_ns = endpoint_alignment["shift_ns"] if endpoint_alignment["valid"] else 0
    relative_calibration["accepted"] = bool(
        relative_calibration.get("valid") and endpoint_alignment["valid"]
    )
    relative_calibration["selected_shift_ns"] = relative_shift_ns
    shift_segments(running_segments, relative_shift_ns)
    shift_segments(off_cpu_segments, relative_shift_ns)
    names = thread_names(connection)
    analysis_duration_ns = int(connection.execute(
        "SELECT duration FROM ANALYSIS_DETAILS LIMIT 1"
    ).fetchone()[0])
    nsys_start_raw = mapper.relative_to_raw(0) + relative_shift_ns
    nsys_end_raw = mapper.relative_to_raw(analysis_duration_ns) + relative_shift_ns
    nsys_quality = read_json(nsys_dir / "nsys_quality.json")
    timer_state_quality_path = nsys_dir / "timer_state_quality.json"
    timer_state_quality = (
        read_json(timer_state_quality_path)
        if timer_state_quality_path.exists() else None
    )
    timer_state_episodes = load_timer_state_episodes(
        nsys_dir / "timer_state_episodes.csv"
    )
    cross_source_alignment_valid = bool(
        nsys_quality.get("quality_pass", False)
        and nsys_quality.get("checks", {}).get("clock_mapping_ok")
        and endpoint_alignment.get("valid")
    )

    proc_exit_by_trace = {
        trace_id: first_timestamp(phases, "proc_exit")
        for trace_id, phases in phase_by_trace.items()
    }
    anomalies = []
    all_periods_ms = []
    linked_periods_ms = []
    full_anomaly_count = 0
    for index in range(1, len(proc_enters)):
        previous_enter, previous_trace = proc_enters[index - 1]
        current_enter, current_trace = proc_enters[index]
        period_ns = current_enter - previous_enter
        period_ms = period_ns / 1e6
        all_periods_ms.append(period_ms)
        if period_ms > args.period_threshold_ms:
            full_anomaly_count += 1
        in_linked_window = nsys_start_raw <= previous_enter and current_enter <= nsys_end_raw
        if in_linked_window:
            linked_periods_ms.append(period_ms)
        if period_ms <= args.period_threshold_ms or not in_linked_window:
            continue

        previous_phases = phase_by_trace.get(previous_trace, {})
        current_phases = phase_by_trace.get(current_trace, {})
        previous_enqueue_enter = first_timestamp(previous_phases, "cyber_timer_async_enqueue_enter")
        previous_enqueue_exit = first_timestamp(previous_phases, "cyber_timer_async_enqueue_exit")
        current_queue_enqueue_exit = first_timestamp(
            current_phases, "cyber_taskmanager_queue_enqueue_exit"
        )
        current_callback_enter = first_timestamp(
            current_phases, "cyber_timer_callback_enter"
        )
        current_due = first_timestamp(current_phases, "cyber_timer_due")
        previous_due = first_timestamp(previous_phases, "cyber_timer_due")
        current_exit = proc_exit_by_trace.get(current_trace)

        slow_notify = [
            row for row in diagnostics
            if row["phase"] == "cyber_taskmanager_notify_task_slow"
            and row["trace_id"] == previous_trace
            and overlap_ns(previous_enter, current_enter, row["start_mono_ns"], row["end_mono_ns"])
        ]
        rate_rows = [
            row for row in diagnostics
            if row["phase"] == "cyber_timingwheel_rate_overrun"
            and row["tid"] == timer_tid
            and overlap_ns(previous_enter, current_enter, row["start_mono_ns"], row["end_mono_ns"])
        ]
        sleep_overshoot_rows = [
            row for row in diagnostics
            if row["phase"] == "cyber_timingwheel_rate_sleep_overshoot"
            and row["tid"] == timer_tid
            and overlap_ns(
                previous_enter, current_enter,
                row["start_mono_ns"], row["end_mono_ns"],
            )
        ]
        tick_slow_rows = [
            row for row in diagnostics
            if row["phase"] == "cyber_timingwheel_tick_slow"
            and row["tid"] == timer_tid
            and overlap_ns(
                previous_enter, current_enter,
                row["start_mono_ns"], row["end_mono_ns"],
            )
        ]
        advance_slow_rows = [
            row for row in diagnostics
            if row["phase"] == "cyber_timingwheel_advance_slow"
            and row["tid"] == timer_tid
            and overlap_ns(
                previous_enter, current_enter,
                row["start_mono_ns"], row["end_mono_ns"],
            )
        ]
        max_sleep_overshoot = max(
            sleep_overshoot_rows,
            key=lambda row: row["overrun_ns"],
            default=None,
        )
        max_tick_slow = max(
            tick_slow_rows, key=lambda row: row["wall_ns"], default=None
        )
        max_advance_slow = max(
            advance_slow_rows, key=lambda row: row["wall_ns"], default=None
        )
        max_notify = max(
            slow_notify, key=lambda row: row["wall_ns"], default=None
        )
        gaps = []
        if cross_source_alignment_valid:
            gaps = [
                segment for segment in off_cpu_segments
                if overlap_ns(previous_enter, current_enter, segment["start_raw_ns"], segment["end_raw_ns"])
            ]
        state_episodes = [
            row for row in timer_state_episodes
            if row["in_raw_ns"] is not None
            and overlap_ns(
                previous_enter, current_enter,
                row["out_raw_ns"], row["in_raw_ns"],
            )
        ]
        max_state_episode = max(
            state_episodes,
            key=lambda row: row["duration_ns"],
            default=None,
        )
        notify_state_episodes, notify_state_episode, notify_state_overlap = (
            select_timer_state_for_interval(
                timer_state_episodes,
                max_notify["start_mono_ns"] if max_notify else None,
                max_notify["end_mono_ns"] if max_notify else None,
            )
        )
        sleep_state_episodes, sleep_state_episode, sleep_state_overlap = (
            select_timer_state_for_interval(
                timer_state_episodes,
                max_sleep_overshoot["start_mono_ns"]
                if max_sleep_overshoot else None,
                max_sleep_overshoot["end_mono_ns"]
                if max_sleep_overshoot else None,
            )
        )
        max_gap = max(gaps, key=lambda item: item["duration_ns"]) if gaps else None
        item = {
            "previous_trace_id": previous_trace,
            "current_trace_id": current_trace,
            "previous_proc_enter_ns": previous_enter,
            "current_proc_enter_ns": current_enter,
            "period_ms": period_ms,
            "current_callback_ms": ((current_exit - current_enter) / 1e6) if current_exit else None,
            "current_due_to_proc_enter_ms": (
                (current_enter - current_due) / 1e6 if current_due else None
            ),
            "current_due_to_callback_enter_ms": (
                (current_callback_enter - current_due) / 1e6
                if current_due and current_callback_enter else None
            ),
            "current_queue_to_callback_enter_ms": (
                (current_callback_enter - current_queue_enqueue_exit) / 1e6
                if current_queue_enqueue_exit and current_callback_enter else None
            ),
            "due_period_ms": ((current_due - previous_due) / 1e6) if current_due and previous_due else None,
            "previous_enqueue_wall_ms": ((previous_enqueue_exit - previous_enqueue_enter) / 1e6)
                if previous_enqueue_enter and previous_enqueue_exit else None,
            "previous_enqueue_tail_after_proc_enter_ms": max(0, previous_enqueue_exit - previous_enter) / 1e6
                if previous_enqueue_exit else None,
            "slow_notify_count": len(slow_notify),
            "max_notify_wall_ms": (max_notify["wall_ns"] / 1e6) if max_notify else None,
            "max_notify_start_ns": max_notify["start_mono_ns"] if max_notify else None,
            "max_notify_end_ns": max_notify["end_mono_ns"] if max_notify else None,
            "max_notify_event_id": max_notify["event_id"] if max_notify else None,
            "max_notify_thread_cpu_ms": (max_notify["thread_cpu_ns"] / 1e6) if max_notify else None,
            "max_notify_mutex_lock_ms": (max_notify["mutex_lock_wall_ns"] / 1e6) if max_notify else None,
            "max_notify_cv_ms": (max_notify["cv_notify_ns"] / 1e6) if max_notify else None,
            "max_notify_voluntary_cs": max_notify["voluntary_context_switches"] if max_notify else None,
            "max_notify_involuntary_cs": max_notify["involuntary_context_switches"] if max_notify else None,
            "max_notify_cpu_start": max_notify["cpu_start"] if max_notify else None,
            "max_notify_cpu_end": max_notify["cpu_end"] if max_notify else None,
            "rate_overrun_count": len(rate_rows),
            "max_rate_overrun_ms": max((row["overrun_ns"] for row in rate_rows), default=0) / 1e6,
            "rate_rebased": any(row["rate_rebased"] for row in rate_rows),
            "rate_sleep_overshoot_count": len(sleep_overshoot_rows),
            "max_rate_sleep_wall_ms": (
                max_sleep_overshoot["wall_ns"] / 1e6
                if max_sleep_overshoot else None
            ),
            "max_rate_sleep_requested_ms": (
                (max_sleep_overshoot["wall_ns"] - max_sleep_overshoot["overrun_ns"]) / 1e6
                if max_sleep_overshoot else None
            ),
            "max_rate_sleep_overshoot_ms": (
                max_sleep_overshoot["overrun_ns"] / 1e6
                if max_sleep_overshoot else None
            ),
            "max_rate_sleep_start_ns": (
                max_sleep_overshoot["start_mono_ns"]
                if max_sleep_overshoot else None
            ),
            "max_rate_sleep_end_ns": (
                max_sleep_overshoot["end_mono_ns"]
                if max_sleep_overshoot else None
            ),
            "timingwheel_tick_slow_count": len(tick_slow_rows),
            "max_timingwheel_tick_ms": (
                max_tick_slow["wall_ns"] / 1e6 if max_tick_slow else None
            ),
            "timingwheel_advance_slow_count": len(advance_slow_rows),
            "max_timingwheel_advance_ms": (
                max_advance_slow["wall_ns"] / 1e6
                if max_advance_slow else None
            ),
            "timer_offcpu_gap_count": len(gaps),
            "max_timer_offcpu_ms": (max_gap["duration_ns"] / 1e6) if max_gap else None,
            "max_timer_offcpu_start_ns": max_gap["start_raw_ns"] if max_gap else None,
            "max_timer_offcpu_end_ns": max_gap["end_raw_ns"] if max_gap else None,
            "max_timer_offcpu_cpu_out": max_gap["cpu_out"] if max_gap else None,
            "max_timer_offcpu_cpu_in": max_gap["cpu_in"] if max_gap else None,
            "timer_state_episode_count": len(state_episodes),
            "max_timer_state_scope": "proc_enter_interval",
            "max_timer_state_duration_ms": (
                max_state_episode["duration_ns"] / 1e6
                if max_state_episode else None
            ),
            "max_timer_state_prev_state": (
                max_state_episode["prev_state"] if max_state_episode else None
            ),
            "max_timer_state_syscall": (
                max_state_episode["syscall_name"] if max_state_episode else None
            ),
            "max_timer_state_futex_command": (
                max_state_episode["futex_command"] if max_state_episode else None
            ),
            "max_timer_state_futex_uaddr": (
                max_state_episode["futex_uaddr"] if max_state_episode else None
            ),
            "max_timer_state_waker_comm": (
                (max_state_episode["waking_waker_comm"]
                 or max_state_episode["wakeup_waker_comm"])
                if max_state_episode else None
            ),
            "max_timer_state_waker_pid": (
                (max_state_episode["waking_waker_pid"]
                 or max_state_episode["wakeup_waker_pid"])
                if max_state_episode else None
            ),
            "max_timer_state_waker_tid": (
                (max_state_episode["waking_waker_tid"]
                 or max_state_episode["wakeup_waker_tid"])
                if max_state_episode else None
            ),
            "max_timer_state_sleep_to_waking_ms": (
                max_state_episode["sleep_to_waking_ns"] / 1e6
                if max_state_episode
                and max_state_episode["sleep_to_waking_ns"] is not None
                else None
            ),
            "max_timer_state_runnable_to_in_ms": (
                max_state_episode["runnable_to_in_ns"] / 1e6
                if max_state_episode
                and max_state_episode["runnable_to_in_ns"] is not None
                else None
            ),
            "max_timer_state_switch_to_comm": (
                max_state_episode["switch_to_comm"] if max_state_episode else None
            ),
            "max_timer_state_resume_from_comm": (
                max_state_episode["resume_from_comm"] if max_state_episode else None
            ),
        }
        item.update(timer_state_payload(
            "notify_timer_state", notify_state_episodes,
            notify_state_episode, notify_state_overlap,
        ))
        item.update(timer_state_payload(
            "rate_sleep_timer_state", sleep_state_episodes,
            sleep_state_episode, sleep_state_overlap,
        ))
        timingwheel_stage_evidence = []
        if tick_slow_rows:
            timingwheel_stage_evidence.append("tick")
        if slow_notify:
            timingwheel_stage_evidence.append("notify")
        if sleep_overshoot_rows:
            timingwheel_stage_evidence.append("rate_sleep_late_return")
        if advance_slow_rows:
            timingwheel_stage_evidence.append("index_or_cascade")
        if rate_rows:
            timingwheel_stage_evidence.append("rate_overrun_outcome")
        item["timingwheel_stage_evidence"] = (
            "|".join(timingwheel_stage_evidence)
            if timingwheel_stage_evidence else "unclassified"
        )
        item["max_timer_offcpu_occupants"] = []
        item["_max_gap"] = max_gap
        anomalies.append(item)

    anomalies.sort(key=lambda item: item["period_ms"], reverse=True)
    # Occupant reconstruction queries the full CPU schedule table. Limit that
    # expensive work to the reported top anomalies instead of every tail.
    for item in anomalies[: args.top]:
        if item["_max_gap"] is not None:
            item["max_timer_offcpu_occupants"] = occupant_summary(
                connection, mapper, names, item["_max_gap"], relative_shift_ns
            )
    for item in anomalies:
        item.pop("_max_gap", None)
    output_dir = trace_dir / "analysis" / "linked_control"
    output_dir.mkdir(parents=True, exist_ok=True)
    with open(output_dir / "control_period_anomalies.json", "w", encoding="utf-8") as stream:
        json.dump(anomalies, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    csv_fields = [key for key in anomalies[0].keys() if key != "max_timer_offcpu_occupants"] if anomalies else []
    with open(output_dir / "control_period_anomalies.csv", "w", encoding="utf-8", newline="") as stream:
        if csv_fields:
            writer = csv.DictWriter(stream, fieldnames=csv_fields)
            writer.writeheader()
            for row in anomalies:
                writer.writerow({key: row[key] for key in csv_fields})

    slow_rows = [row for row in diagnostics if row["phase"] == "cyber_taskmanager_notify_task_slow"]
    rate_rows = [row for row in diagnostics if row["phase"] == "cyber_timingwheel_rate_overrun" and row["tid"] == timer_tid]
    sleep_overshoot_rows = [
        row for row in diagnostics
        if row["phase"] == "cyber_timingwheel_rate_sleep_overshoot"
        and row["tid"] == timer_tid
    ]
    tick_slow_rows = [
        row for row in diagnostics
        if row["phase"] == "cyber_timingwheel_tick_slow"
        and row["tid"] == timer_tid
    ]
    advance_slow_rows = [
        row for row in diagnostics
        if row["phase"] == "cyber_timingwheel_advance_slow"
        and row["tid"] == timer_tid
    ]
    quality = {
        "health_pass": all(
            row["overflow_records"] == 0
            and row["allocation_failures"] == 0
            and row["truncated_records"] == 0
            and row["io_errors"] == 0
            for row in health
        ),
        "writer_count": len(health),
        "control_writer": next((row for row in health if row["pid"] == control_pid), None),
        "trace_start_raw_ns": trace_min,
        "trace_end_raw_ns": trace_max,
        "trace_duration_s": (trace_max - trace_min) / 1e9,
        "nsys_start_raw_ns": nsys_start_raw,
        "nsys_end_raw_ns": nsys_end_raw,
        "nsys_duration_s": (nsys_end_raw - nsys_start_raw) / 1e9,
        "overlap_start_raw_ns": max(trace_min, nsys_start_raw),
        "overlap_end_raw_ns": min(trace_max, nsys_end_raw),
        "clock_mapping": mapper.describe(),
        "relative_timer_calibration": relative_calibration,
        "timer_endpoint_alignment": endpoint_alignment,
        "cross_source_alignment_valid": cross_source_alignment_valid,
        "nsys_quality_pass": nsys_quality.get("quality_pass", False),
        "scheduler_snapshot_ok": nsys_quality.get("checks", {}).get(
            "scheduler_snapshot_ok"
        ),
        "timer_sched_events": len(sched_events),
        "timer_running_segments": len(running_segments),
        "timer_offcpu_segments": len(off_cpu_segments),
        "timer_offcpu_p50_ms": percentile([row["duration_ns"] / 1e6 for row in off_cpu_segments], 0.50),
        "timer_offcpu_p99_ms": percentile([row["duration_ns"] / 1e6 for row in off_cpu_segments], 0.99),
        "timer_offcpu_max_ms": max((row["duration_ns"] / 1e6 for row in off_cpu_segments), default=None),
        "target_perf_quality_pass": (
            timer_state_quality.get("quality_pass")
            if timer_state_quality else None
        ),
        "target_perf_clock": (
            timer_state_quality.get("clock")
            if timer_state_quality else None
        ),
        "target_perf_episode_count": len(timer_state_episodes),
    }
    summary = {
        "run_id": manifest.get("created_at", ""),
        "control_pid": control_pid,
        "timer_tid": timer_tid,
        "quality": quality,
        "static_scheduling": nsys_quality.get("static_scheduling"),
        "control_event_rows": sum(phase_counts.values()),
        "phase_counts": dict(sorted(phase_counts.items())),
        "proc_enter_count": len(proc_enters),
        "period_stats_ms": {
            "p50": percentile(all_periods_ms, 0.50),
            "p95": percentile(all_periods_ms, 0.95),
            "p99": percentile(all_periods_ms, 0.99),
            "max": max(all_periods_ms) if all_periods_ms else None,
        },
        "linked_period_stats_ms": {
            "p50": percentile(linked_periods_ms, 0.50),
            "p95": percentile(linked_periods_ms, 0.95),
            "p99": percentile(linked_periods_ms, 0.99),
            "max": max(linked_periods_ms) if linked_periods_ms else None,
        },
        "linked_anomaly_threshold_ms": args.period_threshold_ms,
        "full_trace_anomaly_count": full_anomaly_count,
        "linked_anomaly_count": len(anomalies),
        "linked_anomaly_patterns": {
            "due_period_matches_within_0_5ms": sum(
                row["due_period_ms"] is not None
                and abs(row["due_period_ms"] - row["period_ms"]) <= 0.5
                for row in anomalies
            ),
            "previous_enqueue_ge_4ms": sum(
                row["previous_enqueue_wall_ms"] is not None
                and row["previous_enqueue_wall_ms"] >= 4.0
                for row in anomalies
            ),
            "previous_slow_notify_present": sum(row["slow_notify_count"] > 0 for row in anomalies),
            "slow_notify_cpu_below_5pct_wall": sum(
                row["max_notify_wall_ms"] is not None
                and row["max_notify_wall_ms"] > 0
                and row["max_notify_thread_cpu_ms"] / row["max_notify_wall_ms"] < 0.05
                for row in anomalies
            ),
            "slow_notify_with_voluntary_switch": sum(
                (row["max_notify_voluntary_cs"] or 0) > 0 for row in anomalies
            ),
            "rate_overrun_present": sum(row["rate_overrun_count"] > 0 for row in anomalies),
            "rate_rebased": sum(row["rate_rebased"] for row in anomalies),
            "rate_sleep_overshoot_present": sum(
                row["rate_sleep_overshoot_count"] > 0 for row in anomalies
            ),
            "timingwheel_tick_slow_present": sum(
                row["timingwheel_tick_slow_count"] > 0 for row in anomalies
            ),
            "timingwheel_advance_slow_present": sum(
                row["timingwheel_advance_slow_count"] > 0 for row in anomalies
            ),
            "current_callback_ge_10ms": sum(
                row["current_callback_ms"] is not None
                and row["current_callback_ms"] >= 10.0
                for row in anomalies
            ),
            "target_perf_state_present": sum(
                row["timer_state_episode_count"] > 0 for row in anomalies
            ),
            "notify_target_perf_state_present": sum(
                row["notify_timer_state_episode_count"] > 0
                for row in anomalies
            ),
            "rate_sleep_target_perf_state_present": sum(
                row["rate_sleep_timer_state_episode_count"] > 0
                for row in anomalies
            ),
            "current_queue_to_callback_ge_1ms": sum(
                row["current_queue_to_callback_enter_ms"] is not None
                and row["current_queue_to_callback_enter_ms"] >= 1.0
                for row in anomalies
            ),
        },
        "slow_notify_rows": len(slow_rows),
        "control_timer_rate_overrun_rows": len(rate_rows),
        "control_timer_rate_sleep_overshoot_rows": len(sleep_overshoot_rows),
        "control_timer_tick_slow_rows": len(tick_slow_rows),
        "control_timer_advance_slow_rows": len(advance_slow_rows),
        "long_wait_counts": {
            "notify_ge_4ms": sum(row["wall_ns"] >= 4_000_000 for row in slow_rows),
            "notify_ge_8ms": sum(row["wall_ns"] >= 8_000_000 for row in slow_rows),
            "timer_offcpu_ge_4ms": sum(row["duration_ns"] >= 4_000_000 for row in off_cpu_segments),
            "timer_offcpu_ge_8ms": sum(row["duration_ns"] >= 8_000_000 for row in off_cpu_segments),
        },
        "top_slow_notify": [
            {
                "trace_id": row["trace_id"],
                "start_ns": row["start_mono_ns"],
                "end_ns": row["end_mono_ns"],
                "wall_ms": row["wall_ns"] / 1e6,
                "thread_cpu_ms": row["thread_cpu_ns"] / 1e6,
                "voluntary_cs": row["voluntary_context_switches"],
                "involuntary_cs": row["involuntary_context_switches"],
            }
            for row in sorted(slow_rows, key=lambda item: item["wall_ns"], reverse=True)[:20]
        ],
        "top_timer_offcpu": [
            {
                "start_ns": row["start_raw_ns"],
                "end_ns": row["end_raw_ns"],
                "duration_ms": row["duration_ns"] / 1e6,
                "cpu_out": row["cpu_out"],
                "cpu_in": row["cpu_in"],
            }
            for row in sorted(off_cpu_segments, key=lambda item: item["duration_ns"], reverse=True)[:20]
        ],
        "top_anomalies": anomalies[: args.top],
        "outputs": {
            "json": str(output_dir / "control_period_anomalies.json"),
            "csv": str(output_dir / "control_period_anomalies.csv"),
        },
    }
    with open(output_dir / "summary.json", "w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
