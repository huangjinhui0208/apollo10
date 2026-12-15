#!/usr/bin/env python3

"""Quality gate for a context-switch-only Nsight Systems capture."""

import argparse
import json
import os
import re
import sqlite3
from pathlib import Path


GLOBAL_TID_MASK = (1 << 24) - 1
CLOCK_SYNC_PREFIX = "APOLLO_CLOCK_SYNC"


def percentile(values, quantile):
    if not values:
        return None
    ordered = sorted(values)
    index = int((len(ordered) - 1) * quantile)
    return ordered[index]


def load_json(path):
    with open(path, "r", encoding="utf-8") as stream:
        return json.load(stream)


def scheduler_snapshot_summary(path, control_pid, timer_tid):
    requested = bool(path)
    if not requested or not os.path.exists(path):
        return {
            "requested": requested,
            "present": False,
            "target_present": False,
            "path": str(Path(path).resolve()) if path else None,
        }
    snapshot = load_json(path)
    timer = snapshot.get("timer_thread")
    target_present = bool(
        snapshot.get("target_present")
        and timer
        and timer.get("pid") == control_pid
        and timer.get("tid") == timer_tid
    )
    timer_cgroups = []
    cgroup_configs = snapshot.get("cgroup_cpu_configs", {})
    for membership in (timer or {}).get("cgroups", []):
        key = "{}:{}:{}".format(
            membership.get("hierarchy", ""),
            ",".join(membership.get("controllers", [])),
            membership.get("path", ""),
        )
        timer_cgroups.append({
            **membership,
            "config": cgroup_configs.get(key),
        })
    return {
        "requested": True,
        "present": True,
        "target_present": target_present,
        "path": str(Path(path).resolve()),
        "bytes": os.path.getsize(path),
        "captured_at": snapshot.get("captured_at"),
        "capture_phase": snapshot.get("capture_phase"),
        "capture_monotonic_raw_ns": snapshot.get("capture_monotonic_raw_ns"),
        "collection_duration_ms": snapshot.get("collection_duration_ms"),
        "process_count": snapshot.get("process_count"),
        "thread_count": snapshot.get("thread_count"),
        "control_thread_count": snapshot.get("control_thread_count"),
        "timer_thread": timer,
        "timer_cgroups": timer_cgroups,
    }


def load_clock_samples(path):
    if not path or not os.path.exists(path):
        return []
    samples = []
    with open(path, "r", encoding="utf-8") as stream:
        for line in stream:
            if line.strip():
                samples.append(json.loads(line))
    return sorted(samples, key=lambda row: row["realtime_ns"])


def interpolate_offset(samples, realtime_ns):
    if realtime_ns <= samples[0]["realtime_ns"]:
        row = samples[0]
        return row["monotonic_raw_ns"] - row["realtime_ns"]
    if realtime_ns >= samples[-1]["realtime_ns"]:
        row = samples[-1]
        return row["monotonic_raw_ns"] - row["realtime_ns"]
    for left, right in zip(samples, samples[1:]):
        if left["realtime_ns"] <= realtime_ns <= right["realtime_ns"]:
            left_offset = left["monotonic_raw_ns"] - left["realtime_ns"]
            right_offset = right["monotonic_raw_ns"] - right["realtime_ns"]
            fraction = (
                (realtime_ns - left["realtime_ns"])
                / (right["realtime_ns"] - left["realtime_ns"])
            )
            return int(round(left_offset + fraction * (right_offset - left_offset)))
    raise RuntimeError("unable to interpolate clock sample")


def load_nvtx_clock_anchors(connection, samples_path):
    if not samples_path or not os.path.exists(samples_path):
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
                int(sample["raw_before_ns"]) + int(sample["raw_after_ns"])
            ) // 2,
            "sample_span_ns": int(sample["sample_span_ns"]),
        })
    return anchors


def affine_clock_fit(anchors):
    x_mean = sum(row["relative_ns"] for row in anchors) / len(anchors)
    y_mean = sum(row["raw_ns"] for row in anchors) / len(anchors)
    denominator = sum(
        (row["relative_ns"] - x_mean) ** 2 for row in anchors
    )
    if denominator <= 0:
        return 1.0, y_mean - x_mean, [0]
    slope = sum(
        (row["relative_ns"] - x_mean) * (row["raw_ns"] - y_mean)
        for row in anchors
    ) / denominator
    intercept = y_mean - slope * x_mean
    residuals = [
        abs(row["raw_ns"] - (intercept + slope * row["relative_ns"]))
        for row in anchors
    ]
    return slope, intercept, residuals


def clock_mapping(
    connection, before_path, after_path, samples_path=None,
    sync_samples_path=None,
):
    before = load_json(before_path)
    after = load_json(after_path)
    before_offset = before["monotonic_raw_ns"] - before["realtime_ns"]
    after_offset = after["monotonic_raw_ns"] - after["realtime_ns"]
    drift_ns = abs(after_offset - before_offset)
    sampling_span_ns = max(before["sample_span_ns"], after["sample_span_ns"])

    session_start = connection.execute(
        "SELECT utcEpochNs FROM TARGET_INFO_SESSION_START_TIME LIMIT 1"
    ).fetchone()[0]
    analysis_start = connection.execute(
        "SELECT startTime FROM ANALYSIS_DETAILS LIMIT 1"
    ).fetchone()[0]
    analysis_duration = connection.execute(
        "SELECT duration FROM ANALYSIS_DETAILS LIMIT 1"
    ).fetchone()[0]
    analysis_start_realtime_ns = session_start + analysis_start
    analysis_end_realtime_ns = analysis_start_realtime_ns + analysis_duration
    sync_anchors = load_nvtx_clock_anchors(connection, sync_samples_path)
    if len(sync_anchors) >= 2:
        slope, intercept, residuals = affine_clock_fit(sync_anchors)
        maximum_span = max(row["sample_span_ns"] for row in sync_anchors)
        maximum_residual = max(residuals)
        first_relative = sync_anchors[0]["relative_ns"]
        last_relative = sync_anchors[-1]["relative_ns"]
        coverage_ok = (
            first_relative <= 500_000_000
            and last_relative >= analysis_duration - 500_000_000
        )
        return {
            "method": "nvtx_direct_affine",
            "analysis_start_monotonic_raw_ns": int(round(intercept)),
            "realtime_to_raw_offset_ns": None,
            "offset_drift_ns": None,
            "max_anchor_sample_span_ns": maximum_span,
            "dense_sample_count": len(sync_anchors),
            "dense_coverage_ok": coverage_ok,
            "estimated_uncertainty_ns": int(
                maximum_span // 2 + maximum_residual
            ),
            "clock_slope_raw_per_nsys": slope,
            "clock_drift_ppm": (slope - 1.0) * 1e6,
            "affine_residual_p50_ns": percentile(residuals, 0.50),
            "affine_residual_p95_ns": percentile(residuals, 0.95),
            "affine_residual_max_ns": maximum_residual,
            "first_sync_relative_ns": first_relative,
            "last_sync_relative_ns": last_relative,
        }
    samples = load_clock_samples(samples_path)
    if len(samples) >= 2:
        offset = interpolate_offset(samples, analysis_start_realtime_ns)
        analysis_start_raw_ns = analysis_start_realtime_ns + offset
        offsets = [
            row["monotonic_raw_ns"] - row["realtime_ns"] for row in samples
        ]
        adjacent_changes = [
            abs(right - left) for left, right in zip(offsets, offsets[1:])
        ]
        max_series_span = max(row["sample_span_ns"] for row in samples)
        uncertainty_ns = max_series_span // 2 + max(adjacent_changes, default=0)
        method = "dense_piecewise_linear"
        dense_coverage_ok = (
            samples[0]["realtime_ns"] <= analysis_start_realtime_ns
            and samples[-1]["realtime_ns"] >= analysis_end_realtime_ns
        )
    else:
        offset = (before_offset + after_offset) // 2
        analysis_start_raw_ns = analysis_start_realtime_ns + offset
        uncertainty_ns = sampling_span_ns // 2 + drift_ns // 2
        method = "two_anchor_mean"
        dense_coverage_ok = True
    return {
        "method": method,
        "analysis_start_monotonic_raw_ns": analysis_start_raw_ns,
        "realtime_to_raw_offset_ns": offset,
        "offset_drift_ns": drift_ns,
        "max_anchor_sample_span_ns": sampling_span_ns,
        "dense_sample_count": len(samples),
        "dense_coverage_ok": dense_coverage_ok,
        "estimated_uncertainty_ns": uncertainty_ns,
    }


def analyze(args):
    database_path = Path(args.sqlite).resolve()
    connection = sqlite3.connect(str(database_path))
    tables = {
        row[0]
        for row in connection.execute(
            "SELECT name FROM sqlite_master WHERE type='table'"
        )
    }
    required = {
        "SCHED_EVENTS",
        "ANALYSIS_DETAILS",
        "TARGET_INFO_SESSION_START_TIME",
    }
    missing = sorted(required - tables)
    if missing:
        raise RuntimeError("missing Nsight tables: {}".format(", ".join(missing)))

    events = connection.execute(
        """
        SELECT start, isSchedIn, cpu
        FROM SCHED_EVENTS
        WHERE (globalTid & ?) = ?
        ORDER BY start
        """,
        (GLOBAL_TID_MASK, args.timer_tid),
    ).fetchall()
    all_stats = connection.execute(
        """
        SELECT COUNT(*), COUNT(DISTINCT cpu), COUNT(DISTINCT globalTid),
               MIN(start), MAX(start)
        FROM SCHED_EVENTS
        """
    ).fetchone()
    analysis_duration_ns = connection.execute(
        "SELECT duration FROM ANALYSIS_DETAILS LIMIT 1"
    ).fetchone()[0]

    sched_in = sum(1 for _, is_in, _ in events if is_in == 1)
    sched_out = sum(1 for _, is_in, _ in events if is_in == 0)
    running_ms = []
    off_cpu_ms = []
    migrations = 0
    non_alternating = 0
    previous = None
    for timestamp, is_in, cpu in events:
        if previous is not None:
            previous_timestamp, previous_is_in, previous_cpu = previous
            if previous_is_in == is_in:
                non_alternating += 1
            elif previous_is_in == 1:
                running_ms.append((timestamp - previous_timestamp) / 1e6)
            else:
                off_cpu_ms.append((timestamp - previous_timestamp) / 1e6)
                if previous_cpu != cpu:
                    migrations += 1
        previous = (timestamp, is_in, cpu)

    event_rate_hz = len(events) / (analysis_duration_ns / 1e9)
    off_cpu_p50_ms = percentile(off_cpu_ms, 0.50)
    mapping = clock_mapping(
        connection, args.clock_before, args.clock_after, args.clock_samples,
        args.clock_sync_samples,
    )
    target_present = len(events) > 0
    balanced = abs(sched_in - sched_out) <= 1
    alternating = non_alternating == 0
    duration_ok = (
        analysis_duration_ns >= args.expected_duration * 0.9e9
        and analysis_duration_ns <= args.expected_duration * 1.2e9
    )
    clock_ok = (
        mapping["estimated_uncertainty_ns"] <= args.max_clock_error_us * 1000
        and mapping["dense_coverage_ok"]
        and (
            not args.clock_sync_samples
            or mapping["method"] == "nvtx_direct_affine"
        )
    )
    rate_ok = args.min_timer_event_rate <= event_rate_hz <= args.max_timer_event_rate
    tick_period_ok = (
        off_cpu_p50_ms is not None
        and abs(off_cpu_p50_ms - args.expected_tick_ms)
        <= args.tick_tolerance_ms
    )
    static_scheduling = scheduler_snapshot_summary(
        args.sched_snapshot, args.control_pid or args.timer_tid,
        args.timer_tid,
    )
    scheduler_snapshot_ok = (
        not static_scheduling["requested"]
        or (
            static_scheduling["present"]
            and static_scheduling["target_present"]
        )
    )
    quality_pass = all(
        (
            target_present,
            balanced,
            alternating,
            duration_ok,
            clock_ok,
            rate_ok,
            tick_period_ok,
            scheduler_snapshot_ok,
        )
    )

    result = {
        "quality_pass": quality_pass,
        "timer_tid": args.timer_tid,
        "database": str(database_path),
        "database_bytes": os.path.getsize(database_path),
        "analysis_duration_ns": analysis_duration_ns,
        "all_sched_events": all_stats[0],
        "cpu_count": all_stats[1],
        "global_tid_count": all_stats[2],
        "timer_sched_events": len(events),
        "timer_sched_in": sched_in,
        "timer_sched_out": sched_out,
        "timer_event_rate_hz": event_rate_hz,
        "timer_cpu_count": len({cpu for _, _, cpu in events}),
        "timer_migrations": migrations,
        "non_alternating_events": non_alternating,
        "running_ms": {
            "p50": percentile(running_ms, 0.50),
            "p99": percentile(running_ms, 0.99),
            "max": max(running_ms) if running_ms else None,
        },
        "off_cpu_ms": {
            "p50": off_cpu_p50_ms,
            "p99": percentile(off_cpu_ms, 0.99),
            "max": max(off_cpu_ms) if off_cpu_ms else None,
        },
        "clock_mapping": mapping,
        "static_scheduling": static_scheduling,
        "checks": {
            "target_present": target_present,
            "balanced_sched_in_out": balanced,
            "alternating_sched_events": alternating,
            "duration_ok": duration_ok,
            "clock_mapping_ok": clock_ok,
            "direct_clock_sync_present": (
                mapping["method"] == "nvtx_direct_affine"
            ),
            "timer_event_rate_ok": rate_ok,
            "timer_tick_period_ok": tick_period_ok,
            "scheduler_snapshot_ok": scheduler_snapshot_ok,
        },
    }

    output_path = Path(args.output).resolve()
    with open(output_path, "w", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if quality_pass else 2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sqlite", required=True)
    parser.add_argument("--timer-tid", required=True, type=int)
    parser.add_argument("--control-pid", type=int)
    parser.add_argument("--clock-before", required=True)
    parser.add_argument("--clock-after", required=True)
    parser.add_argument("--clock-samples")
    parser.add_argument("--clock-sync-samples")
    parser.add_argument("--sched-snapshot")
    parser.add_argument("--expected-duration", type=float, default=5.0)
    parser.add_argument("--max-clock-error-us", type=float, default=500.0)
    # SCHED_EVENTS contains every schedule-in/out, not one fixed pair per tick.
    # Extra preemptions may legitimately raise the event rate under load, so
    # identify the 2 ms TimingWheel primarily by its median off-CPU interval.
    parser.add_argument("--min-timer-event-rate", type=float, default=500.0)
    parser.add_argument("--max-timer-event-rate", type=float, default=2500.0)
    parser.add_argument("--expected-tick-ms", type=float, default=2.0)
    parser.add_argument("--tick-tolerance-ms", type=float, default=0.6)
    parser.add_argument("--output", required=True)
    return analyze(parser.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
