#!/usr/bin/env python3

"""Reconstruct the Control Processor history before its final futex WAKE.

The input is the strong WAIT/WAKE correlation produced by
``analyze_control_futex_waker.py``.  For each matched Control-period anomaly,
this script finds the Processor's immediately preceding futex wait, bounds the
same-address wake calls that could have released it, and uses Nsight scheduler
events to locate the Processor's resume and final-WAKE running interval.

The analysis deliberately does not call an upstream same-address WAKE an exact
per-thread match unless a sched_waking event for that Processor was captured.
Current Control captures only provide that exact relation for the TimingWheel.
"""

import argparse
import csv
import importlib.util
import json
import sqlite3
from collections import Counter
from pathlib import Path


TID_MASK = (1 << 24) - 1
WAIT_COMMANDS = ("WAIT", "WAIT_BITSET")
WAKE_COMMANDS = ("WAKE", "WAKE_BITSET", "WAKE_OP")


def load_linked_module():
    path = Path(__file__).with_name("analyze_control_linked_run.py")
    spec = importlib.util.spec_from_file_location("control_linked", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_json(path):
    with open(path, "r", encoding="utf-8") as stream:
        return json.load(stream)


def read_manifest(path):
    values = {}
    with open(path, "r", encoding="utf-8") as stream:
        for line in stream:
            if "=" in line:
                key, value = line.rstrip().split("=", 1)
                values[key] = value
    return values


def percentile(values, quantile):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[int((len(ordered) - 1) * quantile)]


def table_exists(connection, name):
    return connection.execute(
        "SELECT 1 FROM sqlite_master WHERE type='table' AND name=?", (name,)
    ).fetchone() is not None


def row_dict(columns, row):
    return dict(zip(columns, row)) if row is not None else None


def find_preceding_wait(connection, match, lookback_ns=50_000_000):
    """Return the waker thread's last completed futex wait before final WAKE."""
    wake_enter = int(match["wake_enter_ns"])
    target_wait_out = int(match["wait_out_ns"])
    placeholders = ",".join("?" for _ in WAIT_COMMANDS)
    row = connection.execute(
        """
        SELECT enter_raw_ns, exit_raw_ns, cpu, pid, tid, uaddr, op_raw,
               command, private, realtime, result
        FROM futex
        WHERE tid = ? AND command IN ({})
          AND exit_raw_ns IS NOT NULL
          AND exit_raw_ns BETWEEN ? AND ?
        ORDER BY exit_raw_ns DESC LIMIT 1
        """.format(placeholders),
        (
            int(match["wake_tid"]), *WAIT_COMMANDS,
            target_wait_out - int(lookback_ns), wake_enter,
        ),
    ).fetchone()
    columns = (
        "enter_raw_ns", "exit_raw_ns", "cpu", "pid", "tid", "uaddr",
        "op_raw", "command", "private", "realtime", "result",
    )
    return row_dict(columns, row)


def load_upstream_wake_candidates(connection, uaddr, start_ns, end_ns):
    placeholders = ",".join("?" for _ in WAKE_COMMANDS)
    rows = connection.execute(
        """
        SELECT enter_raw_ns, exit_raw_ns, cpu, pid, tid, uaddr, op_raw,
               command, private, realtime, result
        FROM futex
        WHERE uaddr = ? AND command IN ({})
          AND result > 0
          AND enter_raw_ns BETWEEN ? AND ?
        ORDER BY enter_raw_ns
        """.format(placeholders),
        (uaddr, *WAKE_COMMANDS, int(start_ns), int(end_ns)),
    ).fetchall()
    columns = (
        "enter_raw_ns", "exit_raw_ns", "cpu", "pid", "tid", "uaddr",
        "op_raw", "command", "private", "realtime", "result",
    )
    return [row_dict(columns, row) for row in rows]


def build_thread_segments(events, mapper):
    converted = [
        {
            "relative_ns": int(relative_ns),
            "raw_ns": mapper.relative_to_raw(int(relative_ns)),
            "is_sched_in": bool(is_sched_in),
            "cpu": int(cpu),
            "global_tid": int(global_tid),
        }
        for relative_ns, is_sched_in, cpu, global_tid in events
    ]
    running = []
    off_cpu = []
    non_alternating = 0
    previous = None
    for current in converted:
        if previous is not None:
            if previous["is_sched_in"] == current["is_sched_in"]:
                non_alternating += 1
            else:
                segment = {
                    "start_raw_ns": previous["raw_ns"],
                    "end_raw_ns": current["raw_ns"],
                    "duration_ns": current["raw_ns"] - previous["raw_ns"],
                    "cpu_out": previous["cpu"],
                    "cpu_in": current["cpu"],
                }
                if previous["is_sched_in"]:
                    running.append(segment)
                else:
                    off_cpu.append(segment)
        previous = current
    status = "ok" if events and not non_alternating else (
        "non_alternating_events" if events else "thread_events_not_found"
    )
    return converted, running, off_cpu, status


def load_thread_segments(connection, mapper, pid, tid):
    process = connection.execute(
        "SELECT globalPid FROM PROCESSES WHERE pid = ? LIMIT 1", (int(pid),)
    ).fetchone()
    if process is None:
        return [], [], [], "process_not_found"
    global_pid = int(process[0])
    events = connection.execute(
        """
        SELECT start, isSchedIn, cpu, globalTid
        FROM SCHED_EVENTS
        WHERE (globalTid & ?) = ? AND (globalTid & ?) = ?
        ORDER BY start, isSchedIn
        """,
        (TID_MASK, int(tid), ~TID_MASK, global_pid),
    ).fetchall()
    return build_thread_segments(events, mapper)


def load_thread_segment_cache(connection, mapper, pid, tids):
    """Load all requested Control Processor histories with one SQLite scan."""
    tids = sorted({int(tid) for tid in tids})
    if not tids:
        return {}
    process = connection.execute(
        "SELECT globalPid FROM PROCESSES WHERE pid = ? LIMIT 1", (int(pid),)
    ).fetchone()
    if process is None:
        return {
            (int(pid), tid): ([], [], [], "process_not_found") for tid in tids
        }
    global_pid = int(process[0])
    placeholders = ",".join("?" for _ in tids)
    rows = connection.execute(
        """
        SELECT start, isSchedIn, cpu, globalTid
        FROM SCHED_EVENTS
        WHERE (globalTid & ?) = ?
          AND (globalTid & ?) IN ({})
        ORDER BY globalTid, start, isSchedIn
        """.format(placeholders),
        (~TID_MASK, global_pid, TID_MASK, *tids),
    ).fetchall()
    grouped = {tid: [] for tid in tids}
    for row in rows:
        grouped[int(row[3]) & TID_MASK].append(row)
    return {
        (int(pid), tid): build_thread_segments(grouped[tid], mapper)
        for tid in tids
    }


def find_containing_segment(segments, timestamp_ns, tolerance_ns=0):
    candidates = [
        row for row in segments
        if row["start_raw_ns"] - tolerance_ns
        <= timestamp_ns
        <= row["end_raw_ns"] + tolerance_ns
    ]
    if not candidates:
        return None
    return min(
        candidates,
        key=lambda row: min(
            abs(timestamp_ns - row["start_raw_ns"]),
            abs(timestamp_ns - row["end_raw_ns"]),
        ),
    )


def overlap_ns(start_a, end_a, start_b, end_b):
    return max(0, min(end_a, end_b) - max(start_a, start_b))


def analyze_match(
    match, stats, nsys, mapper, timer_tid, uncertainty_ns,
    thread_history_cache=None,
):
    result = {
        "previous_trace_id": match.get("previous_trace_id"),
        "current_trace_id": match.get("current_trace_id"),
        "period_ms": match.get("period_ms"),
        "notify_event_id": match.get("notify_event_id"),
        "notify_start_ns": match.get("notify_start_ns"),
        "notify_end_ns": match.get("notify_end_ns"),
        "notify_wall_ms": match.get("notify_wall_ms"),
        "enqueue_start_estimate_ns": match.get("enqueue_start_estimate_ns"),
        "timingwheel_wait_uaddr": match.get("wait_uaddr"),
        "timingwheel_wait_out_ns": match.get("wait_out_ns"),
        "timingwheel_wait_in_ns": match.get("wait_in_ns"),
        "timingwheel_wait_ms": match.get("wait_duration_ms"),
        "final_wake_enter_ns": match.get("wake_enter_ns"),
        "final_wake_exit_ns": match.get("wake_exit_ns"),
        "final_waker_pid": match.get("wake_pid"),
        "final_waker_tid": match.get("wake_tid"),
        "final_waker_cpu": match.get("wake_cpu"),
        "source_strong_match": bool(match.get("strong_match")),
        "history_quality_pass": False,
    }
    prior = find_preceding_wait(stats, match)
    result["preceding_wait_found"] = prior is not None
    if prior is None:
        result["history_status"] = "preceding_futex_wait_not_found"
        return result

    result.update({
        "processor_wait_enter_ns": prior["enter_raw_ns"],
        "processor_wait_exit_ns": prior["exit_raw_ns"],
        "processor_wait_ms": (
            prior["exit_raw_ns"] - prior["enter_raw_ns"]
        ) / 1e6,
        "processor_wait_uaddr": prior["uaddr"],
        "processor_wait_command": prior["command"],
        "processor_wait_result": prior["result"],
        "processor_wait_exit_to_final_wake_us": (
            int(match["wake_enter_ns"]) - prior["exit_raw_ns"]
        ) / 1e3,
        "processor_wait_overlap_timingwheel_wait_ms": overlap_ns(
            prior["enter_raw_ns"], prior["exit_raw_ns"],
            int(match["wait_out_ns"]), int(match["wake_enter_ns"]),
        ) / 1e6,
    })

    # The Processor can be released by an earlier notify_one in the same
    # 16-worker fan-out.  Starting at the slow NotifyProcessor's own enter
    # would therefore miss the causative signal.  The linked anomaly records
    # the enclosing Enqueue wall time; its derived start is deliberately a
    # conservative lower bound because max_notify_end can precede Enqueue end.
    candidate_start = max(
        int(
            match.get("enqueue_start_estimate_ns")
            or (int(match.get("notify_start_ns") or match["wait_out_ns"]) - 1_000_000)
        ),
        prior["enter_raw_ns"],
    )
    candidate_end = int(match["wait_out_ns"]) + 100_000
    candidates = load_upstream_wake_candidates(
        stats, prior["uaddr"], candidate_start, candidate_end
    )
    result["upstream_wake_candidate_count"] = len(candidates)
    result["upstream_wake_candidates"] = candidates
    caller_tids = sorted({int(row["tid"]) for row in candidates})
    result["upstream_wake_caller_tids"] = caller_tids
    result["all_upstream_candidates_from_timingwheel"] = bool(
        candidates and caller_tids == [int(timer_tid)]
    )
    result["exact_upstream_wake_proven"] = False
    result["exact_upstream_wake_reason"] = (
        "Processor sched_waking was not captured; same-address positive WAKEs "
        "bound the release time but cannot identify which signal woke this waiter"
    )

    history_key = (int(match["wake_pid"]), int(match["wake_tid"]))
    if thread_history_cache is not None and history_key in thread_history_cache:
        events, running, off_cpu, scheduler_status = thread_history_cache[history_key]
    else:
        events, running, off_cpu, scheduler_status = load_thread_segments(
            nsys, mapper, *history_key
        )
    result["processor_sched_event_count"] = len(events)
    result["processor_scheduler_status"] = scheduler_status
    final_running = find_containing_segment(
        running, int(match["wake_enter_ns"]), uncertainty_ns
    )
    result["final_wake_in_processor_running"] = final_running is not None
    result["final_wake_running_segment"] = final_running

    resume_running = find_containing_segment(
        running, prior["exit_raw_ns"], uncertainty_ns
    )
    result["processor_resume_running_segment"] = resume_running
    resume_ns = resume_running["start_raw_ns"] if resume_running else None
    result["processor_resume_sched_in_ns"] = resume_ns
    if resume_ns is not None:
        result["processor_resume_to_final_wake_us"] = (
            int(match["wake_enter_ns"]) - resume_ns
        ) / 1e3
        preceding_off_cpu = find_containing_segment(
            off_cpu, resume_ns, uncertainty_ns
        )
        if preceding_off_cpu is None:
            preceding_off_cpu = next(
                (
                    row for row in reversed(off_cpu)
                    if row["end_raw_ns"] <= resume_ns + uncertainty_ns
                ),
                None,
            )
        result["processor_pre_resume_offcpu_segment"] = preceding_off_cpu
        if preceding_off_cpu:
            result["processor_offcpu_overlap_timingwheel_wait_ms"] = overlap_ns(
                preceding_off_cpu["start_raw_ns"], preceding_off_cpu["end_raw_ns"],
                int(match["wait_out_ns"]), int(match["wake_enter_ns"]),
            ) / 1e6
    else:
        result["processor_resume_to_final_wake_us"] = None
        result["processor_pre_resume_offcpu_segment"] = None

    if candidates and resume_ns is not None:
        first_wake = min(row["enter_raw_ns"] for row in candidates)
        last_wake = max(
            row["exit_raw_ns"] or row["enter_raw_ns"] for row in candidates
        )
        result["upstream_wake_first_ns"] = first_wake
        result["upstream_wake_last_ns"] = last_wake
        result["processor_runnable_delay_lower_bound_ms"] = max(
            0, resume_ns - last_wake
        ) / 1e6
        result["processor_runnable_delay_upper_bound_ms"] = max(
            0, resume_ns - first_wake
        ) / 1e6
        result["processor_runnable_bound_width_us"] = max(
            0, last_wake - first_wake
        ) / 1e3
    else:
        result["upstream_wake_first_ns"] = None
        result["upstream_wake_last_ns"] = None
        result["processor_runnable_delay_lower_bound_ms"] = None
        result["processor_runnable_delay_upper_bound_ms"] = None
        result["processor_runnable_bound_width_us"] = None

    wait_exit_gap_ns = int(match["wake_enter_ns"]) - prior["exit_raw_ns"]
    result["history_checks"] = {
        "source_strong_match": bool(match.get("strong_match")),
        "preceding_wait_before_final_wake": wait_exit_gap_ns >= 0,
        "preceding_wait_exit_close_to_final_wake": 0 <= wait_exit_gap_ns <= 1_000_000,
        "processor_sched_events_alternating": scheduler_status == "ok",
        "processor_resume_found": resume_ns is not None,
        "final_wake_inside_processor_running": final_running is not None,
        "same_address_upstream_wake_candidate_present": bool(candidates),
    }
    result["history_quality_pass"] = all(result["history_checks"].values())
    if result["history_quality_pass"]:
        result["history_status"] = "bounded_processor_release_path"
    elif final_running is None or resume_ns is None:
        result["history_status"] = "scheduler_history_incomplete"
    elif not candidates:
        result["history_status"] = "upstream_wake_candidate_not_found"
    else:
        result["history_status"] = "history_quality_failed"
    return result


def write_outputs(output_dir, summary, rows):
    output_dir.mkdir(parents=True, exist_ok=True)
    with open(output_dir / "summary.json", "w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    with open(output_dir / "waker_history.json", "w", encoding="utf-8") as stream:
        json.dump(rows, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    flat_rows = []
    nested = {
        "upstream_wake_candidates", "final_wake_running_segment",
        "processor_resume_running_segment", "processor_pre_resume_offcpu_segment",
        "history_checks",
    }
    for row in rows:
        flat = {key: value for key, value in row.items() if key not in nested}
        for key in nested:
            flat[key + "_json"] = json.dumps(
                row.get(key), ensure_ascii=False, separators=(",", ":")
            )
        flat_rows.append(flat)
    with open(output_dir / "waker_history.csv", "w", encoding="utf-8", newline="") as stream:
        if flat_rows:
            fields = sorted({key for row in flat_rows for key in row})
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(flat_rows)


def analyze(trace_dir, nsys_dir):
    linked_dir = trace_dir / "analysis" / "linked_control"
    required = [
        linked_dir / "control_futex_wakers.json",
        linked_dir / "control_futex_waker_summary.json",
        linked_dir / "control_period_anomalies.json",
        nsys_dir / "scheduler_stats.sqlite",
        nsys_dir / "context_switch_only.sqlite",
        nsys_dir / "capture_manifest.txt",
        nsys_dir / "scheduler_static_snapshot.json",
        nsys_dir / "nsys_quality.json",
        nsys_dir / "clock_before.json",
        nsys_dir / "clock_after.json",
        nsys_dir / "clock_sync_samples.jsonl",
    ]
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise RuntimeError("missing prerequisite: " + ", ".join(missing))

    manifest = read_manifest(nsys_dir / "capture_manifest.txt")
    timer_tid = int(manifest["timer_tid"])
    control_pid = int(manifest["control_pid"])
    source_rows = read_json(linked_dir / "control_futex_wakers.json")
    anomalies = read_json(linked_dir / "control_period_anomalies.json")
    anomaly_by_pair = {
        (row.get("previous_trace_id"), row.get("current_trace_id")): row
        for row in anomalies
    }
    enriched_rows = []
    for source in source_rows:
        row = dict(source)
        anomaly = anomaly_by_pair.get(
            (source.get("previous_trace_id"), source.get("current_trace_id")),
            {},
        )
        enqueue_wall_ms = anomaly.get("previous_enqueue_wall_ms")
        notify_end_ns = source.get("notify_end_ns")
        if enqueue_wall_ms is not None and notify_end_ns is not None:
            row["enqueue_start_estimate_ns"] = int(
                int(notify_end_ns) - float(enqueue_wall_ms) * 1e6
            )
        enriched_rows.append(row)
    source_summary = read_json(linked_dir / "control_futex_waker_summary.json")
    source_strong = [row for row in enriched_rows if row.get("strong_match")]
    nsys_quality = read_json(nsys_dir / "nsys_quality.json")
    snapshot = read_json(nsys_dir / "scheduler_static_snapshot.json")
    linked = load_linked_module()

    stats = sqlite3.connect(
        "file:{}?mode=ro".format((nsys_dir / "scheduler_stats.sqlite").resolve()),
        uri=True,
    )
    nsys = sqlite3.connect(
        "file:{}?mode=ro".format((nsys_dir / "context_switch_only.sqlite").resolve()),
        uri=True,
    )
    if not table_exists(stats, "futex"):
        stats.close()
        nsys.close()
        raise RuntimeError("scheduler_stats.sqlite has no futex table")
    mapper = linked.ClockMapper(
        nsys,
        read_json(nsys_dir / "clock_before.json"),
        read_json(nsys_dir / "clock_after.json"),
        sync_samples_path=nsys_dir / "clock_sync_samples.jsonl",
    )
    clock = mapper.describe()
    uncertainty_ns = int(clock.get("estimated_uncertainty_ns") or 200_000)
    history_cache = load_thread_segment_cache(
        nsys, mapper, control_pid,
        [row["wake_tid"] for row in source_strong],
    )
    rows = [
        analyze_match(
            row, stats, nsys, mapper, timer_tid, uncertainty_ns,
            thread_history_cache=history_cache,
        )
        for row in source_strong
    ]
    stats.close()
    nsys.close()

    valid = [row for row in rows if row.get("history_quality_pass")]
    statuses = Counter(row.get("history_status") for row in rows)
    lower = [
        row["processor_runnable_delay_lower_bound_ms"] for row in valid
        if row.get("processor_runnable_delay_lower_bound_ms") is not None
    ]
    upper = [
        row["processor_runnable_delay_upper_bound_ms"] for row in valid
        if row.get("processor_runnable_delay_upper_bound_ms") is not None
    ]
    candidate_counts = Counter(
        int(row.get("upstream_wake_candidate_count") or 0) for row in rows
    )
    base_checks = {
        "capture_complete": manifest.get("capture_status") == "complete",
        "nsys_quality": bool(nsys_quality.get("quality_pass")),
        "direct_clock_sync": mapper.has_direct_sync(),
        "scheduler_snapshot_target": bool(snapshot.get("target_present")),
        "source_strong_matches_present": bool(source_strong),
        "futex_table_present": True,
        "processor_histories_loaded": bool(history_cache) and all(
            history[3] == "ok" for history in history_cache.values()
        ),
    }
    summary = {
        "schema_version": 1,
        "analysis_kind": "control_futex_final_waker_history",
        "definition": (
            "Control Processor futex WAIT and bounded same-address release "
            "history before the Processor performs the final TimingWheel WAKE"
        ),
        "trace_dir": str(trace_dir),
        "nsys_dir": str(nsys_dir),
        "control_pid": control_pid,
        "timer_tid": timer_tid,
        "quality_pass": bool(
            all(base_checks.values()) and rows and len(valid) == len(rows)
        ),
        "base_checks": base_checks,
        "clock_mapping": clock,
        "source_global_perf_quality_pass": bool(
            source_summary.get("quality_checks", {}).get(
                "target_perf_quality_pass"
            )
        ),
        "source_strong_match_count": len(source_strong),
        "history_sample_count": len(rows),
        "valid_history_count": len(valid),
        "status_counts": dict(statuses),
        "upstream_wake_candidate_count_distribution": {
            str(key): value for key, value in sorted(candidate_counts.items())
        },
        "all_candidates_from_timingwheel_count": sum(
            bool(row.get("all_upstream_candidates_from_timingwheel"))
            for row in valid
        ),
        "exact_upstream_wake_proven_count": sum(
            bool(row.get("exact_upstream_wake_proven")) for row in valid
        ),
        "processor_runnable_delay_lower_bound_ms": {
            "p50": percentile(lower, 0.50),
            "p95": percentile(lower, 0.95),
            "max": max(lower) if lower else None,
        },
        "processor_runnable_delay_upper_bound_ms": {
            "p50": percentile(upper, 0.50),
            "p95": percentile(upper, 0.95),
            "max": max(upper) if upper else None,
        },
        "conclusion_available": bool(valid),
        "interpretation_boundary": (
            "The current capture proves the Processor's preceding futex WAIT, "
            "its Nsight resume, and its final same-address WAKE of TimingWheel. "
            "Positive same-address WAKE calls made before TimingWheel blocks give "
            "a bounded Processor release interval. Because sched_waking for the "
            "Processor threads was not captured, one candidate cannot yet be "
            "identified as the exact per-thread upstream wake when several waiters "
            "share the condition-variable group address."
        ),
    }
    return summary, rows


def main():
    parser = argparse.ArgumentParser(
        description="Analyze Control futex final-waker history"
    )
    parser.add_argument("--trace-dir", required=True)
    parser.add_argument("--nsys-dir", required=True)
    parser.add_argument("--output-dir")
    args = parser.parse_args()
    trace_dir = Path(args.trace_dir).resolve()
    nsys_dir = Path(args.nsys_dir).resolve()
    output_dir = (
        Path(args.output_dir).resolve() if args.output_dir
        else trace_dir / "analysis" / "control_futex_waker_history"
    )
    summary, rows = analyze(trace_dir, nsys_dir)
    write_outputs(output_dir, summary, rows)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
