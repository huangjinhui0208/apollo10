#!/usr/bin/env python3

"""Build a pure-runnable CPU ledger for Control TimingWheel late wakeups.

This analyzer intentionally excludes the nanosleep portion of an off-CPU gap.
Its accounting window begins at sched_waking/sched_wakeup and ends when the
TimingWheel TID is scheduled in.  It consumes the regular linked-Control output,
the target-TID perf ledger and the Nsight SCHED_EVENTS database.
"""

import argparse
import bisect
import csv
import importlib.util
import json
import sqlite3
from collections import Counter
from pathlib import Path


TID_MASK = (1 << 24) - 1


def load_linked_module():
    path = Path(__file__).with_name("analyze_control_linked_run.py")
    spec = importlib.util.spec_from_file_location("control_linked", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


LINKED = load_linked_module()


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
    values = sorted(values)
    return values[int((len(values) - 1) * quantile)]


def load_runtime_index(path):
    index = {}
    with open(path, "r", encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            tid = int(row["tid"])
            item = {
                "raw_ns": int(row["raw_ns"]),
                "cpu": int(row["cpu"]),
                "runtime_ns": int(row["runtime_ns"]),
                "vruntime_ns": int(row["vruntime_ns"]),
            }
            index.setdefault(tid, []).append(item)
    result = {}
    for tid, rows in index.items():
        rows.sort(key=lambda item: item["raw_ns"])
        result[tid] = {
            "times": [item["raw_ns"] for item in rows],
            "rows": rows,
        }
    return result


def load_wait_samples(path):
    rows = []
    with open(path, "r", encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            rows.append({
                "raw_ns": int(row["raw_ns"]),
                "cpu": int(row["cpu"]),
                "tid": int(row["tid"]),
                "delay_ns": int(row["delay_ns"]),
            })
    rows.sort(key=lambda item: item["raw_ns"])
    return rows


def open_scheduler_stats(nsys_dir, expected):
    if not expected:
        return {}, [], None, "not requested"
    database = nsys_dir / "scheduler_stats.sqlite"
    if database.exists():
        connection = sqlite3.connect(
            "file:{}?mode=ro".format(database.resolve()), uri=True
        )
        runtime_count = connection.execute(
            "SELECT COUNT(*) FROM runtime"
        ).fetchone()[0]
        wait_count = connection.execute(
            "SELECT COUNT(*) FROM wait"
        ).fetchone()[0]
        return connection, connection, connection, {
            "format": "sqlite",
            "path": str(database),
            "runtime_count": int(runtime_count),
            "wait_count": int(wait_count),
        }
    runtime_csv = nsys_dir / "sched_runtime.csv"
    wait_csv = nsys_dir / "timer_sched_wait.csv"
    if runtime_csv.exists() and wait_csv.exists():
        runtime_index = load_runtime_index(runtime_csv)
        wait_samples = load_wait_samples(wait_csv)
        return runtime_index, wait_samples, None, {
            "format": "legacy_csv",
            "runtime_count": sum(
                len(entry["rows"]) for entry in runtime_index.values()
            ),
            "wait_count": len(wait_samples),
        }
    raise RuntimeError("scheduler stats were requested but no database is present")


def runtime_window(runtime_index, tid, start_ns, end_ns):
    if isinstance(runtime_index, sqlite3.Connection):
        aggregate = runtime_index.execute(
            """
            SELECT COUNT(*), COALESCE(SUM(runtime_ns), 0)
            FROM runtime
            WHERE tid = ? AND raw_ns BETWEEN ? AND ?
            """,
            (int(tid), int(start_ns), int(end_ns)),
        ).fetchone()
        first = runtime_index.execute(
            """
            SELECT vruntime_ns FROM runtime
            WHERE tid = ? AND raw_ns BETWEEN ? AND ?
            ORDER BY raw_ns LIMIT 1
            """,
            (int(tid), int(start_ns), int(end_ns)),
        ).fetchone()
        last = runtime_index.execute(
            """
            SELECT vruntime_ns FROM runtime
            WHERE tid = ? AND raw_ns BETWEEN ? AND ?
            ORDER BY raw_ns DESC LIMIT 1
            """,
            (int(tid), int(start_ns), int(end_ns)),
        ).fetchone()
        return {
            "sample_count": int(aggregate[0]),
            "runtime_ms": int(aggregate[1]) / 1e6,
            "first_vruntime_ns": int(first[0]) if first else None,
            "last_vruntime_ns": int(last[0]) if last else None,
        }
    entry = runtime_index.get(int(tid))
    if not entry:
        return {
            "sample_count": 0,
            "runtime_ms": 0.0,
            "first_vruntime_ns": None,
            "last_vruntime_ns": None,
        }
    begin = bisect.bisect_left(entry["times"], int(start_ns))
    finish = bisect.bisect_right(entry["times"], int(end_ns))
    rows = entry["rows"][begin:finish]
    return {
        "sample_count": len(rows),
        "runtime_ms": sum(row["runtime_ns"] for row in rows) / 1e6,
        "first_vruntime_ns": rows[0]["vruntime_ns"] if rows else None,
        "last_vruntime_ns": rows[-1]["vruntime_ns"] if rows else None,
    }


def runtime_neighbors(runtime_index, tid, wake_ns, sched_in_ns):
    if isinstance(runtime_index, sqlite3.Connection):
        before_row = runtime_index.execute(
            """
            SELECT raw_ns, cpu, runtime_ns, vruntime_ns FROM runtime
            WHERE tid = ? AND raw_ns <= ? ORDER BY raw_ns DESC LIMIT 1
            """,
            (int(tid), int(wake_ns)),
        ).fetchone()
        after_row = runtime_index.execute(
            """
            SELECT raw_ns, cpu, runtime_ns, vruntime_ns FROM runtime
            WHERE tid = ? AND raw_ns >= ? ORDER BY raw_ns LIMIT 1
            """,
            (int(tid), int(sched_in_ns)),
        ).fetchone()
        columns = ("raw_ns", "cpu", "runtime_ns", "vruntime_ns")
        before_row = dict(zip(columns, before_row)) if before_row else None
        after_row = dict(zip(columns, after_row)) if after_row else None
        if before_row is not None:
            before_row["vruntime_ns"] = int(before_row["vruntime_ns"])
        if after_row is not None:
            after_row["vruntime_ns"] = int(after_row["vruntime_ns"])
        return {
            "before_wakeup": before_row,
            "before_wakeup_distance_ms": (
                (wake_ns - before_row["raw_ns"]) / 1e6 if before_row else None
            ),
            "after_sched_in": after_row,
            "after_sched_in_distance_ms": (
                (after_row["raw_ns"] - sched_in_ns) / 1e6 if after_row else None
            ),
        }
    entry = runtime_index.get(int(tid))
    if not entry:
        return {
            "before_wakeup": None,
            "after_sched_in": None,
        }
    before = bisect.bisect_right(entry["times"], int(wake_ns)) - 1
    after = bisect.bisect_left(entry["times"], int(sched_in_ns))
    before_row = entry["rows"][before] if before >= 0 else None
    after_row = entry["rows"][after] if after < len(entry["rows"]) else None
    return {
        "before_wakeup": before_row,
        "before_wakeup_distance_ms": (
            (wake_ns - before_row["raw_ns"]) / 1e6 if before_row else None
        ),
        "after_sched_in": after_row,
        "after_sched_in_distance_ms": (
            (after_row["raw_ns"] - sched_in_ns) / 1e6 if after_row else None
        ),
    }


def match_wait_sample(wait_samples, timer_tid, sched_in_ns, tolerance_ns=1_000_000):
    if isinstance(wait_samples, sqlite3.Connection):
        lower = int(sched_in_ns) - int(tolerance_ns)
        upper = int(sched_in_ns) + int(tolerance_ns)
        row = wait_samples.execute(
            """
            SELECT raw_ns, cpu, tid, delay_ns FROM wait
            WHERE tid = ? AND raw_ns BETWEEN ? AND ?
            ORDER BY ABS(raw_ns - ?) LIMIT 1
            """,
            (int(timer_tid), lower, upper, int(sched_in_ns)),
        ).fetchone()
        if row is None:
            return None
        return dict(zip(("raw_ns", "cpu", "tid", "delay_ns"), row))
    candidates = [
        row for row in wait_samples
        if row["tid"] == timer_tid
        and abs(row["raw_ns"] - sched_in_ns) <= tolerance_ns
    ]
    if not candidates:
        return None
    return min(candidates, key=lambda row: abs(row["raw_ns"] - sched_in_ns))


def raw_to_relative(mapper, raw_ns):
    if mapper.has_direct_sync():
        return int(round((raw_ns - mapper.sync_intercept) / mapper.sync_slope))
    low = 0
    high = int(max(mapper.analysis_start, 1))
    # Old captures are accepted only as a compatibility fallback.  Grow the
    # range until it encloses the requested raw timestamp, then binary search.
    while mapper.relative_to_raw(high) < raw_ns:
        high *= 2
    while low < high:
        middle = (low + high) // 2
        if mapper.relative_to_raw(middle) < raw_ns:
            low = middle + 1
        else:
            high = middle
    return low


def decode_migrations(episode):
    value = episode.get("migrations_json")
    if not value:
        return []
    try:
        rows = json.loads(value)
    except (TypeError, ValueError):
        return []
    return sorted(rows, key=lambda row: int(row["raw_ns"]))


def build_cpu_route(episode, wake_ns, in_ns):
    wake_cpu = episode.get("waking_target_cpu")
    if wake_cpu is None:
        wake_cpu = episode.get("wakeup_target_cpu")
    final_cpu = episode.get("cpu_in")
    migrations = [
        row for row in decode_migrations(episode)
        if wake_ns <= int(row["raw_ns"]) <= in_ns
    ]
    if wake_cpu is None or final_cpu is None:
        return [], False, "missing wake target or sched-in CPU"
    if not migrations:
        if wake_cpu != final_cpu:
            return [], False, "CPU changed but sched_migrate_task was not captured"
        return [{"cpu": wake_cpu, "start_raw_ns": wake_ns, "end_raw_ns": in_ns}], True, "no migration"

    route = []
    current_cpu = wake_cpu
    cursor = wake_ns
    for migration in migrations:
        timestamp = int(migration["raw_ns"])
        origin = int(migration["orig_cpu"])
        destination = int(migration["dest_cpu"])
        if origin != current_cpu or timestamp < cursor:
            return [], False, "non-contiguous migration path"
        if timestamp > cursor:
            route.append({
                "cpu": current_cpu,
                "start_raw_ns": cursor,
                "end_raw_ns": timestamp,
            })
        current_cpu = destination
        cursor = timestamp
    if current_cpu != final_cpu:
        return [], False, "migration path does not end on sched-in CPU"
    if cursor < in_ns:
        route.append({
            "cpu": current_cpu,
            "start_raw_ns": cursor,
            "end_raw_ns": in_ns,
        })
    return route, True, "migration trace complete"


def cpu_occupancy(connection, mapper, route):
    segments = []
    for window in route:
        start_relative = raw_to_relative(mapper, window["start_raw_ns"])
        end_relative = raw_to_relative(mapper, window["end_raw_ns"])
        padding = 20_000_000
        rows = connection.execute(
            """
            SELECT start, isSchedIn, globalTid
            FROM SCHED_EVENTS
            WHERE cpu = ? AND start BETWEEN ? AND ?
            ORDER BY start, isSchedIn
            """,
            (
                window["cpu"], max(0, start_relative - padding),
                end_relative + padding,
            ),
        ).fetchall()
        active_tid = None
        active_start = None
        for relative_ns, is_sched_in, global_tid in rows:
            raw_ns = mapper.relative_to_raw(int(relative_ns))
            global_tid = int(global_tid)
            if int(is_sched_in) == 0:
                if active_tid == global_tid and active_start is not None:
                    begin = max(active_start, window["start_raw_ns"])
                    end = min(raw_ns, window["end_raw_ns"])
                    if end > begin:
                        segments.append({
                            "cpu": window["cpu"],
                            "start_raw_ns": begin,
                            "end_raw_ns": end,
                            "duration_ns": end - begin,
                            "global_tid": global_tid,
                        })
                if active_tid == global_tid:
                    active_tid = None
                    active_start = None
            else:
                # A sched-in event defines the CPU owner even when the padded
                # query began after its corresponding earlier sched-out.
                if active_tid is not None and active_start is not None:
                    begin = max(active_start, window["start_raw_ns"])
                    end = min(raw_ns, window["end_raw_ns"])
                    if end > begin:
                        segments.append({
                            "cpu": window["cpu"],
                            "start_raw_ns": begin,
                            "end_raw_ns": end,
                            "duration_ns": end - begin,
                            "global_tid": active_tid,
                        })
                active_tid = global_tid
                active_start = raw_ns
        if active_tid is not None and active_start is not None:
            begin = max(active_start, window["start_raw_ns"])
            end = window["end_raw_ns"]
            if end > begin:
                segments.append({
                    "cpu": window["cpu"],
                    "start_raw_ns": begin,
                    "end_raw_ns": end,
                    "duration_ns": end - begin,
                    "global_tid": active_tid,
                })
    return segments


def identity_maps(connection, snapshot):
    thread_names = LINKED.thread_names(connection)
    process_names = {
        int(global_pid): (int(pid), name or "")
        for global_pid, pid, name in connection.execute(
            "SELECT globalPid, pid, name FROM PROCESSES"
        )
    }
    processes = {
        int(row["pid"]): row for row in snapshot.get("processes", [])
    }
    threads = {
        int(row["tid"]): row for row in snapshot.get("threads", [])
    }
    return thread_names, process_names, processes, threads


def classify_identity(global_tid, maps):
    thread_names, process_names, processes, threads = maps
    tid = int(global_tid) & TID_MASK
    global_pid = int(global_tid) & ~TID_MASK
    pid, process_name = process_names.get(global_pid, (None, ""))
    thread_name = thread_names.get(int(global_tid), "") or threads.get(tid, {}).get("name", "")
    process = processes.get(pid, {}) if pid is not None else {}
    cmdline = process.get("cmdline", "")
    visible_name = thread_name or process_name or ("swapper" if tid == 0 else "unknown")
    kernel_prefixes = (
        "kworker", "ksoftirqd", "migration/", "irq/", "rcu", "swapper",
        "watchdog", "cpuhp", "nvgpu", "sugov", "nv_queue",
    )
    if tid == 0:
        category = "idle"
    elif visible_name.startswith(kernel_prefixes) or process_name.startswith(kernel_prefixes):
        category = "kernel"
    elif "/apollo" in cmdline or process_name == "mainboard":
        category = "apollo"
        marker = "modules/"
        if marker in cmdline:
            module = cmdline.split(marker, 1)[1].split("/", 1)[0]
            visible_name = "{}/{}".format(module, visible_name)
    else:
        category = "external"
    return {
        "global_tid": int(global_tid),
        "pid": pid,
        "tid": tid,
        "thread_name": thread_name,
        "process_name": process_name,
        "cmdline": cmdline,
        "display_name": visible_name,
        "category": category,
    }


def aggregate_occupants(segments, maps, timer_tid=None):
    totals = Counter()
    for segment in segments:
        totals[int(segment["global_tid"])] += int(segment["duration_ns"])
    result = []
    category_totals = Counter()
    for global_tid, duration_ns in totals.most_common():
        identity = classify_identity(global_tid, maps)
        identity["is_target_timingwheel"] = identity["tid"] == timer_tid
        if identity["is_target_timingwheel"]:
            # The perf wake/sched-in endpoint and the Nsight affine mapping can
            # differ by a few microseconds.  Preserve this sliver for coverage,
            # but never report the target itself as a competing workload.
            identity["category"] = "target_endpoint_residual"
            identity["display_name"] = "control/TimingWheel(endpoint residual)"
        identity["duration_ns"] = duration_ns
        identity["duration_ms"] = duration_ns / 1e6
        result.append(identity)
        category_totals[identity["category"]] += duration_ns
    return result, {
        category: value / 1e6 for category, value in category_totals.items()
    }


def exact_sleep_episode(episodes, anomaly):
    start = anomaly.get("max_rate_sleep_start_ns")
    end = anomaly.get("max_rate_sleep_end_ns")
    matches, selected, overlap = LINKED.select_timer_state_for_interval(
        episodes, start, end
    )
    return selected, overlap, len(matches)


def writer_health_ok(trace_dir):
    paths = sorted((trace_dir / "trace_health").glob("*.csv"))
    if not paths:
        return False, "trace_health is missing"
    rows = LINKED.load_health(paths)
    bad = [
        row for row in rows
        if row["overflow_records"] or row["allocation_failures"]
        or row["truncated_records"] or row["io_errors"]
    ]
    return not bad, "ok" if not bad else "trace writer reported loss"


def timer_state_quality_ok(quality):
    episode_count = int(quality.get("episode_count") or 0)
    gap_limit = max(1, int(episode_count * 0.0001))
    return bool(
        episode_count
        and int(quality.get("unmatched_sched_in") or 0) <= 1
        and int(quality.get("replaced_sched_out") or 0) <= gap_limit
        and not quality.get("perf_script_warnings")
    )


def analyze(trace_dir, nsys_dir, period_threshold_ms, runnable_threshold_ms):
    manifest = read_manifest(nsys_dir / "capture_manifest.txt")
    control_pid = int(manifest["control_pid"])
    timer_tid = int(manifest["timer_tid"])
    event_path = trace_dir / "events" / "control.{}.csv".format(control_pid)
    linked_path = trace_dir / "analysis" / "linked_control" / "control_period_anomalies.json"
    required = [
        event_path, linked_path, nsys_dir / "timer_state_episodes.csv",
        nsys_dir / "timer_state_quality.json", nsys_dir / "nsys_quality.json",
        nsys_dir / "context_switch_only.sqlite",
        nsys_dir / "scheduler_static_snapshot.json",
        nsys_dir / "clock_before.json", nsys_dir / "clock_after.json",
        nsys_dir / "clock_sync_samples.jsonl",
    ]
    scheduler_stats_expected = manifest.get("scheduler_stats") == "1"
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise RuntimeError("missing required inputs: {}".format(", ".join(missing)))

    nsys_quality = read_json(nsys_dir / "nsys_quality.json")
    state_quality = read_json(nsys_dir / "timer_state_quality.json")
    snapshot = read_json(nsys_dir / "scheduler_static_snapshot.json")
    writer_ok, writer_reason = writer_health_ok(trace_dir)
    anomalies = read_json(linked_path)
    episodes = LINKED.load_timer_state_episodes(nsys_dir / "timer_state_episodes.csv")
    runtime_index, wait_samples, scheduler_stats_connection, scheduler_stats_info = (
        open_scheduler_stats(nsys_dir, scheduler_stats_expected)
    )

    connection = sqlite3.connect(
        "file:{}?mode=ro".format((nsys_dir / "context_switch_only.sqlite").resolve()),
        uri=True,
    )
    mapper = LINKED.ClockMapper(
        connection,
        read_json(nsys_dir / "clock_before.json"),
        read_json(nsys_dir / "clock_after.json"),
        sync_samples_path=nsys_dir / "clock_sync_samples.jsonl",
    )
    diagnostics = LINKED.load_diagnostics(
        sorted((trace_dir / "control_timer_diagnostics").glob("*.csv")),
        control_pid,
    )[0]
    timer_due = LINKED.load_timer_phase_points(event_path, timer_tid)
    _, running, _ = LINKED.load_timer_segments(connection, mapper, timer_tid)
    endpoint = LINKED.validate_timer_endpoint_alignment(
        diagnostics, running, timer_tid, timer_phase_points=timer_due
    )
    maps = identity_maps(connection, snapshot)

    base_checks = {
        "capture_complete": manifest.get("capture_status") == "complete",
        "nsys_quality": bool(nsys_quality.get("quality_pass")),
        "direct_clock_sync": mapper.has_direct_sync(),
        "same_tid_endpoint_alignment": bool(endpoint.get("valid")),
        "timer_state_quality": timer_state_quality_ok(state_quality),
        "trace_writer_health": writer_ok,
        "scheduler_snapshot_target": bool(snapshot.get("target_present")),
        "target_tid_consistent": int(snapshot.get("timer_tid", -1)) == timer_tid,
        "scheduler_stats_present": (
            not scheduler_stats_expected
            or (
                scheduler_stats_info["runtime_count"] > 0
                and scheduler_stats_info["wait_count"] > 0
            )
        ),
    }
    base_quality = all(base_checks.values())
    rows = []
    rejected = Counter()
    for anomaly in anomalies:
        if float(anomaly.get("period_ms") or 0) <= period_threshold_ms:
            rejected["period_below_threshold"] += 1
            continue
        if int(anomaly.get("slow_notify_count") or 0) != 0:
            rejected["has_slow_notify"] += 1
            continue
        if int(anomaly.get("rate_sleep_overshoot_count") or 0) < 1:
            rejected["no_rate_sleep_overshoot"] += 1
            continue
        episode, overlap_ns, match_count = exact_sleep_episode(episodes, anomaly)
        if episode is None:
            rejected["no_exact_timer_state_episode"] += 1
            continue
        wake_ns = episode.get("waking_raw_ns") or episode.get("wakeup_raw_ns")
        in_ns = episode.get("in_raw_ns")
        runnable_ns = episode.get("runnable_to_in_ns")
        if episode.get("syscall_name") != "clock_nanosleep" or not str(episode.get("prev_state", "")).startswith("S"):
            rejected["not_sleep_state_nanosleep"] += 1
            continue
        if wake_ns is None or in_ns is None or runnable_ns is None:
            rejected["missing_wakeup_or_sched_in"] += 1
            continue
        if runnable_ns < int(runnable_threshold_ms * 1e6):
            rejected["runnable_below_threshold"] += 1
            continue
        route, route_ok, route_reason = build_cpu_route(episode, wake_ns, in_ns)
        segments = cpu_occupancy(connection, mapper, route) if route_ok else []
        covered_ns = sum(segment["duration_ns"] for segment in segments)
        coverage_ratio = covered_ns / runnable_ns if runnable_ns else 0.0
        occupancy_ok = route_ok and 0.98 <= coverage_ratio <= 1.02
        occupants, categories = aggregate_occupants(segments, maps, timer_tid)
        for occupant in occupants:
            occupant["scheduler_runtime"] = runtime_window(
                runtime_index, occupant["tid"], wake_ns, in_ns
            )
        wait_sample = match_wait_sample(wait_samples, timer_tid, in_ns)
        scheduler_stats_sample_ok = (
            not scheduler_stats_expected or wait_sample is not None
        )
        target_runtime = runtime_neighbors(
            runtime_index, timer_tid, wake_ns, in_ns
        )
        waker_comm = episode.get("waking_waker_comm") or episode.get("wakeup_waker_comm")
        waker_pid = episode.get("waking_waker_pid") or episode.get("wakeup_waker_pid")
        waker_tid = episode.get("waking_waker_tid") or episode.get("wakeup_waker_tid")
        row = {
            "previous_trace_id": anomaly["previous_trace_id"],
            "current_trace_id": anomaly["current_trace_id"],
            "period_ms": anomaly["period_ms"],
            "sleep_start_raw_ns": anomaly.get("max_rate_sleep_start_ns"),
            "sleep_end_raw_ns": anomaly.get("max_rate_sleep_end_ns"),
            "sleep_requested_ms": anomaly.get("max_rate_sleep_requested_ms"),
            "sleep_overshoot_ms": anomaly.get("max_rate_sleep_overshoot_ms"),
            "prev_state": episode.get("prev_state"),
            "wakeup_raw_ns": wake_ns,
            "sched_in_raw_ns": in_ns,
            "sleep_to_wakeup_ms": (wake_ns - episode["out_raw_ns"]) / 1e6,
            "runnable_to_sched_in_ms": runnable_ns / 1e6,
            "sched_stat_wait_ms": (
                wait_sample["delay_ns"] / 1e6 if wait_sample else None
            ),
            "sched_stat_wait_event_raw_ns": (
                wait_sample["raw_ns"] if wait_sample else None
            ),
            "sched_stat_wait_delta_ms": (
                (wait_sample["delay_ns"] - runnable_ns) / 1e6
                if wait_sample else None
            ),
            "target_runtime_neighbors": target_runtime,
            "waker_comm": waker_comm,
            "waker_pid": waker_pid,
            "waker_tid": waker_tid,
            "wake_target_cpu": episode.get("waking_target_cpu") or episode.get("wakeup_target_cpu"),
            "sched_in_cpu": episode.get("cpu_in"),
            "migration_count": episode.get("migration_count") or 0,
            "migration_path_complete": route_ok,
            "migration_reason": route_reason,
            "cpu_route": route,
            "timer_state_match_count": match_count,
            "timer_state_overlap_ms": overlap_ns / 1e6,
            "occupancy_covered_ms": covered_ns / 1e6,
            "occupancy_coverage_ratio": coverage_ratio,
            "occupancy_quality_pass": occupancy_ok,
            "category_ms": categories,
            "occupants": occupants,
            "scheduler_stats_sample_ok": scheduler_stats_sample_ok,
            "sample_quality_pass": bool(
                base_quality and occupancy_ok and scheduler_stats_sample_ok
            ),
        }
        rows.append(row)
        if not occupancy_ok:
            rejected["occupancy_quality_failed"] += 1

    connection.close()
    if scheduler_stats_connection is not None:
        scheduler_stats_connection.close()
    valid = [row for row in rows if row["sample_quality_pass"]]
    runnable_values = [row["runnable_to_sched_in_ms"] for row in valid]
    summary = {
        "schema_version": 1,
        "analysis_kind": "control_timingwheel_sleep_wakeup_runnable_delay",
        "definition": "clock_nanosleep wakeup/sched_waking to TimingWheel sched-in",
        "trace_dir": str(trace_dir),
        "nsys_dir": str(nsys_dir),
        "control_pid": control_pid,
        "timer_tid": timer_tid,
        "period_threshold_ms": period_threshold_ms,
        "runnable_threshold_ms": runnable_threshold_ms,
        "quality_pass": bool(base_quality and (not rows or valid)),
        "base_quality_pass": base_quality,
        "target_anomaly_observed": bool(rows),
        "conclusion_available": bool(valid),
        "checks": base_checks,
        "endpoint_alignment": endpoint,
        "writer_health": writer_reason,
        "candidate_count": len(rows),
        "valid_sample_count": len(valid),
        "rejected_counts": dict(rejected),
        "runnable_to_sched_in_ms": {
            "p50": percentile(runnable_values, 0.50),
            "p95": percentile(runnable_values, 0.95),
            "max": max(runnable_values) if runnable_values else None,
        },
        "scheduler_stats_expected": scheduler_stats_expected,
        "scheduler_stats": scheduler_stats_info,
        "interpretation_boundary": (
            "The ledger identifies visible CPU occupants while TimingWheel was runnable. "
            "sched_stat_runtime adds observed runtime and nearby vruntime samples, but "
            "does not expose the exact pick_next_task_fair runqueue ordering. IRQ time "
            "outside SCHED_EVENTS also remains unaccounted, and an occupant is not by "
            "itself proof of the scheduler decision's cause."
        ),
    }
    return summary, rows


def write_outputs(output_dir, summary, rows):
    output_dir.mkdir(parents=True, exist_ok=True)
    with open(output_dir / "summary.json", "w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    with open(output_dir / "runnable_episodes.json", "w", encoding="utf-8") as stream:
        json.dump(rows, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    flat_rows = []
    for row in rows:
        flat = {
            key: value for key, value in row.items()
            if key not in ("cpu_route", "category_ms", "occupants")
        }
        flat["cpu_route_json"] = json.dumps(row["cpu_route"], ensure_ascii=False, separators=(",", ":"))
        flat["category_ms_json"] = json.dumps(row["category_ms"], ensure_ascii=False, separators=(",", ":"))
        flat["occupants_json"] = json.dumps(row["occupants"], ensure_ascii=False, separators=(",", ":"))
        flat_rows.append(flat)
    with open(output_dir / "runnable_episodes.csv", "w", encoding="utf-8", newline="") as stream:
        if flat_rows:
            writer = csv.DictWriter(stream, fieldnames=list(flat_rows[0]))
            writer.writeheader()
            writer.writerows(flat_rows)


def main():
    parser = argparse.ArgumentParser(
        description="Analyze Control TimingWheel sleep-wakeup runnable delay"
    )
    parser.add_argument("--trace-dir", required=True)
    parser.add_argument("--nsys-dir", required=True)
    parser.add_argument("--output-dir")
    parser.add_argument("--period-threshold-ms", type=float, default=14.0)
    parser.add_argument("--runnable-threshold-ms", type=float, default=3.0)
    args = parser.parse_args()
    trace_dir = Path(args.trace_dir).resolve()
    nsys_dir = Path(args.nsys_dir).resolve()
    output_dir = (
        Path(args.output_dir).resolve() if args.output_dir
        else trace_dir / "analysis" / "control_runnable_delay"
    )
    summary, rows = analyze(
        trace_dir, nsys_dir, args.period_threshold_ms,
        args.runnable_threshold_ms,
    )
    write_outputs(output_dir, summary, rows)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if not summary["quality_pass"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
