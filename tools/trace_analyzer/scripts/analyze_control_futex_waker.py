#!/usr/bin/env python3

"""Attribute Control TimingWheel futex waits to the exact futex WAKE caller."""

import argparse
import csv
import json
import sqlite3
from pathlib import Path


WAKE_COMMANDS = ("WAKE", "WAKE_BITSET", "WAKE_OP")


def read_json(path):
    with open(path, "r", encoding="utf-8") as stream:
        return json.load(stream)


def normalize_uaddr(value):
    value = (value or "").strip().lower()
    return value[2:] if value.startswith("0x") else value


def optional_int(value):
    return int(value) if value not in (None, "") else None


def load_episodes(path):
    rows = []
    if not path.exists() or path.stat().st_size == 0:
        return rows
    integers = {
        "out_raw_ns", "in_raw_ns", "waking_raw_ns", "waking_waker_pid",
        "waking_waker_tid", "wakeup_raw_ns", "wakeup_waker_pid",
        "wakeup_waker_tid", "cpu_out", "cpu_in",
    }
    with open(path, "r", encoding="utf-8", newline="") as stream:
        for raw in csv.DictReader(stream):
            row = dict(raw)
            for key in integers:
                row[key] = optional_int(row.get(key))
            row["futex_uaddr"] = normalize_uaddr(row.get("futex_uaddr"))
            rows.append(row)
    return rows


def overlap_ns(left_start, left_end, right_start, right_end):
    if None in (left_start, left_end, right_start, right_end):
        return 0
    return max(0, min(left_end, right_end) - max(left_start, right_start))


def select_wait_episode(anomaly, episodes):
    start = anomaly.get("max_notify_start_ns")
    end = anomaly.get("max_notify_end_ns")
    expected_uaddr = normalize_uaddr(
        anomaly.get("notify_timer_state_futex_uaddr")
    )
    candidates = []
    for row in episodes:
        if row.get("syscall_name") != "futex":
            continue
        if row.get("futex_command") not in ("WAIT", "WAIT_BITSET"):
            continue
        if expected_uaddr and row["futex_uaddr"] != expected_uaddr:
            continue
        overlap = overlap_ns(
            start, end, row.get("out_raw_ns"), row.get("in_raw_ns")
        )
        if overlap > 0:
            candidates.append((overlap, row))
    return max(candidates, key=lambda item: item[0])[1] if candidates else None


def load_wakes(connection, uaddr, start_ns, end_ns):
    placeholders = ",".join("?" for _ in WAKE_COMMANDS)
    query = (
        "SELECT enter_raw_ns, exit_raw_ns, cpu, pid, tid, uaddr, op_raw, "
        "command, private, realtime, result FROM futex "
        "WHERE uaddr = ? AND command IN ({}) "
        "AND enter_raw_ns BETWEEN ? AND ? ORDER BY enter_raw_ns"
    ).format(placeholders)
    parameters = [uaddr, *WAKE_COMMANDS, start_ns, end_ns]
    columns = [
        "enter_raw_ns", "exit_raw_ns", "cpu", "pid", "tid", "uaddr",
        "op_raw", "command", "private", "realtime", "result",
    ]
    return [
        dict(zip(columns, row))
        for row in connection.execute(query, parameters)
    ]


def select_wake(wait, wakes):
    waking_ns = wait.get("waking_raw_ns") or wait.get("wakeup_raw_ns")
    waker_tid = wait.get("waking_waker_tid") or wait.get("wakeup_waker_tid")
    ranked = []
    for wake in wakes:
        positive_result = wake.get("result") is not None and wake["result"] > 0
        same_tid = waker_tid is not None and wake["tid"] == waker_tid
        ordered = (
            waking_ns is not None
            and wake["enter_raw_ns"] <= waking_ns
            and (wake.get("exit_raw_ns") is None or waking_ns <= wake["exit_raw_ns"])
        )
        delta = (
            abs(waking_ns - wake["enter_raw_ns"])
            if waking_ns is not None else 2**63 - 1
        )
        ranked.append(((same_tid, positive_result, ordered, -delta), wake))
    return max(ranked, key=lambda item: item[0])[1] if ranked else None


def thread_identity(snapshot, tid):
    if not snapshot or tid is None:
        return None
    for row in snapshot.get("threads", []):
        if row.get("tid") == tid:
            return {
                "pid": row.get("pid"),
                "tid": tid,
                "name": row.get("name"),
                "policy_name": row.get("policy_name"),
                "nice": row.get("nice"),
                "rt_priority": row.get("rt_priority"),
                "cpu_affinity": row.get("cpu_affinity"),
            }
    return None


def correlate(anomalies, episodes, connection, snapshot=None):
    results = []
    for anomaly in anomalies:
        if anomaly.get("notify_timer_state_futex_command") not in (
            "WAIT", "WAIT_BITSET"
        ):
            continue
        wait = select_wait_episode(anomaly, episodes)
        item = {
            "previous_trace_id": anomaly.get("previous_trace_id"),
            "current_trace_id": anomaly.get("current_trace_id"),
            "period_ms": anomaly.get("period_ms"),
            "notify_event_id": anomaly.get("max_notify_event_id"),
            "notify_start_ns": anomaly.get("max_notify_start_ns"),
            "notify_end_ns": anomaly.get("max_notify_end_ns"),
            "notify_wall_ms": anomaly.get("max_notify_wall_ms"),
            "wait_found": wait is not None,
            "strong_match": False,
        }
        if wait is None:
            item["match_status"] = "notify_wait_episode_not_found"
            results.append(item)
            continue
        waking_ns = wait.get("waking_raw_ns") or wait.get("wakeup_raw_ns")
        waker_tid = wait.get("waking_waker_tid") or wait.get("wakeup_waker_tid")
        wakes = load_wakes(
            connection, wait["futex_uaddr"],
            wait["out_raw_ns"] - 100_000,
            wait["in_raw_ns"] + 100_000,
        )
        wake = select_wake(wait, wakes)
        item.update({
            "wait_uaddr": wait["futex_uaddr"],
            "wait_out_ns": wait["out_raw_ns"],
            "wait_in_ns": wait["in_raw_ns"],
            "wait_duration_ms": (
                (wait["in_raw_ns"] - wait["out_raw_ns"]) / 1e6
            ),
            "sched_waking_ns": waking_ns,
            "sched_waking_waker_pid": (
                wait.get("waking_waker_pid") or wait.get("wakeup_waker_pid")
            ),
            "sched_waking_waker_tid": waker_tid,
            "wake_candidate_count": len(wakes),
        })
        if wake is None:
            item["match_status"] = "same_address_wake_not_found"
            results.append(item)
            continue
        same_tid = wake["tid"] == waker_tid
        positive_result = wake.get("result") is not None and wake["result"] > 0
        ordered = (
            waking_ns is not None
            and wake["enter_raw_ns"] <= waking_ns
            and (wake.get("exit_raw_ns") is None or waking_ns <= wake["exit_raw_ns"])
        )
        strong = same_tid and positive_result and ordered
        item.update({
            "wake_enter_ns": wake["enter_raw_ns"],
            "wake_exit_ns": wake.get("exit_raw_ns"),
            "wake_pid": wake["pid"],
            "wake_tid": wake["tid"],
            "wake_cpu": wake["cpu"],
            "wake_command": wake["command"],
            "wake_result": wake.get("result"),
            "wake_to_sched_waking_us": (
                (waking_ns - wake["enter_raw_ns"]) / 1e3
                if waking_ns is not None else None
            ),
            "same_tid_as_sched_waker": same_tid,
            "positive_wake_result": positive_result,
            "sched_waking_inside_wake_syscall": ordered,
            "strong_match": strong,
            "match_status": "strong" if strong else "candidate_not_proven",
            "wake_thread": thread_identity(snapshot, wake["tid"]),
        })
        results.append(item)
    return results


def table_exists(connection, name):
    return connection.execute(
        "SELECT 1 FROM sqlite_master WHERE type='table' AND name=?", (name,)
    ).fetchone() is not None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace-dir", required=True)
    parser.add_argument("--nsys-dir", required=True)
    parser.add_argument("--output-dir")
    args = parser.parse_args()

    trace_dir = Path(args.trace_dir).resolve()
    nsys_dir = Path(args.nsys_dir).resolve()
    linked_dir = trace_dir / "analysis" / "linked_control"
    output_dir = (
        Path(args.output_dir).resolve() if args.output_dir else linked_dir
    )
    output_dir.mkdir(parents=True, exist_ok=True)
    anomalies_path = linked_dir / "control_period_anomalies.json"
    linked_summary_path = linked_dir / "summary.json"
    stats_path = nsys_dir / "scheduler_stats.sqlite"
    episodes_path = nsys_dir / "timer_state_episodes.csv"
    required = [anomalies_path, linked_summary_path, stats_path, episodes_path]
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise FileNotFoundError("missing prerequisite: " + ", ".join(missing))

    anomalies = read_json(anomalies_path)
    linked_summary = read_json(linked_summary_path)
    episodes = load_episodes(episodes_path)
    snapshot_path = nsys_dir / "scheduler_static_snapshot.json"
    snapshot = read_json(snapshot_path) if snapshot_path.exists() else None
    connection = sqlite3.connect(str(stats_path))
    if not table_exists(connection, "futex"):
        connection.close()
        raise RuntimeError(
            "scheduler_stats.sqlite has no futex table; capture a new run "
            "with the updated collector"
        )
    futex_count = connection.execute("SELECT COUNT(*) FROM futex").fetchone()[0]
    results = correlate(anomalies, episodes, connection, snapshot)
    connection.close()

    target_count = len(results)
    strong_count = sum(row["strong_match"] for row in results)
    source_quality = linked_summary.get("quality", {})
    quality_checks = {
        "linked_health_pass": bool(source_quality.get("health_pass")),
        "target_perf_quality_pass": bool(
            source_quality.get("target_perf_quality_pass")
        ),
        "cross_source_alignment_valid": bool(
            source_quality.get("cross_source_alignment_valid")
        ),
        "futex_syscalls_present": futex_count > 0,
    }
    summary = {
        "quality_pass": all(quality_checks.values()),
        "quality_checks": quality_checks,
        "scheduler_stats": str(stats_path),
        "futex_syscall_count": futex_count,
        "notify_futex_wait_anomaly_count": target_count,
        "strong_waker_match_count": strong_count,
        "strong_waker_match_rate": (
            strong_count / target_count if target_count else None
        ),
        "target_anomaly_observed": target_count > 0,
        "conclusion_available": strong_count > 0,
        "unmatched_status_counts": {
            status: sum(row["match_status"] == status for row in results)
            for status in sorted({row["match_status"] for row in results})
            if status != "strong"
        },
    }
    with open(output_dir / "control_futex_wakers.json", "w", encoding="utf-8") as stream:
        json.dump(results, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    fields = sorted({key for row in results for key in row if key != "wake_thread"})
    with open(output_dir / "control_futex_wakers.csv", "w", encoding="utf-8", newline="") as stream:
        if fields:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            for row in results:
                writer.writerow({key: row.get(key) for key in fields})
    with open(output_dir / "control_futex_waker_summary.json", "w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
