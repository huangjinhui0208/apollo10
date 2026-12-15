#!/usr/bin/env python3

"""Build a target-TID scheduler/wakeup/syscall ledger from perf.data.

The perf capture must use ``--clockid monotonic_raw``.  Output timestamps are
therefore directly comparable with Apollo ``mono_ns`` without a fitted offset.
"""

import argparse
import csv
import json
import re
import sqlite3
import subprocess
from collections import Counter
from pathlib import Path


LINE_RE = re.compile(
    # perf can emit the event context as -1/-1 when sched_switch is written
    # while the previous task is exiting (prev_state=X).  The trace payload
    # still contains the real prev/next PIDs and must not be discarded.
    r"^\s*(?P<comm>.*?)\s+(?P<pid>-?\d+)/(?P<tid>-?\d+)\s+"
    r"\[(?P<cpu>\d+)\]\s+(?P<seconds>\d+)\.(?P<fraction>\d+):\s+"
    r"(?P<event>[A-Za-z0-9_]+:[A-Za-z0-9_]+):\s*(?P<trace>.*)$"
)
SWITCH_RE = re.compile(
    r"prev_comm=(?P<prev_comm>.*?) prev_pid=(?P<prev_pid>\d+) "
    r"prev_prio=(?P<prev_prio>-?\d+) prev_state=(?P<prev_state>\S+) "
    r"==> next_comm=(?P<next_comm>.*?) next_pid=(?P<next_pid>\d+) "
    r"next_prio=(?P<next_prio>-?\d+)"
)
WAKE_RE = re.compile(
    r"comm=(?P<comm>.*?) pid=(?P<pid>\d+) prio=(?P<prio>-?\d+) "
    r"target_cpu=(?P<target_cpu>\d+)"
)
MIGRATE_RE = re.compile(
    r"comm=(?P<comm>.*?) pid=(?P<pid>\d+) prio=(?P<prio>-?\d+) "
    r"orig_cpu=(?P<orig_cpu>\d+) dest_cpu=(?P<dest_cpu>\d+)"
)
STAT_WAIT_RE = re.compile(
    r"comm=(?P<comm>.*?) pid=(?P<pid>\d+) delay=(?P<delay>\d+) \[ns\]"
)
STAT_RUNTIME_RE = re.compile(
    r"comm=(?P<comm>.*?) pid=(?P<pid>\d+) runtime=(?P<runtime>\d+) "
    r"\[ns\] vruntime=(?P<vruntime>\d+) \[ns\]"
)
ENTER_RE = re.compile(r"NR (?P<nr>\d+) \((?P<args>.*)\)$")
EXIT_RE = re.compile(r"NR (?P<nr>\d+) = (?P<result>.*)$")

SYSCALL_NAMES = {
    98: "futex",
    115: "clock_nanosleep",
}
FUTEX_COMMANDS = {
    0: "WAIT",
    1: "WAKE",
    2: "FD",
    3: "REQUEUE",
    4: "CMP_REQUEUE",
    5: "WAKE_OP",
    6: "LOCK_PI",
    7: "UNLOCK_PI",
    8: "TRYLOCK_PI",
    9: "WAIT_BITSET",
    10: "WAKE_BITSET",
    11: "WAIT_REQUEUE_PI",
    12: "CMP_REQUEUE_PI",
    13: "LOCK_PI2",
}


class SchedulerStatsWriter:
    """Stream high-rate scheduler statistics into an indexed SQLite file."""

    def __init__(self, path, batch_size=10_000):
        self.path = Path(path)
        self.connection = sqlite3.connect(str(self.path))
        self.connection.executescript(
            """
            PRAGMA journal_mode=OFF;
            PRAGMA synchronous=OFF;
            PRAGMA temp_store=MEMORY;
            CREATE TABLE runtime (
                raw_ns INTEGER NOT NULL,
                cpu INTEGER NOT NULL,
                tid INTEGER NOT NULL,
                runtime_ns INTEGER NOT NULL,
                -- The tracepoint exposes vruntime as u64. Values close to
                -- UINT64_MAX are valid, but SQLite INTEGER is signed int64.
                -- Decimal text preserves the raw kernel value exactly.
                vruntime_ns TEXT NOT NULL
            );
            CREATE TABLE wait (
                raw_ns INTEGER NOT NULL,
                cpu INTEGER NOT NULL,
                tid INTEGER NOT NULL,
                delay_ns INTEGER NOT NULL
            );
            CREATE TABLE futex (
                enter_raw_ns INTEGER NOT NULL,
                exit_raw_ns INTEGER,
                cpu INTEGER NOT NULL,
                pid INTEGER NOT NULL,
                tid INTEGER NOT NULL,
                uaddr TEXT NOT NULL,
                op_raw INTEGER,
                command TEXT,
                private INTEGER,
                realtime INTEGER,
                result INTEGER
            );
            """
        )
        self.batch_size = batch_size
        self.runtime_buffer = []
        self.wait_buffer = []
        self.futex_buffer = []
        self.runtime_count = 0
        self.wait_count = 0
        self.futex_count = 0
        self.wait_delays = []

    def add_runtime(self, row):
        self.runtime_buffer.append((
            row["raw_ns"], row["cpu"], row["tid"],
            row["runtime_ns"], str(row["vruntime_ns"]),
        ))
        self.runtime_count += 1
        if len(self.runtime_buffer) >= self.batch_size:
            self._flush_runtime()

    def add_wait(self, row):
        self.wait_buffer.append((
            row["raw_ns"], row["cpu"], row["tid"], row["delay_ns"],
        ))
        self.wait_count += 1
        self.wait_delays.append(row["delay_ns"])
        if len(self.wait_buffer) >= self.batch_size:
            self._flush_wait()

    def add_futex(self, row):
        self.futex_buffer.append((
            row["enter_raw_ns"], row.get("exit_raw_ns"), row["cpu"],
            row["pid"], row["tid"], row["uaddr"], row.get("op_raw"),
            row.get("command"), int(bool(row.get("private"))),
            int(bool(row.get("realtime"))), row.get("result"),
        ))
        self.futex_count += 1
        if len(self.futex_buffer) >= self.batch_size:
            self._flush_futex()

    def _flush_runtime(self):
        if self.runtime_buffer:
            self.connection.executemany(
                "INSERT INTO runtime VALUES (?, ?, ?, ?, ?)",
                self.runtime_buffer,
            )
            self.runtime_buffer.clear()

    def _flush_wait(self):
        if self.wait_buffer:
            self.connection.executemany(
                "INSERT INTO wait VALUES (?, ?, ?, ?)", self.wait_buffer
            )
            self.wait_buffer.clear()

    def _flush_futex(self):
        if self.futex_buffer:
            self.connection.executemany(
                "INSERT INTO futex VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                self.futex_buffer,
            )
            self.futex_buffer.clear()

    def close(self):
        self._flush_runtime()
        self._flush_wait()
        self._flush_futex()
        self.connection.executescript(
            """
            CREATE INDEX runtime_tid_time ON runtime(tid, raw_ns);
            CREATE INDEX wait_tid_time ON wait(tid, raw_ns);
            CREATE INDEX futex_address_time ON futex(uaddr, enter_raw_ns);
            CREATE INDEX futex_tid_time ON futex(tid, enter_raw_ns);
            """
        )
        self.connection.commit()
        self.connection.close()


def add_scheduler_stat(scheduler_stats, kind, row):
    if scheduler_stats is None:
        return
    method = getattr(scheduler_stats, "add_{}".format(kind), None)
    if method is not None:
        method(row)
    else:
        scheduler_stats.setdefault(kind, []).append(row)


def percentile(values, quantile):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[int((len(ordered) - 1) * quantile)]


def timestamp_ns(seconds, fraction):
    return int(seconds) * 1_000_000_000 + int(fraction[:9].ljust(9, "0"))


def parse_perf_line(line):
    match = LINE_RE.match(line.rstrip())
    if not match:
        return None
    row = match.groupdict()
    return {
        "comm": row["comm"].strip(),
        "pid": int(row["pid"]),
        "tid": int(row["tid"]),
        "cpu": int(row["cpu"]),
        "raw_ns": timestamp_ns(row["seconds"], row["fraction"]),
        "event": row["event"],
        "trace": row["trace"],
    }


def split_args(raw):
    return [value.strip() for value in raw.split(",")] if raw else []


def parse_hex(value):
    try:
        return int(value, 16)
    except (TypeError, ValueError):
        return None


def parse_syscall_result(value):
    value = (value or "").strip()
    try:
        return int(value, 0)
    except ValueError:
        try:
            return int(value, 16)
        except ValueError:
            return None


def syscall_details(nr, args):
    result = {
        "syscall_nr": nr,
        "syscall_name": SYSCALL_NAMES.get(nr, "syscall_{}".format(nr)),
        "futex_uaddr": None,
        "futex_op_raw": None,
        "futex_command": None,
        "futex_private": None,
        "futex_realtime": None,
    }
    if nr == 98 and len(args) >= 2:
        operation = parse_hex(args[1])
        result["futex_uaddr"] = args[0]
        result["futex_op_raw"] = operation
        if operation is not None:
            result["futex_command"] = FUTEX_COMMANDS.get(
                operation & 0x7F, "UNKNOWN"
            )
            result["futex_private"] = bool(operation & 0x80)
            result["futex_realtime"] = bool(operation & 0x100)
    return result


def analyze_lines(lines, timer_tid, scheduler_stats=None):
    event_counts = Counter()
    state_counts = Counter()
    syscall_counts = Counter()
    futex_counts = Counter()
    waker_counts = Counter()
    episodes = []
    active_syscall = None
    active_futex = {}
    futex_enter_overwrite = 0
    futex_exit_without_enter = 0
    open_episode = None
    first_ns = None
    last_ns = None
    unmatched_in = 0
    replaced_out = 0

    for line in lines:
        row = parse_perf_line(line)
        if row is None:
            continue
        event_counts[row["event"]] += 1
        first_ns = row["raw_ns"] if first_ns is None else min(first_ns, row["raw_ns"])
        last_ns = row["raw_ns"] if last_ns is None else max(last_ns, row["raw_ns"])

        if row["event"] == "sched:sched_stat_wait":
            match = STAT_WAIT_RE.match(row["trace"])
            if match and int(match.group("pid")) == timer_tid:
                add_scheduler_stat(scheduler_stats, "wait", {
                    "raw_ns": row["raw_ns"],
                    "cpu": row["cpu"],
                    "comm": match.group("comm"),
                    "tid": int(match.group("pid")),
                    "delay_ns": int(match.group("delay")),
                })
            continue

        if row["event"] == "sched:sched_stat_runtime":
            match = STAT_RUNTIME_RE.match(row["trace"])
            if match:
                add_scheduler_stat(scheduler_stats, "runtime", {
                    "raw_ns": row["raw_ns"],
                    "cpu": row["cpu"],
                    "comm": match.group("comm"),
                    "tid": int(match.group("pid")),
                    "runtime_ns": int(match.group("runtime")),
                    "vruntime_ns": int(match.group("vruntime")),
                })
            continue

        if row["event"] == "raw_syscalls:sys_enter":
            match = ENTER_RE.match(row["trace"])
            if match:
                nr = int(match.group("nr"))
                args = split_args(match.group("args"))
                details = syscall_details(nr, args)
                if row["tid"] == timer_tid:
                    active_syscall = dict(details)
                    active_syscall["syscall_enter_raw_ns"] = row["raw_ns"]
                if nr == 98 and details["futex_uaddr"]:
                    if row["tid"] in active_futex:
                        futex_enter_overwrite += 1
                    uaddr = details["futex_uaddr"].lower()
                    if uaddr.startswith("0x"):
                        uaddr = uaddr[2:]
                    active_futex[row["tid"]] = {
                        "enter_raw_ns": row["raw_ns"],
                        "exit_raw_ns": None,
                        "cpu": row["cpu"],
                        "pid": row["pid"],
                        "tid": row["tid"],
                        "uaddr": uaddr,
                        "op_raw": details["futex_op_raw"],
                        "command": details["futex_command"],
                        "private": details["futex_private"],
                        "realtime": details["futex_realtime"],
                        "result": None,
                    }
            continue

        if row["event"] == "raw_syscalls:sys_exit":
            match = EXIT_RE.match(row["trace"])
            if match:
                nr = int(match.group("nr"))
                if row["tid"] == timer_tid and active_syscall is not None:
                    if nr == active_syscall["syscall_nr"]:
                        active_syscall = None
                if nr == 98:
                    futex = active_futex.pop(row["tid"], None)
                    if futex is None:
                        futex_exit_without_enter += 1
                    else:
                        futex["exit_raw_ns"] = row["raw_ns"]
                        futex["result"] = parse_syscall_result(
                            match.group("result")
                        )
                        add_scheduler_stat(scheduler_stats, "futex", futex)
            continue

        if row["event"] in ("sched:sched_waking", "sched:sched_wakeup"):
            match = WAKE_RE.match(row["trace"])
            if not match or int(match.group("pid")) != timer_tid:
                continue
            if open_episode is not None:
                prefix = "waking" if row["event"].endswith("waking") else "wakeup"
                open_episode[prefix + "_raw_ns"] = row["raw_ns"]
                open_episode[prefix + "_waker_comm"] = row["comm"]
                open_episode[prefix + "_waker_pid"] = row["pid"]
                open_episode[prefix + "_waker_tid"] = row["tid"]
                open_episode[prefix + "_cpu"] = row["cpu"]
                open_episode[prefix + "_target_cpu"] = int(match.group("target_cpu"))
            continue

        if row["event"] == "sched:sched_migrate_task":
            match = MIGRATE_RE.match(row["trace"])
            if not match or int(match.group("pid")) != timer_tid:
                continue
            if open_episode is not None:
                open_episode["migrations"].append({
                    "raw_ns": row["raw_ns"],
                    "orig_cpu": int(match.group("orig_cpu")),
                    "dest_cpu": int(match.group("dest_cpu")),
                })
            continue

        if row["event"] != "sched:sched_switch":
            continue
        match = SWITCH_RE.match(row["trace"])
        if not match:
            continue
        switch = match.groupdict()
        prev_pid = int(switch["prev_pid"])
        next_pid = int(switch["next_pid"])

        if prev_pid == timer_tid:
            if open_episode is not None:
                replaced_out += 1
            open_episode = {
                "out_raw_ns": row["raw_ns"],
                "in_raw_ns": None,
                "duration_ns": None,
                "duration_ms": None,
                "cpu_out": row["cpu"],
                "cpu_in": None,
                "prev_state": switch["prev_state"],
                "switch_to_comm": switch["next_comm"],
                "switch_to_pid": next_pid,
                "switch_to_prio": int(switch["next_prio"]),
                "resume_from_comm": None,
                "resume_from_pid": None,
                "resume_from_prio": None,
                "waking_raw_ns": None,
                "waking_waker_comm": None,
                "waking_waker_pid": None,
                "waking_waker_tid": None,
                "waking_cpu": None,
                "waking_target_cpu": None,
                "wakeup_raw_ns": None,
                "wakeup_waker_comm": None,
                "wakeup_waker_pid": None,
                "wakeup_waker_tid": None,
                "wakeup_cpu": None,
                "wakeup_target_cpu": None,
                "sleep_to_waking_ns": None,
                "runnable_to_in_ns": None,
                "syscall_nr": None,
                "syscall_name": None,
                "syscall_enter_raw_ns": None,
                "futex_uaddr": None,
                "futex_op_raw": None,
                "futex_command": None,
                "futex_private": None,
                "futex_realtime": None,
                "migrations": [],
                "migration_count": 0,
                "migrations_json": "[]",
            }
            if active_syscall is not None:
                open_episode.update(active_syscall)
            continue

        if next_pid != timer_tid:
            continue
        if open_episode is None:
            unmatched_in += 1
            continue
        open_episode["in_raw_ns"] = row["raw_ns"]
        open_episode["duration_ns"] = row["raw_ns"] - open_episode["out_raw_ns"]
        open_episode["duration_ms"] = open_episode["duration_ns"] / 1e6
        open_episode["cpu_in"] = row["cpu"]
        open_episode["resume_from_comm"] = switch["prev_comm"]
        open_episode["resume_from_pid"] = prev_pid
        open_episode["resume_from_prio"] = int(switch["prev_prio"])
        wake_ns = open_episode.get("waking_raw_ns") or open_episode.get("wakeup_raw_ns")
        if wake_ns is not None:
            open_episode["sleep_to_waking_ns"] = wake_ns - open_episode["out_raw_ns"]
            open_episode["runnable_to_in_ns"] = row["raw_ns"] - wake_ns
        elif open_episode["prev_state"].startswith("R"):
            open_episode["runnable_to_in_ns"] = open_episode["duration_ns"]
        open_episode["migration_count"] = len(open_episode["migrations"])
        open_episode["migrations_json"] = json.dumps(
            open_episode["migrations"], separators=(",", ":")
        )
        del open_episode["migrations"]
        episodes.append(open_episode)
        state_counts[open_episode["prev_state"]] += 1
        syscall_counts[open_episode["syscall_name"] or "none"] += 1
        if open_episode["futex_command"]:
            futex_counts[open_episode["futex_command"]] += 1
        waker = open_episode.get("waking_waker_comm") or open_episode.get("wakeup_waker_comm")
        if waker:
            waker_counts[waker] += 1
        open_episode = None

    metadata = {
        "event_counts": dict(event_counts),
        "first_raw_ns": first_ns,
        "last_raw_ns": last_ns,
        "analysis_duration_ns": (
            last_ns - first_ns if first_ns is not None and last_ns is not None else 0
        ),
        "episode_count": len(episodes),
        "unmatched_sched_in": unmatched_in,
        "replaced_sched_out": replaced_out,
        "open_episode_at_end": open_episode is not None,
        "futex_open_at_end": len(active_futex),
        "futex_enter_overwrite": futex_enter_overwrite,
        "futex_exit_without_enter": futex_exit_without_enter,
        "prev_state_counts": dict(state_counts),
        "syscall_at_switch_out_counts": dict(syscall_counts),
        "futex_command_at_switch_out_counts": dict(futex_counts),
        "waker_counts": dict(waker_counts),
    }
    return episodes, metadata


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--perf-data", required=True)
    parser.add_argument("--timer-tid", required=True, type=int)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--perf", default="/usr/local/bin/perf")
    args = parser.parse_args()

    perf_data = Path(args.perf_data).resolve()
    output_dir = Path(args.output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    process = subprocess.Popen(
        [
            args.perf, "script", "--ns", "-i", str(perf_data),
            "-F", "comm,pid,tid,time,cpu,event,trace",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    scheduler_stats_path = output_dir / "scheduler_stats.sqlite"
    if scheduler_stats_path.exists():
        scheduler_stats_path.unlink()
    scheduler_stats = SchedulerStatsWriter(scheduler_stats_path)
    episodes, metadata = analyze_lines(
        process.stdout, args.timer_tid, scheduler_stats=scheduler_stats
    )
    stderr = process.stderr.read()
    return_code = process.wait()
    if return_code != 0:
        scheduler_stats.close()
        raise RuntimeError("perf script failed: {}".format(stderr.strip()))
    scheduler_stats.close()

    fieldnames = list(episodes[0].keys()) if episodes else []
    with open(output_dir / "timer_state_episodes.csv", "w", encoding="utf-8", newline="") as stream:
        if fieldnames:
            writer = csv.DictWriter(stream, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(episodes)

    durations = [row["duration_ns"] for row in episodes]
    runnable = [
        row["runnable_to_in_ns"] for row in episodes
        if row["runnable_to_in_ns"] is not None
    ]
    local_gap_limit = max(1, int(len(episodes) * 0.0001))
    quality_checks = {
        "episodes_present": bool(episodes),
        "unmatched_sched_in_le_1": metadata["unmatched_sched_in"] <= 1,
        "replaced_sched_out_within_0_01pct": (
            metadata["replaced_sched_out"] <= local_gap_limit
        ),
    }
    metadata.update({
        # A system-wide trace can lose an isolated target switch at a boundary
        # without invalidating 36k otherwise paired episodes. Keep the global
        # loss gate quantitative; downstream analyzers must additionally prove
        # exact local overlap and complete CPU occupancy for every used sample.
        "quality_pass": all(quality_checks.values()),
        "quality_checks": quality_checks,
        "local_gap_limit": local_gap_limit,
        "clock": "CLOCK_MONOTONIC_RAW",
        "timer_tid": args.timer_tid,
        "perf_data": str(perf_data),
        "perf_data_bytes": perf_data.stat().st_size,
        "duration_ms": {
            "p50": percentile(durations, 0.50) / 1e6 if durations else None,
            "p99": percentile(durations, 0.99) / 1e6 if durations else None,
            "max": max(durations) / 1e6 if durations else None,
        },
        "runnable_to_in_ms": {
            "p50": percentile(runnable, 0.50) / 1e6 if runnable else None,
            "p99": percentile(runnable, 0.99) / 1e6 if runnable else None,
            "max": max(runnable) / 1e6 if runnable else None,
        },
        "long_wait_counts": {
            "ge_4ms": sum(value >= 4_000_000 for value in durations),
            "ge_8ms": sum(value >= 8_000_000 for value in durations),
        },
        "scheduler_stats": {
            "database": str(scheduler_stats_path),
            "database_bytes": scheduler_stats_path.stat().st_size,
            "wait_count": scheduler_stats.wait_count,
            "runtime_count": scheduler_stats.runtime_count,
            "futex_count": scheduler_stats.futex_count,
            "wait_delay_ms": {
                "p50": (
                    percentile(scheduler_stats.wait_delays, 0.50) / 1e6
                    if scheduler_stats.wait_delays else None
                ),
                "p99": (
                    percentile(scheduler_stats.wait_delays, 0.99) / 1e6
                    if scheduler_stats.wait_delays else None
                ),
                "max": (
                    max(scheduler_stats.wait_delays) / 1e6
                    if scheduler_stats.wait_delays else None
                ),
            },
        },
        "perf_script_warnings": [
            line for line in stderr.splitlines()
            if line and "not valid for" not in line and "Ignoring" not in line
        ],
    })
    with open(output_dir / "timer_state_quality.json", "w", encoding="utf-8") as stream:
        json.dump(metadata, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(json.dumps(metadata, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
