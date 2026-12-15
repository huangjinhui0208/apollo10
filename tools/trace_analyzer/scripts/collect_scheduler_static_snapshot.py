#!/usr/bin/env python3

"""Capture a pre-run, read-only scheduler configuration snapshot."""

import argparse
import datetime
import json
import os
import platform
import time
from pathlib import Path


POLICY_NAMES = {
    0: "SCHED_OTHER",
    1: "SCHED_FIFO",
    2: "SCHED_RR",
    3: "SCHED_BATCH",
    5: "SCHED_IDLE",
    6: "SCHED_DEADLINE",
}


def read_text(path):
    try:
        return Path(path).read_text(encoding="utf-8", errors="replace").strip()
    except (FileNotFoundError, PermissionError, ProcessLookupError, OSError):
        return None


def parse_status(path):
    text = read_text(path)
    if text is None:
        return None
    result = {}
    for line in text.splitlines():
        if ":" not in line:
            continue
        key, value = line.split(":", 1)
        result[key] = value.strip()
    return result


def parse_cgroup_membership(path):
    text = read_text(path)
    rows = []
    if not text:
        return rows
    for line in text.splitlines():
        parts = line.split(":", 2)
        if len(parts) != 3:
            continue
        hierarchy, controllers, group_path = parts
        rows.append({
            "hierarchy": hierarchy,
            "controllers": [item for item in controllers.split(",") if item],
            "path": group_path,
        })
    return rows


def parse_cgroup_mounts():
    text = read_text("/proc/self/mountinfo") or ""
    mounts = []
    for line in text.splitlines():
        if " - " not in line:
            continue
        before, after = line.split(" - ", 1)
        left = before.split()
        right = after.split()
        if len(left) < 5 or len(right) < 3:
            continue
        fs_type = right[0]
        if fs_type not in ("cgroup", "cgroup2"):
            continue
        mounts.append({
            "version": 2 if fs_type == "cgroup2" else 1,
            "root": left[3],
            "mount_point": left[4],
            "controllers": right[2].split(",") if fs_type == "cgroup" else [],
        })
    return mounts


def resolve_cgroup_path(membership, mounts):
    candidates = []
    member_controllers = set(membership["controllers"])
    for mount in mounts:
        if member_controllers and mount["version"] != 1:
            continue
        if not member_controllers and mount["version"] != 2:
            continue
        if mount["version"] == 1 and not (
            member_controllers & set(mount["controllers"])
        ):
            continue
        root = mount["root"].rstrip("/") or "/"
        group_path = membership["path"]
        if root == "/":
            relative = group_path.lstrip("/")
        elif group_path == root:
            relative = ""
        elif group_path.startswith(root + "/"):
            relative = group_path[len(root):].lstrip("/")
        else:
            continue
        candidates.append(Path(mount["mount_point"]) / relative)
    return candidates


def read_cgroup_cpu_config(membership, mounts):
    file_names = (
        "cpu.weight", "cpu.weight.nice", "cpu.max",
        "cpu.shares", "cpu.cfs_quota_us", "cpu.cfs_period_us",
        "cpuset.cpus", "cpuset.cpus.effective",
    )
    for directory in resolve_cgroup_path(membership, mounts):
        if not directory.is_dir():
            continue
        values = {}
        for name in file_names:
            value = read_text(directory / name)
            if value is not None:
                values[name] = value
        return {
            "resolved_path": str(directory),
            "cpu": values,
        }
    return {"resolved_path": None, "cpu": {}}


def compact_cpu_list(cpus):
    values = sorted(cpus)
    if not values:
        return ""
    ranges = []
    start = previous = values[0]
    for value in values[1:]:
        if value == previous + 1:
            previous = value
            continue
        ranges.append(str(start) if start == previous else f"{start}-{previous}")
        start = previous = value
    ranges.append(str(start) if start == previous else f"{start}-{previous}")
    return ",".join(ranges)


def scheduler_fields(tid):
    result = {}
    try:
        policy = os.sched_getscheduler(tid)
        result["policy"] = policy
        result["policy_name"] = POLICY_NAMES.get(policy, f"UNKNOWN({policy})")
    except (PermissionError, ProcessLookupError, OSError) as error:
        result["policy_error"] = str(error)
    try:
        result["rt_priority"] = os.sched_getparam(tid).sched_priority
    except (PermissionError, ProcessLookupError, OSError) as error:
        result["rt_priority_error"] = str(error)
    try:
        result["nice"] = os.getpriority(os.PRIO_PROCESS, tid)
    except (PermissionError, ProcessLookupError, OSError) as error:
        result["nice_error"] = str(error)
    try:
        affinity = os.sched_getaffinity(tid)
        result["cpu_affinity"] = compact_cpu_list(affinity)
        result["cpu_affinity_count"] = len(affinity)
    except (PermissionError, ProcessLookupError, OSError) as error:
        result["cpu_affinity_error"] = str(error)
    return result


def process_row(pid, status, memberships):
    cmdline = read_text(f"/proc/{pid}/cmdline")
    return {
        "pid": pid,
        "name": status.get("Name"),
        "cmdline": (cmdline or "").replace("\0", " ").strip(),
        "cgroups": memberships,
    }


def thread_row(pid, tid, status, memberships):
    row = {
        "pid": pid,
        "tid": tid,
        "name": status.get("Name"),
        "state": status.get("State"),
        "status_cpu_affinity": status.get("Cpus_allowed_list"),
        "cgroups": memberships,
    }
    row.update(scheduler_fields(tid))
    return row


def capture(control_pid, timer_tid, capture_phase):
    started_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    mounts = parse_cgroup_mounts()
    processes = []
    threads = []
    cgroup_configs = {}
    proc_root = Path("/proc")
    process_dirs = sorted(
        (path for path in proc_root.iterdir() if path.name.isdigit()),
        key=lambda path: int(path.name),
    )
    for process_dir in process_dirs:
        pid = int(process_dir.name)
        process_status = parse_status(process_dir / "status")
        if process_status is None:
            continue
        process_memberships = parse_cgroup_membership(process_dir / "cgroup")
        processes.append(process_row(pid, process_status, process_memberships))
        for membership in process_memberships:
            key = "{}:{}:{}".format(
                membership["hierarchy"],
                ",".join(membership["controllers"]),
                membership["path"],
            )
            if key not in cgroup_configs:
                cgroup_configs[key] = {
                    **membership,
                    **read_cgroup_cpu_config(membership, mounts),
                }
        task_root = process_dir / "task"
        try:
            task_dirs = sorted(
                (path for path in task_root.iterdir() if path.name.isdigit()),
                key=lambda path: int(path.name),
            )
        except (FileNotFoundError, PermissionError, ProcessLookupError, OSError):
            continue
        for task_dir in task_dirs:
            tid = int(task_dir.name)
            status = parse_status(task_dir / "status")
            if status is None:
                continue
            memberships = parse_cgroup_membership(task_dir / "cgroup")
            threads.append(thread_row(pid, tid, status, memberships))

    target_threads = [row for row in threads if row["tid"] == timer_tid]
    control_threads = [row for row in threads if row["pid"] == control_pid]
    finished_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    return {
        "schema_version": 1,
        "capture_phase": capture_phase,
        "captured_at": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "capture_monotonic_raw_ns": started_ns,
        "collection_duration_ms": (finished_ns - started_ns) / 1e6,
        "kernel_release": platform.release(),
        "online_cpu_count": os.cpu_count(),
        "sched_autogroup_enabled": read_text(
            "/proc/sys/kernel/sched_autogroup_enabled"
        ),
        "control_pid": control_pid,
        "timer_tid": timer_tid,
        "target_present": len(target_threads) == 1,
        "timer_thread": target_threads[0] if len(target_threads) == 1 else None,
        "control_thread_count": len(control_threads),
        "process_count": len(processes),
        "thread_count": len(threads),
        "cgroup_mounts": mounts,
        "cgroup_cpu_configs": cgroup_configs,
        "processes": processes,
        "threads": threads,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--control-pid", required=True, type=int)
    parser.add_argument("--timer-tid", required=True, type=int)
    parser.add_argument("--output", required=True)
    parser.add_argument("--capture-phase", default="unspecified")
    args = parser.parse_args()
    result = capture(args.control_pid, args.timer_tid, args.capture_phase)
    output_path = Path(args.output).resolve()
    output_path.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({
        "output": str(output_path),
        "target_present": result["target_present"],
        "process_count": result["process_count"],
        "thread_count": result["thread_count"],
        "control_thread_count": result["control_thread_count"],
        "collection_duration_ms": result["collection_duration_ms"],
        "timer_thread": result["timer_thread"],
    }, ensure_ascii=False, indent=2))
    return 0 if result["target_present"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
