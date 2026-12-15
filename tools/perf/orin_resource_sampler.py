#!/usr/bin/env python3
"""Low-overhead Orin/Apollo resource collection supervisor.

The collector intentionally uses only the Python standard library.  It samples
Linux procfs/cgroup files in one process and owns the optional long-running
tegrastats and Linux perf subprocesses.  All data is written under one run
directory and is intended to be analyzed after collection.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import platform
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Iterable


CPU_FIELDS = (
    "user",
    "nice",
    "system",
    "idle",
    "iowait",
    "irq",
    "softirq",
    "steal",
)

DEFAULT_PERF_EVENTS = (
    "task-clock",
    "cycles",
    "instructions",
    "cache-references",
    "cache-misses",
    "branches",
    "branch-misses",
    "context-switches",
    "cpu-migrations",
    "page-faults",
)

DEFAULT_PROCESS_RE = (
    r"mainboard|cyber_|apollo|dreamview|planning|prediction|control|"
    r"perception|localization|routing|transform|monitor|canbus|guardian|"
    r"storytelling|relative_map|external_command|map_service|camera|lidar|radar"
)

NVMAP_GPU_MEMORY_PATH = Path("/sys/kernel/debug/nvmap/iovmm/maps")
NVMAP_TOTAL_MEMORY_PATH = Path("/sys/kernel/debug/nvmap/stats/total_memory")

STOP_EVENT = threading.Event()
NETWORK_SPEED_CACHE: dict[str, tuple[float | None, float]] = {}


def _signal_handler(_signum: int, _frame: object) -> None:
    STOP_EVENT.set()


def _read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except (OSError, PermissionError):
        return ""


def _path_is_file(path: Path) -> bool:
    try:
        return path.is_file()
    except (OSError, PermissionError):
        return False


def _read_number(path: Path) -> float | None:
    value = _read_text(path).strip()
    if not value or value == "max":
        return None
    try:
        return float(value)
    except ValueError:
        return None


def _safe_command(args: list[str], timeout_s: float = 3.0) -> dict:
    try:
        proc = subprocess.run(
            args,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        return {
            "command": args,
            "returncode": proc.returncode,
            "stdout": proc.stdout.strip(),
            "stderr": proc.stderr.strip(),
        }
    except (OSError, subprocess.SubprocessError) as exc:
        return {
            "command": args,
            "returncode": -1,
            "stdout": "",
            "stderr": str(exc),
        }


def _atomic_json(path: Path, payload: dict) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )
    os.replace(tmp, path)


class CsvSink:
    """Buffered CSV writer with explicit periodic flushing."""

    def __init__(
        self,
        path: Path,
        fieldnames: list[str],
        flush_interval_s: float,
    ) -> None:
        self.path = path
        self.fieldnames = fieldnames
        self.flush_interval_s = flush_interval_s
        self._file = path.open(
            "w",
            encoding="utf-8",
            newline="",
            buffering=256 * 1024,
        )
        self._writer = csv.DictWriter(self._file, fieldnames=fieldnames)
        self._writer.writeheader()
        self._last_flush = time.monotonic()
        self._lock = threading.Lock()

    def write(self, row: dict) -> None:
        with self._lock:
            self._writer.writerow({key: row.get(key, "") for key in self.fieldnames})
            now = time.monotonic()
            if now - self._last_flush >= self.flush_interval_s:
                self._file.flush()
                self._last_flush = now

    def flush(self) -> None:
        with self._lock:
            self._file.flush()

    def close(self) -> None:
        with self._lock:
            self._file.flush()
            self._file.close()


def read_proc_stat() -> dict[str, tuple[int, ...]]:
    result: dict[str, tuple[int, ...]] = {}
    for line in _read_text(Path("/proc/stat")).splitlines():
        parts = line.split()
        if not parts or not re.fullmatch(r"cpu(?:\d+)?", parts[0]):
            continue
        values: list[int] = []
        for value in parts[1:]:
            try:
                values.append(int(value))
            except ValueError:
                values.append(0)
        # guest and guest_nice are already included in user/nice.
        result[parts[0]] = tuple((values + [0] * 8)[:8])
    return result


def cpu_delta_rows(
    previous: dict[str, tuple[int, ...]],
    current: dict[str, tuple[int, ...]],
    wall_ns: int,
    mono_ns: int,
) -> list[dict]:
    rows: list[dict] = []
    for cpu, values in current.items():
        old = previous.get(cpu)
        if old is None:
            continue
        deltas = [max(0, values[i] - old[i]) for i in range(8)]
        total = sum(deltas)
        if total <= 0:
            continue
        idle_all = deltas[3] + deltas[4]
        row = {
            "wall_time_ns": wall_ns,
            "mono_time_ns": mono_ns,
            "cpu": "all" if cpu == "cpu" else cpu,
            "busy_pct": (total - idle_all) * 100.0 / total,
            "frequency_khz": "",
            "online": 1,
        }
        for idx, name in enumerate(CPU_FIELDS):
            row[f"{name}_pct"] = deltas[idx] * 100.0 / total
        if cpu != "cpu":
            cpu_dir = Path("/sys/devices/system/cpu") / cpu
            freq = _read_number(cpu_dir / "cpufreq/scaling_cur_freq")
            online_text = _read_text(cpu_dir / "online").strip()
            row["frequency_khz"] = "" if freq is None else int(freq)
            row["online"] = 0 if online_text == "0" else 1
        rows.append(row)
    return rows


def read_meminfo() -> dict[str, float]:
    values: dict[str, float] = {}
    for line in _read_text(Path("/proc/meminfo")).splitlines():
        if ":" not in line:
            continue
        key, value = line.split(":", 1)
        token = value.strip().split()
        if not token:
            continue
        try:
            # meminfo is normally in kB.
            values[key] = float(token[0]) / 1024.0
        except ValueError:
            continue
    if "NvMapMemUsed" not in values:
        nvmap_total_mb = read_nvmap_total_memory_mb()
        if nvmap_total_mb is not None:
            values["NvMapMemUsed"] = nvmap_total_mb
    return values


def read_nvmap_total_memory_mb() -> float | None:
    """Read total NvMap device allocation from debugfs, reported in bytes."""
    value = _read_number(NVMAP_TOTAL_MEMORY_PATH)
    return None if value is None else value / 1024.0 / 1024.0


def memory_row(mem: dict[str, float], wall_ns: int, mono_ns: int) -> dict:
    total = mem.get("MemTotal", 0.0)
    available = mem.get(
        "MemAvailable",
        mem.get("MemFree", 0.0)
        + mem.get("Buffers", 0.0)
        + mem.get("Cached", 0.0)
        + mem.get("SReclaimable", 0.0)
        - mem.get("Shmem", 0.0),
    )
    swap_total = mem.get("SwapTotal", 0.0)
    swap_free = mem.get("SwapFree", 0.0)
    return {
        "wall_time_ns": wall_ns,
        "mono_time_ns": mono_ns,
        "mem_total_mb": total,
        "mem_available_mb": available,
        "mem_used_mb": max(0.0, total - available),
        "mem_free_mb": mem.get("MemFree", 0.0),
        "buffers_mb": mem.get("Buffers", 0.0),
        "cached_mb": mem.get("Cached", 0.0),
        "sreclaimable_mb": mem.get("SReclaimable", 0.0),
        "shmem_mb": mem.get("Shmem", 0.0),
        "anon_pages_mb": mem.get("AnonPages", 0.0),
        "nvmap_mem_used_mb": mem.get("NvMapMemUsed", ""),
        "slab_mb": mem.get("Slab", 0.0),
        "dirty_mb": mem.get("Dirty", 0.0),
        "writeback_mb": mem.get("Writeback", 0.0),
        "swap_total_mb": swap_total,
        "swap_used_mb": max(0.0, swap_total - swap_free),
    }


def resolve_container_id(container: str) -> str:
    if not container:
        return ""
    result = _safe_command(
        ["docker", "inspect", "--format", "{{.Id}}", container],
        timeout_s=10,
    )
    if result.get("returncode") != 0:
        return ""
    value = str(result.get("stdout", "")).strip()
    return value if re.fullmatch(r"[0-9a-f]{12,64}", value) else ""


def _candidate_container_paths(root: Path, container_id: str) -> list[Path]:
    return [
        root / "docker" / container_id,
        root / "system.slice" / f"docker-{container_id}.scope",
    ]


def resolve_cgroup_target(
    container: str = "",
) -> dict[str, object] | None:
    """Resolve cgroup v2 or v1 controller paths.

    Jetson Linux commonly uses a hybrid layout with cgroup2 mounted under
    /sys/fs/cgroup/unified and v1 cpu/memory controllers mounted separately.
    """
    container_id = resolve_container_id(container)
    if container and not container_id:
        return None

    v2_roots = [Path("/sys/fs/cgroup"), Path("/sys/fs/cgroup/unified")]
    if container_id:
        for root in v2_roots:
            if not (root / "cgroup.controllers").is_file():
                continue
            for path in _candidate_container_paths(root, container_id):
                if (
                    (path / "cgroup.procs").is_file()
                    and (path / "cpu.stat").is_file()
                    and (path / "memory.current").is_file()
                ):
                    return {
                        "version": "v2",
                        "procs": path,
                        "cpu": path,
                        "memory": path,
                        "container_id": container_id,
                        "explicit": True,
                    }
    else:
        for root in v2_roots:
            if not (root / "cgroup.controllers").is_file():
                continue
            for line in _read_text(Path("/proc/self/cgroup")).splitlines():
                if not line.startswith("0::"):
                    continue
                rel = line.split("::", 1)[1].lstrip("/")
                path = root / rel
                if (path / "cgroup.procs").is_file():
                    return {
                        "version": "v2",
                        "procs": path,
                        "cpu": path,
                        "memory": path,
                        "container_id": "",
                        "explicit": False,
                    }

    cpu_root = Path("/sys/fs/cgroup/cpu,cpuacct")
    memory_root = Path("/sys/fs/cgroup/memory")
    if container_id:
        for cpu_path in _candidate_container_paths(cpu_root, container_id):
            for memory_path in _candidate_container_paths(
                memory_root, container_id
            ):
                if (
                    (cpu_path / "cgroup.procs").is_file()
                    and (memory_path / "memory.usage_in_bytes").is_file()
                ):
                    return {
                        "version": "v1",
                        "procs": cpu_path,
                        "cpu": cpu_path,
                        "memory": memory_path,
                        "container_id": container_id,
                        "explicit": True,
                    }
    return None


def resolve_perf_cgroup_name(
    cgroup: dict[str, object] | None,
) -> str:
    if not cgroup:
        return ""
    container_id = str(cgroup.get("container_id", ""))
    if not container_id:
        return ""
    root = Path("/sys/fs/cgroup/perf_event")
    candidates = (
        f"docker/{container_id}",
        f"system.slice/docker-{container_id}.scope",
    )
    for relative in candidates:
        if (root / relative).is_dir():
            return relative
    return ""


def parse_key_value_file(path: Path) -> dict[str, float]:
    result: dict[str, float] = {}
    for line in _read_text(path).splitlines():
        parts = line.split()
        if len(parts) < 2:
            continue
        try:
            result[parts[0].rstrip(":")] = float(parts[1])
        except ValueError:
            continue
    return result


def read_cgroup_snapshot(
    cgroup: dict[str, object] | None,
) -> dict[str, float | None]:
    if cgroup is None:
        return {}
    cpu_path = cgroup.get("cpu")
    memory_path = cgroup.get("memory")
    if not isinstance(cpu_path, Path) or not isinstance(memory_path, Path):
        return {}
    if cgroup.get("version") == "v1":
        cpu_stat = parse_key_value_file(cpu_path / "cpu.stat")
        cpuacct_stat = parse_key_value_file(cpu_path / "cpuacct.stat")
        cpu_usage_ns = _read_number(cpu_path / "cpuacct.usage")
        tick_hz = (
            float(os.sysconf(os.sysconf_names["SC_CLK_TCK"]))
            if hasattr(os, "sysconf")
            else 100.0
        )
        memory_current = _read_number(memory_path / "memory.usage_in_bytes")
        memory_max = _read_number(memory_path / "memory.limit_in_bytes")
        if memory_max is not None and memory_max >= float(1 << 60):
            memory_max = None
        oom_control = parse_key_value_file(memory_path / "memory.oom_control")
        return {
            "memory_current_bytes": memory_current,
            "memory_max_bytes": memory_max,
            "cpu_usage_usec": (
                cpu_usage_ns / 1000.0 if cpu_usage_ns is not None else None
            ),
            "cpu_user_usec": (
                cpuacct_stat.get("user", 0.0) / tick_hz * 1e6
                if cpuacct_stat
                else None
            ),
            "cpu_system_usec": (
                cpuacct_stat.get("system", 0.0) / tick_hz * 1e6
                if cpuacct_stat
                else None
            ),
            "nr_periods": cpu_stat.get("nr_periods"),
            "nr_throttled": cpu_stat.get("nr_throttled"),
            "throttled_usec": (
                cpu_stat.get("throttled_time", 0.0) / 1000.0
                if "throttled_time" in cpu_stat
                else None
            ),
            "oom": oom_control.get("under_oom"),
            "oom_kill": oom_control.get("oom_kill"),
        }

    cpu = parse_key_value_file(cpu_path / "cpu.stat")
    events = parse_key_value_file(memory_path / "memory.events")
    memory_current = _read_number(memory_path / "memory.current")
    memory_max = _read_number(memory_path / "memory.max")
    return {
        "memory_current_bytes": memory_current,
        "memory_max_bytes": memory_max,
        "cpu_usage_usec": cpu.get("usage_usec"),
        "cpu_user_usec": cpu.get("user_usec"),
        "cpu_system_usec": cpu.get("system_usec"),
        "nr_periods": cpu.get("nr_periods"),
        "nr_throttled": cpu.get("nr_throttled"),
        "throttled_usec": cpu.get("throttled_usec"),
        "oom": events.get("oom"),
        "oom_kill": events.get("oom_kill"),
    }


def cgroup_row(
    current: dict[str, float | None],
    previous: dict[str, float | None],
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
) -> dict:
    def mb(key: str) -> float | str:
        value = current.get(key)
        return "" if value is None else float(value) / 1024.0 / 1024.0

    def raw(key: str) -> float | str:
        value = current.get(key)
        return "" if value is None else float(value)

    usage = current.get("cpu_usage_usec")
    old_usage = previous.get("cpu_usage_usec")
    cpu_pct: float | str = ""
    if usage is not None and old_usage is not None and elapsed_s > 0:
        cpu_pct = max(0.0, float(usage) - float(old_usage)) / 1e6 / elapsed_s * 100.0

    return {
        "wall_time_ns": wall_ns,
        "mono_time_ns": mono_ns,
        "cpu_pct_single_core": cpu_pct,
        "memory_current_mb": mb("memory_current_bytes"),
        "memory_max_mb": mb("memory_max_bytes"),
        "cpu_usage_usec": raw("cpu_usage_usec"),
        "cpu_user_usec": raw("cpu_user_usec"),
        "cpu_system_usec": raw("cpu_system_usec"),
        "nr_periods": raw("nr_periods"),
        "nr_throttled": raw("nr_throttled"),
        "throttled_usec": raw("throttled_usec"),
        "oom": raw("oom"),
        "oom_kill": raw("oom_kill"),
    }


PROCESS_STATES = {
    "R": "running",
    "S": "sleeping",
    "D": "disk_sleep",
    "T": "stopped",
    "t": "tracing_stop",
    "Z": "zombie",
    "X": "dead",
    "I": "idle",
}


def read_process_snapshot(pid: int) -> dict | None:
    proc_dir = Path("/proc") / str(pid)
    stat_text = _read_text(proc_dir / "stat").strip()
    if not stat_text:
        return None
    close_idx = stat_text.rfind(")")
    open_idx = stat_text.find("(")
    if open_idx < 0 or close_idx < 0:
        return None
    comm = stat_text[open_idx + 1 : close_idx]
    rest = stat_text[close_idx + 2 :].split()
    if len(rest) < 24:
        return None
    try:
        state_code = rest[0]
        minflt = int(rest[7])
        majflt = int(rest[9])
        cpu_ticks = int(rest[11]) + int(rest[12])
        threads = int(rest[17])
        start_ticks = int(rest[19])
        rss_pages = int(rest[21])
        processor = int(rest[36]) if len(rest) > 36 else -1
    except (ValueError, IndexError):
        return None

    io_values = parse_key_value_file(proc_dir / "io")
    cmdline = _read_text(proc_dir / "cmdline").replace("\0", " ").strip()
    return {
        "pid": pid,
        "comm": comm,
        "cmdline": cmdline[:1024],
        "cpu_ticks": cpu_ticks,
        "start_ticks": start_ticks,
        "state_code": state_code,
        "state": PROCESS_STATES.get(state_code, "unknown"),
        "processor": processor,
        "rss_mb": rss_pages * os.sysconf("SC_PAGE_SIZE") / 1024.0 / 1024.0,
        "threads": threads,
        "read_bytes": io_values.get("read_bytes", 0.0),
        "write_bytes": io_values.get("write_bytes", 0.0),
        "minflt": minflt,
        "majflt": majflt,
    }


def read_namespace_pid(pid: int) -> int | None:
    for line in _read_text(Path("/proc") / str(pid) / "status").splitlines():
        if not line.startswith("NSpid:"):
            continue
        values = line.split()[1:]
        try:
            return int(values[-1]) if values else None
        except ValueError:
            return None
    return None


def read_smaps_rollup(pid: int) -> dict[str, float] | None:
    path = Path("/proc") / str(pid) / "smaps_rollup"
    text = _read_text(path)
    if not text:
        return None
    raw = parse_key_value_file(path)
    if not raw:
        return None

    def mb(key: str) -> float:
        return raw.get(key, 0.0) / 1024.0

    return {
        "pss_mb": mb("Pss"),
        "pss_anon_mb": mb("Pss_Anon"),
        "pss_file_mb": mb("Pss_File"),
        "pss_shmem_mb": mb("Pss_Shmem"),
        "shared_mb": mb("Shared_Clean") + mb("Shared_Dirty"),
        "swap_pss_mb": mb("SwapPss"),
    }


def read_pss_mb(pid: int) -> float | None:
    values = read_smaps_rollup(pid)
    return None if values is None else values.get("pss_mb")


def process_row(
    snapshot: dict,
    previous: dict | None,
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
    smaps: dict[str, float] | None,
    gpu_memory_mb: float | None = None,
) -> dict:
    cpu_pct: float | str = ""
    read_kbps: float | str = ""
    write_kbps: float | str = ""
    minflt_ps: float | str = ""
    majflt_ps: float | str = ""
    if previous is not None and elapsed_s > 0:
        tick_hz = float(os.sysconf(os.sysconf_names["SC_CLK_TCK"]))
        cpu_pct = (
            max(0.0, snapshot["cpu_ticks"] - previous["cpu_ticks"])
            / tick_hz
            / elapsed_s
            * 100.0
        )
        read_kbps = (
            max(0.0, snapshot["read_bytes"] - previous["read_bytes"])
            / 1024.0
            / elapsed_s
        )
        write_kbps = (
            max(0.0, snapshot["write_bytes"] - previous["write_bytes"])
            / 1024.0
            / elapsed_s
        )
        minflt_ps = max(0.0, snapshot["minflt"] - previous["minflt"]) / elapsed_s
        majflt_ps = max(0.0, snapshot["majflt"] - previous["majflt"]) / elapsed_s
    return {
        "wall_time_ns": wall_ns,
        "mono_time_ns": mono_ns,
        "pid": snapshot["pid"],
        "comm": snapshot["comm"],
        "state_code": snapshot["state_code"],
        "state": snapshot["state"],
        "processor": snapshot["processor"],
        "cpu_pct_single_core": cpu_pct,
        "rss_mb": snapshot["rss_mb"],
        "pss_mb": "" if smaps is None else smaps.get("pss_mb", ""),
        "gpu_memory_mb": "" if gpu_memory_mb is None else gpu_memory_mb,
        "threads": snapshot["threads"],
        "read_kbps": read_kbps,
        "write_kbps": write_kbps,
        "minor_faults_per_s": minflt_ps,
        "major_faults_per_s": majflt_ps,
        "cmdline": snapshot["cmdline"],
    }


def discover_processes(
    scope: str,
    cgroup: dict[str, object] | None,
    process_re: re.Pattern[str],
    excluded_pids: set[int],
) -> list[int]:
    candidate_pids: list[int] = []
    use_cgroup = (
        cgroup is not None and bool(cgroup.get("explicit"))
    ) or scope == "cgroup" or (
        scope == "auto"
        and cgroup is not None
        and (
            bool(cgroup.get("explicit"))
            or Path("/.dockerenv").exists()
            or Path("/run/.containerenv").exists()
        )
    )
    if use_cgroup and cgroup is not None:
        procs_path = cgroup.get("procs")
        if not isinstance(procs_path, Path):
            return []
        for token in _read_text(procs_path / "cgroup.procs").split():
            if token.isdigit():
                candidate_pids.append(int(token))
    else:
        for entry in Path("/proc").iterdir():
            if entry.name.isdigit():
                candidate_pids.append(int(entry.name))

    result: list[int] = []
    for pid in candidate_pids:
        if pid in excluded_pids:
            continue
        snap = read_process_snapshot(pid)
        if snap is None:
            continue
        if snap["comm"] in {"perf", "tegrastats", "nethogs", "sleep"}:
            continue
        if use_cgroup or process_re.search(f"{snap['comm']} {snap['cmdline']}"):
            result.append(pid)
    return sorted(set(result))


def resolve_host_pid_for_namespace_pid(
    cgroup: dict[str, object] | None,
    namespace_pid: int,
    expected_comm: str,
) -> int | None:
    if cgroup is None:
        return None
    procs_path = cgroup.get("procs")
    if not isinstance(procs_path, Path):
        return None
    for token in _read_text(procs_path / "cgroup.procs").split():
        try:
            host_pid = int(token)
        except ValueError:
            continue
        if read_namespace_pid(host_pid) != namespace_pid:
            continue
        comm = _read_text(Path("/proc") / str(host_pid) / "comm").strip()
        if comm == expected_comm:
            return host_pid
    return None


def read_diskstats() -> dict[str, dict[str, int]]:
    result: dict[str, dict[str, int]] = {}
    for line in _read_text(Path("/proc/diskstats")).splitlines():
        parts = line.split()
        if len(parts) < 14:
            continue
        name = parts[2]
        if re.match(r"^(loop|ram|fd|sr)\d+", name):
            continue
        if (Path("/sys/class/block") / name / "partition").exists():
            continue
        try:
            result[name] = {
                "reads": int(parts[3]),
                "sectors_read": int(parts[5]),
                "read_ms": int(parts[6]),
                "writes": int(parts[7]),
                "sectors_written": int(parts[9]),
                "write_ms": int(parts[10]),
                "io_in_progress": int(parts[11]),
                "io_ms": int(parts[12]),
                "weighted_io_ms": int(parts[13]),
            }
        except ValueError:
            continue
    return result


def disk_rows(
    current: dict[str, dict[str, int]],
    previous: dict[str, dict[str, int]],
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
) -> list[dict]:
    rows: list[dict] = []
    if elapsed_s <= 0:
        return rows
    for device, values in current.items():
        old = previous.get(device)
        if old is None:
            continue
        read_kbps = max(0, values["sectors_read"] - old["sectors_read"]) * 512.0 / 1024.0 / elapsed_s
        write_kbps = max(0, values["sectors_written"] - old["sectors_written"]) * 512.0 / 1024.0 / elapsed_s
        rows.append(
            {
                "wall_time_ns": wall_ns,
                "mono_time_ns": mono_ns,
                "device": device,
                "read_kbps": read_kbps,
                "write_kbps": write_kbps,
                "reads_per_s": max(0, values["reads"] - old["reads"]) / elapsed_s,
                "writes_per_s": max(0, values["writes"] - old["writes"]) / elapsed_s,
                "io_busy_pct": min(
                    100.0,
                    max(0, values["io_ms"] - old["io_ms"]) / (elapsed_s * 10.0),
                ),
                "read_await_ms": (
                    max(0, values["read_ms"] - old["read_ms"])
                    / max(1, values["reads"] - old["reads"])
                    if values["reads"] > old["reads"]
                    else 0.0
                ),
                "write_await_ms": (
                    max(0, values["write_ms"] - old["write_ms"])
                    / max(1, values["writes"] - old["writes"])
                    if values["writes"] > old["writes"]
                    else 0.0
                ),
                "avg_queue_depth": max(
                    0, values["weighted_io_ms"] - old["weighted_io_ms"]
                )
                / (elapsed_s * 1000.0),
                "io_in_progress": values["io_in_progress"],
                "weighted_io_ms_per_s": max(
                    0, values["weighted_io_ms"] - old["weighted_io_ms"]
                )
                / elapsed_s,
            }
        )
    return rows


def read_pressure_snapshot() -> dict[tuple[str, str], dict[str, float]]:
    result: dict[tuple[str, str], dict[str, float]] = {}
    for resource in ("cpu", "memory", "io"):
        for line in _read_text(Path("/proc/pressure") / resource).splitlines():
            parts = line.split()
            if not parts or parts[0] not in {"some", "full"}:
                continue
            values: dict[str, float] = {}
            for token in parts[1:]:
                if "=" not in token:
                    continue
                key, value = token.split("=", 1)
                try:
                    values[key] = float(value)
                except ValueError:
                    continue
            if values:
                result[(resource, parts[0])] = values
    return result


def pressure_rows(
    current: dict[tuple[str, str], dict[str, float]],
    previous: dict[tuple[str, str], dict[str, float]],
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
) -> list[dict]:
    rows: list[dict] = []
    for (resource, scope), values in current.items():
        old = previous.get((resource, scope), {})
        total_us = values.get("total")
        old_total_us = old.get("total")
        stall_pct: float | str = ""
        if total_us is not None and old_total_us is not None and elapsed_s > 0:
            stall_pct = (
                max(0.0, total_us - old_total_us) / (elapsed_s * 1e6) * 100.0
            )
        rows.append(
            {
                "wall_time_ns": wall_ns,
                "mono_time_ns": mono_ns,
                "resource": resource,
                "scope": scope,
                "avg10_pct": values.get("avg10", ""),
                "avg60_pct": values.get("avg60", ""),
                "avg300_pct": values.get("avg300", ""),
                "total_stall_us": "" if total_us is None else total_us,
                "stall_pct_interval": stall_pct,
            }
        )
    return rows


def read_vmstat_snapshot() -> dict[str, float]:
    return parse_key_value_file(Path("/proc/vmstat"))


def _vmstat_family(values: dict[str, float], family: str) -> float:
    source_keys = [
        key
        for key in values
        if key.startswith(f"{family}_")
        and any(
            token in key
            for token in ("kswapd", "direct", "khugepaged", "zone_reclaim")
        )
        and "throttle" not in key
    ]
    if source_keys:
        return sum(values[key] for key in source_keys)
    type_keys = [
        key
        for key in values
        if key in {f"{family}_anon", f"{family}_file"}
    ]
    if type_keys:
        return sum(values[key] for key in type_keys)
    return values.get(family, 0.0)


def vmstat_row(
    current: dict[str, float],
    previous: dict[str, float],
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
) -> dict:
    page_kb = float(os.sysconf("SC_PAGE_SIZE")) / 1024.0

    def rate(value: float, old_value: float) -> float:
        if elapsed_s <= 0:
            return 0.0
        return max(0.0, value - old_value) / elapsed_s

    pswpin = rate(current.get("pswpin", 0.0), previous.get("pswpin", 0.0))
    pswpout = rate(current.get("pswpout", 0.0), previous.get("pswpout", 0.0))
    pgscan = rate(
        _vmstat_family(current, "pgscan"),
        _vmstat_family(previous, "pgscan"),
    )
    pgsteal = rate(
        _vmstat_family(current, "pgsteal"),
        _vmstat_family(previous, "pgsteal"),
    )
    allocstall_keys = [key for key in current if key.startswith("allocstall")]
    allocstall = rate(
        sum(current.get(key, 0.0) for key in allocstall_keys),
        sum(previous.get(key, 0.0) for key in allocstall_keys),
    )
    return {
        "wall_time_ns": wall_ns,
        "mono_time_ns": mono_ns,
        "pswpin_pages_per_s": pswpin,
        "pswpout_pages_per_s": pswpout,
        "pswpin_mb_per_s": pswpin * page_kb / 1024.0,
        "pswpout_mb_per_s": pswpout * page_kb / 1024.0,
        "pgscan_pages_per_s": pgscan,
        "pgsteal_pages_per_s": pgsteal,
        "allocstall_per_s": allocstall,
    }


def read_network_snapshot(path: Path) -> dict[str, dict[str, int]]:
    result: dict[str, dict[str, int]] = {}
    for line in _read_text(path).splitlines():
        if ":" not in line:
            continue
        name, data = line.split(":", 1)
        interface = name.strip()
        fields = data.split()
        if not interface or len(fields) < 16:
            continue
        try:
            values = [int(value) for value in fields[:16]]
        except ValueError:
            continue
        result[interface] = {
            "rx_bytes": values[0],
            "rx_packets": values[1],
            "rx_errors": values[2],
            "rx_drops": values[3],
            "tx_bytes": values[8],
            "tx_packets": values[9],
            "tx_errors": values[10],
            "tx_drops": values[11],
        }
    return result


def read_interface_speed_mbps(interface: str) -> float | None:
    now = time.monotonic()
    cached = NETWORK_SPEED_CACHE.get(interface)
    if cached is not None and now - cached[1] < 30.0:
        return cached[0]
    speed = _read_number(Path("/sys/class/net") / interface / "speed")
    if speed is not None and speed <= 0:
        speed = None
    if speed is None and shutil.which("iw"):
        result = _safe_command(["iw", "dev", interface, "link"], timeout_s=1.0)
        match = re.search(
            r"\bbitrate:\s*(\d+(?:\.\d+)?)\s*MBit/s",
            str(result.get("stdout", "")),
            re.IGNORECASE,
        )
        if match:
            speed = float(match.group(1))
    if speed is None and shutil.which("ethtool"):
        result = _safe_command(["ethtool", interface], timeout_s=1.0)
        match = re.search(
            r"\bSpeed:\s*(\d+(?:\.\d+)?)Mb/s",
            str(result.get("stdout", "")),
            re.IGNORECASE,
        )
        if match:
            speed = float(match.group(1))
    NETWORK_SPEED_CACHE[interface] = (speed, now)
    return speed


def network_rows(
    scope: str,
    current: dict[str, dict[str, int]],
    previous: dict[str, dict[str, int]],
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
) -> list[dict]:
    rows: list[dict] = []
    if elapsed_s <= 0:
        return rows
    for interface, values in current.items():
        old = previous.get(interface)
        if old is None:
            continue

        def rate(key: str) -> float:
            return max(0, values[key] - old[key]) / elapsed_s

        speed_mbps = (
            read_interface_speed_mbps(interface)
            if scope == "host"
            else None
        )
        rx_bytes_per_s = rate("rx_bytes")
        tx_bytes_per_s = rate("tx_bytes")
        rx_bandwidth_pct: float | str = ""
        tx_bandwidth_pct: float | str = ""
        if speed_mbps is not None:
            rx_bandwidth_pct = (
                rx_bytes_per_s * 8.0 / (speed_mbps * 1e6) * 100.0
            )
            tx_bandwidth_pct = (
                tx_bytes_per_s * 8.0 / (speed_mbps * 1e6) * 100.0
            )

        rows.append(
            {
                "wall_time_ns": wall_ns,
                "mono_time_ns": mono_ns,
                "scope": scope,
                "interface": interface,
                "speed_mbps": "" if speed_mbps is None else speed_mbps,
                "rx_kbps": rx_bytes_per_s / 1024.0,
                "tx_kbps": tx_bytes_per_s / 1024.0,
                "rx_bandwidth_pct": rx_bandwidth_pct,
                "tx_bandwidth_pct": tx_bandwidth_pct,
                "rx_packets_per_s": rate("rx_packets"),
                "tx_packets_per_s": rate("tx_packets"),
                "rx_drops_per_s": rate("rx_drops"),
                "tx_drops_per_s": rate("tx_drops"),
                "rx_errors_per_s": rate("rx_errors"),
                "tx_errors_per_s": rate("tx_errors"),
            }
        )
    return rows


def resolve_container_init_pid(container: str) -> int | None:
    if not container:
        return None
    result = _safe_command(
        ["docker", "inspect", "--format", "{{.State.Pid}}", container],
        timeout_s=10,
    )
    if result.get("returncode") != 0:
        return None
    try:
        pid = int(str(result.get("stdout", "")).strip())
    except ValueError:
        return None
    return pid if pid > 0 else None


def read_scheduler_snapshot() -> dict[str, float]:
    result: dict[str, float] = {}
    load_parts = _read_text(Path("/proc/loadavg")).split()
    if len(load_parts) >= 4:
        try:
            result["load1"] = float(load_parts[0])
            result["load5"] = float(load_parts[1])
            result["load15"] = float(load_parts[2])
            runnable, total = load_parts[3].split("/", 1)
            result["runnable_tasks"] = float(runnable)
            result["total_tasks"] = float(total)
        except (ValueError, IndexError):
            pass
    for line in _read_text(Path("/proc/stat")).splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] in {"procs_running", "procs_blocked"}:
            try:
                result[parts[0]] = float(parts[1])
            except ValueError:
                pass
    run_ns = 0.0
    wait_ns = 0.0
    slices = 0.0
    cpu_rows = 0
    for line in _read_text(Path("/proc/schedstat")).splitlines():
        parts = line.split()
        if not parts or not re.fullmatch(r"cpu\d+", parts[0]) or len(parts) < 4:
            continue
        try:
            current_run, current_wait, current_slices = map(float, parts[-3:])
        except ValueError:
            continue
        run_ns += current_run
        wait_ns += current_wait
        slices += current_slices
        cpu_rows += 1
    if cpu_rows:
        result["sched_run_ns"] = run_ns
        result["sched_wait_ns"] = wait_ns
        result["sched_slices"] = slices
    return result


def scheduler_row(
    current: dict[str, float],
    previous: dict[str, float],
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
) -> dict:
    wait_delta = max(
        0.0,
        current.get("sched_wait_ns", 0.0)
        - previous.get("sched_wait_ns", 0.0),
    )
    run_delta = max(
        0.0,
        current.get("sched_run_ns", 0.0)
        - previous.get("sched_run_ns", 0.0),
    )
    slice_delta = max(
        0.0,
        current.get("sched_slices", 0.0)
        - previous.get("sched_slices", 0.0),
    )
    return {
        "wall_time_ns": wall_ns,
        "mono_time_ns": mono_ns,
        "load1": current.get("load1", ""),
        "load5": current.get("load5", ""),
        "load15": current.get("load15", ""),
        "runnable_tasks": current.get("runnable_tasks", ""),
        "total_tasks": current.get("total_tasks", ""),
        "procs_running": current.get("procs_running", ""),
        "procs_blocked": current.get("procs_blocked", ""),
        "sched_run_ms_per_s": (
            run_delta / 1e6 / elapsed_s if elapsed_s > 0 else ""
        ),
        "sched_wait_ms_per_s": (
            wait_delta / 1e6 / elapsed_s if elapsed_s > 0 else ""
        ),
        "sched_slices_per_s": (
            slice_delta / elapsed_s if elapsed_s > 0 else ""
        ),
        "sched_avg_wait_ms": (
            wait_delta / 1e6 / slice_delta if slice_delta > 0 else ""
        ),
    }


def parse_colon_file(path: Path) -> dict[str, str]:
    result: dict[str, str] = {}
    for line in _read_text(path).splitlines():
        if " : " not in line:
            continue
        key, value = line.split(" : ", 1)
        result[key.strip()] = value.strip()
    return result


def read_nvmap_gpu_memory() -> dict[int, float] | None:
    """Return best-effort pid -> GPU allocation in MB for Jetson nvmap.

    None means the debugfs source is unavailable. An empty dictionary means
    the source was readable but contained no recognized allocations.
    """
    path = NVMAP_GPU_MEMORY_PATH
    result: dict[int, float] = {}
    if not _path_is_file(path):
        return None
    try:
        content = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    scales = {"": 1.0 / 1024.0 / 1024.0, "K": 1.0 / 1024.0, "M": 1.0, "G": 1024.0}
    matched_rows = 0
    for line in content.splitlines():
        parts = line.split()
        if len(parts) != 4 or not parts[2].isdigit():
            continue
        size_match = re.fullmatch(r"(?P<size>\d+)(?P<unit>[KMG]?)", parts[3])
        if not size_match:
            continue
        matched_rows += 1
        try:
            pid = int(parts[2])
            size = float(size_match.group("size")) * scales.get(
                size_match.group("unit").upper(),
                1.0,
            )
            result[pid] = result.get(pid, 0.0) + size
        except ValueError:
            continue
    return result if matched_rows else None


class CyberDumpSampler:
    def __init__(self, dump_dir: Path, sink: CsvSink) -> None:
        self.dump_dir = dump_dir
        self.sink = sink
        self.last_mtime: dict[Path, int] = {}

    def sample(
        self,
        wall_ns: int,
        mono_ns: int,
        gpu_memory: dict[int, float] | None,
    ) -> None:
        if not self.dump_dir.is_dir():
            return
        for system_path in sorted(self.dump_dir.glob("*.system.data")):
            try:
                mtime_ns = system_path.stat().st_mtime_ns
            except OSError:
                continue
            if self.last_mtime.get(system_path) == mtime_ns:
                continue
            self.last_mtime[system_path] = mtime_ns
            self._sample_file(system_path, wall_ns, mono_ns, gpu_memory)

    def _sample_file(
        self,
        system_path: Path,
        wall_ns: int,
        mono_ns: int,
        gpu_memory: dict[int, float] | None,
    ) -> None:
        process_name = system_path.name[: -len(".system.data")]
        system_data = parse_colon_file(system_path)
        pid_data = parse_colon_file(system_path.with_name(process_name + ".data"))
        latency_data = parse_colon_file(
            system_path.with_name(process_name + ".latency.data")
        )

        def suffix_value(data: dict[str, str], suffix: str) -> str:
            for key, value in data.items():
                if key.endswith(suffix):
                    return value
            return ""

        pid = -1
        pid_text = suffix_value(pid_data, "_pid")
        try:
            pid = int(pid_text)
        except ValueError:
            pass

        def number(value: str, scale: float = 1.0) -> float | str:
            try:
                return float(value) * scale
            except ValueError:
                return ""

        base_row = {
            "wall_time_ns": wall_ns,
            "mono_time_ns": mono_ns,
            "process_name": process_name,
            "pid": pid if pid >= 0 else "",
            "cpu_pct_single_core": number(suffix_value(system_data, "cpu_usage"), 100.0),
            "rss_mb": number(suffix_value(system_data, "memory_resident"), 1.0 / 1024.0 / 1024.0),
            "gpu_memory_mb": (
                gpu_memory.get(pid, 0.0)
                if gpu_memory is not None and pid >= 0
                else ""
            ),
            "disk_read_kbps": number(suffix_value(system_data, "disk_read_bytes_second"), 1.0 / 1024.0),
            "disk_write_kbps": number(suffix_value(system_data, "disk_write_bytes_second"), 1.0 / 1024.0),
            "latency_name": "",
            "proc_latency_ms": "",
        }

        latency_rows = []
        for key, value in latency_data.items():
            if "proc_latency" not in key:
                continue
            row = dict(base_row)
            row["latency_name"] = key.replace("mainboard_", "")
            row["proc_latency_ms"] = number(value, 1.0 / 1000.0)
            latency_rows.append(row)
        if latency_rows:
            for row in latency_rows:
                self.sink.write(row)
        else:
            self.sink.write(base_row)


def parse_nethogs_frame(
    lines: Iterable[str],
) -> dict[int, dict[str, float | str]]:
    result: dict[int, dict[str, float | str]] = {}
    for raw in lines:
        parts = raw.strip().split()
        if len(parts) < 3:
            continue
        identity = parts[0]
        identity_parts = identity.rsplit("/", 2)
        if len(identity_parts) != 3:
            continue
        try:
            pid = int(identity_parts[-1])
            tx_kbps = float(parts[-2])
            rx_kbps = float(parts[-1])
        except ValueError:
            continue
        if pid <= 0:
            continue
        result[pid] = {
            "program": identity_parts[0],
            "tx_kbps": tx_kbps,
            "rx_kbps": rx_kbps,
        }
    return result


class ChildProcesses:
    def __init__(
        self,
        run_dir: Path,
        interval_ms: int,
        perf_mode: str,
        perf_events: list[str],
        record_frequency: int,
        record_call_graph: str,
        perf_cgroup: str,
        process_network_mode: str,
        container: str,
        tegra_sink: CsvSink,
        warnings: list[str],
    ) -> None:
        self.run_dir = run_dir
        self.interval_ms = interval_ms
        self.perf_mode = perf_mode
        self.perf_events = perf_events
        self.record_frequency = record_frequency
        self.record_call_graph = record_call_graph
        self.perf_cgroup = perf_cgroup
        self.process_network_mode = process_network_mode
        self.container = container
        self.tegra_sink = tegra_sink
        self.warnings = warnings
        self.children: list[subprocess.Popen] = []
        self.threads: list[threading.Thread] = []
        self.open_files: list[object] = []
        self.perf_process: subprocess.Popen | None = None
        self.nethogs_process: subprocess.Popen | None = None
        self.nethogs_pid_namespace = "host"
        self.container_nethogs_pid: int | None = None
        self._network_lock = threading.Lock()
        self._process_network: dict[int, dict[str, float | str]] = {}

    @property
    def pids(self) -> set[int]:
        return {proc.pid for proc in self.children if proc.pid}

    def start(self) -> None:
        self._start_tegrastats()
        self._start_perf()
        self._start_nethogs()

    @property
    def process_network_enabled(self) -> bool:
        return (
            self.nethogs_process is not None
            and self.nethogs_process.poll() is None
        )

    def process_network_snapshot(self) -> dict[int, dict[str, float | str]]:
        with self._network_lock:
            return {
                pid: dict(values)
                for pid, values in self._process_network.items()
            }

    def _start_tegrastats(self) -> None:
        executable = shutil.which("tegrastats")
        if not executable:
            self.warnings.append("tegrastats not found; GPU/EMC/power metrics unavailable")
            return
        stderr_file = (self.run_dir / "tegrastats.stderr.log").open(
            "w", encoding="utf-8"
        )
        self.open_files.append(stderr_file)
        try:
            proc = subprocess.Popen(
                [executable, "--interval", str(self.interval_ms)],
                stdout=subprocess.PIPE,
                stderr=stderr_file,
                text=True,
                bufsize=1,
            )
        except OSError as exc:
            self.warnings.append(f"failed to start tegrastats: {exc}")
            return
        self.children.append(proc)

        def reader() -> None:
            assert proc.stdout is not None
            for line in proc.stdout:
                text = line.strip()
                if not text:
                    continue
                self.tegra_sink.write(
                    {
                        "wall_time_ns": time.time_ns(),
                        "mono_time_ns": time.monotonic_ns(),
                        "raw": text,
                    }
                )

        thread = threading.Thread(
            target=reader,
            name="tegrastats-reader",
            daemon=True,
        )
        thread.start()
        self.threads.append(thread)

    def _start_perf(self) -> None:
        if self.perf_mode == "off":
            return
        executable = shutil.which("perf")
        if not executable:
            self.warnings.append("perf not found; Linux PMU metrics unavailable")
            return
        stderr_path = self.run_dir / "perf.stderr.log"
        stderr_file = stderr_path.open("w", encoding="utf-8")
        self.open_files.append(stderr_file)

        if self.perf_mode == "stat":
            command = [
                executable,
                "stat",
                "-a",
                "-A",
                "-I",
                str(self.interval_ms),
                "-x;",
                "--no-big-num",
                "-o",
                str(self.run_dir / "perf_stat.csv"),
                "-e",
                ",".join(self.perf_events),
            ]
            if self.perf_cgroup:
                command += ["--cgroup", self.perf_cgroup]
            command += ["--", "sleep", "2147483647"]
        else:
            command = [
                executable,
                "record",
                "-a",
                "-F",
                str(self.record_frequency),
                "-g",
                "--call-graph",
                self.record_call_graph,
                "-o",
                str(self.run_dir / "perf.data"),
                "--",
                "sleep",
                "2147483647",
            ]
        try:
            proc = subprocess.Popen(
                command,
                stdout=subprocess.DEVNULL,
                stderr=stderr_file,
                start_new_session=True,
            )
            self.children.append(proc)
            self.perf_process = proc
            (self.run_dir / "perf_command.txt").write_text(
                " ".join(command) + "\n",
                encoding="utf-8",
            )
        except OSError as exc:
            self.warnings.append(f"failed to start perf {self.perf_mode}: {exc}")

    def _start_nethogs(self) -> None:
        if self.process_network_mode == "off":
            return
        executable = shutil.which("nethogs")
        command: list[str]
        if executable:
            command = [
                executable,
                "-t",
                "-d",
                str(max(1, round(self.interval_ms / 1000.0))),
            ]
            self.nethogs_pid_namespace = "host"
        elif self.container and shutil.which("docker"):
            probe = _safe_command(
                [
                    "docker",
                    "exec",
                    self.container,
                    "sh",
                    "-lc",
                    "command -v nethogs",
                ],
                timeout_s=5.0,
            )
            container_executable = str(probe.get("stdout", "")).strip()
            if (
                probe.get("returncode") != 0
                or not re.fullmatch(r"/[A-Za-z0-9_./-]+", container_executable)
            ):
                self.warnings.append(
                    "nethogs not found on the host or in the Apollo container; "
                    "per-process network rates unavailable"
                )
                return
            delay_s = max(1, round(self.interval_ms / 1000.0))
            command = [
                "docker",
                "exec",
                self.container,
                "sh",
                "-c",
                (
                    "echo NETHOGS_PID=$$; "
                    f"exec {container_executable} -t -d {delay_s}"
                ),
            ]
            self.nethogs_pid_namespace = "container"
            self.warnings.append(
                "per-process network rates use nethogs from the Apollo "
                "container because host nethogs is unavailable"
            )
        else:
            self.warnings.append(
                "nethogs not found; per-process network rates unavailable"
            )
            return
        stderr_file = (self.run_dir / "nethogs.stderr.log").open(
            "w", encoding="utf-8"
        )
        self.open_files.append(stderr_file)
        try:
            proc = subprocess.Popen(
                command,
                stdout=subprocess.PIPE,
                stderr=stderr_file,
                text=True,
                bufsize=1,
            )
        except OSError as exc:
            self.warnings.append(f"failed to start nethogs: {exc}")
            return
        self.children.append(proc)
        self.nethogs_process = proc

        def reader() -> None:
            assert proc.stdout is not None
            frame: list[str] = []
            for line in proc.stdout:
                text = line.strip()
                if text.startswith("NETHOGS_PID="):
                    try:
                        self.container_nethogs_pid = int(
                            text.split("=", 1)[1]
                        )
                    except ValueError:
                        pass
                elif text.startswith("Refreshing:"):
                    if frame:
                        parsed = parse_nethogs_frame(frame)
                        with self._network_lock:
                            self._process_network = parsed
                    frame = []
                elif text:
                    frame.append(text)

        thread = threading.Thread(
            target=reader,
            name="nethogs-reader",
            daemon=True,
        )
        thread.start()
        self.threads.append(thread)

    def poll_failures(self) -> None:
        for proc in self.children:
            code = proc.poll()
            if code is not None and code != 0:
                message = f"child process pid={proc.pid} exited early with code {code}"
                if message not in self.warnings:
                    self.warnings.append(message)

    def stop(self) -> None:
        if (
            self.container
            and self.container_nethogs_pid is not None
            and shutil.which("docker")
        ):
            pid_text = str(self.container_nethogs_pid)
            comm = _safe_command(
                [
                    "docker",
                    "exec",
                    self.container,
                    "cat",
                    f"/proc/{pid_text}/comm",
                ],
                timeout_s=3.0,
            )
            if str(comm.get("stdout", "")).strip() == "nethogs":
                _safe_command(
                    [
                        "docker",
                        "exec",
                        self.container,
                        "kill",
                        "-INT",
                        pid_text,
                    ],
                    timeout_s=3.0,
                )
        for proc in self.children:
            if proc.poll() is None:
                try:
                    if proc is self.perf_process:
                        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                    else:
                        proc.send_signal(signal.SIGINT)
                except OSError:
                    pass
        deadline = time.monotonic() + 5.0
        for proc in self.children:
            remaining = max(0.0, deadline - time.monotonic())
            try:
                proc.wait(timeout=remaining)
            except subprocess.TimeoutExpired:
                try:
                    if proc is self.perf_process:
                        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                    else:
                        proc.terminate()
                except OSError:
                    pass
        for proc in self.children:
            if proc.poll() is None:
                try:
                    if proc is self.perf_process:
                        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    else:
                        proc.kill()
                except OSError:
                    pass
        for thread in self.threads:
            thread.join(timeout=2.0)
        for file_obj in self.open_files:
            try:
                file_obj.close()
            except OSError:
                pass


def metadata(args: argparse.Namespace, run_dir: Path) -> dict:
    commands = {}
    for name, cmd in (
        ("uname", ["uname", "-a"]),
        ("perf_version", ["perf", "--version"]),
        ("nvpmodel", ["nvpmodel", "-q"]),
        ("jetson_clocks", ["jetson_clocks", "--show"]),
    ):
        if shutil.which(cmd[0]):
            commands[name] = _safe_command(cmd)
    paranoid = _read_text(Path("/proc/sys/kernel/perf_event_paranoid")).strip()
    return {
        "schema_version": 2,
        "run_id": args.run_id,
        "state": "starting",
        "run_dir": str(run_dir),
        "collector_pid": os.getpid(),
        "hostname": socket.gethostname(),
        "platform": platform.platform(),
        "machine": platform.machine(),
        "python": sys.version,
        "interval_ms": args.interval_ms,
        "pss_interval_s": args.pss_interval_s,
        "gpu_memory_source": str(NVMAP_GPU_MEMORY_PATH),
        "gpu_memory_semantics": "best-effort per-process nvmap allocation on shared RAM",
        "process_scope": args.process_scope,
        "process_regex": args.process_regex,
        "container": args.container,
        "process_network_mode": args.process_network_mode,
        "cyber_dump_dir": str(args.cyber_dump_dir),
        "perf_mode": args.perf_mode,
        "perf_events": args.perf_events,
        "record_frequency": args.record_frequency,
        "record_call_graph": args.record_call_graph,
        "perf_event_paranoid": paranoid,
        "start_wall_time_ns": time.time_ns(),
        "start_mono_time_ns": time.monotonic_ns(),
        "commands": commands,
        "warnings": [],
    }


def build_sinks(run_dir: Path, flush_interval_s: float) -> dict[str, CsvSink]:
    return {
        "cpu": CsvSink(
            run_dir / "system_cpu.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "cpu",
                "busy_pct",
                "user_pct",
                "nice_pct",
                "system_pct",
                "idle_pct",
                "iowait_pct",
                "irq_pct",
                "softirq_pct",
                "steal_pct",
                "frequency_khz",
                "online",
            ],
            flush_interval_s,
        ),
        "memory": CsvSink(
            run_dir / "system_memory.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "mem_total_mb",
                "mem_available_mb",
                "mem_used_mb",
                "mem_free_mb",
                "buffers_mb",
                "cached_mb",
                "sreclaimable_mb",
                "shmem_mb",
                "anon_pages_mb",
                "nvmap_mem_used_mb",
                "slab_mb",
                "dirty_mb",
                "writeback_mb",
                "swap_total_mb",
                "swap_used_mb",
            ],
            flush_interval_s,
        ),
        "process": CsvSink(
            run_dir / "process_metrics.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "pid",
                "comm",
                "state_code",
                "state",
                "processor",
                "cpu_pct_single_core",
                "rss_mb",
                "pss_mb",
                "gpu_memory_mb",
                "threads",
                "read_kbps",
                "write_kbps",
                "minor_faults_per_s",
                "major_faults_per_s",
                "cmdline",
            ],
            flush_interval_s,
        ),
        "collector": CsvSink(
            run_dir / "collector_metrics.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "pid",
                "comm",
                "state_code",
                "state",
                "processor",
                "cpu_pct_single_core",
                "rss_mb",
                "pss_mb",
                "gpu_memory_mb",
                "threads",
                "read_kbps",
                "write_kbps",
                "minor_faults_per_s",
                "major_faults_per_s",
                "cmdline",
            ],
            flush_interval_s,
        ),
        "process_network": CsvSink(
            run_dir / "process_network_metrics.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "pid",
                "comm",
                "rx_kbps",
                "tx_kbps",
                "cmdline",
            ],
            flush_interval_s,
        ),
        "cgroup": CsvSink(
            run_dir / "cgroup_metrics.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "cpu_pct_single_core",
                "memory_current_mb",
                "memory_max_mb",
                "cpu_usage_usec",
                "cpu_user_usec",
                "cpu_system_usec",
                "nr_periods",
                "nr_throttled",
                "throttled_usec",
                "oom",
                "oom_kill",
            ],
            flush_interval_s,
        ),
        "disk": CsvSink(
            run_dir / "disk_metrics.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "device",
                "read_kbps",
                "write_kbps",
                "reads_per_s",
                "writes_per_s",
                "io_busy_pct",
                "read_await_ms",
                "write_await_ms",
                "avg_queue_depth",
                "io_in_progress",
                "weighted_io_ms_per_s",
            ],
            flush_interval_s,
        ),
        "network": CsvSink(
            run_dir / "network_metrics.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "scope",
                "interface",
                "speed_mbps",
                "rx_kbps",
                "tx_kbps",
                "rx_bandwidth_pct",
                "tx_bandwidth_pct",
                "rx_packets_per_s",
                "tx_packets_per_s",
                "rx_drops_per_s",
                "tx_drops_per_s",
                "rx_errors_per_s",
                "tx_errors_per_s",
            ],
            flush_interval_s,
        ),
        "cyber": CsvSink(
            run_dir / "cyber_process_metrics.csv",
            [
                "wall_time_ns",
                "mono_time_ns",
                "process_name",
                "pid",
                "cpu_pct_single_core",
                "rss_mb",
                "gpu_memory_mb",
                "disk_read_kbps",
                "disk_write_kbps",
                "latency_name",
                "proc_latency_ms",
            ],
            flush_interval_s,
        ),
        "tegra": CsvSink(
            run_dir / "tegrastats_raw.csv",
            ["wall_time_ns", "mono_time_ns", "raw"],
            flush_interval_s,
        ),
    }


def write_warnings(run_dir: Path, warnings: Iterable[str]) -> None:
    unique = list(dict.fromkeys(str(item) for item in warnings if item))
    (run_dir / "warnings.txt").write_text(
        "\n".join(unique) + ("\n" if unique else ""),
        encoding="utf-8",
    )


def run_collection(args: argparse.Namespace) -> int:
    run_dir = args.run_dir.resolve()
    run_dir.mkdir(parents=True, exist_ok=True)
    meta = metadata(args, run_dir)
    metadata_path = run_dir / "metadata.json"
    _atomic_json(metadata_path, meta)
    (run_dir / "collector.pid").write_text(f"{os.getpid()}\n", encoding="utf-8")

    flush_interval_s = max(2.0, args.flush_interval_s)
    sinks = build_sinks(run_dir, flush_interval_s)
    warnings: list[str] = []
    nvmap_path_available = _path_is_file(NVMAP_GPU_MEMORY_PATH)
    if not nvmap_path_available:
        warnings.append(
            "per-process GPU allocation unavailable: "
            f"{NVMAP_GPU_MEMORY_PATH} is missing or debugfs is not accessible"
        )
    gpu_memory_warning_emitted = not nvmap_path_available
    cgroup = resolve_cgroup_target(args.container)
    if cgroup is None:
        warnings.append(
            "target cgroup not detected; container totals unavailable"
            + (f" for {args.container}" if args.container else "")
        )
    perf_cgroup = resolve_perf_cgroup_name(cgroup)
    if args.container and args.perf_mode == "stat" and not perf_cgroup:
        warnings.append(
            "perf cgroup not detected; perf stat will use system-wide scope"
        )
    children = ChildProcesses(
        run_dir=run_dir,
        interval_ms=args.interval_ms,
        perf_mode=args.perf_mode,
        perf_events=args.perf_events,
        record_frequency=args.record_frequency,
        record_call_graph=args.record_call_graph,
        perf_cgroup=perf_cgroup,
        process_network_mode=args.process_network_mode,
        container=args.container,
        tegra_sink=sinks["tegra"],
        warnings=warnings,
    )
    children.start()

    cyber_sampler = CyberDumpSampler(args.cyber_dump_dir, sinks["cyber"])
    process_re = re.compile(args.process_regex, re.IGNORECASE)

    previous_cpu = read_proc_stat()
    previous_cgroup = read_cgroup_snapshot(cgroup)
    previous_disk = read_diskstats()
    previous_process: dict[tuple[int, int], dict] = {}
    namespace_pid_cache: dict[tuple[int, int], int] = {}
    extra_instrumentation_pids: set[int] = set()
    previous_instrumentation: dict[tuple[int, int], dict] = {}
    for instrumentation_pid in {os.getpid()} | children.pids:
        snapshot = read_process_snapshot(instrumentation_pid)
        if snapshot is not None:
            previous_instrumentation[
                (instrumentation_pid, snapshot["start_ticks"])
            ] = snapshot
    previous_mono_ns = time.monotonic_ns()
    sample_index = 0
    pss_every = max(1, round(args.pss_interval_s * 1000.0 / args.interval_ms))
    latest_gpu_memory: dict[int, float] | None = None

    meta["state"] = "running"
    meta["cgroup_path"] = (
        str(cgroup.get("procs", "")) if cgroup else ""
    )
    meta["cgroup_version"] = str(cgroup.get("version", "")) if cgroup else ""
    meta["container_id"] = (
        str(cgroup.get("container_id", "")) if cgroup else ""
    )
    meta["container_init_pid"] = None
    meta["perf_scope"] = (
        f"container:{perf_cgroup}" if perf_cgroup else "system"
    )
    meta["warnings"] = warnings
    _atomic_json(metadata_path, meta)
    (run_dir / "ready").write_text(
        f"{time.time_ns()}\n",
        encoding="utf-8",
    )

    interval_s = args.interval_ms / 1000.0
    next_deadline = time.monotonic() + interval_s
    try:
        while not STOP_EVENT.is_set():
            wait_s = max(0.0, next_deadline - time.monotonic())
            if STOP_EVENT.wait(wait_s):
                break

            wall_ns = time.time_ns()
            mono_ns = time.monotonic_ns()
            elapsed_s = max(1e-6, (mono_ns - previous_mono_ns) / 1e9)
            sample_index += 1

            current_cpu = read_proc_stat()
            for row in cpu_delta_rows(previous_cpu, current_cpu, wall_ns, mono_ns):
                sinks["cpu"].write(row)
            previous_cpu = current_cpu

            sinks["memory"].write(memory_row(read_meminfo(), wall_ns, mono_ns))

            current_cgroup = read_cgroup_snapshot(cgroup)
            if current_cgroup:
                sinks["cgroup"].write(
                    cgroup_row(
                        current_cgroup,
                        previous_cgroup,
                        elapsed_s,
                        wall_ns,
                        mono_ns,
                    )
                )
                previous_cgroup = current_cgroup

            current_disk = read_diskstats()
            for row in disk_rows(
                current_disk,
                previous_disk,
                elapsed_s,
                wall_ns,
                mono_ns,
            ):
                sinks["disk"].write(row)
            previous_disk = current_disk

            if (
                not extra_instrumentation_pids
                and children.container_nethogs_pid is not None
            ):
                nethogs_host_pid = resolve_host_pid_for_namespace_pid(
                    cgroup,
                    children.container_nethogs_pid,
                    "nethogs",
                )
                if nethogs_host_pid is not None:
                    extra_instrumentation_pids.add(nethogs_host_pid)
            instrumentation_pids = (
                {os.getpid()} | children.pids | extra_instrumentation_pids
            )
            excluded = set(instrumentation_pids)
            pids = discover_processes(
                args.process_scope,
                cgroup,
                process_re,
                excluded,
            )
            current_process: dict[tuple[int, int], dict] = {}
            # Take one expensive memory/GPU-allocation sample immediately so a
            # short run still has process PSS/nvmap coverage, then use the
            # independently configured low-frequency cadence.
            collect_pss = sample_index == 1 or sample_index % pss_every == 0
            gpu_memory_sample = read_nvmap_gpu_memory() if collect_pss else None
            process_network_sample = children.process_network_snapshot()
            if collect_pss:
                latest_gpu_memory = gpu_memory_sample
                if (
                    gpu_memory_sample is None
                    and not gpu_memory_warning_emitted
                ):
                    warnings.append(
                        "per-process GPU allocation unavailable: nvmap data "
                        "could not be read or its format was not recognized"
                    )
                    gpu_memory_warning_emitted = True
            for pid in pids:
                snapshot = read_process_snapshot(pid)
                if snapshot is None:
                    continue
                key = (pid, snapshot["start_ticks"])
                current_process[key] = snapshot
                smaps = read_smaps_rollup(pid) if collect_pss else None
                sinks["process"].write(
                    process_row(
                        snapshot,
                        previous_process.get(key),
                        elapsed_s,
                        wall_ns,
                        mono_ns,
                        smaps,
                        (
                            gpu_memory_sample.get(pid, 0.0)
                            if gpu_memory_sample is not None
                            else None
                        ),
                    )
                )
                if children.process_network_enabled:
                    network_pid = pid
                    if children.nethogs_pid_namespace == "container":
                        cached_namespace_pid = namespace_pid_cache.get(key)
                        if cached_namespace_pid is None:
                            cached_namespace_pid = read_namespace_pid(pid)
                            if cached_namespace_pid is not None:
                                namespace_pid_cache[key] = cached_namespace_pid
                        network_pid = (
                            cached_namespace_pid
                            if cached_namespace_pid is not None
                            else -1
                        )
                    network_values = process_network_sample.get(
                        network_pid, {}
                    )
                    sinks["process_network"].write(
                        {
                            "wall_time_ns": wall_ns,
                            "mono_time_ns": mono_ns,
                            "pid": pid,
                            "comm": snapshot["comm"],
                            "rx_kbps": network_values.get("rx_kbps", 0.0),
                            "tx_kbps": network_values.get("tx_kbps", 0.0),
                            "cmdline": snapshot["cmdline"],
                        }
                    )
            previous_process = current_process

            current_instrumentation: dict[tuple[int, int], dict] = {}
            for instrumentation_pid in instrumentation_pids:
                snapshot = read_process_snapshot(instrumentation_pid)
                if snapshot is None:
                    continue
                key = (instrumentation_pid, snapshot["start_ticks"])
                current_instrumentation[key] = snapshot
                instrumentation_smaps = (
                    read_smaps_rollup(instrumentation_pid)
                    if collect_pss
                    else None
                )
                sinks["collector"].write(
                    process_row(
                        snapshot,
                        previous_instrumentation.get(key),
                        elapsed_s,
                        wall_ns,
                        mono_ns,
                        instrumentation_smaps,
                        (
                            gpu_memory_sample.get(instrumentation_pid, 0.0)
                            if gpu_memory_sample is not None
                            else None
                        ),
                    )
                )
            previous_instrumentation = current_instrumentation

            cyber_sampler.sample(
                wall_ns,
                mono_ns,
                latest_gpu_memory,
            )
            children.poll_failures()

            if sample_index % max(1, round(5.0 / interval_s)) == 0:
                meta["last_heartbeat_wall_time_ns"] = wall_ns
                meta["samples"] = sample_index
                meta["warnings"] = list(dict.fromkeys(warnings))
                _atomic_json(metadata_path, meta)
                write_warnings(run_dir, warnings)

            previous_mono_ns = mono_ns
            next_deadline += interval_s
            if next_deadline < time.monotonic() - interval_s:
                warnings.append("sampler fell behind schedule; deadline reset")
                next_deadline = time.monotonic() + interval_s
    finally:
        collection_end_wall_time_ns = time.time_ns()
        collection_end_mono_time_ns = time.monotonic_ns()
        children.stop()
        for sink in sinks.values():
            sink.close()
        meta["state"] = "stopped"
        meta["end_wall_time_ns"] = collection_end_wall_time_ns
        meta["end_mono_time_ns"] = collection_end_mono_time_ns
        meta["samples"] = sample_index
        meta["warnings"] = list(dict.fromkeys(warnings))
        _atomic_json(metadata_path, meta)
        write_warnings(run_dir, warnings)
        try:
            (run_dir / "ready").unlink()
        except FileNotFoundError:
            pass
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Collect Orin/Apollo system, process, Cyber, GPU and perf metrics"
    )
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument(
        "--interval-ms",
        type=int,
        default=1000,
        help="System/PMU/tegrastats sampling period in milliseconds",
    )
    parser.add_argument(
        "--pss-interval-s",
        type=float,
        default=10.0,
        help="PSS and nvmap sampling period; these reads are more expensive",
    )
    parser.add_argument(
        "--flush-interval-s",
        type=float,
        default=5.0,
        help="Buffered CSV flush period",
    )
    parser.add_argument(
        "--process-scope",
        choices=("auto", "cgroup", "regex"),
        default="auto",
    )
    parser.add_argument("--process-regex", default=DEFAULT_PROCESS_RE)
    parser.add_argument(
        "--container",
        default="",
        help=(
            "Docker container name or ID; enables cgroup v1/v2 totals and "
            "limits process sampling to that container"
        ),
    )
    parser.add_argument(
        "--cyber-dump-dir",
        type=Path,
        default=Path(os.environ.get("APOLLO_ENV_WORKROOT", "/apollo")) / "dumps",
    )
    parser.add_argument(
        "--process-network-mode",
        choices=("auto", "off"),
        default="off",
        help="Optionally use one continuous nethogs sampler for per-process network rates",
    )
    parser.add_argument(
        "--perf-mode",
        choices=("off", "stat", "record"),
        default="off",
    )
    parser.add_argument(
        "--perf-events",
        default=",".join(DEFAULT_PERF_EVENTS),
        help="Comma-separated perf stat events",
    )
    parser.add_argument("--record-frequency", type=int, default=49)
    parser.add_argument(
        "--record-call-graph",
        choices=("fp", "dwarf", "lbr"),
        default="fp",
    )
    args = parser.parse_args(argv)
    if args.interval_ms < 100:
        parser.error("--interval-ms must be >= 100")
    if args.pss_interval_s <= 0:
        parser.error("--pss-interval-s must be > 0")
    if args.record_frequency <= 0:
        parser.error("--record-frequency must be > 0")
    args.perf_events = [
        token.strip() for token in args.perf_events.split(",") if token.strip()
    ]
    return args


def main(argv: list[str] | None = None) -> int:
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    return run_collection(parse_args(argv))


if __name__ == "__main__":
    raise SystemExit(main())
