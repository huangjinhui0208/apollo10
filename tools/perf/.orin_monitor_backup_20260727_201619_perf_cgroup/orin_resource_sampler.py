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
        minflt = int(rest[7])
        majflt = int(rest[9])
        cpu_ticks = int(rest[11]) + int(rest[12])
        threads = int(rest[17])
        start_ticks = int(rest[19])
        rss_pages = int(rest[21])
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
        "rss_mb": rss_pages * os.sysconf("SC_PAGE_SIZE") / 1024.0 / 1024.0,
        "threads": threads,
        "read_bytes": io_values.get("read_bytes", 0.0),
        "write_bytes": io_values.get("write_bytes", 0.0),
        "minflt": minflt,
        "majflt": majflt,
    }


def read_pss_mb(pid: int) -> float | None:
    for line in _read_text(Path("/proc") / str(pid) / "smaps_rollup").splitlines():
        if line.startswith("Pss:"):
            parts = line.split()
            if len(parts) >= 2:
                try:
                    return float(parts[1]) / 1024.0
                except ValueError:
                    return None
    return None


def process_row(
    snapshot: dict,
    previous: dict | None,
    elapsed_s: float,
    wall_ns: int,
    mono_ns: int,
    pss_mb: float | None,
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
        "cpu_pct_single_core": cpu_pct,
        "rss_mb": snapshot["rss_mb"],
        "pss_mb": "" if pss_mb is None else pss_mb,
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
        if snap["comm"] in {"perf", "tegrastats", "sleep"}:
            continue
        if use_cgroup or process_re.search(f"{snap['comm']} {snap['cmdline']}"):
            result.append(pid)
    return sorted(set(result))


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
                "weighted_io_ms_per_s": max(
                    0, values["weighted_io_ms"] - old["weighted_io_ms"]
                )
                / elapsed_s,
            }
        )
    return rows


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


class ChildProcesses:
    def __init__(
        self,
        run_dir: Path,
        interval_ms: int,
        perf_mode: str,
        perf_events: list[str],
        record_frequency: int,
        record_call_graph: str,
        tegra_sink: CsvSink,
        warnings: list[str],
    ) -> None:
        self.run_dir = run_dir
        self.interval_ms = interval_ms
        self.perf_mode = perf_mode
        self.perf_events = perf_events
        self.record_frequency = record_frequency
        self.record_call_graph = record_call_graph
        self.tegra_sink = tegra_sink
        self.warnings = warnings
        self.children: list[subprocess.Popen] = []
        self.threads: list[threading.Thread] = []
        self.open_files: list[object] = []
        self.perf_process: subprocess.Popen | None = None

    @property
    def pids(self) -> set[int]:
        return {proc.pid for proc in self.children if proc.pid}

    def start(self) -> None:
        self._start_tegrastats()
        self._start_perf()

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
                "--",
                "sleep",
                "2147483647",
            ]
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

    def poll_failures(self) -> None:
        for proc in self.children:
            code = proc.poll()
            if code is not None and code != 0:
                message = f"child process pid={proc.pid} exited early with code {code}"
                if message not in self.warnings:
                    self.warnings.append(message)

    def stop(self) -> None:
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
        "schema_version": 1,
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
                "weighted_io_ms_per_s",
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
    children = ChildProcesses(
        run_dir=run_dir,
        interval_ms=args.interval_ms,
        perf_mode=args.perf_mode,
        perf_events=args.perf_events,
        record_frequency=args.record_frequency,
        record_call_graph=args.record_call_graph,
        tegra_sink=sinks["tegra"],
        warnings=warnings,
    )
    children.start()

    cgroup = resolve_cgroup_target(args.container)
    if cgroup is None:
        warnings.append(
            "target cgroup not detected; container totals unavailable"
            + (f" for {args.container}" if args.container else "")
        )
    cyber_sampler = CyberDumpSampler(args.cyber_dump_dir, sinks["cyber"])
    process_re = re.compile(args.process_regex, re.IGNORECASE)

    previous_cpu = read_proc_stat()
    previous_cgroup = read_cgroup_snapshot(cgroup)
    previous_disk = read_diskstats()
    previous_process: dict[tuple[int, int], dict] = {}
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

            excluded = {os.getpid()} | children.pids
            pids = discover_processes(
                args.process_scope,
                cgroup,
                process_re,
                excluded,
            )
            current_process: dict[tuple[int, int], dict] = {}
            collect_pss = sample_index % pss_every == 0
            gpu_memory_sample = read_nvmap_gpu_memory() if collect_pss else None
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
                sinks["process"].write(
                    process_row(
                        snapshot,
                        previous_process.get(key),
                        elapsed_s,
                        wall_ns,
                        mono_ns,
                        read_pss_mb(pid) if collect_pss else None,
                        (
                            gpu_memory_sample.get(pid, 0.0)
                            if gpu_memory_sample is not None
                            else None
                        ),
                    )
                )
            previous_process = current_process

            current_instrumentation: dict[tuple[int, int], dict] = {}
            for instrumentation_pid in {os.getpid()} | children.pids:
                snapshot = read_process_snapshot(instrumentation_pid)
                if snapshot is None:
                    continue
                key = (instrumentation_pid, snapshot["start_ticks"])
                current_instrumentation[key] = snapshot
                sinks["collector"].write(
                    process_row(
                        snapshot,
                        previous_instrumentation.get(key),
                        elapsed_s,
                        wall_ns,
                        mono_ns,
                        read_pss_mb(instrumentation_pid) if collect_pss else None,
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
        "--perf-mode",
        choices=("off", "stat", "record"),
        default="stat",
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
