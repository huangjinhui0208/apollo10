#!/usr/bin/env python3
"""Analyze an Orin/Apollo resource collection run.

Inputs are produced by orin_resource_sampler.py.  The analyzer preserves the
normalized time series, writes compact CSV summaries, creates self-contained
PNG figures, and builds a Markdown summary.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pandas as pd


NUMERIC_COLUMNS = {
    "wall_time_ns",
    "mono_time_ns",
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
    "pid",
    "processor",
    "cpu_pct_single_core",
    "rss_mb",
    "pss_mb",
    "pss_anon_mb",
    "pss_file_mb",
    "pss_shmem_mb",
    "shared_mb",
    "vm_swap_mb",
    "swap_pss_mb",
    "threads",
    "voluntary_ctxt_switches",
    "nonvoluntary_ctxt_switches",
    "voluntary_ctxt_switches_per_s",
    "nonvoluntary_ctxt_switches_per_s",
    "read_kbps",
    "write_kbps",
    "minor_faults_per_s",
    "major_faults_per_s",
    "memory_current_mb",
    "memory_max_mb",
    "memory_peak_mb",
    "memory_anon_mb",
    "memory_file_mb",
    "memory_shmem_mb",
    "memory_swap_mb",
    "memory_pgfault_per_s",
    "memory_pgmajfault_per_s",
    "memory_workingset_refault_per_s",
    "memory_failcnt",
    "cpu_usage_usec",
    "cpu_user_usec",
    "cpu_system_usec",
    "nr_periods",
    "nr_throttled",
    "throttled_usec",
    "throttle_time_pct",
    "throttled_period_pct",
    "oom",
    "oom_kill",
    "reads_per_s",
    "writes_per_s",
    "io_busy_pct",
    "read_await_ms",
    "write_await_ms",
    "avg_queue_depth",
    "io_in_progress",
    "weighted_io_ms_per_s",
    "gpu_memory_mb",
    "disk_read_kbps",
    "disk_write_kbps",
    "proc_latency_ms",
    "avg10_pct",
    "avg60_pct",
    "avg300_pct",
    "total_stall_us",
    "stall_pct_interval",
    "pswpin_pages_per_s",
    "pswpout_pages_per_s",
    "pswpin_mb_per_s",
    "pswpout_mb_per_s",
    "pgscan_pages_per_s",
    "pgsteal_pages_per_s",
    "allocstall_per_s",
    "rx_kbps",
    "tx_kbps",
    "speed_mbps",
    "rx_bandwidth_pct",
    "tx_bandwidth_pct",
    "rx_packets_per_s",
    "tx_packets_per_s",
    "rx_drops_per_s",
    "tx_drops_per_s",
    "rx_errors_per_s",
    "tx_errors_per_s",
    "load1",
    "load5",
    "load15",
    "runnable_tasks",
    "total_tasks",
    "procs_running",
    "procs_blocked",
    "sched_run_ms_per_s",
    "sched_wait_ms_per_s",
    "sched_slices_per_s",
    "sched_avg_wait_ms",
}


def load_csv(path: Path) -> pd.DataFrame:
    if not path.is_file() or path.stat().st_size == 0:
        return pd.DataFrame()
    try:
        frame = pd.read_csv(path)
    except (pd.errors.EmptyDataError, pd.errors.ParserError):
        return pd.DataFrame()
    for column in frame.columns:
        if column in NUMERIC_COLUMNS:
            frame[column] = pd.to_numeric(frame[column], errors="coerce")
    return frame


def add_relative_time(
    frame: pd.DataFrame,
    start_mono_ns: float | None,
) -> pd.DataFrame:
    if frame.empty:
        return frame
    result = frame.copy()
    if "mono_time_ns" in result.columns:
        mono = pd.to_numeric(result["mono_time_ns"], errors="coerce")
        base = start_mono_ns
        if base is None or not math.isfinite(float(base)):
            base = float(mono.dropna().min()) if mono.notna().any() else 0.0
        result["time_s"] = (mono - float(base)) / 1e9
    elif "time_s" not in result.columns:
        result["time_s"] = np.arange(len(result), dtype=float)
    return result


def filter_window(
    frame: pd.DataFrame,
    start_s: float | None,
    end_s: float | None,
) -> pd.DataFrame:
    if frame.empty or "time_s" not in frame.columns:
        return frame
    mask = pd.Series(True, index=frame.index)
    if start_s is not None:
        mask &= frame["time_s"] >= start_s
    if end_s is not None:
        mask &= frame["time_s"] <= end_s
    return frame.loc[mask].copy()


def quantile_stats(
    values: pd.Series,
    saturation_threshold: float | None = None,
) -> dict:
    clean = pd.to_numeric(values, errors="coerce").dropna()
    if clean.empty:
        return {
            "sample_count": 0,
            "mean": np.nan,
            "min": np.nan,
            "p50": np.nan,
            "p95": np.nan,
            "p99": np.nan,
            "max": np.nan,
            "saturation_pct": np.nan,
        }
    return {
        "sample_count": int(clean.size),
        "mean": float(clean.mean()),
        "min": float(clean.min()),
        "p50": float(clean.quantile(0.50)),
        "p95": float(clean.quantile(0.95)),
        "p99": float(clean.quantile(0.99)),
        "max": float(clean.max()),
        "saturation_pct": (
            float((clean >= saturation_threshold).mean() * 100.0)
            if saturation_threshold is not None
            else np.nan
        ),
    }


def slope_per_minute(time_s: pd.Series, values: pd.Series) -> float:
    x = pd.to_numeric(time_s, errors="coerce")
    y = pd.to_numeric(values, errors="coerce")
    valid = x.notna() & y.notna()
    if valid.sum() < 2 or float(x[valid].max() - x[valid].min()) <= 0:
        return np.nan
    slope_per_second = float(np.polyfit(x[valid], y[valid], 1)[0])
    return slope_per_second * 60.0


def metric_row(
    name: str,
    unit: str,
    frame: pd.DataFrame,
    column: str,
    saturation_threshold: float | None = None,
    trend: bool = False,
) -> dict:
    stats = quantile_stats(
        frame[column] if column in frame else pd.Series(dtype=float),
        saturation_threshold,
    )
    return {
        "metric": name,
        "unit": unit,
        **stats,
        "trend_per_min": (
            slope_per_minute(frame["time_s"], frame[column])
            if trend and "time_s" in frame and column in frame
            else np.nan
        ),
    }


def parse_tegrastats_line(raw: str) -> dict:
    result: dict[str, float] = {}
    ram = re.search(r"\bRAM\s+(\d+(?:\.\d+)?)/(\d+(?:\.\d+)?)MB", raw)
    swap = re.search(r"\bSWAP\s+(\d+(?:\.\d+)?)/(\d+(?:\.\d+)?)MB", raw)
    gpu = re.search(
        r"\bGR3D_FREQ\s+(\d+(?:\.\d+)?)%(?:@\[(?P<gpu_list>[^\]]+)\]|@(?P<gpu_one>\d+(?:\.\d+)?))?",
        raw,
    )
    emc = re.search(
        r"\bEMC_FREQ\s+(\d+(?:\.\d+)?)%(?:@(?P<emc_freq>\d+(?:\.\d+)?))?",
        raw,
    )
    if ram:
        result["ram_used_mb"] = float(ram.group(1))
        result["ram_total_mb"] = float(ram.group(2))
    if swap:
        result["swap_used_mb"] = float(swap.group(1))
        result["swap_total_mb"] = float(swap.group(2))
    if gpu:
        result["gpu_util_pct"] = float(gpu.group(1))
        gpu_freqs = re.findall(
            r"\d+(?:\.\d+)?",
            gpu.group("gpu_list") or gpu.group("gpu_one") or "",
        )
        if gpu_freqs:
            result["gpu_freq_mhz"] = max(float(value) for value in gpu_freqs)
    if emc:
        result["emc_util_pct"] = float(emc.group(1))
        if emc.group("emc_freq"):
            result["emc_freq_mhz"] = float(emc.group("emc_freq"))

    def frequency_mhz(value: str) -> float:
        parsed = float(value)
        return parsed / 1000.0 if parsed > 10000.0 else parsed

    pva_pattern = re.compile(
        r"\b(PVA\d*)_FREQ\s+"
        r"(?:\[([^\]]+)\]|(\d+(?:\.\d+)?)%)"
        r"(?:@(?:\[([^\]]+)\]|(\d+(?:\.\d+)?)))?"
    )
    for match in pva_pattern.finditer(raw):
        name = match.group(1).lower()
        util_values = re.findall(
            r"\d+(?:\.\d+)?",
            match.group(2) or match.group(3) or "",
        )
        freq_values = re.findall(
            r"\d+(?:\.\d+)?",
            match.group(4) or match.group(5) or "",
        )
        if util_values:
            result[f"{name}_util_pct"] = max(
                float(value) for value in util_values
            )
        if freq_values:
            result[f"{name}_freq_mhz"] = max(
                frequency_mhz(value) for value in freq_values
            )

    accelerator_pattern = re.compile(
        r"\b(?P<name>NVDLA\d*|DLA\d*|VIC)(?:_FREQ)?\s+"
        r"(?:(?P<util>\d+(?:\.\d+)?)%@)?"
        r"(?:\[(?P<freq_list>[^\]]+)\]|(?P<freq_one>\d+(?:\.\d+)?))"
    )
    for match in accelerator_pattern.finditer(raw):
        name = match.group("name").lower().replace("nvdla", "dla")
        if match.group("util"):
            result[f"{name}_util_pct"] = float(match.group("util"))
        freq_values = re.findall(
            r"\d+(?:\.\d+)?",
            match.group("freq_list") or match.group("freq_one") or "",
        )
        if freq_values:
            result[f"{name}_freq_mhz"] = max(
                frequency_mhz(value) for value in freq_values
            )

    temps = [
        (name, float(value))
        for name, value in re.findall(
            r"([A-Za-z0-9_]+)@(-?\d+(?:\.\d+)?)C",
            raw,
        )
    ]
    if temps:
        result["temp_max_c"] = max(value for _, value in temps)
        for name, value in temps:
            lower = name.lower()
            if lower in ("cpu", "gpu", "soc", "tj"):
                result[f"temp_{lower}_c"] = value

    power_matches = re.findall(
        r"\b([A-Za-z0-9_]+)\s+(\d+(?:\.\d+)?)mW/(\d+(?:\.\d+)?)mW",
        raw,
    )
    power_map = {
        name: (float(current), float(average))
        for name, current, average in power_matches
    }
    reported_rail_currents = []
    reported_rail_averages = []
    for name, (current, average) in power_map.items():
        if name.upper() == "NC":
            continue
        normalized = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
        result[f"power_{normalized}_mw"] = current
        result[f"power_{normalized}_avg_mw"] = average
        reported_rail_currents.append(current)
        reported_rail_averages.append(average)
    if reported_rail_currents:
        result["power_reported_rails_sum_mw"] = sum(reported_rail_currents)
        result["power_reported_rails_sum_avg_mw"] = sum(reported_rail_averages)
    for preferred in ("VDD_IN", "POM_5V_IN", "VIN_SYS_5V0"):
        if preferred in power_map:
            result["power_total_mw"] = power_map[preferred][0]
            result["power_total_avg_mw"] = power_map[preferred][1]
            result["power_input_rail"] = preferred
            break
    return result


def parse_tegrastats(raw_frame: pd.DataFrame) -> pd.DataFrame:
    rows: list[dict] = []
    if raw_frame.empty or "raw" not in raw_frame:
        return pd.DataFrame()
    for _, row in raw_frame.iterrows():
        parsed = parse_tegrastats_line(str(row["raw"]))
        parsed["wall_time_ns"] = row.get("wall_time_ns", np.nan)
        parsed["mono_time_ns"] = row.get("mono_time_ns", np.nan)
        rows.append(parsed)
    return pd.DataFrame(rows)


def _to_float(token: str) -> float | None:
    value = token.strip().replace(" ", "")
    if not value or value.startswith("<"):
        return None
    value = value.rstrip("%")
    try:
        return float(value)
    except ValueError:
        return None


def parse_perf_stat(
    path: Path,
    expected_events: list[str],
) -> tuple[pd.DataFrame, list[str]]:
    rows: list[dict] = []
    notes: list[str] = []
    if not path.is_file():
        return pd.DataFrame(), ["perf_stat.csv is missing"]
    expected = set(expected_events)
    unsupported: set[str] = set()
    text = path.read_text(encoding="utf-8", errors="replace")
    first_data_line = next(
        (
            line
            for line in text.splitlines()
            if line.strip() and not line.lstrip().startswith("#")
        ),
        "",
    )
    delimiter = (
        ";"
        if first_data_line.count(";") > first_data_line.count(",")
        else ","
    )
    for raw_row in csv.reader(text.splitlines(), delimiter=delimiter):
        tokens = [token.strip() for token in raw_row]
        if not tokens or not any(tokens):
            continue
        if tokens[0].startswith("#"):
            continue
        event_idx = None
        event_name = ""
        for idx, token in enumerate(tokens):
            base = token.split(":", 1)[0]
            if token in expected or base in expected:
                event_idx = idx
                event_name = base
                break
        if event_idx is None:
            continue

        cpu = "all"
        for token in tokens[:event_idx]:
            if re.fullmatch(r"CPU\d+", token, flags=re.IGNORECASE):
                cpu = token.upper()
                break

        timestamp = None
        for token in tokens[:event_idx]:
            value = _to_float(token)
            if value is not None:
                timestamp = value
                break

        value = None
        event_unsupported = False
        for token in reversed(tokens[:event_idx]):
            if re.fullmatch(r"CPU\d+", token, flags=re.IGNORECASE):
                continue
            candidate = _to_float(token)
            if candidate is None:
                if "not supported" in token or "not counted" in token:
                    unsupported.add(event_name)
                    event_unsupported = True
                    break
                continue
            value = candidate
            break
        if event_unsupported or value is None:
            continue

        running_pct = np.nan
        after = tokens[event_idx + 1 :]
        for token in after:
            candidate = _to_float(token)
            if candidate is not None and 0 <= candidate <= 100:
                running_pct = candidate
                break
        rows.append(
            {
                "time_s": timestamp,
                "cpu": cpu,
                "event": event_name,
                "value": value,
                "running_pct": running_pct,
            }
        )
    if unsupported:
        notes.append("Unsupported/not-counted perf events: " + ", ".join(sorted(unsupported)))
    frame = pd.DataFrame(rows)
    return frame, notes


def build_perf_views(
    perf: pd.DataFrame,
) -> tuple[pd.DataFrame, pd.DataFrame, list[str]]:
    if perf.empty:
        return pd.DataFrame(), pd.DataFrame(), []
    notes: list[str] = []
    aggregate = (
        perf.groupby(["time_s", "event"], as_index=False)["value"]
        .sum()
        .sort_values(["time_s", "event"])
    )
    summary_rows = []
    for event, group in aggregate.groupby("event"):
        summary_rows.append({"event": event, **quantile_stats(group["value"])})
    summary = pd.DataFrame(summary_rows)

    pivot = aggregate.pivot(index="time_s", columns="event", values="value")
    derived = pd.DataFrame(index=pivot.index)
    if {"instructions", "cycles"}.issubset(pivot.columns):
        derived["ipc"] = pivot["instructions"] / pivot["cycles"].replace(0, np.nan)
    if {"cache-misses", "cache-references"}.issubset(pivot.columns):
        derived["cache_miss_pct"] = (
            pivot["cache-misses"] / pivot["cache-references"].replace(0, np.nan) * 100.0
        )
    if {"branch-misses", "branches"}.issubset(pivot.columns):
        derived["branch_miss_pct"] = (
            pivot["branch-misses"] / pivot["branches"].replace(0, np.nan) * 100.0
        )
    derived = derived.reset_index()

    running = pd.to_numeric(perf.get("running_pct"), errors="coerce").dropna()
    if not running.empty and float(running.min()) < 90.0:
        notes.append(
            f"perf counter multiplexing detected: minimum running ratio {running.min():.2f}%"
        )
    return summary, derived, notes


def analyze_perf_record(run_dir: Path, out_dir: Path) -> list[str]:
    """Create a text report and an optional FlameGraph from perf.data."""
    data_path = run_dir / "perf.data"
    if not data_path.is_file():
        return []
    notes: list[str] = []
    perf = shutil.which("perf")
    if not perf:
        return ["perf.data exists but perf is unavailable; record analysis skipped"]
    try:
        report = subprocess.run(
            [
                perf,
                "report",
                "--stdio",
                "-i",
                str(data_path),
                "--percent-limit",
                "0.5",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=300,
            check=False,
        )
        (out_dir / "perf_report.txt").write_text(
            report.stdout + ("\n" + report.stderr if report.stderr else ""),
            encoding="utf-8",
        )
        if report.returncode != 0:
            notes.append(
                f"perf report exited with code {report.returncode}; see perf_report.txt"
            )
        else:
            notes.append("perf record text report: perf_report.txt")
    except (OSError, subprocess.SubprocessError) as exc:
        notes.append(f"perf report failed: {exc}")
        return notes

    collapse = shutil.which("stackcollapse-perf.pl")
    flamegraph = shutil.which("flamegraph.pl")
    if not collapse or not flamegraph:
        notes.append(
            "FlameGraph scripts not found; install stackcollapse-perf.pl and "
            "flamegraph.pl to generate flamegraph.svg"
        )
        return notes

    folded_path = out_dir / "perf_folded.txt"
    try:
        with folded_path.open("w", encoding="utf-8") as folded:
            perf_script = subprocess.Popen(
                [perf, "script", "-i", str(data_path)],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            assert perf_script.stdout is not None
            collapse_proc = subprocess.Popen(
                [collapse],
                stdin=perf_script.stdout,
                stdout=folded,
                stderr=subprocess.PIPE,
                text=True,
            )
            perf_script.stdout.close()
            _, collapse_stderr = collapse_proc.communicate(timeout=300)
            perf_stderr = (
                perf_script.stderr.read()
                if perf_script.stderr is not None
                else ""
            )
            perf_code = perf_script.wait(timeout=30)
        if perf_code != 0 or collapse_proc.returncode != 0:
            notes.append(
                "FlameGraph stack collapse failed: "
                + " ".join(
                    value.strip()
                    for value in (perf_stderr, collapse_stderr)
                    if value and value.strip()
                )
            )
            return notes
        with folded_path.open("r", encoding="utf-8") as folded:
            with (out_dir / "flamegraph.svg").open("w", encoding="utf-8") as svg:
                flame = subprocess.run(
                    [flamegraph],
                    stdin=folded,
                    stdout=svg,
                    stderr=subprocess.PIPE,
                    text=True,
                    timeout=300,
                    check=False,
                )
        if flame.returncode == 0:
            notes.append("perf record FlameGraph: flamegraph.svg")
        else:
            notes.append(
                f"flamegraph.pl exited with code {flame.returncode}: "
                f"{flame.stderr.strip()}"
            )
    except (OSError, subprocess.SubprocessError) as exc:
        notes.append(f"FlameGraph generation failed: {exc}")
    return notes


def analyze_nsys_reports(run_dir: Path, out_dir: Path) -> list[str]:
    reports = sorted((run_dir / "nsys").glob("*.nsys-rep"))
    if not reports:
        return []
    notes: list[str] = []
    nsys = shutil.which("nsys")
    if not nsys:
        return [
            "Nsight report exists but nsys is unavailable; open the .nsys-rep "
            "with Nsight Systems GUI or analyze it on the Orin host"
        ]
    nsys_out = out_dir / "nsys"
    nsys_out.mkdir(parents=True, exist_ok=True)
    report_names = (
        "cuda_gpu_kern_sum",
        "cuda_api_sum",
        "cuda_gpu_mem_time_sum",
        "cuda_gpu_mem_size_sum",
        "nvtx_sum",
    )
    for report_path in reports:
        exported = 0
        for report_name in report_names:
            try:
                result = subprocess.run(
                    [
                        nsys,
                        "stats",
                        "--report",
                        report_name,
                        "--format",
                        "csv",
                        str(report_path),
                    ],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    timeout=300,
                    check=False,
                )
            except (OSError, subprocess.SubprocessError) as exc:
                notes.append(
                    f"Nsight stats failed for {report_path.name}: {exc}"
                )
                break
            if result.returncode != 0 or not result.stdout.strip():
                continue
            output_path = (
                nsys_out
                / f"{report_path.stem}_{report_name}.csv"
            )
            output_path.write_text(result.stdout, encoding="utf-8")
            exported += 1
        if exported:
            notes.append(
                f"Nsight Systems: exported {exported} CUDA/NVTX summaries "
                f"from {report_path.name} under analysis/nsys"
            )
        else:
            notes.append(
                f"Nsight Systems: no supported CUDA summary was exported "
                f"from {report_path.name}"
            )
    return notes


def build_per_core_summary(cpu: pd.DataFrame, threshold: float) -> pd.DataFrame:
    rows = []
    if cpu.empty:
        return pd.DataFrame()
    for name, group in cpu.groupby("cpu"):
        rows.append(
            {
                "cpu": name,
                **quantile_stats(group["busy_pct"], threshold),
                "frequency_khz_mean": pd.to_numeric(
                    group.get("frequency_khz"), errors="coerce"
                ).mean(),
                "frequency_khz_min": pd.to_numeric(
                    group.get("frequency_khz"), errors="coerce"
                ).min(),
            }
        )
    def order(value: str) -> tuple[int, int]:
        if value == "all":
            return (0, -1)
        match = re.search(r"(\d+)", value)
        return (1, int(match.group(1)) if match else 9999)
    result = pd.DataFrame(rows)
    ordered_index = sorted(
        result.index,
        key=lambda index: order(str(result.at[index, "cpu"])),
    )
    return result.loc[ordered_index].reset_index(drop=True)


def process_label(row: pd.Series) -> str:
    comm = str(row.get("comm", "unknown"))
    cmdline = str(row.get("cmdline", ""))
    process_group = re.search(
        r"(?:--process_group(?:=|\s+)|-p\s+)([^\s]+)",
        cmdline,
    )
    if process_group:
        return f"{comm}:{process_group.group(1)}"
    dags = re.findall(r"([A-Za-z0-9_.-]+\.dag)\b", cmdline)
    if dags:
        return f"{comm}:{'+'.join(dict.fromkeys(dags))}"
    return comm


def build_process_timeseries(process: pd.DataFrame) -> pd.DataFrame:
    if process.empty:
        return pd.DataFrame()
    work = process.copy()
    work["process_name"] = work.apply(process_label, axis=1)
    columns = [
        "time_s",
        "wall_time_ns",
        "mono_time_ns",
        "process_name",
        "pid",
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
    ]
    for column in columns:
        if column not in work:
            work[column] = np.nan
    return work[columns].sort_values(
        ["process_name", "pid", "time_s"],
        na_position="last",
    )


def _sum_if_present(frame: pd.DataFrame, column: str) -> float:
    if column not in frame:
        return np.nan
    values = pd.to_numeric(frame[column], errors="coerce").dropna()
    return float(values.sum()) if not values.empty else np.nan


def _numeric_column(frame: pd.DataFrame, column: str) -> pd.Series:
    if column not in frame:
        return pd.Series(dtype=float)
    return pd.to_numeric(frame[column], errors="coerce")


def build_process_pid_summary(process: pd.DataFrame) -> pd.DataFrame:
    rows = []
    if process.empty:
        return pd.DataFrame()
    work = process.copy()
    work["process_name"] = work.apply(process_label, axis=1)
    for group_key, group in work.groupby(["process_name", "pid"]):
        process_name, pid = group_key
        cpu = quantile_stats(group["cpu_pct_single_core"])
        rss = quantile_stats(group["rss_mb"])
        pss = pd.to_numeric(group.get("pss_mb"), errors="coerce")
        gpu_memory = (
            pd.to_numeric(group["gpu_memory_mb"], errors="coerce")
            if "gpu_memory_mb" in group
            else pd.Series(dtype=float)
        )
        rows.append(
            {
                "process_name": process_name,
                "pid": pid,
                "sample_count": cpu["sample_count"],
                "cpu_mean": cpu["mean"],
                "cpu_p95": cpu["p95"],
                "cpu_p99": cpu["p99"],
                "cpu_max": cpu["max"],
                "rss_mean_mb": rss["mean"],
                "rss_p95_mb": rss["p95"],
                "rss_max_mb": rss["max"],
                "pss_max_mb": pss.max() if pss.notna().any() else np.nan,
                "gpu_memory_max_mb": (
                    gpu_memory.max() if gpu_memory.notna().any() else np.nan
                ),
                "read_kbps_mean": pd.to_numeric(
                    group.get("read_kbps"), errors="coerce"
                ).mean(),
                "write_kbps_mean": pd.to_numeric(
                    group.get("write_kbps"), errors="coerce"
                ).mean(),
                "max_threads": pd.to_numeric(
                    group.get("threads"), errors="coerce"
                ).max(),
            }
        )
    return pd.DataFrame(rows).sort_values(
        "cpu_mean",
        ascending=False,
        na_position="last",
    )


def build_process_summary(process: pd.DataFrame) -> pd.DataFrame:
    """Summarize logical process groups without averaging duplicate PIDs.

    A process name can have multiple simultaneous PIDs when Apollo modules were
    launched repeatedly. Summing each timestamp before taking quantiles keeps
    CPU and memory totals meaningful and exposes duplicate-process pressure.
    """
    rows = []
    if process.empty:
        return pd.DataFrame()
    work = process.copy()
    work["process_name"] = work.apply(process_label, axis=1)
    for process_name, group in work.groupby("process_name"):
        timestamp_rows = []
        for time_s, sample in group.groupby("time_s"):
            timestamp_rows.append(
                {
                    "time_s": time_s,
                    "cpu_pct_single_core": _sum_if_present(
                        sample, "cpu_pct_single_core"
                    ),
                    "rss_mb": _sum_if_present(sample, "rss_mb"),
                    "pss_mb": _sum_if_present(sample, "pss_mb"),
                    "gpu_memory_mb": _sum_if_present(sample, "gpu_memory_mb"),
                    "read_kbps": _sum_if_present(sample, "read_kbps"),
                    "write_kbps": _sum_if_present(sample, "write_kbps"),
                    "threads": _sum_if_present(sample, "threads"),
                    "pid_count": int(
                        pd.to_numeric(sample["pid"], errors="coerce")
                        .dropna()
                        .nunique()
                    ),
                }
            )
        aggregate = pd.DataFrame(timestamp_rows)
        cpu = quantile_stats(aggregate["cpu_pct_single_core"])
        rss = quantile_stats(aggregate["rss_mb"])
        pss = pd.to_numeric(aggregate["pss_mb"], errors="coerce")
        gpu_memory = pd.to_numeric(
            aggregate["gpu_memory_mb"], errors="coerce"
        )
        rows.append(
            {
                "process_name": process_name,
                "pid_count_seen": int(
                    pd.to_numeric(group["pid"], errors="coerce")
                    .dropna()
                    .nunique()
                ),
                "pid_count_max": int(aggregate["pid_count"].max()),
                "sample_count": cpu["sample_count"],
                "cpu_mean": cpu["mean"],
                "cpu_p95": cpu["p95"],
                "cpu_p99": cpu["p99"],
                "cpu_max": cpu["max"],
                "rss_mean_mb": rss["mean"],
                "rss_p95_mb": rss["p95"],
                "rss_max_mb": rss["max"],
                "pss_max_mb": pss.max() if pss.notna().any() else np.nan,
                "gpu_memory_max_mb": (
                    gpu_memory.max() if gpu_memory.notna().any() else np.nan
                ),
                "read_kbps_mean": pd.to_numeric(
                    aggregate["read_kbps"], errors="coerce"
                ).mean(),
                "write_kbps_mean": pd.to_numeric(
                    aggregate["write_kbps"], errors="coerce"
                ).mean(),
                "max_threads": pd.to_numeric(
                    aggregate["threads"], errors="coerce"
                ).max(),
            }
        )
    return pd.DataFrame(rows).sort_values(
        "cpu_mean",
        ascending=False,
        na_position="last",
    )


def build_duplicate_processes(process_timeseries: pd.DataFrame) -> pd.DataFrame:
    if process_timeseries.empty:
        return pd.DataFrame()
    rows = []
    for process_name, group in process_timeseries.groupby("process_name"):
        pids = sorted(
            {
                int(value)
                for value in pd.to_numeric(
                    group["pid"], errors="coerce"
                ).dropna()
            }
        )
        if len(pids) <= 1:
            continue
        simultaneous = group.groupby("time_s")["pid"].nunique()
        rows.append(
            {
                "process_name": process_name,
                "pid_count_seen": len(pids),
                "pid_count_max": int(simultaneous.max()),
                "pids": ",".join(str(pid) for pid in pids),
            }
        )
    if not rows:
        return pd.DataFrame()
    return pd.DataFrame(rows).sort_values(
        ["pid_count_max", "process_name"],
        ascending=[False, True],
    )


def filter_cyber_to_observed_pids(
    cyber: pd.DataFrame,
    process: pd.DataFrame,
) -> tuple[pd.DataFrame, int, int]:
    if cyber.empty or process.empty or "pid" not in cyber or "pid" not in process:
        return cyber, 0, 0
    observed = {
        int(value)
        for value in pd.to_numeric(process["pid"], errors="coerce").dropna()
    }
    cyber_pid = pd.to_numeric(cyber["pid"], errors="coerce")
    keep = cyber_pid.isin(observed)
    excluded_rows = int((~keep).sum())
    excluded_pids = int(cyber_pid[~keep].dropna().nunique())
    return cyber.loc[keep].copy(), excluded_rows, excluded_pids


def build_cyber_summary(cyber: pd.DataFrame) -> pd.DataFrame:
    rows = []
    if cyber.empty:
        return pd.DataFrame()
    keys = ["process_name", "latency_name"]
    work = cyber.copy()
    for key in keys:
        work[key] = work[key].fillna("")
    for group_key, group in work.groupby(keys):
        process_name, latency_name = group_key
        cpu = quantile_stats(group["cpu_pct_single_core"])
        latency = quantile_stats(group["proc_latency_ms"])
        rows.append(
            {
                "process_name": process_name,
                "latency_name": latency_name,
                "sample_count": max(cpu["sample_count"], latency["sample_count"]),
                "cpu_mean": cpu["mean"],
                "cpu_p95": cpu["p95"],
                "cpu_max": cpu["max"],
                "rss_mean_mb": pd.to_numeric(group["rss_mb"], errors="coerce").mean(),
                "rss_max_mb": pd.to_numeric(group["rss_mb"], errors="coerce").max(),
                "gpu_memory_max_mb": pd.to_numeric(
                    group["gpu_memory_mb"], errors="coerce"
                ).max(),
                "proc_latency_p50_ms": latency["p50"],
                "proc_latency_p95_ms": latency["p95"],
                "proc_latency_p99_ms": latency["p99"],
                "proc_latency_max_ms": latency["max"],
            }
        )
    return pd.DataFrame(rows).sort_values(
        ["proc_latency_max_ms", "cpu_mean"],
        ascending=False,
        na_position="last",
    )


def build_disk_summary(disk: pd.DataFrame) -> pd.DataFrame:
    if disk.empty:
        return pd.DataFrame()
    rows = []
    for device, group in disk.groupby("device"):
        device_text = str(device)
        rows.append(
            {
                "device": device_text,
                "device_class": (
                    "compressed_swap"
                    if device_text.startswith("zram")
                    else "physical"
                ),
                "read_kbps_mean": pd.to_numeric(
                    group["read_kbps"], errors="coerce"
                ).mean(),
                "read_kbps_p95": pd.to_numeric(
                    group["read_kbps"], errors="coerce"
                ).quantile(0.95),
                "write_kbps_mean": pd.to_numeric(
                    group["write_kbps"], errors="coerce"
                ).mean(),
                "write_kbps_p95": pd.to_numeric(
                    group["write_kbps"], errors="coerce"
                ).quantile(0.95),
                "write_kbps_max": pd.to_numeric(
                    group["write_kbps"], errors="coerce"
                ).max(),
                "busy_pct_mean": pd.to_numeric(
                    group["io_busy_pct"], errors="coerce"
                ).mean(),
                "busy_pct_max": pd.to_numeric(
                    group["io_busy_pct"], errors="coerce"
                ).max(),
                "read_await_ms_p95": _numeric_column(
                    group, "read_await_ms"
                ).quantile(0.95),
                "write_await_ms_p95": _numeric_column(
                    group, "write_await_ms"
                ).quantile(0.95),
                "avg_queue_depth_max": _numeric_column(
                    group, "avg_queue_depth"
                ).max(),
            }
        )
    return pd.DataFrame(rows).sort_values(
        "write_kbps_mean",
        ascending=False,
        na_position="last",
    )


def build_network_summary(network: pd.DataFrame) -> pd.DataFrame:
    if network.empty:
        return pd.DataFrame()
    rows = []
    for (scope, interface), group in network.groupby(["scope", "interface"]):
        rows.append(
            {
                "scope": scope,
                "interface": interface,
                "rx_kbps_mean": _numeric_column(group, "rx_kbps").mean(),
                "rx_kbps_p95": _numeric_column(group, "rx_kbps").quantile(0.95),
                "tx_kbps_mean": _numeric_column(group, "tx_kbps").mean(),
                "tx_kbps_p95": _numeric_column(group, "tx_kbps").quantile(0.95),
                "speed_mbps": _numeric_column(group, "speed_mbps").max(),
                "rx_bandwidth_pct_max": _numeric_column(
                    group, "rx_bandwidth_pct"
                ).max(),
                "tx_bandwidth_pct_max": _numeric_column(
                    group, "tx_bandwidth_pct"
                ).max(),
                "drops_per_s_mean": (
                    _numeric_column(group, "rx_drops_per_s")
                    + _numeric_column(group, "tx_drops_per_s")
                ).mean(),
                "drops_per_s_max": (
                    _numeric_column(group, "rx_drops_per_s")
                    + _numeric_column(group, "tx_drops_per_s")
                ).max(),
                "errors_per_s_mean": (
                    _numeric_column(group, "rx_errors_per_s")
                    + _numeric_column(group, "tx_errors_per_s")
                ).mean(),
            }
        )
    return pd.DataFrame(rows).sort_values(
        ["scope", "rx_kbps_mean"],
        ascending=[True, False],
        na_position="last",
    )


def build_process_network_summary(process_network: pd.DataFrame) -> pd.DataFrame:
    if process_network.empty:
        return pd.DataFrame()
    work = process_network.copy()
    work["process_name"] = work.apply(process_label, axis=1)
    rows = []
    for (process_name, pid), group in work.groupby(["process_name", "pid"]):
        rx = _numeric_column(group, "rx_kbps")
        tx = _numeric_column(group, "tx_kbps")
        rows.append(
            {
                "process_name": process_name,
                "pid": pid,
                "rx_kbps_mean": rx.mean(),
                "rx_kbps_p95": rx.quantile(0.95),
                "rx_kbps_max": rx.max(),
                "tx_kbps_mean": tx.mean(),
                "tx_kbps_p95": tx.quantile(0.95),
                "tx_kbps_max": tx.max(),
                "total_kbps_mean": (rx + tx).mean(),
            }
        )
    return pd.DataFrame(rows).sort_values(
        "total_kbps_mean",
        ascending=False,
        na_position="last",
    )


def build_runtime_summary(
    pressure: pd.DataFrame,
    vmstat: pd.DataFrame,
    scheduler: pd.DataFrame,
    cgroup: pd.DataFrame,
) -> pd.DataFrame:
    rows: list[dict] = []
    if not pressure.empty:
        for (resource, scope), group in pressure.groupby(["resource", "scope"]):
            rows.append(
                metric_row(
                    f"psi_{resource}_{scope}",
                    "%",
                    group,
                    "stall_pct_interval",
                )
            )
    for metric, unit in (
        ("pswpin_mb_per_s", "MB/s"),
        ("pswpout_mb_per_s", "MB/s"),
        ("pgscan_pages_per_s", "pages/s"),
        ("pgsteal_pages_per_s", "pages/s"),
        ("allocstall_per_s", "events/s"),
    ):
        rows.append(metric_row(metric, unit, vmstat, metric))
    for metric, unit in (
        ("runnable_tasks", "tasks"),
        ("procs_blocked", "tasks"),
        ("sched_wait_ms_per_s", "ms/s"),
        ("sched_avg_wait_ms", "ms"),
    ):
        rows.append(metric_row(metric, unit, scheduler, metric))
    for metric, unit in (
        ("throttle_time_pct", "%"),
        ("throttled_period_pct", "%"),
        ("memory_pgmajfault_per_s", "faults/s"),
    ):
        rows.append(metric_row(f"cgroup_{metric}", unit, cgroup, metric))
    return pd.DataFrame(rows)


def _aggregate_disk_class(
    disk: pd.DataFrame,
    compressed_swap: bool,
) -> pd.DataFrame:
    if disk.empty or "device" not in disk:
        return pd.DataFrame()
    is_zram = disk["device"].astype(str).str.startswith("zram")
    selected = disk[is_zram if compressed_swap else ~is_zram]
    if selected.empty:
        return pd.DataFrame()
    return (
        selected.groupby("time_s")
        .agg(
            {
                "read_kbps": "sum",
                "write_kbps": "sum",
                "io_busy_pct": "max",
            }
        )
        .reset_index()
    )


def build_system_summary(
    cpu: pd.DataFrame,
    memory: pd.DataFrame,
    cgroup: pd.DataFrame,
    collector: pd.DataFrame,
    disk: pd.DataFrame,
    tegra: pd.DataFrame,
    threshold: float,
) -> pd.DataFrame:
    rows: list[dict] = []
    cpu_all = cpu[cpu["cpu"] == "all"] if not cpu.empty else cpu
    if not collector.empty:
        collector_agg = (
            collector.groupby("time_s")[
                ["cpu_pct_single_core", "rss_mb"]
            ]
            .sum()
            .reset_index()
        )
    else:
        collector_agg = collector
    rows.append(metric_row("system_cpu_busy", "%", cpu_all, "busy_pct", threshold))
    rows.append(metric_row("system_iowait", "%", cpu_all, "iowait_pct"))
    rows.append(metric_row("system_memory_used", "MB", memory, "mem_used_mb", trend=True))
    rows.append(metric_row("system_memory_available", "MB", memory, "mem_available_mb"))
    rows.append(
        metric_row(
            "nvmap_device_allocated",
            "MB",
            memory,
            "nvmap_mem_used_mb",
            trend=True,
        )
    )
    rows.append(metric_row("system_swap_used", "MB", memory, "swap_used_mb", trend=True))
    rows.append(
        metric_row(
            "container_cgroup_cpu_including_tools",
            "% of one core",
            cgroup,
            "cpu_pct_single_core",
        )
    )
    if not cgroup.empty and not collector_agg.empty:
        estimated = cgroup[["time_s", "cpu_pct_single_core"]].merge(
            collector_agg[["time_s", "cpu_pct_single_core"]],
            on="time_s",
            how="inner",
            suffixes=("_cgroup", "_tools"),
        )
        estimated["apollo_estimated_cpu_pct"] = (
            estimated["cpu_pct_single_core_cgroup"]
            - estimated["cpu_pct_single_core_tools"]
        ).clip(lower=0)
    else:
        estimated = pd.DataFrame()
    rows.append(
        metric_row(
            "apollo_estimated_cpu",
            "% of one core",
            estimated,
            "apollo_estimated_cpu_pct",
        )
    )
    rows.append(
        metric_row(
            "container_cgroup_memory",
            "MB",
            cgroup,
            "memory_current_mb",
            trend=True,
        )
    )
    rows.append(
        metric_row(
            "collector_cpu",
            "% of one core",
            collector_agg,
            "cpu_pct_single_core",
        )
    )
    rows.append(metric_row("collector_rss", "MB", collector_agg, "rss_mb"))

    physical_disk = _aggregate_disk_class(disk, compressed_swap=False)
    zram_disk = _aggregate_disk_class(disk, compressed_swap=True)
    rows.append(
        metric_row("physical_disk_read", "kB/s", physical_disk, "read_kbps")
    )
    rows.append(
        metric_row("physical_disk_write", "kB/s", physical_disk, "write_kbps")
    )
    rows.append(
        metric_row("physical_disk_max_busy", "%", physical_disk, "io_busy_pct")
    )
    rows.append(metric_row("zram_read", "kB/s", zram_disk, "read_kbps"))
    rows.append(metric_row("zram_write", "kB/s", zram_disk, "write_kbps"))
    rows.append(metric_row("zram_max_busy", "%", zram_disk, "io_busy_pct"))

    for metric, unit, column, saturation in (
        ("gpu_util", "%", "gpu_util_pct", threshold),
        ("emc_util", "%", "emc_util_pct", threshold),
        ("gpu_frequency", "MHz", "gpu_freq_mhz", None),
        ("emc_frequency", "MHz", "emc_freq_mhz", None),
        ("tegrastats_ram_used", "MB", "ram_used_mb", None),
        ("temperature_max", "C", "temp_max_c", None),
        ("input_rail_power", "mW", "power_total_mw", None),
        (
            "reported_power_rails_sum",
            "mW",
            "power_reported_rails_sum_mw",
            None,
        ),
    ):
        rows.append(metric_row(metric, unit, tegra, column, saturation))
    return pd.DataFrame(rows)


def build_audit_findings(
    memory: pd.DataFrame,
    cpu: pd.DataFrame,
    collector: pd.DataFrame,
    process_timeseries: pd.DataFrame,
    duplicate_processes: pd.DataFrame,
    disk: pd.DataFrame,
    tegra: pd.DataFrame,
    cgroup: pd.DataFrame,
    cyber_summary: pd.DataFrame,
    cyber_excluded_rows: int,
    cyber_excluded_pids: int,
) -> list[str]:
    findings: list[str] = []

    if not memory.empty:
        total = pd.to_numeric(
            memory["mem_total_mb"], errors="coerce"
        ) if "mem_total_mb" in memory else pd.Series(dtype=float)
        available = (
            pd.to_numeric(memory["mem_available_mb"], errors="coerce")
            if "mem_available_mb" in memory
            else pd.Series(dtype=float)
        )
        if available.notna().any():
            minimum = float(available.min())
            minimum_pct = (
                minimum / float(total.dropna().iloc[0]) * 100.0
                if total.notna().any() and float(total.dropna().iloc[0]) > 0
                else np.nan
            )
            if minimum_pct < 5.0:
                findings.append(
                    "Critical memory pressure: minimum MemAvailable was "
                    f"{minimum:.0f} MB ({minimum_pct:.1f}% of RAM)."
                )
        for column, label in (
            ("mem_used_mb", "system memory used"),
            ("nvmap_mem_used_mb", "NvMap allocation"),
            ("swap_used_mb", "swap used"),
        ):
            values = (
                pd.to_numeric(memory[column], errors="coerce").dropna()
                if column in memory
                else pd.Series(dtype=float)
            )
            if len(values) >= 2:
                delta = float(values.iloc[-1] - values.iloc[0])
                if abs(delta) >= 512.0:
                    findings.append(
                        f"{label} changed by {delta:+.0f} MB from the first "
                        "to the last sample; this is not a steady-state window."
                    )

    if not duplicate_processes.empty:
        apollo_duplicates = duplicate_processes[
            duplicate_processes["process_name"].astype(str).str.startswith(
                "mainboard:"
            )
        ]
        if not apollo_duplicates.empty:
            details = ", ".join(
                f"{row['process_name'].split(':', 1)[1]}="
                f"{int(row['pid_count_max'])} PIDs"
                for _, row in apollo_duplicates.head(8).iterrows()
            )
            findings.append(
                "Duplicate Apollo module instances were sampled concurrently: "
                + details
                + "."
            )

    if not collector.empty:
        collector_agg = (
            collector.groupby("time_s", as_index=False)[
                "cpu_pct_single_core"
            ].sum()
        )
        values = pd.to_numeric(
            collector_agg["cpu_pct_single_core"], errors="coerce"
        ).dropna()
        if not values.empty:
            findings.append(
                "Monitor overhead was "
                f"{values.mean():.1f}% of one core on average, "
                f"p95 {values.quantile(0.95):.1f}%, max {values.max():.1f}%."
            )
        pss_times = set()
        if not process_timeseries.empty and "pss_mb" in process_timeseries:
            pss_rows = process_timeseries.dropna(subset=["pss_mb"])
            pss_times = {
                round(float(value), 3)
                for value in pd.to_numeric(
                    pss_rows["time_s"], errors="coerce"
                ).dropna()
            }
        if pss_times:
            collector_agg["is_pss_sample"] = collector_agg["time_s"].map(
                lambda value: round(float(value), 3) in pss_times
            )
            during = pd.to_numeric(
                collector_agg.loc[
                    collector_agg["is_pss_sample"], "cpu_pct_single_core"
                ],
                errors="coerce",
            ).dropna()
            outside = pd.to_numeric(
                collector_agg.loc[
                    ~collector_agg["is_pss_sample"], "cpu_pct_single_core"
                ],
                errors="coerce",
            ).dropna()
            if not during.empty and not outside.empty:
                findings.append(
                    "PSS/NvMap samples are the main monitor cost: mean "
                    f"{during.mean():.1f}% of one core during PSS samples "
                    f"versus {outside.mean():.1f}% otherwise."
                )

    zram = _aggregate_disk_class(disk, compressed_swap=True)
    physical = _aggregate_disk_class(disk, compressed_swap=False)
    if not zram.empty:
        zram_write = pd.to_numeric(zram["write_kbps"], errors="coerce")
        physical_write = (
            pd.to_numeric(physical["write_kbps"], errors="coerce")
            if not physical.empty and "write_kbps" in physical
            else pd.Series(dtype=float)
        )
        findings.append(
            "Compressed-swap I/O averaged "
            f"{zram_write.mean() / 1024.0:.1f} MB/s write; physical-device "
            "write averaged "
            + (
                f"{physical_write.mean() / 1024.0:.1f} MB/s."
                if not physical_write.empty
                else "unavailable."
            )
        )

    if not tegra.empty and "gpu_util_pct" in tegra:
        gpu = pd.to_numeric(tegra["gpu_util_pct"], errors="coerce").dropna()
        if not gpu.empty:
            findings.append(
                "GPU utilization was "
                f"{gpu.mean():.1f}% on average and at least 95% for "
                f"{(gpu >= 95.0).mean() * 100.0:.1f}% of samples."
            )

    if not cpu.empty:
        per_core = cpu[cpu["cpu"] != "all"]
        if not per_core.empty:
            saturated = per_core[
                pd.to_numeric(
                    per_core["busy_pct"], errors="coerce"
                ) >= 90.0
            ]
            if not saturated.empty:
                core_counts = (
                    saturated.groupby("cpu").size().sort_values(ascending=False)
                )
                findings.append(
                    "Localized CPU saturation occurred despite system-wide "
                    "headroom: "
                    + ", ".join(
                        f"{core}={int(count)} samples"
                        for core, count in core_counts.items()
                    )
                    + "."
                )

    if cgroup.empty:
        findings.append(
            "Container cgroup totals are missing because this Orin uses a "
            "hybrid cgroup v1/v2 layout not yet captured by this run."
        )
    if not cyber_summary.empty:
        latency = cyber_summary[
            pd.to_numeric(
                cyber_summary["proc_latency_max_ms"], errors="coerce"
            ).notna()
        ]
        if not latency.empty:
            worst = latency.sort_values(
                "proc_latency_max_ms", ascending=False
            ).iloc[0]
            findings.append(
                "Worst active Cyber latency statistic was "
                f"{float(worst['proc_latency_max_ms']):.3f} ms for "
                f"{worst['process_name']}: {worst['latency_name']}."
            )
    if cyber_excluded_rows:
        findings.append(
            "Cyber dump filtering excluded "
            f"{cyber_excluded_rows} rows from {cyber_excluded_pids} stale or "
            "unobserved PIDs; the active Cyber summary only includes PIDs "
            "seen in process_metrics.csv."
        )
    return findings


def _quality_row(
    source: str,
    frame: pd.DataFrame,
    expected_interval_s: float | None,
    window_start_s: float | None,
    window_end_s: float | None,
) -> dict:
    times = np.array([], dtype=float)
    if not frame.empty and "time_s" in frame:
        times = np.sort(
            pd.to_numeric(frame["time_s"], errors="coerce").dropna().unique()
        )

    first_sample = float(times[0]) if len(times) else np.nan
    last_sample = float(times[-1]) if len(times) else np.nan
    effective_start = (
        float(window_start_s)
        if window_start_s is not None
        else first_sample
    )
    effective_end = (
        float(window_end_s)
        if window_end_s is not None
        else last_sample
    )
    valid_window = (
        math.isfinite(effective_start)
        and math.isfinite(effective_end)
        and effective_end >= effective_start
    )
    diffs = np.diff(times)
    duration = float(times[-1] - times[0]) if len(times) >= 2 else 0.0
    median_interval = float(np.median(diffs)) if len(diffs) else np.nan
    expected_timestamps: int | float = np.nan
    coverage_pct = np.nan
    start_gap = np.nan
    end_gap = np.nan
    gap_count = 0
    window_status = "no_data"

    if len(times) and valid_window:
        start_gap = max(0.0, first_sample - effective_start)
        end_gap = max(0.0, effective_end - last_sample)

    if expected_interval_s is None:
        if len(times):
            window_status = "event_driven"
    else:
        expected_interval_s = max(float(expected_interval_s), 1e-9)
        if valid_window:
            window_duration = max(0.0, effective_end - effective_start)
            expected_timestamps = max(
                1,
                int(round(window_duration / expected_interval_s)),
            )
            coverage_pct = min(
                100.0,
                float(len(times)) / expected_timestamps * 100.0,
            )
        gap_threshold = expected_interval_s * 1.5
        gap_count = int(np.sum(diffs > gap_threshold)) if len(diffs) else 0
        if len(times) and valid_window:
            boundary_tolerance = expected_interval_s * 1.5
            window_status = (
                "complete"
                if start_gap <= boundary_tolerance
                and end_gap <= boundary_tolerance
                and gap_count == 0
                else "incomplete"
            )

    return {
        "source": source,
        "window_status": window_status,
        "window_start_s": effective_start,
        "window_end_s": effective_end,
        "first_sample_s": first_sample,
        "last_sample_s": last_sample,
        "start_gap_s": start_gap,
        "end_gap_s": end_gap,
        "expected_interval_s": expected_interval_s,
        "sample_timestamps": int(len(times)),
        "expected_timestamps": expected_timestamps,
        "sample_coverage_pct": coverage_pct,
        "duration_s": duration if len(times) else np.nan,
        "effective_hz": (
            float((len(times) - 1) / duration)
            if len(times) >= 2 and duration > 0
            else np.nan
        ),
        "median_interval_s": median_interval,
        "p95_interval_s": (
            float(np.quantile(diffs, 0.95)) if len(diffs) else np.nan
        ),
        "max_interval_s": float(np.max(diffs)) if len(diffs) else np.nan,
        "gap_count": gap_count,
    }


def build_quality_summary(
    sources: dict[str, pd.DataFrame],
    expected_interval_s: float,
    window_start_s: float | None = None,
    window_end_s: float | None = None,
    source_intervals_s: dict[str, float | None] | None = None,
) -> pd.DataFrame:
    source_intervals_s = source_intervals_s or {}
    return pd.DataFrame(
        [
            _quality_row(
                name,
                frame,
                source_intervals_s.get(name, expected_interval_s),
                window_start_s,
                window_end_s,
            )
            for name, frame in sources.items()
        ]
    )


def build_process_quality_summary(
    process_timeseries: pd.DataFrame,
    expected_interval_s: float,
    window_start_s: float | None,
    window_end_s: float | None,
) -> pd.DataFrame:
    if process_timeseries.empty:
        return pd.DataFrame()
    rows: list[dict] = []
    for (name, pid), group in process_timeseries.groupby(
        ["process_name", "pid"],
    ):
        row = _quality_row(
            str(name),
            group,
            expected_interval_s,
            window_start_s,
            window_end_s,
        )
        row["process_name"] = row.pop("source")
        row["pid"] = pid
        rows.append(row)
    return pd.DataFrame(rows).sort_values(
        ["window_status", "process_name", "pid"],
        na_position="last",
    )


def _setup_matplotlib() -> object:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update(
        {
            "figure.dpi": 120,
            "axes.grid": True,
            "grid.alpha": 0.25,
            "font.size": 9,
        }
    )
    return plt


def _add_horizontal_bar_labels(axis, bars) -> None:
    if hasattr(axis, "bar_label"):
        axis.bar_label(bars, fmt="%.1f", padding=3, fontsize=8)
        return
    for bar in bars:
        value = float(bar.get_width())
        axis.annotate(
            f"{value:.1f}",
            xy=(value, bar.get_y() + bar.get_height() / 2.0),
            xytext=(3, 0),
            textcoords="offset points",
            ha="left",
            va="center",
            fontsize=8,
        )


def _compact_process_name(value: object, max_chars: int = 64) -> str:
    text = str(value)
    if len(text) <= max_chars:
        return text
    side = max(8, (max_chars - 1) // 2)
    return f"{text[:side]}…{text[-side:]}"


def generate_plots(
    figures_dir: Path,
    cpu: pd.DataFrame,
    memory: pd.DataFrame,
    cgroup: pd.DataFrame,
    collector: pd.DataFrame,
    disk: pd.DataFrame,
    network: pd.DataFrame,
    process_network: pd.DataFrame,
    process_timeseries: pd.DataFrame,
    process_summary: pd.DataFrame,
    process_pid_summary: pd.DataFrame,
    tegra: pd.DataFrame,
    perf_derived: pd.DataFrame,
) -> tuple[list[Path], list[str]]:
    figures_dir.mkdir(parents=True, exist_ok=True)
    notes: list[str] = []
    paths: list[Path] = []
    try:
        plt = _setup_matplotlib()
    except ImportError as exc:
        return [], [f"matplotlib unavailable; plots skipped: {exc}"]

    if not cpu.empty:
        fig, axes = plt.subplots(2, 1, figsize=(12, 7), constrained_layout=True)
        overall = cpu[cpu["cpu"] == "all"]
        axes[0].plot(
            overall["time_s"],
            overall["busy_pct"],
            label="System CPU busy",
            color="#1f77b4",
        )
        if not collector.empty:
            collector_agg = (
                collector.groupby("time_s", as_index=False)["cpu_pct_single_core"]
                .sum()
            )
            axes[0].plot(
                collector_agg["time_s"],
                collector_agg["cpu_pct_single_core"],
                label="Monitor overhead (one-core equivalent)",
                color="#d62728",
                alpha=0.8,
            )
        axes[0].set_xlabel("Time since collection start (s)")
        axes[0].set_ylabel("CPU utilization (%)")
        axes[0].set_title("System CPU Utilization and Monitoring Overhead")
        axes[0].set_ylim(bottom=0)
        axes[0].legend(loc="upper right", frameon=True)
        cores = cpu[cpu["cpu"] != "all"].copy()
        if not cores.empty:
            pivot = cores.pivot_table(
                index="cpu",
                columns="time_s",
                values="busy_pct",
                aggfunc="mean",
            )
            pivot = pivot.reindex(
                sorted(
                    pivot.index,
                    key=lambda value: int(re.search(r"\d+", value).group())
                    if re.search(r"\d+", value)
                    else 9999,
                )
            )
            image = axes[1].imshow(
                pivot.values,
                aspect="auto",
                origin="lower",
                interpolation="nearest",
                extent=[
                    float(pivot.columns.min()),
                    float(pivot.columns.max()),
                    -0.5,
                    len(pivot.index) - 0.5,
                ],
                vmin=0,
                vmax=100,
                cmap="viridis",
            )
            axes[1].set_yticks(range(len(pivot.index)))
            axes[1].set_yticklabels(pivot.index)
            axes[1].set_xlabel("Time since collection start (s)")
            axes[1].set_ylabel("CPU core")
            axes[1].set_title("Per-core CPU Utilization")
            fig.colorbar(image, ax=axes[1], label="CPU busy (%)")
        path = figures_dir / "cpu_overview.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)

    if not memory.empty:
        fig, axis = plt.subplots(figsize=(12, 4), constrained_layout=True)
        axis.plot(
            memory["time_s"],
            memory["mem_used_mb"],
            label="System memory used",
            color="#1f77b4",
        )
        axis.plot(
            memory["time_s"],
            memory["mem_available_mb"],
            label="System memory available",
            color="#2ca02c",
        )
        if "nvmap_mem_used_mb" in memory:
            nvmap_memory = pd.to_numeric(
                memory["nvmap_mem_used_mb"],
                errors="coerce",
            )
            valid_nvmap = nvmap_memory.notna()
            if valid_nvmap.any():
                axis.plot(
                    memory.loc[valid_nvmap, "time_s"],
                    nvmap_memory.loc[valid_nvmap],
                    label="NvMap device allocated",
                    color="#9467bd",
                    linestyle="--",
                )
        if "swap_used_mb" in memory:
            swap_used = pd.to_numeric(
                memory["swap_used_mb"],
                errors="coerce",
            )
            valid_swap = swap_used.notna()
            if valid_swap.any():
                axis.plot(
                    memory.loc[valid_swap, "time_s"],
                    swap_used.loc[valid_swap],
                    label="Swap used",
                    color="#d95f02",
                    linestyle="-.",
                )
        if not cgroup.empty and "memory_current_mb" in cgroup:
            axis.plot(
                cgroup["time_s"],
                cgroup["memory_current_mb"],
                label="Apollo cgroup memory",
                color="#d62728",
            )
        axis.set_xlabel("Time since collection start (s)")
        axis.set_ylabel("Memory (MB)")
        axis.set_title("System Memory, NvMap Allocation, and Swap")
        axis.set_ylim(bottom=0)
        axis.legend(loc="best", frameon=True)
        path = figures_dir / "memory_overview.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)

    if not disk.empty:
        physical_disk = _aggregate_disk_class(disk, compressed_swap=False)
        zram_disk = _aggregate_disk_class(disk, compressed_swap=True)
        fig, axes = plt.subplots(
            3,
            1,
            figsize=(13, 9),
            sharex=True,
            constrained_layout=True,
        )
        if not physical_disk.empty:
            axes[0].plot(
                physical_disk["time_s"],
                physical_disk["read_kbps"] / 1024.0,
                label="Physical devices read",
                color="#1f77b4",
            )
            axes[0].plot(
                physical_disk["time_s"],
                physical_disk["write_kbps"] / 1024.0,
                label="Physical devices write",
                color="#2ca02c",
            )
        if not zram_disk.empty:
            axes[0].plot(
                zram_disk["time_s"],
                zram_disk["write_kbps"] / 1024.0,
                label="zram compressed-swap write",
                color="#d62728",
            )
        axes[0].set_ylabel("I/O throughput (MB/s)")
        axes[0].set_title("Physical Storage vs Compressed Swap I/O")
        axes[0].set_ylim(bottom=0)
        axes[0].legend(loc="upper right", frameon=True)

        physical_rows = disk[
            ~disk["device"].astype(str).str.startswith("zram")
        ]
        top_device = pd.DataFrame()
        if not physical_rows.empty:
            busiest = (
                physical_rows.groupby("device")["io_busy_pct"]
                .mean()
                .sort_values(ascending=False)
            )
            if not busiest.empty:
                device_name = busiest.index[0]
                top_device = physical_rows[
                    physical_rows["device"] == device_name
                ].sort_values("time_s")
        if not top_device.empty:
            for column in (
                "reads_per_s",
                "writes_per_s",
                "read_await_ms",
                "write_await_ms",
                "avg_queue_depth",
            ):
                if column not in top_device:
                    top_device[column] = np.nan
            axes[1].plot(
                top_device["time_s"],
                top_device["reads_per_s"],
                label="Read IOPS",
                color="#1f77b4",
            )
            axes[1].plot(
                top_device["time_s"],
                top_device["writes_per_s"],
                label="Write IOPS",
                color="#2ca02c",
            )
            await_axis = axes[1].twinx()
            await_axis.plot(
                top_device["time_s"],
                top_device["read_await_ms"],
                label="Read await",
                color="#9467bd",
                linestyle="--",
            )
            await_axis.plot(
                top_device["time_s"],
                top_device["write_await_ms"],
                label="Write await",
                color="#d95f02",
                linestyle="--",
            )
            handles, labels = axes[1].get_legend_handles_labels()
            extra_handles, extra_labels = await_axis.get_legend_handles_labels()
            axes[1].legend(
                handles + extra_handles,
                labels + extra_labels,
                loc="upper right",
                frameon=True,
            )
            await_axis.set_ylabel("Wait time (ms)")
            await_axis.set_ylim(bottom=0)
            axes[1].set_title(f"Device IOPS and Wait Time: {device_name}")
            axes[2].plot(
                top_device["time_s"],
                top_device["io_busy_pct"],
                label="Device busy",
                color="#7570b3",
            )
            queue_axis = axes[2].twinx()
            queue_axis.plot(
                top_device["time_s"],
                top_device["avg_queue_depth"],
                label="Average queue depth",
                color="#e7298a",
            )
            handles, labels = axes[2].get_legend_handles_labels()
            extra_handles, extra_labels = queue_axis.get_legend_handles_labels()
            axes[2].legend(
                handles + extra_handles,
                labels + extra_labels,
                loc="upper right",
                frameon=True,
            )
            queue_axis.set_ylabel("Queue depth")
            queue_axis.set_ylim(bottom=0)
        axes[1].set_ylabel("IOPS")
        axes[1].set_ylim(bottom=0)
        axes[2].set_ylabel("Device busy (%)")
        axes[2].set_ylim(0, 100)
        axes[2].set_xlabel("Time since collection start (s)")
        path = figures_dir / "io_overview.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)

    if not network.empty or not process_network.empty:
        fig, axes = plt.subplots(
            3,
            1,
            figsize=(14, 10),
            sharex=True,
            constrained_layout=True,
        )
        if not network.empty:
            selected_scope = (
                "container"
                if (network["scope"].astype(str) == "container").any()
                else "host"
            )
            selected = network[
                (network["scope"].astype(str) == selected_scope)
                & (network["interface"].astype(str) != "lo")
            ]
            if not selected.empty:
                aggregate = (
                    selected.groupby("time_s")[["rx_kbps", "tx_kbps"]]
                    .sum()
                    .reset_index()
                )
                axes[0].plot(
                    aggregate["time_s"],
                    aggregate["rx_kbps"] / 1024.0,
                    label=f"{selected_scope} RX",
                    color="#1f77b4",
                )
                axes[0].plot(
                    aggregate["time_s"],
                    aggregate["tx_kbps"] / 1024.0,
                    label=f"{selected_scope} TX",
                    color="#d95f02",
                )
                axes[0].legend(loc="upper right", frameon=True)
            host = network[
                (network["scope"].astype(str) == "host")
                & (network["interface"].astype(str) != "lo")
            ]
            for interface, group in host.groupby("interface"):
                for column, direction, style in (
                    ("rx_bandwidth_pct", "RX", "-"),
                    ("tx_bandwidth_pct", "TX", "--"),
                ):
                    values = _numeric_column(group, column)
                    valid = values.notna()
                    if valid.any():
                        axes[1].plot(
                            group.loc[valid, "time_s"],
                            values.loc[valid],
                            linestyle=style,
                            label=f"{interface} {direction}",
                        )
            if axes[1].lines:
                axes[1].legend(loc="upper right", frameon=True, fontsize=8)

        axes[0].set_ylabel("Throughput (MB/s)")
        axes[0].set_title("Network Throughput and Device Bandwidth")
        axes[0].set_ylim(bottom=0)
        axes[1].set_ylabel("Link utilization (%)")
        axes[1].set_ylim(bottom=0)

        if not process_network.empty:
            work = process_network.copy()
            work["process_name"] = work.apply(process_label, axis=1)
            work["total_kbps"] = (
                _numeric_column(work, "rx_kbps")
                + _numeric_column(work, "tx_kbps")
            )
            top_names = (
                work.groupby(["process_name", "pid"])["total_kbps"]
                .mean()
                .sort_values(ascending=False)
                .head(6)
                .index.tolist()
            )
            for process_name, pid in top_names:
                group = work[
                    (work["process_name"] == process_name)
                    & (work["pid"] == pid)
                ].sort_values("time_s")
                axes[2].plot(
                    group["time_s"],
                    group["total_kbps"] / 1024.0,
                    label=f"{_compact_process_name(process_name, 45)} ({int(pid)})",
                )
            if axes[2].lines:
                axes[2].legend(
                    loc="upper left",
                    bbox_to_anchor=(1.005, 1.0),
                    fontsize=8,
                    frameon=True,
                )
        axes[2].set_ylabel("Process RX+TX (MB/s)")
        axes[2].set_xlabel("Time since collection start (s)")
        axes[2].set_ylim(bottom=0)
        path = figures_dir / "network_overview.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)

    if not tegra.empty:
        fig, axes = plt.subplots(
            4,
            1,
            figsize=(13, 10),
            sharex=True,
            constrained_layout=True,
        )
        utilization_plotted = False
        for column in [
            value for value in tegra.columns if value.endswith("_util_pct")
        ]:
            values = _numeric_column(tegra, column)
            valid = values.notna()
            if valid.any():
                axes[0].plot(
                    tegra.loc[valid, "time_s"],
                    values.loc[valid],
                    label=column.replace("_util_pct", "").upper(),
                )
                utilization_plotted = True
        axes[0].set_ylabel("Utilization (%)")
        axes[0].set_ylim(0, 100)
        if utilization_plotted:
            axes[0].legend(loc="upper right", frameon=True)
        axes[0].set_title("Orin Accelerators, Temperature, and Power")

        frequency_plotted = False
        for column in [
            value for value in tegra.columns if value.endswith("_freq_mhz")
        ]:
            values = _numeric_column(tegra, column)
            valid = values.notna()
            if valid.any():
                axes[1].plot(
                    tegra.loc[valid, "time_s"],
                    values.loc[valid],
                    label=column.replace("_freq_mhz", "").upper(),
                )
                frequency_plotted = True
        if frequency_plotted:
            axes[1].legend(loc="upper right", frameon=True)
        axes[1].set_ylabel("Frequency (MHz)")
        axes[1].set_ylim(bottom=0)

        if "temp_max_c" in tegra:
            axes[2].plot(
                tegra["time_s"],
                tegra["temp_max_c"],
                color="#d95f02",
                label="Maximum reported temperature",
            )
            axes[2].legend(loc="upper right", frameon=True)
        axes[2].set_ylabel("Temperature (C)")
        power_plotted = False
        power_columns = (
            ("power_vdd_gpu_soc_mw", "VDD_GPU_SOC"),
            ("power_vdd_cpu_cv_mw", "VDD_CPU_CV"),
            ("power_vin_sys_5v0_mw", "VIN_SYS_5V0"),
            ("power_reported_rails_sum_mw", "Sum of reported named rails"),
        )
        for column, label in power_columns:
            if column not in tegra:
                continue
            values = pd.to_numeric(tegra[column], errors="coerce")
            valid = values.notna()
            if valid.any():
                axes[3].plot(
                    tegra.loc[valid, "time_s"],
                    values.loc[valid],
                    label=label,
                    linewidth=1.4,
                )
                power_plotted = True
        if not power_plotted and "power_total_mw" in tegra:
            axes[3].plot(
                tegra["time_s"],
                tegra["power_total_mw"],
                color="#7570b3",
                label="Input rail power",
            )
            power_plotted = True
        if power_plotted:
            axes[3].legend(loc="upper right", frameon=True)
        axes[3].set_ylabel("Power (mW)")
        axes[3].set_xlabel("Time since collection start (s)")
        path = figures_dir / "tegra_overview.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)

    if not process_pid_summary.empty:
        chart_summary = process_pid_summary.copy()
        chart_summary["process_identity"] = chart_summary.apply(
            lambda row: (
                f"{row['process_name']} (pid "
                f"{int(float(row['pid']))})"
            ),
            axis=1,
        )
        top = chart_summary.head(12).iloc[::-1]
        fig, axes = plt.subplots(2, 1, figsize=(14, 11))
        fig.subplots_adjust(
            left=0.31,
            right=0.97,
            top=0.94,
            bottom=0.07,
            hspace=0.42,
        )
        cpu_bars = axes[0].barh(
            top["process_identity"].map(_compact_process_name),
            top["cpu_mean"],
            label="Mean CPU",
            color="#1f77b4",
        )
        axes[0].set_xlabel("Mean CPU (% of one core)")
        axes[0].set_title("Top Apollo processes by CPU")
        axes[0].legend(loc="lower right", frameon=True)
        axes[0].tick_params(axis="y", labelsize=8)
        _add_horizontal_bar_labels(axes[0], cpu_bars)
        axes[0].set_xlim(0, max(float(top["cpu_mean"].max()) * 1.15, 1.0))
        by_mem = (
            chart_summary.sort_values("rss_max_mb", ascending=False)
            .head(12)
            .iloc[::-1]
        )
        memory_bars = axes[1].barh(
            by_mem["process_identity"].map(_compact_process_name),
            by_mem["rss_max_mb"],
            color="#1b9e77",
            label="Peak RSS",
        )
        axes[1].set_xlabel("Peak RSS (MB)")
        axes[1].set_title("Top Apollo processes by memory")
        axes[1].legend(loc="lower right", frameon=True)
        axes[1].tick_params(axis="y", labelsize=8)
        _add_horizontal_bar_labels(axes[1], memory_bars)
        axes[1].set_xlim(
            0,
            max(float(by_mem["rss_max_mb"].max()) * 1.15, 1.0),
        )
        path = figures_dir / "process_top.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)

    if not process_timeseries.empty:
        work = process_timeseries.copy()
        work["cpu_pct_single_core"] = pd.to_numeric(
            work["cpu_pct_single_core"],
            errors="coerce",
        )
        identity_columns = ["process_name", "pid"]
        top_identities = (
            work.groupby(identity_columns)["cpu_pct_single_core"]
            .mean()
            .sort_values(ascending=False)
            .head(6)
            .index.tolist()
        )
        fig, axes = plt.subplots(
            3,
            1,
            figsize=(16, 10),
            sharex=True,
        )
        fig.subplots_adjust(
            left=0.08,
            right=0.68,
            top=0.91,
            bottom=0.07,
            hspace=0.38,
        )
        colors = plt.get_cmap("tab10")
        metrics = (
            ("cpu_pct_single_core", "CPU (% of one core)", "CPU utilization"),
            ("rss_mb", "RSS (MB)", "Resident memory"),
            (
                "gpu_memory_mb",
                "GPU allocation (MB)",
                "Best-effort per-process nvmap allocation",
            ),
        )
        for axis, (column, ylabel, title) in zip(axes, metrics):
            plotted = False
            for index, identity in enumerate(top_identities):
                name, pid = identity
                group = work[
                    (work["process_name"] == name)
                    & (work["pid"] == pid)
                ].sort_values("time_s")
                values = pd.to_numeric(group[column], errors="coerce")
                valid = values.notna()
                if not valid.any():
                    continue
                try:
                    pid_label = str(int(float(pid)))
                except (TypeError, ValueError):
                    pid_label = str(pid)
                axis.plot(
                    group.loc[valid, "time_s"],
                    values.loc[valid],
                    label=(
                        f"{_compact_process_name(name, max_chars=50)} "
                        f"(pid {pid_label})"
                    ),
                    color=colors(index % 10),
                    marker="o" if column == "gpu_memory_mb" else None,
                    markersize=3,
                )
                plotted = True
            if column == "gpu_memory_mb" and "nvmap_mem_used_mb" in memory:
                total_nvmap = pd.to_numeric(
                    memory["nvmap_mem_used_mb"],
                    errors="coerce",
                )
                valid_total = total_nvmap.notna()
                if valid_total.any():
                    axis.plot(
                        memory.loc[valid_total, "time_s"],
                        total_nvmap.loc[valid_total],
                        label="System NvMapMemUsed total",
                        color="#111111",
                        linestyle="--",
                        linewidth=1.5,
                    )
                    plotted = True
            axis.set_ylabel(ylabel)
            axis.set_title(title)
            axis.set_ylim(bottom=0)
            if plotted:
                axis.legend(
                    loc="upper left",
                    bbox_to_anchor=(1.005, 1.0),
                    fontsize=8,
                    frameon=True,
                )
            else:
                axis.text(
                    0.5,
                    0.5,
                    f"No {column} samples in selected window",
                    transform=axis.transAxes,
                    ha="center",
                    va="center",
                )
        axes[-1].set_xlabel("Time since collection start (s)")
        fig.suptitle(
            "Top Apollo Process Time Series (up to 6 by mean CPU)",
            y=0.98,
        )
        path = figures_dir / "process_timeseries.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)

    if not process_timeseries.empty:
        work = process_timeseries.copy()
        work["disk_total_kbps"] = (
            _numeric_column(work, "read_kbps")
            + _numeric_column(work, "write_kbps")
        )
        top_io = (
            work.groupby(["process_name", "pid"])["disk_total_kbps"]
            .mean()
            .sort_values(ascending=False)
            .head(6)
            .index.tolist()
        )
        if top_io:
            fig, axes = plt.subplots(
                2,
                1,
                figsize=(15, 7),
                sharex=True,
                constrained_layout=True,
            )
            for process_name, pid in top_io:
                group = work[
                    (work["process_name"] == process_name)
                    & (work["pid"] == pid)
                ].sort_values("time_s")
                label = (
                    f"{_compact_process_name(process_name, 45)} "
                    f"(pid {int(pid)})"
                )
                axes[0].plot(
                    group["time_s"],
                    group["read_kbps"] / 1024.0,
                    label=label,
                )
                axes[1].plot(
                    group["time_s"],
                    group["write_kbps"] / 1024.0,
                    label=label,
                )
            axes[0].set_ylabel("Read (MB/s)")
            axes[0].set_title("Top Apollo Process Block-device I/O")
            axes[1].set_ylabel("Write (MB/s)")
            axes[1].set_xlabel("Time since collection start (s)")
            for axis in axes:
                axis.set_ylim(bottom=0)
                axis.legend(
                    loc="upper left",
                    bbox_to_anchor=(1.005, 1.0),
                    fontsize=8,
                    frameon=True,
                )
            path = figures_dir / "process_io_overview.png"
            fig.savefig(path)
            plt.close(fig)
            paths.append(path)

    if not perf_derived.empty and len(perf_derived.columns) > 1:
        metric_columns = [col for col in perf_derived.columns if col != "time_s"]
        fig, axes = plt.subplots(
            len(metric_columns),
            1,
            figsize=(12, max(3, len(metric_columns) * 2.5)),
            sharex=True,
            constrained_layout=True,
        )
        if len(metric_columns) == 1:
            axes = [axes]
        metric_labels = {
            "ipc": ("Instructions per cycle", "IPC"),
            "cache_miss_pct": ("Cache miss rate", "Miss rate (%)"),
            "branch_miss_pct": ("Branch miss rate", "Miss rate (%)"),
        }
        for axis, column in zip(axes, metric_columns):
            label, ylabel = metric_labels.get(
                column,
                (column.replace("_", " ").title(), column),
            )
            axis.plot(
                perf_derived["time_s"],
                perf_derived[column],
                label=label,
                color="#9467bd",
            )
            axis.set_ylabel(ylabel)
            axis.legend(loc="upper right", frameon=True)
        axes[-1].set_xlabel("Time since perf start (s)")
        axes[0].set_title("Derived Linux perf Metrics")
        path = figures_dir / "perf_derived.png"
        fig.savefig(path)
        plt.close(fig)
        paths.append(path)
    return paths, notes


def df_to_markdown(frame: pd.DataFrame, max_rows: int = 20) -> str:
    if frame.empty:
        return "_No data_"
    view = frame.head(max_rows).copy()
    for column in view.select_dtypes(include=[np.number]).columns:
        view[column] = view[column].map(
            lambda value: "" if pd.isna(value) else f"{value:.3f}"
        )
    columns = list(view.columns)
    lines = [
        "| " + " | ".join(columns) + " |",
        "| " + " | ".join("---" for _ in columns) + " |",
    ]
    for _, row in view.iterrows():
        lines.append(
            "| "
            + " | ".join(str(row[column]).replace("|", "\\|") for column in columns)
            + " |"
        )
    if len(frame) > max_rows:
        lines.append(f"\n_{len(frame) - max_rows} additional rows omitted_")
    return "\n".join(lines)


def write_markdown_report(
    out_dir: Path,
    metadata: dict,
    findings: list[str],
    system_summary: pd.DataFrame,
    core_summary: pd.DataFrame,
    process_summary: pd.DataFrame,
    process_pid_summary: pd.DataFrame,
    duplicate_processes: pd.DataFrame,
    cyber_summary: pd.DataFrame,
    perf_summary: pd.DataFrame,
    tegra_summary: pd.DataFrame,
    disk_summary: pd.DataFrame,
    network_summary: pd.DataFrame,
    process_network_summary: pd.DataFrame,
    quality_summary: pd.DataFrame,
    process_quality_summary: pd.DataFrame,
    figures: list[Path],
    notes: list[str],
    window_label: str,
) -> None:
    markdown = [
        "# Orin / Apollo Performance Report",
        "",
        f"- Run: `{metadata.get('run_id', out_dir.parent.name)}`",
        f"- Window: {window_label}",
        f"- Sampling interval: {metadata.get('interval_ms', 'unknown')} ms",
        f"- Linux perf mode: `{metadata.get('perf_mode', 'unknown')}`",
        f"- Linux perf scope: `{metadata.get('perf_scope', 'system')}`",
        (
            "- Per-process GPU allocation: best-effort nvmap samples "
            f"every {metadata.get('pss_interval_s', 'unknown')} s"
        ),
        "",
        "## Key findings",
        "",
        *([f"- {finding}" for finding in findings] or ["- No automatic findings."]),
        "",
        "## System summary",
        "",
        df_to_markdown(system_summary),
        "",
        "## Per-core CPU",
        "",
        df_to_markdown(core_summary),
        "",
        "## Apollo logical process groups",
        "",
        df_to_markdown(process_summary),
        "",
        "## Top Apollo processes by PID",
        "",
        df_to_markdown(process_pid_summary),
        "",
        "## Duplicate process names",
        "",
        df_to_markdown(duplicate_processes),
        "",
        "## Active Cyber dump summary",
        "",
        df_to_markdown(cyber_summary),
        "",
        "## Linux perf summary",
        "",
        df_to_markdown(perf_summary),
        "",
        "## Tegrastats summary",
        "",
        df_to_markdown(tegra_summary),
        "",
        "## Storage device summary",
        "",
        df_to_markdown(disk_summary),
        "",
        "## Network interfaces",
        "",
        df_to_markdown(network_summary),
        "",
        "## Apollo process network",
        "",
        df_to_markdown(process_network_summary),
        "",
        "## Data quality",
        "",
        df_to_markdown(quality_summary),
        "",
        "## Per-process data quality",
        "",
        df_to_markdown(process_quality_summary),
        "",
    ]
    if notes:
        markdown += ["## Notes", ""] + [f"- {note}" for note in notes] + [""]
    if figures:
        markdown += ["## Figures", ""]
        for path in figures:
            markdown.append(f"![{path.stem}](figures/{path.name})")
            markdown.append("")
    (out_dir / "summary.md").write_text("\n".join(markdown), encoding="utf-8")


def analyze(args: argparse.Namespace) -> int:
    run_dir = args.run_dir.resolve()
    if not run_dir.is_dir():
        raise FileNotFoundError(f"run directory does not exist: {run_dir}")
    out_dir = (args.out_dir or run_dir / "analysis").resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    figures_dir = out_dir / "figures"

    metadata_path = run_dir / "metadata.json"
    metadata = (
        json.loads(metadata_path.read_text(encoding="utf-8"))
        if metadata_path.is_file()
        else {}
    )
    start_mono = metadata.get("start_mono_time_ns")

    names = {
        "cpu": "system_cpu.csv",
        "memory": "system_memory.csv",
        "process": "process_metrics.csv",
        "process_network": "process_network_metrics.csv",
        "collector": "collector_metrics.csv",
        "cgroup": "cgroup_metrics.csv",
        "disk": "disk_metrics.csv",
        "network": "network_metrics.csv",
        "cyber": "cyber_process_metrics.csv",
        "tegra_raw": "tegrastats_raw.csv",
    }
    frames = {}
    for key, filename in names.items():
        frame = add_relative_time(load_csv(run_dir / filename), start_mono)
        frames[key] = filter_window(frame, args.start_s, args.end_s)

    tegra = parse_tegrastats(frames["tegra_raw"])
    tegra = add_relative_time(tegra, start_mono)
    tegra = filter_window(tegra, args.start_s, args.end_s)
    tegra.to_csv(out_dir / "tegrastats_timeseries.csv", index=False)

    perf_events = metadata.get("perf_events", [])
    if metadata.get("perf_mode") == "stat" or (run_dir / "perf_stat.csv").is_file():
        perf, perf_notes = parse_perf_stat(run_dir / "perf_stat.csv", perf_events)
    else:
        perf, perf_notes = pd.DataFrame(), []
    perf = filter_window(perf, args.start_s, args.end_s)
    perf.to_csv(out_dir / "perf_stat_timeseries.csv", index=False)
    perf_summary, perf_derived, derived_notes = build_perf_views(perf)
    perf_derived.to_csv(out_dir / "perf_derived_timeseries.csv", index=False)
    record_notes = analyze_perf_record(run_dir, out_dir)
    nsys_notes = analyze_nsys_reports(run_dir, out_dir)

    run_duration_s: float | None = None
    try:
        end_mono = float(metadata.get("end_mono_time_ns"))
        start_mono_value = float(metadata.get("start_mono_time_ns"))
        if math.isfinite(end_mono) and math.isfinite(start_mono_value):
            run_duration_s = max(0.0, (end_mono - start_mono_value) / 1e9)
    except (TypeError, ValueError):
        pass
    observed_ends = []
    for frame in list(frames.values()) + [tegra, perf]:
        if not frame.empty and "time_s" in frame:
            values = pd.to_numeric(frame["time_s"], errors="coerce").dropna()
            if not values.empty:
                observed_ends.append(float(values.max()))
    window_start_s = float(args.start_s) if args.start_s is not None else 0.0
    window_end_s = (
        float(args.end_s)
        if args.end_s is not None
        else (
            run_duration_s
            if run_duration_s is not None
            else (max(observed_ends) if observed_ends else window_start_s)
        )
    )
    interval_s = float(metadata.get("interval_ms", 1000)) / 1000.0
    pss_interval_s = float(metadata.get("pss_interval_s", 10.0))

    core_summary = build_per_core_summary(frames["cpu"], args.saturation_pct)
    process_timeseries = build_process_timeseries(frames["process"])
    process_summary = build_process_summary(frames["process"])
    process_pid_summary = build_process_pid_summary(frames["process"])
    duplicate_processes = build_duplicate_processes(process_timeseries)
    active_cyber, cyber_excluded_rows, cyber_excluded_pids = (
        filter_cyber_to_observed_pids(frames["cyber"], frames["process"])
    )
    cyber_summary = build_cyber_summary(active_cyber)
    cyber_all_summary = build_cyber_summary(frames["cyber"])
    disk_summary = build_disk_summary(frames["disk"])
    network_summary = build_network_summary(frames["network"])
    process_network_summary = build_process_network_summary(
        frames["process_network"]
    )
    system_summary = build_system_summary(
        frames["cpu"],
        frames["memory"],
        frames["cgroup"],
        frames["collector"],
        frames["disk"],
        tegra,
        args.saturation_pct,
    )
    tegra_summary_rows = []
    tegra_metrics = [
        ("gpu_util_pct", "%"),
        ("emc_util_pct", "%"),
        ("gpu_freq_mhz", "MHz"),
        ("emc_freq_mhz", "MHz"),
        ("ram_used_mb", "MB"),
        ("swap_used_mb", "MB"),
        ("temp_max_c", "C"),
        ("power_total_mw", "mW"),
        ("power_reported_rails_sum_mw", "mW"),
    ]
    tegra_metrics.extend(
        (
            column,
            "%" if column.endswith("_util_pct") else "MHz",
        )
        for column in sorted(tegra.columns)
        if (
            column.endswith("_util_pct")
            or column.endswith("_freq_mhz")
        )
        and column
        not in {
            "gpu_util_pct",
            "emc_util_pct",
            "gpu_freq_mhz",
            "emc_freq_mhz",
        }
    )
    tegra_metrics.extend(
        (column, "mW")
        for column in sorted(tegra.columns)
        if column.startswith("power_")
        and column.endswith("_mw")
        and column
        not in {
            "power_total_mw",
            "power_reported_rails_sum_mw",
        }
    )
    for column, unit in tegra_metrics:
        tegra_summary_rows.append(metric_row(column, unit, tegra, column))
    tegra_summary = pd.DataFrame(tegra_summary_rows)
    quality_summary = build_quality_summary(
        {
            "system_cpu": frames["cpu"][frames["cpu"]["cpu"] == "all"]
            if not frames["cpu"].empty
            else frames["cpu"],
            "system_memory": frames["memory"],
            "process": frames["process"],
            "process_network": frames["process_network"],
            "process_gpu_memory": process_timeseries.dropna(
                subset=["gpu_memory_mb"]
            )
            if not process_timeseries.empty
            else process_timeseries,
            "collector": frames["collector"],
            "cgroup": frames["cgroup"],
            "disk": frames["disk"],
            "network": frames["network"],
            "cyber_dump": frames["cyber"],
            "tegrastats": tegra,
            "perf_stat": perf,
        },
        interval_s,
        window_start_s,
        window_end_s,
        {
            "cyber_dump": None,
            "process_gpu_memory": pss_interval_s,
        },
    )
    process_quality_summary = build_process_quality_summary(
        process_timeseries,
        interval_s,
        window_start_s,
        window_end_s,
    )

    system_summary.to_csv(out_dir / "system_summary.csv", index=False)
    core_summary.to_csv(out_dir / "per_core_summary.csv", index=False)
    process_summary.to_csv(out_dir / "process_summary.csv", index=False)
    process_pid_summary.to_csv(
        out_dir / "process_pid_summary.csv",
        index=False,
    )
    duplicate_processes.to_csv(
        out_dir / "duplicate_processes.csv",
        index=False,
    )
    process_timeseries.to_csv(out_dir / "process_timeseries.csv", index=False)
    process_quality_summary.to_csv(
        out_dir / "process_data_quality.csv",
        index=False,
    )
    cyber_summary.to_csv(out_dir / "cyber_summary.csv", index=False)
    cyber_all_summary.to_csv(out_dir / "cyber_all_summary.csv", index=False)
    perf_summary.to_csv(out_dir / "perf_summary.csv", index=False)
    tegra_summary.to_csv(out_dir / "tegrastats_summary.csv", index=False)
    disk_summary.to_csv(out_dir / "disk_summary.csv", index=False)
    network_summary.to_csv(out_dir / "network_summary.csv", index=False)
    process_network_summary.to_csv(
        out_dir / "process_network_summary.csv",
        index=False,
    )
    frames["process_network"].to_csv(
        out_dir / "process_network_timeseries.csv",
        index=False,
    )
    quality_summary.to_csv(out_dir / "data_quality.csv", index=False)

    findings = build_audit_findings(
        frames["memory"],
        frames["cpu"],
        frames["collector"],
        process_timeseries,
        duplicate_processes,
        frames["disk"],
        tegra,
        frames["cgroup"],
        cyber_summary,
        cyber_excluded_rows,
        cyber_excluded_pids,
    )

    notes = (
        list(metadata.get("warnings", []))
        + perf_notes
        + derived_notes
        + record_notes
        + nsys_notes
    )
    warnings_path = run_dir / "warnings.txt"
    if warnings_path.is_file():
        notes += [
            line.strip()
            for line in warnings_path.read_text(
                encoding="utf-8", errors="replace"
            ).splitlines()
            if line.strip()
        ]
    for _, row in quality_summary.iterrows():
        if int(row.get("gap_count", 0) or 0) > 0:
            notes.append(
                f"{row['source']}: detected {int(row['gap_count'])} sampling gaps; "
                f"max interval {row['max_interval_s']:.3f}s"
            )
        if row.get("window_status") == "incomplete":
            notes.append(
                f"{row['source']}: selected window is not fully covered; "
                f"start gap {row['start_gap_s']:.3f}s, "
                f"end gap {row['end_gap_s']:.3f}s"
            )
        elif row.get("window_status") == "no_data":
            notes.append(f"{row['source']}: no samples in selected window")
    for key, frame in frames.items():
        if frame.empty:
            notes.append(f"{key}: no samples in selected window")
    notes = list(dict.fromkeys(notes))

    figures: list[Path] = []
    if not args.no_plots:
        figures, plot_notes = generate_plots(
            figures_dir,
            frames["cpu"],
            frames["memory"],
            frames["cgroup"],
            frames["collector"],
            frames["disk"],
            frames["network"],
            frames["process_network"],
            process_timeseries,
            process_summary,
            process_pid_summary,
            tegra,
            perf_derived,
        )
        notes.extend(plot_notes)

    window_label = f"{window_start_s:.3f} s to {window_end_s:.3f} s"
    write_markdown_report(
        out_dir,
        metadata,
        findings,
        system_summary,
        core_summary,
        process_summary,
        process_pid_summary,
        duplicate_processes,
        cyber_summary,
        perf_summary,
        tegra_summary,
        disk_summary,
        network_summary,
        process_network_summary,
        quality_summary,
        process_quality_summary,
        figures,
        list(dict.fromkeys(notes)),
        window_label,
    )
    print(f"[analyze_orin_monitor] summary: {out_dir / 'summary.md'}")
    print(f"[analyze_orin_monitor] figures: {figures_dir}")
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Analyze an Orin/Apollo resource collection run"
    )
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--out-dir", type=Path)
    parser.add_argument("--start-s", type=float)
    parser.add_argument("--end-s", type=float)
    parser.add_argument(
        "--saturation-pct",
        type=float,
        default=90.0,
        help="CPU/GPU/EMC saturation threshold",
    )
    parser.add_argument("--no-plots", action="store_true")
    args = parser.parse_args(argv)
    if (
        args.start_s is not None
        and args.end_s is not None
        and args.end_s <= args.start_s
    ):
        parser.error("--end-s must be greater than --start-s")
    if not 0 < args.saturation_pct <= 100:
        parser.error("--saturation-pct must be in (0, 100]")
    return args


def main(argv: list[str] | None = None) -> int:
    try:
        return analyze(parse_args(argv))
    except Exception as exc:
        print(f"[analyze_orin_monitor] ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
