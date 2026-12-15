#!/usr/bin/env python3

from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path


PERF_DIR = Path(__file__).resolve().parents[1]


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


analyzer = load_module(
    "analyze_orin_monitor",
    PERF_DIR / "analyze_orin_monitor.py",
)
sampler = load_module(
    "orin_resource_sampler",
    PERF_DIR / "orin_resource_sampler.py",
)


def write_csv(path: Path, fieldnames: list[str], rows: list[dict]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


class OrinMonitorTest(unittest.TestCase):
    def test_nvmap_permission_denied_is_nonfatal(self) -> None:
        class DeniedPath:
            def is_file(self):
                raise PermissionError("debugfs denied")

            def __str__(self):
                return "/sys/kernel/debug/nvmap/iovmm/maps"

        original_path = sampler.NVMAP_GPU_MEMORY_PATH
        sampler.NVMAP_GPU_MEMORY_PATH = DeniedPath()
        try:
            self.assertFalse(sampler._path_is_file(sampler.NVMAP_GPU_MEMORY_PATH))
            self.assertIsNone(sampler.read_nvmap_gpu_memory())
        finally:
            sampler.NVMAP_GPU_MEMORY_PATH = original_path

    def test_parse_nvmap_gpu_memory(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "maps"
            path.write_text(
                "client_a handle_a 100 1048576\n"
                "client_b handle_b 100 512K\n"
                "client_c handle_c 200 2M\n"
                "0 2048K 8000003 1 deadbeef\n",
                encoding="utf-8",
            )
            original_path = sampler.NVMAP_GPU_MEMORY_PATH
            sampler.NVMAP_GPU_MEMORY_PATH = path
            try:
                parsed = sampler.read_nvmap_gpu_memory()
                path.write_text("unrecognized nvmap format\n", encoding="utf-8")
                unrecognized = sampler.read_nvmap_gpu_memory()
            finally:
                sampler.NVMAP_GPU_MEMORY_PATH = original_path
        self.assertIsNotNone(parsed)
        self.assertEqual(set(parsed), {100, 200})
        self.assertEqual(parsed[100], 1.5)
        self.assertEqual(parsed[200], 2.0)
        self.assertIsNone(unrecognized)

    def test_nvmap_total_memory(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "total_memory"
            path.write_text("2097152\n", encoding="utf-8")
            original_path = sampler.NVMAP_TOTAL_MEMORY_PATH
            sampler.NVMAP_TOTAL_MEMORY_PATH = path
            try:
                total_mb = sampler.read_nvmap_total_memory_mb()
            finally:
                sampler.NVMAP_TOTAL_MEMORY_PATH = original_path
        self.assertEqual(total_mb, 2.0)

    def test_parse_nethogs_frame(self) -> None:
        parsed = sampler.parse_nethogs_frame(
            [
                "/apollo/bazel-bin/cyber/mainboard/1000/1234\t12.5\t7.25",
                "unknown_TCP/0/0\t1.0\t2.0",
                "malformed",
            ]
        )
        self.assertEqual(set(parsed), {1234})
        self.assertEqual(parsed[1234]["tx_kbps"], 12.5)
        self.assertEqual(parsed[1234]["rx_kbps"], 7.25)

    def test_network_rows_include_bandwidth_utilization(self) -> None:
        previous = {
            "eth0": {
                "rx_bytes": 0,
                "rx_packets": 0,
                "rx_errors": 0,
                "rx_drops": 0,
                "tx_bytes": 0,
                "tx_packets": 0,
                "tx_errors": 0,
                "tx_drops": 0,
            }
        }
        current = {
            "eth0": {
                "rx_bytes": 125_000_000,
                "rx_packets": 100,
                "rx_errors": 0,
                "rx_drops": 0,
                "tx_bytes": 62_500_000,
                "tx_packets": 50,
                "tx_errors": 0,
                "tx_drops": 0,
            }
        }
        original_read_number = sampler._read_number
        sampler._read_number = lambda _path: 1000.0
        try:
            rows = sampler.network_rows(
                "host", current, previous, 1.0, 1, 1
            )
        finally:
            sampler._read_number = original_read_number
        self.assertEqual(rows[0]["rx_bandwidth_pct"], 100.0)
        self.assertEqual(rows[0]["tx_bandwidth_pct"], 50.0)

    def test_disk_rows_include_wait_iops_and_queue(self) -> None:
        previous = {
            "nvme0n1": {
                "reads": 10,
                "sectors_read": 100,
                "read_ms": 20,
                "writes": 20,
                "sectors_written": 200,
                "write_ms": 40,
                "io_in_progress": 0,
                "io_ms": 50,
                "weighted_io_ms": 60,
            }
        }
        current = {
            "nvme0n1": {
                "reads": 20,
                "sectors_read": 300,
                "read_ms": 70,
                "writes": 25,
                "sectors_written": 400,
                "write_ms": 60,
                "io_in_progress": 2,
                "io_ms": 150,
                "weighted_io_ms": 260,
            }
        }
        row = sampler.disk_rows(current, previous, 1.0, 1, 1)[0]
        self.assertEqual(row["reads_per_s"], 10.0)
        self.assertEqual(row["writes_per_s"], 5.0)
        self.assertEqual(row["read_await_ms"], 5.0)
        self.assertEqual(row["write_await_ms"], 4.0)
        self.assertEqual(row["avg_queue_depth"], 0.2)
        self.assertEqual(row["io_in_progress"], 2)

    def test_read_cgroup_v1_snapshot(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            cpu = root / "cpu"
            memory = root / "memory"
            cpu.mkdir()
            memory.mkdir()
            (cpu / "cpuacct.usage").write_text("2500000000\n")
            (cpu / "cpuacct.stat").write_text("user 100\nsystem 50\n")
            (cpu / "cpu.stat").write_text(
                "nr_periods 10\nnr_throttled 2\nthrottled_time 3000000\n"
            )
            (memory / "memory.usage_in_bytes").write_text("104857600\n")
            (memory / "memory.limit_in_bytes").write_text("209715200\n")
            (memory / "memory.oom_control").write_text(
                "oom_kill_disable 0\nunder_oom 0\noom_kill 1\n"
            )
            snapshot = sampler.read_cgroup_snapshot(
                {
                    "version": "v1",
                    "cpu": cpu,
                    "memory": memory,
                    "procs": cpu,
                }
            )
        self.assertEqual(snapshot["cpu_usage_usec"], 2_500_000.0)
        self.assertEqual(snapshot["memory_current_bytes"], 104_857_600.0)
        self.assertEqual(snapshot["nr_throttled"], 2.0)
        self.assertEqual(snapshot["throttled_usec"], 3000.0)
        self.assertEqual(snapshot["oom_kill"], 1.0)

    def test_quality_summary_detects_window_gap(self) -> None:
        frame = analyzer.pd.DataFrame({"time_s": [1.0, 2.0, 5.0]})
        quality = analyzer.build_quality_summary(
            {"system_cpu": frame},
            expected_interval_s=1.0,
            window_start_s=0.0,
            window_end_s=6.0,
        )
        self.assertEqual(quality.iloc[0]["window_status"], "incomplete")
        self.assertEqual(quality.iloc[0]["gap_count"], 1)

    def test_parse_tegrastats_line(self) -> None:
        parsed = analyzer.parse_tegrastats_line(
            "RAM 4096/31919MB SWAP 12/8192MB "
            "CPU [10%@1190,20%@1190] EMC_FREQ 35%@1600 "
            "GR3D_FREQ 72%@[918] CPU@55.5C GPU@57C "
            "VDD_IN 12345mW/12000mW VDD_CPU_CV 2345mW/2200mW"
        )
        self.assertEqual(parsed["gpu_util_pct"], 72.0)
        self.assertEqual(parsed["emc_util_pct"], 35.0)
        self.assertEqual(parsed["gpu_freq_mhz"], 918.0)
        self.assertEqual(parsed["emc_freq_mhz"], 1600.0)
        self.assertEqual(parsed["ram_used_mb"], 4096.0)
        self.assertEqual(parsed["temp_max_c"], 57.0)
        self.assertEqual(parsed["power_total_mw"], 12345.0)
        self.assertEqual(parsed["power_vdd_in_mw"], 12345.0)
        self.assertEqual(parsed["power_vdd_cpu_cv_mw"], 2345.0)
        self.assertEqual(parsed["power_reported_rails_sum_mw"], 14690.0)

    def test_parse_tegrastats_accelerator_frequencies(self) -> None:
        parsed = analyzer.parse_tegrastats_line(
            "PVA0_FREQ [12%,8%]@115200 NVDLA0 25%@1331 VIC_FREQ 729"
        )
        self.assertEqual(parsed["pva0_util_pct"], 12.0)
        self.assertEqual(parsed["pva0_freq_mhz"], 115.2)
        self.assertEqual(parsed["dla0_util_pct"], 25.0)
        self.assertEqual(parsed["dla0_freq_mhz"], 1331.0)
        self.assertEqual(parsed["vic_freq_mhz"], 729.0)

    def test_process_network_summary(self) -> None:
        frame = analyzer.pd.DataFrame(
            [
                {
                    "pid": 10,
                    "comm": "mainboard",
                    "cmdline": "mainboard -d planning.dag",
                    "rx_kbps": 100.0,
                    "tx_kbps": 50.0,
                },
                {
                    "pid": 10,
                    "comm": "mainboard",
                    "cmdline": "mainboard -d planning.dag",
                    "rx_kbps": 300.0,
                    "tx_kbps": 150.0,
                },
            ]
        )
        summary = analyzer.build_process_network_summary(frame)
        self.assertEqual(summary.iloc[0]["rx_kbps_mean"], 200.0)
        self.assertEqual(summary.iloc[0]["tx_kbps_mean"], 100.0)
        self.assertEqual(summary.iloc[0]["total_kbps_mean"], 300.0)

    def test_duplicate_processes_are_summed_per_timestamp(self) -> None:
        frame = analyzer.pd.DataFrame(
            [
                {
                    "time_s": 1.0,
                    "pid": 10,
                    "comm": "mainboard",
                    "cmdline": "mainboard -d prediction.dag",
                    "cpu_pct_single_core": 20.0,
                    "rss_mb": 100.0,
                    "pss_mb": 80.0,
                    "gpu_memory_mb": 10.0,
                    "read_kbps": 1.0,
                    "write_kbps": 2.0,
                    "threads": 4,
                },
                {
                    "time_s": 1.0,
                    "pid": 11,
                    "comm": "mainboard",
                    "cmdline": "mainboard -d prediction.dag",
                    "cpu_pct_single_core": 30.0,
                    "rss_mb": 200.0,
                    "pss_mb": 160.0,
                    "gpu_memory_mb": 20.0,
                    "read_kbps": 3.0,
                    "write_kbps": 4.0,
                    "threads": 5,
                },
            ]
        )
        summary = analyzer.build_process_summary(frame)
        self.assertEqual(summary.iloc[0]["pid_count_max"], 2)
        self.assertEqual(summary.iloc[0]["cpu_mean"], 50.0)
        self.assertEqual(summary.iloc[0]["rss_max_mb"], 300.0)
        self.assertEqual(summary.iloc[0]["pss_max_mb"], 240.0)
        timeseries = analyzer.build_process_timeseries(frame)
        duplicates = analyzer.build_duplicate_processes(timeseries)
        self.assertEqual(duplicates.iloc[0]["pid_count_seen"], 2)

    def test_cyber_rows_filter_to_observed_process_pids(self) -> None:
        cyber = analyzer.pd.DataFrame(
            {"pid": [10, 99], "process_name": ["active", "stale"]}
        )
        process = analyzer.pd.DataFrame({"pid": [10]})
        filtered, excluded_rows, excluded_pids = (
            analyzer.filter_cyber_to_observed_pids(cyber, process)
        )
        self.assertEqual(filtered["pid"].tolist(), [10])
        self.assertEqual(excluded_rows, 1)
        self.assertEqual(excluded_pids, 1)

    def test_parse_perf_stat(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "perf_stat.csv"
            path.write_text(
                "# started\n"
                "1.000;CPU0;1000;;cycles;1000000000;100.00;\n"
                "1.000;CPU0;500;;instructions;1000000000;100.00;\n"
                "1.000;CPU1;<not supported>;;cache-misses;0;0.00;\n",
                encoding="utf-8",
            )
            frame, notes = analyzer.parse_perf_stat(
                path,
                ["cycles", "instructions", "cache-misses"],
            )
        self.assertEqual(len(frame), 2)
        self.assertEqual(set(frame["event"]), {"cycles", "instructions"})
        self.assertEqual(set(frame["running_pct"]), {100.0})
        self.assertTrue(any("cache-misses" in note for note in notes))

    def test_parse_perf_stat_with_cgroup_column(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "perf_stat.csv"
            path.write_text(
                "1.000;CPU0;1000;;cycles;docker/abc;1000000000;94.50;\n"
                "1.000;CPU0;1500;;instructions;docker/abc;1000000000;94.50;\n",
                encoding="utf-8",
            )
            frame, notes = analyzer.parse_perf_stat(
                path,
                ["cycles", "instructions"],
            )
        self.assertFalse(notes)
        self.assertEqual(len(frame), 2)
        self.assertEqual(set(frame["running_pct"]), {94.5})

    def test_end_to_end_analysis(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            run_dir = Path(temp) / "run_001"
            run_dir.mkdir()
            metadata = {
                "run_id": "run_001",
                "start_mono_time_ns": 1_000_000_000,
                "interval_ms": 1000,
                "pss_interval_s": 1,
                "perf_mode": "stat",
                "perf_events": [
                    "cycles",
                    "instructions",
                    "cache-references",
                    "cache-misses",
                    "branches",
                    "branch-misses",
                ],
                "warnings": [],
            }
            (run_dir / "metadata.json").write_text(
                json.dumps(metadata),
                encoding="utf-8",
            )

            cpu_fields = [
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
            ]
            cpu_rows = []
            for idx, busy in enumerate((30.0, 50.0, 95.0), start=2):
                for cpu in ("all", "cpu0", "cpu1"):
                    cpu_rows.append(
                        {
                            "wall_time_ns": idx * 1_000_000_000,
                            "mono_time_ns": idx * 1_000_000_000,
                            "cpu": cpu,
                            "busy_pct": busy if cpu == "all" else busy + 1,
                            "user_pct": busy * 0.7,
                            "nice_pct": 0,
                            "system_pct": busy * 0.3,
                            "idle_pct": 100 - busy,
                            "iowait_pct": 0,
                            "irq_pct": 0,
                            "softirq_pct": 0,
                            "steal_pct": 0,
                            "frequency_khz": 1200000 if cpu != "all" else "",
                            "online": 1,
                        }
                    )
            write_csv(run_dir / "system_cpu.csv", cpu_fields, cpu_rows)

            write_csv(
                run_dir / "system_memory.csv",
                [
                    "wall_time_ns",
                    "mono_time_ns",
                    "mem_total_mb",
                    "mem_available_mb",
                    "mem_used_mb",
                    "nvmap_mem_used_mb",
                    "swap_used_mb",
                ],
                [
                    {
                        "wall_time_ns": idx * 1_000_000_000,
                        "mono_time_ns": idx * 1_000_000_000,
                        "mem_total_mb": 32000,
                        "mem_available_mb": 24000 - idx * 100,
                        "mem_used_mb": 8000 + idx * 100,
                        "nvmap_mem_used_mb": 900 + idx * 10,
                        "swap_used_mb": 0,
                    }
                    for idx in range(2, 5)
                ],
            )
            process_fields = [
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
            ]
            process_rows = [
                {
                    "wall_time_ns": idx * 1_000_000_000,
                    "mono_time_ns": idx * 1_000_000_000,
                    "pid": 100,
                    "comm": "mainboard",
                    "cpu_pct_single_core": 80 + idx,
                    "rss_mb": 500 + idx,
                    "pss_mb": 450 + idx,
                    "gpu_memory_mb": 128 + idx,
                    "threads": 20,
                    "read_kbps": 2,
                    "write_kbps": 3,
                    "minor_faults_per_s": 1,
                    "major_faults_per_s": 0,
                    "cmdline": "mainboard -d planning.dag",
                }
                for idx in range(2, 5)
            ]
            write_csv(run_dir / "process_metrics.csv", process_fields, process_rows)
            write_csv(
                run_dir / "collector_metrics.csv",
                process_fields,
                [
                    {
                        **process_rows[0],
                        "pid": 200,
                        "comm": "orin_resource_sampler",
                        "cpu_pct_single_core": 0.8,
                        "rss_mb": 30,
                    }
                ],
            )
            write_csv(
                run_dir / "cgroup_metrics.csv",
                [
                    "wall_time_ns",
                    "mono_time_ns",
                    "cpu_pct_single_core",
                    "memory_current_mb",
                ],
                [
                    {
                        "wall_time_ns": 2_000_000_000,
                        "mono_time_ns": 2_000_000_000,
                        "cpu_pct_single_core": 320,
                        "memory_current_mb": 9000,
                    }
                ],
            )
            write_csv(
                run_dir / "disk_metrics.csv",
                [
                    "wall_time_ns",
                    "mono_time_ns",
                    "device",
                    "read_kbps",
                    "write_kbps",
                    "io_busy_pct",
                ],
                [
                    {
                        "wall_time_ns": 2_000_000_000,
                        "mono_time_ns": 2_000_000_000,
                        "device": "nvme0n1",
                        "read_kbps": 100,
                        "write_kbps": 200,
                        "io_busy_pct": 5,
                    }
                ],
            )
            write_csv(
                run_dir / "cyber_process_metrics.csv",
                [
                    "wall_time_ns",
                    "mono_time_ns",
                    "process_name",
                    "pid",
                    "cpu_pct_single_core",
                    "rss_mb",
                    "gpu_memory_mb",
                    "proc_latency_ms",
                    "latency_name",
                ],
                [
                    {
                        "wall_time_ns": 2_000_000_000,
                        "mono_time_ns": 2_000_000_000,
                        "process_name": "planning.dag",
                        "pid": 100,
                        "cpu_pct_single_core": 81,
                        "rss_mb": 501,
                        "gpu_memory_mb": 0,
                        "proc_latency_ms": 20,
                        "latency_name": "planning_proc_latency",
                    }
                ],
            )
            write_csv(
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
                ],
                [
                    {
                        "wall_time_ns": idx * 1_000_000_000,
                        "mono_time_ns": idx * 1_000_000_000,
                        "scope": "host",
                        "interface": "eth0",
                        "speed_mbps": 1000,
                        "rx_kbps": 100 + idx,
                        "tx_kbps": 50 + idx,
                        "rx_bandwidth_pct": 1.0,
                        "tx_bandwidth_pct": 0.5,
                    }
                    for idx in range(2, 5)
                ],
            )
            write_csv(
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
                [
                    {
                        "wall_time_ns": idx * 1_000_000_000,
                        "mono_time_ns": idx * 1_000_000_000,
                        "pid": 100,
                        "comm": "mainboard",
                        "rx_kbps": 80 + idx,
                        "tx_kbps": 40 + idx,
                        "cmdline": "mainboard -d planning.dag",
                    }
                    for idx in range(2, 5)
                ],
            )
            write_csv(
                run_dir / "tegrastats_raw.csv",
                ["wall_time_ns", "mono_time_ns", "raw"],
                [
                    {
                        "wall_time_ns": 2_000_000_000,
                        "mono_time_ns": 2_000_000_000,
                        "raw": (
                            "RAM 9000/32000MB EMC_FREQ 40%@1600 "
                            "GR3D_FREQ 70%@[918] CPU@55C GPU@57C "
                            "VDD_IN 10000mW/9500mW"
                        ),
                    }
                ],
            )
            (run_dir / "perf_stat.csv").write_text(
                "1.000,CPU0,1000,,cycles,1000000000,100.00,\n"
                "1.000,CPU0,500,,instructions,1000000000,100.00,\n"
                "1.000,CPU0,100,,cache-references,1000000000,100.00,\n"
                "1.000,CPU0,10,,cache-misses,1000000000,100.00,\n"
                "1.000,CPU0,200,,branches,1000000000,100.00,\n"
                "1.000,CPU0,5,,branch-misses,1000000000,100.00,\n",
                encoding="utf-8",
            )

            args = argparse.Namespace(
                run_dir=run_dir,
                out_dir=None,
                start_s=None,
                end_s=None,
                saturation_pct=90.0,
                no_plots=False,
            )
            result = analyzer.analyze(args)
            self.assertEqual(result, 0)
            self.assertTrue((run_dir / "analysis" / "summary.md").is_file())
            self.assertTrue(
                (run_dir / "analysis" / "process_timeseries.csv").is_file()
            )
            self.assertTrue(
                (run_dir / "analysis" / "process_data_quality.csv").is_file()
            )
            figures_dir = run_dir / "analysis" / "figures"
            for figure_name in (
                "cpu_overview.png",
                "memory_overview.png",
                "io_overview.png",
                "tegra_overview.png",
                "process_top.png",
                "process_timeseries.png",
                "process_io_overview.png",
                "network_overview.png",
                "perf_derived.png",
            ):
                self.assertTrue((figures_dir / figure_name).is_file())
            process_summary = analyzer.load_csv(
                run_dir / "analysis" / "process_summary.csv"
            )
            self.assertEqual(process_summary.iloc[0]["gpu_memory_max_mb"], 132.0)
            quality = analyzer.load_csv(run_dir / "analysis" / "data_quality.csv")
            self.assertIn("window_status", quality.columns)
            self.assertIn("sample_coverage_pct", quality.columns)
            self.assertFalse((run_dir / "analysis" / "report.html").exists())


if __name__ == "__main__":
    unittest.main()
