#!/usr/bin/env python3

import importlib.util
import json
import sqlite3
import tempfile
import unittest
from pathlib import Path


SCRIPT = (
    Path(__file__).resolve().parents[1]
    / "scripts"
    / "analyze_control_nsys.py"
)
SPEC = importlib.util.spec_from_file_location("analyze_control_nsys", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class ControlNsysClockMappingTest(unittest.TestCase):
    def setUp(self):
        self.connection = sqlite3.connect(":memory:")
        self.connection.execute(
            "CREATE TABLE TARGET_INFO_SESSION_START_TIME (utcEpochNs INTEGER)"
        )
        self.connection.execute(
            "CREATE TABLE ANALYSIS_DETAILS (startTime INTEGER, duration INTEGER)"
        )
        self.connection.execute(
            "CREATE TABLE NVTX_EVENTS (start INTEGER, text TEXT)"
        )
        self.connection.execute(
            "INSERT INTO TARGET_INFO_SESSION_START_TIME VALUES (1000)"
        )
        self.connection.execute(
            "INSERT INTO ANALYSIS_DETAILS VALUES (100, 100)"
        )
        self.temp = tempfile.TemporaryDirectory()
        root = Path(self.temp.name)
        self.before = root / "before.json"
        self.after = root / "after.json"
        self.samples = root / "samples.jsonl"
        self.sync_samples = root / "sync_samples.jsonl"
        self.before.write_text(json.dumps({
            "sample_span_ns": 10,
            "realtime_ns": 1000,
            "monotonic_raw_ns": 1900,
        }), encoding="utf-8")
        self.after.write_text(json.dumps({
            "sample_span_ns": 10,
            "realtime_ns": 1300,
            "monotonic_raw_ns": 2206,
        }), encoding="utf-8")

    def tearDown(self):
        self.temp.cleanup()
        self.connection.close()

    def write_samples(self, realtime_values):
        with self.samples.open("w", encoding="utf-8") as stream:
            for index, realtime_ns in enumerate(realtime_values):
                stream.write(json.dumps({
                    "sample_span_ns": 10,
                    "realtime_ns": realtime_ns,
                    "monotonic_raw_ns": realtime_ns + 900 + index * 2,
                }) + "\n")

    def test_dense_mapping_interpolates_and_covers_capture(self):
        self.write_samples([1050, 1150, 1250])
        result = MODULE.clock_mapping(
            self.connection, self.before, self.after, self.samples
        )
        self.assertEqual("dense_piecewise_linear", result["method"])
        self.assertTrue(result["dense_coverage_ok"])
        self.assertEqual(3, result["dense_sample_count"])
        self.assertLess(result["estimated_uncertainty_ns"], 500000)

    def test_dense_mapping_rejects_missing_end_coverage(self):
        self.write_samples([1050, 1150, 1199])
        result = MODULE.clock_mapping(
            self.connection, self.before, self.after, self.samples
        )
        self.assertFalse(result["dense_coverage_ok"])

    def test_old_run_uses_two_anchor_fallback(self):
        result = MODULE.clock_mapping(
            self.connection, self.before, self.after, None
        )
        self.assertEqual("two_anchor_mean", result["method"])
        self.assertTrue(result["dense_coverage_ok"])
        self.assertEqual(0, result["dense_sample_count"])

    def test_nvtx_markers_override_realtime_mapping(self):
        self.connection.executemany(
            "INSERT INTO NVTX_EVENTS VALUES (?, ?)",
            [
                (0, "APOLLO_CLOCK_SYNC seq=0"),
                (100, "APOLLO_CLOCK_SYNC seq=1"),
            ],
        )
        with self.sync_samples.open("w", encoding="utf-8") as stream:
            stream.write(json.dumps({
                "seq": 0, "raw_before_ns": 9995, "raw_after_ns": 10005,
                "sample_span_ns": 10,
            }) + "\n")
            stream.write(json.dumps({
                "seq": 1, "raw_before_ns": 10095,
                "raw_after_ns": 10105, "sample_span_ns": 10,
            }) + "\n")
        result = MODULE.clock_mapping(
            self.connection, self.before, self.after, self.samples,
            self.sync_samples,
        )
        self.assertEqual("nvtx_direct_affine", result["method"])
        self.assertEqual(10000, result["analysis_start_monotonic_raw_ns"])
        self.assertEqual(2, result["dense_sample_count"])
        self.assertTrue(result["dense_coverage_ok"])
        self.assertLess(result["estimated_uncertainty_ns"], 100)


class SchedulerSnapshotSummaryTest(unittest.TestCase):
    def test_extracts_exact_control_timer_thread(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "snapshot.json"
            path.write_text(json.dumps({
                "target_present": True,
                "capture_phase": "post_capture",
                "captured_at": "2026-10-10T00:00:00+00:00",
                "collection_duration_ms": 12.5,
                "process_count": 10,
                "thread_count": 20,
                "control_thread_count": 4,
                "timer_thread": {
                    "pid": 100,
                    "tid": 101,
                    "policy_name": "SCHED_OTHER",
                    "nice": 0,
                    "rt_priority": 0,
                    "cpu_affinity": "0-11",
                },
                "cgroup_cpu_configs": {},
            }), encoding="utf-8")
            result = MODULE.scheduler_snapshot_summary(path, 100, 101)
            self.assertTrue(result["present"])
            self.assertTrue(result["target_present"])
            self.assertEqual("post_capture", result["capture_phase"])
            self.assertEqual("SCHED_OTHER", result["timer_thread"]["policy_name"])

    def test_rejects_snapshot_for_different_target(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "snapshot.json"
            path.write_text(json.dumps({
                "target_present": True,
                "timer_thread": {"pid": 100, "tid": 999},
            }), encoding="utf-8")
            result = MODULE.scheduler_snapshot_summary(path, 100, 101)
            self.assertFalse(result["target_present"])


if __name__ == "__main__":
    unittest.main()
