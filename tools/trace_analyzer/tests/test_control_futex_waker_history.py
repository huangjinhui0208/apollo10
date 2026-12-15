#!/usr/bin/env python3

import importlib.util
import sqlite3
import unittest
from pathlib import Path


SCRIPT = (
    Path(__file__).resolve().parents[1]
    / "scripts" / "analyze_control_futex_waker_history.py"
)
SPEC = importlib.util.spec_from_file_location(
    "analyze_control_futex_waker_history", SCRIPT
)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class IdentityMapper:
    @staticmethod
    def relative_to_raw(value):
        return int(value)


class ControlFutexWakerHistoryTest(unittest.TestCase):
    def setUp(self):
        self.stats = sqlite3.connect(":memory:")
        self.stats.execute(
            "CREATE TABLE futex (enter_raw_ns INTEGER, exit_raw_ns INTEGER, "
            "cpu INTEGER, pid INTEGER, tid INTEGER, uaddr TEXT, op_raw INTEGER, "
            "command TEXT, private INTEGER, realtime INTEGER, result INTEGER)"
        )

    def tearDown(self):
        self.stats.close()

    @staticmethod
    def match():
        return {
            "strong_match": True,
            "previous_trace_id": 10,
            "current_trace_id": 11,
            "period_ms": 20.0,
            "notify_event_id": "notify:7",
            "notify_start_ns": 1_000,
            "notify_end_ns": 20_000,
            "notify_wall_ms": 0.019,
            "wait_uaddr": "ref0",
            "wait_out_ns": 2_000,
            "wait_in_ns": 18_000,
            "wait_duration_ms": 0.016,
            "wake_enter_ns": 17_000,
            "wake_exit_ns": 17_100,
            "wake_pid": 100,
            "wake_tid": 201,
            "wake_cpu": 3,
        }

    def test_preceding_wait_selects_nearest_completed_wait(self):
        self.stats.executemany(
            "INSERT INTO futex VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            [
                (100, 900, 1, 100, 201, "old", 393, "WAIT_BITSET", 1, 1, 0),
                (200, 16_000, 1, 100, 201, "signal0", 393, "WAIT_BITSET", 1, 1, 0),
                (16_500, 17_500, 1, 100, 201, "future", 393, "WAIT_BITSET", 1, 1, 0),
            ],
        )
        row = MODULE.find_preceding_wait(self.stats, self.match())
        self.assertEqual("signal0", row["uaddr"])
        self.assertEqual(16_000, row["exit_raw_ns"])

    def test_upstream_candidates_require_positive_same_address_wake(self):
        self.stats.executemany(
            "INSERT INTO futex VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            [
                (1_200, 1_250, 2, 100, 300, "signal0", 129, "WAKE", 1, 0, 1),
                (1_300, 1_350, 2, 100, 300, "signal0", 129, "WAKE", 1, 0, 0),
                (1_400, 1_450, 2, 100, 300, "other", 129, "WAKE", 1, 0, 1),
            ],
        )
        rows = MODULE.load_upstream_wake_candidates(
            self.stats, "signal0", 1_000, 2_000
        )
        self.assertEqual(1, len(rows))
        self.assertEqual(300, rows[0]["tid"])

    def test_thread_segments_reconstruct_running_and_offcpu(self):
        nsys = sqlite3.connect(":memory:")
        try:
            nsys.execute(
                "CREATE TABLE PROCESSES (globalPid INTEGER, pid INTEGER, name TEXT)"
            )
            nsys.execute(
                "CREATE TABLE SCHED_EVENTS (start INTEGER, cpu INTEGER, "
                "isSchedIn INTEGER, globalTid INTEGER)"
            )
            global_pid = 100 << 24
            global_tid = global_pid | 201
            nsys.execute("INSERT INTO PROCESSES VALUES (?, ?, ?)", (global_pid, 100, "mainboard"))
            nsys.executemany(
                "INSERT INTO SCHED_EVENTS VALUES (?, ?, ?, ?)",
                [
                    (1_000, 2, 1, global_tid),
                    (1_500, 2, 0, global_tid),
                    (3_000, 3, 1, global_tid),
                    (4_000, 3, 0, global_tid),
                ],
            )
            _, running, off_cpu, status = MODULE.load_thread_segments(
                nsys, IdentityMapper(), 100, 201
            )
            self.assertEqual("ok", status)
            self.assertEqual(500, running[0]["duration_ns"])
            self.assertEqual(1_500, off_cpu[0]["duration_ns"])
            self.assertEqual(3, off_cpu[0]["cpu_in"])
        finally:
            nsys.close()

    def test_history_searches_entire_enqueue_fanout(self):
        self.stats.executemany(
            "INSERT INTO futex VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            [
                (500, 16_000, 1, 100, 201, "signal0", 393,
                 "WAIT_BITSET", 1, 1, 0),
                # This signal occurs before the slow NotifyProcessor enter at
                # 1_500, but inside the enclosing Enqueue fan-out.
                (1_200, 1_250, 2, 100, 300, "signal0", 129,
                 "WAKE", 1, 0, 1),
            ],
        )
        match = self.match()
        match["notify_start_ns"] = 1_500
        match["enqueue_start_estimate_ns"] = 1_000
        cache = {
            (100, 201): (
                [{"raw_ns": 15_900}],
                [{
                    "start_raw_ns": 15_900,
                    "end_raw_ns": 18_000,
                    "duration_ns": 2_100,
                    "cpu_out": 3,
                    "cpu_in": 3,
                }],
                [{
                    "start_raw_ns": 500,
                    "end_raw_ns": 15_900,
                    "duration_ns": 15_400,
                    "cpu_out": 1,
                    "cpu_in": 3,
                }],
                "ok",
            )
        }
        row = MODULE.analyze_match(
            match, self.stats, None, IdentityMapper(), 300, 0,
            thread_history_cache=cache,
        )
        self.assertTrue(row["history_quality_pass"])
        self.assertEqual(1, row["upstream_wake_candidate_count"])
        self.assertTrue(row["all_upstream_candidates_from_timingwheel"])


if __name__ == "__main__":
    unittest.main()
