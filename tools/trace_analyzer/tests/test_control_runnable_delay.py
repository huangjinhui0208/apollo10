#!/usr/bin/env python3

import importlib.util
import sqlite3
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "analyze_control_runnable_delay.py"
SPEC = importlib.util.spec_from_file_location("analyze_control_runnable_delay", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class FakeMapper:
    analysis_start = 1

    def has_direct_sync(self):
        return True

    sync_intercept = 0
    sync_slope = 1.0

    def relative_to_raw(self, value):
        return value


class CpuRouteTest(unittest.TestCase):
    def test_unmigrated_route(self):
        episode = {"waking_target_cpu": 2, "cpu_in": 2, "migrations_json": "[]"}
        route, valid, reason = MODULE.build_cpu_route(episode, 100, 300)
        self.assertTrue(valid)
        self.assertEqual("no migration", reason)
        self.assertEqual([{"cpu": 2, "start_raw_ns": 100, "end_raw_ns": 300}], route)

    def test_missing_migration_is_rejected(self):
        episode = {"waking_target_cpu": 2, "cpu_in": 7, "migrations_json": "[]"}
        route, valid, reason = MODULE.build_cpu_route(episode, 100, 300)
        self.assertFalse(valid)
        self.assertEqual([], route)
        self.assertIn("not captured", reason)

    def test_migration_splits_cpu_windows(self):
        episode = {
            "waking_target_cpu": 2,
            "cpu_in": 7,
            "migrations_json": '[{"raw_ns":200,"orig_cpu":2,"dest_cpu":7}]',
        }
        route, valid, _ = MODULE.build_cpu_route(episode, 100, 300)
        self.assertTrue(valid)
        self.assertEqual(
            [
                {"cpu": 2, "start_raw_ns": 100, "end_raw_ns": 200},
                {"cpu": 7, "start_raw_ns": 200, "end_raw_ns": 300},
            ],
            route,
        )

    def test_timer_state_quality_accepts_three_local_gaps_in_36k(self):
        self.assertTrue(MODULE.timer_state_quality_ok({
            "episode_count": 36_271,
            "unmatched_sched_in": 1,
            "replaced_sched_out": 3,
            "perf_script_warnings": [],
        }))
        self.assertFalse(MODULE.timer_state_quality_ok({
            "episode_count": 36_271,
            "unmatched_sched_in": 1,
            "replaced_sched_out": 4,
            "perf_script_warnings": [],
        }))


class SchedulerStatsTest(unittest.TestCase):
    def test_sqlite_scheduler_stats_queries(self):
        connection = sqlite3.connect(":memory:")
        connection.execute(
            "CREATE TABLE runtime (raw_ns INTEGER, cpu INTEGER, tid INTEGER, runtime_ns INTEGER, vruntime_ns TEXT)"
        )
        connection.execute(
            "CREATE TABLE wait (raw_ns INTEGER, cpu INTEGER, tid INTEGER, delay_ns INTEGER)"
        )
        connection.executemany(
            "INSERT INTO runtime VALUES (?, ?, ?, ?, ?)",
            [
                (90, 2, 123, 10, "18446744073709551000"),
                (150, 2, 123, 20, "18446744073709551020"),
                (310, 2, 123, 30, "18446744073709551050"),
            ],
        )
        connection.execute("INSERT INTO wait VALUES (300, 2, 123, 200)")
        window = MODULE.runtime_window(connection, 123, 100, 300)
        self.assertEqual(1, window["sample_count"])
        self.assertEqual(18_446_744_073_709_551_020, window["first_vruntime_ns"])
        neighbors = MODULE.runtime_neighbors(connection, 123, 100, 300)
        self.assertEqual(
            18_446_744_073_709_551_000,
            neighbors["before_wakeup"]["vruntime_ns"],
        )
        self.assertEqual(
            18_446_744_073_709_551_050,
            neighbors["after_sched_in"]["vruntime_ns"],
        )
        wait = MODULE.match_wait_sample(connection, 123, 300)
        self.assertEqual(200, wait["delay_ns"])
        connection.close()

    def test_runtime_window_and_neighbors(self):
        runtime_index = {
            123: {
                "times": [90, 150, 310],
                "rows": [
                    {"raw_ns": 90, "cpu": 2, "runtime_ns": 10, "vruntime_ns": 900},
                    {"raw_ns": 150, "cpu": 2, "runtime_ns": 20, "vruntime_ns": 920},
                    {"raw_ns": 310, "cpu": 2, "runtime_ns": 30, "vruntime_ns": 950},
                ],
            }
        }
        window = MODULE.runtime_window(runtime_index, 123, 100, 300)
        self.assertEqual(1, window["sample_count"])
        self.assertEqual(0.00002, window["runtime_ms"])
        neighbors = MODULE.runtime_neighbors(runtime_index, 123, 100, 300)
        self.assertEqual(900, neighbors["before_wakeup"]["vruntime_ns"])
        self.assertEqual(950, neighbors["after_sched_in"]["vruntime_ns"])
        self.assertEqual(0.00001, neighbors["before_wakeup_distance_ms"])
        self.assertEqual(0.00001, neighbors["after_sched_in_distance_ms"])

    def test_wait_sample_is_matched_to_sched_in(self):
        rows = [
            {"raw_ns": 1_000_000, "tid": 123, "delay_ns": 100, "cpu": 2},
            {"raw_ns": 2_000_000, "tid": 123, "delay_ns": 200, "cpu": 2},
        ]
        selected = MODULE.match_wait_sample(rows, 123, 2_000_100)
        self.assertEqual(200, selected["delay_ns"])


class OccupancyTest(unittest.TestCase):
    def test_only_pure_runnable_window_is_accounted(self):
        connection = sqlite3.connect(":memory:")
        connection.execute(
            "CREATE TABLE SCHED_EVENTS (start INTEGER, cpu INTEGER, isSchedIn INTEGER, globalTid INTEGER)"
        )
        connection.executemany(
            "INSERT INTO SCHED_EVENTS VALUES (?, ?, ?, ?)",
            [
                (0, 2, 1, 11),
                (150, 2, 0, 11),
                (150, 2, 1, 22),
                (250, 2, 0, 22),
                (250, 2, 1, 33),
                (400, 2, 0, 33),
            ],
        )
        route = [{"cpu": 2, "start_raw_ns": 100, "end_raw_ns": 300}]
        segments = MODULE.cpu_occupancy(connection, FakeMapper(), route)
        connection.close()
        self.assertEqual(200, sum(row["duration_ns"] for row in segments))
        self.assertEqual([50, 100, 50], [row["duration_ns"] for row in segments])
        self.assertEqual([11, 22, 33], [row["global_tid"] for row in segments])


if __name__ == "__main__":
    unittest.main()
