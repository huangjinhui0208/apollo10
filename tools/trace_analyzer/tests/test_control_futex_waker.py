#!/usr/bin/env python3

import importlib.util
import sqlite3
import tempfile
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "analyze_control_futex_waker.py"
SPEC = importlib.util.spec_from_file_location("analyze_control_futex_waker", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class FutexWakerTest(unittest.TestCase):
    def make_database(self):
        temporary = tempfile.TemporaryDirectory()
        path = Path(temporary.name) / "stats.sqlite"
        connection = sqlite3.connect(str(path))
        connection.execute(
            "CREATE TABLE futex (enter_raw_ns INTEGER, exit_raw_ns INTEGER, "
            "cpu INTEGER, pid INTEGER, tid INTEGER, uaddr TEXT, op_raw INTEGER, "
            "command TEXT, private INTEGER, realtime INTEGER, result INTEGER)"
        )
        return temporary, connection

    @staticmethod
    def anomaly():
        return {
            "previous_trace_id": 10,
            "current_trace_id": 11,
            "period_ms": 20.0,
            "max_notify_start_ns": 1_000_000,
            "max_notify_end_ns": 3_000_000,
            "max_notify_wall_ms": 2.0,
            "max_notify_event_id": "notify:7",
            "notify_timer_state_futex_command": "WAIT",
            "notify_timer_state_futex_uaddr": "0xabc0",
        }

    @staticmethod
    def episode():
        return {
            "out_raw_ns": 1_100_000,
            "in_raw_ns": 2_900_000,
            "syscall_name": "futex",
            "futex_command": "WAIT",
            "futex_uaddr": "abc0",
            "waking_raw_ns": 2_500_000,
            "waking_waker_pid": 100,
            "waking_waker_tid": 456,
            "wakeup_raw_ns": None,
            "wakeup_waker_pid": None,
            "wakeup_waker_tid": None,
            "cpu_out": 2,
            "cpu_in": 2,
        }

    def test_same_address_positive_wake_and_sched_waker_is_strong(self):
        temporary, connection = self.make_database()
        try:
            connection.execute(
                "INSERT INTO futex VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                (2_490_000, 2_510_000, 3, 100, 456, "abc0", 129,
                 "WAKE", 1, 0, 1),
            )
            connection.commit()
            rows = MODULE.correlate(
                [self.anomaly()], [self.episode()], connection
            )
            self.assertEqual(1, len(rows))
            self.assertTrue(rows[0]["strong_match"])
            self.assertEqual("strong", rows[0]["match_status"])
        finally:
            connection.close()
            temporary.cleanup()

    def test_wrong_address_is_not_accepted(self):
        temporary, connection = self.make_database()
        try:
            connection.execute(
                "INSERT INTO futex VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                (2_490_000, 2_510_000, 3, 100, 456, "def0", 129,
                 "WAKE", 1, 0, 1),
            )
            connection.commit()
            row = MODULE.correlate(
                [self.anomaly()], [self.episode()], connection
            )[0]
            self.assertFalse(row["strong_match"])
            self.assertEqual("same_address_wake_not_found", row["match_status"])
        finally:
            connection.close()
            temporary.cleanup()

    def test_zero_result_is_not_proof_of_wakeup(self):
        temporary, connection = self.make_database()
        try:
            connection.execute(
                "INSERT INTO futex VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                (2_490_000, 2_510_000, 3, 100, 456, "abc0", 129,
                 "WAKE", 1, 0, 0),
            )
            connection.commit()
            row = MODULE.correlate(
                [self.anomaly()], [self.episode()], connection
            )[0]
            self.assertFalse(row["strong_match"])
            self.assertFalse(row["positive_wake_result"])
        finally:
            connection.close()
            temporary.cleanup()


if __name__ == "__main__":
    unittest.main()
