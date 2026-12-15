#!/usr/bin/env python3

import importlib.util
import json
import sqlite3
import tempfile
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "analyze_control_linked_run.py"
SPEC = importlib.util.spec_from_file_location("analyze_control_linked_run", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class EndpointAlignmentTest(unittest.TestCase):
    def diagnostics(self, shift=0):
        return [
            {
                "tid": 7,
                "start_mono_ns": shift + index * 1_000_000 + 100_000,
                "end_mono_ns": shift + index * 1_000_000 + 200_000,
            }
            for index in range(12)
        ]

    def running(self):
        return [
            {
                "start_raw_ns": index * 1_000_000,
                "end_raw_ns": index * 1_000_000 + 300_000,
            }
            for index in range(12)
        ]

    def test_accepts_endpoints_on_running_segments(self):
        result = MODULE.validate_timer_endpoint_alignment(
            self.diagnostics(), self.running(), 7, tolerance_ns=0
        )
        self.assertTrue(result["valid"])
        self.assertEqual(1.0, result["both_match_ratio"])

    def test_rejects_systematically_misaligned_endpoints(self):
        result = MODULE.validate_timer_endpoint_alignment(
            self.diagnostics(500_000), self.running(), 7, tolerance_ns=0
        )
        self.assertFalse(result["valid"])
        self.assertEqual(0.0, result["both_match_ratio"])

    def test_accepts_explicitly_validated_shift(self):
        result = MODULE.validate_timer_endpoint_alignment(
            self.diagnostics(500_000), self.running(), 7,
            shift_ns=500_000, tolerance_ns=0
        )
        self.assertTrue(result["valid"])

    def test_quiet_capture_uses_unconditional_timer_due_points(self):
        result = MODULE.validate_timer_endpoint_alignment(
            self.diagnostics()[:2], self.running(), 7, tolerance_ns=0,
            timer_phase_points=[
                index * 1_000_000 + 150_000 for index in range(12)
            ],
        )
        self.assertTrue(result["valid"])
        self.assertEqual(12, result["timer_phase_points"])
        self.assertEqual(1.0, result["timer_phase_match_ratio"])

    def test_due_points_do_not_hide_contradictory_diagnostics(self):
        result = MODULE.validate_timer_endpoint_alignment(
            self.diagnostics(500_000), self.running(), 7, tolerance_ns=0,
            timer_phase_points=[
                index * 1_000_000 + 150_000 for index in range(12)
            ],
        )
        self.assertFalse(result["valid"])


class DirectClockMapperTest(unittest.TestCase):
    def test_nvtx_piecewise_mapping(self):
        connection = sqlite3.connect(":memory:")
        connection.execute(
            "CREATE TABLE TARGET_INFO_SESSION_START_TIME (utcEpochNs INTEGER)"
        )
        connection.execute(
            "CREATE TABLE ANALYSIS_DETAILS (startTime INTEGER, duration INTEGER)"
        )
        connection.execute("INSERT INTO TARGET_INFO_SESSION_START_TIME VALUES (0)")
        connection.execute("INSERT INTO ANALYSIS_DETAILS VALUES (0, 100)")
        connection.execute("CREATE TABLE NVTX_EVENTS (start INTEGER, text TEXT)")
        connection.executemany(
            "INSERT INTO NVTX_EVENTS VALUES (?, ?)",
            [
                (10, "APOLLO_CLOCK_SYNC seq=0"),
                (110, "APOLLO_CLOCK_SYNC seq=1"),
            ],
        )
        before = {
            "realtime_ns": 0, "monotonic_raw_ns": 0,
        }
        after = {
            "realtime_ns": 100, "monotonic_raw_ns": 100,
        }
        with tempfile.TemporaryDirectory() as directory:
            samples = Path(directory) / "sync.jsonl"
            with samples.open("w", encoding="utf-8") as stream:
                stream.write(json.dumps({
                    "seq": 0, "raw_before_ns": 1005,
                    "raw_after_ns": 1015, "sample_span_ns": 10,
                }) + "\n")
                stream.write(json.dumps({
                    "seq": 1, "raw_before_ns": 1105,
                    "raw_after_ns": 1115, "sample_span_ns": 10,
                }) + "\n")
            mapper = MODULE.ClockMapper(
                connection, before, after, sync_samples_path=samples
            )
            self.assertTrue(mapper.has_direct_sync())
            self.assertEqual(1060, mapper.relative_to_raw(60))
            self.assertEqual(
                "nvtx_direct_affine", mapper.describe()["method"]
            )
        connection.close()


class TimerStateEpisodeLoadTest(unittest.TestCase):
    def test_nullable_numeric_and_boolean_fields(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "episodes.csv"
            path.write_text(
                "out_raw_ns,in_raw_ns,duration_ns,cpu_out,cpu_in,"
                "prev_state,futex_private,futex_realtime\n"
                "100,300,200,2,2,S,True,\n",
                encoding="utf-8",
            )
            rows = MODULE.load_timer_state_episodes(path)
        self.assertEqual(100, rows[0]["out_raw_ns"])
        self.assertEqual(200, rows[0]["duration_ns"])
        self.assertTrue(rows[0]["futex_private"])
        self.assertIsNone(rows[0]["futex_realtime"])


class ExactTimerStateIntervalTest(unittest.TestCase):
    def episode(self, out_ns, in_ns, syscall):
        return {
            "out_raw_ns": out_ns,
            "in_raw_ns": in_ns,
            "duration_ns": in_ns - out_ns,
            "prev_state": "S",
            "syscall_name": syscall,
            "futex_command": "WAIT" if syscall == "futex" else "",
            "futex_uaddr": "abc" if syscall == "futex" else "",
            "waking_waker_comm": "worker",
            "wakeup_waker_comm": None,
            "waking_waker_pid": 10,
            "wakeup_waker_pid": None,
            "waking_waker_tid": 11,
            "wakeup_waker_tid": None,
            "sleep_to_waking_ns": 20,
            "runnable_to_in_ns": 30,
            "cpu_out": 2,
            "cpu_in": 3,
            "waking_target_cpu": 2,
            "switch_to_comm": "swapper/2",
            "resume_from_comm": "worker",
        }

    def test_exact_sleep_interval_does_not_select_adjacent_notify(self):
        sleep = self.episode(100, 200, "clock_nanosleep")
        notify = self.episode(190, 1000, "futex")
        matches, selected, overlap = MODULE.select_timer_state_for_interval(
            [sleep, notify], 100, 200
        )
        self.assertEqual(2, len(matches))
        self.assertIs(selected, sleep)
        self.assertEqual(100, overlap)

    def test_payload_keeps_stage_specific_state(self):
        sleep = self.episode(100, 200, "clock_nanosleep")
        payload = MODULE.timer_state_payload(
            "rate_sleep_timer_state", [sleep], sleep, 100
        )
        self.assertEqual(
            "clock_nanosleep", payload["rate_sleep_timer_state_syscall"]
        )
        self.assertEqual(0.00003, payload["rate_sleep_timer_state_runnable_to_in_ms"])
        self.assertEqual(2, payload["rate_sleep_timer_state_cpu_out"])
        self.assertEqual(3, payload["rate_sleep_timer_state_cpu_in"])


if __name__ == "__main__":
    unittest.main()
