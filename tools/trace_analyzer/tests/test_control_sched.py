"""Regression tests for strict Control/perf scheduler alignment."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

TOOLS_ROOT = Path(__file__).resolve().parents[2]
if str(TOOLS_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOLS_ROOT))

from trace_analyzer.analysis.control_sched import (
    ControlCallback,
    CyberTimerFire,
    SchedSlice,
    Wakeup,
    analyze_control_sched,
    align_control_callbacks,
    attach_cyber_timer_fires,
    load_cyber_timer_fires,
    load_timehist,
    validate_capture_metadata,
)


class ControlSchedAlignmentTest(unittest.TestCase):
    def test_rejects_legacy_or_wrong_clock_capture(self):
        errors = validate_capture_metadata(
            {
                "capture_format_version": "1",
                "perf_clock": "CLOCK_MONOTONIC",
                "apollo_trace_clock": "CLOCK_MONOTONIC_RAW",
                "capture_status": "complete",
                "script_exit_code": "0",
            }
        )
        self.assertTrue(any("capture_format_version" in error for error in errors))
        self.assertTrue(any("perf_clock" in error for error in errors))
        self.assertTrue(any("record_scope" in error for error in errors))

    def test_accepts_complete_v2_raw_capture(self):
        errors = validate_capture_metadata(
            {
                "capture_format_version": "2",
                "perf_clock": "CLOCK_MONOTONIC_RAW",
                "apollo_trace_clock": "CLOCK_MONOTONIC_RAW",
                "record_scope": "kernel_filtered_control_workers",
                "capture_status": "complete",
                "script_exit_code": "0",
            }
        )
        self.assertEqual(errors, [])

    def test_accepts_worker_and_timer_capture_scope(self):
        errors = validate_capture_metadata(
            {
                "capture_format_version": "2",
                "perf_clock": "CLOCK_MONOTONIC_RAW",
                "apollo_trace_clock": "CLOCK_MONOTONIC_RAW",
                "record_scope": "kernel_filtered_control_workers_and_timer",
                "capture_status": "complete",
                "script_exit_code": "0",
            }
        )
        self.assertEqual(errors, [])

    def test_accepts_shared_pnc_window_scope(self):
        errors = validate_capture_metadata(
            {
                "capture_format_version": "3",
                "perf_clock": "CLOCK_MONOTONIC_RAW",
                "apollo_trace_clock": "CLOCK_MONOTONIC_RAW",
                "record_scope": "shared_pnc_window",
                "capture_status": "complete",
                "script_exit_code": "0",
                "control_timer_trace": "required",
            }
        )
        self.assertEqual(errors, [])

    def test_accepts_v3_capture_with_cyber_timer_trace(self):
        errors = validate_capture_metadata(
            {
                "capture_format_version": "3",
                "perf_clock": "CLOCK_MONOTONIC_RAW",
                "apollo_trace_clock": "CLOCK_MONOTONIC_RAW",
                "record_scope": "kernel_filtered_control_workers_and_timer",
                "capture_status": "complete",
                "script_exit_code": "0",
                "control_timer_trace": "required",
            }
        )
        self.assertEqual(errors, [])

    def test_parses_timehist_without_clock_conversion(self):
        content = """\
           time    cpu  task name wait sch run state
       10.000000 [0003]                 timer[90/80] awakened: mainboard[11/10]
       10.002000 [0003]     s           mainboard[11/10]  8.000  2.000  1.000  S
"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "control_timehist.txt"
            path.write_text(content, encoding="utf-8")
            slices, wakeups, first_ns, last_ns = load_timehist(path)
        self.assertEqual(first_ns, 10_000_000_000)
        self.assertEqual(last_ns, 10_002_000_000)
        self.assertEqual(slices[11][0].start_ns, 10_001_000_000)
        self.assertEqual(slices[11][0].sched_delay_ms, 2.0)
        self.assertEqual(wakeups[11][0].timestamp_ns, 10_000_000_000)
        self.assertEqual(wakeups[11][0].source, "timer[90/80]")

    def test_timehist_filters_non_callback_tids(self):
        content = """\
       10.000000 [0003]                 timer[90/80] awakened: mainboard[11/10]
       10.002000 [0003]     s           mainboard[11/10]  8.000  2.000  1.000  S
       10.002100 [0003]                 timer[90/80] awakened: mainboard[99/10]
       10.002200 [0003]     s           mainboard[99/10]  0.100  0.050  0.050  S
"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "control_timehist.txt"
            path.write_text(content, encoding="utf-8")
            slices, wakeups, _, _ = load_timehist(path, allowed_tids={11})
        self.assertEqual(set(slices), {11})
        self.assertEqual(set(wakeups), {11})

    def test_classifies_runnable_delay_only_after_quality_gate(self):
        callback = ControlCallback(
            proc_id=1,
            tid=11,
            proc_enter_ns=10_001_100_000,
            proc_exit_ns=10_002_000_000,
            period_ms=20.0,
            previous_exit_gap_ms=18.0,
        )
        sched_slice = SchedSlice(
            tid=11,
            cpu=3,
            start_ns=10_001_000_000,
            end_ns=10_003_000_000,
            wait_ms=8.0,
            sched_delay_ms=2.0,
            run_ms=2.0,
            state="S",
        )
        wakeup = Wakeup(11, 9_999_000_000, "timer[90/80]")
        samples, quality = align_control_callbacks(
            [callback],
            {11: [sched_slice]},
            {11: [wakeup]},
            9_000_000_000,
            11_000_000_000,
        )
        self.assertTrue(quality["attribution_allowed"])
        self.assertEqual(samples[0]["classification"], "os_runnable_delay_candidate")
        self.assertTrue(samples[0]["period_anomaly"])

    def test_failed_match_rate_disables_all_attribution(self):
        callbacks = [
            ControlCallback(1, 11, 10_001_100_000, 10_002_000_000),
            ControlCallback(2, 12, 10_010_000_000, 10_011_000_000),
        ]
        sched_slice = SchedSlice(
            11, 3, 10_001_000_000, 10_003_000_000, 8.0, 2.0, 2.0, "S"
        )
        samples, quality = align_control_callbacks(
            callbacks,
            {11: [sched_slice]},
            {},
            9_000_000_000,
            11_000_000_000,
            minimum_match_rate=0.95,
        )
        self.assertFalse(quality["attribution_allowed"])
        self.assertEqual(quality["match_rate"], 0.5)
        self.assertTrue(
            all(
                sample["classification"] == "quality_gate_failed_no_attribution"
                for sample in samples
            )
        )

    def test_timer_ticks_distinguish_post_tick_control_delay(self):
        callback = ControlCallback(
            proc_id=2,
            tid=11,
            proc_enter_ns=10_001_100_000,
            proc_exit_ns=10_002_000_000,
            period_ms=20.0,
            previous_exit_gap_ms=18.0,
        )
        worker = SchedSlice(
            11, 3, 10_001_000_000, 10_003_000_000, 8.0, 0.01, 2.0, "S"
        )
        timer_slices = [
            SchedSlice(90, 2, start, start + 100_000, 1.9, 0.01, 0.1, "S")
            for start in range(9_982_000_000, 10_002_000_000, 2_000_000)
        ]
        samples, quality = align_control_callbacks(
            [callback],
            {11: [worker], 90: timer_slices},
            {},
            9_000_000_000,
            11_000_000_000,
            timer_tid=90,
        )
        self.assertTrue(quality["timer_capture_available"])
        self.assertEqual(
            samples[0]["pre_proc_classification"],
            "timer_active_control_late_after_tick",
        )

    def test_end_to_end_writes_strict_report(self):
        metadata = """\
capture_format_version=2
perf_clock=CLOCK_MONOTONIC_RAW
apollo_trace_clock=CLOCK_MONOTONIC_RAW
record_scope=kernel_filtered_control_workers
capture_status=complete
script_exit_code=0
worker_count=1
"""
        events = """\
run_id,schema_version,event_id,trace_id,proc_id,module,phase,mono_ns,pid,tid
test,e2e_trace_v3,1,0,1,control,proc_enter,10001100000,10,11
test,e2e_trace_v3,2,0,1,control,proc_exit,10002000000,10,11
"""
        timehist = """\
           time    cpu  task name wait sch run state
       10.000000 [0003]                 timer[90/80] awakened: mainboard[11/10]
       10.003000 [0003]     s           mainboard[11/10]  8.000  2.000  2.000  S
"""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace_dir = root / "trace"
            sched_dir = root / "sched"
            (trace_dir / "events").mkdir(parents=True)
            sched_dir.mkdir()
            (trace_dir / "events" / "control.10.csv").write_text(
                events, encoding="utf-8"
            )
            (sched_dir / "metadata.txt").write_text(metadata, encoding="utf-8")
            (sched_dir / "control_timehist.txt").write_text(
                timehist, encoding="utf-8"
            )
            output_dir, quality = analyze_control_sched(trace_dir, sched_dir)
            self.assertTrue(quality["attribution_allowed"])
            self.assertTrue((output_dir / "summary.md").is_file())
            self.assertTrue((output_dir / "control_sched_samples.csv").is_file())
            summary = (output_dir / "summary.md").read_text(encoding="utf-8")
            self.assertIn("Quality gate: **pass**", summary)

    def test_cyber_timer_fire_matches_control_proc_monotonically(self):
        events = """\
run_id,schema_version,event_id,trace_id,proc_id,module,phase,mono_ns,pid,tid
test,e2e_trace_v3,1,7,3,control,cyber_timer_due,10000000000,10,90
test,e2e_trace_v3,2,7,3,control,cyber_timer_async_enqueue_enter,10000010000,10,90
test,e2e_trace_v3,3,7,3,control,cyber_taskmanager_queue_enqueue_enter,10000012000,10,90
test,e2e_trace_v3,4,7,3,control,cyber_taskmanager_queue_enqueue_exit,10000014000,10,90
test,e2e_trace_v3,5,7,3,control,cyber_taskmanager_notify_tasks_enter,10000015000,10,90
test,e2e_trace_v3,11,7,0,control,cyber_taskmanager_notify_task_enter,10000016000,10,90
test,e2e_trace_v3,12,7,0,control,cyber_taskmanager_notify_task_exit,10000019000,10,90
test,e2e_trace_v3,13,7,1,control,cyber_taskmanager_notify_task_enter,10000020000,10,90
test,e2e_trace_v3,14,7,1,control,cyber_taskmanager_notify_task_exit,10000027000,10,90
test,e2e_trace_v3,6,7,3,control,cyber_taskmanager_notify_tasks_exit,10000029000,10,90
test,e2e_trace_v3,7,7,3,control,cyber_timer_async_enqueue_exit,10000030000,10,90
test,e2e_trace_v3,8,7,3,control,cyber_timer_callback_enter,10000100000,10,11
test,e2e_trace_v3,9,0,1,control,proc_enter,10000110000,10,11
test,e2e_trace_v3,10,0,1,control,proc_exit,10001000000,10,11
test,e2e_trace_v3,11,7,3,control,cyber_timer_callback_exit,10001020000,10,11
"""
        with tempfile.TemporaryDirectory() as directory:
            trace_dir = Path(directory) / "trace"
            (trace_dir / "events").mkdir(parents=True)
            (trace_dir / "events" / "control.10.csv").write_text(
                events, encoding="utf-8"
            )
            fires, quality = load_cyber_timer_fires(trace_dir)
            self.assertEqual(quality["cyber_timer_fires_complete"], 1)
            self.assertEqual(fires[0].timer_tid, 90)
            self.assertEqual(fires[0].queue_enqueue_enter_ns, 10_000_012_000)
            self.assertEqual(fires[0].notify_tasks_exit_ns, 10_000_029_000)
            self.assertEqual(fires[0].notify_task_count, 2)
            self.assertAlmostEqual(fires[0].notify_task_total_ms, 0.01)
            self.assertAlmostEqual(fires[0].notify_task_max_ms, 0.007)
            samples = [
                {
                    "proc_enter_ns": 10_000_110_000,
                    "period_anomaly": True,
                }
            ]
            match_quality = attach_cyber_timer_fires(
                samples, fires, anomaly_ms=19.0
            )
        self.assertEqual(match_quality["cyber_timer_callback_matches"], 1)
        self.assertEqual(samples[0]["cyber_timer_fire_id"], 7)
        self.assertEqual(
            samples[0]["cyber_pre_proc_classification"],
            "cyber_first_fire_no_period",
        )

    def test_previous_enqueue_reports_timer_cpu_coverage(self):
        first = ControlCallback(1, 11, 10_000_110_000, 10_001_000_000)
        second = ControlCallback(
            2, 11, 10_020_110_000, 10_021_000_000, period_ms=20.0
        )
        fires = [
            CyberTimerFire(
                1,
                3,
                90,
                10_000_000_000,
                10_000_010_000,
                10_014_010_000,
                10_014_020_000,
                10_014_030_000,
            ),
            CyberTimerFire(
                2,
                3,
                90,
                10_020_000_000,
                10_020_010_000,
                10_020_020_000,
                10_020_030_000,
                10_020_040_000,
                due_period_ms=20.0,
            ),
        ]
        samples = [
            {
                "proc_enter_ns": first.proc_enter_ns,
                "period_anomaly": False,
            },
            {
                "proc_enter_ns": second.proc_enter_ns,
                "period_anomaly": True,
            },
        ]
        timer_slice = SchedSlice(
            90, 3, 10_000_010_000, 10_014_010_000, 0.0, 0.01, 14.0, "R"
        )
        attach_cyber_timer_fires(
            samples, fires, anomaly_ms=14.0, timer_slices=[timer_slice]
        )
        self.assertEqual(
            samples[1]["cyber_previous_enqueue_timer_execution"],
            "timer_running",
        )
        self.assertAlmostEqual(
            samples[1]["cyber_previous_enqueue_timer_run_ms"], 14.0
        )
        self.assertAlmostEqual(
            samples[1]["cyber_previous_enqueue_timer_not_running_ms"], 0.0
        )


if __name__ == "__main__":
    unittest.main()
