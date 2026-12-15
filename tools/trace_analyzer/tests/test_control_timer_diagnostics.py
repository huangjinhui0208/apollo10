import unittest

import pandas as pd

from trace_analyzer.analysis.control_timer_diagnostics import (
    build_control_timer_diagnostics,
    build_control_timer_evidence,
)


class ControlTimerDiagnosticsTest(unittest.TestCase):
    def test_classifies_preemption_and_links_next_period(self):
        raw = pd.DataFrame(
            [
                {
                    "event_id": "1",
                    "trace_id": "10",
                    "proc_id": "7",
                    "phase": "cyber_taskmanager_notify_task_slow",
                    "start_mono_ns": "1000100000",
                    "end_mono_ns": "1015100000",
                    "wall_ns": "15000000",
                    "thread_cpu_ns": "100000",
                    "mutex_lock_wall_ns": "10000",
                    "cv_notify_ns": "1000",
                    "voluntary_context_switches": "0",
                    "involuntary_context_switches": "1",
                    "cpu_start": "4",
                    "cpu_end": "4",
                    "overrun_ns": "0",
                    "rate_rebased": "0",
                    "pid": "20",
                    "tid": "21",
                },
                {
                    "event_id": "2",
                    "trace_id": "10",
                    "proc_id": "3",
                    "phase": "cyber_timingwheel_rate_overrun",
                    "start_mono_ns": "1000000000",
                    "end_mono_ns": "1015200000",
                    "wall_ns": "15200000",
                    "thread_cpu_ns": "0",
                    "mutex_lock_wall_ns": "0",
                    "cv_notify_ns": "0",
                    "voluntary_context_switches": "0",
                    "involuntary_context_switches": "0",
                    "cpu_start": "-1",
                    "cpu_end": "-1",
                    "overrun_ns": "13200000",
                    "rate_rebased": "1",
                    "pid": "20",
                    "tid": "21",
                },
            ]
        )
        events = pd.DataFrame(
            [
                ("10", "3", "cyber_timer_due", 1_000_000_000),
                ("10", "3", "cyber_timer_async_enqueue_enter", 1_000_010_000),
                ("10", "3", "cyber_timer_async_enqueue_exit", 1_015_100_000),
                ("10", "3", "cyber_timer_callback_enter", 1_016_000_000),
                ("0", "100", "proc_enter", 1_016_100_000),
                ("0", "100", "proc_exit", 1_017_600_000),
                ("10", "3", "cyber_timer_callback_exit", 1_017_700_000),
                ("11", "3", "cyber_timer_due", 1_024_000_000),
                ("11", "3", "cyber_timer_async_enqueue_enter", 1_024_010_000),
                ("11", "3", "cyber_timer_async_enqueue_exit", 1_024_020_000),
                ("11", "3", "cyber_timer_callback_enter", 1_024_100_000),
                ("0", "101", "proc_enter", 1_024_200_000),
                ("0", "101", "proc_exit", 1_025_700_000),
                ("11", "3", "cyber_timer_callback_exit", 1_025_800_000),
            ],
            columns=["trace_id", "proc_id", "phase", "mono_ns"],
        )
        events["module"] = "control"

        diagnostics = build_control_timer_diagnostics(raw)
        notify = diagnostics[
            diagnostics["phase"] == "cyber_taskmanager_notify_task_slow"
        ].iloc[0]
        self.assertEqual(
            notify["evidence_class"],
            "involuntary_preemption_supported",
        )
        evidence = build_control_timer_evidence(events, diagnostics)
        self.assertEqual(len(evidence), 1)
        self.assertAlmostEqual(evidence.iloc[0]["slow_notify_wall_ms"], 15.0)
        self.assertAlmostEqual(evidence.iloc[0]["rate_overrun_ms"], 13.2)
        self.assertAlmostEqual(evidence.iloc[0]["next_control_period_ms"], 8.1)
        self.assertTrue(bool(evidence.iloc[0]["rate_rebased"]))


if __name__ == "__main__":
    unittest.main()
