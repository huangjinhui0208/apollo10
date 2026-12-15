"""Regression tests for configured-default and opt-in inferred periods."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import pandas as pd

TOOLS_ROOT = Path(__file__).resolve().parents[2]
if str(TOOLS_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOLS_ROOT))

from trace_analyzer.analysis.periods import resolve_run_periods


class ResolveRunPeriodsTest(unittest.TestCase):
    def setUp(self):
        self.events = pd.DataFrame(
            {
                "module": ["planning"] * 4,
                "phase": ["proc_enter"] * 4,
                "mono_ns": [0, 135_000_000, 270_000_000, 405_000_000],
            }
        )

    def test_configured_100ms_is_default(self):
        periods, table = resolve_run_periods(self.events, 0)
        self.assertEqual(periods["planning_internal"], 100.0)
        self.assertEqual(periods["prediction_to_planning"], 100.0)
        self.assertEqual(periods["control_consume_or_reuse"], 10.0)
        source = table.set_index("stage").loc["planning_internal", "source"]
        self.assertEqual(source, "configured_default")

    def test_trace_inference_is_explicit(self):
        periods, table = resolve_run_periods(
            self.events, 0, infer_from_trace=True
        )
        self.assertEqual(periods["planning_internal"], 135.0)
        source = table.set_index("stage").loc["planning_internal", "source"]
        self.assertEqual(source, "inferred")

    def test_explicit_period_override_wins(self):
        periods, table = resolve_run_periods(
            self.events,
            0,
            period_overrides={"planning_internal": 90.0},
            infer_from_trace=True,
        )
        self.assertEqual(periods["planning_internal"], 90.0)
        source = table.set_index("stage").loc["planning_internal", "source"]
        self.assertEqual(source, "period_ms_cli")


if __name__ == "__main__":
    unittest.main()
