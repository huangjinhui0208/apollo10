#!/usr/bin/env python3

import sys
import unittest
from pathlib import Path

TOOLS_ROOT = Path(__file__).resolve().parents[2]
if str(TOOLS_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOLS_ROOT))

from trace_analyzer.main import parse_plot_modules
from trace_analyzer.plot.plot_modules import _filter_plot_modules


class PlotSelectionTest(unittest.TestCase):
    def test_pnc_alias_expands_to_current_modules(self):
        self.assertEqual(
            parse_plot_modules(["pnc"]),
            {"planning", "prediction", "control"},
        )

    def test_accepts_space_and_comma_separated_modules(self):
        self.assertEqual(
            parse_plot_modules(["planning,prediction", "control"]),
            {"planning", "prediction", "control"},
        )

    def test_no_selection_preserves_all_modules(self):
        modules = ["planning", "prediction", "control", "guardian"]
        self.assertEqual(_filter_plot_modules(modules, None), modules)

    def test_selection_filters_without_reordering(self):
        modules = ["control", "planning", "prediction", "guardian"]
        self.assertEqual(
            _filter_plot_modules(modules, {"planning", "control"}),
            ["control", "planning"],
        )


if __name__ == "__main__":
    unittest.main()
