#!/usr/bin/env python3
"""Strictly align Planning OSQP solve calls with Planning-only perf sched."""

from __future__ import annotations

import argparse
import sys
import traceback
from pathlib import Path

_TOOLS_DIR = Path(__file__).resolve().parents[2]
if str(_TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(_TOOLS_DIR))

from trace_analyzer.analysis.planning_sched import analyze_planning_sched


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Planning OSQP wall-time versus perf scheduler attribution"
    )
    parser.add_argument("trace_dir", help="Apollo perf trace directory")
    parser.add_argument(
        "sched_dir", help="collect_module_sched.sh --module planning output"
    )
    parser.add_argument(
        "--minimum-match-rate",
        type=float,
        default=0.95,
        help="minimum solve-to-sched match rate for attribution (default: 0.95)",
    )
    parser.add_argument(
        "--not-running-ms",
        type=float,
        default=1.0,
        help="not-running threshold used for classification (default: 1 ms)",
    )
    args = parser.parse_args()
    trace_dir = Path(args.trace_dir).resolve()
    sched_dir = Path(args.sched_dir).resolve()
    if not trace_dir.is_dir() or not sched_dir.is_dir():
        print("error: trace_dir and sched_dir must both exist", file=sys.stderr)
        return 1
    if not 0 < args.minimum_match_rate <= 1 or args.not_running_ms < 0:
        print("error: invalid match rate or not-running threshold", file=sys.stderr)
        return 1
    try:
        output_dir, quality = analyze_planning_sched(
            trace_dir,
            sched_dir,
            minimum_match_rate=args.minimum_match_rate,
            not_running_threshold_ms=args.not_running_ms,
        )
    except Exception as exc:
        traceback.print_exc()
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print(
        "[planning_sched] "
        f"window={quality['solver_calls_in_perf_window']} "
        f"matched={quality['solver_calls_sched_matched']} "
        f"rate={float(quality['match_rate']):.3%}"
    )
    print(f"  output -> {output_dir}")
    if not quality["attribution_allowed"]:
        print(
            "error: scheduler alignment quality gate failed; per-solve OS "
            "attribution is disabled",
            file=sys.stderr,
        )
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
