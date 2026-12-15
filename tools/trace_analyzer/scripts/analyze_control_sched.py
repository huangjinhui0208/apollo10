#!/usr/bin/env python3
"""Align a v2 Control scheduler capture with Apollo perf trace events."""

from __future__ import annotations

import argparse
import sys
import traceback
from pathlib import Path

_TOOLS_DIR = Path(__file__).resolve().parents[2]
if str(_TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(_TOOLS_DIR))

from trace_analyzer.analysis.control_sched import analyze_control_sched


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Strict Control proc_enter to perf sched alignment"
    )
    parser.add_argument("trace_dir", help="Apollo perf trace directory")
    parser.add_argument("sched_dir", help="collect_control_sched.sh output directory")
    parser.add_argument(
        "--anomaly-ms",
        type=float,
        default=14.0,
        help=(
            "Control proc_enter period anomaly threshold "
            "(default: 14 ms; use 19 ms for severe near-cycle-loss cases)"
        ),
    )
    parser.add_argument(
        "--runnable-delay-ms",
        type=float,
        default=1.0,
        help="OS runnable-delay candidate threshold (default: 1 ms)",
    )
    parser.add_argument(
        "--minimum-match-rate",
        type=float,
        default=0.95,
        help="minimum callback-to-sched match rate for attribution (default: 0.95)",
    )
    args = parser.parse_args()

    trace_dir = Path(args.trace_dir).resolve()
    sched_dir = Path(args.sched_dir).resolve()
    if not trace_dir.is_dir():
        print(f"error: trace directory not found: {trace_dir}", file=sys.stderr)
        return 1
    if not sched_dir.is_dir():
        print(f"error: scheduler directory not found: {sched_dir}", file=sys.stderr)
        return 1
    if args.anomaly_ms <= 0 or args.runnable_delay_ms < 0:
        print("error: latency thresholds must be non-negative", file=sys.stderr)
        return 1
    if not 0 < args.minimum_match_rate <= 1:
        print("error: --minimum-match-rate must be in (0, 1]", file=sys.stderr)
        return 1

    try:
        output_dir, quality = analyze_control_sched(
            trace_dir,
            sched_dir,
            anomaly_ms=args.anomaly_ms,
            runnable_delay_ms=args.runnable_delay_ms,
            minimum_match_rate=args.minimum_match_rate,
        )
    except Exception as exc:
        traceback.print_exc()
        print(f"error: {exc}", file=sys.stderr)
        return 1

    print(
        "[control_sched] "
        f"window={quality['callbacks_in_perf_window']} "
        f"matched={quality['matched_callbacks']} "
        f"rate={float(quality['match_rate']):.3%} "
        f"anomalies={quality['period_anomalies_in_window']}"
    )
    print(f"  output -> {output_dir}")
    if not bool(quality["attribution_allowed"]):
        print(
            "error: scheduler alignment quality gate failed; "
            "per-frame OS attribution is disabled",
            file=sys.stderr,
        )
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
