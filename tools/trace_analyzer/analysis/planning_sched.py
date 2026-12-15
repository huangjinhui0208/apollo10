"""Align Planning OSQP solve calls with a Planning-only perf sched capture."""

from __future__ import annotations

import csv
import math
from bisect import bisect_left, bisect_right
from collections import Counter
from pathlib import Path
from typing import Dict, Iterable, Sequence

import pandas as pd

from trace_analyzer.analysis.control_sched import (
    SchedSlice,
    load_timehist,
    read_metadata,
)
from trace_analyzer.analysis.module_phase import build_module_phase_table
from trace_analyzer.analysis.planning_osqp import (
    build_planning_osqp_metrics,
    build_planning_osqp_summary,
)


REQUIRED_METADATA = {
    "capture_format_version": "1",
    "module": "planning",
    "perf_clock": "CLOCK_MONOTONIC_RAW",
    "apollo_trace_clock": "CLOCK_MONOTONIC_RAW",
    "record_scope": "all_threads_at_capture_start",
    "capture_status": "complete",
    "script_exit_code": "0",
}


def _planning_event_file(trace_dir: Path) -> Path:
    matches = sorted((trace_dir / "events").glob("planning.*.csv"))
    if len(matches) != 1:
        raise ValueError(
            f"expected exactly one Planning event file under {trace_dir / 'events'}, "
            f"found {len(matches)}"
        )
    return matches[0]


def _validate_metadata(metadata: Dict[str, str]) -> list[str]:
    return [
        f"{key}: expected {expected!r}, got {metadata.get(key)!r}"
        for key, expected in REQUIRED_METADATA.items()
        if metadata.get(key) != expected
    ]


def _overlap_ns(start_ns: int, end_ns: int, row: SchedSlice) -> int:
    return max(0, min(end_ns, row.end_ns) - max(start_ns, row.start_ns))


def attribute_solver_windows(
    metrics: pd.DataFrame,
    slices_by_tid: Dict[int, Sequence[SchedSlice]],
    *,
    perf_first_ns: int,
    perf_last_ns: int,
    not_running_threshold_ms: float = 1.0,
) -> tuple[pd.DataFrame, dict[str, object]]:
    """Add observed CPU residency to complete solver calls inside perf coverage."""
    output = []
    # The timehist rows are already sorted by start time. Index them once so
    # each solve only visits intersecting slices rather than rescanning every
    # Planning slice in the capture.
    indexed_slices = {}
    for tid, rows in slices_by_tid.items():
        ordered = sorted(rows, key=lambda row: row.start_ns)
        indexed_slices[int(tid)] = (
            ordered,
            [row.start_ns for row in ordered],
            [row.end_ns for row in ordered],
        )
    in_window = 0
    matched = 0
    for metric in metrics.to_dict("records"):
        start_ns = int(metric["solve_enter_ns"])
        end_ns = int(metric["solve_exit_ns"])
        if start_ns < perf_first_ns or end_ns > perf_last_ns:
            continue
        in_window += 1
        tid = int(metric["solver_tid"])
        ordered, starts, ends = indexed_slices.get(tid, ((), (), ()))
        left = bisect_right(ends, start_ns)
        right = bisect_left(starts, end_ns)
        overlaps = [
            (row, _overlap_ns(start_ns, end_ns, row))
            for row in ordered[left:right]
        ]
        overlaps = [(row, ns) for row, ns in overlaps if ns > 0]
        wall_ms = (end_ns - start_ns) / 1e6
        if not overlaps:
            metric.update(
                {
                    "sched_matched": 0,
                    "observed_cpu_run_ms": math.nan,
                    "observed_not_running_ms": math.nan,
                    "observed_cpu_run_ratio": math.nan,
                    "max_sched_delay_ms": math.nan,
                    "cpus": "",
                    "sched_classification": "no_sched_slice",
                }
            )
            output.append(metric)
            continue

        matched += 1
        run_ms = sum(ns for _, ns in overlaps) / 1e6
        not_running_ms = max(0.0, wall_ms - run_ms)
        run_ratio = run_ms / wall_ms if wall_ms > 0 else math.nan
        if not_running_ms <= not_running_threshold_ms:
            classification = "solver_cpu_resident"
        elif run_ratio < 0.2:
            classification = "scheduler_wait_dominated"
        elif run_ratio < 0.8:
            classification = "mixed_compute_and_schedule"
        else:
            classification = "compute_dominated_with_sched_gap"
        metric.update(
            {
                "sched_matched": 1,
                "observed_cpu_run_ms": round(run_ms, 6),
                "observed_not_running_ms": round(not_running_ms, 6),
                "observed_cpu_run_ratio": round(run_ratio, 6),
                # A timehist row that starts before solve_enter carries a
                # scheduling delay from before this solve. Do not attribute
                # that delay to OSQP. Wall-minus-CPU remains the authoritative
                # not-running measurement for the exact solve interval.
                "max_sched_delay_ms": round(
                    max(
                        (
                            row.sched_delay_ms
                            for row, _ in overlaps
                            if row.start_ns >= start_ns
                        ),
                        default=0.0,
                    ),
                    6,
                ),
                "cpus": ",".join(
                    str(cpu) for cpu in sorted({row.cpu for row, _ in overlaps})
                ),
                "sched_classification": classification,
            }
        )
        output.append(metric)
    table = pd.DataFrame(output)
    quality = {
        "solver_calls_total": len(metrics),
        "solver_calls_in_perf_window": in_window,
        "solver_calls_sched_matched": matched,
        "match_rate": matched / in_window if in_window else 0.0,
        "perf_first_ns": perf_first_ns,
        "perf_last_ns": perf_last_ns,
    }
    return table, quality


def _write_csv(path: Path, rows: Iterable[dict]) -> None:
    rows = list(rows)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def _q(values: pd.Series, quantile: float) -> float:
    numeric = pd.to_numeric(values, errors="coerce").dropna()
    return float(numeric.quantile(quantile)) if not numeric.empty else math.nan


def _write_report(path: Path, samples: pd.DataFrame, quality: dict) -> None:
    matched = samples[samples.get("sched_matched", 0) == 1] if not samples.empty else samples
    lines = [
        "# Planning OSQP scheduler attribution",
        "",
        f"Complete solver calls: {quality['solver_calls_total']}",
        f"Calls inside perf window: {quality['solver_calls_in_perf_window']}",
        f"Strict sched matches: {quality['solver_calls_sched_matched']} "
        f"({float(quality['match_rate']):.3%})",
        f"Incomplete metric rows excluded: "
        f"{quality.get('solver_calls_incomplete', 0)}",
        "",
    ]
    if matched is not None and not matched.empty:
        counts = Counter(matched["sched_classification"].astype(str))
        lines += [
            "Wall time is `solve_exit - solve_enter`. CPU run time is the sum "
            "of matching perf sched slices clipped to that exact interval. "
            "Their difference is observed not-running time; it is not inferred "
            "from OSQP's internal timer. OSQP reported solve time is also an "
            "elapsed timer, so perf CPU residency is the deciding evidence for "
            "compute versus scheduler wait; the reported timer validates the "
            "solver boundary and exposes wrapper overhead.",
            "",
            "| metric | p50 | p99 | max |",
            "|--------|-----|-----|-----|",
        ]
        for label, column in (
            ("solver wall ms", "solver_wall_ms"),
            ("OSQP reported solve ms", "reported_solve_ms"),
            ("wall minus reported solve ms", "wall_minus_reported_solve_ms"),
            ("observed CPU run ms", "observed_cpu_run_ms"),
            ("observed not-running ms", "observed_not_running_ms"),
        ):
            lines.append(
                f"| {label} | {_q(matched[column], 0.50):.3f} | "
                f"{_q(matched[column], 0.99):.3f} | "
                f"{pd.to_numeric(matched[column], errors='coerce').max():.3f} |"
            )
        lines += ["", "Classification: " + ", ".join(
            f"{name}={count}" for name, count in sorted(counts.items())
        ), "", "Slowest matched calls:", "", 
            "| trace_id | call | kind | wall | reported solve | CPU run | not running | iter | status | n | m | classification |",
            "|----------|------|------|------|----------------|---------|-------------|------|--------|---|---|----------------|",
        ]
        for _, row in matched.sort_values("solver_wall_ms", ascending=False).head(10).iterrows():
            lines.append(
                f"| {row['trace_id']} | {int(row['solve_call_idx'])} | "
                f"{row['solver_kind']} | {row['solver_wall_ms']:.3f} | "
                f"{row['reported_solve_ms']:.3f} | "
                f"{row['observed_cpu_run_ms']:.3f} | "
                f"{row['observed_not_running_ms']:.3f} | "
                f"{int(row['iterations'])} | {row['status_name']} | "
                f"{int(row['variables'])} | {int(row['constraints'])} | "
                f"{row['sched_classification']} |"
            )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def analyze_planning_sched(
    trace_dir: Path,
    sched_dir: Path,
    *,
    minimum_match_rate: float = 0.95,
    not_running_threshold_ms: float = 1.0,
) -> tuple[Path, dict[str, object]]:
    metadata_path = sched_dir / "metadata.txt"
    timehist_path = sched_dir / "module_timehist.txt"
    if not metadata_path.is_file() or not timehist_path.is_file():
        raise ValueError("scheduler capture is missing metadata.txt or module_timehist.txt")
    metadata = read_metadata(metadata_path)
    errors = _validate_metadata(metadata)
    if errors:
        raise ValueError("invalid Planning scheduler capture: " + "; ".join(errors))

    events = pd.read_csv(_planning_event_file(trace_dir), dtype={"trace_id": str})
    module_phase, _ = build_module_phase_table(events)
    all_metrics = build_planning_osqp_metrics(events, module_phase)
    metrics = all_metrics[
        pd.to_numeric(all_metrics["metrics_complete"], errors="coerce")
        .fillna(0)
        .eq(1)
    ].copy()
    if metrics.empty:
        raise ValueError(
            "no complete Planning OSQP metric samples found; rebuild Planning "
            "with the new metric trace points and record a new trace"
        )
    solver_tids = set(pd.to_numeric(metrics["solver_tid"], errors="coerce").dropna().astype(int))
    slices, _, perf_first_ns, perf_last_ns = load_timehist(
        timehist_path, allowed_tids=solver_tids
    )
    samples, quality = attribute_solver_windows(
        metrics,
        slices,
        perf_first_ns=perf_first_ns,
        perf_last_ns=perf_last_ns,
        not_running_threshold_ms=not_running_threshold_ms,
    )
    quality["solver_calls_incomplete"] = int(len(all_metrics) - len(metrics))
    quality["minimum_match_rate"] = minimum_match_rate
    quality["attribution_allowed"] = bool(
        quality["solver_calls_in_perf_window"] > 0
        and quality["match_rate"] >= minimum_match_rate
    )

    output_dir = sched_dir / "analysis"
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "planning_osqp_sched_samples.csv", samples.to_dict("records"))
    _write_csv(
        output_dir / "planning_osqp_summary.csv",
        build_planning_osqp_summary(metrics).to_dict("records"),
    )
    _write_csv(output_dir / "quality.csv", [quality])
    _write_report(output_dir / "report.md", samples, quality)
    return output_dir, quality
