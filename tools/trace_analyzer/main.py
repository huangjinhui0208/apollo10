#!/usr/bin/env python3
"""
Apollo perf trace analyzer — SOP full-chain latency analysis.

Raw: events/, message_context/, fusion_inputs/, trace_anchor/
Output: derived tables + summary.md under analysis/

  python3 tools/trace_analyzer/main.py <SESSION_ID> [--plots]
  python3 tools/trace_analyzer/main.py <SESSION_ID> --debug
  python3 tools/trace_analyzer/main.py <SESSION_ID> --hz planning=10 control=100
  python3 tools/trace_analyzer/main.py <SESSION_ID> --infer-periods
"""

from __future__ import annotations

import argparse
import sys
import traceback
from pathlib import Path

import pandas as pd

_TOOLS_DIR = Path(__file__).resolve().parent.parent
if str(_TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(_TOOLS_DIR))

from trace_analyzer.analysis.control_reuse import build_control_reuse
from trace_analyzer.analysis.control_timer_diagnostics import (
    build_control_timer_diagnostics,
    build_control_timer_evidence,
)
from trace_analyzer.analysis.drop_event import (
    build_drop_event_table,
    build_drop_position_summary,
)
from trace_analyzer.analysis.e2e_frame import build_e2e_frame_table, build_e2e_summary
from trace_analyzer.analysis.latency_timeline import (
    build_latency_drop_alignment_table,
    build_latency_timeline_table,
    compute_timeline_correlations,
)
from trace_analyzer.analysis.message_handoff import build_message_handoff_table
from trace_analyzer.analysis.module_phase import build_module_phase_table
from trace_analyzer.analysis.planning_osqp import (
    build_planning_osqp_metrics,
    build_planning_osqp_summary,
)
from trace_analyzer.analysis.periods import (
    build_deadline_miss_summary,
    parse_hz_args,
    parse_period_ms_args,
    resolve_run_periods,
)
from trace_analyzer.analysis.quality import build_quality_report
from trace_analyzer.analysis.quality_table import build_quality_table
from trace_analyzer.analysis.time_axis import add_relative_s, run_origin_mono_ns
from trace_analyzer.analysis.trace_link import (
    build_trace_link_summary,
    build_trace_link_table,
)
from trace_analyzer.config import (
    ANALYZER_VERSION,
    DEFAULT_OUTPUT_SUBDIR,
    SCB_DATA_BASE,
    STARTUP_UNSTABLE_DURATION_S,
    resolve_trace_run_dir,
)
from trace_analyzer.io.loader import load_run, read_table_dir
from trace_analyzer.io.validator import validate_all
from trace_analyzer.plot.generate import generate_all_figures
from trace_analyzer.report.export import export_results
from trace_analyzer.report.summary import write_summary


def parse_plot_modules(values: list[str] | None) -> set[str] | None:
    """Parse module names; `pnc` expands to the three current PNC modules."""
    if not values:
        return None
    selected: set[str] = set()
    for value in values:
        for token in value.split(","):
            module = token.strip().lower()
            if not module:
                continue
            if module == "pnc":
                selected.update(("planning", "prediction", "control"))
            else:
                selected.add(module)
    return selected or None


def _split_handoff(handoff: pd.DataFrame) -> tuple[pd.DataFrame, pd.DataFrame]:
    if handoff.empty:
        return handoff, handoff
    ok = handoff["matched"].astype(str).isin(("1", "True", "true"))
    matched = handoff[ok]
    unmatched = handoff[~ok].copy()
    if not unmatched.empty and "reason" not in unmatched.columns:
        unmatched["reason"] = unmatched.get("unmatched_reason", "")
    return matched, unmatched


def _print_writer_health(health: pd.DataFrame) -> None:
    """Print the async writer quality gate without rejecting legacy runs."""
    if health.empty:
        print("  writer_health: unavailable (legacy/synchronous run)")
        return

    schema_versions = set(
        health.get("schema_version", pd.Series(dtype=str)).astype(str)
    )
    is_lossless_v2 = "primary_queue_capacity" in health.columns
    is_lossless_v3 = "async_writer_v3" in schema_versions
    if is_lossless_v2:
        required = {
            "primary_queue_capacity",
            "written_records",
            "overflow_records",
            "allocation_failures",
            "truncated_records",
            "max_pending_records",
        }
        if is_lossless_v3:
            required |= {
                "io_errors",
                "run_wall_ns",
                "writer_thread_cpu_ns",
                "enqueue_sample_stride",
                "enqueue_sample_count",
                "enqueue_sample_total_ns",
                "enqueue_sample_max_ns",
            }
    else:
        required = {
            "queue_capacity",
            "written_records",
            "dropped_records",
            "truncated_records",
            "max_queue_depth",
        }
    missing = sorted(required - set(health.columns))
    if missing:
        print(
            f"  WARNING writer_health: missing columns={','.join(missing)}",
            file=sys.stderr,
        )
        return

    numeric = {
        col: pd.to_numeric(health[col], errors="coerce").fillna(0)
        for col in required
    }
    written = int(numeric["written_records"].sum())
    truncated = int(numeric["truncated_records"].sum())
    if is_lossless_v2:
        overflow = int(numeric["overflow_records"].sum())
        allocation_failures = int(numeric["allocation_failures"].sum())
        max_pending = int(numeric["max_pending_records"].max())
        capacity = int(numeric["primary_queue_capacity"].min())
        io_errors = int(numeric["io_errors"].sum()) if is_lossless_v3 else 0
        if is_lossless_v3:
            sample_count = int(numeric["enqueue_sample_count"].sum())
            sample_total_ns = int(numeric["enqueue_sample_total_ns"].sum())
            enqueue_avg_ns = (
                sample_total_ns / sample_count if sample_count else 0.0
            )
            enqueue_max_ns = int(numeric["enqueue_sample_max_ns"].max())
            run_wall_ns = int(numeric["run_wall_ns"].max())
            writer_cpu_ns = int(numeric["writer_thread_cpu_ns"].sum())
            writer_cpu_pct = (
                100.0 * writer_cpu_ns / run_wall_ns if run_wall_ns else 0.0
            )
            runtime_detail = (
                f" io_errors={io_errors} writer_cpu={writer_cpu_pct:.3f}%core "
                f"enqueue_sample_avg={enqueue_avg_ns:.1f}ns "
                f"enqueue_sample_max={enqueue_max_ns}ns"
            )
        else:
            runtime_detail = ""
        print(
            "  writer_health: "
            f"processes={len(health)} written={written} overflow={overflow} "
            f"allocation_failures={allocation_failures} truncated={truncated} "
            f"max_pending={max_pending} primary_capacity={capacity}"
            f"{runtime_detail}"
        )
        invalid = allocation_failures != 0 or truncated != 0 or io_errors != 0
        invalid_detail = (
            f"allocation_failures={allocation_failures}, "
            f"truncated={truncated}, io_errors={io_errors}"
        )
        if overflow != 0:
            print(
                "  WARNING async trace used the overflow allocation/mutex path: "
                f"overflow_records={overflow}; data is retained, but review "
                "observer overhead before accepting this run as a baseline",
                file=sys.stderr,
            )
    else:
        dropped = int(numeric["dropped_records"].sum())
        max_depth = int(numeric["max_queue_depth"].max())
        capacity = int(numeric["queue_capacity"].min())
        print(
            "  writer_health: "
            f"processes={len(health)} written={written} dropped={dropped} "
            f"truncated={truncated} max_queue={max_depth}/{capacity}"
        )
        invalid = dropped != 0 or truncated != 0
        invalid_detail = f"dropped={dropped}, truncated={truncated}"

    if invalid:
        print(
            "  WARNING async trace is incomplete: "
            f"{invalid_detail}; "
            "do not use this run as a strict latency baseline",
            file=sys.stderr,
        )


def run_analysis(
    run_dir: Path,
    *,
    skip_plots: bool = True,
    include_debug: bool = False,
    hz_overrides: dict[str, float] | None = None,
    period_overrides: dict[str, float] | None = None,
    deadline_factor: float = 1.0,
    infer_periods: bool = False,
    plot_modules: set[str] | None = None,
) -> Path:
    events, messages, fusion, anchors = load_run(run_dir)
    writer_health = read_table_dir(run_dir / "trace_health")
    control_timer_diagnostics = build_control_timer_diagnostics(
        read_table_dir(run_dir / "control_timer_diagnostics")
    )
    output_dir = run_dir / DEFAULT_OUTPUT_SUBDIR
    artifacts: dict[str, pd.DataFrame] = {}
    artifacts["trace_writer_health"] = writer_health
    artifacts["control_timer_diagnostics"] = control_timer_diagnostics
    origin_ns = run_origin_mono_ns(events, messages)

    print(f"[trace_analyzer] run={run_dir.name} version={ANALYZER_VERSION}")
    print(
        f"  loaded: events={len(events)} msg={len(messages)} "
        f"fusion={len(fusion)} anchors={len(anchors)}"
    )
    _print_writer_health(writer_health)

    qe, qm, qf = validate_all(events, messages, fusion)
    artifacts["quality_events"] = qe
    artifacts["quality_message_context"] = qm
    artifacts["quality_fusion_inputs"] = qf
    artifacts["trace_anchor"] = anchors

    periods, run_periods = resolve_run_periods(
        events,
        origin_ns,
        hz_overrides=hz_overrides,
        period_overrides=period_overrides,
        deadline_factor=deadline_factor,
        infer_from_trace=infer_periods,
    )
    artifacts["run_periods"] = run_periods
    if not run_periods.empty:
        p_line = ", ".join(
            f"{r['stage']}={r['period_ms']:.0f}ms({r['source']})"
            for _, r in run_periods.iterrows()
            if r["stage"] in ("planning_internal", "control_consume_or_reuse", "default")
        )
        if p_line:
            print(f"  periods: {p_line}")

    handoff, handoff_stats = build_message_handoff_table(messages)
    handoff_matched, handoff_unmatched = _split_handoff(handoff)
    artifacts["message_handoff_table"] = handoff
    artifacts["message_handoff_stats"] = handoff_stats
    artifacts["message_handoff_unmatched"] = handoff_unmatched

    trace_link = build_trace_link_table(fusion, events, anchors)
    artifacts["trace_link_table"] = trace_link
    artifacts["trace_link_summary"] = build_trace_link_summary(trace_link)

    control_cycle, control_usage, planning_reuse = build_control_reuse(events, messages)
    artifacts["control_cycle_detail"] = control_cycle
    artifacts["control_usage_table"] = control_usage
    if include_debug:
        artifacts["planning_reuse_by_control"] = planning_reuse
    control_timer_evidence = build_control_timer_evidence(
        events, control_timer_diagnostics
    )
    artifacts["control_timer_evidence"] = control_timer_evidence
    if not control_timer_diagnostics.empty:
        notify_slow = int(
            (
                control_timer_diagnostics["phase"]
                == "cyber_taskmanager_notify_task_slow"
            ).sum()
        )
        rate_overruns = int(
            (
                control_timer_diagnostics["phase"]
                == "cyber_timingwheel_rate_overrun"
            ).sum()
        )
        print(
            "  control_timer_diagnostics: "
            f"notify_slow={notify_slow} rate_overruns={rate_overruns} "
            f"linked_fires={len(control_timer_evidence)}"
        )

    e2e_frame, _, _, _ = build_e2e_frame_table(
        trace_link, messages, control_usage, handoff_detail=handoff_matched, anchors=anchors
    )
    e2e_frame = add_relative_s(e2e_frame, "sensor_origin_ns", origin_ns)
    artifacts["e2e_frame_table"] = e2e_frame
    artifacts["e2e_summary"] = build_e2e_summary(
        e2e_frame, steady_after_s=STARTUP_UNSTABLE_DURATION_S
    )

    module_phase, module_stats = build_module_phase_table(events, e2e_frame, trace_link)
    module_phase = add_relative_s(module_phase, "enter_ns", origin_ns)
    artifacts["module_phase_table"] = module_phase
    artifacts["module_phase_stats"] = module_stats
    planning_osqp = build_planning_osqp_metrics(events, module_phase)
    artifacts["planning_osqp_metrics"] = planning_osqp
    artifacts["planning_osqp_summary"] = build_planning_osqp_summary(
        planning_osqp
    )
    artifacts["deadline_miss_summary"] = build_deadline_miss_summary(
        module_phase, periods, deadline_factor=deadline_factor
    )

    drop_event = build_drop_event_table(
        handoff=handoff,
        trace_link=trace_link,
        messages=messages,
        origin_ns=origin_ns,
        periods=periods,
    )
    artifacts["drop_event_table"] = drop_event
    artifacts["drop_position_summary"] = build_drop_position_summary(drop_event)

    artifacts["quality_table"] = build_quality_table(
        messages=messages,
        e2e_frame=e2e_frame,
        handoff=handoff,
        module_phase=module_phase,
        trace_link=trace_link,
        control_usage=control_usage,
        drop_event=drop_event,
        origin_ns=origin_ns,
    )

    if include_debug:
        artifacts.update(
            build_quality_report(
                events,
                messages,
                fusion,
                handoff_detail=handoff_matched,
                handoff_unmatched=handoff_unmatched,
                control_cycle=control_cycle,
                e2e_frame=e2e_frame,
                trace_link=trace_link,
                include_debug=True,
            )
        )

    latency_timeline = build_latency_timeline_table(
        e2e_frame, module_phase, control_usage, handoff, origin_ns
    )
    alignment = build_latency_drop_alignment_table(latency_timeline, drop_event)
    artifacts["latency_timeline_table"] = latency_timeline
    artifacts["latency_drop_alignment_table"] = alignment
    artifacts["_timeline_correlations"] = compute_timeline_correlations(alignment)

    comp = int(e2e_frame["complete_path"].sum()) if not e2e_frame.empty else 0
    steady_drops = len(drop_event[~drop_event["is_startup"].astype(str).isin(("1", "True", "true"))])
    print(
        f"  e2e={len(e2e_frame)} complete={comp}  "
        f"drops={len(drop_event)} steady={steady_drops}  bins={len(latency_timeline)}"
    )

    export_results(output_dir, artifacts)

    figure_paths: list[Path] = []
    if not skip_plots:
        figure_paths = generate_all_figures(
            output_dir,
            artifacts,
            events=events,
            selected_modules=plot_modules,
        )

    write_summary(output_dir / "summary.md", events, messages, fusion, artifacts, figure_paths)
    print(f"  output -> {output_dir}")
    return output_dir


def main() -> int:
    parser = argparse.ArgumentParser(description="Apollo perf trace analyzer")
    parser.add_argument(
        "run_dir",
        help=(
            "SESSION_ID (YYYYMMDDHHMM) or trace directory; "
            f"default base {SCB_DATA_BASE}/<SESSION_ID>/trace"
        ),
    )
    parser.add_argument("--plots", action="store_true", help="generate figures")
    parser.add_argument(
        "--plot-modules",
        nargs="+",
        metavar="MODULE",
        help=(
            "generate module-detail figures only for selected modules; "
            "accepts space/comma-separated names, and 'pnc' expands to "
            "planning prediction control; implies --plots"
        ),
    )
    parser.add_argument("--debug", action="store_true", help="extra debug tables")
    parser.add_argument(
        "--hz",
        nargs="*",
        metavar="STAGE=HZ",
        help="override period from Hz, e.g. planning=10 control=100",
    )
    parser.add_argument(
        "--period-ms",
        nargs="*",
        metavar="STAGE=MS",
        help="override period in ms (wins over --hz), e.g. planning=100",
    )
    parser.add_argument(
        "--infer-periods",
        action="store_true",
        help="infer periods from observed trace intervals instead of configured defaults",
    )
    parser.add_argument(
        "--deadline-factor",
        type=float,
        default=1.0,
        help="deadline_ms = period_ms × factor (default 1.0 = one period budget)",
    )
    args = parser.parse_args()

    hz_ov = parse_hz_args(args.hz or [])
    period_ov = parse_period_ms_args(args.period_ms or [])
    plot_modules = parse_plot_modules(args.plot_modules)

    run_dir = resolve_trace_run_dir(args.run_dir)
    if not run_dir.is_dir():
        print(
            f"error: trace directory not found: {run_dir} "
            f"(expected {SCB_DATA_BASE}/<SESSION_ID>/trace)",
            file=sys.stderr,
        )
        return 1

    try:
        run_analysis(
            run_dir,
            skip_plots=not (args.plots or plot_modules),
            include_debug=args.debug,
            hz_overrides=hz_ov or None,
            period_overrides=period_ov or None,
            deadline_factor=args.deadline_factor,
            infer_periods=args.infer_periods,
            plot_modules=plot_modules,
        )
    except Exception as exc:
        traceback.print_exc()
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
