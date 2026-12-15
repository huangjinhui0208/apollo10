"""Generate summary.md — SOP report with pipeline/full E2E metrics."""

from __future__ import annotations

from pathlib import Path

import pandas as pd

from trace_analyzer.config import ANALYZER_VERSION, STARTUP_UNSTABLE_DURATION_S


def _gate(qt: pd.DataFrame | None) -> str:
    if qt is None or qt.empty:
        return "unknown"
    if (qt["status"] == "fail").any():
        return "fail"
    if (qt["status"] == "warn").any():
        return "warn"
    return "pass"


def write_summary(
    path: Path,
    events: pd.DataFrame,
    messages: pd.DataFrame,
    fusion: pd.DataFrame,
    artifacts: dict,
    figure_paths: list[Path] | None = None,
) -> None:
    qt = artifacts.get("quality_table")
    gate = _gate(qt)
    anchors = artifacts.get("trace_anchor")
    anchor_n = len(anchors) if anchors is not None else 0

    lines = [
        "# Perf Trace Analysis",
        "",
        f"Analyzer `{ANALYZER_VERSION}` | quality gate: **{gate}**",
        "",
        f"Raw: events={len(events)} message_context={len(messages)} "
        f"fusion_inputs={len(fusion)} trace_anchor={anchor_n}",
        f"Startup window: {STARTUP_UNSTABLE_DURATION_S}s (excluded from steady drop stats)",
        "",
    ]

    if qt is not None and not qt.empty:
        lines += ["## Quality", "", "| metric | value | status |", "|--------|-------|--------|"]
        for _, r in qt.iterrows():
            if r["metric_name"] == "missing_stage_topk":
                continue
            lines.append(f"| {r['metric_name']} | {r['metric_value']} | {r['status']} |")
        lines.append("")

    summ = artifacts.get("e2e_summary")
    if summ is not None and not summ.empty:
        for scope in ("all", "steady"):
            sub = summ[summ["scope"] == scope] if "scope" in summ.columns else summ
            if sub.empty:
                continue
            label = "E2E (all)" if scope == "all" else f"E2E (steady, >={STARTUP_UNSTABLE_DURATION_S}s)"
            lines += [f"## {label}", "", "| metric | count | p50 | p99 | max |", "|--------|-------|-----|-----|-----|"]
            for _, r in sub.iterrows():
                if str(r["metric"]) == "complete_path_ratio":
                    continue
                lines.append(
                    f"| {r['metric']} | {int(r['count'])} | {r['p50_ms']} | {r['p99_ms']} | {r['max_ms']} |"
                )
            lines.append("")

    drop_pos = artifacts.get("drop_position_summary")
    if drop_pos is not None and not drop_pos.empty:
        lines += ["## Drop distribution (steady)", "", "| stage | count | share |", "|-------|-------|-------|"]
        for _, r in drop_pos.iterrows():
            lines.append(f"| {r['break_stage']} | {r['drop_count']} | {r['share']} |")
        lines.append("")

    periods = artifacts.get("run_periods")
    if periods is not None and not periods.empty:
        lines += [
            "## Periods & deadlines",
            "",
            "| stage | period_ms | hz | deadline_ms | source |",
            "|-------|-----------|-----|-------------|--------|",
        ]
        for _, r in periods.iterrows():
            if r["stage"] in ("default", "planning_internal", "control_consume_or_reuse", "fusion_to_prediction"):
                lines.append(
                    f"| {r['stage']} | {r['period_ms']} | {r['hz']} | {r['deadline_ms']} | {r['source']} |"
                )
        lines.append("")

    deadline = artifacts.get("deadline_miss_summary")
    if deadline is not None and not deadline.empty:
        top = (
            deadline[deadline["phase_label"] == "callback_total"]
            .sort_values("miss_rate", ascending=False)
            .head(5)
        )
        if not top.empty:
            lines += [
                "## Deadline miss (callback_total phase)",
                "",
                "| module | period_ms | deadline_ms | miss_rate |",
                "|--------|-----------|-------------|-----------|",
            ]
            for _, r in top.iterrows():
                lines.append(
                    f"| {r['module']} | {r['period_ms']} | {r['deadline_ms']} | {r['miss_rate']} |"
                )
            lines.append("")

    osqp_summary = artifacts.get("planning_osqp_summary")
    osqp_metrics = artifacts.get("planning_osqp_metrics")
    if osqp_summary is not None and not osqp_summary.empty:
        lines += [
            "## Planning OSQP diagnostics",
            "",
            "| solver_kind | count | wall p50 | wall p99 | wall max | "
            "iterations p50 | iterations p99 | reported solve p99 |",
            "|-------------|-------|----------|----------|----------|"
            "----------------|----------------|--------------------|",
        ]
        for _, r in osqp_summary.iterrows():
            lines.append(
                f"| {r['solver_kind']} | {int(r['count'])} | "
                f"{r['solver_wall_p50_ms']} | {r['solver_wall_p99_ms']} | "
                f"{r['solver_wall_max_ms']} | {r['iterations_p50']} | "
                f"{r['iterations_p99']} | {r['reported_solve_p99_ms']} |"
            )
        lines.append("")
        if osqp_metrics is not None and not osqp_metrics.empty:
            complete_osqp_metrics = osqp_metrics[
                pd.to_numeric(
                    osqp_metrics["metrics_complete"], errors="coerce"
                ).fillna(0) == 1
            ]
            top = complete_osqp_metrics.sort_values(
                "solver_wall_ms", ascending=False
            ).head(5)
            lines += [
                "Slowest complete OSQP calls:",
                "",
                "| trace_id | call | kind | wall_ms | iterations | status | "
                "n | m | reported_solve_ms |",
                "|----------|------|------|---------|------------|--------|"
                "---|---|-------------------|",
            ]
            for _, r in top.iterrows():
                lines.append(
                    f"| {r['trace_id']} | {int(r['solve_call_idx'])} | "
                    f"{r['solver_kind']} | {r['solver_wall_ms']} | "
                    f"{int(r['iterations'])} | {r['status_name']} | "
                    f"{int(r['variables'])} | {int(r['constraints'])} | "
                    f"{r['reported_solve_ms']} |"
                )
            lines.append("")

    corr = artifacts.get("_timeline_correlations")
    if corr is not None and not corr.empty:
        lines += ["## Drop-latency correlation", ""]
        for _, r in corr.iterrows():
            lines.append(f"- {r['metric_a']} vs {r['metric_b']}: {r['correlation']}")
        lines.append("")

    lines += [
        "## Metric definitions",
        "",
        "```text",
        "reaction_pipeline_ms = first_control_consume_ns - preproc_enter_ns",
        "reaction_full_ms     = ingress_ms + reaction_pipeline_ms  (trace_anchor)",
        "data_age_ms          = ingress_ms + lifetime_pipeline_ms  (full data age)",
        "lifetime_pipeline_ms = last_control_output_ns - preproc_enter_ns",
        "lifetime_full_ms     = ingress_ms + lifetime_pipeline_ms",
        "to_fusion_*          = fusion_output_mono - preproc_enter_ns (+ ingress for full)",
        "module_rt_ms         = mono_ns(phase_end) - mono_ns(phase_start) only",
        "",
        "NOT module_rt: FRAME_STATISTICS cur_latency",
        "  = (wall_now - sensor/message timestamp) * 1e3",
        "  = sensor_data_age_at_stage_exit_ms (already cumulative)",
        "Do NOT sum cur_latency across MapROI/Ground/Det/... stages.",
        "```",
        "",
        "Tables under `tables/` + `quality/quality_table.csv`. Debug under `debug/` (--debug).",
        "",
    ]

    if figure_paths:
        lines.append("## Figures")
        for p in figure_paths:
            try:
                lines.append(f"- `{p.relative_to(path.parent)}`")
            except ValueError:
                lines.append(f"- `{p}`")

    path.write_text("\n".join(lines), encoding="utf-8")
