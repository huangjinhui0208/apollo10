"""Per-module figures: cost_<label>.png per phase pair + jitter."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from trace_analyzer.analysis.module_phase import modules_with_events
from trace_analyzer.config import PHASE_PAIRS, SCHED_PHASE
from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.style import (
    add_percentile_lines,
    apply_style,
    draw_latency_scatter_single_phase,
    module_color,
    save_fig,
    write_stats_box,
)


def _mod_dir_name(module: str) -> str:
    return module.replace(".", "_")


def _filter_plot_modules(
    modules: list[str], selected_modules: set[str] | None
) -> list[str]:
    if selected_modules is None:
        return modules
    return [module for module in modules if module in selected_modules]


def plot_module_figures(
    analysis_dir: Path,
    artifacts: dict | None,
    modules_root: Path,
    events: pd.DataFrame | None = None,
    selected_modules: set[str] | None = None,
) -> list[Path]:
    paths: list[Path] = []
    detail = artifact_or_csv(
        artifacts, "module_phase_table", analysis_dir / "tables" / "module_phase_table.csv"
    )
    if detail.empty:
        detail = artifact_or_csv(
            artifacts,
            "module_phase_detail",
            analysis_dir / "tables" / "module_phase_detail.csv",
        )
    if not detail.empty and "t_rel_s" not in detail.columns and "enter_ns" in detail.columns:
        t0 = detail.groupby("module")["enter_ns"].transform("min")
        detail = detail.copy()
        detail["t_rel_s"] = (pd.to_numeric(detail["enter_ns"], errors="coerce") - t0) / 1e9
        detail["latency_ms"] = pd.to_numeric(detail["latency_ms"], errors="coerce")
        if "traced" not in detail.columns and "has_trace_id" in detail.columns:
            detail["traced"] = detail["has_trace_id"].astype(str).isin(("1", "True", "true"))
    stats = artifact_or_csv(
        artifacts, "module_phase_stats", analysis_dir / "tables" / "module_phase_stats.csv"
    )
    if events is None and artifacts and "events" in artifacts:
        events = artifacts["events"]
    if events is None:
        events = pd.DataFrame()

    modules = modules_with_events(events) if not events.empty else []
    if not modules and not detail.empty:
        modules = sorted(detail["module"].unique())
    modules = _filter_plot_modules(modules, selected_modules)

    detail_groups = (
        {str(module): group for module, group in detail.groupby("module", sort=False)}
        if not detail.empty
        else {}
    )
    stats_groups = (
        {str(module): group for module, group in stats.groupby("module", sort=False)}
        if not stats.empty
        else {}
    )
    event_groups = (
        {str(module): group for module, group in events.groupby("module", sort=False)}
        if not events.empty
        else {}
    )

    for module in modules:
        mod_detail = detail_groups.get(module, pd.DataFrame())
        mod_stats = stats_groups.get(module, pd.DataFrame())
        mod_events = event_groups.get(module, pd.DataFrame())
        if mod_detail.empty and mod_stats.empty:
            continue

        out_dir = modules_root / _mod_dir_name(module)
        detail_dir = out_dir / "detail"
        detail_dir.mkdir(parents=True, exist_ok=True)

        pairs = PHASE_PAIRS.get(module, [])
        phase_groups = (
            {
                str(label): group
                for label, group in mod_detail.groupby("phase_label", sort=False)
            }
            if not mod_detail.empty
            else {}
        )
        for enter_ph, exit_ph, label in pairs:
            sub = phase_groups.get(label, pd.DataFrame())
            if sub.empty or len(sub) < 2:
                continue
            try:
                p = _plot_cost_detail(
                    module, sub, enter_ph, exit_ph, label, detail_dir
                )
                if p:
                    paths.append(p)
            except Exception as exc:
                plot_skipped(f"{module}/cost_{label}", str(exc))

        try:
            p = _plot_jitter(module, mod_events, out_dir)
            if p:
                paths.append(p)
        except Exception as exc:
            plot_skipped(f"{module}/jitter", str(exc))

    return paths


def _plot_cost_detail(
    module: str,
    sub: pd.DataFrame,
    enter_ph: str,
    exit_ph: str,
    label: str,
    detail_dir: Path,
) -> Path | None:
    sub = sub.copy()
    sub["latency_ms"] = numeric_col(sub, "latency_ms")
    sub["t_rel_s"] = numeric_col(sub, "t_rel_s")
    if "traced" in sub.columns:
        traced = sub["traced"].astype(str).isin(("True", "true", "1")) | sub["traced"].astype(bool)
    else:
        traced = pd.Series(False, index=sub.index)

    t_s = sub["t_rel_s"].values
    lat = sub["latency_ms"].values
    tr = traced.values

    apply_style()
    fig, ax = plt.subplots(figsize=(12, 4.5))
    color = module_color(module)
    title = f"{module}  [{label}]  ({enter_ph} → {exit_ph})"
    qs = draw_latency_scatter_single_phase(
        ax, t_s, lat, tr, color=color, title=title, xlabel="Time (s)"
    )
    qs["max"] = float(np.max(lat)) if len(lat) else float("nan")
    extra = "all valid pairs"
    if tr.any():
        extra += "  ·  dark edge = traced sample"
    write_stats_box(
        fig,
        len(sub),
        qs,
        traced_n=int(traced.sum()),
        extra_note=extra,
    )
    return save_fig(fig, detail_dir / f"cost_{label}.png")


def _plot_jitter(module: str, events: pd.DataFrame, out_dir: Path) -> Path | None:
    sched_phase = SCHED_PHASE.get(module, "proc_enter")
    if events.empty:
        return None
    sched = events[events["phase"] == sched_phase].sort_values("mono_ns")
    if len(sched) < 3:
        return None

    mono = pd.to_numeric(sched["mono_ns"], errors="coerce").values
    intervals_ns = np.diff(mono)
    intervals_ns = intervals_ns[intervals_ns > 0]
    if len(intervals_ns) < 2:
        return None

    med_ns = float(np.median(intervals_ns))
    intervals_ns = intervals_ns[intervals_ns < med_ns * 50]
    intervals_ms = intervals_ns / 1e6
    baseline_ms = float(np.median(intervals_ms))
    jitter_ms = intervals_ms - baseline_ms
    jitter_ms = jitter_ms[np.abs(jitter_ms) < baseline_ms * 10]
    if len(jitter_ms) < 2:
        return None

    t_sched = (mono[1 : len(jitter_ms) + 1] - mono[0]) / 1e9
    color = module_color(module)

    apply_style()
    fig, ax = plt.subplots(figsize=(10, 4))
    n_iv = min(len(t_sched), len(intervals_ms))
    ax.scatter(t_sched[:n_iv], intervals_ms[:n_iv], s=8, alpha=0.45, color=color, rasterized=True)
    qs = add_percentile_lines(
        ax, intervals_ms, x_right=float(np.max(t_sched[:n_iv])), unit="ms"
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Interval (ms)")
    ax.set_title(
        f"{module} schedule interval ({sched_phase}, median={baseline_ms:.1f}ms)",
        loc="left",
    )
    write_stats_box(
        fig,
        len(intervals_ms),
        qs,
        extra_note=f"median interval = {baseline_ms:.1f} ms",
    )
    apply_style(ax)
    return save_fig(fig, out_dir / "jitter.png")
