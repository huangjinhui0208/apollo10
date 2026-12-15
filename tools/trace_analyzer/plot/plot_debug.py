"""Debug figures under figures/debug/."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.style import (
    apply_style,
    handoff_color,
    maybe_legend,
    module_color,
    save_fig,
)


def plot_debug_figures(
    analysis_dir: Path, artifacts: dict | None, debug_dir: Path
) -> list[Path]:
    paths: list[Path] = []
    debug_dir.mkdir(parents=True, exist_ok=True)

    for fn, plotter in [
        ("trace_data_coverage", _plot_coverage),
        ("message_handoff_latency", _plot_handoff),
        ("fusion_bridge_quality", _plot_fusion_quality),
        ("incomplete_path_scatter", _plot_incomplete_paths),
    ]:
        try:
            p = plotter(analysis_dir, artifacts, debug_dir)
            if p:
                paths.append(p)
        except Exception as exc:
            plot_skipped(fn, str(exc))

    return paths


def _plot_coverage(analysis_dir: Path, artifacts: dict | None, debug_dir: Path):
    cov = artifact_or_csv(
        artifacts, "trace_coverage", analysis_dir / "quality" / "trace_coverage.csv"
    )
    if cov.empty:
        return None
    apply_style()
    cov = cov.copy()
    cov["trace_pct"] = numeric_col(cov, "trace_nonzero_ratio") * 100
    cov["label"] = cov["module"] + " " + cov["edge"]
    cov = cov.sort_values("trace_pct")

    fig, ax = plt.subplots(figsize=(9, max(3, 0.4 * len(cov))))
    y = np.arange(len(cov))
    colors = [module_color(str(m)) for m in cov["module"]]
    ax.barh(y, cov["trace_pct"], color=colors, height=0.5)
    for i, tp in enumerate(cov["trace_pct"]):
        if tp < 30:
            ax.text(tp + 1, i, f" {tp:.0f}%", fontsize=7, va="center", color="#C62828")
    ax.set_yticks(y)
    ax.set_yticklabels(cov["label"], fontsize=8)
    ax.set_xlabel("trace_id≠0 (%)")
    ax.set_xlim(0, 105)
    ax.set_title("Trace data coverage")
    apply_style(ax)
    return save_fig(fig, debug_dir / "trace_data_coverage.png")


def _plot_handoff(analysis_dir: Path, artifacts: dict | None, debug_dir: Path):
    stats = artifact_or_csv(
        artifacts,
        "message_handoff_stats",
        analysis_dir / "latency" / "message_handoff_stats.csv",
    )
    if stats.empty:
        return None
    apply_style()
    stats = stats.copy()
    stats["p99_ms"] = numeric_col(stats, "p99_ms")
    stats = stats.sort_values("p99_ms", ascending=True)
    fig, ax = plt.subplots(figsize=(8, 4))
    y = np.arange(len(stats))
    ax.barh(y, stats["p99_ms"], color=handoff_color(), height=0.5)
    for yi, p99 in zip(y, stats["p99_ms"]):
        ax.text(p99 + 0.5, yi, f"{p99:.0f}ms", va="center", fontsize=9)
    ax.set_yticks(y)
    ax.set_yticklabels(stats["edge_name"], fontsize=9)
    ax.set_xlabel("p99 handoff ms (approx)")
    ax.set_title("Message handoff latency")
    apply_style(ax)
    return save_fig(fig, debug_dir / "message_handoff_latency.png")


def _plot_fusion_quality(analysis_dir: Path, artifacts: dict | None, debug_dir: Path):
    fq = artifact_or_csv(
        artifacts,
        "fusion_bridge_quality",
        analysis_dir / "trace" / "fusion_bridge_quality.csv",
    )
    if fq.empty:
        return None
    apply_style()
    fq = fq.copy()
    fq["value"] = numeric_col(fq, "value")
    fig, ax = plt.subplots(figsize=(8, max(3, 0.35 * len(fq))))
    y = np.arange(len(fq))
    ax.barh(y, fq["value"], color=module_color("fusion"), height=0.5)
    for yi, val, metric in zip(y, fq["value"], fq["metric"]):
        ax.text(val + 0.01, yi, f" {val:.3f}", va="center", fontsize=7)
    ax.set_yticks(y)
    ax.set_yticklabels(fq["metric"], fontsize=7)
    ax.set_xlabel("value")
    ax.set_title("Fusion bridge quality")
    apply_style(ax)
    return save_fig(fig, debug_dir / "fusion_bridge_quality.png")


def _plot_incomplete_paths(analysis_dir: Path, artifacts: dict | None, debug_dir: Path):
    frame = artifact_or_csv(
        artifacts,
        "e2e_frame_table",
        analysis_dir / "tables" / "e2e_frame_table.csv",
    )
    sensor = frame
    public = frame.drop_duplicates(subset=["fusion_trace_id"], keep="first") if not frame.empty else frame
    if not frame.empty:
        sensor = sensor.copy()
        public = public.copy()
        sensor["e2e_total_ms"] = numeric_col(sensor, "data_lifetime_ms")
        public["e2e_total_ms"] = numeric_col(public, "data_lifetime_ms")
        sensor["sample_idx"] = range(len(sensor))
        public["sample_idx"] = range(len(public))
    if sensor.empty and public.empty:
        return None

    apply_style()
    fig, ax = plt.subplots(figsize=(10, 4.5))

    for label, df, color in (
        ("sensor E2E", sensor, module_color("lidar")),
        ("public E2E", public, module_color("fusion")),
    ):
        if df.empty or "complete_path" not in df.columns:
            continue
        inc = df[~df["complete_path"].astype(str).isin(("1", "True", "true"))].copy()
        if inc.empty:
            continue
        inc["e2e_total_ms"] = numeric_col(inc, "e2e_total_ms")
        inc["sample_idx"] = numeric_col(inc, "sample_idx")
        ax.scatter(
            inc["sample_idx"],
            inc["e2e_total_ms"],
            s=50,
            facecolors="none",
            edgecolors=color,
            linewidths=1.2,
            label=f"{label} incomplete (n={len(inc)})",
        )

    handles, labs = ax.get_legend_handles_labels()
    if len(labs) > 0:
        ax.legend(fontsize=8, loc="best", framealpha=0.9)

    ax.set_xlabel("sample_idx")
    ax.set_ylabel("e2e_total_ms")
    ax.set_title("Incomplete E2E paths (debug only)")
    apply_style(ax)
    return save_fig(fig, debug_dir / "incomplete_path_scatter.png")
