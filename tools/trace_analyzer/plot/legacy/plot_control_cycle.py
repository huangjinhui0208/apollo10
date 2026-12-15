"""Control cycle — emphasize distribution; timeline as secondary."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.theme import (
    COLOR_PRIMARY,
    COLOR_SECONDARY,
    add_headline,
    apply_style,
    module_color,
    save_fig,
    style_percentile_bands,
)


def plot_control_cycle_timeline(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
) -> Path | None:
    """Downsampled timeline — p99 band, not every point."""
    ctrl = artifact_or_csv(
        artifacts,
        "control_cycle_detail",
        analysis_dir / "latency" / "control_cycle_detail.csv",
    )
    if ctrl.empty or len(ctrl) < 10:
        plot_skipped("05_control_cycle_timeline", "too few cycles")
        return None

    apply_style()
    ctrl = ctrl.copy()
    ctrl["total_ms"] = numeric_col(ctrl, "total_ms")
    ctrl = ctrl.sort_values("proc_id")

    # Downsample for readability
    n = len(ctrl)
    step = max(1, n // 800)
    sample = ctrl.iloc[::step]
    x = np.arange(len(sample))

    fig, ax = plt.subplots(figsize=(12, 3.5))
    ax.fill_between(x, 0, sample["total_ms"], color=module_color("control"), alpha=0.25)
    ax.plot(
        x,
        sample["total_ms"],
        color=module_color("control"),
        linewidth=0.4,
        alpha=0.7,
    )
    style_percentile_bands(ax, ctrl["total_ms"], show_p50=True)
    p99 = float(ctrl["total_ms"].quantile(0.99))
    ax.text(
        0.99,
        0.95,
        f"p99={p99:.2f}ms  (n={n:,}, showing 1/{step})",
        transform=ax.transAxes,
        ha="right",
        va="top",
        fontsize=9,
        bbox=dict(facecolor="white", alpha=0.8, edgecolor="none"),
    )
    ax.set_xlabel("cycle index (downsampled)")
    ax.set_ylabel("total_ms")
    ax.set_title("Control stability over time", fontsize=12)
    ax.grid(alpha=0.3)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    add_headline(fig, "Control cycle timeline", "Secondary — look for spikes vs steady band")
    return save_fig(fig, fig_dir / "05_control_cycle_timeline.png")


def plot_control_cycle_distribution(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
) -> Path | None:
    """Primary control figure: total_ms distribution with percentile callouts."""
    ctrl = artifact_or_csv(
        artifacts,
        "control_cycle_detail",
        analysis_dir / "latency" / "control_cycle_detail.csv",
    )
    if ctrl.empty:
        plot_skipped("06_control_cycle_distribution", "empty")
        return None

    apply_style()
    total = numeric_col(ctrl, "total_ms").dropna()
    if total.empty:
        return None

    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.hist(
        total,
        bins=40,
        color=module_color("control"),
        alpha=0.85,
        edgecolor="white",
        linewidth=0.3,
    )

    p50, p90, p99 = total.quantile(0.5), total.quantile(0.9), total.quantile(0.99)
    for val, label, color, lw in [
        (p50, "p50", COLOR_SECONDARY, 1),
        (p90, "p90", COLOR_PRIMARY, 1),
        (p99, "p99", module_color("control"), 2),
    ]:
        ax.axvline(val, color=color, linewidth=lw, linestyle="-" if label == "p99" else "--")
        ax.text(
            val,
            ax.get_ylim()[1] * 0.92,
            f" {label}\n {val:.2f}ms",
            fontsize=9,
            fontweight="bold" if label == "p99" else "normal",
            color=color,
            ha="left",
        )

    ax.set_xlabel("control cycle total (ms)")
    ax.set_ylabel("count")
    ax.set_title(f"Control is tight: most cycles ≈ {p50:.1f}ms", fontsize=12)
    ax.grid(axis="y", alpha=0.3)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    add_headline(
        fig,
        "Control cycle distribution (trusted)",
        f"n={len(total):,} · proc_id keyed · Bold line = p99",
    )
    return save_fig(fig, fig_dir / "06_control_cycle_distribution.png")
