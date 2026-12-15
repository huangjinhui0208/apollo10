"""Phase latency — bottleneck-first layout."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.theme import (
    BOTTLENECK_THRESHOLD_MS,
    COLOR_PRIMARY,
    COLOR_SECONDARY,
    add_headline,
    apply_style,
    module_color,
    save_fig,
    short_module,
)


def plot_phase_latency_overview(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
) -> Path | None:
    """Top-N phases by p99 — p99 bar primary, p50 whisper."""
    stats = artifact_or_csv(
        artifacts,
        "phase_latency_stats",
        analysis_dir / "latency" / "phase_latency_stats.csv",
    )
    if stats.empty:
        plot_skipped("01_phase_latency_overview", "empty")
        return None

    apply_style()
    stats = stats.copy()
    stats["p50_ms"] = numeric_col(stats, "p50_ms")
    stats["p99_ms"] = numeric_col(stats, "p99_ms")
    stats["short"] = stats["module"].map(short_module) + " · " + stats["phase_pair"].str.replace(
        "->", "→"
    )
    top = stats.nlargest(12, "p99_ms").sort_values("p99_ms", ascending=True)

    fig, ax = plt.subplots(figsize=(11, 6))
    y = np.arange(len(top))
    colors = [module_color(m) for m in top["module"]]

    # p50 ghost
    ax.barh(y, top["p50_ms"], height=0.35, color=COLOR_SECONDARY, alpha=0.55, label="p50")
    # p99 primary
    bars = ax.barh(
        y,
        top["p99_ms"],
        height=0.55,
        color=colors,
        edgecolor="white",
        linewidth=1.2,
        label="p99",
        zorder=3,
    )
    for i, (bar, p99) in enumerate(zip(bars, top["p99_ms"])):
        weight = "bold" if p99 >= BOTTLENECK_THRESHOLD_MS else "normal"
        ax.text(
            p99 + 0.5,
            bar.get_y() + bar.get_height() / 2,
            f"{p99:.1f}",
            va="center",
            fontsize=9,
            fontweight=weight,
            color=COLOR_PRIMARY,
        )

    ax.set_yticks(y)
    ax.set_yticklabels(top["short"], fontsize=9)
    ax.set_xlabel("latency (ms)")
    ax.axvline(BOTTLENECK_THRESHOLD_MS, color="#AAAAAA", linestyle=":", linewidth=1, alpha=0.8)
    ax.legend(loc="lower right", fontsize=9, framealpha=0.95)
    ax.grid(axis="x", alpha=0.35)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    add_headline(
        fig,
        "Top phases by p99 (module internal)",
        "Gray = p50 context · Color = module · Dotted line = 10ms reference",
    )
    return save_fig(fig, fig_dir / "01_phase_latency_overview.png")


def plot_phase_latency_boxplots(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
) -> list[Path]:
    """Secondary detail: one combined faceted figure instead of many files."""
    detail = artifact_or_csv(
        artifacts,
        "phase_latency_detail",
        analysis_dir / "latency" / "phase_latency_detail.csv",
    )
    if detail.empty:
        return []

    apply_style()
    detail = detail.copy()
    detail["latency_ms"] = numeric_col(detail, "latency_ms")
    modules = [m for m in ("planning", "prediction", "control") if m in detail["module"].values]
    if not modules:
        modules = sorted(detail["module"].unique())[:3]

    fig, axes = plt.subplots(1, len(modules), figsize=(4 * len(modules), 4), sharey=True)
    if len(modules) == 1:
        axes = [axes]

    for ax, module in zip(axes, modules):
        mod = detail[detail["module"] == module]
        pairs = mod.groupby("phase_pair")["latency_ms"].apply(list)
        if pairs.empty:
            ax.set_visible(False)
            continue
        labels = [p.replace("->", "\n") for p in pairs.index]
        data = list(pairs.values)
        bp = ax.boxplot(
            data,
            labels=labels,
            showfliers=False,
            patch_artist=True,
            medianprops=dict(color="white", linewidth=2),
        )
        for patch in bp["boxes"]:
            patch.set_facecolor(module_color(module))
            patch.set_alpha(0.75)
        ax.set_title(short_module(module), fontsize=11, color=module_color(module))
        ax.tick_params(axis="x", labelsize=7)
        ax.grid(axis="y", alpha=0.35)

    axes[0].set_ylabel("latency (ms)")
    add_headline(fig, "Phase distributions by module", "Secondary detail — compare spread, not E2E")
    return [save_fig(fig, fig_dir / "02_phase_latency_by_module.png")]
