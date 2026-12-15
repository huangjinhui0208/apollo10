"""Message handoff — p99 primary; short labels; caveat as footnote."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.theme import (
    COLOR_HANDOFF,
    COLOR_MUTED,
    COLOR_PRIMARY,
    COLOR_SECONDARY,
    add_headline,
    apply_style,
    save_fig,
)

_EDGE_LABEL = {
    "perception_to_prediction": "Fusion →\nPrediction",
    "prediction_to_planning": "Prediction →\nPlanning",
    "planning_to_control": "Planning →\nControl",
}


def plot_message_handoff_stats(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
) -> Path | None:
    stats = artifact_or_csv(
        artifacts,
        "message_handoff_stats",
        analysis_dir / "latency" / "message_handoff_stats.csv",
    )
    if stats.empty:
        plot_skipped("07_message_handoff_stats", "empty")
        return None

    apply_style()
    stats = stats.copy()
    stats["p50_ms"] = numeric_col(stats, "p50_ms")
    stats["p99_ms"] = numeric_col(stats, "p99_ms")
    stats["count"] = numeric_col(stats, "count")
    stats = stats.sort_values("p99_ms", ascending=False)

    labels = [_EDGE_LABEL.get(e, e) for e in stats["edge_name"]]
    x = np.arange(len(stats))

    fig, ax = plt.subplots(figsize=(9, 5))
    ax.bar(x, stats["p50_ms"], width=0.5, color=COLOR_SECONDARY, alpha=0.6, label="p50")
    bars = ax.bar(
        x,
        stats["p99_ms"],
        width=0.5,
        color=COLOR_HANDOFF,
        alpha=0.9,
        label="p99 (headline)",
        edgecolor="white",
        linewidth=1,
    )
    for bar, p99, cnt in zip(bars, stats["p99_ms"], stats["count"]):
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            bar.get_height() + max(stats["p99_ms"]) * 0.02,
            f"{p99:.0f}ms\nn={int(cnt)}",
            ha="center",
            va="bottom",
            fontsize=10,
            fontweight="bold",
            color=COLOR_PRIMARY,
        )

    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=10)
    ax.set_ylabel("handoff latency (ms)")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(axis="y", alpha=0.35)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    fig.text(
        0.5,
        0.01,
        "Approximate: windowed nearest-successor on trace_id. Planning/Control use latest-input.",
        ha="center",
        fontsize=8,
        color=COLOR_MUTED,
    )
    add_headline(
        fig,
        "Cross-module handoff (use with care)",
        "High p99 often means async mismatch, not wire delay — verify traced sample",
    )
    return save_fig(fig, fig_dir / "07_message_handoff_stats.png")
