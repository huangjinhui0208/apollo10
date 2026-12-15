"""Trace coverage — E2E modules only; trace ratio is primary metric."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.theme import (
    COLOR_MUTED,
    COLOR_PRIMARY,
    COLOR_SECONDARY,
    add_headline,
    apply_style,
    module_color,
    save_fig,
    short_module,
)

_E2E_MODULES = (
    "perception.multi_sensor_fusion",
    "prediction",
    "planning",
    "control",
)


def plot_trace_coverage(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
) -> Path | None:
    cov = artifact_or_csv(
        artifacts,
        "trace_coverage",
        analysis_dir / "quality" / "trace_coverage.csv",
    )
    if cov.empty:
        plot_skipped("08_trace_coverage", "empty")
        return None

    apply_style()
    cov = cov.copy()
    cov = cov[cov["module"].isin(_E2E_MODULES)]
    if cov.empty:
        plot_skipped("08_trace_coverage", "no E2E modules")
        return None

    cov["trace_pct"] = numeric_col(cov, "trace_nonzero_ratio") * 100
    cov["data_pct"] = numeric_col(cov, "data_ts_nonzero_ratio") * 100
    cov["label"] = cov["module"].map(short_module) + " " + cov["edge"]
    cov = cov.sort_values(["module", "edge"])

    fig, ax = plt.subplots(figsize=(9, max(3.5, 0.45 * len(cov))))
    y = np.arange(len(cov))
    colors = [module_color(m) for m in cov["module"]]

    ax.barh(y, cov["trace_pct"], height=0.5, color=colors, alpha=0.9, label="trace≠0 %")
    ax.barh(
        y,
        cov["data_pct"],
        height=0.2,
        color=COLOR_SECONDARY,
        alpha=0.8,
        label="data_ts≠0 %",
    )

    for i, (tp, dp) in enumerate(zip(cov["trace_pct"], cov["data_pct"])):
        if tp < 20:
            ax.text(tp + 1, i, f" {tp:.0f}% traced", fontsize=8, color="#C0392B", va="center")

    ax.set_yticks(y)
    ax.set_yticklabels(cov["label"], fontsize=9)
    ax.set_xlabel("coverage (%)")
    ax.set_xlim(0, 105)
    ax.axvline(80, color=COLOR_MUTED, linestyle=":", linewidth=1)
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(axis="x", alpha=0.3)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    add_headline(
        fig,
        "Trace propagation health (E2E modules)",
        "Red callout = low traced ratio · Dotted = 80% target",
    )
    return save_fig(fig, fig_dir / "08_trace_coverage.png")
