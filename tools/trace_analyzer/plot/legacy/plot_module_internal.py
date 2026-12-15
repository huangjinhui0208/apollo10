"""Module internal figures 06–11: trend scatter + percentile summary bars."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from trace_analyzer.plot.chart_utils import draw_percentile_hlines, quantiles
from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.theme import (
    COLOR_PRIMARY,
    COLOR_SECONDARY,
    add_headline,
    apply_style,
    module_color,
    save_fig,
    short_module,
)

_MODULE_CONFIG = {
    "prediction": {
        "trend_file": "06_prediction_internal_latency_trend.png",
        "summary_file": "09_prediction_internal_phase_summary.png",
        "title": "Prediction",
    },
    "planning": {
        "trend_file": "07_planning_internal_latency_trend.png",
        "summary_file": "10_planning_internal_phase_summary.png",
        "title": "Planning",
    },
    "control": {
        "trend_file": "08_control_internal_latency_trend.png",
        "summary_file": "11_control_internal_phase_summary.png",
        "title": "Control",
        "use_proc_id": True,
    },
}

_PHASE_COLORS = [
    "#4C72B0",
    "#55A868",
    "#C44E52",
    "#8172B2",
    "#CCB974",
    "#64B5CD",
]


def _module_detail(
    analysis_dir: Path, artifacts: dict | None, module: str
) -> pd.DataFrame:
    detail = artifact_or_csv(
        artifacts,
        "phase_latency_detail",
        analysis_dir / "latency" / "phase_latency_detail.csv",
    )
    if detail.empty:
        return detail
    return detail[detail["module"] == module].copy()


def _module_stats(
    analysis_dir: Path, artifacts: dict | None, module: str
) -> pd.DataFrame:
    stats = artifact_or_csv(
        artifacts,
        "phase_latency_stats",
        analysis_dir / "latency" / "phase_latency_stats.csv",
    )
    if stats.empty:
        return stats
    return stats[stats["module"] == module].copy()


def plot_module_internal_trend(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
    module: str,
) -> Path | None:
    cfg = _MODULE_CONFIG[module]
    detail = _module_detail(analysis_dir, artifacts, module)
    if detail.empty:
        plot_skipped(cfg["trend_file"], f"no {module} phase detail")
        return None

    apply_style()
    detail = detail.copy()
    detail["latency_ms"] = numeric_col(detail, "latency_ms")
    use_proc = cfg.get("use_proc_id", False)

    if use_proc and "join_key" in detail.columns:
        # Control: join_key is proc_id — sort by mono_ns_start
        detail["x"] = pd.to_numeric(detail.get("mono_ns_start", 0), errors="coerce")
        detail = detail.sort_values("x").reset_index(drop=True)
        detail["trace_idx"] = range(len(detail))
        x_col = "trace_idx"
        x_label = "cycle index (proc_id order)"
    else:
        e2e = artifact_or_csv(
            artifacts,
            "e2e_trace_detail",
            analysis_dir / "trace" / "e2e_trace_detail.csv",
        )
        if not e2e.empty:
            order = e2e.sort_values("perception_out_ns")["trace_id"].astype(str).tolist()
            rank = {t: i for i, t in enumerate(order)}
            detail["trace_idx"] = detail["join_key"].astype(str).map(rank)
            detail = detail.dropna(subset=["trace_idx"])
        else:
            detail["trace_idx"] = range(len(detail))
        detail = detail.sort_values("trace_idx")
        x_col = "trace_idx"
        x_label = "trace index (E2E sample order)"

    phases = sorted(detail["phase_pair"].unique())
    fig, ax = plt.subplots(figsize=(12, 4.5))

    for i, phase in enumerate(phases):
        sub = detail[detail["phase_pair"] == phase]
        color = _PHASE_COLORS[i % len(_PHASE_COLORS)]
        ax.scatter(
            sub[x_col],
            sub["latency_ms"],
            s=12 if len(sub) > 200 else 20,
            alpha=0.55,
            color=color,
            label=phase.replace("->", "→"),
            linewidths=0,
        )
        if len(sub) >= 8:
            sub = sub.sort_values(x_col)
            win = max(3, len(sub) // 40)
            trend = sub["latency_ms"].rolling(win, center=True, min_periods=1).mean()
            ax.plot(sub[x_col], trend, color=color, linewidth=1.2, alpha=0.9)

    # Headline phase p99 reference
    main = detail[detail["phase_pair"] == "proc_enter->output_pub"]
    if not main.empty:
        draw_percentile_hlines(ax, main["latency_ms"], xlim_right=float(detail[x_col].max()))

    ax.set_xlabel(x_label)
    ax.set_ylabel("latency (ms)")
    ax.set_title(f"{cfg['title']} internal phases (scatter + rolling mean)")
    ax.grid(axis="y", alpha=0.3)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    if len(phases) <= 4:
        ax.legend(loc="upper right", fontsize=7, ncol=2, framealpha=0.9)
    add_headline(
        fig,
        f"{cfg['title']} internal latency trend",
        "Dots = per-cycle/trace · line = rolling mean · dashed = proc_enter→output_pub percentiles",
    )
    return save_fig(fig, fig_dir / cfg["trend_file"])


def plot_module_phase_summary(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
    module: str,
) -> Path | None:
    cfg = _MODULE_CONFIG[module]
    stats = _module_stats(analysis_dir, artifacts, module)
    if stats.empty:
        plot_skipped(cfg["summary_file"], f"no {module} stats")
        return None

    apply_style()
    stats = stats.copy()
    for c in ("p50_ms", "p90_ms", "p99_ms", "count"):
        stats[c] = numeric_col(stats, c)
    stats = stats.sort_values("p99_ms", ascending=True)
    n_total = int(stats["count"].max()) if not stats.empty else 0

    fig, ax = plt.subplots(figsize=(9, max(3, 0.45 * len(stats) + 1.5)))
    y = np.arange(len(stats))
    h = 0.22
    colors = [COLOR_SECONDARY, "#888888", COLOR_PRIMARY]

    for i, (col, color, lab) in enumerate(
        zip(("p50_ms", "p90_ms", "p99_ms"), colors, ("p50", "p90", "p99"))
    ):
        offset = (i - 1) * h
        vals = stats[col]
        bars = ax.barh(y + offset, vals, height=h, color=color, alpha=0.9)
        for bar, v in zip(bars, vals):
            if v < 0.15:
                continue
            ax.text(
                bar.get_width() + 0.2,
                bar.get_y() + bar.get_height() / 2,
                f"{v:.1f}",
                va="center",
                fontsize=7,
                color=color,
            )

    labels = [p.replace("->", "→") for p in stats["phase_pair"]]
    ax.set_yticks(y)
    ax.set_yticklabels(labels, fontsize=9)
    ax.set_xlabel("latency (ms)")
    ax.set_title(
        f"{short_module(module)} phase percentiles (n≤{n_total})",
        color=module_color(module),
    )
    ax.grid(axis="x", alpha=0.3)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    add_headline(
        fig,
        f"{cfg['title']} phase summary",
        "Gray/dark = p50/p90/p99 per phase pair · mono_ns−mono_ns",
    )
    return save_fig(fig, fig_dir / cfg["summary_file"])
