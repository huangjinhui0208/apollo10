"""E2E figures 01–05 from e2e_trace_detail.csv."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from trace_analyzer.plot.chart_utils import (
    draw_percentile_hlines,
    pick_e2e_samples,
    quantiles,
    stacked_percentile_bars,
)
from trace_analyzer.plot.common import (
    artifact_or_csv,
    numeric_col,
    plot_skipped,
    short_trace_label,
)
from trace_analyzer.plot.theme import (
    COLOR_HANDOFF,
    add_headline,
    apply_style,
    module_color,
    save_fig,
)

_COMPOSITION_SEGMENTS = [
    ("perception_to_prediction_ms", COLOR_HANDOFF, "Fusion→Pred"),
    ("prediction_internal_ms", module_color("prediction"), "Prediction"),
    ("prediction_to_planning_ms", COLOR_HANDOFF, "Pred→Plan"),
    ("planning_internal_ms", module_color("planning"), "Planning"),
    ("planning_to_control_ms", COLOR_HANDOFF, "Plan→Ctrl"),
    ("control_internal_ms", module_color("control"), "Control"),
]

def _load_e2e(analysis_dir: Path, artifacts: dict | None) -> pd.DataFrame:
    return artifact_or_csv(
        artifacts,
        "e2e_trace_detail",
        analysis_dir / "trace" / "e2e_trace_detail.csv",
    )


def plot_e2e_total_scatter(
    analysis_dir: Path, fig_dir: Path, artifacts: dict | None
) -> Path | None:
    df = _load_e2e(analysis_dir, artifacts)
    if df.empty:
        plot_skipped("01_e2e_total_latency_scatter", "no e2e_trace_detail")
        return None

    apply_style()
    df = df.copy()
    df["e2e_total_ms"] = numeric_col(df, "e2e_total_ms")
    df["sample_idx"] = numeric_col(df, "sample_idx")
    complete = df[df["complete_path"].astype(str).isin(("1", "True", "true"))]

    fig, ax = plt.subplots(figsize=(12, 4.5))
    ax.scatter(
        complete["sample_idx"],
        complete["e2e_total_ms"],
        s=28,
        c=module_color("planning"),
        alpha=0.75,
        edgecolors="white",
        linewidths=0.4,
        zorder=3,
    )
    incomplete = df[~df.index.isin(complete.index)]
    if not incomplete.empty:
        ax.scatter(
            incomplete["sample_idx"],
            incomplete["e2e_total_ms"],
            s=40,
            facecolors="none",
            edgecolors=COLOR_HANDOFF,
            linewidths=1.2,
            marker="^",
            label="incomplete path",
            zorder=4,
        )

    qs = quantiles(df["e2e_total_ms"])
    for key, ls, color in [
        ("p50", "--", "#AAAAAA"),
        ("p90", "-.", "#888888"),
        ("p99", "-", "#2C3E50"),
    ]:
        v = qs[key]
        if pd.isna(v):
            continue
        ax.axhline(v, linestyle=ls, color=color, linewidth=1.4 if key == "p99" else 1)
        ax.text(
            len(df) - 0.5,
            v,
            f" {key}={v:.1f}ms",
            fontsize=9,
            va="bottom",
            ha="right",
            color=color,
            fontweight="bold" if key == "p99" else "normal",
        )

    ax.set_xlabel("sample_idx (sorted by fusion output time)")
    ax.set_ylabel("e2e_total_ms")
    ax.set_title(f"E2E total latency per trace (n={len(df)}, complete={len(complete)})")
    ax.grid(axis="y", alpha=0.35)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    add_headline(fig, "E2E total latency scatter", "△ = incomplete path · horizontal = p50/p90/p99")
    return save_fig(fig, fig_dir / "01_e2e_total_latency_scatter.png")


def plot_e2e_latency_composition(
    analysis_dir: Path, fig_dir: Path, artifacts: dict | None
) -> Path | None:
    df = _load_e2e(analysis_dir, artifacts)
    if df.empty:
        plot_skipped("02_e2e_latency_composition", "no e2e_trace_detail")
        return None

    apply_style()
    fig, ax = plt.subplots(figsize=(8, 5))
    stacked_percentile_bars(ax, _COMPOSITION_SEGMENTS, df)
    ax.set_title("E2E latency composition (percentiles across traces)")
    ax.grid(axis="y", alpha=0.3)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    add_headline(
        fig,
        "E2E composition — p50 / p90 / p99 stacked",
        "Segment labels = ms at each percentile",
    )
    return save_fig(fig, fig_dir / "02_e2e_latency_composition.png")


def _gantt_bars(row: pd.Series) -> list[tuple[str, float, float, str, str]]:
    """(y_label, left_ms, width_ms, kind, module_for_color)."""
    def v(col: str) -> float:
        x = float(row.get(col, float("nan")))
        return x if pd.notna(x) and x > 0 else 0.0

    p2p, pred, p2plan = v("perception_to_prediction_ms"), v("prediction_internal_ms"), v(
        "prediction_to_planning_ms"
    )
    plan, p2c, ctrl = v("planning_internal_ms"), v("planning_to_control_ms"), v(
        "control_internal_ms"
    )
    t = 0.0
    bars: list[tuple[str, float, float, str, str]] = []
    if p2p:
        bars.append(("Perception", t, p2p, "handoff", ""))
        t += p2p
    if pred:
        bars.append(("Prediction", t, pred, "compute", "prediction"))
        t += pred
    if p2plan:
        bars.append(("Prediction", t, p2plan, "handoff", ""))
        t += p2plan
    if plan:
        bars.append(("Planning", t, plan, "compute", "planning"))
        t += plan
    if p2c:
        bars.append(("Planning", t, p2c, "handoff", ""))
        t += p2c
    if ctrl:
        bars.append(("Control", t, ctrl, "compute", "control"))
        t += ctrl
    return bars


def plot_e2e_waterfall_individual(
    analysis_dir: Path, fig_dir: Path, artifacts: dict | None
) -> list[Path]:
    df = _load_e2e(analysis_dir, artifacts)
    if df.empty:
        plot_skipped("03-05_e2e_waterfall", "no e2e_trace_detail")
        return []

    apply_style()
    picks = pick_e2e_samples(df)
    name_map = {"normal": "03", "slow": "04", "worst": "05"}
    paths: list[Path] = []

    y_labels = ["Perception", "Prediction", "Planning", "Control"]
    y_pos = {lab: i for i, lab in enumerate(y_labels)}

    for label, row in picks:
        bars = _gantt_bars(row)
        fig, ax = plt.subplots(figsize=(11, 3.5))
        total_end = 0.0
        for y_lab, left, width, kind, mod in bars:
            color = COLOR_HANDOFF if kind == "handoff" else module_color(mod)
            y = y_pos[y_lab]
            ax.barh(y, width, left=left, height=0.5, color=color, edgecolor="white", linewidth=0.8)
            if width >= 2:
                ax.text(
                    left + width / 2,
                    y,
                    f"{width:.1f}",
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="black" if kind == "handoff" else "white",
                )
            total_end = max(total_end, left + width)

        total = float(row.get("e2e_total_ms", total_end))
        ax.set_yticks(list(y_pos.values()))
        ax.set_yticklabels(y_labels)
        ax.set_xlabel("relative time from fusion output (ms)")
        ax.set_xlim(0, max(total_end, total) * 1.05)
        ax.set_title(
            f"{label} trace  Σ={total:.1f}ms  …{short_trace_label(str(row['trace_id']), 10)}",
            loc="left",
            fontsize=11,
        )
        ax.grid(axis="x", alpha=0.3)
        ax.invert_yaxis()
        prefix = name_map.get(label, "03")
        paths.append(save_fig(fig, fig_dir / f"{prefix}_e2e_waterfall_{label}.png"))

    return paths
