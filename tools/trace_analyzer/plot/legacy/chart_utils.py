"""Reusable chart helpers: percentile lines, stacked bars, direct labels."""

from __future__ import annotations

import numpy as np
import pandas as pd
from matplotlib.axes import Axes
from matplotlib.figure import Figure

from trace_analyzer.plot.theme import (
    COLOR_HANDOFF,
    COLOR_MUTED,
    COLOR_PRIMARY,
    COLOR_SECONDARY,
    module_color,
)


def quantiles(series: pd.Series) -> dict[str, float]:
    s = pd.to_numeric(series, errors="coerce").dropna()
    if s.empty:
        return {"p50": float("nan"), "p90": float("nan"), "p99": float("nan")}
    return {
        "p50": float(s.quantile(0.50)),
        "p90": float(s.quantile(0.90)),
        "p99": float(s.quantile(0.99)),
    }


def draw_percentile_hlines(
    ax: Axes,
    values: pd.Series,
    xlim_right: float | None = None,
    unit: str = "ms",
) -> None:
    qs = quantiles(values)
    styles = [("--", COLOR_SECONDARY, "p50"), ("-.", COLOR_MUTED, "p90"), ("-", COLOR_PRIMARY, "p99")]
    for key, (ls, color, label) in zip(("p50", "p90", "p99"), styles):
        v = qs[key]
        if pd.isna(v):
            continue
        ax.axhline(v, linestyle=ls, color=color, linewidth=1.2 if key == "p99" else 0.9, alpha=0.85)
        xr = xlim_right if xlim_right is not None else ax.get_xlim()[1]
        ax.text(
            xr,
            v,
            f" {label}={v:.1f}{unit}",
            fontsize=8,
            va="bottom",
            ha="right",
            color=color,
            fontweight="bold" if key == "p99" else "normal",
        )


def stacked_percentile_bars(
    ax: Axes,
    segments: list[tuple[str, str, str]],
    df: pd.DataFrame,
) -> None:
    """Three stacked bars for p50/p90/p99; each segment labeled with ms."""
    labels = ["p50", "p90", "p99"]
    qs = [0.50, 0.90, 0.99]
    x = np.arange(len(labels))
    bottoms = np.zeros(len(labels))

    for col, color, seg_label in segments:
        if col not in df.columns:
            continue
        vals = pd.to_numeric(df[col], errors="coerce").dropna()
        if vals.empty:
            heights = [0.0] * 3
        else:
            heights = [float(vals.quantile(q)) for q in qs]
        bars = ax.bar(x, heights, bottom=bottoms, width=0.55, color=color, label=seg_label, edgecolor="white")
        for i, (bar, h) in enumerate(zip(bars, heights)):
            if h < 0.3:
                continue
            ax.text(
                bar.get_x() + bar.get_width() / 2,
                bottoms[i] + h / 2,
                f"{h:.1f}",
                ha="center",
                va="center",
                fontsize=7,
                color="white" if color != COLOR_HANDOFF else "black",
            )
        bottoms += np.array(heights)

    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("latency (ms)")


def pick_e2e_samples(df: pd.DataFrame) -> list[tuple[str, pd.Series]]:
    """Return (label, row) for normal/slow/worst by e2e_total_ms."""
    if df.empty:
        return []
    s = df.dropna(subset=["e2e_total_ms"]).sort_values("e2e_total_ms")
    if s.empty:
        return []
    n = len(s)
    picks: list[tuple[str, pd.Series]] = []
    seen: set[str] = set()

    def add(label: str, row: pd.Series) -> None:
        tid = str(row["trace_id"])
        if tid not in seen:
            picks.append((label, row))
            seen.add(tid)

    add("normal", s.iloc[n // 2])
    add("slow", s.iloc[max(0, int(n * 0.9) - 1)])
    add("worst", s.iloc[-1])
    return picks
