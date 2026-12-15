"""Unified matplotlib style for trace_analyzer (sole style module)."""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np
import pandas as pd
from matplotlib.axes import Axes
from matplotlib.figure import Figure

MODULE_COLORS = {
    "radar": "#607D8B",
    "lidar": "#2196F3",
    "fusion": "#009688",
    "perception.multi_sensor_fusion": "#009688",
    "prediction": "#4CAF50",
    "planning": "#FF9800",
    "control": "#F44336",
    "perception.radar_detection": "#607D8B",
    "perception.pointcloud_preprocess": "#2196F3",
    "handoff": "#BDBDBD",
}

SENSOR_KIND_COLORS = {
    "radar": MODULE_COLORS["radar"],
    "lidar": MODULE_COLORS["lidar"],
    "camera": "#9C27B0",
}

# Percentile lines: high-contrast palette (readable on #FAFAFA axes).
COLOR_P50 = "#1976D2"
COLOR_P90 = "#F57C00"
COLOR_P99 = "#C62828"
COLOR_P99_LINE = COLOR_P99  # alias for older imports
COLOR_OUTLIER = "#B71C1C"

PCTL_LINE = {
    "p50": ("--", COLOR_P50),
    "p90": ("-.", COLOR_P90),
    "p99": ("-", COLOR_P99),
}

PCTL_DISPLAY = {"p50": "P50", "p90": "P90", "p99": "P99"}

SENSOR_ORIGIN_TITLES = {
    "radar": "Radar-origin E2E Latency",
    "lidar": "Lidar-origin E2E Latency",
    "camera": "Camera-origin E2E Latency",
}


def module_color(module: str, sensor_kind: str | None = None) -> str:
    if sensor_kind and sensor_kind in SENSOR_KIND_COLORS:
        return SENSOR_KIND_COLORS[sensor_kind]
    if module in MODULE_COLORS:
        return MODULE_COLORS[module]
    for key, color in MODULE_COLORS.items():
        if key in module or module.startswith(key.split(".")[0]):
            return color
    return "#607D8B"


def handoff_color() -> str:
    return MODULE_COLORS["handoff"]


def apply_style(ax: Axes | None = None) -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": "white",
            "axes.facecolor": "#FAFAFA",
            "axes.edgecolor": "#CCCCCC",
            "axes.labelsize": 10,
            "axes.titlesize": 11,
            "axes.titleweight": "bold",
            "xtick.labelsize": 9,
            "ytick.labelsize": 9,
            "font.family": "sans-serif",
            "grid.color": "#ECEFF1",
            "grid.linewidth": 0.6,
        }
    )
    if ax is not None:
        ax.grid(True, alpha=0.35, linestyle="--")
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)


def quantiles(series) -> dict[str, float]:
    s = pd.to_numeric(pd.Series(series), errors="coerce").dropna()
    if s.empty:
        return {"p50": float("nan"), "p90": float("nan"), "p99": float("nan")}
    return {
        "p50": float(s.quantile(0.50)),
        "p90": float(s.quantile(0.90)),
        "p99": float(s.quantile(0.99)),
    }


def filter_complete(df: pd.DataFrame) -> pd.DataFrame:
    if df.empty or "complete_path" not in df.columns:
        return df
    return df[df["complete_path"].astype(str).isin(("1", "True", "true"))].copy()


def sensor_e2e_title(df: pd.DataFrame) -> str:
    if df.empty or "sensor_kind" not in df.columns:
        return SENSOR_ORIGIN_TITLES.get("", "Sensor-origin E2E Latency")
    kinds = df["sensor_kind"].dropna().astype(str).unique()
    if len(kinds) == 1:
        return SENSOR_ORIGIN_TITLES.get(kinds[0], "Sensor-origin E2E Latency")
    return "Sensor-origin E2E Latency"


def add_percentile_lines(
    ax: Axes,
    values,
    x_right: float | None = None,  # noqa: ARG001 — kept for call-site compat
    unit: str = "ms",
    *,
    legend: bool = True,
) -> dict[str, float]:
    """P50/P90/P99 horizontal reference lines; optional bottom legend (no on-line labels)."""
    qs = quantiles(values)
    handles = []
    for key in ("p50", "p90", "p99"):
        v = qs[key]
        if pd.isna(v):
            continue
        ls, color = PCTL_LINE[key]
        lw = 2.2 if key == "p99" else 1.6
        line = ax.axhline(
            v,
            linestyle=ls,
            color=color,
            linewidth=lw,
            alpha=0.95,
            zorder=4,
            label=f"{PCTL_DISPLAY[key]} = {v:.1f} {unit}",
        )
        handles.append(line)

    if legend and handles:
        leg = ax.legend(
            handles=handles,
            loc="upper center",
            bbox_to_anchor=(0.5, -0.11),
            ncol=3,
            fontsize=9,
            frameon=True,
            fancybox=False,
            edgecolor="#B0BEC5",
            facecolor="#FFFFFF",
            borderpad=0.6,
            columnspacing=1.4,
            handlelength=2.8,
        )
        leg.set_zorder(10)
    return qs


def label_scatter_tail(
    ax: Axes,
    x: np.ndarray,
    y: np.ndarray,
    text: str,
    color: str,
    max_labels: int = 1,
) -> None:
    """Annotate last point of a series (phase name at line tail)."""
    if len(x) == 0:
        return
    idx = int(np.argmax(x))
    ax.annotate(
        text,
        (x[idx], y[idx]),
        xytext=(4, 0),
        textcoords="offset points",
        fontsize=7,
        color=color,
        va="center",
    )


def mark_p99_outliers(ax: Axes, x, y, p99: float, edgecolor: str = COLOR_OUTLIER) -> None:
    if pd.isna(p99):
        return
    mask = np.asarray(y) > p99
    if mask.any():
        ax.scatter(
            np.asarray(x)[mask],
            np.asarray(y)[mask],
            s=90,
            facecolors="none",
            edgecolors=edgecolor,
            linewidths=1.6,
            zorder=6,
        )


def maybe_legend(ax: Axes, labels: list, *, max_inline: int = 4, outside: bool = True) -> None:
    """Only show legend when more than one category and count > max_inline."""
    if len(labels) <= 1:
        return
    handles, labs = ax.get_legend_handles_labels()
    if len(labs) <= 1:
        return
    if len(labs) > max_inline:
        if outside:
            ax.legend(fontsize=7, loc="upper left", bbox_to_anchor=(1.02, 1), framealpha=0.9)
        else:
            ax.legend(fontsize=7, loc="best", framealpha=0.9)
    elif len(labs) <= max_inline:
        ax.legend(fontsize=7, loc="best", framealpha=0.9)


def write_stats_box(
    fig: Figure,
    n: int,
    qs: dict[str, float],
    *,
    traced_n: int | None = None,
    extra_note: str = "",
    show_quantiles: bool = False,
) -> None:
    """
    Secondary footnote under the percentile legend (sample counts, max, notes).
    P50/P90/P99 values are shown in the bottom legend from add_percentile_lines.
    """
    parts = [f"n = {n:,}" if n >= 1000 else f"n = {n}"]
    if traced_n is not None:
        parts.append(f"traced = {traced_n:,}" if traced_n >= 1000 else f"traced = {traced_n}")
    if show_quantiles:
        for key in ("p50", "p90", "p99"):
            v = qs.get(key)
            if v is not None and not (isinstance(v, float) and np.isnan(v)):
                parts.append(f"{PCTL_DISPLAY[key]} = {v:.2f} ms")
    max_v = qs.get("max")
    if max_v is not None and not (isinstance(max_v, float) and np.isnan(max_v)):
        parts.append(f"max = {max_v:.2f} ms")
    if extra_note:
        parts.append(extra_note)
    text = "  ·  ".join(parts)
    fig.text(
        0.5,
        0.02,
        text,
        ha="center",
        va="bottom",
        fontsize=8.5,
        color="#37474F",
        transform=fig.transFigure,
    )


def _figure_bottom_reserve(fig: Figure) -> float:
    """Space for bottom legend + footnote so savefig does not clip them."""
    reserve = 0.0
    for ax in fig.axes:
        leg = ax.get_legend()
        if leg is not None:
            bb = leg.get_bbox_to_anchor()
            if bb is not None:
                try:
                    y = float(bb.y0) if hasattr(bb, "y0") else float(bb[1])
                except (TypeError, ValueError):
                    y = -0.1
                if y < 0.5:
                    reserve = max(reserve, 0.20)
    if fig.texts:
        reserve = max(reserve, 0.14)
    return reserve


def draw_latency_scatter_single_phase(
    ax: Axes,
    t_s: np.ndarray,
    latency_ms: np.ndarray,
    traced: np.ndarray,
    *,
    color: str,
    title: str,
    xlabel: str = "Time (s)",
) -> dict[str, float]:
    """Single-phase latency-over-time scatter (no CDF). Returns quantiles dict."""
    apply_style(ax)
    traced = np.asarray(traced, dtype=bool)
    t_s = np.asarray(t_s, dtype=float)
    latency_ms = np.asarray(latency_ms, dtype=float)

    mask = np.isfinite(t_s) & np.isfinite(latency_ms)
    t_s, latency_ms, traced = t_s[mask], latency_ms[mask], traced[mask]
    if len(latency_ms) == 0:
        ax.set_title(title)
        return quantiles([])

    order = np.argsort(t_s)
    t_s, latency_ms, traced = t_s[order], latency_ms[order], traced[order]

    all_mask = ~traced
    if all_mask.any():
        ax.scatter(
            t_s[all_mask],
            latency_ms[all_mask],
            s=10,
            alpha=0.4,
            color=color,
            rasterized=True,
            zorder=2,
        )
    if traced.any():
        ax.scatter(
            t_s[traced],
            latency_ms[traced],
            s=14,
            alpha=0.75,
            color=color,
            edgecolors="#212121",
            linewidths=0.7,
            rasterized=True,
            zorder=3,
        )

    xr = float(np.max(t_s)) if len(t_s) else 1.0
    qs = add_percentile_lines(ax, latency_ms, x_right=xr)

    max_i = int(np.argmax(latency_ms))
    ax.scatter(
        [t_s[max_i]],
        [latency_ms[max_i]],
        s=40,
        facecolors="none",
        edgecolors=COLOR_OUTLIER,
        linewidths=1.2,
        zorder=4,
    )
    ax.annotate(
        f"max={latency_ms[max_i]:.1f}",
        (t_s[max_i], latency_ms[max_i]),
        xytext=(4, 4),
        textcoords="offset points",
        fontsize=7,
        color=COLOR_OUTLIER,
    )

    ax.set_xlabel(xlabel)
    ax.set_ylabel("Latency (ms)")
    ax.set_title(title, loc="left")
    return qs


def save_fig(fig: Figure, path: Path, dpi: int = 140) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    bottom = _figure_bottom_reserve(fig)
    if bottom > 0:
        fig.subplots_adjust(bottom=bottom)
    fig.tight_layout(rect=[0.02, bottom, 0.98, 0.97] if bottom > 0 else None)
    fig.savefig(
        path,
        dpi=dpi,
        bbox_inches="tight",
        pad_inches=0.12,
        facecolor="white",
    )
    plt.close(fig)
    return path
