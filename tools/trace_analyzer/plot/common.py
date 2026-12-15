"""Shared plotting utilities (matplotlib, headless)."""

from __future__ import annotations

import warnings
from pathlib import Path
from typing import Any

import pandas as pd

# Headless backend before pyplot import.
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from trace_analyzer.model.ids import ZERO_ID, is_nonzero_id


def ensure_figures_dir(analysis_dir: Path) -> Path:
    fig_dir = analysis_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    return fig_dir


def save_figure(path: Path, dpi: int = 140) -> Path:
    from trace_analyzer.plot.style import save_fig

    fig = plt.gcf()
    return save_fig(fig, path, dpi=dpi)


def load_csv(path: Path) -> pd.DataFrame:
    if not path.is_file():
        return pd.DataFrame()
    return pd.read_csv(path, dtype=str, keep_default_na=False)


def artifact_or_csv(
    artifacts: dict[str, Any] | None,
    key: str,
    csv_path: Path,
) -> pd.DataFrame:
    if artifacts and key in artifacts and artifacts[key] is not None:
        df = artifacts[key]
        if isinstance(df, pd.DataFrame):
            return df.copy()
    return load_csv(csv_path)


def numeric_col(df: pd.DataFrame, col: str) -> pd.Series:
    if df.empty or col not in df.columns:
        return pd.Series(dtype="float64")
    return pd.to_numeric(df[col], errors="coerce")


def percentile_lines(ax, values: pd.Series, color: str = "gray") -> None:
    if values.empty:
        return
    for q, ls in ((0.5, "-"), (0.9, "--"), (0.99, ":")):
        v = float(values.quantile(q))
        ax.axhline(v, color=color, linestyle=ls, linewidth=0.8, alpha=0.7)
        ax.text(
            ax.get_xlim()[1] if ax.get_xlim()[1] > 0 else 0,
            v,
            f"p{int(q*100)}={v:.2f}ms",
            fontsize=7,
            va="bottom",
            ha="right",
            color=color,
        )


def short_trace_label(trace_id: str, max_len: int = 12) -> str:
    if len(trace_id) <= max_len:
        return trace_id
    return trace_id[:6] + "…" + trace_id[-4:]


def plot_skipped(name: str, reason: str) -> None:
    warnings.warn(f"figure skipped ({name}): {reason}")
