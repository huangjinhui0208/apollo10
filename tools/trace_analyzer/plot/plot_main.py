"""E2E sensor-origin scatter figures: pipeline, ingress-inclusive full, and ingress."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd

from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.style import (
    SENSOR_ORIGIN_TITLES,
    add_percentile_lines,
    apply_style,
    filter_complete,
    mark_p99_outliers,
    module_color,
    save_fig,
    write_stats_box,
)

# (output subdir, metric column, filename tag, y-axis label, subtitle, require complete_path)
E2E_METRICS: list[tuple[str, str, str, str, str, bool]] = [
    (
        "reaction_time",
        "reaction_time_ms",
        "pipeline",
        "reaction_pipeline_ms",
        "preproc_enter → first control consume",
        True,
    ),
    (
        "reaction_time",
        "reaction_full_ms",
        "full",
        "reaction_full_ms (ingress + pipeline)",
        "ingress + pipeline → first control consume",
        True,
    ),
    (
        "data_life",
        "data_lifetime_ms",
        "pipeline",
        "lifetime_pipeline_ms",
        "preproc_enter → last control output",
        True,
    ),
    (
        "data_life",
        "data_age_ms",
        "full",
        "data_age_ms (ingress + pipeline)",
        "ingress + pipeline → last control output",
        True,
    ),
    (
        "ingress",
        "ingress_ms",
        "ingress",
        "ingress_ms",
        "sensor measurement_time → preproc_enter",
        False,
    ),
]

SENSOR_KINDS: list[str] = ["lidar", "camera", "radar"]


def _load_e2e_frame(analysis_dir: Path, artifacts: dict | None) -> pd.DataFrame:
    return artifact_or_csv(artifacts, "e2e_frame_table", analysis_dir / "tables" / "e2e_frame_table.csv")


def _time_axis_s(sub: pd.DataFrame) -> pd.Series:
    """Run-relative seconds on x-axis (aligned with latency_timeline time_bin_s)."""
    if "relative_s" in sub.columns:
        t = numeric_col(sub, "relative_s")
        if t.notna().any():
            return t
    if "sensor_origin_ns" in sub.columns:
        origin = pd.to_numeric(sub["sensor_origin_ns"], errors="coerce").min()
        if pd.notna(origin) and int(origin) > 0:
            return (pd.to_numeric(sub["sensor_origin_ns"], errors="coerce") - origin) / 1e9
    return pd.Series(range(len(sub)), index=sub.index, dtype=float)


def _sensor_metric_scatter(
    df: pd.DataFrame,
    metric_col: str,
    sensor_kind: str,
    ylabel: str,
    subtitle: str,
    *,
    require_complete: bool,
) -> plt.Figure | None:
    if df.empty or metric_col not in df.columns:
        return None

    sub = df[df["sensor_kind"].astype(str) == sensor_kind].copy()
    if require_complete:
        sub = filter_complete(sub)
    if sub.empty:
        return None

    sub = sub.sort_values("sensor_origin_ns").reset_index(drop=True)
    sub["time_s"] = _time_axis_s(sub)
    y = numeric_col(sub, metric_col)
    sub = sub.assign(**{metric_col: y})
    sub = sub[pd.notna(sub["time_s"]) & pd.notna(sub[metric_col]) & (sub[metric_col] > 0)]
    if sub.empty:
        return None

    apply_style()
    fig, ax = plt.subplots(figsize=(12, 4.5))
    ax.scatter(
        sub["time_s"],
        sub[metric_col],
        s=28,
        alpha=0.78,
        color=module_color("", sensor_kind),
        edgecolors="white",
        linewidths=0.3,
    )

    xr = float(sub["time_s"].max()) if len(sub) else 1.0
    qs = add_percentile_lines(ax, sub[metric_col], x_right=xr)
    mark_p99_outliers(ax, sub["time_s"], sub[metric_col], qs["p99"])

    title = SENSOR_ORIGIN_TITLES.get(sensor_kind, f"{sensor_kind}-origin E2E")
    ax.set_xlabel("Time (s) from run start")
    ax.set_ylabel(ylabel)
    ax.set_title(f"{title}  (n={len(sub)})", loc="left")
    fig.suptitle(subtitle, fontsize=9, color="#666666", y=1.01)
    note = "complete_path = 1" if require_complete else "all rows with valid ingress_ms"
    write_stats_box(fig, len(sub), qs, extra_note=note)
    apply_style(ax)
    return fig


def plot_main_figures(
    analysis_dir: Path,
    artifacts: dict | None,
    figures_root: Path,
) -> list[Path]:
    """
    Per-sensor scatters: pipeline RT/data-life, ingress-inclusive full metrics, ingress.
    """
    paths: list[Path] = []
    frame = _load_e2e_frame(analysis_dir, artifacts)
    if frame.empty:
        plot_skipped("e2e_scatter", "no e2e_frame_table")
        return paths

    for subdir, metric_col, tag, ylabel, subtitle, require_complete in E2E_METRICS:
        out_dir = figures_root / subdir
        out_dir.mkdir(parents=True, exist_ok=True)
        for kind in SENSOR_KINDS:
            plot_tag = f"{subdir}/{kind}_{tag}"
            try:
                fig = _sensor_metric_scatter(
                    frame,
                    metric_col,
                    kind,
                    ylabel,
                    subtitle,
                    require_complete=require_complete,
                )
                if fig is None:
                    plot_skipped(plot_tag, f"no rows for sensor_kind={kind}")
                    continue
                paths.append(save_fig(fig, out_dir / f"{kind}_{tag}.png"))
            except Exception as exc:
                plot_skipped(plot_tag, str(exc))

    return paths
