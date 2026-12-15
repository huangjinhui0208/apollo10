"""Executive summary dashboard — one figure with clear primary message."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np
import pandas as pd

from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.theme import (
    BOTTLENECK_THRESHOLD_MS,
    COLOR_HANDOFF,
    COLOR_MUTED,
    COLOR_PRIMARY,
    COLOR_SECONDARY,
    KEY_PHASE,
    add_headline,
    apply_style,
    module_color,
    save_fig,
    short_module,
)


def _key_module_stats(stats: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for module, phase in KEY_PHASE.items():
        sub = stats[(stats["module"] == module) & (stats["phase_pair"] == phase)]
        if sub.empty:
            continue
        r = sub.iloc[0]
        rows.append(
            {
                "module": module,
                "label": short_module(module),
                "p50_ms": float(r["p50_ms"]),
                "p99_ms": float(r["p99_ms"]),
            }
        )
    return pd.DataFrame(rows)


def plot_executive_summary(
    analysis_dir: Path,
    fig_dir: Path,
    artifacts: dict | None,
) -> Path | None:
    stats = artifact_or_csv(
        artifacts,
        "phase_latency_stats",
        analysis_dir / "latency" / "phase_latency_stats.csv",
    )
    handoff = artifact_or_csv(
        artifacts,
        "message_handoff_stats",
        analysis_dir / "latency" / "message_handoff_stats.csv",
    )
    ctrl = artifact_or_csv(
        artifacts,
        "control_cycle_detail",
        analysis_dir / "latency" / "control_cycle_detail.csv",
    )

    if stats.empty:
        plot_skipped("00_executive_summary", "no phase_latency_stats")
        return None

    apply_style()
    stats = stats.copy()
    for c in ("p50_ms", "p90_ms", "p99_ms"):
        stats[c] = numeric_col(stats, c)

    key = _key_module_stats(stats)
    if key.empty:
        plot_skipped("00_executive_summary", "no key phase pairs")
        return None

    bottleneck = key.loc[key["p99_ms"].idxmax()]
    stable = key[key["module"] != bottleneck["module"]]

    fig = plt.figure(figsize=(14, 8))
    gs = gridspec.GridSpec(2, 2, height_ratios=[1.1, 1], hspace=0.38, wspace=0.28)

    # --- Panel A: headline (text) ---
    ax0 = fig.add_subplot(gs[0, 0])
    ax0.axis("off")
    lines = [
        "Perf trace — executive view",
        "",
        f"Primary bottleneck: {bottleneck['label']}",
        f"  proc_enter→output_pub  p99 = {bottleneck['p99_ms']:.1f} ms",
        "",
    ]
    for _, r in stable.iterrows():
        lines.append(f"{r['label']}: p99 = {r['p99_ms']:.1f} ms  (stable)")
    lines.extend(
        [
            "",
            "Trusted: events mono_ns (module internal)",
            "Control: proc_id cycle timing",
            "Handoff: approximate (latest-input)",
        ]
    )
    ax0.text(
        0.05,
        0.95,
        "\n".join(lines),
        va="top",
        ha="left",
        fontsize=11,
        color=COLOR_PRIMARY,
        family="monospace",
        transform=ax0.transAxes,
        bbox=dict(boxstyle="round,pad=0.6", facecolor="white", edgecolor="#DDDDDD"),
    )

    # --- Panel B: main comparison (p99 only, large) ---
    ax1 = fig.add_subplot(gs[0, 1])
    order = key.sort_values("p99_ms", ascending=True)
    colors = [module_color(m) for m in order["module"]]
    bars = ax1.barh(
        order["label"],
        order["p99_ms"],
        color=colors,
        height=0.55,
        edgecolor="white",
        linewidth=1.5,
    )
    for bar, p99 in zip(bars, order["p99_ms"]):
        ax1.text(
            bar.get_width() + 0.3,
            bar.get_y() + bar.get_height() / 2,
            f"{p99:.1f} ms",
            va="center",
            fontsize=11,
            fontweight="bold" if p99 >= BOTTLENECK_THRESHOLD_MS else "normal",
        )
    ax1.axvline(BOTTLENECK_THRESHOLD_MS, color=COLOR_MUTED, linestyle=":", linewidth=1)
    ax1.set_xlabel("p99 latency (ms)")
    ax1.set_title("Main path: proc_enter → output_pub", fontsize=12, pad=8)
    ax1.grid(axis="x", alpha=0.4)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)

    # --- Panel C: planning detail (only if planning exists) ---
    ax2 = fig.add_subplot(gs[1, 0])
    plan = stats[stats["module"] == "planning"].sort_values("p99_ms", ascending=True)
    if plan.empty:
        ax2.text(0.5, 0.5, "No planning phases", ha="center", transform=ax2.transAxes)
        ax2.axis("off")
    else:
        labels = [p.replace("->", "→") for p in plan["phase_pair"]]
        y = np.arange(len(plan))
        ax2.barh(y, plan["p99_ms"], color=module_color("planning"), height=0.5, alpha=0.95)
        ax2.barh(
            y,
            plan["p50_ms"],
            color=COLOR_SECONDARY,
            height=0.25,
            alpha=0.7,
            label="p50 (context)",
        )
        ax2.set_yticks(y)
        ax2.set_yticklabels(labels, fontsize=8)
        ax2.set_xlabel("ms")
        ax2.set_title("Planning breakdown (detail)", fontsize=11)
        ax2.legend(loc="lower right", fontsize=8, framealpha=0.9)
        ax2.grid(axis="x", alpha=0.35)
        ax2.spines["top"].set_visible(False)
        ax2.spines["right"].set_visible(False)

    # --- Panel D: control compact + handoff mini ---
    ax3 = fig.add_subplot(gs[1, 1])
    if not ctrl.empty and "total_ms" in ctrl.columns:
        total = numeric_col(ctrl, "total_ms").dropna()
        if len(total) > 0:
            p50, p90, p99 = total.quantile(0.5), total.quantile(0.9), total.quantile(0.99)
            ax3.barh(
                ["p50", "p90", "p99"],
                [p50, p90, p99],
                color=[COLOR_SECONDARY, COLOR_MUTED, module_color("control")],
                height=0.45,
            )
            ax3.set_xlabel("ms")
            ax3.set_title(f"Control cycle (n={len(total):,})", fontsize=11)
            ax3.grid(axis="x", alpha=0.35)
            ax3.spines["top"].set_visible(False)
            ax3.spines["right"].set_visible(False)
            if not handoff.empty:
                handoff = handoff.copy()
                handoff["p99_ms"] = numeric_col(handoff, "p99_ms")
                txt = "Handoff p99:\n" + "\n".join(
                    f"  {r['edge_name'].replace('_', ' ')[:22]}: {r['p99_ms']:.0f}ms"
                    for _, r in handoff.iterrows()
                )
                ax3.text(
                    1.02,
                    0.5,
                    txt,
                    transform=ax3.transAxes,
                    fontsize=7,
                    va="center",
                    ha="left",
                    color=COLOR_HANDOFF,
                )
    else:
        ax3.axis("off")

    add_headline(
        fig,
        "Apollo perf trace — where time goes",
        "Dark bars = p99 (headline); gray = p50 context; Planning dominates E2E compute",
    )
    return save_fig(fig, fig_dir / "00_executive_summary.png")
