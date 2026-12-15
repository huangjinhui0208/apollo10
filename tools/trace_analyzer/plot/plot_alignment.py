"""SOP mandatory drop-latency alignment figures."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


def plot_alignment_figures(artifacts: dict, out_dir: Path) -> list[Path]:
    alignment = artifacts.get("latency_drop_alignment_table")
    drop_event = artifacts.get("drop_event_table")
    if alignment is None or alignment.empty:
        return []

    paths: list[Path] = []
    al = alignment.copy()
    al["time_bin_s"] = pd.to_numeric(al["time_bin_s"], errors="coerce")

    # 1. drop_count vs rt_p95 dual axis
    fig, ax1 = plt.subplots(figsize=(12, 4))
    ax1.bar(al["time_bin_s"], al["drop_count_total"], width=0.8, alpha=0.5, label="drop_count")
    ax1.set_ylabel("drop_count_total")
    ax1.set_xlabel("Time (s) from run start")
    ax2 = ax1.twinx()
    ax2.plot(al["time_bin_s"], al["rt_p95"], color="C1", label="rt_p95 (full)")
    ax2.set_ylabel("rt_p95 full (ms)")
    ax1.set_title("Drop count vs RT p95 (ingress + pipeline)")
    fig.tight_layout()
    p1 = out_dir / "drop_vs_rt_p95.png"
    fig.savefig(p1, dpi=120)
    plt.close(fig)
    paths.append(p1)

    # 2. drop_count vs data_age_p95
    fig, ax1 = plt.subplots(figsize=(12, 4))
    ax1.bar(al["time_bin_s"], al["drop_count_total"], width=0.8, alpha=0.5)
    ax1.set_ylabel("drop_count_total")
    ax1.set_xlabel("Time (s) from run start")
    ax2 = ax1.twinx()
    ax2.plot(al["time_bin_s"], al["data_age_p95"], color="C2")
    ax2.set_ylabel("data_age_p95 full (ms)")
    ax1.set_title("Drop count vs Data Age p95 (ingress + pipeline)")
    fig.tight_layout()
    p2 = out_dir / "drop_vs_data_age_p95.png"
    fig.savefig(p2, dpi=120)
    plt.close(fig)
    paths.append(p2)

    # 3. stacked drop by break_stage (from drop_event_table)
    if drop_event is not None and not drop_event.empty:
        de = drop_event.copy()
        de = de[~de["is_startup"].astype(str).isin(("1", "True", "true"))]
        de["time_bin_s"] = pd.to_numeric(de["relative_s"], errors="coerce").apply(
            lambda x: int(x // 1) if pd.notna(x) else float("nan")
        )
        pivot = de.pivot_table(
            index="time_bin_s", columns="break_stage", aggfunc="size", fill_value=0
        )
        if not pivot.empty:
            fig, ax = plt.subplots(figsize=(12, 4))
            pivot.plot(kind="bar", stacked=True, ax=ax, width=0.9)
            ax.set_title("Drop events by break_stage (time bins)")
            ax.set_xlabel("Time (s) from run start")
            ax.set_ylabel("count")
            fig.tight_layout()
            p3 = out_dir / "drop_by_stage_stacked.png"
            fig.savefig(p3, dpi=120)
            plt.close(fig)
            paths.append(p3)

    # 4. planning/reuse/wait vs drop
    fig, ax1 = plt.subplots(figsize=(12, 4))
    ax1.bar(al["time_bin_s"], al["drop_count_total"], width=0.8, alpha=0.3, label="drops")
    ax1.plot(al["time_bin_s"], al["planning_total_p95"], label="planning_total_p95")
    ax1.plot(al["time_bin_s"], al["planning_wait_p95"], label="planning_wait_p95")
    ax1.plot(al["time_bin_s"], al["reuse_p95"], label="reuse_p95")
    ax1.set_xlabel("Time (s) from run start")
    ax1.set_ylabel("ms / count")
    ax1.legend(loc="upper right", fontsize=8)
    ax1.set_title("Planning / wait / reuse vs drops")
    fig.tight_layout()
    p4 = out_dir / "planning_reuse_vs_drops.png"
    fig.savefig(p4, dpi=120)
    plt.close(fig)
    paths.append(p4)

    return paths


def plot_timeline_figures(artifacts: dict, out_dir: Path) -> list[Path]:
    """Binned p50/p95 timelines for full RT, data age, and ingress."""
    lt = artifacts.get("latency_timeline_table")
    if lt is None or lt.empty:
        return []

    out_dir.mkdir(parents=True, exist_ok=True)
    paths: list[Path] = []
    specs = [
        ("rt_p95", "rt_p50", "Reaction time (full: ingress + pipeline)", "rt_full_timeline.png"),
        ("data_age_p95", "data_age_p50", "Data age (full: ingress + pipeline)", "data_age_full_timeline.png"),
        ("ingress_p95", "ingress_p50", "Ingress (sensor → preproc_enter)", "ingress_timeline.png"),
    ]
    for p95_col, p50_col, title, fname in specs:
        if p95_col not in lt.columns:
            continue
        x = pd.to_numeric(lt["time_bin_s"], errors="coerce")
        y95 = pd.to_numeric(lt[p95_col], errors="coerce")
        y50 = pd.to_numeric(lt.get(p50_col, pd.Series(dtype=float)), errors="coerce")
        if y95.dropna().empty:
            continue
        fig, ax = plt.subplots(figsize=(12, 4))
        ax.plot(x, y50, label=p50_col, color="C0", alpha=0.85)
        ax.plot(x, y95, label=p95_col, color="C1", linewidth=2)
        ax.set_xlabel("Time (s) from run start")
        ax.set_ylabel("ms")
        ax.set_title(title)
        ax.legend(loc="upper right", fontsize=8)
        fig.tight_layout()
        out = out_dir / fname
        fig.savefig(out, dpi=120)
        plt.close(fig)
        paths.append(out)
    return paths
