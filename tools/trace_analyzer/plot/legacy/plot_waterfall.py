"""E2E waterfall — one summary figure with clear segment legend."""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from trace_analyzer.model.ids import ZERO_ID, id_set
from trace_analyzer.plot.common import artifact_or_csv, numeric_col, plot_skipped
from trace_analyzer.plot.common import short_trace_label
from trace_analyzer.plot.theme import add_headline, apply_style, save_fig

_HANDOFF_ORDER = [
    "perception_to_prediction",
    "prediction_to_planning",
    "planning_to_control",
]

_MODULE_PHASE = {
    "prediction": "proc_enter->output_pub",
    "planning": "proc_enter->output_pub",
}

_SEG_STYLE = {
    "handoff": ("#E67E22", "handoff"),
    "module": ("#4C72B0", "compute"),
    "control": ("#55A868", "control"),
}


def _estimate_e2e_ms(trace_id, handoff, phase_detail, control) -> float:
    total = 0.0
    h = handoff[handoff["trace_id"].astype(str) == trace_id]
    if not h.empty:
        total += float(numeric_col(h, "handoff_ms").sum())
    for module in ("prediction", "planning"):
        mask = (
            (phase_detail["join_key"].astype(str) == trace_id)
            & (phase_detail["module"] == module)
            & (phase_detail["phase_pair"] == _MODULE_PHASE[module])
        )
        sub = phase_detail[mask]
        if not sub.empty:
            total += float(numeric_col(sub, "latency_ms").iloc[0])
    c = control[control["trace_id"].astype(str) == trace_id]
    if not c.empty:
        total += float(numeric_col(c, "total_ms").iloc[0])
    return total


def _traces_with_handoff_chain(handoff: pd.DataFrame) -> list[str]:
    if handoff.empty:
        return []
    by_trace: dict[str, set[str]] = {}
    for _, r in handoff.iterrows():
        by_trace.setdefault(str(r["trace_id"]), set()).add(str(r["edge_name"]))
    return [
        tid
        for tid, edges in by_trace.items()
        if tid != ZERO_ID and all(e in edges for e in _HANDOFF_ORDER)
    ]


def _pick_top3(candidates, handoff, phase_detail, control):
    if not candidates:
        return []
    scores = [(tid, _estimate_e2e_ms(tid, handoff, phase_detail, control)) for tid in candidates]
    scores = [(t, s) for t, s in scores if s > 0]
    if not scores:
        return []
    scores.sort(key=lambda x: x[1])
    n = len(scores)

    def at_q(q):
        return scores[min(n - 1, max(0, int(q * (n - 1))))][0]

    picks, seen = [], set()
    for label, tid in [("typical", at_q(0.5)), ("slow", at_q(0.9)), ("worst", scores[-1][0])]:
        if tid not in seen:
            picks.append((label, tid))
            seen.add(tid)
    return picks[:3]


def _segments(trace_id, handoff, phase_detail, control):
    segs = []
    hmap = {
        str(r["edge_name"]): float(r["handoff_ms"])
        for _, r in handoff[handoff["trace_id"].astype(str) == trace_id].iterrows()
    }
    if "perception_to_prediction" in hmap:
        segs.append(("Fusion→Pred", hmap["perception_to_prediction"], "handoff"))
    pred = phase_detail[
        (phase_detail["join_key"].astype(str) == trace_id)
        & (phase_detail["module"] == "prediction")
    ]
    if not pred.empty:
        segs.append(("Prediction", float(numeric_col(pred, "latency_ms").iloc[0]), "module"))
    if "prediction_to_planning" in hmap:
        segs.append(("Pred→Plan", hmap["prediction_to_planning"], "handoff"))
    plan = phase_detail[
        (phase_detail["join_key"].astype(str) == trace_id) & (phase_detail["module"] == "planning")
    ]
    if not plan.empty:
        segs.append(("Planning", float(numeric_col(plan, "latency_ms").iloc[0]), "module"))
    if "planning_to_control" in hmap:
        segs.append(("Plan→Ctrl", hmap["planning_to_control"], "handoff"))
    c = control[control["trace_id"].astype(str) == trace_id]
    if not c.empty:
        segs.append(("Control", float(numeric_col(c, "total_ms").iloc[0]), "control"))
    return segs


def plot_e2e_waterfall(analysis_dir: Path, fig_dir: Path, artifacts: dict | None) -> list[Path]:
    handoff = artifact_or_csv(
        artifacts, "message_handoff_detail", analysis_dir / "latency" / "message_handoff_detail.csv"
    )
    phase_detail = artifact_or_csv(
        artifacts, "phase_latency_detail", analysis_dir / "latency" / "phase_latency_detail.csv"
    )
    control = artifact_or_csv(
        artifacts, "control_cycle_detail", analysis_dir / "latency" / "control_cycle_detail.csv"
    )
    if handoff.empty:
        plot_skipped("e2e_waterfall", "no handoff")
        return []

    apply_style()
    handoff = handoff.copy()
    handoff["handoff_ms"] = numeric_col(handoff, "handoff_ms")

    candidates = _traces_with_handoff_chain(handoff) or sorted(id_set(handoff, "trace_id"))
    picks = _pick_top3(candidates, handoff, phase_detail, control)
    if not picks:
        return []

    fig, axes = plt.subplots(len(picks), 1, figsize=(12, 2.2 * len(picks) + 0.8))
    if len(picks) == 1:
        axes = [axes]

    for ax, (label, tid) in zip(axes, picks):
        segs = _segments(tid, handoff, phase_detail, control)
        left = 0.0
        for name, dur, kind in segs:
            if dur <= 0:
                continue
            color = _SEG_STYLE.get(kind, ("#999999", ""))[0]
            ax.barh(0, dur, left=left, height=0.55, color=color, edgecolor="white")
            if dur > 3:
                ax.text(
                    left + dur / 2,
                    0,
                    f"{name}\n{dur:.0f}",
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="white" if kind != "handoff" else "black",
                )
            left += dur
        total = _estimate_e2e_ms(tid, handoff, phase_detail, control)
        ax.set_xlim(0, left * 1.08 if left else 1)
        ax.set_yticks([])
        ax.set_xlabel("ms")
        ax.set_title(
            f"{label.upper()} trace  Σ≈{total:.0f}ms  (…{short_trace_label(tid, 10)})",
            fontsize=11,
            loc="left",
        )
        ax.grid(axis="x", alpha=0.3)

    from matplotlib.patches import Patch

    legend = [
        Patch(facecolor=_SEG_STYLE["handoff"][0], label="handoff (approx)"),
        Patch(facecolor=_SEG_STYLE["module"][0], label="module compute"),
        Patch(facecolor=_SEG_STYLE["control"][0], label="control cycle"),
    ]
    fig.legend(handles=legend, loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.0), fontsize=9)
    add_headline(
        fig,
        "E2E latency composition (traced samples)",
        "Compare typical vs slow vs worst — Planning block width drives total",
    )
    return [save_fig(fig, fig_dir / "09_e2e_waterfall_top3.png")]
