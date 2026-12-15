"""latency_timeline_table and latency_drop_alignment_table."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.config import (
    LATENCY_ANOMALY_RT_MS,
    TIME_BIN_S,
    TIME_BIN_CONFIG,
)
from trace_analyzer.analysis.time_axis import ns_to_relative_s

LATENCY_TIMELINE_COLS = [
    "time_bin_s",
    "sample_count",
    "complete_count",
    "rt_p50",
    "rt_p95",
    "rt_p99",
    "rt_pipeline_p50",
    "rt_pipeline_p95",
    "data_age_p50",
    "data_age_p95",
    "data_age_p99",
    "ingress_p50",
    "ingress_p95",
    "ingress_p99",
    "planning_total_p50",
    "planning_total_p95",
    "planning_wait_p95",
    "reuse_p95",
    "anomaly_count_rt",
    "anomaly_count_age",
]

ALIGNMENT_COLS = [
    "time_bin_s",
    "drop_count_total",
    "drop_count_by_stage",
    "missed_period_sum",
    "gap_ms_max",
    "rt_p95",
    "data_age_p95",
    "planning_total_p95",
    "planning_wait_p95",
    "reuse_p95",
    "corr_tag",
    "lead_lag_tag",
]


def _time_bin(relative_s: float, bin_s: float) -> float:
    if pd.isna(relative_s):
        return float("nan")
    return float(int(float(relative_s) // bin_s) * bin_s)


def _quantile(s: pd.Series, q: float) -> float:
    s = pd.to_numeric(s, errors="coerce").dropna()
    if s.empty:
        return float("nan")
    return round(float(s.quantile(q)), 3)


def build_latency_timeline_table(
    e2e_frame: pd.DataFrame,
    module_phase: pd.DataFrame,
    control_usage: pd.DataFrame,
    handoff: pd.DataFrame,
    origin_ns: int,
    bin_s: float | None = None,
) -> pd.DataFrame:
    """Binned latency stats aligned to run-relative time."""
    bin_s = bin_s or TIME_BIN_S
    if e2e_frame.empty:
        return pd.DataFrame(columns=LATENCY_TIMELINE_COLS)

    e2e = e2e_frame.copy()
    e2e["relative_s"] = e2e["sensor_origin_ns"].apply(
        lambda x: ns_to_relative_s(x, origin_ns)
    )
    e2e["time_bin_s"] = e2e["relative_s"].apply(lambda x: _time_bin(x, bin_s))

    planning = module_phase[
        (module_phase["module"] == "planning")
        & (module_phase["phase_label"] == "callback_total")
    ].copy()
    if not planning.empty:
        planning["relative_s"] = planning["enter_ns"].apply(
            lambda x: ns_to_relative_s(x, origin_ns)
        )
        planning["time_bin_s"] = planning["relative_s"].apply(lambda x: _time_bin(x, bin_s))

    plan_wait: dict[float, float] = {}
    if not handoff.empty:
        matched = handoff[handoff["matched"].astype(str).isin(("1", "True", "true"))]
        p2c = matched[matched["edge_name"] == "planning_to_control"].copy()
        if not p2c.empty:
            p2c["relative_s"] = p2c["mono_ns_src"].apply(
                lambda x: ns_to_relative_s(x, origin_ns)
            )
            p2c["time_bin_s"] = p2c["relative_s"].apply(lambda x: _time_bin(x, bin_s))
            for tb, grp in p2c.groupby("time_bin_s"):
                plan_wait[float(tb)] = _quantile(grp["handoff_ms"], 0.95)

    reuse_by_bin: dict[float, float] = {}
    if not control_usage.empty:
        cu = control_usage.copy()
        cu["relative_s"] = cu["first_control_consume_ns"].apply(
            lambda x: ns_to_relative_s(x, origin_ns)
        )
        cu["time_bin_s"] = cu["relative_s"].apply(lambda x: _time_bin(x, bin_s))
        for tb, grp in cu.groupby("time_bin_s"):
            reuse_by_bin[float(tb)] = _quantile(grp["control_reuse_count"], 0.95)

    planning_by_bin: dict[float, tuple[float, float]] = {}
    if not planning.empty:
        for tb, grp in planning.groupby("time_bin_s"):
            lat = grp["latency_ms"]
            planning_by_bin[float(tb)] = (_quantile(lat, 0.50), _quantile(lat, 0.95))

    bins = sorted(e2e["time_bin_s"].dropna().unique())
    rows: list[dict] = []
    rt_thr = LATENCY_ANOMALY_RT_MS
    age_thr = TIME_BIN_CONFIG.get("data_age_anomaly_ms", 500.0)

    for tb in bins:
        grp = e2e[e2e["time_bin_s"] == tb]
        comp = grp[grp["complete_path"].astype(str).isin(("1", "True", "true"))]
        rt_col = "reaction_full_ms" if "reaction_full_ms" in comp.columns else "reaction_time_ms"
        rt = pd.to_numeric(comp.get(rt_col, pd.Series(dtype=float)), errors="coerce")
        rt_pipe = pd.to_numeric(
            comp.get("reaction_time_ms", comp.get("reaction_pipeline_ms", pd.Series(dtype=float))),
            errors="coerce",
        )
        age_col = "data_age_ms" if "data_age_ms" in comp.columns else "data_lifetime_ms"
        age = pd.to_numeric(comp.get(age_col, pd.Series(dtype=float)), errors="coerce")
        ingress = pd.to_numeric(grp.get("ingress_ms", pd.Series(dtype=float)), errors="coerce")
        pt = planning_by_bin.get(float(tb), (float("nan"), float("nan")))
        rows.append(
            {
                "time_bin_s": float(tb),
                "sample_count": len(grp),
                "complete_count": len(comp),
                "rt_p50": _quantile(rt, 0.50),
                "rt_p95": _quantile(rt, 0.95),
                "rt_p99": _quantile(rt, 0.99),
                "rt_pipeline_p50": _quantile(rt_pipe, 0.50),
                "rt_pipeline_p95": _quantile(rt_pipe, 0.95),
                "data_age_p50": _quantile(age, 0.50),
                "data_age_p95": _quantile(age, 0.95),
                "data_age_p99": _quantile(age, 0.99),
                "ingress_p50": _quantile(ingress, 0.50),
                "ingress_p95": _quantile(ingress, 0.95),
                "ingress_p99": _quantile(ingress, 0.99),
                "planning_total_p50": pt[0],
                "planning_total_p95": pt[1],
                "planning_wait_p95": plan_wait.get(float(tb), float("nan")),
                "reuse_p95": reuse_by_bin.get(float(tb), float("nan")),
                "anomaly_count_rt": int((rt > rt_thr).sum()) if not rt.empty else 0,
                "anomaly_count_age": int((age > age_thr).sum()) if not age.empty else 0,
            }
        )

    if not rows:
        return pd.DataFrame(columns=LATENCY_TIMELINE_COLS)
    return pd.DataFrame(rows)[LATENCY_TIMELINE_COLS].sort_values("time_bin_s").reset_index(drop=True)


def _stage_counts_json(grp: pd.DataFrame) -> str:
    if grp.empty:
        return "{}"
    counts = grp.groupby("break_stage").size().to_dict()
    return "{" + ", ".join(f"{k}:{v}" for k, v in sorted(counts.items())) + "}"


def build_latency_drop_alignment_table(
    latency_timeline: pd.DataFrame,
    drop_event: pd.DataFrame,
    bin_s: float | None = None,
) -> pd.DataFrame:
    """Align drop timeline with latency bins; tag corr and lead/lag."""
    bin_s = bin_s or TIME_BIN_S
    if latency_timeline.empty:
        return pd.DataFrame(columns=ALIGNMENT_COLS)

    lt = latency_timeline.copy()
    drop_by_bin: dict[float, pd.DataFrame] = {}
    if not drop_event.empty:
        de = drop_event.copy()
        de = de[~de["is_startup"].astype(str).isin(("1", "True", "true"))]
        de["time_bin_s"] = de["relative_s"].apply(lambda x: _time_bin(x, bin_s))
        for tb, grp in de.groupby("time_bin_s"):
            drop_by_bin[float(tb)] = grp

    rt_median = float(pd.to_numeric(lt["rt_p95"], errors="coerce").median())
    age_median = float(pd.to_numeric(lt["data_age_p95"], errors="coerce").median())
    drop_median = 0.0
    if drop_by_bin:
        drop_counts = [len(v) for v in drop_by_bin.values()]
        drop_median = float(pd.Series(drop_counts).median()) if drop_counts else 0.0

    rows: list[dict] = []
    prev_drop_high = False
    for _, r in lt.iterrows():
        tb = float(r["time_bin_s"])
        drops = drop_by_bin.get(tb, pd.DataFrame())
        drop_n = len(drops)
        gap_max = float("nan")
        missed_sum = 0
        if not drops.empty:
            gap = pd.to_numeric(drops["gap_ms"], errors="coerce").dropna()
            gap_max = round(float(gap.max()), 3) if not gap.empty else float("nan")
            missed_sum = int(
                pd.to_numeric(drops["missed_period_count"], errors="coerce").fillna(0).sum()
            )

        rt_p95 = float(r.get("rt_p95", float("nan")))
        age_p95 = float(r.get("data_age_p95", float("nan")))
        rt_high = pd.notna(rt_p95) and rt_p95 > rt_median * 1.2
        age_high = pd.notna(age_p95) and age_p95 > age_median * 1.2
        drop_high = drop_n > max(drop_median, 1)

        corr_tag = "none"
        if drop_high and (rt_high or age_high):
            corr_tag = "drop_and_latency_high"
        elif drop_high:
            corr_tag = "drop_only"
        elif rt_high or age_high:
            corr_tag = "latency_only"

        lead_lag = "coincident"
        if drop_high and not (rt_high or age_high) and prev_drop_high:
            lead_lag = "drop_leads_latency"
        elif (rt_high or age_high) and not drop_high:
            lead_lag = "latency_leads_drop"
        prev_drop_high = drop_high

        rows.append(
            {
                "time_bin_s": tb,
                "drop_count_total": drop_n,
                "drop_count_by_stage": _stage_counts_json(drops),
                "missed_period_sum": missed_sum,
                "gap_ms_max": gap_max,
                "rt_p95": rt_p95,
                "data_age_p95": age_p95,
                "planning_total_p95": float(r.get("planning_total_p95", float("nan"))),
                "planning_wait_p95": float(r.get("planning_wait_p95", float("nan"))),
                "reuse_p95": float(r.get("reuse_p95", float("nan"))),
                "corr_tag": corr_tag,
                "lead_lag_tag": lead_lag,
            }
        )

    return pd.DataFrame(rows)[ALIGNMENT_COLS]


def compute_timeline_correlations(alignment: pd.DataFrame) -> pd.DataFrame:
    """Pearson correlation between drop_count and latency p95 columns."""
    cols = ["metric_a", "metric_b", "correlation", "sample_bins"]
    if alignment.empty or len(alignment) < 3:
        return pd.DataFrame(columns=cols)

    pairs = [
        ("drop_count_total", "rt_p95"),
        ("drop_count_total", "data_age_p95"),
        ("drop_count_total", "planning_total_p95"),
        ("drop_count_total", "planning_wait_p95"),
        ("drop_count_total", "reuse_p95"),
    ]
    rows: list[dict] = []
    for a, b in pairs:
        if a not in alignment.columns or b not in alignment.columns:
            continue
        x = pd.to_numeric(alignment[a], errors="coerce")
        y = pd.to_numeric(alignment[b], errors="coerce")
        valid = x.notna() & y.notna()
        if valid.sum() < 3:
            continue
        corr = float(x[valid].corr(y[valid], method="pearson"))
        rows.append(
            {
                "metric_a": a,
                "metric_b": b,
                "correlation": round(corr, 4),
                "sample_bins": int(valid.sum()),
            }
        )
    return pd.DataFrame(rows)
