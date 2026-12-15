"""Resolve configured stage periods, with trace inference as an explicit opt-in."""

from __future__ import annotations

import numpy as np
import pandas as pd

from trace_analyzer.config import FALLBACK_PERIOD_MS, FUSION_MODULE, STARTUP_UNSTABLE_DURATION_S

# CLI shorthand: --hz planning=10  ->  planning_internal
_STAGE_ALIASES: dict[str, str] = {
    "planning": "planning_internal",
    "prediction": "prediction_to_planning",
    "control": "control_consume_or_reuse",
    "fusion": "fusion_to_prediction",
    "sensor": "sensor_to_fusion",
}


def _canonical_stage(name: str) -> str:
    return _STAGE_ALIASES.get(name.strip(), name.strip())

# break_stage -> (events module, phase for inter-arrival)
_INFER_FROM_EVENTS: dict[str, tuple[str, str]] = {
    "planning_internal": ("planning", "proc_enter"),
    "planning_to_control": ("planning", "output_pub"),
    "prediction_to_planning": ("prediction", "output_pub"),
    "fusion_to_prediction": (FUSION_MODULE, "output_pub"),
    "control_consume_or_reuse": ("control", "proc_enter"),
    "sensor_to_fusion": ("perception.pointcloud_preprocess", "proc_enter"),
}

RUN_PERIODS_COLS = [
    "stage",
    "period_ms",
    "hz",
    "deadline_ms",
    "source",
    "sample_count",
]


def _median_interval_ms(
    mono: pd.Series,
    *,
    skip_first_s: float = STARTUP_UNSTABLE_DURATION_S,
    origin_ns: int = 0,
) -> tuple[float | None, int]:
    """Median inter-arrival (ms) after startup trim; returns (period_ms, n_intervals)."""
    t = pd.to_numeric(mono, errors="coerce").dropna().astype(np.int64)
    if origin_ns > 0 and skip_first_s > 0:
        cutoff = origin_ns + int(skip_first_s * 1e9)
        t = t[t >= cutoff]
    if len(t) < 3:
        return None, 0
    t = np.sort(t.values)
    diffs = np.diff(t) / 1e6
    diffs = diffs[(diffs >= 1.0) & (diffs <= 5000.0)]
    if len(diffs) < 2:
        return None, 0
    lo, hi = np.quantile(diffs, [0.05, 0.95])
    diffs = diffs[(diffs >= lo) & (diffs <= hi)]
    if len(diffs) < 1:
        return None, 0
    return round(float(np.median(diffs)), 3), int(len(diffs))


def infer_periods_from_trace(
    events: pd.DataFrame,
    origin_ns: int = 0,
) -> dict[str, tuple[float, int]]:
    """stage -> (period_ms, sample_count)."""
    out: dict[str, tuple[float, int]] = {}
    if events.empty:
        return out

    for stage, (module, phase) in _INFER_FROM_EVENTS.items():
        sub = events[(events["module"] == module) & (events["phase"] == phase)]
        period, n = _median_interval_ms(sub["mono_ns"], origin_ns=origin_ns)
        if period is not None:
            out[stage] = (period, n)

    # default = median of chain stages (planning-ish), else fallback
    chain = [
        out[k][0]
        for k in (
            "fusion_to_prediction",
            "prediction_to_planning",
            "planning_internal",
        )
        if k in out
    ]
    if chain:
        out["default"] = (round(float(np.median(chain)), 3), sum(out[k][1] for k in out if k != "default"))
    return out


def parse_hz_args(items: list[str]) -> dict[str, float]:
    """Parse ['planning=10', 'control=100'] -> stage -> period_ms."""
    out: dict[str, float] = {}
    for item in items:
        if "=" not in item:
            continue
        key, val = item.split("=", 1)
        key = _canonical_stage(key)
        hz = float(val.strip())
        if hz <= 0:
            continue
        out[key] = round(1000.0 / hz, 3)
    return out


def parse_period_ms_args(items: list[str]) -> dict[str, float]:
    out: dict[str, float] = {}
    for item in items:
        if "=" not in item:
            continue
        key, val = item.split("=", 1)
        out[_canonical_stage(key)] = float(val.strip())
    return out


def resolve_run_periods(
    events: pd.DataFrame,
    origin_ns: int,
    *,
    hz_overrides: dict[str, float] | None = None,
    period_overrides: dict[str, float] | None = None,
    deadline_factor: float = 1.0,
    infer_from_trace: bool = False,
) -> tuple[dict[str, float], pd.DataFrame]:
    """
    Build final period_ms per stage.

    Default: use FALLBACK_PERIOD_MS (100ms for the 10Hz chain, 10ms for
    control).  Trace inference is used only when infer_from_trace=True.

    Priority: --period-ms > --hz > optional trace inference > configured default.
    deadline_ms = period_ms * deadline_factor (one-period budget by default).
    """
    inferred = infer_periods_from_trace(events, origin_ns) if infer_from_trace else {}
    hz_overrides = hz_overrides or {}
    period_overrides = period_overrides or {}

    all_stages = set(_INFER_FROM_EVENTS) | set(inferred) | set(hz_overrides) | set(period_overrides)
    all_stages.add("default")

    periods: dict[str, float] = {}
    rows: list[dict] = []

    for stage in sorted(all_stages):
        source = "configured_default"
        period = FALLBACK_PERIOD_MS.get(stage, FALLBACK_PERIOD_MS["default"])
        sample_count = 0

        if stage in inferred:
            period, sample_count = inferred[stage]
            source = "inferred"
        if stage in hz_overrides:
            period = hz_overrides[stage]
            source = "hz_cli"
        if stage in period_overrides:
            period = period_overrides[stage]
            source = "period_ms_cli"

        periods[stage] = period
        rows.append(
            {
                "stage": stage,
                "period_ms": period,
                "hz": round(1000.0 / period, 2) if period > 0 else float("nan"),
                "deadline_ms": round(period * deadline_factor, 3),
                "source": source,
                "sample_count": sample_count,
            }
        )

    return periods, pd.DataFrame(rows)[RUN_PERIODS_COLS]


def period_for(stage: str, periods: dict[str, float]) -> float:
    return periods.get(stage) or periods.get("default") or FALLBACK_PERIOD_MS["default"]


def build_deadline_miss_summary(
    module_phase: pd.DataFrame,
    periods: dict[str, float],
    deadline_factor: float = 1.0,
) -> pd.DataFrame:
    """Miss rate vs resolved configured/overridden period deadline."""
    module_stage = {
        "planning": "planning_internal",
        "prediction": "prediction_to_planning",
        "control": "control_consume_or_reuse",
        FUSION_MODULE: "fusion_to_prediction",
    }
    cols = ["module", "phase_label", "period_ms", "deadline_ms", "eligible_count", "miss_count", "miss_rate"]
    if module_phase.empty:
        return pd.DataFrame(columns=cols)

    rows: list[dict] = []
    for (module, label), grp in module_phase.groupby(["module", "phase_label"]):
        stage = module_stage.get(str(module), "default")
        period = period_for(stage, periods)
        deadline = period * deadline_factor
        lat = pd.to_numeric(grp["latency_ms"], errors="coerce").dropna()
        if lat.empty:
            continue
        miss = int((lat > deadline).sum())
        rows.append(
            {
                "module": module,
                "phase_label": label,
                "period_ms": period,
                "deadline_ms": round(deadline, 3),
                "eligible_count": len(lat),
                "miss_count": miss,
                "miss_rate": round(miss / len(lat), 4),
            }
        )
    return pd.DataFrame(rows)
