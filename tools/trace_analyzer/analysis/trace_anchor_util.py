"""Join trace_anchor rows by trace_id for offline pipeline/full latency."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.model.ids import ZERO_ID, coerce_id_str


def build_anchor_index(anchors: pd.DataFrame) -> dict[str, dict]:
    """Map trace_id -> {ingress_ms, preproc_enter_ns, sensor_time_sec, ...}."""
    out: dict[str, dict] = {}
    if anchors.empty:
        return out
    for _, row in anchors.iterrows():
        tid = coerce_id_str(row.get("trace_id", ZERO_ID))
        if tid == ZERO_ID:
            continue
        out[tid] = {
            "ingress_ms": float(pd.to_numeric(row.get("ingress_ms", 0), errors="coerce") or 0.0),
            "preproc_enter_ns": int(
                pd.to_numeric(row.get("preproc_enter_ns", 0), errors="coerce") or 0
            ),
            "sensor_time_sec": float(
                pd.to_numeric(row.get("sensor_time_sec", 0), errors="coerce") or 0.0
            ),
            "sensor_kind": str(row.get("sensor_kind", "") or ""),
            "sensor_id": str(row.get("sensor_id", "") or ""),
            "data_ts_ns": int(pd.to_numeric(row.get("data_ts_ns", 0), errors="coerce") or 0),
        }
    return out


def lookup_anchor(anchor_index: dict[str, dict], trace_id: str) -> dict:
    return anchor_index.get(coerce_id_str(trace_id), {})


def add_full_ms(pipeline_ms: float, ingress_ms: float) -> float:
    """Combine pre-preprocess ingress age with one mono pipeline span.

    This is not a sum of per-stage FRAME_STATISTICS cur_latency values.
    """
    if pd.isna(pipeline_ms):
        return float("nan")
    ing = 0.0 if pd.isna(ingress_ms) else float(ingress_ms)
    return round(float(pipeline_ms) + ing, 3)


def pipeline_ms_from_mono(end_mono_ns: int, preproc_enter_ns: int) -> float:
    if end_mono_ns <= 0 or preproc_enter_ns <= 0 or end_mono_ns < preproc_enter_ns:
        return float("nan")
    return round((end_mono_ns - preproc_enter_ns) / 1e6, 3)
