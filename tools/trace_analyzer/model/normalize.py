"""Type conversion and null handling for loaded DataFrames."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.model.ids import (
    ZERO_ID,
    assert_no_float_id_cols,
    coerce_id_str,
)
from trace_analyzer.model.schema import (
    BOOL_COLUMNS,
    EVENTS_COLUMNS,
    FUSION_INPUTS_COLUMNS,
    ID_COLS_AS_STR,
    INT32_COLS,
    INT64_COLS,
    MESSAGE_CONTEXT_COLUMNS,
    TRACE_ANCHOR_COLUMNS,
)


def _coerce_int64(series: pd.Series) -> pd.Series:
    return pd.to_numeric(series, errors="coerce").fillna(0).astype("int64")


def _coerce_int32(series: pd.Series) -> pd.Series:
    return pd.to_numeric(series, errors="coerce").fillna(0).astype("int64")


def _coerce_bool(series: pd.Series) -> pd.Series:
    if series.dtype == bool:
        return series.fillna(False)
    lowered = series.astype(str).str.lower()
    return lowered.isin({"true", "1", "yes"}).fillna(False)


def normalize_table(df: pd.DataFrame, expected_columns: list[str]) -> pd.DataFrame:
    if df.empty:
        return pd.DataFrame(columns=expected_columns)

    out = df.copy()
    for col in expected_columns:
        if col not in out.columns:
            if col in ID_COLS_AS_STR:
                out[col] = ZERO_ID
            elif col in INT64_COLS or col in INT32_COLS:
                out[col] = 0
            else:
                out[col] = ""

    for col in ID_COLS_AS_STR:
        if col in out.columns:
            out[col] = coerce_id_str(out[col])

    for col in INT64_COLS:
        if col in out.columns:
            out[col] = _coerce_int64(out[col])

    for col in INT32_COLS:
        if col in out.columns:
            out[col] = _coerce_int32(out[col])

    for col in BOOL_COLUMNS:
        if col in out.columns:
            out[col] = _coerce_bool(out[col])

    for col in ("module", "phase", "edge", "channel", "sensor", "sensor_kind", "schema_version"):
        if col in out.columns:
            out[col] = out[col].fillna("").astype(str)

    if "run_id" in out.columns:
        out["run_id"] = out["run_id"].fillna("").astype(str)

    # Legacy fusion_inputs columns (optional; metrics computed in analyzer).
    for legacy_col in ("age_ms", "pipeline_ms"):
        if legacy_col in out.columns:
            out[legacy_col] = pd.to_numeric(out[legacy_col], errors="coerce").fillna(0.0)

    if "ingress_ms" in out.columns:
        out["ingress_ms"] = pd.to_numeric(out["ingress_ms"], errors="coerce").fillna(0.0)

    if "sensor_time_sec" in out.columns:
        out["sensor_time_sec"] = pd.to_numeric(out["sensor_time_sec"], errors="coerce").fillna(0.0)

    return out


def normalize_events(df: pd.DataFrame) -> pd.DataFrame:
    out = normalize_table(df, EVENTS_COLUMNS)
    assert_no_float_id_cols(out, "events")
    return out


def normalize_messages(df: pd.DataFrame) -> pd.DataFrame:
    out = normalize_table(df, MESSAGE_CONTEXT_COLUMNS)
    assert_no_float_id_cols(out, "message_context")
    return out


def normalize_fusion(df: pd.DataFrame) -> pd.DataFrame:
    out = normalize_table(df, FUSION_INPUTS_COLUMNS)
    assert_no_float_id_cols(out, "fusion_inputs")
    return out


def normalize_trace_anchor(df: pd.DataFrame) -> pd.DataFrame:
    out = normalize_table(df, TRACE_ANCHOR_COLUMNS)
    assert_no_float_id_cols(out, "trace_anchor")
    return out


def merge_run_id(dfs: list[pd.DataFrame], run_id: str) -> None:
    for df in dfs:
        if df.empty:
            continue
        if "run_id" not in df.columns or (df["run_id"] == "").all():
            df["run_id"] = run_id
