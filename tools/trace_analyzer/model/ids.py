"""Trace identity helpers (string IDs, no float64)."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.model.schema import ID_COLS_AS_STR

ZERO_ID = "0"


def assert_no_float_id_cols(df: pd.DataFrame, table_name: str) -> None:
    """Fail fast if identity columns were coerced to float."""
    for col in ID_COLS_AS_STR:
        if col not in df.columns:
            continue
        dtype = str(df[col].dtype)
        if dtype.startswith("float"):
            raise RuntimeError(
                f"{table_name}.{col} has dtype {dtype}; "
                "trace identity must stay string (64-bit IDs exceed float precision)."
            )


def coerce_id_str(value: pd.Series | str | int) -> pd.Series | str:
    """Normalize identity value(s) to string; empty/NaN -> '0'."""
    if isinstance(value, pd.Series):
        s = value.astype(str).str.strip()
        return s.replace(
            {"": ZERO_ID, "nan": ZERO_ID, "NaN": ZERO_ID, "<NA>": ZERO_ID, "None": ZERO_ID}
        )
    text = str(value).strip()
    if text in ("", "nan", "NaN", "<NA>", "None"):
        return ZERO_ID
    return text


def is_nonzero_id(series: pd.Series) -> pd.Series:
    return coerce_id_str(series) != ZERO_ID


def id_set(df: pd.DataFrame, col: str) -> set[str]:
    if df.empty or col not in df.columns:
        return set()
    return set(coerce_id_str(df[col]).unique()) - {ZERO_ID}
