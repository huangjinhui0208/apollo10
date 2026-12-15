"""Load events / message_context / fusion_inputs from a perf_trace run directory."""

from __future__ import annotations

from pathlib import Path

import pandas as pd

from trace_analyzer.model.ids import assert_no_float_id_cols
from trace_analyzer.model.normalize import (
    merge_run_id,
    normalize_events,
    normalize_fusion,
    normalize_messages,
    normalize_trace_anchor,
)
from trace_analyzer.model.schema import ID_COLS_AS_STR


def read_csv_safe(path: Path) -> pd.DataFrame:
    """
    Read CSV with identity columns as string first.

    Prevents pandas from inferring large 64-bit trace IDs as float64.
    """
    df = pd.read_csv(path, dtype=str, keep_default_na=False, low_memory=False)
    assert_no_float_id_cols(df, path.name)
    return df


def read_table_dir(path: Path) -> pd.DataFrame:
    """Read all CSV shards under path (non-recursive)."""
    if not path.is_dir():
        return pd.DataFrame()

    files = sorted(path.glob("*.csv"))
    if not files:
        return pd.DataFrame()

    parts = [read_csv_safe(f) for f in files]
    out = pd.concat(parts, ignore_index=True)
    for col in ID_COLS_AS_STR:
        if col in out.columns:
            assert_no_float_id_cols(out, str(path))
    return out


def load_run(
    run_dir: str | Path,
) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    """
    Load narrow tables from a run directory.

    Expected layout:
      <run_dir>/events/*.csv
      <run_dir>/message_context/*.csv
      <run_dir>/fusion_inputs/*.csv
      <run_dir>/trace_anchor/*.csv
    """
    run = Path(run_dir)
    run_id = run.name

    events = normalize_events(read_table_dir(run / "events"))
    messages = normalize_messages(read_table_dir(run / "message_context"))
    fusion = normalize_fusion(read_table_dir(run / "fusion_inputs"))
    anchors = normalize_trace_anchor(read_table_dir(run / "trace_anchor"))

    merge_run_id([events, messages, fusion, anchors], run_id)
    return events, messages, fusion, anchors
