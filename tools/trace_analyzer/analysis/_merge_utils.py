"""Helpers for pairing rows after merge without fragile idxmin/loc indexing."""

from __future__ import annotations

import pandas as pd


def pick_min_latency_per_group(
    merged: pd.DataFrame,
    group_cols: list[str],
    latency_col: str,
) -> pd.DataFrame:
    """
    Keep the row with minimum latency_col within each group.

    Uses sort + drop_duplicates instead of groupby().idxmin().loc[], which can
    raise 'Cannot index with multidimensional key' on large frames / older pandas.
    """
    if merged.empty:
        return merged
    work = merged.reset_index(drop=True)
    work = work.sort_values(latency_col, kind="mergesort")
    return work.drop_duplicates(subset=group_cols, keep="first").copy()
