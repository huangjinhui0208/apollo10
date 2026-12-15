"""Run-relative time axis (mono_ns origin -> relative_s)."""

from __future__ import annotations

import pandas as pd


def run_origin_mono_ns(
    events: pd.DataFrame,
    messages: pd.DataFrame | None = None,
) -> int:
    """Earliest mono_ns across events and message_context for this run."""
    candidates: list[int] = []
    if events is not None and not events.empty and "mono_ns" in events.columns:
        m = pd.to_numeric(events["mono_ns"], errors="coerce").dropna()
        if not m.empty:
            candidates.append(int(m.min()))
    if messages is not None and not messages.empty and "mono_ns" in messages.columns:
        m = pd.to_numeric(messages["mono_ns"], errors="coerce").dropna()
        if not m.empty:
            candidates.append(int(m.min()))
    return min(candidates) if candidates else 0


def ns_to_relative_s(ns: int | float, origin_ns: int) -> float:
    if origin_ns <= 0 or pd.isna(ns) or int(ns) <= 0:
        return float("nan")
    return round((int(ns) - origin_ns) / 1e9, 3)


def add_relative_s(
    df: pd.DataFrame,
    ns_col: str,
    origin_ns: int,
    out_col: str = "relative_s",
) -> pd.DataFrame:
    if df.empty or ns_col not in df.columns:
        return df
    out = df.copy()
    mono = pd.to_numeric(out[ns_col], errors="coerce")
    out[out_col] = mono.apply(lambda x: ns_to_relative_s(x, origin_ns))
    return out
