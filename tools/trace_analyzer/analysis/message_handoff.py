"""Inter-module message handoff latency from message_context (mono_ns - mono_ns)."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.analysis._merge_utils import pick_min_latency_per_group
from trace_analyzer.config import CHANNEL_EDGES, HANDOFF_MAX_MS
from trace_analyzer.model.ids import is_nonzero_id

_SRC_KEEP = ["trace_id", "event_id", "mono_ns", "channel", "output_seq", "data_ts_ns"]
_DST_KEEP = ["trace_id", "event_id", "mono_ns", "channel", "input_seq", "data_ts_ns"]

REASON_NO_DST = "no_dst_in"
REASON_EXCEED = "exceed_window"
REASON_ORDER = "timestamp_order_error"

_UNMATCHED_COLS = [
    "edge_name",
    "reason",
    "trace_id",
    "event_id_src",
    "mono_ns_src",
    "handoff_ms",
    "max_window_ms",
]

_MATCHED_COLS = [
    "edge_name",
    "trace_id",
    "event_id_src",
    "event_id_dst",
    "mono_ns_src",
    "mono_ns_dst",
    "handoff_ms",
    "max_window_ms",
    "channel_src",
    "channel_dst",
    "output_seq_src",
    "input_seq_dst",
    "data_ts_ns_src",
    "data_ts_ns_dst",
]


def _prepare_src(df: pd.DataFrame) -> pd.DataFrame:
    out = df[_SRC_KEEP].copy()
    return out.rename(
        columns={
            "event_id": "event_id_src",
            "mono_ns": "mono_ns_src",
            "channel": "channel_src",
            "output_seq": "output_seq_src",
            "data_ts_ns": "data_ts_ns_src",
        }
    )


def _prepare_dst(df: pd.DataFrame) -> pd.DataFrame:
    out = df[_DST_KEEP].copy()
    return out.rename(
        columns={
            "event_id": "event_id_dst",
            "mono_ns": "mono_ns_dst",
            "channel": "channel_dst",
            "input_seq": "input_seq_dst",
            "data_ts_ns": "data_ts_ns_dst",
        }
    )


def _unmatched_frame(
    src_rows: pd.DataFrame,
    edge_name: str,
    reason: str,
    max_ms: float,
) -> pd.DataFrame:
    if src_rows.empty:
        return pd.DataFrame(columns=_UNMATCHED_COLS)
    um = src_rows.copy()
    um["edge_name"] = edge_name
    um["reason"] = reason
    um["handoff_ms"] = float("nan")
    um["max_window_ms"] = max_ms
    return um[_UNMATCHED_COLS]


def _handoff_stats(
    detail: pd.DataFrame, unmatched: pd.DataFrame
) -> pd.DataFrame:
    cols = [
        "edge_name",
        "count",
        "unique_trace_id",
        "p50_ms",
        "p90_ms",
        "p99_ms",
        "max_ms",
        "lost_count",
        "exceed_window_count",
        "negative_handoff_count",
        "negative_handoff_rate",
    ]
    edge_names: set[str] = set()
    if not detail.empty:
        edge_names.update(detail["edge_name"].astype(str).unique())
    if not unmatched.empty:
        edge_names.update(unmatched["edge_name"].astype(str).unique())

    rows = []
    for edge_name in sorted(edge_names):
        grp = (
            detail[detail["edge_name"] == edge_name]
            if not detail.empty
            else pd.DataFrame()
        )
        um = (
            unmatched[unmatched["edge_name"] == edge_name]
            if not unmatched.empty
            else pd.DataFrame()
        )
        lost = int((um["reason"] == REASON_NO_DST).sum()) if not um.empty else 0
        exceed = int((um["reason"] == REASON_EXCEED).sum()) if not um.empty else 0
        neg = int((um["reason"] == REASON_ORDER).sum()) if not um.empty else 0
        denom = int(len(grp)) + lost + exceed + neg
        neg_rate = (neg / denom) if denom else 0.0
        if grp.empty:
            rows.append(
                {
                    "edge_name": edge_name,
                    "count": 0,
                    "unique_trace_id": 0,
                    "p50_ms": float("nan"),
                    "p90_ms": float("nan"),
                    "p99_ms": float("nan"),
                    "max_ms": float("nan"),
                    "lost_count": lost,
                    "exceed_window_count": exceed,
                    "negative_handoff_count": neg,
                    "negative_handoff_rate": round(neg_rate, 4),
                }
            )
            continue
        lat = grp["handoff_ms"]
        rows.append(
            {
                "edge_name": edge_name,
                "count": len(grp),
                "unique_trace_id": int(grp["trace_id"].nunique()),
                "p50_ms": round(float(lat.quantile(0.50)), 3),
                "p90_ms": round(float(lat.quantile(0.90)), 3),
                "p99_ms": round(float(lat.quantile(0.99)), 3),
                "max_ms": round(float(lat.max()), 3),
                "lost_count": lost,
                "exceed_window_count": exceed,
                "negative_handoff_count": neg,
                "negative_handoff_rate": round(neg_rate, 4),
            }
        )
    return pd.DataFrame(rows, columns=cols)


def _match_edge(
    messages: pd.DataFrame,
    edge_cfg: dict[str, str],
) -> tuple[pd.DataFrame, pd.DataFrame]:
    edge_name = edge_cfg["name"]
    max_ms = HANDOFF_MAX_MS.get(edge_name, 200.0)
    max_ns = int(max_ms * 1e6)

    src_raw = messages[
        (messages["module"] == edge_cfg["src_module"])
        & (messages["edge"] == "out")
        & (messages["channel"] == edge_cfg["src_channel"])
        & is_nonzero_id(messages["trace_id"])
    ]
    dst_raw = messages[
        (messages["module"] == edge_cfg["dst_module"])
        & (messages["edge"] == "in")
        & (messages["channel"] == edge_cfg["dst_channel"])
        & is_nonzero_id(messages["trace_id"])
    ]

    if src_raw.empty:
        return pd.DataFrame(columns=_MATCHED_COLS), pd.DataFrame(
            columns=_UNMATCHED_COLS
        )

    src = _prepare_src(src_raw)
    if dst_raw.empty:
        return (
            pd.DataFrame(columns=_MATCHED_COLS),
            _unmatched_frame(src, edge_name, REASON_NO_DST, max_ms),
        )

    dst = _prepare_dst(dst_raw)
    merged = src.merge(dst, on="trace_id", how="inner")
    unmatched_parts: list[pd.DataFrame] = []

    no_pair = src[~src["event_id_src"].isin(set(merged["event_id_src"]))]
    if not no_pair.empty:
        unmatched_parts.append(
            _unmatched_frame(no_pair, edge_name, REASON_NO_DST, max_ms)
        )

    if merged.empty:
        unmatched = (
            pd.concat(unmatched_parts, ignore_index=True)
            if unmatched_parts
            else pd.DataFrame(columns=_UNMATCHED_COLS)
        )
        return pd.DataFrame(columns=_MATCHED_COLS), unmatched

    merged = merged.copy()
    merged["handoff_ns"] = merged["mono_ns_dst"] - merged["mono_ns_src"]
    merged["handoff_ms"] = merged["handoff_ns"] / 1e6

    nonneg = merged[merged["handoff_ns"] >= 0]
    neg = merged[merged["handoff_ns"] < 0]

    nonneg_src = set(nonneg["event_id_src"].unique()) if not nonneg.empty else set()
    only_neg_src = (
        set(neg["event_id_src"].unique()) - nonneg_src if not neg.empty else set()
    )
    if only_neg_src:
        only_neg_rows = src[src["event_id_src"].isin(only_neg_src)].copy()
        neg_best = pick_min_latency_per_group(
            neg[neg["event_id_src"].isin(only_neg_src)],
            ["trace_id", "event_id_src"],
            "handoff_ns",
        )
        handoff_map = {
            str(r["event_id_src"]): float(r["handoff_ms"])
            for _, r in neg_best.iterrows()
        }
        um = only_neg_rows.copy()
        um["edge_name"] = edge_name
        um["reason"] = REASON_ORDER
        um["handoff_ms"] = um["event_id_src"].map(
            lambda eid: handoff_map.get(str(eid), float("nan"))
        )
        um["max_window_ms"] = max_ms
        unmatched_parts.append(um[_UNMATCHED_COLS])

    best = pd.DataFrame()
    if not nonneg.empty:
        within = nonneg[nonneg["handoff_ns"] <= max_ns]
        exceed = nonneg[nonneg["handoff_ns"] > max_ns]
        if not within.empty:
            best = pick_min_latency_per_group(
                within, ["trace_id", "event_id_src"], "handoff_ns"
            )
        matched_src = (
            set(best["event_id_src"].unique()) if not best.empty else set()
        )
        if not exceed.empty:
            exceed_only = exceed[~exceed["event_id_src"].isin(matched_src)]
            if not exceed_only.empty:
                exceed_best = pick_min_latency_per_group(
                    exceed_only, ["trace_id", "event_id_src"], "handoff_ns"
                )
                um = exceed_best.copy()
                um["edge_name"] = edge_name
                um["reason"] = REASON_EXCEED
                um["max_window_ms"] = max_ms
                unmatched_parts.append(um[_UNMATCHED_COLS])

    if not best.empty:
        best = best.copy()
        best["handoff_ms"] = best["handoff_ns"] / 1e6
        best["edge_name"] = edge_name
        best["max_window_ms"] = max_ms
        matched = best.reindex(columns=_MATCHED_COLS)
    else:
        matched = pd.DataFrame(columns=_MATCHED_COLS)

    unmatched = (
        pd.concat(unmatched_parts, ignore_index=True)
        if unmatched_parts
        else pd.DataFrame(columns=_UNMATCHED_COLS)
    )
    return matched, unmatched


def analyze_message_handoff(
    messages: pd.DataFrame,
) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    if messages.empty:
        empty = pd.DataFrame()
        return empty, empty, empty

    matched_parts: list[pd.DataFrame] = []
    unmatched_parts: list[pd.DataFrame] = []

    for edge_cfg in CHANNEL_EDGES:
        matched, unmatched = _match_edge(messages, edge_cfg)
        if not matched.empty:
            matched_parts.append(matched)
        if not unmatched.empty:
            unmatched_parts.append(unmatched)

    detail_df = (
        pd.concat(matched_parts, ignore_index=True) if matched_parts else pd.DataFrame()
    )
    unmatched_df = (
        pd.concat(unmatched_parts, ignore_index=True)
        if unmatched_parts
        else pd.DataFrame()
    )

    stats_df = _handoff_stats(detail_df, unmatched_df)
    return detail_df, unmatched_df, stats_df


HANDOFF_TABLE_COLS = [
    "edge_name",
    "src_module",
    "dst_module",
    "channel",
    "trace_id",
    "mono_ns_src",
    "mono_ns_dst",
    "handoff_ms",
    "matched",
    "unmatched_reason",
    "event_id_src",
    "event_id_dst",
]


def build_message_handoff_table(
    messages: pd.DataFrame,
) -> tuple[pd.DataFrame, pd.DataFrame]:
    """
    SOP message_handoff_table: matched + unmatched in one table.
    Returns (handoff_table, handoff_stats).
    """
    detail, unmatched, stats = analyze_message_handoff(messages)
    edge_map = {e["name"]: e for e in CHANNEL_EDGES}
    parts: list[pd.DataFrame] = []

    if not detail.empty:
        m = detail.copy()
        m["matched"] = 1
        m["unmatched_reason"] = ""
        m["src_module"] = m["edge_name"].map(
            lambda x: edge_map.get(x, {}).get("src_module", "")
        )
        m["dst_module"] = m["edge_name"].map(
            lambda x: edge_map.get(x, {}).get("dst_module", "")
        )
        m["channel"] = m.get("channel_src", m.get("channel_dst", ""))
        parts.append(m)

    if not unmatched.empty:
        u = unmatched.copy()
        u["matched"] = 0
        u["unmatched_reason"] = u["reason"]
        u["mono_ns_dst"] = 0
        u["event_id_dst"] = ""
        u["src_module"] = u["edge_name"].map(
            lambda x: edge_map.get(x, {}).get("src_module", "")
        )
        u["dst_module"] = u["edge_name"].map(
            lambda x: edge_map.get(x, {}).get("dst_module", "")
        )
        u["channel"] = u["edge_name"].map(
            lambda x: edge_map.get(x, {}).get("src_channel", "")
        )
        parts.append(u)

    if not parts:
        return pd.DataFrame(columns=HANDOFF_TABLE_COLS), stats

    table = pd.concat(parts, ignore_index=True, sort=False)
    for col in HANDOFF_TABLE_COLS:
        if col not in table.columns:
            table[col] = (
                ""
                if col in ("unmatched_reason", "event_id_src", "event_id_dst")
                else 0
            )
    table = table[HANDOFF_TABLE_COLS]
    return table, stats
