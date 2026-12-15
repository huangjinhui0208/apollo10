"""module_phase_table: module-internal phase latency (strict valid pairs only).

module / phase RT must come from CLOCK_MONOTONIC_RAW mono_ns enter→exit only.
Do not derive RT from FRAME_STATISTICS cur_latency (that field is cumulative
sensor data age at stage exit, not module runtime).

Never pair an unmatched phase boundary with a later cycle.  A phase is valid
only when its boundaries share the same non-zero trace_id, or (for modules
whose callback cycle is identified that way) the same positive proc_id.
"""

from __future__ import annotations

import pandas as pd

from trace_analyzer.config import (
    MAX_PHASE_LATENCY_MS,
    PHASE_PAIRS,
    PROC_ID_MODULES,
    PROC_ID_PHASE_LABELS,
    SCHED_PHASE,
    TRACE_ID_PHASE_LABELS,
)
from trace_analyzer.model.ids import ZERO_ID, coerce_id_str, is_nonzero_id

_DETAIL_COLS = [
    "module",
    "phase_label",
    "phase_pair",
    "join_key",
    "trace_id",
    "proc_id",
    "mono_ns_start",
    "mono_ns_end",
    "latency_ms",
    "latency_ns",
    "traced",
    "pair_method",
    "t_rel_s",
    "event_id_start",
    "event_id_end",
]


def _latency_stats(detail: pd.DataFrame) -> pd.DataFrame:
    cols = [
        "module",
        "phase_label",
        "phase_pair",
        "count",
        "traced_count",
        "mean_ms",
        "p50_ms",
        "p90_ms",
        "p99_ms",
        "max_ms",
    ]
    if detail.empty:
        return pd.DataFrame(columns=cols)

    rows = []
    for (module, phase_label), grp in detail.groupby(["module", "phase_label"]):
        lat = grp["latency_ms"]
        traced_n = int(grp["traced"].sum()) if "traced" in grp.columns else 0
        rows.append(
            {
                "module": module,
                "phase_label": phase_label,
                "phase_pair": grp["phase_pair"].iloc[0],
                "count": len(grp),
                "traced_count": traced_n,
                "mean_ms": round(float(lat.mean()), 3),
                "p50_ms": round(float(lat.quantile(0.50)), 3),
                "p90_ms": round(float(lat.quantile(0.90)), 3),
                "p99_ms": round(float(lat.quantile(0.99)), 3),
                "max_ms": round(float(lat.max()), 3),
            }
        )
    return pd.DataFrame(rows)


def _sched_t0_ns(mod_events: pd.DataFrame, module: str) -> int:
    sched = SCHED_PHASE.get(module, "proc_enter")
    sub = mod_events[mod_events["phase"] == sched]
    if sub.empty:
        sub = mod_events
    if sub.empty:
        return 0
    return int(pd.to_numeric(sub["mono_ns"], errors="coerce").min())


def _valid_latency_ms(start_ns: int, end_ns: int) -> float | None:
    if end_ns <= start_ns:
        return None
    ms = (end_ns - start_ns) / 1e6
    if ms <= 0 or ms >= MAX_PHASE_LATENCY_MS:
        return None
    return ms


def _detail_from_merged(
    merged: pd.DataFrame,
    module: str,
    phase_label: str,
    enter_ph: str,
    exit_ph: str,
    pair_method: str,
    t0_ns: int,
    join_col: str,
) -> pd.DataFrame:
    if merged.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)

    work = merged.copy()
    start_ns = pd.to_numeric(work["mono_ns_start"], errors="coerce")
    end_ns = pd.to_numeric(work["mono_ns_end"], errors="coerce")
    latency_ns = end_ns - start_ns
    valid = (
        start_ns.notna()
        & end_ns.notna()
        & (latency_ns > 0)
        & (latency_ns < MAX_PHASE_LATENCY_MS * 1e6)
    )
    if not valid.any():
        return pd.DataFrame(columns=_DETAIL_COLS)

    work = work.loc[valid].copy()
    start_ns = start_ns.loc[valid].astype("int64")
    end_ns = end_ns.loc[valid].astype("int64")
    latency_ns = latency_ns.loc[valid].astype("int64")

    if "trace_id_start" in work.columns:
        tid_start = coerce_id_str(work["trace_id_start"])
    else:
        tid_start = pd.Series(ZERO_ID, index=work.index, dtype=str)
    if "trace_id_end" in work.columns:
        tid_end = coerce_id_str(work["trace_id_end"])
    else:
        tid_end = pd.Series(ZERO_ID, index=work.index, dtype=str)

    proc_source = (
        work["proc_id"]
        if "proc_id" in work.columns
        else work.get(join_col, pd.Series(0, index=work.index))
    )
    proc_id = pd.to_numeric(proc_source, errors="coerce").fillna(0).astype("int64")
    if join_col == "proc_id":
        join_key = proc_id.astype(str)
    else:
        join_key = coerce_id_str(work[join_col])

    if pair_method == "trace_id":
        traced = (tid_start != ZERO_ID) & (tid_start == tid_end)
    else:
        traced = proc_id > 0

    event_start = (
        work["event_id_start"].fillna("").astype(str)
        if "event_id_start" in work.columns
        else pd.Series("", index=work.index, dtype=str)
    )
    event_end = (
        work["event_id_end"].fillna("").astype(str)
        if "event_id_end" in work.columns
        else pd.Series("", index=work.index, dtype=str)
    )
    relative_s = (
        ((start_ns - t0_ns) / 1e9).round(6)
        if t0_ns > 0
        else pd.Series(0.0, index=work.index)
    )

    detail = pd.DataFrame(
        {
            "module": module,
            "phase_label": phase_label,
            "phase_pair": f"{enter_ph}->{exit_ph}",
            "join_key": join_key,
            "trace_id": tid_start,
            "proc_id": proc_id,
            "mono_ns_start": start_ns,
            "mono_ns_end": end_ns,
            "latency_ms": (latency_ns / 1e6).round(3),
            "latency_ns": latency_ns,
            "traced": traced.astype(bool),
            "pair_method": pair_method,
            "t_rel_s": relative_s,
            "event_id_start": event_start,
            "event_id_end": event_end,
        }
    )
    return detail.reset_index(drop=True)[_DETAIL_COLS]


def _pair_trace_id(
    enter: pd.DataFrame,
    exit_: pd.DataFrame,
    module: str,
    phase_label: str,
    enter_ph: str,
    exit_ph: str,
    t0_ns: int,
) -> pd.DataFrame:
    enter_nz = enter[is_nonzero_id(enter["trace_id"])].copy()
    exit_nz = exit_[is_nonzero_id(exit_["trace_id"])].copy()
    if enter_nz.empty or exit_nz.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)
    enter_nz["_mono"] = pd.to_numeric(enter_nz["mono_ns"], errors="coerce")
    exit_nz["_mono"] = pd.to_numeric(exit_nz["mono_ns"], errors="coerce")
    enter_nz = enter_nz[enter_nz["_mono"].notna()].sort_values(
        "_mono", kind="stable"
    )
    exit_nz = exit_nz[exit_nz["_mono"].notna()].sort_values(
        "_mono", kind="stable"
    )
    # A trace may legitimately execute the same phase more than once (for
    # example, a planning QP primary attempt followed by a retry).  Pair those
    # occurrences in timestamp order.  If their counts differ, drop the whole
    # trace-id group rather than letting a missing boundary cross-pair with a
    # later invocation.
    enter_counts = enter_nz.groupby("trace_id", sort=False).size()
    exit_counts = exit_nz.groupby("trace_id", sort=False).size()
    complete_ids = enter_counts.index[
        enter_counts.eq(exit_counts.reindex(enter_counts.index, fill_value=0))
    ]
    if len(complete_ids) == 0:
        return pd.DataFrame(columns=_DETAIL_COLS)
    enter_occurrence = enter_nz[enter_nz["trace_id"].isin(complete_ids)].copy()
    exit_occurrence = exit_nz[exit_nz["trace_id"].isin(complete_ids)].copy()
    enter_occurrence["_occurrence"] = enter_occurrence.groupby(
        "trace_id", sort=False
    ).cumcount()
    exit_occurrence["_occurrence"] = exit_occurrence.groupby(
        "trace_id", sort=False
    ).cumcount()
    merged = enter_occurrence[["trace_id", "_occurrence", "_mono", "event_id"]].merge(
        exit_occurrence[["trace_id", "_occurrence", "_mono", "event_id"]],
        on=["trace_id", "_occurrence"],
        how="inner",
        sort=True,
        suffixes=("_start", "_end"),
    )
    if merged.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)
    merged = merged.rename(
        columns={"_mono_start": "mono_ns_start", "_mono_end": "mono_ns_end"}
    )
    merged["trace_id_start"] = merged["trace_id"]
    merged["trace_id_end"] = merged["trace_id"]
    merged["proc_id"] = 0
    return _detail_from_merged(
        merged, module, phase_label, enter_ph, exit_ph, "trace_id", t0_ns, "trace_id"
    )


def _one_row_per_proc_id(df: pd.DataFrame, *, use_max_mono: bool) -> pd.DataFrame:
    """Collapse duplicate events per proc_id (earliest enter / latest exit)."""
    if df.empty or "proc_id" not in df.columns:
        return df
    mono = pd.to_numeric(df["mono_ns"], errors="coerce")
    work = df.copy()
    work["_mono"] = mono
    work = work[work["_mono"].notna()]
    if work.empty:
        return df.iloc[0:0]
    work = work.sort_values("_mono", kind="stable")
    keep = "last" if use_max_mono else "first"
    return work.drop_duplicates("proc_id", keep=keep).drop(columns=["_mono"])


def _pair_proc_id(
    enter: pd.DataFrame,
    exit_: pd.DataFrame,
    module: str,
    phase_label: str,
    enter_ph: str,
    exit_ph: str,
    t0_ns: int,
) -> pd.DataFrame:
    enter = _one_row_per_proc_id(enter, use_max_mono=False)
    exit_ = _one_row_per_proc_id(exit_, use_max_mono=True)
    pid = pd.to_numeric(enter["proc_id"], errors="coerce").fillna(0)
    enter = enter[pid > 0]
    pid = pd.to_numeric(exit_["proc_id"], errors="coerce").fillna(0)
    exit_ = exit_[pid > 0]
    if enter.empty or exit_.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)
    merged = enter.merge(
        exit_,
        on=["module", "proc_id"],
        suffixes=("_start", "_end"),
        how="inner",
    )
    if merged.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)
    merged = merged[merged["mono_ns_end"] >= merged["mono_ns_start"]]
    if "trace_id_start" not in merged.columns and "trace_id" in merged.columns:
        merged["trace_id_start"] = merged["trace_id"]
    if "trace_id_end" not in merged.columns:
        merged["trace_id_end"] = merged.get("trace_id_start", ZERO_ID)
    return _detail_from_merged(
        merged, module, phase_label, enter_ph, exit_ph, "proc_id", t0_ns, "proc_id"
    )


def pair_phases_all(
    mod_events: pd.DataFrame,
    module: str,
    enter_ph: str,
    exit_ph: str,
    phase_label: str,
) -> pd.DataFrame:
    enter = mod_events[mod_events["phase"] == enter_ph].sort_values("mono_ns")
    exit_ = mod_events[mod_events["phase"] == exit_ph].sort_values("mono_ns")
    if enter.empty or exit_.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)

    t0_ns = _sched_t0_ns(mod_events, module)
    return _pair_preselected(
        enter, exit_, module, enter_ph, exit_ph, phase_label, t0_ns
    )


def _pair_preselected(
    enter: pd.DataFrame,
    exit_: pd.DataFrame,
    module: str,
    enter_ph: str,
    exit_ph: str,
    phase_label: str,
    t0_ns: int,
) -> pd.DataFrame:
    if (module, phase_label) in TRACE_ID_PHASE_LABELS:
        detail = _pair_trace_id(
            enter, exit_, module, phase_label, enter_ph, exit_ph, t0_ns
        )
    elif module in PROC_ID_MODULES or (module, phase_label) in PROC_ID_PHASE_LABELS:
        detail = _pair_proc_id(
            enter, exit_, module, phase_label, enter_ph, exit_ph, t0_ns
        )
    else:
        detail = _pair_trace_id(
            enter, exit_, module, phase_label, enter_ph, exit_ph, t0_ns
        )
    if detail.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)
    return detail[_DETAIL_COLS]


def modules_with_events(events: pd.DataFrame) -> list[str]:
    if events.empty:
        return []
    present = set(events["module"].astype(str))
    mods = [m for m in PHASE_PAIRS if m in present]
    return sorted(mods)


def _pair_all_modules(events: pd.DataFrame) -> pd.DataFrame:
    if events.empty:
        return pd.DataFrame(columns=_DETAIL_COLS)

    modules = modules_with_events(events)
    selected = events[events["module"].astype(str).isin(modules)]
    module_groups = {
        str(module): group
        for module, group in selected.groupby("module", sort=False)
    }
    details: list[pd.DataFrame] = []
    for module in modules:
        pairs = PHASE_PAIRS.get(module, [])
        mod_events = module_groups.get(module)
        if mod_events is None or mod_events.empty:
            continue
        phase_groups = {
            str(phase): group.sort_values("mono_ns")
            for phase, group in mod_events.groupby("phase", sort=False)
        }
        sched_phase = SCHED_PHASE.get(module, "proc_enter")
        sched_events = phase_groups.get(sched_phase, mod_events)
        t0_ns = int(
            pd.to_numeric(sched_events["mono_ns"], errors="coerce").min()
        )
        for enter_ph, exit_ph, label in pairs:
            enter = phase_groups.get(enter_ph)
            exit_ = phase_groups.get(exit_ph)
            if enter is None or exit_ is None or enter.empty or exit_.empty:
                continue
            part = _pair_preselected(
                enter, exit_, module, enter_ph, exit_ph, label, t0_ns
            )
            if not part.empty:
                details.append(part)
    return pd.concat(details, ignore_index=True) if details else pd.DataFrame()


MODULE_PHASE_TABLE_COLS = [
    "run_id",
    "module",
    "phase_label",
    "enter_phase",
    "exit_phase",
    "trace_id",
    "proc_id",
    "sample_idx",
    "enter_ns",
    "exit_ns",
    "latency_ms",
    "has_trace_id",
    "is_e2e_related",
    "sensor_kind",
    "fusion_trace_id",
    "pair_method",
    "is_complete_pair",
]


def _format_module_phase_table(
    detail: pd.DataFrame,
    e2e_frame: pd.DataFrame | None = None,
    trace_link: pd.DataFrame | None = None,
) -> pd.DataFrame:
    if detail.empty:
        return pd.DataFrame(columns=MODULE_PHASE_TABLE_COLS)

    e2e_traces: set[str] = set()
    e2e_parents: set[str] = set()
    parent_sensor: dict[str, str] = {}

    if e2e_frame is not None and not e2e_frame.empty:
        comp = e2e_frame[e2e_frame["complete_path"].astype(str).isin(("1", "True", "true"))]
        e2e_traces = set(comp["fusion_trace_id"].astype(str))
        e2e_parents = set(comp["parent_trace_id"].astype(str))

    if (
        trace_link is not None
        and not trace_link.empty
        and {"parent_trace_id", "sensor_kind"}.issubset(trace_link.columns)
    ):
        sensor_rows = trace_link[["parent_trace_id", "sensor_kind"]].copy()
        sensor_rows["parent_trace_id"] = coerce_id_str(
            sensor_rows["parent_trace_id"]
        )
        sensor_rows["sensor_kind"] = sensor_rows["sensor_kind"].fillna("").astype(str)
        sensor_rows = sensor_rows.drop_duplicates("parent_trace_id", keep="last")
        parent_sensor = dict(
            zip(sensor_rows["parent_trace_id"], sensor_rows["sensor_kind"])
        )

    work = detail.copy()
    module = work["module"].astype(str)
    phase_label = work["phase_label"].astype(str)
    phase_pair = work.get(
        "phase_pair", pd.Series("", index=work.index, dtype=str)
    ).fillna("").astype(str)
    phase_parts = phase_pair.str.split("->", n=1, expand=True)
    enter_phase = phase_parts[0]
    exit_phase = (
        phase_parts[1]
        if phase_parts.shape[1] > 1
        else pd.Series("", index=work.index, dtype=str)
    )
    trace_id = coerce_id_str(
        work.get("trace_id", pd.Series(ZERO_ID, index=work.index, dtype=str))
    )
    proc_id = pd.to_numeric(
        work.get("proc_id", pd.Series(0, index=work.index)), errors="coerce"
    ).fillna(0).astype("int64")
    traced_raw = work.get("traced", pd.Series(False, index=work.index))
    if pd.api.types.is_bool_dtype(traced_raw):
        traced = traced_raw.fillna(False)
    else:
        traced = traced_raw.astype(str).isin(("1", "True", "true"))
    pair_method = work.get(
        "pair_method", pd.Series("", index=work.index, dtype=str)
    ).fillna("").astype(str)

    has_trace = traced | (trace_id != ZERO_ID)
    is_e2e = (trace_id != ZERO_ID) & trace_id.isin(e2e_traces | e2e_parents)
    run_id = work.get(
        "run_id", pd.Series("", index=work.index, dtype=str)
    ).fillna("").astype(str)

    table = pd.DataFrame(
        {
            "run_id": run_id,
            "module": module,
            "phase_label": phase_label,
            "enter_phase": enter_phase,
            "exit_phase": exit_phase,
            "trace_id": trace_id,
            "proc_id": proc_id,
            "sample_idx": work.groupby(
                ["module", "phase_label"], sort=False
            ).cumcount(),
            "enter_ns": pd.to_numeric(
                work.get("mono_ns_start", 0), errors="coerce"
            ).fillna(0).astype("int64"),
            "exit_ns": pd.to_numeric(
                work.get("mono_ns_end", 0), errors="coerce"
            ).fillna(0).astype("int64"),
            "latency_ms": pd.to_numeric(
                work.get("latency_ms", 0), errors="coerce"
            ).fillna(0.0),
            "has_trace_id": has_trace.astype("int8"),
            "is_e2e_related": is_e2e.astype("int8"),
            "sensor_kind": trace_id.map(parent_sensor).fillna(""),
            "fusion_trace_id": trace_id.where(
                trace_id.isin(e2e_traces), ZERO_ID
            ),
            "pair_method": pair_method,
            "is_complete_pair": (
                pair_method.isin(("trace_id", "proc_id")) & traced
            ).astype("int8"),
        }
    )
    return table[MODULE_PHASE_TABLE_COLS]


def summarize_module_phase_latency(table: pd.DataFrame) -> pd.DataFrame:
    cols = [
        "module",
        "phase_label",
        "enter_phase",
        "exit_phase",
        "count",
        "traced_count",
        "e2e_related_count",
        "p50_ms",
        "p90_ms",
        "p99_ms",
        "max_ms",
    ]
    if table.empty:
        return pd.DataFrame(columns=cols)

    rows = []
    for (module, phase_label), grp in table.groupby(["module", "phase_label"]):
        lat = pd.to_numeric(grp["latency_ms"], errors="coerce").dropna()
        if lat.empty:
            continue
        rows.append(
            {
                "module": module,
                "phase_label": phase_label,
                "enter_phase": grp["enter_phase"].iloc[0],
                "exit_phase": grp["exit_phase"].iloc[0],
                "count": len(lat),
                "traced_count": int(grp["has_trace_id"].sum()),
                "e2e_related_count": int(grp["is_e2e_related"].sum()),
                "p50_ms": round(float(lat.quantile(0.50)), 3),
                "p90_ms": round(float(lat.quantile(0.90)), 3),
                "p99_ms": round(float(lat.quantile(0.99)), 3),
                "max_ms": round(float(lat.max()), 3),
            }
        )
    return pd.DataFrame(rows)


def build_module_phase_table(
    events: pd.DataFrame,
    e2e_frame: pd.DataFrame | None = None,
    trace_link: pd.DataFrame | None = None,
) -> tuple[pd.DataFrame, pd.DataFrame]:
    """Returns (module_phase_table, module_phase_stats)."""
    raw = _pair_all_modules(events)
    table = _format_module_phase_table(raw, e2e_frame, trace_link)
    return table, summarize_module_phase_latency(table)
