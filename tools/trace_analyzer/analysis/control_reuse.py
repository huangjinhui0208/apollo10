"""Periodic control/guardian reuse: cycle detail + first-consume / last-output per planning trace."""

from __future__ import annotations

import pandas as pd

from trace_analyzer.model.ids import ZERO_ID, coerce_id_str, is_nonzero_id

CONTROL_USAGE_COLS = [
    "run_id",
    "fusion_trace_id",
    "planning_input_seq",
    "data_ts_ns",
    "control_group_id",
    "first_control_consume_ns",
    "first_control_output_ns",
    "last_control_output_ns",
    "control_reuse_count",
    "reuse_tail_ms",
    "consume_proc_ids",
    "first_control_proc_id",
    "last_control_proc_id",
    "unused_by_control",
]


def _control_group_id(trace_id: str, seq: int, data_ts_ns: int) -> str:
    return f"{trace_id}|{seq}|{data_ts_ns}"


def _phase_mono(events: pd.DataFrame, module: str, phase: str) -> pd.DataFrame:
    sub = events[(events["module"] == module) & (events["phase"] == phase)]
    if sub.empty:
        return pd.DataFrame()
    return (
        sub.sort_values("mono_ns")
        .groupby("proc_id", as_index=False)
        .first()[["proc_id", "mono_ns", "trace_id", "run_id"]]
        .rename(columns={"mono_ns": f"{phase}_mono_ns", "trace_id": f"{phase}_trace_id"})
    )


def build_control_cycle_detail(
    events: pd.DataFrame,
    messages: pd.DataFrame,
    module: str = "control",
) -> pd.DataFrame:
    """One row per proc_id cycle (timer module)."""
    if events.empty:
        return pd.DataFrame()

    mod_events = events[events["module"] == module]
    if mod_events.empty:
        return pd.DataFrame()

    proc_enter = _phase_mono(mod_events, module, "proc_enter")
    proc_ready = _phase_mono(mod_events, module, "proc_ready")
    output_pub = _phase_mono(mod_events, module, "output_pub")

    if proc_enter.empty:
        return pd.DataFrame()

    cycle = proc_enter
    if not proc_ready.empty:
        cycle = cycle.merge(proc_ready, on="proc_id", how="left")
    else:
        cycle["proc_ready_mono_ns"] = 0
        cycle["proc_ready_trace_id"] = 0

    if not output_pub.empty:
        cycle = cycle.merge(
            output_pub.rename(
                columns={
                    "output_pub_mono_ns": "output_mono_ns",
                    "output_pub_trace_id": "trace_id_out",
                }
            ),
            on="proc_id",
            how="left",
        )
    else:
        cycle["output_mono_ns"] = 0
        cycle["trace_id_out"] = 0

    if "proc_ready_trace_id" in cycle.columns:
        cycle["trace_id"] = cycle["proc_ready_trace_id"].map(coerce_id_str)
    else:
        cycle["trace_id"] = ZERO_ID
    if "trace_id_out" in cycle.columns:
        cycle["trace_id"] = cycle.apply(
            lambda r: r["trace_id"]
            if coerce_id_str(r["trace_id"]) != ZERO_ID
            else coerce_id_str(r.get("trace_id_out", ZERO_ID)),
            axis=1,
        )

    if module == "control" and not messages.empty:
        ctrl_msg = messages[messages["module"] == "control"]
        ready_in = ctrl_msg[
            (ctrl_msg["edge"] == "in")
            & (ctrl_msg["channel"].str.contains("/apollo/planning", na=False))
        ]
        if not ready_in.empty:
            ready_first = (
                ready_in.sort_values("mono_ns")
                .groupby("proc_id", as_index=False)
                .first()[["proc_id", "input_seq", "data_ts_ns", "trace_id"]]
                .rename(
                    columns={
                        "input_seq": "planning_input_seq",
                        "trace_id": "trace_id_msg",
                    }
                )
            )
            cycle = cycle.merge(ready_first, on="proc_id", how="left")
            if "trace_id_msg" in cycle.columns:
                cycle["trace_id"] = cycle.apply(
                    lambda r: r["trace_id"]
                    if coerce_id_str(r["trace_id"]) != ZERO_ID
                    else coerce_id_str(r.get("trace_id_msg", ZERO_ID)),
                    axis=1,
                )

        out_msg = ctrl_msg[ctrl_msg["edge"] == "out"]
        if not out_msg.empty:
            out_first = (
                out_msg.sort_values("mono_ns")
                .groupby("proc_id", as_index=False)
                .first()[["proc_id", "output_seq"]]
                .rename(columns={"output_seq": "control_output_seq"})
            )
            cycle = cycle.merge(out_first, on="proc_id", how="left")

    for col, dtype in (
        ("planning_input_seq", "uint32"),
        ("control_output_seq", "uint32"),
        ("data_ts_ns", "int64"),
    ):
        if col not in cycle.columns:
            cycle[col] = 0
        cycle[col] = cycle[col].fillna(0).astype(dtype)

    cycle["total_ms"] = 0.0
    has_out = cycle["output_mono_ns"] > 0
    cycle.loc[has_out, "total_ms"] = (
        (cycle.loc[has_out, "output_mono_ns"] - cycle.loc[has_out, "proc_enter_mono_ns"])
        / 1e6
    )

    keep = [
        c
        for c in [
            "run_id",
            "proc_id",
            "proc_enter_mono_ns",
            "proc_ready_mono_ns",
            "output_mono_ns",
            "trace_id",
            "planning_input_seq",
            "control_output_seq",
            "data_ts_ns",
            "total_ms",
        ]
        if c in cycle.columns
    ]
    return cycle[keep]


def summarize_control_usage(cycle_detail: pd.DataFrame) -> pd.DataFrame:
    """Per planning trace: first consume, first/last output, reuse count."""
    if cycle_detail.empty:
        return pd.DataFrame(columns=CONTROL_USAGE_COLS)

    df = cycle_detail.copy()
    df["fusion_trace_id"] = df["trace_id"].map(coerce_id_str)
    df = df[is_nonzero_id(df["fusion_trace_id"])]
    if df.empty:
        return pd.DataFrame(columns=CONTROL_USAGE_COLS)

    for col in ("planning_input_seq", "data_ts_ns", "proc_id"):
        if col not in df.columns:
            df[col] = 0
        df[col] = pd.to_numeric(df[col], errors="coerce").fillna(0)

    df["proc_ready_mono_ns"] = pd.to_numeric(df.get("proc_ready_mono_ns", 0), errors="coerce").fillna(0)
    df["output_mono_ns"] = pd.to_numeric(df.get("output_mono_ns", 0), errors="coerce").fillna(0)
    df["proc_enter_mono_ns"] = pd.to_numeric(df.get("proc_enter_mono_ns", 0), errors="coerce").fillna(0)

    rows: list[dict] = []
    for key, grp in df.groupby(["fusion_trace_id", "planning_input_seq", "data_ts_ns"], sort=False):
        fid, seq, dts = key[0], int(key[1]), int(key[2])
        grp = grp.sort_values("proc_id")
        consume_ns = grp.loc[grp["proc_ready_mono_ns"] > 0, "proc_ready_mono_ns"]
        if consume_ns.empty:
            consume_ns = grp.loc[grp["proc_enter_mono_ns"] > 0, "proc_enter_mono_ns"]
        first_consume = int(consume_ns.min()) if not consume_ns.empty else 0
        out_ns = grp.loc[grp["output_mono_ns"] > 0, "output_mono_ns"]
        first_out = int(out_ns.min()) if not out_ns.empty else 0
        last_out = int(out_ns.max()) if not out_ns.empty else 0
        reuse_tail = round((last_out - first_out) / 1e6, 3) if last_out > first_out else 0.0
        proc_ids = sorted(int(p) for p in grp["proc_id"].unique())
        rows.append(
            {
                "run_id": str(grp["run_id"].iloc[0]) if "run_id" in grp.columns else "",
                "fusion_trace_id": fid,
                "planning_input_seq": seq,
                "data_ts_ns": dts,
                "control_group_id": _control_group_id(fid, seq, dts),
                "first_control_consume_ns": first_consume,
                "first_control_output_ns": first_out,
                "last_control_output_ns": last_out,
                "control_reuse_count": max(len(grp), 1),
                "reuse_tail_ms": reuse_tail,
                "consume_proc_ids": ",".join(str(p) for p in proc_ids),
                "first_control_proc_id": int(grp["proc_id"].min()),
                "last_control_proc_id": int(grp["proc_id"].max()),
                "unused_by_control": 0,
            }
        )

    if not rows:
        return pd.DataFrame(columns=CONTROL_USAGE_COLS)
    return pd.DataFrame(rows)[CONTROL_USAGE_COLS].sort_values("first_control_consume_ns").reset_index(drop=True)


def build_planning_reuse_by_control(cycle_detail: pd.DataFrame) -> pd.DataFrame:
    cols = [
        "planning_seq",
        "trace_id",
        "used_control_cycles",
        "first_control_proc_id",
        "last_control_proc_id",
    ]
    if cycle_detail.empty or "planning_input_seq" not in cycle_detail.columns:
        return pd.DataFrame(columns=cols)
    nonzero = cycle_detail[cycle_detail["planning_input_seq"] != 0]
    if nonzero.empty:
        return pd.DataFrame(columns=cols)
    return (
        nonzero.groupby(["planning_input_seq", "trace_id"], as_index=False)
        .agg(
            used_control_cycles=("proc_id", "count"),
            first_control_proc_id=("proc_id", "min"),
            last_control_proc_id=("proc_id", "max"),
        )
        .rename(columns={"planning_input_seq": "planning_seq"})
    )


def build_control_reuse(
    events: pd.DataFrame,
    messages: pd.DataFrame,
) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    """Returns (cycle_detail, control_usage, planning_reuse)."""
    cycle = build_control_cycle_detail(events, messages)
    usage = summarize_control_usage(cycle)
    reuse = build_planning_reuse_by_control(cycle)
    return cycle, usage, reuse


def count_unused_planning(messages: pd.DataFrame, control_usage: pd.DataFrame) -> tuple[int, int]:
    """Return (unused_count, planning_out_count)."""
    if messages.empty:
        return 0, 0
    plan = messages[
        (messages["module"] == "planning")
        & (messages["edge"] == "out")
        & (messages["channel"] == "/apollo/planning")
    ]
    if plan.empty:
        return 0, 0
    out_ids = {coerce_id_str(t) for t in plan["trace_id"] if coerce_id_str(t) != ZERO_ID}
    if not out_ids:
        return 0, 0
    consumed: set[str] = set()
    if not control_usage.empty:
        consumed = {
            coerce_id_str(t)
            for t in control_usage["fusion_trace_id"]
            if coerce_id_str(t) != ZERO_ID
        }
    unused = out_ids - consumed
    return len(unused), len(out_ids)
