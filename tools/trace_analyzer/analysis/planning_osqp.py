"""Per-solve Planning OSQP diagnostics built from lossless trace events."""

from __future__ import annotations

from collections import defaultdict

import pandas as pd

from trace_analyzer.model.ids import ZERO_ID, coerce_id_str


SOLVE_ENTER = "piecewise_qp_osqp_solve_enter"
SOLVE_EXIT = "piecewise_qp_osqp_solve_exit"
METRIC_PHASES = {
    "piecewise_qp_metric_iterations": "iterations",
    "piecewise_qp_metric_status": "status_val",
    "piecewise_qp_metric_variables": "variables",
    "piecewise_qp_metric_constraints": "constraints",
    "piecewise_qp_metric_p_nnz": "p_nnz",
    "piecewise_qp_metric_a_nnz": "a_nnz",
    "piecewise_qp_metric_max_iter": "max_iter",
    "piecewise_qp_metric_profiling": "profiling_available",
    "piecewise_qp_metric_setup_us": "reported_setup_us",
    "piecewise_qp_metric_solve_us": "reported_solve_us",
    "piecewise_qp_metric_run_us": "reported_run_us",
    "piecewise_qp_metric_rho_updates": "rho_updates",
}

STATUS_NAMES = {
    4: "dual_infeasible_inaccurate",
    3: "primal_infeasible_inaccurate",
    2: "solved_inaccurate",
    1: "solved",
    -2: "max_iter_reached",
    -3: "primal_infeasible",
    -4: "dual_infeasible",
    -5: "interrupted",
    -6: "time_limit_reached",
    -7: "non_convex",
    -10: "unsolved",
}

METRIC_COLUMNS = [
    "trace_id",
    "solve_call_idx",
    "solver_kind",
    "solver_tid",
    "solve_enter_ns",
    "solve_exit_ns",
    "solver_wall_ms",
    "planning_callback_ms",
    "solver_wall_share_pct",
    "iterations",
    "status_val",
    "status_name",
    "variables",
    "constraints",
    "p_nnz",
    "a_nnz",
    "max_iter",
    "rho_updates",
    "profiling_available",
    "reported_setup_ms",
    "reported_solve_ms",
    "reported_run_ms",
    "wall_minus_reported_solve_ms",
    "metrics_complete",
]

SUMMARY_COLUMNS = [
    "solver_kind",
    "count",
    "metrics_complete_count",
    "profiling_count",
    "solved_count",
    "solver_wall_p50_ms",
    "solver_wall_p90_ms",
    "solver_wall_p99_ms",
    "solver_wall_max_ms",
    "iterations_p50",
    "iterations_p99",
    "iterations_max",
    "reported_solve_p99_ms",
    "wall_minus_reported_p99_ms",
]


def _signed_u32(value: int) -> int:
    value &= 0xFFFFFFFF
    return value - 0x100000000 if value >= 0x80000000 else value


def _numeric(value, default=0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _phase_intervals(module_phase: pd.DataFrame) -> dict[str, list[dict]]:
    wanted = {
        "callback_total",
        "piecewise_jerk_speed",
        "piecewise_qp_primary",
        "piecewise_qp_retry",
        "lane_path_qp_solve",
    }
    intervals: dict[str, list[dict]] = defaultdict(list)
    if module_phase is None or module_phase.empty:
        return intervals
    work = module_phase[
        (module_phase["module"].astype(str) == "planning")
        & module_phase["phase_label"].astype(str).isin(wanted)
    ].copy()
    if work.empty:
        return intervals
    work["trace_id"] = coerce_id_str(work["trace_id"])
    for row in work.to_dict("records"):
        intervals[str(row["trace_id"])].append(row)
    return intervals


def _contains(row: dict, enter_ns: int, exit_ns: int) -> bool:
    return _numeric(row.get("enter_ns")) <= enter_ns and _numeric(
        row.get("exit_ns")
    ) >= exit_ns


def _classify_solver(rows: list[dict], enter_ns: int, exit_ns: int) -> str:
    labels = {
        str(row.get("phase_label", ""))
        for row in rows
        if _contains(row, enter_ns, exit_ns)
    }
    if "piecewise_qp_retry" in labels:
        return "speed_retry"
    if "piecewise_jerk_speed" in labels or "piecewise_qp_primary" in labels:
        return "speed_primary"
    if "lane_path_qp_solve" in labels:
        return "lane_path"
    return "unknown"


def _callback_ms(rows: list[dict], enter_ns: int, exit_ns: int) -> float:
    containing = [
        float(row.get("latency_ms", 0.0) or 0.0)
        for row in rows
        if str(row.get("phase_label", "")) == "callback_total"
        and _contains(row, enter_ns, exit_ns)
    ]
    return max(containing) if containing else float("nan")


def build_planning_osqp_metrics(
    events: pd.DataFrame, module_phase: pd.DataFrame | None = None
) -> pd.DataFrame:
    """Build one row per complete ``osqp_solve`` call.

    Metric events are emitted immediately after solve_exit.  Association uses
    the same non-zero trace_id and producer TID, then event order; this avoids
    collapsing the lane-path solve, speed primary solve, and optional retry
    that can all occur in one Planning frame.
    """
    if events is None or events.empty:
        return pd.DataFrame(columns=METRIC_COLUMNS)
    required = {"module", "phase", "trace_id", "proc_id", "mono_ns", "tid"}
    if not required.issubset(events.columns):
        return pd.DataFrame(columns=METRIC_COLUMNS)

    phases = {SOLVE_ENTER, SOLVE_EXIT, *METRIC_PHASES}
    work = events[
        (events["module"].astype(str) == "planning")
        & events["phase"].astype(str).isin(phases)
    ].copy()
    if work.empty:
        return pd.DataFrame(columns=METRIC_COLUMNS)
    # Historical runs contain solve enter/exit boundaries but no metric
    # payloads.  Treat them as legacy data instead of manufacturing rows with
    # zero iterations/status/problem size.
    if not work["phase"].astype(str).isin(METRIC_PHASES).any():
        return pd.DataFrame(columns=METRIC_COLUMNS)
    work["trace_id"] = coerce_id_str(work["trace_id"])
    work = work[work["trace_id"] != ZERO_ID]
    work["mono_ns"] = pd.to_numeric(work["mono_ns"], errors="coerce")
    work["tid"] = pd.to_numeric(work["tid"], errors="coerce")
    work["proc_id"] = pd.to_numeric(work["proc_id"], errors="coerce")
    work = work.dropna(subset=["mono_ns", "tid", "proc_id"])
    if work.empty:
        return pd.DataFrame(columns=METRIC_COLUMNS)
    work["mono_ns"] = work["mono_ns"].astype("int64")
    work["tid"] = work["tid"].astype("int64")
    work["proc_id"] = work["proc_id"].astype("int64")
    if "event_id" not in work.columns:
        work["event_id"] = range(len(work))
    work["event_id"] = pd.to_numeric(work["event_id"], errors="coerce").fillna(0)
    work = work.sort_values(["trace_id", "tid", "mono_ns", "event_id"], kind="stable")

    calls: list[dict] = []
    call_count: dict[str, int] = defaultdict(int)
    for (trace_id, tid), group in work.groupby(["trace_id", "tid"], sort=False):
        current: dict | None = None
        last_complete: dict | None = None
        for row in group.itertuples(index=False):
            phase = str(row.phase)
            if phase == SOLVE_ENTER:
                call_count[str(trace_id)] += 1
                current = {
                    "trace_id": str(trace_id),
                    "solve_call_idx": call_count[str(trace_id)],
                    "solver_tid": int(tid),
                    "solve_enter_ns": int(row.mono_ns),
                }
                last_complete = None
            elif phase == SOLVE_EXIT:
                if current is None or int(row.mono_ns) < current["solve_enter_ns"]:
                    current = None
                    last_complete = None
                    continue
                current["solve_exit_ns"] = int(row.mono_ns)
                calls.append(current)
                last_complete = current
                current = None
            elif phase in METRIC_PHASES and last_complete is not None:
                last_complete[METRIC_PHASES[phase]] = int(row.proc_id)

    intervals = _phase_intervals(module_phase)
    output = []
    required_metrics = {
        "iterations",
        "status_val",
        "variables",
        "constraints",
        "p_nnz",
        "a_nnz",
        "max_iter",
        "profiling_available",
    }
    for call in calls:
        enter_ns = int(call["solve_enter_ns"])
        exit_ns = int(call["solve_exit_ns"])
        trace_rows = intervals.get(call["trace_id"], [])
        wall_ms = (exit_ns - enter_ns) / 1e6
        callback_ms = _callback_ms(trace_rows, enter_ns, exit_ns)
        raw_status = _signed_u32(_numeric(call.get("status_val")))
        profiling = bool(_numeric(call.get("profiling_available")))
        reported_setup_ms = (
            _numeric(call.get("reported_setup_us")) / 1000.0
            if profiling and "reported_setup_us" in call
            else float("nan")
        )
        reported_solve_ms = (
            _numeric(call.get("reported_solve_us")) / 1000.0
            if profiling and "reported_solve_us" in call
            else float("nan")
        )
        reported_run_ms = (
            _numeric(call.get("reported_run_us")) / 1000.0
            if profiling and "reported_run_us" in call
            else float("nan")
        )
        output.append(
            {
                "trace_id": call["trace_id"],
                "solve_call_idx": call["solve_call_idx"],
                "solver_kind": _classify_solver(trace_rows, enter_ns, exit_ns),
                "solver_tid": call["solver_tid"],
                "solve_enter_ns": enter_ns,
                "solve_exit_ns": exit_ns,
                "solver_wall_ms": round(wall_ms, 6),
                "planning_callback_ms": callback_ms,
                "solver_wall_share_pct": (
                    round(100.0 * wall_ms / callback_ms, 3)
                    if callback_ms == callback_ms and callback_ms > 0
                    else float("nan")
                ),
                "iterations": _numeric(call.get("iterations")),
                "status_val": raw_status,
                "status_name": STATUS_NAMES.get(raw_status, f"status_{raw_status}"),
                "variables": _numeric(call.get("variables")),
                "constraints": _numeric(call.get("constraints")),
                "p_nnz": _numeric(call.get("p_nnz")),
                "a_nnz": _numeric(call.get("a_nnz")),
                "max_iter": _numeric(call.get("max_iter")),
                "rho_updates": _numeric(call.get("rho_updates")),
                "profiling_available": int(profiling),
                "reported_setup_ms": reported_setup_ms,
                "reported_solve_ms": reported_solve_ms,
                "reported_run_ms": reported_run_ms,
                "wall_minus_reported_solve_ms": (
                    round(wall_ms - reported_solve_ms, 6)
                    if reported_solve_ms == reported_solve_ms
                    else float("nan")
                ),
                "metrics_complete": int(required_metrics.issubset(call)),
            }
        )
    return pd.DataFrame(output, columns=METRIC_COLUMNS).sort_values(
        ["solve_enter_ns", "solve_call_idx"], kind="stable"
    ).reset_index(drop=True) if output else pd.DataFrame(columns=METRIC_COLUMNS)


def build_planning_osqp_summary(metrics: pd.DataFrame) -> pd.DataFrame:
    if metrics is None or metrics.empty:
        return pd.DataFrame(columns=SUMMARY_COLUMNS)
    # A capture can end between solve_exit and the last metric event. Keep
    # those rows in the per-call table for capture diagnostics, but never let
    # synthetic zero values contaminate solver statistics.
    metrics = metrics[
        pd.to_numeric(metrics["metrics_complete"], errors="coerce").fillna(0)
        == 1
    ].copy()
    if metrics.empty:
        return pd.DataFrame(columns=SUMMARY_COLUMNS)
    rows = []
    for solver_kind, group in metrics.groupby("solver_kind", sort=True):
        wall = pd.to_numeric(group["solver_wall_ms"], errors="coerce").dropna()
        iterations = pd.to_numeric(group["iterations"], errors="coerce").dropna()
        reported = pd.to_numeric(group["reported_solve_ms"], errors="coerce").dropna()
        gap = pd.to_numeric(
            group["wall_minus_reported_solve_ms"], errors="coerce"
        ).dropna()
        rows.append(
            {
                "solver_kind": solver_kind,
                "count": len(group),
                "metrics_complete_count": int(group["metrics_complete"].sum()),
                "profiling_count": int(group["profiling_available"].sum()),
                "solved_count": int(group["status_val"].isin((1, 2)).sum()),
                "solver_wall_p50_ms": round(float(wall.quantile(0.50)), 3),
                "solver_wall_p90_ms": round(float(wall.quantile(0.90)), 3),
                "solver_wall_p99_ms": round(float(wall.quantile(0.99)), 3),
                "solver_wall_max_ms": round(float(wall.max()), 3),
                "iterations_p50": round(float(iterations.quantile(0.50)), 1),
                "iterations_p99": round(float(iterations.quantile(0.99)), 1),
                "iterations_max": int(iterations.max()),
                "reported_solve_p99_ms": (
                    round(float(reported.quantile(0.99)), 3)
                    if not reported.empty else float("nan")
                ),
                "wall_minus_reported_p99_ms": (
                    round(float(gap.quantile(0.99)), 3)
                    if not gap.empty else float("nan")
                ),
            }
        )
    return pd.DataFrame(rows, columns=SUMMARY_COLUMNS)
