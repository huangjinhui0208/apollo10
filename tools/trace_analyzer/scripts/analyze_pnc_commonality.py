#!/usr/bin/env python3
"""Align Planning/Prediction latency tails with Control period anomalies."""

import argparse
import bisect
import csv
from collections import defaultdict
from pathlib import Path


# These are callback-thread contributors.  Do not infer nesting solely from
# wall-clock interval containment: Prediction's semantic_draw_* phases execute
# on TaskManager workers and can overlap the callback that scheduled them.
CALLBACK_DETAIL_PHASES = {
    "planning": {
        "frame_init",
        "stitching",
        "vehicle_state_update",
        "reference_line",
        "traffic_decider",
        "lane_path_start_state",
        "lane_path_bounds",
        "lane_path_optimize",
        "lane_path_qp_prepare",
        "lane_path_qp_solve",
        "lane_path_output_build",
        "lane_path_assess",
        "piecewise_bounds_build",
        "piecewise_qp_setup",
        "piecewise_qp_optimize",
        "piecewise_qp_primary",
        "piecewise_qp_formulate",
        "piecewise_qp_osqp_setup",
        "piecewise_qp_osqp_solve",
        "piecewise_qp_solution_extract",
        "piecewise_qp_cleanup",
        "piecewise_qp_retry",
        "piecewise_output_extract",
        "trajectory_finalize",
        "pre_write",
        "writer",
        "post_publish_tail",
    },
    "prediction": {
        "container_update",
        "semantic_map_prepare",
        "semantic_base_copy",
        "semantic_base_async_schedule",
        "semantic_base_async_submit",
        "semantic_base_async_future_replace",
        "semantic_adc_draw",
        "semantic_obstacle_history_draw",
        "semantic_history_cache_copy",
        "semantic_map_display",
        "thread_pool_run",
        "model_semantic_lstm",
        "model_cruise_mlp",
        "model_junction_mlp",
        "model_junction_map",
        "model_vectornet",
        "model_multi_agent",
        "model_jointly_prediction_planning",
        "model_lane_scanning",
        "model_lane_aggregating",
        "model_mlp",
        "model_cyclist_keep_lane",
        "model_other",
        "semantic_lstm_feature",
        "semantic_lstm_inference",
        "semantic_lstm_postprocess",
        "cruise_mlp_inference",
        "junction_mlp_inference",
        "junction_map_inference",
        "vectornet_inference",
        "multi_agent_inference",
        "jointly_prediction_planning_inference",
        "mlp_inference",
        "predictor",
        "writer",
        "post_publish_tail",
    },
}


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--module-phase-table", required=True, type=Path)
    parser.add_argument("--control-samples", required=True, type=Path)
    parser.add_argument("--planning-threshold-ms", type=float)
    parser.add_argument("--prediction-threshold-ms", type=float)
    parser.add_argument(
        "--tail-quantile", type=float, default=0.99,
        help="Tail threshold used when a module threshold is omitted (default: 0.99)",
    )
    parser.add_argument("--pnc-deadline-ms", type=float, default=100.0)
    parser.add_argument("--control-period-threshold-ms", type=float, default=19.0)
    parser.add_argument("--window-ms", type=float, default=50.0)
    parser.add_argument("--top", type=int, default=20)
    return parser.parse_args()


def as_float(row, key, default=0.0):
    try:
        return float(row.get(key, default) or default)
    except ValueError:
        return default


def as_int(row, key, default=0):
    try:
        return int(row.get(key, default) or default)
    except ValueError:
        return default


def load_module_rows(path):
    callbacks = {"planning": [], "prediction": []}
    phases_by_trace = defaultdict(list)
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            module = row.get("module", "")
            if module not in callbacks:
                continue
            parsed = {
                "module": module,
                "phase": row.get("phase_label", ""),
                "trace_id": as_int(row, "trace_id"),
                "proc_id": as_int(row, "proc_id"),
                "sample_idx": as_int(row, "sample_idx"),
                "enter_ns": as_int(row, "enter_ns"),
                "exit_ns": as_int(row, "exit_ns"),
                "latency_ms": as_float(row, "latency_ms"),
                "relative_s": as_float(row, "relative_s"),
            }
            if parsed["phase"] == "callback_total":
                callbacks[module].append(parsed)
            if parsed["trace_id"]:
                phases_by_trace[(module, parsed["trace_id"])].append(parsed)
    for rows in callbacks.values():
        rows.sort(key=lambda item: item["enter_ns"])
    return callbacks, phases_by_trace


def load_control_rows(path, period_threshold_ms):
    rows = []
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            period_ms = as_float(row, "period_ms")
            enter_ns = as_int(row, "proc_enter_ns")
            parsed = {
                "proc_id": as_int(row, "proc_id"),
                "enter_ns": enter_ns,
                "start_ns": enter_ns - int(period_ms * 1_000_000),
                "period_ms": period_ms,
                "callback_ms": as_float(row, "callback_ms"),
                "sched_delay_ms": as_float(row, "sched_delay_ms"),
                "classification": row.get("classification", ""),
            }
            if period_ms >= period_threshold_ms:
                rows.append(parsed)
    rows.sort(key=lambda item: item["enter_ns"])
    return rows


def interval_overlap_ns(left_start, left_end, right_start, right_end):
    return max(0, min(left_end, right_end) - max(left_start, right_start))


def nearest(rows, starts, timestamp_ns):
    if not rows:
        return None
    index = bisect.bisect_left(starts, timestamp_ns)
    candidates = []
    if index < len(rows):
        candidates.append(rows[index])
    if index:
        candidates.append(rows[index - 1])
    return min(candidates, key=lambda row: abs(row["enter_ns"] - timestamp_ns))


def meaningful_phases(frame, phases_by_trace):
    rows = phases_by_trace.get((frame["module"], frame["trace_id"]), [])
    allowed = CALLBACK_DETAIL_PHASES.get(frame["module"], set())
    rows = [
        row
        for row in rows
        if row["phase"] != "callback_total"
        and row["phase"] in allowed
        and row["enter_ns"] >= frame["enter_ns"]
        and row["exit_ns"] <= frame["exit_ns"]
    ]
    rows.sort(key=lambda row: row["latency_ms"], reverse=True)
    return rows[:4]


def latency_quantile(rows, quantile):
    values = sorted(row["latency_ms"] for row in rows)
    if not values:
        return 0.0
    position = (len(values) - 1) * quantile
    lower = int(position)
    upper = min(lower + 1, len(values) - 1)
    fraction = position - lower
    return values[lower] + (values[upper] - values[lower]) * fraction


def report_module(
    name, rows, threshold_ms, control_rows, phases_by_trace, window_ms, top
):
    anomalies = [row for row in rows if row["latency_ms"] >= threshold_ms]
    control_starts = [row["enter_ns"] for row in control_rows]
    window_ns = int(window_ms * 1_000_000)
    coincident = 0
    overlapping = 0
    print(f"\n{name}: threshold={threshold_ms:.3f}ms anomalies={len(anomalies)}/{len(rows)}")
    ordered_anomalies = sorted(
        anomalies, key=lambda row: row["latency_ms"], reverse=True
    )
    for rank, frame in enumerate(ordered_anomalies):
        control = nearest(control_rows, control_starts, frame["enter_ns"])
        delta_ms = float("nan")
        overlap_ms = 0.0
        control_desc = "none"
        if control is not None:
            delta_ms = (frame["enter_ns"] - control["enter_ns"]) / 1_000_000.0
            overlap_ms = interval_overlap_ns(
                frame["enter_ns"], frame["exit_ns"],
                control["start_ns"], control["enter_ns"]
            ) / 1_000_000.0
            if abs(delta_ms) <= window_ms:
                coincident += 1
            if overlap_ms > 0:
                overlapping += 1
            control_desc = (
                f"proc={control['proc_id']} period={control['period_ms']:.3f}ms "
                f"delta={delta_ms:+.3f}ms overlap={overlap_ms:.3f}ms"
            )
        phase_desc = "; ".join(
            f"{phase['phase']}={phase['latency_ms']:.3f}ms"
            for phase in meaningful_phases(frame, phases_by_trace)
        ) or "no child phase"
        if rank < top:
            print(
                f"  trace={frame['trace_id']} rel={frame['relative_s']:.3f}s "
                f"callback={frame['latency_ms']:.3f}ms | {phase_desc} | "
                f"control {control_desc}"
            )
    print(
        f"  control coincidence within +/-{window_ms:g}ms: {coincident}/{len(anomalies)}; "
        f"interval overlap: {overlapping}/{len(anomalies)}"
    )
    return anomalies


def report_cross_module(planning, prediction, window_ms):
    prediction_starts = [row["enter_ns"] for row in prediction]
    matches = 0
    print(f"\nPlanning/Prediction anomaly coincidence (+/-{window_ms:g}ms):")
    for planning_row in planning:
        prediction_row = nearest(prediction, prediction_starts, planning_row["enter_ns"])
        if prediction_row is None:
            continue
        delta_ms = (planning_row["enter_ns"] - prediction_row["enter_ns"]) / 1_000_000.0
        if abs(delta_ms) <= window_ms:
            matches += 1
            print(
                f"  planning trace={planning_row['trace_id']} {planning_row['latency_ms']:.3f}ms "
                f"prediction trace={prediction_row['trace_id']} {prediction_row['latency_ms']:.3f}ms "
                f"start_delta={delta_ms:+.3f}ms"
            )
    print(f"  matches={matches}/{len(planning)} planning anomalies")


def main():
    args = parse_args()
    if not 0.0 < args.tail_quantile < 1.0:
        raise SystemExit("--tail-quantile must be between 0 and 1")
    callbacks, phases_by_trace = load_module_rows(args.module_phase_table)
    planning_threshold = args.planning_threshold_ms
    if planning_threshold is None:
        planning_threshold = latency_quantile(
            callbacks["planning"], args.tail_quantile
        )
    prediction_threshold = args.prediction_threshold_ms
    if prediction_threshold is None:
        prediction_threshold = latency_quantile(
            callbacks["prediction"], args.tail_quantile
        )
    control_rows = load_control_rows(
        args.control_samples, args.control_period_threshold_ms
    )
    print(
        f"Control: threshold={args.control_period_threshold_ms:.3f}ms "
        f"anomalies={len(control_rows)}"
    )
    for module in ("planning", "prediction"):
        deadline_misses = sum(
            row["latency_ms"] > args.pnc_deadline_ms
            for row in callbacks[module]
        )
        print(
            f"{module.title()} deadline>{args.pnc_deadline_ms:.3f}ms: "
            f"{deadline_misses}/{len(callbacks[module])}"
        )
    planning = report_module(
        "Planning", callbacks["planning"], planning_threshold,
        control_rows, phases_by_trace, args.window_ms, args.top
    )
    prediction = report_module(
        "Prediction", callbacks["prediction"], prediction_threshold,
        control_rows, phases_by_trace, args.window_ms, args.top
    )
    report_cross_module(planning, prediction, args.window_ms)


if __name__ == "__main__":
    main()
