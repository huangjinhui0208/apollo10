import pandas as pd

from trace_analyzer.analysis.control_sched import SchedSlice
from trace_analyzer.analysis.planning_osqp import (
    build_planning_osqp_metrics,
    build_planning_osqp_summary,
)
from trace_analyzer.analysis.planning_sched import attribute_solver_windows


def _event(event_id, phase, mono_ns, value=0, trace_id="42", tid=77):
    return {
        "event_id": event_id,
        "module": "planning",
        "phase": phase,
        "trace_id": trace_id,
        "proc_id": value,
        "mono_ns": mono_ns,
        "tid": tid,
    }


def test_metrics_keep_multiple_solver_calls_in_one_frame_separate():
    events = pd.DataFrame(
        [
            _event(1, "piecewise_qp_osqp_solve_enter", 100_000_000),
            _event(2, "piecewise_qp_osqp_solve_exit", 110_000_000),
            _event(3, "piecewise_qp_metric_iterations", 110_000_100, 50),
            _event(4, "piecewise_qp_metric_status", 110_000_200, 1),
            _event(5, "piecewise_qp_metric_variables", 110_000_300, 300),
            _event(6, "piecewise_qp_metric_constraints", 110_000_400, 600),
            _event(7, "piecewise_qp_metric_p_nnz", 110_000_500, 900),
            _event(8, "piecewise_qp_metric_a_nnz", 110_000_600, 1200),
            _event(9, "piecewise_qp_metric_max_iter", 110_000_700, 4000),
            _event(10, "piecewise_qp_metric_profiling", 110_000_800, 1),
            _event(11, "piecewise_qp_metric_solve_us", 110_000_900, 9200),
            _event(12, "piecewise_qp_osqp_solve_enter", 120_000_000),
            _event(13, "piecewise_qp_osqp_solve_exit", 125_000_000),
            _event(14, "piecewise_qp_metric_iterations", 125_000_100, 4000),
            _event(15, "piecewise_qp_metric_status", 125_000_200, 0xFFFFFFFE),
            _event(16, "piecewise_qp_metric_variables", 125_000_300, 300),
            _event(17, "piecewise_qp_metric_constraints", 125_000_400, 600),
            _event(18, "piecewise_qp_metric_p_nnz", 125_000_500, 900),
            _event(19, "piecewise_qp_metric_a_nnz", 125_000_600, 1200),
            _event(20, "piecewise_qp_metric_max_iter", 125_000_700, 4000),
            _event(21, "piecewise_qp_metric_profiling", 125_000_800, 0),
        ]
    )
    phases = pd.DataFrame(
        [
            {"module": "planning", "phase_label": "callback_total", "trace_id": "42", "enter_ns": 90_000_000, "exit_ns": 130_000_000, "latency_ms": 40.0},
            {"module": "planning", "phase_label": "piecewise_jerk_speed", "trace_id": "42", "enter_ns": 95_000_000, "exit_ns": 129_000_000, "latency_ms": 34.0},
            {"module": "planning", "phase_label": "piecewise_qp_primary", "trace_id": "42", "enter_ns": 99_000_000, "exit_ns": 111_000_000, "latency_ms": 12.0},
            {"module": "planning", "phase_label": "piecewise_qp_retry", "trace_id": "42", "enter_ns": 119_000_000, "exit_ns": 126_000_000, "latency_ms": 7.0},
        ]
    )

    result = build_planning_osqp_metrics(events, phases)

    assert list(result["solver_kind"]) == ["speed_primary", "speed_retry"]
    assert list(result["iterations"]) == [50, 4000]
    assert list(result["status_val"]) == [1, -2]
    assert result.iloc[0]["reported_solve_ms"] == 9.2
    assert pd.isna(result.iloc[1]["reported_solve_ms"])
    assert list(result["metrics_complete"]) == [1, 1]
    summary = build_planning_osqp_summary(result)
    assert set(summary["solver_kind"]) == {"speed_primary", "speed_retry"}


def test_sched_attribution_separates_cpu_run_from_not_running_time():
    metrics = pd.DataFrame(
        [
            {
                "trace_id": "42",
                "solve_call_idx": 1,
                "solver_kind": "speed_primary",
                "solver_tid": 77,
                "solve_enter_ns": 100_000_000,
                "solve_exit_ns": 110_000_000,
                "solver_wall_ms": 10.0,
                "iterations": 50,
                "status_name": "solved",
            }
        ]
    )
    slices = {
        77: [
            SchedSlice(77, 2, 100_000_000, 104_000_000, 0.0, 0.0, 4.0, "R"),
            SchedSlice(77, 3, 108_000_000, 110_000_000, 4.0, 4.0, 2.0, "R"),
        ]
    }

    result, quality = attribute_solver_windows(
        metrics,
        slices,
        perf_first_ns=99_000_000,
        perf_last_ns=111_000_000,
        not_running_threshold_ms=1.0,
    )

    assert quality["match_rate"] == 1.0
    assert result.iloc[0]["observed_cpu_run_ms"] == 6.0
    assert result.iloc[0]["observed_not_running_ms"] == 4.0
    assert result.iloc[0]["sched_classification"] == "mixed_compute_and_schedule"


def test_incomplete_metric_call_is_excluded_from_summary():
    events = pd.DataFrame(
        [
            _event(1, "piecewise_qp_osqp_solve_enter", 100_000_000),
            _event(2, "piecewise_qp_osqp_solve_exit", 110_000_000),
            _event(3, "piecewise_qp_metric_iterations", 110_000_100, 50),
        ]
    )

    metrics = build_planning_osqp_metrics(events)

    assert len(metrics) == 1
    assert metrics.iloc[0]["metrics_complete"] == 0
    assert build_planning_osqp_summary(metrics).empty


if __name__ == "__main__":
    test_metrics_keep_multiple_solver_calls_in_one_frame_separate()
    test_sched_attribution_separates_cpu_run_from_not_running_time()
    test_incomplete_metric_call_is_excluded_from_summary()
    print("3 planning tests passed")
