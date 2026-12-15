"""Trace analyzer configuration."""

from __future__ import annotations

import os
import re
from pathlib import Path

SCB_DATA_BASE = Path(os.environ.get("SCB_DATA_BASE", "/apollo/data/scb_data"))


def resolve_trace_run_dir(arg: str) -> Path:
    """Resolve trace directory from SESSION_ID (YYYYMMDDHHMM) or an explicit path."""
    token = arg.strip()
    if re.fullmatch(r"\d{12}", token):
        return SCB_DATA_BASE / token / "trace"

    raw = Path(token).expanduser()
    if raw.is_dir():
        if (raw / "events").is_dir() or (raw / "message_context").is_dir():
            return raw
        trace = raw / "trace"
        if trace.is_dir():
            return trace
    return raw

FUSION_MODULE = "perception.multi_sensor_fusion"
FUSION_OUTPUT_CHANNEL = "/apollo/perception/obstacles"

HANDOFF_MAX_MS: dict[str, float] = {
    "perception_to_prediction": 50.0,
    "prediction_to_planning": 200.0,
    "planning_to_control": 100.0,
}

CHANNEL_EDGES: list[dict[str, str]] = [
    {
        "name": "perception_to_prediction",
        "src_module": FUSION_MODULE,
        "src_channel": FUSION_OUTPUT_CHANNEL,
        "dst_module": "prediction",
        "dst_channel": FUSION_OUTPUT_CHANNEL,
    },
    {
        "name": "prediction_to_planning",
        "src_module": "prediction",
        "src_channel": "/apollo/prediction",
        "dst_module": "planning",
        "dst_channel": "/apollo/prediction",
    },
    {
        "name": "planning_to_control",
        "src_module": "planning",
        "src_channel": "/apollo/planning",
        "dst_module": "control",
        "dst_channel": "/apollo/planning",
    },
]

PROC_ID_MODULES = frozenset(
    {"control", "guardian", "perception.multi_sensor_fusion"}
)
# Prediction normally pairs frame phases by trace_id. Model evaluation can run
# multiple times per frame, so these labels use the unique model_call_id stored
# in proc_id instead. This prevents cross-obstacle and fallback-model pairing.
PROC_ID_PHASE_LABELS = frozenset(
    {
        ("prediction", "model_semantic_lstm"),
        ("prediction", "model_cruise_mlp"),
        ("prediction", "model_junction_mlp"),
        ("prediction", "model_junction_map"),
        ("prediction", "model_vectornet"),
        ("prediction", "model_multi_agent"),
        ("prediction", "model_jointly_prediction_planning"),
        ("prediction", "model_lane_scanning"),
        ("prediction", "model_lane_aggregating"),
        ("prediction", "model_mlp"),
        ("prediction", "model_cyclist_keep_lane"),
        ("prediction", "model_other"),
        ("prediction", "semantic_lstm_feature"),
        ("prediction", "semantic_lstm_inference"),
        ("prediction", "semantic_lstm_postprocess"),
        ("prediction", "cruise_mlp_inference"),
        ("prediction", "junction_mlp_inference"),
        ("prediction", "junction_map_inference"),
        ("prediction", "vectornet_inference"),
        ("prediction", "multi_agent_inference"),
        ("prediction", "jointly_prediction_planning_inference"),
        ("prediction", "mlp_inference"),
    }
)
# Control callback phases use proc_id, whereas Cyber timer handoff phases use
# their non-zero per-fire trace_id.  Keep this explicit so timer_id (often 0)
# never collapses multiple fires into one sample.
TRACE_ID_PHASE_LABELS = frozenset(
    {
        ("control", "cyber_timer_async_enqueue"),
        ("control", "cyber_timer_callback"),
        ("control", "cyber_taskmanager_queue_enqueue"),
        ("control", "cyber_taskmanager_notify_tasks"),
    }
)
DATA_TS_REQUIRED_MODULES = frozenset({"prediction", "planning", "control"})
INPUT_SEQ_REQUIRED_MODULES = frozenset({"prediction", "planning", "control"})
SCHEMA_VERSION = "e2e_trace_v3"
DEFAULT_OUTPUT_SUBDIR = "analysis"
MAX_PHASE_LATENCY_MS = 5000.0

SENSOR_KIND_MODULE: dict[str, str] = {
    "radar": "perception.radar_detection",
    "lidar": "perception.pointcloud_preprocess",
    "camera": "perception.camera_detection_bev",
    "camera_multi_stage": "perception.camera_detection_multi_stage",
}

SENSOR_SCHED_PHASE: dict[str, str] = {
    "perception.radar_detection": "proc_enter",
    "perception.radar4d_detection": "proc_enter",
    "perception.pointcloud_preprocess": "proc_enter",
    "perception.camera_detection_bev": "proc_enter",
    "perception.camera_detection_multi_stage": "proc_enter",
    "perception.camera_detection_single_stage": "proc_enter",
    "perception.multi_sensor_fusion": "proc_enter",
}


PERCEPTION_CALLBACK_MODULES: tuple[str, ...] = (
    "perception.pointcloud_preprocess",
    "perception.lidar_detection",
    "perception.lidar_detection_filter",
    "perception.lidar_tracking",
    "perception.lidar_output",
    "perception.pointcloud_map_based_roi",
    "perception.pointcloud_ground_detection",
    "perception.multi_sensor_fusion",
    "perception.radar_detection",
    "perception.radar4d_detection",
    "perception.camera_detection_single_stage",
    "perception.camera_detection_multi_stage",
    "perception.camera_detection_bev",
    "perception.camera_location_estimation",
    "perception.camera_location_refinement",
    "perception.camera_tracking",
    "perception.traffic_light_detection",
    "perception.traffic_light_recognition",
    "perception.traffic_light_region_proposal",
    "perception.traffic_light_tracking",
    "perception.motion_service",
)

_PERCEPTION_CALLBACK_PHASES = [
    ("proc_enter", "proc_exit", "callback_total"),
    ("proc_enter", "output_pub", "pre_publish"),
    ("output_pub", "proc_exit", "publish_and_tail"),
]

# Phase definitions live here so tools/trace_analyzer is the only supported
# analyzer entry point.  callback_total is the complete callback boundary;
# pre_publish retains the historical proc_enter -> output_pub interval without
# mislabelling it as a complete total.
PHASE_PAIRS: dict[str, list[tuple[str, str, str]]] = {
    module: list(_PERCEPTION_CALLBACK_PHASES)
    for module in PERCEPTION_CALLBACK_MODULES
}
PHASE_PAIRS["perception.lidar_detection"].append(
    ("proc_enter", "proc_fail", "failed_compute")
)
PHASE_PAIRS.update(
    {
        "prediction": [
            ("proc_enter", "proc_exit", "callback_total"),
            ("proc_enter", "output_pub", "pre_publish"),
            ("container_enter", "container_exit", "container_update"),
            ("perception_enter", "perception_exit", "on_perception"),
            ("evaluator_enter", "evaluator_exit", "evaluator"),
            (
                "semantic_map_prepare_enter",
                "semantic_map_prepare_exit",
                "semantic_map_prepare",
            ),
            (
                "semantic_map_run_enter",
                "semantic_map_run_exit",
                "semantic_map_run",
            ),
            (
                "semantic_base_image_enter",
                "semantic_base_image_exit",
                "semantic_base_image",
            ),
            (
                "semantic_base_copy_enter",
                "semantic_base_copy_exit",
                "semantic_base_copy",
            ),
            (
                "semantic_base_async_schedule_enter",
                "semantic_base_async_schedule_exit",
                "semantic_base_async_schedule",
            ),
            (
                "semantic_base_async_submit_enter",
                "semantic_base_async_submit_exit",
                "semantic_base_async_submit",
            ),
            (
                "cyber_taskmanager_queue_enqueue_enter",
                "cyber_taskmanager_queue_enqueue_exit",
                "cyber_taskmanager_queue_enqueue",
            ),
            (
                "cyber_taskmanager_notify_tasks_enter",
                "cyber_taskmanager_notify_tasks_exit",
                "cyber_taskmanager_notify_tasks",
            ),
            (
                "cyber_taskmanager_notify_task_enter",
                "cyber_taskmanager_notify_task_exit",
                "cyber_taskmanager_notify_task",
            ),
            (
                "semantic_base_async_future_replace_enter",
                "semantic_base_async_future_replace_exit",
                "semantic_base_async_future_replace",
            ),
            (
                "semantic_base_async_draw_enter",
                "semantic_base_async_draw_exit",
                "semantic_base_async_draw",
            ),
            (
                "semantic_base_async_lock_wait_enter",
                "semantic_base_async_lock_wait_exit",
                "semantic_base_async_lock_wait",
            ),
            (
                "semantic_draw_roads_enter",
                "semantic_draw_roads_exit",
                "semantic_draw_roads",
            ),
            (
                "semantic_draw_junctions_enter",
                "semantic_draw_junctions_exit",
                "semantic_draw_junctions",
            ),
            (
                "semantic_draw_crosswalks_enter",
                "semantic_draw_crosswalks_exit",
                "semantic_draw_crosswalks",
            ),
            (
                "semantic_draw_lanes_enter",
                "semantic_draw_lanes_exit",
                "semantic_draw_lanes",
            ),
            (
                "semantic_adc_draw_enter",
                "semantic_adc_draw_exit",
                "semantic_adc_draw",
            ),
            (
                "semantic_obstacle_history_draw_enter",
                "semantic_obstacle_history_draw_exit",
                "semantic_obstacle_history_draw",
            ),
            (
                "semantic_history_cache_copy_enter",
                "semantic_history_cache_copy_exit",
                "semantic_history_cache_copy",
            ),
            (
                "semantic_map_display_enter",
                "semantic_map_display_exit",
                "semantic_map_display",
            ),
            (
                "thread_pool_run_enter",
                "thread_pool_run_exit",
                "thread_pool_run",
            ),
            (
                "model_semantic_lstm_enter",
                "model_semantic_lstm_exit",
                "model_semantic_lstm",
            ),
            (
                "model_cruise_mlp_enter",
                "model_cruise_mlp_exit",
                "model_cruise_mlp",
            ),
            (
                "model_junction_mlp_enter",
                "model_junction_mlp_exit",
                "model_junction_mlp",
            ),
            (
                "model_junction_map_enter",
                "model_junction_map_exit",
                "model_junction_map",
            ),
            (
                "model_vectornet_enter",
                "model_vectornet_exit",
                "model_vectornet",
            ),
            (
                "model_multi_agent_enter",
                "model_multi_agent_exit",
                "model_multi_agent",
            ),
            (
                "model_jointly_prediction_planning_enter",
                "model_jointly_prediction_planning_exit",
                "model_jointly_prediction_planning",
            ),
            (
                "model_lane_scanning_enter",
                "model_lane_scanning_exit",
                "model_lane_scanning",
            ),
            (
                "model_lane_aggregating_enter",
                "model_lane_aggregating_exit",
                "model_lane_aggregating",
            ),
            ("model_mlp_enter", "model_mlp_exit", "model_mlp"),
            (
                "model_cyclist_keep_lane_enter",
                "model_cyclist_keep_lane_exit",
                "model_cyclist_keep_lane",
            ),
            ("model_other_enter", "model_other_exit", "model_other"),
            (
                "semantic_lstm_feature_enter",
                "semantic_lstm_feature_exit",
                "semantic_lstm_feature",
            ),
            (
                "semantic_lstm_inference_enter",
                "semantic_lstm_inference_exit",
                "semantic_lstm_inference",
            ),
            (
                "semantic_lstm_postprocess_enter",
                "semantic_lstm_postprocess_exit",
                "semantic_lstm_postprocess",
            ),
            (
                "cruise_mlp_inference_enter",
                "cruise_mlp_inference_exit",
                "cruise_mlp_inference",
            ),
            (
                "junction_mlp_inference_enter",
                "junction_mlp_inference_exit",
                "junction_mlp_inference",
            ),
            (
                "junction_map_inference_enter",
                "junction_map_inference_exit",
                "junction_map_inference",
            ),
            (
                "vectornet_inference_enter",
                "vectornet_inference_exit",
                "vectornet_inference",
            ),
            (
                "multi_agent_inference_enter",
                "multi_agent_inference_exit",
                "multi_agent_inference",
            ),
            (
                "jointly_prediction_planning_inference_enter",
                "jointly_prediction_planning_inference_exit",
                "jointly_prediction_planning_inference",
            ),
            (
                "mlp_inference_enter",
                "mlp_inference_exit",
                "mlp_inference",
            ),
            ("predictor_enter", "predictor_exit", "predictor"),
            ("writer_enter", "writer_done", "writer"),
            ("writer_done", "proc_exit", "post_publish_tail"),
        ],
        "planning": [
            ("proc_enter", "proc_exit", "callback_total"),
            ("proc_enter", "output_pub", "pre_publish"),
            ("runonce_enter", "runonce_exit", "runonce"),
            (
                "vehicle_state_update_enter",
                "vehicle_state_update_exit",
                "vehicle_state_update",
            ),
            ("frame_init_enter", "frame_init_exit", "frame_init"),
            ("reference_line_enter", "reference_line_exit", "reference_line"),
            ("stitching_enter", "stitching_exit", "stitching"),
            ("traffic_decider_enter", "traffic_decider_exit", "traffic_decider"),
            ("planner_enter", "planner_exit", "planner"),
            (
                "lane_follow_path_enter",
                "lane_follow_path_exit",
                "lane_follow_path",
            ),
            (
                "lane_path_start_state_enter",
                "lane_path_start_state_exit",
                "lane_path_start_state",
            ),
            (
                "lane_path_bounds_enter",
                "lane_path_bounds_exit",
                "lane_path_bounds",
            ),
            (
                "lane_path_optimize_enter",
                "lane_path_optimize_exit",
                "lane_path_optimize",
            ),
            (
                "lane_path_qp_prepare_enter",
                "lane_path_qp_prepare_exit",
                "lane_path_qp_prepare",
            ),
            (
                "lane_path_qp_solve_enter",
                "lane_path_qp_solve_exit",
                "lane_path_qp_solve",
            ),
            (
                "lane_path_output_build_enter",
                "lane_path_output_build_exit",
                "lane_path_output_build",
            ),
            (
                "lane_path_assess_enter",
                "lane_path_assess_exit",
                "lane_path_assess",
            ),
            (
                "piecewise_jerk_speed_enter",
                "piecewise_jerk_speed_exit",
                "piecewise_jerk_speed",
            ),
            (
                "piecewise_bounds_build_enter",
                "piecewise_bounds_build_exit",
                "piecewise_bounds_build",
            ),
            (
                "piecewise_qp_setup_enter",
                "piecewise_qp_setup_exit",
                "piecewise_qp_setup",
            ),
            (
                "piecewise_qp_optimize_enter",
                "piecewise_qp_optimize_exit",
                "piecewise_qp_optimize",
            ),
            (
                "piecewise_qp_primary_enter",
                "piecewise_qp_primary_exit",
                "piecewise_qp_primary",
            ),
            (
                "piecewise_qp_formulate_enter",
                "piecewise_qp_formulate_exit",
                "piecewise_qp_formulate",
            ),
            (
                "piecewise_qp_osqp_setup_enter",
                "piecewise_qp_osqp_setup_exit",
                "piecewise_qp_osqp_setup",
            ),
            (
                "piecewise_qp_osqp_solve_enter",
                "piecewise_qp_osqp_solve_exit",
                "piecewise_qp_osqp_solve",
            ),
            (
                "piecewise_qp_solution_extract_enter",
                "piecewise_qp_solution_extract_exit",
                "piecewise_qp_solution_extract",
            ),
            (
                "piecewise_qp_cleanup_enter",
                "piecewise_qp_cleanup_exit",
                "piecewise_qp_cleanup",
            ),
            (
                "piecewise_qp_retry_enter",
                "piecewise_qp_retry_exit",
                "piecewise_qp_retry",
            ),
            (
                "piecewise_output_extract_enter",
                "piecewise_output_extract_exit",
                "piecewise_output_extract",
            ),
            (
                "trajectory_finalize_enter",
                "trajectory_finalize_exit",
                "trajectory_finalize",
            ),
            ("runonce_exit", "writer_enter", "pre_write"),
            ("writer_enter", "writer_done", "writer"),
            ("writer_done", "proc_exit", "post_publish_tail"),
        ],
        "control": [
            ("proc_enter", "proc_exit", "callback_total"),
            (
                "cyber_timer_async_enqueue_enter",
                "cyber_timer_async_enqueue_exit",
                "cyber_timer_async_enqueue",
            ),
            (
                "cyber_timer_callback_enter",
                "cyber_timer_callback_exit",
                "cyber_timer_callback",
            ),
            (
                "cyber_taskmanager_queue_enqueue_enter",
                "cyber_taskmanager_queue_enqueue_exit",
                "cyber_taskmanager_queue_enqueue",
            ),
            (
                "cyber_taskmanager_notify_tasks_enter",
                "cyber_taskmanager_notify_tasks_exit",
                "cyber_taskmanager_notify_tasks",
            ),
            (
                "cyber_taskmanager_notify_task_enter",
                "cyber_taskmanager_notify_task_exit",
                "cyber_taskmanager_notify_task",
            ),
            ("proc_enter", "output_pub", "pre_publish"),
            ("proc_enter", "observe_done", "observe"),
            ("observe_done", "proc_ready", "localview_assembly"),
            ("proc_ready", "check_input_enter", "pre_check_input"),
            ("check_input_enter", "check_input_exit", "check_input"),
            ("solve_enter", "solve_exit", "solve"),
            ("solve_exit", "cmd_write_enter", "post_solve"),
            ("cmd_write_enter", "cmd_write_done", "cmd_write"),
            ("cmd_write_done", "proc_exit", "post_command_publish_tail"),
            ("interactive_pub_enter", "interactive_pub_done", "interactive_pub"),
        ],
        "guardian": [
            ("proc_enter", "proc_exit", "callback_total"),
            ("proc_enter", "output_pub", "pre_publish"),
            ("output_pub", "proc_exit", "publish_and_tail"),
        ],
    }
)

SCHED_PHASE: dict[str, str] = {module: "proc_enter" for module in PHASE_PAIRS}

# Kept as a public compatibility constant for downstream imports.  The strict
# analyzer pairs by trace_id/proc_id and does not perform sequence fallback.
SKIP_SEQ_MODS: dict[str, set[str]] = {}

# --- SOP fixed configs (PHASE_PAIR / HANDOFF_EDGE live above as PHASE_PAIRS / CHANNEL_EDGES) ---

# Fallback only when trace inference and CLI overrides are unavailable.
FALLBACK_PERIOD_MS: dict[str, float] = {
    "default": 100.0,
    "sensor_to_fusion": 100.0,
    "fusion_to_prediction": 100.0,
    "prediction_to_planning": 100.0,
    "planning_internal": 100.0,
    "planning_to_control": 100.0,
    "control_consume_or_reuse": 10.0,
}

# Deprecated alias — use resolve_run_periods() instead of reading this directly.
EXPECTED_PERIOD_MS = FALLBACK_PERIOD_MS

DROP_RULE_CONFIG: dict = {
    "hard_drop": {
        # timestamp_order_error is instrumentation clock-order noise, not a drop.
        "handoff_reasons": frozenset({"no_dst_in", "exceed_window"}),
        "min_gap_ms": 150.0,
    },
    "soft_drop": {
        "stale_control_cycles": 2,
    },
    "edge_to_break_stage": {
        "perception_to_prediction": "fusion_to_prediction",
        "prediction_to_planning": "prediction_to_planning",
        "planning_to_control": "planning_to_control",
    },
}

BREAK_STAGE_ORDER: list[str] = [
    "sensor_to_fusion",
    "fusion_to_prediction",
    "prediction_to_planning",
    "planning_internal",
    "planning_to_control",
    "control_consume_or_reuse",
]

TIME_BIN_S: float = 1.0
TIME_BIN_CONFIG: dict = {
    "bin_s": TIME_BIN_S,
    "data_age_anomaly_ms": 500.0,
}

STARTUP_UNSTABLE_DURATION_S: float = 5.0

LATENCY_ANOMALY_RT_MS: float = 200.0

QUALITY_THRESHOLDS: dict[str, float] = {
    "trace_coverage_pass": 0.95,
    "trace_coverage_warn": 0.90,
    "complete_path_pass": 0.80,
    "complete_path_warn": 0.60,
    "handoff_unmatched_warn": 0.05,
    "handoff_unmatched_fail": 0.15,
    "phase_fallback_warn": 0.20,
    "phase_fallback_fail": 0.40,
    "origin_missing_warn": 0.05,
    "origin_missing_fail": 0.15,
    "startup_duration_warn": 10.0,
    "startup_duration_fail": 30.0,
}

ANALYZER_VERSION = "sop_v1.2"

# Core stack modules (always attempt); perception modules auto-added when events exist.
PLOT_MODULES_CORE: list[str] = [
    "prediction",
    "planning",
    "control",
    "perception.radar_detection",
    "perception.pointcloud_preprocess",
    "perception.multi_sensor_fusion",
]
