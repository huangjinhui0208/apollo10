"""Regression tests for strict module-phase pairing."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import pandas as pd

TOOLS_ROOT = Path(__file__).resolve().parents[2]
if str(TOOLS_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOLS_ROOT))

from trace_analyzer.analysis.module_phase import (
    _format_module_phase_table,
    pair_phases_all,
)
from trace_analyzer.config import PHASE_PAIRS


def _event(module: str, phase: str, mono_ns: int, event_id: str,
           trace_id: str = "0", proc_id: int = 0) -> dict:
    return {
        "module": module,
        "phase": phase,
        "mono_ns": mono_ns,
        "event_id": event_id,
        "trace_id": trace_id,
        "proc_id": proc_id,
    }


class StrictModulePhasePairingTest(unittest.TestCase):
    def test_does_not_pair_with_next_cycle(self):
        events = pd.DataFrame(
            [
                _event("planning", "writer_done", 200, "enter-1", "1", 1),
                _event("planning", "output_pub", 100, "exit-1", "1", 1),
                _event("planning", "output_pub", 300, "exit-2", "2", 2),
            ]
        )
        detail = pair_phases_all(
            events, "planning", "writer_done", "output_pub", "post_write"
        )
        self.assertTrue(detail.empty)

    def test_pairs_same_trace_id(self):
        events = pd.DataFrame(
            [
                _event("planning", "planner_enter", 100, "enter", "7", 1),
                _event("planning", "planner_exit", 2_000_100, "exit", "7", 1),
            ]
        )
        detail = pair_phases_all(
            events, "planning", "planner_enter", "planner_exit", "planner"
        )
        self.assertEqual(len(detail), 1)
        self.assertEqual(detail.iloc[0]["pair_method"], "trace_id")
        self.assertAlmostEqual(float(detail.iloc[0]["latency_ms"]), 2.0)

    def test_pairs_repeated_trace_id_by_occurrence(self):
        events = pd.DataFrame(
            [
                _event("planning", "qp_enter", 100, "enter-1", "7", 0),
                _event("planning", "qp_exit", 1_000_100, "exit-1", "7", 0),
                _event("planning", "qp_enter", 2_000_100, "enter-2", "7", 0),
                _event("planning", "qp_exit", 4_000_100, "exit-2", "7", 0),
            ]
        )
        detail = pair_phases_all(events, "planning", "qp_enter", "qp_exit", "qp")
        self.assertEqual(len(detail), 2)
        self.assertEqual(sorted(detail["latency_ms"].tolist()), [1.0, 2.0])

    def test_drops_repeated_trace_id_when_a_boundary_is_missing(self):
        events = pd.DataFrame(
            [
                _event("planning", "qp_enter", 100, "enter-1", "7", 0),
                _event("planning", "qp_exit", 1_000_100, "exit-1", "7", 0),
                _event("planning", "qp_enter", 2_000_100, "enter-2", "7", 0),
            ]
        )
        detail = pair_phases_all(events, "planning", "qp_enter", "qp_exit", "qp")
        self.assertTrue(detail.empty)

    def test_keeps_valid_pairs_when_an_async_exit_is_missing(self):
        events = pd.DataFrame(
            [
                _event("prediction", "async_enter", 100, "enter-7", "7", 0),
                _event("prediction", "async_exit", 2_000_100, "exit-7", "7", 0),
                _event("prediction", "async_enter", 3_000_100, "enter-8", "8", 0),
            ]
        )
        detail = pair_phases_all(
            events, "prediction", "async_enter", "async_exit", "async"
        )
        self.assertEqual(len(detail), 1)
        self.assertEqual(str(detail.iloc[0]["trace_id"]), "7")
        self.assertAlmostEqual(float(detail.iloc[0]["latency_ms"]), 2.0)

    def test_control_pairs_same_proc_id(self):
        events = pd.DataFrame(
            [
                _event("control", "proc_enter", 100, "enter", "0", 9),
                _event("control", "output_pub", 1_000_100, "exit", "0", 9),
            ]
        )
        detail = pair_phases_all(
            events, "control", "proc_enter", "output_pub", "total"
        )
        self.assertEqual(len(detail), 1)
        self.assertEqual(detail.iloc[0]["pair_method"], "proc_id")
        self.assertTrue(bool(detail.iloc[0]["traced"]))
        self.assertAlmostEqual(float(detail.iloc[0]["latency_ms"]), 1.0)

    def test_control_timer_phase_uses_fire_trace_id(self):
        events = pd.DataFrame(
            [
                _event(
                    "control", "cyber_timer_async_enqueue_enter", 100,
                    "enter", "77", 0,
                ),
                _event(
                    "control", "cyber_timer_async_enqueue_exit", 1_000_100,
                    "exit", "77", 0,
                ),
            ]
        )
        detail = pair_phases_all(
            events,
            "control",
            "cyber_timer_async_enqueue_enter",
            "cyber_timer_async_enqueue_exit",
            "cyber_timer_async_enqueue",
        )
        self.assertEqual(len(detail), 1)
        self.assertEqual(detail.iloc[0]["pair_method"], "trace_id")
        self.assertAlmostEqual(float(detail.iloc[0]["latency_ms"]), 1.0)

    def test_prediction_model_calls_pair_by_unique_proc_id(self):
        events = pd.DataFrame(
            [
                _event("prediction", "model_semantic_lstm_enter", 100,
                       "enter-1", "frame-7", 101),
                _event("prediction", "model_semantic_lstm_exit", 1_000_100,
                       "exit-1", "frame-7", 101),
                _event("prediction", "model_semantic_lstm_enter", 2_000_100,
                       "enter-2", "frame-7", 102),
                _event("prediction", "model_semantic_lstm_exit", 4_000_100,
                       "exit-2", "frame-7", 102),
            ]
        )
        detail = pair_phases_all(
            events, "prediction", "model_semantic_lstm_enter",
            "model_semantic_lstm_exit", "model_semantic_lstm"
        )
        self.assertEqual(len(detail), 2)
        self.assertEqual(set(detail["pair_method"]), {"proc_id"})
        self.assertEqual(set(detail["proc_id"]), {101, 102})
        self.assertEqual(sorted(detail["latency_ms"].tolist()), [1.0, 2.0])

    def test_vectorized_table_format_preserves_identity_and_sample_order(self):
        detail = pd.DataFrame(
            [
                {
                    "module": "planning",
                    "phase_label": "callback_total",
                    "phase_pair": "proc_enter->proc_exit",
                    "trace_id": "7",
                    "proc_id": 0,
                    "mono_ns_start": 100,
                    "mono_ns_end": 1_000_100,
                    "latency_ms": 1.0,
                    "traced": True,
                    "pair_method": "trace_id",
                },
                {
                    "module": "planning",
                    "phase_label": "callback_total",
                    "phase_pair": "proc_enter->proc_exit",
                    "trace_id": "8",
                    "proc_id": 0,
                    "mono_ns_start": 2_000_100,
                    "mono_ns_end": 4_000_100,
                    "latency_ms": 2.0,
                    "traced": True,
                    "pair_method": "trace_id",
                },
                {
                    "module": "control",
                    "phase_label": "callback_total",
                    "phase_pair": "proc_enter->proc_exit",
                    "trace_id": "0",
                    "proc_id": 9,
                    "mono_ns_start": 300,
                    "mono_ns_end": 500_300,
                    "latency_ms": 0.5,
                    "traced": True,
                    "pair_method": "proc_id",
                },
            ],
            index=[4, 8, 12],
        )
        e2e = pd.DataFrame(
            [{"complete_path": True, "fusion_trace_id": "7",
              "parent_trace_id": "parent-7"}]
        )
        trace_link = pd.DataFrame(
            [{"parent_trace_id": "7", "sensor_kind": "lidar"}]
        )
        table = _format_module_phase_table(detail, e2e, trace_link)
        planning = table[table["module"] == "planning"].reset_index(drop=True)

        self.assertEqual(planning["sample_idx"].tolist(), [0, 1])
        self.assertEqual(planning["enter_phase"].tolist(), ["proc_enter"] * 2)
        self.assertEqual(planning["exit_phase"].tolist(), ["proc_exit"] * 2)
        self.assertEqual(planning["has_trace_id"].tolist(), [1, 1])
        self.assertEqual(planning["is_e2e_related"].tolist(), [1, 0])
        self.assertEqual(planning["fusion_trace_id"].tolist(), ["7", "0"])
        self.assertEqual(planning["sensor_kind"].tolist(), ["lidar", ""])
        control = table[table["module"] == "control"].iloc[0]
        self.assertEqual(int(control["proc_id"]), 9)
        self.assertEqual(int(control["is_complete_pair"]), 1)

    def test_fusion_pairs_proc_id_across_trace_id_change(self):
        events = pd.DataFrame(
            [
                _event(
                    "perception.multi_sensor_fusion",
                    "proc_enter",
                    100,
                    "enter",
                    "lidar-parent",
                    11,
                ),
                _event(
                    "perception.multi_sensor_fusion",
                    "output_pub",
                    2_000_100,
                    "output",
                    "fused-child",
                    11,
                ),
                _event(
                    "perception.multi_sensor_fusion",
                    "proc_exit",
                    3_000_100,
                    "exit",
                    "lidar-parent",
                    11,
                ),
            ]
        )
        total = pair_phases_all(
            events,
            "perception.multi_sensor_fusion",
            "proc_enter",
            "proc_exit",
            "callback_total",
        )
        pre_publish = pair_phases_all(
            events,
            "perception.multi_sensor_fusion",
            "proc_enter",
            "output_pub",
            "pre_publish",
        )
        self.assertEqual(len(total), 1)
        self.assertEqual(len(pre_publish), 1)
        self.assertEqual(total.iloc[0]["pair_method"], "proc_id")
        self.assertTrue(bool(total.iloc[0]["traced"]))
        self.assertAlmostEqual(float(total.iloc[0]["latency_ms"]), 3.0)
        self.assertAlmostEqual(float(pre_publish.iloc[0]["latency_ms"]), 2.0)

    def test_callback_total_is_configured_for_current_chain(self):
        modules = (
            "perception.pointcloud_preprocess",
            "perception.pointcloud_map_based_roi",
            "perception.pointcloud_ground_detection",
            "perception.lidar_detection",
            "perception.lidar_detection_filter",
            "perception.lidar_tracking",
            "perception.radar_detection",
            "perception.multi_sensor_fusion",
            "prediction",
            "planning",
            "control",
            "guardian",
        )
        for module in modules:
            self.assertIn(
                ("proc_enter", "proc_exit", "callback_total"),
                PHASE_PAIRS[module],
            )

    def test_unmeasurable_post_write_is_not_configured(self):
        for module in ("prediction", "planning", "control"):
            labels = [label for _, _, label in PHASE_PAIRS[module]]
            self.assertNotIn("post_write", labels)

    def test_planning_frame_init_matches_real_init_frame_boundary(self):
        self.assertIn(
            (
                "vehicle_state_update_enter",
                "vehicle_state_update_exit",
                "vehicle_state_update",
            ),
            PHASE_PAIRS["planning"],
        )
        self.assertIn(
            ("frame_init_enter", "frame_init_exit", "frame_init"),
            PHASE_PAIRS["planning"],
        )

    def test_planning_hotspot_task_phases_are_configured(self):
        self.assertIn(
            (
                "lane_follow_path_enter",
                "lane_follow_path_exit",
                "lane_follow_path",
            ),
            PHASE_PAIRS["planning"],
        )
        self.assertIn(
            (
                "piecewise_jerk_speed_enter",
                "piecewise_jerk_speed_exit",
                "piecewise_jerk_speed",
            ),
            PHASE_PAIRS["planning"],
        )

    def test_prediction_evaluator_subphases_are_configured(self):
        expected = (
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
                "thread_pool_run_enter",
                "thread_pool_run_exit",
                "thread_pool_run",
            ),
        )
        for phase_pair in expected:
            self.assertIn(phase_pair, PHASE_PAIRS["prediction"])

    def test_planning_hotspot_internal_phases_are_configured(self):
        expected = (
            ("lane_path_bounds_enter", "lane_path_bounds_exit", "lane_path_bounds"),
            (
                "lane_path_optimize_enter",
                "lane_path_optimize_exit",
                "lane_path_optimize",
            ),
            (
                "lane_path_assess_enter",
                "lane_path_assess_exit",
                "lane_path_assess",
            ),
            (
                "piecewise_bounds_build_enter",
                "piecewise_bounds_build_exit",
                "piecewise_bounds_build",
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
                "piecewise_qp_osqp_solve_enter",
                "piecewise_qp_osqp_solve_exit",
                "piecewise_qp_osqp_solve",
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
                "piecewise_output_extract_enter",
                "piecewise_output_extract_exit",
                "piecewise_output_extract",
            ),
        )
        for phase_pair in expected:
            self.assertIn(phase_pair, PHASE_PAIRS["planning"])

    def test_prediction_semantic_map_internal_phases_are_configured(self):
        expected = (
            (
                "semantic_base_image_enter",
                "semantic_base_image_exit",
                "semantic_base_image",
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
                "semantic_base_async_future_replace_enter",
                "semantic_base_async_future_replace_exit",
                "semantic_base_async_future_replace",
            ),
            (
                "semantic_base_async_lock_wait_enter",
                "semantic_base_async_lock_wait_exit",
                "semantic_base_async_lock_wait",
            ),
            (
                "semantic_obstacle_history_draw_enter",
                "semantic_obstacle_history_draw_exit",
                "semantic_obstacle_history_draw",
            ),
        )
        for phase_pair in expected:
            self.assertIn(phase_pair, PHASE_PAIRS["prediction"])

    def test_prediction_model_phases_are_configured(self):
        expected = (
            (
                "model_semantic_lstm_enter",
                "model_semantic_lstm_exit",
                "model_semantic_lstm",
            ),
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
                "vectornet_inference_enter",
                "vectornet_inference_exit",
                "vectornet_inference",
            ),
        )
        for phase_pair in expected:
            self.assertIn(phase_pair, PHASE_PAIRS["prediction"])


if __name__ == "__main__":
    unittest.main()
