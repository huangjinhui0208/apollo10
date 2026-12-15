import unittest

import pandas as pd

from trace_analyzer.analysis.trace_link import build_trace_link_table


class TraceLinkIndexTest(unittest.TestCase):
    def test_preindexed_bounds_preserve_origin_and_fusion_semantics(self):
        events = pd.DataFrame(
            [
                {
                    "module": "perception.pointcloud_preprocess",
                    "phase": "other",
                    "trace_id": "11",
                    "mono_ns": 100,
                },
                {
                    "module": "perception.pointcloud_preprocess",
                    "phase": "proc_enter",
                    "trace_id": "11",
                    "mono_ns": 120,
                },
                {
                    "module": "perception.multi_sensor_fusion",
                    "phase": "tick",
                    "trace_id": "21",
                    "mono_ns": 200,
                },
                {
                    "module": "perception.multi_sensor_fusion",
                    "phase": "proc_enter",
                    "trace_id": "21",
                    "mono_ns": 210,
                },
                {
                    "module": "perception.multi_sensor_fusion",
                    "phase": "output_pub",
                    "trace_id": "21",
                    "mono_ns": 300,
                },
                {
                    "module": "planning",
                    "phase": "proc_enter",
                    "trace_id": "21",
                    "mono_ns": 250,
                },
            ]
        )
        fusion = pd.DataFrame(
            [
                {
                    "run_id": "run",
                    "fusion_trace_id": "21",
                    "parent_trace_id": "11",
                    "sensor": "lidar_front",
                    "sensor_kind": "lidar",
                    "is_main_sensor": True,
                    "sensor_ts_ns": 90,
                    "frame_time_ns": 95,
                }
            ]
        )

        result = build_trace_link_table(fusion, events)

        self.assertEqual(len(result), 1)
        row = result.iloc[0]
        self.assertEqual(row["sensor_origin_ns"], 120)
        self.assertEqual(row["fusion_input_ns"], 210)
        self.assertEqual(row["fusion_output_ns"], 300)
        self.assertEqual(row["primary_parent_trace_id"], "11")

    def test_missing_expected_phase_falls_back_to_earliest_event(self):
        events = pd.DataFrame(
            [
                {
                    "module": "perception.radar_detection",
                    "phase": "fallback",
                    "trace_id": "12",
                    "mono_ns": 400,
                },
                {
                    "module": "perception.multi_sensor_fusion",
                    "phase": "tick",
                    "trace_id": "22",
                    "mono_ns": 500,
                },
            ]
        )
        fusion = pd.DataFrame(
            [
                {
                    "run_id": "run",
                    "fusion_trace_id": "22",
                    "parent_trace_id": "12",
                    "sensor": "radar_front",
                    "sensor_kind": "radar",
                    "is_main_sensor": False,
                    "sensor_ts_ns": 390,
                    "frame_time_ns": 395,
                }
            ]
        )

        row = build_trace_link_table(fusion, events).iloc[0]

        self.assertEqual(row["sensor_origin_ns"], 400)
        self.assertEqual(row["fusion_input_ns"], 500)
        self.assertEqual(row["fusion_output_ns"], 500)


if __name__ == "__main__":
    unittest.main()
