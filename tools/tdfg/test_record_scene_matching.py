"""A truncated capture should draw only exact-matched, usable Record layers."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

from prepare_record_inputs import validate_record_coordinates
from record_business import build_record_business


class RecordSceneMatchingTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.record = self.root / "inputs/record"
        self.key = {"record_file": "sample.record", "channel": "/apollo/planning",
                    "header_sequence_num": "20", "header_lidar_timestamp": "1001"}
        self.csv("02_planning/planning_header.csv", [{**self.key, "planning_seq": "20"}])
        self.csv("02_planning/planning_trajectory_summary.csv", [{**self.key, "trajectory_point_size": "2",
            "total_path_length": "1", "total_path_time": "1", "trajectory_type": "NORMAL", "is_replan": "0"}])
        self.csv("02_planning/planning_trajectory_points.csv", [{**self.key, "point_index": str(i),
            "traj_x": str(i), "traj_y": "0", "traj_theta": "0", "traj_relative_time": str(i)} for i in range(2)])
        self.payload = {"run": {"run_id": "sample"}, "frames": [
            {"id": "source-1", "source_timestamp_ns": "1001", "control_uses": [],
             "nodes": [{"id": "p1", "kind": "module", "module": "planning", "sequence": "20"}]},
            {"id": "source-2", "source_timestamp_ns": "1002", "control_uses": [],
             "nodes": [{"id": "p2", "kind": "module", "module": "planning", "sequence": "21"}]}]}

    def csv(self, relative, rows):
        path = self.record / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        return path

    def validate(self):
        report = validate_record_coordinates(self.record, "sample", self.root)
        (self.root / "record_coordinate_validation.json").write_text(json.dumps(report), encoding="utf-8")
        return report

    def prediction(self, *, trajectory_index="0", point_index="0"):
        key = {**self.key, "channel": "/apollo/prediction", "header_sequence_num": "11"}
        self.csv("04_prediction_perception/prediction_obstacles.csv", [{**key,
            "obstacle_id": "1", "obstacle_type": "VEHICLE", "x": "20", "y": "30"}])
        point = {**key, "obstacle_id": "1", "trajectory_index": trajectory_index,
            "point_index": point_index, "probability": "1", "pred_x": "20", "pred_y": "30", "pred_relative_time": "0"}
        self.csv("04_prediction_perception/prediction_trajectories.csv", [point])
        (self.root / "inputs/record_prediction_headers.jsonl").write_text(json.dumps({**key, "obstacle_count": 1}) + "\n")
        if not any(node["id"] == "r1" for node in self.payload["frames"][0]["nodes"]):
            self.payload["frames"][0]["nodes"].append({"id": "r1", "kind": "module", "module": "prediction", "sequence": "11"})
        return point

    def test_planning_only_and_record_boundary_are_independent(self):
        self.validate()
        result = build_record_business(self.payload, self.root)
        matched, unmatched = (result["frames"][key] for key in ("source-1", "source-2"))
        self.assertTrue(matched["planning"][0]["spatial_usable"])
        self.assertEqual(len(matched["planning"][0]["points"]), 2)
        self.assertTrue(matched["spatial_alignment_verified"])
        self.assertFalse(unmatched["planning"][0]["record_matched"])
        self.assertFalse(unmatched["planning"][0]["spatial_usable"])
        self.assertEqual(unmatched["planning"][0]["points"], [])
        self.assertEqual(result["audit"]["record_overlap"]["source_frames_with_record"], 1)
        self.assertEqual(result["audit"]["record_overlap"]["source_frames_without_record"], 1)

    def test_bad_prediction_geometry_does_not_hide_valid_planning(self):
        key = {**self.key, "channel": "/apollo/prediction", "header_sequence_num": "11"}
        self.csv("04_prediction_perception/prediction_obstacles.csv", [{**key,
            "obstacle_id": "1", "obstacle_type": "VEHICLE", "x": "20", "y": "30"}])
        self.csv("04_prediction_perception/prediction_trajectories.csv", [{**key,
            "obstacle_id": "1", "trajectory_index": "0", "point_index": "0", "probability": "1",
            "pred_x": "20", "pred_y": "-30", "pred_relative_time": "0"}])
        (self.root / "inputs/record_prediction_headers.jsonl").write_text(json.dumps({**key, "obstacle_count": 1}) + "\n")
        self.payload["frames"][0]["nodes"].append({"id": "r1", "kind": "module", "module": "prediction", "sequence": "11"})
        self.validate()
        frame = build_record_business(self.payload, self.root)["frames"]["source-1"]
        self.assertTrue(frame["prediction"]["matched"])
        self.assertFalse(frame["prediction"]["trajectories"][0]["spatial_usable"])
        self.assertTrue(frame["planning"][0]["spatial_usable"])
        self.assertTrue(frame["spatial_alignment_verified"])

    def test_message_with_missing_trajectory_points_is_not_drawn_as_complete(self):
        self.csv("02_planning/planning_trajectory_summary.csv", [{**self.key, "trajectory_point_size": "3",
            "total_path_length": "1", "total_path_time": "1", "trajectory_type": "NORMAL", "is_replan": "0"}])
        self.validate()
        frame = build_record_business(self.payload, self.root)["frames"]["source-1"]
        self.assertTrue(frame["planning"][0]["record_matched"])
        self.assertFalse(frame["planning"][0]["points_available"])
        self.assertFalse(frame["planning"][0]["spatial_usable"])
        self.assertEqual(frame["planning"][0]["points"], [])

    def test_nonnumeric_planning_xy_is_unavailable_without_blocking_prediction(self):
        self.prediction()
        self.csv("02_planning/planning_trajectory_points.csv", [{**self.key,
            "point_index": str(i), "traj_x": "broken" if i == 0 else "1", "traj_y": "0",
            "traj_theta": "0", "traj_relative_time": str(i)} for i in range(2)])
        report = self.validate()
        self.assertEqual(report["messages"]["planning"][0]["status"], "failed")
        frame = build_record_business(self.payload, self.root)["frames"]["source-1"]
        self.assertFalse(frame["planning"][0]["spatial_usable"])
        self.assertIsNone(frame["planning"][0]["points"][0]["x"])
        self.assertTrue(frame["prediction"]["trajectories"][0]["spatial_usable"])
        self.assertTrue(frame["spatial_alignment_verified"])

    def test_invalid_prediction_trajectory_index_cannot_abort_valid_planning(self):
        for invalid in ("bad", "-1", ""):
            with self.subTest(trajectory_index=invalid):
                self.prediction(trajectory_index=invalid)
                report = self.validate()
                self.assertEqual(report["messages"]["prediction"][0]["trajectory_checks"][0]["status"], "failed")
                frame = build_record_business(self.payload, self.root)["frames"]["source-1"]
                self.assertTrue(frame["planning"][0]["spatial_usable"])
                self.assertTrue(frame["prediction"]["matched"])
                self.assertEqual(frame["prediction"]["trajectories"], [])

    def test_invalid_prediction_point_index_is_audited_without_plotting_a_partial_path(self):
        point = self.prediction()
        self.csv("04_prediction_perception/prediction_trajectories.csv", [point, {**point, "point_index": "bad"}])
        report = self.validate()
        check = report["messages"]["prediction"][0]["trajectory_checks"][0]
        self.assertEqual(check["status"], "failed")
        self.assertEqual(check["point_count"], 2)
        self.assertEqual(check["invalid_numeric_rows"], 1)
        frame = build_record_business(self.payload, self.root)["frames"]["source-1"]
        self.assertFalse(frame["prediction"]["trajectories"][0]["spatial_usable"])
        self.assertTrue(frame["planning"][0]["spatial_usable"])

    def test_invalid_planning_point_index_does_not_disable_prediction(self):
        self.prediction()
        self.csv("02_planning/planning_trajectory_points.csv", [{**self.key,
            "point_index": "0" if i == 0 else "bad", "traj_x": str(i), "traj_y": "0",
            "traj_theta": "0", "traj_relative_time": str(i)} for i in range(2)])
        report = self.validate()
        self.assertEqual(report["messages"]["planning"][0]["status"], "failed")
        frame = build_record_business(self.payload, self.root)["frames"]["source-1"]
        self.assertFalse(frame["planning"][0]["points_available"])
        self.assertEqual(frame["planning"][0]["points"], [])
        self.assertTrue(frame["prediction"]["trajectories"][0]["spatial_usable"])


if __name__ == "__main__":
    unittest.main()
