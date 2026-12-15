import csv
import json
from pathlib import Path
import tempfile
import unittest

from prepare_record_inputs import prepare_record_inputs, validate_record_coordinates


class PrepareRecordInputsTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.run, self.analysis = self.root / "run", self.root / "analysis"
        self.record = self.run / "record"
        self.record.mkdir(parents=True)
        self.addCleanup(self.temp.cleanup)
        summary = self.record / "00_meta/record_summary.json"
        summary.parent.mkdir(parents=True)
        summary.write_text(json.dumps({"record_files": ["this-run.record"]}), encoding="utf-8")

    def csv(self, relative, rows):
        path = self.record / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        return path

    def raw_row(self, *, obstacle_count=0):
        tag = "1791528128259249721"
        return {"record_file": "this-run.record", "channel": "/apollo/perception/obstacles",
                "header_sequence_num": "17", "header_lidar_timestamp": tag,
                "raw_json": json.dumps({"header": {"sequence_num": 17, "lidar_timestamp": tag},
                                        "perception_obstacle": [{"id": i} for i in range(obstacle_count)]}, indent=2)}

    def test_multiline_csv_headers_keep_zero_messages_and_integer_identity(self):
        source = self.csv("04_prediction_perception/perception_raw.jsonl", [self.raw_row()])
        original = source.read_bytes()
        audit = prepare_record_inputs(self.run, self.analysis, "sample")
        headers = self.analysis / "inputs/record_perception_headers.jsonl"
        row = json.loads(headers.read_text(encoding="utf-8"))
        self.assertEqual(row["obstacle_count"], 0)
        self.assertEqual(row["header_lidar_timestamp"], "1791528128259249721")
        self.assertEqual(source.read_bytes(), original)
        self.assertEqual(audit["coordinate_validation"]["status"], "unavailable")
        self.assertTrue(all(not Path(out["path"]).is_absolute() for out in audit["outputs"]))

    def test_real_json_lines_can_have_nonempty_and_zero_obstacles(self):
        source = self.record / "04_prediction_perception/perception_raw.jsonl"
        source.parent.mkdir(parents=True)
        rows = [self.raw_row(obstacle_count=n) for n in (0, 2)]
        # Real JSON Lines may wrap raw_json, just as a CSV row does.
        source.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
        prepare_record_inputs(self.run, self.analysis, "sample")
        result = [json.loads(line) for line in (self.analysis / "inputs/record_perception_headers.jsonl").read_text().splitlines()]
        self.assertEqual([r["obstacle_count"] for r in result], [0, 2])

    def test_cross_record_and_conflicting_header_rejected(self):
        row = self.raw_row()
        row["record_file"] = "other-run.record"
        path = self.csv("04_prediction_perception/perception_raw.jsonl", [row])
        with self.assertRaisesRegex(ValueError, "outside extraction"):
            prepare_record_inputs(self.run, self.analysis, "sample")
        row = self.raw_row()
        row["header_lidar_timestamp"] = "1791528128259249722"
        self.csv("04_prediction_perception/perception_raw.jsonl", [row])
        with self.assertRaisesRegex(ValueError, "identity conflicts"):
            prepare_record_inputs(self.run, self.analysis, "sample")

    def test_copy_only_consumed_tables_and_validate_channel(self):
        path = self.csv("03_control/control_command.csv", [{"record_file": "this-run.record", "channel": "/apollo/control", "throttle": "0"}])
        debug = self.record / "03_control/control_debug_raw.jsonl"
        debug.write_text("huge-unused-debug", encoding="utf-8")
        prepare_record_inputs(self.run, self.analysis, "sample")
        self.assertEqual(path.read_bytes(), (self.analysis / "inputs/record/03_control/control_command.csv").read_bytes())
        self.assertFalse((self.analysis / "inputs/record/03_control/control_debug_raw.jsonl").exists())
        self.csv("03_control/control_command.csv", [{"record_file": "this-run.record", "channel": "/apollo/planning", "throttle": "0"}])
        with self.assertRaisesRegex(ValueError, "Unexpected channel"):
            prepare_record_inputs(self.run, self.analysis, "sample")

    def test_wrong_run_summary_or_lane_map_rejected(self):
        geometry = self.record / "05_routing_map/lane_map_geometry.json"
        geometry.parent.mkdir(parents=True)
        geometry.write_text(json.dumps({"run_id": "old", "coordinate_frame": "map"}), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Lane map"):
            prepare_record_inputs(self.run, self.analysis, "sample")
        geometry.unlink()
        (self.record / "00_meta/record_summary.json").write_text(json.dumps({"run_id": "other", "record_files": ["this-run.record"]}), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Cross-run"):
            prepare_record_inputs(self.run, self.analysis, "sample")

    def test_feedback_uses_exact_current_command_identity_without_record_file(self):
        self.csv("03_control/control_header.csv", [{"record_file": "this-run.record", "channel": "/apollo/control", "header_sequence_num": "17"}])
        self.csv("03_control/control_command.csv", [{"record_file": "this-run.record", "channel": "/apollo/control",
                 "header_sequence_num": "17", "record_time_sec": "1791528128.854308"}])
        path = self.csv("03_control/control_chassis_feedback.csv", [{"control_seq": "17", "control_record_time_sec": "1791528128.854308", "localization_x": "2.0"}])
        prepare_record_inputs(self.run, self.analysis, "sample")
        self.assertEqual(path.read_bytes(), (self.analysis / "inputs/record/03_control/control_chassis_feedback.csv").read_bytes())
        self.csv("03_control/control_chassis_feedback.csv", [{"control_seq": "17", "control_record_time_sec": "1791528128.854309", "localization_x": "2.0"}])
        with self.assertRaisesRegex(ValueError, "feedback outside"):
            prepare_record_inputs(self.run, self.analysis, "sample")
        duplicate = {"control_seq": "17", "control_record_time_sec": "1791528128.854308", "localization_x": "2.0"}
        self.csv("03_control/control_chassis_feedback.csv", [duplicate, duplicate])
        with self.assertRaisesRegex(ValueError, "Duplicate control_seq"):
            prepare_record_inputs(self.run, self.analysis, "sample")

    def coordinate_tables(self, *, flipped=False, count=12):
        objects, predictions, planning = [], [], []
        for i in range(count):
            identity = {"record_file": "this-run.record", "header_sequence_num": str(i), "header_lidar_timestamp": str(i+1000)}
            objects.append({**identity, "obstacle_id": "1", "x": str(i+20), "y": "30"})
            predictions.append({**identity, "obstacle_id": "1", "trajectory_index": "0", "point_index": "0", "pred_x": str(i+20), "pred_y": "-30" if flipped else "30"})
            planning += [{**identity, "point_index": str(j), "traj_relative_time": str(j), "traj_x": str(i+j), "traj_y": "0", "traj_theta": "0"} for j in range(2)]
        self.csv("04_prediction_perception/prediction_obstacles.csv", objects)
        self.csv("04_prediction_perception/prediction_trajectories.csv", predictions)
        self.csv("02_planning/planning_trajectory_points.csv", planning)

    def test_current_run_geometry_passes_but_axis_flip_fails(self):
        self.coordinate_tables()
        report = validate_record_coordinates(self.record, "sample", self.run)
        self.assertEqual(report["status"], "passed")
        self.assertEqual(report["run_id"], "sample")
        self.assertEqual(report["prediction_first_point_to_same_message_obstacle_m"]["n"], 12)
        self.assertEqual(report["planning_future_heading_error_rad"]["max"], 0)
        self.assertTrue(all(not Path(p["path"]).is_absolute() for p in report["sources"]))
        self.coordinate_tables(flipped=True)
        failed = validate_record_coordinates(self.record, "sample")
        self.assertEqual(failed["status"], "partial")
        self.assertTrue(all(item["status"] == "failed" for item in failed["messages"]["prediction"]))
        self.assertTrue(all(item["status"] == "usable" for item in failed["messages"]["planning"]))

    def test_sparse_three_prediction_checks_are_observed_usable_geometry(self):
        self.coordinate_tables(count=3)
        report = validate_record_coordinates(self.record, "sample", self.run)
        self.assertEqual(report["schema_version"], "record-coordinate-validation-v2")
        self.assertEqual(report["status"], "passed")
        self.assertEqual(report["prediction_first_point_to_same_message_obstacle_m"]["n"], 3)
        self.assertEqual(len(report["messages"]["prediction"]), 3)
        self.assertTrue(all(item["status"] == "usable" for group in report["messages"].values() for item in group))
        self.assertEqual(report["messages"]["prediction"][0]["identity"], ["/apollo/prediction", "0", "1000"])

    def test_known_zero_prediction_messages_do_not_block_planning(self):
        self.coordinate_tables(count=1)
        for name in ("prediction_obstacles.csv", "prediction_trajectories.csv"):
            path = self.record / "04_prediction_perception" / name
            path.write_text(path.read_text().splitlines()[0] + "\n")
        headers = self.record.parent / "record_prediction_headers.jsonl"
        headers.write_text(json.dumps({"record_file": "this-run.record", "channel": "/apollo/prediction",
                                      "header_sequence_num": "0", "header_lidar_timestamp": "1000", "obstacle_count": 0}) + "\n")
        report = validate_record_coordinates(self.record, "sample", self.run)
        self.assertEqual(report["status"], "passed")
        self.assertEqual(report["messages"]["planning"][0]["status"], "usable")
        self.assertEqual(report["messages"]["prediction"][0]["status"], "empty")
        self.assertEqual(report["messages"]["prediction"][0]["point_count"], 0)
        self.assertTrue(any(source["path"] == "record_prediction_headers.jsonl" for source in report["sources"]))

    def test_absent_prediction_tables_do_not_veto_planning_geometry(self):
        self.coordinate_tables(count=1)
        for name in ("prediction_obstacles.csv", "prediction_trajectories.csv"):
            (self.record / "04_prediction_perception" / name).unlink()
        report = validate_record_coordinates(self.record, "sample")
        self.assertEqual(report["messages"]["planning"][0]["status"], "usable")
        self.assertEqual(report["messages"]["prediction"], [])
        self.assertTrue(report["missing_tables"])

    def test_wrong_prediction_message_does_not_hide_other_messages(self):
        self.coordinate_tables(count=3)
        path = self.record / "04_prediction_perception/prediction_trajectories.csv"
        with path.open(newline="") as handle:
            rows = list(csv.DictReader(handle))
        rows[0]["pred_y"] = "-30"
        self.csv("04_prediction_perception/prediction_trajectories.csv", rows)
        report = validate_record_coordinates(self.record, "sample")
        self.assertEqual(report["status"], "partial")
        self.assertEqual([item["status"] for item in report["messages"]["prediction"]], ["failed", "usable", "usable"])
        self.assertTrue(all(item["status"] == "usable" for item in report["messages"]["planning"]))

    def test_mixed_prediction_trajectories_have_independent_checks(self):
        self.coordinate_tables(count=1)
        base = {"record_file": "this-run.record", "header_sequence_num": "0", "header_lidar_timestamp": "1000",
                "obstacle_id": "1", "point_index": "0", "pred_x": "20", "pred_y": "30", "trajectory_index": "0"}
        self.csv("04_prediction_perception/prediction_trajectories.csv", [base, {**base, "trajectory_index": "1", "pred_y": "-30"}])
        report = validate_record_coordinates(self.record, "sample")
        message = report["messages"]["prediction"][0]
        self.assertEqual(message["status"], "partial")
        self.assertEqual(message["point_count"], 2)
        self.assertEqual([check["status"] for check in message["trajectory_checks"]], ["usable", "failed"])

    def test_invalid_planning_geometry_is_local_and_numerical_errors_are_retained(self):
        self.coordinate_tables(count=3)
        path = self.record / "02_planning/planning_trajectory_points.csv"
        with path.open(newline="") as handle:
            rows = list(csv.DictReader(handle))
        rows[0]["traj_x"] = "nan"
        rows[2]["traj_theta"] = "3.141592653589793"
        self.csv("02_planning/planning_trajectory_points.csv", rows)
        report = validate_record_coordinates(self.record, "sample")
        plans = report["messages"]["planning"]
        self.assertEqual([item["status"] for item in plans], ["failed", "failed", "usable"])
        self.assertEqual(plans[0]["point_count"], 2)
        self.assertEqual(plans[0]["invalid_numeric_rows"], 1)
        self.assertTrue(all(item["status"] == "usable" for item in report["messages"]["prediction"]))
        json.dumps(report, allow_nan=False)

    def test_declared_empty_and_stationary_planning_are_distinct(self):
        identity = {"record_file": "this-run.record", "header_sequence_num": "0", "header_lidar_timestamp": "1000"}
        stationary = {**identity, "header_sequence_num": "1", "point_index": "0", "traj_x": "1", "traj_y": "2", "traj_theta": "0", "traj_relative_time": "0"}
        self.csv("02_planning/planning_trajectory_points.csv", [stationary])
        self.csv("02_planning/planning_trajectory_summary.csv", [{**identity, "trajectory_point_size": "0"}, {**identity, "header_sequence_num": "1", "trajectory_point_size": "1"}])
        report = validate_record_coordinates(self.record, "sample")
        plans = report["messages"]["planning"]
        self.assertEqual([item["status"] for item in plans], ["empty", "usable"])
        self.assertEqual(plans[0]["point_count"], 0)
        self.assertEqual(plans[1]["heading_check_count"], 0)

    def test_missing_or_duplicate_prediction_object_center_is_not_guessed(self):
        self.coordinate_tables(count=1)
        path = self.record / "04_prediction_perception/prediction_obstacles.csv"
        with path.open(newline="") as handle:
            rows = list(csv.DictReader(handle))
        self.csv("04_prediction_perception/prediction_obstacles.csv", rows + rows)
        report = validate_record_coordinates(self.record, "sample")
        self.assertEqual(report["messages"]["prediction"][0]["trajectory_checks"][0]["status"], "unavailable")
        self.assertEqual(report["ambiguous_object_keys"], 1)
        self.assertEqual(report["messages"]["planning"][0]["status"], "usable")

    def test_invalid_prediction_trajectory_index_is_failed_without_hiding_planning(self):
        for invalid in ("bad", "-1", ""):
            with self.subTest(trajectory_index=invalid):
                self.coordinate_tables(count=1)
                path = self.record / "04_prediction_perception/prediction_trajectories.csv"
                with path.open(newline="") as handle:
                    rows = list(csv.DictReader(handle))
                rows[0]["trajectory_index"] = invalid
                self.csv("04_prediction_perception/prediction_trajectories.csv", rows)
                report = validate_record_coordinates(self.record, "sample")
                prediction = report["messages"]["prediction"][0]
                self.assertEqual(prediction["status"], "failed")
                self.assertEqual(prediction["trajectory_checks"][0]["trajectory_index"], invalid)
                self.assertEqual(prediction["invalid_numeric_rows"], 1)
                self.assertEqual(report["messages"]["planning"][0]["status"], "usable")


if __name__ == "__main__":
    unittest.main()
