import csv
import json
import tempfile
import unittest
from decimal import Decimal
from pathlib import Path

from prepare_source_clock import prepare_anchor_clock


class PrepareSourceClockTest(unittest.TestCase):
    def fixture(self, root, *, log_delta=12000, with_logs=True, corrupt=False, run_id="test", start_delta=None, duplicate_start=False):
        raw, stage = root / "raw", root / "stage"
        anchor = raw / "trace/trace_anchor/perception.42.csv"
        context = raw / "trace/message_context/perception.pointcloud_preprocess.42.csv"
        anchor.parent.mkdir(parents=True)
        context.parent.mkdir(parents=True)
        log = raw / "log/perception.log.INFO.20261009-140000.42"
        log.parent.mkdir(parents=True)
        epoch, base = 1791528123256406214, 83092481716480
        with anchor.open("w", newline="") as handle, context.open("w", newline="") as ch:
            writer, cw = csv.writer(handle), csv.writer(ch)
            writer.writerow(["run_id", "schema_version", "trace_id", "sensor_kind", "sensor_id", "data_ts_ns", "sensor_time_sec", "preproc_enter_ns", "ingress_ms"])
            cw.writerow(["run_id", "schema_version", "module", "edge", "pid", "tid", "trace_id", "mono_ns"])
            lines = []
            for i in range(25):
                sensor = epoch + i * 100000000
                realtime = sensor + 100000000
                raw_ns = base + i * 100000032
                if corrupt and i == 11:
                    raw_ns += 200000
                writer.writerow([run_id, "e2e_trace_v3", str(i), "lidar", "velodyne64", str(sensor), str(Decimal(sensor) / 10**9), str(raw_ns), "100"])
                cw.writerow([run_id, "e2e_trace_v3", "perception.pointcloud_preprocess", "in", "42", "81", str(i), raw_ns + log_delta])
                lines.append(f"I1009 14:00:00.000000 81 pointcloud_preprocess_component.cc:82] Enter pointcloud preprocess component, message timestamp: {Decimal(sensor)/10**9:.6f} current timestamp: {Decimal(realtime)/10**9:.6f}\n")
                if start_delta is not None:
                    start = f"I1009 14:00:00.000000 81 pointcloud_preprocess_component.cc:171] FRAME:Preprocess:Start:msg_time[{Decimal(sensor)/10**9:.6f}]:sensor[velodyne64]:cur_time[{Decimal(realtime+start_delta)/10**9:.6f}]:cur_latency[100]\n"
                    lines.append(start)
                    if duplicate_start:
                        lines.append(start)
        if with_logs:
            log.write_text("".join(lines), encoding="utf-8")
        return raw, stage, epoch

    def test_decimal_precision_holdout_and_independent_log_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, epoch = self.fixture(Path(tmp))
            report = prepare_anchor_clock(raw, stage, "test")
            self.assertEqual(report["status"], "passed")
            self.assertEqual(report["validation"]["holdout"]["validation_count"], 12)
            self.assertEqual(report["validation"]["independent_p1_log"]["validation_count"], 24)
            with (stage / "clock_snapshots.csv").open() as handle:
                first = next(csv.DictReader(handle))
            self.assertEqual(first["realtime_ns"], str(epoch + 100000000))
            self.assertEqual(first["source_kind"], "inferred_from_trace_anchor")
            self.assertTrue(Path(first["source_path"]).is_absolute())
            self.assertEqual(report["snapshots_sha256"], json.loads((stage / "clock_preparation_validation.json").read_text())["snapshots_sha256"])
            self.assertFalse(report["application_clock_evidence"]["capture_binary_source_equivalence_verified"])

    def test_missing_log_cannot_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), with_logs=False)
            report = prepare_anchor_clock(raw, stage, "test")
            self.assertEqual(report["status"], "unavailable")
            self.assertTrue(report["validation"]["holdout"]["passed"])
            self.assertFalse(report["validation"]["independent_p1_log"]["passed"])

    def test_independent_log_failure_is_retained(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), log_delta=300000)
            report = prepare_anchor_clock(raw, stage, "test")
            self.assertEqual(report["status"], "failed")
            self.assertTrue(report["validation"]["independent_p1_log"]["failures"])

    def test_long_enter_to_input_interval_passes_when_ordered_logs_bracket_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), log_delta=400000, start_delta=500000)
            report = prepare_anchor_clock(raw, stage, "test")
            check = report["validation"]["independent_p1_log"]
            self.assertEqual(report["status"], "passed")
            self.assertGreater(check["max_abs_delta_ns"], 250000)
            self.assertEqual(check["max_interval_excess_ns"], 0)
            self.assertGreaterEqual(check["interval_validation_count"], 10)
            self.assertEqual(check["interval_validation_count"], check["validation_count"])
            self.assertEqual(check["near_enter_fallback_count"], 0)
            self.assertTrue(all(c["start_log_line"] > c["log_line"] for c in check["checks"]))

    def test_event_outside_log_interval_still_fails_existing_tolerance(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), log_delta=800000, start_delta=400000)
            report = prepare_anchor_clock(raw, stage, "test")
            check = report["validation"]["independent_p1_log"]
            self.assertEqual(report["status"], "failed")
            self.assertGreater(check["max_interval_excess_ns"], 250000)
            self.assertTrue(check["failures"])

    def test_duplicate_start_identity_is_unmatched_instead_of_nearest_time_pair(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), start_delta=100000, duplicate_start=True)
            report = prepare_anchor_clock(raw, stage, "test")
            check = report["validation"]["independent_p1_log"]
            self.assertEqual(report["status"], "unavailable")
            self.assertEqual(check["validation_count"], 0)
            self.assertTrue(any(c["reason"] == "ambiguous_preprocess_start_interval" for c in check["unmatched"]))

    def test_other_sensor_start_cannot_validate_a_long_interval(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), log_delta=400000, start_delta=500000)
            log = next((raw / "log").glob("*"))
            log.write_text(log.read_text().replace(":sensor[velodyne64]", ":sensor[other_lidar]"))
            report = prepare_anchor_clock(raw, stage, "test")
            check = report["validation"]["independent_p1_log"]
            self.assertEqual(report["status"], "failed")
            self.assertEqual(check["interval_validation_count"], 0)
            self.assertGreater(check["near_enter_fallback_count"], 0)
            self.assertTrue(check["failures"])

    def test_holdout_failure_is_not_hidden_by_log_agreement(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), corrupt=True)
            report = prepare_anchor_clock(raw, stage, "test")
            self.assertEqual(report["status"], "failed")
            self.assertFalse(report["validation"]["holdout"]["passed"])

    def test_cross_run_rows_are_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, stage, _ = self.fixture(Path(tmp), run_id="another")
            with self.assertRaisesRegex(ValueError, "same-run"):
                prepare_anchor_clock(raw, stage, "test")

    def test_missing_anchor_is_explicit(self):
        with tempfile.TemporaryDirectory() as tmp:
            report = prepare_anchor_clock(Path(tmp) / "raw", Path(tmp) / "stage", "test")
            self.assertEqual(report["status"], "unavailable")
            self.assertIsNone(report["snapshots_sha256"])


if __name__ == "__main__":
    unittest.main()
