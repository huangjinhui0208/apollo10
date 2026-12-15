"""Run identity, raw-file safety and repeatable input preparation boundaries."""
import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from prepare_runtime_tdfg_run import inspect_trace, prepare_run


class PrepareRunTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.raw = Path(self.temp.name) / "raw"
        for name in ("events", "message_context", "fusion_inputs"):
            self.trace(name)

    def trace(self, table, run="sample", schema="e2e_trace_v3"):
        path = self.raw / "trace" / table / "sample.csv"
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=["run_id", "schema_version"])
            writer.writeheader()
            writer.writerow({"run_id": run, "schema_version": schema})
        return path

    def test_cross_run_or_schema_conflict_rejected_before_writes(self):
        self.trace("events", run="other")
        with self.assertRaisesRegex(ValueError, "exactly one run_id"):
            prepare_run(self.raw)
        self.assertFalse((self.raw / "tdfg_analysis").exists())
        self.trace("events", schema="old")
        with self.assertRaisesRegex(ValueError, "Unsupported trace schema"):
            inspect_trace(self.raw)

    def test_protect_originals_and_unowned_output(self):
        original = {p: p.read_bytes() for p in self.raw.rglob("*.csv")}
        for target in (self.raw, self.raw.parent, self.raw / "trace", self.raw / "record" / "cache"):
            with self.assertRaisesRegex(ValueError, "must"):
                prepare_run(self.raw, target)
        target = self.raw / "tdfg_analysis"
        target.mkdir()
        (target / "keep.txt").write_text("user data")
        with self.assertRaisesRegex(ValueError, "non-generated"):
            prepare_run(self.raw)
        self.assertEqual(original, {p: p.read_bytes() for p in original})
        self.assertEqual((target / "keep.txt").read_text(), "user data")

    @patch("prepare_source_clock.prepare_anchor_clock")
    @patch("prepare_runtime_tdfg_run.prepare_record_inputs", return_value={"missing": []})
    def test_rerun_removes_stale_cache_and_keeps_raw_bytes(self, record, clock):
        original = {p: p.read_bytes() for p in self.raw.rglob("*.csv")}
        report = prepare_run(self.raw)
        target = Path(report["analysis_dir"])
        (target / "inputs/stale.csv").write_text("removed source")
        prepare_run(self.raw)
        self.assertFalse((target / "inputs/stale.csv").exists())
        self.assertEqual(original, {p: p.read_bytes() for p in original})
        self.assertEqual(json.loads((target / "run_manifest.json").read_text())["run_id"], "sample")

    @patch("prepare_source_clock.prepare_anchor_clock")
    @patch("prepare_runtime_tdfg_run.prepare_record_inputs", return_value={})
    def test_failed_preparation_preserves_previous_complete_cache(self, record, clock):
        target = Path(prepare_run(self.raw)["analysis_dir"])
        marker = (target / "preparation.json").read_bytes()
        record.side_effect = ValueError("bad record")
        with self.assertRaisesRegex(ValueError, "bad record"):
            prepare_run(self.raw)
        self.assertEqual((target / "preparation.json").read_bytes(), marker)
        self.assertTrue((target / "inputs/trace/events/sample.csv").is_file())

    @patch("prepare_source_clock.prepare_anchor_clock")
    @patch("prepare_runtime_tdfg_run.prepare_record_inputs", return_value={})
    def test_non_raw_original_alignment_is_rejected(self, record, clock):
        (self.raw / "clock_alignment.json").write_text(json.dumps({"run_id": "sample", "source_clock": "CLOCK_MONOTONIC"}))
        with self.assertRaisesRegex(ValueError, "clock_alignment conflicts"):
            prepare_run(self.raw)
        self.assertFalse((self.raw / "tdfg_analysis").exists())

    @patch("prepare_source_clock.prepare_anchor_clock")
    @patch("prepare_runtime_tdfg_run.prepare_record_inputs", return_value={})
    def test_publish_failure_restores_previous_cache(self, record, clock):
        target = Path(prepare_run(self.raw)["analysis_dir"])
        marker = (target / "preparation.json").read_bytes()
        rename = Path.rename
        def fail_publish(path, destination):
            if path.name == "prepared":
                raise OSError("publish failed")
            return rename(path, destination)
        with patch.object(Path, "rename", fail_publish):
            with self.assertRaisesRegex(OSError, "publish failed"):
                prepare_run(self.raw)
        self.assertEqual((target / "preparation.json").read_bytes(), marker)


if __name__ == "__main__":
    unittest.main()
