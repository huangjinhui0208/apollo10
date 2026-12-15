"""A failed rerun must not advertise an old HTML as newly completed."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from generate_tdfg import main


class GenerateTest(unittest.TestCase):
    def test_html_command_runs_preflight_without_node_or_data_plugin(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)
            with patch("sys.argv", ["generate_tdfg.py", "--data", str(raw), "--out", str(raw / "tdfg")]), \
                    patch("generate_tdfg.prepare_run", return_value={"run_id": "sample"}), \
                    patch("generate_tdfg.subprocess.run") as build, \
                    patch("render_dashboard.find_data_plugin", side_effect=AssertionError("plugin required")), \
                    patch("render_dashboard.find_node", side_effect=AssertionError("node required")):
                main()
            self.assertNotIn("--data-only", build.call_args.args[0])
            self.assertEqual(json.loads((raw / "tdfg/pipeline_status.json").read_text())["status"], "complete")

    def test_data_argument_defaults_to_child_output_and_source_time(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)
            with patch("sys.argv", ["generate_tdfg.py", "--data", str(raw), "--data-only"]), \
                    patch("generate_tdfg.prepare_run", return_value={"run_id": "sample"}) as prepare, \
                    patch("generate_tdfg.subprocess.run") as build:
                main()
            self.assertEqual(prepare.call_args.args, (raw.resolve(), raw.resolve() / "tdfg_analysis"))
            command = build.call_args.args[0]
            self.assertIn("--source-is-generation-time", command)
            self.assertEqual(command[command.index("--output-dir")+1], str(raw.resolve() / "runtime_tdfg_dashboard"))
            self.assertEqual(json.loads((raw / "runtime_tdfg_dashboard/pipeline_status.json").read_text())["status"], "complete")

    def test_out_argument_accepts_an_explicit_directory_with_spaces(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw, output = Path(tmp) / "input run", Path(tmp) / "output folder"
            raw.mkdir()
            with patch("sys.argv", ["generate_tdfg.py", "--data", str(raw), "--out", str(output), "--data-only"]), \
                    patch("generate_tdfg.prepare_run", return_value={"run_id": "sample"}), \
                    patch("generate_tdfg.subprocess.run") as build:
                main()
            command = build.call_args.args[0]
            self.assertEqual(command[command.index("--output-dir")+1], str(output.resolve()))
            self.assertEqual(json.loads((output / "pipeline_status.json").read_text())["raw_run_dir"], str(raw.resolve()))
            self.assertFalse((raw / "runtime_tdfg_dashboard").exists())

    def test_out_argument_cannot_overwrite_raw_inputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)
            with patch("sys.argv", ["generate_tdfg.py", "--data", str(raw), "--out", str(raw / "record"), "--data-only"]):
                with self.assertRaises(SystemExit):
                    main()
            self.assertFalse((raw / "record").exists())

    def test_source_generation_cli_needs_no_sync_argument(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)
            with patch("sys.argv", ["generate_tdfg.py", "--run-dir", str(raw), "--data-only", "--source-is-generation-time"]), \
                    patch("generate_tdfg.prepare_run", return_value={"run_id": "sample"}), \
                    patch("generate_tdfg.subprocess.run") as build:
                main()
            command = build.call_args.args[0]
            self.assertIn("--source-is-generation-time", command)
            self.assertNotIn("--source-sync-evidence", command)
            status = json.loads((raw / "runtime_tdfg_dashboard/pipeline_status.json").read_text())
            self.assertEqual(status["status"], "complete")

    def test_preparation_failure_updates_old_complete_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)
            output = raw / "runtime_tdfg_dashboard"
            output.mkdir()
            marker = output / "pipeline_status.json"
            marker.write_text(json.dumps({"raw_run_dir": str(raw.resolve()), "status": "complete"}))
            (output / "dashboard.html").write_text("old")
            with patch("sys.argv", ["generate_tdfg.py", "--run-dir", str(raw), "--data-only"]), \
                    patch("generate_tdfg.prepare_run", side_effect=ValueError("bad input")):
                with self.assertRaisesRegex(ValueError, "bad input"):
                    main()
            self.assertEqual(json.loads(marker.read_text())["status"], "failed")
            self.assertIsNone(json.loads(marker.read_text())["html"])
            self.assertEqual((output / "dashboard.html").read_text(), "old")

    def test_run_output_cannot_overwrite_inputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp)
            with patch("sys.argv", ["generate_tdfg.py", "--run-dir", str(raw), "--output-dir", str(raw / "record"), "--data-only"]):
                with self.assertRaises(SystemExit):
                    main()
            self.assertFalse((raw / "record").exists())


if __name__ == "__main__":
    unittest.main()
