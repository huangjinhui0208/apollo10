"""Publish one HTML file while preserving inputs and previous report data."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from generate_tdfg import main, publish_html


class GenerateTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.raw = Path(self.temp.name) / "input run"
        self.raw.mkdir()
        self.output = self.raw / "tdfg"
        self.work = self.raw / ".tdfg_work"
        self.text = "<html>current report</html>"
        self.commands = []

    def fake_build(self, command, check):
        self.commands.append(command)
        build = Path(command[command.index("--output-dir")+1])
        build.mkdir(parents=True, exist_ok=True)
        (build / "dashboard_data.json").write_text("{}")
        (build / "audit.csv").write_text("audit data")
        if "--data-only" not in command:
            (build / "dashboard.html").write_text(self.text)

    def invoke(self, *extra, side_effect=None):
        with patch("sys.argv", ["generate_tdfg.py", "--data", str(self.raw), *extra]), \
                patch("generate_tdfg.prepare_run", return_value={"run_id": "sample"}) as prepare, \
                patch("generate_tdfg.subprocess.run", side_effect=side_effect or self.fake_build), \
                patch("render_dashboard.find_data_plugin", side_effect=AssertionError("plugin probe")), \
                patch("render_dashboard.find_node", side_effect=AssertionError("node probe")):
            main()
        return prepare

    def test_only_data_argument_publishes_only_tdfg_html(self):
        source = self.raw / "collect_time.txt"
        source.write_text("original input")
        prepare = self.invoke()
        self.assertEqual(prepare.call_args.args, (self.raw.resolve(), self.work.resolve() / "analysis"))
        self.assertEqual([path.name for path in self.output.iterdir()], ["tdfg.html"])
        self.assertEqual((self.output / "tdfg.html").read_text(), self.text)
        self.assertTrue((self.work / "build/audit.csv").is_file())
        self.assertTrue((self.work / "build/dashboard_data.json").is_file())
        self.assertIn("--source-is-generation-time", self.commands[0])
        self.assertNotIn("--source-sync-evidence", self.commands[0])
        status = json.loads((self.work / "build/pipeline_status.json").read_text())
        self.assertEqual(status["status"], "complete")
        self.assertEqual(status["html"], str(self.output.resolve() / "tdfg.html"))
        self.assertEqual(source.read_text(), "original input")

    def test_explicit_out_with_spaces_is_also_single_html(self):
        target = Path(self.temp.name) / "output folder"
        self.invoke("--out", str(target))
        self.assertEqual([path.name for path in target.iterdir()], ["tdfg.html"])
        self.assertFalse(self.output.exists())
        self.assertNotEqual(Path(self.commands[0][self.commands[0].index("--output-dir")+1]), target)

    def test_rerun_replaces_the_report_without_public_cache_files(self):
        self.invoke()
        self.text = "<html>updated report</html>"
        self.invoke()
        self.assertEqual((self.output / "tdfg.html").read_text(), self.text)
        self.assertEqual([p.name for p in self.output.iterdir()], ["tdfg.html"])
        self.assertFalse(list(self.raw.glob(".tdfg-publish-*")))

    def legacy(self):
        self.output.mkdir()
        (self.output / "pipeline_status.json").write_text(json.dumps({"raw_run_dir": str(self.raw.resolve()), "status": "complete"}))
        (self.output / "dashboard.html").write_text("old report")
        (self.output / "audit.csv").write_bytes(b"old audit bytes\r\n")
        return {p.name: p.read_bytes() for p in self.output.iterdir()}

    def test_old_multi_file_output_is_preserved_in_private_backup(self):
        previous = self.legacy()
        self.invoke()
        backups = list((self.work / "backups").iterdir())
        self.assertEqual(len(backups), 1)
        self.assertEqual({p.name: p.read_bytes() for p in backups[0].iterdir()}, previous)
        self.assertEqual([p.name for p in self.output.iterdir()], ["tdfg.html"])

    def test_custom_output_legacy_backup_stays_on_its_filesystem(self):
        previous = self.legacy()
        self.work.mkdir()
        source = self.work / "dashboard.html"
        source.write_text(self.text)
        original_stat = Path.stat
        def other_device(path, *args, **kwargs):
            result = original_stat(path, *args, **kwargs)
            if path == self.work:
                fields = list(result)
                fields[2] = result.st_dev + 1
                return os.stat_result(fields)
            return result
        with patch.object(Path, "stat", other_device):
            publish_html(source, self.output, self.raw.resolve(), self.work)
        backups = list((self.output.parent / ".tdfg_backups").iterdir())
        self.assertEqual(len(backups), 1)
        self.assertEqual({p.name: p.read_bytes() for p in backups[0].iterdir()}, previous)
        self.assertEqual([p.name for p in self.output.iterdir()], ["tdfg.html"])

    def test_unknown_output_files_are_not_removed(self):
        self.output.mkdir()
        (self.output / "notes.txt").write_text("keep me")
        with self.assertRaises(SystemExit):
            self.invoke()
        self.assertEqual((self.output / "notes.txt").read_text(), "keep me")
        self.assertFalse(self.work.exists())

    def test_different_run_legacy_marker_is_rejected(self):
        self.legacy()
        (self.output / "pipeline_status.json").write_text(json.dumps({"raw_run_dir": "/another/run"}))
        previous = {p.name: p.read_bytes() for p in self.output.iterdir()}
        with self.assertRaises(SystemExit):
            self.invoke()
        self.assertEqual({p.name: p.read_bytes() for p in self.output.iterdir()}, previous)

    def test_failed_build_preserves_previous_report_and_records_failure_privately(self):
        self.output.mkdir()
        (self.output / "tdfg.html").write_text("previous good report")
        with self.assertRaises(subprocess.CalledProcessError):
            self.invoke(side_effect=subprocess.CalledProcessError(1, ["builder"]))
        self.assertEqual((self.output / "tdfg.html").read_text(), "previous good report")
        status = json.loads((self.work / "build/pipeline_status.json").read_text())
        self.assertEqual(status["status"], "failed")
        self.assertIsNone(status["html"])

    def test_publish_failure_restores_legacy_directory(self):
        previous = self.legacy()
        rename = Path.rename
        def fail_publication(path, target):
            if path.name == "report":
                raise OSError("publication failed")
            return rename(path, target)
        with patch.object(Path, "rename", fail_publication):
            with self.assertRaisesRegex(OSError, "publication failed"):
                self.invoke()
        self.assertEqual({p.name: p.read_bytes() for p in self.output.iterdir()}, previous)

    def test_copy_failure_never_moves_legacy_directory(self):
        previous = self.legacy()
        with patch("generate_tdfg.shutil.copyfile", side_effect=OSError("copy failed")):
            with self.assertRaisesRegex(OSError, "copy failed"):
                self.invoke()
        self.assertEqual({p.name: p.read_bytes() for p in self.output.iterdir()}, previous)

    def test_data_only_and_prepare_only_do_not_create_public_output(self):
        self.invoke("--data-only")
        self.assertFalse(self.output.exists())
        status = json.loads((self.work / "build/pipeline_status.json").read_text())
        self.assertIsNone(status["html"])
        prepare = self.invoke("--prepare-only")
        prepare.assert_called_once()
        self.assertFalse(self.output.exists())

    def test_raw_and_cache_directories_remain_protected(self):
        for target in (self.raw, self.raw / "trace", self.raw / "record", self.raw / "log", self.work, self.work / "build"):
            with self.subTest(target=target), self.assertRaises(SystemExit):
                self.invoke("--out", str(target), "--data-only")
        with self.assertRaises(SystemExit):
            self.invoke("--analysis-dir", str(self.work / "build"))
        self.assertFalse(self.work.exists())

    def test_old_aliases_still_publish_the_requested_filename(self):
        target = Path(self.temp.name) / "legacy arguments"
        with patch("sys.argv", ["generate_tdfg.py", "--run-dir", str(self.raw), "--output-dir", str(target), "--source-is-generation-time"]), \
                patch("generate_tdfg.prepare_run", return_value={"run_id": "sample"}), \
                patch("generate_tdfg.subprocess.run", side_effect=self.fake_build):
            main()
        self.assertEqual([p.name for p in target.iterdir()], ["tdfg.html"])

    def test_analysis_cache_cannot_contain_or_replace_report_backups(self):
        for target in (self.work / "backups", self.work / "backups/analysis", self.raw / ".tdfg_backups", self.raw / ".tdfg_backups/analysis"):
            with self.subTest(target=target), self.assertRaises(SystemExit):
                self.invoke("--analysis-dir", str(target))
        with self.assertRaises(SystemExit):
            self.invoke("--out", str(self.raw / ".tdfg_backups"))
        self.assertFalse(self.work.exists())


if __name__ == "__main__":
    unittest.main()
