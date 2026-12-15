"""The Linux exporter must keep native viewer bytes and all current data intact."""
import hashlib
import json
from pathlib import Path
import re
import shutil
import tempfile
import unittest
from unittest.mock import patch

from freeze_dashboard_template import asset_fingerprints
from portable_html import HERE, CHUNK_SIZE, validate_template, write_portable_html
from render_dashboard import make_snapshot, render


BLOCKS = re.compile(r'<script type="application/json" (?:id="data-app-reviewed-snapshot"|data-app-snapshot-chunk)>(.*?)</script>', re.S)


def sample():
    return {"run": {"run_id": "portable-test"}, "definitions": {}, "summary": {}, "audit": {"sources": []},
            "frames": [{"id": "source-1", "source_timestamp_ns": "1791528123256406214", "nodes": []}],
            "record_business": {"frames": {}, "audit": {}}, "lane_map": {"lanes": [], "audit": {}}}


class PortableHtmlTest(unittest.TestCase):
    def test_default_render_does_not_probe_plugin_or_node(self):
        with tempfile.TemporaryDirectory() as tmp, \
                patch("render_dashboard.find_data_plugin", side_effect=AssertionError("plugin probe")), \
                patch("render_dashboard.find_node", side_effect=AssertionError("node probe")):
            result = render(sample(), tmp)
            self.assertEqual(result["mode"], "bundled_html")
            self.assertIsNone(result["node"])
            self.assertIsNone(result["data_plugin_root"])
            self.assertIsNone(result["preview_dir"])
            text = Path(result["html"]).read_text(encoding="utf-8")
            embedded = json.loads("".join(BLOCKS.findall(text)))
            self.assertEqual(embedded, json.loads(Path(result["snapshot"]).read_text(encoding="utf-8")))
            self.assertEqual(embedded["queries"]["runtime_frames"]["rows"][0]["source_timestamp_ns"], "1791528123256406214")
            _, manifest = validate_template()
            self.assertEqual(asset_fingerprints(text), manifest["assets"])
            self.assertNotIn('name="data-app-local-thread"', text)

    def test_html_escaping_chunk_boundaries_unicode_and_exact_ns(self):
        payload = sample()
        payload["run"]["run_id"] = '</title><script>alert("bad")</script>__RUNTIME_TDFG_REVIEWED_SNAPSHOT__'
        payload["frames"][0]["text"] = "汉字😀&<>\u2028\u2029</script>" * 14000
        snapshot = make_snapshot(payload, app_id="fixed")
        with tempfile.TemporaryDirectory() as tmp:
            result = write_portable_html(snapshot, tmp)
            text = Path(result["html"]).read_text(encoding="utf-8")
            blocks = BLOCKS.findall(text)
            self.assertGreater(len(blocks), 2)
            self.assertTrue(all(len(block) <= CHUNK_SIZE for block in blocks))
            self.assertEqual(json.loads("".join(blocks)), snapshot)
            self.assertNotIn('<script>alert("bad")</script>', text)
            digest = hashlib.sha256(Path(result["snapshot"]).read_bytes()).hexdigest()
            self.assertEqual(result["snapshot_sha256"], digest)
            self.assertIn('name="data-app-snapshot-sha256" content="' + digest + '"', text)

    def copy_template(self, root):
        for name in ("dashboard_template.html", "dashboard_template_manifest.json"):
            shutil.copy2(HERE / name, root / name)
        shutil.copytree(HERE / "dashboard_content", root / "dashboard_content")

    def test_missing_template_requests_the_complete_bundle(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(FileNotFoundError, "complete tools/tdfg"):
                validate_template(tmp)

    def test_corrupted_template_and_stale_authored_content_are_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.copy_template(root)
            path = root / "dashboard_template.html"
            path.write_bytes(path.read_bytes() + b"corruption")
            with self.assertRaisesRegex(ValueError, "checksum mismatch"):
                validate_template(root)
            shutil.copy2(HERE / path.name, path)
            content = root / "dashboard_content/dashboard/DashboardContent.jsx"
            content.write_bytes(content.read_bytes() + b"\n// edited source")
            with self.assertRaisesRegex(ValueError, "out of date"):
                validate_template(root)

    def test_added_authored_file_is_not_silently_omitted(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.copy_template(root)
            (root / "dashboard_content/extra.mjs").write_text("export default 1;")
            with self.assertRaisesRegex(ValueError, "out of date"):
                validate_template(root)

    def test_repeat_export_preserves_app_identity_and_replaces_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            first = render(sample(), tmp)
            payload = sample()
            payload["frames"][0]["source_timestamp_ns"] = "1791528123256406215"
            second = render(payload, tmp)
            self.assertEqual(first["app_id"], second["app_id"])
            text = Path(second["html"]).read_text(encoding="utf-8")
            snapshot = json.loads("".join(BLOCKS.findall(text)))
            self.assertEqual(snapshot["queries"]["runtime_frames"]["rows"][0]["source_timestamp_ns"], "1791528123256406215")

    def test_metadata_nan_is_not_hidden_inside_a_json_string(self):
        payload = sample()
        payload["summary"]["value"] = float("nan")
        with self.assertRaises(ValueError):
            make_snapshot(payload)
