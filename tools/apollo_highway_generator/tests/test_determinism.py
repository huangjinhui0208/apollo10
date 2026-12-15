import hashlib
import json
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from apollo_highway_generator.cli import generate


CONFIG_PATH = Path(__file__).resolve().parents[1] / "configs" / "highway_1km.json"


class DeterminismTests(unittest.TestCase):
    def test_same_config_produces_identical_road_files_and_hashes(self):
        with tempfile.TemporaryDirectory() as temp:
            path_a, _ = generate(CONFIG_PATH, Path(temp) / "a")
            path_b, _ = generate(CONFIG_PATH, Path(temp) / "b")
            self.assertEqual(path_a.read_bytes(), path_b.read_bytes())
            self.assertEqual((path_a.parent / "road_model.json").read_bytes(),
                             (path_b.parent / "road_model.json").read_bytes())
            a = json.loads((path_a.parent / "manifest.json").read_text(encoding="utf-8"))
            b = json.loads((path_b.parent / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(a["config_sha256"], b["config_sha256"])
            self.assertEqual(a["xodr_sha256"], b["xodr_sha256"])
            self.assertEqual(a["xodr_sha256"], hashlib.sha256(path_a.read_bytes()).hexdigest())

    def test_length_configuration_changes_geometry_and_manifest(self):
        with tempfile.TemporaryDirectory() as temp:
            config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            config["map"]["length_m"] = 10000.0
            config_path = Path(temp) / "config.json"
            config_path.write_text(json.dumps(config), encoding="utf-8")
            xodr_path, _ = generate(config_path, Path(temp) / "output")
            root = ET.fromstring(xodr_path.read_bytes())
            self.assertEqual(float(root.find("road").get("length")), 10000.0)
            self.assertEqual(float(root.find("header").get("east")), 10000.0)
            manifest = json.loads((xodr_path.parent / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["road_end_xyz_m"][0], 10000.0)


if __name__ == "__main__":
    unittest.main()
