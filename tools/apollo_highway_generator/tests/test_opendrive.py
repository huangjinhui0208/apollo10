import json
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from apollo_highway_generator.config import validate_config
from apollo_highway_generator.exporters.opendrive_exporter import export_opendrive
from apollo_highway_generator.road_builder import build_road
from apollo_highway_generator.validators.xodr_validator import validate_xodr


CONFIG_PATH = Path(__file__).resolve().parents[1] / "configs" / "highway_1km.json"


class OpenDriveTests(unittest.TestCase):
    def setUp(self):
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        self.road = build_road(validate_config(data))
        self.xml = export_opendrive(self.road)

    def test_generated_document_passes_static_validation(self):
        report = validate_xodr(self.xml, self.road)
        self.assertEqual(report["status"], "offline_passed")
        self.assertEqual(report["total_width_m"], 11.25)
        self.assertEqual(report["junction_count"], 0)

    def test_xodr_has_three_unique_driving_lanes_and_markings(self):
        root = ET.fromstring(self.xml)
        lanes = root.findall("road/lanes/laneSection/right/lane")
        self.assertEqual({lane.get("id") for lane in lanes}, {"-1", "-2", "-3"})
        self.assertEqual([lane.find("roadMark").get("type") for lane in lanes],
                         ["broken", "broken", "solid"])
        self.assertIsNone(root.find("header/geoReference"))

    def test_static_validator_rejects_wrong_width(self):
        root = ET.fromstring(self.xml)
        root.find("road/lanes/laneSection/right/lane/width").set("a", "4.0")
        with self.assertRaisesRegex(ValueError, "lane width"):
            validate_xodr(ET.tostring(root), self.road)


if __name__ == "__main__":
    unittest.main()
