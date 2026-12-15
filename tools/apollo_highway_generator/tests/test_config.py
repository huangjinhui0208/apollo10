import json
import unittest
from pathlib import Path

from apollo_highway_generator.config import load_config, validate_config


CONFIG_PATH = Path(__file__).resolve().parents[1] / "configs" / "highway_1km.json"


class ConfigTests(unittest.TestCase):
    def setUp(self):
        self.data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))

    def test_default_road_dimensions(self):
        config, _ = load_config(CONFIG_PATH)
        self.assertEqual(config["length_m"], 1000.0)
        self.assertEqual(config["lane_count"], 3)
        self.assertEqual(config["lane_width_m"], 3.75)
        self.assertEqual(config["speed_limit_kph"], 100.0)

    def test_rejects_nonfinite_and_nonpositive_length(self):
        for length in (0, -1, float("nan"), float("inf"), True):
            with self.subTest(length=length):
                self.data["map"]["length_m"] = length
                with self.assertRaises(ValueError):
                    validate_config(self.data)

    def test_rejects_unsupported_geometry_and_lane_count(self):
        self.data["geometry"]["curvature"] = 0.01
        with self.assertRaises(ValueError):
            validate_config(self.data)
        self.data["geometry"]["curvature"] = 0
        self.data["lanes"]["count"] = 4
        with self.assertRaises(ValueError):
            validate_config(self.data)

    def test_rejects_overflowed_computed_endpoint(self):
        self.data["map"]["start_x"] = 1e308
        self.data["map"]["length_m"] = 1e308
        with self.assertRaisesRegex(ValueError, "computed road coordinates"):
            validate_config(self.data)


if __name__ == "__main__":
    unittest.main()
