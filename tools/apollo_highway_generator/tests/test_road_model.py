import json
import unittest
from pathlib import Path

from apollo_highway_generator.config import validate_config
from apollo_highway_generator.road_builder import build_road


CONFIG_PATH = Path(__file__).resolve().parents[1] / "configs" / "highway_1km.json"


class RoadModelTests(unittest.TestCase):
    def setUp(self):
        self.raw = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))

    def test_reference_and_lane_centers(self):
        road = build_road(validate_config(self.raw))
        self.assertEqual(road.reference_y_m, 5.625)
        self.assertEqual(road.center_y_m, 0)
        self.assertEqual([lane.opendrive_lane_id for lane in road.lanes], [-1, -2, -3])
        self.assertEqual([lane.center_start_xyz_m[1] for lane in road.lanes],
                         [3.75, 0.0, -3.75])
        self.assertEqual([lane.outer_boundary_y_m for lane in road.lanes],
                         [1.875, -1.875, -5.625])
        self.assertEqual(road.reference_start_xyz_m, (0.0, 5.625, 0.0))
        self.assertEqual(road.road_center_end_xyz_m, (1000.0, 0.0, 0.0))
        self.assertEqual(road.lanes[0].left_boundary_start_xyz_m,
                         (0.0, 5.625, 0.0))
        self.assertEqual(road.lanes[2].right_boundary_end_xyz_m,
                         (1000.0, -5.625, 0.0))
        self.assertEqual(road.lanes[1].left_neighbor_id, "L1")
        self.assertEqual(road.lanes[1].right_neighbor_id, "L3")

    def test_length_is_not_hardcoded(self):
        self.raw["map"]["length_m"] = 10000.0
        road = build_road(validate_config(self.raw))
        self.assertEqual(road.end_x_m, 10000.0)
        self.assertTrue(all(lane.center_end_xyz_m[0] == 10000.0
                            for lane in road.lanes))


if __name__ == "__main__":
    unittest.main()
