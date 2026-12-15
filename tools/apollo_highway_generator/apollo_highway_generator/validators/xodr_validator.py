"""Offline structural and geometric OpenDRIVE checks."""

import math
import xml.etree.ElementTree as ET


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _float_attribute(node, name):
    _require(node is not None and name in node.attrib, "missing {}".format(name))
    value = float(node.attrib[name])
    _require(math.isfinite(value), "non-finite {}".format(name))
    return value


def _near(actual, expected, label, tolerance=1e-5):
    _require(abs(actual - expected) <= tolerance,
             "{}: expected {}, got {}".format(label, expected, actual))


def validate_xodr(xml_bytes, road):
    """Check the emitted 1 km road, independently of CARLA parsing."""
    root = ET.fromstring(xml_bytes)
    _require(root.tag == "OpenDRIVE", "root must be OpenDRIVE")
    header = root.find("header")
    _require(header is not None, "missing header")
    _require(header.get("revMajor") == "1" and header.get("revMinor") == "4",
             "expected OpenDRIVE 1.4")
    _require(header.find("geoReference") is None,
             "local Cartesian map must not claim a geographic reference")
    _near(_float_attribute(header, "north"), road.reference_y_m, "header north")
    _near(_float_attribute(header, "south"),
          road.reference_y_m - len(road.lanes) * road.lanes[0].width_m,
          "header south")
    _near(_float_attribute(header, "east"), road.end_x_m, "header east")
    _near(_float_attribute(header, "west"), road.start_x_m, "header west")
    roads = root.findall("road")
    _require(len(roads) == 1, "expected exactly one road")
    road_node = roads[0]
    _require(road_node.get("id") == str(road.road_id), "wrong road id")
    _require(road_node.get("junction") == "-1" and not root.findall("junction"),
             "first phase must have no junction")
    _near(_float_attribute(road_node, "length"), road.length_m, "road length")
    geometry_nodes = road_node.findall("planView/geometry")
    _require(len(geometry_nodes) == 1 and geometry_nodes[0].find("line") is not None,
             "expected one straight geometry")
    geometry = geometry_nodes[0]
    for attribute, expected in (
        ("s", 0), ("x", road.start_x_m), ("y", road.reference_y_m),
        ("hdg", 0), ("length", road.length_m),
    ):
        _near(_float_attribute(geometry, attribute), expected, "geometry " + attribute)
    elevation = road_node.find("elevationProfile/elevation")
    _require(elevation is not None, "missing elevation profile")
    for attribute in ("s", "a", "b", "c", "d"):
        _near(_float_attribute(elevation, attribute), 0, "elevation " + attribute)
    speed = road_node.find("type/speed")
    _require(speed is not None and speed.get("unit") == "km/h", "missing km/h speed limit")
    _near(_float_attribute(speed, "max"), road.speed_limit_kph, "speed limit")
    sections = road_node.findall("lanes/laneSection")
    _require(len(sections) == 1, "expected one lane section")
    section = sections[0]
    _near(_float_attribute(section, "s"), 0, "lane section start")
    _require(section.find("left") is None, "one-way road must have no left lanes")
    center_lanes = section.findall("center/lane")
    _require(len(center_lanes) == 1 and center_lanes[0].get("id") == "0",
             "expected a single center lane")
    _require(center_lanes[0].find("width") is None, "center lane must have zero width")
    center_mark = center_lanes[0].find("roadMark")
    _require(center_mark is not None and center_mark.get("type") == "solid"
             and center_mark.get("laneChange") == "none", "wrong left road edge")
    lanes = section.findall("right/lane")
    _require(len(lanes) == len(road.lanes) == 3, "expected three right-side lanes")
    lane_checks = []
    for node, lane in zip(lanes, road.lanes):
        _require(node.get("id") == str(lane.opendrive_lane_id)
                 and node.get("type") == "driving", "wrong lane id or type")
        widths = node.findall("width")
        _require(len(widths) == 1, "each lane needs one constant width")
        _near(_float_attribute(widths[0], "a"), lane.width_m, "lane width")
        for coefficient in ("b", "c", "d"):
            _near(_float_attribute(widths[0], coefficient), 0, "lane width " + coefficient)
        marks = node.findall("roadMark")
        _require(len(marks) == 1, "each lane needs one road marking")
        _require(marks[0].get("type") == lane.outer_marking,
                 "wrong road marking on {}".format(lane.logical_id))
        expected_change = "none" if lane.right_neighbor_id is None else "both"
        _require(marks[0].get("laneChange") == expected_change,
                 "wrong lane-change marking on {}".format(lane.logical_id))
        # These expressions independently check that all three centerlines
        # have the requested origin, direction, and constant lane spacing.
        center_y = road.reference_y_m - (abs(lane.opendrive_lane_id) - 0.5) * lane.width_m
        _near(center_y, lane.center_start_xyz_m[1], "lane center Y")
        _near(lane.center_end_xyz_m[0] - lane.center_start_xyz_m[0],
              road.length_m, "lane center length")
        lane_checks.append({
            "logical_id": lane.logical_id,
            "opendrive_lane_id": lane.opendrive_lane_id,
            "center_y_m": center_y,
            "width_m": lane.width_m,
            "direction": "+X (RHT right-side convention)",
            "outer_marking": lane.outer_marking,
        })
    _near(sum(lane.width_m for lane in road.lanes),
          3 * road.lanes[0].width_m, "total width")
    return {
        "status": "offline_passed",
        "carla_runtime_status": "not_run",
        "road_count": 1,
        "road_length_m": road.length_m,
        "lane_section_count": 1,
        "driving_lane_count": 3,
        "total_width_m": sum(lane.width_m for lane in road.lanes),
        "junction_count": 0,
        "curvature": 0.0,
        "grade": 0.0,
        "coordinate_frame": road.coordinate_frame,
        "reference_y_m": road.reference_y_m,
        "lanes": lane_checks,
    }
