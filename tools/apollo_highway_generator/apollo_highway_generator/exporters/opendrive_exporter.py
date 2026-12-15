"""Deterministic OpenDRIVE 1.4 XML exporter."""

import xml.etree.ElementTree as ET


def _f(value):
    return "{:.6f}".format(value)


def _indent(element, level=0):
    whitespace = "\n" + "  " * level
    if len(element):
        if not element.text or not element.text.strip():
            element.text = whitespace + "  "
        for child in element:
            _indent(child, level + 1)
        if not element[-1].tail or not element[-1].tail.strip():
            element[-1].tail = whitespace
    if level and (not element.tail or not element.tail.strip()):
        element.tail = whitespace


def export_opendrive(road):
    root = ET.Element("OpenDRIVE")
    ET.SubElement(root, "header", {
        "revMajor": "1", "revMinor": "4", "name": road.name,
        "version": "1.0", "north": _f(road.reference_y_m),
        "south": _f(road.reference_y_m - len(road.lanes) * road.lanes[0].width_m),
        "east": _f(road.end_x_m), "west": _f(road.start_x_m),
        "vendor": "apollo_highway_generator",
    })
    road_element = ET.SubElement(root, "road", {
        "name": road.name, "length": _f(road.length_m),
        "id": str(road.road_id), "junction": "-1",
    })
    road_type = ET.SubElement(road_element, "type", {"s": _f(0), "type": "motorway"})
    ET.SubElement(road_type, "speed", {"max": _f(road.speed_limit_kph), "unit": "km/h"})
    plan = ET.SubElement(road_element, "planView")
    geometry = ET.SubElement(plan, "geometry", {
        "s": _f(0), "x": _f(road.start_x_m), "y": _f(road.reference_y_m),
        "hdg": _f(0), "length": _f(road.length_m),
    })
    ET.SubElement(geometry, "line")
    profile = ET.SubElement(road_element, "elevationProfile")
    ET.SubElement(profile, "elevation", {
        "s": _f(0), "a": _f(road.elevation_m),
        "b": _f(0), "c": _f(0), "d": _f(0),
    })
    lanes = ET.SubElement(road_element, "lanes")
    section = ET.SubElement(lanes, "laneSection", {"s": _f(0)})
    center = ET.SubElement(section, "center")
    center_lane = ET.SubElement(center, "lane", {"id": "0", "type": "none", "level": "false"})
    ET.SubElement(center_lane, "roadMark", {
        "sOffset": _f(0), "type": "solid", "weight": "standard",
        "color": "white", "width": _f(0.12), "laneChange": "none",
    })
    right = ET.SubElement(section, "right")
    for lane in road.lanes:
        node = ET.SubElement(right, "lane", {
            "id": str(lane.opendrive_lane_id), "type": "driving", "level": "false",
        })
        ET.SubElement(node, "width", {
            "sOffset": _f(0), "a": _f(lane.width_m),
            "b": _f(0), "c": _f(0), "d": _f(0),
        })
        ET.SubElement(node, "roadMark", {
            "sOffset": _f(0), "type": lane.outer_marking,
            "weight": "standard", "color": "white", "width": _f(0.12),
            "laneChange": "none" if lane.right_neighbor_id is None else "both",
        })
    _indent(root)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n"
