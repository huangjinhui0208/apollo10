"""Generate the same five-lane loop in CARLA and Apollo map formats."""

import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from xml.dom import minidom
from xml.etree import ElementTree as ET


MAP_NAME = "Loop"
LANE_COUNT = 5
LANE_WIDTH_M = 3.75
HALF_WIDTH_M = LANE_COUNT * LANE_WIDTH_M / 2
STRAIGHT_LENGTH_M = 20_000.0
CENTER_RADIUS_M = 400.0
SPEED_LIMIT_KMH = 100
PROJECTION = "+proj=merc +lat_0=0 +lon_0=3 +x_0=0 +y_0=0 +R=6378137 +units=m +no_defs"


@dataclass(frozen=True)
class Road:
    id: int
    x: float
    y: float
    heading: float
    length: float
    curvature: float = 0.0

    def point(self, s, lateral=0.0):
        """Return x, y, heading with a left-positive offset from the reference."""
        heading = self.heading + self.curvature * s
        if self.curvature:
            x = self.x + (math.sin(heading) - math.sin(self.heading)) / self.curvature
            y = self.y + (math.cos(self.heading) - math.cos(heading)) / self.curvature
        else:
            x = self.x + s * math.cos(heading)
            y = self.y + s * math.sin(heading)
        return x - lateral * math.sin(heading), y + lateral * math.cos(heading), heading


def roads():
    half_length = STRAIGHT_LENGTH_M / 2
    return_y = 2 * CENTER_RADIUS_M - HALF_WIDTH_M
    radius = CENTER_RADIUS_M - HALF_WIDTH_M
    return (
        Road(1, -half_length, HALF_WIDTH_M, 0.0, STRAIGHT_LENGTH_M),
        Road(2, half_length, HALF_WIDTH_M, 0.0, math.pi * radius, 1 / radius),
        Road(3, half_length, return_y, math.pi, STRAIGHT_LENGTH_M),
        Road(4, -half_length, return_y, math.pi, math.pi * radius, 1 / radius),
    )


def bounds():
    extent = STRAIGHT_LENGTH_M / 2 + CENTER_RADIUS_M + HALF_WIDTH_M
    return -extent, -HALF_WIDTH_M, extent, 2 * CENTER_RADIUS_M + HALF_WIDTH_M


def add_mark(lane, broken):
    ET.SubElement(
        lane, "roadMark", sOffset="0", type="broken" if broken else "solid",
        weight="standard", color="white", material="standard", width="0.12",
        laneChange="both" if broken else "none",
    )


def write_xodr(filename):
    west, south, east, north = bounds()
    document = ET.Element("OpenDRIVE")
    header = ET.SubElement(
        document, "header", revMajor="1", revMinor="4", name=MAP_NAME,
        version="1.00", north=str(north), south=str(south), west=str(west), east=str(east),
    )
    ET.SubElement(header, "geoReference").text = PROJECTION
    segments = roads()
    for i, segment in enumerate(segments):
        road = ET.SubElement(
            document, "road", id=str(segment.id), name=f"Loop {segment.id}",
            length=str(segment.length), junction="-1",
        )
        links = ET.SubElement(road, "link")
        ET.SubElement(links, "predecessor", elementType="road", elementId=str(segments[i - 1].id), contactPoint="end")
        ET.SubElement(links, "successor", elementType="road", elementId=str(segments[(i + 1) % len(segments)].id), contactPoint="start")
        road_type = ET.SubElement(road, "type", s="0", type="motorway")
        ET.SubElement(road_type, "speed", max=str(SPEED_LIMIT_KMH), unit="km/h")
        plan = ET.SubElement(road, "planView")
        geometry = ET.SubElement(
            plan, "geometry", s="0", x=str(segment.x), y=str(segment.y),
            hdg=str(segment.heading), length=str(segment.length),
        )
        if segment.curvature:
            ET.SubElement(geometry, "arc", curvature=str(segment.curvature))
        else:
            ET.SubElement(geometry, "line")
        elevation = ET.SubElement(road, "elevationProfile")
        ET.SubElement(elevation, "elevation", s="0", a="0", b="0", c="0", d="0")
        section = ET.SubElement(ET.SubElement(road, "lanes"), "laneSection", s="0")
        center = ET.SubElement(section, "center")
        add_mark(ET.SubElement(center, "lane", id="0", type="none", level="false"), broken=False)
        right = ET.SubElement(section, "right")
        for number in range(1, LANE_COUNT + 1):
            lane = ET.SubElement(right, "lane", id=str(-number), type="driving", level="false")
            links = ET.SubElement(lane, "link")
            ET.SubElement(links, "predecessor", id=str(-number))
            ET.SubElement(links, "successor", id=str(-number))
            ET.SubElement(lane, "width", sOffset="0", a=str(LANE_WIDTH_M), b="0", c="0", d="0")
            add_mark(lane, broken=number < LANE_COUNT)

    xml = minidom.parseString(ET.tostring(document, encoding="utf-8"))
    filename.write_bytes(xml.toprettyxml(indent="  ", encoding="utf-8"))


def lane_id(road_id, number):
    return f"road_{road_id}_lane_0_{-number}"


def samples(road, lateral):
    count = 1
    if road.curvature:
        offset_length = road.length * (1 - road.curvature * lateral)
        count = math.ceil(offset_length / 2)
    return [road.point(i * road.length / count, lateral)[:2] for i in range(count + 1)]


def set_curve(curve, points):
    segment = curve.segment.add()
    segment.s = 0
    dx, dy = points[1][0] - points[0][0], points[1][1] - points[0][1]
    segment.heading = math.atan2(dy, dx)
    segment.length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
    for x, y in points:
        segment.line_segment.point.add(x=x, y=y, z=0)
    segment.start_position.CopyFrom(segment.line_segment.point[0])
    return segment.length


def write_apollo_map(directory):
    from google.protobuf import text_format
    from modules.common_msgs.map_msgs import map_lane_pb2, map_pb2, map_road_pb2
    from modules.common_msgs.routing_msgs import poi_pb2

    hdmap = map_pb2.Map()
    header = hdmap.header
    header.version, header.rev_major, header.rev_minor = b"1", b"1", b"4"
    header.projection.proj = PROJECTION.encode("ascii")
    header.left, header.bottom, header.right, header.top = bounds()
    segments = roads()
    lane_type = map_lane_pb2.Lane
    mark_type = map_lane_pb2.LaneBoundaryType
    edge_type = map_road_pb2.BoundaryEdge
    for i, segment in enumerate(segments):
        road = hdmap.road.add(type=map_road_pb2.Road.HIGHWAY)
        road.id.id = f"road_{segment.id}"
        section = road.section.add()
        section.id.id = "0"
        offsets = [-n * LANE_WIDTH_M for n in range(LANE_COUNT + 1)]
        edges = [samples(segment, offset) for offset in offsets]
        for number in range(1, LANE_COUNT + 1):
            center = (offsets[number - 1] + offsets[number]) / 2
            lane = hdmap.lane.add(
                speed_limit=SPEED_LIMIT_KMH / 3.6, type=lane_type.CITY_DRIVING,
                turn=lane_type.NO_TURN, direction=lane_type.FORWARD,
            )
            lane.id.id = lane_id(segment.id, number)
            section.lane_id.add(id=lane.id.id)
            lane.predecessor_id.add(id=lane_id(segments[i - 1].id, number))
            lane.successor_id.add(id=lane_id(segments[(i + 1) % len(segments)].id, number))
            lane.length = set_curve(lane.central_curve, samples(segment, center))
            for boundary, index in ((lane.left_boundary, number - 1), (lane.right_boundary, number)):
                boundary.length = set_curve(boundary.curve, edges[index])
                boundary.virtual = False
                mark = mark_type.SOLID_WHITE if index in (0, LANE_COUNT) else mark_type.DOTTED_WHITE
                boundary.boundary_type.add(s=0, types=[mark])
            if number > 1:
                lane.left_neighbor_forward_lane_id.add(id=lane_id(segment.id, number - 1))
            if number < LANE_COUNT:
                lane.right_neighbor_forward_lane_id.add(id=lane_id(segment.id, number + 1))
            for s in (0, lane.length):
                lane.left_sample.add(s=s, width=LANE_WIDTH_M / 2)
                lane.right_sample.add(s=s, width=LANE_WIDTH_M / 2)
                lane.left_road_sample.add(s=s, width=-center)
                lane.right_road_sample.add(s=s, width=center - offsets[-1])

        left, right = edges[0], edges[-1]
        perimeter = (left, [left[-1], right[-1]], right[::-1], [right[0], left[0]])
        kinds = (edge_type.LEFT_BOUNDARY, edge_type.NORMAL, edge_type.RIGHT_BOUNDARY, edge_type.NORMAL)
        polygon = section.boundary.outer_polygon
        for points, kind in zip(perimeter, kinds):
            set_curve(polygon.edge.add(type=kind).curve, points)

    directory.mkdir(parents=True, exist_ok=True)
    (directory / "base_map.bin").write_bytes(hdmap.SerializeToString(deterministic=True))
    (directory / "base_map.txt").write_text(text_format.MessageToString(hdmap), encoding="utf-8")

    goal_s = 100.0
    goal = segments[2]
    x, y, _ = goal.point(goal_s, -HALF_WIDTH_M)
    poi = poi_pb2.POI()
    waypoint = poi.landmark.add(name="Loop return leg").waypoint.add(id=lane_id(goal.id, 3), s=goal_s)
    waypoint.pose.x, waypoint.pose.y, waypoint.pose.z = x, y, 0
    (directory / "default_end_way_point.txt").write_text(text_format.MessageToString(poi), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_apollo_map(args.output_dir / MAP_NAME)
    write_xodr(args.output_dir / f"{MAP_NAME}.xodr")


if __name__ == "__main__":
    main()
