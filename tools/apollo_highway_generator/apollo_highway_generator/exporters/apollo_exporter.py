"""Apollo 10.0 HD Map exporter, loaded only inside an Apollo Python environment.

The protobuf classes are generated from Apollo's own .proto definitions. This
adapter writes a complete single-road base map and deliberately omits a
geographic projection because the experiment uses local Cartesian positions.
"""

import math
from pathlib import Path


def _lane_id(road_id, opendrive_lane_id):
    return "road_{}_lane_0_{}".format(road_id, opendrive_lane_id)


def _set_point(message, xyz):
    message.x, message.y, message.z = xyz


def _add_line(curve, start, end):
    segment = curve.segment.add()
    _set_point(segment.line_segment.point.add(), start)
    _set_point(segment.line_segment.point.add(), end)
    _set_point(segment.start_position, start)
    segment.s = 0.0
    segment.heading = math.atan2(end[1] - start[1], end[0] - start[0])
    segment.length = math.hypot(end[0] - start[0], end[1] - start[1])


def _add_width_samples(field, width, length):
    for distance in (0.0, length):
        item = field.add()
        item.s = distance
        item.width = width


class ApolloMapExporter:
    """Generate Apollo base_map.txt/bin from a validated RoadModel."""

    def export(self, road_model, output_dir):
        try:
            from google.protobuf import text_format
            from modules.common_msgs.map_msgs import map_pb2
            from modules.common_msgs.map_msgs import map_lane_pb2
            from modules.common_msgs.map_msgs import map_road_pb2
        except ImportError as exc:
            raise RuntimeError(
                "Apollo generated protobuf modules are required; run this "
                "exporter inside the Apollo 10.0 container"
            ) from exc

        if road_model.coordinate_frame != "local_cartesian":
            raise ValueError("only local Cartesian RoadModel is supported")
        if road_model.traffic_rule != "RHT" or len(road_model.lanes) != 3:
            raise ValueError("first Apollo adapter supports the three-lane RHT road")

        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        result = map_pb2.Map()
        header = result.header
        header.version = b"1"
        header.district = road_model.name.encode("utf-8")
        header.rev_major = b"1"
        header.rev_minor = b"4"
        header.vendor = b"apollo_highway_generator"
        header.left = road_model.start_x_m
        header.right = road_model.end_x_m
        header.top = road_model.reference_y_m
        header.bottom = road_model.reference_y_m - sum(
            lane.width_m for lane in road_model.lanes)
        # No projection.proj: no real georeference exists for this local map.

        for source_lane in road_model.lanes:
            lane = result.lane.add()
            lane.id.id = _lane_id(road_model.road_id,
                                  source_lane.opendrive_lane_id)
            _add_line(lane.central_curve, source_lane.center_start_xyz_m,
                      source_lane.center_end_xyz_m)
            lane.length = road_model.length_m
            lane.speed_limit = source_lane.speed_limit_kph / 3.6
            lane.type = map_lane_pb2.Lane.CITY_DRIVING
            lane.turn = map_lane_pb2.Lane.NO_TURN
            lane.direction = map_lane_pb2.Lane.FORWARD

            for side, start, end, marking in (
                (lane.left_boundary, source_lane.left_boundary_start_xyz_m,
                 source_lane.left_boundary_end_xyz_m, source_lane.inner_marking),
                (lane.right_boundary, source_lane.right_boundary_start_xyz_m,
                 source_lane.right_boundary_end_xyz_m, source_lane.outer_marking),
            ):
                _add_line(side.curve, start, end)
                side.length = road_model.length_m
                side.virtual = False
                boundary_type = side.boundary_type.add()
                boundary_type.s = 0.0
                boundary_type.types.append(
                    map_lane_pb2.LaneBoundaryType.SOLID_WHITE
                    if marking == "solid"
                    else map_lane_pb2.LaneBoundaryType.DOTTED_WHITE)

            half_width = source_lane.width_m / 2.0
            _add_width_samples(lane.left_sample, half_width,
                               road_model.length_m)
            _add_width_samples(lane.right_sample, half_width,
                               road_model.length_m)
            center_y = source_lane.center_start_xyz_m[1]
            _add_width_samples(lane.left_road_sample,
                               road_model.reference_y_m - center_y,
                               road_model.length_m)
            _add_width_samples(lane.right_road_sample,
                               center_y - header.bottom,
                               road_model.length_m)
            if source_lane.left_neighbor_id:
                lane.left_neighbor_forward_lane_id.add().id = _lane_id(
                    road_model.road_id,
                    source_lane.opendrive_lane_id + 1)
            if source_lane.right_neighbor_id:
                lane.right_neighbor_forward_lane_id.add().id = _lane_id(
                    road_model.road_id,
                    source_lane.opendrive_lane_id - 1)

        road = result.road.add()
        road.id.id = "road_{}".format(road_model.road_id)
        road.type = map_road_pb2.Road.HIGHWAY
        section = road.section.add()
        section.id.id = "road_{}_section_0".format(road_model.road_id)
        for source_lane in road_model.lanes:
            section.lane_id.add().id = _lane_id(
                road_model.road_id, source_lane.opendrive_lane_id)

        top = road_model.reference_y_m
        bottom = header.bottom
        x0, x1, z = (road_model.start_x_m, road_model.end_x_m,
                     road_model.elevation_m)
        polygon = section.boundary.outer_polygon
        for start, end, edge_type in (
            ((x0, top, z), (x1, top, z), map_road_pb2.BoundaryEdge.LEFT_BOUNDARY),
            ((x1, top, z), (x1, bottom, z), map_road_pb2.BoundaryEdge.NORMAL),
            ((x1, bottom, z), (x0, bottom, z), map_road_pb2.BoundaryEdge.RIGHT_BOUNDARY),
            ((x0, bottom, z), (x0, top, z), map_road_pb2.BoundaryEdge.NORMAL),
        ):
            edge = polygon.edge.add()
            _add_line(edge.curve, start, end)
            edge.type = edge_type

        text_path = output_dir / "base_map.txt"
        binary_path = output_dir / "base_map.bin"
        text_path.write_text(text_format.MessageToString(result), encoding="utf-8")
        binary_path.write_bytes(result.SerializeToString(deterministic=True))
        return text_path, binary_path
