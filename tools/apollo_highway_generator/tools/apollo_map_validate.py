"""Validate generated Apollo base, routing, and sim maps against RoadModel.

Run inside Apollo 10.0 with generated protobuf modules on PYTHONPATH.
This checks map files and graph reachability; it does not start Routing/Planning.
"""

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path


def _check(condition, message):
    if not condition:
        raise ValueError(message)


def _near(actual, expected, label):
    _check(math.isclose(actual, expected, rel_tol=0, abs_tol=1e-6),
           "{}: expected {}, got {}".format(label, expected, actual))


def _points(curve):
    _check(len(curve.segment) == 1, "expected one curve segment")
    return [tuple((p.x, p.y, p.z))
            for p in curve.segment[0].line_segment.point]


def _check_endpoints(curve, start, end, label):
    points = _points(curve)
    _check(len(points) == 2, "{} requires two endpoints".format(label))
    for actual, expected in zip(points[0], start):
        _near(actual, expected, label + " start")
    for actual, expected in zip(points[1], end):
        _near(actual, expected, label + " end")


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate(map_dir):
    from modules.common_msgs.map_msgs import map_pb2, map_lane_pb2
    from modules.routing.proto import topo_graph_pb2

    model = json.loads((map_dir / "road_model.json").read_text(encoding="utf-8"))
    base = map_pb2.Map()
    base.ParseFromString((map_dir / "base_map.bin").read_bytes())
    _check(len(base.lane) == 3 and len(base.road) == 1,
           "base map requires one road and three lanes")
    _check(not base.header.HasField("projection"),
           "local Cartesian map must not claim a real projection")
    _near(base.header.left, model["start_x_m"], "header left")
    _near(base.header.right, model["end_x_m"], "header right")
    _near(base.header.top, model["reference_y_m"], "header top")
    _near(base.header.bottom,
          model["reference_y_m"] - sum(l["width_m"] for l in model["lanes"]),
          "header bottom")
    lane_ids = {}
    for source in model["lanes"]:
        identifier = "road_{}_lane_0_{}".format(
            model["road_id"], source["opendrive_lane_id"])
        matching = [lane for lane in base.lane if lane.id.id == identifier]
        _check(len(matching) == 1, "missing or duplicate lane " + identifier)
        lane = matching[0]
        lane_ids[source["logical_id"]] = identifier
        _check(lane.type == map_lane_pb2.Lane.CITY_DRIVING,
               "wrong lane type on " + identifier)
        _check(lane.direction == map_lane_pb2.Lane.FORWARD,
               "wrong lane direction on " + identifier)
        _near(lane.length, model["length_m"], "lane length")
        _near(lane.speed_limit, model["speed_limit_kph"] / 3.6,
              "speed limit")
        _check_endpoints(lane.central_curve, source["center_start_xyz_m"],
                         source["center_end_xyz_m"], "center " + identifier)
        for side, key, marking in (
            (lane.left_boundary, "left", source["inner_marking"]),
            (lane.right_boundary, "right", source["outer_marking"]),
        ):
            _check_endpoints(side.curve,
                             source[key + "_boundary_start_xyz_m"],
                             source[key + "_boundary_end_xyz_m"],
                             key + " boundary " + identifier)
            _check(len(side.boundary_type) == 1
                   and len(side.boundary_type[0].types) == 1,
                   "missing boundary marking on " + identifier)
            expected_type = (map_lane_pb2.LaneBoundaryType.SOLID_WHITE
                             if marking == "solid" else
                             map_lane_pb2.LaneBoundaryType.DOTTED_WHITE)
            _check(side.boundary_type[0].types[0] == expected_type,
                   "wrong {} boundary marking on {}".format(key, identifier))
        for side in (lane.left_sample, lane.right_sample):
            _check(len(side) == 2, "width samples missing on " + identifier)
            _near(side[0].width, source["width_m"] / 2, "half lane width")
            _near(side[1].width, source["width_m"] / 2, "half lane width")
        expected_left = (["road_{}_lane_0_{}".format(
            model["road_id"], source["opendrive_lane_id"] + 1)]
            if source["left_neighbor_id"] else [])
        expected_right = (["road_{}_lane_0_{}".format(
            model["road_id"], source["opendrive_lane_id"] - 1)]
            if source["right_neighbor_id"] else [])
        _check([item.id for item in lane.left_neighbor_forward_lane_id] == expected_left,
               "wrong left neighbor on " + identifier)
        _check([item.id for item in lane.right_neighbor_forward_lane_id] == expected_right,
               "wrong right neighbor on " + identifier)

    section = base.road[0].section
    _check(len(section) == 1, "expected one road section")
    _check({value.id for value in section[0].lane_id} == set(lane_ids.values()),
           "road section is missing a lane")
    _check(len(section[0].boundary.outer_polygon.edge) == 4,
           "road boundary polygon needs four edges")

    graph = topo_graph_pb2.Graph()
    graph.ParseFromString((map_dir / "routing_map.bin").read_bytes())
    _check({node.lane_id for node in graph.node} == set(lane_ids.values()),
           "routing graph must contain all three lanes")
    edges = {(edge.from_lane_id, edge.to_lane_id, edge.direction_type)
             for edge in graph.edge}
    expected_edges = {
        (lane_ids["L1"], lane_ids["L2"], topo_graph_pb2.Edge.RIGHT),
        (lane_ids["L2"], lane_ids["L1"], topo_graph_pb2.Edge.LEFT),
        (lane_ids["L2"], lane_ids["L3"], topo_graph_pb2.Edge.RIGHT),
        (lane_ids["L3"], lane_ids["L2"], topo_graph_pb2.Edge.LEFT),
    }
    _check(edges == expected_edges, "routing graph lane-change edges differ")
    reached = {lane_ids["L1"]}
    for _ in range(len(graph.node)):
        reached.update(edge.to_lane_id for edge in graph.edge
                       if edge.from_lane_id in reached)
    _check(lane_ids["L3"] in reached, "L1 cannot reach L3 in routing graph")

    sim = map_pb2.Map()
    sim.ParseFromString((map_dir / "sim_map.bin").read_bytes())
    _check({lane.id.id for lane in sim.lane} == set(lane_ids.values()),
           "sim map lane set differs from base map")
    _check(len(sim.road) == 1, "sim map requires one road")
    return {
        "status": "passed",
        "base_map_lane_count": len(base.lane),
        "routing_node_count": len(graph.node),
        "routing_edge_count": len(graph.edge),
        "l1_to_l3_graph_reachable": True,
        "sim_map_lane_count": len(sim.lane),
        "coordinate_frame": model["coordinate_frame"],
        "projection_defined": base.header.HasField("projection"),
        "sha256": {name: _sha256(map_dir / name) for name in (
            "ApolloHighway_1km.xodr", "base_map.bin", "routing_map.bin",
            "sim_map.bin")},
        "routing_service_tested": False,
        "planning_tested": False,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-dir", required=True, type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args(argv)
    try:
        report = validate(args.map_dir)
    except Exception as exc:
        report = {"status": "failed", "error": "{}: {}".format(type(exc).__name__, exc)}
    output = json.dumps(report, sort_keys=True, indent=2) + "\n"
    report_path = args.report or args.map_dir / "apollo_validation_report.json"
    report_path.write_text(output, encoding="utf-8")
    if report["status"] == "passed":
        manifest_path = args.map_dir / "manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["apollo_base_map_status"] = "passed"
        manifest["apollo_routing_map_status"] = "graph_passed"
        manifest["apollo_sim_map_status"] = "passed"
        manifest["apollo_map_sha256"] = {
            name: value for name, value in report["sha256"].items()
            if name.endswith(".bin")
        }
        manifest["apollo_validation_report"] = report_path.name
        manifest_path.write_text(
            json.dumps(manifest, sort_keys=True, indent=2) + "\n",
            encoding="utf-8")
    print(output, end="")
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    sys.exit(main())
