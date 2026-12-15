"""Validate a generated road with CARLA's local map parser or a dedicated server."""

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def _check(condition, message):
    if not condition:
        raise ValueError(message)


def _close(actual, expected, tolerance, message):
    _check(abs(actual - expected) <= tolerance,
           "{}: expected {:.3f}, got {:.3f}".format(message, expected, actual))


def _samples(length):
    values = [0.5]
    distance = 5.5
    while distance < length - 0.5:
        values.append(distance)
        distance += 5.0
    values.append(length - 0.5)
    return sorted(set(values))


def validate_carla_map(carla_map, carla, road):
    """Read CARLA waypoints without advancing simulation time."""
    lanes = road["lanes"]
    length = road["length_m"]
    samples = _samples(length)
    _check(len(lanes) == 3, "road_model must contain exactly three lanes")
    result = []
    for lane in lanes:
        lane_id = lane["opendrive_lane_id"]
        for distance in samples:
            wp = carla_map.get_waypoint_xodr(road["road_id"], lane_id, distance)
            _check(wp is not None, "missing lane {} at s={:.1f}".format(lane_id, distance))
            _check(wp.road_id == road["road_id"] and wp.lane_id == lane_id,
                   "road/lane ID changes at s={:.1f}".format(distance))
            _check(wp.lane_type == carla.LaneType.Driving,
                   "lane {} is not Driving".format(lane_id))
            _check(not wp.is_junction, "unexpected junction at s={:.1f}".format(distance))
            _close(wp.lane_width, lane["width_m"], 0.02, "lane width")
            _close(wp.transform.location.x,
                   road["start_x_m"] + distance, 0.20, "CARLA X at s={:.1f}".format(distance))
            # CARLA/Unreal world coordinates are left-handed; XODR Y is inverted.
            _close(wp.transform.location.y,
                   -lane["center_start_xyz_m"][1], 0.20,
                   "CARLA Y on lane {}".format(lane_id))
            _check(wp.transform.get_forward_vector().x > 0.99,
                   "lane {} is not driving in +X".format(lane_id))
            if distance + 5.0 < length - 0.5:
                forward = wp.next(5.0)
                _check(any(n.road_id == road["road_id"] and n.lane_id == lane_id
                           and n.transform.location.x > wp.transform.location.x
                           for n in forward),
                       "lane {} breaks near s={:.1f}".format(lane_id, distance))
        mid = carla_map.get_waypoint_xodr(road["road_id"], lane_id, length / 2.0)
        result.append({
            "logical_id": lane["logical_id"],
            "carla_lane_id": mid.lane_id,
            "lane_width_m": mid.lane_width,
            "center_at_mid_xyz_m": [mid.transform.location.x,
                                    mid.transform.location.y,
                                    mid.transform.location.z],
            "yaw_deg": mid.transform.rotation.yaw,
            "lane_change": str(mid.lane_change),
        })
    middle = carla_map.get_waypoint_xodr(road["road_id"], -2, length / 2.0)
    left = middle.get_left_lane()
    right = middle.get_right_lane()
    _check(left is not None and left.lane_id == -1,
           "middle lane has no correct left neighbor")
    _check(right is not None and right.lane_id == -3,
           "middle lane has no correct right neighbor")
    _check(middle.lane_change == carla.LaneChange.Both,
           "middle lane does not permit both lane changes")
    _close(abs(left.transform.location.y - middle.transform.location.y),
           lanes[0]["width_m"], 0.02, "left lane spacing")
    _close(abs(right.transform.location.y - middle.transform.location.y),
           lanes[0]["width_m"], 0.02, "right lane spacing")
    all_waypoints = carla_map.generate_waypoints(5.0)
    ids = {(wp.road_id, wp.lane_id) for wp in all_waypoints
           if wp.lane_type == carla.LaneType.Driving}
    _check(ids == {(road["road_id"], -1), (road["road_id"], -2),
                   (road["road_id"], -3)},
           "unexpected CARLA Driving road/lane IDs: {}".format(sorted(ids)))
    return {
        "status": "passed",
        "map_name": carla_map.name,
        "sample_interval_m": 5.0,
        "samples_per_lane": len(samples),
        "driving_road_lane_ids": sorted([list(pair) for pair in ids]),
        "lanes": result,
        "world_tick_called": False,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xodr", required=True, type=Path)
    parser.add_argument("--road-model", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--apply", action="store_true",
                        help="replace the World on a dedicated CARLA server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int)
    parser.add_argument("--allow-port-2000", action="store_true",
                        help="explicitly permit the usual Bridge port")
    args = parser.parse_args(argv)
    if args.apply and args.port is None:
        parser.error("--apply requires an explicit --port")
    if args.apply and args.port == 2000 and not args.allow_port_2000:
        parser.error("port 2000 is reserved for the active Bridge; use an independent port")
    model_path = args.road_model or args.xodr.with_name("road_model.json")
    road = json.loads(model_path.read_text(encoding="utf-8"))
    content = args.xodr.read_text(encoding="utf-8")
    root = ET.fromstring(content)
    _check(root.tag == "OpenDRIVE" and len(root.findall("road")) == 1,
           "invalid first-phase OpenDRIVE document")
    report = {
        "xodr_path": str(args.xodr.resolve()),
        "mode": "server" if args.apply else "offline",
        "xml_status": "passed",
        "carla_parser_status": "not_run",
        "carla_world_status": "not_run",
    }
    try:
        try:
            import carla
        except ImportError:
            if args.apply:
                raise RuntimeError("CARLA Python API is required for --apply")
            report["carla_parser_status"] = "not_run_missing_carla_module"
        else:
            if args.apply:
                client = carla.Client(args.host, args.port)
                client.set_timeout(180.0)
                version = client.get_server_version()
                _check(version.startswith("0.9.15"),
                       "expected CARLA server 0.9.15, got {}".format(version))
                # This replaces the World; never run against an active Bridge.
                world = client.generate_opendrive_world(content)
                carla_map = world.get_map()
                report["server_version"] = version
                report["carla_world_status"] = "loaded"
            else:
                # Official CARLA 0.9.15 API: Map(name, xodr_content) parses
                # OpenDRIVE without a running server or a world change.
                carla_map = carla.Map(road["name"], content)
            report["carla_validation"] = validate_carla_map(carla_map, carla, road)
            report["carla_parser_status"] = "passed"
            if args.apply:
                report["carla_world_status"] = "loaded_and_validated"
    except Exception as exc:
        report["status"] = "failed"
        report["error"] = "{}: {}".format(type(exc).__name__, exc)
    else:
        report["status"] = "passed" if report["carla_parser_status"] == "passed" else "xml_only"
    serialized = json.dumps(report, ensure_ascii=False, sort_keys=True, indent=2) + "\n"
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(serialized, encoding="utf-8")
    print(serialized, end="")
    return 1 if report["status"] == "failed" else 0


if __name__ == "__main__":
    sys.exit(main())
