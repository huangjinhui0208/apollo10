"""Export Apollo HD-map lane geometry without changing coordinates or curves.

Run in an Apollo/protobuf Python environment.  --output - writes only JSON to
stdout, allowing a read-only SSH invocation to save the artifact locally.
"""
from __future__ import annotations

import argparse
import collections
import hashlib
import importlib
import json
import math
import os
from pathlib import Path
import sys


def map_message():
    for root in (os.environ.get("APOLLO_ROOT"), os.environ.get("APOLLO_HOME"), "/apollo_workspace", "/apollo", "/opt/apollo/neo"):
        if root:
            for location in (root, str(Path(root) / "bazel-bin"), str(Path(root) / "dev/install/apollo")):
                if Path(location).is_dir() and location not in sys.path:
                    sys.path.insert(0, location)
    failures = []
    for module in ("modules.common_msgs.map_msgs.map_pb2", "modules.map.proto.map_pb2"):
        try:
            proto = importlib.import_module(module)
            return proto.Map(), str(Path(proto.__file__).resolve())
        except ImportError as exc:
            failures.append(str(exc))
    raise ImportError("Apollo map protobuf is unavailable; set up the deployed Apollo PYTHONPATH. " + "; ".join(failures))


def bounds(points):
    if not points:
        return None
    return [min(p["x"] for p in points), min(p["y"] for p in points),
            max(p["x"] for p in points), max(p["y"] for p in points)]


def extract(map_path, run_id):
    path = Path(map_path).resolve()
    content = path.read_bytes()
    hdmap, proto_path = map_message()
    hdmap.ParseFromString(content)
    road_by_lane = collections.defaultdict(set)
    road_lane_references = 0
    for road in hdmap.road:
        for section in road.section:
            for lane_id in section.lane_id:
                road_by_lane[lane_id.id].add(road.id.id)
                road_lane_references += 1
    ambiguous_roads = {key: sorted(value) for key, value in road_by_lane.items() if len(value) > 1}
    if ambiguous_roads:
        raise ValueError("Lane is referenced by multiple roads: " + json.dumps(ambiguous_roads))
    counts, empty_segments = collections.Counter(), []

    def segments(curve, lane_id, kind):
        result = []
        for index, segment in enumerate(curve.segment):
            points = []
            if segment.HasField("line_segment"):
                for point in segment.line_segment.point:
                    if not point.HasField("x") or not point.HasField("y") or not math.isfinite(point.x) or not math.isfinite(point.y):
                        raise ValueError("Invalid XY point in lane %s %s segment %d" % (lane_id, kind, index))
                    points.append({"x": point.x, "y": point.y})
            if not points:
                empty_segments.append({"lane_id": lane_id, "curve": kind, "segment_index": index,
                                       "line_segment_present": segment.HasField("line_segment")})
            # Keep each source segment independent, including an empty segment.
            result.append(points)
            counts[kind + "_segments"] += 1
            counts[kind + "_points"] += len(points)
        return result

    lanes, all_points, seen = [], [], set()
    for lane in hdmap.lane:
        lane_id = lane.id.id
        if not lane_id or lane_id in seen:
            raise ValueError("Missing or duplicate lane ID: " + lane_id)
        seen.add(lane_id)
        geometry = {"centerline": segments(lane.central_curve, lane_id, "centerline"),
                    "left_boundary": segments(lane.left_boundary.curve, lane_id, "left_boundary"),
                    "right_boundary": segments(lane.right_boundary.curve, lane_id, "right_boundary")}
        points = [point for curves in geometry.values() for segment in curves for point in segment]
        lanes.append({"id": lane_id, "road_id": next(iter(road_by_lane[lane_id]), None), **geometry, "bbox": bounds(points)})
        all_points.extend(points)
    if not lanes or not all_points:
        raise ValueError("Apollo map has no lane geometry")
    missing_road_lanes = sorted(set(road_by_lane) - seen)
    if missing_road_lanes:
        raise ValueError("Road references unavailable lanes: " + json.dumps(missing_road_lanes))
    return {"run_id": run_id, "coordinate_frame": "map",
        "source": {"path": str(path), "sha256": hashlib.sha256(content).hexdigest(), "size_bytes": len(content)},
        "lanes": lanes, "audit": {"schema_version": "apollo-lane-map-geometry-v1", "protobuf_module_path": proto_path,
            "lane_count": len(lanes), "road_count": len(hdmap.road), "road_lane_reference_count": road_lane_references,
            "lanes_without_road_id": [lane["id"] for lane in lanes if lane["road_id"] is None],
            "empty_curve_segments": empty_segments, "geometry_counts": dict(counts), "bounds": bounds(all_points),
            "coordinate_transform": "none; original Apollo map XY in metres; CARLA y conversion is not repeated",
            "geometry_policy": "Every source Curve.segment line_segment is retained independently in original point order. No resampling, rounding, width synthesis or joins between segments.",
            "projection": hdmap.header.projection.proj,
            "source_scope": "SHA-256 identifies this map artifact; extraction_summary map path associates the map with the run, but capture-time file identity was not independently recorded."}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True, help="Apollo binary base_map.bin")
    parser.add_argument("--output", required=True, help="Output JSON path, or - for stdout")
    parser.add_argument("--run-id", required=True)
    args = parser.parse_args()
    result = extract(args.map, args.run_id)
    serialized = json.dumps(result, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    if args.output == "-":
        print(serialized)
    else:
        target = Path(args.output)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(serialized, encoding="utf-8")


if __name__ == "__main__":
    main()
