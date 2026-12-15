"""Command-line artifact generation."""

import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path

from . import __version__
from .config import load_config
from .exporters.opendrive_exporter import export_opendrive
from .exporters.apollo_exporter import ApolloMapExporter
from .road_builder import build_road
from .validators.xodr_validator import validate_xodr


def _json_bytes(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2)
            + "\n").encode("utf-8")


def generate(config_path, output_dir, export_apollo=False):
    config, config_raw = load_config(config_path)
    road = build_road(config)
    xodr = export_opendrive(road)
    report = validate_xodr(xodr, road)
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    xodr_path = output_dir / (road.name + ".xodr")
    xodr_path.write_bytes(xodr)
    (output_dir / "road_model.json").write_bytes(_json_bytes(road.to_dict()))
    (output_dir / "validation_report.json").write_bytes(_json_bytes(report))
    if export_apollo:
        ApolloMapExporter().export(road, output_dir)
    manifest = {
        "map_name": road.name,
        "generator_version": __version__,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "config_sha256": hashlib.sha256(config_raw).hexdigest(),
        "xodr_sha256": hashlib.sha256(xodr).hexdigest(),
        "opendrive_version": "1.4",
        "road_length_m": road.length_m,
        "road_id": road.road_id,
        "lane_count": len(road.lanes),
        "lane_width_m": road.lanes[0].width_m,
        "lane_mapping": {lane.logical_id: lane.opendrive_lane_id for lane in road.lanes},
        "coordinate_frame": road.coordinate_frame,
        "geo_reference": None,
        "road_start_xyz_m": [road.start_x_m, road.center_y_m, road.elevation_m],
        "road_end_xyz_m": [road.end_x_m, road.center_y_m, road.elevation_m],
        "validation_status": report["status"],
        "carla_runtime_status": "not_run",
        "apollo_base_map_status": "generated" if export_apollo else "not_run",
        "apollo_routing_map_status": "not_run",
        "apollo_sim_map_status": "not_run",
    }
    (output_dir / "manifest.json").write_bytes(_json_bytes(manifest))
    return xodr_path, report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--apollo", action="store_true",
                        help="generate Apollo base_map.txt/bin using Apollo 10.0 protobufs")
    args = parser.parse_args(argv)
    xodr_path, report = generate(args.config, args.output, args.apollo)
    print("Generated {}".format(xodr_path))
    print("Offline validation: {}; CARLA runtime: {}".format(
        report["status"], report["carla_runtime_status"]))


if __name__ == "__main__":
    main()
