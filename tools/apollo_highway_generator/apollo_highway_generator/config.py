"""Read and validate the supported first-phase road configuration."""

import json
import math
from pathlib import Path


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("{} must be a finite number".format(name))
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("{} must be a finite number".format(name))
    return result


def _mapping(value, name):
    if not isinstance(value, dict):
        raise ValueError("{} must be an object".format(name))
    return value


def validate_config(data):
    """Return normalized values, rejecting unsupported first-phase shapes."""
    data = _mapping(data, "config")
    if data.get("schema_version") != "1.0":
        raise ValueError("schema_version must be 1.0")
    m = _mapping(data.get("map"), "map")
    r = _mapping(data.get("road"), "road")
    l = _mapping(data.get("lanes"), "lanes")
    g = _mapping(data.get("geometry"), "geometry")
    o = _mapping(data.get("opendrive"), "opendrive")
    name = m.get("name")
    if not isinstance(name, str) or not name or not name.replace("_", "").isalnum():
        raise ValueError("map.name must be a nonempty alphanumeric name")
    length = _number(m.get("length_m"), "map.length_m")
    if length <= 0:
        raise ValueError("map.length_m must be positive")
    road_id = m.get("road_id")
    if isinstance(road_id, bool) or not isinstance(road_id, int) or road_id <= 0:
        raise ValueError("map.road_id must be a positive integer")
    if m.get("coordinate_frame") != "local_cartesian":
        raise ValueError("only local_cartesian is supported")
    start_x = _number(m.get("start_x"), "map.start_x")
    center_y = _number(m.get("center_y"), "map.center_y")
    heading = _number(m.get("heading_rad"), "map.heading_rad")
    elevation = _number(m.get("elevation_m"), "map.elevation_m")
    if heading != 0 or elevation != 0:
        raise ValueError("first phase supports heading=0 and elevation=0")
    if r.get("traffic_rule") != "RHT":
        raise ValueError("first phase supports RHT only")
    speed = _number(r.get("speed_limit_kph"), "road.speed_limit_kph")
    if not 0 < speed <= 300:
        raise ValueError("road.speed_limit_kph must be in (0, 300]")
    if l.get("count") != 3 or isinstance(l.get("count"), bool):
        raise ValueError("first phase requires exactly three lanes")
    width = _number(l.get("width_m"), "lanes.width_m")
    if not 0 < width <= 10:
        raise ValueError("lanes.width_m must be in (0, 10]")
    if not (math.isfinite(start_x + length)
            and math.isfinite(center_y + 1.5 * width)
            and math.isfinite(center_y - 1.5 * width)):
        raise ValueError("computed road coordinates must be finite")
    if l.get("type") != "driving" or l.get("lane_change") != "both":
        raise ValueError("first phase requires driving lanes and lane_change=both")
    if g.get("type") != "line":
        raise ValueError("first phase supports a line geometry only")
    if _number(g.get("curvature"), "geometry.curvature") != 0 or _number(g.get("grade"), "geometry.grade") != 0:
        raise ValueError("first phase requires zero curvature and grade")
    if o.get("rev_major") != 1 or o.get("rev_minor") != 4:
        raise ValueError("CARLA 0.9.15 target requires OpenDRIVE 1.4")
    return {
        "name": name, "length_m": length, "road_id": road_id,
        "coordinate_frame": "local_cartesian", "start_x": start_x,
        "center_y": center_y, "heading_rad": heading,
        "elevation_m": elevation, "traffic_rule": "RHT",
        "speed_limit_kph": speed, "lane_count": 3,
        "lane_width_m": width, "lane_change": "both",
        "rev_major": 1, "rev_minor": 4,
    }


def load_config(path):
    path = Path(path)
    raw = path.read_bytes()
    data = json.loads(raw.decode("utf-8"))
    return validate_config(data), raw
