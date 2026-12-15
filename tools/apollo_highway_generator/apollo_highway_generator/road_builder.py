"""Build the common road model from validated configuration."""

from .models import LaneModel, RoadModel


def build_road(config):
    width = config["lane_width_m"]
    center_y = config["center_y"]
    # RHT lanes -1, -2, -3 lie to the right of the reference line.
    reference_y = center_y + config["lane_count"] * width / 2.0
    x0 = config["start_x"]
    x1 = x0 + config["length_m"]
    z = config["elevation_m"]
    lanes = []
    for index in range(1, config["lane_count"] + 1):
        lane_id = -index
        inner_y = reference_y - (index - 1) * width
        outer_y = reference_y - index * width
        center = (inner_y + outer_y) / 2.0
        logical = "L{}".format(index)
        lanes.append(LaneModel(
            logical_id=logical,
            opendrive_lane_id=lane_id,
            road_id=config["road_id"],
            lane_type="driving",
            width_m=width,
            center_start_xyz_m=(x0, center, z),
            center_end_xyz_m=(x1, center, z),
            inner_boundary_y_m=inner_y,
            outer_boundary_y_m=outer_y,
            left_boundary_start_xyz_m=(x0, inner_y, z),
            left_boundary_end_xyz_m=(x1, inner_y, z),
            right_boundary_start_xyz_m=(x0, outer_y, z),
            right_boundary_end_xyz_m=(x1, outer_y, z),
            direction="+X",
            speed_limit_kph=config["speed_limit_kph"],
            predecessor_id=None,
            successor_id=None,
            left_neighbor_id="L{}".format(index - 1) if index > 1 else None,
            right_neighbor_id="L{}".format(index + 1) if index < config["lane_count"] else None,
            inner_marking="solid" if index == 1 else "broken",
            outer_marking="solid" if index == config["lane_count"] else "broken",
        ))
    return RoadModel(
        name=config["name"], road_id=config["road_id"],
        length_m=config["length_m"], coordinate_frame=config["coordinate_frame"],
        traffic_rule=config["traffic_rule"], start_x_m=x0, end_x_m=x1,
        center_y_m=center_y, reference_y_m=reference_y, elevation_m=z,
        road_center_start_xyz_m=(x0, center_y, z),
        road_center_end_xyz_m=(x1, center_y, z),
        reference_start_xyz_m=(x0, reference_y, z),
        reference_end_xyz_m=(x1, reference_y, z),
        speed_limit_kph=config["speed_limit_kph"], lanes=tuple(lanes),
    )
