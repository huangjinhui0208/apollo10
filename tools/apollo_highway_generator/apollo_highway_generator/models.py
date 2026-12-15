"""Shared geometric and topological road representation."""

from dataclasses import asdict, dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class LaneModel:
    logical_id: str
    opendrive_lane_id: int
    road_id: int
    lane_type: str
    width_m: float
    center_start_xyz_m: Tuple[float, float, float]
    center_end_xyz_m: Tuple[float, float, float]
    inner_boundary_y_m: float
    outer_boundary_y_m: float
    left_boundary_start_xyz_m: Tuple[float, float, float]
    left_boundary_end_xyz_m: Tuple[float, float, float]
    right_boundary_start_xyz_m: Tuple[float, float, float]
    right_boundary_end_xyz_m: Tuple[float, float, float]
    direction: str
    speed_limit_kph: float
    predecessor_id: Optional[str]
    successor_id: Optional[str]
    left_neighbor_id: Optional[str]
    right_neighbor_id: Optional[str]
    inner_marking: str
    outer_marking: str


@dataclass(frozen=True)
class RoadModel:
    name: str
    road_id: int
    length_m: float
    coordinate_frame: str
    traffic_rule: str
    start_x_m: float
    end_x_m: float
    center_y_m: float
    reference_y_m: float
    road_center_start_xyz_m: Tuple[float, float, float]
    road_center_end_xyz_m: Tuple[float, float, float]
    reference_start_xyz_m: Tuple[float, float, float]
    reference_end_xyz_m: Tuple[float, float, float]
    elevation_m: float
    speed_limit_kph: float
    lanes: Tuple[LaneModel, ...]

    def to_dict(self):
        return asdict(self)
