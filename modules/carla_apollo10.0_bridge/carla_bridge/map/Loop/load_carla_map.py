"""Load the Loop test track and its roadside scenery in CARLA 0.9.15."""

import argparse
import math
from pathlib import Path

import carla

if __package__:
    from .build_loop_map import HALF_WIDTH_M, LANE_COUNT, LANE_WIDTH_M, roads
else:
    from build_loop_map import HALF_WIDTH_M, LANE_COUNT, LANE_WIDTH_M, roads


LOOP_XODR = Path(__file__).with_name("Loop.xodr")
LINE_WIDTH_M = 0.12
LAMP_CLEARANCE_M = 1.5
LAMP_HEIGHT_M = 12.0
LAMP_MESH = (
    "/Game/Carla/Static/Pole/StreetLights/Group1/"
    "SM_Streetlight2_group1.SM_Streetlight2_group1"
)
# In the bundled stock mesh the fixture crown is about 12.53 m above its base.
LAMP_SCALE = LAMP_HEIGHT_M / 12.53
TURF_MESH = (
    "/Game/Carla/Static/Terrain/Town05/"
    "Box_Brush15_StaticMesh.Box_Brush15_StaticMesh"
)
# The asset is a centred 8 x 4.5 x 0.5 m turf tile at unit scale.
TURF_SCALE = 108.75
GROUND_MESH = "/Game/Carla/Static/Ground/GroundCube.GroundCube"


def road_location(road, s, lateral, z):
    x, y, _ = road.point(s, lateral)
    return carla.Location(x=x, y=-y, z=z)


def draw_markings(world):
    # The CARLA 0.9.15 shipping renderer amplifies debug-line colours by 1000.
    white = carla.Color(1, 1, 1)
    debug = world.debug
    for road in roads():
        for boundary in range(LANE_COUNT + 1):
            lateral = -boundary * LANE_WIDTH_M
            if boundary == 0:
                lateral -= LINE_WIDTH_M / 2
            elif boundary == LANE_COUNT:
                lateral += LINE_WIDTH_M / 2
            scale = 1 - road.curvature * lateral
            length = scale * road.length
            if boundary in (0, LANE_COUNT):
                count = math.ceil(length / 2) if road.curvature else 1
                spans = ((i * length / count, (i + 1) * length / count) for i in range(count))
            else:
                spans = ((9 * i, min(9 * i + 3, length)) for i in range(math.ceil(length / 9)))
            for start, end in spans:
                debug.draw_line(
                    road_location(road, start / scale, lateral, 0.015),
                    road_location(road, end / scale, lateral, 0.015),
                    thickness=LINE_WIDTH_M, color=white, life_time=0.0, persistent_lines=True,
                )


def lamp_transforms():
    """Pair the poles at centreline stations as specified by CJJ 45-2015."""
    for road in roads():
        length = road.length * (1 + road.curvature * HALF_WIDTH_M)
        count = math.ceil(length / (20 if road.curvature else 30))
        for index in range(count):
            s = road.length * (index + 0.5) / count
            for side in (-1, 1):
                lateral = -HALF_WIDTH_M + side * (HALF_WIDTH_M + LAMP_CLEARANCE_M)
                _, _, heading = road.point(s)
                yield carla.Transform(
                    road_location(road, s, lateral, 0),
                    carla.Rotation(yaw=-math.degrees(heading) + side * 90),
                )


def turf_transforms():
    tile_width = 8 * TURF_SCALE
    tile_depth = 4.5 * TURF_SCALE
    for column in range(24):
        x = (column - 11.5) * tile_width
        for row in (0, 1):
            y = -400 + (row - 0.5) * tile_depth
            yield carla.Transform(carla.Location(x=x, y=y, z=-0.05 - 0.25 * TURF_SCALE))


def ground_transforms():
    # The turf mesh is decorative. A row of cubes supports the road margins
    # and the full infield. The stock cube has a 0.00125 m collision margin
    # at unit scale, so keep its scaled collision surface below the asphalt.
    tile_width = 8 * TURF_SCALE
    for column in range(24):
        yield carla.Transform(carla.Location(
            x=(column - 11.5) * tile_width, y=-400, z=-0.10 - 0.50125 * tile_width,
        ))


def spawn_meshes(client, world, mesh, scale, transforms):
    blueprint = world.get_blueprint_library().find("static.prop.mesh")
    blueprint.set_attribute("mesh_path", mesh)
    blueprint.set_attribute("scale", str(scale))
    requests = [carla.command.SpawnActor(blueprint, transform) for transform in transforms]
    replies = client.apply_batch_sync(requests, False)
    failures = [reply.error for reply in replies if reply.error]
    if failures:
        raise RuntimeError(f"Spawned {len(replies) - len(failures)}/{len(requests)} of {mesh}: {failures[0]}")
    return len(replies)


def load_loop_world(client):
    settings = carla.OpendriveGenerationParameters(
        vertex_distance=2.0, max_road_length=100.0, wall_height=0.0,
        additional_width=0.0, smooth_junctions=False, enable_mesh_visibility=True,
    )
    world = client.generate_opendrive_world(LOOP_XODR.read_text(encoding="utf-8"), settings)
    draw_markings(world)
    spawn_meshes(client, world, GROUND_MESH, 8 * TURF_SCALE, ground_transforms())
    turf = spawn_meshes(client, world, TURF_MESH, TURF_SCALE, turf_transforms())
    lamps = spawn_meshes(client, world, LAMP_MESH, LAMP_SCALE, lamp_transforms())
    print(f"Loop: placed {turf} turf tiles and {lamps} streetlight meshes", flush=True)
    return world


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, required=True)
    args = parser.parse_args()
    client = carla.Client(args.host, args.port)
    client.set_timeout(180.0)
    world = load_loop_world(client)
    print(f"CARLA {client.get_server_version()}: {world.get_map().name}")


if __name__ == "__main__":
    main()
