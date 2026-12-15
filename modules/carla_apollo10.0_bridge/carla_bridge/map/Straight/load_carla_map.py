"""Load the generated straight road into the specified CARLA world."""

import argparse
import math
from pathlib import Path
from xml.etree import ElementTree


STRAIGHT_XODR = Path(__file__).with_name("Straight.xodr")


def draw_lane_markings(world, road):
    import carla

    geometry = road.find("planView/geometry")
    start_x = float(geometry.attrib["x"])
    length = float(road.attrib["length"])
    boundary_y = -float(geometry.attrib["y"])
    section = road.find("lanes/laneSection")
    markings = [(boundary_y, section.find("center/lane/roadMark"))]
    for lane in section.findall("right/lane"):
        boundary_y += float(lane.find("width").attrib["a"])
        markings.append((boundary_y, lane.find("roadMark")))

    # The CARLA 0.9.15 shipping build amplifies debug line colors by 1000.
    color = carla.Color(1, 1, 1)
    for index, (y, mark) in enumerate(markings):
        width = float(mark.attrib["width"])
        if index == 0:
            y += width / 2
        elif index == len(markings) - 1:
            y -= width / 2
        if mark.attrib["type"] == "broken":
            spans = ((9 * i, min(9 * i + 3, length)) for i in range(math.ceil(length / 9)))
        else:
            spans = ((0, length),)
        for begin, end in spans:
            world.debug.draw_line(
                carla.Location(x=start_x + begin, y=y, z=0.015),
                carla.Location(x=start_x + end, y=y, z=0.015),
                thickness=width, color=color, life_time=0.0, persistent_lines=True,
            )


def load_straight_world(client, xodr=STRAIGHT_XODR):
    import carla

    parameters = carla.OpendriveGenerationParameters(
        vertex_distance=2.0, max_road_length=100.0, wall_height=0.0,
        additional_width=0.0, smooth_junctions=False, enable_mesh_visibility=True,
    )
    description = xodr.read_text(encoding="utf-8")
    world = client.generate_opendrive_world(description, parameters)
    root = ElementTree.fromstring(description)
    if root.find("header").get("name") == "Straight":
        draw_lane_markings(world, root.find("road"))
    return world


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--xodr", type=Path, default=STRAIGHT_XODR)
    args = parser.parse_args()

    import carla

    client = carla.Client(args.host, args.port)
    client.set_timeout(180.0)
    world = load_straight_world(client, args.xodr)
    print(f"CARLA {client.get_server_version()}: {world.get_map().name}")


if __name__ == "__main__":
    main()
