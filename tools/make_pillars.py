"""Rebuild examples/pillars.json from the TurtleBot3 nine-pillar map.

From this project's root, with MTMT0111/ros2-turtlebot3-autonomous-robot
checked out beside it at 5c00d19e09c9844cb2c625e2f83e8e71daf3c611, run

    python tools/make_pillars.py ../ros2-turtlebot3-autonomous-robot/maps/my_map_trinary.yaml

The JSON goes to stdout. Only the map geometry comes from the saved simulation.
Robot placements, roles, speeds, task locations and service times are synthetic.
"""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys


def navigation_grid(yaml_path: Path) -> list[str]:
    """Read one pinned unnegated P5 map in image order, without a YAML dependency."""
    config = yaml_path.read_text(encoding="utf-8").encode()
    image = yaml_path.with_name("my_map.pgm").read_bytes()
    if sha256(config).hexdigest() != "9279bc9a245d9b64f67110bb5eb83e3d907814b71b890b347e4b22a3f160fcc1":
        raise ValueError("Expected the nine-pillar my_map_trinary.yaml at 5 cm resolution")
    if sha256(image).hexdigest() != "9cc423dce70e636736a58348bce921719276450da3b0653c238c46f669456eb6":
        raise ValueError("Expected the matching TurtleBot3 my_map.pgm")

    pixels = image.removeprefix(b"P5\n128 123\n255\n")
    return coarsen(pixels, 128, 123)


def coarsen(pixels: bytes, width: int, height: int) -> list[str]:
    """Reduce a 5 cm, unnegated trinary image to conservative 20 cm tiles."""
    block, radius = 4, 3  # units of 5 cm

    def free(x: int, y: int) -> bool:
        return (0 <= x < width and 0 <= y < height
                and 1 - pixels[y * width + x] / 255 < 0.196)

    # Minimum axis separation between [0, block] and a fine pixel [i, i+1].
    # Inflate the entire tile, including its edges. This covers every point of
    # the straight move between adjacent centers. Treat tangency as blocked.
    def gap(i: int) -> int:
        return max(0, -i - 1, i - block)

    span = range(-radius - 1, block + radius + 1)
    footprint = [(u, v) for u in span for v in span
                 if gap(u) ** 2 + gap(v) ** 2 <= radius ** 2]
    return [
        "".join("." if all(free(x + u, y + v) for u, v in footprint) else "#"
                for x in range(0, width, block))
        for y in range(0, height, block)
    ]


def scenario(yaml_path: Path) -> dict:
    grid = navigation_grid(yaml_path)
    robots = [
        ("R1", [6, 15], ["operate", "inspect"]),
        ("R2", [26, 15], ["anchor", "inspect"]),
        ("R3", [16, 25], ["inspect"]),
    ]
    tasks = [
        ("A", [8, 9], 14, "operate"),
        ("B", [13, 12], 8, "inspect"),
        ("C", [16, 5], 10, "inspect"),
        ("D", [24, 9], 14, "anchor"),
        ("E", [19, 18], 8, "inspect"),
        ("F", [8, 21], 8, "inspect"),
        ("G", [24, 21], 8, "inspect"),
    ]
    return {
        "name": "Nine pillars",
        "grid": grid,
        "cell_size_m": 0.2,
        "return_to_base": True,
        "robots": [
            dict(id=name, start=start, speed_mps=0.2, capabilities=skills)
            for name, start, skills in robots
        ],
        "tasks": [
            dict(id=name, cell=cell, service_s=seconds, requires=[skill])
            for name, cell, seconds, skill in tasks
        ],
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path, help="Path to my_map_trinary.yaml")
    args = parser.parse_args()
    try:
        data = scenario(args.map)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    sys.stdout.buffer.write((json.dumps(data, indent=2) + "\n").encode())
