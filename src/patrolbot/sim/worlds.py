"""
Worlds are stored as ROS map_server maps: a PGM image + a YAML sidecar.

Why this format? It is the de-facto standard for 2-D robot maps (ROS 1, ROS 2
Nav2, many datasets), so any map you find online or build with a real robot
drops straight in. The YAML says:
    image: office.pgm       # grayscale image, black = wall, white = free
    resolution: 0.05        # metres per pixel
    origin: [x, y, yaw]     # world pose of the image's lower-left pixel
    occupied_thresh / free_thresh  # same convention as ROS map_server
    start: [x, y, yaw]      # (our addition) robot start pose

`load_world` turns this into (a) a boolean ground-truth wall array, used for
metrics, and (b) MuJoCo box geoms, so the physics sees the same walls.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml  # PyYAML parses the sidecar file


@dataclass
class World:
    name: str
    walls: np.ndarray  # bool (H, W): True = wall. Row 0 is the BOTTOM of the world.
    resolution: float  # metres per cell
    origin: tuple[float, float]  # world (x, y) of cell (0, 0)'s lower-left corner
    start: tuple[float, float, float]  # robot start pose


def read_pgm(path: Path) -> np.ndarray:
    """Minimal reader for binary (P5) PGM, so we need no image library."""
    data = path.read_bytes()
    # Header = 4 whitespace-separated tokens: magic, width, height, maxval.
    # Comment lines (#...) are allowed in the header, so skip them.
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i : i + 1].isspace():
            i += 1
        if data[i : i + 1] == b"#":
            while data[i : i + 1] != b"\n":
                i += 1
            continue
        j = i
        while not data[j : j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    i += 1  # exactly one whitespace byte separates header from pixels
    assert tokens[0] == b"P5", "only binary PGM supported"
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[i : i + w * h], dtype=np.uint8).reshape(h, w)


def write_pgm(path: Path, img: np.ndarray) -> None:
    """Write a uint8 (H, W) array as binary PGM."""
    h, w = img.shape
    path.write_bytes(f"P5\n{w} {h}\n255\n".encode() + img.astype(np.uint8).tobytes())


def load_world(yaml_path: str | Path) -> World:
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    img = read_pgm(yaml_path.parent / meta["image"])
    # ROS convention: occupancy = (255 - pixel) / 255 when negate == 0.
    occ = (255.0 - img) / 255.0
    walls = occ > meta.get("occupied_thresh", 0.65)
    # Images store the TOP row first; the world's y axis points UP. Flip so
    # walls[row, col] matches GridSpec (row 0 = smallest y).
    walls = np.flipud(walls)
    return World(
        name=yaml_path.stem,
        walls=walls,
        resolution=float(meta["resolution"]),
        origin=(float(meta["origin"][0]), float(meta["origin"][1])),
        start=tuple(float(v) for v in meta["start"]),
    )


def wall_boxes(world: World) -> list[tuple[float, float, float, float]]:
    """Merge wall cells into few rectangles for the physics engine.

    Greedy: in each row, join consecutive wall cells into a horizontal run;
    then extend that run upward while the rows above have the identical run.
    Returns (centre_x, centre_y, half_x, half_y) in metres. Fewer geoms ->
    faster ray casting.
    """
    walls = world.walls.copy()
    res, (ox, oy) = world.resolution, world.origin
    h, w = walls.shape
    boxes = []
    for r in range(h):
        c = 0
        while c < w:
            if not walls[r, c]:
                c += 1
                continue
            c_end = c
            while c_end + 1 < w and walls[r, c_end + 1]:
                c_end += 1  # extend run to the right
            r_end = r
            while r_end + 1 < h and walls[r_end + 1, c : c_end + 1].all():
                r_end += 1  # extend block upward
            walls[r : r_end + 1, c : c_end + 1] = False  # consume these cells
            cx = ox + (c + c_end + 1) / 2 * res
            cy = oy + (r + r_end + 1) / 2 * res
            boxes.append((cx, cy, (c_end - c + 1) * res / 2, (r_end - r + 1) * res / 2))
            c = c_end + 1
    return boxes
