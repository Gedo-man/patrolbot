"""
Regenerate the bundled worlds deterministically (no randomness).

    python scripts/make_worlds.py

Each world is written as worlds/<name>.pgm + worlds/<name>.yaml in ROS
map_server format, so any external map (e.g. a SLAM Toolbox map from a real
robot, or a floor plan from a public dataset) can be added the same way.
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from patrolbot.sim.worlds import write_pgm

RES = 0.05  # metres per pixel
OUT = Path(__file__).resolve().parents[1] / "worlds"


def canvas(w_m, h_m):
    """Empty free world with a 0.15 m border wall. True = wall."""
    w, h = int(w_m / RES), int(h_m / RES)
    m = np.zeros((h, w), bool)
    t = int(0.15 / RES)
    m[:t], m[-t:], m[:, :t], m[:, -t:] = True, True, True, True
    return m


def hwall(m, y, x0, x1, t=0.15):
    """Horizontal wall at height y (m) from x0 to x1 (m). Row 0 = bottom (y=0)."""
    m[int(y / RES) : int((y + t) / RES), int(x0 / RES) : int(x1 / RES)] = True


def vwall(m, x, y0, y1, t=0.15):
    m[int(y0 / RES) : int(y1 / RES), int(x / RES) : int((x + t) / RES)] = True


def office():
    """20 x 12 m: a corridor along y=5..7 with 8 rooms (4 per side), 1 m doorways."""
    m = canvas(20, 12)
    hwall(m, 5, 0, 20)
    hwall(m, 7, 0, 20)
    for x in (5, 10, 15):  # room dividers
        vwall(m, x, 0, 5)
        vwall(m, x, 7, 12)
    for x0 in (2, 7, 12, 17):  # doorways: cut 1 m gaps
        m[int(5 / RES) : int(5.15 / RES), int(x0 / RES) : int((x0 + 1) / RES)] = False
        m[int(7 / RES) : int(7.15 / RES), int(x0 / RES) : int((x0 + 1) / RES)] = False
    m[int(1 / RES) : int(2 / RES), int(12 / RES) : int(13 / RES)] = True  # a desk
    return m, (1.0, 6.0, 0.0)


def maze():
    """12 x 12 m maze on a 3 m lattice (hand-designed, so reproducible)."""
    m = canvas(12, 12)
    hwall(m, 3, 0, 9)
    hwall(m, 6, 3, 12)
    hwall(m, 9, 0, 9)
    vwall(m, 6, 0, 2)
    vwall(m, 3, 6, 8)
    vwall(m, 9, 9, 12)
    return m, (1.5, 1.5, 0.0)


def loop():
    """16 x 10 m rectangular corridor around a central block: tests revisits."""
    m = canvas(16, 10)
    m[int(3 / RES) : int(7 / RES), int(3 / RES) : int(13 / RES)] = True
    return m, (1.5, 1.5, 0.0)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    for name, fn in [("office", office), ("maze", maze), ("loop", loop)]:
        walls, start = fn()
        img = np.where(np.flipud(walls), 0, 254).astype(np.uint8)  # image top row = max y
        write_pgm(OUT / f"{name}.pgm", img)
        (OUT / f"{name}.yaml").write_text(
            f"image: {name}.pgm\nresolution: {RES}\norigin: [0.0, 0.0, 0.0]\n"
            f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
            f"start: [{start[0]}, {start[1]}, {start[2]}]\n"
        )
        print("wrote", name, walls.shape)
