"""
Metrics: turning a run into numbers you can compare across methods.

Coverage(t) = |{cells known FREE in the robot's map} ∩ {truly free & reachable cells}|
              / |{truly free & reachable cells}|
"Reachable" = connected to the start through cells the robot can fit in,
computed once from the ground-truth world. Without that restriction, a
closed room would make 100 % impossible and the metric would lie.

Logged per control step (CSV, one row per step):
    t, distance_m, coverage, entropy_bits, collisions, goals_ok, goals_failed
Summary at the end: time / distance to 90 % and 95 % coverage.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation, label

from ..mapping.occupancy_grid import FREE, GridSpec


def reachable_free(walls: np.ndarray, start_cell, robot_radius_cells: int) -> np.ndarray:
    """Truly free cells that are connected to the start (ground truth)."""
    r = robot_radius_cells
    yy, xx = np.mgrid[-r : r + 1, -r : r + 1]
    centre_ok = ~binary_dilation(walls, structure=(xx**2 + yy**2 <= r**2))
    lab, _ = label(centre_ok)
    region = lab == lab[start_cell]  # where the robot centre can go
    # Cells the lidar can see from there = region grown back by the radius, minus walls.
    seen = binary_dilation(region, structure=(xx**2 + yy**2 <= (r + 2) ** 2))
    return seen & ~walls


class Recorder:
    def __init__(self, out_dir: Path, truth_free: np.ndarray, spec: GridSpec):
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.truth = truth_free
        self.n_truth = int(truth_free.sum())
        self.spec = spec
        self.rows = []
        self.dist = 0.0
        self.last_xy = None
        self.collisions = 0
        self.goals_ok = 0
        self.goals_failed = 0

    def log(self, t, true_pose, labels, entropy, collided):
        if self.last_xy is not None:
            self.dist += float(np.hypot(true_pose[0] - self.last_xy[0], true_pose[1] - self.last_xy[1]))
        self.last_xy = true_pose[:2]
        self.collisions += int(collided)
        cov = float(((labels == FREE) & self.truth).sum()) / self.n_truth
        self.rows.append((round(t, 3), round(self.dist, 3), round(cov, 4), round(entropy, 1),
                          self.collisions, self.goals_ok, self.goals_failed))
        return cov

    def _first(self, col, thresh):
        for row in self.rows:
            if row[2] >= thresh:
                return row[col]
        return None

    def save(self, config: dict) -> dict:
        with open(self.out_dir / "timeseries.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "distance_m", "coverage", "entropy_bits", "collisions", "goals_ok", "goals_failed"])
            w.writerows(self.rows)
        last = self.rows[-1]
        summary = {
            "config": config,
            "final_coverage": last[2],
            "time_s": last[0],
            "distance_m": last[1],
            "collisions": last[4],
            "goals_ok": last[5],
            "goals_failed": last[6],
            "t90": self._first(0, 0.90), "d90": self._first(1, 0.90),
            "t95": self._first(0, 0.95), "d95": self._first(1, 0.95),
        }
        (self.out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
        return summary
