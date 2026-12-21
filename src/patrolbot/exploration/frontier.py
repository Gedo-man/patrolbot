"""
Exploration strategies: WHERE should the robot go next?

=============================================================================
THEORY
=============================================================================
FRONTIER (Yamauchi, CIRA 1997): a FREE cell that touches at least one
UNKNOWN cell (4-neighbourhood). Standing near a frontier and scanning is
guaranteed to reveal new space, so "go to a frontier, scan, repeat" explores
the whole reachable area. When no reachable frontier is left, the
reachable map is complete -> STOP (this is the termination rule the old
code lacked).

Frontier cells are grouped into CLUSTERS (connected components, 8-connected)
so we choose between "openings", not single pixels.

Every strategy below is a SCORE over candidate goals g:
    NearestFrontier : score(g) = -distance(robot, g)
    InfoGain        : score(g) = IG(g) - lambda * distance(robot, g)
where IG(g) is the map entropy (bits) inside the lidar disc around g; that is
an UPPER BOUND on the information a scan at g can give, because it ignores
occlusion. Exact expected IG needs ray casting (Bourgault et al., IROS 2002;
Stachniss, Grisetti & Burgard, RSS 2005). Upgrading this bound is a natural
first research step.

Robustness fixes over the old code:
  * the goal is a frontier cell that is NOT inside an inflated obstacle
    (the old code sent the raw centroid, which can lie in a wall);
  * failed goals are BLACKLISTED with a radius, so the robot never retries
    the same unreachable spot forever.
=============================================================================
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod

import numpy as np
from scipy.ndimage import binary_dilation, label

from ..mapping.occupancy_grid import FREE, UNKNOWN


def frontier_mask(labels: np.ndarray) -> np.ndarray:
    """Boolean mask of frontier cells, vectorised (no Python loops).

    A cell is frontier if FREE and any 4-neighbour is UNKNOWN. Dilating the
    unknown mask by a plus-shaped kernel marks every cell adjacent to unknown.
    """
    plus = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool)
    near_unknown = binary_dilation(labels == UNKNOWN, structure=plus)
    return (labels == FREE) & near_unknown


def frontier_clusters(labels: np.ndarray, min_size: int = 5) -> list[np.ndarray]:
    """Connected components of the frontier mask; each is an (K, 2) array of (row, col).
    Clusters smaller than min_size cells are sensor noise and ignored."""
    lab, n = label(frontier_mask(labels), structure=np.ones((3, 3), bool))
    clusters = []
    for k in range(1, n + 1):
        cells = np.argwhere(lab == k)
        if len(cells) >= min_size:
            clusters.append(cells)
    return clusters


class Explorer(ABC):
    """Base class: subclass this to add a new strategy (one method)."""

    def __init__(self, blacklist_radius_cells: int = 6):
        self.blacklist: list[tuple[int, int]] = []
        self.bl_r = blacklist_radius_cells

    def mark_failed(self, cell: tuple[int, int]) -> None:
        """Called by the runner when the planner or controller gave up on `cell`."""
        self.blacklist.append(cell)

    def _allowed(self, cell, blocked) -> bool:
        if blocked[tuple(cell)]:
            return False  # inside an inflated obstacle: robot centre cannot be there
        return all(math.hypot(cell[0] - b[0], cell[1] - b[1]) > self.bl_r for b in self.blacklist)

    def candidates(self, labels, blocked):
        """One goal per cluster: the allowed cell closest to the cluster centroid."""
        out = []
        for cells in frontier_clusters(labels):
            ok = np.array([c for c in cells if self._allowed(c, blocked)])
            if len(ok) == 0:
                continue
            centroid = cells.mean(axis=0)
            best = ok[np.argmin(np.hypot(*(ok - centroid).T))]
            out.append((tuple(int(v) for v in best), len(cells)))
        return out

    @abstractmethod
    def select_goal(self, labels, prob, blocked, robot_cell) -> tuple[int, int] | None:
        """Return the next goal cell, or None if exploration is finished."""


class NearestFrontier(Explorer):
    """Yamauchi 1997: closest frontier first (greedy in distance)."""

    def select_goal(self, labels, prob, blocked, robot_cell):
        cands = self.candidates(labels, blocked)
        if not cands:
            return None
        return min(cands, key=lambda c: math.dist(c[0], robot_cell))[0]


class InfoGainFrontier(Explorer):
    """Score = entropy in sensor disc (bits) - lambda * distance (cells)."""

    def __init__(self, sensor_radius_cells: int = 60, lam: float = 5.0, **kw):
        super().__init__(**kw)
        self.R = sensor_radius_cells
        self.lam = lam  # bits per cell of travel: the exploration/effort trade-off

    def select_goal(self, labels, prob, blocked, robot_cell):
        cands = self.candidates(labels, blocked)
        if not cands:
            return None
        p = np.clip(prob, 1e-6, 1 - 1e-6)
        H = -p * np.log2(p) - (1 - p) * np.log2(1 - p)  # per-cell entropy (bits)
        best, best_score = None, -math.inf
        for cell, _ in cands:
            r, c = cell
            r0, r1 = max(0, r - self.R), r + self.R + 1
            c0, c1 = max(0, c - self.R), c + self.R + 1
            yy, xx = np.mgrid[r0 : min(r1, H.shape[0]), c0 : min(c1, H.shape[1])]
            disc = (yy - r) ** 2 + (xx - c) ** 2 <= self.R**2
            ig = float(H[yy[disc], xx[disc]].sum())  # IG upper bound (no occlusion)
            score = ig - self.lam * math.dist(cell, robot_cell)
            if score > best_score:
                best, best_score = cell, score
        return best


STRATEGIES = {"nearest": NearestFrontier, "infogain": InfoGainFrontier}
