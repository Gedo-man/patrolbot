"""
Bayesian occupancy-grid mapping with known poses.

=============================================================================
THEORY (read this first)
=============================================================================
We split the floor into square cells of side `resolution` metres. Each cell
i is either occupied (m_i = 1) or free (m_i = 0). We never know m_i for sure,
so we keep a BELIEF: the probability p_i = P(m_i = 1 | z_{1:t}, x_{1:t}),
where z_{1:t} are all lidar scans so far and x_{1:t} the robot poses.

Assumption A1 (cell independence): P(m | z, x) = prod_i P(m_i | z, x).
    False in reality (walls are continuous) but makes the problem tractable.
Assumption A2 (static world): cells do not change while we map.
Assumption A3 (known poses): x_t is given (here: from the simulator's
    odometry). Full SLAM would estimate x_t too; that is a later module.

Under A1-A3, Bayes' rule for one cell gives a recursive update. Working in
LOG-ODDS  l = log(p / (1 - p))  turns the product into a SUM:

    l_t = l_{t-1} + log[ P(m=1 | z_t) / P(m=0 | z_t) ] - l_0          (1)

(Thrun, Burgard & Fox, "Probabilistic Robotics", 2005, Sec. 9.2.)
The middle term is the INVERSE SENSOR MODEL: given this one beam, how much
more likely is the cell occupied than free? We use the standard constant
choice:
    - cells the beam passed THROUGH  -> evidence "free"     (l_free < 0)
    - the cell where the beam HIT    -> evidence "occupied" (l_occ  > 0)
    - cells beyond the hit           -> no information (left unchanged)
l_0 = 0 means prior p = 0.5 ("unknown").

Why log-odds? Addition is cheap, numerically stable, and order-independent.
We clamp l to [l_min, l_max] so the map can still change if it was wrong.

Numerical example: l_occ = 0.85 -> one hit makes p = 1/(1+e^-0.85) = 0.70;
three hits make l = 2.55 -> p = 0.93.
=============================================================================
"""

from __future__ import annotations  # lets us write type hints like "GridSpec | None"

from dataclasses import dataclass  # dataclass = a class that mainly stores fields

import numpy as np  # NumPy: fast arrays; the whole map is one 2-D array

# Cell labels used by every other module (planner, explorer, metrics).
# They match the ROS nav_msgs/OccupancyGrid convention so maps stay portable.
UNKNOWN = -1  # never observed (or evidence cancelled out)
FREE = 0  # confidently empty
OCCUPIED = 100  # confidently a wall


@dataclass(frozen=True)  # frozen -> immutable, safe to share between modules
class GridSpec:
    """Geometry of the grid: how cell indices map to metres.

    width, height : number of cells along x (columns) and y (rows)
    resolution    : cell side length in metres
    origin_x/y    : world coordinates (m) of the lower-left corner of cell (0, 0)
    """

    width: int
    height: int
    resolution: float
    origin_x: float = 0.0
    origin_y: float = 0.0

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        """Metres -> (row, col). floor() so a point belongs to exactly one cell."""
        col = int(np.floor((x - self.origin_x) / self.resolution))
        row = int(np.floor((y - self.origin_y) / self.resolution))
        return row, col

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        """(row, col) -> metres of the cell CENTRE (hence the +0.5)."""
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        """True if the cell index lies inside the array."""
        return 0 <= row < self.height and 0 <= col < self.width


def bresenham(r0: int, c0: int, r1: int, c1: int) -> list[tuple[int, int]]:
    """All grid cells on the straight segment (r0,c0) -> (r1,c1), inclusive.

    Bresenham's line algorithm (1965) uses integers only: it tracks an error
    term `err` = how far the true line is from the current cell and steps in
    the direction that keeps |err| smallest. Cost: O(max(|dr|, |dc|)).
    """
    cells = []  # output list, in order from start to end
    dr, dc = abs(r1 - r0), abs(c1 - c0)  # absolute extent along each axis
    sr = 1 if r1 > r0 else -1  # step direction in rows
    sc = 1 if c1 > c0 else -1  # step direction in cols
    err = dc - dr  # initial error (the classic formulation)
    r, c = r0, c0
    while True:
        cells.append((r, c))
        if r == r1 and c == c1:  # reached the end cell
            break
        e2 = 2 * err  # doubled to avoid fractions
        if e2 > -dr:  # error says: step in columns
            err -= dr
            c += sc
        if e2 < dc:  # error says: step in rows
            err += dc
            r += sr
    return cells


class OccupancyGrid:
    """Log-odds occupancy grid. The ONLY state is `self.log_odds` (H x W floats)."""

    def __init__(
        self,
        spec: GridSpec,
        l_occ: float = 0.85,  # evidence added by a hit   (p=0.70 per hit)
        l_free: float = -0.4,  # evidence added by a pass  (p=0.40 per pass)
        l_min: float = -4.0,  # clamp: p never below 0.018
        l_max: float = 4.0,  # clamp: p never above 0.982
        occ_threshold: float = 0.65,  # p above this -> OCCUPIED label
        free_threshold: float = 0.35,  # p below this -> FREE label
    ):
        self.spec = spec
        self.l_occ, self.l_free = l_occ, l_free
        self.l_min, self.l_max = l_min, l_max
        # Convert probability thresholds to log-odds once, so labelling is a compare.
        self._occ_l = np.log(occ_threshold / (1 - occ_threshold))
        self._free_l = np.log(free_threshold / (1 - free_threshold))
        # All zeros = all cells at p = 0.5 = maximum uncertainty (the prior l_0).
        self.log_odds = np.zeros((spec.height, spec.width), dtype=np.float32)

    # ------------------------------------------------------------------ update
    def integrate_scan(
        self,
        pose: tuple[float, float, float],  # robot (x, y, yaw) in metres/radians
        angles: np.ndarray,  # beam angles relative to robot heading, shape (N,)
        ranges: np.ndarray,  # measured distance per beam (m), shape (N,)
        max_range: float,  # sensor limit; a reading >= this means "no hit"
    ) -> None:
        """Apply equation (1) for every beam of one lidar scan."""
        x, y, yaw = pose
        r0, c0 = self.spec.world_to_cell(x, y)  # cell the sensor sits in
        for a, d in zip(angles, ranges):  # one beam at a time
            hit = d < max_range  # did the beam actually hit something?
            d = min(d, max_range)  # a miss still tells us "free up to max range"
            # Endpoint of the beam in world frame: rotate by robot yaw + beam angle.
            ex = x + d * np.cos(yaw + a)
            ey = y + d * np.sin(yaw + a)
            r1, c1 = self.spec.world_to_cell(ex, ey)
            ray = bresenham(r0, c0, r1, c1)  # cells the beam crossed
            # All cells except the last one were seen empty -> add free evidence.
            for r, c in ray[:-1]:
                if self.spec.in_bounds(r, c):
                    self.log_odds[r, c] += self.l_free
            # Last cell: occupied evidence if it was a real hit, else free.
            r, c = ray[-1]
            if self.spec.in_bounds(r, c):
                self.log_odds[r, c] += self.l_occ if hit else self.l_free
        # Clamp so no cell becomes "certain forever" (keeps the map revisable).
        np.clip(self.log_odds, self.l_min, self.l_max, out=self.log_odds)

    # ----------------------------------------------------------------- queries
    def probabilities(self) -> np.ndarray:
        """Inverse of log-odds: p = 1 / (1 + exp(-l)) (the logistic function)."""
        return 1.0 / (1.0 + np.exp(-self.log_odds))

    def labels(self) -> np.ndarray:
        """Discretise the belief into UNKNOWN / FREE / OCCUPIED (int8 array)."""
        out = np.full(self.log_odds.shape, UNKNOWN, dtype=np.int8)
        out[self.log_odds <= self._free_l] = FREE
        out[self.log_odds >= self._occ_l] = OCCUPIED
        return out

    def entropy(self) -> float:
        """Total Shannon entropy of the map in bits: H = sum_i h(p_i),
        h(p) = -p log2 p - (1-p) log2(1-p). Max 1 bit/cell at p = 0.5.
        This is the quantity an information-gain explorer tries to reduce."""
        p = np.clip(self.probabilities(), 1e-9, 1 - 1e-9)  # avoid log(0)
        return float(np.sum(-p * np.log2(p) - (1 - p) * np.log2(1 - p)))
