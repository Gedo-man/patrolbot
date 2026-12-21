"""Unit tests: each checks one mathematical property, not just "it runs"."""

import itertools
import math

import numpy as np

from patrolbot.exploration.frontier import NearestFrontier, frontier_mask
from patrolbot.mapping.occupancy_grid import FREE, OCCUPIED, UNKNOWN, GridSpec, OccupancyGrid, bresenham
from patrolbot.planning.astar import astar, inflate


def test_bresenham_endpoints_and_connectivity():
    cells = bresenham(0, 0, 3, 7)
    assert cells[0] == (0, 0) and cells[-1] == (3, 7)
    # consecutive cells touch (8-connected): no gaps a beam could slip through
    assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in itertools.pairwise(cells))


def test_log_odds_update_matches_closed_form():
    g = OccupancyGrid(GridSpec(50, 50, 0.1))
    # beam straight ahead hitting a wall at 2.0 m, three times
    for _ in range(3):
        g.integrate_scan((0.05, 2.55, 0.0), np.array([0.0]), np.array([2.0]), max_range=5.0)
    hit_cell = g.spec.world_to_cell(2.05, 2.55)
    assert math.isclose(g.log_odds[hit_cell], 3 * 0.85, rel_tol=1e-5)  # l = 3 * l_occ
    assert g.labels()[hit_cell] == OCCUPIED
    assert g.labels()[g.spec.world_to_cell(1.0, 2.55)] == FREE
    assert g.labels()[g.spec.world_to_cell(3.0, 2.55)] == UNKNOWN  # behind the wall: no info


def test_astar_is_optimal_on_empty_grid():
    labels = np.full((20, 20), FREE, np.int8)
    path = astar(labels, np.zeros_like(labels, bool), (0, 0), (5, 10))
    cost = sum(math.dist(a, b) for a, b in itertools.pairwise(path))
    octile = 5 * math.sqrt(2) + 5  # 5 diagonal + 5 straight moves
    assert math.isclose(cost, octile, rel_tol=1e-9)


def test_astar_respects_inflated_wall():
    labels = np.full((20, 20), FREE, np.int8)
    labels[:15, 10] = OCCUPIED  # wall with a gap at the top
    blocked = inflate(labels, 1)
    path = astar(labels, blocked, (0, 0), (0, 19))
    assert path is not None and not any(blocked[c] for c in path)
    assert max(r for r, _ in path) >= 16  # had to go around through the gap


def test_frontier_definition_and_termination():
    labels = np.full((10, 10), FREE, np.int8)
    labels[:, 7:] = UNKNOWN
    assert frontier_mask(labels)[:, 6].all() and frontier_mask(labels).sum() == 10
    fully_known = np.full((10, 10), FREE, np.int8)
    assert NearestFrontier().select_goal(fully_known, None, np.zeros((10, 10), bool), (5, 5)) is None
