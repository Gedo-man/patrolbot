"""
Grid path planning: obstacle inflation + A* search.

=============================================================================
THEORY
=============================================================================
1) Configuration space. The robot is a disc of radius r. Instead of checking
   the whole disc against walls, we GROW every wall by r ("inflate") and then
   treat the robot as a point. A point path in the inflated map is a
   collision-free disc path in the real map (Lozano-Perez, 1983).

2) A* (Hart, Nilsson & Raphael, 1968). Nodes = free cells, edges = the 8
   neighbours, edge cost = step length (1 or sqrt 2 cells). A* expands the
   node with smallest
        f(n) = g(n) + h(n)
   g(n): exact cost from start to n found so far
   h(n): heuristic estimate from n to goal. We use the octile distance
        h = (dx + dy) + (sqrt2 - 2) * min(dx, dy)
   which is the exact cost on an empty 8-connected grid, so it never
   overestimates (ADMISSIBLE) -> A* returns an optimal path. With h = 0 it
   becomes Dijkstra's algorithm (what Nav2's NavFn does).

3) Unknown cells. During exploration most of the map is unknown. We let the
   planner pass through unknown cells with an extra cost (`unknown_cost`),
   i.e. optimism under uncertainty: assume unknown is free until a scan says
   otherwise, and replan when it does.

This is deterministic search: same map + same start/goal -> same path.
=============================================================================
"""

from __future__ import annotations

import heapq  # binary heap = priority queue ("open list")
import math

import numpy as np
from scipy.ndimage import binary_dilation  # morphological grow of the wall mask

from ..mapping.occupancy_grid import OCCUPIED, UNKNOWN

SQRT2 = math.sqrt(2.0)
# 8-connected moves: (d_row, d_col, cost)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)]


def inflate(labels: np.ndarray, radius_cells: int) -> np.ndarray:
    """Boolean mask of cells the robot CENTRE must avoid.

    binary_dilation with a disc structuring element = Minkowski sum of walls
    and the robot footprint.
    """
    r = radius_cells
    yy, xx = np.mgrid[-r : r + 1, -r : r + 1]
    disc = xx**2 + yy**2 <= r**2
    return binary_dilation(labels == OCCUPIED, structure=disc)


def astar(
    labels: np.ndarray,  # UNKNOWN/FREE/OCCUPIED map
    blocked: np.ndarray,  # inflated obstacle mask from `inflate`
    start: tuple[int, int],
    goal: tuple[int, int],
    unknown_cost: float = 2.0,  # multiplier on edges entering unknown cells
) -> list[tuple[int, int]] | None:
    """Return the list of (row, col) cells from start to goal, or None."""
    h, w = labels.shape
    if not (0 <= goal[0] < h and 0 <= goal[1] < w) or blocked[goal]:
        return None  # goal is outside or inside an obstacle

    def heuristic(r, c):  # octile distance, admissible
        dr, dc = abs(r - goal[0]), abs(c - goal[1])
        return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)

    g = {start: 0.0}  # best known cost-to-come
    parent = {start: None}  # back-pointers to rebuild the path
    open_heap = [(heuristic(*start), 0.0, start)]  # (f, g, node)
    closed = set()  # nodes already expanded with optimal g

    while open_heap:
        _, g_cur, cur = heapq.heappop(open_heap)  # node with smallest f
        if cur in closed:
            continue  # a stale duplicate entry; skip
        if cur == goal:  # goal popped -> its g is optimal
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]  # reverse: start -> goal
        closed.add(cur)
        r, c = cur
        for dr, dc, cost in MOVES:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w) or blocked[nr, nc]:
                continue
            if dr and dc and (blocked[r, nc] or blocked[nr, c]):
                continue  # no diagonal corner-cutting through a wall
            step = cost * (unknown_cost if labels[nr, nc] == UNKNOWN else 1.0)
            ng = g_cur + step
            if ng < g.get((nr, nc), math.inf):  # found a cheaper way
                g[(nr, nc)] = ng
                parent[(nr, nc)] = cur
                heapq.heappush(open_heap, (ng + heuristic(nr, nc), ng, (nr, nc)))
    return None  # open list empty: goal unreachable
