"""
Path following with Pure Pursuit (Coulter, CMU-RI-TR-92-01, 1992).

=============================================================================
THEORY
=============================================================================
Pick a "lookahead" point P on the path at distance L ahead of the robot.
Find the circular arc that starts at the robot, tangent to its heading, and
passes through P. In the robot frame P = (px, py); simple geometry gives the
arc curvature
        kappa = 2 * py / L^2                                            (3)
(py is the sideways offset of P; a point straight ahead gives kappa = 0).
A unicycle driving at speed v along curvature kappa needs turn rate
        w = v * kappa.
Large L -> smooth but cuts corners; small L -> accurate but oscillates.
If P is behind us (|heading error| large) we first rotate in place.
Nav2's Regulated Pure Pursuit is this plus speed limits near obstacles.
=============================================================================
"""

from __future__ import annotations

import math

import numpy as np


class PurePursuit:
    def __init__(self, lookahead: float = 0.5, v_max: float = 0.4, w_max: float = 1.5,
                 goal_tolerance: float = 0.25):
        self.L = lookahead  # metres
        self.v_max = v_max  # m/s
        self.w_max = w_max  # rad/s
        self.tol = goal_tolerance  # metres: "arrived" radius
        self.path: np.ndarray | None = None  # (K, 2) waypoints in metres

    def set_path(self, path_xy: np.ndarray) -> None:
        self.path = np.asarray(path_xy, dtype=float)

    def done(self, pose) -> bool:
        if self.path is None:
            return True
        return math.hypot(self.path[-1, 0] - pose[0], self.path[-1, 1] - pose[1]) < self.tol

    def command(self, pose) -> tuple[float, float]:
        """Return (v, w) for the current pose."""
        if self.done(pose):
            return 0.0, 0.0
        x, y, yaw = pose
        d = np.hypot(self.path[:, 0] - x, self.path[:, 1] - y)
        i_near = int(np.argmin(d))  # closest waypoint
        self.path = self.path[i_near:]  # drop what is behind us
        d = d[i_near:]
        ahead = np.nonzero(d >= self.L)[0]  # first waypoint at least L away
        px, py = self.path[ahead[0]] if len(ahead) else self.path[-1]
        # Transform the lookahead point into the robot frame (rotate by -yaw).
        dx, dy = px - x, py - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        heading_err = math.atan2(ly, lx)
        if abs(heading_err) > math.pi / 3:  # target well off to the side/behind
            return 0.0, math.copysign(self.w_max * 0.6, heading_err)  # rotate in place
        dist = max(math.hypot(lx, ly), 1e-6)
        kappa = 2.0 * ly / dist**2  # equation (3)
        v = self.v_max * max(0.3, 1.0 - abs(heading_err))  # slow down in turns
        w = float(np.clip(v * kappa, -self.w_max, self.w_max))
        return v, w
