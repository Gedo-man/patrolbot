"""
The interface between the MuJoCo simulator and the mapping/planning code.

Mapping, planning, exploration and metrics only see `Observation` and call
`step(v, w)`; the simulator in `mujoco_backend.py` provides both.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol  # Protocol = interface checked by type checkers, no inheritance needed

import numpy as np


@dataclass
class Observation:
    """What the robot senses at one time step.

    time       : simulated seconds since reset
    pose       : (x, y, yaw) estimate in metres / radians, world frame.
                 Today this is odometry (+ optional noise); a SLAM module
                 would replace it with its own estimate.
    true_pose  : ground truth, used ONLY for metrics, never by the brain.
    angles     : lidar beam angles relative to heading, shape (N,)
    ranges     : measured distance for each beam in metres, shape (N,)
    max_range  : lidar limit; ranges == max_range mean "nothing hit"
    collided   : True if the body touched a wall this step
    """

    time: float
    pose: tuple[float, float, float]
    true_pose: tuple[float, float, float]
    angles: np.ndarray
    ranges: np.ndarray
    max_range: float
    collided: bool


class SimBackend(Protocol):
    """The three methods the rest of the code calls on the simulator."""

    def reset(self, seed: int) -> Observation:
        """Put the robot at its start pose; seed makes noise reproducible."""
        ...

    def step(self, v: float, w: float) -> Observation:
        """Command forward speed v (m/s) and turn rate w (rad/s) for one control period."""
        ...

    @property
    def dt(self) -> float:
        """Control period in seconds (time advanced by one `step`)."""
        ...
