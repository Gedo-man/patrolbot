"""Integration tests on the MuJoCo backend."""

from pathlib import Path

import numpy as np

from patrolbot.sim.mujoco_backend import MujocoBackend
from patrolbot.sim.worlds import load_world

WORLD = Path(__file__).resolve().parents[1] / "worlds" / "office.yaml"


def test_unicycle_kinematics_and_lidar():
    sim = MujocoBackend(load_world(WORLD), range_noise=0.0)
    obs = sim.reset(0)
    # start (1, 6) in a corridor with walls at y = 5.15 and y = 7: beams at +-90 deg
    left = obs.ranges[np.argmin(np.abs(obs.angles - np.pi / 2))]
    right = obs.ranges[np.argmin(np.abs(obs.angles + np.pi / 2))]
    assert abs(left - 1.0) < 0.05 and abs(right - 0.85) < 0.05
    for _ in range(20):
        obs = sim.step(0.4, 0.0)
    x, y, yaw = obs.true_pose
    assert abs(y - 6.0) < 1e-3 and abs(yaw) < 1e-3  # straight line: no sideways drift
    assert 0.6 < x - 1.0 < 0.85  # ~0.4 m/s * 2 s minus servo lag


def test_reproducible_with_same_seed():
    w = load_world(WORLD)
    a, b = MujocoBackend(w), MujocoBackend(w)
    oa, ob = a.reset(7), b.reset(7)
    assert np.array_equal(oa.ranges, ob.ranges)
