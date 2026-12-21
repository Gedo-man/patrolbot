"""
MuJoCo implementation of `SimBackend`.

Pipeline for one `step(v, w)` call:
    1. unicycle command (v, w)  ->  world-frame velocities
           xdot = v cos(yaw),  ydot = v sin(yaw),  yawdot = w        (2)
       Equation (2) IS the differential-drive constraint: the robot can only
       move along its heading (no sideways motion).
    2. send them to the three velocity servos, run physics for dt seconds
    3. cast N lidar rays with mujoco.mj_ray against the wall geoms
    4. add Gaussian noise (seeded -> reproducible) and return an Observation
"""

from __future__ import annotations

from pathlib import Path

import mujoco  # official DeepMind Python bindings
import numpy as np

from .base import Observation
from .worlds import World, wall_boxes

REPO_ROOT = Path(__file__).resolve().parents[3]  # .../src/patrolbot/sim -> repo root
ROBOT_XML = REPO_ROOT / "robots" / "patrolbot.xml"


class MujocoBackend:
    def __init__(
        self,
        world: World,
        dt: float = 0.1,  # control period: brain runs at 10 Hz
        n_beams: int = 180,  # lidar beams over 360 degrees (2 deg spacing)
        max_range: float = 8.0,  # lidar limit in metres
        range_noise: float = 0.01,  # std-dev of range noise (m)
        odom_noise: float = 0.0,  # std-dev of pose noise per step (0 = perfect odometry)
    ):
        self.world = world
        self._dt = dt
        self.max_range = max_range
        self.range_noise = range_noise
        self.odom_noise = odom_noise
        # Beam angles relative to heading: [-pi, pi), evenly spaced.
        self.angles = np.linspace(-np.pi, np.pi, n_beams, endpoint=False)

        # Build one MJCF: robot file + one box geom per merged wall rectangle.
        xml = ROBOT_XML.read_text()
        geoms = "".join(
            f'<geom type="box" group="1" pos="{cx:.4f} {cy:.4f} 0.25" '
            f'size="{hx:.4f} {hy:.4f} 0.25" rgba="0.3 0.3 0.3 1"/>'
            for cx, cy, hx, hy in wall_boxes(world)
        )
        xml = xml.replace("</worldbody>", geoms + "</worldbody>", 1)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)

        self._substeps = max(1, round(dt / self.model.opt.timestep))  # physics steps per control step
        self._base = self.model.body("base").id
        self._lidar = self.model.site("lidar").id
        self._chassis = self.model.geom("chassis").id
        # geomgroup mask for mj_ray: only group 1 (walls) is visible to the lidar.
        self._groups = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
        self._rng = np.random.default_rng(0)
        self._odom = np.zeros(3)

    @property
    def dt(self) -> float:
        return self._dt

    # --------------------------------------------------------------- helpers
    def _true_pose(self) -> tuple[float, float, float]:
        q = self.data.qpos  # qpos = [x, y, yaw] because of our three joints
        return float(q[0]), float(q[1]), float(q[2])

    def _scan(self) -> np.ndarray:
        """Cast every beam from the lidar site; return distances (m)."""
        origin = self.data.site_xpos[self._lidar].copy()
        yaw = self.data.qpos[2]
        out = np.full(len(self.angles), self.max_range)
        geomid = np.zeros(1, dtype=np.int32)  # mj_ray writes the hit geom id here
        for i, a in enumerate(self.angles):
            direction = np.array([np.cos(yaw + a), np.sin(yaw + a), 0.0])
            # mj_ray returns distance to the first geom hit, or -1 if none.
            d = mujoco.mj_ray(self.model, self.data, origin, direction, self._groups, 1, self._base, geomid)
            if 0 <= d < self.max_range:
                out[i] = d
        noisy = out + self._rng.normal(0.0, self.range_noise, out.shape)
        noisy = np.clip(noisy, 0.0, self.max_range - 1e-3)  # a noisy HIT must stay a hit
        noisy[out >= self.max_range] = self.max_range  # a MISS stays exactly max_range
        return noisy

    def _collided(self) -> bool:
        """Any active contact involving the chassis = a collision."""
        for k in range(self.data.ncon):
            c = self.data.contact[k]
            if self._chassis in (c.geom1, c.geom2):
                return True
        return False

    def _observe(self) -> Observation:
        true = self._true_pose()
        return Observation(
            time=float(self.data.time),
            pose=tuple(float(v) for v in self._odom),
            true_pose=true,
            angles=self.angles,
            ranges=self._scan(),
            max_range=self.max_range,
            collided=self._collided(),
        )

    # ------------------------------------------------------------- interface
    def reset(self, seed: int = 0) -> Observation:
        self._rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:3] = self.world.start
        mujoco.mj_forward(self.model, self.data)  # recompute positions after editing qpos
        self._odom = np.array(self.world.start, dtype=float)
        return self._observe()

    def step(self, v: float, w: float) -> Observation:
        before = np.array(self._true_pose())
        yaw = self.data.qpos[2]
        self.data.ctrl[:] = [v * np.cos(yaw), v * np.sin(yaw), w]  # equation (2)
        for _ in range(self._substeps):
            # Re-apply (2) each physics step so the heading used is current.
            yaw = self.data.qpos[2]
            self.data.ctrl[0] = v * np.cos(yaw)
            self.data.ctrl[1] = v * np.sin(yaw)
            mujoco.mj_step(self.model, self.data)
        # Odometry = true motion + optional drift noise (models wheel encoders).
        delta = np.array(self._true_pose()) - before
        self._odom += delta + self._rng.normal(0.0, self.odom_noise, 3)
        return self._observe()
