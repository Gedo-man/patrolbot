"""
ROS 2 implementation of `SimBackend`: talks to ANY robot that publishes
/scan (sensor_msgs/LaserScan) and /odom (nav_msgs/Odometry) and accepts
/cmd_vel (geometry_msgs/Twist). Today that is Gazebo Harmonic via
ros2_ws/src/patrolbot_gz; tomorrow it can be the real robot with no code change.

Timing: `step(v, w)` publishes the command, then spins ROS callbacks until the
SIMULATION clock (/clock, use_sim_time) has advanced by dt. So the research
loop runs in lock-step with simulated time even if Gazebo runs slower than
real time.

Ground truth: Gazebo's DiffDrive odometry is integrated from wheel motion,
so with wheel slip it drifts. `true_pose` is therefore odometry too unless a
ground-truth pose topic is bridged; metrics are labelled accordingly.

Requires a sourced ROS 2 Jazzy environment (`source /opt/ros/jazzy/setup.bash`);
rclpy is imported lazily so the MuJoCo path never needs ROS installed.
"""

from __future__ import annotations

import math

import numpy as np

from .base import Observation


def _yaw_from_quaternion(q) -> float:
    # yaw = atan2(2(wz + xy), 1 - 2(y^2 + z^2))  (rotation about the vertical axis)
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Ros2Backend:
    def __init__(self, world=None, dt: float = 0.1, **_ignored):
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.parameter import Parameter
        from sensor_msgs.msg import LaserScan

        if not rclpy.ok():
            rclpy.init()
        self._rclpy, self._Twist = rclpy, Twist
        self.node = rclpy.create_node("patrolbot_explorer",
                                      parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.cmd_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.node.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self._dt, self.world = dt, world
        self._scan = None
        self._pose = None
        self._t0 = None

    @property
    def dt(self) -> float:
        return self._dt

    def _on_scan(self, msg):
        self._scan = msg

    def _on_odom(self, msg):
        p = msg.pose.pose
        self._pose = (p.position.x, p.position.y, _yaw_from_quaternion(p.orientation))

    def _now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _spin_until(self, cond, timeout_wall: float = 30.0):
        import time
        end = time.monotonic() + timeout_wall
        while not cond():
            self._rclpy.spin_once(self.node, timeout_sec=0.05)
            if time.monotonic() > end:
                raise TimeoutError("no data from the simulator: is Gazebo running and the bridge up?")

    def _observe(self) -> Observation:
        s = self._scan
        r = np.nan_to_num(np.asarray(s.ranges, float), posinf=s.range_max, nan=s.range_max)
        r = np.clip(r, 0.0, s.range_max)
        angles = s.angle_min + s.angle_increment * np.arange(len(r))
        # World frame offset: odometry starts at (0,0,0); shift to the world start pose.
        x0, y0, th0 = self.world.start if self.world else (0.0, 0.0, 0.0)
        ox, oy, oth = self._pose
        pose = (x0 + ox * math.cos(th0) - oy * math.sin(th0), y0 + ox * math.sin(th0) + oy * math.cos(th0), th0 + oth)
        return Observation(time=self._now() - self._t0, pose=pose, true_pose=pose, angles=angles,
                           ranges=r, max_range=float(s.range_max), collided=False)

    def reset(self, seed: int = 0) -> Observation:
        # Gazebo is reset by restarting the launch; here we just wait for first data.
        self._spin_until(lambda: self._scan is not None and self._pose is not None and self._now() > 0)
        self._t0 = self._now()
        return self._observe()

    def step(self, v: float, w: float) -> Observation:
        cmd = self._Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)
        target = self._now() + self._dt
        self._spin_until(lambda: self._now() >= target)
        return self._observe()
