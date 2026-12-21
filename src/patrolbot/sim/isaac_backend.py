"""
Placeholder for an NVIDIA Isaac Sim backend (not implemented yet).

To add it, implement the three members of `SimBackend` (reset, step, dt):
  - load the same world (convert worlds/*.pgm to USD walls, like scripts/pgm_to_sdf.py does for SDF),
  - drive the robot with Isaac's DifferentialController from (v, w),
  - read a RTX/PhysX lidar into `Observation.ranges`.
The simplest route is Isaac Sim's ROS 2 bridge: publish /scan, /odom and
subscribe /cmd_vel, and then `Ros2Backend` works unchanged.
"""


class IsaacBackend:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("Isaac Sim backend not built yet; use its ROS 2 bridge with backend: ros2")
