# PatrolBot: a modular testbed for belief-based robot exploration

A differential-drive robot with a 2-D lidar explores an unknown building. It
maintains a **probabilistic map** (its belief), decides **where to look next**,
**plans** a collision-free path and **follows** it, and logs how fast it
reduces its uncertainty. Every stage is one small, commented Python module
behind a fixed interface, so a stage can be swapped (new explorer, SLAM, a
learned policy) or the simulator can be swapped (MuJoCo, Gazebo Harmonic via
ROS 2, Isaac Sim, a real robot) without touching the rest.

![belief map after exploring the office world](docs/assets/office_map.png)

## Pipeline

```
 SimBackend ──Observation──▶ OccupancyGrid ──labels/prob──▶ Explorer ──goal──▶ A* ──path──▶ PurePursuit ──(v,w)──┐
 (MuJoCo | ROS 2/Gazebo | Isaac)   (log-odds Bayes filter)    (frontier / info-gain)                                │
      ▲─────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

| Module | File | Method | Reference |
|---|---|---|---|
| Simulator interface | `src/patrolbot/sim/base.py` | `reset / step(v, w) / dt` | — |
| MuJoCo backend | `src/patrolbot/sim/mujoco_backend.py` | kinematic unicycle, `mj_ray` lidar | Todorov et al., IROS 2012 |
| ROS 2 backend | `src/patrolbot/sim/ros2_backend.py` | `/scan`, `/odom` → `/cmd_vel`, sim-time lock-step | — |
| Mapping | `src/patrolbot/mapping/occupancy_grid.py` | log-odds occupancy grid, known poses | Thrun, Burgard & Fox, *Probabilistic Robotics*, 2005, ch. 9 |
| Planning | `src/patrolbot/planning/astar.py` | C-space inflation + A* (octile heuristic) | Hart, Nilsson & Raphael, 1968 |
| Control | `src/patrolbot/control/pure_pursuit.py` | pure pursuit | Coulter, CMU-RI-TR-92-01, 1992 |
| Exploration | `src/patrolbot/exploration/frontier.py` | nearest frontier; entropy-in-disc minus distance | Yamauchi, CIRA 1997; Bourgault et al., IROS 2002 |
| Metrics | `src/patrolbot/metrics/recorder.py` | coverage of reachable free space vs time and distance | — |

## Install

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt && pip install -e ".[dev]"
make test        # 7 unit tests (math properties, not just smoke tests)
make demo        # one run in the office world -> runs/office_nearest/seed_0/
make bench       # all configs x seeds, then the table below + runs/coverage.png
make view        # look at the robot in the MuJoCo viewer
```

### Gazebo Harmonic + ROS 2 Jazzy (optional, Ubuntu 24.04)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz      # Jazzy pairs with Gazebo Harmonic
source /opt/ros/jazzy/setup.bash
pip install -e .                                         # research code into the ROS Python
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch patrolbot_gz sim.launch.py world:=office explore:=true config:=$PWD/../configs/office_nearest.yaml
```
The Gazebo robot has real wheels, a passive caster and the gz DiffDrive system;
the worlds are generated from the same map files (`python scripts/pgm_to_sdf.py`).
**Status: written to the Jazzy/Harmonic APIs but not yet run end-to-end.**

## Worlds

`worlds/*.pgm + *.yaml` use the ROS `map_server` format (black = wall), so any
2-D map from SLAM Toolbox, a dataset or a floor plan drops in. Bundled:
`office` (20 × 12 m, 8 rooms), `maze` (12 × 12 m), `loop` (16 × 10 m).
Regenerate with `make worlds`.

## Results (MuJoCo, perfect odometry, 3 seeds, mean ± std)

| config | seeds | final coverage | time to 95% (s) | distance to 95% (m) | collision steps | failed goals |
|---|---|---|---|---|---|---|
| loop_infogain | 3 | 0.963 ± 0.002 | 108.5 ± 64.9 | 34.2 ± 20.1 | 0.7 ± 0.9 | 4.7 ± 5.9 |
| loop_nearest | 3 | 0.965 ± 0.000 | 75.0 ± 12.2 | 24.7 ± 2.9 | 0.0 ± 0.0 | 1.0 ± 0.8 |
| maze_infogain | 3 | 0.962 ± 0.000 | 82.7 ± 0.7 | 28.0 ± 0.2 | 0.0 ± 0.0 | 1.3 ± 0.5 |
| maze_nearest | 3 | 0.864 ± 0.137 | 106.3 ± 1.7 (2/3) | 30.9 ± 0.0 (2/3) | 0.0 ± 0.0 | 1.0 ± 0.8 |
| office_infogain | 3 | 0.954 ± 0.001 | 256.1 ± 24.4 | 73.6 ± 9.2 | 84.0 ± 46.8 | 16.0 ± 2.9 |
| office_nearest | 3 | 0.957 ± 0.001 | 217.7 ± 20.0 | 55.9 ± 6.9 | 32.7 ± 3.7 | 11.7 ± 0.9 |

![coverage vs distance](docs/assets/coverage.png)

What these numbers do and do not say:
- With 3 seeds, most differences are within noise. The info-gain explorer is
  better in the maze and worse in the office; that is not evidence either way yet.
- `maze_nearest` seed 0 stopped at 67 %: frontiers were blacklisted after
  timeouts, so the robot wrongly concluded it was done. Termination is only as
  good as the blacklist rule; fixing it is open issue #1.
- "Collision steps" are 0.1 s steps with wall contact, mostly corner-cutting in
  the office doorways. The planner does not yet penalise paths near walls.
- Poses come from odometry with no noise. With `odom_noise > 0` the map smears;
  that is where SLAM is needed.

## Extending

- **New explorer:** subclass `Explorer` in `exploration/frontier.py`, implement `select_goal`, register it in `STRATEGIES`, write a config.
- **New simulator or real robot:** implement `reset`, `step`, `dt` (see `sim/base.py`), add it to `make_backend` in `runner.py`.
- **New world:** drop `name.pgm` + `name.yaml` into `worlds/`.

## Roadmap

1. Exact expected information gain with ray casting (occlusion-aware), not the disc upper bound.
2. Pose uncertainty: odometry noise + a particle filter or graph SLAM module.
3. Resource-bounded exploration: battery/time budget as a regulated variable.
4. Persistent patrol: revisit schedule driven by how uncertainty grows over time.
5. Hardware: the same `ros2` backend on a real differential-drive base.

## Citation

See `CITATION.cff`. Licensed under Apache-2.0.
