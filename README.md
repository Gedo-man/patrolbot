# PatrolBot: a modular testbed for belief-based robot exploration

A differential-drive robot with a 2-D lidar explores an unknown building. It
maintains a **probabilistic map** (its belief), decides **where to look next**,
**plans** a collision-free path and **follows** it, and logs how fast it
reduces its uncertainty. Everything runs in simulation in MuJoCo, and every
stage is one small, commented Python module.

Project website: https://ak-kalashnikov.github.io/patrolbot/

![belief map after exploring the office world](docs/assets/office_map.png)

## Pipeline

```
 SimBackend ──Observation──▶ OccupancyGrid ──labels/prob──▶ Explorer ──goal──▶ A* ──path──▶ PurePursuit ──(v,w)──┐
  (MuJoCo)                         (log-odds Bayes filter)    (frontier / info-gain)                                │
      ▲─────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

| Module | File | Method | Reference |
|---|---|---|---|
| Simulator interface | `src/patrolbot/sim/base.py` | `reset / step(v, w) / dt` | — |
| MuJoCo backend | `src/patrolbot/sim/mujoco_backend.py` | kinematic unicycle, `mj_ray` lidar | Todorov et al., IROS 2012 |
| Mapping | `src/patrolbot/mapping/occupancy_grid.py` | log-odds occupancy grid, known poses | Thrun, Burgard & Fox, *Probabilistic Robotics*, 2005, ch. 9 |
| Planning | `src/patrolbot/planning/astar.py` | C-space inflation + A* (octile heuristic) | Hart, Nilsson & Raphael, 1968 |
| Control | `src/patrolbot/control/pure_pursuit.py` | pure pursuit | Coulter, CMU-RI-TR-92-01, 1992 |
| Exploration | `src/patrolbot/exploration/frontier.py` | nearest frontier; entropy-in-disc minus distance | Yamauchi, CIRA 1997; Bourgault et al., IROS 2002 |
| Metrics | `src/patrolbot/metrics/recorder.py` | coverage of reachable free space vs time and distance | — |

## Install

```bash
python3 -m venv .venv && source .venv/bin/activate   # Python 3.10 or newer
pip install --upgrade pip
pip install -e ".[dev]"
make test        # 7 unit tests (math properties, not just smoke tests)
make demo        # one run in the office world -> runs/office_nearest/seed_0/
make bench       # all configs x seeds, then the table below + runs/coverage.png
make view        # look at the robot in the MuJoCo viewer
```

## Worlds

`worlds/*.pgm + *.yaml` use the ROS `map_server` format (black = wall), so any
2-D map from a dataset or a floor plan drops in. Bundled:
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

These numbers come from one machine (Python 3.13). A re-run with Python 3.10 and
MuJoCo 3.17 matched the maze results and came very close on the loop. The office results differed: `office_nearest` had 15, 16 and
586 collision steps over its three seeds. They will be re-measured.

![coverage vs distance](docs/assets/coverage.png)

What these numbers do and do not say:
- With 3 seeds, most differences are within noise. The info-gain explorer is
  better in the maze and worse in the office; that is not evidence either way yet.
- `maze_nearest` seed 0 stopped at 67 %: one path search failed, the robot
  blacklisted the area around that goal, and it was the last opening it could use.
  It wrongly concluded it was done. Fixing this is the next piece of work.
- "Failed goals" misses a failure on the very last step, because the log is
  written before the goal is chosen. That run shows 0 but had 1.
- "Collision steps" are 0.1 s steps with wall contact, nearly all in the
  office. The planner does not penalise paths near walls, which is the likely
  cause; it has not been confirmed.
- Poses come from odometry with no noise. With `odom_noise > 0` the map smears;
  that is where SLAM is needed.

## Extending

- **New explorer:** subclass `Explorer` in `exploration/frontier.py`, implement `select_goal`, register it in `STRATEGIES`, write a config.
- **New world:** drop `name.pgm` + `name.yaml` into `worlds/`.

## Roadmap

1. Exact expected information gain with ray casting (occlusion-aware), not the disc upper bound.
2. Pose uncertainty: odometry noise + a particle filter or graph SLAM module.
3. Resource-bounded exploration: battery/time budget as a regulated variable.
4. Persistent patrol: revisit schedule driven by how uncertainty grows over time.

## Citation

See `CITATION.cff`. Licensed under Apache-2.0.
