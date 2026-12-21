# PatrolBot

A simulated robot with a 2-D lidar explores a building it has no map of. It
builds a probabilistic map, chooses where to go next, plans a path with A* and
follows it with pure pursuit. It logs coverage, distance, map entropy and wall
contact. It runs in MuJoCo only; there is no physical robot. The motion is a
kinematic unicycle: wheels, motors and slip are not modelled.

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
make test        # 7 tests
make demo        # one run in the office world -> runs/office_nearest/seed_0/
make bench       # all configs x seeds, then the table below + runs/coverage.png
make view        # look at the robot in the MuJoCo viewer
```

## Worlds

`worlds/*.pgm + *.yaml` use the ROS `map_server` format (black = wall), so other
2-D maps in that format can be added. Bundled:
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
MuJoCo 3.17 matched the maze results and came very close on the loop. In the office, coverage
was similar but time, distance and collision steps were not. Collision steps per seed:

| config | MuJoCo 3.17 | MuJoCo 3.11 |
|---|---|---|
| office_nearest | 15, 16, 586 | 37, 73, 125 |
| office_infogain | 23, 33, 282 | 39, 4, 169 |

Only the MuJoCo version differs between those two columns; repeating a run with
the same version gives the same result. With 3.11, `office_infogain` seed 2 ended
at 94.5 % and never reached 95 %. The version used for the first table was not
recorded. The re-runs are in `docs/results/repeat_runs.json`.

![coverage vs distance](docs/assets/coverage.png)

Notes:
- With 3 seeds, most differences are within noise. The info-gain explorer is
  better in the maze and worse in the office; that is not evidence either way yet.
- `maze_nearest` seed 0 stopped at 67 %: one path search failed, the robot
  blacklisted the area around that goal, and it was the last opening it could use.
  It wrongly concluded it was done. This is not fixed yet.
- "Failed goals" misses a failure on the very last step, because the log is
  written before the goal is chosen. That run shows 0 but had 1.
- "Collision steps" are 0.1 s steps with wall contact, nearly all in the
  office. The planner does not penalise paths near walls, which is the likely
  cause; it has not been confirmed.
- The robot is given its exact pose. There is no SLAM. `odom_noise` adds pose
  error, but no results with it have been measured.

## Extending

- **New explorer:** subclass `Explorer` in `exploration/frontier.py`, implement `select_goal`, register it in `STRATEGIES`, write a config.
- **New world:** drop `name.pgm` + `name.yaml` into `worlds/`.

## Not built

1. Information gain that accounts for walls blocking the view. The current version counts all uncertain cells within lidar range.
2. Estimating the pose from sensors (SLAM).
3. A battery or time budget.
4. Repeated patrols. Despite the name, the robot only explores once.

## Citation

See `CITATION.cff`. Licensed under Apache-2.0.
