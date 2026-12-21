"""
The agent loop: SENSE -> UPDATE BELIEF -> DECIDE -> PLAN -> ACT, repeated.

    +--------------+  Observation   +-----------------+ labels/prob +-------------+
    |  SimBackend  | -------------> | OccupancyGrid   | ----------> |  Explorer   |
    | (MuJoCo)     |                | (belief, eq. 1) |             | (goal cell) |
    +--------------+                +-----------------+             +------+------+
           ^                                                               | goal
           |  (v, w)        +--------------+   path (metres)  +-----------v-+
           +--------------- | PurePursuit  | <--------------- |   A* plan   |
                            +--------------+                  +-------------+

Run:  python -m patrolbot.runner --config configs/office_nearest.yaml
Every run writes runs/<name>/seed_<k>/{timeseries.csv, summary.json, map.png}.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
import yaml

from .control.pure_pursuit import PurePursuit
from .exploration.frontier import STRATEGIES
from .mapping.occupancy_grid import OCCUPIED, GridSpec, OccupancyGrid
from .metrics.recorder import Recorder, reachable_free
from .planning.astar import astar, inflate
from .sim.mujoco_backend import MujocoBackend
from .sim.worlds import load_world

REPO = Path(__file__).resolve().parents[2]


def downsample_walls(walls: np.ndarray, k: int) -> np.ndarray:
    """Max-pool by factor k: a coarse cell is wall if any fine cell is."""
    h, w = walls.shape[0] // k * k, walls.shape[1] // k * k
    return walls[:h, :w].reshape(h // k, k, w // k, k).any(axis=(1, 3))


def make_backend(cfg: dict, world):
    """Pick the simulator from the config's `backend` key. Research code below never knows which."""
    name = cfg.get("backend", "mujoco")
    if name == "mujoco":
        return MujocoBackend(world, **cfg.get("sim", {}))
    if name == "ros2":  # Gazebo Harmonic, Isaac Sim's ROS bridge, or a real robot
        from .sim.ros2_backend import Ros2Backend
        return Ros2Backend(world, dt=cfg.get("sim", {}).get("dt", 0.1))
    if name == "isaac":
        from .sim.isaac_backend import IsaacBackend
        return IsaacBackend(world)
    raise ValueError(f"unknown backend {name!r}")


def run_episode(cfg: dict, seed: int, out_dir: Path, verbose: bool = True) -> dict:
    world = load_world(REPO / cfg["world"])
    sim = make_backend(cfg, world)
    obs = sim.reset(seed)

    # ---------------------------------------------------------------- belief
    res = cfg["map"]["resolution"]
    k = round(res / world.resolution)  # world pixels per map cell
    truth_walls = downsample_walls(world.walls, k)
    spec = GridSpec(truth_walls.shape[1], truth_walls.shape[0], res, *world.origin)
    grid = OccupancyGrid(spec)

    radius_cells = math.ceil(cfg["robot_radius"] / res)
    rec = Recorder(out_dir, reachable_free(truth_walls, spec.world_to_cell(*world.start[:2]), radius_cells), spec)

    explorer = STRATEGIES[cfg["explorer"]["name"]](**cfg["explorer"].get("params", {}))
    ctrl = PurePursuit(**cfg.get("controller", {}))

    goal, goal_steps, steps = None, 0, 0
    max_steps = int(cfg["max_time_s"] / sim.dt)
    for steps in range(max_steps):
        # 1. SENSE + 2. UPDATE BELIEF
        grid.integrate_scan(obs.pose, obs.angles, obs.ranges, obs.max_range)
        labels = grid.labels()
        # Map entropy is costly, so recompute it once per second and reuse it in between.
        if steps % 10 == 0:
            entropy = grid.entropy()
        rec.log(obs.time, obs.true_pose, labels, entropy, obs.collided)

        robot_cell = spec.world_to_cell(*obs.pose[:2])
        if not spec.in_bounds(*robot_cell):  # safety net: robot left the map
            raise RuntimeError(f"robot left the map at {obs.true_pose}")
        blocked = inflate(labels, radius_cells)
        # The robot can sit inside the inflated band (e.g. in a doorway); then
        # every neighbour looks blocked and A* fails. Standard fix: clear the
        # inflation inside the robot's own footprint (but never real walls).
        r0, c0 = robot_cell
        rr, cc = np.ogrid[: spec.height, : spec.width]
        own = (rr - r0) ** 2 + (cc - c0) ** 2 <= radius_cells**2
        blocked[own & (labels != OCCUPIED)] = False

        # 3. DECIDE: need a new goal if none, reached, or replanning interval passed.
        replan = goal is None or ctrl.done(obs.pose) or steps % cfg["replan_every"] == 0
        if goal is not None and ctrl.done(obs.pose):
            rec.goals_ok += 1
            goal = None
        if goal is not None and goal_steps > cfg["goal_timeout_steps"]:
            if verbose:
                print(f"  t={obs.time:.1f}s goal {goal} timed out")
            explorer.mark_failed(goal)  # took too long -> blacklist
            rec.goals_failed += 1
            goal = None
        if replan:
            for _ in range(5):  # try a few goals before giving up this step
                if goal is None:
                    goal = explorer.select_goal(labels, grid.probabilities(), blocked, robot_cell)
                    goal_steps = 0
                    if goal is None:
                        break
                # 4. PLAN
                path = astar(labels, blocked, robot_cell, goal)
                if path is None:
                    if verbose:
                        print(f"  t={obs.time:.1f}s no path to {goal} from {robot_cell}")
                    explorer.mark_failed(goal)
                    rec.goals_failed += 1
                    goal = None
                    continue
                ctrl.set_path(np.array([spec.cell_to_world(r, c) for r, c in path]))
                break
            if goal is None and explorer.select_goal(labels, grid.probabilities(), blocked, robot_cell) is None:
                if verbose:
                    print(f"[seed {seed}] no reachable frontier left: exploration complete at t={obs.time:.1f}s")
                break

        # 5. ACT
        v, w = ctrl.command(obs.pose) if goal is not None else (0.0, 0.5)
        obs = sim.step(v, w)
        goal_steps += 1

    summary = rec.save({**cfg, "seed": seed})
    save_map_png(grid, truth_walls, out_dir / "map.png")
    if verbose:
        print(f"[seed {seed}] coverage={summary['final_coverage']:.3f} t95={summary['t95']} "
              f"dist={summary['distance_m']:.1f}m collisions={summary['collisions']}")
    return summary


def save_map_png(grid: OccupancyGrid, truth: np.ndarray, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")  # no display needed
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    ax[0].imshow(truth, origin="lower", cmap="gray_r")
    ax[0].set_title("ground truth")
    ax[1].imshow(grid.probabilities(), origin="lower", cmap="gray_r", vmin=0, vmax=1)
    ax[1].set_title("belief P(occupied)")
    for a in ax:
        a.set_xticks([]); a.set_yticks([])
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main(argv=None):
    p = argparse.ArgumentParser(description="Run exploration episodes.")
    p.add_argument("--config", required=True)
    p.add_argument("--seeds", type=int, nargs="+", default=None, help="override seeds in config")
    p.add_argument("--backend", default=None, help="override the config's backend (mujoco | ros2 | isaac)")
    args, _ = p.parse_known_args(argv)  # tolerate extra ROS arguments (--ros-args ...)
    cfg = yaml.safe_load(Path(args.config).read_text())
    if args.backend:
        cfg["backend"] = args.backend
    seeds = args.seeds or cfg.get("seeds", [0])
    name = Path(args.config).stem + ("" if cfg.get("backend", "mujoco") == "mujoco" else "_" + cfg["backend"])
    for s in seeds:
        run_episode(cfg, s, REPO / "runs" / name / f"seed_{s}")


if __name__ == "__main__":
    main()
