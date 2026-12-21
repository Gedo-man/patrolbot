"""`ros2 run patrolbot_gz explore --config <yaml>`: the SAME research loop as MuJoCo,
but with backend forced to ros2. Requires `pip install -e <repo>` in the ROS environment."""
import sys

from patrolbot.runner import main as runner_main


def main():
    runner_main(sys.argv[1:] + ["--backend", "ros2", "--seeds", "0"])
