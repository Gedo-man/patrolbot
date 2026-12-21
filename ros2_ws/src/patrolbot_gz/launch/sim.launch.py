"""
Start Gazebo Harmonic with one world and bridge its topics to ROS 2.

    ros2 launch patrolbot_gz sim.launch.py world:=office
    ros2 launch patrolbot_gz sim.launch.py world:=maze explore:=true config:=/abs/path/configs/maze_nearest.yaml

What happens, in order:
  1. GZ_SIM_RESOURCE_PATH is extended so `model://patrolbot` resolves to our model folder.
  2. gz_sim.launch.py (from ros_gz_sim) starts the simulator with worlds/<world>.sdf.
  3. ros_gz_bridge converts gz messages <-> ROS 2 messages using config/bridge.yaml.
  4. (optional) our `explore` node runs the SAME patrolbot research code used with MuJoCo.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("patrolbot_gz")
    world = LaunchConfiguration("world")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="office", description="office | maze | loop"),
        DeclareLaunchArgument("explore", default_value="false"),
        DeclareLaunchArgument("config", default_value="", description="patrolbot YAML config for the explore node"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               os.path.join(share, "models") + os.pathsep + os.environ.get("GZ_SIM_RESOURCE_PATH", "")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": ["-r ", PathJoinSubstitution([share, "worlds", [world, ".sdf"]])]}.items(),
        ),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "config", "bridge.yaml"), "use_sim_time": True}]),
        Node(package="patrolbot_gz", executable="explore", output="screen", condition=IfCondition(LaunchConfiguration("explore")),
             arguments=["--config", LaunchConfiguration("config")], parameters=[{"use_sim_time": True}]),
    ])
