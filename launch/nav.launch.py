"""Run Nav2 with the packaged map or an explicit map:=/path/to/file.yaml."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from my_robot.bringup import include, turtlebot_launch


def generate_launch_description():
    """Forward the chosen map and simulation clock to TurtleBot3 Nav2."""
    saved = Path(get_package_share_directory('my_robot')) / 'maps' / 'my_map_trinary.yaml'
    return turtlebot_launch(
        DeclareLaunchArgument('map', default_value=str(saved)),
        include('turtlebot3_navigation2', 'navigation2.launch.py',
                map=LaunchConfiguration('map'), use_sim_time='true'),
    )
