"""Shared helpers for composing the TurtleBot3 launch descriptions."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable


def include(package, filename, **arguments):
    """Include a launch file from an installed package."""
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items()
    )


def turtlebot_launch(*actions):
    """Apply the Burger default before loading upstream launch files."""
    model = EnvironmentVariable('TURTLEBOT3_MODEL', default_value='burger')
    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', model),
        *actions,
    ])
