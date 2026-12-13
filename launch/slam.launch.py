"""Run Cartographer against the simulated clock."""

from my_robot.bringup import include, turtlebot_launch


def generate_launch_description():
    """Launch mapping against an existing Gazebo process."""
    return turtlebot_launch(
        include('turtlebot3_cartographer', 'cartographer.launch.py', use_sim_time='true')
    )
