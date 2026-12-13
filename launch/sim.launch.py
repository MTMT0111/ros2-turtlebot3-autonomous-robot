"""Start TurtleBot3 World in Gazebo."""

from my_robot.bringup import include, turtlebot_launch


def generate_launch_description():
    """Launch the simulated world without mapping or navigation."""
    return turtlebot_launch(include('turtlebot3_gazebo', 'turtlebot3_world.launch.py'))
