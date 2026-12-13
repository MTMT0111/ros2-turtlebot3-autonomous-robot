"""Start the simulation and mapping together."""

from my_robot.bringup import include, turtlebot_launch


def generate_launch_description():
    """Compose the same launches used by the individual workflow."""
    return turtlebot_launch(
        include('my_robot', 'sim.launch.py'),
        include('my_robot', 'slam.launch.py'),
    )
