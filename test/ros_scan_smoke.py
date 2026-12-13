"""Publish synthetic scans to a private ROS graph and verify outgoing Twist."""

from math import tau
from pathlib import Path
from time import monotonic
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from my_robot.avoid_obstacle import AvoidObstacle


def wait_for(executor, condition, description):
    """Process callbacks until the expected observation or a hard deadline."""
    deadline = monotonic() + 8
    while not condition():
        if monotonic() >= deadline:
            raise TimeoutError(description)
        executor.spin_once(timeout_sec=0.05)


def main():
    """Check package assets, best-effort delivery, steering and stale input."""
    share = Path(get_package_share_directory('my_robot'))
    for name in ('maps/my_map.yaml', 'maps/my_map_trinary.yaml', 'maps/my_map.pgm',
                 'launch/nav.launch.py',
                 'launch/sim.launch.py', 'launch/slam.launch.py', 'launch/system.launch.py'):
        assert (share / name).is_file(), name

    ns = f'/scan_test_{uuid4().hex}'
    rclpy.init(args=['--ros-args', '-r', f'/scan:={ns}/scan', '-r', f'/cmd_vel:={ns}/cmd_vel'])
    executor = SingleThreadedExecutor()
    try:
        controller = AvoidObstacle()
        probe = rclpy.create_node('laser_probe', namespace=ns)
        executor.add_node(controller)
        executor.add_node(probe)
        commands = []
        laser = probe.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        probe.create_subscription(Twist, 'cmd_vel', commands.append, 10)
        wait_for(executor, laser.get_subscription_count, 'laser discovery')
        wait_for(executor, controller.publisher_.get_subscription_count, 'velocity discovery')

        scan = LaserScan(angle_min=0.0, angle_max=tau * 359 / 360,
                         angle_increment=tau / 360, range_min=0.12, range_max=3.5,
                         ranges=[2.0] * 360)
        scan.ranges[270] = 0.8
        for front, expected in [(0.4, (0.0, 0.4)), (2.0, (0.12, 0.0))]:
            scan.ranges[0] = front
            laser.publish(scan)
            wait_for(executor, lambda: commands, 'scan response')
            msg = commands.pop(0)
            assert (msg.linear.x, msg.angular.z) == expected, msg
            print(f'front {front} m -> {expected}')

        wait_for(executor, lambda: commands, 'stale scan stop')
        msg = commands.pop(0)
        assert (msg.linear.x, msg.angular.z) == (0.0, 0.0), msg
        print('no further scans -> stopped')
    finally:
        nodes = executor.get_nodes()
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
