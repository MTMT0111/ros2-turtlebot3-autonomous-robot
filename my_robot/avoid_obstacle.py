"""Turn scan sectors into Twist commands for the Gazebo demo."""

from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .scan_policy import choose_velocity


class AvoidObstacle(Node):
    """Stop commanding motion if scans stop arriving."""

    def __init__(self):
        """Subscribe to the laser and publish differential-drive commands."""
        super().__init__('avoid_obstacle')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )
        self.last_scan = None
        self.create_timer(0.1, self.check_timeout)

        self.get_logger().info('avoid_obstacle started')

    def check_timeout(self):
        """Cancel a stale command once, after half a second without a scan."""
        if self.last_scan is not None and monotonic() - self.last_scan >= 0.5:
            self.publisher_.publish(Twist())
            self.last_scan = None

    def scan_callback(self, msg):
        """Use the angles and range limits provided with this scan."""
        self.last_scan = monotonic()
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = choose_velocity(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max
        )
        self.publisher_.publish(cmd)


def main(args=None):
    """Run the simulation controller."""
    rclpy.init(args=args)
    node = AvoidObstacle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
