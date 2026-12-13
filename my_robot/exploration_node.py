"""Count frontier cells in incoming occupancy grids."""

from my_robot.frontiers import frontier_cells
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


class ExplorationNode(Node):
    """Observe the map without sending any navigation goals."""

    def __init__(self):
        """Subscribe using durability suitable for a latched map by default."""
        super().__init__('exploration_node')

        # A late subscriber needs transient-local durability for Nav2's saved map.
        qos = QoSProfile(depth=1)
        if self.declare_parameter('transient_local', True).value:
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.subscription = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, qos
        )
        self.get_logger().info('exploration_node started, waiting for /map ...')

    def map_callback(self, msg):
        """Log the count for one grid using the offline report's definition."""
        width, height = msg.info.width, msg.info.height
        try:
            cells = frontier_cells(msg.data, width, height)
        except ValueError as exc:
            self.get_logger().warning(f'Ignoring malformed /map: {exc}')
            return
        self.get_logger().info(
            f'map received: size={width}x{height}, frontier cells={len(cells)}'
        )


def main(args=None):
    """Run the map observer."""
    rclpy.init(args=args)
    node = ExplorationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
