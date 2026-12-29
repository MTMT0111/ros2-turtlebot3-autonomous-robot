"""Compare each installed PGM interpretation with an actual Nav2 map server."""

from pathlib import Path
from signal import SIGINT
import subprocess
from time import monotonic
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile

from my_robot.map_report import Grid, load_map
from my_robot.viewpoints import plan_views


def transition(node, client, action):
    """Request a lifecycle transition and verify that the server accepted it."""
    request = ChangeState.Request()
    request.transition.id = action
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    if not future.done():
        raise TimeoutError(f'Lifecycle transition {action}')
    if not future.result().success:
        raise RuntimeError(f'Map server rejected lifecycle transition {action}')


def check_map(path, expected):
    """Use a new namespace per YAML to isolate retained maps and lifecycle services."""
    binary = Path(get_package_prefix('nav2_map_server')) / 'lib/nav2_map_server/map_server'
    ns = f'/map_test_{uuid4().hex}'
    node = rclpy.create_node('map_probe', namespace=ns)
    server = subprocess.Popen([
        str(binary), '--ros-args', '-r', f'__ns:={ns}',
        '-p', f'yaml_filename:={path}', '-p', f'topic_name:={ns}/map',
    ])
    try:
        client = node.create_client(ChangeState, 'map_server/change_state')
        if not client.wait_for_service(timeout_sec=15.0):
            raise TimeoutError(f'Map server unavailable (exit code {server.poll()})')
        transition(node, client, Transition.TRANSITION_CONFIGURE)
        transition(node, client, Transition.TRANSITION_ACTIVATE)

        # Subscribe after activation to check late-joining map consumers.
        messages = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, 'map', messages.append, qos)
        deadline = monotonic() + 10
        while not messages:
            if monotonic() >= deadline:
                raise TimeoutError(f'No OccupancyGrid on {ns}/map')
            rclpy.spin_once(node, timeout_sec=0.1)

        msg = messages[0]
        counts = tuple(msg.data.count(value) for value in (0, 100, -1))
        print(f'{path.name} Nav2 free, occupied, unknown = {counts}')
        assert counts == expected, (path, counts, expected)
        grid = load_map(path)
        assert (msg.info.width, msg.info.height) == (grid.width, grid.height), path
        assert list(msg.data) == grid.data, f'{path.name} cell mismatch with Nav2'
        received = Grid(msg.info.width, msg.info.height, msg.info.resolution, list(msg.data))
        plan = plan_views(received, (25, 50), 0.15, 0.60)
        assert plan == plan_views(grid, (25, 50), 0.15, 0.60), 'ROS and file plans differ'
        if expected[2]:
            assert len(plan.visible[plan.path[-1]]) == 17 and len(plan.path) == 87
            limited = plan_views(received, (25, 50), 0.15, 0.60, 2.30)
            assert limited == plan_views(grid, (25, 50), 0.15, 0.60, 2.30)
            assert len(limited.visible[limited.path[-1]]) == 14 and len(limited.path) == 47
        else:
            assert not plan.path
        print(f'{path.name} reachable viewpoints={len(plan.visible)}, path cells={len(plan.path)}')
        transition(node, client, Transition.TRANSITION_DEACTIVATE)
        transition(node, client, Transition.TRANSITION_CLEANUP)
    finally:
        node.destroy_node()
        server.send_signal(SIGINT)
        try:
            server.wait(timeout=5)
        except subprocess.TimeoutExpired:
            server.kill()
            server.wait(timeout=5)


def main():
    """Check the original and unknown-preserving thresholds on the same image."""
    maps = Path(get_package_share_directory('my_robot')) / 'maps'
    rclpy.init(args=[])
    try:
        check_map(maps / 'my_map.yaml', (14863, 881, 0))
        check_map(maps / 'my_map_trinary.yaml', (7890, 881, 6973))
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
