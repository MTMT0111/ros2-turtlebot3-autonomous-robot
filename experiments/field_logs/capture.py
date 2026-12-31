"""Drive one simulation route and record wheel, gyro and world data on the ROS clock."""

import json
from math import dist
import os
from pathlib import Path
import sys
from time import monotonic
from uuid import uuid4
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage
import yaml

from experiments.gazebo.frames import yaw_of
from experiments.gazebo.processes import processes
from experiments.gazebo.scene import make_world, OFFSET
from .record import ROUTES, align, gyro_report, save_grid, steer, write_csv
from .explore import pick, measure
from .paired import SEEDS, STRATEGIES, measurements, pick_distance, step_budget
from . import timed
from my_robot.map_report import load_map


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def run(folder, route, seed=42):
    folder.mkdir()
    paired = route in STRATEGIES
    fixed_time = route in timed.POLICIES
    if fixed_time and seed not in timed.SEEDS:
        raise ValueError('Unexpected timed trial seed')
    if paired and seed not in SEEDS:
        raise ValueError('Unexpected simulation seed')
    if route == 'distance':
        budget = json.loads((folder.parent/'budget.json').read_text(encoding='utf8'))
        steps = step_budget(budget, seed)
    tb = Path(get_package_share_directory('turtlebot3_gazebo'))
    world = folder / 'field.world'
    make_world(tb, [.005, -.005], world)
    topic = '/sim_' + uuid4().hex + '/cmd_vel'
    tree = ET.parse(world)
    if fixed_time:
        timed.partitions(tree.find('world'))
    for plugin in tree.findall('.//plugin'):
        if plugin.get('name') in ('turtlebot3_diff_drive', 'turtlebot3_joint_state'):
            plugin.find('update_rate').text = '50'
        if plugin.get('name') == 'turtlebot3_diff_drive':
            ET.SubElement(plugin.find('ros'), 'remapping').text = 'cmd_vel:=' + topic
    tree.write(world, encoding='utf-8', xml_declaration=True)
    node = rclpy.create_node('wheel_map_capture', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    publish = node.create_publisher(Twist, topic, 1)
    poses, wheels, commands, gyro = [], [], [], []
    maps, scans = [], []
    state = {'record': False, 'last': None, 'goal': 0, 'stop': None}
    adaptive = route == 'explore' or paired or fixed_time
    goals = ROUTES['evaluation'][:2] if adaptive else ROUTES[route]
    if fixed_time:
        goals = timed.WARMUP.copy()
    info = dict(route=route, targets=goals, reached=[], maps={})
    if paired or fixed_time:
        info.update(seed=seed, status='incomplete')

    def odom(msg):
        if msg.header.frame_id != 'odom':
            raise ValueError('Expected world-referenced odometry')
        p = msg.pose.pose
        row = [stamp(msg), p.position.x, p.position.y, yaw_of(p.orientation)]
        state['last'] = row
        if not state['record']:
            return
        poses.append(row)
        i = state['goal']
        speed = (0., 0.)
        if i < len(goals) and ('deadline' not in state or row[0] < state['deadline']):
            speed = steer(row[1:], goals[i])
            if speed is None:
                info['reached'].append(row)
                state['goal'] += 1
                speed = (0., 0.)
                print('Reached', i, row, flush=True)
                if i+1 == len(goals):
                    state['stop'] = row[0]
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = speed
        publish.publish(cmd)
        commands.append([row[0], *speed])

    def encoders(msg):
        if len(msg.position) == len(msg.name):
            pos = dict(zip(msg.name, msg.position))
            if 'wheel_left_joint' in pos and 'wheel_right_joint' in pos:
                wheels.append([stamp(msg), pos['wheel_left_joint'], pos['wheel_right_joint']])

    def grid(msg):
        if msg.info.width and msg.info.height:
            maps[:] = [*maps[-3:], msg] if fixed_time else [msg]

    def update_transform(msg):
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                p = t.transform.translation
                state['transform'] = [p.x, p.y, yaw_of(t.transform.rotation)]
                state['transform_ns'] = stamp(t)

    if adaptive:
        node.create_subscription(TFMessage, '/tf', update_transform, qos_profile_sensor_data)

    # Keep world poses queued while the selector computes a path at rest.
    odom_qos = (QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
                if paired or fixed_time else qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', odom, odom_qos)
    node.create_subscription(JointState, '/joint_states', encoders, qos_profile_sensor_data)
    node.create_subscription(Imu, '/imu', lambda msg: gyro.append(
        [stamp(msg), msg.angular_velocity.z]), qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', lambda msg: scans.append(stamp(msg)),
                             qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/map', grid, qos_profile_sensor_data)
    with processes(folder) as (start, check):
        def wait(condition, seconds):
            end = monotonic() + seconds
            while not condition():
                check()
                if monotonic() >= end:
                    raise TimeoutError(f'{state} wheels={len(wheels)} maps={len(maps)} '
                                       f'scans={len(scans)} gyro={len(gyro)} '
                                       f'subscribers={publish.get_subscription_count()}')
                rclpy.spin_once(node, timeout_sec=.1)

        start('gazebo', 'gzserver', '--verbose', '--seed', str(seed), '-s',
              'libgazebo_ros_init.so', str(world))
        start('robot', 'ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
              str(tb / 'urdf/turtlebot3_burger.urdf'), '--ros-args', '-p', 'use_sim_time:=true')
        wait(lambda: state['last'] and len(scans) > 5 and len(wheels) > 5 and len(gyro) > 5
             and publish.get_subscription_count() == 1, 45)
        if dist(state['last'][1:3], [.005-OFFSET[0], -.005-OFFSET[1]]) > .02:
            raise RuntimeError('Check simulated starting point')
        if route == 'evaluation' or adaptive:
            base = Path(get_package_share_directory('slam_toolbox'))
            config = yaml.safe_load((base / 'config/mapper_params_online_async.yaml').read_text())
            config['slam_toolbox']['ros__parameters'].update(
                use_sim_time=True, resolution=0.05, map_update_interval=1.0,
                minimum_time_interval=0.18, minimum_travel_distance=0.10,
                minimum_travel_heading=0.12, max_laser_range=3.5,
                use_map_saver=False, enable_interactive_mode=False)
            params = folder / 'slam.yaml'
            params.write_text(yaml.safe_dump(config))
            start('slam', 'ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
                  'use_sim_time:=true', f'slam_params_file:={params}')
            wait(lambda: bool(maps), 45)
        wheels.clear()
        gyro.clear()
        state['record'] = True
        try:
            if route == 'evaluation':
                wait(lambda: state['goal'] >= 2, 50)
                info['maps']['early'] = save_grid(folder, 'early', maps[-1])
            def stopped():
                return state['stop'] and poses[-1][0] >= state['stop'] + 1_000_000_000

            wait(stopped, 195)
            if fixed_time:
                timed.timed_drive(folder, info, maps, state, goals, wait, stopped)
            elif adaptive:
                info['legs'] = []
                previous = None
                # Observe a fresh update at rest. Every new plan uses only the
                # saved map and the current map<-odom transform at this stop.
                for k in range(3):
                    prev = maps[-1]
                    wait(lambda: maps[-1] is not prev and 'transform' in state, 15)
                    name = f'stop{k}'
                    meta = save_grid(folder, name, maps[-1])
                    info['maps'][name] = meta
                    current = load_map(folder / (name + '.yaml'))
                    if paired:
                        meta['resolution_m'] = current.resolution
                    if previous is not None:
                        last = info['legs'][-1]
                        last['end'] = state['last']
                        last['changes'] = measure(previous, current, last['proposal'])
                        last['net_known'] = meta['known'] - info['maps'][f'stop{k-1}']['known']
                    print('Exploration stop', k, meta, flush=True)
                    if k == 2:
                        break
                    if route == 'distance':
                        proposal = pick_distance(current, state['last'][1:], state['transform'], steps[k])
                    else:
                        proposal = pick(current, state['last'][1:3], state['transform'])
                    if proposal is None:
                        info['reason'] = 'No further move selected in budget'
                        break
                    previous = current
                    info['legs'].append(dict(start=state['last'], transform_ns=state['transform_ns'],
                                             proposal=proposal))
                    goals.extend(proposal['waypoints'])
                    state['stop'] = None
                    print('Next waypoints', proposal['waypoints'], flush=True)
                    wait(stopped, 140)
            state['record'] = False
            # Wait for a gyro timestamp beyond the last reference pose. Callback
            # delivery may lag the matching wheel and world messages.
            wait(lambda: gyro and gyro[-1][0] >= poses[-1][0], 5)
            if route == 'evaluation':
                prev = maps[-1]
                wait(lambda: maps[-1] is not prev, 12)
                info['maps']['late'] = save_grid(folder, 'late', maps[-1])
        finally:
            state['record'] = False
            publish.publish(Twist())
            write_csv(folder/'world.csv', 't_ns,x_m,y_m,yaw_rad', poses)
            write_csv(folder/'joints.csv', 't_ns,left_rad,right_rad', wheels)
            write_csv(folder/'commands.csv', 't_ns,v_m_s,w_rad_s', commands)
            write_csv(folder/'imu.csv', 't_ns,wz_rad_s', gyro)
            if paired or fixed_time:
                (folder/'summary.json').write_text(json.dumps(info, indent=2) + '\n')
    if adaptive:
        # Planning while stationary can interrupt high-rate sensor collection.
        # This experiment scores maps, not continuous wheel integration.
        if fixed_time:
            info.update(status='complete', metrics=timed.measure(info, poses))
            print('Timed result', route, seed, info['metrics'], flush=True)
        elif paired:
            metrics = measurements(info, poses)
            info.update(status='complete', metrics=metrics)
            if route == 'gain':
                budget = dict(seed=seed, steps=[r['grid_steps'] for r in metrics['legs']])
                step_budget(budget, seed)
                with (folder.parent/'budget.json').open('x') as fp:
                    print(json.dumps(budget), file=fp)
            print('Measured', route, seed, metrics, flush=True)
        (folder/'summary.json').write_text(json.dumps(info, indent=2) + '\n')
        print('Exploration complete', len(info['legs']), flush=True)
        node.destroy_node()
        return
    rows, n = align(wheels, poses)
    info['gyro'] = gyro_report(gyro, rows)
    write_csv(folder/'aligned.csv', 't_ns,left_rad,right_rad,x_m,y_m,yaw_rad', rows)
    info.update(pairs=len(rows), interpolated_world=n, duration_s=(rows[-1][0]-rows[0][0])/1e9)
    (folder/'summary.json').write_text(json.dumps(info, indent=2) + '\n')
    print(info)
    node.destroy_node()


if __name__ == '__main__':
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') not in ('74', '75', '76'):
        raise SystemExit('Use the simulation-only runner')
    rclpy.init(args=[])
    folder = Path(sys.argv[1]).resolve()
    route = sys.argv[2]
    seed = int(sys.argv[3]) if route in STRATEGIES + timed.POLICIES else 42
    try:
        run(folder, route, seed)
    except Exception as exc:
        if route in STRATEGIES + timed.POLICIES and folder.is_dir():
            with (folder/'failure.json').open('x') as fp:
                print(json.dumps(dict(seed=seed, route=route, error=type(exc).__name__,
                                      reason=str(exc))), file=fp)
        raise
    finally:
        rclpy.try_shutdown()
