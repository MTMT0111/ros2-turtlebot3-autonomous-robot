"""Drive one isolated Gazebo Burger to a computed viewpoint using Nav2 Humble."""

from contextlib import contextmanager
import csv
import json
from math import cos, dist, isfinite, sin
import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from unique_identifier_msgs.msg import UUID

from nav2_events import Nav2Events
from scene import MAP, OFFSET, candidate, make_params, make_world
from frames import MODES, STDDEV, compose, initial_guess, yaw_of


@contextmanager
def processes(folder):
    """Isolate process groups and save their output, including on a failed startup."""
    jobs = {}

    def start(name, *cmd):
        with (folder / f'{name}.log').open('wb') as log:
            jobs[name] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                          start_new_session=True)

    def check():
        for name, job in jobs.items():
            if job.poll() is not None:
                raise RuntimeError(f'{name} exited with {job.returncode}')

    try:
        yield start, check
    except BaseException:
        for name in jobs:
            text = (folder / f'{name}.log').read_text(errors='replace')
            print(f'--- {name} ---\n{text[-3400:]}')
        raise
    finally:
        for job in jobs.values():
            try:
                os.killpg(job.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for job in jobs.values():
            try:
                job.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(job.pid, signal.SIGKILL)
                job.wait()


def run(folder, budget, xy_tolerance, mode):
    if mode not in MODES:
        raise ValueError('Unknown localization condition')
    folder.mkdir()
    plan = candidate(budget)
    print('Offline selection:', plan)
    tb = Path(get_package_share_directory('turtlebot3_gazebo'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    params = folder / 'params.yaml'
    make_params(nav / 'params/nav2_params.yaml', params, xy_tolerance)
    plan['xy_tolerance_m'] = xy_tolerance
    plan['localization'] = mode
    make_world(tb, plan['start'], folder / 'trial.world')
    node = rclpy.create_node('viewpoint_trial', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    clock = node.get_clock()
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    sensors = {'odom': 0, 'scan': 0, 'amcl': 0}
    pose = None
    last_odom_ns = None
    last_scan_ns = None

    def now():
        return clock.now().nanoseconds

    def odometry(msg):
        nonlocal pose, last_odom_ns
        if msg.header.frame_id != 'odom':
            raise ValueError(f'Unexpected odometry frame {msg.header.frame_id}')
        p = PoseStamped()
        p.header.stamp = msg.header.stamp
        p.header.frame_id = 'map'
        p.pose = msg.pose.pose
        p.pose.position.x += OFFSET[0]
        p.pose.position.y += OFFSET[1]
        pose = p
        last_odom_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        sensors['odom'] += 1

    def scan(msg):
        nonlocal last_scan_ns
        if len(msg.ranges) and any(isfinite(v) for v in msg.ranges):
            last_scan_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            sensors['scan'] += 1

    node.create_subscription(Odometry, '/odom', odometry, qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
    if mode != 'fixed':
        def localized(msg):
            if msg.header.frame_id != 'map':
                raise ValueError('AMCL pose is outside the map frame')
            sensors['amcl'] += 1

        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', localized,
                                 qos_profile_sensor_data)
        initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
    action = ActionClient(node, NavigateToPose, '/navigate_to_pose')

    with processes(folder) as (start, check):
        def wait(condition, label, seconds=35):
            deadline = monotonic() + seconds
            while not condition():
                check()
                if monotonic() > deadline:
                    raise TimeoutError(f'{label}: clock={now()} {sensors}')
                rclpy.spin_once(node, timeout_sec=0.1)

        def result(future, label):
            wait(future.done, label, 15)
            return future.result()

        def service(kind, name):
            client = node.create_client(kind, name)
            wait(client.service_is_ready, name)
            return client

        def fresh():
            return (last_odom_ns is not None and last_scan_ns is not None
                    and abs(now() - last_odom_ns) < 200_000_000
                    and abs(now() - last_scan_ns) < 700_000_000)

        def xy():
            return [pose.pose.position.x, pose.pose.position.y]

        def activate(name):
            lifecycle = service(ChangeState, f'/{name}/change_state')
            for t in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = t
                if not result(lifecycle.call_async(req), f'{name} transition').success:
                    raise RuntimeError(f'{name} activation failed')

        def pair():
            # Both poses use the same odometry stamp, even when /clock ticks lag.
            stamp = rclpy.time.Time.from_msg(pose.header.stamp)
            tf = buffer.lookup_transform('map', 'odom', stamp).transform
            truth = (*xy(), yaw_of(pose.pose.orientation))
            odom = (truth[0] - OFFSET[0], truth[1] - OFFSET[1], truth[2])
            estimate = compose((tf.translation.x, tf.translation.y, yaw_of(tf.rotation)), odom)
            return (*truth, *estimate)

        start('gazebo', 'gzserver', '--verbose', '--seed', '42', '-s',
              'libgazebo_ros_init.so', str(folder / 'trial.world'))
        start('robot', 'ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
              str(tb / 'urdf/turtlebot3_burger.urdf'), '--ros-args', '-p', 'use_sim_time:=true')
        if mode == 'fixed':
            start('frames', 'ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                  '--x', str(OFFSET[0]), '--y', str(OFFSET[1]),
                  '--frame-id', 'map', '--child-frame-id', 'odom')
        start('map', 'ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
              '-p', f'yaml_filename:={MAP}', '-p', 'use_sim_time:=true')
        activate('map_server')
        wait(lambda: now() > 1_000_000_000 and sensors['scan'] >= 3 and fresh()
             and buffer.can_transform('odom', 'base_scan', rclpy.time.Time()), 'sensor startup', 50)
        print('Gazebo ready:', xy(), sensors)
        if mode != 'fixed':
            start('amcl', 'ros2', 'run', 'nav2_amcl', 'amcl', '--ros-args',
                  '--params-file', str(params), '-p', 'use_sim_time:=true',
                  '-p', 'set_initial_pose:=false', '-p', 'tf_broadcast:=true')
            activate('amcl')
            wait(lambda: initial.get_subscription_count() > 0, 'AMCL initial pose subscriber')
            mean, covariance = initial_guess(mode, plan['start'])
            guess = PoseWithCovarianceStamped()
            guess.header.frame_id = 'map'
            guess.header.stamp = clock.now().to_msg()
            guess.pose.pose.position.x, guess.pose.pose.position.y = mean[:2]
            guess.pose.pose.orientation.z = sin(mean[2] / 2)
            guess.pose.pose.orientation.w = cos(mean[2] / 2)
            guess.pose.covariance = covariance
            initial.publish(guess)
            plan.update(initial_mean=mean, initial_stddev=STDDEV)
            wait(lambda: sensors['amcl'] > 0, 'AMCL first pose')
        wait(lambda: buffer.can_transform('map', 'base_scan', rclpy.time.Time()), 'map transform')
        start('nav', 'ros2', 'launch', 'nav2_bringup', 'navigation_launch.py',
              'use_sim_time:=True', 'autostart:=True', 'use_composition:=False',
              f'params_file:={params}')
        state = service(GetState, '/bt_navigator/get_state')
        ready_until = monotonic() + 65
        while result(state.call_async(GetState.Request()), 'lifecycle').current_state.id != (
                State.PRIMARY_STATE_ACTIVE):
            if monotonic() >= ready_until:
                raise TimeoutError('Nav2 failed to activate')
            rclpy.spin_once(node, timeout_sec=0.2)
        settle = now() + 2_000_000_000
        wait(lambda: action.server_is_ready() and now() >= settle and fresh(), 'action server')
        if dist(xy(), plan['start']) > 0.02:
            raise RuntimeError(f'Check map alignment before motion: {xy()}')
        transform = buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        tr = transform.transform.translation
        if mode == 'fixed' and dist(xy(), [tr.x, tr.y]) > 0.03:
            raise RuntimeError('TF and odometry disagree at rest')
        wait(lambda: fresh() and buffer.can_transform('map', 'odom',
             rclpy.time.Time.from_msg(pose.header.stamp)), 'stamped localization')
        uid = UUID(uuid=list(uuid4().bytes))
        log = Nav2Events(f'{budget:.2f}m', uid)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = clock.now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = plan['target']
        goal.pose.pose.orientation.w = 1.0
        plan.update(goal_id=log.goal_id, start_observed=xy(), start_counts=sensors.copy())
        print('Dispatching', log.goal_id, 'from', xy(), 'to', plan['target'])
        feedback = []

        def observe(msg):
            feedback.append(log.feedback(now(), msg))

        with (folder / 'events.jsonl').open('x', encoding='utf-8') as fp:
            samples = []
            localization = []

            def emit(event):
                print(json.dumps(event, allow_nan=False, separators=(',', ':')), file=fp, flush=True)
                if 'position' in event or event['event'] == 'goal':
                    samples.append((event['t_ns'], last_odom_ns))
                    localization.append((*samples[-1], *pair()))

            t0 = now()
            emit(log.goal(t0, goal, pose, MAP.stem))
            handle = result(action.send_goal_async(goal, feedback_callback=observe,
                                                    goal_uuid=uid), 'goal reply')
            response = log.response(now(), handle)
            emit(response)
            if handle.accepted:
                done = handle.get_result_async()
                deadline = monotonic() + 150
                last_sample = t0
                while not done.done():
                    check()
                    if monotonic() >= deadline:
                        raise TimeoutError('Infrastructure timeout waiting for Nav2')
                    if now() - t0 >= 90_000_000_000:
                        response = log.timeout(now())
                        emit(response)  # Preserve the deadline even if the cancel RPC fails.
                        reply = result(handle.cancel_goal_async(), 'cancel request')
                        plan['cancel_return_code'] = reply.return_code
                        break
                    rclpy.spin_once(node, timeout_sec=0.1)
                    if now() - last_sample >= 100_000_000 and fresh():
                        last_sample = now()
                        emit(dict(run_id=log.run_id, goal_id=log.goal_id, event='pose',
                                  t_ns=last_sample, frame='map', position=xy()))
                else:
                    response = log.result(now(), done.result(), final_pose=pose if fresh() else None)
                    emit(response)
            with (folder / 'samples.csv').open('x', encoding='utf-8') as stamps:
                print('event_ns,odom_ns', file=stamps)
                for event_ns, odom_ns in samples:
                    print(f'{event_ns},{odom_ns}', file=stamps)
            with (folder / 'localization.csv').open('x', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream, lineterminator='\n')
                writer.writerow(('t_ns', 'odom_ns', 'tx', 'ty', 'tyaw', 'ex', 'ey', 'eyaw'))
                writer.writerows(localization)
        plan.update(status=response['status'], duration_s=(response['t_ns'] - t0) / 1e9,
                    end_counts=sensors, feedback_messages=len(feedback),
                    result_position=response.get('position'), odom_stamp_ns=last_odom_ns)
        print('Result:', plan)
        (folder / 'trial.json').write_text(json.dumps(plan, indent=2) + '\n')
        node.destroy_node()


if __name__ == '__main__':
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') not in (
            '71', '72', '73'):
        raise SystemExit('Use experiments/gazebo/run.sh on an isolated simulation host')
    rclpy.init(args=[])
    try:
        run(Path(sys.argv[1]).resolve(), float(sys.argv[2]), float(sys.argv[3]), sys.argv[4])
    finally:
        rclpy.try_shutdown()
