"""A nine-stop route through the pillars, reserved for out-of-sample replay."""

import argparse
import csv
import json
from math import dist, isclose, isfinite
import os
from pathlib import Path

from .record import ROUTES, align, gyro_report, steer


SEEDS = (701, 702, 703)
NAME = 'switchback'
WAYPOINTS = ((-.54, -.50), (-.54, 1.55), (.54, 1.55), (.54, -1.55),
             (1.55, -1.55), (1.55, -.50), (.54, -.50), (.54, .50), (-.54, .50))


def audit_motion(poses, commands):
    """Reconstruct each steering decision without ROS."""
    index = 0
    arrivals = []
    for pose, cmd in zip(poses, commands, strict=True):
        stamp, x, y, yaw = pose
        if stamp != cmd[0] or not all(map(isfinite, pose+cmd)):
            raise ValueError('Invalid or unmatched sample')
        speed = (0., 0.)
        if index < len(WAYPOINTS):
            speed = steer((x, y, yaw), WAYPOINTS[index])
            if speed is None:
                index += 1
                arrivals.append(pose)
                speed = (0., 0.)
        if len(cmd) != 3 or any(not isclose(a, b, abs_tol=1e-9) for a, b in zip(cmd[1:], speed)):
            raise ValueError(f'Unexpected command at {stamp}')
    if index != len(WAYPOINTS) or poses[-1][0]-arrivals[-1][0] < 10**9:
        raise ValueError('Incomplete switchback or missing stationary tail')
    return arrivals


def verify(folder):
    def read(name):
        with (folder/f'{name}.csv').open(encoding='utf8', newline='') as f:
            return [[int(stamp), *map(float, values)]
                    for stamp, *values in list(csv.reader(f))[1:]]
    meta = json.loads((folder/'summary.json').read_text(encoding='utf8'))
    rows = read('world')
    paired, count = align(read('joints'), rows)
    gyro = gyro_report(read('imu'), paired)
    reached = audit_motion(rows, read('commands'))
    if (meta['route'] != NAME or meta['targets'] != list(map(list, WAYPOINTS))
            or meta['reached'] != reached or paired != read('aligned')
            or meta['pairs'] != len(paired) or meta['interpolated_world'] != count
            or meta['gyro'] != gyro):
        raise ValueError('Drive disagrees with the recorded targets, poses or IMU')
    # Preserve the exact timestamps required for synthetic 1 Hz heading updates.
    elapsed = {p[0]-paired[0][0] for p in paired}
    if max(elapsed) < 55*10**9 or not set(range(0, max(elapsed)+1, 10**9)) <= elapsed:
        raise ValueError('Insufficient exact seconds for replay')
    return dict(samples=len(paired), travel_m=sum(dist(a[1:3], b[1:3]) for a, b in zip(rows, rows[1:])),
                arrivals_s=[(r[0]-paired[0][0])/1e9 for r in reached], gyro=gyro)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--capture', type=int, choices=SEEDS)
    args = parser.parse_args()
    folder = args.folder.resolve()
    if args.capture is not None:
        if (os.getenv('ROS_DOMAIN_ID') != '77' or os.getenv('ROS_LOCALHOST_ONLY') != '1'
                or os.getenv('GAZEBO_MASTER_URI') != 'http://127.0.0.1:11477'):
            parser.error('Use the isolated simulation workflow')
        from .capture import run, rclpy
        ROUTES[NAME] = list(WAYPOINTS)
        rclpy.init(args=[])
        try:
            run(folder, NAME, args.capture)
        finally:
            rclpy.try_shutdown()
            del ROUTES[NAME]
        provenance = dict(seed=args.capture, source=os.getenv('GITHUB_SHA', 'local'))
        (folder/'source.json').write_text(json.dumps(provenance)+'\n', encoding='utf8')
    print(json.dumps(verify(folder), indent=2))


if __name__ == '__main__':
    main()
