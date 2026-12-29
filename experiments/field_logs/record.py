"""Reconcile wheel and world stamps and serialize ROS occupancy grids without ROS."""

from bisect import bisect_left
import csv
from math import atan2, dist, hypot, isfinite, remainder, tau

# World-frame targets in the lanes between obstacles, visited in order.
ROUTES = {
    'calibration': [(-.55, -.50), (-.55, .55), (.55, .55), (.55, -.55), (1.8, -.55)],
    'evaluation': [(-1.60, -.55), (-1.60, 1.65), (1.60, 1.65), (1.60, -1.65),
                   (-1.60, -1.65), (-1.60, -.55), (-1.995, -.505)],
    'validation': [(-1.60, -.50), (-1.60, -1.58), (.54, -1.58), (.54, .52),
                   (1.58, .52), (1.58, 1.58), (-.52, 1.58), (-.52, -.50)],
}


def steer(pose, goal):
    x, y, yaw = pose
    if dist((x, y), goal) < .028:
        return None
    error = remainder(atan2(goal[1] - y, goal[0] - x) - yaw, tau)
    speed = min(.20, 1.6 * hypot(goal[1] - y, goal[0] - x)) if abs(error) < .16 else 0.
    return speed, max(-.85, min(.85, 2.8 * error))


def align(wheels, poses):
    """Keep wheel timestamps in the common interval. Interpolate world poses only."""
    for rows in (wheels, poses):
        if len(rows) < 2 or not all(all(map(isfinite, r)) for r in rows):
            raise ValueError('Need finite wheel and world streams')
        if any(not 0 < b[0] - a[0] <= 100_000_000 for a, b in zip(rows, rows[1:])):
            raise ValueError('Reversed or missing samples in the driving interval')
    stamps = [p[0] for p in poses]
    left, right = wheels[0][1:]
    previous = wheels[0]
    rows, interpolated = [], 0
    for w in wheels:
        t, l, r = w
        left += remainder(l - previous[1], tau)
        right += remainder(r - previous[2], tau)
        previous = w
        if t < stamps[0] or t > stamps[-1]:
            continue
        j = bisect_left(stamps, t)
        if t == stamps[j]:
            x, y, yaw = poses[j][1:]
        else:
            a, b = poses[j-1], poses[j]
            f = (t - a[0]) / (b[0] - a[0])
            x, y = [a[k] + f * (b[k] - a[k]) for k in (1, 2)]
            yaw = remainder(a[3] + f * remainder(b[3] - a[3], tau), tau)
            interpolated += 1
        rows.append([t, left, right, x, y, yaw])
    if len(rows) < 2:
        raise ValueError('No shared driving interval')
    return rows, interpolated


def gyro_report(gyro, aligned):
    """Inspect the sensor clock independently, without synthesizing missing rates."""
    if len(gyro) < 2 or not all(isfinite(wz) for _, wz in gyro):
        raise ValueError('Need at least two finite gyro readings')
    gaps = [b[0] - a[0] for a, b in zip(gyro, gyro[1:])]
    if min(gaps) <= 0:
        raise ValueError('Repeated or reversed gyro timestamps')
    first, last = aligned[0][0], aligned[-1][0]
    used = sum(first < t <= last for t, _ in gyro)
    if not used:
        raise ValueError('No gyro samples inside the wheel interval')
    return dict(raw_samples=len(gyro), in_wheel_span=used,
                max_gap_ns=max(gaps), gaps_over_8ms=sum(d > 8_000_000 for d in gaps))


def write_csv(path, header, rows):
    with path.open('x', encoding='utf-8', newline='') as fp:
        writer = csv.writer(fp, lineterminator='\n')
        writer.writerow(header.split(','))
        writer.writerows(rows)


def save_grid(root, name, grid):
    """Preserve the occupancy grid in its original frame, reversing ROS row order."""
    import yaml

    info = grid.info
    width, height = info.width, info.height
    q, p = info.origin.orientation, info.origin.position
    yaw = atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.z*q.z + q.y*q.y))
    if grid.header.frame_id != 'map' or len(grid.data) != width * height or not width * height:
        raise ValueError('Unexpected map frame or dimensions')
    colors = {-1: 205, 0: 254, 100: 0}
    if not set(grid.data) <= colors.keys():
        raise ValueError('Expected a trinary occupancy grid')
    pixels = bytes(colors[grid.data[y*width + x]]
                   for y in reversed(range(height)) for x in range(width))
    meta = dict(image=name+'.pgm', mode='trinary', resolution=info.resolution,
                origin=[p.x, p.y, yaw], negate=0, occupied_thresh=.65, free_thresh=.196)
    with (root / (name+'.pgm')).open('xb') as pgm:
        pgm.write(f'P5\n{width} {height}\n255\n'.encode() + pixels)
    text = yaml.safe_dump(meta, sort_keys=False, default_flow_style=None, width=200)
    (root / (name+'.yaml')).write_text(text, encoding='utf-8')
    return {'size': [width, height], 'origin': meta['origin'],
            'known': sum(v != -1 for v in grid.data),
            'stamp_ns': grid.header.stamp.sec*10**9 + grid.header.stamp.nanosec}
