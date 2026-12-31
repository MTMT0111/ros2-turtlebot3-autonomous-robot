"""Distance-matched control and measurements for two fresh Gazebo drives."""

from itertools import pairwise
from math import cos, dist, fsum, hypot, isclose, isfinite, sin

from my_robot.frontiers import frontier_cells, neighbors
from my_robot.viewpoints import clear_centers, line_of_sight
from .explore import cell, local_point


SEEDS = (42, 314, 2026)
STRATEGIES = ('gain', 'distance')


def step_budget(data, seed):
    """Pass only the two integer path lengths from the first run to the control."""
    steps = data.get('steps')
    if (data.get('seed') != seed or not isinstance(steps, list) or len(steps) != 2
            or any(type(n) is not int or not 1 <= n <= 50 for n in steps)):
        raise ValueError('Expected two matched 5 cm step counts for the same seed')
    return steps


def pick_distance(grid, pose, transform, steps, radius=.20, reach=.60, budget=2.50):
    """Prefer forward progress on the exact BFS distance shell, then lower index.

    This uses the current drive's pose, free-space mask and map transform. The
    frontier labels are inspected for reporting only after fixing the full path.
    """
    if type(steps) is not int or steps <= 0 or steps*grid.resolution > budget*(1+1e-7):
        raise ValueError('Matched distance outside grid budget')
    tx, ty, theta = transform
    x, y, yaw = pose
    start = cell(grid, tx+x*cos(theta)-y*sin(theta), ty+x*sin(theta)+y*cos(theta))
    usable = clear_centers(grid, radius)
    if start not in usable or not isfinite(yaw):
        raise ValueError('Control needs a finite heading and a clear starting cell')
    parent = {start: None}
    shell = [start]
    for _ in range(steps):
        following = []
        for i in shell:
            for j in neighbors(i, grid.width, grid.height):
                if j in usable and j not in parent:
                    parent[j] = i
                    following.append(j)
        if not following:
            raise ValueError(f'No safe endpoint exactly {steps} steps away')
        shell = following

    def progress(index):
        u, v = local_point(transform, grid.map_xy(index))
        return (u-x)*cos(yaw) + (v-y)*sin(yaw)

    target = min(shell, key=lambda i: (-round(progress(i), 12), i))
    path = [target]
    while path[-1] != start:
        path.append(parent[path[-1]])
    path.reverse()
    corners = [b for a, b, c in zip(path, path[1:], path[2:]) if b-a != c-b]
    points = [local_point(transform, grid.map_xy(i)) for i in [*corners, target]]
    w = grid.width
    targets = frontier_cells(grid.data, w, grid.height)
    visible = sorted(i for i in targets
                     if hypot(i % w-target % w, i // w-target // w)*grid.resolution <= reach*(1+1e-7)
                     and line_of_sight(grid, target, i))
    return dict(odom_xy=[x, y], odom_yaw_rad=yaw, map_from_odom=list(transform),
                radius_m=radius, reach_m=reach, budget_m=budget, grid_path_m=steps*grid.resolution,
                shell_size=len(shell), forward_m=progress(target),
                path=path, waypoints=points, visible=visible)


def measurements(info, poses):
    """Sum measured XY chords between stops 0 and 2. Exclude the fixed approach."""
    if len(info['legs']) != 2 or len(info['reached']) != len(info['targets']):
        raise ValueError('Expected two completed legs and all waypoint arrivals')
    if any(a[0] >= b[0] for a, b in pairwise(poses)):
        raise ValueError('World pose timestamps must increase')
    index = {p[0]: i for i, p in enumerate(poses)}
    results = []
    for k, leg in enumerate(info['legs']):
        start, end = leg['start'], leg['end']
        if k and start != info['legs'][k-1]['end']:
            raise ValueError('Non-contiguous exploration legs')
        if start[0] not in index or end[0] not in index or end[0] <= start[0]:
            raise ValueError('Missing or reversed leg boundaries')
        trace = poses[index[start[0]]:index[end[0]]+1]
        if trace[0] != start or trace[-1] != end:
            raise ValueError('World poses disagree with stop records')
        distance = fsum(dist(a[1:3], b[1:3]) for a, b in pairwise(trace))
        if not isfinite(distance) or distance <= 0:
            raise ValueError('Expected positive measured travel')
        before, after = (info['maps'][f'stop{i}'] for i in (k, k+1))
        if not all(isclose(m['resolution_m'], .05, rel_tol=1e-7) for m in (before, after)):
            raise ValueError('Expected 5 cm maps')
        change = after['known'] - before['known']
        if change != leg['net_known']:
            raise ValueError('Known-cell change disagrees with stop records')
        area = change * .05**2
        results.append(dict(grid_steps=len(leg['proposal']['path'])-1,
                            measured_m=distance, net_known_m2=area, m2_per_m=area/distance,
                            samples=len(trace), max_gap_ns=max(b[0]-a[0] for a, b in pairwise(trace))))
    total = fsum(r['measured_m'] for r in results)
    area = fsum(r['net_known_m2'] for r in results)
    return dict(legs=results, measured_m=total, net_known_m2=area, m2_per_m=area/total)
