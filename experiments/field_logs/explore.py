"""Select successive observation points from live grids in the isolated Gazebo run."""

from math import cos, dist, floor, sin

from my_robot.viewpoints import plan_views


def cell(grid, x, y):
    """Index in ROS convention, or None if the point is outside the map."""
    ox, oy, yaw = grid.origin
    dx, dy = x - ox, y - oy
    u = floor((dx*cos(yaw) + dy*sin(yaw))/grid.resolution)
    v = floor((dy*cos(yaw) - dx*sin(yaw))/grid.resolution)
    if 0 <= u < grid.width and 0 <= v < grid.height:
        return v*grid.width + u
    return None


def local_point(transform, xy):
    """Transform a point in the current map into odom, with T_map_odom."""
    x, y, angle = transform
    dx, dy = xy[0]-x, xy[1]-y
    return [dx*cos(angle)+dy*sin(angle), dy*cos(angle)-dx*sin(angle)]


def pick(grid, position, transform, radius=.20, reach=.60, budget=2.50):
    """Plan once on a frozen map. Keep every corner of the four-connected route."""
    tx, ty, yaw = transform
    x, y = position
    start = cell(grid, tx + x*cos(yaw)-y*sin(yaw), ty + x*sin(yaw)+y*cos(yaw))
    if start is None:
        raise ValueError('Robot outside the live map')
    v, u = divmod(start, grid.width)
    plan = plan_views(grid, (u, v), radius, reach, budget)
    path = plan.path
    if len(path) < 2:
        return None
    corners = [b for a, b, c in zip(path, path[1:], path[2:]) if b-a != c-b]
    corners.append(path[-1])
    points = [local_point(transform, grid.map_xy(i)) for i in corners]
    return dict(odom_xy=list(position), map_from_odom=list(transform), radius_m=radius,
                reach_m=reach, budget_m=budget, grid_path_m=(len(path)-1)*grid.resolution,
                path=path, waypoints=points, visible=sorted(plan.visible[path[-1]]))


def measure(before, after, proposal):
    """Sample the saved map coordinates of the targeted frontier cell centers."""
    counts = dict(occupied=0, free=0, unknown=0, outside=0)
    shifts = []
    for i in proposal['visible']:
        if before.data[i] != -1:
            raise ValueError('Expected originally unknown frontier cells')
        xy = before.map_xy(i)
        j = cell(after, *xy)
        if j is None:
            counts['outside'] += 1
        else:
            shifts.append(dist(xy, after.map_xy(j)))
            counts[{-1: 'unknown', 0: 'free', 100: 'occupied'}[after.data[j]]] += 1
    return dict(**counts, resolved=counts['free']+counts['occupied'],
                max_center_shift_m=max(shifts, default=None))
