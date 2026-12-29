"""Planar reference and localization calculations, independent of ROS messages."""

from math import atan2, cos, sin

MODES = {'fixed': None, 'amcl': (0., 0., 0.), 'amcl-offset': (0.10, -0.05, 0.05)}
STDDEV = (0.08, 0.08, 0.06)


def initial_guess(mode, start):
    """Give both AMCL conditions the same uncertainty and vary only the mean."""
    offset = MODES[mode]
    if offset is None:
        raise ValueError('Fixed alignment has no particle distribution')
    mean = [start[0] + offset[0], start[1] + offset[1], offset[2]]
    covariance = [0.] * 36
    for index, sigma in zip((0, 7, 35), STDDEV):
        covariance[index] = sigma**2
    return mean, covariance


def yaw_of(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def compose(transform, odom):
    """Map one odometry sample using the map-from-odom transform at its stamp."""
    x, y, angle = odom
    dx, dy, theta = transform
    heading = theta + angle
    return (dx + cos(theta) * x - sin(theta) * y,
            dy + sin(theta) * x + cos(theta) * y,
            atan2(sin(heading), cos(heading)))
