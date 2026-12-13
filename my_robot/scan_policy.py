"""Reactive steering for a forward-facing, base-aligned simulated laser."""

import math


HALF_SECTOR = math.radians(15)
STOP_DISTANCE = 0.70
FORWARD_SPEED = 0.12
TURN_SPEED = 0.40


def choose_velocity(ranges, angle_min, angle_increment, range_min, range_max):
    """Return (linear m/s, angular rad/s) from the nearest valid sector returns."""
    if (not all(map(math.isfinite, (angle_min, angle_increment, range_min, range_max)))
            or angle_increment == 0 or not 0 <= range_min < range_max):
        return 0.0, 0.0

    front = left = right = math.inf
    for i, distance in enumerate(ranges):
        if not math.isfinite(distance) or not range_min <= distance <= range_max:
            continue
        # Wrap a 0..2*pi scan so the front sector includes both ends.
        angle = math.remainder(angle_min + i * angle_increment, math.tau)
        if abs(angle) <= HALF_SECTOR:
            front = min(front, distance)
        elif abs(angle - math.pi / 2) <= HALF_SECTOR:
            left = min(left, distance)
        elif abs(angle + math.pi / 2) <= HALF_SECTOR:
            right = min(right, distance)

    if math.isinf(front):
        return 0.0, 0.0
    if front >= STOP_DISTANCE:
        return FORWARD_SPEED, 0.0
    # A missing side has no evidence of clearance.
    if math.isinf(left) and math.isinf(right):
        return 0.0, 0.0
    turn_left = math.isinf(right) or (math.isfinite(left) and left > right)
    return 0.0, TURN_SPEED if turn_left else -TURN_SPEED
