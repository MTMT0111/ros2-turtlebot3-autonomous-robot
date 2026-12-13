"""Synthetic scans isolate angle conventions, range handling and steering."""

import math
import unittest

from my_robot.scan_policy import choose_velocity


def steer(ranges, start=0, step=1):
    """Use degree inputs to make the physical directions explicit."""
    return choose_velocity(ranges, math.radians(start), math.radians(step), 0.12, 3.5)


class ScanPolicyTests(unittest.TestCase):
    """Do not assume the middle sample points forward."""

    def test_same_obstacle_with_different_scan_origins(self):
        """Rotate the data and the angle convention together."""
        scan = [2.0] * 360
        scan[0], scan[270] = 0.4, 0.8
        self.assertEqual(steer(scan), (0.0, 0.4))
        self.assertEqual(steer(scan[180:] + scan[:180], -180), (0.0, 0.4))

    def test_wrap_and_resolution(self):
        """A thin obstacle just below zero degrees must still trigger a turn."""
        scan = [2.0] * 720
        scan[-3], scan[180] = 0.4, 0.8
        self.assertEqual(steer(scan, step=0.5), (0.0, -0.4))

    def test_rear_obstacle(self):
        """A short return at 180 degrees does not block forward travel."""
        scan = [2.0] * 360
        scan[180] = 0.2
        self.assertEqual(steer(scan), (0.12, 0.0))

    def test_bad_front_returns(self):
        """Do not interpret a missing or corrupt front sector as open space."""
        for bad in [math.inf, -math.inf, math.nan, 0.01, 3.6]:
            with self.subTest(bad=bad):
                self.assertEqual(steer([bad, 1.0, 1.0, 1.0], step=90), (0.0, 0.0))
        self.assertEqual(steer([]), (0.0, 0.0))
        self.assertEqual(steer([2.0], step=0), (0.0, 0.0))

    def test_missing_side(self):
        """A missing side sector cannot win a comparison."""
        self.assertEqual(steer([0.4, 1.2, 2.0, math.inf], step=90), (0.0, 0.4))
        self.assertEqual(steer([0.4]), (0.0, 0.0))

    def test_distance_boundary(self):
        """Preserve the strict less-than trigger."""
        self.assertEqual(steer([0.70]), (0.12, 0.0))
        self.assertEqual(steer([0.69, 1.0, 2.0, 1.0], step=90), (0.0, -0.4))
