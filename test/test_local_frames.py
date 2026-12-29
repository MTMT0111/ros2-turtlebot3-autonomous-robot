"""Test the AMCL initialization and time-aligned frame math without ROS."""

from math import pi, sin, cos
from types import SimpleNamespace
import unittest

from experiments.gazebo.frames import compose, initial_guess, yaw_of


class FrameTests(unittest.TestCase):
    def test_priors_change_mean_only(self):
        mean, cov = initial_guess('amcl', [0.005, -0.005])
        shift, other = initial_guess('amcl-offset', mean[:2])
        self.assertEqual(mean, [0.005, -0.005, 0.])
        self.assertEqual(cov, other)
        self.assertEqual(len(cov), 36)
        self.assertEqual({i for i, v in enumerate(cov) if v}, {0, 7, 35})
        self.assertEqual((cov[0], cov[7], cov[35]), (0.0064, 0.0064, 0.0036))
        self.assertEqual([round(v, 5) for v in shift], [0.105, -0.055, 0.05])
        with self.assertRaises(ValueError):
            initial_guess('fixed', mean[:2])

    def test_fixed_alignment_and_full_planar_rotation(self):
        x, y, yaw = compose((2, 0.5, 0), (-1.995, -0.505, 0.))
        self.assertAlmostEqual(x, 0.005)
        self.assertAlmostEqual(y, -0.005)
        self.assertEqual(yaw, 0)
        x, y, yaw = compose((1., 2., pi/2), (3., -1., pi))
        self.assertAlmostEqual(x, 2)
        self.assertAlmostEqual(y, 5)
        self.assertAlmostEqual(yaw, -pi/2)

    def test_quaternion(self):
        q = SimpleNamespace(x=0., y=0., z=sin(-1.35), w=cos(-1.35))
        self.assertAlmostEqual(yaw_of(q), -2.7)
