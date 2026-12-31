"""Check the novel turn sequence and the audit before driving the simulator."""

from math import cos, sin
import unittest

from experiments.field_logs.record import ROUTES, steer
from experiments.field_logs.switchback import WAYPOINTS, audit_motion


class SwitchbackTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        x, y, yaw = -1.995, -.505, 0.
        index, stop = 0, None
        cls.poses, cls.commands = [], []
        for i in range(7000):
            stamp = i*20_000_000
            cls.poses.append([stamp, x, y, yaw])
            speed = (0., 0.)
            if index < len(WAYPOINTS):
                speed = steer((x, y, yaw), WAYPOINTS[index])
                if speed is None:
                    index += 1
                    speed = (0., 0.)
                    stop = i
            v, w = speed
            cls.commands.append([stamp, v, w])
            if index == len(WAYPOINTS) and i-stop == 50:
                break
            x += .02*v*cos(yaw)
            y += .02*v*sin(yaw)
            yaw += .02*w

    def test_synthetic_approach(self):
        self.assertNotIn(list(WAYPOINTS), ROUTES.values())
        reached = audit_motion(self.poses, self.commands)
        self.assertEqual(len(reached), 9)
        self.assertGreater(reached[-1][0], 55*10**9)

    def test_incomplete_or_misaligned(self):
        with self.assertRaises(ValueError):
            audit_motion(self.poses[:-1], self.commands[:-1])
        with self.assertRaises(ValueError):
            audit_motion(self.poses, self.commands[1:])

    def test_bad_command(self):
        with self.assertRaises(ValueError):
            audit_motion(self.poses, [[0, 0., 0.], *self.commands[1:]])
