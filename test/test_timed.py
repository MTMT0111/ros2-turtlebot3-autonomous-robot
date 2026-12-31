"""Validate the timed control before starting ROS or Gazebo."""

from math import dist
from random import Random
import unittest
import xml.etree.ElementTree as ET

from experiments.field_logs.timed import (BUDGET_NS, POLICIES, WALLS,
                                          choose, measure, partitions)
from my_robot.map_report import Grid
from my_robot.viewpoints import clear_centers


class TimedTests(unittest.TestCase):
    def test_new_partitioned_world_keeps_the_drive_and_floor(self):
        world = ET.fromstring('<world><include/><model name="floor"/><model name="old"/>'
                              '<model name="bot"><plugin name="turtlebot3_diff_drive"/></model></world>')
        partitions(world)
        self.assertEqual(len(world.findall('model')), len(WALLS)+2)
        self.assertEqual(len(world.findall('.//collision')), len(WALLS))
        self.assertEqual(len(world.findall('.//visual')), len(WALLS))
        self.assertIsNone(world.find('include'))
        self.assertIsNotNone(world.find('.//plugin'))
        self.assertIsNone(world.find('model[@name="old"]'))

    def test_both_controllers_receive_the_same_distance_annulus(self):
        grid = Grid(81, 81, .05, [0]*6561, (0., 0., 0.))
        pose = [2.025, 2.025, 0.]
        choices = [choose(grid, pose, [0., 0., 0.], strategy, 42, 0) for strategy in POLICIES]
        eligible = sorted(i for i in clear_centers(grid, .20)
                          if 20 <= abs(i % 81-40)+abs(i//81-40) <= 50)
        self.assertEqual(choices[0]['path'][-1], min(i for i in eligible
                         if abs(i % 81-40)+abs(i//81-40) == 20))
        self.assertEqual(choices[1]['path'][-1], Random(420000).choice(eligible))
        for choice in choices:
            self.assertEqual(choice['candidates'], len(eligible))
            self.assertTrue(1. <= choice['grid_path_m'] <= 2.5)
            self.assertEqual(choice['path'][0], 3280)
            self.assertTrue(all(abs(b-a) in (1, 81) for a, b in zip(choice['path'], choice['path'][1:])))
            self.assertLess(dist(choice['waypoints'][-1], grid.map_xy(choice['path'][-1])), 1.e-8)

    def test_frontier_choice_sees_a_boundary(self):
        grid = Grid(65, 65, .05, [0]*4160+[-1]*65, (0., 0., 0.))
        choice = choose(grid, [1.625, 1.625, 0.], [0., 0., 0.], 'frontier', 42, 1)
        self.assertGreater(len(choice['visible']), 10)
        self.assertTrue(all(i >= 4160 for i in choice['visible']))
        for strategy in POLICIES:
            self.assertIsNone(choose(grid, [.025, .025, 0.], [0., 0., 0.], strategy, 42, 1))

    def test_excludes_approach_and_stationary_tail(self):
        poses = [[i*100_000_000, i*.01, 0., 0.] for i in range(650)]
        info = dict(begin_ns=1_000_000_000, end_ns=1_000_000_000+BUDGET_NS,
                    maps=dict(stop0=dict(known=100), final=dict(known=1300, stamp_ns=60_000_000_000)))
        result = measure(info, poses)
        self.assertEqual(result['samples'], 601)
        self.assertAlmostEqual(result['measured_m'], 6)
        self.assertAlmostEqual(result['m2_per_m'], .50)
        with self.assertRaises(ValueError):
            measure(dict(info, end_ns=62_000_000_000), poses)
        with self.assertRaises(ValueError):
            measure(info, poses[:600])
        with self.assertRaises(ValueError):
            measure(info, poses[:500]+poses[501:])
