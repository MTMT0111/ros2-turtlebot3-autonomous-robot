"""Closed-loop exploration logic can be replayed without ROS."""

from math import pi
import unittest

from experiments.field_logs.explore import cell, local_point, measure, pick
from my_robot.map_report import Grid


class Explore(unittest.TestCase):
    def test_frame_and_map_rotation(self):
        grid = Grid(2, 3, .1, [0]*6, (-1, 2, pi/2))
        for i in range(6):
            self.assertEqual(cell(grid, *grid.map_xy(i)), i)
        self.assertIsNone(cell(grid, -1.5, 2))
        x, y = local_point([1, 2, pi/2], [-2, 4])
        self.assertAlmostEqual(x, 2)
        self.assertAlmostEqual(y, 3)

    def test_plan_and_rescore_after_extent_change(self):
        before = Grid(10, 5, .1, ([0]*9+[-1])*5, (0, 0, 0))
        leg = pick(before, (.15, .25), (0, 0, 0), .06, .37, .7)
        self.assertEqual(leg['path'][0], 21)
        self.assertLessEqual(leg['grid_path_m'], .7)
        self.assertEqual(len(leg['visible']), 5)
        self.assertEqual(len(leg['waypoints']), 1)
        after = Grid(11, 5, .1, sum(([0]*10+[v] for v in [-1, 100, 0, 0, -1]), []),
                     (-.1, 0, 0))
        counts = measure(before, after, leg)
        self.assertEqual((counts['resolved'], counts['occupied'], counts['unknown']), (3, 1, 2))
        self.assertAlmostEqual(counts['max_center_shift_m'], 0)

    def test_empty_stop_and_out_of_bounds(self):
        grid = Grid(20, 20, .1, [0]*400, (0, 0, 0))
        self.assertIsNone(pick(grid, (.55, .45), (0, 0, 0)))
        with self.assertRaises(ValueError):
            pick(grid, (-1, .55), (0, 0, 0))
        grid.data[0] = -1
        self.assertEqual(measure(grid, Grid(2, 2, .1, [-1]*4, (1, 1, 0)),
                                 {'visible': [0]})['outside'], 1)
