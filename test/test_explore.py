"""Closed-loop exploration logic can be replayed without ROS."""

import csv
import json
from math import dist, pi
import unittest

from experiments.field_logs.explore import cell, local_point, measure, pick
from experiments.field_logs.figure import ONLINE, render
from my_robot.map_report import Grid, load_map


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


class OnlineReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.run_data = json.loads((ONLINE/'summary.json').read_text(encoding='utf-8'))
        cls.grids = [load_map(ONLINE/f'stop{i}.yaml') for i in range(3)]

    def test_replan_from_each_original_snapshot(self):
        targets = []
        for k, leg in enumerate(self.run_data['legs']):
            proposal = leg['proposal']
            self.assertEqual(leg['start'][1:3], proposal['odom_xy'])
            rebuilt = pick(self.grids[k], leg['start'][1:3], proposal['map_from_odom'])
            self.assertEqual(rebuilt['path'], proposal['path'])
            self.assertEqual(rebuilt['visible'], proposal['visible'])
            self.assertLessEqual(rebuilt['grid_path_m'], 2.50)
            for a, b in zip(rebuilt['waypoints'], proposal['waypoints'], strict=True):
                self.assertLess(dist(a, b), 1e-10)
            targets.extend(proposal['waypoints'])
        self.assertEqual(targets, self.run_data['targets'][2:])

    def test_after_labels_and_net_area(self):
        known = [len(g.data)-g.data.count(-1) for g in self.grids]
        self.assertEqual(known, [5721, 7171, 8200])
        self.assertAlmostEqual((known[-1]-known[0])*self.grids[0].resolution**2, 6.1975, places=5)
        for i, leg in enumerate(self.run_data['legs']):
            result = measure(self.grids[i], self.grids[i+1], leg['proposal'])
            self.assertEqual(result['free'], [13, 19][i])
            self.assertEqual(result['outside'] + result['occupied'] + result['unknown'], 0)
            self.assertAlmostEqual(result['max_center_shift_m'], leg['changes']['max_center_shift_m'])
        self.assertEqual(render(), (ONLINE.parents[2]/'docs/exploration.svg').read_text(encoding='utf8'))

    def test_arrivals_match_world_log_and_stop_commands(self):
        def rows(name):
            with (ONLINE/name).open(encoding='utf8', newline='') as stream:
                reader = csv.reader(stream)
                next(reader)
                return {int(t): list(map(float, p)) for t, *p in reader}

        poses, commands = rows('world.csv'), rows('commands.csv')
        self.assertEqual(len(poses), 3998)
        self.assertEqual(poses.keys(), commands.keys())
        self.assertEqual(len(self.run_data['targets']), 13)
        for target, reached in zip(self.run_data['targets'], self.run_data['reached'], strict=True):
            self.assertEqual(poses[reached[0]], reached[1:])
            self.assertLess(dist(target, reached[1:3]), .028)
            self.assertEqual(commands[reached[0]], [0, 0])
