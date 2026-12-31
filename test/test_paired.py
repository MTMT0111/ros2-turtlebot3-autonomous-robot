"""Offline checks for the matched-distance live exploration experiment."""

import csv
import json
from math import pi
from pathlib import Path
import unittest

from experiments.field_logs.paired import measurements, pick_distance, step_budget
from my_robot.map_report import Grid, load_map


ONLINE = Path(__file__).resolve().parents[1] / 'experiments/field_logs/online'


class DistanceControl(unittest.TestCase):
    def test_heading_uses_the_current_transform(self):
        grid = Grid(11, 11, .1, [0]*121, (0., 0., 0.))
        # Odom +x points north on this map.
        leg = pick_distance(grid, (.55, -.55, 0.), (0., 0., pi/2), 3)
        self.assertEqual(leg['path'], [60, 71, 82, 93])
        self.assertEqual(leg['shell_size'], 12)
        self.assertAlmostEqual(leg['waypoints'][0][0], .85)
        self.assertAlmostEqual(leg['waypoints'][0][1], -.55)
        self.assertAlmostEqual(leg['forward_m'], .30)
        self.assertEqual(leg['visible'], [])

    def test_frontier_labels_cannot_change_the_route(self):
        paths = []
        for label in (100, -1):
            grid = Grid(11, 11, .1, ([0]*10+[label])*11, (0., 0., 0.))
            leg = pick_distance(grid, (.55, .55, 0.), (0., 0., 0.), 2)
            self.assertEqual(bool(leg['visible']), label == -1)
            paths.append(leg['path'])
        self.assertEqual(paths, [[60, 61, 62]]*2)

    def test_no_silent_shortening_or_invalid_budgets(self):
        grid = Grid(7, 7, .1, [0]*49, (0., 0., 0.))
        for steps in (0, 1.5, 3, 26):
            with self.assertRaises(ValueError):
                pick_distance(grid, (.35, .35, pi), (0., 0., 0.), steps)
        self.assertEqual(step_budget(dict(seed=42, steps=[1, 50]), 42), [1, 50])
        for seed, steps in ((314, [10, 11]), (42, [False, 2]), (42, [0]), (42, [1, 51])):
            with self.assertRaises(ValueError):
                step_budget(dict(seed=seed, steps=steps), 42)


class DistanceAccounting(unittest.TestCase):
    def setUp(self):
        self.info = json.loads((ONLINE/'summary.json').read_text(encoding='utf-8'))
        with (ONLINE/'world.csv').open(encoding='utf-8', newline='') as source:
            rows = csv.reader(source)
            next(rows)
            self.poses = [[int(t), *map(float, p)] for t, *p in rows]
        for i in range(3):
            grid = load_map(ONLINE/f'stop{i}.yaml')
            self.info['maps'][f'stop{i}']['resolution_m'] = grid.resolution

    def test_measure_actual_chords_excluding_fixed_approach(self):
        result = measurements(self.info, self.poses)
        self.assertEqual([r['grid_steps'] for r in result['legs']], [44, 40])
        self.assertAlmostEqual(result['measured_m'], 4.285503262)
        self.assertAlmostEqual(result['net_known_m2'], 6.1975)
        self.assertAlmostEqual(result['m2_per_m'], 6.1975 / 4.285503262)
        for i, leg in enumerate(self.info['legs']):
            grid = load_map(ONLINE/f'stop{i}.yaml')
            control = pick_distance(grid, leg['start'][1:], leg['proposal']['map_from_odom'],
                                    result['legs'][i]['grid_steps'])
            self.assertEqual(control['grid_path_m'], leg['proposal']['grid_path_m'])
            self.assertNotEqual(control['path'], leg['proposal']['path'])

    def test_negative_gain_is_preserved_and_incomplete_evidence_rejected(self):
        self.info['maps']['stop2']['known'] = self.info['maps']['stop1']['known'] - 400
        self.info['legs'][1]['net_known'] = -400
        self.assertAlmostEqual(measurements(self.info, self.poses)['legs'][1]['net_known_m2'], -1.)
        with self.assertRaises(ValueError):
            measurements(self.info, self.poses[::-1])
        self.info['reached'].pop()
        with self.assertRaises(ValueError):
            measurements(self.info, self.poses)
