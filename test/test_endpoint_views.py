"""Offline checks for measured endpoint projections and geometry-only estimates."""

from math import pi
import unittest

from experiments.gazebo.visibility import cell_at, score
from my_robot.map_report import Grid


class EndpointViews(unittest.TestCase):
    def test_inverse_on_rotated_rectangular_grid(self):
        grid = Grid(3, 5, 0.05, [0] * 15, (-1, 3, pi / 3))
        for i in range(15):
            self.assertEqual(cell_at(grid, grid.map_xy(i)), i)
        self.assertIsNone(cell_at(grid, grid.map_xy(15)))
        self.assertIsNone(cell_at(grid, grid.map_xy(-1)))

    def test_rejections_and_unusable_positions_do_not_count_as_zero(self):
        first = dict(run_id='1.25m', map_id='my_map_trinary', frame='map', issues=[],
                     target=[0.355, -0.905], start=[0.005, -0.005], outcome='succeeded',
                     ends_at_result=True, trace=[[0.355, -0.905]])
        results = score({'attempts': [
            first, dict(first, outcome='rejected', ends_at_result=False, trace=[]),
            dict(first, outcome='aborted', trace=[[99.0, 99.0]]),
            dict(first, outcome='aborted', trace=[[-1.245, -2.505]])]})
        self.assertEqual(results[0]['result_cell'], [32, 32])
        self.assertEqual(results[0]['visible_at_target'], 9)
        self.assertEqual(results[0]['visible_at_result'], 9)
        self.assertEqual(results[0]['same_frontiers'], 9)
        for row in results[1:]:
            self.assertIsNone(row['visible_at_result'])
            self.assertIsNone(row['same_frontiers'])
        self.assertEqual(results[3]['result_cell'], [0, 0])

    def test_refuse_a_different_task(self):
        with self.assertRaisesRegex(ValueError, 'Unexpected viewpoint'):
            score({'attempts': [dict(run_id='1.25m', map_id='yard')]})
