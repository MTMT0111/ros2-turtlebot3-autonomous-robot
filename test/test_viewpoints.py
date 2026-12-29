"""Check clearance, visibility and viewpoint selection independently of ROS."""

import json
from math import pi
from pathlib import Path
from struct import pack, unpack
import unittest
from xml.etree import ElementTree

from my_robot.frontiers import FREE, frontier_cells, neighbors, OCCUPIED, UNKNOWN
from my_robot.map_report import Grid, load_map
from my_robot.view_report import goal_templates, render_view, summarize
from my_robot.viewpoints import clear_centers, line_of_sight, plan_views

ROOT = Path(__file__).resolve().parents[1]


class TestGeometry(unittest.TestCase):
    """Use maps whose connectivity and blocked rays can be checked by hand."""

    def test_origin_and_rotation_for_goal_templates(self):
        """A nonzero yaw rotates cell centers before translation."""
        grid = Grid(3, 1, 0.2, [FREE, FREE, UNKNOWN], (2.0, -1.0, pi / 2))
        plan = plan_views(grid, (0, 0), 0, 0.2)
        row = json.loads(goal_templates(grid, plan, 'rotated'))
        self.assertEqual(row['event'], 'goal')
        self.assertEqual(row['frame'], 'map')
        self.assertAlmostEqual(row['target'][0], 1.9)
        self.assertAlmostEqual(row['target'][1], -0.7)
        self.assertAlmostEqual(row['start'][1], -0.9)
        grid.origin = None
        with self.assertRaisesRegex(ValueError, 'origin'):
            goal_templates(grid, plan, 'missing')

    def test_budget_exhaustion_does_not_mean_disconnected(self):
        """A nearby view can be outside the travel allowance."""
        grid = Grid(3, 1, 1, [FREE, FREE, UNKNOWN])
        plan = plan_views(grid, (0, 0), 0, 1, 0)
        self.assertEqual(plan.tradeoffs, [(1, 1)])
        self.assertEqual(plan.path, [])
        self.assertFalse(plan.disconnected)
        self.assertIn('no view within budget', render_view(grid, plan, 0, 1))
        with self.assertRaisesRegex(ValueError, 'qualifies'):
            goal_templates(grid, plan, 'no-view')
        for invalid in (-1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                plan_views(grid, (0, 0), 0, 1, invalid)

    def test_disk_tangency_and_outer_boundary(self):
        """Obstacle faces and map edges are half a cell from adjacent centers."""
        grid = Grid(5, 5, 1.0, [FREE] * 25)
        grid.data[12] = UNKNOWN
        self.assertEqual(len(clear_centers(grid, 0.49)), 24)
        self.assertEqual(clear_centers(grid, 0.5), {6, 8, 16, 18})
        self.assertEqual(clear_centers(grid, 0.71), set())
        grid.data[12] = OCCUPIED
        self.assertEqual(clear_centers(grid, 0.5), {6, 8, 16, 18})

    def test_ray_cannot_peek_around_a_corner_or_cross_unknown(self):
        """Only the final cell may be unknown."""
        grid = Grid(3, 3, 1, [FREE] * 8 + [UNKNOWN])
        self.assertTrue(line_of_sight(grid, 0, 8))
        grid.data[1] = OCCUPIED
        self.assertFalse(line_of_sight(grid, 0, 8))
        grid.data[7] = UNKNOWN
        self.assertFalse(line_of_sight(grid, 6, 8))
        self.assertTrue(line_of_sight(grid, 5, 8))

    def test_wall_and_narrow_passage(self):
        """A viewpoint can exist but be disconnected when a passage closes."""
        grid = Grid(9, 5, 1, [FREE] * 45)
        for i in (4, 13, 31, 40):
            grid.data[i] = OCCUPIED
        grid.data[26] = UNKNOWN
        open_plan = plan_views(grid, (1, 2), 0.49, 2)
        self.assertIn(22, open_plan.path)
        closed = plan_views(grid, (1, 2), 0.5, 2)
        self.assertEqual(closed.disconnected, {26})
        self.assertFalse(closed.blocked)
        self.assertIsNone(summarize(grid, closed)['best'])
        ElementTree.fromstring(render_view(grid, closed, 0.5, 2))
        short = plan_views(grid, (1, 2), 0.5, 1)
        self.assertEqual(short.blocked, {26})
        self.assertFalse(short.disconnected)

    def test_tie_breaks_and_zero_length_path(self):
        """With equal coverage choose the closer cell, then the lower index."""
        grid = Grid(5, 1, 1, [UNKNOWN, FREE, FREE, FREE, UNKNOWN])
        self.assertEqual(plan_views(grid, (2, 0), 0, 1).path, [2, 1])
        plan = plan_views(grid, (3, 0), 0, 1)
        self.assertEqual(plan.path, [3])
        self.assertEqual(summarize(grid, plan)['best']['path_m'], 0)
        self.assertEqual(plan_views(grid, (3, 0), 0, 2).path, [3, 2])

    def test_invalid_parameters_and_blocked_start(self):
        """Never snap a blocked or malformed start to another free cell."""
        grid = Grid(2, 2, 1, [UNKNOWN, FREE, FREE, FREE])
        for start in [(0, 0), (-1, 1), (2, 0), (0.5, 0.5)]:
            with self.assertRaises(ValueError):
                plan_views(grid, start, 0, 1)
        for radius, reach in [(-1, 1), (0, 0), (0, float('nan')), (float('inf'), 1), (1, 1)]:
            with self.assertRaises(ValueError):
                plan_views(grid, (1, 1), radius, reach)


class TestSavedViews(unittest.TestCase):
    """Regress the supplied map, including the ROS float32 resolution."""

    def test_budget_breakpoints_and_plan_only_export(self):
        """Every retained option improves on all shorter paths, including zero travel."""
        grid = load_map(ROOT / 'maps/my_map_trinary.yaml')
        plan = plan_views(grid, (25, 50), 0.15, 0.60, 2.0)
        self.assertEqual(len(plan.tradeoffs), 15)
        self.assertEqual(len(plan.path), 26)
        self.assertEqual(len(plan.visible[plan.path[-1]]), 9)
        previous = (-1, 0)
        for steps, i in plan.tradeoffs:
            self.assertGreater(steps, previous[0])
            self.assertGreater(len(plan.visible[i]), previous[1])
            previous = (steps, len(plan.visible[i]))
        rows = [json.loads(s) for s in goal_templates(grid, plan, 'pillars').splitlines()]
        self.assertEqual(len({row['goal_id'] for row in rows}), 9)
        self.assertTrue(all(row['event'] == 'goal' and 'status' not in row for row in rows))
        self.assertAlmostEqual(rows[-1]['target'][0], 0.355)
        self.assertAlmostEqual(rows[-1]['target'][1], -0.905)

    def test_budget_boundary_respects_map_server_precision(self):
        """46 cells at 5 cm qualify for 2.30 m on both file and message resolutions."""
        grid = load_map(ROOT / 'maps/my_map_trinary.yaml')
        for resolution in (0.05, unpack('f', pack('f', 0.05))[0]):
            grid.resolution = resolution
            for budget, count in [(0, 1), (2.299, 13), (2.3, 14), (4.3, 17)]:
                plan = plan_views(grid, (25, 50), 0.15, 0.60, budget)
                self.assertEqual(len(plan.visible[plan.path[-1]]), count)

    def test_best_view_and_path(self):
        """All route cells must be reachable and the path must use shared edges."""
        grid = load_map(ROOT / 'maps/my_map_trinary.yaml')
        plan = plan_views(grid, (25, 50), 0.15, 0.60)
        summary = summarize(grid, plan)
        self.assertEqual((len(plan.reachable), len(plan.visible)), (5744, 4880))
        self.assertEqual(summary['observable'], 130)
        best = summary['best']
        self.assertEqual((best['cell'], best['visible_count']), ([79, 18], 17))
        self.assertAlmostEqual(best['path_m'], 4.30)
        self.assertEqual(len(plan.path), 87)
        self.assertTrue(set(plan.path) <= plan.reachable)
        for i, j in zip(plan.path, plan.path[1:]):
            self.assertIn(j, neighbors(i, grid.width, grid.height))
        self.assertEqual(set().union(*plan.visible.values()),
                         frontier_cells(grid.data, grid.width, grid.height))
        svg = render_view(grid, plan, 0.15, 0.60)
        ElementTree.fromstring(svg)
        self.assertEqual(svg, (ROOT / 'docs/viewpoint.svg').read_text(encoding='utf-8'))
        grid.resolution, = unpack('f', pack('f', grid.resolution))
        self.assertEqual(plan_views(grid, (25, 50), 0.15, 0.60), plan)

    def test_range_sensitivity_and_original_map(self):
        """Short range removes viewpoints. The old threshold erases the frontiers."""
        grid = load_map(ROOT / 'maps/my_map_trinary.yaml')
        plan = plan_views(grid, (25, 50), 0.15, 0.20)
        self.assertEqual(len(plan.blocked), 53)
        self.assertEqual(summarize(grid, plan)['observable'], 77)
        old = load_map(ROOT / 'maps/my_map.yaml')
        self.assertFalse(plan_views(old, (25, 50), 0.15, 0.60).path)
