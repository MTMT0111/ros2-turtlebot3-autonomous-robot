"""Regression checks for the map reader, frontier detector and saved artifact."""

from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from my_robot.frontiers import component_sizes, frontier_cells
from my_robot.map_report import analyze, load_map, render_svg

MAPS = Path(__file__).resolve().parents[1] / 'maps'


class TestFrontiers(unittest.TestCase):
    """Exercise grid topology independently of any ROS installation."""

    def test_edges_and_deduplication(self):
        """A frontier at a grid edge counts once even with two free neighbors."""
        self.assertEqual(frontier_cells([0, -1, 0], 3, 1), {1})
        self.assertEqual(frontier_cells([-1, 0, -1], 1, 3), {0, 2})
        self.assertEqual(frontier_cells([-1], 1, 1), set())

    def test_no_diagonal_contact_or_row_wrap(self):
        """Only edge contact with an exactly free cell qualifies."""
        self.assertEqual(frontier_cells([100, 0, -1, 1], 2, 2), set())
        self.assertEqual(frontier_cells([100, 100, 0, -1, 100, 100], 3, 2), set())

    def test_components(self):
        """Split diagonals and retain one connected L-shaped component."""
        self.assertEqual(sorted(component_sizes({0, 1, 3, 5, 7}, 3, 3)), [1, 1, 3])

    def test_malformed_grid(self):
        """Reject dimension mismatches and empty maps."""
        for data, width, height in [([], 0, 0), ([0], 2, 1), ([0, 0], 1, 1)]:
            with self.assertRaises(ValueError):
                frontier_cells(data, width, height)


class TestSavedMap(unittest.TestCase):
    """Check decoding against known pixels and the original dataset."""

    def test_row_order_and_pixel_bytes(self):
        """Preserve the first raster byte even when it looks like whitespace."""
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'test.yaml'
            path.write_text(
                'image: test.pgm\nmode: trinary\nresolution: 0.1\nnegate: 0\n'
                'free_thresh: 0.196\noccupied_thresh: 0.65\n',
                encoding='utf-8',
            )
            image = path.with_suffix('.pgm')
            header = b'P5\n# test\n2 2\n255\n'
            image.write_bytes(header + bytes([10, 205, 254, 0]))
            self.assertEqual(load_map(path).data, [0, 100, 100, -1])
            image.write_bytes(header + bytes([10, 205, 254]))
            with self.assertRaises(ValueError):
                load_map(path)

    def test_original_threshold(self):
        """Gray 205 falls below the original free probability cutoff of 0.25."""
        grid = load_map(MAPS / 'my_map.yaml')
        self.assertEqual(Counter(grid.data), {0: 14863, 100: 881})
        self.assertFalse(analyze(grid).cells)

    def test_trinary_threshold(self):
        """The alternative cutoff preserves unknown regions on this same PGM."""
        grid = load_map(MAPS / 'my_map_trinary.yaml')
        self.assertEqual((grid.width, grid.height, grid.resolution), (128, 123, 0.05))
        self.assertEqual(Counter(grid.data), {0: 7890, 100: 881, -1: 6973})
        report = analyze(grid)
        self.assertEqual((len(report.cells), report.touching), (130, 129))
        self.assertEqual(report.sizes, {1: 73, 2: 8, 3: 7, 7: 1, 13: 1})
        self.assertEqual(sum(report.sizes.values()), 90)
        ElementTree.fromstring(render_svg(grid, report))
