"""Check wheel unwrapping, world-frame interpolation and ROS image orientation."""

from math import pi
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Obj
import unittest

from experiments.field_logs.record import align, save_grid, steer
from my_robot.map_report import load_map


class FieldTests(unittest.TestCase):
    def test_pairing_and_short_arcs(self):
        wheels = [(1, 3, -3), (2, -3, 3), (3, -2.9, 2.9), (4, -2.8, 2.8)]
        poses = [(1, 0., 0., 3.), (3, 2., 1., -3.)]
        rows, count = align(wheels, poses)
        self.assertEqual((len(rows), count), (3, 1))
        self.assertAlmostEqual(rows[1][1], 2*pi-3)
        self.assertAlmostEqual(rows[1][2], 3-2*pi)
        self.assertEqual(rows[1][3:5], [1., .5])
        self.assertAlmostEqual(abs(rows[1][5]), pi)

    def test_refuse_missing_samples(self):
        for t in (0, 100_000_001):
            with self.assertRaises(ValueError):
                align([(0, 0, 0), (t, 0, 0)], [(0, 0, 0, 0), (1, 0, 0, 0)])

    def test_turn_before_driving(self):
        self.assertEqual(steer((0., 0., pi), (1., 0.))[0], 0.)
        self.assertIsNone(steer((0., 0., 0.), (.01, 0.)))

    def test_grid_roundtrip(self):
        pose = Obj(position=Obj(x=-1., y=0.), orientation=Obj(w=1., x=0., y=0., z=0.))
        grid = Obj(info=Obj(width=2, height=2, origin=pose, resolution=.05),
                   header=Obj(frame_id='map', stamp=Obj(sec=1, nanosec=0)), data=[-1, 0, 100, 0])
        with TemporaryDirectory() as tmp:
            summary = save_grid(Path(tmp), 'start', grid)
            self.assertEqual(summary['known'], 3)
            self.assertEqual(load_map(Path(tmp)/'start.yaml').data, grid.data)
