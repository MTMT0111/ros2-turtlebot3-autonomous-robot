"""Check archived runs, wheel unwrapping, pose alignment and ROS grid orientation."""

from hashlib import sha256
from math import pi
from pathlib import Path
from shutil import copytree
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch

from experiments.field_logs import rebuild
from experiments.field_logs.record import align, gyro_report, save_grid, steer
from my_robot.map_report import load_map


class FieldTests(unittest.TestCase):
    def test_gyro_windows_preserve_missing_data(self):
        readings = [(t*1_000_000, .17) for t in (0, 5, 10, 20, 25)]
        self.assertEqual(gyro_report(readings, [[0], [20_000_000]]),
                         dict(raw_samples=5, in_wheel_span=3, max_gap_ns=10_000_000,
                              gaps_over_8ms=1))

    def test_gyro_clock_and_measurement_checks(self):
        for readings in ([], [(1, 0.), (1, 0.)], [(1, 0.), (2, float('nan'))],
                         [(51, 0.), (52, 0.)]):
            with self.assertRaises(ValueError):
                gyro_report(readings, [[0], [50]])

    def test_archive_rebuild_matches_original_files_without_site_packages(self):
        expected = {
            'calibration.csv': 'd04d24689ed89076335c7fcf02f440730e3792c15476180699b799e5252ff678',
            'evaluation.csv': '129e7b941bc5384026f29ace190200777e5ebbc1ee1cb2b0cf3e71251f8473e9',
            'validation.csv': '6704094f4a7c3dda750cdd7d1014336ad58712af8fe1f9131fa7a965733e7b41',
        }
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'rebuilt'
            subprocess.run([sys.executable, '-B', '-S', '-m', 'experiments.field_logs.rebuild',
                            str(output)], check=True, cwd=Path(__file__).resolve().parents[1])
            self.assertEqual({p.name: sha256(p.read_bytes()).hexdigest()
                              for p in output.iterdir()}, expected)

    def test_existing_last_output_prevents_partial_rebuild(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp)
            original = output / 'validation.csv'
            original.write_bytes(b'preserve me')
            with self.assertRaisesRegex(FileExistsError, 'overwrite'):
                rebuild.rebuild(output)
            self.assertEqual(list(output.iterdir()), [original])
            self.assertEqual(original.read_bytes(), b'preserve me')

    def test_corrupt_archive_prevents_partial_rebuild(self):
        with TemporaryDirectory() as tmp:
            archive = copytree(rebuild.ARCHIVE, Path(tmp) / 'archive')
            (archive / 'validation' / 'commands.csv').write_bytes(b'truncated')
            output = Path(tmp) / 'output'
            with patch.object(rebuild, 'ARCHIVE', archive):
                with self.assertRaisesRegex(ValueError, 'validation/commands'):
                    rebuild.rebuild(output)
            self.assertFalse(output.exists())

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
