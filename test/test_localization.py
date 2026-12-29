"""Exercise localization reports with synthetic pose pairs only."""

import json
from math import pi, radians, sqrt
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from experiments.gazebo import localization


ROOT = Path(__file__).resolve().parents[1]
HEADER = 't_ns,odom_ns,tx,ty,tyaw,ex,ey,eyaw\n'
ZERO = '0,0,0,0,0,0,0,0\n'


class TestLocalization(unittest.TestCase):
    """Check units, timestamp quality, malformed logs and CLI output."""

    def setUp(self):
        """Create three isolated synthetic trial folders."""
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.meta = {'target': [0.06, 0.08], 'status': 'succeeded', 'duration_s': 3.5}
        for budget in ('1.25', '2.30', '4.30'):
            trial = self.folder / budget
            trial.mkdir()
            (trial / 'trial.json').write_text(json.dumps(self.meta), encoding='utf-8')
            (trial / 'localization.csv').write_text(HEADER + ZERO, encoding='utf-8')
        self.csv = self.folder / '1.25/localization.csv'
        self.metadata = self.folder / '1.25/trial.json'

    def cli(self, *options):
        """Run the public module entry point with a fresh interpreter."""
        return subprocess.run(
            [sys.executable, '-B', '-m', 'experiments.gazebo.localization', self.folder, *options],
            cwd=ROOT, text=True, capture_output=True)

    def test_disallow_mixed_modes_and_label_fixed_alignment(self):
        self.meta['localization'] = 'fixed'
        self.metadata.write_text(json.dumps(self.meta), encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'one localization condition'):
            localization.analyze(self.folder)
        for folder in localization.BUDGETS[1:]:
            (self.folder / folder / 'trial.json').write_text(json.dumps(self.meta), encoding='utf-8')
        chart = self.folder / 'fixed.svg'
        localization.analyze(self.folder, chart)
        self.assertIn('Fixed alignment', chart.read_text(encoding='utf-8'))
        self.assertNotIn('AMCL', chart.read_text(encoding='utf-8'))

    def test_planar_rmse_and_goal_distances_are_distinct(self):
        """Use two 3-4-5 triangles with unequal spacing and a signed position offset."""
        self.csv.write_text(HEADER + ZERO +
                            '100000000,120000000,0,0,0,-0.06,0.08,0\n'
                            '3000000000,2950000000,0.03,0.04,0,0.06,0.08,0\n',
                            encoding='utf-8')
        metrics = localization.analyze(self.folder)[0]
        self.assertEqual(metrics['samples'], 3)
        self.assertAlmostEqual(metrics['position_rmse_m'], sqrt((.10**2 + .05**2) / 3))
        self.assertAlmostEqual(metrics['position_max_m'], .10)
        self.assertAlmostEqual(metrics['position_final_m'], .05)
        self.assertAlmostEqual(metrics['estimated_goal_error_m'], 0)
        self.assertAlmostEqual(metrics['truth_goal_error_m'], .05)
        self.assertEqual(metrics['duration_s'], 3.5)
        self.assertEqual(metrics['sample_span_s'], 3)
        self.assertEqual(metrics['max_abs_skew_ms'], 50)
        self.assertEqual(metrics['max_gap_s'], 2.9)

    def test_wrap_after_crossing_both_sides_of_pi(self):
        """Check shortest angles, signed final yaw and wrap at a half turn."""
        angle = radians(179)
        self.csv.write_text(HEADER + f'0,1,0,0,{angle},0,0,{-angle}\n'
                            f'2,2,0,0,{-angle},0,0,{angle}\n', encoding='utf-8')
        row = localization.analyze(self.folder)[0]
        self.assertAlmostEqual(row['yaw_max_rad'], radians(2))
        self.assertAlmostEqual(row['yaw_rmse_rad'], radians(2))
        self.assertAlmostEqual(row['yaw_final_rad'], radians(-2))
        self.csv.write_text(HEADER + f'0,0,0,0,0,0,0,{pi}\n', encoding='utf-8')
        self.assertAlmostEqual(localization.analyze(self.folder)[0]['yaw_final_rad'], -pi)

    def test_integer_nanoseconds_and_repeated_ticks(self):
        """Equal client stamps and future odometry remain visible at nanosecond precision."""
        stamp = 1_700_000_000_000_000_000
        self.csv.write_text(
            HEADER + ''.join(f'{stamp + t},{stamp + o},0,0,0,0,0,0\n'
                             for t, o in ((0, 0), (3, 5), (3, 5))), encoding='utf-8-sig')
        metrics = localization.analyze(self.folder)[0]
        self.assertEqual(metrics['samples'], 3)
        self.assertEqual(metrics['max_abs_skew_ms'], 2e-6)
        self.assertEqual(metrics['max_gap_s'], 3e-9)

    def test_one_sample_and_failed_action(self):
        """Do not infer success or a sampling interval from a single paired position."""
        self.metadata.write_text(json.dumps(dict(self.meta, status='aborted')), encoding='utf-8')
        row = localization.analyze(self.folder)[0]
        self.assertEqual(row['status'], 'aborted')
        self.assertEqual(row['samples'], 1)
        self.assertIsNone(row['max_gap_s'])
        self.assertEqual(row['sample_span_s'], 0)
        self.assertEqual(row['position_rmse_m'], 0)

    def test_bad_csv_keeps_no_partial_report(self):
        """Catch malformed headers, truncated rows, nonfinite data and clock resets."""
        malformed = [
            'wrong,fields\n' + ZERO, HEADER, HEADER + '1,1,0\n',
            HEADER + '0,0,0,0,0,0,nan,0\n', HEADER + '0,0,0,inf,0,0,0,0\n',
            HEADER + '1.5,0,0,0,0,0,0,0\n', HEADER + '0,-1,0,0,0,0,0,0\n',
            HEADER + '1,0,0,0,0,0,0,0\n' + ZERO, HEADER + '0,1,0,0,0,0,0,0\n' + ZERO,
            HEADER + '0,0,0,0,0,1e300,0,0\n',
        ]
        svg = self.folder / 'bad.svg'
        for content in malformed:
            with self.subTest(content=content):
                self.csv.write_text(content, encoding='utf-8')
                with self.assertRaises(ValueError):
                    localization.analyze(self.folder, svg)
                self.assertFalse(svg.exists())

    def test_invalid_trial_metadata(self):
        """Reject wrong budgets and missing or non-numerical trial fields."""
        for bad in ({'target': [1]}, {'target': [True, 0]}, {'target': [0, float('nan')]},
                    {'budget_m': 2.3}, {'duration_s': -1}, {'status': 'unknown'}):
            with self.subTest(change=bad):
                self.metadata.write_text(json.dumps({**self.meta, **bad}), encoding='utf-8')
                with self.assertRaises(ValueError):
                    localization.analyze(self.folder)

    def test_cli_and_svg_are_reproducible(self):
        """Check centimetre labels, JSON order, zero-span trials and exclusive output."""
        self.csv.write_text(HEADER + ZERO + '1000000000,1000000000,0,0,0,0.03,0.04,0\n',
                            encoding='utf-8')
        chart = self.folder / 'localization.svg'
        result = self.cli('--svg', chart)
        self.assertEqual(result.returncode, 0, result.stderr)
        trials = json.loads(result.stdout)['trials']
        self.assertEqual([r['budget_m'] for r in trials], [1.25, 2.30, 4.30])
        self.assertEqual(trials, localization.analyze(self.folder))
        tree = ElementTree.parse(chart).getroot()
        self.assertIn('Last  5.00 cm', list(tree.itertext()))
        self.assertIn('RMSE  3.54 cm', list(tree.itertext()))
        self.assertEqual(len(tree.findall('.//{*}polyline')), 1)
        copied = self.folder / 'copy.svg'
        localization.analyze(self.folder, copied)
        self.assertEqual(chart.read_bytes(), copied.read_bytes())
        self.assertEqual(self.cli('--svg', self.csv).returncode, 2)
        self.assertEqual(self.cli().stdout, result.stdout)

    def test_missing_third_trial(self):
        """Refuse a partial batch without emitting invalid figures or JSON."""
        chart = self.folder / 'report.svg'
        (self.folder / '4.30/localization.csv').unlink()
        result = self.cli('--svg', chart)
        self.assertEqual(result.returncode, 2)
        self.assertEqual(result.stdout, '')
        self.assertIn('4.30', result.stderr)
        self.assertFalse(chart.exists())
