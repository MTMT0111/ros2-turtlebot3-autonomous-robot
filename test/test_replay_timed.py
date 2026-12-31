"""Verify all six runs, the time cutoff, the negative pair and both displays."""

from io import StringIO
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from zipfile import ZipFile

from experiments.field_logs.replay_timed import (
    ROOT, commands_at_deadline, replay, replay_drive, write_rows,
)
from experiments.field_logs.replay_pairs import _read
from experiments.field_logs.timed import BUDGET_NS, POLICIES, SEEDS
from experiments.field_logs.timed_views import figure, player


DOCS = Path(__file__).resolve().parents[1] / 'docs'


class ReplayTimedTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.drives = replay()

    def test_original_data_and_deadline(self):
        self.assertEqual(set(self.drives), {(s, p) for s in SEEDS for p in POLICIES})
        manifest = json.loads((ROOT/'manifest.json').read_text())
        self.assertEqual(manifest['commit'], (ROOT/'source.txt').read_text().strip())
        self.assertEqual(set(manifest['sha256']),
                         {f.relative_to(ROOT).as_posix() for f in ROOT.rglob('*')
                          if f.is_file() and f.name not in ('README.md', 'manifest.json')})
        totals = []
        for drive in self.drives.values():
            row, track = drive.row, drive.poses
            self.assertEqual(track[-1][0]-track[0][0], BUDGET_NS)
            self.assertEqual(len(track), 3001)
            self.assertEqual(row['samples'], len(track))
            self.assertGreater(row['unfinished_waypoints'], 0)
            self.assertGreater(row['min_wall_center_m'], .20)
            self.assertLess(row['map_age_s'], .2)
            self.assertAlmostEqual(row['net_known_m2'], (row['known_end']-row['known_start'])*.0025)
            totals.append((row['known_start'], row['known_end']))
        self.assertEqual(totals, [(6948, 9139), (6995, 8242), (6811, 8549),
                                  (7029, 7643), (6886, 8534), (7117, 9242)])

    def test_counterexample_retained(self):
        frontier, random = [self.drives[2026, p] for p in POLICIES]
        self.assertEqual(len(frontier.plans[0])-1, 28)
        self.assertEqual(frontier.row['unfinished_waypoints'], 10)
        self.assertAlmostEqual(frontier.row['turn_command_s'], 46.60)
        self.assertAlmostEqual(random.row['turn_command_s'], 34.92)
        self.assertAlmostEqual(frontier.row['net_known_m2']-random.row['net_known_m2'], -1.1925)
        self.assertGreater(frontier.row['m2_per_m'], random.row['m2_per_m'])

    def test_commands_cannot_continue_past_cutoff(self):
        path = ROOT/'42'/'frontier'
        info = json.loads((path/'summary.json').read_text())
        poses = _read(path/'world.csv', 't_ns,x_m,y_m,yaw_rad')
        commands = _read(path/'commands.csv', 't_ns,v_m_s,w_rad_s')
        with self.assertRaisesRegex(ValueError, 'deadline'):
            commands_at_deadline(info, poses[:-1], commands[:-1])
        commands[-1][2] = -.5
        with self.assertRaisesRegex(ValueError, 'steering'):
            commands_at_deadline(info, poses, commands)

    def test_bad_endpoint_and_future_grid_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/'frontier'
            shutil.copytree(ROOT/'314'/'frontier', folder)
            path = folder/'summary.json'
            info = json.loads(path.read_text())
            info['maps']['final']['stamp_ns'] = info['end_ns']+1
            path.write_text(json.dumps(info))
            with self.assertRaisesRegex(ValueError, 'grid'):
                replay_drive(folder, 314, 'frontier')
            info['legs'][0]['proposal']['path'][-1] += 1
            path.write_text(json.dumps(info))
            with self.assertRaisesRegex(ValueError, 'Controller'):
                replay_drive(folder, 314, 'frontier')

    def test_html_uses_archived_poses_and_grids(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'demo.zip'
            player(self.drives, path)
            with ZipFile(path) as saved, ZipFile(DOCS/'timed-player.zip') as release:
                self.assertEqual(saved.namelist(), ['timed.html'])
                html = saved.read('timed.html')
                self.assertEqual(html, release.read('timed.html'))
            data = json.loads(html.decode().split('const data=')[1].split(';')[0])
            for (seed, policy), drive in self.drives.items():
                run = data['runs'][str(seed)][policy]
                self.assertEqual(len(run['trace']), len(drive.poses))
                self.assertEqual(run['trace'][-1][0], 60000)
                self.assertAlmostEqual(run['trace'][-1][-1], drive.row['measured_m'], places=4)
                self.assertEqual(run['grids'][-1]['t'], 60000)
                self.assertAlmostEqual(run['grids'][-1]['gain'], drive.row['net_known_m2'])
                self.assertEqual(len(run['grids']), drive.row['decisions']+1)
                for frame, (_, _, known, _) in zip(run['grids'], drive.snapshots):
                    self.assertEqual(len(frame['cells'])-frame['cells'].count('?'), known)
                self.assertEqual(run['plans'], drive.plans)
            with self.assertRaises(FileExistsError):
                player(self.drives, path)

    def test_public_overview(self):
        stream = StringIO()
        write_rows([d.row for d in self.drives.values()], stream)
        self.assertEqual((DOCS/'timed.csv').read_text(), stream.getvalue())
        self.assertEqual((DOCS/'timed.svg').read_text(encoding='utf8'), figure(self.drives))
