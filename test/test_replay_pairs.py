"""Rebuild the published comparison directly from the six Gazebo recordings."""

from contextlib import redirect_stderr
import csv
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path
from shutil import copytree
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree
from zipfile import ZipFile

from experiments.field_logs.plot_pairs import render
from experiments.field_logs import player
from experiments.field_logs.replay_pairs import PAIRS, main, replay, replay_drive, write_rows


DOCS = PAIRS.parents[2] / 'docs'


class RecordedPairs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.drives = replay()

    def test_all_original_file_digests(self):
        manifest = json.loads((PAIRS/'manifest.json').read_text(encoding='utf8'))
        self.assertEqual(manifest['source'], (PAIRS/'source.txt').read_text().strip())
        self.assertEqual(len(manifest['sha256']), 60)
        for name, expected in manifest['sha256'].items():
            with self.subTest(file=name):
                self.assertEqual(sha256((PAIRS/name).read_bytes()).hexdigest(), expected)

    def test_same_planned_steps_and_measured_rates(self):
        expected = {42: ((49, 39), 1.17262471, .79141109),
                    314: ((41, 38), 1.60175953, .65962270),
                    2026: ((39, 30), 1.68085593, 1.01059950)}
        self.assertEqual(len(self.drives), 6)
        for seed, (steps, gain, distance) in expected.items():
            for key, rate in (('gain', gain), ('distance', distance)):
                drive = self.drives[seed, key]
                row = drive.row
                self.assertEqual((row['steps_1'], row['steps_2']), steps)
                self.assertEqual(row['max_gap_ns'], 20_000_000)
                self.assertEqual(row['samples'], 1+(row['end_ns']-row['start_ns'])//20_000_000)
                self.assertAlmostEqual(row['net_known_m2'], (row['known_end']-row['known_start'])/400)
                self.assertAlmostEqual(row['m2_per_m'], row['net_known_m2']/row['measured_m'])
                self.assertAlmostEqual(row['m2_per_m'], rate, delta=1e-8)
        self.assertEqual(sum(len(d.poses) for d in self.drives.values()), 19750)
        # Higher gain per metre and a shorter drive time are separate questions.
        slower = [seed for seed in expected if self.drives[seed, 'gain'].row['duration_s']
                  > self.drives[seed, 'distance'].row['duration_s']]
        self.assertEqual(slower, [42, 2026])

    def test_rebuild_csv_and_svg(self):
        output = StringIO()
        write_rows([d.row for d in self.drives.values()], output)
        self.assertEqual(output.getvalue(), (DOCS/'live-pairs.csv').read_text(encoding='utf8'))
        drawing = render(self.drives)
        self.assertEqual(drawing, (DOCS/'live-pairs.svg').read_text(encoding='utf8'))
        root = ElementTree.fromstring(drawing)
        self.assertEqual(len(root.findall('.//{*}polyline')), 6)

    def test_reject_changed_command_and_budget(self):
        with TemporaryDirectory() as tmp:
            folder = copytree(PAIRS/'42/distance', Path(tmp)/'distance')
            with self.assertRaisesRegex(ValueError, 'matched plan'):
                replay_drive(folder, 42, 'distance', [48, 39])
            path = folder/'commands.csv'
            with path.open(encoding='utf8', newline='') as source:
                rows = list(csv.reader(source))
            rows[-1][1] = '0.2'
            with path.open('w', encoding='utf8', newline='') as output:
                csv.writer(output).writerows(rows)
            with self.assertRaisesRegex(ValueError, 'Steering'):
                replay_drive(folder, 42, 'distance', [49, 39])
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as exc:
                main(['--csv', str(path)])
            self.assertEqual(exc.exception.code, 2)
            self.assertIn('0.2', path.read_text().splitlines()[-1])

    def test_offline_player_matches_all_original_samples_and_stops(self):
        with ZipFile(DOCS/'live-player.zip') as archive:
            self.assertEqual(archive.namelist(), ['live.html'])
            html = archive.read('live.html').decode('utf8')
        self.assertEqual(html, player.render())
        self.assertNotIn('https://', html)
        data = json.loads(html.split('const data=', 1)[1].split(';', 1)[0])
        for (seed, method), drive in self.drives.items():
            shown = data[str(seed)][int(method == 'distance')]
            row = drive.row
            for point, pose in zip(shown['points'], drive.poses, strict=True):
                self.assertEqual(point[0]*1_000_000, pose[0]-row['start_ns'])
                self.assertEqual(point[1:4], [round(v*10000) for v in pose[1:]])
            self.assertEqual(shown['points'][-1][-1], round(row['measured_m']*10000))
            self.assertEqual(shown['rates'][-1], round(row['m2_per_m'], 8))
            metadata = json.loads((PAIRS/str(seed)/method/'summary.json').read_text())
            for i, key in enumerate(('start_ns', 'mid_ns', 'end_ns')):
                snapshot = shown['maps'][i]
                self.assertEqual(snapshot['at'], (row[key]-row['start_ns'])/1e9)
                self.assertEqual(snapshot['stamp'], metadata['maps'][f'stop{i}']['stamp_ns']/1e9)
                self.assertEqual(len(snapshot['pixels']), snapshot['w']*snapshot['h'])
                known = len(snapshot['pixels'])-snapshot['pixels'].count('?')
                self.assertEqual(known, metadata['maps'][f'stop{i}']['known'])
