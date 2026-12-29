"""Audit the captured action streams, initialization conditions and paired estimates."""

from hashlib import sha256
import json
from math import dist
from pathlib import Path
import unittest

from experiments.gazebo.comparison import load_groups
from experiments.gazebo.frames import STDDEV, initial_guess
from experiments.gazebo.localization import BUDGETS, read_samples
from experiments.gazebo.scene import candidate


ROOT = Path(__file__).resolve().parents[1] / 'experiments/gazebo/captures'
INDEX = json.loads((ROOT / 'manifest.json').read_text(encoding='utf-8'))


class RecordedLocalization(unittest.TestCase):
    def test_captured_files(self):
        self.assertEqual(len({r['actions_run'] for r in INDEX['runs']}), 6)
        for run in INDEX['runs']:
            root = ROOT / run['path']
            self.assertEqual(len(run['sha256']), 7)
            for name, digest in run['sha256'].items():
                self.assertEqual(sha256((root / name).read_bytes()).hexdigest(), digest)

    def test_every_sample_has_a_matching_action_event(self):
        plans = {name: candidate(float(name)) for name in BUDGETS}
        for run in INDEX['runs']:
            root = ROOT / run['path']
            events = [json.loads(s) for s in (root / 'events.jsonl').read_text().splitlines()]
            self.assertEqual(len({e['goal_id'] for e in events}), 3)
            for budget, plan in plans.items():
                folder = root / budget
                meta = json.loads((folder / 'trial.json').read_text())
                records = [e for e in events if e['goal_id'] == meta['goal_id']]
                self.assertEqual([r['event'] for r in records[:2]], ['goal', 'accepted'])
                self.assertEqual(records[-1]['event'], 'result')
                self.assertEqual(records[-1]['status'], meta['status'])
                self.assertEqual(records[0]['target'], meta['target'])
                self.assertLess(dist(meta['target'], plan['target']), 1e-8)
                self.assertLess(dist(records[0]['start'], plan['start']), .02)
                self.assertEqual(meta['localization'], root.parent.name)
                samples = read_samples(folder / 'localization.csv')
                for event, sample in zip([records[0], *records[2:]], samples, strict=True):
                    self.assertEqual(event['t_ns'], sample.t_ns)
                    self.assertEqual(event.get('start', event.get('position')), [sample.tx, sample.ty])
                    self.assertLess(abs(sample.t_ns - sample.odom_ns), 200_000_000)
                if root.parent.name == 'fixed':
                    self.assertEqual(meta['end_counts']['amcl'], 0)
                    self.assertTrue(all(dist((s.tx, s.ty), (s.ex, s.ey)) < 1e-10 for s in samples))
                else:
                    self.assertGreater(meta['end_counts']['amcl'], meta['start_counts']['amcl'])
                    mean, _ = initial_guess(root.parent.name, plan['start'])
                    self.assertLess(dist(meta['initial_mean'], mean), 1e-8)
                    self.assertEqual(meta['initial_stddev'], list(STDDEV))

    def test_published_counts_use_world_distance(self):
        groups, limit = load_groups(ROOT)
        self.assertEqual(limit, .03)
        for mode, expected in [('fixed', 0), ('amcl', 3), ('amcl-offset', 5)]:
            rows = groups[mode]
            self.assertEqual([r['status'] for r in rows], ['succeeded'] * 6)
            self.assertEqual(sum(r['truth_goal_error_m'] > limit for r in rows), expected)
