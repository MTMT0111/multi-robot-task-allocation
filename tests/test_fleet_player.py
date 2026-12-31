"""Check the offline payload against each original, synchronized CSV stream."""

from contextlib import redirect_stderr
import csv
import gzip
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.gazebo.control import NS, ROBOTS, closest
from experiments.gazebo.independent import STEP_HEADER
from experiments.gazebo.replay import CAPTURES, samples
from tools.fleet_player import main, recording, render


class FleetPlayer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.page = render()
        payload = cls.page.split('id="captures">', 1)[1].split('</script>', 1)[0]
        cls.runs = json.loads(payload)

    def test_self_contained(self):
        self.assertNotIn('__RECORDINGS__', self.page)
        self.assertNotRegex(self.page, r'https?://|<script[^>]+src=|<link |fetch\(')
        self.assertIn("default-src 'none'", self.page)
        self.assertEqual([(r['seed'], r['policy']) for r in self.runs],
                         [(seed, p) for seed in (11, 63, 83) for p in ('barrier', 'local', 'stress')])
        for key in ('seeds', 'policies', 'scrub', 'wave', 'lanes', 'minimum', 'robots'):
            self.assertIn(f'id="{key}"', self.page)
        self.assertIn('80–320 ms', self.page)
        self.assertIn('4 mm', self.page)

    def test_every_frame_and_first_completion(self):
        for run in self.runs:
            records = run['frames']
            policy = run['policy']
            suffix = '' if policy == 'barrier' else f'-{policy}'
            with self.subTest(seed=run['seed'], policy=policy), gzip.open(
                    CAPTURES / f'{run["seed"]}{suffix}.csv.gz', 'rt', encoding='utf8') as stream:
                source = samples(stream, policy)
                nearest = float('inf')
                boundaries = [[] for _ in ROBOTS]
                limits = [r['finish'] for r in run['robots']]
                for i, row in enumerate(records):
                    stamp, raw, poses, _ = next(source)
                    ticks = [min(raw, n) for n in limits] if policy == 'barrier' else list(raw)
                    if i == 0:
                        origin = stamp
                    for j, step in enumerate(ticks):
                        if i == 0 or step != records[i-1][1][j]:
                            boundaries[j].append(i)
                    self.assertEqual(row[:2], [stamp-origin, ticks])
                    distance, a, b = closest(poses)
                    self.assertEqual(row[3:5], [ROBOTS.index(a), ROBOTS.index(b)])
                    self.assertAlmostEqual(row[2] / 1e6, distance - .30, delta=.00000051)
                    if distance < nearest:
                        nearest, k = distance, i
                    for j, name in enumerate(ROBOTS):
                        x, y, heading = row[5+j*3:8+j*3]
                        self.assertAlmostEqual(x / 1e5, poses[name][0], delta=.0000051)
                        self.assertAlmostEqual(y / 1e5, poses[name][1], delta=.0000051)
                        self.assertAlmostEqual(heading / 1e4, poses[name][2], delta=.000051)
                self.assertEqual(k, run['nearest'])
                self.assertEqual(run['steps'], sum(limits))
                self.assertEqual(records[-1][1], limits)
                self.assertNotEqual(records[-2][1], limits)
                self.assertGreaterEqual(list(source)[-1][0] - stamp, NS)
                for robot, observed in zip(run['robots'], boundaries, strict=True):
                    self.assertEqual(observed, robot['boundaries'])
                    self.assertEqual(len(observed), robot['finish']+1)
                    self.assertEqual(len(robot['cells']), robot['finish']+1)
                    for visit in robot['visits']:
                        t = visit['arrival_tick']
                        self.assertEqual(robot['cells'][t], run['tasks'][visit['task_id']])
                        self.assertLess(t, visit['end_tick'])
                        self.assertLessEqual(visit['end_tick'], robot['finish'])

    def test_first_robot_can_finish_last(self):
        # Intentionally asynchronous fixture. The longest path reaches home
        # before R1 finishes its short service. The parked tail is excluded.
        robots = [dict(robot_id=name, cells=[[i*3, 0]]*(n+1), finish_tick=n, visits=[])
                  for i, (name, n) in enumerate(zip(ROBOTS, (1, 3, 2)))]
        robots[0]['visits'] = [dict(task_id='A', arrival_tick=0, end_tick=1)]
        scene = dict(grid=['.......'], tasks=[dict(id='A', cell=[0, 0])], cell_size_m=.2)
        plan = dict(routes=robots, tick_s=1, makespan_ticks=3)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / '11-local.csv.gz'
            with gzip.open(path, 'wt', encoding='utf8', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(STEP_HEADER)
                for t, progress in enumerate([(0, 0, 0), (0, 1, 1), (0, 2, 2),
                                               (0, 3, 2), (1, 3, 2), (1, 3, 2)]):
                    writer.writerow([t*NS, *progress, 0, 0, 0, 0, 0,
                                     .6, 0, 0, 0, 0, 1.2, 0, 0, 0, 0])
            run = recording(11, tmp, policy='local', layout=(scene, plan))
            self.assertEqual(run['frames'][-1][0], 4*NS)
            self.assertEqual([r['boundaries'] for r in run['robots']],
                             [[0, 4], [0, 1, 2, 3], [0, 1, 2]])

    def test_cli_rejects_existing_output(self):
        with TemporaryDirectory() as tmp:
            target = Path(tmp) / 'replay.html'
            target.write_bytes(b'keep')
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as exc:
                main(['--html', str(target)])
            self.assertEqual(exc.exception.code, 2)
            self.assertEqual(target.read_bytes(), b'keep')
