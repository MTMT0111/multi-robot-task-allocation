"""Check the offline payload against each original, synchronized CSV stream."""

from contextlib import redirect_stderr
import gzip
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.gazebo.control import NS, ROBOTS, closest
from experiments.gazebo.replay import CAPTURES, samples
from tools.fleet_player import main, render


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
        self.assertEqual([r['seed'] for r in self.runs], [11, 63, 83])

    def test_every_frame_and_first_completion(self):
        for run in self.runs:
            records = run['frames']
            with self.subTest(seed=run['seed']), gzip.open(
                    CAPTURES / f'{run["seed"]}.csv.gz', 'rt', encoding='utf8') as stream:
                source = samples(stream)
                nearest = float('inf')
                boundaries = []
                for i, row in enumerate(records):
                    stamp, tick, poses, _ = next(source)
                    if i == 0:
                        origin = stamp
                    if tick == len(boundaries):
                        boundaries.append(i)
                    self.assertEqual(row[:2], [stamp-origin, tick])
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
                self.assertEqual(boundaries, run['boundaries'])
                self.assertEqual(boundaries[run['planned']], len(records)-1)
                self.assertEqual(records[-1][1], run['planned'])
                self.assertEqual(list(source)[-1][0] - stamp, NS)
                for robot in run['robots']:
                    self.assertEqual(len(robot['cells']), robot['finish']+1)
                    for visit in robot['visits']:
                        t = visit['arrival_tick']
                        self.assertEqual(robot['cells'][t], run['tasks'][visit['task_id']])
                        self.assertLess(t, visit['end_tick'])
                        self.assertLessEqual(visit['end_tick'], robot['finish'])

    def test_cli_rejects_existing_output(self):
        with TemporaryDirectory() as tmp:
            target = Path(tmp) / 'replay.html'
            target.write_bytes(b'keep')
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as exc:
                main(['--html', str(target)])
            self.assertEqual(exc.exception.code, 2)
            self.assertEqual(target.read_bytes(), b'keep')
