"""Independently check the published comparison against all nine pose logs."""

import csv
from gzip import open as gzopen
from itertools import combinations
from math import dist
from pathlib import Path
import unittest

from experiments.gazebo.control import ROBOTS, NS
from tools.coordination import recordings
from tools.replan_study import case


class ComparisonTests(unittest.TestCase):
    def test_every_robot_and_job_timestamp(self):
        with (Path(__file__).resolve().parents[1]/'docs/coordination.csv').open(encoding='utf8') as f:
            results = {(int(row['seed']), row['policy']): row for row in csv.DictReader(f)}
        self.assertEqual(len(results), 9)
        for seed, policy, path in recordings():
            with self.subTest(seed=seed, policy=policy):
                row = results.pop((seed, policy))
                scene, plan = case(seed)
                jobs = {j['id']: j for j in scene['tasks']}
                timeline = {r: {} for r in ROBOTS}
                minimum = float('inf')
                with gzopen(path, 'rt', encoding='utf8', newline='') as f:
                    for i, frame in enumerate(csv.DictReader(f)):
                        stamp = int(frame['stamp_ns'])
                        if not i:
                            start = stamp
                        self.assertEqual(stamp, start+i*20_000_000)
                        positions = []
                        for r in ROBOTS:
                            step = int(frame['completed_ticks'] if policy == 'barrier' else frame[r+'_steps'])
                            timeline[r].setdefault(step, stamp-start)
                            positions.append((float(frame[r+'_x_m']), float(frame[r+'_y_m'])))
                        minimum = min(minimum, *(dist(a, b) for a, b in combinations(positions, 2)))
                self.assertEqual(i+1, int(row['frames']))
                self.assertAlmostEqual(minimum-.30, float(row['min_body_gap_m']), delta=.00001)
                self.assertGreaterEqual(float(row['min_body_gap_m']), .05)
                self.assertGreater(float(row['min_wall_gap_m']), 0.)
                self.assertEqual((stamp-start-NS)/NS, float(row['elapsed_s']))
                for route in plan['routes']:
                    r = route['robot_id']
                    stamps = timeline[r]
                    self.assertEqual(stamps[route['finish_tick']]/NS, float(row[r+'_home_s']))
                    for visit in route['visits']:
                        t = stamps[visit['arrival_tick']]
                        name = visit['task_id']
                        self.assertEqual(float(row[name+'_start_s']), t/NS)
                        self.assertGreaterEqual(stamps[visit['end_tick']]-t, jobs[name]['service_s']*NS)
        self.assertFalse(results)

    def test_saved_time_and_service_tradeoffs(self):
        with (Path(__file__).resolve().parents[1]/'docs/coordination.csv').open(encoding='utf8') as f:
            rows = list(csv.DictReader(f))
        base = {r['seed']: r for r in rows if r['policy'] == 'barrier'}
        for row in rows:
            ref = base[row['seed']]
            expected = float(ref['elapsed_s'])-float(row['elapsed_s'])
            self.assertAlmostEqual(float(row['saved_s']), expected)
            self.assertAlmostEqual(float(row['saved_pct']), 100*expected/float(ref['elapsed_s']), delta=.00051)
            self.assertEqual(row['later_jobs'], ''.join(job for job in 'ABCDEFG'
                             if float(row[job+'_start_s']) > float(ref[job+'_start_s'])))
