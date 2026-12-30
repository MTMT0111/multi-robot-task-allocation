"""Replay the three repairs and independently check every reserved edge pair."""

from contextlib import redirect_stderr, redirect_stdout
import csv
import io
from itertools import combinations
import json
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from task_allocation import solve
from task_allocation.replan import replan
from tools.replan_study import case, main, waits
from tools.sweep import layouts


DOCS = Path(__file__).resolve().parents[1] / 'docs'


class RouteStudy(unittest.TestCase):
    def test_gazebo_input_and_whole_step_separation(self):
        scenes = dict(layouts())
        changed = []
        for seed, finish, minimum in [(11, 66, .4), (63, 56, .2 * 5**.5), (83, 78, .4)]:
            with self.subTest(seed=seed):
                scene, plan = case(seed)
                self.assertEqual(scene, scenes[seed])
                original = solve(scene)['optimal']
                self.assertEqual(plan, replan(scene, original, separation_m=.4))
                self.assertEqual(plan['status'], 'feasible')
                self.assertEqual(plan['makespan_ticks'], finish)
                self.assertEqual(original['makespan_s'], finish)
                self.assertAlmostEqual(plan['total_distance_m'], original['total_distance_m'])
                self.assertEqual(plan['total_wait_ticks'], 16 if seed == 83 else 0)
                jobs = {t['id']: t for t in scene['tasks']}
                paths = []
                for old, new in zip(original['routes'], plan['routes'], strict=True):
                    self.assertEqual(old['robot_id'], new['robot_id'])
                    self.assertEqual(old['tasks'], new['tasks'])
                    path = new['cells']
                    self.assertEqual(len(path), new['finish_tick'] + 1)
                    self.assertEqual(path[0], old['path'][0])
                    self.assertEqual(path[-1], path[0])
                    self.assertTrue(all(dist(a, b) <= 1 for a, b in zip(path, path[1:])))
                    self.assertTrue(all(scene['grid'][y][x] == '.' for x, y in path))
                    paths.append(path + [path[-1]] * (finish - new['finish_tick']))
                    for first, last in zip(old['visits'], new['visits'], strict=True):
                        task = jobs[last['task_id']]
                        self.assertEqual(first['task_id'], task['id'])
                        lo, hi = last['arrival_tick'], last['end_tick']
                        self.assertEqual(hi-lo, task['service_s'])
                        self.assertEqual(path[lo:hi+1], [task['cell']] * (hi-lo+1))
                        if lo != first['arrival_s']:
                            changed.append((seed, task['id'], first['arrival_s'], lo))
                    holds = {(24, 20): 2, (24, 17): 14} if (
                        seed == 83 and new['robot_id'] == 'R2') else {}
                    self.assertEqual(waits(new), holds)
                # Each edge joins adjacent integer grid points or is a hold.
                # Any intersection or closest approach occurs at endpoints.
                closest = min(dist(x, y) for a, b in combinations(paths, 2)
                              for t in range(finish) for x in a[t:t+2] for y in b[t:t+2])
                self.assertAlmostEqual(closest * scene['cell_size_m'], minimum)
                self.assertAlmostEqual(plan['min_sweep_separation_m'], minimum)
        self.assertEqual(changed, [(83, 'D', 27, 43)])
        with self.assertRaises(ValueError):
            case(100)

    def test_rebuild_figure_and_arrivals(self):
        with TemporaryDirectory() as tmp:
            table, figure = Path(tmp) / 'table.csv', Path(tmp) / 'plan.svg'
            out = io.StringIO()
            with redirect_stdout(out):
                main(['--csv', str(table), '--svg', str(figure)])
            self.assertEqual(table.read_bytes(), (DOCS / 'replanned.csv').read_bytes())
            self.assertEqual(figure.read_bytes(), (DOCS / 'replanned.svg').read_bytes())
            rows = json.loads(out.getvalue())
            self.assertEqual([r['seed'] for r in rows], [11, 63, 83])
            self.assertEqual([r['original_closest_s'] for r in rows], [14, 18.5, 41])
            self.assertEqual([r['original_min_m'] for r in rows], [0, .2, 0])
            with table.open(encoding='utf-8', newline='') as f:
                values = list(csv.DictReader(f))
            self.assertEqual(values[-1]['D_arrival_tick'], '43')
            self.assertEqual(values[-1]['R2_return_tick'], '60')
            labels = ' '.join(ElementTree.parse(figure).getroot().itertext())
            for label in ('Seed 11', 'Seed 63', 'Seed 83', '27 → 43', '2 + 14 = 16 ticks'):
                self.assertIn(label, labels)

    def test_existing_or_aliased_outputs_are_rejected_before_writing(self):
        with TemporaryDirectory() as tmp:
            old, fresh = Path(tmp) / 'old', Path(tmp) / 'fresh'
            old.write_bytes(b'original')
            for table, figure in [(old, fresh), (fresh, old), (fresh, fresh)]:
                with self.assertRaises(SystemExit) as exc, redirect_stderr(io.StringIO()):
                    main(['--csv', str(table), '--svg', str(figure)])
                self.assertEqual(exc.exception.code, 2)
                self.assertFalse(fresh.exists())
                self.assertEqual(old.read_bytes(), b'original')
