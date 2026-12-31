"""Cross-check the paired comparisons and offline player against recorded frames."""

from contextlib import redirect_stderr
import csv
from hashlib import sha256
from io import StringIO
from itertools import combinations
import json
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile

from tools import factor_player, factors


DOCS = Path(__file__).resolve().parents[1]/'docs'


def table(name):
    with (DOCS/name).open(encoding='utf8', newline='') as f:
        return list(csv.DictReader(f))


class FactorTests(unittest.TestCase):
    def test_all_replays_and_crossing_times(self):
        with ZipFile(DOCS/'factors.zip') as z:
            self.assertEqual(z.namelist(), ['factors.html'])
            page = z.read('factors.html').decode('utf8')
        self.assertIn("default-src 'none'", page)
        self.assertNotIn('https://', page)
        data = json.loads(page.split('const {grid,paths,runs,traces}=')[1].split(';', 1)[0])
        results = {(int(r['world_seed']), r['policy']): r for r in table('factors.csv')}
        self.assertEqual(len(results), 12)
        hashes = {}
        n = 0
        for seed, policy, raw in factors.recordings():
            with self.subTest(world=seed, policy=policy):
                key = sha256(raw).hexdigest()
                hashes.setdefault(policy, set()).add(key)
                self.assertEqual(data['runs'][str(seed)][policy], key)
                trace = data['traces'][key]
                frames = trace['frames']
                row = results.pop((seed, policy))
                self.assertEqual(row['layout'], '63')
                self.assertEqual(row['closest_pair'], 'R2/R3')
                self.assertEqual(int(row['order']), factors.ORDERS[seed].index(policy)+1)
                nearest = (float('inf'),)
                clear = ready = resume = None
                for i, frame in enumerate(csv.DictReader(StringIO(raw.decode('utf8')))):
                    n += 1
                    stamp = int(frame['stamp_ns'])
                    if not i:
                        start = stamp
                    self.assertEqual(stamp-start, i*20_000_000)
                    t = i*20
                    points = [(float(frame[r+'_x_m']), float(frame[r+'_y_m']))
                              for r in ('R1', 'R2', 'R3')]
                    gap, a, b = min((dist(points[a], points[b])-.3, a, b)
                                    for a, b in combinations(range(3), 2))
                    nearest = min(nearest, (gap, i))
                    if i < len(frames):
                        self.assertEqual(frames[i][:4], [t, round(gap*1e6), a, b])
                        for j, p in enumerate(points):
                            self.assertEqual(frames[i][5+4*j:7+4*j], [round(x*1e5) for x in p])
                    if frame['R2_steps'] == '43' and clear is None:
                        clear = t
                    if frame['R3_steps'] == '43' and resume is None:
                        if ready is None:
                            ready = t
                        if float(frame['R3_v_m_s']) or float(frame['R3_w_rad_s']):
                            resume = t
                self.assertEqual(i+1, int(row['frames']))
                self.assertEqual(len(frames)+50, i+1)
                self.assertEqual(frames[-1][0]/1000, float(row['elapsed_s']))
                self.assertEqual(nearest[1], trace['nearest'])
                self.assertAlmostEqual(nearest[0], float(row['min_body_gap_m']), delta=.000001)
                self.assertLess(ready, frames[trace['nearest']][0])
                self.assertLess(frames[trace['nearest']][0], clear)
                self.assertEqual(resume-clear, 180 if row['delay'] == '1' else 20)
                self.assertEqual((ready, resume), (trace['ready'], trace['resume']))
                self.assertEqual(ready/1000, float(row['R3_step43_s']))
                self.assertEqual(clear/1000, float(row['R2_step43_s']))
                self.assertEqual(resume/1000, float(row['R3_step44_command_s']))
                self.assertEqual((resume-ready-20)/1000, float(row['R3_blocked_s']))
        self.assertFalse(results)
        self.assertEqual(n, 50640)
        self.assertEqual(len(data['traces']), 4)
        self.assertEqual([len(group) for group in hashes.values()], [1]*4)

    def test_deltas_change_only_one_input_at_a_time(self):
        rows = {(r['world_seed'], r['policy']): r for r in table('factors.csv')}
        differences = table('factor-deltas.csv')
        self.assertEqual(len(differences), 12)
        expected = {(str(s), old, new) for s in (42, 314, 2026) for old, new in
                    [('local', 'delay'), ('offset', 'stress'),
                     ('local', 'offset'), ('delay', 'stress')]}
        for row in differences:
            seed, old, new = (row[k] for k in ('world_seed', 'before', 'after'))
            expected.remove((seed, old, new))
            a, b = rows[seed, old], rows[seed, new]
            changed = row['changed']
            fixed = 'offset' if changed == 'delay' else 'delay'
            self.assertEqual((a[changed], b[changed]), ('0', '1'))
            self.assertEqual(a[fixed], b[fixed])
            for name, value in row.items():
                if name.startswith('delta_'):
                    key = name[6:]
                    self.assertAlmostEqual(float(value), float(b[key])-float(a[key]))
            if changed == 'delay':
                self.assertEqual(float(row['delta_min_body_gap_m']), 0.)
                self.assertEqual(float(row['delta_R3_blocked_s']), .16)
            else:
                self.assertEqual(float(row['delta_min_body_gap_m']), -.005484)
        self.assertFalse(expected)

    def test_missing_or_duplicate_condition_is_rejected(self):
        rows = [dict(world_seed=seed, policy=policy)
                for seed in factors.ORDERS for policy in factors.FACTORS]
        for invalid in (rows[:-1], rows+[rows[-1]], rows[:-1]+[rows[0]]):
            with self.assertRaisesRegex(ValueError, 'one result'):
                list(factors.contrasts(invalid))

    def test_unverified_recording_is_rejected(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            info = json.loads((factors.ARCHIVE/'source.json').read_text(encoding='utf8'))
            name = info['trace_files']['42-local']
            (root/name).write_bytes((factors.ARCHIVE/name).read_bytes())
            info['csv_sha256']['42-local'] = '0'*64
            path = root/'source.json'
            path.write_text(json.dumps(info), encoding='utf8')
            with self.assertRaisesRegex(ValueError, 'Changed CSV'):
                next(factors.recordings(root))
            del info['trace_files']['314-delay']
            path.write_text(json.dumps(info), encoding='utf8')
            with self.assertRaisesRegex(ValueError, 'Incomplete'):
                next(factors.recordings(root))

    def test_output_paths_are_protected(self):
        with TemporaryDirectory() as tmp:
            saved = Path(tmp)/'test.zip'
            saved.write_bytes(b'keep')
            other = str(Path(tmp)/'new')
            for run, args in [(factor_player.main, [str(saved)]),
                              (factors.main, ['--deltas', str(saved)]),
                              (factors.main, ['--deltas', other, '--svg', other])]:
                with self.assertRaises(SystemExit) as error, redirect_stderr(StringIO()):
                    run(args)
                self.assertEqual(error.exception.code, 2)
            self.assertEqual(saved.read_bytes(), b'keep')
            self.assertFalse(Path(other).exists())
