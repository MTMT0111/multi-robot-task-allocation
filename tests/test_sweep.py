"""Keep all redeployments reproducible, including ties and distance increases."""

import io
from statistics import median
import unittest

from tools.sweep import PILLARS, export, layouts, records


class TaskRelocation(unittest.TestCase):
    def test_locations_remain_distinct_and_free(self):
        for seed, scene in layouts():
            with self.subTest(seed=seed):
                cells = [tuple(t['cell']) for t in scene['tasks']]
                self.assertEqual(len(set(cells)), 7)
                self.assertTrue(all(scene['grid'][y][x] == '.' for x, y in cells))
                self.assertFalse(set(cells) & {tuple(r['start']) for r in scene['robots']})

    def test_all_results(self):
        rows = list(records())
        self.assertEqual([r['seed'] for r in rows], list(range(100)))
        self.assertEqual(sum(r['saved_s'] > 0 for r in rows), 93)
        self.assertEqual(sum(r['saved_s'] == 0 for r in rows), 7)
        self.assertEqual(sum(r['optimal_m'] > r['nearest_m'] for r in rows), 81)
        self.assertEqual(median(r['saved_s'] for r in rows), 16)
        out = io.StringIO()
        export(rows, out)
        expected = (PILLARS.parents[1]/'docs/sweep.csv').read_text(encoding='utf-8')
        self.assertEqual(out.getvalue(), expected)
