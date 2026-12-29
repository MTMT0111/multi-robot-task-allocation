"""Replay extended departures and cross-check the blocking-pair certificates."""

from contextlib import redirect_stderr, redirect_stdout
import csv
from io import StringIO
import json
from math import sqrt
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from task_allocation import solve
from task_allocation.traffic import _closest, _motion, _tracks
from tools.extended_delays import main
from tools.sweep import layouts


DOCS = Path(__file__).resolve().parents[1] / "docs"


def read(name):
    with (DOCS / name).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


class ExtendedDelays(unittest.TestCase):
    def test_cli_recreates_table_and_costs(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "extended.csv"
            output = StringIO()
            with redirect_stdout(output):
                main(["--csv", str(path)])
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                main(["--csv", str(path)])
            self.assertEqual(path.read_bytes(), (DOCS / "extended.csv").read_bytes())
        results = json.loads(output.getvalue())
        self.assertEqual(set(results), {"60", "120"})
        for summary in results.values():
            self.assertEqual(summary, dict(
                layouts=21, resolved=18, unresolved_seeds=[11, 63, 83],
                resolved_baseline_s=1316, resolved_finish_s=1605, resolved_extra_s=289,
                resolved_same_finish=1, median_extra_s=13, max_extra_s=45, fleet_delay_s=463))

    def test_both_bounds_cover_exactly_the_original_unresolved_set(self):
        seeds = [r["seed"] for r in read("traffic.csv") if r["status"] == "infeasible_within_bound"]
        rows = read("extended.csv")
        self.assertCountEqual([(r["seed"], r["max_delay_s"]) for r in rows],
                              [(s, t) for s in seeds for t in ("60", "120")])
        for seed in seeds:
            short, long = [r for r in rows if r["seed"] == seed]
            self.assertEqual({**short, "max_delay_s": "120"}, long)
            if short["status"] == "resolved":
                self.assertGreaterEqual(float(short["coordinated_min_m"]), .35)
                waits = [float(short[f"R{i}_delay_s"]) for i in range(1, 4)]
                self.assertTrue(12 < max(waits) <= 60)
                self.assertEqual(sum(waits), float(short["total_delay_s"]))
                self.assertEqual(short["blocking_pair"], "")
            else:
                self.assertEqual(short["coordinated_s"], "")
                self.assertTrue(short["blocking_pair"])

    def test_sampled_certificates_against_continuous_closest_approach(self):
        # Recompute the best possible clearance on the half-second lag grid
        # using exact segment minima independent of the quarter-second samples.
        cases = {int(r["seed"]): r for r in read("extended.csv") if r["blocking_pair"]}
        self.assertEqual({s: r["blocking_pair"] for s, r in cases.items()},
                         {11: "R2/R3", 63: "R2/R3", 83: "R1/R2"})
        for seed, scene in layouts():
            if seed not in cases:
                continue
            row = cases[seed]
            _, scale, tracks = _tracks(scene, solve(scene)["optimal"])
            motions = {r.robot: _motion(r, hz=2, unit=2) for r in tracks}
            a, b = (motions[name] for name in row["blocking_pair"].split("/"))
            peak = max(_closest(a, b, k).squared for k in range(-b.duration, a.duration + 1))
            best = sqrt(peak) * float(scale) / 2
            self.assertAlmostEqual(best, float(row["witness_peak_m"]), places=6)
            self.assertLessEqual(best + .05, float(row["any_delay_upper_m"]))
            self.assertLess(float(row["any_delay_upper_m"]), .35)
