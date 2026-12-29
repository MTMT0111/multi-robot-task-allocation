"""Replay both public artifacts and independently enumerate the launch grid."""

from contextlib import redirect_stderr, redirect_stdout
import csv
from functools import cache
import io
from itertools import combinations, product
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from task_allocation import solve
from tools.sweep import layouts
from tools.traffic_study import main


DOCS = Path(__file__).resolve().parents[1] / "docs"


def half_steps(route, services):
    """Return track coordinates in 10 cm units at every half second."""
    holds = {v["path_index"]: services[v["task_id"]] for v in route["visits"]}
    cells = []
    for i, cell in enumerate(route["path"]):
        cells.extend([cell] * (1 + holds.get(i, 0)))
    points = []
    for (x, y), (a, b) in zip(cells, cells[1:]):
        points.extend([(2*x, 2*y), (x+a, y+b)])
    x, y = cells[-1]
    return points + [(2*x, 2*y)]


def enumerate_starts(routes, tasks):
    """Oracle specific to these 1 s edges, integer holds and integer departures.

    Within each second the relative motion is stationary, axial at one or
    two cells/s, or diagonal at one cell/s along both axes. From integer
    offsets the closest point therefore lies on a half-second boundary.
    """
    services = {task["id"]: int(task["service_s"]) for task in tasks}
    tracks = [half_steps(r, services) for r in routes]

    @cache
    def conflict(i, j, lag):
        a, b = tracks[i], tracks[j]
        # Hold starts before departure and final cells after completion.
        for k in range(min(0, 2*lag), max(len(a), len(b) + 2*lag)):
            x, y = a[min(max(0, k), len(a)-1)]
            u, v = b[min(max(0, k-2*lag), len(b)-1)]
            if (x-u)**2 + (y-v)**2 < 3.5**2:
                return True
        return False

    pairs = list(combinations(range(3), 2))
    candidates = []
    for d in product(range(13), repeat=3):
        if any(conflict(i, j, d[j]-d[i]) for i, j in pairs):
            continue
        finish = max((len(track)-1)//2 + wait for track, wait in zip(tracks, d))
        candidates.append((finish, sum(d), d))
    return min(candidates, default=None)


class TrafficStudy(unittest.TestCase):
    def test_cli_rebuilds_both_files(self):
        with TemporaryDirectory() as tmp:
            svg, table = Path(tmp) / "figure.svg", Path(tmp) / "table.csv"
            out = io.StringIO()
            with redirect_stdout(out):
                main(["--svg", str(svg), "--csv", str(table)])
            self.assertEqual(json.loads(out.getvalue()), {
                "layouts": 100, "already_clear": 36, "resolved": 43,
                "infeasible_within_bound": 21, "resolved_same_finish": 16,
                "resolved_later": 27, "resolved_median_extra_s": 2,
                "resolved_max_extra_s": 11, "example_seed": 3,
            })
            self.assertEqual(table.read_bytes(), (DOCS / "traffic.csv").read_bytes())
            self.assertEqual(svg.read_bytes(), (DOCS / "traffic.svg").read_bytes())
            labels = " ".join(ElementTree.parse(svg).getroot().itertext())
            for fact in ("Seed 3", "Conflict at 18 s", "R1 +9 s", "0.424 m at 17.5 s", "71 s"):
                self.assertIn(fact, labels)

    def test_no_overwrite_or_stray_second_file(self):
        with TemporaryDirectory() as tmp:
            old, new = Path(tmp) / "old", Path(tmp) / "new"
            old.write_bytes(b"original")
            for svg, table in [(old, new), (new, old), (new, new)]:
                with self.assertRaises(SystemExit) as error, redirect_stderr(io.StringIO()):
                    main(["--svg", str(svg), "--csv", str(table)])
                self.assertEqual(error.exception.code, 2)
                self.assertEqual(old.read_bytes(), b"original")
                self.assertFalse(new.exists())

    def test_every_layout_against_exhaustive_half_step_oracle(self):
        with (DOCS / "traffic.csv").open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        for (seed, scene), row in zip(layouts(), rows, strict=True):
            with self.subTest(seed=seed):
                self.assertEqual(int(row["seed"]), seed)
                self.assertEqual(scene["cell_size_m"], .2)
                self.assertTrue(all(r["speed_mps"] == .2 for r in scene["robots"]))
                self.assertTrue(all(t["service_s"] % 1 == 0 for t in scene["tasks"]))
                plan = solve(scene)["optimal"]
                self.assertEqual(float(row["baseline_s"]), plan["makespan_s"])
                clear = float(row["baseline_min_m"]) >= .35
                self.assertEqual(clear, int(row["conflict_pairs"]) == 0)
                best = enumerate_starts(plan["routes"], scene["tasks"])
                waits = [row[f'R{i}_delay_s'] for i in range(1, 4)]
                if best is None:
                    self.assertEqual(row["status"], "infeasible_within_bound")
                    self.assertFalse(any(waits + [row["coordinated_s"], row["extra_s"],
                                                  row["coordinated_min_m"]]))
                else:
                    self.assertEqual(row["status"], "already_clear" if clear else "resolved")
                    self.assertEqual(tuple(map(float, waits)), best[2])
                    self.assertEqual(float(row["coordinated_s"]), best[0])
                    self.assertEqual(float(row["extra_s"]), best[0] - plan["makespan_s"])
                    self.assertGreaterEqual(float(row["coordinated_min_m"]), .35)
