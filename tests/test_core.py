"""Check joint assignment and ordering against exhaustive tiny schedules."""

from copy import deepcopy
from fractions import Fraction
from itertools import combinations_with_replacement, permutations
import random
import unittest

from task_allocation import solve


def robot(name, x, y=0, speed=1, skills=()):
    return dict(id=name, start=[x, y], speed_mps=speed, capabilities=list(skills))


def job(name, x, y=0, service=0, needs=()):
    return dict(id=name, cell=[x, y], service_s=service, requires=list(needs))


def oracle(data):
    """Floyd–Warshall, then all permutations with every possible robot split."""
    cells = [(x, y) for y, row in enumerate(data["grid"])
             for x, ch in enumerate(row) if ch == "."]
    inf = float("inf")
    d = {}
    for a in cells:
        for b in cells:
            steps = abs(a[0] - b[0]) + abs(a[1] - b[1])
            d[a, b] = steps if steps < 2 else inf
    for k in cells:
        for a in cells:
            for b in cells:
                d[a, b] = min(d[a, b], d[a, k] + d[k, b])

    robots, tasks = data["robots"], data["tasks"]
    width = Fraction(str(data.get("cell_size_m", 1)))
    best = None
    for order in permutations(tasks):
        # Equal cut positions encode idle robots, including the first or last.
        for split in combinations_with_replacement(range(len(tasks) + 1), len(robots) - 1):
            cuts = (0, *split, len(tasks))
            finish = []
            distance = 0
            for i, r in enumerate(robots):
                route = order[cuts[i]:cuts[i + 1]]
                if any(set(t["requires"]) - set(r["capabilities"]) for t in route):
                    break
                points = [tuple(r["start"])] + [tuple(t["cell"]) for t in route]
                if data.get("return_to_base"):
                    points.append(points[0])
                steps = sum(d[a, b] for a, b in zip(points, points[1:]))
                if steps == inf:
                    break
                distance += steps * width
                service = sum(Fraction(str(t["service_s"])) for t in route)
                finish.append(service + steps * width / Fraction(str(r["speed_mps"])))
            else:
                pair = (max(finish), distance)
                if best is None or pair < best:
                    best = pair
    return None if best is None else tuple(map(float, best))


class ExactTests(unittest.TestCase):
    def test_random_small_instances_against_independent_oracle(self):
        rng = random.Random(5127)
        for n in range(1, 6):
            for home in (False, True):
                grid = ["....", ".##.", "...."]
                points = [(x, y) for y, row in enumerate(grid)
                          for x, c in enumerate(row) if c == "."]
                robots = [
                    robot("R", *rng.choice(points), speed=1.25, skills=["pick"]),
                    robot("S", *rng.choice(points), speed=0.6, skills=["scan"]),
                    robot("T", *rng.choice(points), speed=0.4, skills=["scan", "pick"]),
                ]
                jobs = [job(str(i), *rng.choice(points), service=rng.choice([0, .2, 1.5]),
                            needs=rng.choice([(), ("scan",), ("pick",), ("scan", "pick")]))
                        for i in range(n)]
                data = dict(grid=grid, robots=robots, tasks=jobs,
                            return_to_base=home, cell_size_m=.2)
                with self.subTest(n=n, home=home):
                    result = solve(data)
                    opt = result["optimal"]
                    self.assertEqual((opt["makespan_s"], opt["total_distance_m"]), oracle(data))
                    self.assertLessEqual(opt["makespan_s"], result["greedy"]["makespan_s"])

    def test_order_matters_even_with_one_robot(self):
        data = dict(grid=["...."], robots=[robot("R", 2)],
                    tasks=[job(str(i), i, service=.5) for i in (0, 1, 3)])
        report = solve(data)
        self.assertEqual(report["greedy"]["routes"][0]["tasks"], ["1", "0", "3"])
        self.assertEqual(report["optimal"]["routes"][0]["tasks"], ["3", "1", "0"])
        self.assertEqual(report["optimal"]["makespan_s"], 5.5)
        self.assertEqual(report["savings_s"], 1)
        self.assertAlmostEqual(report["savings_percent"], 100 / 6.5)

    def test_fleet_distance_tie_break_requires_a_second_pass(self):
        # B can finish the move faster but must drive 8 times as far. C sets
        # the deadline, so picking A still achieves the global optimum.
        data = dict(grid=[".........."],
                    robots=[robot("A", 0, skills=["move"]), robot("B", 9, speed=10, skills=["move"]),
                            robot("C", 5, skills=["test"])],
                    tasks=[job("M", 1, needs=["move"]), job("T", 5, service=10, needs=["test"])])
        result = solve(data)["optimal"]
        self.assertEqual(result["makespan_s"], 10)
        self.assertEqual(result["total_distance_m"], 1)
        self.assertEqual([r["tasks"] for r in result["routes"]], [["M"], [], ["T"]])

    def test_greedy_nearest_can_lose_to_speed(self):
        data = dict(grid=["......."], robots=[robot("slow", 0), robot("fast", 6, speed=4)],
                    tasks=[job("sample", 2)])
        result = solve(data)
        self.assertEqual(result["greedy"]["makespan_s"], 2)
        self.assertEqual(result["optimal"]["makespan_s"], 1)
        self.assertEqual(result["optimal"]["routes"][0]["path"], [[0, 0]])
        self.assertEqual(result["savings_percent"], 50)

    def test_return_leg_can_change_assignment(self):
        data = dict(grid=["....."], robots=[robot("A", 0, skills=["lift"]),
                                          robot("B", 4, skills=["lift", "scan"])],
                    tasks=[job("lift", 3, needs=["lift"]),
                           job("scan", 4, service=3, needs=["scan"])])
        for home in (False, True):
            data["return_to_base"] = home
            opt = solve(data)["optimal"]
            self.assertEqual((opt["makespan_s"], opt["total_distance_m"]), oracle(data))
            self.assertEqual(opt["routes"][0]["tasks"], [] if home else ["lift"])

    def test_obstacle_and_service_timing(self):
        data = dict(grid=[".#.", "..."], cell_size_m=.25, return_to_base=True,
                    robots=[robot("R", 0, speed=.5)],
                    tasks=[job("A", 2, service=1.5), job("B", 2, service=.5)])
        route = solve(data)["optimal"]["routes"][0]
        self.assertEqual(route["path"][:5], [[0, 0], [0, 1], [1, 1], [2, 1], [2, 0]])
        self.assertEqual(route["path"][-1], [0, 0])
        self.assertEqual(route["visits"], [
            dict(task_id="A", arrival_s=2, finish_s=3.5, path_index=4),
            dict(task_id="B", arrival_s=3.5, finish_s=4, path_index=4),
        ])
        self.assertEqual((route["travel_s"], route["service_s"], route["finish_s"]), (4, 2, 6))

    def test_disconnected_components_can_be_served_locally(self):
        data = dict(grid=["..#.."], robots=[robot("L", 0), robot("R", 4)],
                    tasks=[job("a", 1), job("b", 3)])
        for home in (False, True):
            data["return_to_base"] = home
            result = solve(data)["optimal"]
            self.assertEqual((result["makespan_s"], result["total_distance_m"]), oracle(data))
            self.assertEqual([r["tasks"] for r in result["routes"]], [["a"], ["b"]])

    def test_ties_are_reproducible_under_input_reordering(self):
        data = dict(grid=["..."], robots=[robot("B", 1), robot("A", 1)],
                    tasks=[job("Y", 2), job("X", 0)])
        original = deepcopy(data)
        first = solve(data)
        self.assertEqual(data, original)
        self.assertEqual(first["greedy"]["routes"][1]["tasks"], ["X"])
        data["robots"].reverse()
        data["tasks"].reverse()
        second = solve(data)
        for key in ("greedy", "optimal"):
            self.assertEqual(first[key]["routes"], second[key]["routes"][::-1])

    def test_no_percentage_for_zero_baseline(self):
        report = solve(dict(grid=["."], robots=[robot("R", 0)], tasks=[job("A", 0)]))
        self.assertEqual(report["savings_s"], 0)
        self.assertIsNone(report["savings_percent"])
        self.assertEqual(report["optimal"]["routes"][0]["visits"][0]["path_index"], 0)


class ValidationTests(unittest.TestCase):
    def test_unreachable_and_capability_constraints_cannot_be_combined_across_robots(self):
        data = dict(grid=["..#.."], robots=[robot("A", 0, skills=["lift"]),
                                          robot("B", 4, skills=["lift", "scan"])],
                    tasks=[job("blocked", 1, needs=["lift", "scan"])])
        with self.assertRaisesRegex(ValueError, "blocked"):
            solve(data)

    def test_bad_grid_coordinates_and_size_limits(self):
        data = dict(grid=[".."], robots=[robot("R", 0)], tasks=[job("A", 1)])
        for patch in (
            {"grid": []}, {"grid": ["..", "."]}, {"grid": ["x."]}, {"grid": [".#"]},
            {"grid": ["#" + "."]}, {"grid": ["." * 4097]},
            {"robots": []}, {"tasks": []}, {"robots": [robot(str(i), 0) for i in range(7)]},
            {"tasks": [job(str(i), 0) for i in range(13)]},
            {"tasks": [job("A", True)]}, {"robots": [robot("R", -1)]},
            {"robots": [robot("R", 0.0)]}, {"tasks": [job("A", 2)]},
            {"return_to_base": "false"}, {"cell_size": 1},
        ):
            with self.subTest(fields=list(patch)), self.assertRaises(ValueError):
                solve({**data, **patch})

    def test_invalid_names_duplicates_units_and_capabilities(self):
        data = dict(grid=[".."], robots=[robot("R", 0)], tasks=[job("A", 1)])
        for patch in (
            {"robots": [robot("R", 0)] * 2}, {"tasks": [job("A", 0)] * 2},
            {"tasks": [job("bad\nid", 0)]}, {"robots": [robot(" ", 0)]},
            {"robots": [robot("R", 0, skills=["x", "x"])]},
            {"tasks": [dict(job("A", 1), requires="lift")]},
            {"tasks": [dict(job("A", 0), duration=2)]}, {"tasks": [{"id": "Q"}]},
            {"cell_size_m": True}, {"cell_size_m": 0}, {"cell_size_m": "1"},
            {"robots": [robot("R", 0, speed=float("inf"))]},
            {"robots": [robot("R", 0, speed=0)]}, {"tasks": [job("A", 0, service=-1)]},
            {"tasks": [job("A", 1, service=float("nan"))]},
        ):
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                solve({**data, **patch})
