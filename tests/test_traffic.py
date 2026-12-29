"""Continuous path counterexamples and an independent small-grid delay oracle."""

from contextlib import redirect_stderr, redirect_stdout
from decimal import Decimal
from io import StringIO
from itertools import combinations, product
import json
from math import dist, sqrt
from pathlib import Path
import unittest
from unittest.mock import patch

from task_allocation import solve, traffic
from task_allocation.traffic import coordinate, main, waypoints


def scene(*legs, grid=None):
    """Give each robot a distinct skill so the assignment is forced."""
    robots, tasks = [], []
    for name, start, end, speed, service in legs:
        robots.append(dict(id=name, start=start, speed_mps=speed, capabilities=[name]))
        if end is not None:
            tasks.append(dict(id=name, cell=end, service_s=service, requires=[name]))
    return dict(grid=grid or ["....."] * 5, robots=robots, tasks=tasks)


def check(data, **settings):
    return coordinate(data, solve(data)["optimal"], **settings)


class ClosestApproachTests(unittest.TestCase):
    def test_opposite_edge_swap_even_at_unequal_speeds(self):
        data = scene(("A", [0, 0], [1, 0], 1, 0), ("B", [1, 0], [0, 0], 2, 0))
        result = check(data, radius=.01)
        event = result["baseline"]["closest"]
        self.assertEqual(event["time_s"], 1 / 3)
        self.assertEqual(event["distance_m"], 0)
        self.assertEqual(event["positions_m"], [[5 / 6, .5], [5 / 6, .5]])
        self.assertEqual(result["status"], "infeasible_within_bound")
        self.assertIsNone(result["coordinated"])

    def test_crossing_minimum_between_all_waypoints(self):
        data = scene(("A", [0, 1], [2, 1], 1, 0), ("B", [1, 0], [1, 2], 2, 0))
        # d² = (t - 1)² + (2t - 1)². At every waypoint d >= .5.
        result = check(data, radius=.23, step=.25, max_delay=.49)
        hit = result["baseline"]["closest"]
        self.assertEqual(hit["time_s"], .6)
        self.assertEqual(hit["positions_m"], [[1.1, 1.5], [1.5, 1.7]])
        self.assertAlmostEqual(hit["distance_m"], sqrt(.2))
        self.assertEqual(result["baseline"]["conflicts"], [hit])
        self.assertEqual(result["coordinated"]["delays_s"], {"A": .25, "B": 0})
        self.assertEqual(result["coordinated"]["conflicts"], [])

    def test_exact_tangency_even_with_margin(self):
        data = scene(("A", [0, 0], [1, 0], 1, 0), ("B", [0, 1], [1, 1], 1, 0))
        data["cell_size_m"] = .3
        tangent = check(data, radius=.1, margin=.1)
        self.assertTrue(tangent["baseline"]["safe"])
        self.assertEqual(tangent["coordinated"]["total_delay_s"], 0)
        over = check(data, radius=.1, margin=Decimal(".10000000000000000001"))
        self.assertIsNone(over["coordinated"])

    def test_service_at_base_and_repeated_index(self):
        data = scene(("A", [1, 1], [2, 1], 1, 0), ("B", [1, 0], [1, 2], 1, 0))
        data["tasks"].extend([
            dict(id="L", cell=[1, 1], service_s=.5, requires=["A"]),
            dict(id="M", cell=[1, 1], service_s=1, requires=["A"]),
        ])
        plan = solve(data)["optimal"]
        self.assertEqual(waypoints(data, plan)["A"], [
            [0, 1.5, 1.5], [.5, 1.5, 1.5], [1.5, 1.5, 1.5], [2.5, 2.5, 1.5]])
        result = coordinate(data, plan, radius=.15)
        self.assertEqual(result["baseline"]["closest"]["time_s"], 1)
        self.assertEqual(result["coordinated"]["delays_s"], {"A": 0, "B": 1})
        shifted = waypoints(data, plan, result["coordinated"]["delays_s"])
        self.assertEqual(shifted["B"][:2], [[0, 1.5, .5], [1, 1.5, .5]])
        self.assertEqual(shifted["A"][-1], [3, 2.5, 1.5])

    def test_waiting_robot_occupies_its_start(self):
        data = scene(("A", [0, 1], [2, 1], 1, 0), ("B", [1, 1], [1, 2], .25, 0))
        # Spawning B only at t=2 would incorrectly let A drive through the base.
        self.assertIsNone(check(data, radius=.4, max_delay=2)["coordinated"])
        later = check(data, radius=.4, max_delay=3)
        self.assertEqual(later["coordinated"]["delays_s"], {"A": 3, "B": 0})

    def test_finished_robot_blocks_later_crossing(self):
        data = scene(("A", [0, 1], [1, 1], 1, 0), ("B", [1, 3], [1, 0], 1, 0))
        result = check(data, radius=.15, max_delay=1)
        self.assertEqual(result["baseline"]["finish_s"]["A"], 1)
        self.assertEqual(result["baseline"]["closest"]["time_s"], 2)
        self.assertIsNone(result["coordinated"])
        self.assertEqual(check(data, radius=.15, max_delay=2)["coordinated"]["delays_s"],
                         {"A": 2, "B": 0})

    def test_idle_and_zero_duration_robots_remain_present(self):
        data = scene(("A", [0, 0], [2, 0], 1, 0), ("B", [1, 0], None, 1, 0))
        self.assertIsNone(check(data, radius=.1)["coordinated"])
        data["tasks"][0]["cell"] = [0, 0]
        result = check(data, radius=.1)["coordinated"]
        self.assertEqual(result["makespan_s"], 0)
        self.assertEqual(result["closest"]["distance_m"], 1)
        self.assertEqual(result["delays_s"], {"A": 0, "B": 0})
        data["robots"].pop()
        self.assertIsNone(check(data, radius=.1)["baseline"]["closest"])


class SchedulingTests(unittest.TestCase):
    def test_pair_checks_are_bounded_even_for_six_robots(self):
        # Only the last two robots share a final cell. A naive full search
        # would examine 13**6 schedules before reporting this conflict.
        data = scene(*[(str(i), [0, i], [4, min(i, 4)], 1, 1) for i in range(6)],
                     grid=["....."] * 6)
        with patch.object(traffic, "_closest", wraps=traffic._closest) as closest:
            result = check(data, radius=.15, max_delay=12)
        self.assertIsNone(result["coordinated"])
        self.assertEqual(result["baseline"]["closest"]["robot_ids"], ["4", "5"])
        self.assertLessEqual(closest.call_count, 15 * 25)

    def test_against_independent_enumeration(self):
        # These three paths are straight and axis-aligned at unit speed.
        # For half-second starts all minima occur on quarter-second boundaries.
        data = scene(("C", [3, 4], [3, 0], 1, 1), ("B", [1, 0], [1, 4], 1, 2),
                     ("A", [0, 1], [4, 1], 1, 0))

        def distance(delays, t):
            a, b, c = [min(4, max(0, t - d)) for d in delays]
            points = [(a, 1), (1, b), (3, 4 - c)]
            return min(dist(p, q) for p, q in combinations(points, 2))

        options = []
        for delays in product([0, .5, 1, 1.5, 2], repeat=3):
            finish = max(d + f for d, f in zip(delays, (4, 6, 5)))
            closest = min(distance(delays, t / 4) for t in range(33))
            options.append((finish, sum(delays), delays, closest))
        for radius in (.1, .25, .45, .6, .8):
            with self.subTest(radius=radius):
                expected = min((o for o in options if o[-1] >= 2 * radius), default=None)
                result = check(data, radius=radius, step=.5, max_delay=2)["coordinated"]
                if expected is None:
                    self.assertIsNone(result)
                else:
                    self.assertEqual((result["makespan_s"], result["total_delay_s"],
                                      tuple(result["delays_s"].values())), expected[:3])
                    self.assertAlmostEqual(result["closest"]["distance_m"], expected[-1])

    def test_invalid_numbers_and_search_limits(self):
        data = scene(("A", [0, 0], [1, 0], 1, 0))
        for patch in ({"radius": 0}, {"radius": True}, {"margin": -.01}, {"step": 0},
                      {"max_delay": -1}, {"max_delay": 121}, {"step": float("nan")}):
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                check(data, **{"radius": .1, **patch})
        data = scene(*[(str(i), [i, 0], [i, 0], 1, 0) for i in range(5)])
        with self.assertRaisesRegex(ValueError, "grid exceeds"):
            check(data, radius=.1, max_delay=100)

    def test_cli_reports_bounded_failure_as_json(self):
        path = str(Path(__file__).resolve().parents[1] / "examples/pillars.json")
        out = StringIO()
        with redirect_stdout(out):
            self.assertEqual(main([path, "--radius", "4", "--max-delay", "0",
                                   "--method", "greedy"]), 0)
        report = json.loads(out.getvalue())
        self.assertEqual(report["method"], "greedy")
        self.assertEqual(report["baseline"]["makespan_s"], 98)
        self.assertEqual(report["status"], "infeasible_within_bound")
        self.assertIsNone(report["coordinated"])
        with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as failure:
            main([path, "--radius", "-1"])
        self.assertEqual(failure.exception.code, 2)
