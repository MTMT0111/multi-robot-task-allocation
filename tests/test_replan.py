"""Replay ordered jobs and check whole swept edges independently of the planner."""

from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from io import StringIO
from itertools import combinations, pairwise, product
import json
from math import dist
from pathlib import Path
import unittest

from task_allocation import solve
from task_allocation.replan import main, replan, swept_sq
from tools.sweep import layouts


EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def scene(grid, *trips):
    """Distinct skills force the intended task assignment even when paths cross."""
    robots, tasks = [], []
    for name, start, target, dwell in trips:
        robots.append(dict(id=name, start=start, speed_mps=1, capabilities=[name]))
        if target is not None:
            tasks.append(dict(id=name, cell=target, service_s=dwell, requires=[name]))
    return dict(grid=grid, robots=robots, tasks=tasks, return_to_base=True)


def swept_distance(routes, finish):
    # Each edge is a unit lattice step or a point. Both coordinate projection
    # intervals are integral and length <= 1. A closest pair therefore exists
    # among the four endpoint pairs, including asynchronous start/end pairs.
    minimum = None
    for a, b in combinations(routes, 2):
        for t in range(finish + 1):
            edges = [[r["cells"][min(k, r["finish_tick"])] for k in (t, t + 1)]
                     for r in (a, b)]
            gap = min(dist(p, q) for p, q in product(*edges))
            if minimum is None or gap < minimum:
                minimum = gap
    return minimum


class Replanning(unittest.TestCase):
    def replay(self, data, *, separation=1, limit=180):
        plan = solve(data)["optimal"]
        before = deepcopy(plan)
        result = replan(data, plan, separation_m=separation, max_ticks=limit)
        self.assertEqual(plan, before)
        self.assertEqual(result["status"], "feasible")
        self.assertEqual(result["tick_s"], 1)
        self.assertEqual(result["separation_m"], separation)
        routes = result["routes"]
        self.assertCountEqual(result["priority_order"], [r["id"] for r in data["robots"]])
        finish = max(r["finish_tick"] for r in routes)
        self.assertEqual(finish, result["makespan_ticks"])
        self.assertLessEqual(finish, limit)
        jobs = {task["id"]: task for task in data["tasks"]}
        scale = data.get("cell_size_m", 1)
        for robot, fixed, route in zip(data["robots"], plan["routes"], routes, strict=True):
            self.assertEqual(route["robot_id"], robot["id"])
            self.assertEqual(route["tasks"], fixed["tasks"])
            self.assertEqual([v["task_id"] for v in route["visits"]], fixed["tasks"])
            cells = route["cells"]
            self.assertEqual(len(cells), route["finish_tick"] + 1)
            self.assertEqual(cells[0], robot["start"])
            self.assertEqual(cells[-1], robot["start"])
            for x, y in cells:
                self.assertTrue(0 <= y < len(data["grid"]) and 0 <= x < len(data["grid"][y]))
                self.assertEqual(data["grid"][y][x], ".")
            previous = service = 0
            for v in route["visits"]:
                task = jobs[v["task_id"]]
                start, end = v["arrival_tick"], v["end_tick"]
                self.assertLessEqual(previous, start)
                self.assertEqual(end - start, task["service_s"])
                self.assertEqual(cells[start:end+1], [task["cell"]] * (end - start + 1))
                service += end - start
                previous = end
            steps = [(u-x, v-y) for (x, y), (u, v) in pairwise(cells) if (x, y) != (u, v)]
            self.assertTrue(all(abs(dx) + abs(dy) == 1 for dx, dy in steps))
            self.assertAlmostEqual(route["distance_m"], len(steps) * scale)
            self.assertEqual(route["turns"], sum(a != b for a, b in pairwise(steps)))
            self.assertEqual(route["wait_ticks"], len(cells) - 1 - len(steps) - service)
            self.assertGreaterEqual(route["wait_ticks"], 0)
        for key in ("distance_m", "turns", "wait_ticks"):
            self.assertAlmostEqual(sum(r[key] for r in routes), result[f"total_{key}"])
        gap = swept_distance(routes, finish)
        if gap is None:
            self.assertIsNone(result["min_sweep_separation_m"])
        else:
            self.assertGreaterEqual(gap * scale, separation)
            self.assertAlmostEqual(result["min_sweep_separation_m"], gap * scale)
        return result

    def test_three_fixed_route_failures(self):
        expected = {11: (66, 22.4), 63: (56, 17.2), 83: (78, 24.8)}
        for seed, data in layouts():
            if seed not in expected:
                continue
            with self.subTest(seed=seed):
                result = self.replay(data, separation=.4)
                finish, distance = expected.pop(seed)
                self.assertEqual(result["makespan_ticks"], finish)
                self.assertAlmostEqual(result["total_distance_m"], distance)
        self.assertFalse(expected)

    def test_closed_edges_include_independent_progress_and_swaps(self):
        # Two robots moving in convoy remain one cell apart if synchronized
        # exactly. With independent progress, both can touch the same endpoint.
        self.assertEqual(swept_sq((0, 0), (1, 0), (1, 0), (2, 0)), 0)
        self.assertEqual(swept_sq((0, 0), (1, 0), (1, 0), (0, 0)), 0)
        self.assertEqual(swept_sq((0, 2), (4, 2), (1, 0), (1, 3)), 0)
        self.assertEqual(swept_sq((2, 0), (1, 0), (3, 2), (3, 2)), 5)

    def test_wait_at_intermediate_cell(self):
        data = scene(["##.##", "##.##", ".....", "##.##", "##.##"],
                     ("A", [0, 2], [4, 2], 1), ("B", [2, 0], [2, 4], 1))
        result = self.replay(data, limit=11)
        self.assertEqual(result["total_wait_ticks"], 2)
        waiting = next(r for r in result["routes"] if r["wait_ticks"])
        self.assertTrue(any(a == b and a != waiting["cells"][0]
                            for a, b in pairwise(waiting["cells"][:waiting["visits"][0]["arrival_tick"]])))

    def test_single_lane_blocked_but_side_lane_allows_detour(self):
        data = scene(["....."], ("A", [0, 0], [4, 0], 0), ("B", [4, 0], [0, 0], 0))
        blocked = replan(data, solve(data)["optimal"], separation_m=1, max_ticks=15)
        self.assertEqual(blocked["status"], "no_prioritized_plan")
        self.assertIsNone(blocked["makespan_ticks"])
        self.assertEqual(blocked["routes"], [])
        data["grid"].append(".....")
        detour = self.replay(data, limit=12)
        self.assertGreater(detour["total_distance_m"], 16)
        self.assertTrue(any(y == 1 for r in detour["routes"] for x, y in r["cells"]))

    def test_repeated_service_cell_and_zero_dwell(self):
        data = scene(["..."], ("A", [0, 0], [2, 0], 2))
        data["tasks"].extend([dict(id="B", cell=[2, 0], service_s=0),
                              dict(id="C", cell=[2, 0], service_s=3)])
        route = self.replay(data, limit=9)["routes"][0]
        self.assertEqual(route["finish_tick"], 9)
        self.assertEqual(route["wait_ticks"], 0)
        self.assertEqual(route["turns"], 1)
        self.assertEqual(route["cells"][2:8], [[2, 0]] * 6)
        short = replan(data, solve(data)["optimal"], max_ticks=8)
        self.assertEqual(short["status"], "no_prioritized_plan")

    def test_stationary_start_and_exact_tangency(self):
        data = scene([".."], ("A", [0, 0], [0, 0], 0), ("B", [1, 0], None, 0))
        self.assertEqual(self.replay(data)["makespan_ticks"], 0)
        result = replan(data, solve(data)["optimal"], separation_m=1.00000001)
        self.assertEqual(result["status"], "no_prioritized_plan")

    def test_idle_robot_parks_from_zero_and_forces_another_priority(self):
        data = scene([".....", "....."], ("A", [0, 0], [4, 0], 0), ("B", [2, 0], None, 0))
        result = self.replay(data, limit=12)
        self.assertEqual(result["priority_order"], ["B", "A"])
        active, idle = result["routes"]
        self.assertEqual(idle["cells"], [[2, 0]])
        self.assertNotIn([2, 0], active["cells"])
        self.assertEqual(active["finish_tick"], 12)

    def test_reject_invalid_or_incompatible_assignments(self):
        data = scene(["...."], ("A", [0, 0], [1, 0], 1), ("B", [3, 0], [2, 0], 1))
        a, b = solve(data)["optimal"]["routes"]
        for routes in (None, [], [a], [a, a], [a, dict(b, robot_id="other")],
                       [dict(a, tasks="A"), b], [dict(a, tasks=["?"]), b],
                       [dict(a, tasks=[[]]), b], [a, dict(b, tasks=["B", "B"])],
                       [dict(a, tasks=["B"]), dict(b, tasks=["A"])], [a, dict(b, tasks=[])]):
            with self.subTest(routes=routes), self.assertRaises(ValueError):
                replan(data, {"routes": routes})
        data["grid"] = [".#.."]
        data["tasks"][0]["cell"] = [2, 0]
        with self.assertRaisesRegex(ValueError, "unreachable"):
            replan(data, {"routes": [a, b]})

    def test_reject_unsupported_time_and_geometry(self):
        data = scene(["..."], ("A", [0, 0], [2, 0], 1))
        plan = solve(data)["optimal"]
        for kwargs in ({"max_ticks": 0}, {"max_ticks": 301}, {"max_ticks": 3.5},
                       {"max_ticks": True}, {"separation_m": 0}, {"separation_m": float("nan")}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                replan(data, plan, **kwargs)
        for patch in ({"return_to_base": False}, {"cell_size_m": .5},
                      {"tasks": [dict(data["tasks"][0], service_s=.5)]}):
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                replan({**data, **patch}, plan)
        large = scene(["...."], *[(str(i), [i, 0], [i, 0], 1) for i in range(4)])
        with self.assertRaises(ValueError):
            replan(large, solve(large)["optimal"])

    def test_cli(self):
        stream = StringIO()
        with redirect_stdout(stream):
            main([str(EXAMPLES / "pillars.json"), "--separation", ".4", "--max-ticks", "180"])
        result = json.loads(stream.getvalue())
        self.assertEqual(result["status"], "feasible")
        self.assertGreaterEqual(result["min_sweep_separation_m"], .4)
        with redirect_stderr(StringIO()), self.assertRaises(SystemExit) as err:
            main([str(EXAMPLES / "depot.json")])
        self.assertEqual(err.exception.code, 2)
