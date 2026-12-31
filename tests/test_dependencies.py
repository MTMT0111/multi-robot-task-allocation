"""Cross-check asynchronous moves without using the planner's distance routine."""

from copy import deepcopy
from itertools import combinations, product
from math import nan, inf
import unittest

from experiments.gazebo.control import xy
from experiments.gazebo.dependencies import dependencies
from tools.replan_study import case


def routes(**paths):
    return {'routes': [dict(robot_id=r, cells=path, finish_tick=len(path)-1)
                       for r, path in paths.items()]}


class Dependencies(unittest.TestCase):
    def test_wait_for_departure_after_service(self):
        plan = routes(A=[(2, 0), (2, 0), (2, 0), (3, 0)],
                      B=[(0, 0)]*4 + [(1, 0)])
        required = dependencies(plan)
        self.assertEqual(required['B', 4], (('A', 3),))
        self.assertEqual(len(required), 7)
        self.assertFalse(any(v for k, v in required.items() if k != ('B', 4)))
        self.verify_interleavings(plan)

    def test_departure_from_shared_lane(self):
        plan = routes(A=[(0, 0), (1, 0), (2, 0), (1, 0), (0, 0)],
                      B=[(4, 0)]*5 + [(3, 0), (2, 0)])
        required = dependencies(plan)
        self.assertEqual(required['B', 5], (('A', 3),))
        self.assertEqual(required['B', 6], (('A', 4),))
        self.verify_interleavings(plan)

    def test_multiple_prerequisites_and_order_independence(self):
        plan = routes(C=[(2, 3), (2, 3), (3, 3)], B=[(0, 2)]*3 + [(1, 2)],
                      A=[(2, 1), (3, 1)])
        required = dependencies(plan)
        self.assertEqual(required['B', 3], (('A', 1), ('C', 2)))
        plan['routes'].reverse()
        self.assertEqual(dependencies(plan), required)
        self.verify_interleavings(plan)

    def test_independent_parallel_lanes_and_idle_robot(self):
        plan = routes(A=[(0, 0), (1, 0), (2, 0)], B=[(1, 2)], C=[(2, 4), (1, 4)])
        self.assertEqual(dependencies(plan), {('A', 1): (), ('A', 2): (), ('C', 1): ()})
        self.assertEqual(dependencies(routes(A=[(0, 0)], B=[(2, 0)])), {})
        self.assertAlmostEqual(xy([2, 0])[0]-xy([0, 0])[0], .40)
        with self.assertRaises(ValueError):
            dependencies(plan, .400000001)
        self.verify_interleavings(plan)

    def test_reject_starts_same_step_idle_and_late_parking_conflicts(self):
        for plan in [
            routes(A=[(0, 0)], B=[(1, 0)]),
            routes(A=[(0, 0), (1, 0)], B=[(2, 0), (3, 0)]),
            routes(A=[(0, 0)], B=[(2, 0), (1, 0)]),
            routes(A=[(0, 0), (1, 0), (0, 0)], B=[(3, 0)]*3 + [(2, 0), (1, 0)]),
        ]:
            with self.subTest(plan=plan), self.assertRaises(ValueError):
                dependencies(plan)

    def test_reject_unusable_inputs(self):
        base = routes(A=[(0, 0)])
        for limit in (0, -1, nan, inf, True, '0.4'):
            with self.assertRaises(ValueError):
                dependencies(base, limit)
        for bad in [None, {}, {'routes': []}, {'routes': base['routes']*2},
                    dict(base, status='no_prioritized_plan'),
                    routes(A=[]), routes(A=[(0, 0), (1, 1)]), routes(A=[(0, 0), (2, 0)]),
                    routes(A=[(0, 0.)]), routes(A=[(0,)]),
                    {'routes': [dict(base['routes'][0], finish_tick=1)]}]:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                dependencies(bad)

    def verify_interleavings(self, plan):
        """Explore all reachable prefix pairs, deliberately ignoring third robots.

        This over-approximates legal fleet runs. A step that is already moving
        stays enabled until it finishes, since completed counts only increase.
        Thus at any prefix the next enabled edge includes all in-flight positions
        and its start includes the option of continuing to wait. Simultaneous
        completions can be serialized in either order.
        """
        deps = dependencies(plan)
        paths = {r['robot_id']: r['cells'] for r in plan['routes']}
        for (_, step), required in deps.items():
            self.assertTrue(all(0 < need < step for _, need in required))

        def choices(a, i, b, j):
            if i+1 == len(paths[a]) or dict(deps[a, i+1]).get(b, 0) > j:
                return (i,)
            return i, i+1

        for a, b in combinations(paths, 2):
            finish = len(paths[a])-1, len(paths[b])-1
            stack, seen = [(0, 0)], set()
            while stack:
                i, j = stack.pop()
                if (i, j) in seen:
                    continue
                seen.add((i, j))
                left, right = choices(a, i, b, j), choices(b, j, a, i)
                # For cardinal unit segments on an integer lattice, one of the
                # endpoint pairs attains the minimum over the entire segments.
                for u, v in product(left, right):
                    x, y = paths[a][u]
                    p, q = paths[b][v]
                    self.assertGreaterEqual((x-p)**2 + (y-q)**2, 4, (a, i, b, j))
                if len(left) == 2:
                    stack.append((i+1, j))
                if len(right) == 2:
                    stack.append((i, j+1))
                if len(left) == len(right) == 1:
                    self.assertEqual((i, j), finish)
            self.assertIn(finish, seen)

    def test_all_prefix_pairs_in_the_three_gazebo_layouts(self):
        for seed in (11, 63, 83):
            with self.subTest(seed=seed):
                _, plan = case(seed)
                copy = deepcopy(plan)
                self.verify_interleavings(plan)
                self.assertEqual(plan, copy)
