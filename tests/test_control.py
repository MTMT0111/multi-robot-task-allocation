"""Exercise the fleet barrier at 50 Hz with ideal unicycle motion, without ROS."""

from itertools import pairwise
from math import cos, dist, pi, remainder, sin, tau
import unittest

from experiments.gazebo.control import Fleet, NS, ROBOTS, ZERO, closest, steer, xy


STEP = 20_000_000
PATHS = {
    'R1': [(1, 1), (2, 1), (2, 1), (1, 1)],
    'R2': [(7, 1), (7, 2), (7, 2)],  # Turn first, then stay after the shorter route.
    'R3': [(7, 7), (6, 7), (6, 7), (6, 6)],
}
STOPPED = dict.fromkeys(ROBOTS, ZERO)


def fleet(paths=PATHS):
    return Fleet({'routes': [{'robot_id': r, 'cells': cells} for r, cells in paths.items()]})


def starts():
    return {r: (*xy(cells[0]), 0.) for r, cells in PATHS.items()}


def advance(pose, command):
    x, y, yaw = pose
    v, w = command
    turn = w*STEP/NS
    chord = 2*v*sin(turn/2)/w if w else v*STEP/NS
    return (x + chord*cos(yaw+turn/2), y + chord*sin(yaw+turn/2),
            remainder(yaw+turn, tau))


class ControlTests(unittest.TestCase):
    def test_duplicate_robot_or_invalid_stamp(self):
        routes = [dict(robot_id=r, cells=c) for r, c in PATHS.items()]
        with self.assertRaises(ValueError):
            Fleet(dict(routes=routes + [routes[0]]))
        for stamp in (-NS, 1.5, True):
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                fleet().step(stamp, starts())

    def test_three_robots_wait_for_each_other_and_complete(self):
        controller, poses = fleet(), starts()
        waited = False
        consecutive_stops = 0
        for i in range(600):
            tick = controller.tick
            stamp = NS + i*STEP
            commands = controller.step(stamp, poses)
            if i == 0:
                self.assertGreater(commands['R1'][0], 0.)
                self.assertLess(commands['R3'][0], 0.)
                self.assertEqual(commands['R2'], (0., -1.45))
            if tick == 0 and commands['R1'] == ZERO and commands['R2'] != ZERO:
                waited = True
            if tick == 1:
                self.assertEqual(commands, STOPPED)
            if tick == 2:
                self.assertEqual(commands['R2'], ZERO)
            consecutive_stops = consecutive_stops+1 if commands == STOPPED else 0
            if controller.tick != tick:
                self.assertEqual(controller.tick, tick+1)
                self.assertGreaterEqual((consecutive_stops-1)*STEP, 120_000_000)
                for r, path in PATHS.items():
                    goal = xy(path[min(tick+1, len(path)-1)])
                    self.assertLessEqual(dist(poses[r][:2], goal), .010)
                consecutive_stops = 0
            if controller.done:
                break
            poses = {r: advance(poses[r], commands[r]) for r in ROBOTS}
        self.assertTrue(controller.done)
        self.assertTrue(waited)
        self.assertEqual(controller.tick, 3)
        boundaries = controller.boundaries.copy()
        self.assertEqual(len(boundaries), 4)
        self.assertTrue(all(b-a >= NS for a, b in pairwise(boundaries)))
        self.assertEqual(boundaries[2]-boundaries[1], NS)
        self.assertEqual(controller.step(stamp+STEP, poses), STOPPED)
        self.assertEqual(controller.boundaries, boundaries)

    def test_reverse_turn_and_wrapped_heading(self):
        self.assertEqual(steer((0., 0., 0.), (-.2, 0.)), (-.2, 0.))
        self.assertEqual(steer((0., 0., 0.), (0., .2)), (0., 1.45))
        v, w = steer((0., 0., -pi+.01), (-.2, 0.))
        self.assertEqual(v, .2)
        self.assertAlmostEqual(w, -.045)
        self.assertEqual(steer((0., 0., pi), (.009, 0.)), ZERO)

    def test_reversed_duplicate_and_missing_frames(self):
        for gap in (-STEP, 0, 100_000_001):
            with self.subTest(gap=gap):
                controller = fleet()
                controller.step(NS, starts())
                with self.assertRaisesRegex(ValueError, 'synchronized samples'):
                    controller.step(NS+gap, starts())
        controller = fleet()
        controller.step(NS, starts())
        controller.step(NS+100_000_000, starts())

    def test_unexpected_spawn_and_drift_while_holding(self):
        poses = starts()
        x, y, yaw = poses['R2']
        moved = dict(poses, R2=(x+.021, y, yaw))
        with self.assertRaisesRegex(ValueError, 'R2.*spawn'):
            fleet().step(NS, moved)
        controller = fleet(dict(PATHS, R2=PATHS['R2'][:1]))
        controller.step(NS, poses)
        with self.assertRaisesRegex(RuntimeError, 'R2 drifted'):
            controller.step(NS+STEP, moved)

    def test_distance_guard_checks_the_nearest_pair(self):
        controller = fleet()
        controller.step(NS, starts())
        poses = dict(starts(), R2=(0., -1.5, 0.), R3=(.36, -1.5, 0.))
        self.assertEqual(closest(poses), (.36, 'R2', 'R3'))
        controller.step(NS+STEP, poses)
        poses['R3'] = (.359, -1.5, 0.)
        with self.assertRaisesRegex(RuntimeError, 'R2, R3'):
            controller.step(NS+2*STEP, poses)

    def test_invalid_routes_and_poses(self):
        for paths in ({'R1': PATHS['R1']}, dict(PATHS, R2=[])):
            with self.assertRaises(ValueError):
                fleet(paths)
        for poses in ({}, dict(starts(), R2=(1., 1.)), dict(starts(), R3=(0., 0., float('nan')))):
            with self.assertRaisesRegex(ValueError, 'poses'):
                fleet().step(NS, poses)

    def test_no_progress_timeout(self):
        controller = fleet()
        for i in range(501):
            controller.step(NS+i*STEP, starts())
        with self.assertRaisesRegex(TimeoutError, 'tick 0'):
            controller.step(NS+501*STEP, starts())
