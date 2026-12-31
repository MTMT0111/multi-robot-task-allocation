"""Exercise independent controls with synthetic kinematics and full replay."""

import csv
from io import StringIO
from math import cos, sin
import unittest

from experiments.gazebo.control import ROBOTS, NS, ZERO
from experiments.gazebo.independent import FACTORS, POLICIES, STEP_HEADER, controller, delay_ns
from experiments.gazebo.replay import audit
from tools.replan_study import case, SEEDS


def simulate(plan, policy):
    drive = controller(plan, policy)
    poses = {r: (*drive.target(r, 0), 0.) for r in ROBOTS}
    stream = StringIO()
    writer = csv.writer(stream)
    writer.writerow(STEP_HEADER)
    for frame in range(15000):
        stamp = frame * 20_000_000
        commands = drive.step(stamp, poses)
        row = [stamp, *drive.tick]
        for robot in ROBOTS:
            v, w = commands[robot]
            row.extend((*poses[robot], v, w))
            x, y, a = poses[robot]
            poses[robot] = x+.02*v*cos(a), y+.02*v*sin(a), a+.02*w
        writer.writerow(row)
        if drive.done and stamp-drive.boundaries[-1] >= NS:
            stream.seek(0)
            return stream, drive
    raise AssertionError('Did not return')


class IndependentTests(unittest.TestCase):
    def test_all_recording_layouts(self):
        for seed in SEEDS:
            scene, plan = case(seed)
            for policy in (FACTORS if seed == 63 else ('local', 'stress')):
                with self.subTest(seed=seed, policy=policy):
                    stream, drive = simulate(plan, policy)
                    report = audit(stream, scene, plan, policy=policy, detail=True)
                    self.assertEqual(report['jobs'], 7)
                    self.assertGreaterEqual(report['min_body_gap_m'], .05)
                    self.assertEqual(report['elapsed_s'], max(report[r+'_home_s'] for r in ROBOTS))
                    for (robot, step), needs in drive.needs.items():
                        for peer, minimum in needs:
                            delay = delay_ns(peer, minimum) if policy in ('delay', 'stress') else 0
                            self.assertGreaterEqual(drive.times[robot][step], drive.times[peer][minimum]+delay)
                    self.assertGreater(len(set(drive.tick)), 1)

    def test_injections_are_independent(self):
        _, plan = case(63)
        self.assertEqual(POLICIES, ('barrier', 'local', 'stress'))
        groups = {p: controller(plan, p) for p in FACTORS}
        ref = groups['local']
        start = {r: (*ref.target(r, 0), 0.) for r in ROBOTS}
        commands = {p: group.step(0, start) for p, group in groups.items()}
        self.assertEqual(commands['local'], commands['delay'])
        self.assertEqual(commands['offset'], commands['stress'])
        self.assertNotEqual(commands['offset'], commands['local'])
        key = next(k for k, v in ref.needs.items() if v)
        for p, group in groups.items():
            self.assertEqual(group.paths, ref.paths)
            self.assertEqual(group.needs, ref.needs)
            for other, required in group.needs[key]:
                group.times[other] = [n*NS for n in range(required)] + [100*NS]
            self.assertEqual(group._clear(*key, 100*NS+20_000_000), p in ('local', 'offset'))
            self.assertTrue(group._clear(*key, 100*NS+320_000_000))

    def test_release_waits_for_the_departure_edge(self):
        # R2 may approach (1,2) after R1 departs (1,1) toward (1,0).
        paths = [[(1, 1), (1, 0)], [(1, 3), (1, 3), (1, 2)], [(5, 0)]]
        plan = dict(routes=[dict(robot_id=r, cells=path) for r, path in zip(ROBOTS, paths)])
        fleet = controller(plan, 'stress')
        poses = {r: (*fleet.target(r, 0), 0.) for r in ROBOTS}
        for frame in range(64):
            self.assertEqual(fleet.step(frame*20_000_000, poses)['R2'], ZERO)
        self.assertEqual(fleet.tick, (0, 1, 0))
        poses['R1'] = (*fleet.target('R1', 1), 0.)
        for frame in range(64, 71):
            self.assertEqual(fleet.step(frame*20_000_000, poses)['R2'], ZERO)
        self.assertEqual(fleet.tick, (1, 1, 0))
        release = fleet.times['R1'][1]+delay_ns('R1', 1)
        while fleet.last+20_000_000 < release:
            self.assertEqual(fleet.step(fleet.last+20_000_000, poses)['R2'], ZERO)
        self.assertNotEqual(fleet.step(release, poses)['R2'], ZERO)
        self.assertGreater(fleet.blocked_ns['R2'], 0)

    def test_reject_wrong_policy_and_corrupt_count(self):
        scene, plan = case(11)
        with self.assertRaises(ValueError):
            controller(plan, 'other')
        with self.assertRaisesRegex(ValueError, 'barrier'):
            audit(StringIO(','.join(STEP_HEADER)+'\n0,0,1,0,'+','.join(
                str(v) for route in plan['routes'] for v in
                (*controller(plan, 'local').target(route['robot_id'], 0), 0, 0, 0))+'\n'),
                  scene, plan, policy='local')
