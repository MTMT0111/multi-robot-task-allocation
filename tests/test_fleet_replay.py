"""Check recorded drives, time alignment and rejection of altered telemetry."""

import csv
from io import StringIO
import unittest

from experiments.gazebo.control import HEADER, NS, ROBOTS, xy
from experiments.gazebo.replay import CAPTURES, Clearance, audit, closest_pass, main, samples
from contextlib import redirect_stdout


CELLS = [(1, 1), (3, 1), (1, 5)]
SCENE = dict(tasks=[dict(id='T', cell=CELLS[0], service_s=1)])
PLAN = dict(routes=[dict(robot_id=r, cells=[c, c],
                         visits=[dict(task_id='T', arrival_tick=0, end_tick=1)] if i == 0 else [])
                    for i, (r, c) in enumerate(zip(ROBOTS, CELLS))])


def parked(change=None, value=None, count=101):
    """One service tick with a one-second parked tail."""
    stream = StringIO()
    writer = csv.writer(stream)
    writer.writerow(HEADER)
    for i in range(count):
        row = [i*NS//50, int(i >= 50)]
        for cell in CELLS:
            row.extend([*xy(cell), 0., 0., 0.])
        if i == 10 and change is not None:
            row[HEADER.index(change)] = value
        writer.writerow(row)
    stream.seek(0)
    return stream


class FleetReplayTests(unittest.TestCase):
    def test_interpolated_separation(self):
        self.assertEqual(closest_pass((0, 0), (2, 0), (1, -1), (1, 1)), (0., .5))
        self.assertEqual(closest_pass((0, 0), (1, 0), (0, 1), (1, 1)), (1., 0.))
        self.assertEqual(closest_pass((0, 0), (1, 0), (2, 0), (2, 0)), (1., 1.))

    def test_stationary_service_and_final_park(self):
        report = audit(parked(), SCENE, PLAN, Clearance([(0., -1., .1, 0.)]))
        self.assertEqual(report['min_wall_gap_m'], .05)
        self.assertEqual(report['min_body_gap_m'], .1)
        self.assertEqual(report['jobs'], 1)
        self.assertEqual(report['elapsed_s'], 1)
        with self.assertRaisesRegex(ValueError, 'final barrier'):
            audit(parked(count=100), SCENE, PLAN)
        with self.assertRaisesRegex(ValueError, 'Insufficient spacing'):
            audit(parked(), SCENE, PLAN, Clearance([(0., -1., .2, 0.)]))
        with self.assertRaisesRegex(ValueError, 'Invalid service'):
            audit(parked(), dict(tasks=[dict(SCENE['tasks'][0], service_s=2)]), PLAN)

    def test_corrupt_fields(self):
        for name, value in [('stamp_ns', 1), ('completed_ticks', 1), ('R1_yaw_rad', 'nan'),
                            ('R2_v_m_s', .1), ('R3_w_rad_s', 'inf'), ('R1_x_m', .31)]:
            with self.subTest(name=name), self.assertRaises(ValueError):
                audit(parked(name, value), SCENE, PLAN)
        with self.assertRaisesRegex(ValueError, 'header'):
            list(samples(StringIO('wrong,columns')))

    def test_archive_checksums_commands_and_report(self):
        result = StringIO()
        with redirect_stdout(result):
            main([])
        with (CAPTURES.parents[1]/'docs/fleet.csv').open(encoding='utf8') as file:
            reference = list(csv.DictReader(file))
        self.assertEqual([r['seed'] for r in reference], ['11', '63', '83'])
        for row in reference:
            row['min_wall_gap_m'] = ''  # Map-backed replay runs separately in CI.
        self.assertEqual(list(csv.DictReader(StringIO(result.getvalue()))), reference)
