"""Check figure output with synthetic samples, independent of the replay audit."""

from contextlib import redirect_stderr
import csv
import gzip
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from experiments.gazebo.control import HEADER, NS
from tools.fleet_figure import main, samples


def fixture(path, finish):
    """A display-only fixture with a closer pair after completion."""
    with gzip.open(path, 'wt', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        for t in range(finish+2):
            # Arbitrary offset and 1.25 simulated seconds per completed tick.
            stamp = 11*NS + t*5*NS//4
            row = [stamp, min(t, finish)]
            x = 1.713 if t == 3 else 5.3
            if t > finish:
                x = 1.3
            for px, py in [(1.3, -3.1), (x, -3.1), (3.3, -5.1)]:
                row.extend([px, py, 0, 0, 0])
            writer.writerow(row)


class FleetFigure(unittest.TestCase):
    def test_first_completion_excludes_parked_tail(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'samples.csv.gz'
            fixture(path, 10)
            rows = samples(path, 10)
            self.assertEqual((rows[0].elapsed, rows[-1].elapsed), (0., 12.5))
            self.assertEqual(len(rows), 11)
            nearest = min(rows, key=lambda s: s.distance)
            self.assertEqual(nearest.pair, ('R1', 'R2'))
            self.assertEqual(nearest.elapsed, 3.75)
            self.assertAlmostEqual(nearest.distance, .413)
            with self.assertRaisesRegex(ValueError, 'missing fleet completion'):
                samples(path, 11)

    def test_cli_world_coordinates_and_measured_timing(self):
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for seed, end in [(11, 66), (63, 56), (83, 78)]:
                fixture(folder/f'{seed}.csv.gz', end)
            output = folder / 'run.svg'
            args = ['--data', str(folder), '--svg', str(output)]
            main(args)
            image = output.read_bytes()
            root = ElementTree.fromstring(image)
            labels = ' '.join(root.itertext())
            for label in ['Plan 66 s   →   Gazebo 82.50 s', '+16.50 s',
                          'Plan 56 s   →   Gazebo 70.00 s', '+14.00 s',
                          'Plan 78 s   →   Gazebo 97.50 s', '+19.50 s']:
                self.assertIn(label, labels)
            self.assertEqual(labels.count('R1–R2   ·   0.4130 m at 3.75 s'), 3)
            # World Y increases upward. No half-tile offset should be added.
            points = {(float(c.get('cx')), float(c.get('cy'))) for c in root.findall('.//{*}circle')}
            px = 388 / 32 / .2
            self.assertIn((round(34 + 1.713*px, 2), round(245 + 3.1*px, 2)), points)
            with self.assertRaises(SystemExit) as error, redirect_stderr(StringIO()):
                main(args)
            self.assertEqual(error.exception.code, 2)
            self.assertEqual(image, output.read_bytes())

    def test_incomplete_trial_cannot_generate_a_result(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / 'incomplete.svg'
            fixture(Path(tmp) / '11.csv.gz', 4)
            with self.assertRaises(SystemExit) as error, redirect_stderr(StringIO()):
                main(['--data', tmp, '--svg', str(output)])
            self.assertEqual(error.exception.code, 2)
            self.assertFalse(output.exists())
