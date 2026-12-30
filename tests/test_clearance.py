"""Check exact swept centerline distances against independent point queries."""

from math import dist, sqrt
from random import Random
import unittest

from experiments.gazebo.clearance import Clearance
from experiments.gazebo.scene import rectangles


def reference(a, b, box):
    """Point-to-box distance is convex along a segment. Minimize it numerically."""
    x0, y0, x1, y1 = box

    def gap(t):
        x, y = [u + (v - u) * t for u, v in zip(a, b)]
        return dist((x, y), (min(max(x, x0), x1), min(max(y, y0), y1)))

    lo, hi = 0., 1.
    for _ in range(72):
        left, right = (2*lo + hi) / 3, (lo + 2*hi) / 3
        if gap(left) < gap(right):
            hi = right
        else:
            lo = left
    return min(gap(0), gap(1), gap((lo + hi) / 2))


class StaticClearance(unittest.TestCase):
    def test_crossings_tangency_and_points_inside(self):
        model = Clearance([(0, 0, 1, 1)])
        for a, b in (
            ((-1, .5), (2, .5)), ((.25, -1), (.25, 2)), ((-1, -.25), (2, 1.25)),
            ((-1, 0), (3, 0)), ((-1, 1), (1, -1)), ((1, 1), (2, 3)),
            ((.25, .75), (.25, .75)), ((.25, .25), (.75, .75)),
        ):
            with self.subTest(a=a, b=b):
                self.assertEqual(model.distance(a, b), 0)
                self.assertEqual(model.distance(b, a), 0)

    def test_vertex_projects_into_segment_despite_overlapping_envelopes(self):
        model = Clearance([(0, 0, 1, 1)])
        self.assertAlmostEqual(model.distance((-2, 1), (1, -2)), sqrt(.5))
        self.assertAlmostEqual(model.distance((1, -2), (-2, 1)), sqrt(.5))
        self.assertAlmostEqual(model.distance((-2, 0), (1, 3)), sqrt(.5))
        self.assertAlmostEqual(model.distance((3, 3), (6, 6)), sqrt(8))

    def test_edge_parallel_motion_and_stationary_clearance(self):
        model = Clearance([(-3, -3, -1, -1), (10, 10, 12, 12)])
        self.assertAlmostEqual(model.distance((-4, -.75), (0, -.75)), .25)
        self.assertAlmostEqual(model.distance((-.7, -5), (-.7, 2)), .3)
        self.assertAlmostEqual(model.distance((-.7, -1.3), (-.7, -1.3)), .3)
        self.assertAlmostEqual(model.distance((-.7, -.6), (-.7, -.6)), .5)
        self.assertAlmostEqual(model.distance((9, 8), (9.8, 11)), .2)
        self.assertEqual(model.distance((-5, -5), (20, 20)), 0)

    def test_short_segments_switch_nearest_wall_inside_one_tile(self):
        model = Clearance([(-1, -1, 0, 1), (.125, -1, 1, 1)])
        for x in (.01, .115, .061, .075):
            self.assertAlmostEqual(model.distance((x, .02), (x + .003, .024)),
                                   min(x, .125 - x - .003))
        self.assertEqual(model.distance((.124, .02), (.127, .024)), 0.)

    def test_world_frame_uses_negative_y_and_keeps_unknown_cells(self):
        # Center pixel spans [0.05,0.10] x [-0.10,-0.05] meters.
        model = Clearance(rectangles(bytes([254] * 4 + [205] + [254] * 4), 3, 3))
        self.assertAlmostEqual(model.distance((.025, -.07), (.025, -.08)), .025)
        self.assertEqual(model.distance((.075, -.025), (.075, -.125)), 0)
        self.assertEqual(model.distance((.015, -.02), (-.005, -.02)), 0)

    def test_spatial_filter_and_projection_against_point_oracle(self):
        rng = Random(151)
        boxes = [(x, y, x + rng.uniform(.01, .25), y + rng.uniform(.01, .25))
                 for x, y in ((rng.uniform(-1, 1), rng.uniform(-1, 1)) for _ in range(17))]
        model = Clearance(boxes)
        for width in (0, .005, .02, .15, 2):
            for _ in range(12):
                a = (rng.uniform(-1, 1), rng.uniform(-1, 1))
                b = tuple(v + rng.uniform(-width, width) for v in a)
                expected = min(reference(a, b, box) for box in boxes)
                self.assertAlmostEqual(model.distance(a, b), expected, delta=1e-10)
                self.assertAlmostEqual(model.distance(b, a), expected, delta=1e-10)

    def test_reject_invalid_geometry(self):
        for invalid in ([], [(0, 1, 2)], [(2, 0, 1, 1)], [(0, 0, float("inf"), 1)]):
            with self.subTest(boxes=invalid), self.assertRaises(ValueError):
                Clearance(invalid)
        model = Clearance([(0, 0, 1, 1)])
        for point in ((0,), (0, 1, 2), (0, float("nan")), (1, "bad")):
            with self.subTest(point=point), self.assertRaises(ValueError):
                model.distance((0, 0), point)
