"""Verify the three-drive SDF and the exact uninflated image-space collision mask."""

from math import hypot, pi
from pathlib import Path
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from experiments.gazebo import scene
from task_allocation import read_scenario


ROOT = Path(__file__).resolve().parents[1]
MAP = next((p for p in (ROOT / 'turtle/maps/my_map_trinary.yaml',
                       ROOT.parent / 'ros2-turtlebot3-autonomous-robot/maps/my_map_trinary.yaml')
            if p.is_file()), None)


def numbers(element, path):
    return tuple(map(float, element.findtext(path).split()))


def cell_bounds(bounds):
    return tuple(round(x / .05) for x in bounds)


class SceneTests(unittest.TestCase):
    def setUp(self):
        self.case = read_scenario(ROOT / 'examples/pillars.json')

    def test_merge_unknown_and_occupied_runs_but_keep_free_pixels(self):
        pixels = bytes([205, 0, 254, 206, 0, 205,
                        0, 205, 254, 255, 0, 205,
                        205, 0, 205, 206, 254, 254,
                        254, 254, 254, 254, 254, 205])
        boxes = list(map(cell_bounds, scene.rectangles(pixels, 6, 4)))
        self.assertCountEqual(boxes[:-4], [(0, -2, 2, 0), (4, -2, 6, 0),
                                           (0, -3, 3, -2), (5, -4, 6, -3)])
        self.assertCountEqual(boxes[-4:], [(-1, -4, 0, 0), (6, -4, 7, 0),
                                           (-1, 0, 7, 1), (-1, -5, 7, -4)])
        with self.assertRaises(ValueError):
            scene.rectangles(pixels[:-1], 6, 4)

    def test_footprints_spawn_geometry_and_odometry(self):
        bounds = scene.rectangles(bytes([254]) * (128*123), 128, 123)
        with patch.object(scene, 'obstacles', return_value=bounds):
            sdf = scene.world(self.case, 'three_42', 'synthetic.yaml')
        root = ET.fromstring(sdf).find('world')
        self.assertEqual(root.find('physics').get('type'), 'ode')
        self.assertEqual(float(root.findtext('physics/max_step_size')), .001)
        self.assertEqual(len(root.findall('model/plugin')), 3)
        centers = {'R1': (1.3, -3.1), 'R2': (5.3, -3.1), 'R3': (3.3, -5.1)}
        for robot, center in centers.items():
            with self.subTest(robot=robot):
                model = root.find(f"model[@name='{robot}']")
                x, y, z, roll, pitch, yaw = numbers(model, 'pose')
                self.assertAlmostEqual(x, center[0])
                self.assertAlmostEqual(y, center[1])
                self.assertEqual((z, roll, pitch, yaw), (.001, 0., 0., 0.))
                plugin = model.find('plugin')
                self.assertEqual(plugin.get('filename'), 'libgazebo_ros_diff_drive.so')
                self.assertEqual(plugin.findtext('ros/namespace'), f'/three_42/{robot}')
                self.assertEqual(plugin.findtext('odometry_frame'), 'world')
                self.assertEqual(plugin.findtext('robot_base_frame'), f'{robot}_body')
                self.assertEqual(plugin.findtext('odometry_source'), '1')
                self.assertEqual(plugin.findtext('publish_odom'), 'true')
                self.assertEqual(plugin.findtext('publish_odom_tf'), 'false')
                for key, value in dict(update_rate=50, wheel_separation=.16, wheel_diameter=.066,
                                       max_wheel_acceleration=2., max_wheel_torque=2.).items():
                    self.assertEqual(float(plugin.findtext(key)), value)

                body = model.find("link[@name='body']")
                radius = float(body.findtext("collision[@name='chassis']/geometry/cylinder/radius"))
                self.assertEqual(radius, .15)
                supports = body.findall('collision/geometry/sphere')
                self.assertEqual(len(supports), 2)
                for support in body.findall('collision'):
                    if support.get('name') == 'chassis':
                        continue
                    dx, dy, dz = numbers(support, 'pose')[:3]
                    r = float(support.findtext('geometry/sphere/radius'))
                    self.assertLess(hypot(dx, dy)+r, radius)
                    self.assertAlmostEqual(numbers(body, 'pose')[2]+dz-r, 0.)

                for side, offset in (('left', .08), ('right', -.08)):
                    tire = model.find(f"link[@name='{side}']")
                    joint = model.find(f"joint[@name='{side}_joint']")
                    self.assertEqual(joint.get('name'), plugin.findtext(f'{side}_joint'))
                    self.assertEqual(joint.get('type'), 'revolute')
                    self.assertEqual(numbers(joint, 'axis/xyz'), (0., 1., 0.))
                    self.assertEqual(numbers(tire, 'pose')[:3], (0., offset, .033))
                    self.assertAlmostEqual(numbers(tire, 'collision/pose')[3], pi/2)
                    geometry = tire.find('collision/geometry/cylinder')
                    r, length = float(geometry.findtext('radius')), float(geometry.findtext('length'))
                    self.assertEqual(r, .033)
                    self.assertLess(hypot(r, abs(offset)+length/2), radius)

    def test_refuse_overlap_and_mismatched_scale(self):
        with self.assertRaisesRegex(ValueError, '20 cm'):
            scene.world(dict(self.case, cell_size_m=.1), 'test', None)
        with self.assertRaisesRegex(ValueError, 'namespace'):
            scene.world(self.case, '<invalid>', None)
        with patch.object(scene, 'obstacles', return_value=[(1.1, -3.2, 1.2, -3.)]):
            with self.assertRaisesRegex(ValueError, 'R1 starts'):
                scene.world(self.case, 'test', None)
        self.case['robots'][1]['start'] = [7, 15]
        with self.assertRaisesRegex(ValueError, 'Overlapping'):
            scene.world(self.case, 'test', None)

    @unittest.skipUnless(MAP, 'Check out the pinned TurtleBot3 source under turtle/ for the real map')
    def test_sdf_matches_every_original_fine_pixel(self):
        pixels = MAP.with_name('my_map.pgm').read_bytes().removeprefix(b'P5\n128 123\n255\n')
        root = ET.fromstring(scene.world(self.case, 'three_42', MAP))
        walls = root.find("world/model[@name='map']")
        self.assertEqual(walls.findtext('static'), 'true')
        boxes = []
        for collision in walls.findall('link/collision'):
            x, y, z = numbers(collision, 'pose')[:3]
            w, h, depth = numbers(collision, 'geometry/box/size')
            self.assertAlmostEqual(z - depth/2, 0.)
            self.assertGreater(depth, .15)
            boxes.append((x-w/2, y-h/2, x+w/2, y+h/2))
        self.assertEqual(len(boxes), 174)
        self.assertEqual(list(map(cell_bounds, boxes)), list(map(cell_bounds, scene.obstacles(MAP))))
        counts = [0] * (128*123)
        for box in boxes[:-4]:
            left, bottom, right, top = cell_bounds(box)
            for row in range(-top, -bottom):
                for col in range(left, right):
                    counts[row*128+col] += 1
        self.assertEqual(counts, [int(gray <= 205) for gray in pixels])
        self.assertEqual(sum(counts), 7854)
        for row, tiles in enumerate(self.case['grid']):
            for col, tile in enumerate(tiles):
                if tile == '.':
                    x, y = scene.xy((col, row))
                    distance = min(hypot(max(l-x, x-r, 0.), max(b-y, y-t, 0.))
                                   for l, b, r, t in boxes)
                    self.assertGreater(distance, .15)
