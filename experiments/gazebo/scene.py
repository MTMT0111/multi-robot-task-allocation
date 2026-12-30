"""Offline Gazebo Classic world for three disc-shaped differential drives.

Use the image's upper left corner as (0, 0). The original ROS map origin is
irrelevant here: this experiment uses the same image frame as make_pillars.
"""

from itertools import combinations
from math import dist, hypot, pi
from pathlib import Path
import re

from tools.make_pillars import navigation_grid
from .control import ROBOTS, xy


BODY_RADIUS = .15
TRACK = .16
WHEEL_RADIUS = .033
WHEEL_WIDTH = .02
BODY_HEIGHT = .06
BODY_Z = 2*WHEEL_RADIUS + BODY_HEIGHT/2
PIXEL = .05
COLORS = {'R1': '.05 .33 .75', 'R2': '.92 .37 .08', 'R3': '.04 .55 .38'}


def rectangles(pixels, width, height):
    """Merge identical nonfree runs on consecutive P5 rows into disjoint boxes.

    Return (xmin, ymin, xmax, ymax) in metres, with four walls just outside the
    image. In this unnegated map gray 205 is unknown, and 206 is already free.
    """
    if min(width, height) <= 0 or len(pixels) != width * height:
        raise ValueError('Expected one grayscale byte per fine cell')
    boxes, active = [], {}
    for y in range(height + 1):  # An empty final row closes the remaining runs.
        row = pixels[y*width:(y+1)*width]
        runs = [match.span() for match in re.finditer(rb'[\x00-\xcd]+', row)]
        continuing = {span: active.pop(span, y) for span in runs}
        for (left, right), top in active.items():
            boxes.append((left*PIXEL, -y*PIXEL, right*PIXEL, -top*PIXEL))
        active = continuing
    w, h = width*PIXEL, height*PIXEL
    boxes.extend([(-PIXEL, -h, 0., 0.), (w, -h, w+PIXEL, 0.),
                  (-PIXEL, 0., w+PIXEL, PIXEL), (-PIXEL, -h-PIXEL, w+PIXEL, -h)])
    return boxes


def obstacles(map_file):
    """Read the pinned fine map. Never reuse the inflated planning tiles as walls."""
    path = Path(map_file)
    navigation_grid(path)  # Reuse the project's YAML and PGM digest checks.
    image = path.with_name('my_map.pgm').read_bytes()
    return rectangles(image.removeprefix(b'P5\n128 123\n255\n'), 128, 123)


def _wall(index, bounds):
    left, bottom, right, top = bounds
    pose = f'<pose>{(left+right)/2:.6f} {(bottom+top)/2:.6f} .12 0 0 0</pose>'
    size = f'{right-left:.6f} {top-bottom:.6f} .24'
    shape = f'<geometry><box><size>{size}</size></box></geometry>'
    return (f'<collision name="wall_{index}">{pose}{shape}</collision>'
            f'<visual name="wall_visual_{index}">{pose}{shape}</visual>')


def _inertial(mass, radius, length, *, wheel=False):
    """Solid cylinder aligned with +Z for the body or +Y for a wheel."""
    axial = mass * radius**2 / 2
    transverse = mass * (3*radius**2 + length**2) / 12
    iy, iz = (axial, transverse) if wheel else (transverse, axial)
    return f"""<inertial><mass>{mass}</mass><inertia>
      <ixx>{transverse}</ixx><iyy>{iy}</iyy><izz>{iz}</izz>
      <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
    </inertia></inertial>"""


def _wheel(side, y):
    # Rotate the cylinder, keeping the link and joint frame unrotated.
    tire = f"""<pose>0 0 0 {pi/2} 0 0</pose><geometry><cylinder>
        <radius>{WHEEL_RADIUS}</radius><length>{WHEEL_WIDTH}</length>
      </cylinder></geometry>"""
    return f"""
    <link name="{side}">
      <pose>0 {y} {WHEEL_RADIUS} 0 0 0</pose>
      {_inertial(.10, WHEEL_RADIUS, WHEEL_WIDTH, wheel=True)}
      <collision name="tire">{tire}
        <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>
      </collision>
      <visual name="tire_visual">{tire}</visual>
    </link>
    <joint name="{side}_joint" type="revolute">
      <parent>body</parent><child>{side}</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>"""


def _robot(robot, namespace, center):
    x, y = center
    body = f"""<geometry><cylinder><radius>{BODY_RADIUS}</radius>
      <length>{BODY_HEIGHT}</length></cylinder></geometry>"""
    # Symmetric low-friction supports keep the chassis level in reverse as well.
    supports = ''.join(f"""
      <collision name="support_{i}"><pose>{dx} 0 {.018-BODY_Z} 0 0 0</pose>
        <geometry><sphere><radius>.018</radius></sphere></geometry>
        <surface><friction><ode><mu>.001</mu><mu2>.001</mu2></ode></friction></surface>
      </collision>""" for i, dx in enumerate((-.10, .10)))
    return f"""
  <model name="{robot}">
    <pose>{x} {y} .001 0 0 0</pose>
    <link name="body">
      <pose>0 0 {BODY_Z} 0 0 0</pose>
      {_inertial(1.2, BODY_RADIUS, BODY_HEIGHT)}
      <collision name="chassis">{body}</collision>
      <visual name="shell">{body}<material><diffuse>{COLORS[robot]} 1</diffuse></material></visual>
      {supports}
    </link>
    {_wheel('left', TRACK/2)}
    {_wheel('right', -TRACK/2)}
    <plugin name="drive_{robot}" filename="libgazebo_ros_diff_drive.so">
      <ros><namespace>/{namespace}/{robot}</namespace></ros>
      <update_rate>50</update_rate>
      <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint>
      <wheel_separation>{TRACK}</wheel_separation><wheel_diameter>{2*WHEEL_RADIUS}</wheel_diameter>
      <max_wheel_torque>2.0</max_wheel_torque>
      <max_wheel_acceleration>2.0</max_wheel_acceleration>
      <odometry_source>1</odometry_source><odometry_frame>world</odometry_frame>
      <robot_base_frame>{robot}_body</robot_base_frame>
      <publish_odom>true</publish_odom><publish_odom_tf>false</publish_odom_tf>
    </plugin>
  </model>"""


def world(scene, namespace, map_file) -> str:
    """Build one SDF world. The plugin uses cmd_vel and odom under each namespace."""
    if not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*', namespace):
        raise ValueError('Expected a single ROS namespace token')
    if scene['cell_size_m'] != .2:
        raise ValueError('Expected a 20 cm navigation grid')
    centers = {r['id']: xy(r['start']) for r in scene['robots']}
    if len(scene['robots']) != len(ROBOTS) or set(centers) != set(ROBOTS):
        raise ValueError('Expected one start each for R1, R2, R3')
    if any(dist(a, b) <= 2*BODY_RADIUS for a, b in combinations(centers.values(), 2)):
        raise ValueError('Overlapping robot starts')
    boxes = obstacles(map_file)
    for robot, (x, y) in centers.items():
        if any(hypot(max(l-x, x-r, 0.), max(b-y, y-t, 0.)) <= BODY_RADIUS
               for l, b, r, t in boxes):
            raise ValueError(f'{robot} starts in contact with the map')
    walls = '\n'.join(_wall(i, bounds) for i, bounds in enumerate(boxes))
    robots = ''.join(_robot(r, namespace, centers[r]) for r in ROBOTS)
    return f"""<sdf version="1.6">
<world name="fleet">
  <physics type="ode">
    <max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate>
    <ode><solver><type>quick</type><iters>100</iters></solver></ode>
  </physics>
  <model name="ground"><static>true</static><link name="floor">
    <collision name="flat"><geometry><plane><normal>0 0 1</normal>
      <size>100 100</size></plane></geometry></collision>
  </link></model>
  <model name="map"><static>true</static><link name="walls">
    {walls}
  </link></model>
  {robots}
</world>
</sdf>
"""
