"""Run one simultaneous three-robot Gazebo Classic drive in a private ROS domain."""

import argparse
from contextlib import contextmanager
import csv
import json
from math import atan2
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic
from uuid import uuid4

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from .control import HEADER, NS, ROBOTS, ZERO, closest
from .independent import TRIAL_POLICIES, STEP_HEADER, controller as make_controller
from .scene import world
from task_allocation import solve
from task_allocation.replan import replan
from tools.sweep import layouts


@contextmanager
def simulation(folder, sdf, world_seed):
    path = folder/'fleet.world'
    path.write_text(sdf, encoding='utf8')
    with (folder/'server.log').open('xb') as log:
        proc = subprocess.Popen(['gzserver', '--verbose', '--seed', str(world_seed), '-s',
                                 'libgazebo_ros_init.so', str(path)],
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


def run(node, process, namespace, folder, plan, policy, layout, world_seed):
    controller = make_controller(plan, policy)
    latest, pending = {}, {}
    lows = []
    dropped = 0
    pubs = {r: node.create_publisher(Twist, f'/{namespace}/{r}/cmd_vel', 1) for r in ROBOTS}

    def publish(robot, command):
        msg = Twist()
        msg.linear.x, msg.angular.z = command
        pubs[robot].publish(msg)

    with (folder/'poses.csv').open('x', encoding='utf8', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(HEADER if policy == 'barrier' else STEP_HEADER)

        def receive(r, msg):
            nonlocal dropped
            if msg.header.frame_id != 'world' or msg.child_frame_id != f'{r}_body':
                raise RuntimeError(f'Unexpected odometry frame {msg.header.frame_id}, {msg.child_frame_id}')
            stamp = msg.header.stamp.sec*NS + msg.header.stamp.nanosec
            if stamp <= latest.get(r, -1):
                raise RuntimeError(f'Clock reversal for {r}')
            latest[r] = stamp
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            poses = pending.setdefault(stamp, {})
            poses[r] = (p.x, p.y, yaw)
            if len(poses) < 3:
                return
            pending.pop(stamp)
            for old in [t for t in pending if t < stamp]:
                if controller.last is not None:
                    dropped += 1
                del pending[old]
            if controller.last is None and (stamp < NS or node.get_clock().now().nanoseconds <= 0
                    or any(pub.get_subscription_count() != 1 for pub in pubs.values())):
                return
            tick = controller.tick
            commands = controller.step(stamp, poses)
            lows.append(closest(poses)[0])
            row = [stamp, controller.tick] if policy == 'barrier' else [stamp, *controller.tick]
            for robot in ROBOTS:
                publish(robot, commands[robot])
                row.extend((*poses[robot], *commands[robot]))
            writer.writerow(row)
            if controller.tick != tick:
                print(f'tick {controller.tick}/{controller.finish} at {stamp/NS:.2f} s, '
                      f'min distance {min(lows):.4f} m', flush=True)

        for r in ROBOTS:
            node.create_subscription(Odometry, f'/{namespace}/{r}/odom',
                                     lambda msg, robot=r: receive(robot, msg), qos_profile_sensor_data)
        before = monotonic()
        try:
            while not controller.done or controller.last - controller.boundaries[-1] < NS:
                if process.poll() is not None:
                    raise RuntimeError(f'gzserver exited with {process.returncode}')
                if monotonic() - before > (660 if controller.last else 55):
                    raise TimeoutError(f'Check stamp alignment {latest} tick {controller.tick}')
                rclpy.spin_once(node, timeout_sec=.2)
        finally:
            for r in ROBOTS:
                publish(r, ZERO)
    summary = dict(policy=policy, layout=layout, world_seed=world_seed,
                   boundaries_ns=controller.boundaries, paired_frames=len(lows),
                   incomplete_stamps=dropped, observed_min_m=min(lows),
                   elapsed_s=(controller.boundaries[-1]-controller.boundaries[0])/NS)
    if policy != 'barrier':
        summary.update(robot_boundaries_ns=controller.times, blocked_ns=controller.blocked_ns)
    (folder/'summary.json').write_text(json.dumps(summary, indent=2)+'\n', encoding='utf8')
    print('Completed', summary['paired_frames'], 'frames,', summary['elapsed_s'], 's')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('seed', type=int, choices=(11, 63, 83))
    parser.add_argument('map', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--policy', choices=TRIAL_POLICIES, default='barrier')
    parser.add_argument('--world-seed', type=int, default=42,
                        help='Gazebo seed, independent of the task layout')
    args = parser.parse_args()
    if not 0 < args.world_seed < 2**31:
        parser.error('Expected a positive 31-bit simulator seed')
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') != str(100+args.seed):
        raise SystemExit('Use the dedicated Gazebo runner')
    scene = next(s for n, s in layouts() if n == args.seed)
    plan = replan(scene, solve(scene)['optimal'], separation_m=.40)
    if plan['status'] != 'feasible' or plan['tick_s'] != 1 or scene['cell_size_m'] != .2:
        raise ValueError('Simulation requires a feasible 20 cm, one-second plan')
    folder = args.output.resolve()
    folder.mkdir()
    (folder/'plan.json').write_text(json.dumps(plan, indent=2)+'\n', encoding='utf8')
    namespace = 'three_' + uuid4().hex
    sdf = world(scene, namespace, args.map.resolve())
    rclpy.init(args=[])
    node = rclpy.create_node(namespace, parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        with simulation(folder, sdf, args.world_seed) as process:
            run(node, process, namespace, folder, plan, args.policy, args.seed, args.world_seed)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
