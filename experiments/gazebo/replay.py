"""Audit a recorded simultaneous Gazebo drive without a ROS installation."""

import argparse
import csv
from gzip import open as gzopen
from hashlib import sha256
from itertools import combinations, pairwise
import json
from math import dist, hypot, isclose, isfinite
from pathlib import Path
import sys

from .clearance import Clearance
from .control import HEADER, NS, ROBOTS, xy
from .independent import TRIAL_POLICIES, STEP_HEADER, controller
from .scene import BODY_RADIUS, obstacles
from tools.replan_study import SEEDS, case

CAPTURES = Path(__file__).resolve().parents[2] / 'examples/fleet'
REQUIRED_M = 2*BODY_RADIUS + .05


def closest_pass(a, b, c, d):
    """Closest distance and fraction of a synchronized move a→b against c→d."""
    x, y = a[0]-c[0], a[1]-c[1]
    u, v = b[0]-d[0]-x, b[1]-d[1]-y
    length2 = u*u + v*v
    t = min(1., max(0., -(x*u+y*v)/length2)) if length2 else 0.
    return hypot(x+t*u, y+t*v), t


def samples(stream, policy='barrier'):
    reader = csv.reader(stream)
    header = HEADER if policy == 'barrier' else STEP_HEADER
    index = 2 if policy == 'barrier' else 4
    if next(reader, None) != header:
        raise ValueError('Invalid telemetry header')
    for n, row in enumerate(reader, 2):
        values = list(map(float, row[index:]))
        if len(row) != len(header) or not all(map(isfinite, values)):
            raise ValueError(f'Invalid telemetry at row {n}')
        poses = {r: tuple(values[i:i+3]) for r, i in zip(ROBOTS, range(0, 15, 5))}
        commands = {r: tuple(values[i:i+2]) for r, i in zip(ROBOTS, range(3, 15, 5))}
        progress = int(row[1]) if index == 2 else tuple(map(int, row[1:index]))
        yield int(row[0]), progress, poses, commands


def audit(stream, scene, plan, walls=None, *, policy='barrier', detail=False):
    """Check all triples including the final stationary second, without resampling."""
    fleet = controller(plan, policy)
    previous = None
    frames = max_gap = 0
    worst = travel = 0.
    nearest = (float('inf'),)
    wall = float('inf')
    for stamp, tick, poses, commands in samples(stream, policy):
        frames += 1
        start_ticks = (fleet.tick,)*3 if policy == 'barrier' else fleet.tick
        moving = not fleet.done
        last = fleet.last
        expected = fleet.step(stamp, poses)
        if tick != fleet.tick:
            raise ValueError(f'Unexpected barrier at {stamp}')
        for r, start_tick in zip(ROBOTS, start_ticks):
            if any(not isclose(x, y, abs_tol=1e-9, rel_tol=0)
                   for x, y in zip(expected[r], commands[r])):
                raise ValueError(f'{r} command mismatch at {stamp}')
            # Distance from the observed center to its reserved segment, also
            # covering stationary service, mid-route waits and parked vehicles.
            p = poses[r][:2]
            err, _ = closest_pass(fleet.target(r, start_tick),
                                  fleet.target(r, start_tick+1), p, p)
            worst = max(worst, err)
            if err > .025:
                raise ValueError(f'{r} left its tracking corridor at {stamp}')
        if previous is not None:
            gap = stamp-last
            max_gap = max(max_gap, gap)
            for r in ROBOTS:
                a, b = previous[r][:2], poses[r][:2]
                if dist(a, b) > .35*gap/NS + .001:
                    raise ValueError(f'{r} pose discontinuity at {stamp}')
                if moving:
                    travel += dist(a, b)
                if walls is not None:
                    wall = min(wall, walls.distance(a, b))
            for a, b in combinations(ROBOTS, 2):
                distance, fraction = closest_pass(previous[a], poses[a], previous[b], poses[b])
                nearest = min(nearest, (distance, last-fleet.boundaries[0]+fraction*gap, a, b))
        previous = poses

    events = fleet.boundaries
    if not fleet.done or fleet.last-events[-1] < NS:
        raise ValueError('Missing the final barrier or stationary second')
    distance, instant, a, b = nearest
    if distance < REQUIRED_M or wall <= BODY_RADIUS:
        raise ValueError('Insufficient spacing along the recorded segments')
    jobs = {j['id']: j for j in scene['tasks']}
    completed = set()
    timing = {}
    for route in plan['routes']:
        r = route['robot_id']
        times = events if policy == 'barrier' else fleet.times[r]
        if any(y-x < NS for x, y in pairwise(times)):
            raise ValueError(f'Short interval for {r}')
        timing[r+'_home_s'] = (times[len(route['cells'])-1]-events[0])/NS
        if policy != 'barrier':
            timing[r+'_blocked_s'] = fleet.blocked_ns[r]/NS
        if fleet.target(r, 0) != fleet.target(r, fleet.finish):
            raise ValueError(f'{r} route did not return to its base')
        for visit in route['visits']:
            name = visit['task_id']
            first, end = visit['arrival_tick'], visit['end_tick']
            job = jobs[name]
            if (name in completed or not 0 <= first <= end < len(times)
                    or times[end]-times[first] < job['service_s']*NS
                    or any(fleet.target(r, t) != xy(job['cell']) for t in range(first, end+1))):
                raise ValueError(f'Invalid service for {name}')
            completed.add(name)
            timing[name+'_start_s'] = (times[first]-events[0])/NS
    if completed != jobs.keys():
        raise ValueError('Missing service')
    return dict(frames=frames, max_gap_ms=max_gap/1e6, jobs=len(completed),
                planned_s=fleet.finish, elapsed_s=(events[-1]-events[0])/NS,
                traveled_m=round(travel, 5), closest_pair=f'{a}/{b}',
                closest_s=round(instant/NS, 5), min_center_m=round(distance, 6),
                min_body_gap_m=round(distance-2*BODY_RADIUS, 6),
                min_wall_gap_m=None if walls is None else round(wall-BODY_RADIUS, 6),
                max_tracking_m=round(worst, 6),
                max_return_error_m=round(max(dist(previous[r][:2], fleet.target(r, 0))
                                             for r in ROBOTS), 6),
                **(timing if detail else {}))


def replay(seed, path, walls=None, *, policy='barrier', detail=False):
    scene, plan = case(seed)
    opener = gzopen if path.suffix == '.gz' else open
    with opener(path, 'rt', newline='', encoding='utf8') as stream:
        return dict(seed=seed, **audit(stream, scene, plan, walls, policy=policy, detail=detail))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, help='Pinned trinary YAML for wall clearance')
    parser.add_argument('--trace', type=Path, help='One fresh poses.csv instead of archived drives')
    parser.add_argument('--seed', type=int, choices=SEEDS, help='Layout of the fresh trace')
    parser.add_argument('--policy', choices=TRIAL_POLICIES, default='barrier')
    args = parser.parse_args(argv)
    if (args.trace is None) != (args.seed is None):
        parser.error('Use --trace and --seed together')
    if not args.trace and args.policy != 'barrier':
        parser.error('Choose a --trace and --seed to audit an independent run')
    try:
        walls = Clearance(obstacles(args.map)) if args.map else None
        if args.trace:
            rows = [replay(args.seed, args.trace, walls, policy=args.policy, detail=True)]
        else:
            manifest = json.loads((CAPTURES/'source.json').read_text(encoding='utf8'))
            rows = []
            for seed in SEEDS:
                path = CAPTURES/f'{seed}.csv.gz'
                with gzopen(path, 'rb') as stream:
                    if sha256(stream.read()).hexdigest() != manifest['csv_sha256'][str(seed)]:
                        raise ValueError(f'Changed CSV for seed {seed}')
                rows.append(replay(seed, path, walls))
        writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    except (OSError, ValueError, RuntimeError, EOFError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
