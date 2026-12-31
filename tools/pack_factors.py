"""Verify the complete GitHub Actions download before archiving original CSV bytes."""

import argparse
import csv
import gzip
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path
import re

from experiments.gazebo.control import NS, ROBOTS, closest
from experiments.gazebo.independent import FACTORS
from experiments.gazebo.replay import audit, samples
from experiments.gazebo.scene import obstacles
from experiments.gazebo.clearance import Clearance
from tools.factors import LAYOUT, ORDERS, plan_digest
from tools.replan_study import case


def collect(folder, seed, policy, scene, plan, walls):
    """Compare commands, progress and measured geometry with the job's own audit."""
    summary = json.loads((folder/'summary.json').read_text(encoding='utf8'))
    if (summary['layout'], summary['world_seed'], summary['policy']) != (LAYOUT, seed, policy):
        raise ValueError(f'Unexpected condition in {folder}')
    if json.loads((folder/'plan.json').read_text(encoding='utf8')) != plan:
        raise ValueError(f'Plan mismatch in {folder}')
    raw = (folder/'poses.csv').read_bytes()
    text = raw.decode('utf8')
    row = audit(StringIO(text), scene, plan, walls, policy=policy, detail=True)
    with (folder/'audit.csv').open(encoding='utf8', newline='') as f:
        expected = dict(seed=str(LAYOUT), **{k: str(v) for k, v in row.items()})
        if list(csv.DictReader(f)) != [expected]:
            raise ValueError(f'Job audit mismatch in {folder}')
    stamps, lowest = {}, float('inf')
    for stamp, ticks, positions, _ in samples(StringIO(text), policy):
        lowest = min(lowest, closest(positions)[0])
        stamps.setdefault(ticks, stamp)
    by_robot = {}
    for i, robot in enumerate(ROBOTS):
        first = {}
        for counts, stamp in stamps.items():
            first.setdefault(counts[i], stamp)
        by_robot[robot] = list(first.values())
    if (row['frames'] != summary['paired_frames'] or summary['elapsed_s'] != row['elapsed_s']
            or abs(lowest-summary['observed_min_m']) > 1e-10
            or summary['boundaries_ns'] != list(stamps.values())
            or summary['robot_boundaries_ns'] != by_robot
            or any(summary['blocked_ns'][r]/NS != row[r+'_blocked_s'] for r in ROBOTS)):
        raise ValueError(f'Controller summary mismatch in {folder}')
    return raw, summary['incomplete_stamps']


def pack(root, run, out, map_file):
    if out.exists() or out.is_symlink() or not re.fullmatch(r'[1-9][0-9]*', run):
        raise ValueError('Expected a new output folder and a numeric run ID')
    scene, plan = case(LAYOUT)
    walls = Clearance(obstacles(map_file))
    files, by_digest = {}, {}
    info = dict(run=f'https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/{run}',
                layout=LAYOUT, map_commit='5c00d19e09c9844cb2c625e2f83e8e71daf3c611',
                plan_sha256=plan_digest(plan), orders=ORDERS, csv_sha256={},
                trace_files={}, incomplete_stamps={})
    for seed, order in ORDERS.items():
        trial = root/f'factors-{seed}'
        if (trial/'order.txt').read_text(encoding='utf8').split() != order:
            raise ValueError(f'Unexpected trial order for {seed}')
        for policy in FACTORS:
            folder = trial/policy
            sha = (folder/'source.txt').read_text(encoding='utf8').strip()
            if not re.fullmatch(r'[0-9a-f]{40}', sha) or info.setdefault('commit', sha) != sha:
                raise ValueError('Expected a single source revision')
            with (folder/'packages.tsv').open(encoding='utf8') as stream:
                packages = dict(csv.reader(stream, delimiter='\t'))
            versions = {k: packages[k] for k in ('gazebo', 'ros-humble-gazebo-plugins',
                        'ros-humble-gazebo-ros', 'ros-humble-rclpy', 'ros-humble-rmw-cyclonedds-cpp')}
            if info.setdefault('packages', versions) != versions:
                raise ValueError('Different simulation package versions')
            key = f'{seed}-{policy}'
            raw, incomplete = collect(folder, seed, policy, scene, plan, walls)
            digest = sha256(raw).hexdigest()
            info['csv_sha256'][key] = digest
            info['incomplete_stamps'][key] = incomplete
            # Audit every run before sharing any byte-identical payloads.
            name = by_digest.setdefault(digest, key+'.csv.gz')
            info['trace_files'][key] = name
            if name not in files:
                files[name] = gzip.compress(raw, mtime=0)
    out.mkdir()
    for name, data in files.items():
        (out/name).write_bytes(data)
    (out/'source.json').write_text(json.dumps(info, indent=2)+'\n', encoding='utf8', newline='\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='Parent of the downloaded factors-* folders')
    parser.add_argument('run')
    parser.add_argument('output', type=Path)
    parser.add_argument('--map', type=Path, required=True)
    args = parser.parse_args()
    pack(args.root, args.run, args.output, args.map)
