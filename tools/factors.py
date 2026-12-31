"""Audit the twelve layout-63 drives and compute matched differences."""

import argparse
import csv
import gzip
from hashlib import sha256
import io
import json
from pathlib import Path
import sys

from experiments.gazebo.clearance import Clearance
from experiments.gazebo.independent import FACTORS
from experiments.gazebo.control import NS
from experiments.gazebo.replay import audit, samples
from experiments.gazebo.scene import obstacles
from tools.replan_study import case
from tools.sweep import export


ARCHIVE = Path(__file__).resolve().parents[1] / 'examples/factors'
LAYOUT = 63
ORDERS = {42: ['local', 'delay', 'offset', 'stress'],
          314: ['offset', 'stress', 'delay', 'local'],
          2026: ['stress', 'local', 'offset', 'delay']}
METRICS = ('min_body_gap_m', 'max_tracking_m', 'elapsed_s', 'R3_blocked_s', 'R3_home_s',
           'R3_step44_command_s')


def plan_digest(plan):
    return sha256(json.dumps(plan, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def recordings(root=ARCHIVE):
    """Yield the original decompressed CSV bytes, verified before decoding."""
    info = json.loads((root/'source.json').read_text(encoding='utf8'))
    if info['layout'] != LAYOUT or info['orders'] != {str(k): v for k, v in ORDERS.items()}:
        raise ValueError('Changed layout or condition order')
    if plan_digest(case(LAYOUT)[1]) != info['plan_sha256']:
        raise ValueError('Plan differs from the captured experiment')
    digests = info['csv_sha256']
    expected = {f'{seed}-{policy}' for seed in ORDERS for policy in FACTORS}
    names = info['trace_files']
    if (set(digests) != expected or set(names) != expected
            or not set(names.values()) <= {key+'.csv.gz' for key in expected}):
        raise ValueError('Incomplete records')
    for seed in ORDERS:
        for policy in FACTORS:
            key = f'{seed}-{policy}'
            with gzip.open(root/names[key], 'rb') as stream:
                raw = stream.read()
            if sha256(raw).hexdigest() != digests[key]:
                raise ValueError(f'Changed CSV for {key}')
            yield seed, policy, raw


def crossing(raw, policy):
    """Measure the wait directly from progress counters and commands.

    On this plan R3 cannot start step 44 until R2 finishes step 43.
    A release can only affect the encounter after the corresponding message.
    """
    start = ready = clear = None
    for stamp, steps, _, commands in samples(io.StringIO(raw.decode('utf8')), policy):
        if start is None:
            start = stamp
        if steps[1] == 43 and clear is None:
            clear = stamp
        if steps[2] == 43:
            if ready is None:
                ready = stamp
            if any(commands['R3']):
                if clear is None or stamp <= clear:
                    raise ValueError('R3 moved before R2 cleared step 43')
                return dict(R3_step43_s=(ready-start)/NS, R2_step43_s=(clear-start)/NS,
                            R3_step44_command_s=(stamp-start)/NS)
    raise ValueError('Missing R3 departure command')


def study(walls=None, root=ARCHIVE):
    scene, plan = case(LAYOUT)
    for seed, policy, raw in recordings(root):
        delay, offset = FACTORS[policy]
        result = audit(io.StringIO(raw.decode('utf8')), scene, plan, walls,
                       policy=policy, detail=True)
        yield dict(layout=LAYOUT, world_seed=seed, policy=policy, delay=int(delay),
                   offset=int(offset), order=1+ORDERS[seed].index(policy),
                   **result, **crossing(raw, policy))


def contrasts(rows):
    """Paired treatment minus reference, never pooling unlike world seeds."""
    grouped = {(row['world_seed'], row['policy']): row for row in rows}
    if len(grouped) != len(rows) or set(grouped) != {(s, p) for s in ORDERS for p in FACTORS}:
        raise ValueError('Expected one result per seed and condition')
    for seed in ORDERS:
        for name, fixed, before, after in [('delay', 'offset_off', 'local', 'delay'),
                                           ('delay', 'offset_on', 'offset', 'stress'),
                                           ('offset', 'delay_off', 'local', 'offset'),
                                           ('offset', 'delay_on', 'delay', 'stress')]:
            a, b = grouped[seed, before], grouped[seed, after]
            diff = {'delta_'+k: round(b[k]-a[k], 6) for k in METRICS}
            yield dict(world_seed=seed, changed=name, fixed=fixed, before=before,
                       after=after, **diff)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, help='Pinned trinary YAML for optional wall checks')
    parser.add_argument('--svg', type=Path, help='New chart path')
    parser.add_argument('--deltas', type=Path, help='New CSV path for paired differences')
    args = parser.parse_args(argv)
    try:
        paths = [p for p in (args.svg, args.deltas) if p is not None]
        if (len(set(p.resolve() for p in paths)) != len(paths)
                or any(p.exists() or p.is_symlink() for p in paths)):
            raise ValueError('Use distinct new output paths')
        rows = list(study(Clearance(obstacles(args.map)) if args.map else None))
        if args.svg:
            from tools.factor_plot import render
            with args.svg.open('x', encoding='utf8', newline='\n') as f:
                f.write(render(rows))
        if args.deltas:
            with args.deltas.open('x', encoding='utf8', newline='') as f:
                export(list(contrasts(rows)), f)
        export(rows, sys.stdout)
    except (ValueError, RuntimeError, OSError, csv.Error, EOFError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
