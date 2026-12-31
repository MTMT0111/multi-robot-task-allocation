"""Bundle three layouts and three Gazebo coordination policies for offline playback."""

import argparse
import csv
import gzip
import json
from pathlib import Path

from experiments.gazebo.control import NS, ROBOTS, closest
from experiments.gazebo.independent import POLICIES
from experiments.gazebo.replay import CAPTURES, samples
from experiments.gazebo.scene import BODY_RADIUS
from task_allocation.plot import COLORS
from tools.replan_study import SEEDS, case


def recording(seed, folder=CAPTURES, *, policy='barrier', layout=None):
    """Preserve all frames through the first completion of all individual routes."""
    if policy not in POLICIES:
        raise ValueError(f'Unknown policy {policy}')
    scene, plan = layout if layout is not None else case(seed)
    routes = {r['robot_id']: r for r in plan['routes']}
    limits = tuple(routes[r]['finish_tick'] for r in ROBOTS)
    frames = []
    boundaries = [[] for _ in ROBOTS]
    minimum = float('inf')
    suffix = '' if policy == 'barrier' else f'-{policy}'
    path = Path(folder) / f'{seed}{suffix}.csv.gz'
    with gzip.open(path, 'rt', encoding='utf8', newline='') as stream:
        for stamp, tick, poses, _ in samples(stream, policy):
            if not frames:
                start = stamp
            # Barrier ticks continue while a shorter route remains parked.
            steps = tuple(min(tick, n) for n in limits) if policy == 'barrier' else tick
            for n, count, indices in zip(limits, steps, boundaries, strict=True):
                if count > n or count < 0:
                    raise ValueError(f'{path}: step beyond route')
                if count == len(indices):
                    indices.append(len(frames))
                elif count != len(indices)-1:
                    raise ValueError(f'{path}: missing or reversed step')
            if frames and stamp-start <= frames[-1][0]:
                raise ValueError(f'{seed}: non-increasing timestamp')
            distance, a, b = closest(poses)
            if distance < minimum:
                minimum, nearest = distance, len(frames)
            # Nanoseconds, completed ticks, body gap in micrometers, pair indices,
            # then three (x, y, heading) triples in 10 µm and 0.0001 rad units.
            frame = [stamp-start, steps, round((distance-2*BODY_RADIUS)*1e6),
                     ROBOTS.index(a), ROBOTS.index(b)]
            for name in ROBOTS:
                x, y, yaw = poses[name]
                frame.extend((round(x*1e5), round(y*1e5), round(yaw*1e4)))
            frames.append(frame)
            if steps == limits:
                break
        else:
            raise ValueError(f'{seed}: incomplete fleet recording')
    return dict(seed=seed, policy=policy, frames=frames, nearest=nearest, steps=sum(limits),
                robots=[dict(name=r, color=COLORS[i], visits=routes[r]['visits'],
                             cells=routes[r]['cells'], finish=limits[i], boundaries=boundaries[i])
                        for i, r in enumerate(ROBOTS)],
                tasks={t['id']: t['cell'] for t in scene['tasks']},
                grid=scene['grid'], cell=scene['cell_size_m'], radius=BODY_RADIUS,
                planned=plan['makespan_ticks']*plan['tick_s'], ns=NS)


def render(folder=CAPTURES):
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf8')
    runs = []
    for seed in SEEDS:
        layout = case(seed)
        runs.extend(recording(seed, folder, policy=p, layout=layout) for p in POLICIES)
    data = json.dumps(runs, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
    return template.replace('__RECORDINGS__', data)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--html', type=Path, required=True, help='new offline HTML file')
    output = parser.parse_args(argv).html
    try:
        if output.exists() or output.is_symlink():
            raise ValueError(f'output already exists: {output}')
        page = render()
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(page)
    except (ValueError, OSError, EOFError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
