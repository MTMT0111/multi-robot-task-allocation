"""Package all three recorded Gazebo runs in a self-contained HTML player."""

import argparse
import csv
import gzip
import json
from pathlib import Path

from experiments.gazebo.control import NS, ROBOTS, closest
from experiments.gazebo.replay import CAPTURES, samples
from experiments.gazebo.scene import BODY_RADIUS
from task_allocation.plot import COLORS
from tools.replan_study import SEEDS, case


def recording(seed, folder=CAPTURES):
    """Preserve every synchronized sample up to the first completed fleet tick."""
    scene, plan = case(seed)
    routes = {r['robot_id']: r for r in plan['routes']}
    frames, boundaries = [], []
    minimum = float('inf')
    with gzip.open(folder / f'{seed}.csv.gz', 'rt', encoding='utf8', newline='') as stream:
        for stamp, tick, poses, _ in samples(stream):
            if not frames:
                start = stamp
            if tick == len(boundaries):
                boundaries.append(len(frames))
            elif tick != len(boundaries)-1 or not frames:
                raise ValueError(f'{seed}: missing or reversed tick')
            if frames and stamp-start <= frames[-1][0]:
                raise ValueError(f'{seed}: non-increasing timestamp')
            distance, a, b = closest(poses)
            if distance < minimum:
                minimum, nearest = distance, len(frames)
            # Nanoseconds, completed ticks, body gap in micrometers, pair indices,
            # then three (x, y, heading) triples in 10 µm and 0.0001 rad units.
            frame = [stamp-start, tick, round((distance-2*BODY_RADIUS)*1e6),
                     ROBOTS.index(a), ROBOTS.index(b)]
            for name in ROBOTS:
                x, y, yaw = poses[name]
                frame.extend((round(x*1e5), round(y*1e5), round(yaw*1e4)))
            frames.append(frame)
            if tick == plan['makespan_ticks']:
                break
        else:
            raise ValueError(f'{seed}: incomplete fleet recording')
    return dict(seed=seed, frames=frames, nearest=nearest, boundaries=boundaries,
                robots=[dict(name=r, color=COLORS[i], visits=routes[r]['visits'],
                             cells=routes[r]['cells'], finish=routes[r]['finish_tick'])
                        for i, r in enumerate(ROBOTS)],
                tasks={t['id']: t['cell'] for t in scene['tasks']},
                grid=scene['grid'], cell=scene['cell_size_m'], radius=BODY_RADIUS,
                planned=plan['makespan_ticks']*plan['tick_s'], ns=NS)


def render(folder=CAPTURES):
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf8')
    data = json.dumps([recording(seed, folder) for seed in SEEDS],
                      separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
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
