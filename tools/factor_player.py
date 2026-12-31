"""Pack twelve synchronized telemetry traces into a standalone comparison player."""

import argparse
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

from experiments.gazebo.control import ROBOTS, closest
from experiments.gazebo.replay import samples
from experiments.gazebo.scene import BODY_RADIUS
from tools.factors import LAYOUT, crossing, recordings
from tools.replan_study import case


def trace(raw, policy, limits):
    """Keep every shared sample until the first frame with all robots home."""
    frames = []
    lowest = float('inf')
    for stamp, steps, poses, _ in samples(StringIO(raw.decode('utf8')), policy):
        if not frames:
            start = stamp
        t = (stamp-start)//1_000_000
        if (stamp-start) % 1_000_000 or (frames and t <= frames[-1][0]):
            raise ValueError('Expected increasing millisecond timestamps')
        d, a, b = closest(poses)
        if d < lowest:
            lowest, nearest = d, len(frames)
        frame = [t, round((d-2*BODY_RADIUS)*1e6), ROBOTS.index(a), ROBOTS.index(b)]
        for robot, step in zip(ROBOTS, steps):
            x, y, yaw = poses[robot]
            frame.extend([step, round(x*1e5), round(y*1e5), round(yaw*1e4)])
        frames.append(frame)
        if steps == limits:
            event = crossing(raw, policy)
            return dict(nearest=nearest, frames=frames,
                        ready=round(event['R3_step43_s']*1000),
                        resume=round(event['R3_step44_command_s']*1000))
    raise ValueError('Incomplete drive')


def render():
    scene, plan = case(LAYOUT)
    paths = {r['robot_id']: r['cells'] for r in plan['routes']}
    limits = tuple(len(paths[r])-1 for r in ROBOTS)
    runs, traces = {}, {}
    for seed, policy, raw in recordings():
        key = sha256(raw).hexdigest()
        runs.setdefault(seed, {})[policy] = key
        if key not in traces:
            traces[key] = trace(raw, policy, limits)
    data = json.dumps(dict(grid=scene['grid'], paths=paths, runs=runs, traces=traces),
                      allow_nan=False, separators=(',', ':')).replace('<', r'\u003c')
    return Path(__file__).with_suffix('.html').read_text(encoding='utf8').replace('__DATA__', data)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New .html or .zip file')
    path = parser.parse_args(argv).output
    try:
        if path.suffix not in ('.zip', '.html') or path.exists() or path.is_symlink():
            raise ValueError('Choose a new .html or .zip file')
        html = render().encode('utf8')
        if path.suffix == '.html':
            with path.open('xb') as stream:
                stream.write(html)
        else:
            with ZipFile(path, 'x') as archive:
                archive.writestr(ZipInfo('factors.html'), html,
                                 compress_type=ZIP_DEFLATED, compresslevel=9)
    except (OSError, ValueError, KeyError, EOFError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
