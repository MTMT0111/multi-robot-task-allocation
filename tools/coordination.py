"""Compare the same planned steps using global and local release conditions."""

import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path
import sys

from experiments.gazebo.clearance import Clearance
from experiments.gazebo.control import ROBOTS
from experiments.gazebo.independent import POLICIES
from experiments.gazebo.replay import CAPTURES, replay
from experiments.gazebo.scene import obstacles
from tools.replan_study import SEEDS
from tools.sweep import export


def recordings(root=CAPTURES):
    digests = {}
    for source in ('source.json', 'independent.json'):
        info = json.loads((root/source).read_text(encoding='utf8'))
        digests.update(info['csv_sha256'])
    for seed in SEEDS:
        for policy in POLICIES:
            key = str(seed) if policy == 'barrier' else f'{seed}-{policy}'
            path = root/(key+'.csv.gz')
            with gzip.open(path, 'rb') as stream:
                if sha256(stream.read()).hexdigest() != digests[key]:
                    raise ValueError(f'Changed recording for {key}')
            yield seed, policy, path


def study(walls=None):
    starts = [job+'_start_s' for job in 'ABCDEFG']
    for seed, policy, path in recordings():
        result = replay(seed, path, walls, policy=policy, detail=True)
        if policy == 'barrier':
            base = result
        diff = base['elapsed_s']-result['elapsed_s']
        later = [column[0] for column in starts if result[column] > base[column]]
        yield dict(seed=seed, policy=policy, saved_s=round(diff, 3),
                   saved_pct=round(100*diff/base['elapsed_s'], 3),
                   later_jobs=''.join(later), **{k: v for k, v in result.items()
                                                 if k != 'seed' and not k.endswith('_blocked_s')},
                   **{r+'_blocked_s': result.get(r+'_blocked_s') for r in ROBOTS})


def render(rows):
    """Show finish times, gap minima and worst tracking errors together."""
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" role="img" viewBox="0 0 1180 728" '
           'width="1180" height="728" font-family="Arial, sans-serif">',
           '<title>Step-by-step barriers and independent progress on identical routes</title>',
           '<desc>Each row shows one three-robot Gazebo drive. Body gap excludes both radii. '
           'Tracking measures the worst distance from the reserved segment.</desc>']
    ink, muted, green = '#142f42', '#4b6278', '#007566'

    def box(x, y, w, h, color, radius=0):
        svg.append(f'<rect x="{x}" y="{y}" width="{w:.2f}" height="{h}" rx="{radius}" fill="{color}"/>')

    def text(x, y, label, size=18, color=ink, bold=False, anchor='start'):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" text-anchor="{anchor}" '
                   f'font-weight="{700 if bold else 400}">{label}</text>')

    box(0, 0, 1180, 728, '#f5f9fa')
    box(0, 0, 1180, 115, ink)
    text(32, 37, 'GAZEBO    /    3 LAYOUTS    /    9 DRIVES', 16, '#91eddb', True)
    text(32, 86, 'When should a robot wait for its teammates?', 38, 'white', True)
    for x, label in [(32, 'SEED'), (138, 'RELEASE RULE'), (345, 'TIME UNTIL ALL THREE RETURN'),
                     (797, 'SAVED'), (929, 'BODY GAP'), (1052, 'TRACK ERROR')]:
        text(x, 151, label, 14, muted, True)
    styles = {'barrier': ('Every step', '#61798c'), 'local': ('At conflicts', green),
              'stress': ('With disturbances', '#335abe')}
    maximum = max(r['elapsed_s'] for r in rows)
    for i, row in enumerate(rows):
        y = 201 + i*46 + i//3*18
        if i % 3 == 0:
            box(18, y-31, 1144, 138, 'white', 12)
            text(34, y+55, row['seed'], 36, ink, True)
        label, color = styles[row['policy']]
        text(138, y+4, label, 18, color, True)
        width = 310*row['elapsed_s']/maximum
        box(345, y-12, 310, 18, '#e4edf1', 4)
        box(345, y-12, width, 18, color, 4)
        text(753, y+4, f"{row['elapsed_s']:.2f} s", 19, ink, True, 'end')
        saved = '—' if row['policy'] == 'barrier' else f"{row['saved_pct']:.2f}%"
        text(866, y+4, saved, 19, color, True, 'end')
        text(1019, y+4, f"{row['min_body_gap_m']*100:.2f} cm", 18, ink, False, 'end')
        text(1146, y+4, f"{row['max_tracking_m']*1000:.2f} mm", 18, muted, False, 'end')
    text(32, 659, 'Disturbances add 80–320 ms to clearance messages and a rotating 4 mm position offset.', 18, ink)
    text(32, 695, 'The required gap is 5 cm. Track error measures the largest offset from a reserved segment. One trial per condition.', 17, muted)
    return '\n'.join(svg+['</svg>', ''])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, help='Pinned trinary YAML for optional wall checks')
    parser.add_argument('--svg', type=Path, help='New figure path')
    args = parser.parse_args(argv)
    try:
        rows = list(study(Clearance(obstacles(args.map)) if args.map else None))
        if args.svg:
            with args.svg.open('x', encoding='utf8', newline='\n') as stream:
                stream.write(render(rows))
        export(rows, sys.stdout)
    except (ValueError, OSError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
