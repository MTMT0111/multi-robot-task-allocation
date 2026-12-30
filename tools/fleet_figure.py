"""Plot synchronized Gazebo world-position samples through fleet completion."""

import argparse
import csv
from dataclasses import dataclass
import gzip
from itertools import groupby
from math import ceil, isfinite
from pathlib import Path

from experiments.gazebo.control import GUARD_M, NS, ROBOTS, closest
from experiments.gazebo.scene import BODY_RADIUS
from task_allocation.plot import COLORS, GRAY, INK
from tools.replan_study import SEEDS, case


FLEET = Path(__file__).resolve().parents[1] / 'examples' / 'fleet'


@dataclass
class Sample:
    elapsed: float
    positions: dict
    distance: float
    pair: tuple


def samples(path, finish_tick):
    """Use the first completion frame. Subsequent parked samples are excluded."""
    first = None
    records = []
    with gzip.open(path, 'rt', encoding='utf-8', newline='') as stream:
        for row in csv.DictReader(stream):
            stamp = int(row['stamp_ns'])
            if first is None:
                first = stamp
            xy = {r: (float(row[f'{r}_x_m']), float(row[f'{r}_y_m'])) for r in ROBOTS}
            if not all(isfinite(v) for p in xy.values() for v in p):
                raise ValueError(f'{path}: non-finite position')
            distance, a, b = closest(xy)
            records.append(Sample((stamp-first)/NS, xy, distance, (a, b)))
            if int(row['completed_ticks']) == finish_tick:
                return records
    raise ValueError(f'{path}: missing fleet completion at tick {finish_tick}')


def _simplify(points, tolerance=.2):
    """Thin a screen-space polyline to subpixel accuracy, retaining only input points."""
    keep = {0, len(points)-1}
    stack = [(0, len(points)-1)]
    while stack:
        left, right = stack.pop()
        x, y = points[left]
        dx, dy = points[right][0]-x, points[right][1]-y
        length_sq = dx*dx + dy*dy
        worst, split = tolerance**2, None
        for i in range(left+1, right):
            u, v = points[i][0]-x, points[i][1]-y
            f = min(1, max(0, (u*dx+v*dy)/length_sq)) if length_sq else 0
            error = (u-f*dx)**2 + (v-f*dy)**2
            if error > worst:
                worst, split = error, i
        if split is not None:
            keep.add(split)
            stack.extend([(left, split), (split, right)])
    return [points[i] for i in sorted(keep)]


def render(data: Path = FLEET) -> str:
    """Draw the three observed runs with shared position, time and distance scales."""
    runs = []
    for seed in SEEDS:
        scene, plan = case(seed)
        frames = samples(Path(data) / f'{seed}.csv.gz', plan['makespan_ticks'])
        nearest = min(range(len(frames)), key=lambda i: frames[i].distance)
        runs.append((seed, scene, plan['tick_s']*plan['makespan_ticks'], frames, nearest))
    low = min(frames[k].distance for _, _, _, frames, k in runs)
    xstep = max(1, ceil(max(frames[-1].elapsed for _, _, _, frames, _ in runs)/40)*10)
    ymax = max(1, ceil(max(s.distance for _, _, _, frames, _ in runs for s in frames)))
    red, mint = '#aa2f44', '#87e4ce'
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="958" '
        'viewBox="0 0 1280 958" font-family="Arial, sans-serif" role="img">',
        '<title>Three-robot Gazebo runs on the nine-pillar planning grid</title>',
        '<desc>World odometry traces and nearest center distance at matching timestamps. '
        'Each run ends when the fleet first completes all planned ticks. '
        'Filled discs show the two robots at the lowest observed separation.</desc>',
    ]

    def box(x, y, w, h, fill, radius=0):
        svg.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
                   f'fill="{fill}" rx="{radius}"/>')

    def text(x, y, label, size=18, color=INK, bold=False, anchor='start'):
        svg.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{color}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{anchor}">{label}</text>')

    def dot(x, y, radius, fill):
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius:.2f}" fill="{fill}" '
                   'stroke="white" stroke-width="1.5"/>')

    def line(points, color, width=1, dash='none'):
        coords = ' '.join(f'{x:.2f},{y:.2f}' for x, y in points)
        svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" '
                   f'stroke-width="{width}" stroke-dasharray="{dash}" stroke-linejoin="round"/>')

    box(0, 0, 1280, 958, '#f7fafb')
    box(0, 0, 1280, 119, INK)
    text(34, 35, 'GAZEBO CLASSIC   /   SYNCHRONIZED WORLD ODOMETRY', 16, mint, True)
    text(32, 88, 'Three robots in motion', 42, 'white', True)
    for x, name, distance in [(703, 'LOWEST SAMPLE', low), (984, 'STOP THRESHOLD', GUARD_M)]:
        text(x, 35, name, 16, mint, True)
        text(x, 88, f'{distance:.4f} m', 38, 'white', True)

    palette = dict(zip(ROBOTS, COLORS))
    for i, name in enumerate(ROBOTS):
        x = 34 + i*92
        line([(x, 151), (x+32, 151)], palette[name], 4)
        text(x+42, 157, name, 17, INK, True)
    box(340, 144, 14, 14, INK, 2)
    text(365, 157, 'Start', 17)
    dot(477, 151, 9, INK)
    text(495, 157, 'Pair at minimum', 17)
    line([(712, 151), (754, 151)], red, 2, '5 4')
    text(764, 157, 'Stop threshold', 17)
    text(1246, 157, '20 cm planning grid', 17, GRAY, False, 'end')

    for column, (seed, scene, planned, frames, k) in enumerate(runs):
        x0, y0, width = 34 + 412*column, 245, 388
        elapsed, hit = frames[-1].elapsed, frames[k]
        text(x0, 201, f'Seed {seed}', 25, INK, True)
        text(x0+width, 201, f'{elapsed-planned:+.2f} s', 23, INK, True, 'end')
        text(x0, 230, f'Plan {planned:g} s   →   Gazebo {elapsed:.2f} s', 19, GRAY)
        grid = scene['grid']
        scale = width / len(grid[0])
        box(x0, y0, width, scale*len(grid), '#c7d7e0')
        svg.append(f'<g transform="translate({x0} {y0}) scale({scale})" '
                   'shape-rendering="crispEdges">')
        free = []
        for y, row in enumerate(grid):
            x = 0
            for kind, cells in groupby(row):
                count = sum(1 for _ in cells)
                if kind == '.':
                    free.append(f'M{x} {y}h{count}v1h-{count}Z')
                x += count
        svg.append(f'<path d="{"".join(free)}" fill="white"/></g>')
        px = scale / scene['cell_size_m']

        def point(frame, robot):
            # The world origin sits at the image's top left. World +y points up.
            x, y = frame.positions[robot]
            return x0 + x*px, y0 - y*px

        for i, name in enumerate(ROBOTS):
            trace = [point(frame, name) for frame in frames]
            line(_simplify(trace[:k+1]) + _simplify(trace[k:])[1:], palette[name], 5-i)
        for name in ROBOTS:
            x, y = point(frames[0], name)
            box(x-5, y-5, 10, 10, palette[name], 1)
        for name in hit.pair:
            dot(*point(hit, name), px*BODY_RADIUS, palette[name])

        text(x0, 656, 'Nearest center distance (m)', 18, INK, True)
        left, top, w, h = x0+29, 681, 343, 143

        def chart(t, d):
            return left + w*t/(4*xstep), top + h*(1-d/ymax)

        box(left, top, w, h, 'white')
        for i in range(0, ymax+1, ceil(ymax/4)):
            y = chart(0, i)[1]
            line([(left, y), (left+w, y)], '#cfdae1')
            text(left-10, y+5, i, 15, GRAY, False, 'end')
        for i in range(5):
            x = chart(xstep*i, 0)[0]
            text(x, top+h+24, f'{i*xstep} s', 14, GRAY, False, 'middle')
        line([chart(0, GUARD_M), chart(4*xstep, GUARD_M)], red, 1.5, '5 4')
        curve = [chart(s.elapsed, s.distance) for s in frames]
        line(_simplify(curve[:k+1]) + _simplify(curve[k:])[1:], INK, 2.5)
        dot(*curve[k], 5.5, INK)
        text(x0, 886, f'{"–".join(hit.pair)}   ·   {hit.distance:.4f} m at {hit.elapsed:.2f} s',
             19, INK, True)
    box(34, 906, 1212, 1, '#bdced7')
    text(34, 939, 'Each point uses simultaneous samples. Time runs from the first frame '
         'to fleet completion. The final parked second is excluded.', 17, GRAY)
    svg.append('</svg>')
    return '\n'.join(svg) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--svg', required=True, type=Path, help='new SVG filename')
    parser.add_argument('--data', type=Path, default=FLEET, help='folder with 11.csv.gz, 63.csv.gz and 83.csv.gz')
    args = parser.parse_args(argv)
    try:
        if args.svg.exists() or args.svg.is_symlink():
            raise ValueError(f'output already exists: {args.svg}')
        figure = render(args.data)
        args.svg.parent.mkdir(parents=True, exist_ok=True)
        with args.svg.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(figure)
    except (OSError, ValueError, EOFError, TypeError, KeyError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
