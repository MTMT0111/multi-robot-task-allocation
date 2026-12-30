"""Replay the three layouts where start delays could not separate the fixed routes."""

import argparse
from collections import Counter
import io
from itertools import groupby
import json
from pathlib import Path

from task_allocation import solve
from task_allocation.plot import COLORS, GRAY, INK
from task_allocation.replan import replan
from task_allocation.traffic import coordinate
from tools.sweep import export, layouts
from tools.traffic_study import SETTINGS


SEEDS = (11, 63, 83)
SEPARATION_M = .40


def case(seed):
    """Return the unmodified scenario and planner output for a sweep seed."""
    for key, scene in layouts():
        if key == seed:
            return scene, replan(scene, solve(scene)['optimal'], separation_m=SEPARATION_M)
    raise ValueError(f'unknown layout seed {seed}')


def waits(route):
    """Count only holds outside service windows and before return to base."""
    service = {t for v in route['visits'] for t in range(v['arrival_tick'], v['end_tick'])}
    path = route['cells']
    return Counter(tuple(a) for t, (a, b) in enumerate(zip(path, path[1:]))
                   if a == b and t not in service)


def study():
    for seed in SEEDS:
        scene, plan = case(seed)
        original = solve(scene)['optimal']
        # The original 35 cm study measured continuous synchronous motion.
        # This planner instead reserves each complete move at 40 cm.
        baseline = coordinate(scene, original, **SETTINGS)['baseline']
        if baseline['safe'] or plan['status'] != 'feasible':
            raise ValueError(f'expected a conflict and a repair for seed {seed}')
        if plan['min_sweep_separation_m'] < SEPARATION_M or plan['tick_s'] != 1:
            raise ValueError(f'unexpected distance or tick length for seed {seed}')
        hit = baseline['closest']
        row = dict(seed=seed, original_pair='/'.join(hit['robot_ids']),
                   original_min_m=hit['distance_m'], original_closest_s=hit['time_s'],
                   required_sweep_m=plan['separation_m'],
                   min_sweep_m=round(plan['min_sweep_separation_m'], 6),
                   original_finish_s=baseline['makespan_s'], finish_tick=plan['makespan_ticks'],
                   original_distance_m=original['total_distance_m'],
                   distance_m=round(plan['total_distance_m'], 6),
                   wait_ticks=plan['total_wait_ticks'], turns=plan['total_turns'],
                   priority='/'.join(plan['priority_order']))
        for old, new in zip(original['routes'], plan['routes'], strict=True):
            name = new['robot_id']
            if name != old['robot_id'] or new['tasks'] != old['tasks']:
                raise ValueError(f'unexpected change to assignment for seed {seed}')
            row[f'{name}_original_return_s'] = old['finish_s']
            row[f'{name}_return_tick'] = new['finish_tick']
            row[f'{name}_wait_ticks'] = new['wait_ticks']
        for task in sorted(t['id'] for t in scene['tasks']):
            for key, clock, schedule in [('original_arrival_s', 'arrival_s', original),
                                         ('arrival_tick', 'arrival_tick', plan)]:
                row[f'{task}_{key}'] = next(v[clock] for r in schedule['routes']
                                           for v in r['visits'] if v['task_id'] == task)
        yield row, scene, original, plan, hit


def render(cases):
    """Compare routes at the same scale. All times here belong to the grid model."""
    red, gold, mint = '#b63146', '#efb339', '#89e5ce'
    same = sum(r['original_finish_s'] == r['finish_tick'] for r, *_ in cases)
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 962" '
        'width="1280" height="962" font-family="Arial, sans-serif" role="img">',
        '<title>Replanning three conflicts without reassigning jobs</title>',
        '<desc>Old paths are dashed, new routes are colored. Red rings mark original '
        'conflicts. The table lists job arrival and return ticks after replanning.</desc>',
    ]

    def box(x, y, w, h, color, radius=0):
        svg.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
                   f'rx="{radius}" fill="{color}"/>')

    def text(x, y, label, size=18, color=INK, bold=False, anchor='start'):
        svg.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{color}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{anchor}">'
                   f'{label}</text>')

    def dot(x, y, r, color, stroke='none', width=1):
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{color}" '
                   f'stroke="{stroke}" stroke-width="{width}"/>')

    def path(points, color, width, dash='none'):
        coords = ' '.join(f'{x:.2f},{y:.2f}' for x, y in points)
        svg.append(f'<polyline points="{coords}" stroke="{color}" stroke-width="{width}" '
                   f'stroke-dasharray="{dash}" stroke-linejoin="round" fill="none"/>')

    def pause(x, y):
        svg.append(f'<path d="M{x:.2f} {y-8:.2f}l8 8 -8 8 -8 -8Z" fill="{gold}" '
                   f'stroke="{INK}" stroke-width="1.5"/>')

    box(0, 0, 1280, 962, '#f7fafb')
    box(0, 0, 1280, 119, INK)
    text(33, 34, 'THREE ROBOTS   /   FIXED JOB ORDER   /   GRID MODEL', 16, mint, True)
    text(32, 87, 'When start delays fall short', 41, 'white', True)
    text(736, 34, 'SPACING RULE', 16, mint, True)
    text(736, 87, f'{SEPARATION_M:.2f} m', 37, 'white', True)
    text(990, 34, 'SAME FLEET FINISH', 16, mint, True)
    text(990, 87, f'{same} / {len(cases)} layouts', 32, 'white', True)
    path([(34, 153), (73, 153)], GRAY, 3, '6 4')
    text(84, 159, 'Old route', 17)
    dot(219, 153, 9, 'none', red, 3)
    text(237, 159, 'Old conflict', 17)
    for i, color in enumerate(COLORS[:3]):
        path([(390, 147 + i*6), (423, 147 + i*6)], color, 4)
    text(435, 159, 'New routes', 17)
    box(585, 145, 16, 16, INK, 2)
    text(612, 159, 'Home', 17)
    dot(732, 153, 7, 'white', INK, 2)
    text(750, 159, 'Service stop', 17)
    pause(901, 153)
    text(920, 159, 'Wait', 17)
    text(1246, 159, '1 tick = 1 nominal second', 17, GRAY, False, 'end')

    for column, (row, scene, original, plan, hit) in enumerate(cases):
        x0, y0, w = 34 + 412*column, 245, 388
        grid = scene['grid']
        scale = w / len(grid[0])

        def center(p):
            return x0 + (p[0]+.5)*scale, y0 + (p[1]+.5)*scale

        text(x0, 201, f'Seed {row["seed"]}', 24, INK, True)
        text(x0 + w, 201, f'{row["min_sweep_m"]:.3f} m minimum', 19, COLORS[0], True, 'end')
        text(x0, 230, f'Old {row["original_pair"]}   ·   {row["original_min_m"]:.2f} m '
             f'at {row["original_closest_s"]:g} s', 18, red, True)
        box(x0, y0, w, scale*len(grid), '#c7d7e0')
        svg.append(f'<g transform="translate({x0} {y0}) scale({scale})" '
                   'shape-rendering="crispEdges">')
        runs = []
        for y, line in enumerate(grid):
            x = 0
            for value, cells in groupby(line):
                n = sum(1 for _ in cells)
                if value == '.':
                    runs.append(f'M{x} {y}h{n}v1h-{n}Z')
                x += n
        svg.append(f'<path d="{"".join(runs)}" fill="white"/></g>')
        for route in original['routes']:
            path(map(center, route['path']), GRAY, 2.5, '5 4')
        for i, route in enumerate(plan['routes']):
            path([center(p) for p, _ in groupby(route['cells'])], COLORS[i], 5-i)
        for i, route in enumerate(plan['routes']):
            cells, color = route['cells'], COLORS[i]
            x, y = center(cells[0])
            box(x-5, y-5, 10, 10, color, 1)
            for stop in route['visits']:
                x, y = center(cells[stop['arrival_tick']])
                dot(x, y, 6, 'white', color, 2)
                text(x, y+3.5, stop['task_id'], 10, color, True, 'middle')
            for location in waits(route):
                pause(*center(location))
        # Enclose both original centers at closest approach, including sub-tick events.
        ratio = scale / scene['cell_size_m']
        x, y = (sum(pair)*ratio/2 for pair in zip(*hit['positions_m']))
        dot(x0 + x, y0 + y, 11 + ratio * hit['distance_m']/2, 'none', red, 3)

        text(x0, 654, 'ROBOT', 14, GRAY, True)
        text(x0+76, 654, 'TASK ARRIVALS', 14, GRAY, True)
        text(x0+w, 654, 'RETURN', 14, GRAY, True, 'end')
        for i, route in enumerate(plan['routes']):
            y = 689 + 36*i
            box(x0, y-21, 46, 27, COLORS[i], 4)
            text(x0+23, y-1, route['robot_id'], 17, 'white', True, 'middle')
            x = x0+76
            for visit in route['visits']:
                task, arrival = visit['task_id'], visit['arrival_tick']
                old = row[f'{task}_original_arrival_s']
                if old != arrival:
                    box(x-6, y-21, 103, 27, '#fbe4b0', 4)
                text(x, y, task, 17, COLORS[i], True)
                text(x+18, y, arrival if old == arrival else f'{old:g} → {arrival}', 17)
                x += 61 if old == arrival else 113
            text(x0+w, y, route['finish_tick'], 19, INK, True, 'end')
        box(x0, 778, w, 1, '#bdced7')
        text(x0, 810, 'Fleet finish', 18, GRAY)
        text(x0+w, 810, f'{row["original_finish_s"]:g} → {row["finish_tick"]} ticks',
             19, INK, True, 'end')
        text(x0, 844, 'Travel', 18, GRAY)
        text(x0+w, 844, f'{row["original_distance_m"]:g} → {row["distance_m"]:g} m',
             18, INK, True, 'end')
        stops = []
        for r in plan['routes']:
            if r['wait_ticks']:
                ticks = ' + '.join(str(t) for t in waits(r).values())
                stops.append(f'{r["robot_id"]}   ·   {ticks} = {r["wait_ticks"]} ticks')
        text(x0, 878, 'Extra wait', 18, GRAY)
        text(x0+w, 878, ', '.join(stops) or 'None', 18, INK, True, 'end')
    box(34, 901, 1212, 1, '#bdced7')
    text(34, 938, 'Old distances use simultaneous starts. New minima cover both complete '
         'moves within each tick, including stops.', 18, GRAY)
    svg.append('</svg>')
    return '\n'.join(svg) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--svg', type=Path, help='new comparison figure')
    parser.add_argument('--csv', type=Path, help='new table of plans and arrival ticks')
    args = parser.parse_args(argv)
    try:
        if args.svg and args.csv:
            a, b = args.svg.resolve(), args.csv.resolve()
            if a == b or a in b.parents or b in a.parents:
                raise ValueError('choose distinct output files')
        for p in (args.svg, args.csv):
            if p and (p.exists() or p.is_symlink()):
                raise ValueError(f'output already exists: {p}')
        cases = list(study())
        rows = [c[0] for c in cases]
        stream = io.StringIO()
        export(rows, stream)
        for path, data in [(args.csv, stream.getvalue()), (args.svg, render(cases))]:
            if path:
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open('x', encoding='utf-8', newline='\n') as output:
                    output.write(data)
        print(json.dumps(rows, indent=2, allow_nan=False))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
