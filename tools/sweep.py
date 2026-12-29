"""Relocate only the jobs. Compare the schedules and distance costs for every seed."""

import csv
from pathlib import Path
from random import Random
from statistics import median
import sys

from task_allocation import read_scenario, solve


PILLARS = Path(__file__).resolve().parents[1] / 'examples/pillars.json'


def layouts():
    scenario = read_scenario(PILLARS)
    bases = {tuple(r['start']) for r in scenario['robots']}
    candidates = [(x, y) for y, row in enumerate(scenario['grid'])
                  for x, value in enumerate(row) if value == '.' and (x, y) not in bases]
    for seed in range(100):
        sites = Random(seed).sample(candidates, k=len(scenario['tasks']))
        tasks = [dict(task, cell=list(cell)) for task, cell in zip(scenario['tasks'], sites)]
        yield seed, dict(scenario, tasks=tasks)


def records():
    for seed, scenario in layouts():
        report = solve(scenario)
        g, o = report['greedy'], report['optimal']
        yield dict(seed=seed, nearest_s=g['makespan_s'], optimal_s=o['makespan_s'],
                   saved_s=report['savings_s'], nearest_m=g['total_distance_m'],
                   optimal_m=o['total_distance_m'],
                   **{t['id']: ','.join(map(str, t['cell'])) for t in scenario['tasks']})


def export(rows, stream):
    writer = csv.DictWriter(stream, list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)


if __name__ == '__main__':
    rows = list(records())
    export(rows, sys.stdout)
    faster = [r for r in rows if r['saved_s'] > 0]
    print(f"Faster in {len(faster)} of {len(rows)} layouts. "
          f"Median time saved across all layouts: {median(r['saved_s'] for r in rows):g} s. "
          f"Faster with more travel: {sum(r['optimal_m'] > r['nearest_m'] for r in faster)}.",
          file=sys.stderr)
