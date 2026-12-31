"""Departure conditions for independent progress on the Gazebo 20 cm grid."""

from fractions import Fraction
from itertools import combinations, pairwise
from math import isfinite

from task_allocation.replan import swept_sq


CELL_M = Fraction(1, 5)  # Same fixed world scale as control.xy().


def _paths(plan):
    if (not isinstance(plan, dict) or plan.get('status', 'feasible') != 'feasible'
            or not isinstance(plan.get('routes'), list) or not plan['routes']):
        raise ValueError('Expected a feasible plan with nonempty routes')
    paths = {}
    for route in plan['routes']:
        if not isinstance(route, dict):
            raise ValueError('Expected a robot route')
        name, cells = route.get('robot_id'), route.get('cells')
        if not isinstance(name, str) or not name or name in paths:
            raise ValueError('Expected distinct robot IDs')
        if not isinstance(cells, (list, tuple)) or not cells:
            raise ValueError(f'{name}: missing start cell')
        finish = route.get('finish_tick', len(cells)-1)
        if type(finish) is not int or finish != len(cells)-1:
            raise ValueError(f'{name}: inconsistent finish tick')
        if any(not isinstance(c, (list, tuple)) or len(c) != 2
               or any(type(x) is not int for x in c) for c in cells):
            raise ValueError(f'{name}: expected integer grid cells')
        if any(abs(x-u) + abs(y-v) > 1 for (x, y), (u, v) in pairwise(cells)):
            raise ValueError(f'{name}: expected one cardinal step or a hold')
        paths[name] = cells
    return paths


def dependencies(plan, separation_m=.40):
    """Map (robot, step) to the other robots' required completed-step counts.

    Steps are one-based, including holds and service. Each robot must finish
    its own steps in order and occupy the corresponding endpoint until it
    begins the next step. An edge reserves the complete closed segment.
    Exact tangency at the requested center distance is permitted.
    """
    if (type(separation_m) not in (int, float) or separation_m <= 0
            or (type(separation_m) is float and not isfinite(separation_m))):
        raise ValueError('Expected a positive finite center separation')
    paths = _paths(plan)
    # All squared edge distances are integers in cell units.
    threshold = (Fraction(str(separation_m)) / CELL_M)**2
    limit = -(-threshold.numerator // threshold.denominator)
    needs = {(r, i): {} for r in sorted(paths) for i in range(1, len(paths[r]))}
    for a, b in combinations(sorted(paths), 2):
        left, right = paths[a], paths[b]
        if swept_sq(left[0], left[0], right[0], right[0]) < limit:
            raise ValueError(f'{a}/{b}: conflicting starts')
        # A short route stays parked indefinitely, even when it never moves.
        short, long = sorted((left, right), key=len)
        for k in range(len(short), len(long)):
            if swept_sq(short[-1], short[-1], long[k-1], long[k]) < limit:
                raise ValueError(f'{a}/{b}: parked position blocks step {k}')

        for i, (p, q) in enumerate(pairwise(left), 1):
            for j, (u, v) in enumerate(pairwise(right), 1):
                if swept_sq(p, q, u, v) >= limit:
                    continue
                if i == j:
                    raise ValueError(f'{a}/{b}: conflicting sweeps at step {i}')
                # The next edge starts at the preceding endpoint. If that
                # endpoint blocks the later robot, the dependency extends
                # through every hold and the departure edge itself. Every
                # prerequisite has a strictly smaller original step index.
                later, other, step = ((a, i), b, j) if i > j else ((b, j), a, i)
                required = needs[later]
                required[other] = max(required.get(other, 0), step)
    return {key: tuple(sorted(value.items())) for key, value in needs.items()}
