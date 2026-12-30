"""Repair a fixed assignment by reserving complete moves, waits and service stops."""

import argparse
from fractions import Fraction
from heapq import heappop, heappush
from itertools import combinations, permutations
import json
from math import isfinite, sqrt

from .core import _Paths, _validated, read_scenario, solve


def swept_sq(a, b, c, d):
    """Squared minimum distance in cells for independent progress on two axis-aligned edges."""
    dx = max(0, min(a[0], b[0])-max(c[0], d[0]), min(c[0], d[0])-max(a[0], b[0]))
    dy = max(0, min(a[1], b[1])-max(c[1], d[1]), min(c[1], d[1])-max(a[1], b[1]))
    return dx*dx + dy*dy


def _edge(path, t):
    last = len(path)-1
    return path[min(last, t)], path[min(last, t+1)]


def _search(name, base, order, jobs, graph, reservations, limit, min_sq):
    """A* through ordered job sites. Service is one indivisible, stationary action."""
    sites = [jobs[k][0] for k in order] + [base]
    dwell = [jobs[k][1] for k in order]
    tail = [0]*len(sites)
    for i in reversed(range(len(order))):
        tail[i] = tail[i+1] + dwell[i] + graph.distance[sites[i+1]][sites[i]]
    last_move = max((len(path)-1 for path in reservations), default=0)
    occupied = [tuple(_edge(path, t) for path in reservations) for t in range(limit+1)]

    def clear(a, b, t):
        return all(swept_sq(a, b, c, d) >= min_sq for c, d in occupied[t])

    # Once parked, a robot may not leave its base to yield to an earlier plan.
    park_from = 0
    for t in range(last_move+1):
        if not clear(base, base, t):
            park_from = t+1
    if park_from > last_move or (not order and park_from):
        return None

    queue, parent, best = [], {}, {}

    def push(prev, pos, index, t, direction, travel, turns):
        bound = t+graph.distance[sites[index]][pos]+tail[index]
        if bound > limit:
            return
        state = (pos, index, t, direction)
        if state in best and best[state] <= (travel, turns):
            return
        best[state] = travel, turns
        parent[state] = prev
        heappush(queue, (bound, turns, -t, travel, state))

    push(None, base, 0, 0, (0, 0), 0, 0)
    while queue:
        _, turns, _, travel, state = heappop(queue)
        if best[state] != (travel, turns):
            continue
        pos, i, t, direction = state
        if i == len(order) and pos == base and t >= park_from:
            cells, visits = [], []
            while parent[state] is not None:
                end, j, tick, _ = state
                state = parent[state]
                if j != state[1]:
                    visits.append(dict(task_id=order[j-1], arrival_tick=state[2], end_tick=tick))
                cells.extend([list(end) for _ in range(tick-state[2])])
            cells.append(list(base))
            return dict(robot_id=name, cells=cells[::-1], tasks=list(order), visits=visits[::-1],
                        finish_tick=t, steps=travel, wait_ticks=t-travel-sum(dwell), turns=turns)
        if i < len(order) and pos == sites[i] and t+dwell[i] <= limit:
            if all(clear(pos, pos, tick) for tick in range(t, t+dwell[i])):
                push(state, pos, i+1, t+dwell[i], direction, travel, turns)
                # Serving immediately dominates delaying that same service on site.
                continue
        if t >= limit:
            continue
        for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1), (0, 0)):
            dest = pos[0]+dx, pos[1]+dy
            if dest not in graph.distance[base] or not clear(pos, dest, t):
                continue
            moving = dest != pos
            heading = (dx, dy) if moving else direction
            changed = direction != (0, 0) and direction != heading
            push(state, dest, i, t+1, heading, travel+moving, turns+changed)
    return None


def replan(scene, plan, *, separation_m=.40, max_ticks=180):
    """Preserve task lists and visit order. Try each robot priority permutation.

    All robots move one grid edge per nominal second. Actual execution can
    stretch a tick as long as all robots synchronize before the following tick.
    A failed search is not a proof of multi-agent infeasibility.
    """
    data = _validated(scene)
    scale = data['cell_size_m']
    if type(max_ticks) is not int or not 1 <= max_ticks <= 300:
        raise ValueError('max_ticks must be an integer in 1..300')
    if type(separation_m) not in (int, float) or not isfinite(separation_m) or separation_m <= 0:
        raise ValueError('separation_m must be positive and finite')
    robots = {r['id']: r for r in data['robots']}
    if len(robots) > 3 or not data['return_to_base']:
        raise ValueError('use one to three robots with return_to_base enabled')
    if any(r['speed_mps'] != scale for r in robots.values()):
        raise ValueError('all speeds must equal one cell per second')
    if any(int(t['service_s']) != t['service_s'] for t in data['tasks']):
        raise ValueError('service times must be integer seconds')
    jobs = {t['id']: (tuple(t['cell']), int(t['service_s']), set(t['requires']))
            for t in data['tasks']}
    starts = {k: tuple(r['start']) for k, r in robots.items()}
    graph = _Paths(data['grid'], set(starts.values()) | {j[0] for j in jobs.values()})
    orders, seen = {}, set()
    if not isinstance(plan, dict) or not isinstance(plan.get('routes'), list):
        raise ValueError('expected routes from the assignment solver')
    for r in plan['routes']:
        if not isinstance(r, dict) or not isinstance(r.get('tasks'), list):
            raise ValueError('each robot needs an ordered task list')
        name = r.get('robot_id')
        if not isinstance(name, str) or name not in robots or name in orders:
            raise ValueError('invalid or repeated robot')
        orders[name] = r['tasks']
        for task in r['tasks']:
            if not isinstance(task, str) or task not in jobs or task in seen:
                raise ValueError('invalid or repeated task')
            if not jobs[task][2].issubset(robots[name]['capabilities']):
                raise ValueError('missing capability')
            if jobs[task][0] not in graph.distance[starts[name]]:
                raise ValueError('assigned job unreachable')
            seen.add(task)
    if orders.keys() != robots.keys() or seen != jobs.keys():
        raise ValueError('assignment must include every robot and task exactly once')
    threshold = (Fraction(str(separation_m))/Fraction(str(scale)))**2
    # Distances are integral squared cell counts. Ceiling avoids floating-point tangency.
    min_sq = -(-threshold.numerator // threshold.denominator)
    result = dict(schema_version=1, name=data['name'], tick_s=1, separation_m=separation_m,
                  status='no_prioritized_plan', priority_order=None, makespan_ticks=None,
                  total_distance_m=None, total_wait_ticks=None, total_turns=None,
                  min_sweep_separation_m=None, routes=[])
    if any(swept_sq(a, a, b, b) < min_sq for a, b in combinations(starts.values(), 2)):
        return result
    cache = {}
    winner = None
    for priority in permutations(sorted(robots)):
        chosen = {}
        for n, name in enumerate(priority):
            prefix = priority[:n+1]
            if prefix not in cache:
                cache[prefix] = _search(name, starts[name], orders[name], jobs, graph,
                                        [r['cells'] for r in chosen.values()], max_ticks, min_sq)
            route = cache[prefix]
            if route is None:
                break
            chosen[name] = route
        else:
            routes = [chosen[k] for k in robots]
            cost = (max(r['finish_tick'] for r in routes), sum(r['steps'] for r in routes),
                    sum(r['turns'] for r in routes), priority)
            if winner is None or cost < winner[0]:
                winner = cost, routes
    if winner is None:
        return result
    (finish, steps, turns, priority), routes = winner
    closest = min((swept_sq(*_edge(a['cells'], t), *_edge(b['cells'], t))
                   for a, b in combinations(routes, 2) for t in range(finish+1)), default=None)
    for r in routes:
        r['distance_m'] = float(Fraction(str(scale))*r.pop('steps'))
    result.update(status='feasible', priority_order=list(priority), makespan_ticks=finish,
                  total_distance_m=float(Fraction(str(scale))*steps), total_wait_ticks=sum(r['wait_ticks'] for r in routes),
                  total_turns=turns, routes=routes,
                  min_sweep_separation_m=None if closest is None else sqrt(closest)*float(scale))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('scenario')
    parser.add_argument('--separation', type=float, default=.40)
    parser.add_argument('--max-ticks', type=int, default=180)
    args = parser.parse_args(argv)
    try:
        scene = read_scenario(args.scenario)
        print(json.dumps(replan(scene, solve(scene)['optimal'], separation_m=args.separation,
                                 max_ticks=args.max_ticks), indent=2, allow_nan=False))
    except (OSError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
