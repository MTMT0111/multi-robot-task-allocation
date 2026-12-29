"""Separate moving discs on fixed grid routes by delaying departures.

Each robot occupies its start until departure and its final cell indefinitely.
There is no rerouting, acceleration model or additional obstacle inflation.
Coordinates in public results are cell centers in meters, with y down.
"""

import argparse
from dataclasses import dataclass
from decimal import Decimal
from fractions import Fraction
from functools import lru_cache
from itertools import combinations
import json
from math import lcm, sqrt

from . import read_scenario, solve
from .core import _number, _validated


def _quantity(value, name, *, allow_zero=False):
    return Fraction(str(_number(value, name, zero_allowed=allow_zero)))


@dataclass(frozen=True)
class _Track:
    robot: str
    edge: Fraction
    points: list[tuple[Fraction, int, int]]

    @property
    def duration(self):
        return self.points[-1][0]


def _tracks(scenario, plan):
    """Recover exact times from route geometry, service durations and visits."""
    data = _validated(scenario)
    scale = Fraction(str(data["cell_size_m"]))
    grid = data["grid"]
    jobs = {t["id"]: t for t in data["tasks"]}
    robots = {r["id"]: r for r in data["robots"]}
    tracks = []
    for route in plan["routes"]:
        name = route["robot_id"]
        if name not in robots:
            raise ValueError(f"unknown or repeated robot {name}")
        robot = robots.pop(name)
        edge = scale / Fraction(str(robot["speed_mps"]))
        path = route["path"]
        if not path or path[0] != robot["start"]:
            raise ValueError(f"{name}: path must begin at its start")
        visits = route["visits"]
        if route["tasks"] != [v["task_id"] for v in visits]:
            raise ValueError(f"{name}: tasks differ from visits")
        end = robot["start"] if data["return_to_base"] or not visits else None
        if end is not None and path[-1] != end:
            raise ValueError(f"{name}: expected to end at its start")
        if end is None and visits[-1]["path_index"] != len(path) - 1:
            raise ValueError(f"{name}: expected to end at the final task")
        if not visits and len(path) != 1:
            raise ValueError(f"{name}: idle robot must stay at its start")

        points = []
        t = Fraction(0)
        j = 0
        for i, (x, y) in enumerate(path):
            if (type(x) is not int or type(y) is not int or not 0 <= y < len(grid)
                    or not 0 <= x < len(grid[0]) or grid[y][x] != "."):
                raise ValueError(f"{name}: invalid path cell at index {i}")
            if i:
                u, v = path[i - 1]
                if abs(x - u) + abs(y - v) != 1:
                    raise ValueError(f"{name}: expected a four-neighbor step")
                t += edge
            points.append((t, x, y))
            # Several services can occur at the same path index, even at t=0.
            while j < len(visits) and visits[j]["path_index"] == i:
                task = jobs.pop(visits[j]["task_id"], None)
                if (task is None or task["cell"] != [x, y]
                        or not set(task["requires"]) <= set(robot["capabilities"])):
                    raise ValueError(f"{name}: invalid task visit at index {i}")
                service = Fraction(str(task["service_s"]))
                if service:
                    t += service
                    points.append((t, x, y))
                j += 1
        if j != len(visits):
            raise ValueError(f"{name}: invalid visit indices")
        tracks.append(_Track(name, edge, points))
    if jobs or robots:
        raise ValueError("plan must include every robot and every task")
    return data["name"], scale, sorted(tracks, key=lambda r: r.robot)


def _center(scale, x, y):
    return [float(scale * (2 * p + 1) / 2) for p in (x, y)]


def waypoints(scenario, plan, delays_s=None):
    """Return {robot_id: [[seconds, x_m, y_m], ...]} through the fleet finish."""
    _, scale, tracks = _tracks(scenario, plan)
    if delays_s is None:
        delays_s = {}
    if not isinstance(delays_s, dict) or delays_s.keys() - {r.robot for r in tracks}:
        raise ValueError("delays_s must map known robot IDs to seconds")
    delays = {r.robot: _quantity(delays_s.get(r.robot, 0), "delay", allow_zero=True)
              for r in tracks}
    horizon = max(r.duration + delays[r.robot] for r in tracks)
    result = {}
    for r in tracks:
        delay = delays[r.robot]
        points = [[float(t + delay), *_center(scale, x, y)] for t, x, y in r.points]
        if delay:
            points.insert(0, [0., *points[0][1:]])
        if r.duration + delay < horizon:
            points.append([float(horizon), *points[-1][1:]])
        result[r.robot] = points
    return result


@dataclass
class _Motion:
    start: tuple[int, int]
    duration: int
    legs: list[tuple[int, int, int]]  # end tick, vx, vy


def _motion(track, hz, unit):
    """Integer time ticks and spatial units give exact velocities on every leg."""
    speed = unit // int(track.edge * hz)
    legs = []
    _, x, y = track.points[0]
    start = x * unit, y * unit
    for t, u, v in track.points[1:]:
        velocity = ((u - x) * speed, (v - y) * speed)
        if legs and velocity == legs[-1][1:]:
            legs.pop()  # Coalesce straight legs and consecutive service holds.
        legs.append((int(t * hz), *velocity))
        x, y = u, v
    return _Motion(start, int(track.duration * hz), legs)


def _segments(motion, delay, horizon):
    if delay:
        yield delay, 0, 0
    for end, vx, vy in motion.legs:
        yield delay + end, vx, vy
    if delay + motion.duration < horizon:
        yield horizon, 0, 0


@dataclass
class _Closest:
    squared: Fraction
    tick: Fraction
    positions: tuple


def _closest(a, b, offset):
    """Exact closest approach with B departing offset ticks after A."""
    da, db = max(0, -offset), max(0, offset)
    horizon = max(a.duration + da, b.duration + db)
    ax, ay = a.start
    bx, by = b.start
    best = _Closest(Fraction((ax - bx)**2 + (ay - by)**2), Fraction(0), (a.start, b.start))
    if horizon == 0:
        return best
    sa, sb = _segments(a, da, horizon), _segments(b, db, horizon)
    ea, au, av = next(sa)
    eb, bu, bv = next(sb)
    t = 0
    while t < horizon:
        dt = min(ea, eb) - t
        x, y = ax - bx, ay - by
        u, v = au - bu, av - bv
        # Minimize |p + s*v|² on [0, dt] by projecting and clamping.
        speed_sq = u*u + v*v
        approach = -x*u - y*v
        if approach > 0:  # Otherwise the previous boundary is already as close.
            num = min(dt * speed_sq, approach)
            # Compare rational distances by cross multiplication. Only a new
            # minimum needs fully reduced fractions and witness coordinates.
            d2 = (x*speed_sq + num*u)**2 + (y*speed_sq + num*v)**2
            if d2 * best.squared.denominator < best.squared.numerator * speed_sq**2:
                s = Fraction(num, speed_sq)
                best = _Closest(Fraction(d2, speed_sq**2), t + s,
                                ((ax + s*au, ay + s*av), (bx + s*bu, by + s*bv)))
                if not d2:
                    break
        ax, ay = ax + dt*au, ay + dt*av
        bx, by = bx + dt*bu, by + dt*bv
        t += dt
        if t < horizon and t == ea:
            ea, au, av = next(sa)
        if t < horizon and t == eb:
            eb, bu, bv = next(sb)
    return best


def _search(motions, limit, step, unsafe):
    """Branch and bound in ID order with forward checks on all remaining delays."""
    # Bit (limit + k) marks an allowed relative delay k. No pair needs more
    # than 2*limit+1 continuous-time checks, regardless of fleet size.
    allowed = {}
    for i, j in combinations(range(len(motions)), 2):
        mask = sum(1 << (limit + k) for k in range(-limit, limit + 1)
                   if not unsafe(i, j, k * step))
        if not mask:
            return None
        allowed[i, j] = mask
    best = None
    delays = []

    def visit(makespan, total, domains):
        nonlocal best
        i = len(delays)
        if i == len(motions):
            candidate = makespan, total, tuple(delays)
            if best is None or candidate < best:
                best = candidate
            return
        choices = domains[0]
        while choices:
            bit = choices & -choices
            choices ^= bit
            k = bit.bit_length() - 1
            delay = k * step
            finish = max(makespan, motions[i].duration + delay)
            if best and (finish, total + delay) > best[:2]:
                break
            # Convert relative offsets to absolute delay choices for robot j.
            later = [domain & (allowed[i, j] >> (limit - k))
                     for j, domain in enumerate(domains[1:], i + 1)]
            if 0 in later:
                continue
            delays.append(delay)
            visit(finish, total + delay, later)
            delays.pop()

    # An idle robot remains present but cannot benefit from a delay.
    full = (1 << (limit + 1)) - 1
    visit(max(m.duration for m in motions), 0, [full if m.duration else 1 for m in motions])
    return best[2] if best else None


def coordinate(scenario, plan, *, radius, margin=0, max_delay=12, step=1):
    """Choose departure delays for one fixed 'optimal' or 'greedy' plan.

    The delay grid is 0, step, ... up to and including max_delay. Tangency
    at the requested separation is allowed. Failure is local to this grid
    and these paths. Each robot still occupies its base while waiting.
    """
    radius = _quantity(radius, "radius")
    margin = _quantity(margin, "margin", allow_zero=True)
    step = _quantity(step, "step")
    max_delay = _quantity(max_delay, "max_delay", allow_zero=True)
    name, scale, tracks = _tracks(scenario, plan)
    limit = max_delay // step
    if limit > 120 or (limit + 1) ** len(tracks) > 6_000_000:
        raise ValueError("delay grid exceeds 120 steps or 6,000,000 joint schedules")

    hz = lcm(step.denominator, *(t.denominator for r in tracks for t, _, _ in r.points),
             *(r.edge.denominator for r in tracks))
    unit = lcm(*(int(r.edge * hz) for r in tracks))
    motions = [_motion(r, hz, unit) for r in tracks]
    ids = [r.robot for r in tracks]
    pairs = list(combinations(range(len(ids)), 2))
    required = 2 * radius + margin
    minimum_sq = (required * unit / scale)**2

    @lru_cache(maxsize=None)
    def pair(i, j, offset):
        # A common delay only extends the initial stationary interval.
        return _closest(motions[i], motions[j], offset)

    def unsafe(i, j, offset):
        return pair(i, j, offset).squared < minimum_sq

    def summarize(delays):
        finish = [m.duration + d for m, d in zip(motions, delays)]
        nearest = None
        conflicts = []
        for i, j in pairs:
            hit = pair(i, j, delays[j] - delays[i])
            tick = hit.tick + min(delays[i], delays[j]) if hit.tick else 0
            event = {
                "robot_ids": [ids[i], ids[j]],
                "time_s": float(tick / hz),
                "positions_m": [_center(scale, Fraction(x, unit), Fraction(y, unit))
                                for x, y in hit.positions],
                "distance_m": sqrt(float(hit.squared * (scale / unit)**2)),
            }
            key = hit.squared, tick, i, j
            if nearest is None or key < nearest[0]:
                nearest = key, event
            if hit.squared < minimum_sq:
                conflicts.append(event)
        return {
            "delays_s": dict(zip(ids, (d / hz for d in delays))),
            "finish_s": dict(zip(ids, (f / hz for f in finish))),
            "total_delay_s": sum(delays) / hz,
            "makespan_s": max(finish) / hz,
            "safe": not conflicts,
            "closest": nearest[1] if nearest else None,
            "conflicts": conflicts,
        }

    baseline = summarize([0] * len(ids))
    if baseline["safe"]:
        coordinated = baseline
    else:
        delays = _search(motions, limit, int(step * hz), unsafe)
        coordinated = summarize(delays) if delays is not None else None
    return {
        "schema_version": 1, "name": name,
        "radius_m": float(radius), "margin_m": float(margin),
        "required_separation_m": float(required),
        "step_s": float(step), "max_delay_s": float(max_delay),
        "status": "feasible" if coordinated else "infeasible_within_bound",
        "baseline": baseline, "coordinated": coordinated,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("scenario", help="UTF-8 scenario JSON")
    parser.add_argument("--method", choices=("optimal", "greedy"), default="optimal")
    parser.add_argument("--radius", required=True, help="robot disc radius in meters")
    parser.add_argument("--margin", default="0", help="additional separation in meters")
    parser.add_argument("--max-delay", default="12", help="maximum departure delay in seconds")
    parser.add_argument("--step", default="1", help="delay grid interval in seconds")
    args = parser.parse_args(argv)
    try:
        scene = read_scenario(args.scenario)
        report = coordinate(scene, solve(scene)[args.method],
                            **{k: Decimal(getattr(args, k))
                               for k in ("radius", "margin", "max_delay", "step")})
    except (OSError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))
    print(json.dumps({"method": args.method, **report}, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
