"""Assign and sequence independent tasks on a static four-neighbor grid.

Each robot starts at time zero. A route pays every traversed edge at its
robot's speed and a fixed service duration at each assigned task. Other
robots never block an edge or a service site in this model.
"""

from collections import deque
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation
from fractions import Fraction
import json
from math import lcm
from pathlib import Path


MAX_TASKS = 12
MAX_ROBOTS = 6
MAX_CELLS = 4096
Cell = tuple[int, int]


def _object(pairs):
    data = {}
    for key, value in pairs:
        if key in data:
            raise ValueError(f"duplicate JSON key: {key!r}")
        data[key] = value
    return data


def _fields(obj, required, optional, label):
    if not isinstance(obj, dict):
        raise ValueError(f"{label} must be an object")
    missing = required - obj.keys()
    extra = obj.keys() - required - optional
    if missing:
        raise ValueError(f"{label} missing fields: {sorted(missing)}")
    if extra:
        raise ValueError(f"{label} has unknown fields: {sorted(map(str, extra))}")


def _text(value, label, limit=64):
    if (not isinstance(value, str) or not 1 <= len(value) <= limit
            or not value.isprintable() or value != value.strip()):
        raise ValueError(f"{label} requires 1 to {limit} printable characters, trimmed")
    return value


def _number(value, label, *, zero_allowed=False):
    if type(value) not in (int, float, Decimal):
        raise ValueError(f"{label} must be a number")
    d = Decimal(str(value))
    if not d.is_finite() or d < 0 or (not zero_allowed and not d):
        raise ValueError(f"{label} must be finite and {'nonnegative' if zero_allowed else 'positive'}")
    if not d:
        return 0
    # Bound the size of exact rational arithmetic on user-provided decimals.
    if not -12 <= d.adjusted() <= 12 or len(d.as_tuple().digits) > 32:
        raise ValueError(f"{label} must use at most 32 digits and magnitude [1e-12, 1e13)")
    # Preserve decimal text beyond the round-trip precision of an ordinary float.
    return float(d) if Decimal(str(float(d))) == d else d


def _items(data, grid, robots):
    key, limit = ("robots", MAX_ROBOTS) if robots else ("tasks", MAX_TASKS)
    pos, time, tags = (("start", "speed_mps", "capabilities") if robots
                       else ("cell", "service_s", "requires"))
    if not isinstance(data, list) or not 1 <= len(data) <= limit:
        raise ValueError(f"{key} requires 1 to {limit} entries")
    result = []
    seen = set()
    for i, item in enumerate(data):
        label = f"{key}[{i}]"
        _fields(item, {"id", pos, time}, {tags}, label)
        name = _text(item["id"], f"{label}.id")
        if name in seen:
            raise ValueError(f"duplicate ID in {key}: {name}")
        seen.add(name)
        xy = item[pos]
        if not isinstance(xy, list) or len(xy) != 2 or any(type(v) is not int for v in xy):
            raise ValueError(f"{label}.{pos} must be [x, y] integers")
        x, y = xy
        if not (0 <= x < len(grid[0]) and 0 <= y < len(grid) and grid[y][x] == "."):
            raise ValueError(f"{label}.{pos} is out of bounds or blocked")
        values = item.get(tags, [])
        if not isinstance(values, list):
            raise ValueError(f"{label}.{tags} must be a list")
        skills = [_text(v, f"{label}.{tags}") for v in values]
        if len(set(skills)) != len(skills):
            raise ValueError(f"duplicate label in {label}.{tags}")
        result.append({
            "id": name, pos: [x, y], tags: skills,
            time: _number(item[time], f"{label}.{time}", zero_allowed=not robots),
        })
    return result


def _validated(scenario):
    _fields(scenario, {"grid", "robots", "tasks"},
            {"name", "cell_size_m", "return_to_base"}, "scenario")
    grid = scenario["grid"]
    if (not isinstance(grid, list) or not grid
            or any(not isinstance(row, str) or not row for row in grid)
            or any(len(row) != len(grid[0]) or set(row) - {".", "#"} for row in grid)):
        raise ValueError("grid must be a nonempty rectangle of '.' and '#' strings")
    if len(grid) * len(grid[0]) > MAX_CELLS:
        raise ValueError(f"grid exceeds {MAX_CELLS} cells")
    home = scenario.get("return_to_base", False)
    if type(home) is not bool:
        raise ValueError("return_to_base must be a boolean")
    return {
        "name": _text(scenario.get("name", "Scenario"), "name", limit=120),
        "grid": list(grid),
        "cell_size_m": _number(scenario.get("cell_size_m", 1), "cell_size_m"),
        "return_to_base": home,
        "robots": _items(scenario["robots"], grid, True),
        "tasks": _items(scenario["tasks"], grid, False),
    }


def read_scenario(path: str | Path) -> dict:
    """Read UTF-8 JSON, reject duplicate fields and fill optional defaults."""
    try:
        raw = json.loads(Path(path).read_text(encoding="utf-8"),
                         object_pairs_hook=_object, parse_float=Decimal)
        return _validated(raw)
    except (RecursionError, InvalidOperation, ValueError) as exc:
        raise ValueError(f"{path}: {exc}") from exc


class _Paths:
    """A BFS tree per distinct start or task cell provides distances and witnesses."""

    def __init__(self, grid, terminals):
        self.distance = {}
        self.parent = {}
        for source in terminals:
            queue = deque([source])
            distance = {source: 0}
            parent = {}
            while queue:
                x, y = queue.popleft()
                for cell in ((x + 1, y), (x, y + 1), (x - 1, y), (x, y - 1)):
                    u, v = cell
                    if (0 <= u < len(grid[0]) and 0 <= v < len(grid)
                            and grid[v][u] == "." and cell not in distance):
                        parent[cell] = (x, y)
                        distance[cell] = distance[x, y] + 1
                        queue.append(cell)
            self.distance[source] = distance
            self.parent[source] = parent

    def leg(self, source, destination):
        """Return each traversed cell after the source, including the destination."""
        tail = []
        while destination != source:
            tail.append(destination)
            destination = self.parent[source][destination]
        return reversed(tail)


@dataclass(frozen=True)
class _Robot:
    name: str
    start: Cell
    edge_ticks: int
    eligible: int


@dataclass(frozen=True)
class _Task:
    name: str
    cell: Cell
    service_ticks: int


def _prepare(data):
    # Stable ID ordering makes tie breaks independent of input list order.
    fleet = sorted(data["robots"], key=lambda row: row["id"])
    jobs = sorted(data["tasks"], key=lambda row: row["id"])
    starts = {tuple(r["start"]) for r in fleet}
    paths = _Paths(data["grid"], starts | {tuple(t["cell"]) for t in jobs})
    # A common denominator makes route comparisons exact even for decimal speeds.
    scale = Fraction(str(data["cell_size_m"]))
    edges = [scale / Fraction(str(r["speed_mps"])) for r in fleet]
    services = [Fraction(str(t["service_s"])) for t in jobs]
    hz = lcm(*(v.denominator for v in edges + services))
    tasks = [_Task(t["id"], tuple(t["cell"]), int(cost * hz))
             for t, cost in zip(jobs, services)]
    robots = []
    covered = 0
    for row, cost in zip(fleet, edges):
        start = tuple(row["start"])
        skills = set(row["capabilities"])
        eligible = sum(1 << i for i, task in enumerate(tasks)
                       if task.cell in paths.distance[start] and skills.issuperset(jobs[i]["requires"]))
        covered |= eligible
        robots.append(_Robot(row["id"], start, int(cost * hz), eligible))
    missing = [task.name for i, task in enumerate(tasks) if not covered & (1 << i)]
    if missing:
        raise ValueError("no reachable capable robot for: " + ", ".join(missing))
    return paths, robots, tasks, scale, hz


def _bits(mask):
    while mask:
        bit = mask & -mask
        yield bit.bit_length() - 1
        mask ^= bit


def _nearest(robots, tasks, paths):
    """Choose the nearest feasible pair, then earliest service completion, then IDs."""
    remaining = (1 << len(tasks)) - 1
    current = [r.start for r in robots]
    ready = [0] * len(robots)
    orders = [[] for _ in robots]
    while remaining:
        options = []
        for i, robot in enumerate(robots):
            for j in _bits(remaining & robot.eligible):
                steps = paths.distance[current[i]][tasks[j].cell]
                finish = ready[i] + steps * robot.edge_ticks + tasks[j].service_ticks
                options.append((steps, finish, i, j))
        _, ready_time, i, j = min(options)
        orders[i].append(j)
        current[i] = tasks[j].cell
        ready[i] = ready_time
        remaining ^= 1 << j
    return orders


def _tours(robot, tasks, paths, service, home):
    """Held–Karp on each feasible subset. Service time is constant for a fixed set."""
    size = 1 << len(tasks)
    # ends[S][j] is the shortest open route visiting S and ending at task j.
    ends = [{} for _ in range(size)]
    tours = {0: (0, 0, ())}
    for mask in range(1, size):
        if mask & ~robot.eligible:
            continue
        for last in _bits(mask):
            cell = tasks[last].cell
            prev = mask ^ (1 << last)
            if prev:
                length, order = min(
                    (steps + paths.distance[tasks[k].cell][cell], prefix)
                    for k, (steps, prefix) in ends[prev].items()
                )
            else:
                length, order = paths.distance[robot.start][cell], ()
            ends[mask][last] = (length, order + (last,))
        length, order = min(
            (steps + (paths.distance[tasks[k].cell][robot.start] if home else 0), sequence)
            for k, (steps, sequence) in ends[mask].items()
        )
        tours[mask] = (length * robot.edge_ticks + service[mask], length, order)
    return tours


def _optimal(robots, tasks, paths, home):
    """Partition subsets twice: minimize makespan, then distance at that deadline."""
    service = [0]
    for task in tasks:
        service += [s + task.service_ticks for s in service]
    size = len(service)
    tables = [_tours(r, tasks, paths, service, home) for r in robots]

    def partition(deadline=None):
        # prev[S] stores the objective for exactly S using earlier robots.
        prev = [None] * size
        prev[0] = 0
        choices = []
        for robot, tours in zip(robots, tables):
            best = [None] * size
            policy = [0] * size
            for mask in range(size):
                take = mask & robot.eligible
                while True:
                    rest = prev[mask ^ take]
                    if rest is not None:
                        finish, steps, _ = tours[take]
                        if deadline is None or finish <= deadline:
                            cost = max(rest, finish) if deadline is None else rest + steps
                            if best[mask] is None or cost < best[mask]:
                                best[mask], policy[mask] = cost, take
                    if take == 0:
                        break
                    take = (take - 1) & mask & robot.eligible
            choices.append(policy)
            prev = best
        return prev[-1], choices

    # A locally faster partial allocation can cost more distance without
    # changing the final makespan. The second pass treats time as a constraint.
    optimum, _ = partition()
    _, choices = partition(optimum)
    mask = size - 1
    orders = []
    for tours, policy in reversed(list(zip(tables, choices))):
        take = policy[mask]
        orders.append(tours[take][2])
        mask ^= take
    return list(reversed(orders))


def _replay(orders, robots, tasks, paths, scale, hz, data):
    by_id = {}
    makespan = total_steps = 0
    for robot, order in zip(robots, orders, strict=True):
        path = [robot.start]
        visits = []
        service = 0
        for j in order:
            task = tasks[j]
            path.extend(paths.leg(path[-1], task.cell))
            arrival = (len(path) - 1) * robot.edge_ticks + service
            service += task.service_ticks
            visits.append({
                "task_id": task.name, "path_index": len(path) - 1,
                "arrival_s": arrival / hz, "finish_s": (arrival + task.service_ticks) / hz,
            })
        if data["return_to_base"]:
            path.extend(paths.leg(path[-1], robot.start))
        steps = len(path) - 1
        travel = steps * robot.edge_ticks
        makespan = max(makespan, travel + service)
        total_steps += steps
        by_id[robot.name] = {
            "robot_id": robot.name, "tasks": [v["task_id"] for v in visits],
            "distance_m": float(steps * scale), "travel_s": travel / hz,
            "service_s": service / hz, "finish_s": (travel + service) / hz,
            "path": [list(cell) for cell in path], "visits": visits,
        }
    return {
        "makespan_s": makespan / hz, "total_distance_m": float(total_steps * scale),
        "routes": [by_id[r["id"]] for r in data["robots"]],
    }, makespan


def solve(scenario: dict) -> dict:
    """Solve one static instance and return both schedules, including exact paths."""
    data = _validated(scenario)
    paths, robots, tasks, scale, hz = _prepare(data)
    greedy, baseline = _replay(
        _nearest(robots, tasks, paths), robots, tasks, paths, scale, hz, data)
    optimal, optimum = _replay(
        _optimal(robots, tasks, paths, data["return_to_base"]),
        robots, tasks, paths, scale, hz, data)
    return {
        "schema_version": 1, "name": data["name"], "cell_size_m": float(scale),
        "return_to_base": data["return_to_base"],
        "greedy": greedy, "optimal": optimal,
        "savings_s": (baseline - optimum) / hz,
        "savings_percent": 100 * (baseline - optimum) / baseline if baseline else None,
    }
