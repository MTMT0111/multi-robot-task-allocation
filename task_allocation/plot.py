"""Draw exact routes and two schedules on the same time scale."""

from collections import defaultdict
from html import escape
from itertools import groupby


INK, GRAY, LIGHT = "#132f43", "#445e70", "#dae5eb"
COLORS = ("#007064", "#2754ac", "#a24313", "#80489b", "#9b305d", "#41552d")


def _num(value):
    return f"{value:.4g}"


def _labels(items, prefix):
    """Keep short IDs. If any are long, give the whole set distinct map codes."""
    short = all(len(i["id"]) <= 2 for i in items)
    return {v["id"]: v["id"] if short else prefix + str(i)
            for i, v in enumerate(items, 1)}


def render(scenario: dict, report: dict) -> str:
    """Return a standalone SVG. Geometry and event times come from the solver."""
    grid = scenario["grid"]
    w, h = len(grid[0]), len(grid)
    greedy, exact = report["greedy"], report["optimal"]
    robots, tasks = _labels(scenario["robots"], "R"), _labels(scenario["tasks"], "T")
    # Fit short, wide maps and their schedules without stretching the cells.
    height = max(280 + min(506, 555 * h // w), 402 + len(robots) * 128)
    title = report["name"]
    mode = "Return to base" if report["return_to_base"] else "Finish at last task"
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 {height}" '
        f'width="1280" height="{height}" font-family="Arial, sans-serif" role="img">',
        f'<title>{escape(title)} · {mode}</title>',
        f'<desc>Nearest-pair greedy finishes in {_num(greedy["makespan_s"])} s. '
        f'Exact finishes in {_num(exact["makespan_s"])} s. '
        'The map shows exact routes. Schedules share a time scale. '
        'Light segments indicate travel and dark segments service.</desc>',
    ]

    def box(x, y, width, depth, color, radius=0):
        svg.append(f'<rect x="{x:.3f}" y="{y:.3f}" width="{width:.3f}" '
                   f'height="{depth:.3f}" rx="{radius}" fill="{color}"/>')

    def text(x, y, value, size=18, color=INK, bold=False, align="start"):
        svg.append(f'<text x="{x:.3f}" y="{y:.3f}" font-size="{size}" fill="{color}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{align}">'
                   f'{escape(value)}</text>')

    def dot(x, y, radius, color):
        svg.append(f'<circle cx="{x:.3f}" cy="{y:.3f}" r="{radius:.3f}" '
                   f'fill="white" stroke="{color}" stroke-width="{min(3, radius / 2):.3f}"/>')

    box(0, 0, 1280, height, "#f7fafb")
    box(0, 0, 1280, 145, INK)
    accent = "#82e4ce"
    text(36, 36, "MULTI-ROBOT TASK ALLOCATION", 16, accent, True)
    label = title if len(title) <= 24 else title[:23] + "…"
    text(35, 86, label, min(42, 530 // len(label)), "white", True)
    counts = f'{len(robots)} robot{"s" if len(robots) != 1 else ""}   ·   '
    counts += f'{len(tasks)} task{"s" if len(tasks) != 1 else ""}   ·   {mode}'
    text(36, 122, counts, 19, LIGHT)
    pct = report["savings_percent"]
    metrics = [
        ("GREEDY · NEAREST", greedy["makespan_s"], f'{_num(greedy["total_distance_m"])} m total'),
        ("EXACT", exact["makespan_s"], f'{_num(exact["total_distance_m"])} m total'),
        ("TIME SAVED", report["savings_s"], f"{pct:.1f}%" if pct is not None else "Zero baseline"),
    ]
    for i, (heading, seconds, detail) in enumerate(metrics):
        x = 646 + i * 208
        value = f"{_num(seconds)} s"
        text(x, 36, heading, 16, accent, True)
        text(x, 86, value, min(40, 265 // len(value)), "white", True)
        text(x, 122, detail, 19, LIGHT)

    # Center the whole grid. The first row is the top of the map.
    text(36, 191, "Exact routes", 25, INK, True)
    box(270, 175, 16, 16, INK, 3)
    dot(379, 183, 8, INK)
    box(467, 175, 16, 16, "#bdcfd9")
    for x, label in [(294, "Start"), (395, "Task"), (491, "Blocked")]:
        text(x, 190, label, 17, GRAY)
    scale = min(555 / w, (height - 280) / h)
    x0, y0 = 314 - w * scale / 2, (height + 146 - h * scale) / 2
    box(x0 - 1, y0 - 1, w * scale + 2, h * scale + 2, "#bdcfd9")
    svg.append(f'<g transform="translate({x0:.6f} {y0:.6f}) scale({scale:.9f})" '
               'shape-rendering="crispEdges">')
    runs = []
    for y, row in enumerate(grid):
        x = 0
        for kind, cells in groupby(row):
            count = sum(1 for _ in cells)
            if kind == ".":
                runs.append(f"M{x} {y}h{count}v1h-{count}Z")
            x += count
    svg.append(f'<path d="{"".join(runs)}" fill="white"/>')
    if scale > 6:
        lines = [f"M{x} 0v{h}" for x in range(1, w)]
        lines.extend(f"M0 {y}h{w}" for y in range(1, h))
        svg.append(f'<path d="{"".join(lines)}" stroke="{INK}" opacity=".07" '
                   f'stroke-width="{1 / scale:.7f}"/>')
    svg.append("</g>")

    def point(cell):
        return x0 + (cell[0] + .5) * scale, y0 + (cell[1] + .5) * scale

    markers = defaultdict(list)
    stroke = min(7, scale * .32)
    for i, route in enumerate(exact["routes"]):
        color, path, name = COLORS[i], route["path"], route["robot_id"]
        markers[tuple(path[0])].append((True, color, robots[name], name))
        for visit in route["visits"]:
            job = visit["task_id"]
            markers[tuple(path[visit["path_index"]])].append((False, color, tasks[job], job))
        if len(path) > 1:
            points = " ".join(f"{x:.3f},{y:.3f}" for x, y in map(point, path))
            svg.append(f'<polyline fill="none" stroke="{color}" stroke-width="{stroke:.3f}" '
                       f'stroke-linejoin="round" points="{points}">'
                       f'<title>{escape(name)} · {_num(route["distance_m"])} m</title></polyline>')

    near = any(max(abs(x-u), abs(y-v)) == 1 for x, y in markers for u, v in markers)
    radius = min(18, scale * (.42 if near else .85))
    for cell, group in markers.items():
        x, y = point(cell)
        start, color, code, _ = group[0]
        if len(group) > 1:
            color, code = INK, f"×{len(group)}"
        names = ", ".join(("Start " if s else "Task ") + name for s, _, _, name in group)
        svg.append(f"<g><title>{escape(names)}</title>")
        if start:
            box(x - radius, y - radius, radius * 2, radius * 2, color, 4)
        else:
            dot(x, y, radius, color)
        size = int(min(18, radius * 2 / max(1.6, len(code) * .82)))
        if size >= 8:
            text(x, y + size * .35, code, size, "white" if start else color, True, "middle")
        svg.append("</g>")

    # Provide both dispatch orders by labeling each service interval when it fits.
    text(646, 191, "Time by robot", 25, INK, True)
    for x, label, color in [(1037, "Travel", LIGHT), (1142, "Service", INK)]:
        box(x, 176, 21, 14, color, 2)
        text(x + 29, 190, label, 17, GRAY)
    deadline = greedy["makespan_s"]
    origin, span = 735, 417
    seconds_to_px = span / (deadline or 1)
    ticks = range(5) if deadline else range(1)
    for tick in ticks:
        text(origin + tick * span / 4, 230, _num(tick * deadline / 4), 15, GRAY, False, "middle")
    text(1244, 230, "Seconds", 15, GRAY, False, "end")
    pairs = zip(greedy["routes"], exact["routes"], strict=True)
    for i, (before, after) in enumerate(pairs):
        top = 244 + i * min(185, (height - 286) / len(robots))
        color, name = COLORS[i], after["robot_id"]
        box(646, top, 598, 1, "#cbd9e1")
        box(646, top + 15, 44, 29, color, 5)
        text(668, top + 36, robots[name], 17, "white", True, "middle")
        order = " → ".join(tasks[n] for n in after["tasks"]) or "Idle"
        summary = f'{_num(after["distance_m"])} m   ·   {_num(after["travel_s"])} s travel'
        summary += f' + {_num(after["service_s"])} s service'
        text(703, top + 36, order if len(order) <= 20 else order[:18] + "…", 18, INK, True)
        text(1244, top + 36, summary, min(17, 620 // len(summary)), GRAY, False, "end")
        for j, (method, route) in enumerate([("Greedy", before), ("Exact", after)]):
            y = top + 58 + 39 * j
            title = f'{name} · {method} · ' + (" → ".join(route["tasks"]) or "Idle")
            svg.append(f"<g><title>{escape(title)}</title>")
            text(646, y + 19, method, 17, GRAY if not j else INK, bool(j))
            for tick in ticks:
                box(origin + span * tick / 4, y - 3, 1, 32, "#cad9e1")
            box(origin, y, seconds_to_px * route["finish_s"], 26, LIGHT)
            if not route["visits"]:
                text(origin + 12, y + 19, "Idle", 16, GRAY)
            for visit in route["visits"]:
                code = tasks[visit["task_id"]]
                left = origin + seconds_to_px * visit["arrival_s"]
                width = seconds_to_px * (visit["finish_s"] - visit["arrival_s"])
                box(left, y, width, 26, color)
                if width >= 12 * len(code) + 6:
                    text(left + width / 2, y + 19, code, 16, "white", True, "middle")
            duration = f'{_num(route["finish_s"])} s'
            text(1244, y + 19, duration, min(18, 134 // len(duration)), INK, bool(j), "end")
            svg.append("</g>")
    box(36, height - 52, 1208, 1, "#cbd9e1")
    text(36, height - 19, f'{w} × {h} grid   ·   {_num(report["cell_size_m"])} m per cell', 17, GRAY)
    text(1244, height - 19, "Independent routes. Robot conflicts are unchecked.", 17, GRAY, False, "end")
    svg.append("</svg>")
    return "\n".join(svg) + "\n"
