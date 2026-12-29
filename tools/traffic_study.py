"""Check fixed optimal routes for every layout in the task-location sweep."""

import argparse
from bisect import bisect_right
from collections import Counter
from html import escape
import io
from itertools import groupby
import json
from math import ceil, dist, floor
from pathlib import Path
from statistics import median

from task_allocation import solve
from task_allocation.plot import COLORS, GRAY, INK, LIGHT
from task_allocation.traffic import coordinate, waypoints
from tools.sweep import export, layouts


SETTINGS = dict(radius=0.15, margin=0.05, max_delay=12, step=1)


def record(seed, result):
    before, after = result["baseline"], result["coordinated"]
    status = "infeasible_within_bound" if after is None else (
        "already_clear" if before["safe"] else "resolved")
    closest = before["closest"]
    row = dict(seed=seed, status=status, baseline_s=before["makespan_s"],
               coordinated_s=after["makespan_s"] if after else None,
               extra_s=after["makespan_s"] - before["makespan_s"] if after else None,
               conflict_pairs=len(before["conflicts"]),
               baseline_pair="/".join(closest["robot_ids"]),
               baseline_closest_s=closest["time_s"], baseline_min_m=round(closest["distance_m"], 6),
               coordinated_pair="/".join(after["closest"]["robot_ids"]) if after else None,
               coordinated_closest_s=after["closest"]["time_s"] if after else None,
               coordinated_min_m=round(after["closest"]["distance_m"], 6) if after else None)
    for name in sorted(before["delays_s"]):
        row[f"{name}_delay_s"] = after["delays_s"][name] if after else None
    return row


def study():
    """Keep unresolved rows in the denominator and leave their outcomes empty."""
    rows, example = [], None
    for seed, scene in layouts():
        plan = solve(scene)["optimal"]
        result = coordinate(scene, plan, **SETTINGS)
        row = record(seed, result)
        rows.append(row)
        if row["status"] == "resolved" and (example is None or seed < example[0]):
            example = (seed, scene, plan, result)
    if example is None:
        raise ValueError("No resolved layout available for the case study")
    return rows, example


def summary(rows):
    counts = Counter(row["status"] for row in rows)
    changed = [r for r in rows if r["status"] == "resolved"]
    extra = [r["extra_s"] for r in changed]
    return dict(layouts=len(rows), already_clear=counts["already_clear"], resolved=len(extra),
                infeasible_within_bound=counts["infeasible_within_bound"],
                resolved_same_finish=extra.count(0), resolved_later=sum(t > 0 for t in extra),
                resolved_median_extra_s=median(extra), resolved_max_extra_s=max(extra),
                example_seed=min(r["seed"] for r in changed))


def position(points, t):
    """Interpolate only for plotting. The coordinator supplies the true extrema."""
    j = bisect_right(points, t, key=lambda p: p[0])
    if j == 0:
        return points[0][1:]
    if j == len(points):
        return points[-1][1:]
    t0, x0, y0 = points[j - 1]
    t1, x1, y1 = points[j]
    f = (t - t0) / (t1 - t0)
    return x0 + f * (x1 - x0), y0 + f * (y1 - y0)


def render(rows, example):
    """Map of the first resolved layout and a close-up of its critical pair."""
    stats = summary(rows)
    seed, scene, plan, result = example
    before, after = result["baseline"], result["coordinated"]
    event = before["closest"]
    pair, t = event["robot_ids"], event["time_s"]
    if after["closest"]["robot_ids"] != pair:
        raise ValueError("The closest pair changed. Select the same pair for both curves.")
    red, teal, mint = "#b53143", "#007064", "#82e4ce"
    delays = ", ".join(f"{name} +{wait:g} s" for name, wait in after["delays_s"].items() if wait)
    limit = result["required_separation_m"]
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 818" '
        'width="1280" height="818" font-family="Arial, sans-serif" role="img">',
        f'<title>Start delays for {len(rows)} layouts on the nine-pillar grid</title>',
        f'<desc>{stats["already_clear"]} clear at zero delay, {stats["resolved"]} resolved, '
        f'{stats["infeasible_within_bound"]} unresolved within the delay grid. '
        f'Seed {seed}, {escape(delays)}. Closest center distance rises from '
        f'{event["distance_m"]:.3f} to {after["closest"]["distance_m"]:.3f} m.</desc>',
    ]

    def box(x, y, width, height, fill, r=0):
        svg.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{width:.2f}" '
                   f'height="{height:.2f}" rx="{r}" fill="{fill}"/>')

    def text(x, y, label, size=18, color=INK, bold=False, align="start"):
        svg.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{color}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{align}">'
                   f'{escape(str(label))}</text>')

    def line(points, color, width=1, dash="none"):
        xy = " ".join(f"{x:.2f},{y:.2f}" for x, y in points)
        svg.append(f'<polyline points="{xy}" fill="none" stroke="{color}" '
                   f'stroke-width="{width}" stroke-dasharray="{dash}" stroke-linejoin="round"/>')

    def point(x, y, radius, color, outline="white"):
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" '
                   f'fill="{color}" stroke="{outline}" stroke-width="2"/>')

    box(0, 0, 1280, 818, "#f7fafb")
    box(0, 0, 1280, 141, INK)
    text(36, 35, "FIXED ROUTES   /   START DELAYS", 16, mint, True)
    text(35, 87, f"{len(rows)} task layouts", 42, "white", True)
    text(36, 120, f'0–{result["max_delay_s"]:g} s per robot   ·   {result["step_s"]:g} s steps',
         18, LIGHT)
    for x, key, label in [(600, "already_clear", "No conflict"),
                          (805, "resolved", "Resolved by delay"),
                          (1038, "infeasible_within_bound", "Unresolved in range")]:
        text(x, 78, stats[key], 46, "white", True)
        text(x, 116, label, 19, LIGHT)

    text(36, 187, f"Seed {seed}   ·   First resolved layout", 25, INK, True)
    text(36, 218, "Exact assignment   ·   Same paths before and after", 17, GRAY)
    grid = scene["grid"]
    scale = min(494 / len(grid[0]), 451 / len(grid))
    x0, y0 = 36, 242
    box(x0, y0, scale * len(grid[0]), scale * len(grid), "#c6d6df")
    svg.append(f'<g transform="translate({x0} {y0}) scale({scale:.8f})" '
               'shape-rendering="crispEdges">')
    runs = []
    for y, row in enumerate(grid):
        x = 0
        for kind, cells in groupby(row):
            count = sum(1 for _ in cells)
            if kind == ".":
                runs.append(f"M{x} {y}h{count}v1h-{count}Z")
            x += count
    svg.append(f'<path d="{"".join(runs)}" fill="white"/></g>')
    for i, route in enumerate(plan["routes"]):
        path = [(x0 + (x + .5) * scale, y0 + (y + .5) * scale) for x, y in route["path"]]
        # Different widths keep the shared stretch visible.
        line(path, COLORS[i], 7 if i == 0 else 4)
        for visit in route["visits"]:
            point(*path[visit["path_index"]], 5, COLORS[i])
        x, y = path[0]
        box(x - 16, y - 14, 32, 28, COLORS[i], 4)
        text(x, y + 6, route["robot_id"], 17, "white", True, "middle")
    factor = scale / scene["cell_size_m"]
    centers = [(x0 + x * factor, y0 + y * factor) for x, y in event["positions_m"]]
    cx, cy = centers[0]
    for x, y in centers:
        point(x, y, round(factor * result["radius_m"], 3), red)
    line([(cx - 7, cy - 7), (cx - 53, cy - 53), (x0 + 24, cy - 53)], red, 2)
    text(x0 + 24, cy - 64, f"Conflict at {t:g} s", 17, "#982439", True)

    # Sample the two piecewise-linear tracks for display around the event.
    # Mark the analytic closest points from the full route separately.
    left, right = max(0, floor(t) - 6), min(ceil(t) + 6, before["makespan_s"])
    times = [k / 10 for k in range(int(left * 10), int(right * 10) + 1)]
    curves = []
    for run in (before, after):
        paths = waypoints(scene, plan, run["delays_s"])
        curves.append([(time, dist(*(position(paths[name], time) for name in pair)))
                       for time in times])
    upper = ceil(max(d for curve in curves for _, d in curve) * 2) / 2
    x1, y1, width, height = 623, 264, 615, 250

    def chart(time, value):
        return x1 + width * (time - left) / (right - left), y1 + height * (1 - value / upper)

    text(561, 187, f'{"–".join(pair)} center distance (m)', 25, INK, True)
    text(561, 218, f'{result["radius_m"]:g} m radius per robot   ·   '
         f'{result["margin_m"]:g} m extra gap   ·   {limit:g} m minimum', 17, GRAY)
    box(x1, y1, width, height, "white")
    threshold = chart(left, limit)[1]
    box(x1, threshold, width, y1 + height - threshold, "#fbe8e8")
    for n in range(5):
        value = upper * n / 4
        y = chart(left, value)[1]
        line([(x1, y), (x1 + width, y)], "#cfdae1")
        text(x1 - 15, y + 6, f"{value:g}", 16, GRAY, False, "end")
    for k in range(7):
        time = left + (right - left) * k / 6
        x = chart(time, 0)[0]
        text(x, y1 + height + 27, f"{time:g} s", 16, GRAY, False, "middle")
    line([(x1, threshold), (x1 + width, threshold)], red, 1.5, "4 4")
    text(x1 + 12, threshold + 27, f"Below {limit:g} m", 16, red, True)
    for curve, color, dash in [(curves[1], teal, "none"), (curves[0], red, "8 5")]:
        line([chart(time, value) for time, value in curve], color, 3.5, dash)
    text(561, 589, "START", 15, GRAY, True)
    text(843, 589, "CLOSEST APPROACH", 15, GRAY, True)
    text(1242, 589, "FLEET FINISH", 15, GRAY, True, "end")
    for y, run, label, color, dash in [(626, before, "Together", red, "8 5"),
                                      (672, after, delays, teal, "none")]:
        e = run["closest"]
        point(*chart(e["time_s"], e["distance_m"]), 6, color)
        line([(561, y - 6), (605, y - 6)], color, 4, dash)
        text(620, y, label, 20, INK, True)
        text(843, y, f'{e["distance_m"]:.3f} m at {e["time_s"]:g} s', 20, color, True)
        text(1242, y, f'{run["makespan_s"]:g} s', 21, INK, True, "end")

    box(36, 720, 1208, 1, "#bdcfd9")
    text(36, 754, f'{stats["resolved"]} RESOLVED LAYOUTS', 16, teal, True)
    text(36, 793, f'{stats["resolved_same_finish"]} kept the same finish time', 21, INK, True)
    text(490, 793, f'{stats["resolved_later"]} finished later', 21, INK, True)
    text(1242, 793, f'{stats["resolved_median_extra_s"]:g} s median increase   ·   '
         f'{stats["resolved_max_extra_s"]:g} s maximum', 21, INK, True, "end")
    svg.append("</svg>")
    return "\n".join(svg) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--svg", type=Path, help="new file for the summary figure")
    parser.add_argument("--csv", type=Path, help="new file for all 100 outcomes")
    args = parser.parse_args(argv)
    try:
        paths = [path for path in (args.svg, args.csv) if path is not None]
        resolved = [path.resolve() for path in paths]
        if len(resolved) == 2:
            a, b = resolved
            if a == b or a in b.parents or b in a.parents:
                raise ValueError("choose distinct output files")
        for path in paths:
            if path.exists() or path.is_symlink():
                raise ValueError(f"output already exists: {path}")
        rows, example = study()
        files = {}
        if args.csv:
            stream = io.StringIO()
            export(rows, stream)
            files[args.csv] = stream.getvalue()
        if args.svg:
            files[args.svg] = render(rows, example)
        for path, content in files.items():
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("x", encoding="utf-8", newline="\n") as output:
                output.write(content)
        print(json.dumps(summary(rows), indent=2))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
