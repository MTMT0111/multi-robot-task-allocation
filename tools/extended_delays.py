"""Extend only the fixed routes that failed the original 12-second search.

Search integer departures through 60 and 120 s. Separately, try to certify
a blocking pair even for arbitrary continuous delays on these same paths.
"""

import argparse
import csv
import json
from math import ceil, sqrt
from pathlib import Path
from statistics import median

from task_allocation import solve
from task_allocation.traffic import coordinate
from tools.sweep import export, layouts
from tools.traffic_study import SETTINGS


SOURCE = Path(__file__).resolve().parents[1] / "docs/traffic.csv"
LIMITS = (60, 120)


def _quarters(route, services):
    """Positions every 0.25 s in units of 5 cm. The common center offset cancels."""
    holds = {}
    for visit in route["visits"]:
        i = visit["path_index"]
        holds[i] = holds.get(i, 0) + services[visit["task_id"]]
    path = route["path"]
    points = []
    for i, (x, y) in enumerate(path):
        points.extend([(4*x, 4*y)] * (4 * holds.get(i, 0)))
        if i + 1 < len(path):
            u, v = path[i + 1]
            points.extend((4*x + k*(u-x), 4*y + k*(v-y)) for k in range(4))
    return points + [(4*x, 4*y)]


def _certificate(scene, plan, conflicts):
    """Bound the best attainable minimum separation of one pair from above.

    For each half-second relative lag, a sampled close encounter is an upper
    bound on continuous minimum distance. Once one route finishes before the
    other starts, extending that gap only repeats stationary endpoints. Any
    other lag is within 0.25 s of a tested lag. Holding one trajectory fixed
    shifts the other by at most 0.05 m at that witness time (0.2 m/s).
    """
    if (scene["cell_size_m"] != .2 or any(r["speed_mps"] != .2 for r in scene["robots"])
            or any(t["service_s"] % 1 for t in scene["tasks"])
            or (SETTINGS["radius"], SETTINGS["margin"]) != (.15, .05)):
        raise ValueError("certificate requires the original pillar geometry and timing")
    services = {t["id"]: int(t["service_s"]) for t in scene["tasks"]}
    paths = {r["robot_id"]: _quarters(r, services) for r in plan["routes"]}
    for conflict in conflicts:
        first, second = conflict["robot_ids"]
        a, b = paths[first], paths[second]
        horizon = max(len(a), len(b))
        a += [a[-1]] * (horizon - len(a))
        b += [b[-1]] * (horizon - len(b))
        peak = 0
        for lag in range(1 - horizon, horizon, 2):
            early, late = (a, b) if lag >= 0 else (b, a)
            x = early + [early[-1]] * abs(lag)
            y = [late[0]] * abs(lag) + late
            witness = min((u-i)**2 + (v-j)**2 for (u, v), (i, j) in zip(x, y, strict=True))
            peak = max(peak, witness)
            if peak >= 6**2:  # Need sqrt(peak) + 1 < 7 in 5 cm units.
                break
        else:
            upper = ceil((sqrt(peak) + 1) * 50_000) / 1_000_000
            return f"{first}/{second}", round(sqrt(peak) / 20, 6), upper
    return None, None, None


def records():
    with SOURCE.open(encoding="utf-8", newline="") as stream:
        selected = {int(row["seed"]): float(row["baseline_s"]) for row in csv.DictReader(stream)
                    if row["status"] == "infeasible_within_bound"}
    for seed, scene in layouts():
        if seed not in selected:
            continue
        plan = solve(scene)["optimal"]
        original = coordinate(scene, plan, **SETTINGS)
        if original["coordinated"] is not None or plan["makespan_s"] != selected.pop(seed):
            raise ValueError(f"seed {seed} differs from the original sweep")
        proof = None
        for limit in LIMITS:
            result = coordinate(scene, plan, **dict(SETTINGS, max_delay=limit))
            after = result["coordinated"]
            if not after and proof is None:
                proof = _certificate(scene, plan, result["baseline"]["conflicts"])
            pair, peak, upper = (None, None, None) if after else proof
            yield dict(seed=seed, max_delay_s=limit,
                       status="resolved" if after else result["status"],
                       baseline_s=plan["makespan_s"],
                       coordinated_s=after["makespan_s"] if after else None,
                       extra_s=after["makespan_s"] - plan["makespan_s"] if after else None,
                       total_delay_s=after["total_delay_s"] if after else None,
                       **{f"{r}_delay_s": after["delays_s"][r] if after else None
                          for r in ("R1", "R2", "R3")},
                       coordinated_min_m=round(after["closest"]["distance_m"], 6) if after else None,
                       blocking_pair=pair, witness_peak_m=peak, any_delay_upper_m=upper)
    if selected:
        raise ValueError(f"unknown seeds in traffic.csv: {sorted(selected)}")


def summary(rows):
    done = [r for r in rows if r["status"] == "resolved"]
    extra = [r["extra_s"] for r in done]
    return dict(layouts=len(rows), resolved=len(done),
                unresolved_seeds=[r["seed"] for r in rows if r["status"] != "resolved"],
                resolved_baseline_s=sum(r["baseline_s"] for r in done),
                resolved_finish_s=sum(r["coordinated_s"] for r in done),
                resolved_extra_s=sum(extra), resolved_same_finish=extra.count(0),
                median_extra_s=median(extra) if done else None, max_extra_s=max(extra, default=None),
                fleet_delay_s=sum(r["total_delay_s"] for r in done))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="create a new CSV with both delay bounds")
    path = parser.parse_args(argv).csv
    try:
        if path and path.exists():
            raise ValueError(f"output already exists: {path}")
        rows = list(records())
        if path:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("x", encoding="utf-8", newline="") as stream:
                export(rows, stream)
        print(json.dumps({limit: summary([r for r in rows if r["max_delay_s"] == limit])
                          for limit in LIMITS}, indent=2))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
