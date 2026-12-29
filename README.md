# Multi-robot task allocation

[![Replay checks](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml) · [中文说明](README.zh-CN.md) · [Solver](task_allocation/core.py) · [100 layouts](docs/sweep.csv)

**When is it worth driving farther?** Three robots must complete seven jobs and return home. On a grid derived from a [TurtleBot3 map](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/maps), nearest-first dispatch leaves one robot idle. The exact schedule finishes **30 seconds earlier** by sending the fleet **2.4 metres farther** in total.

![The task map and per-robot timelines for nearest dispatch and exact allocation](docs/pillars.svg)

## Reproduce the schedules

Python 3.10+ with no runtime dependencies. Run inside a virtual environment.

```sh
git clone https://github.com/MTMT0111/multi-robot-task-allocation.git
cd multi-robot-task-allocation
python -m pip install .
multi-robot-task-allocation examples/pillars.json --svg routes.svg
multi-robot-task-allocation examples/depot.json --svg depot.svg
python -m tools.sweep
```

Each solver invocation prints JSON with the assignment, visit times and complete grid paths. Use a fresh SVG name or leave out `--svg`. Invalid inputs, infeasible jobs and existing output paths return status 2. The last command prints CSV for all 100 layouts and a summary on stderr.

## What changed?

| Scenario | Nearest finish | Optimal finish | Fleet distance |
| --- | ---: | ---: | ---: |
| [Nine pillars](examples/pillars.json) · return required | 98 s | 68 s | 19.2 → 21.6 m |
| [Depot](examples/depot.json) · finish at last job | 21 s | 17 s | 9 → 11 m |

The nearest rule gives R1 four jobs and R2 three. In the optimal schedule R3 takes inspections E and G, freeing R2 for C and D. R1 completes A, B and F in 68 seconds. The last robot to finish sets the team's completion time, or **makespan**.

**How often does it help?** The [sweep](tools/sweep.py) varies only task locations, drawing seven distinct free cells excluding bases for each seed 0–99. Jobs retain their durations and skill requirements. The exact plan finished sooner in **93 layouts** and tied in seven. Median time saved across all 100 was **16 s**. In 81 layouts the fleet travelled farther. These are generated layouts on one map, with no physical timing measurements.

## What the optimizer solves

- All robots start at time zero. Each independent job needs exactly one capable robot. A route's time equals path length divided by robot speed plus service times. Return travel counts when enabled.
- **Baseline.** Choose the closest reachable robot–task pair in grid steps, breaking ties by projected service finish and IDs. Each subsequent assignment starts at that robot's last stop.
- **Exact solver.** Breadth-first search gives obstacle-aware distances. Held–Karp dynamic programming finds the shortest visit order for each eligible subset. A second dynamic program partitions jobs across robots to minimize makespan. A final pass minimizes total distance subject to that optimal deadline. Comparisons use integer ticks derived from decimal inputs.
- With `r` robots and `n` tasks, route tables cost `O(r n² 2ⁿ)` and partitioning costs `O(r 3ⁿ)`, excluding grid search. Limits are six robots, twelve jobs and 4,096 grid cells.

The [map generator](tools/make_pillars.py) combines 4 × 4 fine pixels into 20 cm tiles. An entire tile must clear blocked or unknown space and map edges by more than 15 cm. This leaves 249 traversable tiles. Starts, service times, skills and speeds are synthetic. The two special roles draw on [LCOS-R](https://github.com/MTMT0111/lcosr-lunar-construction-system/blob/main/src/lcosr_multi_robot/config/role_rules.yaml).

**Planning boundary.** Routes are independent. The model excludes inter-robot collisions, acceleration, turning time, battery use and shared resources. Check these separately before execution. [Rover Clearance](https://github.com/MTMT0111/rover-clearance) evaluates clearances on timestamped trajectories.

## Your scenario

Start with [depot.json](examples/depot.json) and its [route drawing](docs/depot.svg). Use a rectangular grid of `.` and `#` for free and blocked cells. Coordinates are `[x, y]` from the top left, right and down positive. Travel is four-connected.

| Field | Meaning |
| --- | --- |
| `cell_size_m`, `return_to_base` | Metres per step (default 1), return to each robot's start (default false) |
| `robots` | Each needs `id`, `start` and positive `speed_mps`. Optional `capabilities` lists skills. |
| `tasks` | Each needs `id`, `cell` and nonnegative `service_s`. A robot must have every skill in `requires`. |

Run `python -m unittest discover -s tests -v`. [Small-instance tests](tests/test_core.py) check both objectives against exhaustive enumeration. CI also regenerates the input grid from the pinned source map, the figures and the sweep.
