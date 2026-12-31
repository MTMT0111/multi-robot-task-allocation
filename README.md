# Multi-robot task allocation

[![Replay checks](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml) · [中文说明](README.zh-CN.md) · [Solver](task_allocation/core.py) · [100 layouts](docs/sweep.csv)

Three robots share seven jobs on a TurtleBot3 map. The solver assigns the jobs, repairs conflicting routes, then tests the plan in Gazebo. Waiting only at conflicts saved **14.10–19.58 seconds** on three layouts. What happened to the space between robots?

**[Download the four-way replay](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/factors.zip)** · [All 12 drives](docs/factors.csv) · [Paired differences](docs/factor-deltas.csv) · [Recorded poses](examples/factors) · [Run it again](experiments/gazebo)

## Which change narrowed the gap on layout 63?

We kept the same assignments, routes and release rule. Adding a **4 mm position offset** to the controller reduced the closest body gap from **103.805 to 98.321 mm**. Delaying clearance messages by 80–320 ms added **0.16 s** to R3’s wait. It left the closest gap and fleet finish time unchanged.

![All four settings on layout 63. The offset reduces clearance by 5.484 mm with or without delayed notifications. The minimum required gap is 50 mm.](docs/factors.svg)

Extract the ZIP and open `factors.html`. Select **Min** on the first card. At **58.88 s** R2 passes R3 while R3 is waiting. Select **R3 resumes**. R3 first receives a movement command at **61.82 s** without delay and **61.98 s** with delay. The closest pass has already happened. R2 returns last in all four settings.

The [12 fresh Gazebo runs](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/53016602563) used three simulator seeds per setting. Within each setting the logs were byte-identical. That leaves **four distinct traces** on one layout. The offsets and delays follow fixed formulas. These replays show repeatability under those conditions and give no estimate of real-world variability.

```sh
python -m tools.factors --svg gaps.svg --deltas paired.csv
python -m tools.factor_player compare.html
```

## How much time does independent progress save?

In the earlier nine drives, the same robots followed the same replanned paths on three layouts where departure delays failed. Releasing moves independently saved time on all three. No job started later. The trade-off was less room between vehicles on two layouts.

**[Download the nine-run player](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/fleet-player.zip)** · [Results and service times](docs/coordination.csv) · [Recorded poses](examples/fleet) · [Reproduce the trials](experiments/gazebo)

![Finish times, minimum body gaps and tracking errors for nine three-robot Gazebo trials](docs/coordination.svg)

Extract the ZIP, open `fleet.html`, choose **Seed 63**, then switch between **Barrier**, **Local** and **Stress**. Select **Closest pass** for each. Independent progress cut the finish time from 97.58 to 83.48 s. The minimum body gap also fell from 26.56 to 10.38 cm. With simulated notification delays and position errors it reached 9.83 cm, still above the 5 cm requirement.

| Layout | Every step | At conflicts | Time saved | Closest body gap, before → after |
| --- | ---: | ---: | ---: | ---: |
| 11 | 116.60 s | 97.02 s | 19.58 s | 9.99 → 24.29 cm |
| 63 | 97.58 s | 83.48 s | 14.10 s | 26.56 → 10.38 cm |
| 83 | 126.18 s | 110.36 s | 15.82 s | 10.45 → 10.43 cm |

The [local controller](experiments/gazebo/independent.py) waits for the earlier robot to clear a conflicting segment, including its endpoint. Other robots can advance. The coordinator still reads synchronized poses centrally at 50 Hz. The [six new drives](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52935004949) and [three reference drives](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52714777138) each ran once in Gazebo. All 63 timed service intervals and 27 returns passed replay checks. The 97 other layouts on the [TurtleBot3 map](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/maps) were evaluated geometrically.

```sh
python -m tools.coordination --svg comparison.svg
python -m tools.fleet_player --html fleet.html
```

Run in the repository root using Python 3.10+ with fresh output names. The [full audit](experiments/gazebo) also checks wall clearance with the pinned map.

## When is it worth driving farther?

In the original seven-job scenario, nearest-first dispatch leaves one robot idle. The exact schedule finishes **30 seconds earlier** by sending the fleet **2.4 metres farther** in total.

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

## Can all three robots leave at once?

Only **36 of 100** optimal schedules maintained the requested spacing at simultaneous departure. Holding the paths and assignments fixed, integer start delays of 0–12 seconds resolved another 43. In the example below R1 waits nine seconds, but the last robot finishes only three seconds later.

![Departure delays prevent a crossing conflict on the first resolvable layout](docs/traffic.svg)

| Departure policy | Layouts meeting the spacing rule | Cost for the newly resolved layouts |
| --- | ---: | --- |
| All start together | 36 / 100 | No delay |
| Up to 12 s per robot | 79 / 100 | Median makespan increase 2 s, 16 of 43 unchanged |
| Up to 60 s per robot | 97 / 100 | Median increase 13 s for the next 18 |
| Up to 120 s per robot | 97 / 100 | No additional solutions |

```sh
python -m task_allocation.traffic examples/pillars.json --radius .15 --margin .05
python -m tools.traffic_study --csv traffic.csv --svg traffic.svg
python -m tools.extended_delays --csv extended.csv
```

The first command checks the original layout, which already has 1.20 m minimum separation. The other commands replay [100 relocations](docs/traffic.csv) and [the 21 cases unresolved at 12 seconds](docs/extended.csv). The delay step is one second. The [coordinator](task_allocation/traffic.py) minimizes completion time, then total delay. At equal cost it selects the earliest delay vector in robot ID order.

Each robot is a disc of radius 0.15 m. A 0.05 m extra gap means centers must stay at least 0.35 m apart. Robots occupy their bases while waiting and their endpoints after finishing. On each interval of constant relative velocity the checker minimizes squared separation analytically, including service stops and crossings between timestamps. [An independent check](tests/test_traffic_study.py) enumerates all 219,700 joint starts in the 12-second study.

**Why three remain.** For seeds 11, 63 and 83, a pair cannot keep 0.35 m on these paths even with continuous departure times. The [bound](tools/extended_delays.py) samples relative delays every 0.5 s and uses a close encounter at each lag. Shifting to the nearest tested lag moves one robot at most 0.05 m at 0.2 m/s. Once routes cease to overlap in time, further delay only extends stationary waits. Including the allowance, upper bounds on the best achievable minimum separation are 0.050, 0.250 and 0.333 m respectively. These layouts need a different path, assignment or an intermediate wait.

## How the three paths were repaired

The [space-time A* search](task_allocation/replan.py) tries all six robot priority orders. A robot can wait or take a different grid edge. Each step reserves the entire segment, including both ends, so robots may move at different speeds within a step. Centers must stay 40 cm apart in the plan. This leaves 5 cm for tracking error beyond the 35 cm execution requirement.

![Replanned paths and service changes for layouts 11, 63 and 83](docs/replanned.svg)

Layouts 11 and 63 needed only changes of path. In 83, R2 also waits for two and then fourteen ticks. **Job D moves from tick 27 to 43**. R3 still finishes last at tick 78. All three plans retain their original total distance and nominal fleet finish. [Compare the 21 arrival times](docs/replanned.csv).

```sh
python -m tools.replan_study --svg replanned.svg --csv replanned.csv
python -m experiments.gazebo.replay
python -m tools.fleet_player --html fleet.html
```

For another scenario, run `python -m task_allocation.replan examples/pillars.json --separation .40 --max-ticks 180`. This stage supports up to three robots at one cell per second, whole-second service and mandatory return. Prioritized planning can miss valid solutions. A failed search only rules out the plans it tried.

## What the optimizer solves

- All robots start at time zero. Each independent job needs exactly one capable robot. A route's time equals path length divided by robot speed plus service times. Return travel counts when enabled.
- **Baseline.** Choose the closest reachable robot–task pair in grid steps, breaking ties by projected service finish and IDs. Each subsequent assignment starts at that robot's last stop.
- **Exact solver.** Breadth-first search gives obstacle-aware distances. Held–Karp dynamic programming finds the shortest visit order for each eligible subset. A second dynamic program partitions jobs across robots to minimize makespan. A final pass minimizes total distance subject to that optimal deadline. Comparisons use integer ticks derived from decimal inputs.
- With `r` robots and `n` tasks, route tables cost `O(r n² 2ⁿ)` and partitioning costs `O(r 3ⁿ)`, excluding grid search. Limits are six robots, twelve jobs and 4,096 grid cells.

The [map generator](tools/make_pillars.py) combines 4 × 4 fine pixels into 20 cm tiles. An entire tile must clear blocked or unknown space and map edges by more than 15 cm. This leaves 249 traversable tiles. Starts, service times, skills and speeds are synthetic. The two special roles draw on [LCOS-R](https://github.com/MTMT0111/lcosr-lunar-construction-system/blob/main/src/lcosr_multi_robot/config/role_rules.yaml).

**Planning boundary.** The assignment solver optimizes independent routes. The traffic checker coordinates departure times separately. Both omit acceleration, turns, tracking errors, battery use and shared equipment. The Gazebo trials measure motion under feedback. [Rover Clearance](https://github.com/MTMT0111/rover-clearance) evaluates rectangular footprints on timestamped trajectories.

## Your scenario

Start with [depot.json](examples/depot.json) and its [route drawing](docs/depot.svg). Use a rectangular grid of `.` and `#` for free and blocked cells. Coordinates are `[x, y]` from the top left, right and down positive. Travel is four-connected.

| Field | Meaning |
| --- | --- |
| `cell_size_m`, `return_to_base` | Metres per step (default 1), return to each robot's start (default false) |
| `robots` | Each needs `id`, `start` and positive `speed_mps`. Optional `capabilities` lists skills. |
| `tasks` | Each needs `id`, `cell` and nonnegative `service_s`. A robot must have every skill in `requires`. |

Run `python -m unittest discover -s tests -v`. [Small-instance tests](tests/test_core.py) check both objectives against exhaustive enumeration. CI also regenerates the input grid from the pinned source map, the figures and the sweep.
