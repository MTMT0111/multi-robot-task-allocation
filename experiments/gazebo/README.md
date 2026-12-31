# Three robots in one Gazebo world

[Offline player](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/fleet-player.zip) · [Published data](../../examples/fleet) · [Metrics](../../docs/fleet.csv) · [Recorded workflow](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52714777138)

Each of the three layouts defeated departure delays on fixed paths. The [replanner](../../task_allocation/replan.py) keeps the original job owners and order. The simulator then drives three differential-drive models in one shared world per layout. All three must finish their service holds and return home.

## Separate position error from notification delay

In the original layout 63 comparison, the minimum body gap fell first from 265.6 to 103.8 mm when switching from a barrier to independent progress. It then fell to 98.3 mm with two disturbances enabled together. The [follow-up](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/53016602563) isolates that second change. All runs use independent progress, the same seven jobs, the same step sequence and a central emergency stop using true world positions.

| Setting | Delayed acknowledgements | Position offset | Closest pass | R3 finishes step 43 | R2 finishes step 43 | R3 first command for step 44 |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| `local` | Off | Off | 58.880 s | 58.58 s | 61.80 s | 61.82 s |
| `delay` | On | Off | 58.880 s | 58.58 s | 61.80 s | 61.98 s |
| `offset` | Off | On | 58.717 s | 58.42 s | 61.60 s | 61.62 s |
| `stress` | On | On | 58.717 s | 58.42 s | 61.60 s | 61.78 s |

R3 needs R2 to finish step 43 before starting step 44. R2 passes closest to R3 **during that wait**. The normal release takes one sample (20 ms). The [delay formula](independent.py) for this specific acknowledgement gives 180 ms after R2 finishes. The extra wait of 160 ms comes after the closest pass. R3 still returns before R2, which sets the fleet finish time. The [comparison player](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/factors.zip) opens near the closest pass and can jump to each first nonzero command for R3’s step 44.

The delay formula varies from 80 to 320 ms by sending robot and step. The offset rotates at 0.17 rad/s with a fixed 2 rad phase difference between adjacent robot IDs. Its magnitude is 4 mm. The offset affects steering and hold checks. The reported path errors, gaps and emergency stop use world poses.

The [workflow](../../.github/workflows/factors.yml) starts a new server for each drive. Each of three runners uses one Gazebo seed (42, 314 or 2026) and runs all four settings in a different order. The layout seed stays 63. The [manifest](../../examples/factors/source.json) records the execution order, code and map revisions, package versions, and digest of every original uncompressed CSV. Within each condition, all three runs produced **byte-identical logs**. Changing the simulator seed does not randomize the injected disturbances. These are four distinct traces, so no uncertainty estimate is inferred from the repeats.

### Replay the twelve drives

From the repository root with Python 3.10+ and new output names, run

```sh
python -m tools.factors --svg gaps.svg --deltas paired.csv
python -m tools.factor_player compare.html
```

The [audit](../../tools/factors.py) checks the plan digest, telemetry, commands and service windows. Its [drive table](../../docs/factors.csv) has one row per drive. The [paired differences](../../docs/factor-deltas.csv) subtract `before` from `after` at fixed simulator seed and fixed second factor. For a complete table including wall clearance, append `--map turtle/maps/my_map_trinary.yaml` to the first command after the map checkout below.

All twelve logs together contain 50,640 synchronized frames, including 50 stationary frames after each return. The [archive](../../examples/factors) stores identical files once. The manifest maps every drive to its compressed copy. The offline player uses 50,040 frames through completion, holds shorter runs at their last pose and reports the closest sampled gap. The CSV also checks for closer passes between adjacent samples.

To reproduce a single condition on the ROS installation described below, use the layout as the first argument and the Gazebo seed as the fifth. The last command shows how to archive a complete Actions download, with all three `factors-*` artifact folders under `download`. Replace the run ID for a new capture.

```sh
bash experiments/gazebo/run.sh 63 turtle/maps/my_map_trinary.yaml trial-delay delay 314
python3 -m experiments.gazebo.replay --seed 63 --policy delay --trace trial-delay/poses.csv --map turtle/maps/my_map_trinary.yaml
python3 -m tools.pack_factors download 53016602563 new-archive --map turtle/maps/my_map_trinary.yaml
```

The [importer](../../tools/pack_factors.py) checks every downloaded plan, source revision, package set, run order, controller summary and audit CSV before sharing any identical payloads. The archived files remain available here after temporary Actions artifacts expire.

## Compare the original nine drives

The same routes run under three policies. Each step retains a minimum one-second duration. The earlier [barrier runs](../../docs/fleet.csv) wait for every robot to settle at every step. In the [six new trials](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52935004949) each robot advances on its own clock. The [dependency builder](dependencies.py) compares every pair of moves, including holds. If their closed segments are closer than 40 cm, the later move requires the earlier move to finish. When the endpoint still blocks the way, the next segment starts there and extends the wait through departure. Same-step conflicts are rejected. Dependencies point back to earlier planned steps, precluding a circular wait in the plan.

**Local** releases the move on the next sample after all prerequisites clear. **Stress** delays each notification by 80–320 ms according to robot and step number. It also adds a rotating 4 mm offset to the XY position used for steering. Both use a centralized controller, synchronized world measurements and the same independent ground-truth emergency stop. These delays are injected into the release logic only. They do not simulate the full ROS network.

The [comparison CSV](../../docs/coordination.csv) includes when each job started and each robot returned. The blocked columns count sampled time held specifically for outstanding clearance, excluding planned service and planned waits. In layout 83 the local controller held R2 for 7.36 additional seconds. Even so, job D began at 60.66 s instead of 69.44 s. In layout 63 R3 waited 3.22 s and passed much closer to R2. The stressed runs finished slightly earlier than the local runs in these recordings. One drive per condition cannot establish a benefit from disturbances.

## Inspect the recordings

From the repository root, using Python 3.10+ and its standard library, run

```sh
python -m experiments.gazebo.replay
python -m tools.coordination --svg comparison.svg
python -m tools.fleet_player --html fleet.html
python -m tools.fleet_figure --svg fleet.svg
```

Open `fleet.html` locally. The player starts at the closest sampled pass. Select a job to jump to its service start or use the slider to step through the 50 Hz samples. The player and [figure](../../docs/fleet.svg) stop at fleet completion. The audit includes an additional stationary second on each drive.

In the barrier run for layout 83, R2 waits at cell (24,20) from 34.82 to 39.00 s and (24,17) from 43.44 to 62.52 s. These two holds span 16 planning ticks but last **23.26 simulated seconds**. Job D starts at 69.44 s. R2 returns at 97.06 s, well before R3 at 126.18 s.

### Include wall clearance

Without the fine map the wall column stays empty. To reproduce the complete [CSV](../../docs/fleet.csv), use the pinned source checkout from [CI](../../.github/workflows/checks.yml).

```sh
git clone https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot.git turtle
git -C turtle checkout --detach 5c00d19e09c9844cb2c625e2f83e8e71daf3c611
python -m experiments.gazebo.replay --map turtle/maps/my_map_trinary.yaml
python -m tools.coordination --map turtle/maps/my_map_trinary.yaml
```

The [scene builder](scene.py) verifies the source map and uses the 5 cm pixels of the PGM. Occupied and unknown runs form 170 rectangular boxes plus four map boundaries. The 20 cm planning grid already includes a clearance allowance, so using those tiles as physical walls would count that allowance twice. The image's upper left is the simulation origin. Cell (x,y) maps to ((x + 0.5) × 0.2, −(y + 0.5) × 0.2) metres.

## Run a new trial

The [manual workflow](../../.github/workflows/fleet.yml) runs layouts 11, 63 and 83 in separate ROS 2 Humble containers. To run a single layout from the repository root on Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic, `ros-humble-gazebo-ros-pkgs` and `ros-humble-rmw-cyclonedds-cpp` installed, use the map checkout above and a new output directory.

```sh
source /opt/ros/humble/setup.bash
bash experiments/gazebo/run.sh 83 turtle/maps/my_map_trinary.yaml trial-83
python3 -m experiments.gazebo.replay --seed 83 --trace trial-83/poses.csv --map turtle/maps/my_map_trinary.yaml
bash experiments/gazebo/run.sh 83 turtle/maps/my_map_trinary.yaml trial-local local
python3 -m experiments.gazebo.replay --seed 83 --policy local --trace trial-local/poses.csv --map turtle/maps/my_map_trinary.yaml
```

[The runner](run.sh) starts a local Gazebo server with a dedicated ROS domain, local-only discovery and unique per-trial topics. The model uses a 0.15 m body radius, 0.16 m wheel separation and 0.033 m wheel radius. Each robot publishes world odometry on its own topic. The [driver](trial.py) groups by identical integer nanosecond stamps before sending any commands. A new run can differ with message scheduling and physics timing. Its results should be audited on their own.

## What passes the checks?

- **Plan.** The planner reserves the full segment of each move at 40 cm center separation. Service is a stationary action. A finished robot continues to reserve its base.
- **Control.** Each [barrier](control.py) lasts at least one simulated second. Every moving robot must be within 1 cm of its target, and all three must command zero for at least 120 ms before the next step. A hold allows 2 cm drift. The driver stops below 36 cm sampled center distance, on a synchronized gap over 100 ms, or if a step lasts over 10 s.
- **Replay.** The [audit](replay.py) regenerates the plan and commands from the recorded poses, checks every tick and verifies all seven service windows. It compares both velocity components to within 1e−9, rejects position discontinuities and requires centers within 2.5 cm of their reserved segments. The return error is measured after the last stationary second.
- **Spacing.** For each pair, linearly interpolate the relative position between adjacent frames and minimize its squared norm on that interval. Subtract 30 cm from the minimum center distance for body clearance. Require at least 5 cm. For walls, [compute the minimum distance](clearance.py) between each segment and the original boxes, subtract one radius and require a positive gap.

## Data and limits

Each `examples/fleet/<seed>.csv.gz` is the losslessly compressed `poses.csv` of its corresponding workflow artifact. [Source metadata](../../examples/fleet/source.json) lists the source commit, map revision, simulator packages and SHA-256 digests of the **uncompressed** files. Each row contains the simulation stamp, count of completed steps and three sets of x, y, yaw, commanded linear velocity and commanded angular velocity. Units are metres, radians and seconds, with timestamps in nanoseconds. The archived files contain 17,171 complete triples with no gaps over 20 ms. The player uses all 17,021 triples through completion.

The above counts refer to the barrier trials. [The independent archive](../../examples/fleet/independent.json) adds six files named `<seed>-<policy>.csv.gz`. They replace the shared step counter with three per-robot counters. Across both archives, 46,526 triples include nine stationary tails. The player keeps 46,076 through completion. Use `--policy stress` and pass `stress` as the fourth runner argument to reproduce the disturbances. The workflow input `independent` runs both policies, while `barrier` runs the original control.

In the original comparison each layout was run once per policy using the same simulator package versions. Jobs are timed holds without manipulation. Interpolation models motion between samples and cannot certify the full dynamics, noisy localization or real hardware. Elapsed times are simulated time from the first synchronized pose to the last return. They exclude startup and the parked tail. The experiments do not establish an optimal joint schedule.
