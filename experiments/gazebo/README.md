# Three robots in one Gazebo world

[Offline player](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/fleet-player.zip) · [Published data](../../examples/fleet) · [Metrics](../../docs/fleet.csv) · [Recorded workflow](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52714777138)

Each of the three layouts defeated departure delays on fixed paths. The [replanner](../../task_allocation/replan.py) keeps the original job owners and order. The simulator then drives three differential-drive models in one shared world per layout. All three must finish their service holds and return home.

## Inspect the recordings

From the repository root, using Python 3.10+ and its standard library, run

```sh
python -m experiments.gazebo.replay
python -m tools.fleet_player --html fleet.html
python -m tools.fleet_figure --svg fleet.svg
```

Open `fleet.html` locally. The player starts at the closest sampled pass. Select a job to jump to its service start or use the slider to step through the 50 Hz samples. The player and [figure](../../docs/fleet.svg) stop at fleet completion. The audit includes an additional stationary second on each drive.

For layout 83, R2 waits at cell (24,20) from 34.82 to 39.00 s and (24,17) from 43.44 to 62.52 s. These two holds span 16 planning ticks but last **23.26 simulated seconds**. Job D starts at 69.44 s. R2 returns at 97.06 s, well before R3 at 126.18 s.

### Include wall clearance

Without the fine map the wall column stays empty. To reproduce the complete [CSV](../../docs/fleet.csv), use the pinned source checkout from [CI](../../.github/workflows/checks.yml).

```sh
git clone https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot.git turtle
git -C turtle checkout --detach 5c00d19e09c9844cb2c625e2f83e8e71daf3c611
python -m experiments.gazebo.replay --map turtle/maps/my_map_trinary.yaml
```

The [scene builder](scene.py) verifies the source map and uses the 5 cm pixels of the PGM. Occupied and unknown runs form 170 rectangular boxes plus four map boundaries. The 20 cm planning grid already includes a clearance allowance, so using those tiles as physical walls would count that allowance twice. The image's upper left is the simulation origin. Cell (x,y) maps to ((x + 0.5) × 0.2, −(y + 0.5) × 0.2) metres.

## Run a new trial

The [manual workflow](../../.github/workflows/fleet.yml) runs layouts 11, 63 and 83 in separate ROS 2 Humble containers. To run a single layout from the repository root on Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic, `ros-humble-gazebo-ros-pkgs` and `ros-humble-rmw-cyclonedds-cpp` installed, use the map checkout above and a new output directory.

```sh
source /opt/ros/humble/setup.bash
bash experiments/gazebo/run.sh 83 turtle/maps/my_map_trinary.yaml trial-83
python3 -m experiments.gazebo.replay --seed 83 --trace trial-83/poses.csv --map turtle/maps/my_map_trinary.yaml
```

[The runner](run.sh) starts a local Gazebo server with a dedicated ROS domain, local-only discovery and unique per-trial topics. The model uses a 0.15 m body radius, 0.16 m wheel separation and 0.033 m wheel radius. Each robot publishes world odometry on its own topic. The [driver](trial.py) groups by identical integer nanosecond stamps before sending any commands. A new run can differ with message scheduling and physics timing. Its results should be audited on their own.

## What passes the checks?

- **Plan.** The planner reserves the full segment of each move at 40 cm center separation. Service is a stationary action. A finished robot continues to reserve its base.
- **Control.** Each [barrier](control.py) lasts at least one simulated second. Every moving robot must be within 1 cm of its target, and all three must command zero for at least 120 ms before the next step. A hold allows 2 cm drift. The driver stops below 36 cm sampled center distance, on a synchronized gap over 100 ms, or if a step lasts over 10 s.
- **Replay.** The [audit](replay.py) regenerates the plan and commands from the recorded poses, checks every tick and verifies all seven service windows. It compares both velocity components to within 1e−9, rejects position discontinuities and requires centers within 2.5 cm of their reserved segments. The return error is measured after the last stationary second.
- **Spacing.** For each pair, linearly interpolate the relative position between adjacent frames and minimize its squared norm on that interval. Subtract 30 cm from the minimum center distance for body clearance. Require at least 5 cm. For walls, [compute the minimum distance](clearance.py) between each segment and the original boxes, subtract one radius and require a positive gap.

## Data and limits

Each `examples/fleet/<seed>.csv.gz` is the losslessly compressed `poses.csv` of its corresponding workflow artifact. [Source metadata](../../examples/fleet/source.json) lists the source commit, map revision, simulator packages and SHA-256 digests of the **uncompressed** files. Each row contains the simulation stamp, count of completed steps and three sets of x, y, yaw, commanded linear velocity and commanded angular velocity. Units are metres, radians and seconds, with timestamps in nanoseconds. The archived files contain 17,171 complete triples with no gaps over 20 ms. The player uses all 17,021 triples through completion.

Each layout was run once. Controller feedback uses simulator world poses. Jobs are timed holds without manipulation. Interpolation models motion between samples and cannot certify the full dynamics, noisy localization or real hardware. The elapsed times are simulated time from the first synchronized pose to the last barrier. They exclude startup and the parked tail. The experiments do not establish an optimal joint schedule.
