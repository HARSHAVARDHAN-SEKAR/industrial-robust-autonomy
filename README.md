# Industrial Robust SLAM & Coverage Autonomy Platform

**A ROS 2 autonomy stack for coverage robots that keeps working when perception degrades.**

One reusable core, two deployed profiles: an **indoor cleaning robot** (warehouse floor
scrubbing) and an **outdoor agricultural robot** (crop-row weeding). The research
contribution is a **Reliability-Aware Localization Supervisor** that turns SLAM quality
into a scalar health score and feeds it directly into the speed limit, the mission state
machine, and the safety gate.

[![CI](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E.svg)](https://docs.ros.org/en/humble/)

---

## The problem this solves

Most SLAM demos report trajectory error on a clean dataset. Real cleaning and
agricultural robots fail for operational reasons: the LiDAR is blinded by a
crowd, someone moves a pallet overnight and the map is wrong, GNSS drops under a
tree line, the wheels slip in mud, or somebody picks the robot up and puts it
down somewhere else.

The usual failure mode is not that localization gets *slightly* worse. It is that
the robot **keeps driving at full speed on a belief it should no longer trust**,
and then needs a human.

This project treats localization quality as a **first-class control input**:

```
sensor quality signals  ->  health score [0,1]  ->  state  ->  behaviour
     lidar / imu / gnss           fused          EXCELLENT   full speed
     slip / covariance          + veto           HEALTHY     0.85x
     map consistency          + hysteresis       DEGRADED    proportional slow-down
                                                 CRITICAL    stop + relocalize
                                                 LOST        safe stop + ask for help
```

---

## Architecture

```
                        ┌──────────────────────────────┐
   /scan /imu /odom     │        ira_sim               │  ← swappable: Gazebo /
   /gnss/odom  ◄────────┤   world_sim_node             │    CARLA drop in here
   /map_prior           │   + /sim/inject_fault        │    (docs/simulators.md)
                        └──────────────┬───────────────┘
                                       │ /cmd_vel
        ┌──────────────────────────────┴───────────────────────────────┐
        │                                                              │
┌───────▼─────────┐   /map        ┌──────────────────┐                 │
│  ira_mapping    ├──────────────►│ ira_localization │                 │
│ lifelong_map    │  /map_consis. │ localization     │                 │
│  static/dynamic │◄──────────────┤   EKF + scan match│                │
│  person removal │ /localiz/pose │   + GNSS + slip   │                │
└─────────────────┘               └────────┬─────────┘                 │
                                           │ /localization/signals     │
                                  ┌────────▼──────────┐                │
                                  │ localization_     │  ★ RESEARCH    │
                                  │ health_node       │    CONTRIBUTION│
                                  └────────┬──────────┘                │
                                /localization/health                   │
        ┌──────────────────────────────────┼───────────────────────┐   │
┌───────▼────────┐   /plan          ┌──────▼─────────┐             │   │
│  ira_mission   ├─────────────────►│  ira_planning  │             │   │
│ mission_manager│◄─────────────────┤ local_planner  ├──────────┐  │   │
│  coverage FSM  │  goal_reached /  │  pure pursuit  │          │  │   │
│  dock / resume │  blocked         │  + DWA rollout │   /cmd_vel_nav  │
│  lane recovery │                  └────────────────┘          │  │   │
└────────────────┘                  ┌────────────────┐          │  │   │
                                    │ safety_monitor │◄─────────┘  │   │
                                    │  hard stop     ├─────────────┼───┘
                                    └────────────────┘   /cmd_vel  │
```

**Only `safety_monitor` publishes `/cmd_vel`.** Everything upstream publishes
`/cmd_vel_nav`. That single rule means no planner bug can drive the robot into a
wall, and the localization LOST state is enforced independently of whatever the
planner believes.

### Packages

| Package | Language | What it does |
|---|---|---|
| `ira_core` | C++17 header-only | All algorithms. Zero ROS dependency, unit tested standalone. |
| `ira_interfaces` | IDL | 5 messages, 3 services. |
| `ira_sim` | C++ | Headless 2D world, sensors, moving people, fault injection. |
| `ira_localization` | C++ | EKF + scan matching + GNSS + **health supervisor**. |
| `ira_mapping` | C++ | Lifelong static/dynamic map, person rejection. |
| `ira_planning` | C++ | Pure pursuit + obstacle avoidance, crop-row perception. |
| `ira_mission` | C++ | Coverage FSM, docking, recovery, safety gate. |
| `ira_description` | URDF/xacro | Both robots. |
| `ira_bringup` | launch/YAML | Demos, tuned params, the `mode` ablation switch. |
| `ira_benchmark` | Python | Metrics, fault scenarios, comparison report. |

Roughly 70% C++ (everything real-time) and 30% Python (everything offline).

---

## Quick start

### 1. Build the Docker image

```bash
git clone https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy.git
cd industrial-robust-autonomy

docker build -t industrial-robust-autonomy:latest -f docker/Dockerfile .
```

### 2. Exec into the container

The repository is mounted at `/ws`, so everything you build stays in your working copy.

```bash
docker run --rm -it \
  --name ira_dev \
  --network host --ipc host \
  -v "$PWD":/ws -w /ws \
  industrial-robust-autonomy:latest bash
```

> Shortcut for both steps: `./run.sh` (add `--gui` to forward X11 for RViz).

### 3. Build the workspace — inside the container

The image installs dependencies only; you build it yourself.

```bash
colcon build --symlink-install
```

### 4. Source the overlay

```bash
source install/setup.bash
```

### 5. Launch

```bash
# Profile A -- indoor cleaning robot
ros2 launch ira_bringup cleaning_demo.launch.py

# Profile B -- outdoor agricultural robot
ros2 launch ira_bringup agriculture_demo.launch.py

# With RViz (needs ./run.sh --gui or an X server)
ros2 launch ira_bringup cleaning_demo.launch.py rviz:=true

# Ablated baseline for comparison
ros2 launch ira_bringup cleaning_demo.launch.py mode:=baseline
```

The robot plans a boustrophedon coverage path, starts cleaning, and prints mission
state transitions. Leave it running and open a second shell into the same container
(`docker exec -it ira_dev bash`, then `source install/setup.bash`) to inject faults.

### Run the unit tests

```bash
colcon test --packages-select ira_core
colcon test-result --verbose
```

34 tests across 13 suites covering the grid map, likelihood field, EKF, slip
detector, scan matcher, global relocalization, health supervisor, coverage
planner, controller, lifelong map, crop-row detector and headland turns.

---

## Breaking it on purpose

This is the part worth watching. Every fault is injected live through a service.

```bash
# Blind the LiDAR completely
ros2 run ira_benchmark fault_injector lidar_dropout on
ros2 run ira_benchmark fault_injector lidar_dropout off

# Kidnapped robot: teleport the base, leave odometry untouched
ros2 run ira_benchmark fault_injector teleport --x 9.0 --y 11.5 --theta 1.2

# Wheels spin, robot does not move (mud / wet floor)
ros2 run ira_benchmark fault_injector wheel_slip on 0.7

# GNSS outage under a tree line (agriculture profile)
ros2 run ira_benchmark fault_injector gnss_dropout on

# 18 people surround the robot
ros2 run ira_benchmark fault_injector crowd on 18

# Someone moved the pallets since the map was made
ros2 run ira_benchmark fault_injector move_furniture on

# Park a tractor in the lane the robot is about to enter
ros2 run ira_benchmark fault_injector block_lane on 3.0
```

Or play a scripted, reproducible sequence:

```bash
ros2 run ira_benchmark fault_injector --scenario kidnapped
ros2 run ira_benchmark fault_injector --scenario compound
```

Watch what happens:

```bash
ros2 topic echo /localization/health     # score, state, speed_scale, reason
ros2 topic echo /mission/status          # coverage %, interventions, recoveries
ros2 topic echo /safety/reason           # why the safety gate intervened
```

### Expected behaviour

| Fault | Baseline | This system |
|---|---|---|
| LiDAR dropout | drifts on odometry, keeps full speed, ends up lost | health collapses in ~1 s, robot slows then stops, resumes when LiDAR returns |
| Kidnapped robot | tracks a pose that no longer exists | match score floors, global relocalization recovers the pose, mission resumes at the same coverage index |
| Wheel slip | odometry over-reports distance, coverage map corrupted | gyro/wheel disagreement inflates process noise, speed drops, covariance stays honest |
| GNSS outage | position jumps when the fix returns | GNSS is de-weighted, LiDAR row-following carries the robot, the returning fix is re-integrated gradually |
| Crowd | replans forever or freezes | people are classified and never written into the map; the robot waits, then continues |
| Moved furniture | map mismatch degrades localization silently | lifelong layer demotes stale cells, promotes persistent new ones |
| Blocked lane | mission stalls, needs a human | lane is skipped, recorded, and retried at the end of the pass |

---

## Benchmark

The whole ablation is one launch argument, because `mode` fans out to every
adaptive feature (`use_health`, `use_recovery`, `use_slip_adaptation`,
`auto_relocalize`, `enforce_health`):

```bash
# Full matrix: every scenario x {baseline, adaptive}, then the report
src/ira_benchmark/scenarios/run_benchmark.sh cleaning
src/ira_benchmark/scenarios/run_benchmark.sh agriculture

# One scenario, longer, repeated 3x
DURATION=300 REPEATS=3 src/ira_benchmark/scenarios/run_benchmark.sh cleaning kidnapped

# Rebuild the comparison table from whatever runs exist
ros2 run ira_benchmark compare_runs --results-dir results
```

Each run writes `results/<scenario>_<mode>_<timestamp>.json` (summary) and
`..._timeseries.csv` (per-sample trajectory, health and coverage), and
`results/comparison.md` is regenerated from all of them.

### Metrics reported

| Metric | Meaning |
|---|---|
| `ate_rmse_m`, `ate_p95_m`, `ate_max_m` | absolute trajectory error vs. ground truth |
| `final_coverage_percent` | fraction of reachable floor actually covered |
| `overlap_percent` | wasted re-cleaning |
| `interventions` | times a human would have been needed — **the deployment metric** |
| `recoveries` | failures the robot handled by itself |
| `relocalizations` | successful global recoveries |
| `seconds_degraded` | time spent knowingly operating at reduced confidence |
| `collisions` | contacts with the world |

`interventions` and `collisions` are the numbers that decide whether a cleaning
robot is deployable. ATE is reported because reviewers expect it, not because it
is what fails in the field.

---

## The localization health supervisor

`src/ira_core/include/ira_core/localization_health.hpp`

Six normalised sub-scores are fused with configurable weights, then three things
are done that a plain weighted average would get wrong:

1. **Veto term.** `score = min(score, 0.35 + 0.65 * min(s_lidar, s_covariance))`.
   Without this, healthy odometry and a healthy IMU average away a completely
   dead LiDAR. A single catastrophic modality has to be able to dominate.

2. **Asymmetric filtering.** Degradation is applied with a time constant 0.35x
   the recovery one. The robot should stop early and resume late, never the
   reverse.

3. **Staleness decay.** Going N seconds with no accepted correction pulls the
   score down on its own, regardless of what the instantaneous signals say.

Plus hysteresis on the state thresholds so the mission does not chatter between
`DEGRADED` and `HEALTHY` at the boundary.

Weights are profile-specific and live in
`src/ira_bringup/config/{cleaning,agriculture}.yaml`. Indoors the LiDAR carries
0.32 and GNSS 0.0; outdoors the LiDAR drops to 0.22 and GNSS rises to 0.26,
because a crop row is a far weaker geometric constraint than a warehouse wall.

See [docs/health_supervisor.md](docs/health_supervisor.md).

---

## Robots

Both defined as xacro, both published by `robot_state_publisher`.

**`cleaning_robot.urdf.xacro`** — differential drive, 0.72 x 0.56 m, 2D safety
LiDAR, IMU, forward depth camera, and a cleaning head whose width *is* the
coverage planner's `tool_width` (kept numerically in sync on purpose).

**`ag_robot.urdf.xacro`** — four-wheel, 0.95 m track to straddle a crop row,
0.24 m wheels for ground clearance, RTK-GNSS antenna on a mast, rear implement bar.

```bash
# Inspect either one
ros2 run xacro xacro src/ira_description/urdf/ag_robot.urdf.xacro
```

---

## Simulator independence

`ira_sim` is a headless 2D simulator, written so the entire stack runs and
CI-tests in one container with no GPU. It presents exactly the ROS graph a
photorealistic simulator would (`/scan`, `/imu`, `/odom`, `/gnss/odom`,
`/cmd_vel`, TF), so **no autonomy package knows which simulator it is talking
to**. Swapping in Gazebo or CARLA is a launch-file change, not a code change.

Bridge notes for both: [docs/simulators.md](docs/simulators.md).

---

## Repository layout

```
industrial-robust-autonomy/
├── src/
│   ├── ira_core/           # header-only algorithms + 34 unit tests
│   ├── ira_interfaces/     # msg/srv definitions
│   ├── ira_sim/            # headless simulator + fault injection
│   ├── ira_localization/   # EKF, scan matching, health supervisor
│   ├── ira_mapping/        # lifelong static/dynamic mapping
│   ├── ira_planning/       # local planner, crop-row perception
│   ├── ira_mission/        # coverage FSM, safety monitor
│   ├── ira_description/    # URDF/xacro + RViz config
│   ├── ira_bringup/        # launch files + tuned parameters
│   └── ira_benchmark/      # metrics, scenarios, comparison report
├── docker/                 # Dockerfile, entrypoint, compose
├── docs/                   # architecture, faults, simulators, supervisor
├── results/                # benchmark output (gitignored)
├── .github/workflows/ci.yml
└── run.sh
```

## Documentation

- [docs/architecture.md](docs/architecture.md) — node-by-node data flow and design decisions
- [docs/health_supervisor.md](docs/health_supervisor.md) — the research contribution in detail
- [docs/faults.md](docs/faults.md) — every fault, its magnitude, and the expected response
- [docs/simulators.md](docs/simulators.md) — Gazebo and CARLA bridges

## Demo videos

| Demo | Link |
|---|---|
| Profile A — cleaning coverage with a kidnapped-robot recovery | _add link_ |
| Profile B — crop-row following through a GNSS outage | _add link_ |
| Failure gauntlet — the compound scenario, baseline vs adaptive | _add link_ |

## License

Apache-2.0 — see [LICENSE](LICENSE).

**Harshavardhan Sekar** · [github.com/HARSHAVARDHAN-SEKAR](https://github.com/HARSHAVARDHAN-SEKAR)
