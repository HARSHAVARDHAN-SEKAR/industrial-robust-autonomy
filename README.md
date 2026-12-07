# Industrial Robust Localization, Mapping & Coverage Autonomy for Service Robots

**ROS 2 · C++17 · GTSAM · Isaac Sim, Gazebo & CARLA**

A ROS 2 autonomy stack for coverage robots that keeps working when perception
degrades. One reusable core, two deployed profiles: an **indoor cleaning
robot** (warehouse floor scrubbing) and an **outdoor agricultural robot**
(crop-row weeding). The research contribution is a **Reliability-Aware
Localization Supervisor** that turns SLAM quality into a scalar health score
and feeds it directly into the speed limit, the mission state machine, and the
safety gate.

[![CI](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E.svg)](https://docs.ros.org/en/humble/)

---

## The problem this solves

Most SLAM demos report trajectory error on a clean dataset. Real cleaning and
agricultural robots fail for operational reasons: the LiDAR is blinded by a
crowd, someone moves a pallet overnight and the map is wrong, GNSS drops under
a tree line, the wheels slip in mud, or somebody picks the robot up and puts it
down somewhere else.

The usual failure mode is not that localization gets *slightly* worse. It is
that the robot **keeps driving at full speed on a belief it should no longer
trust**, and then needs a human.

This project treats localization quality as a **first-class control input**:

```
sensor quality signals  ->  health score [0,1]  ->  state  ->  behaviour
     lidar / imu / gnss           fused          EXCELLENT   full speed
     slip / covariance          + veto           HEALTHY     0.85x
     map / loop closure       + hysteresis       DEGRADED    proportional slow-down
                                                 CRITICAL    stop + relocalize
                                                 LOST        safe stop + ask for help
```

---

## Architecture

```
     ┌─────────────── SIMULATOR (interchangeable) ────────────────┐
     │ ira_sim (built-in) │ Gazebo │ Isaac Sim │ CARLA           │
     └─────────┬──────────┴────┬───┴─────┬─────┴───────┬─────────┘
                     │  /scan /imu /odom /gnss /map_prior │
                     └───────────────┬────────────────────┘
                                     │              ▲ /cmd_vel
        ┌────────────────────────────┴──────────────┴──────────────┐
        │                                                          │
┌───────▼─────────┐  /map        ┌──────────────────┐              │
│  ira_mapping    ├─────────────►│ ira_localization │              │
│ lifelong_map    │ /map_consist.│ localization     │              │
│ static/dynamic  │◄─────────────┤  EKF + scan match│              │
│ person removal  │/localiz/pose │  + GNSS + slip   │              │
└─────────────────┘              └───┬──────────┬───┘              │
                                     │          │ /localization/   │
                   ┌─────────────────▼───┐      │        signals   │
                   │     ira_slam        │      │                  │
                   │  pose_graph_node    │ ┌────▼─────────────┐    │
                   │  GTSAM iSAM2, or    │ │ localization_    │    │
                   │  built-in optimiser │ │ health_node      │ ★  │
                   │  loop closures      │ └────────┬─────────┘    │
                   └──────────┬──────────┘          │              │
                   /slam/loop_quality ──────────────┤              │
                                        /localization/health       │
        ┌────────────────────────────────────┼──────────────────┐  │
┌───────▼────────┐   /plan          ┌────────▼───────┐          │  │
│  ira_mission   ├─────────────────►│  ira_planning  │          │  │
│ mission_manager│◄─────────────────┤ local_planner  ├───────┐  │  │
│  coverage FSM  │ goal_reached /   │  pure pursuit  │       │  │  │
│  dock / resume │ blocked          │  + DWA rollout │  /cmd_vel_nav│
│  lane recovery │                  └────────────────┘       │  │  │
└────────────────┘                  ┌────────────────┐       │  │  │
                                    │ safety_monitor │◄──────┘  │  │
                                    │  hard stop     ├──────────┼──┘
                                    └────────────────┘ /cmd_vel │
```

★ = the research contribution.

**Only `safety_monitor` publishes `/cmd_vel`.** Everything upstream publishes
`/cmd_vel_nav`. That single rule means no planner bug can drive the robot into
a wall, and the localization LOST state is enforced independently of whatever
the planner believes.

### Packages

| Package | Language | What it does |
|---|---|---|
| `ira_core` | C++17 header-only | All algorithms. Zero ROS dependency, 44 unit tests. |
| `ira_interfaces` | IDL | 5 messages, 3 services. |
| `ira_sim` | C++ | Headless 2D world, sensors, moving people, 11 injectable faults. |
| `ira_localization` | C++ | EKF + scan matching + GNSS + **health supervisor**. |
| `ira_slam` | C++ | **Pose graph: GTSAM iSAM2, or built-in optimiser.** |
| `ira_mapping` | C++ | Lifelong static/dynamic map, person rejection. |
| `ira_planning` | C++ | Pure pursuit + obstacle avoidance, crop-row perception. |
| `ira_mission` | C++ | Coverage FSM, docking, recovery, safety gate. |
| `ira_description` | URDF/xacro | Both robots. |
| `ira_gazebo` | SDF/launch | Warehouse and crop-field worlds, gz bridge. |
| `ira_isaac` | USD/Python | **Isaac Sim: SDF→USD converter, app script, bridge.** |
| `ira_carla` | Python/launch | CARLA bridge and timed weather scenarios. |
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

GTSAM is compiled from source in this image, so the first build is slow
(roughly 15–30 minutes). For a fast image without GTSAM, Gazebo or the CARLA
client — the stack still builds and runs — use:

```bash
./run.sh --slim
```

### 2. Exec into the container

The repository is mounted at `/ws`, so everything you build stays in your
working copy.

```bash
docker run --rm -it \
  --name ira_dev \
  --network host --ipc host \
  -v "$PWD":/ws -w /ws \
  industrial-robust-autonomy:latest bash
```

> Shortcut for both steps: `./run.sh` (`--gui` to forward X11 for RViz and the
> Gazebo GUI; `--exec` to open a second shell in the running container).

The banner on entry reports which optional back ends this container actually
has — GTSAM, Gazebo, CARLA client — rather than what the docs hope it has.

### 3. Build the workspace — inside the container

The image installs dependencies only; you build it yourself.

```bash
colcon build --symlink-install
```

Watch for this line, which tells you which SLAM back end you got:

```
ira_slam: GTSAM 4.2.2 found -- building with the iSAM2 back end
```

### 4. Source the overlay

```bash
source install/setup.bash
```

### 5. Launch

```bash
# Built-in simulator (no GPU needed)
ros2 launch ira_bringup cleaning_demo.launch.py
ros2 launch ira_bringup agriculture_demo.launch.py

# Gazebo
ros2 launch ira_gazebo gazebo.launch.py profile:=cleaning
ros2 launch ira_gazebo gazebo.launch.py profile:=agriculture

# Isaac Sim -- two terminals, because Isaac runs under its own Python
#   terminal 1 (on the host, needs an RTX GPU):
#     ~/isaacsim/python.sh src/ira_isaac/scripts/isaac_sim_app.py --profile cleaning
#   terminal 2:
ros2 launch ira_isaac isaac.launch.py profile:=cleaning

# CARLA (server must be running on the host)
ros2 launch ira_carla carla.launch.py weather:=storm_rolls_in

# With RViz
ros2 launch ira_bringup cleaning_demo.launch.py rviz:=true

# Ablated baseline, for comparison
ros2 launch ira_bringup cleaning_demo.launch.py mode:=baseline
```

Open a second shell into the same container (`./run.sh --exec`, then
`source install/setup.bash`) to inject faults while a mission runs.

### Run the unit tests

```bash
colcon test --packages-select ira_core
colcon test-result --verbose
```

**44 tests across 15 suites** covering the grid map, likelihood field, EKF,
slip detector, scan matcher, global relocalization, health supervisor,
coverage planner, controller, lifelong map, crop-row detector, headland turns,
**pose-graph optimiser and keyframe selection**.

---

## Breaking it on purpose

Every fault is injected live through a service.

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
ros2 topic echo /slam/loop_closures      # pose-graph closures accepted
ros2 topic echo /safety/reason           # why the safety gate intervened
```

### Expected behaviour

| Fault | Baseline | This system |
|---|---|---|
| LiDAR dropout | drifts on odometry, keeps full speed, ends up lost | health collapses in ~1 s, robot slows then stops, resumes when LiDAR returns |
| Kidnapped robot | tracks a pose that no longer exists | match score floors, global relocalization recovers the pose, mission resumes at the same coverage index |
| Wheel slip | odometry over-reports distance, coverage map corrupted | gyro/wheel disagreement inflates process noise, speed drops, covariance stays honest |
| GNSS outage | position jumps when the fix returns | GNSS de-weighted, LiDAR row-following carries the robot, the returning fix is re-integrated gradually |
| Crowd | replans forever or freezes | people are classified and never written into the map; the robot waits, then continues |
| Moved furniture | map mismatch degrades localization silently | lifelong layer demotes stale cells, promotes persistent new ones |
| Blocked lane | mission stalls, needs a human | lane is skipped, recorded, and retried at the end of the pass |
| Second pass over the same floor | drift accumulates unboundedly | pose graph closes the loop and corrects the whole trajectory |

Fault injection is implemented by the built-in simulator. See
[docs/simulators.md](docs/simulators.md) for what each simulator can and
cannot do.

---

## Benchmark

The whole ablation is one launch argument, because `mode` fans out to every
adaptive feature (`use_health`, `use_recovery`, `use_slip_adaptation`,
`auto_relocalize`, `enforce_health`, `use_loop_closure`):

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
`..._timeseries.csv` (per-sample trajectory, health, coverage, loop closures
and weather), and `results/comparison.md` is regenerated from all of them.

### Metrics reported

| Metric | Meaning |
|---|---|
| `ate_rmse_m`, `ate_p95_m`, `ate_max_m` | absolute trajectory error vs. ground truth |
| `final_coverage_percent` | fraction of reachable floor actually covered |
| `overlap_percent` | wasted re-cleaning |
| `interventions` | times a human would have been needed — **the deployment metric** |
| `recoveries` | failures the robot handled by itself |
| `relocalizations` | successful global recoveries |
| `loop_closures` | pose-graph closures accepted |
| `seconds_degraded` | time spent knowingly operating at reduced confidence |
| `weather_seconds` | time in each weather state (CARLA runs) |
| `collisions` | contacts with the world |

`interventions` and `collisions` are the numbers that decide whether a cleaning
robot is deployable. ATE is reported because reviewers expect it, not because
it is what fails in the field.

---

## The localization health supervisor

`src/ira_core/include/ira_core/localization_health.hpp`

Six normalised sub-scores are fused with configurable weights, then three
things are done that a plain weighted average would get wrong:

1. **Veto term.** `score = min(score, 0.35 + 0.65 * min(s_lidar, s_covariance))`.
   Without this, healthy odometry and a healthy IMU average away a completely
   dead LiDAR. A single catastrophic modality has to be able to dominate.

2. **Asymmetric filtering.** Degradation is applied with a time constant 0.35x
   the recovery one. The robot should stop early and resume late, never the
   reverse.

3. **Staleness decay.** Going N seconds with no accepted correction pulls the
   score down on its own, regardless of what the instantaneous signals say.

Plus hysteresis on the state thresholds so the mission does not chatter.

Weights are profile-specific. Indoors the LiDAR carries 0.32 and GNSS 0.0;
outdoors the LiDAR drops to 0.22 and GNSS rises to 0.26, because a crop row is
a far weaker geometric constraint than a warehouse wall.

With `ira_slam` running, the supervisor's `loop_closure_quality` input is a
**real** loop-closure score from the pose graph rather than an approximation
from the latest scan match — and it decays with time since the last accepted
closure, because a stale closure is weak evidence that the map is still
consistent.

See [docs/health_supervisor.md](docs/health_supervisor.md).

---

## Pose-graph SLAM

`ira_slam` runs **GTSAM iSAM2** when GTSAM is found at configure time, and a
built-in sparse Gauss-Newton optimiser (`ira_core/pose_graph.hpp`) when it is
not. Same factor types, same Huber robust kernel on loop closures, one
interface. `find_package(GTSAM QUIET)` means **the build never fails for want
of GTSAM**, and CI tests both paths.

Measured on a 40-step square loop with 1 cm per-step noise:

| Scenario | Closures | Mean error | Endpoint error |
|---|---|---|---|
| One lap, 41 nodes | 1 | 0.207 → 0.214 m | **0.507 → 0.0003 m** |
| Two laps, 81 nodes | 9 | **0.482 → 0.024 m** | 0.618 → 0.005 m |

A single closure pins the revisited pose but has only one constraint to
redistribute error around the loop, so the mean barely moves. Two laps — a
robot covering the same floor twice — is the realistic case, and there the mean
error drops 20×.

See [docs/pose_graph.md](docs/pose_graph.md).

---

## Robots

Both defined as xacro, both published by `robot_state_publisher`, and both
reused unchanged by the Gazebo variants (which add sensor and drive plugins,
never a second copy of the kinematics).

**`cleaning_robot.urdf.xacro`** — differential drive, 0.72 × 0.56 m, 2D safety
LiDAR, IMU, forward depth camera, and a cleaning head whose width *is* the
coverage planner's `tool_width` (kept numerically in sync on purpose).

**`ag_robot.urdf.xacro`** — four-wheel, 0.95 m track to straddle a crop row,
0.24 m wheels for ground clearance, RTK-GNSS antenna on a mast, rear implement
bar.

```bash
ros2 run xacro xacro src/ira_description/urdf/ag_robot.urdf.xacro
```

---

## Simulator independence

| | built-in | Gazebo | Isaac Sim | CARLA |
|---|---|---|---|---|
| Runs in CI, no GPU | **yes** | no | no | no |
| Exact fault injection | **11 faults** | no | odom + slip | no |
| 3D geometry and contact | no | **yes** | **yes, GPU** | yes |
| Photoreal sensing | no | no | **yes** | yes |
| Weather and lighting | no | static | ray-traced | **yes** |

Every autonomy node consumes the same topics regardless of source, so changing
simulator is a launch argument (`sim:=builtin|gazebo|isaac|carla|none`), not a
code change.

The scene geometry has one source of truth: the SDF worlds. Gazebo loads them
directly, `sdf_to_usd.py` converts them into USD stages for Isaac Sim, and
`world_to_map.py` rasterises the same files into the occupancy prior. Three
consumers, one geometry fix. Full contract and caveats:
[docs/simulators.md](docs/simulators.md).

---

## Repository layout

```
industrial-robust-autonomy/
├── src/
│   ├── ira_core/           # header-only algorithms + 44 unit tests
│   ├── ira_interfaces/     # msg/srv definitions
│   ├── ira_sim/            # headless simulator + fault injection
│   ├── ira_localization/   # EKF, scan matching, health supervisor
│   ├── ira_slam/           # pose graph: GTSAM iSAM2 or built-in
│   ├── ira_mapping/        # lifelong static/dynamic mapping
│   ├── ira_planning/       # local planner, crop-row perception
│   ├── ira_mission/        # coverage FSM, safety monitor
│   ├── ira_description/    # URDF/xacro + RViz config
│   ├── ira_gazebo/         # SDF worlds, gz plugins, ros_gz bridge
│   ├── ira_isaac/          # USD stages, Isaac app script, ROS-side bridge
│   ├── ira_carla/          # CARLA bridge + weather scenarios
│   ├── ira_bringup/        # launch files + tuned parameters
│   └── ira_benchmark/      # metrics, scenarios, comparison report
├── docker/                 # Dockerfile, entrypoint, compose
├── docs/                   # architecture, supervisor, pose graph, faults, simulators
├── results/                # benchmark output (gitignored)
├── .github/workflows/ci.yml
└── run.sh
```

## Documentation

- [docs/architecture.md](docs/architecture.md) — node-by-node data flow and design decisions
- [docs/health_supervisor.md](docs/health_supervisor.md) — the research contribution in detail
- [docs/pose_graph.md](docs/pose_graph.md) — GTSAM iSAM2, the fallback optimiser, loop closure
- [docs/faults.md](docs/faults.md) — every fault, its magnitude, and the expected response
- [docs/simulators.md](docs/simulators.md) — the simulator contract, Gazebo, Isaac Sim and CARLA

## Status

What has been verified, and how:

| Area | Evidence |
|---|---|
| `ira_core` algorithms | 44/44 unit tests pass; every header self-contained under `-Werror` |
| Pose graph | loop closure measured: 0.507 → 0.0003 m endpoint, 20x mean-error cut over two laps |
| Robot descriptions | all four expand through xacro, kinematic trees and sensor frames validated |
| Gazebo worlds | both parse; rasterised to occupancy grids and inspected visually |
| USD stages | opened with `usd-core`; geometry round-trips against the SDF to 2 cm, physics APIs and Z-up/metre units confirmed |
| Isaac app | `--self-check` passes on both profiles: stage, URDF, joint names, graph plan |
| Odometry error model | drift accumulates with distance; slip over-reports by `1/(1-slip)` |
| GNSS projection | round-trips to 1e-6 m |
| CARLA reduction | point-cloud to scan unit-tested (height band, nearest return, bearings, range gate) |
| Whole workspace | static audit: every launch reference, package dependency, interface field and YAML parameter resolves |

Not yet verified, stated plainly:

- **The ROS nodes have not been compiled against a real ROS 2 installation.**
  ROS 2 is not installable in the environment this was written in. Expect a
  small number of `colcon build` fixes on first run; CI is configured to catch
  them.
- **The Isaac Sim OmniGraph wiring has not been run against a live Isaac
  install.** Isaac renamed its extensions and node types in 4.5; every
  renamed identifier is collected in one `NODE_TYPES` table so adapting is a
  table edit. Expect to touch it on first run.
- Gazebo and CARLA runtime behaviour is likewise untested; neither can be
  installed here.

## Demo videos

| Demo | Link |
|---|---|
| Profile A — cleaning coverage with a kidnapped-robot recovery | _add link_ |
| Profile B — crop-row following through a GNSS outage | _add link_ |
| Failure gauntlet — compound scenario, baseline vs adaptive | _add link_ |

## License

Apache-2.0 — see [LICENSE](LICENSE).

**Harshavardhan Sekar** · [github.com/HARSHAVARDHAN-SEKAR](https://github.com/HARSHAVARDHAN-SEKAR)
