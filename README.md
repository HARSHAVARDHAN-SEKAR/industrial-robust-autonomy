# CRIP — Cognitive Robot Intelligence Platform

[![CI](https://github.com/HARSHAVARDHAN-SEKAR/Cognitive-Robot-Intelligence-Platform/actions/workflows/ci.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/Cognitive-Robot-Intelligence-Platform/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-blue) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-blue)

A simulation-first mobile-robot autonomy research workspace integrating grounded natural-language mission execution, Nav2 navigation, semantic memory, perception, motion prediction, and a deterministic command safety layer. Developed and tested with ROS 2 Jazzy, Gazebo Harmonic and Docker on Linux. The campus demonstration is a simulated differential-drive robot, not a physical deployment.

## Demonstration

[**Watch the edited two-minute demonstration (MP4)**](docs/demo/CRIP_Final_Demonstration.mp4) · [Experimental figures](#experimental-figures) · [Validation evidence](docs/validation/README.md) · [Technical report (PDF)](docs/TECHNICAL_REPORT.pdf) · [Technical report (HTML)](docs/TECHNICAL_REPORT.html)

The demonstration shows the campus simulation, obstacle navigation, RViz and operator dashboard, a walking actor, shadow-mode risk estimates, automatic mission cancellation, and measured-result cards. It combines two recorded sessions; it is not a single uninterrupted experiment. Results cards refer to the earlier validation runs, not new measurements extracted from the video. The MP4 has no audio track.

![Gazebo industrial campus](docs/validation/campus_v1/gazebo.png)

![RViz sensor visualization](docs/validation/campus_v1/rviz.png)

## Motivation and scope

An autonomous mobile robot needs more than a path planner: it must convert mission intent into a grounded target, navigate with sensor feedback, supervise commands, handle interruptions, and report the real execution outcome. CRIP explores the integration of these responsibilities in a reproducible simulation workspace. The aim is to evaluate the architecture and identify failure modes before considering hardware deployment.

The project distinguishes **online mission execution**, **experimental simulator-ground-truth prediction**, and **offline sensor-derived tracking evaluation**. The language planner is deterministic in the validated demo; optional model adapters and learning modules are not claimed as validated learned autonomy.

## Development journey

| Stage | Implementation and evidence |
|---|---|
| 1 — Simulation foundation | Differential-drive robot, URDF/Xacro, Gazebo world, ROS-Gazebo bridges, LiDAR, camera, odometry and RViz |
| 2 — Reactive autonomy | Perception-to-brain pipeline with obstacle-triggered stop/turn behavior; separate from Nav2 mission mode |
| 3 — Semantic and mission layers | Typed tasks, label grounding, semantic entity storage, mock LLM/VLM and optional backend adapters |
| 4 — Navigation integration | Nav2 localization, planning, control and velocity smoothing; actual action result determines mission success |
| 5 — Research extensions | Memory, explanation, dashboard, RL, learning and fleet prototypes; not all independently runtime-validated |
| 6 — Integrated mission correction | Removed duplicate navigation dispatch; corrected mission outcome handling and arena geofence |
| 7 — Industrial campus | Added roads, buildings and crossing markers; generated matching static occupancy map |
| 8 — Dynamic actor | Spawned walking actor and implemented named, timestamped C++ world-pose publishing for evaluation |
| 9 — Forecast evaluation | Measured constant-velocity forecasts against observed future poses and a stationary baseline |
| 10 — Command supervision | Corrected E-stop and watchdog priority; tested command suppression, automatic cancellation and simulated stopping |
| 11 — Controlled experiments | Compared shadow and active predictive speed control and evaluated an unmapped collision-enabled crate |
| 12 — Independent LiDAR baseline | Offline background subtraction, clustering, temporal association and independent truth-based scoring |

See the [validation index](docs/validation/README.md) for the corresponding recorded evidence. Earlier milestones are development history, not a blanket claim that every optional extension is validated.

## Technology stack

| Layer | Technologies |
|---|---|
| Runtime and languages | ROS 2 Jazzy, Python, C++, Linux |
| Simulation | Gazebo Harmonic, URDF/Xacro, SDF, ROS-Gazebo bridge, RViz2 |
| Localization/navigation | AMCL, TF, NavFn, DWB, occupancy grid, costmaps, velocity smoother |
| Data and memory | PostgreSQL, SQLite fallback, NumPy, optional embedding adapters |
| Perception and forecasting | LaserScan processing, spatial clustering, temporal association, constant-velocity prediction; optional LLM/VLM and ONNX adapters |
| Operator tools | Local web dashboard, mission explanations, ROS CLI |
| Reproducibility | Docker Compose, MCAP rosbag2 recordings, CSV/JSON, matplotlib, pytest, GitHub Actions |

## Validated capabilities

- Industrial campus world and matching occupancy map; LiDAR, RGB camera, odometry and TF.
- Natural-language charging-station approach using the deterministic mock planning backend and seeded semantic landmark; real Nav2 action result determines mission success.
- NavFn global planner, DWB local controller, AMCL localization and velocity smoothing.
- Collision-enabled unmapped crate navigation; emergency-stop priority, automatic cancellation of the mission's active Nav2 goal and command watchdog.
- C++ Gazebo actor/robot ground-truth publisher; timestamp-aware constant-velocity forecasting; experimental predictive speed reduction with off/shadow/active modes.
- Offline stationary single-target LiDAR foreground tracking; ground truth used separately for scoring and stationary-frame verification.

## Architecture

```mermaid
flowchart TD
  M[Mission request] --> B[Grounded task planner / mock backend]
  W[Semantic world model] --> B
  B --> N[Nav2 NavigateToPose]
  S[LiDAR / odometry / TF] --> N
  N --> V[Velocity smoother]
  V -->|/cmd_vel_raw| G[Deterministic safety supervisor]
  S --> G
  E[E-stop / watchdog] --> G
  T[Experimental Gazebo pose predictor] -. optional reduction .-> G
  G -->|/cmd_vel| R[Gazebo differential-drive robot]
  G -->|E-stop state| B
  S --> P[Offline LiDAR tracking experiment]
  A[Gazebo ground truth] -. evaluation only .-> Q[Tracking metrics]
  P --> Q
```

The predictive governor is off by default. Active mode is a simulator-only experiment; it cannot increase the command allowed by the existing safety rules. The separately evaluated LiDAR tracker is not yet a live input to that governor.

### Robot, sensors and navigation

The campus is a 16 × 16 m bounded simulated environment. The robot uses differential drive, a 360-beam GPU LiDAR (configured 10 Hz, 0.12–12 m range), an RGB camera (configured 15 Hz, 640 × 480), simulated odometry and TF. Configured sensor rates are not measured throughput guarantees. The occupancy map uses 0.05 m cells over 320 × 320 pixels. The localization chain is `map → odom → base_footprint → base_link`; the world-frame ground-truth stream is separate from the operational TF chain.

NavFn computes the global path (Dijkstra configuration); DWB scores local trajectories against the costmap. AMCL localizes against the static map; local obstacle observations update the costmap. The configured nominal robot radius is 0.30 m and the linear speed limit is 0.26 m/s. An additional crate is spawned outside the static map during obstacle testing.

### Mission execution and safety

The `PlanMission` service receives a text mission. The mock planner produces typed tasks, resolves named targets through the world model, and sends a Nav2 action goal. The brain owns one mission execution at a time; the visualization goal topic is separate from the Nav2 goal input. The mission only reports successful navigation after the terminal action result confirms it.

The velocity chain is Nav2 controller/behaviors → `/cmd_vel_nav` → velocity smoother → `/cmd_vel_raw` → safety supervisor → `/cmd_vel` → Gazebo bridge. The safety rules prioritize E-stop and command timeout, then geofence, obstacle proximity, speed and rate constraints. The timeout is 0.5 simulation seconds in the validated configuration. E-stop also requests cancellation of the mission-owned Nav2 goal. The supervisor is not a certified hardware safety system.

### Motion prediction and independent tracking

The C++ Gazebo plugin publishes actor and robot world poses at nominal 10 Hz simulation time, with common sample timestamps. The experimental governor pairs poses, uses a roughly 0.5 s actor velocity history and estimates closest approach over a 1 s horizon. Its three modes are `off` (default), `shadow` (calculate and report but do not change output), and `active` (only reduce the permitted command). The straight-line estimate omits curvature and braking dynamics. Missing or stale inputs are reported and inhibit motion in active mode. This implementation did not improve separation in the tested pair.

A separate offline forecast experiment scores 0.5 s increments over 3 s. A separate LiDAR experiment learns an empty-scene background, extracts foreground scan returns, clusters spatially and associates a single target over time. Ground truth is used to verify stationarity and score estimates, not to supply target positions to the tracker. It is not a live input to the governor, a semantic person classifier or a moving-base tracker.

### ROS interfaces

| Interface | Role |
|---|---|
| `/scan`, `/camera/image_raw`, `/odom`, `/tf`, `/clock` | Simulated sensor, pose and time inputs |
| `/llm_brain/plan_mission` | `crip_interfaces/srv/PlanMission` mission request |
| `/brain/explanation` | Mission events and outcomes |
| `/brain/goal_pose` | Visualization target (not a Nav2 command) |
| `/plan`, `/local_plan` | Global and local planned paths |
| `/cmd_vel_nav`, `/cmd_vel_raw`, `/cmd_vel` | Navigation output, smoothed command and final supervised command |
| `/safety/estop`, `/safety/estop_state`, `/safety/audit` | Stop request, published state and rule audit |
| `/world_model/query_entities`, `/world_model/have_i_seen` | Semantic queries |
| `/vlm/analyze_scene` | Optional on-demand scene assessment |
| `/ground_truth/robot`, `/ground_truth/pedestrians` | Simulator-only evaluation poses |
| `/experiment/predictive_risk` | Shadow/active governor diagnostic JSON |

## Measured results (10 December 2026)

See [validation evidence and methods](docs/validation/README.md) for definitions, raw derived traces and limitations. Figures are generated from saved experiment files using `scripts/plot_validation.py`.

| Experiment | Recorded result |
|---|---|
| Campus charging approach | Successful, 39.31 s receipt-time interval; last in-mission AMCL estimate 0.204 m from goal |
| Unmapped collision-enabled crate | Successful, 42.47 s; 0.232 m sampled nominal clearance; 0/331 nominal overlaps |
| Emergency-stop hold | 0/1,320 nonzero final command samples over 83.96 s of sampled hold |
| Automatic cancellation | E-stop engagement log to Nav2 CANCELED result log: 48.71 ms |
| Isolated ROS watchdog | 3/3 trials passed; mean last-publication-to-zero-receipt observation 531.76 ms |
| Gazebo watchdog motion | 0.513 s approximate simulation-clock response; zero sampled settled drift |
| Constant-velocity forecast | 0.923 m ADE over 3 s versus stationary baseline 1.130 m; FDE 1.986 m versus 1.889 m |
| Predictive governor comparison | Both missions succeeded; minimum sampled center separation worsened from 0.175 m to 0.137 m (one matched-phase pair) |
| Stationary LiDAR tracking | 406/409 matched scans tracked within 0.5 m; centroid RMSE 0.198 m; 0/39 empty-scene false track outputs |
| Safety logic tests | 34/34 passed locally (before final release CI) |

These are sampled simulation observations, not safety certification, independent-trial statistics, physical braking latency or general person-detection accuracy. The predictive comparison is a negative safety-performance result, not an improvement claim.

## Experimental figures

The following six figures are generated from recorded experiment CSV/JSON files, not illustrative data. Each thumbnail links to the original PNG.

| Forecasting and predictive-control comparison | |
|---|---|
| [![Forecast error](docs/validation/figures/prediction_error.png)](docs/validation/figures/prediction_error.png) | [![Governor comparison](docs/validation/figures/predictive_comparison.png)](docs/validation/figures/predictive_comparison.png) |
| 3 s forecasting: CV ADE 0.923 m vs stationary 1.130 m (18.3% lower); CV FDE worse at 3 s. | One shadow/active pair: 153 moving-command reductions; sampled center separation worsened. |

| Obstacle clearance and command-loss response | |
|---|---|
| [![Obstacle clearance](docs/validation/figures/static_obstacle_clearance.png)](docs/validation/figures/static_obstacle_clearance.png) | [![Watchdog motion](docs/validation/figures/watchdog_motion.png)](docs/validation/figures/watchdog_motion.png) |
| 0.2319 m minimum nominal clearance and 0/331 sampled overlaps. | Approximate 0.513 s simulation-clock response; zero sampled settled drift. |

| Independent LiDAR tracking and localization error | |
|---|---|
| [![LiDAR trajectory](docs/validation/figures/lidar_tracking.png)](docs/validation/figures/lidar_tracking.png) | [![LiDAR error](docs/validation/figures/lidar_error.png)](docs/validation/figures/lidar_error.png) |
| 406/409 truth-matched scans tracked within 0.5 m, one stationary-robot actor experiment. | Mean centroid error 0.1765 m; RMSE 0.1980 m; 0/39 empty-scene false track outputs. |

For data provenance, thresholds and known exclusions see [validation methodology](docs/validation/README.md). Original MCAP bags are retained separately; the repository contains derived traces and recording summaries.

## Run the campus demonstration

Prerequisites: Linux with Docker Engine and Compose, X11-compatible display for Gazebo/RViz, and sufficient resources for software rendering. Use an isolated local simulation environment, not a robot's ROS domain. Commands assume the repository root and a fresh checkout. The default mock LLM/VLM backends need no model API credentials.

### 1. Clone and build

The final validation source and evidence are merged into `main`. With Docker Engine, Compose v2 and `xhost` available:

```bash
git clone https://github.com/HARSHAVARDHAN-SEKAR/Cognitive-Robot-Intelligence-Platform.git
cd Cognitive-Robot-Intelligence-Platform
```

```bash
mkdir -p "$HOME/CRIP_RECORDINGS"
xhost +SI:localuser:root
docker compose build crip
docker compose up -d postgres
```

Wait until `docker exec crip_pg pg_isready -U crip -d crip_world` reports ready. Create the separate campus database once (skip if it already exists):

```bash
docker exec crip_pg psql -U crip -d postgres -tc "SELECT 1 FROM pg_database WHERE datname='crip_campus'"
# If the result is empty:
docker exec crip_pg psql -U crip -d postgres -c 'CREATE DATABASE crip_campus;'
docker compose -f docker-compose.yml -f docker-compose.campus.yml -f docker-compose.recording.yml up -d
```

Wait for `Managed nodes are active` in `docker logs -f crip` and verify the mission stack is ready. In a separate terminal:

```bash
docker exec crip bash -lc 'source /crip_ws/install/setup.bash && ros2 service call /llm_brain/plan_mission crip_interfaces/srv/PlanMission "{mission: \"go to the charging station\"}"'
```

Watch Gazebo, RViz, the local dashboard at `http://localhost:8088` (when available), and `/brain/explanation`. The goal is the mapped charging-station approach position (5.2, 5.2), not a physical charging/docking demonstration. A service response accepting the mission is not proof of completed navigation; inspect the terminal Nav2 action outcome.

Emergency stop (simulation only; use during a moving mission to demonstrate cancellation):

```bash
docker exec crip bash -lc 'source /crip_ws/install/setup.bash && ros2 topic pub -r 5 /safety/estop std_msgs/msg/Bool "{data: true}"'
```

Stop the publisher with Ctrl+C after engagement is confirmed. The supervisor retains the state until explicit clear or restart. Do not clear while a goal or another source is still requesting motion.

### 2. Repeat the unmapped-obstacle demonstration

Start a fresh campus session (robot near origin, Nav2 active, no outstanding mission). Add the crate once, before requesting a mission:

```bash
docker cp docs/validation/static_obstacle/unexpected_crate.sdf crip:/tmp/unexpected_crate.sdf
docker exec crip bash -lc 'source /opt/ros/jazzy/setup.bash && source /crip_ws/install/setup.bash && gz service -s /world/crip_world/create/blocking --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req "sdf_filename: \"/tmp/unexpected_crate.sdf\" allow_renaming: false"'
```

Verify `data: true` and the visible crate before dispatching the mission above. Observe the actual action result, not only plan acceptance.

### 3. Repeat the pedestrian and risk-monitoring demonstration

Reset the simulation for an independent run. Wait for Nav2 to become active and verify the robot is near the origin. Download the external Fuel asset inside the container if it is not cached; review its terms before redistribution. The walking mesh is not bundled.

```bash
docker exec crip bash -lc 'source /opt/ros/jazzy/setup.bash && gz fuel download -u https://fuel.gazebosim.org/1.0/Mingfei/models/actor'
docker cp scripts/spawn_pedestrian.py crip:/tmp/spawn_pedestrian.py
docker exec crip bash -lc 'source /opt/ros/jazzy/setup.bash && source /crip_ws/install/setup.bash && MESH="$(find /root/.gz /root/.ignition -type f -ipath "*/mingfei/models/actor/*/meshes/walk.dae" 2>/dev/null | head -n 1)" && test -s "$MESH" && python3 /tmp/spawn_pedestrian.py --mesh "$MESH"'
```

Confirm the creation acknowledgement and visible actor; do not blindly spawn duplicates. Then enable shadow diagnostics, not active control:

```bash
docker exec crip bash -lc 'source /crip_ws/install/setup.bash && ros2 param set /safety_supervisor predictive_mode shadow'
docker exec -it crip bash -lc 'source /crip_ws/install/setup.bash && ros2 topic echo /experiment/predictive_risk --full-length'
```

In another terminal, monitor `/brain/explanation` and request the mission. During motion, the E-stop command above can demonstrate automatic cancellation. Inspect both cancellation logs and the final velocity; do not infer a confirmed E-stop latch from a zero velocity sample alone. Leave E-stop engaged until shutdown.

### 4. Shutdown and resume

Stop containers in order when finished:

```bash
docker stop -t 30 crip
docker stop -t 30 crip_pg
xhost -SI:localuser:root
```

To resume the same preserved containers later, enable the same local X11 access and start `crip_pg` before `crip`; wait for database readiness and active lifecycle nodes. A container restart resets the simulated robot and in-memory E-stop state; do not assume E-stop persists across restart.

For the reactive non-Nav2 demo use `autonomy.launch.py`; for sensor-only simulation use `simulation.launch.py`. Never run alternate velocity publishers alongside the mission stack. The campus override uses software rendering and may require display-specific adjustment. PostgreSQL credentials in Compose are local development defaults, not production credentials.

## Reproduce the offline analysis

Persist recordings via `docker-compose.recording.yml` (host `~/CRIP_RECORDINGS` mounted at `/recordings`). Wait for recorder discovery, record a full experiment, stop recording with SIGINT, and inspect `ros2 bag info`. Use the analyzer's `--help` to select the correct bag and a new output directory. Detailed experiment setup and limitations are in the [validation documentation](docs/validation/README.md).

The public derived data is sufficient to regenerate the published plots without Gazebo:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install matplotlib
python3 scripts/plot_validation.py --root docs/validation
```

To reanalyze raw sensor streams, use the retained MCAP bags in a ROS 2 Jazzy environment. The raw bags are not included in this repository. Do not treat synthetic analyzer checks or plot regeneration as new robot trials.

## Tests and continuous integration

The GitHub workflow builds the ROS packages and runs explicitly selected Python logic suites, the RL environment suite, synthetic analyzer checks and the registered `crip_tests` perception-to-brain launch test. The additional world-model, language-brain and VLM node launch tests exist but are not yet registered in the current workflow; passing CI is not evidence that these ran. The CI badge links to the actual workflow status. Local simulation tests are documented separately. See [Actions](https://github.com/HARSHAVARDHAN-SEKAR/Cognitive-Robot-Intelligence-Platform/actions) for the current results.

The `scripts/test_watchdog_runtime.py` and `scripts/test_watchdog_sim_motion.py` checks exercise command loss in isolated ROS and Gazebo environments respectively; they must not be run alongside competing velocity publishers.

## Repository guide

| Path | Role |
|---|---|
| `src/crip_bringup`, `src/crip_description` | Simulation launch, robot, worlds, sensor bridges, RViz |
| `src/crip_navigation` | Nav2 configuration and synchronized maps |
| `src/crip_llm_brain`, `src/crip_world_model` | Grounded mission orchestration and semantic entities |
| `src/crip_safety` | Rule engine, watchdog, E-stop, experimental predictor |
| `src/crip_gazebo_plugins` | C++ actor and robot world-pose publisher |
| `src/crip_perception`, `src/crip_vlm` | Obstacle monitoring and optional VLM adapters |
| `src/crip_prediction`, `src/crip_rl_nav` | Tracking/forecasting and RL research modules |
| `src/crip_memory`, `src/crip_learning`, `src/crip_fleet` | Memory, learning and fleet prototypes |
| `src/crip_dashboard`, `src/crip_explain` | Operator and explanation interfaces |
| `scripts/` | Reproducible experiments, offline analyzers and plotting |
| `docs/validation/` | Experiment evidence and limitations |
| `docs/TECHNICAL_REPORT.pdf` / `.html` | Revised technical report, December 2026 |
| `docs/demo/` | Edited simulation demonstration video |

## Verification boundaries and future work

The validated mission uses the mock LLM backend, Nav2/DWB and predefined semantic landmarks. Optional real LLM/VLM backends, RL/ONNX controller, learning and fleet modules are implemented research extensions, not evidence of live learned control or multi-robot deployment. The legacy dynamic-pose bridge was not a reliable source of named actor tracks in the tested setup; use the separate ground-truth publisher for simulator experiments. Memory may fall back to a local hashing/NumPy implementation when pgvector is unavailable. The dashboard is not an independent localization reference. Some older reports in `docs/` describe earlier implementation stages and are historical, not the current validation record.

Future work: repeated controlled pedestrian trials and space-time planning, live ego-motion-compensated multi-target sensor tracking, watchdog under paused or discontinuous simulation clocks, contact sensing, hardware tests and real backend evaluation. The system is not safety-certified.

## License

See [LICENSE](LICENSE). Third-party simulator assets are subject to their own terms; the walking mesh is downloaded separately, not redistributed here.
