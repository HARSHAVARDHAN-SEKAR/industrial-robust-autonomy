# Industrial Robust SLAM & Coverage Autonomy Platform

[![CI](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue) ![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress-blue) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C) ![Docker](https://img.shields.io/badge/Docker-ready-2496ED) ![License: MIT](https://img.shields.io/badge/License-MIT-green)

**One ROS 2 / C++ autonomy core that keeps a service robot operational — and finishing its mission — when the environment changes, sensors degrade, people move through the map, GNSS disappears, and the robot gets wedged.** It ships as a reusable platform with two deployment profiles from the same code: an **indoor cleaning robot** and an **outdoor agricultural robot**.

> **Research question:** *Can a single autonomous-mobile-robot localization + coverage architecture stay operational and still complete a real coverage mission when the map changes, obstacles move, GNSS drops, and the robot gets stuck — with no human intervention?*

---

## Contents

- [Demo](#demo)
- [Why this project](#why-this-project)
- [System architecture](#system-architecture)
- [The autonomy pipeline](#the-autonomy-pipeline)
- [Localization & SLAM](#localization--slam)
- [Reliability-Aware Localization Supervisor](#reliability-aware-localization-supervisor-the-contribution)
- [Coverage planning & recovery](#coverage-planning--recovery)
- [Lifelong mapping & dynamic rejection](#lifelong-mapping--dynamic-rejection)
- [Mission autonomy](#mission-autonomy)
- [The two profiles](#the-two-profiles)
- [Simulator independence](#simulator-independence)
- [Results](#results)
- [Benchmark & ablation](#benchmark--ablation)
- [Tech stack](#tech-stack)
- [Repository layout](#repository-layout)
- [Quickstart](#quickstart)
- [Roadmap](#roadmap)
- [Author](#author)

---

## Demo

![Cleaning coverage — Gazebo physics + RViz autonomy](docs/media/ira_cleaning_demo.gif)

**▶ [Full demo video (4 min)](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/releases/latest)** — mapping, localization, full-floor coverage, dynamic-person avoidance, wedge recovery and docking, end to end.

| Live coverage (RViz) | Gazebo world |
|---|---|
| ![RViz coverage](docs/media/coverage_rviz.png) | ![Gazebo warehouse](docs/media/gazebo_warehouse.png) |

*Left: top-down RViz during a cleaning run — pink is swept coverage, grey/black is the SLAM static map (walls, tables, shelves), the dark box is the robot, and the red/orange discs are moving people it tracks and avoids. Right: the same `ira_robot` in the Gazebo warehouse world it runs in under full physics.*

---

## Why this project

Service mobile robots — floor-cleaning AMRs, agricultural robots, inspection platforms — rarely fail in the lab. They fail in production, where the map drifts from reality, people and vehicles cross the workspace, GNSS drops under tree cover, wheels slip on wet floors, and the robot occasionally wedges itself against geometry it mapped yesterday.

A SLAM map is not the deliverable. **A completed coverage mission, with no human intervention, is.** So this project is built the way a robotics company would frame it:

```
  MAP → LOCALIZE → COVER → AVOID PEOPLE → RECOVER WHEN LOST → DOCK → RESUME
```

rather than `LiDAR → SLAM → pretty map`. The map exists because the robot has work to perform.

---

## System architecture

```
                 Mission Manager (13-state FSM)
                          │
                 Coverage / Row Planner
                          │
              Localization / SLAM  ◄── Reliability-Aware Health Supervisor
            ┌─────────┬───────────┬──────────┐
          LiDAR     IMU        Odometry    (GNSS – agri)
                          │
                 Pose Graph (loop closure)
                          │
          Local Planner (pure-pursuit + DWA + recovery)
                          │
              Safety Monitor  ──►  /cmd_vel   (sole publisher)
```

The algorithmic core (`ira_core`) is **header-only C++17 and deliberately ROS-free**, so it compiles and unit-tests standalone and can be reused outside ROS. The ROS 2 layer is a thin set of nodes that wrap it. Three rules keep the system auditable:

- **`safety_monitor` is the only publisher of `/cmd_vel`** — every motion command passes through one gate that can veto it.
- **The coverage planner is a library class owned by the mission manager**, not a separate node, so plan and execution can never desynchronise.
- **Lane identity rides in `pose.position.z`** of the published `Path`, so the planner and the recovery logic always agree on which lane is blocked.

Hard dependencies are only **Eigen and standard ROS 2**. GTSAM, PCL and Nav2 are optional, so the base build stays lightweight and CI runs in a single container with no GPU.

---

## The autonomy pipeline

The mission manager runs a 13-state FSM that drives the full operational loop:

```
 map ──► localize ──► plan coverage ──► execute lanes
                                            │
          ┌──────── person / obstacle ──────┤
          ▼                                 ▼
      avoid / wait                    localization health?
          │                      healthy │          │ degraded/lost
          └──────────► resume lane ◄──────┘          ▼
                                            slow / stop / relocalize
   battery low ──► save state ──► dock ──► charge ──► resume unfinished area
```

Every transition is observable on topics, so the whole mission can be replayed from a rosbag.

---

## Localization & SLAM

- **Front end:** correlative scan matching against a likelihood field, with an EKF fusing wheel odometry and IMU.
- **Back end:** a sparse Gauss–Newton pose-graph optimiser over SE(2) with analytic Jacobians, a Huber robust kernel, keyframe selection and loop-closure search. When GTSAM is available it uses iSAM2; otherwise it falls back to the built-in optimiser, and CI explicitly verifies the fallback path is exercised.
- **Verified numerics (unit tests):** a single loop closure reduces endpoint drift from ~0.5 m to below 0.001 m; repeated revisits collapse accumulated drift; the robust kernel absorbs one bad loop closure without corrupting the trajectory.

---

## Reliability-Aware Localization Supervisor (the contribution)

The distinguishing component does not try to *improve* localization — it tries to *know how much to trust it*, and turns that into a safety policy. It fuses LiDAR registration quality, IMU innovation, pose covariance, wheel-slip indication and map consistency into a single health score, and the mission layer regulates behaviour by that score:

| Health | Behaviour |
|---|---|
| **Excellent / Healthy** | full mission speed |
| **Degraded** | reduced speed |
| **Critical** | stop mission, relocalize |
| **Lost** | safe stop, request assistance |

The robot slows or stops *before* a bad pose estimate becomes a collision or a lost mission, instead of discovering the failure after it has already caused damage. This is the piece that ties SLAM, safety and mission autonomy together.

---

## Coverage planning & recovery

Coverage uses **boustrophedon** (back-and-forth) lanes over the free space, executed with a **pure-pursuit controller + DWA-style obstacle avoidance**. The engineering effort is in *completing* the plan under disturbance, through a layered recovery stack:

- **Progress watchdog** — no forward progress for a few seconds ⇒ skip the current turn arc rather than grinding against it.
- **Bounded skip-ahead** — when a waypoint is unreachable (a person standing on it), the plan cursor may skip a *bounded* number of waypoints to escape the trap. The bound is tuned: too large and a moving obstacle teleports the cursor across lanes; too small and the robot freezes in a wedge.
- **Reverse / back-out recovery** — blocked with no forward option for a sustained interval and rear clear ⇒ reverse out of the wedge. This eliminates the failure mode where a robot pinned against a wall transitions to a permanent `BLOCKED` state.
- **Last-waypoint completion** — if the final waypoint is physically unreachable, the mission still declares completion rather than hanging.

---

## Lifelong mapping & dynamic rejection

People and transient objects are detected and **excluded from the persistent map** instead of being fused in as permanent geometry:

```
 LiDAR ─► observation ─► persistent?
                         ├─ wall/shelf/pillar ─► STATIC map
                         └─ person/cart       ─► DYNAMIC layer (not mapped)
```

This keeps a crowd from corrupting the cleaning map and keeps the static map stable across sessions — which is what makes relocalization on a later run reliable.

---

## Mission autonomy

- **13-state FSM**: map → localize → cover → avoid → recover → dock → resume.
- **Autonomous docking + battery management**: on low battery the robot saves mission state, returns to dock, charges, and resumes the unfinished area.
- **Global relocalization (kidnapped robot)**: on a confidence collapse the robot stops, relocalizes against the map, and only resumes once confidence clears threshold.

---

## The two profiles

The same core is configured two ways:

| | **Cleaning (indoor)** | **Agricultural (outdoor)** |
|---|---|---|
| Base | differential drive | four-wheel |
| Sensors | 2D/3D LiDAR, RGB-D, IMU, wheel odom | 3D LiDAR, camera, IMU, **GNSS/RTK**, wheel odom |
| Planner | boustrophedon floor coverage | crop-row following + headland turns |
| Signature challenges | dynamic pedestrians, docking, moved furniture | GNSS-outage ride-through, wheel slip, row recovery |
| Primary simulator | Gazebo + 2D sim | 2D sim (CARLA planned) |

The agricultural profile adds crop-row localization (cross-track / heading error control), headland-turn planning, GNSS-outage ride-through on LiDAR+IMU+odometry, and row-level mission recovery (mark a blocked row, continue, retry later).

---

## Simulator independence

The ROS 2 core is simulator-agnostic — the same autonomy runs against different back ends through one topic contract:

```
                 ROS 2 Autonomy Core
                         │
        ┌────────────┬───┴────┬─────────────┐
        ▼            ▼        ▼             ▼
   2D sim       Gazebo     Isaac Sim      CARLA
  (CI, fast)  (physics)   (roadmap)    (roadmap)
```

The headless 2D simulator is the primary/CI sim (fast, no GPU); Gazebo adds full physics; Isaac and CARLA are scaffolded for higher-fidelity indoor and outdoor-degradation testing.

---

## Results

Representative measured outcomes (cleaning profile):

| Metric | 2D simulator | Gazebo (full physics) |
|---|---|---|
| Mission completion | completes | completes (`MISSION COMPLETE`) |
| **Collisions** | **0** | **0** |
| Localization ATE (RMSE) | ~0.08–0.13 m | ~0.4 m |
| Wall / wedge recovery | yes | yes (0 `BLOCKED` states) |
| Autonomous docking | yes | yes |
| Unit tests | **50 passing** | — |

**Honest notes:**
- Coverage completeness trades against safety under crowding: with a light crowd the robot sweeps the floor and completes; as pedestrian density rises it slows and yields, so unique coverage drops while collisions stay at **zero**. Dense crowds are treated as a fault-injection stressor, not the nominal condition.
- Gazebo localization is noisier than the 2D sim (ATE ~0.4 m vs ~0.1 m), as expected under full physics; the autonomy completes the mission regardless, and lowering this is the next tuning task.

---

## Benchmark & ablation

The `ira_benchmark` package runs a scenario matrix (nominal, lidar_dropout, kidnapped, crowd, moved_furniture, sensor_degradation, compound) in two modes for a direct comparison:

| | **Baseline** | **Adaptive (this work)** |
|---|---|---|
| Localization | fixed SLAM | adaptive + health supervisor |
| Planner | standard | coverage + layered recovery |
| Map | static | lifelong + dynamic rejection |

```bash
# inside the container, after build + source:
src/ira_benchmark/scenarios/run_benchmark.sh cleaning
ros2 run ira_benchmark compare_runs --results-dir results
cat results/comparison.md
```

Measured metrics: localization RMSE, mission completion, coverage %, recovery success, intervention count, mean downtime, CPU/RAM, planning latency.

---

## Tech stack

`ROS 2 Humble` · `C++17` · `Python` · `Eigen` · `GTSAM` (optional, pose graph) · `Gazebo / gz-sim (Fortress)` · `colcon` · `Docker` + `docker-compose` · `GitHub Actions CI` · `RViz` · `rosbag2`

---

## Repository layout

```
src/
├── ira_core/          # header-only C++17 autonomy core (SLAM, coverage, control, recovery)
├── ira_interfaces/    # custom messages/services (e.g. LocalizationHealth)
├── ira_description/   # URDF/xacro: cleaning (diff-drive) + agricultural (4-wheel) + RViz config
├── ira_sim/           # headless 2D simulator with injectable faults
├── ira_slam/          # pose-graph SLAM node (GTSAM iSAM2 or built-in fallback)
├── ira_localization/  # localization + wheel-slip adaptation
├── ira_mapping/       # lifelong static/dynamic mapping
├── ira_planning/      # local planner (pure-pursuit + DWA + recovery)
├── ira_mission/       # mission FSM + coverage planner + docking
├── ira_gazebo/        # gz-sim worlds, bridge configs, launch
├── ira_carla/         # outdoor degradation-test bridge (roadmap)
├── ira_isaac/         # Isaac Sim profile (roadmap)
├── ira_benchmark/     # metrics, scenario matrix + fault-injection CLI
└── ira_bringup/       # per-profile params, launch, adaptive|baseline ablation switch
```

Every package has a reason to exist in the robot — there is no `misc_algorithms/` folder.

---

## Quickstart

Everything runs inside the provided Docker image (GUI forwarded for RViz/Gazebo):

```bash
# build + enter the container
./run.sh --gui

# inside the container
cd /ws && colcon build --symlink-install
source install/setup.bash

# 2D sim (fast, no GPU)
ros2 launch ira_bringup cleaning_demo.launch.py rviz:=true

# Gazebo (full physics)
ros2 launch ira_gazebo gazebo.launch.py profile:=cleaning rviz:=true

# outdoor agricultural profile
ros2 launch ira_bringup agriculture_demo.launch.py

# baseline-vs-adaptive ablation + fault injection
ros2 launch ira_bringup cleaning_demo.launch.py mode:=baseline
ros2 run ira_benchmark fault_injector --scenario kidnapped
```

---

## Roadmap

- [x] Header-only autonomy core + 50 unit tests
- [x] ROS 2 nodes building and running (2D) with green CI
- [x] Coverage completes with recovery + docking, 0 collisions
- [x] Gazebo (gz-sim) bring-up on the same core
- [ ] Gazebo localization tuning (reduce ATE under physics)
- [ ] Published baseline-vs-adaptive benchmark plots
- [ ] Isaac Sim profile
- [ ] CARLA outdoor degradation tests (GNSS loss, weather)

---

## Author

**Harshavardhan Sekar** — M.Sc. Control & Robotics (IMARO), École Centrale de Nantes (2026).
Robotics / ROS 2 autonomy · Based in Metz, France.
[GitHub](https://github.com/HARSHAVARDHAN-SEKAR)

*This is a portfolio project built to resemble software a cleaning-, agricultural- or service-robot company could actually use. Claimed features are kept aligned with what is implemented and tested; items not yet validated are marked as roadmap.*
