# Industrial Robust SLAM & Coverage Autonomy Platform

[![CI](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy/actions/workflows/ci.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue) ![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress-blue) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C) ![License: MIT](https://img.shields.io/badge/License-MIT-green)

**One ROS 2 autonomy core that keeps a service robot operational — and finishing its mission — when the environment changes, sensors degrade, people move through the map, and localization gets hard.** Built as a reusable platform with two configurations: an **indoor cleaning robot** and an **outdoor agricultural robot**.

> Research question: *Can a single autonomous-mobile-robot localization + coverage architecture stay operational and still complete a real coverage mission when the map changes, obstacles move, GNSS disappears, and the robot gets wedged — without human intervention?*

---

## Demo

![Cleaning coverage — Gazebo physics + RViz autonomy](docs/media/ira_cleaning_demo.gif)

*Same autonomy stack, two views: Gazebo (gz-sim) physics alongside the live SLAM map / coverage grid / plan in RViz. The robot maps, localizes, sweeps the floor, avoids moving people, backs out of wall wedges, and completes the mission.*

### Live coverage (RViz)

![RViz top-down — coverage grid, static map, plan and tracked people](docs/media/coverage_rviz.png)

*Top-down RViz during a cleaning run. Pink = swept coverage; grey/black = the SLAM static map (walls, tables, shelves); the dark box top-right is the robot; the red and orange discs are moving people it tracks and avoids.*

---

## Highlights

- **One core, two products.** A header-only C++17 autonomy core (`ira_core`) drives both an indoor differential-drive **cleaning** robot and a four-wheel **agricultural** robot — same SLAM, localization, coverage and recovery code, only the sensor/profile config changes.
- **2D SLAM + pose-graph optimization.** Correlative scan matching, EKF pose estimation, and a sparse Gauss–Newton SE(2) pose graph with loop closure (iSAM2 via GTSAM when available, built-in optimizer otherwise).
- **Reliability-Aware Localization Supervisor** *(the research contribution).* Fuses LiDAR registration quality, IMU innovation, covariance, wheel slip and map consistency into a single health score, and **regulates robot speed by that score** (EXCELLENT → full speed … CRITICAL → stop & relocalize).
- **Lifelong mapping with dynamic-object rejection.** People are detected and excluded from the persistent map instead of being baked in as walls.
- **Coverage that actually completes.** Boustrophedon planning + pure-pursuit/DWA control with a layered recovery stack: progress watchdog, bounded skip-ahead, and **reverse/back-out recovery** so the robot un-wedges from walls instead of freezing.
- **Mission autonomy.** 13-state mission FSM, autonomous docking + battery management, and global relocalization (kidnapped-robot recovery).
- **Simulator-independent.** Runs in a headless 2D simulator (fast, CI-friendly, no GPU) **and** in Gazebo (gz-sim) with full physics, through the same topic contract.

---

## Architecture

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

Design rules that keep it honest and portable:
- Only `safety_monitor` publishes `/cmd_vel`.
- The coverage planner is a library class owned by the mission manager.
- Lane IDs travel in `pose.position.z` of the published `Path`, so planner and recovery agree on which lane is blocked.
- Hard deps are only **Eigen + standard ROS 2**; GTSAM/PCL/Nav2 are optional so the base build stays light and CI runs in one container.

---

## Results

Representative runs (cleaning profile):

| Metric | 2D sim | Gazebo (physics) |
|---|---|---|
| Mission completion | ✅ completes | ✅ completes |
| **Collisions** | **0** | **0** |
| Localization ATE (RMSE) | ~0.08–0.13 m | ~0.4 m |
| Loop closures / run | 60–240 | 230+ |
| Wall / wedge recovery | ✅ | ✅ |
| Autonomous docking | ✅ | ✅ |
| Unit tests | passing | — |

Honest notes:
- **Coverage scales with crowd density, and safety is prioritized over completeness.** With a light crowd the robot sweeps the floor and completes; as density rises it slows and yields to people (the dense-crowd case is a `crowd` fault-injection test, not the nominal condition), so unique-coverage % drops while collisions stay at zero.
- **Gazebo localization is noisier than the 2D sim** (ATE ~0.4 m vs ~0.1 m), which is expected under full physics; the autonomy completes the mission regardless.
- Loop closure reduces endpoint drift from ~0.5 m to <0.001 m in unit tests.

---

## Tech stack

`ROS 2 Humble` · `C++17` · `Python` · `Eigen` · `GTSAM` (optional, pose graph) · `Gazebo / gz-sim (Fortress)` · `colcon` · `Docker` + `docker-compose` · `GitHub Actions CI`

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
```

Fault injection and ablation:

```bash
# baseline (no health supervisor) vs adaptive, for A/B comparison
ros2 launch ira_bringup cleaning_demo.launch.py mode:=baseline
ros2 run ira_benchmark fault_injector --scenario kidnapped
```

---

## Repository layout

```
src/
├── ira_core/          # header-only C++17 autonomy core (SLAM, coverage, control, recovery)
├── ira_interfaces/    # custom messages (e.g. LocalizationHealth)
├── ira_description/   # URDF/xacro: cleaning (diff-drive) + agricultural (4-wheel)
├── ira_sim/           # headless 2D simulator (injectable faults)
├── ira_slam/          # pose-graph SLAM (GTSAM iSAM2 or built-in fallback)
├── ira_localization/  # localization + slip adaptation
├── ira_mapping/       # lifelong static/dynamic mapping
├── ira_planning/      # local planner (pure-pursuit + DWA + recovery)
├── ira_mission/       # mission FSM + coverage planner + docking
├── ira_gazebo/        # gz-sim worlds, bridge configs, launch
├── ira_carla/         # outdoor degradation-test bridge (roadmap)
├── ira_isaac/         # Isaac Sim profile (roadmap)
├── ira_benchmark/     # metrics + fault-injection CLI
└── ira_bringup/       # per-profile params, launch, adaptive|baseline ablation
```

---

## Roadmap

- [x] Header-only autonomy core + unit tests
- [x] ROS 2 nodes building and running (2D)
- [x] Coverage completes with recovery + docking, 0 collisions
- [x] Gazebo (gz-sim) bring-up on the same core
- [ ] Gazebo localization tuning (reduce ATE under physics)
- [ ] Isaac Sim profile
- [ ] CARLA outdoor degradation tests (GNSS loss, weather)

---

## Author

**Harshavardhan Sekar** — M.Sc. Control & Robotics (IMARO), École Centrale de Nantes.
Robotics / ROS 2 autonomy. Based in Metz, France.
