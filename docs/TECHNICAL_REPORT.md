# Technical Report — Industrial Robust SLAM & Coverage Autonomy Platform

**Author:** Harshavardhan Sekar · **Stack:** ROS 2 Humble, C++17, Eigen, GTSAM (optional), Gazebo (gz-sim)

---

## 1. Problem

Service mobile robots — floor-cleaning AMRs, agricultural robots, inspection platforms — do not fail in the lab. They fail in production, where the map drifts from reality, people and vehicles move through the workspace, GNSS drops under tree cover, wheels slip on wet floors, and the robot occasionally wedges itself against geometry it mapped yesterday. A SLAM map is not the deliverable; a *completed coverage mission with no human intervention* is.

This project asks one question: **can a single localization + coverage architecture stay operational and still finish a real coverage mission under those stresses?** Rather than two separate demos, it is built as one reusable autonomy core with two deployment profiles — an indoor differential-drive cleaning robot and an outdoor four-wheel agricultural robot — sharing the same SLAM, localization, coverage and recovery code.

## 2. Architecture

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

The algorithmic core (`ira_core`) is deliberately **header-only and ROS-free**, so it compiles and unit-tests standalone and can be reused outside ROS. The ROS 2 layer wraps it in nodes. Three design rules keep the system auditable:

- `safety_monitor` is the **only** publisher of `/cmd_vel` — every motion command passes one gate.
- The coverage planner is a library class owned by the mission manager, not a separate node, so plan and execution never desynchronise.
- Lane identity rides in `pose.position.z` of the published `Path`, so planner and recovery always agree on which lane is blocked.

Hard dependencies are only Eigen and standard ROS 2. GTSAM, PCL and Nav2 are optional, which keeps the base build lightweight and lets CI run in a single container with no GPU.

![The ira_robot in the Gazebo warehouse world (walls, obstacle islands, boxes) used for full-physics testing](media/gazebo_warehouse.png)

*Figure 1 — The differential-drive cleaning robot (`ira_robot`) in the Gazebo warehouse world, where the same autonomy core runs under full physics.*

## 3. Localization and SLAM

The front end combines correlative scan matching against a likelihood field with an EKF fusing wheel odometry and IMU. The back end is a sparse Gauss–Newton pose-graph optimiser over SE(2) with analytic Jacobians, a Huber robust kernel, keyframe selection and loop-closure search. When GTSAM is present the back end uses iSAM2; otherwise it falls back to the built-in optimiser, and CI explicitly verifies that the fallback path is exercised.

Unit tests confirm the numerics: a single loop closure reduces endpoint drift from ~0.5 m to below 0.001 m, repeated revisits collapse accumulated drift, and the robust kernel absorbs a single bad loop closure without corrupting the trajectory.

## 4. Reliability-Aware Localization Supervisor (contribution)

The distinguishing component is a supervisor that does not try to *improve* localization but to *know how much to trust it*. It fuses LiDAR registration quality, IMU innovation, pose covariance, wheel-slip indication and map consistency into a single scalar health score, and the mission layer regulates behaviour by that score:

| Health | Behaviour |
|---|---|
| Excellent / Healthy | full mission speed |
| Degraded | reduced speed |
| Critical | stop mission, relocalise |
| Lost | safe stop, request assistance |

This turns a localization-quality signal into a safety policy: the robot slows or stops *before* a bad pose estimate becomes a collision or a lost mission, rather than discovering the failure after the fact.

## 5. Coverage planning and recovery

Coverage uses boustrophedon (back-and-forth) lanes over the free space, executed with a pure-pursuit controller and DWA-style obstacle avoidance. The engineering effort is in **completing** the plan under disturbance, through a layered recovery stack:

- **Progress watchdog** — if the robot makes no forward progress for a few seconds, it skips the current turn arc rather than grinding against it.
- **Bounded skip-ahead** — when a waypoint is unreachable (a person standing on it), the plan cursor may skip a bounded number of waypoints to escape the trap. The bound matters: too large and a moving obstacle teleports the cursor across lanes; too small and the robot freezes in a wedge. It is tuned to the smallest value that reliably escapes without lane-jumping.
- **Reverse / back-out recovery** — when the robot is blocked with no forward option for a sustained interval and its rear is clear, it reverses out of the wedge. This specifically eliminates the failure mode where a robot pinned against a wall transitions to a permanent BLOCKED state.
- **Last-waypoint completion** — if the final waypoint is physically unreachable, the mission still declares completion rather than hanging.

![RViz top-down of a cleaning run: pink swept coverage over the SLAM static map, with tracked people in red/orange](media/coverage_rviz.png)

*Figure 2 — Top-down RViz during a cleaning run. Pink is swept coverage; grey/black is the SLAM static map (walls, tables, shelves); the dark box is the robot; the red/orange discs are moving people it tracks and avoids.*

## 6. Lifelong mapping and dynamic rejection

People and transient objects are detected and excluded from the persistent map instead of being fused in as permanent geometry. This prevents a crowd from corrupting the cleaning map and keeps the static map stable across sessions, which is what makes relocalization on a later run reliable.

## 7. Mission autonomy

A 13-state mission FSM drives the full operational loop: map → localize → cover → avoid → recover → dock → resume. Battery management triggers an autonomous return-to-dock with mission state saved and resumed. Global relocalization handles the kidnapped-robot case: on a confidence collapse the robot stops, relocalizes against the map, and resumes the unfinished area only once confidence clears threshold.

## 8. Two profiles

The **cleaning** profile (2D/3D LiDAR, RGB-D, IMU, wheel odometry) targets indoor coverage with dynamic pedestrians and docking. The **agricultural** profile adds GNSS/RTK and shifts the planner to crop-row following with cross-track/heading error control, headland turns, GNSS-outage ride-through on LiDAR+IMU+odometry, and row-level mission recovery (mark a blocked row, continue, retry later). Both run the identical core.

## 9. Results

Representative measured outcomes (cleaning profile):

| Metric | 2D simulator | Gazebo (full physics) |
|---|---|---|
| Mission completion | completes | completes (MISSION COMPLETE) |
| Collisions | 0 | 0 |
| Localization ATE (RMSE) | ~0.08–0.13 m | ~0.4 m |
| Wall / wedge recovery | yes | yes (0 BLOCKED states) |
| Autonomous docking | yes | yes |

- `ira_core` ships **50 unit tests, all passing**, run on every push by GitHub Actions CI.
- Coverage completeness trades against safety under crowding: with a light crowd the robot sweeps the floor and completes; as pedestrian density rises it slows and yields, so unique coverage drops while collisions remain at zero. Dense crowds are treated as a fault-injection stressor, not the nominal condition.

> Baseline-vs-adaptive ablation (fixed SLAM + standard planner vs the full adaptive stack) is wired into the benchmark package (`mode:=baseline|adaptive`) and is the next set of quantitative results to publish.

## 10. Limitations and future work

- **Gazebo localization is noisier than the 2D sim** (ATE ~0.4 m vs ~0.1 m), expected under full physics; tuning this down is the next task. The autonomy completes the mission regardless, but lower ATE would raise coverage efficiency.
- **Isaac Sim and CARLA profiles are scaffolded but not yet validated** — Isaac for a higher-fidelity indoor profile, CARLA for outdoor GNSS-loss and weather degradation tests.
- Coverage efficiency under crowding has not been formally benchmarked against a baseline yet.

These are stated deliberately: the claims in this report are kept aligned with what is implemented and tested.

## 11. Reproducibility

```bash
./run.sh --gui
cd /ws && colcon build --symlink-install && source install/setup.bash

# 2D (fast, no GPU)
ros2 launch ira_bringup cleaning_demo.launch.py rviz:=true
# Gazebo (physics)
ros2 launch ira_gazebo gazebo.launch.py profile:=cleaning rviz:=true
# ablation
ros2 launch ira_bringup cleaning_demo.launch.py mode:=baseline
```

Unit tests and CI build `ira_core` and run its 50 tests on `ros:humble` in one container; the heavier full-stack, Gazebo-world and GTSAM jobs run on demand via the Actions tab.
