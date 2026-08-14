# Reliability-Aware Localization Supervisor

Implementation: `src/ira_core/include/ira_core/localization_health.hpp`
ROS wrapper: `src/ira_localization/src/localization_health_node.cpp`

## Why

A cleaning robot that loses localization does not usually crash. It quietly
keeps cleaning the wrong part of the floor at full speed, corrupts its coverage
map, and is found twenty minutes later stuck against a shelf. The cost is a
human callout, which is the metric that decides whether a fleet is profitable.

The premise here is that **SLAM quality should be a control input**, not a
diagnostic that a human reads after the fact.

## Inputs

Published by the localization node on `/localization/signals` every cycle:

| Signal | Source | Normalisation |
|---|---|---|
| `lidar_match_score` | likelihood-field scan match, [0,1] | `/ lidar_good_score` |
| `lidar_valid_ratio` | fraction of beams that returned | `/ 0.5`, clamped |
| `imu_innovation` | heading innovation in sigmas | `1 - x / imu_innovation_limit` |
| `gnss_covariance` | reported GNSS variance (m²) | `1 - x / gnss_cov_limit` |
| `wheel_slip` | wheel-vs-gyro disagreement, [0,1] | `1 - x` |
| `pose_covariance_trace` | EKF covariance trace | `1 - x / cov_trace_limit` |
| `map_consistency` | scan-vs-static-map agreement | direct |
| `loop_closure_quality` | most recent match quality | direct |
| `seconds_since_correction` | staleness | decay multiplier |

## Fusion

```
raw = Σ(wᵢ · sᵢ) / Σwᵢ
```

with `w_gnss` forced to zero when `gnss_expected` is false, so the indoor
profile is not penalised for having no GNSS at all.

Then three corrections that a plain weighted mean gets wrong:

### 1. Veto term

```cpp
raw = min(raw, 0.35 + 0.65 * min(s_lidar, s_covariance));
```

Without it, a dead LiDAR plus healthy odometry, a healthy IMU and a healthy map
score still averages to roughly 0.7 — "HEALTHY" — and the robot drives at full
speed on dead reckoning. The veto lets one catastrophic modality cap the whole
score. This is covered by
`HealthSupervisor.VetoPreventsGoodOdometryMaskingDeadLidar`.

### 2. Asymmetric temporal filtering

```cpp
tau = (raw < filtered) ? filter_tau * 0.35 : filter_tau;
```

Degradation is believed roughly three times faster than recovery. Stopping early
costs seconds; resuming early costs a callout. Covered by
`HealthSupervisor.DegradesFastRecoversSlow`.

### 3. Staleness decay

Exceeding `stale_correction_limit` seconds without an accepted correction scales
the score down linearly, independent of the instantaneous signals. An estimator
that has not been corrected is not trustworthy no matter how good its inputs look.

## Output

| State | Score | Speed | Mission action |
|---|---|---|---|
| `EXCELLENT` | ≥ 0.85 | 1.00x | full rate coverage |
| `HEALTHY` | ≥ 0.65 | 0.85x | normal |
| `DEGRADED` | ≥ 0.45 | `0.35 + 0.30·score` | keep working, slower |
| `CRITICAL` | ≥ 0.25 | 0.00x | pause, trigger relocalization |
| `LOST` | < 0.25 | 0.00x | safe stop, request assistance |

Thresholds carry `hysteresis` (default 0.05) on the way up, so the mission does
not oscillate at a boundary.

Consumers:
- `local_planner` multiplies its maximum linear velocity by `speed_scale`
- `mission_manager` transitions to `PAUSED_HEALTH` / `RELOCALIZING` / `SAFE_STOP`
- `safety_monitor` independently zeroes `/cmd_vel` on `safe_stop`

## Tuning

All weights and thresholds are ROS parameters, set per profile in
`src/ira_bringup/config/`. Because the node consumes only
`/localization/signals`, you can replay a recorded bag and sweep weights offline
without running the rest of the stack:

```bash
ros2 bag play run.bag
ros2 run ira_localization localization_health_node --ros-args \
  -p weight_lidar:=0.4 -p weight_covariance:=0.2
```

## Limitations

- The sub-score normalisations are linear and hand-tuned; a learned mapping from
  signals to "probability the pose is wrong by more than X" would be better
  founded, and would give calibrated rather than heuristic thresholds.
- `map_consistency` and `lidar_match_score` are correlated, so their weights are
  not independent knobs.
- The supervisor detects that localization is untrustworthy. It does not
  distinguish *why* beyond reporting the worst sub-score, which is enough for
  behaviour selection but not for automated fault diagnosis.
