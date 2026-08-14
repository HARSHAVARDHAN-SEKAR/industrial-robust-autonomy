# Fault catalogue

Every fault is injected at runtime through `/sim/inject_fault`
(`ira_interfaces/srv/InjectFault`). The simulator applies them to the *physics
and sensors*, never to the autonomy stack, so the robot has to discover the
problem the same way it would in the field.

```bash
ros2 run ira_benchmark fault_injector <fault> <on|off> [value]
ros2 run ira_benchmark fault_injector teleport --x 9 --y 11 --theta 1.2
ros2 service call /sim/inject_fault ira_interfaces/srv/InjectFault \
  "{fault: 'wheel_slip', enable: true, value: 0.7}"
```

| Fault | `value` | Effect in the simulator | Expected system response |
|---|---|---|---|
| `lidar_dropout` | — | all beams return infinity | `lidar_valid_ratio` → 0, veto term caps the score, CRITICAL within ~1 s, robot stops and relocalizes when returns come back |
| `gnss_dropout` | — | no `/gnss/odom` at all, `NavSatFix` reports `STATUS_NO_FIX` | `s_gnss` → 0 (outdoor only), robot continues on LiDAR row-following at reduced speed |
| `gnss_degrade` | covariance multiplier | GNSS noise and reported covariance scaled up | GNSS de-weighted proportionally; no jump when it recovers |
| `imu_drift` | rad/s² bias rate | accumulating gyro bias | heading innovation rises, `s_imu` falls |
| `wheel_slip` | 0–1 fraction lost | robot moves `(1-value)` of commanded, **wheel odometry still reports the full amount** | slip detector fires on wheel-vs-gyro disagreement, EKF process noise inflated up to 10x, speed reduced |
| `sensor_noise` | noise multiplier | extra Gaussian noise on all ranges | match score degrades gradually, DEGRADED band, proportional slow-down |
| `teleport` | `x`, `y`, `theta` | base is moved, **odometry deliberately untouched** | classic kidnapped robot: match score floors, global relocalization over the whole map, mission resumes at the same coverage index |
| `crowd` | number of people | N moving actors spawned around the robot | clustered, classified `PERSON`, never written into the map, filtered from `/scan/static_only`; robot waits then continues |
| `move_furniture` | — | all movable boxes relocated | old cells demoted from the static layer, new ones promoted after sustained observation |
| `block_lane` | distance ahead (m) | 1.2 x 1.2 m obstacle dropped in the robot's path | planner reports blocked, mission waits `blocked_wait_seconds`, marks the lane, skips it, retries at the end of the pass |

## Scripted scenarios

`ros2 run ira_benchmark fault_injector --scenario <name>` plays a timed sequence
so runs are reproducible and comparable:

| Scenario | Timeline |
|---|---|
| `lidar_dropout` | blind at t=10 s, restore at t=25 s |
| `kidnapped` | teleport at t=15 s |
| `gnss_outage` | drop at t=12 s, restore at t=45 s |
| `wheel_slip` | 65% slip from t=10 s to t=35 s |
| `crowd` | 18 people from t=10 s to t=40 s |
| `blocked_lane` | obstacle 3 m ahead at t=12 s |
| `moved_furniture` | everything relocated at t=15 s |
| `sensor_degradation` | 6x noise from t=10 s to t=30 s |
| `compound` | noise → slip → LiDAR loss → teleport, overlapping |

`compound` is the interesting one: it stacks failures so they overlap, which is
where a system that handles each fault in isolation tends to fall over.

## Prior-map error

Separately from runtime faults, the `prior_map_drift` parameter (0–1) removes
that fraction of the movable furniture from the a-priori map handed to the robot
at startup. The cleaning profile ships with `0.6`, so **the robot always starts
with a map that is partly wrong** and the lifelong mapping layer has real work
to do rather than a synthetic demo case.
