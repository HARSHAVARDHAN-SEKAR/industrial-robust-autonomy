# Architecture

## Design decisions worth explaining

**All algorithms live in `ira_core`, a header-only C++17 library with no ROS
dependency.** The ROS nodes are thin wrappers that translate messages into plain
structs and back. This is what makes the 34 unit tests possible: the coverage
planner, the EKF, the scan matcher and the health supervisor are all testable
with `g++` and GTest, no ROS runtime, no simulator, no timing. If a bug can be
caught by a unit test, it is caught before the stack ever starts.

**Only `safety_monitor` publishes `/cmd_vel`.** The local planner publishes
`/cmd_vel_nav`. The safety monitor gates it on obstacle distance, command
staleness, e-stop, and the localization `safe_stop` flag — evaluated
independently of the planner's own opinion. A planner bug cannot drive into a
wall, and a localization failure stops the robot whether or not the mission layer
noticed.

**The coverage planner is a library class inside `mission_manager`, not a
separate node.** Coverage state, the blocked-lane list, the resume index and the
battery cycle are all one consistent piece of state. Splitting them across a
service boundary would have created a set of ordering bugs for no benefit — the
planner is only invoked on replan, not per cycle.

**No Nav2, no GTSAM, no PCL.** Not because they are bad, but because every hard
dependency is a way for `colcon build` to fail on someone else's machine. The
stack depends on `rclcpp`, the standard message packages, `tf2`, and Eigen. The
algorithms that matter to this project are the ones written here.

**The lane index is carried in `pose.position.z` of the published `Path`.**
`nav_msgs/Path` has nowhere else to put it, and the local planner and the
recovery logic must agree on which lane is blocked. A custom path message was the
alternative; this keeps `/plan` inspectable with standard tools.

---

## Data flow

### Startup

1. `world_sim` builds the ground-truth world and publishes `/map_prior` latched.
   With `prior_map_drift: 0.6`, 60% of the movable furniture is *missing* from
   that prior — the robot starts with a partly wrong map on purpose.
2. `lifelong_map` receives the prior, initialises its static layer and
   persistence grid, and immediately republishes it as `/map` (latched).
3. `localization` receives `/map`, builds the likelihood field, and starts its
   EKF from the configured initial pose.
4. `mission_manager` receives `/map` and the first pose, plans the boustrophedon
   coverage path, and publishes `/plan`.

The latched (`transient_local`) QoS on the map topics is what makes this ordering
robust — a node that starts late still receives the map.

### Per cycle

```
world_sim (20 Hz)
  → /scan /imu /odom /gnss/odom, TF odom→base_link

localization (10 Hz)
  predict from odometry increment, process noise inflated by slip detector
  correct with likelihood-field scan match (accepted above scan_match_accept)
  correct with GNSS (outdoor; re-integrated gradually after an outage)
  correct heading from IMU
  → /localization/pose, /localization/signals, TF map→odom
  → auto global relocalization after lost_cycles_before_reloc bad cycles

localization_health (event driven on /localization/signals)
  → /localization/health  (score, state, speed_scale, actions)

lifelong_map (5 Hz)
  cluster /scan, classify, reject PERSON returns
  integrate hits/misses into per-cell persistence, promote/demote
  → /map, /map/dynamic, /map_consistency, /dynamic_objects, /scan/static_only

pose_graph (1 Hz, keyframe driven)
  add a keyframe every keyframe_distance / keyframe_angle
  between-factor from the previous keyframe; GNSS position prior outdoors
  scan match against spatially near, temporally distant keyframes
  -> accepted loop closures, Huber weighted
  optimise (GTSAM iSAM2, or the built-in Gauss-Newton optimiser)
  -> /slam/trajectory, /slam/graph, /slam/loop_closures
  -> /slam/loop_quality, which localization feeds to the health supervisor

local_planner (15 Hz)
  pure pursuit lookahead on /plan
  sample (v, ω), forward simulate, reject anything that collides
  scale v by health speed_scale
  → /cmd_vel_nav, /local_planner/{goal_reached,blocked,cross_track}

safety_monitor (20 Hz)
  → /cmd_vel  (or zero, plus /safety/reason)

mission_manager (5 Hz)
  mark covered cells under the tool footprint
  run the state machine
  → /plan, /mission/status, /coverage/status, /coverage/grid
```

Note the feedback loop: `lifelong_map` consumes `/localization/pose` and produces
`/map` and `/map_consistency`, which `localization` consumes. This is intentional
— map quality and pose quality are coupled in reality — but it means map updates
are deliberately slow (`map_publish_period: 2.0 s`, persistence gains ~0.12 per
observation) so the loop cannot run away.

---

## Mission state machine

```
INIT ──map+pose──► PLANNING ──► COVERING ◄──────────────────┐
                                  │                          │
        health CRITICAL ──────────┼──► PAUSED_HEALTH ──► RELOCALIZING
                                  │         │                │
        health LOST ──────────────┼─────────┴──► SAFE_STOP ──┘ (recoverable)
                                  │
        battery low ──────────────┼──► TO_DOCK ─► DOCKING ─► CHARGING ─► RESUMING
                                  │                                          │
        blocked > N s ────────────┼──► BLOCKED ──(skip lane)──────────────────┤
                                  │                                          │
        pass finished ────────────┴──► RETRY_BLOCKED ──► COVERING ──► COMPLETE
```

The properties that matter:

- **Coverage bookkeeping is never reset.** Docking, relocalizing and lane skips
  all preserve the covered-cell mask, so the robot does not re-clean what it
  already cleaned. `RESUMING` returns to the saved waypoint index.
- **`SAFE_STOP` is recoverable.** If health returns above 0.5 on its own the
  mission resumes rather than requiring a restart. A stuck robot that recovers by
  itself is not an intervention.
- **`BLOCKED` waits before acting.** Most blockages clear themselves. Only after
  `blocked_wait_seconds` is the lane marked, skipped, and pushed onto the retry
  list.
- **With `use_recovery:=false`** (the baseline), `BLOCKED` goes straight to
  `SAFE_STOP` and increments `interventions`. That is the number the benchmark
  compares.

---

## Coordinate frames

```
map ──(localization)──► odom ──(simulator/drivers)──► base_link
                                                        ├─ base_scan
                                                        ├─ imu_link
                                                        ├─ gnss_link  (ag only)
                                                        ├─ camera_link
                                                        └─ left/right_wheel_link
base_footprint ──► base_link          (robot_state_publisher, from the URDF)
```

Standard REP-105. The simulator owns `odom → base_link`; localization owns
`map → odom`; `robot_state_publisher` owns everything inside the robot from the
xacro.

---

## Where the ablation switch lands

`mode:=baseline` sets five parameters across four nodes:

| Parameter | Node | Baseline effect |
|---|---|---|
| `use_health` | `local_planner` | speed is never scaled by localization quality |
| `use_health_supervisor` | `mission_manager` | no `PAUSED_HEALTH` / `RELOCALIZING` transitions |
| `use_recovery` | `mission_manager` | blocked lanes end the mission instead of being skipped and retried |
| `use_slip_adaptation` | `localization` | process noise is not inflated on wheel slip |
| `use_loop_closure` | `pose_graph` | no loop closures; the graph is odometry only, so drift accumulates unboundedly |

The scene geometry has a single source of truth, which is worth stating as an
architectural property rather than a detail: the SDF worlds in `ira_gazebo`.
Gazebo loads them directly, `ira_isaac/sdf_to_usd.py` converts them into USD
stages, and `ira_gazebo/world_to_map.py` rasterises them into the latched
`/map_prior`. Three consumers, one place to fix a wall. `validate_usd.py`
exists to keep the converted stages honest, because a committed USD stage that
had drifted from its SDF would make Isaac and Gazebo simulate different worlds
and show up as a localization bug that reproduces in only one of them.
| `auto_relocalize` | `localization` | no automatic global relocalization |
| `enforce_health` | `safety_monitor` | the safety gate ignores the LOST state |

The health supervisor still *runs* in baseline mode — it is just not acted on —
so both arms produce comparable `/localization/health` telemetry and the
`seconds_degraded` metric is measurable on both.

---

## The planner and the safety monitor share one distance scale

The local planner owns steering; the safety monitor owns the veto. They look at
the same `/scan` and must agree about what counts as close, or they fight each
other. Two numbers set the handover and have to be chosen together:

| Parameter | Owner | Cleaning | Agriculture | What happens at it |
|---|---|---|---|---|
| `robot_radius + safety_margin` | local planner | 0.67 m | 0.95 m | rollouts through here are rejected, so the robot steers around |
| `slow_distance` | safety monitor | 1.00 m | 1.40 m | forward speed starts being scaled down |
| `stop_distance` | safety monitor | 0.40 m | 0.60 m | forward motion refused; rotation still allowed |

The ordering that matters is **`stop_distance` < planner rejection <
`slow_distance`**. The planner must commit to a deviation *inside* the zone the
monitor is already throttling, but *before* the monitor refuses forward motion
altogether.

Getting this wrong does not announce itself as a crash. The first full-stack
cleaning run had `safety_margin = 0.15`, so the planner rejected only below
0.47 m while the monitor throttled from 1.00 m. Across that half-metre the
planner saw no reason to turn and kept commanding straight ahead, the monitor
scaled the speed down toward its floor, and the robot crept at an obstacle it
never decided to avoid. It covered 0.44% of the floor in 62 seconds with no
error logged anywhere — every node was behaving exactly as written.

Two things made that hard to see, both since fixed:

- The monitor logged its reason whenever the string changed, and the string
  carried the measured distance, so it logged at the full 20 Hz and the real
  transitions were buried. It now logs on a change of *category*.
- `overlapPercent()` counted every re-mark of an already-covered cell. Called
  at 5 Hz, a stalled robot accumulated overlap without bound and reported
  5757%. Each cell now contributes at most one overlap event, which makes the
  figure rate-independent and bounded by 100%. Regression test:
  `CoveragePlanner.OverlapIsRateIndependent`.

The lesson generalises: a speed-scaling safety layer and a path-choosing
planner must be tuned against each other, because a robot that is slowed but
not redirected makes no progress and raises no alarm.

### Path progress is measured by projection, not proximity

Fixing the thresholds above exposed a second stall underneath, with the same
signature: valid commands, no blockage reported, and a robot that circled its
start corner.

`PurePursuitController` advanced `path_index` only while the robot was within
`goal_tolerance` (0.22 m) of `path[path_index]`. But it steers at a lookahead
point 0.55 m away, which with 0.35 m waypoint spacing sits one or two
waypoints further on. The robot therefore cuts every corner and passes the
waypoint it is indexed on at a lateral offset that readily exceeds 0.22 m --
more so when the safety layer or an avoidance manoeuvre pushes it off-line. It
never "reaches" that waypoint, the index sticks, the lookahead search keeps
starting from the stale index, and the robot orbits.

Progress is now monotone: the index advances when the robot is within
tolerance **or** when its projection onto the current segment passes the far
end. Once past a waypoint it stays past it, however wide it went.

This is worth stating as a rule, because the proximity form is the one most
pure-pursuit write-ups show: **a lookahead controller must not gate progress on
reaching the point it is not steering at.** The two distances are independent,
and when the lookahead exceeds the spacing they are guaranteed to disagree.
Regression test: `Controller.IndexAdvancesPastAWaypointPassedWide`, which
reports `index stuck at 0` against the old logic.

### One clearance number, three components

The deepest of the three stalls. Coverage, the local planner and the safety
monitor each had their own idea of how close the robot may come to an
obstacle, and nothing forced them to agree:

| Component | Clearance it used | Effect |
|---|---|---|
| coverage planner | `robot_radius` (0.32 m) | planned lanes 0.32 m from walls |
| local planner | `robot_radius + safety_margin` (0.67 m) | refused to drive within 0.67 m |
| safety monitor | `stop_distance` 0.40 m / `slow_distance` 1.00 m | throttled, then vetoed |

Coverage was emitting lanes the local planner was forbidden to enter -- 127 of
2077 waypoints in a bare 24x16 m room, all of them on the perimeter, which
includes lane 0 where the mission starts. The robot was ordered into a lane it
could not legally occupy on the first move of every mission, and simply sat
there. No error, no blockage, no collision: each component was behaving
exactly as specified.

Raising `safety_margin` from 0.15 to 0.35 to close the gap described above made
this strictly worse, taking the rejection radius from 0.47 m to 0.67 m and
turning perimeter lanes from barely drivable into impossible. A correct fix to
one component silently broke another, because the coupling was never written
down.

Coverage now plans with `planning_clearance`, which must equal the local
planner's `robot_radius + safety_margin`. Both profile YAMLs carry the value
with a comment pointing at the parameter it has to track. The invariant is
enforced by `CoveragePlanner.EveryLaneIsDrivableByTheLocalPlanner`, which
plans a room and asserts that no waypoint lands inside the local planner's
rejection radius.

The general rule: **when two components both encode a physical limit, one of
them must derive it from the other.** Two independently tuned copies of the
same number will drift, and the symptom is not a crash but a robot that does
nothing while every log stays clean.

## Known limitations

- The scan matcher is a brute-force correlative search, coarse-to-fine. It is
  robust and easy to reason about, but a proper multi-resolution branch-and-bound
  or a Ceres-based ICP would be faster on a real 1000-beam sensor.
- Loop closures are found by scan matching against the occupancy map, not by a
  learned place-recognition descriptor, so a genuinely ambiguous environment
  (identical aisles, identical crop rows) relies on the index gap and the
  correction limit rather than on appearance.
- The coverage planner decomposes into horizontal lanes only. A true Boustrophedon
  Cellular Decomposition with critical-point detection would handle non-convex
  rooms with fewer wasted transits.
- The dynamic object classifier is geometric (size, motion, map agreement). It
  cannot tell a stationary person from a bollard, so it errs toward "person" —
  which is the safe error for map integrity, but costs some map completeness.
- `ira_sim` is 2D. Wheel slip is modelled as a velocity scale factor, not
  terrain contact physics. Gazebo covers contact; see docs/simulators.md.
- The pose graph does not deform the map. Optimised keyframe poses are
  published and feed the health supervisor, but the occupancy grid is not
  re-rendered from the corrected trajectory.
- Fault injection exists only in `ira_sim`, so the benchmark matrix runs
  there. Gazebo, Isaac Sim and CARLA are used for geometry, photoreal sensing
  and weather respectively, not for reproducible fault scenarios. The Isaac
  path is the partial exception: odometry error and wheel slip are applied by
  `isaac_bridge.py`, because Isaac's own chassis pose is exact.
