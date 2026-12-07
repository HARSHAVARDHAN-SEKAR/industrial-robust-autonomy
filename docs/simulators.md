# Simulators

Four simulators, one autonomy stack, zero autonomy code changes between them.

| | `ira_sim` (built-in) | Gazebo (gz-sim) | Isaac Sim | CARLA |
|---|---|---|---|---|
| Package | `ira_sim` | `ira_gazebo` | `ira_isaac` | `ira_carla` |
| Needs a GPU | no | helps | **RTX, required** | yes |
| Runs in CI | **yes** | no | no | no |
| Physics | 2D unicycle | rigid body | PhysX 5, GPU | vehicle dynamics |
| Sensors | raycast LiDAR, IMU, GNSS, odom | gpu_lidar, IMU, NavSat, RGBD | RTX LiDAR, IMU, RGBD | 3D LiDAR, IMU, GNSS, cameras |
| Exact fault injection | **yes, 11 faults** | no | odometry and slip only | no |
| Weather / lighting | no | static | ray-traced | **yes, the reason it is here** |
| Best for | reproducible benchmarks, CI | geometry, contact, 3D | photoreal sensing, GPU physics | outdoor perception degradation |

## The contract

Everything above the simulator consumes these topics and nothing else. This is
why `ira_bringup/launch/autonomy.launch.py` takes a `sim` argument and the
autonomy nodes take none.

| Direction | Topic | Type | Frame |
|---|---|---|---|
| out | `/scan` | `sensor_msgs/LaserScan` | `base_scan` |
| out | `/imu` | `sensor_msgs/Imu` | `imu_link`, `angular_velocity.z` = true body rate |
| out | `/odom` | `nav_msgs/Odometry` | `odom` → `base_link`, **plus the TF** |
| out | `/gnss/odom` | `nav_msgs/Odometry` | `map`, outdoor profile only |
| out | `/map_prior` | `nav_msgs/OccupancyGrid` | `map`, **latched** (transient local) |
| out | `/ground_truth` | `nav_msgs/Odometry` | benchmark only, no autonomy node reads it |
| out | `/joint_states` | `sensor_msgs/JointState` | `left_wheel_joint`, `right_wheel_joint` |
| in | `/cmd_vel` | `geometry_msgs/Twist` | from `safety_monitor`, the only publisher |

The `sim` launch argument selects the source: `builtin`, `gazebo`, `isaac`,
`carla` or `none`.

`map` → `odom` belongs to `ira_localization` and must **not** be published by
any simulator.

---

## 1. Built-in (`ira_sim`) — the default

```bash
ros2 launch ira_bringup cleaning_demo.launch.py
ros2 launch ira_bringup agriculture_demo.launch.py
```

A headless 2D simulator: grid-raycast LiDAR, unicycle dynamics, noisy wheel
odometry, a gyro measuring true body rate, GNSS with configurable covariance,
and moving actors.

It is the default for three reasons:

1. **The whole stack runs in one container with no GPU**, so CI builds the
   workspace and runs a real 45-second mission on a standard runner.
2. **Faults are exact and reproducible.** "65% wheel slip starting at t = 10 s"
   is a service call, not a physics-tuning exercise. All 11 faults live here;
   see [faults.md](faults.md).
3. **It proves the autonomy is simulator independent** — which the two
   sections below then demonstrate rather than assert.

It deliberately does not model 3D geometry, wheel-terrain contact, camera
imagery, or sensor timing jitter. That is what the other two are for.

---

## 2. Gazebo (gz-sim) — geometry and contact

```bash
ros2 launch ira_gazebo gazebo.launch.py profile:=cleaning
ros2 launch ira_gazebo gazebo.launch.py profile:=agriculture
ros2 launch ira_gazebo gazebo.launch.py profile:=cleaning headless:=true
```

### Worlds

- **`warehouse.sdf`** — 24 × 16 m, walls, five shelf aisles, three pillars,
  four *non-static* pallets and a charging dock. 18 models.
- **`crop_field.sdf`** — 40 × 24 m, 16 crop rows at 1.2 m spacing, 823 plants
  with 12% randomly missing, and a parked tractor blocking row 6.

The field is built as **one static model per row** rather than one model per
plant. 823 separate models is the difference between a world gz-sim loads in a
second and one that takes minutes.

### What the Gazebo path adds, and nothing else

- `gz sim` running the matching world
- the robot spawned from `*_gazebo.urdf.xacro` — the **same** kinematics from
  `ira_description` plus gz sensor and drive plugins, never a second copy of
  the robot
- `ros_gz_bridge` with `config/bridge_*.yaml`, which is the contract above
  written in the bridge's own language
- `world_to_map.py`, because gz-sim has no notion of "the map the robot was
  given beforehand" — it rasterises the SDF into a latched `/map_prior`, and
  **deliberately omits a fraction of the non-static models** (`prior_map_drift`,
  default 0.6) so the lifelong mapping layer has real work rather than a
  synthetic demo
- `gnss_to_odom.py` on the agriculture profile, because gz publishes a
  `NavSatFix` and the stack consumes an `Odometry` in ENU

### Caveat worth stating plainly

**Fault injection is not available on the Gazebo path.** `/sim/inject_fault` is
implemented by `ira_sim`. Reproducing it against Gazebo would mean
reimplementing eleven faults against gz's own service API. That is the single
practical reason the benchmark matrix runs on the built-in simulator.

---

## 3. Isaac Sim — photoreal sensing on GPU physics

Isaac Sim brings two things the others do not: an RTX-raytraced LiDAR that
models beam physics rather than casting rays through a grid, and PhysX 5
running on the GPU, so a crop field of 823 colliders simulates at real time.

```bash
# terminal 1 -- Isaac Sim, under ITS OWN Python (needs an RTX GPU)
~/isaacsim/python.sh src/ira_isaac/scripts/isaac_sim_app.py --profile cleaning
~/isaacsim/python.sh src/ira_isaac/scripts/isaac_sim_app.py --profile agriculture
~/isaacsim/python.sh src/ira_isaac/scripts/isaac_sim_app.py --profile cleaning --headless

# terminal 2 -- the ROS side
ros2 launch ira_isaac isaac.launch.py profile:=cleaning
```

Two terminals because Isaac Sim is a standalone application with its own
Python interpreter, not a ROS node. That split is the main practical
difference from the Gazebo path.

### The worlds are converted, not re-authored

`scripts/sdf_to_usd.py` turns the SDF worlds into USD stages:

```bash
python3 src/ira_isaac/scripts/sdf_to_usd.py \
  --world src/ira_gazebo/worlds/warehouse.sdf \
  --out src/ira_isaac/usd/warehouse.usda
```

| | Static colliders | Dynamic rigid bodies |
|---|---|---|
| `warehouse.usda` | 13 | 4 pallets |
| `crop_field.usda` | 824 | 0 |

The SDF stays the single source of truth for scene geometry, which now has
three consumers: Gazebo, Isaac Sim, and the occupancy prior that
`world_to_map.py` rasterises. A geometry fix is made once. The converter runs
on `pip install usd-core` alone — it does not need Isaac Sim — so the stages
are regenerable and verifiable anywhere.

The converter preserves the Z-up axis and metres-per-unit (get either wrong
and Isaac silently applies a 100x centimetre scale), marks non-static SDF
models as dynamic rigid bodies with mass so the robot can push a pallet, and
copies the SDF's geodetic datum onto the stage so the GNSS bridge does not
need a second hard-coded copy.

### The robot is imported, not re-modelled

`isaac_sim_app.py` expands the same xacro `ira_description` ships and feeds it
to Isaac's URDF importer. There is no Isaac-specific robot model to drift out
of sync.

One wrinkle solved along the way: xacro only resolves `$(find pkg)` when
ament is importable, and Isaac's Python usually has neither ament nor ROS. The
script resolves those substitutions itself before expanding, which is what
lets the description stay shared.

### Odometry noise is added on purpose

Isaac's computed chassis pose is **exact**. Handing that to the stack would
leave localization with nothing to estimate and the health supervisor nothing
to supervise — every run would look flawless for the wrong reason.

So Isaac publishes the exact pose on a private `/isaac/odom`, and
`isaac_bridge.py` derives:

- `/ground_truth` — the exact pose, benchmark only
- `/odom` + its TF — the same pose with integrated wheel-odometry error, using
  the same model and the same per-profile noise values as `ira_sim`, so runs
  are comparable between the two
- `/gnss/fix` — a geodetic fix from the true pose, converted to `/gnss/odom`
  by the same `gnss_to_odom.py` the Gazebo and CARLA paths use

The error integrates rather than jitters: measured over a 5x5 m square loop it
produces about 0.2 m of closure error — which is precisely what the pose graph
exists to correct. `wheel_slip` in the config makes the wheels over-report by
`1/(1-slip)`, reproducing the slip fault without touching the simulator.

### Self-check

Everything verifiable without a GPU is verifiable:

```bash
python3 src/ira_isaac/scripts/isaac_sim_app.py --profile cleaning --self-check
```

It validates the USD stage (up axis, units, physics scene, collider and
rigid-body counts, ground collision), expands and checks the URDF (required
frames present, wheel joints continuous and correctly named), and prints the
OmniGraph it would build. It exits non-zero on any problem.

### Honest limitations

- **Isaac Sim is not in the Docker image.** It is a multi-gigabyte RTX
  application installed on the host. Nothing else in the workspace needs it,
  and `sdf_to_usd.py` needs only `usd-core`.
- **The OmniGraph wiring has not been run against a live Isaac install.**
  Isaac renamed its extensions and node types in 4.5 (`omni.isaac.*` became
  `isaacsim.*`); every renamed identifier is collected in the `NODE_TYPES`
  table at the top of `isaac_sim_app.py`, tried newest-first, so adapting to
  another release is a table edit rather than a hunt through the graph code.
  Expect to touch it on first run.
- **Fault injection is limited to odometry error and wheel slip**, both
  applied in `isaac_bridge.py`. The other nine faults live in `ira_sim`.
- The USD stages are box geometry converted from SDF, so Isaac's rendering
  fidelity is available but not yet used — there are no detailed meshes or
  materials beyond flat colours.

## 4. CARLA — outdoor perception degradation

This is the one job neither other simulator can do: degrade perception the way
real weather does. Rain scatters LiDAR returns, fog cuts range, a low sun
washes out a camera. No synthetic fault flag reproduces that.

```bash
# 1. CARLA server, on the host (needs a GPU):
./CarlaUE4.sh -quality-level=Epic

# 2. carla_ros_bridge with an ego vehicle:
ros2 launch carla_ros_bridge carla_ros_bridge_with_example_ego_vehicle.launch.py

# 3. this stack:
ros2 launch ira_carla carla.launch.py weather:=storm_rolls_in
```

### Weather scenarios

| Scenario | Duration | Sequence |
|---|---|---|
| `clear` | 600 s | clear noon |
| `storm_rolls_in` | 230 s | clear → cloudy → light rain → heavy rain → wet → clear |
| `fog_bank` | 210 s | clear → fog → dense fog → fog → clear |
| `day_to_night` | 135 s | clear → sunset glare → night |
| `worst_case` | 185 s | cloudy → heavy rain → dense fog → sunset glare → wet |

The active preset is published on `/carla/weather` and recorded by the metrics
collector in both the timeseries and the run summary (`weather_seconds`), so a
run can correlate the localization health score **against the conditions that
caused it** rather than against a synthetic fault flag. That correlation is the
deliverable of the CARLA path.

### The adaptation layer

`carla_bridge_node.py` is the only place in the repository that knows CARLA's
topic names:

| CARLA | → | Stack |
|---|---|---|
| `/carla/<role>/lidar` (`PointCloud2`) | → | `/scan` (`LaserScan`) |
| `/carla/<role>/imu` | → | `/imu` |
| `/carla/<role>/odometry` | → | `/odom` + TF |
| `/carla/<role>/gnss` | → | `/gnss/fix` → `gnss_to_odom` → `/gnss/odom` |

The 3D → 2D reduction keeps a tight height band around the sensor plane
(`z_min`/`z_max`, default ±0.35 m) and takes the nearest return per bearing.
Too wide a band and the ground plane and overhanging foliage both become
obstacles. This is what `pointcloud_to_laserscan` does; it is implemented here
so the package has one fewer hard dependency, and it is unit-tested.

### Honest limitations

- The CARLA **server is not in the Docker image**. It is a multi-gigabyte GPU
  application; it runs on the host and the container talks to it over the
  network. Only the Python client API is installed.
- `carla_ros_bridge` owns the ego vehicle, so unlike the Gazebo path this
  launch does not spawn the robot. CARLA's vehicles are cars, not
  differential-drive field robots — the dynamics are a car's.
- CARLA has no crop rows. It exercises localization under degraded perception;
  it does not exercise row following.
- If the CARLA Python API is missing or the server is unreachable,
  `weather_scenario.py` logs a warning and runs in announce-only mode rather
  than crashing the stack.

---

## 5. Real hardware

The same contract applies. Replace the simulator with your drivers, publish a
latched `/map_prior` from a previous mapping session, and confirm the LiDAR
frame is called `base_scan` (or retarget it in the xacro). Launch with
`sim:=none`. Nothing else changes.
