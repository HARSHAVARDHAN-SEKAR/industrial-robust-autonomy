# Simulators

Three simulators, one autonomy stack, zero autonomy code changes between them.

| | `ira_sim` (built-in) | Gazebo (gz-sim) | CARLA |
|---|---|---|---|
| Package | `ira_sim` | `ira_gazebo` | `ira_carla` |
| Needs a GPU | no | helps | yes |
| Runs in CI | **yes** | no | no |
| Physics | 2D unicycle | rigid body | vehicle dynamics |
| Sensors | raycast LiDAR, IMU, GNSS, odom | gpu_lidar, IMU, NavSat, RGBD | 3D LiDAR, IMU, GNSS, cameras |
| Exact fault injection | **yes, 11 faults** | no | no |
| Weather / lighting | no | static | **yes, the reason it is here** |
| Best for | reproducible benchmarks, CI | geometry, contact, 3D | outdoor perception degradation |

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

## 3. CARLA — outdoor perception degradation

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

## 4. Real hardware

The same contract applies. Replace the simulator with your drivers, publish a
latched `/map_prior` from a previous mapping session, and confirm the LiDAR
frame is called `base_scan` (or retarget it in the xacro). Launch with
`sim:=none`. Nothing else changes.
