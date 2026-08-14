# Simulators

## Why a custom simulator is the default

`ira_sim` is a headless 2D simulator: grid-raycast LiDAR, unicycle dynamics,
noisy wheel odometry, gyro that measures true body rate, GNSS with configurable
covariance, and moving actors.

It exists for three reasons:

1. **The whole stack runs in one container with no GPU.** CI builds the workspace
   and runs a 45-second end-to-end mission on a standard GitHub runner.
2. **Faults are exact and reproducible.** "65% wheel slip starting at t=10 s" is
   a service call, not a physics-engine tuning exercise.
3. **It proves the autonomy is simulator independent.** Nothing above `ira_sim`
   knows what is producing the sensor data.

What it deliberately does not model: 3D geometry, wheel-terrain contact physics,
photorealistic camera imagery, sensor timing jitter. If you need those, bridge to
one of the following — no autonomy code changes.

## The contract

Any simulator can replace `ira_sim` by providing:

| Direction | Topic | Type |
|---|---|---|
| out | `/scan` | `sensor_msgs/LaserScan` in frame `base_scan` |
| out | `/imu` | `sensor_msgs/Imu` in frame `imu_link`, `angular_velocity.z` = true body rate |
| out | `/odom` | `nav_msgs/Odometry`, frame `odom` → `base_link`, **plus the TF** |
| out | `/gnss/odom` | `nav_msgs/Odometry` in `map` (outdoor profile only) |
| out | `/map_prior` | `nav_msgs/OccupancyGrid`, latched (transient local) |
| out | `/ground_truth` | `nav_msgs/Odometry` (benchmark only; not consumed by autonomy) |
| out | `/joint_states` | `sensor_msgs/JointState` for `left_wheel_joint`, `right_wheel_joint` |
| in | `/cmd_vel` | `geometry_msgs/Twist` |

`map` → `odom` is owned by `ira_localization` and must **not** be published by
the simulator.

## Gazebo (Ignition / gz-sim)

```bash
apt-get install -y ros-humble-ros-gz-sim ros-humble-ros-gz-bridge
```

Add `<gazebo>` sensor blocks to the xacro (`gpu_lidar`, `imu`, `navsat`), spawn
with `ros_gz_sim create`, and bridge:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist
```

Then launch the stack without the simulator node:

```bash
ros2 launch ira_bringup autonomy.launch.py profile:=cleaning
# ... having removed the world_sim Node, or set an argument to skip it
```

You still need a `/map_prior` publisher — `nav2_map_server` with a saved map
works, as long as it is latched.

Fault injection is not available through the Gazebo path unless you reimplement
`/sim/inject_fault` against Gazebo's own service API. This is the main practical
reason the benchmark uses `ira_sim`.

## CARLA

CARLA is the right choice for the agricultural profile when you need real camera
imagery, weather and lighting. Use `carla-ros-bridge`, then remap:

| CARLA topic | Stack topic |
|---|---|
| `/carla/ego_vehicle/lidar` | `/scan` (needs a `PointCloud2` → `LaserScan` reduction) |
| `/carla/ego_vehicle/imu` | `/imu` |
| `/carla/ego_vehicle/odometry` | `/odom` |
| `/carla/ego_vehicle/gnss` | `/gnss/odom` (after geodetic → ENU conversion) |

CARLA publishes 3D LiDAR, so insert `pointcloud_to_laserscan` between the bridge
and `/scan` and keep the height band tight around the sensor plane.

## Real hardware

The same contract applies. Replace the simulator with your drivers, publish a
latched `/map_prior` from a previous mapping session, and confirm the LiDAR frame
is called `base_scan` (or retarget it in the xacro). Nothing else changes.
