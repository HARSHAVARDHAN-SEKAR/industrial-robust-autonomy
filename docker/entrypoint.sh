#!/usr/bin/env bash
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
set -e

source "/opt/ros/${ROS_DISTRO}/setup.bash"

if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
  BUILT="yes"
else
  BUILT="no"
fi

# Report what the optional back ends actually are in THIS container, rather
# than what the docs hope they are.
if ls /usr/local/lib/libgtsam.so* >/dev/null 2>&1 || \
   ls /usr/lib/*/libgtsam.so*     >/dev/null 2>&1; then
  GTSAM="yes (iSAM2 back end)"
else
  GTSAM="no (built-in Gauss-Newton optimiser)"
fi
{ command -v gz >/dev/null 2>&1 || command -v ign >/dev/null 2>&1; } && GAZEBO="yes" || GAZEBO="no"
python3 -c "import carla" >/dev/null 2>&1 && CARLA="client installed" || CARLA="client not installed"
python3 -c "from pxr import Usd" >/dev/null 2>&1 && USD="yes (SDF->USD converter ready)" || USD="no"

if [ -t 1 ]; then
cat <<BANNER

  Industrial Robust SLAM & Coverage Autonomy Platform
  ROS 2 ${ROS_DISTRO}   workspace: /ws   overlay built: ${BUILT}

  GTSAM:  ${GTSAM}
  Gazebo: ${GAZEBO}
  USD:    ${USD}
  CARLA:  ${CARLA}

  1) build      colcon build --symlink-install
  2) source     source install/setup.bash
  3) launch     ros2 launch ira_bringup cleaning_demo.launch.py
                ros2 launch ira_bringup agriculture_demo.launch.py

  gazebo        ros2 launch ira_gazebo gazebo.launch.py profile:=cleaning
                ros2 launch ira_gazebo gazebo.launch.py profile:=agriculture
  isaac         ros2 launch ira_isaac isaac.launch.py profile:=cleaning
                (run isaac_sim_app.py on the HOST under isaacsim/python.sh)
  carla         ros2 launch ira_carla carla.launch.py weather:=storm_rolls_in

  faults        ros2 run ira_benchmark fault_injector lidar_dropout on
                ros2 run ira_benchmark fault_injector --scenario kidnapped
  benchmark     src/ira_benchmark/scenarios/run_benchmark.sh cleaning
  tests         colcon test --packages-select ira_core && colcon test-result --verbose

BANNER
fi

exec "$@"
