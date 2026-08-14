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

if [ -t 1 ]; then
cat <<BANNER

  Industrial Robust SLAM & Coverage Autonomy Platform
  ROS 2 ${ROS_DISTRO}   workspace: /ws   overlay built: ${BUILT}

  1) build      colcon build --symlink-install
  2) source     source install/setup.bash
  3) launch     ros2 launch ira_bringup cleaning_demo.launch.py
                ros2 launch ira_bringup agriculture_demo.launch.py

  faults        ros2 run ira_benchmark fault_injector lidar_dropout on
                ros2 run ira_benchmark fault_injector --scenario kidnapped
  benchmark     src/ira_benchmark/scenarios/run_benchmark.sh cleaning
  tests         colcon test --packages-select ira_core && colcon test-result --verbose

BANNER
fi

exec "$@"
