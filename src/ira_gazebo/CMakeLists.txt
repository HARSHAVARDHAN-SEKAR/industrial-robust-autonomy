cmake_minimum_required(VERSION 3.8)
project(ira_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds urdf launch config
  DESTINATION share/${PROJECT_NAME}
)

# Python nodes shipped from an ament_cmake package: installed as programs so
# `ros2 run ira_gazebo world_to_map.py` works without a second build type.
install(
  PROGRAMS scripts/world_to_map.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
