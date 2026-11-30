cmake_minimum_required(VERSION 3.8)
project(ira_carla)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/carla_bridge_node.py
    scripts/weather_scenario.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
