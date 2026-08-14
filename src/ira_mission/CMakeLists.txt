cmake_minimum_required(VERSION 3.8)
project(ira_mission)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ira_core REQUIRED)
find_package(ira_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(IRA_DEPS
  rclcpp
  ira_core
  ira_interfaces
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

add_executable(mission_manager_node src/mission_manager_node.cpp)
target_include_directories(mission_manager_node PRIVATE ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(mission_manager_node ${IRA_DEPS})
install(TARGETS mission_manager_node DESTINATION lib/${PROJECT_NAME})

add_executable(safety_monitor_node src/safety_monitor_node.cpp)
target_include_directories(safety_monitor_node PRIVATE ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(safety_monitor_node ${IRA_DEPS})
install(TARGETS safety_monitor_node DESTINATION lib/${PROJECT_NAME})

ament_package()
