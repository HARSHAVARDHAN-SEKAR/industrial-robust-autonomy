cmake_minimum_required(VERSION 3.8)
project(ira_sim)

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
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(IRA_DEPS
  rclcpp
  ira_core
  ira_interfaces
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
)

add_executable(world_sim_node src/world_sim_node.cpp)
target_include_directories(world_sim_node PRIVATE ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(world_sim_node ${IRA_DEPS})
install(TARGETS world_sim_node DESTINATION lib/${PROJECT_NAME})

ament_package()
