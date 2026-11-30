cmake_minimum_required(VERSION 3.8)
project(ira_slam)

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
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(IRA_DEPS
  rclcpp
  ira_core
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
)

# ---------------------------------------------------------------------------
# GTSAM is OPTIONAL. Found -> iSAM2 back end. Absent -> the built-in
# ira_core::PoseGraph2D optimiser. The build must never fail for want of it.
# ---------------------------------------------------------------------------
find_package(GTSAM QUIET)

add_executable(pose_graph_node src/pose_graph_node.cpp)
target_include_directories(pose_graph_node PRIVATE ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(pose_graph_node ${IRA_DEPS})

if(GTSAM_FOUND)
  message(STATUS
    "ira_slam: GTSAM ${GTSAM_VERSION} found -- building with the iSAM2 back end")
  target_compile_definitions(pose_graph_node PRIVATE IRA_HAVE_GTSAM)
  target_include_directories(pose_graph_node PRIVATE ${GTSAM_INCLUDE_DIR})
  target_link_libraries(pose_graph_node gtsam)
else()
  message(STATUS
    "ira_slam: GTSAM not found -- building with the built-in Gauss-Newton "
    "optimiser. Install libgtsam-dev (or build GTSAM from source) for iSAM2.")
endif()

install(TARGETS pose_graph_node DESTINATION lib/${PROJECT_NAME})

ament_package()
