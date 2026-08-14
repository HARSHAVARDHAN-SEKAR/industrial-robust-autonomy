cmake_minimum_required(VERSION 3.8)
project(ira_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationSignals.msg"
  "msg/LocalizationHealth.msg"
  "msg/MissionStatus.msg"
  "msg/CoverageStatus.msg"
  "msg/RowStatus.msg"
  "srv/InjectFault.srv"
  "srv/Relocalize.srv"
  "srv/MissionCommand.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
