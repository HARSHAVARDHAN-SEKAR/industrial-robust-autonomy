cmake_minimum_required(VERSION 3.8)
project(ira_isaac)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config usd
  DESTINATION share/${PROJECT_NAME}
)

# isaac_bridge.py is a normal ROS 2 node.
# isaac_sim_app.py and sdf_to_usd.py are run directly, the first under Isaac
# Sim's own Python interpreter; they are installed so the paths in the docs
# work from an installed overlay too.
install(
  PROGRAMS
    scripts/isaac_bridge.py
    scripts/isaac_sim_app.py
    scripts/sdf_to_usd.py
    scripts/validate_usd.py
    scripts/export_urdf.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
