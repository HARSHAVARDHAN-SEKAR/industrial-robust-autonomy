cmake_minimum_required(VERSION 3.8)
project(ira_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ira_core test/test_core.cpp)
  if(TARGET test_ira_core)
    target_include_directories(test_ira_core PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${EIGEN3_INCLUDE_DIR}
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_dependencies(Eigen3)
ament_package()
