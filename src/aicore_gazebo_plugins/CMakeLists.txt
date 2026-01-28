cmake_minimum_required(VERSION 3.5)
project(aicore_gazebo_plugins)

# Default to C++14 (Gazebo classic / ROS2 Foxy friendly)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)

include_directories(
  ${GAZEBO_INCLUDE_DIRS}
)

link_directories(
  ${GAZEBO_LIBRARY_DIRS}
)

add_library(kinematic_fly_plugin SHARED
  src/kinematic_fly_plugin.cc
)

target_link_libraries(kinematic_fly_plugin
  ${GAZEBO_LIBRARIES}
)

# Install plugin library
install(TARGETS kinematic_fly_plugin
  LIBRARY DESTINATION lib
)

ament_package()
