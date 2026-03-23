cmake_minimum_required(VERSION 3.0.2)
project(waypoint_cycle_sender)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  actionlib
  move_base_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(waypoint_cycle_sender_node
  src/waypoint_cycle_sender_node.cpp
)

target_link_libraries(waypoint_cycle_sender_node
  ${catkin_LIBRARIES}
)

install(TARGETS waypoint_cycle_sender_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

