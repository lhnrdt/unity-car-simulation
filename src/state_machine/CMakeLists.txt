cmake_minimum_required(VERSION 3.0.2)
project(state_machine)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  communication
  actionlib
  control
  message_runtime
  trajectory_planner
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs communication actionlib control message_runtime trajectory_planner
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# State machine node
add_executable(state_machine_node src/state_machine_node.cpp)
target_link_libraries(state_machine_node ${catkin_LIBRARIES})