cmake_minimum_required(VERSION 3.0.2)
project(communication)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  geometry_msgs
  actionlib_msgs
  message_generation
)

add_message_files(
  FILES
  Object.msg
  ObjectArray.msg
  TrafficLightState.msg
  Path.msg
  Trajectory.msg
)

add_service_files(
  FILES
  reset_planner.srv
)

add_action_files(
  FILES
  FollowTrajectory.action
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  actionlib_msgs
)

catkin_package(
  CATKIN_DEPENDS std_msgs geometry_msgs actionlib_msgs message_runtime
) 