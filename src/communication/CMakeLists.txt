cmake_minimum_required(VERSION 3.0.2)
project(communication)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  geometry_msgs
  message_generation
)

add_message_files(
  FILES
  Car.msg
  Cars.msg
  Path.msg
  TrafficLight.msg
  DrivingState.msg
  TrajectoryPoint.msg
  Trajectory.msg
)

add_service_files(
  FILES
  reset_planner.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS std_msgs geometry_msgs message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
) 