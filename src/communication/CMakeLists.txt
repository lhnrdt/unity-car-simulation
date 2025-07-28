cmake_minimum_required(VERSION 3.0.2)
project(communication)

find_package(catkin REQUIRED COMPONENTS
  std_msgs
  geometry_msgs
  message_generation
  actionlib_msgs
)

add_message_files(
  FILES
  Car.msg
  Cars.msg
  TrafficLight.msg
  TrafficLights.msg
  DrivingState.msg
)

add_service_files(
  FILES
  SetPlannerMode.srv
)

add_action_files(
  FILES
  StartStop.action
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  actionlib_msgs
)

catkin_package(
  CATKIN_DEPENDS std_msgs geometry_msgs message_runtime actionlib_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)