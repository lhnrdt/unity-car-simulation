cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)

add_compile_options(-std=c++17)

find_package(dynamic_reconfigure REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  simulation
  communication
  nav_msgs
  geometry_msgs
  angles
  dynamic_reconfigure
)

generate_dynamic_reconfigure_options(
  cfg/PID.cfg
)

catkin_package(
  CATKIN_DEPENDS simulation roscpp std_msgs communication dynamic_reconfigure
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(dummy_controller_node src/dummy_controller_node.cpp)
add_executable(controller_1 src/controller_1.cpp)
add_executable(nav_goal_car_controller src/nav_goal_car_controller.cpp)
add_executable(nav_goal_to_velocity src/nav_goal_to_velocity.cpp)

target_link_libraries(dummy_controller_node ${catkin_LIBRARIES})
target_link_libraries(controller_1 ${catkin_LIBRARIES})
target_link_libraries(nav_goal_car_controller ${catkin_LIBRARIES})
target_link_libraries(nav_goal_to_velocity ${catkin_LIBRARIES})
