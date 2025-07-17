cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)
add_compile_options(-std=c++17)

#find_package(dynamic_reconfigure REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  simulation
  communication
  nav_msgs
  geometry_msgs
  angles
  
)


# generate_dynamic_reconfigure_options(
#   cfg/PidSteering.cfg
# )


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES dummy_controller
#  CATKIN_DEPENDS mav_msgs roscpp std_msgs
#  DEPENDS system_lib
  CATKIN_DEPENDS simulation roscpp std_msgs communication
  #DEPENDS dynamic_reconfigure
)


include_directories(
# include
  ${catkin_INCLUDE_DIRS}
  #${dynamic_reconfigure_INCLUDE_DIRS}
)


add_executable(dummy_controller_node src/dummy_controller_node.cpp)
add_executable(controller_1 src/controller_1.cpp)
add_executable(nav_goal_car_controller src/nav_goal_car_controller.cpp)
add_executable(nav_goal_to_velocity src/nav_goal_to_velocity.cpp)
target_link_libraries(nav_goal_to_velocity ${catkin_LIBRARIES})
target_link_libraries(controller_1 ${catkin_LIBRARIES})
target_link_libraries(dummy_controller_node ${catkin_LIBRARIES})
target_link_libraries(nav_goal_car_controller ${catkin_LIBRARIES})

