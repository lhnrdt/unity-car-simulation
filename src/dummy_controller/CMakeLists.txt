cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)
add_compile_options(-std=c++17)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  simulation
  communication
  //roscpp
  //std_msgs
  nav_msgs
  geometry_msgs
  angles
  
)




catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES dummy_controller
#  CATKIN_DEPENDS mav_msgs roscpp std_msgs
#  DEPENDS system_lib
  CATKIN_DEPENDS simulation roscpp std_msgs communication
)


include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

add_compile_options(-std=c++17)

add_executable(dummy_controller_node src/dummy_controller_node.cpp)
add_executable(nav_goal_car_controller src/nav_goal_car_controller.cpp)
add_executable(nav_goal_to_velocity src/nav_goal_to_velocity.cpp)
target_link_libraries(nav_goal_to_velocity ${catkin_LIBRARIES})
target_link_libraries(dummy_controller_node ${catkin_LIBRARIES})
target_link_libraries(nav_goal_car_controller ${catkin_LIBRARIES})

