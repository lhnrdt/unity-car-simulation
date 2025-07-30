cmake_minimum_required(VERSION 3.0.2)
cmake_policy(SET CMP0048 NEW)
project(planning VERSION 0.0.0)

find_package(catkin REQUIRED COMPONENTS
  costmap_2d
  geometry_msgs
  nav_msgs
  roscpp
  teb_local_planner
  tf
  communication
  roslib
  message_generation
  pluginlib  # for exporting costmap_2d plugins
)

find_package(yaml-cpp REQUIRED)
find_package(pluginlib REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS costmap_2d geometry_msgs nav_msgs roscpp teb_local_planner tf communication roslib message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# Add waypoint_publisher_node executable
add_executable(waypoint_publisher_node src/waypoint_publisher_node.cpp)

# Add odometry_emulator_node executable
add_executable(odometry_emulator_node src/odometry_emulator_node.cpp)

# Add planner_mode_handler_node executable
add_executable(planner_mode_handler_node src/planner_mode_handler_node.cpp)

target_link_libraries(planner_mode_handler_node
  ${catkin_LIBRARIES}
  yaml-cpp
)

add_executable(map_publisher_node src/map_publisher_node.cpp)
target_link_libraries(map_publisher_node
  ${catkin_LIBRARIES}
)



add_dependencies(waypoint_publisher_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_dependencies(odometry_emulator_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_dependencies(planner_mode_handler_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


target_link_libraries(waypoint_publisher_node
  ${catkin_LIBRARIES}
)

target_link_libraries(odometry_emulator_node
  ${catkin_LIBRARIES}
)

## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)
