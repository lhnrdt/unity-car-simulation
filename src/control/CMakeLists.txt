cmake_minimum_required(VERSION 3.0.2)
project(control)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  simulation
  message_generation
  dynamic_reconfigure
  tf
  communication
)

find_package(dynamic_reconfigure REQUIRED)
generate_dynamic_reconfigure_options(
  cfg/PID.cfg
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES PID
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs message_runtime dynamic_reconfigure simulation tf
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(PID src/PID.cpp)
target_include_directories(PID PUBLIC include)
target_link_libraries(PID ${catkin_LIBRARIES})

add_executable(car_controller_node src/car_controller_node.cpp)

add_dependencies(car_controller_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_gencfg)

target_link_libraries(car_controller_node
  ${catkin_LIBRARIES}
  PID
)

install(DIRECTORY include/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)
install(TARGETS PID
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)
