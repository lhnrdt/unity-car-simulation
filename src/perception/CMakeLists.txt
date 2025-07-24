cmake_minimum_required(VERSION 3.0.2)
project(perception)
add_compile_options(-std=c++14)
set(OpenCV_DIR "/usr/lib/x86_64-linux-gnu/cmake/opencv4")
find_package(catkin REQUIRED COMPONENTS
  OpenCV 
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  cv_bridge
  image_transport
  tf2
  tf2_ros
  nodelet
  depth_image_proc
  octomap_msgs
  communication
)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
  CATKIN_DEPENDS 
    roscpp 
    std_msgs 
    sensor_msgs 
    geometry_msgs
    cv_bridge
    image_transport
    tf2
    tf2_ros
    nodelet
    depth_image_proc
    octomap_msgs
    communication
  DEPENDS 
    OpenCV 
)

# Install Python scripts
catkin_install_python(PROGRAMS src/depth_zero_to_255.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${cv_bridge_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# Build traffic light detector
#add_executable(traffic_light_detector src/traffic_light_detector.cpp)
#target_link_libraries(traffic_light_detector ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

# Build traffic light detector (debugging version)
add_executable(traffic_light_detector_debug src/traffic_light_detector\ \(debugging\).cpp)
target_link_libraries(traffic_light_detector_debug ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

# Build tf publisher node
add_executable(tf_publisher_node src/tf_publisher_node.cpp)
target_link_libraries(tf_publisher_node ${catkin_LIBRARIES})

# Build car detection node
add_executable(car_detection src/car_detection.cpp)
target_link_libraries(car_detection ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

add_executable(extend_map src/extend_map.cpp)
target_link_libraries(extend_map ${catkin_LIBRARIES})
add_dependencies(extend_map ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

#add_executable(depth_traffic_light_node src/depth_traffic_light_node.cpp)
#target_link_libraries(depth_traffic_light_node ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

add_executable(unified_traffic_light_detector src/unified_traffic_light_detector.cpp)
target_link_libraries(unified_traffic_light_detector ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

