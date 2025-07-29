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
# Perception core library (shared by multiple nodes)
add_library(${PROJECT_NAME}_core
  src/segmentation_detector.cpp
  src/depth_image_detector.cpp
  src/traffic_light_image_classifier.cpp
  src/camera_info_manager.cpp
  src/car_detector_core.cpp
  src/image_to_world_projector.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC include)
target_link_libraries(${PROJECT_NAME}_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

# Build the traffic_light_detector node
add_executable(traffic_light_detector_node src/traffic_light_detector_node.cpp)
target_link_libraries(traffic_light_detector_node
  ${PROJECT_NAME}_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)


# Build car detection node
add_executable(car_detection src/car_detection.cpp)
target_link_libraries(car_detection
  ${PROJECT_NAME}_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

