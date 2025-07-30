cmake_minimum_required(VERSION 3.0.2)
project(autopilot)

find_package(catkin REQUIRED COMPONENTS
  robot_state_publisher
  xacro
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  nodelet
  depth_image_proc
  pcl_ros
  image_transport
  cv_bridge
  tf
  perception
  planning
  control
  simulation
  octomap_server
  move_base
  pointcloud_to_laserscan
  topic_tools
  rviz
  communication
)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs sensor_msgs geometry_msgs nav_msgs nodelet depth_image_proc pcl_ros image_transport cv_bridge tf perception planning control simulation octomap_server move_base pointcloud_to_laserscan topic_tools rviz communication robot_state_publisher xacro
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)
