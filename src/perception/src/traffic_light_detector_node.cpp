// perception_node.cpp
// This is the entrypoint for the unified traffic light detector node.

#include <ros/ros.h>
#include "perception/Config.h"
#include "perception/DepthImageDetector.h"
#include "perception/SegmentationDetector.h"

using namespace perception::traffic_light;

int main(int argc, char** argv) {
  // Initialize ROS
  ros::init(argc, argv, "unified_perception");
  // Use the private namespace (~) so params are loaded under this node's namespace
  ros::NodeHandle private_nh("~");
  // Use a global handle for camera info subscriptions
  ros::NodeHandle public_nh;

  // Load parameters
  Config config = Config::fromRos(private_nh);

  // TODO: make this selction work

  // Instantiate the correct detector based on the 'use_semantic' flag
  // if (config.use_semantic) {
  // Segmentation-based detection: RGB + semantic (+ optional depth)
  SegmentationDetector detector(config, public_nh);
  // } else {
  // Depth-based detection: synchronized RGB-left, RGB-right, and depth
  // CameraInfoManager camera_info_manager;
  // camera_info_manager.subscribe(config, public_nh);
  // DepthImageDetector detector(config, private_nh, camera_info_manager);
  // }

  // Enter the ROS event loop
  ros::spin();
  return 0;
}
