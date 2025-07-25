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
  ros::NodeHandle node_handle("~");

  // Load parameters
  Config config = Config::fromRos(node_handle);

  // Instantiate the correct detector based on the 'use_semantic' flag
  // if (config.use_semantic) {
  // Segmentation-based detection: RGB + semantic (+ optional depth)
  SegmentationDetector detector(config, node_handle);
  // } else {
  //   // Depth-based detection: synchronized RGB-left, RGB-right, and depth
  //   CameraInfoManager camera_info_manager;
  //   camera_info_manager.subscribe(config, node_handle);
  //   DepthImageDetector detector(config, node_handle, camera_info_manager);
  // }

  // Enter the ROS event loop
  ros::spin();
  return 0;
}
