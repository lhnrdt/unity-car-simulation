// This is the entrypoint for the unified traffic light detector node.

#include <ros/ros.h>
#include "perception/config.h"
#include "perception/depth_image_detector.h"
#include "perception/segmentation_detector.h"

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

  SegmentationDetector detector(config, public_nh);

  // CameraInfoManager camera_info_manager;
  // camera_info_manager.subscribe(config, public_nh);
  // DepthImageDetector detector(config, private_nh, camera_info_manager);

  // Enter the ROS event loop
  ros::spin();
  return 0;
}
