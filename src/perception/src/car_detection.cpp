// car_detection_node.cpp
// This is the entrypoint for the modular car detection node.

#include <ros/ros.h>
#include "perception/Config.h"
#include "perception/CarDetectorCore.h"

using namespace perception;

int main(int argc, char** argv) {
  // Initialize ROS
  ros::init(argc, argv, "car_detection");
  // Use the private namespace (~) so params are loaded under this node's namespace
  ros::NodeHandle node_handle("~");

  // Load parameters
  traffic_light::Config config = traffic_light::Config::fromRos(node_handle);

  // Instantiate the modular car detector core
  carDetection::CarDetectorCore detector(config, node_handle);

  // Enter the ROS event loop
  ros::spin();
  return 0;
}
