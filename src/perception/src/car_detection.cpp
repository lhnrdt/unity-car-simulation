#include <ros/ros.h>
#include "perception/config.h"
#include "perception/car_detector_core.h"

using namespace perception;

int main(int argc, char** argv) {
  // Initialize ROS
  ros::init(argc, argv, "car_detection");
  ros::NodeHandle node_handle("~");

  // Load parameters
  traffic_light::Config config = traffic_light::Config::fromRos(node_handle);

  // Only instantiate car detector if semantic segmentation is available
  if (config.use_semantic) {
    car_detection::CarDetectorCore detector(config, node_handle);
    ros::spin();
  } else {
    ROS_INFO("Semantic segmentation disabled, car detection node will not run.");
  }

  return 0;
}
