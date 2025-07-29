#ifndef PLANNING_ODOMETRY_EMULATOR_NODE_H
#define PLANNING_ODOMETRY_EMULATOR_NODE_H

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf/transform_listener.h>

// Node that listens to a transform and publishes corresponding odometry messages
class OdometryEmulatorNode {
 public:
  // Constructor initializes publisher, transform listener, and parameters
  OdometryEmulatorNode(const std::string& parent_frame = "world", const std::string& child_frame = "OurCar/INS",
                       const std::string& odom_topic = "odom", double publish_rate = 10.0);

  // Start publishing odometry in a loop
  void spin();

 private:
  ros::NodeHandle nh_;
  ros::Publisher odom_pub_;
  tf::TransformListener tf_listener_;
  std::string parent_frame_;
  std::string child_frame_;
  ros::Rate rate_;
};

#endif  // PLANNING_ODOMETRY_EMULATOR_NODE_H
