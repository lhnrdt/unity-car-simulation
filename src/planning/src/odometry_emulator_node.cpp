#include <nav_msgs/Odometry.h>
#include <planning/odometry_emulator_node.h>
#include <ros/ros.h>
#include <tf/transform_listener.h>

// Constructor: initialize publisher and parameters
OdometryEmulatorNode::OdometryEmulatorNode(const std::string& parent_frame, const std::string& child_frame,
                                           const std::string& odom_topic, double publish_rate)
    : nh_(), tf_listener_(), parent_frame_(parent_frame), child_frame_(child_frame), rate_(publish_rate) {
  odom_pub_ = nh_.advertise<nav_msgs::Odometry>(odom_topic, 10);
}

// Spin method: wait for transforms and publish odometry in a loop
void OdometryEmulatorNode::spin() {
  ROS_DEBUG("Waiting for valid time...");
  while (ros::ok() && ros::Time::now().toSec() == 0.0) {
    ros::Duration(0.1).sleep();
  }
  ROS_DEBUG("Valid time received. Waiting for transform from %s to %s...", parent_frame_.c_str(), child_frame_.c_str());
  try {
    tf_listener_.waitForTransform(parent_frame_, child_frame_, ros::Time(0), ros::Duration(5.0));
    ROS_INFO("Transform available. Starting odometry publishing.");
  } catch (tf::TransformException& ex) {
    ROS_ERROR("Timeout waiting for transform: %s", ex.what());
    return;
  }
  while (nh_.ok()) {
    tf::StampedTransform transform;
    try {
      tf_listener_.lookupTransform(parent_frame_, child_frame_, ros::Time(0), transform);
    } catch (tf::TransformException& ex) {
      ROS_WARN("%s", ex.what());
      ros::Duration(0.1).sleep();
      continue;
    }
    nav_msgs::Odometry odom;
    odom.header.stamp = ros::Time::now();
    odom.header.frame_id = parent_frame_;
    odom.child_frame_id = child_frame_;

    // get the position and orientation directly from the transform
    odom.pose.pose.position.x = transform.getOrigin().x();
    odom.pose.pose.position.y = transform.getOrigin().y();
    odom.pose.pose.position.z = transform.getOrigin().z();
    odom.pose.pose.orientation.x = transform.getRotation().x();
    odom.pose.pose.orientation.y = transform.getRotation().y();
    odom.pose.pose.orientation.z = transform.getRotation().z();
    odom.pose.pose.orientation.w = transform.getRotation().w();
    // velocities left zero
    odom.twist.twist.linear.x = 0.0;
    odom.twist.twist.angular.z = 0.0;
    odom_pub_.publish(odom);
    rate_.sleep();
  }
}

// Main: initialize ROS and run node
int main(int argc, char** argv) {
  ros::init(argc, argv, "tf_to_odom_node");
  OdometryEmulatorNode node;
  node.spin();
  return 0;
}
