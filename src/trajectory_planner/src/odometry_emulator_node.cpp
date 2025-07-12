#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf/transform_listener.h>

int main(int argc, char** argv) {
  ros::init(argc, argv, "tf_to_odom_node");
  ros::NodeHandle nh;
  ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 10);
  tf::TransformListener tf_listener;

  // Wait for valid time (important for simulation)
  ROS_INFO("Waiting for valid time...");
  while (ros::ok() && ros::Time::now().toSec() == 0.0) {
    ros::Duration(0.1).sleep();
  }

  ROS_INFO("Valid time received. Waiting for transform from world to OurCar/INS...");
  // Wait for the transform to become available
  try {
    tf_listener.waitForTransform("world", "OurCar/INS", ros::Time(0), ros::Duration(5.0));
    ROS_INFO("Transform available. Starting odometry publishing.");
  } catch (tf::TransformException& ex) {
    ROS_ERROR("Timeout waiting for transform: %s", ex.what());
    return 1;
  }

  ros::Rate rate(30.0);
  while (nh.ok()) {
    tf::StampedTransform transform;
    try {
      tf_listener.lookupTransform("world", "OurCar/INS", ros::Time(0), transform);
    } catch (tf::TransformException& ex) {
      ROS_WARN("%s", ex.what());
      ros::Duration(0.1).sleep();
      continue;
    }

    nav_msgs::Odometry odom;
    odom.header.stamp = ros::Time::now();
    odom.header.frame_id = "world";
    odom.child_frame_id = "OurCar/INS";

    odom.pose.pose.position.x = transform.getOrigin().x();
    odom.pose.pose.position.y = transform.getOrigin().y();
    odom.pose.pose.position.z = transform.getOrigin().z();
    odom.pose.pose.orientation.x = transform.getRotation().x();
    odom.pose.pose.orientation.y = transform.getRotation().y();
    odom.pose.pose.orientation.z = transform.getRotation().z();
    odom.pose.pose.orientation.w = transform.getRotation().w();

    // Optional: you can estimate velocities here, or leave them zero
    odom.twist.twist.linear.x = 0.0;
    odom.twist.twist.angular.z = 0.0;

    odom_pub.publish(odom);
    rate.sleep();
  }

  return 0;
}
