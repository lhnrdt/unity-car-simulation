#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf2_ros/transform_broadcaster.h>

geometry_msgs::PoseStamped current_pose;
geometry_msgs::TwistStamped current_twist;
bool has_pose = false;
bool has_twist = false;

ros::Publisher odom_pub;

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  current_pose = *msg;
  has_pose = true;
}

void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
  current_twist = *msg;
  has_twist = true;
}

void publishOdometry() {
  if (!has_pose || !has_twist)
    return;

  nav_msgs::Odometry odom;
  odom.header.stamp = ros::Time::now();
  odom.header.frame_id = "odom";
  odom.child_frame_id = "OurCar/INS";
  odom.pose.pose = current_pose.pose;
  odom.twist.twist = current_twist.twist;

  odom_pub.publish(odom);

  static tf2_ros::TransformBroadcaster br;
  geometry_msgs::TransformStamped transform;
  transform.header.stamp = odom.header.stamp;
  transform.header.frame_id = "odom";
  transform.child_frame_id = "OurCar/INS";
  transform.transform.translation.x = current_pose.pose.position.x;
  transform.transform.translation.y = current_pose.pose.position.y;
  transform.transform.translation.z = current_pose.pose.position.z;
  transform.transform.rotation = current_pose.pose.orientation;
  br.sendTransform(transform);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "odometry_publisher");
  ros::NodeHandle nh;

  ros::Subscriber pose_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 10, poseCallback);
  ros::Subscriber twist_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 10, twistCallback);

  odom_pub = nh.advertise<nav_msgs::Odometry>("/odometry", 10);

  ros::Rate rate(50);  // 50 Hz
  while (ros::ok()) {
    ros::spinOnce();
    publishOdometry();
    rate.sleep();
  }

  return 0;
}
