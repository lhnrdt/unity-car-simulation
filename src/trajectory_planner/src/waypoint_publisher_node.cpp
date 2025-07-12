#include <XmlRpcValue.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf/tf.h>

std::vector<geometry_msgs::PoseStamped> loadWaypointsFromParam(ros::NodeHandle& nh) {
  std::vector<geometry_msgs::PoseStamped> waypoints;
  XmlRpc::XmlRpcValue raw;

  if (!nh.getParam("waypoints", raw)) {
    ROS_ERROR("Failed to get 'waypoints' parameter.");
    return waypoints;
  }

  if (raw.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    ROS_ERROR("Parameter 'waypoints' is not a list.");
    return waypoints;
  }

  for (int i = 0; i < raw.size(); ++i) {
    if (raw[i].getType() != XmlRpc::XmlRpcValue::TypeArray || raw[i].size() < 2) {
      ROS_WARN("Skipping invalid waypoint at index %d", i);
      continue;
    }

    double x = static_cast<double>(raw[i][0]);
    double y = static_cast<double>(raw[i][1]);
    double yaw = 0.0;

    if (i < raw.size() - 1 && raw[i + 1].getType() == XmlRpc::XmlRpcValue::TypeArray && raw[i + 1].size() >= 2) {
      double next_x = static_cast<double>(raw[i + 1][0]);
      double next_y = static_cast<double>(raw[i + 1][1]);
      yaw = std::atan2(next_y - y, next_x - x);
    }

    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = ros::Time::now();
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
    waypoints.push_back(pose);
  }

  return waypoints;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_publisher");
  ros::NodeHandle nh;

  ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("global_plan", 1, true);

  ros::Rate rate(1);  // Publish once per second

  size_t current_waypoint = 0;
  std::vector<geometry_msgs::PoseStamped> waypoints = loadWaypointsFromParam(nh);

  while (ros::ok()) {
    nav_msgs::Path path;
    path.header.frame_id = "world";
    path.header.stamp = ros::Time::now();

    // Only publish the next waypoint as the path
    if (!waypoints.empty() && current_waypoint < waypoints.size()) {
      geometry_msgs::PoseStamped wp = waypoints[current_waypoint];
      wp.header.stamp = ros::Time::now();
      path.poses.push_back(wp);
    }

    path_pub.publish(path);
    ros::spinOnce();
    rate.sleep();
  }

  return 0;
}
