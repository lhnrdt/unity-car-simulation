// Publishes the next waypoint as a geometry_msgs/PoseStamped for navigation
#include <XmlRpcValue.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf/tf.h>

// Loads waypoints from the ROS parameter server
std::vector<geometry_msgs::PoseStamped> loadWaypointsFromParam(ros::NodeHandle& nh) {
  std::vector<geometry_msgs::PoseStamped> waypoints;
  XmlRpc::XmlRpcValue raw;

  // Retrieve the 'waypoints' parameter (should be a list of [x, y] pairs)
  if (!nh.getParam("waypoints", raw)) {
    ROS_ERROR("Failed to get 'waypoints' parameter.");
    return waypoints;
  }

  // Check that the parameter is an array
  if (raw.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    ROS_ERROR("Parameter 'waypoints' is not a list.");
    return waypoints;
  }

  // Parse each waypoint
  for (int i = 0; i < raw.size(); ++i) {
    if (raw[i].getType() != XmlRpc::XmlRpcValue::TypeArray || raw[i].size() < 2) {
      ROS_WARN("Skipping invalid waypoint at index %d", i);
      continue;
    }

    double x = static_cast<double>(raw[i][0]);
    double y = static_cast<double>(raw[i][1]);
    double yaw = 0.0;

    // Compute yaw to next waypoint (if available)
    if (i < raw.size() - 1 && raw[i + 1].getType() == XmlRpc::XmlRpcValue::TypeArray && raw[i + 1].size() >= 2) {
      double next_x = static_cast<double>(raw[i + 1][0]);
      double next_y = static_cast<double>(raw[i + 1][1]);
      yaw = std::atan2(next_y - y, next_x - x);
    }

    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = "world"; // Waypoints are in the 'map' frame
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

  // Publisher for the next waypoint as a geometry_msgs::PoseStamped
  ros::Publisher pose_pub = nh.advertise<geometry_msgs::PoseStamped>("next_waypoint_p", 1, true);
  // Publisher for the full route as a nav_msgs::Path
  ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("waypoint_path", 1, true);

  // Subscribe to the robot's current pose
  geometry_msgs::PoseStamped last_pose;
  bool last_pose_valid = false;
  auto pose_callback = [&](const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
    last_pose.header = msg->header;
    last_pose.pose = msg->pose.pose;
    last_pose_valid = true;
  };
  ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>("amcl_pose", 1, pose_callback);

  ros::Rate rate(1);  // Publish once per second

  // Load all waypoints at startup
  std::vector<geometry_msgs::PoseStamped> waypoints = loadWaypointsFromParam(nh);
  size_t current_waypoint = 0;
  const double waypoint_reached_dist = 1.0; // meters

  // Publish the full route as a path once at startup
  if (!waypoints.empty()) {
    nav_msgs::Path path_msg;
    path_msg.header.frame_id = "world";
    path_msg.header.stamp = ros::Time::now();
    path_msg.poses = waypoints;
    path_pub.publish(path_msg);
    ROS_INFO("Published full route as nav_msgs::Path with %zu waypoints", waypoints.size());
  }

  while (ros::ok()) {
    if (!waypoints.empty() && current_waypoint < waypoints.size()) {
      geometry_msgs::PoseStamped wp = waypoints[current_waypoint];
      wp.header.stamp = ros::Time::now();
      pose_pub.publish(wp);

      // Check if robot is close enough to the current waypoint
      if (last_pose_valid) {
        double dx = wp.pose.position.x - last_pose.pose.position.x;
        double dy = wp.pose.position.y - last_pose.pose.position.y;
        double dist = std::hypot(dx, dy);
        if (dist < waypoint_reached_dist) {
          current_waypoint++;
          ROS_INFO("Advancing to waypoint %zu", current_waypoint);
        }
      }
    }
    ros::spinOnce();
    rate.sleep();
  }

  return 0;
}
