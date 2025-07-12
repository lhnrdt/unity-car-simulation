#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf/tf.h>

/**
 * @brief Creates a series of waypoints for a trajectory planner.
 * 
 * This function generates a vector of PoseStamped messages representing waypoints
 * in a predefined path. The waypoints are defined by their coordinates and orientations.
 * 
 * @return std::vector<geometry_msgs::PoseStamped> A vector containing the waypoints.
 */

std::vector<geometry_msgs::PoseStamped> createWaypoints() {
  std::vector<geometry_msgs::PoseStamped> waypoints;

  geometry_msgs::PoseStamped wp;
  wp.header.frame_id = "map";

  std::vector<std::pair<double, double>> coords = {
      {-62.8, -12.3},  // start
      {-62.8, 52.5},   // up left
      {122.4, 52.5},   // up mid-right 
      {122.4, 3.4},    // down mid-right
      {229.3, 3.4},    // down right
      {229.3, 52.5},   // up right
      {46.0, 52.5},    // up mid-left
      {46.0, 3.4},     // down mid-left
      {-62.8, 3.4},    // down left
      {-62.8, -12.3}   // end
  };

// Iterate through each coordinate pair to create waypoints
for (size_t i = 0; i < coords.size(); ++i) {
    // Set the waypoint position
    wp.pose.position.x = coords[i].first;
    wp.pose.position.y = coords[i].second;
    wp.pose.position.z = 0.0;

    // Calculate the yaw angle to face the next waypoint (except for the last one)
    double yaw = (i < coords.size() - 1)
                                     ? atan2(coords[i + 1].second - coords[i].second, coords[i + 1].first - coords[i].first)
                                     : 0.0;
    // Set the orientation using the calculated yaw
    wp.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);

    // Set the timestamp for the waypoint
    wp.header.stamp = ros::Time::now();

    // Add the waypoint to the vector
    waypoints.push_back(wp);
}

  return waypoints;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_publisher");
  ros::NodeHandle nh;

  ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("global_plan", 1, true);

  ros::Rate rate(1);  // Publish once per second

  while (ros::ok()) {
    nav_msgs::Path path;
    path.header.frame_id = "world";
    path.header.stamp = ros::Time::now();
    for (const auto& wp : createWaypoints()) {
      path.poses.push_back(wp);
    }
    path_pub.publish(path);
    ros::spinOnce();
    rate.sleep();
  }

  return 0;
}
