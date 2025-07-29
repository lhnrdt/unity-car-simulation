#pragma once
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>

// Publishes a static base map and overlays incoming occupancy grid updates. This is necessary so octomap doesn't resize the map
class MapPublisherNode {
 public:
  // Constructor initializes publisher, subscriber, and parameters
  MapPublisherNode(ros::NodeHandle& nh, ros::NodeHandle& pnh);

  // Spin the node, processing incoming messages
  void spin();

 private:
  // Callback for incoming projected maps
  void mapCallback(const nav_msgs::OccupancyGridConstPtr& msg);

  ros::Publisher map_pub_;       // Publisher for the base map
  ros::Subscriber map_sub_;      // Subscriber for incoming maps
  nav_msgs::OccupancyGrid map_;  // Base occupancy grid
};
