#ifndef PLANNING_MAP_PUBLISHER_NODE_H
#define PLANNING_MAP_PUBLISHER_NODE_H

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>

// Publishes a static base map and overlays incoming occupancy grid updates.
class MapPublisherNode {
public:
  // Constructor initializes publisher, subscriber, and parameters
  MapPublisherNode(ros::NodeHandle& nh, ros::NodeHandle& pnh);

  // Spin the node, processing incoming messages
  void spin();

private:
  // Callback for incoming projected maps
  void mapCallback(const nav_msgs::OccupancyGridConstPtr& msg);

  ros::Publisher map_pub_;  // Publisher for the base map
  ros::Subscriber map_sub_; // Subscriber for incoming maps
  nav_msgs::OccupancyGrid map_; // Base occupancy grid
};

#endif  // PLANNING_MAP_PUBLISHER_NODE_H
