#include <nav_msgs/OccupancyGrid.h>
#include <planning/map_publisher_node.h>
#include <ros/ros.h>

// Constructor: initialize publisher, subscriber, and base map
MapPublisherNode::MapPublisherNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) {
  // Load map metadata from parameters
  pnh.param("frame_id", map_.header.frame_id, std::string("world"));
  double resolution;
  pnh.param("resolution", resolution, 0.8);
  map_.info.resolution = resolution;
  int width;
  pnh.param("width", width, 500);
  map_.info.width = width;
  int height;
  pnh.param("height", height, 200);
  map_.info.height = height;
  pnh.param("origin_x", map_.info.origin.position.x, -150.0);
  pnh.param("origin_y", map_.info.origin.position.y, -75.0);
  pnh.param("origin_z", map_.info.origin.position.z, 0.0);
  map_.info.origin.orientation.w = 1.0;

  // Topics
  std::string pub_topic, sub_topic;
  pnh.param("publish_topic", pub_topic, std::string("/mapping/fixed_global_map"));
  pnh.param("subscribe_topic", sub_topic, std::string("/projected_map"));

  // Setup publisher and subscriber
  map_pub_ = nh.advertise<nav_msgs::OccupancyGrid>(pub_topic, 1, true);
  map_.data.assign(map_.info.width * map_.info.height, 0);
  map_sub_ = nh.subscribe<nav_msgs::OccupancyGrid>(sub_topic, 1, &MapPublisherNode::mapCallback, this);
}

// Callback to process incoming map data and update the base map
void MapPublisherNode::mapCallback(const nav_msgs::OccupancyGridConstPtr& msg) {
  const auto& pinfo = msg->info;
  const auto& binfo = map_.info;
  int bw = binfo.width, bh = binfo.height;
  double br = binfo.resolution;
  double ox = binfo.origin.position.x, oy = binfo.origin.position.y;
  double pr = pinfo.resolution;
  double px0 = pinfo.origin.position.x, py0 = pinfo.origin.position.y;

  for (size_t i = 0; i < msg->data.size(); ++i) {
    int8_t v = msg->data[i];
    if (v < 0)
      continue;
    int x = i % pinfo.width, y = i / pinfo.width;
    double wx = px0 + (x + 0.5) * pr;
    double wy = py0 + (y + 0.5) * pr;
    int bx = static_cast<int>((wx - ox) / br);
    int by = static_cast<int>((wy - oy) / br);
    if (bx >= 0 && bx < bw && by >= 0 && by < bh)
      map_.data[by * bw + bx] = v;
  }
  map_.header.stamp = ros::Time::now();
  map_pub_.publish(map_);
}

// Enter ROS event loop
void MapPublisherNode::spin() {
  ros::spin();
}

// Main function: instantiate and run
int main(int argc, char** argv) {
  ros::init(argc, argv, "map_publisher_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  MapPublisherNode node(nh, pnh);
  node.spin();
  return 0;
}