#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>

int main(int argc, char** argv) {
  ros::init(argc, argv, "map_publisher_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");  // private handle for parameters

  // Load parameters
  std::string frame_id, publish_topic, subscribe_topic;
  double resolution;
  int width, height;
  double origin_x, origin_y, origin_z;
  pnh.param("frame_id", frame_id, std::string("world"));
  pnh.param("resolution", resolution, 0.8);
  pnh.param("width", width, 500);
  pnh.param("height", height, 200);
  pnh.param("origin_x", origin_x, -150.0);
  pnh.param("origin_y", origin_y, -75.0);
  pnh.param("origin_z", origin_z, 0.0);
  pnh.param("publish_topic", publish_topic, std::string("/fixed_map"));
  pnh.param("subscribe_topic", subscribe_topic, std::string("/projected_map"));

  // Publisher for the fixed map
  ros::Publisher map_pub = nh.advertise<nav_msgs::OccupancyGrid>(publish_topic, 1, true);

  // Define base map parameters
  nav_msgs::OccupancyGrid map;
  map.header.frame_id = frame_id;  // or appropriate frame
  map.info.resolution = resolution;
  map.info.width = width;
  map.info.height = height;
  map.info.origin.position.x = origin_x;
  map.info.origin.position.y = origin_y;
  map.info.origin.position.z = origin_z;
  map.info.origin.orientation.w = 1.0;

  // Initialize map data to free space (0)
  map.data.assign(map.info.width * map.info.height, 0);

  // Subscribe to projected_map and overlay its data
  ros::Subscriber map_sub =
      nh.subscribe<nav_msgs::OccupancyGrid>(subscribe_topic, 1, [&](const nav_msgs::OccupancyGridConstPtr& msg) {
        // Overlay incoming occupancy onto base map using world coordinates
        const auto& pinfo = msg->info;
        const auto& binfo = map.info;
        int bwidth = binfo.width;
        int bheight = binfo.height;
        double bres = binfo.resolution;
        double borx = binfo.origin.position.x;
        double bory = binfo.origin.position.y;
        double pres = pinfo.resolution;
        double porx = pinfo.origin.position.x;
        double pory = pinfo.origin.position.y;
        for (size_t idx = 0; idx < msg->data.size(); ++idx) {
          int8_t v = msg->data[idx];
          if (v < 0)
            continue;
          int px = idx % pinfo.width;
          int py = idx / pinfo.width;
          double wx = porx + (px + 0.5) * pres;
          double wy = pory + (py + 0.5) * pres;
          int bx = static_cast<int>((wx - borx) / bres);
          int by = static_cast<int>((wy - bory) / bres);
          if (bx >= 0 && bx < bwidth && by >= 0 && by < bheight) {
            size_t bidx = by * bwidth + bx;
            map.data[bidx] = v;
          }
        }
        map.header.stamp = ros::Time::now();
        map_pub.publish(map);
      });
  ros::spin();

  return 0;
}