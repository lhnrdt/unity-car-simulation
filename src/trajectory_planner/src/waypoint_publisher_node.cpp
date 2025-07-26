// Publishes the next waypoint as a geometry_msgs/PoseStamped for navigation
#include <XmlRpcValue.h>
#include <actionlib/client/simple_action_client.h>
#include <actionlib_msgs/GoalStatusArray.h>
#include <communication/DrivingState.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <move_base_msgs/MoveBaseActionGoal.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sstream>
#include <trajectory_planner/waypoint_publisher.h>

static std::string g_frame_id;
static double g_move_factor;
static double g_border_margin;
static double g_goal_timeout;
static double g_publish_rate;
// Globals for dynamic goal switching
static actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* g_move_client = nullptr;
static std::vector<geometry_msgs::PoseStamped>* g_waypoints_ptr = nullptr;
static size_t g_current_wp_idx = 0;
static bool g_wp_projected_flag = false;
static geometry_msgs::PoseStamped g_moved_wp_global;

// Loads waypoints from the ROS parameter server
std::vector<geometry_msgs::PoseStamped> loadWaypointsFromParam(const ros::NodeHandle& nh) {
  std::vector<geometry_msgs::PoseStamped> waypoints;
  XmlRpc::XmlRpcValue raw_wp, raw_order;
  ROS_INFO("Loading waypoints from ROS parameter server...");
  if (!nh.getParam("waypoints", raw_wp)) {
    ROS_ERROR("Failed to get 'waypoints' parameter.");
    return waypoints;
  }
  bool use_order = nh.getParam("order", raw_order) && raw_order.getType() == XmlRpc::XmlRpcValue::TypeArray;
  if (use_order && raw_wp.getType() == XmlRpc::XmlRpcValue::TypeStruct) {
    // Build coordinate map
    std::map<int, std::pair<double, double>> coords_map;
    for (auto const& it : raw_wp) {
      int id = std::stoi(it.first);
      auto coord = it.second;
      double x = getXmlRpcNumberAsDouble(coord[0]);
      double y = getXmlRpcNumberAsDouble(coord[1]);
      coords_map[id] = std::make_pair(x, y);
      ROS_INFO("Defined waypoint id %d: (%.2f, %.2f)", id, x, y);
    }
    // Assemble ordered poses with yaw toward next
    int n = raw_order.size();
    for (int i = 0; i < n; ++i) {
      // If this is the last waypoint, load its own coordinates and compute yaw from previous
      if (i == n - 1) {
        int id = static_cast<int>(raw_order[i]);
        auto it_last = coords_map.find(id);
        if (it_last != coords_map.end()) {
          double x = it_last->second.first;
          double y = it_last->second.second;
          double yaw = 0.0;
          // compute yaw from previous waypoint
          int prev_id = static_cast<int>(raw_order[i - 1]);
          auto it_prev = coords_map.find(prev_id);
          if (it_prev != coords_map.end()) {
            yaw = std::atan2(y - it_prev->second.second, x - it_prev->second.first);
          }
          geometry_msgs::PoseStamped pose;
          pose.header.frame_id = g_frame_id;
          pose.header.stamp = ros::Time::now();
          pose.pose.position.x = x;
          pose.pose.position.y = y;
          pose.pose.position.z = 0.0;
          pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
          waypoints.push_back(pose);
          ROS_INFO("Loaded last waypoint id %d: (%.2f, %.2f, %.2f)", id, x, y, yaw);
        } else {
          ROS_WARN("Last waypoint id %d undefined", static_cast<int>(raw_order[i]));
        }
        continue;
      }
      int id = static_cast<int>(raw_order[i]);
      auto it = coords_map.find(id);
      if (it == coords_map.end()) {
        ROS_WARN("Order refers to undefined waypoint id %d", id);
        continue;
      }
      double x = it->second.first;
      double y = it->second.second;
      double yaw = 0.0;
      if (i < n - 1) {
        int next_id = static_cast<int>(raw_order[i + 1]);
        auto nit = coords_map.find(next_id);
        if (nit != coords_map.end()) {
          yaw = std::atan2(nit->second.second - y, nit->second.first - x);
        }
      }
      geometry_msgs::PoseStamped pose;
      pose.header.frame_id = g_frame_id;
      pose.header.stamp = ros::Time::now();
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.position.z = 0.0;
      pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
      waypoints.push_back(pose);
    }
    ROS_INFO("Loaded %zu ordered waypoints", waypoints.size());
    return waypoints;
  }
  // fallback: old list-based loading
  if (raw_wp.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    ROS_ERROR("Parameter 'waypoints' is not a list.");
    return waypoints;
  }

  int num_waypoints = raw_wp.size();
  waypoints.reserve(num_waypoints);
  for (int waypoint_idx = 0; waypoint_idx < num_waypoints; ++waypoint_idx) {
    XmlRpc::XmlRpcValue& waypoint_entry = raw_wp[waypoint_idx];
    if (waypoint_entry.getType() != XmlRpc::XmlRpcValue::TypeArray || waypoint_entry.size() < 2) {
      ROS_WARN("Skipping invalid waypoint at index %d", waypoint_idx);
      continue;
    }
    double waypoint_x = getXmlRpcNumberAsDouble(waypoint_entry[0]);
    double waypoint_y = getXmlRpcNumberAsDouble(waypoint_entry[1]);
    double waypoint_yaw = 0.0;
    if (waypoint_idx < num_waypoints - 1) {
      // Compute yaw to next waypoint
      XmlRpc::XmlRpcValue& next_waypoint_entry = raw_wp[waypoint_idx + 1];
      if (next_waypoint_entry.getType() == XmlRpc::XmlRpcValue::TypeArray && next_waypoint_entry.size() >= 2) {
        double next_waypoint_x = getXmlRpcNumberAsDouble(next_waypoint_entry[0]);
        double next_waypoint_y = getXmlRpcNumberAsDouble(next_waypoint_entry[1]);
        waypoint_yaw = std::atan2(next_waypoint_y - waypoint_y, next_waypoint_x - waypoint_x);
      }
    } else if (waypoint_idx > 0) {
      // For the last waypoint, point in the direction from the previous waypoint to this one
      XmlRpc::XmlRpcValue& prev_waypoint_entry = raw_wp[waypoint_idx - 1];
      if (prev_waypoint_entry.getType() == XmlRpc::XmlRpcValue::TypeArray && prev_waypoint_entry.size() >= 2) {
        double prev_waypoint_x = getXmlRpcNumberAsDouble(prev_waypoint_entry[0]);
        double prev_waypoint_y = getXmlRpcNumberAsDouble(prev_waypoint_entry[1]);
        waypoint_yaw = std::atan2(waypoint_y - prev_waypoint_y, waypoint_x - prev_waypoint_x);
      }
    }
    geometry_msgs::PoseStamped waypoint_pose;
    waypoint_pose.header.frame_id = g_frame_id;
    waypoint_pose.header.stamp = ros::Time::now();
    waypoint_pose.pose.position.x = waypoint_x;
    waypoint_pose.pose.position.y = waypoint_y;
    waypoint_pose.pose.position.z = 0.0;
    waypoint_pose.pose.orientation = tf::createQuaternionMsgFromYaw(waypoint_yaw);
    waypoints.push_back(waypoint_pose);
    ROS_INFO("Loaded waypoint %d: (%.2f, %.2f, %.2f)", waypoint_idx, waypoint_x, waypoint_y, waypoint_yaw);
  }
  ROS_INFO("Total waypoints loaded: %d", (int)waypoints.size());
  return waypoints;
}

// Remove duplicated struct definitions now in header

void carPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg, CarPose* car_pose) {
  car_pose->pose = *msg;
  car_pose->valid = true;
}

// Publishes the full route as a nav_msgs::Path
void publishFullPath(const ros::Publisher& path_pub, const std::vector<geometry_msgs::PoseStamped>& waypoints) {
  nav_msgs::Path full_path_msg;
  full_path_msg.header.frame_id = g_frame_id;
  full_path_msg.header.stamp = ros::Time::now();
  full_path_msg.poses = waypoints;
  path_pub.publish(full_path_msg);
  ROS_INFO_STREAM("Published full route as nav_msgs::Path with " << full_path_msg.poses.size()
                                                                 << " poses (loop closed)");
}

// Publishes the next waypoint
void publishNextWaypoint(const ros::Publisher& next_waypoint_pub, const geometry_msgs::PoseStamped& waypoint) {
  geometry_msgs::PoseStamped wp = waypoint;
  wp.header.stamp = ros::Time::now();
  next_waypoint_pub.publish(wp);
}

// Publishes a MoveBaseActionGoal for the given waypoint
void publishMoveBaseGoal(const ros::Publisher& goal_pub, const geometry_msgs::PoseStamped& waypoint, int seq) {
  move_base_msgs::MoveBaseActionGoal goal_msg;
  goal_msg.header.stamp = ros::Time::now();
  goal_msg.header.frame_id = waypoint.header.frame_id;
  goal_msg.goal_id.stamp = ros::Time::now();
  goal_msg.goal_id.id = std::to_string(seq);
  goal_msg.goal.target_pose = waypoint;
  goal_pub.publish(goal_msg);
  ROS_INFO_STREAM("Published MoveBase goal " << seq << ": x=" << waypoint.pose.position.x
                                             << ", y=" << waypoint.pose.position.y
                                             << ", yaw=" << tf::getYaw(waypoint.pose.orientation));
}

void moveBaseStatusCallback(const actionlib_msgs::GoalStatusArray::ConstPtr& msg, GoalStatusTracker* tracker) {
  ROS_DEBUG_STREAM("Received move_base status update with " << msg->status_list.size() << " statuses.");
  for (const auto& status : msg->status_list) {
    // status.status == 3 means SUCCEEDED
    int goal_seq = -1;
    try {
      goal_seq = std::stoi(status.goal_id.id);
    } catch (...) {
      continue;
    }
    ROS_DEBUG_STREAM("Status for goal " << goal_seq << ": status code " << (int)status.status);
    if (status.status == 3 && goal_seq > tracker->last_achieved_seq) {
      tracker->last_achieved_seq = goal_seq;
      ROS_DEBUG_STREAM("Goal " << goal_seq << " reached by move_base.");
    }
  }
}

void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg, CostmapBounds* bounds) {
  double origin_x = msg->info.origin.position.x;
  double origin_y = msg->info.origin.position.y;
  double width = msg->info.width * msg->info.resolution;
  double height = msg->info.height * msg->info.resolution;
  bounds->min_x = origin_x;
  bounds->max_x = origin_x + width;
  bounds->min_y = origin_y;
  bounds->max_y = origin_y + height;
  bounds->valid = true;
  ROS_DEBUG_STREAM("Costmap bounds updated: x=[" << bounds->min_x << ", " << bounds->max_x << "] y=[" << bounds->min_y
                                                << ", " << bounds->max_y << "]");
  // If we have a projected subgoal and moved_wp enters costmap, switch goal
  if (g_wp_projected_flag && isWaypointInCostmap(g_moved_wp_global, *bounds) && g_move_client) {
    ROS_DEBUG_STREAM("Moved waypoint now in bounds for idx " << g_current_wp_idx << ", switching goal");
    g_move_client->cancelGoal();
    // Send moved_wp_global as new goal
    move_base_msgs::MoveBaseGoal mk;
    g_moved_wp_global.header.stamp = ros::Time::now();
    mk.target_pose = g_moved_wp_global;
    g_move_client->sendGoal(mk);
    g_wp_projected_flag = false;
  }
}

// Project a waypoint to the costmap border along the line from the previous waypoint, then place it 1m inside the border facing the next (real) waypoint
geometry_msgs::PoseStamped projectToCostmap(const geometry_msgs::PoseStamped& prev_wp,
                                            const geometry_msgs::PoseStamped& out_of_bounds_wp,
                                            const CostmapBounds& bounds) {
  // border margin inside costmap loaded via g_border_margin

  // Line: prev_wp -> out_of_bounds_wp
  double x0 = prev_wp.pose.position.x;
  double y0 = prev_wp.pose.position.y;
  double x1 = out_of_bounds_wp.pose.position.x;
  double y1 = out_of_bounds_wp.pose.position.y;
  double dx = x1 - x0;
  double dy = y1 - y0;

  // Map border (rectangle)
  double min_x = bounds.min_x;
  double max_x = bounds.max_x;
  double min_y = bounds.min_y;
  double max_y = bounds.max_y;

  // Find intersection with each border
  std::vector<std::pair<double, double>> candidates;
  if (std::abs(dx) > 1e-6) {
    // Intersect with left (min_x)
    double t = (min_x - x0) / dx;
    double y = y0 + t * dy;
    if (t >= 0.0 && t <= 1.0 && y >= min_y && y <= max_y)
      candidates.emplace_back(min_x, y);
    // Intersect with right (max_x)
    t = (max_x - x0) / dx;
    y = y0 + t * dy;
    if (t >= 0.0 && t <= 1.0 && y >= min_y && y <= max_y)
      candidates.emplace_back(max_x, y);
  }
  if (std::abs(dy) > 1e-6) {
    // Intersect with bottom (min_y)
    double t = (min_y - y0) / dy;
    double x = x0 + t * dx;
    if (t >= 0.0 && t <= 1.0 && x >= min_x && x <= max_x)
      candidates.emplace_back(x, min_y);
    // Intersect with top (max_y)
    t = (max_y - y0) / dy;
    x = x0 + t * dx;
    if (t >= 0.0 && t <= 1.0 && x >= min_x && x <= max_x)
      candidates.emplace_back(x, max_y);
  }

  // Choose the intersection point farthest from prev_wp (should be only one valid for out-of-bounds)
  double best_dist = -1.0;
  double proj_x = x1, proj_y = y1;
  for (const auto& p : candidates) {
    double dist = std::hypot(p.first - x0, p.second - y0);
    if (dist > best_dist) {
      best_dist = dist;
      proj_x = p.first;
      proj_y = p.second;
    }
  }

  // Move 1m inside the border along the line from border to prev_wp
  double border_to_prev_dx = x0 - proj_x;
  double border_to_prev_dy = y0 - proj_y;
  double norm = std::hypot(border_to_prev_dx, border_to_prev_dy);
  double inside_x = proj_x, inside_y = proj_y;
  if (norm > 1e-6) {
    inside_x = proj_x + g_border_margin * border_to_prev_dx / norm;
    inside_y = proj_y + g_border_margin * border_to_prev_dy / norm;
  }
  geometry_msgs::PoseStamped projected = out_of_bounds_wp;
  projected.pose.position.x = inside_x;
  projected.pose.position.y = inside_y;
  // Set orientation to point from projected point toward the next (real) waypoint
  double yaw = std::atan2(y1 - inside_y, x1 - inside_x);
  projected.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
  return projected;
}

// Helper: Move a pose 10% of the way toward the next waypoint
geometry_msgs::PoseStamped movePoseTowardNext(const geometry_msgs::PoseStamped& pose,
                                              const geometry_msgs::PoseStamped* next_pose) {
  // Factor to move toward next loaded from g_move_factor
  if (!next_pose)
    return pose;
  geometry_msgs::PoseStamped moved = pose;
  double dx = next_pose->pose.position.x - pose.pose.position.x;
  double dy = next_pose->pose.position.y - pose.pose.position.y;
  moved.pose.position.x += g_move_factor * dx;
  moved.pose.position.y += g_move_factor * dy;
  return moved;
}

// Helper: Send a single waypoint to move_base, handling projection, forward movement, and logging
bool sendWaypointToMoveBase(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                            const std::vector<geometry_msgs::PoseStamped>& waypoints,
                            const CostmapBounds& costmap_bounds, size_t waypoint_idx, bool& was_projected) {
  // Original waypoint and next pointer
  const auto& original_wp = waypoints[waypoint_idx];
  const geometry_msgs::PoseStamped* next_wp =
      (waypoint_idx + 1 < waypoints.size()) ? &waypoints[waypoint_idx + 1] : nullptr;

  // Move toward next waypoint
  auto moved_wp = movePoseTowardNext(original_wp, next_wp);
  geometry_msgs::PoseStamped target_wp;
  was_projected = false;

  if (isWaypointInCostmap(moved_wp, costmap_bounds)) {
    target_wp = moved_wp;
    ROS_DEBUG_STREAM("Using moved waypoint for idx " << waypoint_idx << " at (" << target_wp.pose.position.x << ", "
                                                    << target_wp.pose.position.y << ")");
  } else {
    // Use previous waypoint or original for projection
    const auto& prev_wp = (waypoint_idx > 0 ? waypoints[waypoint_idx - 1] : original_wp);
    auto proj_wp = projectToCostmap(prev_wp, original_wp, costmap_bounds);
    target_wp = proj_wp;
    was_projected = true;
    ROS_DEBUG_STREAM("Projected waypoint for idx " << waypoint_idx << " to (" << target_wp.pose.position.x << ", "
                                                  << target_wp.pose.position.y << ")");
  }
  // Send initial goal
  target_wp.header.frame_id = g_frame_id;
  target_wp.header.stamp = ros::Time::now();
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose = target_wp;

  // Register for costmap-based switching
  g_current_wp_idx = waypoint_idx;
  g_move_client = &move_base_ac;
  g_moved_wp_global = moved_wp;
  g_wp_projected_flag = was_projected;
  move_base_ac.sendGoal(goal);
  
  // Wait for final result with periodic spin to handle costmapCallback
  ros::Rate wait_rate(10);
  ros::Time start_time = ros::Time::now();
  while (ros::ok() && (ros::Time::now() - start_time).toSec() < g_goal_timeout) {
    ros::spinOnce();
    // If we projected and have now switched to moved waypoint, finish early
    if (was_projected && !g_wp_projected_flag) {
      ROS_INFO_STREAM("Switched to moved waypoint for idx " << waypoint_idx << ", continuing");
      was_projected = false;
      return true;
    }
    if (move_base_ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
      ROS_INFO_STREAM("Reached waypoint " << waypoint_idx);
      return true;
    }
    if (move_base_ac.getState().isDone()) {
      ROS_WARN_STREAM("Failed to reach waypoint " << waypoint_idx << ": " << move_base_ac.getState().toString());
      return false;
    }
    wait_rate.sleep();
  }
  // Timeout reached
  ROS_WARN_STREAM("Timeout reaching waypoint " << waypoint_idx);
  return false;
}

// Helper: Main waypoint publishing loop
void waypointPublishingLoop(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                            const std::vector<geometry_msgs::PoseStamped>& waypoints, const ros::Publisher& path_pub,
                            CostmapBounds* costmap_bounds, CarPose* car_pose,
                            const communication::DrivingState* driving_state) {
  ros::Time nav_start_time;
  bool navigation_started = false;
   if (waypoints.empty()) {
     ROS_ERROR("No valid waypoints loaded. Exiting.");
     return;
   }
   publishFullPath(path_pub, waypoints);
   size_t current_waypoint_idx = 0;
   ros::Rate publish_rate(g_publish_rate);  // Hz

   // Wait for costmap bounds and car pose to be valid and car to be inside costmap
   while (ros::ok()) {
     if (!costmap_bounds->valid) {
       ROS_WARN_THROTTLE(5.0, "Waiting for costmap bounds...");
     } else if (!car_pose->valid) {
       ROS_WARN_THROTTLE(5.0, "Waiting for car pose...");
     } else if (!isWaypointInCostmap(car_pose->pose, *costmap_bounds)) {
       ROS_WARN_THROTTLE(5.0, "Waiting for car to be within costmap bounds. Car at x=%.2f, y=%.2f",
                         car_pose->pose.pose.position.x, car_pose->pose.pose.position.y);
     } else {
       nav_start_time = ros::Time::now();
       navigation_started = true;
       ROS_INFO("Car is within costmap bounds. Starting waypoint publishing.");
       break;
     }
     ros::spinOnce();
     publish_rate.sleep();
   }

   while (ros::ok()) {
     if (current_waypoint_idx < waypoints.size()) {
       if (driving_state->canDrive) {
         bool was_projected = false;
         bool success =
             sendWaypointToMoveBase(move_base_ac, waypoints, *costmap_bounds, current_waypoint_idx, was_projected);
        // Only advance if goal reached and it was an original (not projected) waypoint
        if (success && !was_projected) {
          ++current_waypoint_idx;
        }
      }
     } else {
       break;
     }
     ros::spinOnce();
     publish_rate.sleep();
   }
   // Navigation finished, report total time
   if (navigation_started) {
     ros::Time nav_end_time = ros::Time::now();
     double elapsed = (nav_end_time - nav_start_time).toSec();
     // Print formatted RESULTS message
     ROS_INFO("==========================================");
     ROS_INFO("=                RESULTS                 =");
     ROS_INFO("= Total navigation time: %.2f seconds =", elapsed);
     ROS_INFO("==========================================");
   }
 }

communication::DrivingState driving_state;

// Add callback
void drivingStateCallback(const communication::DrivingState::ConstPtr& msg) {
  driving_state = *msg;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_publisher");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  // Load configurable parameters
  pnh.param<std::string>("frame_id", g_frame_id, "world");
  pnh.param<double>("move_factor", g_move_factor, 0.2);
  pnh.param<double>("border_margin", g_border_margin, 1.0);
  pnh.param<double>("goal_timeout", g_goal_timeout, 60.0);
  pnh.param<double>("publish_rate", g_publish_rate, 1.0);

  ROS_INFO("Starting waypoint_publisher node...");

  const std::string kCarPoseTopic = "/Unity_ROS_message_Rx/OurCar/CoM/pose";
  const std::string kPathTopic = "/waypoint_path";
  const std::string kCostmapTopic = "/move_base/global_costmap/costmap";

  // Action client for move_base
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> move_base_ac("move_base", true);
  ROS_INFO("Waiting for move_base action server...");
  move_base_ac.waitForServer();
  ROS_INFO("Connected to move_base action server.");

  ros::Publisher path_pub = nh.advertise<nav_msgs::Path>(kPathTopic, 1, true);

  CarPose car_pose;
  ros::Subscriber car_pose_sub =
      nh.subscribe<geometry_msgs::PoseStamped>(kCarPoseTopic, 1, boost::bind(carPoseCallback, _1, &car_pose));

  CostmapBounds costmap_bounds;
  ros::Subscriber costmap_sub =
      nh.subscribe<nav_msgs::OccupancyGrid>(kCostmapTopic, 1, boost::bind(costmapCallback, _1, &costmap_bounds));

  // Load all waypoints at startup
  std::vector<geometry_msgs::PoseStamped> waypoints = loadWaypointsFromParam(nh);

  // Add subscriber for driving state
  ros::Subscriber driving_state_sub = nh.subscribe("/driving_state", 1, drivingStateCallback);

  waypointPublishingLoop(move_base_ac, waypoints, path_pub, &costmap_bounds, &car_pose, &driving_state);

  ROS_INFO("Waypoint_publisher node shutting down.");
  return 0;
}
