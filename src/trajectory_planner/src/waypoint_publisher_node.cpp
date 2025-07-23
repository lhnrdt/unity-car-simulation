// Publishes the next waypoint as a geometry_msgs/PoseStamped for navigation
#include <XmlRpcValue.h>
#include <actionlib/client/simple_action_client.h>
#include <actionlib_msgs/GoalStatusArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <move_base_msgs/MoveBaseActionGoal.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf/tf.h>
#include <cmath>
#include <string>
#include <vector>
#include <communication/DrivingState.h>

namespace {
constexpr double kWaypointReachedDist = 1.0;  // meters
const std::string kFrameId = "world";
}  // namespace

// Helper to robustly cast XmlRpcValue to double
inline double getXmlRpcNumberAsDouble(const XmlRpc::XmlRpcValue& value) {
  if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    return static_cast<double>(value);
  } else if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    return static_cast<int>(value);
  } else if (value.getType() == XmlRpc::XmlRpcValue::TypeString) {
    try {
      return std::stod(static_cast<std::string>(value));
    } catch (...) {
      ROS_WARN("Could not convert string '%s' to double", static_cast<std::string>(value).c_str());
      return 0.0;
    }
  } else {
    ROS_WARN("Waypoint coordinate is not a number or string, defaulting to 0.0");
    return 0.0;
  }
}

// Loads waypoints from the ROS parameter server
std::vector<geometry_msgs::PoseStamped> loadWaypointsFromParam(const ros::NodeHandle& nh) {
  std::vector<geometry_msgs::PoseStamped> waypoints;
  XmlRpc::XmlRpcValue raw_waypoint_list;

  ROS_INFO("Loading waypoints from ROS parameter server...");
  // Retrieve the 'waypoints' parameter (should be a list of [x, y] pairs)
  const std::string kWaypointsParam = "waypoints";
  if (!nh.getParam(kWaypointsParam, raw_waypoint_list)) {
    ROS_ERROR("Failed to get '%s' parameter.", kWaypointsParam.c_str());
    return waypoints;
  }
  if (raw_waypoint_list.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    ROS_ERROR("Parameter '%s' is not a list.", kWaypointsParam.c_str());
    return waypoints;
  }

  int num_waypoints = raw_waypoint_list.size();
  waypoints.reserve(num_waypoints);
  for (int waypoint_idx = 0; waypoint_idx < num_waypoints; ++waypoint_idx) {
    XmlRpc::XmlRpcValue& waypoint_entry = raw_waypoint_list[waypoint_idx];
    if (waypoint_entry.getType() != XmlRpc::XmlRpcValue::TypeArray || waypoint_entry.size() < 2) {
      ROS_WARN("Skipping invalid waypoint at index %d", waypoint_idx);
      continue;
    }
    double waypoint_x = getXmlRpcNumberAsDouble(waypoint_entry[0]);
    double waypoint_y = getXmlRpcNumberAsDouble(waypoint_entry[1]);
    double waypoint_yaw = 0.0;
    if (waypoint_idx < num_waypoints - 1) {
      // Compute yaw to next waypoint
      XmlRpc::XmlRpcValue& next_waypoint_entry = raw_waypoint_list[waypoint_idx + 1];
      if (next_waypoint_entry.getType() == XmlRpc::XmlRpcValue::TypeArray && next_waypoint_entry.size() >= 2) {
        double next_waypoint_x = getXmlRpcNumberAsDouble(next_waypoint_entry[0]);
        double next_waypoint_y = getXmlRpcNumberAsDouble(next_waypoint_entry[1]);
        waypoint_yaw = std::atan2(next_waypoint_y - waypoint_y, next_waypoint_x - waypoint_x);
      }
    } else if (waypoint_idx > 0) {
      // For the last waypoint, point in the direction from the previous waypoint to this one
      XmlRpc::XmlRpcValue& prev_waypoint_entry = raw_waypoint_list[waypoint_idx - 1];
      if (prev_waypoint_entry.getType() == XmlRpc::XmlRpcValue::TypeArray && prev_waypoint_entry.size() >= 2) {
        double prev_waypoint_x = getXmlRpcNumberAsDouble(prev_waypoint_entry[0]);
        double prev_waypoint_y = getXmlRpcNumberAsDouble(prev_waypoint_entry[1]);
        waypoint_yaw = std::atan2(waypoint_y - prev_waypoint_y, waypoint_x - prev_waypoint_x);
      }
    }
    geometry_msgs::PoseStamped waypoint_pose;
    waypoint_pose.header.frame_id = kFrameId;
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

// Holds the car's current pose
struct CarPose {
  geometry_msgs::PoseStamped pose;
  bool valid = false;
};

void carPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg, CarPose* car_pose) {
  car_pose->pose = *msg;
  car_pose->valid = true;
}

// Publishes the full route as a nav_msgs::Path
void publishFullPath(const ros::Publisher& path_pub, const std::vector<geometry_msgs::PoseStamped>& waypoints) {
  nav_msgs::Path full_path_msg;
  full_path_msg.header.frame_id = kFrameId;
  full_path_msg.header.stamp = ros::Time::now();
  full_path_msg.poses = waypoints;
  path_pub.publish(full_path_msg);
  ROS_INFO_STREAM("Published full route as nav_msgs::Path with " << waypoints.size() << " waypoints");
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

// Tracks the current goal status
struct GoalStatusTracker {
  int last_sent_seq = -1;
  int last_achieved_seq = -1;
};

void moveBaseStatusCallback(const actionlib_msgs::GoalStatusArray::ConstPtr& msg, GoalStatusTracker* tracker) {
  ROS_INFO_STREAM("Received move_base status update with " << msg->status_list.size() << " statuses.");
  for (const auto& status : msg->status_list) {
    // status.status == 3 means SUCCEEDED
    int goal_seq = -1;
    try {
      goal_seq = std::stoi(status.goal_id.id);
    } catch (...) {
      continue;
    }
    ROS_INFO_STREAM("Status for goal " << goal_seq << ": status code " << (int)status.status);
    if (status.status == 3 && goal_seq > tracker->last_achieved_seq) {
      tracker->last_achieved_seq = goal_seq;
      ROS_INFO_STREAM("Goal " << goal_seq << " reached by move_base.");
    }
  }
}

struct CostmapBounds {
  double min_x = 0, max_x = 0, min_y = 0, max_y = 0;
  bool valid = false;
};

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
  ROS_INFO_STREAM("Costmap bounds updated: x=[" << bounds->min_x << ", " << bounds->max_x << "] y=[" << bounds->min_y
                                                << ", " << bounds->max_y << "]");
}

// Clamp a value to [min, max]
double clamp(double val, double min_val, double max_val) {
  return std::max(min_val, std::min(max_val, val));
}

// Project a waypoint to the costmap border along the line from the previous waypoint, then place it 1m inside the border facing the next (real) waypoint
geometry_msgs::PoseStamped projectToCostmap(const geometry_msgs::PoseStamped& prev_wp,
                                            const geometry_msgs::PoseStamped& out_of_bounds_wp,
                                            const CostmapBounds& bounds) {
  constexpr double kBorderMargin = 1.0;  // meters inside the border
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
    inside_x = proj_x + kBorderMargin * border_to_prev_dx / norm;
    inside_y = proj_y + kBorderMargin * border_to_prev_dy / norm;
  }
  geometry_msgs::PoseStamped projected = out_of_bounds_wp;
  projected.pose.position.x = inside_x;
  projected.pose.position.y = inside_y;
  // Set orientation to point from projected point toward the next (real) waypoint
  double yaw = std::atan2(y1 - inside_y, x1 - inside_x);
  projected.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
  return projected;
}

// Helper: Check if a waypoint is within costmap bounds
bool isWaypointInCostmap(const geometry_msgs::PoseStamped& wp, const CostmapBounds& bounds) {
  return wp.pose.position.x >= bounds.min_x && wp.pose.position.x <= bounds.max_x &&
         wp.pose.position.y >= bounds.min_y && wp.pose.position.y <= bounds.max_y;
}

// Helper: Move a pose 10% of the way toward the next waypoint
geometry_msgs::PoseStamped movePoseTowardNext(const geometry_msgs::PoseStamped& pose,
                                              const geometry_msgs::PoseStamped* next_pose) {
  const double kMoveFactor = 0.2;
  if (!next_pose)
    return pose;
  geometry_msgs::PoseStamped moved = pose;
  double dx = next_pose->pose.position.x - pose.pose.position.x;
  double dy = next_pose->pose.position.y - pose.pose.position.y;
  moved.pose.position.x += kMoveFactor * dx;
  moved.pose.position.y += kMoveFactor * dy;
  return moved;
}

// Helper: Send a single waypoint to move_base, handling projection, forward movement, and logging
bool sendWaypointToMoveBase(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                            const std::vector<geometry_msgs::PoseStamped>& waypoints,
                            const CostmapBounds& costmap_bounds, size_t waypoint_idx) {
  // Move the waypoint 10% toward the next waypoint (if available)
  const geometry_msgs::PoseStamped* next_wp = nullptr;
  if (waypoint_idx + 1 < waypoints.size()) {
    next_wp = &waypoints[waypoint_idx + 1];
  }
  geometry_msgs::PoseStamped moved_pose = movePoseTowardNext(waypoints[waypoint_idx], next_wp);
  geometry_msgs::PoseStamped goal_pose = moved_pose;

  // Always project if out-of-bounds, even if the current waypoint was already projected
  int projection_attempts = 0;
  const int kMaxProjectionAttempts = 5;
  bool was_projected = false;
  while (!isWaypointInCostmap(goal_pose, costmap_bounds) && projection_attempts < kMaxProjectionAttempts) {
    ROS_INFO_STREAM(
        "Waypoint " << waypoint_idx << " (after 10% move or previous projection) is outside costmap bounds at x="
                    << goal_pose.pose.position.x << ", y=" << goal_pose.pose.position.y << ". Projecting to border.");
    // Use previous waypoint if available, otherwise use the current one as fallback
    const geometry_msgs::PoseStamped& prev_wp = (waypoint_idx > 0) ? waypoints[waypoint_idx - 1] : goal_pose;
    goal_pose = projectToCostmap(prev_wp, goal_pose, costmap_bounds);
    // Set orientation to point from projected position toward where the moved waypoint would have been
    double dx = moved_pose.pose.position.x - goal_pose.pose.position.x;
    double dy = moved_pose.pose.position.y - goal_pose.pose.position.y;
    double yaw = std::atan2(dy, dx);
    goal_pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
    ROS_INFO_STREAM("Projected waypoint: x=" << goal_pose.pose.position.x << ", y=" << goal_pose.pose.position.y
                                             << ", yaw=" << yaw);
    ++projection_attempts;
    was_projected = true;
  }
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose = goal_pose;
  ROS_INFO_STREAM("Sending goal " << waypoint_idx << ": x=" << goal.target_pose.pose.position.x
                                  << ", y=" << goal.target_pose.pose.position.y
                                  << ", yaw=" << tf::getYaw(goal.target_pose.pose.orientation));
  move_base_ac.sendGoal(goal);

  // Wait for result
  bool finished_before_timeout = move_base_ac.waitForResult(ros::Duration(300.0));
  if (finished_before_timeout) {
    actionlib::SimpleClientGoalState state = move_base_ac.getState();
    ROS_INFO_STREAM("move_base finished with state: " << state.toString());
    if (state == actionlib::SimpleClientGoalState::SUCCEEDED) {
      ROS_INFO_STREAM("Goal " << waypoint_idx << " reached. "
                              << (was_projected ? "(projected, will retry)" : "Advancing to next waypoint."));
      return !was_projected;  // Only advance if not projected
    } else {
      ROS_WARN_STREAM("Goal " << waypoint_idx << " not reached. State: " << state.toString());
      return false;
    }
  } else {
    ROS_WARN_STREAM("Timed out waiting for move_base to reach goal " << waypoint_idx);
    return false;
  }
}

// Helper: Main waypoint publishing loop
void waypointPublishingLoop(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                            const std::vector<geometry_msgs::PoseStamped>& waypoints, const ros::Publisher& path_pub,
                            CostmapBounds* costmap_bounds, CarPose* car_pose, const communication::DrivingState* driving_state) {
  if (waypoints.empty()) {
    ROS_ERROR("No valid waypoints loaded. Exiting.");
    return;
  }
  publishFullPath(path_pub, waypoints);
  size_t current_waypoint_idx = 0;
  ros::Rate publish_rate(1);  // 1 Hz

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
      ROS_INFO("Car is within costmap bounds. Starting waypoint publishing.");
      break;
    }
    ros::spinOnce();
    publish_rate.sleep();
  }

  while (ros::ok() && current_waypoint_idx < waypoints.size()) {
    if (driving_state->canDrive) {
      bool success = sendWaypointToMoveBase(move_base_ac, waypoints, *costmap_bounds, current_waypoint_idx);
      if (success) {
        ++current_waypoint_idx;
      }
    } else {
      ROS_INFO_THROTTLE(2.0, "Planner: canDrive is false, initiating stop-and-hold.");

      // 1. Cancel all current goals
      move_base_ac.cancelAllGoals();

      // 2. Send a hold-position goal at the current pose
      move_base_msgs::MoveBaseGoal hold_goal;
      hold_goal.target_pose = car_pose->pose; // Use current pose as stop target
      hold_goal.target_pose.header.stamp = ros::Time::now();

      // Optionally, set a unique goal_id to avoid confusion
      // (move_base will treat a new goal as a new command even if at the same position)
      move_base_ac.sendGoal(hold_goal);

      ROS_INFO_THROTTLE(2.0, "Sent hold-position goal to move_base (waiting for new navigation goal).");
    }
    ros::spinOnce();
    publish_rate.sleep();
  }
}

// Add member variable
communication::DrivingState driving_state;

// Add callback
void drivingStateCallback(const communication::DrivingState::ConstPtr& msg) {
    driving_state = *msg;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_publisher");
  ros::NodeHandle nh;

  ROS_INFO("Starting waypoint_publisher node...");

  const std::string kCarPoseTopic = "/Unity_ROS_message_Rx/OurCar/CoM/pose";
  const std::string kPathTopic = "waypoint_path";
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
