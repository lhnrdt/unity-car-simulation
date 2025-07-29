#ifndef TRAJECTORY_PLANNER_WAYPOINT_PUBLISHER_H
#define TRAJECTORY_PLANNER_WAYPOINT_PUBLISHER_H

#include <XmlRpcValue.h>
#include <actionlib/client/simple_action_client.h>
#include <actionlib_msgs/GoalStatusArray.h>
#include <communication/DrivingState.h>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf/tf.h>
#include <cmath>
#include <string>
#include <vector>
// Bounds of the occupancy grid costmap
struct CostmapBounds {
  double min_x;
  double max_x;
  double min_y;
  double max_y;
  bool valid;
};

// Helper to robustly cast XmlRpcValue to double
inline double getXmlRpcNumberAsDouble(const XmlRpc::XmlRpcValue& value) {
  if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble)
    return static_cast<double>(value);
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt)
    return static_cast<int>(value);
  if (value.getType() == XmlRpc::XmlRpcValue::TypeString) {
    try {
      return std::stod(static_cast<std::string>(value));
    } catch (...) {
      return 0.0;
    }
  }
  return 0.0;
}

// Clamp a value to [min_val, max_val]
inline double clampValue(double val, double min_val, double max_val) {
  return std::max(min_val, std::min(max_val, val));
}

// Helper: Check if a waypoint is within costmap bounds
inline bool isWaypointInCostmap(const geometry_msgs::PoseStamped& wp, const CostmapBounds& bounds) {
  return wp.pose.position.x >= bounds.min_x && wp.pose.position.x <= bounds.max_x &&
         wp.pose.position.y >= bounds.min_y && wp.pose.position.y <= bounds.max_y;
}

// Project a waypoint to the costmap border along prev_wp->out_of_bounds_wp
geometry_msgs::PoseStamped projectToCostmap(const geometry_msgs::PoseStamped& prev_wp,
                                            const geometry_msgs::PoseStamped& out_of_bounds_wp,
                                            const CostmapBounds& bounds);

// Helper: Move a pose toward next by factor g_move_factor
geometry_msgs::PoseStamped movePoseTowardNext(const geometry_msgs::PoseStamped& pose,
                                              const geometry_msgs::PoseStamped* next_pose);

// Holds the car's current pose
struct CarPose {
  geometry_msgs::PoseStamped pose;
  bool valid = false;
};

// Tracks the current goal status
struct GoalStatusTracker {
  int last_sent_seq = -1;
  int last_achieved_seq = -1;
};

// Callback functions
void carPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg, CarPose* car_pose);
void moveBaseStatusCallback(const actionlib_msgs::GoalStatusArray::ConstPtr& msg, GoalStatusTracker* tracker);
void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg, CostmapBounds* bounds);
void drivingStateCallback(const communication::DrivingState::ConstPtr& msg);

// Core functions
std::vector<geometry_msgs::PoseStamped> loadWaypointsFromParam(const ros::NodeHandle& nh);
geometry_msgs::PoseStamped movePoseTowardNext(const geometry_msgs::PoseStamped& pose,
                                              const geometry_msgs::PoseStamped* next_pose);
bool sendWaypointToMoveBase(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                            const std::vector<geometry_msgs::PoseStamped>& waypoints,
                            const CostmapBounds& costmap_bounds, size_t waypoint_idx, bool& was_projected);
void waypointPublishingLoop(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                            const std::vector<geometry_msgs::PoseStamped>& waypoints, const ros::Publisher& path_pub,
                            CostmapBounds* costmap_bounds, CarPose* car_pose,
                            const communication::DrivingState* driving_state);

#endif  // TRAJECTORY_PLANNER_WAYPOINT_PUBLISHER_H
