#pragma once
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

class WaypointPublisherNode {
 public:
  // Bounds of the occupancy grid costmap
  struct CostmapBounds {
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    bool valid;
  };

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

  // Construct and initialize all ROS interfaces
  explicit WaypointPublisherNode(const ros::NodeHandle& nh);
  // Start waypoint publishing
  void run();

 private:
  // ROS node handles
  ros::NodeHandle nh_, pnh_;
  // Configuration parameters
  std::string frame_id_;
  double move_factor_, border_margin_, goal_timeout_, publish_rate_;
  // Action client and status tracker
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> move_base_ac_;
  GoalStatusTracker status_tracker_;
  // Publishers and subscribers
  ros::Publisher path_pub_;
  ros::Subscriber car_pose_sub_, costmap_sub_, driving_state_sub_;
  // Internal state
  std::vector<geometry_msgs::PoseStamped> waypoints_;
  CostmapBounds costmap_bounds_;
  CarPose car_pose_;
  communication::DrivingState driving_state_;

  // Callback functions (static for external binding)
  void carPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
  void moveBaseStatusCallback(const actionlib_msgs::GoalStatusArray::ConstPtr& msg, GoalStatusTracker* tracker);
  void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg);
  void drivingStateCallback(const communication::DrivingState::ConstPtr& msg);

  // Core functions

  // Load waypoints from the ROS parameter server
  std::vector<geometry_msgs::PoseStamped> loadWaypointsFromParam(const ros::NodeHandle& nh);

  // Move a pose toward the next waypoint to make sure its not in the corner itself
  geometry_msgs::PoseStamped movePoseTowardNext(const geometry_msgs::PoseStamped& pose,
                                                const geometry_msgs::PoseStamped* next_pose);

  // Send a waypoint to move_base and handle the response
  bool sendWaypointToMoveBase(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                              const std::vector<geometry_msgs::PoseStamped>& waypoints,
                              const CostmapBounds& costmap_bounds, size_t waypoint_idx, bool& was_projected);

  // Project a waypoint to the costmap border if it is out of bounds
  geometry_msgs::PoseStamped projectToCostmap(const geometry_msgs::PoseStamped& prev_wp,
                                              const geometry_msgs::PoseStamped& out_of_bounds_wp,
                                              const CostmapBounds& bounds);

  // Main loop for publishing waypoints
  void waypointPublishingLoop(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>& move_base_ac,
                              const std::vector<geometry_msgs::PoseStamped>& waypoints, const ros::Publisher& path_pub,
                              CostmapBounds* costmap_bounds, CarPose* car_pose,
                              const communication::DrivingState* driving_state);

  // Helper functions for publishing
  void publishFullPath(const ros::Publisher& path_pub, const std::vector<geometry_msgs::PoseStamped>& waypoints);
  void publishNextWaypoint(const ros::Publisher& next_waypoint_pub, const geometry_msgs::PoseStamped& waypoint);
  void publishMoveBaseGoal(const ros::Publisher& goal_pub, const geometry_msgs::PoseStamped& waypoint, int seq);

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
};
