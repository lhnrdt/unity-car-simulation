// Publishes the next waypoint as a geometry_msgs/PoseStamped for navigation
#include <XmlRpcValue.h>
#include <actionlib_msgs/GoalStatusArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <move_base_msgs/MoveBaseActionGoal.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf/tf.h>
#include <cmath>
#include <string>
#include <vector>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>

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
    // Compute yaw to next waypoint (if available)
    if (waypoint_idx < num_waypoints - 1) {
      XmlRpc::XmlRpcValue& next_waypoint_entry = raw_waypoint_list[waypoint_idx + 1];
      if (next_waypoint_entry.getType() == XmlRpc::XmlRpcValue::TypeArray && next_waypoint_entry.size() >= 2) {
        double next_waypoint_x = getXmlRpcNumberAsDouble(next_waypoint_entry[0]);
        double next_waypoint_y = getXmlRpcNumberAsDouble(next_waypoint_entry[1]);
        waypoint_yaw = std::atan2(next_waypoint_y - waypoint_y, next_waypoint_x - waypoint_x);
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
  ROS_INFO_STREAM("Received car pose: x=" << msg->pose.position.x << ", y=" << msg->pose.position.y << ", z=" << msg->pose.position.z);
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
  ROS_INFO_STREAM("Published MoveBase goal " << seq << ": x=" << waypoint.pose.position.x << ", y=" << waypoint.pose.position.y << ", yaw=" << tf::getYaw(waypoint.pose.orientation));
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

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_publisher");
  ros::NodeHandle nh;

  ROS_INFO("Starting waypoint_publisher node...");

  const std::string kCarPoseTopic = "/unity_TCP_message_receiver/OurCar/CoM/pose";
  const std::string kPathTopic = "waypoint_path";

  // Action client for move_base
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> move_base_ac("move_base", true);
  ROS_INFO("Waiting for move_base action server...");
  move_base_ac.waitForServer();
  ROS_INFO("Connected to move_base action server.");

  ros::Publisher path_pub = nh.advertise<nav_msgs::Path>(kPathTopic, 1, true);

  CarPose car_pose;
  ros::Subscriber car_pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(kCarPoseTopic, 1, boost::bind(carPoseCallback, _1, &car_pose));

  // Load all waypoints at startup
  std::vector<geometry_msgs::PoseStamped> waypoints = loadWaypointsFromParam(nh);
  if (waypoints.empty()) {
    ROS_ERROR("No valid waypoints loaded. Exiting.");
    return 1;
  }
  size_t current_waypoint_idx = 0;

  // Publish the full route as a path for visualization
  publishFullPath(path_pub, waypoints);

  ros::Rate publish_rate(1);  // 1 Hz

  while (ros::ok() && current_waypoint_idx < waypoints.size()) {
    // Prepare goal
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose = waypoints[current_waypoint_idx];
    ROS_INFO_STREAM("Sending goal " << current_waypoint_idx << ": x=" << goal.target_pose.pose.position.x << ", y=" << goal.target_pose.pose.position.y << ", yaw=" << tf::getYaw(goal.target_pose.pose.orientation));
    move_base_ac.sendGoal(goal);

    // Wait for result
    bool finished_before_timeout = move_base_ac.waitForResult(ros::Duration(300.0));
    if (finished_before_timeout) {
      actionlib::SimpleClientGoalState state = move_base_ac.getState();
      ROS_INFO_STREAM("move_base finished with state: " << state.toString());
      if (state == actionlib::SimpleClientGoalState::SUCCEEDED) {
        ROS_INFO_STREAM("Goal " << current_waypoint_idx << " reached. Advancing to next waypoint.");
        ++current_waypoint_idx;
      } else {
        ROS_WARN_STREAM("Goal " << current_waypoint_idx << " not reached. State: " << state.toString());
        // Optionally: break or retry
        break;
      }
    } else {
      ROS_WARN_STREAM("Timed out waiting for move_base to reach goal " << current_waypoint_idx);
      // Optionally: break or retry
      break;
    }
    ros::spinOnce();
    publish_rate.sleep();
  }
  ROS_INFO("Waypoint_publisher node shutting down.");
  return 0;
}
