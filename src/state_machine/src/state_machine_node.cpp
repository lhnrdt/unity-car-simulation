#include "state_machine/state_machine_node.h"
#include <actionlib/client/simple_action_client.h>
#include <angles/angles.h>
#include <control/StartStopAction.h>
#include <geometry_msgs/PoseStamped.h>  // for PoseStamped
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Bool.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>              // for std::max
#include <boost/make_shared.hpp>  // for boost::make_shared
#include <cmath>                  // for std::hypot, std::atan2, std::max
#include <limits>                 // for std::numeric_limits
#include <memory>                 // for std::unique_ptr
#include <string>                 // for std::string

StateMachine::StateMachine(ros::NodeHandle& nh) : nh_(nh), controller_running_(false), move_base_ac_(nullptr) {
  // Initialize state
  current_state_ = IDLE;
  current_state_string_ = "IDLE";
  // Load parameters from ROS parameter server
  ros::NodeHandle pnh("~");
  pnh.param("traffic_light_consideration_distance", traffic_light_consideration_distance_, 15.0);
  pnh.param("emergency_stop_distance", emergency_stop_distance_, 10.0);
  pnh.param("state_update_rate", state_update_rate_, 10.0);
  // Load additional parameters
  pnh.param("no_traffic_light_seen_timeout", no_traffic_light_seen_timeout_, 10.0);
  pnh.param("traffic_light_stop_distance", traffic_light_stop_distance_, 10.0);
  pnh.param("traffic_light_confidence_threshold", traffic_light_confidence_threshold_, 0.7);
  pnh.param("traffic_light_detection_count_threshold", traffic_light_detection_count_threshold, 5.0);
  // Duration to ignore red lights after green transition
  pnh.param("ignore_red_duration", ignore_red_duration_, 8.0);
  // Initialize ignore red until time
  ignore_red_until_ = ros::Time(0);
  red_detection_count_ = 0;
  green_detection_count_ = 0;

  // Initialize publishers
  driving_state_pub_ = nh_.advertise<communication::DrivingState>("/driving_state", 1);
  cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1, true);

  // Initialize subscribers
  traffic_light_state_sub_ =
      nh_.subscribe("/perception/traffic_lights", 1, &StateMachine::trafficLightStateCallback, this);
  //cars_sub_ = nh_.subscribe("/perception/cars", 1, &StateMachine::carsCallback, this);
  odometry_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &StateMachine::odometryCallback, this);
  waypoint_path_sub_ = nh_.subscribe("/waypoint_path", 1, &StateMachine::waypointPathCallback, this);  // New subscriber

  // Initialize action client for controller
  controller_action_client_.reset(
      new actionlib::SimpleActionClient<control::StartStopAction>("/controller_action", true));
  ROS_INFO("Waiting for controller action server...");
  controller_action_client_->waitForServer();
  ROS_INFO("Connected to controller action server.");

  // Initialize planner mode service client
  planner_mode_client_ = nh_.serviceClient<communication::SetPlannerMode>("/planner/set_mode");

  //Sleep to allow subscribers to connect
  ros::Duration(2.0).sleep();

  // Initialize timer for state machine updates
  state_timer_ = nh_.createTimer(ros::Duration(1.0 / state_update_rate_), &StateMachine::stateTimerCallback, this);

  ROS_INFO("State Machine ready!");
}

StateMachine::~StateMachine() {
  ROS_INFO("State Machine destroyed!");
}

void StateMachine::trafficLightStateCallback(const communication::TrafficLights::ConstPtr& msg) {
  if (!msg || msg->lights.empty()) {
    latest_traffic_light_state_.reset();
    return;
  }

  bool seen_red = false;
  bool seen_green = false;
  // Find the traffic light with the highest confidence, ignoring YELLOW
  const communication::TrafficLight* best_light = nullptr;
  for (const auto& light : msg->lights) {
    if (light.state == communication::TrafficLight::YELLOW) {
      continue;  // Ignore YELLOW lights
    }
    if(light.state == communication::TrafficLight::RED) {
      seen_red = true;
    } else if(light.state == communication::TrafficLight::GREEN) {
      seen_green = true;
    }
    if(seen_red && seen_green) {
      // If both red and green lights are seen, ignore this message
      green_detection_count_ = 0;
      red_detection_count_ = 0;
      continue;
    }
    if (light.confidence >= traffic_light_confidence_threshold_) {
      // Only consider lights with confidence above the threshold
      if (!best_light || light.confidence > best_light->confidence) {
        best_light = &light;
      }
    }
  }
  if (best_light) {
    // update detection counters for red/green
    if (best_light->state == communication::TrafficLight::RED) {
      green_detection_count_ = 0;
      red_detection_count_++;
    } else if (best_light->state == communication::TrafficLight::GREEN) {
      red_detection_count_ = 0;
      green_detection_count_++;
    }
    if (green_detection_count_ >= traffic_light_detection_count_threshold ||
        red_detection_count_ >= traffic_light_detection_count_threshold) {
      green_detection_count_ = 0;
      red_detection_count_ = 0;
      UpdateLastDetectedTrafficLight(best_light);
    }
  } else {
    green_detection_count_ = 0;
    red_detection_count_ = 0;
    latest_traffic_light_state_.reset();
    ROS_WARN_THROTTLE(2.0, "No valid (non-YELLOW) traffic light found in message.");
  }
}

void StateMachine::carsCallback(const communication::Cars::ConstPtr& msg) {
  latest_cars_ = msg;
  last_cars_msg_time_ = ros::Time::now();
  ROS_DEBUG("Received %lu cars", msg->cars.size());
  if (msg->cars.size() > 0) {
    ROS_INFO_THROTTLE(2.0, "[Cars] Detected %lu car(s). Closest car distance: %.2f m", msg->cars.size(),
                      (msg->cars.empty() ? -1.0 : msg->cars[0].distance));
  }
}

void StateMachine::UpdateLastDetectedTrafficLight(const communication::TrafficLight* best_light) {
  last_traffic_light_msg_time_ = ros::Time::now();
  latest_traffic_light_state_ = boost::make_shared<communication::TrafficLight>(*best_light);
}

void StateMachine::odometryCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  // Store the latest odometry as a PoseStamped (like in waypoint_publisher_node)
  latest_odometry_ = msg;
  ROS_DEBUG("Odometry received - Position: (%.2f, %.2f)", msg->pose.position.x, msg->pose.position.y);
}

void StateMachine::waypointPathCallback(const nav_msgs::Path::ConstPtr& msg) {
  latest_waypoint_path_ = msg;
  ROS_DEBUG("Waypoint path received with %lu poses", msg->poses.size());
}

void StateMachine::stateTimerCallback(const ros::TimerEvent& event) {
  //reset traffic_light_state if no message received for a while
  if (latest_traffic_light_state_ &&
      (ros::Time::now() - last_traffic_light_msg_time_).toSec() > no_traffic_light_seen_timeout_) {
    ROS_WARN_THROTTLE(no_traffic_light_seen_timeout_, "No traffic light data received for >%.1fs, resetting state.",
                      no_traffic_light_seen_timeout_);
    latest_traffic_light_state_.reset();
  }
  // Update state based on current conditions
  updateState();
}

void StateMachine::updateState() {
  DrivingState new_state = current_state_;

  //Find out new state based on current conditions
  switch (current_state_) {
    case STOP_AT_TRAFFIC_LIGHT:
      // Only switch to FOLLOW_PATH if green light is detected
      if (isTrafficLightGreen()) {
        new_state = FOLLOW_PATH;
      } else {
        StateMachine::checkForEmergencyStop();
        new_state = STOP_AT_TRAFFIC_LIGHT;
      }
      break;
    case FOLLOW_PATH:
      if (needToStopForTrafficLight()) {
        new_state = STOP_AT_TRAFFIC_LIGHT;
      } else if (!areWaypointsAvailable()) {
        new_state = IDLE;
      } else {
        new_state = FOLLOW_PATH;
      }
      break;
    case IDLE:
    default:
      if (needToStopForTrafficLight()) {
        new_state = STOP_AT_TRAFFIC_LIGHT;
      } else if (areWaypointsAvailable()) {
        new_state = FOLLOW_PATH;
      } else {
        new_state = IDLE;
      }
      break;
  }

  // Publish and transition to new state if different
  if (new_state != current_state_) {
    transitionToState(new_state);
  }
}

// Helper to check for green light after stopped at red light
bool StateMachine::isTrafficLightGreen() {
  if (!latest_traffic_light_state_ || !latest_traffic_light_state_->detected) {
    ROS_INFO_THROTTLE(2.0, "No explicit traffic light state available: don't proceed");
    return false;
  }

  if (latest_traffic_light_state_->state != communication::TrafficLight::GREEN) {
    ROS_INFO_THROTTLE(2.0, "Waiting for green light...");
    return false;
  }

  return true;
}

bool StateMachine::areWaypointsAvailable() {
  return latest_waypoint_path_ && !latest_waypoint_path_->poses.empty();
}

void StateMachine::setMoveBaseClient(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* client) {
  move_base_ac_ = client;
}

void StateMachine::transitionToState(DrivingState new_state) {
  ROS_INFO("State transition: %s -> %s", stateToString(current_state_).c_str(), stateToString(new_state).c_str());

  // Start controller if entering FOLLOW_PATH
  if (!controller_running_ && new_state == FOLLOW_PATH) {
    startController();
  }

  // If transitioning from STOP_AT_TRAFFIC_LIGHT to FOLLOW_PATH, ignore red lights for a duration
  if (current_state_ == STOP_AT_TRAFFIC_LIGHT && new_state == FOLLOW_PATH) {
    ignore_red_until_ = ros::Time::now() + ros::Duration(ignore_red_duration_);
    ROS_INFO_THROTTLE(2.0, "Ignoring red lights until %.2f seconds", ignore_red_until_.toSec());
  }

  if (new_state == FOLLOW_PATH || new_state == IDLE) {
    communication::SetPlannerMode srv;
    srv.request.mode_name = "LOOSE";
    if (planner_mode_client_.call(srv)) {
      if (srv.response.success) {
        ROS_INFO_THROTTLE(2.0, "SetPlannerMode service called successfully: LOOSE mode enabled.");
      } else {
        ROS_WARN_THROTTLE(2.0, "SetPlannerMode service responded but failed to set mode: %s.",
                          srv.response.message.c_str());
      }
    } else {
      ROS_ERROR("Failed to call SetPlannerMode service in trajectory_planner.");
    }
  }

  if (new_state == STOP_AT_TRAFFIC_LIGHT && move_base_ac_) {
    //Cancel all goals of move_base in trajectory planner
    move_base_ac_->cancelAllGoals();
    // Call SetPlannerMode service in trajectory_planner with mode_name="STRICT"
    communication::SetPlannerMode srv;
    srv.request.mode_name = "STRICT";
    if (planner_mode_client_.call(srv)) {
      if (srv.response.success) {
        ROS_INFO_THROTTLE(2.0, "SetPlannerMode service called successfully: STRICT mode enabled.");
      } else {
        ROS_WARN_THROTTLE(2.0, "SetPlannerMode service responded but failed to set mode: %s. Forcing stop!",
                          srv.response.message.c_str());
      }
    } else {
      ROS_ERROR("Failed to call SetPlannerMode service in trajectory_planner. Forcing stop!");
    }
    sendStopAtRedLightGoal();
  }

  current_state_ = new_state;
  current_state_string_ = stateToString(new_state);

  publishState(current_state_);
}

void StateMachine::publishState(DrivingState state) {
  communication::DrivingState driving_state_msg;
  driving_state_msg.state = static_cast<uint8_t>(state);
  driving_state_msg.state_name = current_state_string_;
  driving_state_msg.canDrive = (state == FOLLOW_PATH);
  driving_state_pub_.publish(driving_state_msg);
}

void StateMachine::startController() {
  control::StartStopGoal goal;
  goal.start = true;
  goal.enable_logging = false;
  controller_action_client_->sendGoal(goal);
  controller_running_ = true;
  ROS_INFO("StateMachine: Sent START to controller.");
}

void StateMachine::sendStopAtRedLightGoal() {
  if (!move_base_ac_ || !latest_odometry_ || !latest_traffic_light_state_ || !latest_traffic_light_state_->detected) {
    std::string missing;
    if (!move_base_ac_)
      missing += "move_base_ac_ ";
    if (!latest_odometry_)
      missing += "odometry ";
    if (!latest_traffic_light_state_)
      missing += "traffic_light_state ";
    else if (!latest_traffic_light_state_->detected)
      missing += "traffic_light_detected ";
    ROS_WARN_THROTTLE(2.0, "Cannot send stop-at-red-light goal: missing data: %s. Force stop !", missing.c_str());
    forceStopCar();
    return;
  }

  double traffic_light_distance = latest_traffic_light_state_->distance;

  if (traffic_light_distance < traffic_light_stop_distance_) {
    ROS_WARN_THROTTLE(2.0, "Already to close to Traffic light. Force Stop !");
    forceStopCar();
    return;
  }

  move_base_msgs::MoveBaseGoal goal = StateMachine::createStopAtRedLightGoal(traffic_light_distance);

  // Send goal to move_base
  move_base_ac_->sendGoal(goal);
  ROS_INFO_THROTTLE(2.0, "Sent stop-at-red-light goal to move_base: (%.2f, %.2f), traffic_light_distance=%.2f",
                    goal.target_pose.pose.position.x, goal.target_pose.pose.position.y, traffic_light_distance);
}

move_base_msgs::MoveBaseGoal StateMachine::createStopAtRedLightGoal(double traffic_light_distance) {
  // Get current pose
  const auto& ego_pose = latest_odometry_->pose;
  double ego_x = ego_pose.position.x;
  double ego_y = ego_pose.position.y;
  double ego_yaw = tf::getYaw(ego_pose.orientation);

  // Compute goal distance before the light using configured margin
  double goal_distance = std::max(0.0, traffic_light_distance - traffic_light_stop_distance_);

  // Compute goal position in front of the car
  double goal_x = ego_x + goal_distance * std::cos(ego_yaw);
  double goal_y = ego_y + goal_distance * std::sin(ego_yaw);

  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = latest_odometry_->header.frame_id;
  goal.target_pose.header.stamp = ros::Time::now();
  goal.target_pose.pose.position.x = goal_x;
  goal.target_pose.pose.position.y = goal_y;
  goal.target_pose.pose.position.z = 0.0;
  goal.target_pose.pose.orientation = tf::createQuaternionMsgFromYaw(ego_yaw);
  return goal;
}

void StateMachine::checkForEmergencyStop(){
  if (!latest_traffic_light_state_ ) {
    return;
  }
  bool is_red = latest_traffic_light_state_->state == communication::TrafficLight::RED;
  double traffic_light_distance = latest_traffic_light_state_->distance;
  
  if (is_red && traffic_light_distance < traffic_light_stop_distance_) {
    forceStopCar();
  }
}

void StateMachine::forceStopCar() {
  move_base_ac_->cancelAllGoals();
  geometry_msgs::Twist stop_twist;
  stop_twist.linear.x = 0.0;
  stop_twist.angular.z = 0.0;
  cmd_vel_pub_.publish(stop_twist);
}

std::string StateMachine::stateToString(DrivingState state) {
  switch (state) {
    case IDLE:
      return "IDLE";
    case FOLLOW_PATH:
      return "FOLLOW_PATH";
    case STOP_AT_TRAFFIC_LIGHT:
      return "STOP_AT_TRAFFIC_LIGHT";
    case ERROR:
      return "ERROR";
    default:
      return "UNKNOWN";
  }
}

bool StateMachine::needToStopForTrafficLight() {
  // If within ignore duration after green transition, do not stop for red
  if (ros::Time::now() < ignore_red_until_) {
    ROS_INFO_THROTTLE(2.0, "Ignoring red lights, within grace period");
    return false;
  }

  // If no traffic light state available, do not stop
  if (!latest_traffic_light_state_ || !latest_traffic_light_state_->detected) {
    return false;
  }

  
  bool is_red = latest_traffic_light_state_->state == communication::TrafficLight::RED;
  double traffic_light_distance = latest_traffic_light_state_->distance;
  
  if (is_red && traffic_light_distance < traffic_light_stop_distance_) {
    ROS_WARN_THROTTLE(2.0, "Already to close to Traffic light. Force Stop !");
    forceStopCar();
    return false;
  }
  
  bool within_distance = traffic_light_distance < traffic_light_consideration_distance_;

  if (is_red && within_distance) {
    ROS_INFO("Stopping for traffic light!");
    return true;
  }

  return false;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "state_machine");
  ros::NodeHandle nh;

  // Create move_base action client and pass to StateMachine
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> move_base_ac("move_base", true);
  ROS_INFO("Waiting for move_base action server...");
  move_base_ac.waitForServer();
  ROS_INFO("Connected to move_base action server.");

  StateMachine state_machine(nh);
  state_machine.setMoveBaseClient(&move_base_ac);

  ros::spin();
  return 0;
}