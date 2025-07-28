#include "state_machine/state_machine_node.h"
#include <actionlib/client/simple_action_client.h>
#include <angles/angles.h>
#include <communication/StartStopAction.h>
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
  pnh.param("obstacle_detection_threshold", obstacle_detection_threshold_, 5.0);
  pnh.param("traffic_light_consideration_distance", traffic_light_consideration_distance_, 15.0);
  pnh.param("emergency_stop_distance", emergency_stop_distance_, 10.0);
  pnh.param("state_update_rate", state_update_rate_, 10.0);
  // Load additional parameters
  pnh.param("no_traffic_light_seen_timeout", no_traffic_light_seen_timeout_, 4.0);
  pnh.param("traffic_light_stop_distance", traffic_light_stop_distance_, 10.0);
  pnh.param("car_on_path_dist", car_on_path_dist_, 2.0);
  pnh.param("car_in_front_angle", car_in_front_angle_, 0.7853981633974483);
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
  cars_sub_ = nh_.subscribe("/perception/cars", 1, &StateMachine::carsCallback, this);
  odometry_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &StateMachine::odometryCallback, this);
  waypoint_path_sub_ = nh_.subscribe("/waypoint_path", 1, &StateMachine::waypointPathCallback, this);  // New subscriber

  // Initialize action client for controller
  controller_action_client_.reset(
      new actionlib::SimpleActionClient<communication::StartStopAction>("/controller_action", true));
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
  // Find the traffic light with the highest confidence, ignoring YELLOW
  const communication::TrafficLight* best_light = nullptr;
  for (const auto& light : msg->lights) {
    if (!best_light || light.confidence > best_light->confidence) {
      best_light = &light;
    }
  }
  if (best_light) {
    // update detection counters for red/green
    if (best_light->state == communication::TrafficLight::RED) {
      red_detection_count_++;
      green_detection_count_ = 0;
    } else if (best_light->state == communication::TrafficLight::GREEN) {
      green_detection_count_++;
      red_detection_count_ = 0;
    } else {
      // reset counters for other colors
      red_detection_count_ = 0;
      green_detection_count_ = 0;
    }
    // only accept RED/GREEN after 3 consecutive detections
    if ((best_light->state == communication::TrafficLight::RED && red_detection_count_ < 3) ||
        (best_light->state == communication::TrafficLight::GREEN && green_detection_count_ < 3)) {
      ROS_DEBUG("Ignoring %s, count %d/%d", best_light->state == communication::TrafficLight::RED ? "RED" : "GREEN",
                best_light->state == communication::TrafficLight::RED ? red_detection_count_ : green_detection_count_,
                3);
      return;
    }
    // Store as a shared pointer after consistent detection
    latest_traffic_light_state_ = boost::make_shared<communication::TrafficLight>(*best_light);
    last_traffic_light_msg_time_ = ros::Time::now();
    ROS_DEBUG("Traffic light state: %u, detected: %s, distance: %.2f, confidence: %.2f", best_light->state,
              best_light->detected ? "true" : "false", best_light->distance, best_light->confidence);
    std::string color_state;
    switch (best_light->state) {
      case communication::TrafficLight::RED:
        color_state = "\033[1;31mRED\033[0m";
        break;
      case communication::TrafficLight::YELLOW:
        color_state = "\033[1;33mYELLOW\033[0m";
        break;
      case communication::TrafficLight::GREEN:
        color_state = "\033[1;32mGREEN\033[0m";
        break;
      default:
        color_state = "UNKNOWN";
        break;
    }
    ROS_INFO_THROTTLE(2.0, "[TrafficLight] State: %u (%s), Detected: %s, Distance: %.2f m, Confidence: %.2f",
                      best_light->state, color_state.c_str(), best_light->detected ? "true" : "false",
                      best_light->distance, best_light->confidence);
    // update detection counters for red/green
    if (best_light->state == communication::TrafficLight::RED) {
      red_detection_count_++;
      green_detection_count_ = 0;
    } else if (best_light->state == communication::TrafficLight::GREEN) {
      green_detection_count_++;
      red_detection_count_ = 0;
    } else {
      // reset counters for other colors
      red_detection_count_ = 0;
      green_detection_count_ = 0;
    }
    // only accept red/green after 3 consecutive detections
    if ((best_light->state == communication::TrafficLight::RED && red_detection_count_ < 3) ||
        (best_light->state == communication::TrafficLight::GREEN && green_detection_count_ < 3)) {
      ROS_DEBUG("Ignoring %s, count %d/%d", best_light->state == communication::TrafficLight::RED ? "RED" : "GREEN",
                best_light->state == communication::TrafficLight::RED ? red_detection_count_ : green_detection_count_,
                3);
      return;
    }
  } else {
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
  // Reset traffic light state if no new data for 4 seconds
  if (latest_traffic_light_state_ &&
      (ros::Time::now() - last_traffic_light_msg_time_).toSec() > no_traffic_light_seen_timeout_) {
    latest_traffic_light_state_.reset();
    ROS_WARN_THROTTLE(no_traffic_light_seen_timeout_, "No traffic light data received for >%.1fs, resetting state.",
                      no_traffic_light_seen_timeout_);
  }
  // Reset cars state if no new data for 4 seconds
  if (latest_cars_ && (ros::Time::now() - last_cars_msg_time_).toSec() > no_traffic_light_seen_timeout_) {
    latest_cars_.reset();
    ROS_WARN_THROTTLE(no_traffic_light_seen_timeout_, "No cars data received for >%.1fs, resetting state.",
                      no_traffic_light_seen_timeout_);
  }
  // Update state based on current conditions
  updateState();
}

void StateMachine::updateState() {
  DrivingState new_state = current_state_;

  //Find out new state based on current conditions
  switch (current_state_) {
    case EMERGENCY_STOP:
      if (isEmergencyStopRequired()) {
        new_state = EMERGENCY_STOP;
      } else if (needToStopForTrafficLight()) {
        new_state = STOP_AT_TRAFFIC_LIGHT;
      } else if (latest_waypoint_path_ && !latest_waypoint_path_->poses.empty()) {
        new_state = FOLLOW_PATH;
      } else {
        new_state = IDLE;
      }
      break;
    case STOP_AT_TRAFFIC_LIGHT:
      // Only switch to FOLLOW_PATH if green light is detected
      if (isTrafficLightGreen()) {
        new_state = FOLLOW_PATH;
      } else if (isEmergencyStopRequired()) {
        new_state = EMERGENCY_STOP;
      } else {
        new_state = STOP_AT_TRAFFIC_LIGHT;
      }
      break;
    case FOLLOW_PATH:
      if (isEmergencyStopRequired()) {
        new_state = EMERGENCY_STOP;
      } else if (needToStopForTrafficLight()) {
        new_state = STOP_AT_TRAFFIC_LIGHT;
      } else if (!areWaypointsAvailable()) {
        new_state = IDLE;
      } else {
        new_state = FOLLOW_PATH;
      }
      break;
    case IDLE:
    default:
      if (isEmergencyStopRequired()) {
        new_state = EMERGENCY_STOP;
      } else if (needToStopForTrafficLight()) {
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

// Helper to check for green light
bool StateMachine::isTrafficLightGreen() {
  // Dissect conditions for proceeding on green
  if (!latest_traffic_light_state_) {
    ROS_INFO_THROTTLE(2.0, "No traffic light state available: cannot proceed");
    return false;
  }
  if (!latest_traffic_light_state_->detected) {
    ROS_INFO_THROTTLE(2.0, "Traffic light not detected: cannot proceed");
    return false;
  }
  switch (latest_traffic_light_state_->state) {
    case communication::TrafficLight::GREEN:
      ROS_INFO_THROTTLE(2.0, "Traffic light is GREEN: can proceed");
      return true;
    case communication::TrafficLight::YELLOW:
      ROS_INFO_THROTTLE(2.0, "Traffic light is YELLOW: cannot proceed");
      return false;
    case communication::TrafficLight::RED:
      ROS_INFO_THROTTLE(2.0, "Traffic light is RED: cannot proceed");
      return false;
    default:
      ROS_INFO_THROTTLE(2.0, "Traffic light state UNKNOWN: cannot proceed");
      return false;
  }
}

bool StateMachine::areWaypointsAvailable() {
  return latest_waypoint_path_ && !latest_waypoint_path_->poses.empty();
}

void StateMachine::setMoveBaseClient(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* client) {
  move_base_ac_ = client;
}

void StateMachine::transitionToState(DrivingState new_state) {
  ROS_INFO("State transition: %s -> %s", stateToString(current_state_).c_str(), stateToString(new_state).c_str());

  // If transitioning from STOP_AT_TRAFFIC_LIGHT to FOLLOW_PATH, ignore red lights for a duration
  if (current_state_ == STOP_AT_TRAFFIC_LIGHT && new_state == FOLLOW_PATH) {
    ignore_red_until_ = ros::Time::now() + ros::Duration(ignore_red_duration_);
    ROS_INFO("Ignoring red lights until %.2f seconds", ignore_red_until_.toSec());
  }
  // Start controller if entering FOLLOW_PATH
  if (!controller_running_ && new_state == FOLLOW_PATH) {
    startController();
  }

  if (new_state == FOLLOW_PATH || new_state == IDLE) {
    // Call SetPlannerMode service in trajectory_planner with mode_name="STRICT"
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

  // If leaving FOLLOW_PATH, stop the car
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

  // If leaving FOLLOW_PATH, stop the car
  if (new_state == EMERGENCY_STOP && move_base_ac_) {
    //Cancel all goals of move_base in trajectory planner
    move_base_ac_->cancelAllGoals();
    forceStopCar();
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
  communication::StartStopGoal goal;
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
    ROS_WARN_THROTTLE(2.0, "Cannot send stop-at-red-light goal: missing data: %s", missing.c_str());
    forceStopCar();
    return;
  }

  double traffic_light_distance = latest_traffic_light_state_->distance;
  if (traffic_light_distance < 0.1 || traffic_light_distance > traffic_light_consideration_distance_) {
    ROS_WARN_THROTTLE(2.0, "Invalid traffic light distance: %.2f . Force stop!", traffic_light_distance);
    forceStopCar();
    return;
  }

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

  // Send goal to move_base
  move_base_ac_->sendGoal(goal);
  ROS_INFO_THROTTLE(2.0,
                    "Sent stop-at-red-light goal to move_base: (%.2f, %.2f), yaw=%.2f, traffic_light_distance=%.2f",
                    goal_x, goal_y, ego_yaw, traffic_light_distance);
}

void StateMachine::forceStopCar() {
  geometry_msgs::Twist stop_twist;
  stop_twist.linear.x = 0.0;
  stop_twist.angular.z = 0.0;
  cmd_vel_pub_.publish(stop_twist);
  ROS_INFO("Force stopped the car by publishing zero velocity.");
}

std::string StateMachine::stateToString(DrivingState state) {
  switch (state) {
    case IDLE:
      return "IDLE";
    case FOLLOW_PATH:
      return "FOLLOW_PATH";
    case STOP_AT_TRAFFIC_LIGHT:
      return "STOP_AT_TRAFFIC_LIGHT";
    case EMERGENCY_STOP:
      return "EMERGENCY_STOP";
    case ERROR:
      return "ERROR";
    default:
      return "UNKNOWN";
  }
}

bool StateMachine::needToStopForTrafficLight() {
  // If within ignore duration after green transition, do not stop for red
  if (ros::Time::now() < ignore_red_until_) {
    ROS_INFO_THROTTLE(.5, "Ignoring red lights, within grace period");
    latest_traffic_light_state_.reset();  // Reset state to avoid stopping
    return false;
  }

  // If no traffic light state available, do not stop
  if (!latest_traffic_light_state_ || !latest_traffic_light_state_->detected) {
    return false;
  }

  bool within_distance = latest_traffic_light_state_->distance < traffic_light_consideration_distance_;
  bool is_red = latest_traffic_light_state_->state == communication::TrafficLight::RED;

  if (is_red) {
    ROS_INFO("Stopping for traffic light: is_red=%s, within_distance=%.2f < %.2f", is_red ? "true" : "false",
             latest_traffic_light_state_->distance, traffic_light_consideration_distance_);
  }

  // If traffic light is RED and within consideration distance, stop
  return is_red && within_distance;
}

bool StateMachine::isEmergencyStopRequired() {
  return false;  // skip original logic for emergency stop for now
  if (!latest_cars_ || latest_cars_->cars.empty() || !latest_odometry_ || !latest_waypoint_path_ ||
      latest_waypoint_path_->poses.empty()) {
    return false;
  }

  // Get ego position and heading
  const auto& ego_pose = latest_odometry_->pose;
  double ego_x = ego_pose.position.x;
  double ego_y = ego_pose.position.y;
  double ego_yaw = tf::getYaw(ego_pose.orientation);

  // Use the next waypoint as the reference
  const auto& next_wp = latest_waypoint_path_->poses.front().pose;
  double wp_x = next_wp.position.x;
  double wp_y = next_wp.position.y;

  // Thresholds
  // use configured member variables

  for (const auto& car : latest_cars_->cars) {
    double car_x = car.position.x;
    double car_y = car.position.y;

    // Distance to next waypoint
    double dist_to_wp = std::hypot(car_x - wp_x, car_y - wp_y);

    // Vector from ego to car
    double dx = car_x - ego_x;
    double dy = car_y - ego_y;
    double angle_to_car = std::atan2(dy, dx);
    double angle_diff = std::fabs(angles::shortest_angular_distance(ego_yaw, angle_to_car));

    // Check if car is close to the path and in front
    if (dist_to_wp < car_on_path_dist_ && angle_diff < car_in_front_angle_) {
      ROS_WARN_THROTTLE(1.0, "Emergency stop: Car detected on trajectory (dist=%.2f, angle=%.2f deg)", dist_to_wp,
                        angle_diff * 180.0 / M_PI);
      return true;
    }
  }

  // Fallback: original emergency stop logic (e.g., very close car)
  double min_distance = std::numeric_limits<double>::max();
  for (const auto& car : latest_cars_->cars) {
    if (car.isObstacle && car.distance < min_distance) {
      min_distance = car.distance;
    }
  }
  return min_distance < emergency_stop_distance_;
}

// Remove all code related to FollowTrajectoryAction, action client, sendGoal, cancelGoal, and related logic
// Remove includes for actionlib or FollowTrajectoryAction
// Remove executeCurrentState logic for sending trajectory goals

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