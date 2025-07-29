#pragma once

#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>
#include <communication/SetPlannerMode.h>
#include <communication/StartStopAction.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <memory>
#include <string>

// Custom message includes
#include "communication/Cars.h"
#include "communication/DrivingState.h"
#include "communication/TrafficLight.h"
#include "communication/TrafficLights.h"

class StateMachine {
 public:
  StateMachine(ros::NodeHandle& nh);
  ~StateMachine();

  void setMoveBaseClient(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* client);

 private:
  ros::NodeHandle nh_;

  // Publishers
  ros::Publisher driving_state_pub_;
  ros::Publisher cmd_vel_pub_;

  // Subscribers
  ros::Subscriber traffic_light_state_sub_;  // /perception/traffic_lights
  ros::Subscriber odometry_sub_;
  ros::Subscriber waypoint_path_sub_;

  // Timer for state machine updates
  ros::Timer state_timer_;

  // Current state and data
  enum DrivingState { IDLE, FOLLOW_PATH, STOP_AT_TRAFFIC_LIGHT, ERROR };
  DrivingState current_state_;
  std::string current_state_string_;

  // Latest received data
  communication::TrafficLight::ConstPtr latest_traffic_light_state_;
  geometry_msgs::PoseStamped::ConstPtr latest_odometry_;
  nav_msgs::Path::ConstPtr latest_waypoint_path_;
  communication::Cars::ConstPtr latest_cars_;

  // State machine parameters
  double state_update_rate_;  // Hz

  // For traffic light handling
  int red_detection_count_ = 0;
  int green_detection_count_ = 0;

  // Additional parameters loaded from YAML
  double no_traffic_light_seen_timeout_;           // seconds before resetting stale data
  double traffic_light_stop_distance_;             // meters before traffic light to stop
  double traffic_light_consideration_distance_;    // meters to consider traffic light
  double traffic_light_confidence_threshold_;      // minimum confidence to consider a traffic light
  double traffic_light_detection_count_threshold;  // number of detections to confirm a traffic light state
  double ignore_red_duration_;                     // seconds to ignore red lights

  ros::Time ignore_red_until_;  // time until which red lights are ignored

  // Member variable to track last received traffic light message time
  ros::Time last_traffic_light_msg_time_;

  // Controller action client
  std::unique_ptr<actionlib::SimpleActionClient<communication::StartStopAction>> controller_action_client_;
  bool controller_running_; 
  // Move base action client
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* move_base_ac_;
  ros::ServiceClient planner_mode_client_;

  // Callback functions
  void trafficLightStateCallback(const communication::TrafficLights::ConstPtr& msg);
  void odometryCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
  void waypointPathCallback(const nav_msgs::Path::ConstPtr& msg);
  void stateTimerCallback(const ros::TimerEvent& event);

  // State machine logic functions
  void updateState();
  void UpdateLastDetectedTrafficLight(const communication::TrafficLight* best_light);
  void startController();
  void sendStopAtRedLightGoal();
  void forceStopCar();
  void checkForEmergencyStop();
  void publishState(DrivingState state);
  void transitionToState(DrivingState new_state);
  bool needToStopForTrafficLight();
  move_base_msgs::MoveBaseGoal createStopAtRedLightGoal(double traffic_light_distance);
  bool areWaypointsAvailable();
  bool isTrafficLightGreen();
  
  // Helper functions
  std::string stateToString(DrivingState state);
};