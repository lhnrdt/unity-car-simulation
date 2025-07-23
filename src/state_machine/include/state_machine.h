#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <nav_msgs/Odometry.h>
#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>
#include <std_msgs/Bool.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Float64.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <geometry_msgs/Twist.h>
#include <communication/SetPlannerMode.h>

// Custom message includes
#include "communication/TrafficLight.h"
#include "communication/TrafficLights.h"
#include "communication/DrivingState.h"
#include "communication/Cars.h"

class StateMachine {
public:
    StateMachine(ros::NodeHandle& nh);
    ~StateMachine();
    
    void setMoveBaseClient(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* client);

private:
    // ROS node handle
    ros::NodeHandle nh_;
    
    // Publishers
    ros::Publisher driving_state_pub_; // Publisher for DrivingState.msg
    ros::Publisher cmd_vel_pub_;
    
    // Subscribers
    ros::Subscriber traffic_light_state_sub_; // /perception/traffic_light
    ros::Subscriber traffic_light_detected_sub_; // /perception/traffic_light/detected
    ros::Subscriber odometry_sub_;
    ros::Subscriber global_path_sub_;
    ros::Subscriber waypoint_path_sub_; // New subscriber for /waypoint_path
    ros::Subscriber cars_sub_; // /perception/cars
    
    // Timer for state machine updates
    ros::Timer state_timer_;
    
    // Current state and data
    enum DrivingState {
        IDLE,
        FOLLOW_PATH,
        STOP_AT_TRAFFIC_LIGHT,
        EMERGENCY_STOP,
        ERROR
    };
    
    DrivingState current_state_;
    std::string current_state_string_;
    
    // Latest received data
    communication::TrafficLight::ConstPtr latest_traffic_light_state_; // Use the new message
    std_msgs::Bool::ConstPtr latest_traffic_light_detected_;
    geometry_msgs::PoseStamped::ConstPtr latest_odometry_;
    nav_msgs::Path::ConstPtr latest_waypoint_path_; // Store latest waypoints
    communication::Cars::ConstPtr latest_cars_;
    
    // State machine parameters
    double obstacle_detection_threshold_;  // meters
    double traffic_light_stop_distance_;   // meters
    double emergency_stop_distance_;       // meters
    double state_update_rate_;             // Hz
    
    // Member variable to track last received traffic light message time
    ros::Time last_traffic_light_msg_time_;
    ros::Time last_cars_msg_time_; // New member variable for cars message time
    
    // Move base action client
    actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* move_base_ac_ = nullptr;
    ros::ServiceClient planner_mode_client_;

    // Callback functions
    void trafficLightStateCallback(const communication::TrafficLights::ConstPtr& msg);
    void trafficLightDetectedCallback(const std_msgs::Bool::ConstPtr& msg);
    void odometryCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void waypointPathCallback(const nav_msgs::Path::ConstPtr& msg); // New callback
    void carsCallback(const communication::Cars::ConstPtr& msg);
    void stateTimerCallback(const ros::TimerEvent& event);
    
    // State machine logic functions
    void updateState();
    void startController();
    void executeCurrentState();
    void sendStopAtRedLightGoal();
    void forceStopCar();
    void publishState(DrivingState state);
    void transitionToState(DrivingState new_state);
    std::string stateToString(DrivingState state);
    
    // Helper functions
    bool needToStopForTrafficLight();
    bool isEmergencyStopRequired();
    bool areWaypointsAvailable();
    double calculateDistanceToTrafficLight();
    bool isTrafficLightGreen(); 
};

#endif // STATE_MACHINE_H