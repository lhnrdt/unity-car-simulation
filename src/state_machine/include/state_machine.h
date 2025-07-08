#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <nav_msgs/Odometry.h>
#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>

// Custom message includes
#include "communication/ObjectArray.h"
#include "communication/TrafficLightState.h"
#include "communication/Path.h"
#include "communication/FollowTrajectoryAction.h"

// Service includes
#include "communication/reset_planner.h"

class StateMachine {
public:
    StateMachine(ros::NodeHandle& nh);
    ~StateMachine();

private:
    // ROS node handle
    ros::NodeHandle nh_;
    
    // Publishers
    ros::Publisher current_state_pub_;
    
    // Subscribers
    ros::Subscriber objects_sub_;
    ros::Subscriber traffic_light_sub_;
    ros::Subscriber odometry_sub_;
    ros::Subscriber global_path_sub_;
    
    // Service clients
    ros::ServiceClient reset_planner_client_;
    
    // Action clients
    actionlib::SimpleActionClient<communication::FollowTrajectoryAction> follow_trajectory_client_;
    
    // Timer for state machine updates
    ros::Timer state_timer_;
    
    // Current state and data
    enum DrivingState {
        IDLE,
        FOLLOW_PATH,
        STOP_AT_TRAFFIC_LIGHT,
        AVOID_OBSTACLE,
        EMERGENCY_STOP,
        ERROR
    };
    
    DrivingState current_state_;
    std::string current_state_string_;
    
    // Latest received data
    communication::ObjectArray::ConstPtr latest_objects_;
    communication::TrafficLightState::ConstPtr latest_traffic_light_;
    nav_msgs::Odometry::ConstPtr latest_odometry_;
    communication::Path::ConstPtr latest_global_path_;
    
    // State machine parameters
    double obstacle_detection_threshold_;  // meters
    double traffic_light_stop_distance_;   // meters
    double emergency_stop_distance_;       // meters
    double state_update_rate_;             // Hz
    
    // Callback functions
    void objectsCallback(const communication::ObjectArray::ConstPtr& msg);
    void trafficLightCallback(const communication::TrafficLightState::ConstPtr& msg);
    void odometryCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void globalPathCallback(const communication::Path::ConstPtr& msg);
    void stateTimerCallback(const ros::TimerEvent& event);
    
    // State machine logic functions
    void updateState();
    void executeCurrentState();
    void transitionToState(DrivingState new_state);
    std::string stateToString(DrivingState state);
    
    // Helper functions
    bool isObstacleDetected();
    bool isTrafficLightRed();
    bool isEmergencyStopRequired();
    double calculateDistanceToObstacle();
    double calculateDistanceToTrafficLight();
    
    // Action handling
    void sendTrajectoryGoal();
    void cancelTrajectoryGoal();
    void handleTrajectoryFeedback();
};

#endif // STATE_MACHINE_H 