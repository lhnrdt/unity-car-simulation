#include "state_machine.h"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

StateMachine::StateMachine(ros::NodeHandle& nh) : nh_(nh), 
    follow_trajectory_client_("follow_trajectory", true) {
    
    // Initialize state
    current_state_ = IDLE;
    current_state_string_ = "IDLE";
    
    // Load parameters from ROS parameter server
    nh_.param("obstacle_detection_threshold", obstacle_detection_threshold_, 5.0);
    nh_.param("traffic_light_stop_distance", traffic_light_stop_distance_, 10.0);
    nh_.param("emergency_stop_distance", emergency_stop_distance_, 2.0);
    nh_.param("state_update_rate", state_update_rate_, 10.0);
    
    // Initialize publishers
    current_state_pub_ = nh_.advertise<std_msgs::String>("/current_state", 1);
    
    // Initialize subscribers
    objects_sub_ = nh_.subscribe("/perception/objects", 1, &StateMachine::objectsCallback, this);
    traffic_light_sub_ = nh_.subscribe("/perception/traffic_light", 1, &StateMachine::trafficLightCallback, this);
    odometry_sub_ = nh_.subscribe("/odometry", 1, &StateMachine::odometryCallback, this);
    global_path_sub_ = nh_.subscribe("/global_path", 1, &StateMachine::globalPathCallback, this);
    
    // Initialize service clients
    reset_planner_client_ = nh_.serviceClient<communication::reset_planner>("/reset_planner");
    
    // Initialize timer for state machine updates
    state_timer_ = nh_.createTimer(ros::Duration(1.0 / state_update_rate_), 
                                  &StateMachine::stateTimerCallback, this);
    
    ROS_INFO("State Machine initialized. Waiting for action server...");
    
    // Wait for action server to come up
    follow_trajectory_client_.waitForServer(ros::Duration(5.0));
    if (follow_trajectory_client_.isServerConnected()) {
        ROS_INFO("Follow trajectory action server connected!");
    } else {
        ROS_WARN("Follow trajectory action server not available!");
    }
    
    ROS_INFO("State Machine ready!");
}

StateMachine::~StateMachine() {
    // Cancel any ongoing actions
    if (follow_trajectory_client_.isServerConnected()) {
        follow_trajectory_client_.cancelAllGoals();
    }
}

void StateMachine::objectsCallback(const communication::ObjectArray::ConstPtr& msg) {
    latest_objects_ = msg;
    ROS_DEBUG("Received %lu objects", msg->objects.size());
}

void StateMachine::trafficLightCallback(const communication::TrafficLightState::ConstPtr& msg) {
    latest_traffic_light_ = msg;
    ROS_DEBUG("Traffic light state: %d", msg->state);
}

void StateMachine::odometryCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    latest_odometry_ = msg;
    ROS_DEBUG("Odometry received - Position: (%.2f, %.2f)", 
              msg->pose.pose.position.x, msg->pose.pose.position.y);
}

void StateMachine::globalPathCallback(const communication::Path::ConstPtr& msg) {
    latest_global_path_ = msg;
    ROS_DEBUG("Global path received with %lu poses", msg->poses.size());
}

void StateMachine::stateTimerCallback(const ros::TimerEvent& event) {
    // Update state based on current conditions
    updateState();
    
    // Execute current state
    executeCurrentState();
    
    // Publish current state
    std_msgs::String state_msg;
    state_msg.data = current_state_string_;
    current_state_pub_.publish(state_msg);
}

void StateMachine::updateState() {
    DrivingState new_state = current_state_;
    
    // Check for emergency conditions first
    if (isEmergencyStopRequired()) {
        new_state = EMERGENCY_STOP;
    }
    // Check for traffic light
    else if (isTrafficLightRed() && calculateDistanceToTrafficLight() < traffic_light_stop_distance_) {
        new_state = STOP_AT_TRAFFIC_LIGHT;
    }
    // Check for obstacles
    else if (isObstacleDetected()) {
        new_state = AVOID_OBSTACLE;
    }
    // If we have a path and no obstacles, follow it
    else if (latest_global_path_ && !latest_global_path_->poses.empty()) {
        new_state = FOLLOW_PATH;
    }
    // Default to idle
    else {
        new_state = IDLE;
    }
    
    // Transition to new state if different
    if (new_state != current_state_) {
        transitionToState(new_state);
    }
}

void StateMachine::executeCurrentState() {
    switch (current_state_) {
        case IDLE:
            // Do nothing, wait for path
            break;
            
        case FOLLOW_PATH:
            if (!follow_trajectory_client_.isServerConnected()) {
                ROS_WARN_THROTTLE(5.0, "Trajectory planner not available!");
                break;
            }
            
            // Send trajectory goal if not already active
            if (follow_trajectory_client_.getState() == actionlib::SimpleClientGoalState::PENDING ||
                follow_trajectory_client_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                sendTrajectoryGoal();
            }
            break;
            
        case STOP_AT_TRAFFIC_LIGHT:
            // Cancel trajectory following and stop
            cancelTrajectoryGoal();
            ROS_INFO_THROTTLE(2.0, "Stopping at traffic light");
            break;
            
        case AVOID_OBSTACLE:
            // Cancel current trajectory and request replanning
            cancelTrajectoryGoal();
            ROS_INFO_THROTTLE(2.0, "Avoiding obstacle");
            break;
            
        case EMERGENCY_STOP:
            // Cancel all goals and stop immediately
            cancelTrajectoryGoal();
            ROS_WARN_THROTTLE(1.0, "EMERGENCY STOP!");
            break;
            
        case ERROR:
            // Try to recover by resetting planner
            ROS_ERROR_THROTTLE(5.0, "State machine in ERROR state, attempting recovery...");
            communication::reset_planner srv;
            if (reset_planner_client_.call(srv)) {
                ROS_INFO("Planner reset successful");
                transitionToState(IDLE);
            } else {
                ROS_ERROR("Failed to reset planner");
            }
            break;
    }
}

void StateMachine::transitionToState(DrivingState new_state) {
    ROS_INFO("State transition: %s -> %s", 
             stateToString(current_state_).c_str(), 
             stateToString(new_state).c_str());
    
    current_state_ = new_state;
    current_state_string_ = stateToString(new_state);
}

std::string StateMachine::stateToString(DrivingState state) {
    switch (state) {
        case IDLE: return "IDLE";
        case FOLLOW_PATH: return "FOLLOW_PATH";
        case STOP_AT_TRAFFIC_LIGHT: return "STOP_AT_TRAFFIC_LIGHT";
        case AVOID_OBSTACLE: return "AVOID_OBSTACLE";
        case EMERGENCY_STOP: return "EMERGENCY_STOP";
        case ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}

bool StateMachine::isObstacleDetected() {
    if (!latest_objects_ || !latest_odometry_) {
        return false;
    }
    
    double distance = calculateDistanceToObstacle();
    return distance < obstacle_detection_threshold_;
}

bool StateMachine::isTrafficLightRed() {
    if (!latest_traffic_light_) {
        return false;
    }
    return latest_traffic_light_->state == communication::TrafficLightState::RED;
}

bool StateMachine::isEmergencyStopRequired() {
    if (!latest_objects_ || !latest_odometry_) {
        return false;
    }
    
    double distance = calculateDistanceToObstacle();
    return distance < emergency_stop_distance_;
}

double StateMachine::calculateDistanceToObstacle() {
    if (!latest_objects_ || !latest_odometry_) {
        return std::numeric_limits<double>::max();
    }
    
    double min_distance = std::numeric_limits<double>::max();
    
    for (const auto& object : latest_objects_->objects) {
        // Calculate distance between vehicle and object
        double dx = object.pose.position.x - latest_odometry_->pose.pose.position.x;
        double dy = object.pose.position.y - latest_odometry_->pose.pose.position.y;
        double distance = std::sqrt(dx*dx + dy*dy);
        
        if (distance < min_distance) {
            min_distance = distance;
        }
    }
    
    return min_distance;
}

double StateMachine::calculateDistanceToTrafficLight() {
    // This is a simplified implementation
    // In a real system, you would need to know the traffic light position
    // For now, we'll assume traffic lights are detected within a certain range
    if (!latest_traffic_light_) {
        return std::numeric_limits<double>::max();
    }
    
    // Simplified: assume traffic light is detected if we have traffic light data
    return 5.0; // Placeholder distance
}

void StateMachine::sendTrajectoryGoal() {
    if (!latest_global_path_ || latest_global_path_->poses.empty()) {
        ROS_WARN("No global path available for trajectory goal");
        return;
    }
    
    communication::FollowTrajectoryGoal goal;
    
    // Convert global path to trajectory (simplified)
    // In a real implementation, the trajectory planner would handle this
    goal.trajectory.poses = latest_global_path_->poses;
    
    // Send the goal
    follow_trajectory_client_.sendGoal(goal,
        boost::bind(&StateMachine::handleTrajectoryFeedback, this),
        actionlib::SimpleActionClient<communication::FollowTrajectoryAction>::SimpleActiveCallback(),
        actionlib::SimpleActionClient<communication::FollowTrajectoryAction>::SimpleFeedbackCallback());
    
    ROS_INFO("Sent trajectory goal with %lu poses", goal.trajectory.poses.size());
}

void StateMachine::cancelTrajectoryGoal() {
    if (follow_trajectory_client_.isServerConnected()) {
        follow_trajectory_client_.cancelAllGoals();
        ROS_INFO("Cancelled trajectory goals");
    }
}

void StateMachine::handleTrajectoryFeedback() {
    // This function is called when trajectory feedback is received
    // Add logging or additional logic here
    ROS_DEBUG("Received trajectory feedback");
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "state_machine");
    ros::NodeHandle nh;
    
    StateMachine state_machine(nh);
    
    ros::spin();
    
    return 0;
} 