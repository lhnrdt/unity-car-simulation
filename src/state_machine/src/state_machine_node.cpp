#include "state_machine.h"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <std_msgs/Bool.h>
#include <nav_msgs/Path.h>
#include <actionlib/client/simple_action_client.h>
#include <control/StartStopAction.h>
#include <tf/tf.h>
#include <angles/angles.h>
#include <geometry_msgs/Twist.h>

// Add member variable for action client and last sent command
std::unique_ptr<actionlib::SimpleActionClient<control::StartStopAction>> controller_action_client_;
bool controller_running_ = false;

StateMachine::StateMachine(ros::NodeHandle& nh) : nh_(nh) {

    // Initialize state
    current_state_ = IDLE;
    current_state_string_ = "IDLE";
    
    // Load parameters from ROS parameter server
    nh_.param("obstacle_detection_threshold", obstacle_detection_threshold_, 5.0);
    nh_.param("traffic_light_stop_distance", traffic_light_stop_distance_, 10.0);
    nh_.param("emergency_stop_distance", emergency_stop_distance_, 2.0);
    nh_.param("state_update_rate", state_update_rate_, 10.0);
    
    // Initialize publishers
    driving_state_pub_ = nh_.advertise<communication::DrivingState>("/driving_state", 1);
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1, true);
    
    // Initialize subscribers
    traffic_light_state_sub_ = nh_.subscribe("/perception/traffic_light", 1, &StateMachine::trafficLightStateCallback, this);
    cars_sub_ = nh_.subscribe("/perception/cars", 1, &StateMachine::carsCallback, this);
    odometry_sub_ = nh_.subscribe("/odometry", 1, &StateMachine::odometryCallback, this);
    global_path_sub_ = nh_.subscribe("/global_path", 1, &StateMachine::globalPathCallback, this);
    waypoint_path_sub_ = nh_.subscribe("/waypoint_path", 1, &StateMachine::waypointPathCallback, this); // New subscriber
    
    // Initialize action client for controller
    controller_action_client_.reset(new actionlib::SimpleActionClient<control::StartStopAction>("/controller_action", true));
    ROS_INFO("Waiting for controller action server...");
    controller_action_client_->waitForServer();
    ROS_INFO("Connected to controller action server.");
    
    // Initialize timer for state machine updates
    state_timer_ = nh_.createTimer(ros::Duration(1.0 / state_update_rate_), 
                                  &StateMachine::stateTimerCallback, this);
    
    
    ROS_INFO("State Machine ready!");
}

StateMachine::~StateMachine() {
    ROS_INFO("State Machine destroyed!");
}

void StateMachine::trafficLightStateCallback(const communication::TrafficLight::ConstPtr& msg) {
    latest_traffic_light_state_ = msg;
    last_traffic_light_msg_time_ = ros::Time::now();
    ROS_DEBUG("Traffic light state: %u, detected: %s, distance: %.2f", msg->state, msg->detected ? "true" : "false", msg->distance);
    ROS_INFO_THROTTLE(2.0, "[TrafficLight] State: %u (%s), Detected: %s, Distance: %.2f m", msg->state, 
        (msg->state == communication::TrafficLight::RED ? "RED" : (msg->state == communication::TrafficLight::YELLOW ? "YELLOW" : (msg->state == communication::TrafficLight::GREEN ? "GREEN" : "UNKNOWN"))),
        msg->detected ? "true" : "false", msg->distance);
}

void StateMachine::carsCallback(const communication::Cars::ConstPtr& msg) {
    latest_cars_ = msg;
    last_cars_msg_time_ = ros::Time::now();
    ROS_DEBUG("Received %lu cars", msg->cars.size());
    ROS_INFO_THROTTLE(2.0, "[Cars] Detected %lu car(s). Closest car distance: %.2f m", msg->cars.size(),
        (msg->cars.empty() ? -1.0 : msg->cars[0].distance));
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

void StateMachine::waypointPathCallback(const nav_msgs::Path::ConstPtr& msg) {
    latest_waypoint_path_ = msg;
    ROS_DEBUG("Waypoint path received with %lu poses", msg->poses.size());
}

void StateMachine::stateTimerCallback(const ros::TimerEvent& event) {
    // Reset traffic light state if no new data for 4 seconds
    if (latest_traffic_light_state_ && (ros::Time::now() - last_traffic_light_msg_time_).toSec() > 4.0) {
        latest_traffic_light_state_.reset();
        ROS_WARN_THROTTLE(4.0, "No traffic light data received for >4s, resetting state.");
    }
    // Reset cars state if no new data for 4 seconds
    if (latest_cars_ && (ros::Time::now() - last_cars_msg_time_).toSec() > 4.0) {
        latest_cars_.reset();
        ROS_WARN_THROTTLE(4.0, "No cars data received for >4s, resetting state.");
    }
    // Update state based on current conditions
    updateState();
    
    // Publish DrivingState.msg with canDrive field
    communication::DrivingState driving_state_msg;
    driving_state_msg.state = static_cast<uint8_t>(current_state_);
    driving_state_msg.state_name = current_state_string_;
    driving_state_msg.canDrive = (current_state_ == FOLLOW_PATH);
    driving_state_pub_.publish(driving_state_msg);
}

void StateMachine::updateState() {
    DrivingState new_state = current_state_;
    
    switch (current_state_) {
        case EMERGENCY_STOP:
            // Remain in EMERGENCY_STOP if emergency persists, else re-evaluate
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

    // Transition to new state if different
    if (new_state != current_state_) {
        transitionToState(new_state);
    }

}

// Helper to check for green light
bool StateMachine::isTrafficLightGreen() {
    if (!latest_traffic_light_state_ || !latest_traffic_light_state_->detected) {
        return true;
    }
    return latest_traffic_light_state_->state == communication::TrafficLight::GREEN;
}

bool StateMachine::areWaypointsAvailable() {
    return latest_waypoint_path_ && !latest_waypoint_path_->poses.empty();
}

void StateMachine::setMoveBaseClient(actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>* client) {
    move_base_ac_ = client;
}

void StateMachine::transitionToState(DrivingState new_state) {
    ROS_INFO("State transition: %s -> %s", 
             stateToString(current_state_).c_str(), 
             stateToString(new_state).c_str());

    // Start controller if entering FOLLOW_PATH
    if (!controller_running_ && new_state == FOLLOW_PATH) {
        control::StartStopGoal goal;
        goal.start = true;
        goal.enable_logging = false;
        controller_action_client_->sendGoal(goal);
        controller_running_ = true;
        ROS_INFO("StateMachine: Sent START to controller.");
    }

    // If leaving FOLLOW_PATH, stop the car
    if (current_state_ == FOLLOW_PATH && new_state != FOLLOW_PATH && move_base_ac_) {
        move_base_ac_->cancelAllGoals();
        // Publish zero velocity to /cmd_vel (initialized to zero)
        geometry_msgs::Twist stop_twist;
        cmd_vel_pub_.publish(stop_twist); // All fields default to zero
        ROS_INFO("StateMachine: Published zero velocity to /cmd_vel.");
    }    

    current_state_ = new_state;
    current_state_string_ = stateToString(new_state);
}

std::string StateMachine::stateToString(DrivingState state) {
    switch (state) {
        case IDLE: return "IDLE";
        case FOLLOW_PATH: return "FOLLOW_PATH";
        case STOP_AT_TRAFFIC_LIGHT: return "STOP_AT_TRAFFIC_LIGHT";
        case EMERGENCY_STOP: return "EMERGENCY_STOP";
        case ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}


bool StateMachine::needToStopForTrafficLight() {
    if (!latest_traffic_light_state_ || !latest_traffic_light_state_->detected) {
        return false;
    }
    return latest_traffic_light_state_->state == communication::TrafficLight::RED && latest_traffic_light_state_-> distance < traffic_light_stop_distance_;
}


bool StateMachine::isEmergencyStopRequired() {
    if (!latest_cars_ || latest_cars_->cars.empty() || !latest_odometry_ || !latest_waypoint_path_ || latest_waypoint_path_->poses.empty()) {
        return false;
    }

    // Get ego position and heading
    const auto& ego_pose = latest_odometry_->pose.pose;
    double ego_x = ego_pose.position.x;
    double ego_y = ego_pose.position.y;
    double ego_yaw = tf::getYaw(ego_pose.orientation);

    // Use the next waypoint as the reference
    const auto& next_wp = latest_waypoint_path_->poses.front().pose;
    double wp_x = next_wp.position.x;
    double wp_y = next_wp.position.y;

    // Thresholds
    const double car_on_path_dist = 2.0; // meters
    const double car_in_front_angle = M_PI / 4; // 45 degrees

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
        if (dist_to_wp < car_on_path_dist && angle_diff < car_in_front_angle) {
            ROS_WARN_THROTTLE(1.0, "Emergency stop: Car detected on trajectory (dist=%.2f, angle=%.2f deg)", dist_to_wp, angle_diff * 180.0 / M_PI);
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