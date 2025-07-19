#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <simulation/VehicleControl.h>
#include <cmath>
#include <algorithm>

// Vehicle parameters
const float wheelbase = 2.0;
const float max_speed = 5.0;
//const float max_steering_angle_rad = 0.5;
const float kp_throttle = 0.75;
const float kp_streeing = 0.5;
const float speed_threshold = 0.05;

// Global desired and current values
float desired_speed = 0.0;
float desired_heading = 0.0;
float current_speed = 0.0;
float current_heading = 0.0;

// Publisher
ros::Publisher control_pub;

// --- /cmd_vel callback ---
void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    desired_speed = msg->linear.x;
    desired_heading = msg->angular.z;
}

// --- Odometry callback ---
void odomCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    current_speed = msg->twist.linear.x;
    current_heading = msg->twist.angular.z;
}

// --- Control loop ---
void controlLoop(const ros::TimerEvent&) {
    simulation::VehicleControl control;
    
    float steering_error = desired_heading - current_heading;
    // --- Use steering angle directly ---
    if (current_heading < desired_heading){ // turn right
        control.Steering = (kp_streeing * steering_error);
    }
    else if (current_heading > desired_heading){ // turn left
        control.Steering = -kp_streeing * steering_error;
    }
    else{
        control.Steering = 0.0;
    }
        

    // --- Throttle/Brake Logic ---
    float speed_error = desired_speed - current_speed;

    if (std::abs(desired_speed) < speed_threshold && std::abs(current_speed) < speed_threshold) {
        control.Throttle = 0.0;
        control.Brake = 1.0;
    }
    else if ((desired_speed > 0 && current_speed >= desired_speed) ||
             (desired_speed < 0 && current_speed <= desired_speed)) {
        control.Throttle = 0.0;
        control.Brake = std::clamp(std::abs(speed_error) / max_speed, 0.0f, 1.0f);
    }
    else if (abs(speed_error) < 0.05 && abs(current_speed) < 0.05) {
    control.Throttle = 0.0;
    control.Brake = 1.0;
    }
    else {
        float throttle_cmd = kp_throttle * speed_error / max_speed;
        control.Throttle = std::clamp(throttle_cmd, -1.0f, 1.0f);
        control.Brake = 0.0;
    }

    control.Reserved = 0.0f;

    // Debug logging
    ROS_INFO("Throttle: %.2f | Brake: %.2f | Steering: %.2f",
             control.Throttle, control.Brake, control.Steering);
    // ROS_INFO("Desired Speed: %.3f | Steering Angle (rad): %.3f",
    //          desired_speed, desired_steering_angle);

    control_pub.publish(control);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "controller_1");
    ros::NodeHandle nh;

    ros::Subscriber cmd_sub = nh.subscribe("/cmd_vel", 1, cmdVelCallback);
    ros::Subscriber odom_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, odomCallback);
    control_pub = nh.advertise<simulation::VehicleControl>("/car_command", 1);

    ros::Timer control_timer = nh.createTimer(ros::Duration(0.05), controlLoop);  // 20 Hz

    ros::spin();
    return 0;
}
