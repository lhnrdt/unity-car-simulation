#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <simulation/VehicleControl.h>
#include <cmath>
#include <algorithm>

// Vehicle parameters
const float wheelbase = 2.0;
const float max_speed = 10.0;
const float max_steering_angle_rad = 0.5;
const float kp_throttle = 5.0;
const float speed_threshold = 0.05;

// Global desired and current values
float desired_speed = 0.0;
float desired_yaw_rate = 0.0;
float current_speed = 0.0;

// Publisher
ros::Publisher control_pub;

// --- Clamp helper template ---
template<typename T>
T clamp(T val, T min_val, T max_val) {
    return std::max(min_val, std::min(max_val, val));
}

// --- /cmd_vel callback ---
void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    desired_speed = msg->linear.x;
    desired_yaw_rate = msg->angular.z;
}

// --- Odometry callback ---
void odomCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    current_speed = msg->twist.linear.x;
}

// --- Control loop timer ---
void controlLoop(const ros::TimerEvent&) {
    simulation::VehicleControl control;

    // --- Compute steering using bicycle model ---
    float steering_angle_rad = 0.0;
    if (std::abs(desired_yaw_rate) < 1e-4 || std::abs(desired_speed) < 1e-4) {
        steering_angle_rad = 0.0;
    } else {
        steering_angle_rad = std::atan2(wheelbase * desired_yaw_rate, std::max(std::abs(desired_speed), 0.1f));
    }

    // Clamp and normalize steering to [-1, 1]
    steering_angle_rad = clamp(steering_angle_rad, -max_steering_angle_rad, max_steering_angle_rad);
    control.Steering = steering_angle_rad/max_steering_angle_rad;

    // --- Throttle/Brake Logic ---
    float speed_error = desired_speed - current_speed;

    if (std::abs(desired_speed) < speed_threshold && std::abs(current_speed) < speed_threshold) {
        // Car should stay stopped
        control.Throttle = 0.0;
        control.Brake = 1.0;
    }
    else if ((desired_speed > 0 && current_speed >= desired_speed) ||
             (desired_speed < 0 && current_speed <= desired_speed)) {
        // Going too fast in either direction → brake
        control.Throttle = 0.0;
        control.Brake = clamp(std::abs(speed_error) / max_speed, 0.0f, 1.0f);
    }
    else {
        // Accelerate in desired direction (forward or reverse)
        float throttle_cmd = kp_throttle * speed_error / max_speed;
        control.Throttle = clamp(throttle_cmd, -1.0f, 1.0f);  // reverse when < 0
        control.Brake = 0.0;
    }

    control.Reserved = 0.0f;

    // Log values to terminal
    ROS_INFO("Throttle: %.2f | Brake: %.2f | Steering: %.2f",
             control.Throttle, control.Brake, control.Steering);
    ROS_INFO("Desired Yaw Rate: %.3f | Desired Speed: %.3f", desired_yaw_rate, desired_speed);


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