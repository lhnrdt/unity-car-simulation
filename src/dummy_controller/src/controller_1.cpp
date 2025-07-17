#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <simulation/VehicleControl.h>
#include <cmath>
#include <algorithm>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// --- Vehicle Parameters ---
const float wheelbase = 2.0;
const float max_speed = 5.0;
const float kp_throttle = 0.75;
const float speed_threshold = 0.05;

// --- PID Steering Parameters ---
const float kp_steering = 1.5;
// const float ki_steering = 0.0; // Integral (commented out)
// const float kd_steering = 0.5; // Derivative (commented out)

float desired_speed = 0.0;
float current_speed = 0.0;
float desired_steering_angle = 0.0;

geometry_msgs::Pose current_pose;
ros::Publisher control_pub;

// --- Helper Functions ---
float steerLeft(double heading_error) {
    double strength = std::min(std::abs(heading_error) * kp_steering, 1.0);
    // Uncomment PID terms below if needed
    // static double integral = 0.0;
    // static double previous_error = 0.0;
    // integral += heading_error;
    // double derivative = heading_error - previous_error;
    // strength += ki_steering * integral + kd_steering * derivative;
    // previous_error = heading_error;

    ROS_INFO("Steering Left | Error: %.3f | Cmd: -%.3f", heading_error, strength);
    return strength;
}

float steerRight(double heading_error) {
    double strength = std::min(std::abs(heading_error) * kp_steering, 1.0);
    // Uncomment PID terms below if needed
    // static double integral = 0.0;
    // static double previous_error = 0.0;
    // integral += heading_error;
    // double derivative = heading_error - previous_error;
    // strength += ki_steering * integral + kd_steering * derivative;
    // previous_error = heading_error;

    ROS_INFO("Steering Right | Error: %.3f | Cmd: +%.3f", heading_error, strength);
    return -strength;
}

// --- Callback: cmd_vel ---
void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    desired_speed = msg->linear.x;
}

// --- Callback: Vehicle Velocity ---
void odomCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    current_speed = msg->twist.linear.x;
}

// --- Callback: Current Pose ---
void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = msg->pose;
}

// --- Callback: TEB Local Plan ---
void localPlanCallback(const nav_msgs::Path::ConstPtr& msg) {
    if (msg->poses.empty()) return;

    int lookahead_idx = std::min(5, (int)msg->poses.size() - 1);
    geometry_msgs::Pose target_pose = msg->poses[lookahead_idx].pose;

    double dx = target_pose.position.x - current_pose.position.x;
    double dy = target_pose.position.y - current_pose.position.y;
    double target_yaw = std::atan2(dy, dx);
    double current_yaw = tf2::getYaw(current_pose.orientation);
    double distance_to_goal = std::hypot(dx, dy);

    if (distance_to_goal < 0.5) {  // You can adjust threshold
        desired_steering_angle = 0.0;
        ROS_INFO("Near goal, zeroing steering.");
        return;
    }
   
    double heading_error = target_yaw - current_yaw;
    while (heading_error > M_PI) heading_error -= 2 * M_PI;
    while (heading_error < -M_PI) heading_error += 2 * M_PI;

    // --- Use Directional Steering Functions ---
    if (heading_error > 0.05) {
        desired_steering_angle = steerRight(heading_error);
    } else if (heading_error < -0.05) {
        desired_steering_angle = steerLeft(heading_error);
    } 
    else if (distance_to_goal < 0.5) {  // You can adjust threshold
        desired_steering_angle = 0.0;
        ROS_INFO("Near goal, zeroing steering.");
        return;
    }
    else {
        desired_steering_angle = 0.0;
        ROS_INFO("Steering Straight | Error: %.3f", heading_error);
    }


    desired_steering_angle = std::clamp(desired_steering_angle, -1.0f, 1.0f);
}

// --- Control Loop ---
void controlLoop(const ros::TimerEvent&) {
    simulation::VehicleControl control;

    // --- Steering ---
    control.Steering = desired_steering_angle;

    // --- Throttle / Brake Logic ---
    float speed_error = desired_speed - current_speed;

    if (std::abs(desired_speed) < speed_threshold && std::abs(current_speed) < speed_threshold) {
        control.Throttle = 0.0;
        control.Brake = 1.0;
    } else if ((desired_speed > 0 && current_speed >= desired_speed) ||
               (desired_speed < 0 && current_speed <= desired_speed)) {
        control.Throttle = 0.0;
        control.Brake = std::clamp(std::abs(speed_error) / max_speed, 0.0f, 1.0f);
    } else if (std::abs(speed_error) < 0.05 && std::abs(current_speed) < 0.05) {
        control.Throttle = 0.0;
        control.Brake = 1.0;
    } else {
        float throttle_cmd = kp_throttle * speed_error / max_speed;
        control.Throttle = std::clamp(throttle_cmd, -1.0f, 1.0f);
        control.Brake = 0.0;
    }

    control.Reserved = 0.0f;

    ROS_INFO("Throttle: %.2f | Brake: %.2f | Steering: %.2f",
             control.Throttle, control.Brake, control.Steering);
    ROS_INFO("Desired Speed: %.3f | Current Speed: %.3f | Steering Angle: %.3f",
             desired_speed, current_speed, desired_steering_angle);

    control_pub.publish(control);
}

// --- Main ---
int main(int argc, char** argv) {
    ros::init(argc, argv, "controller_combined");
    ros::NodeHandle nh;

    ros::Subscriber cmd_sub = nh.subscribe("/cmd_vel", 1, cmdVelCallback);
    ros::Subscriber odom_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, odomCallback);
    ros::Subscriber pose_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, poseCallback);
    ros::Subscriber plan_sub = nh.subscribe("/move_base/TebLocalPlannerROS/local_plan", 1, localPlanCallback);

    control_pub = nh.advertise<simulation::VehicleControl>("/car_command", 1);

    ros::Timer control_timer = nh.createTimer(ros::Duration(0.05), controlLoop); // 20 Hz

    ros::spin();
    return 0;
}
