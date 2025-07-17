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
#include <dynamic_reconfigure/server.h>
//#include <dummy_controller/PidSteeringConfig.h>  // Replace with your actual cfg file

// --- Vehicle Parameters ---
const float wheelbase = 2.0;
const float max_speed = 5.0;
const float kp_throttle = 0.75;
const float speed_threshold = 0.05;

// --- PID Steering Parameters (dynamic) ---
float kp_steering = 1.5;
float ki_steering = 0.0;
float kd_steering = 0.0;

// --- Controller State ---
float desired_speed = 0.0;
float current_speed = 0.0;
float desired_steering_angle = 0.0;

geometry_msgs::Pose current_pose;
ros::Publisher control_pub;

// --- PID Steering Internal State ---
double integral_error = 0.0;
double previous_error = 0.0;

// void dynamicCallback(controller::PIDConfig &config, uint32_t level) {
//     kp_steering = config.kp_steering;
//     ki_steering = config.ki_steering;
//     kd_steering = config.kd_steering;
// }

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

    double heading_error = target_yaw - current_yaw;
    while (heading_error > M_PI) heading_error -= 2 * M_PI;
    while (heading_error < -M_PI) heading_error += 2 * M_PI;

    // PID Control for Steering
    integral_error += heading_error;
    double derivative = heading_error - previous_error;
    previous_error = heading_error;

    double steer_cmd = kp_steering * heading_error + ki_steering * integral_error + kd_steering * derivative;
    desired_steering_angle = std::clamp((float)steer_cmd, -1.0f, 1.0f);

    if (distance_to_goal < 0.5) {
        desired_steering_angle = 0.0;
        integral_error = 0.0;
        ROS_INFO("Near goal, zeroing steering.");
    }

    ROS_INFO("Heading Error: %.3f | Steering Command: %.3f", heading_error, desired_steering_angle);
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
    } else {
        float throttle_cmd = kp_throttle * speed_error / max_speed;
        control.Throttle = std::clamp(throttle_cmd, -1.0f, 1.0f);
        control.Brake = 0.0;
    }

    control.Reserved = 0.0f;

    ROS_INFO("Throttle: %.2f | Brake: %.2f | Steering: %.2f", control.Throttle, control.Brake, control.Steering);

    control_pub.publish(control);
}

// --- Main ---
int main(int argc, char** argv) {
    ros::init(argc, argv, "controller_pid_dynamic");
    ros::NodeHandle nh;

    // dynamic_reconfigure::Server<controller::PIDConfig> server;
    // dynamic_reconfigure::Server<controller::PIDConfig>::CallbackType f;
    // f = boost::bind(&dynamicCallback, _1, _2);
    // server.setCallback(f);

    ros::Subscriber cmd_sub = nh.subscribe("/cmd_vel", 1, cmdVelCallback);
    ros::Subscriber odom_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, odomCallback);
    ros::Subscriber pose_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, poseCallback);
    ros::Subscriber plan_sub = nh.subscribe("/move_base/TebLocalPlannerROS/local_plan", 1, localPlanCallback);

    control_pub = nh.advertise<simulation::VehicleControl>("/car_command", 1);

    ros::Timer control_timer = nh.createTimer(ros::Duration(0.05), controlLoop); // 20 Hz

    ros::spin();
    return 0;
}
