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
#include <dummy_controller/PIDConfig.h> 


// --- Vehicle Parameters ---
const float wheelbase = 2.0;
const float max_speed = 5.0;
const float speed_threshold = 0.05; // throlle stoping thereshold

float desired_speed = 0.0; // intital velocity condition in m/s
float current_speed = 0.0;
float desired_steering_angle = 0.0;
geometry_msgs::Pose current_pose;

ros::Publisher control_pub;

// --- PID Gains for Throttle ---
float kp_throttle = 0.6;
float ki_throttle = 0.0;
float kd_throttle = 0.5;

float integral_throttle = 0.0; // intial throttle condition
float prev_error_throttle = 0.0;

// --- PID Gains for Brake ---
float kp_brake = 6.0;
float ki_brake = 1.0;
float kd_brake = 0.5;

float integral_brake = 0.0;
float prev_error_brake = 0.0;

// --- PID Gains for Steering ---
float kp_steering = 2.0;
float ki_steering = 0.0;
float kd_steering = 0.75;

float integral_steering = 0.0; // initial steering condition
float prev_steering_error = 0.0;
float heading_error = 0.0;

float clamp(float val, float min_val, float max_val) {
    return std::max(min_val, std::min(max_val, val));
}

void configCallback(dummy_controller::PIDConfig &config, uint32_t level) {
    kp_steering = config.kp_steering;
    ki_steering = config.ki_steering;
    kd_steering = config.kd_steering;

    kp_throttle = config.kp_throttle;
    ki_throttle = config.ki_throttle;
    kd_throttle = config.kd_throttle;

    kp_brake = config.kp_brake;
    ki_brake = config.ki_brake;
    kd_brake = config.kd_brake;
}

// --- Throttle PID Control ---
float computeThrottle(float error) {
    integral_throttle += error;
    float derivative = error - prev_error_throttle;
    prev_error_throttle = error;

    float output = kp_throttle * error + ki_throttle * integral_throttle + kd_throttle * derivative;
    return output;
}

// --- Brake PID Control ---
float computeBrake(float error) {
    integral_brake += error;
    float derivative = error - prev_error_brake;
    prev_error_brake = error;

    float output = kp_brake * error + ki_brake * integral_brake + kd_brake * derivative;
    return clamp(output, 0.0f, 1.0f);
}

// --- Steering ---
float steeringLeft(double heading_error) {
    integral_steering += heading_error;
    double derivative = heading_error - prev_steering_error;
    prev_steering_error = heading_error;

    float strength = kp_steering * heading_error + ki_steering * integral_steering + kd_steering * derivative;
    return -strength;  // 1 = right, -1 = left
}

float steeringRight(double heading_error) {
    integral_steering += heading_error;
    double derivative = heading_error - prev_steering_error;
    prev_steering_error = heading_error;

    float strength = kp_steering * heading_error + ki_steering * integral_steering + kd_steering * derivative;
    return +strength;  // -1 = right, +1 = left
}

// --- Callback: cmd_vel ---
void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    desired_speed = msg->linear.x;
}

// --- Callback: Vehicle Velocity ---
void odomCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
//    if (std::isnan(msg->twist.linear.x) || std::isinf(msg->twist.linear.x)) {
//      ROS_ERROR("Invalid odom value: %f", msg->twist.linear.x);
//      current_speed = 0.0; // set to default value
//    } else if (std::abs(msg->twist.linear.x) > 100.0) {
//      ROS_WARN("Odom value out of range: %f", msg->twist.linear.x);
//      current_speed = 0.0; // set to default value
//    } else {
    current_speed = msg->twist.linear.x;
//   }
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

    double heading_error = target_yaw - current_yaw;
    while (heading_error > M_PI) heading_error -= 2 * M_PI;
    while (heading_error < -M_PI) heading_error += 2 * M_PI;
    
    // Compute steering command based on heading error
    if (desired_speed < 0) {
        // Reverse mode: flip steering logic
        if (current_yaw < target_yaw && heading_error > 0.05) {
            desired_steering_angle = steeringLeft(-heading_error);   // flipped: turn left
        } else if (current_yaw > target_yaw && heading_error < -0.05) {
            desired_steering_angle = steeringRight(-heading_error);  // flipped: turn right
        } else {
            desired_steering_angle = 0.0;  // straight
        }
    } else {
        // Forward mode: normal steering logic
        if (current_yaw < target_yaw && heading_error > 0.05) {
            desired_steering_angle = steeringRight(heading_error);  // turn right
        } else if (current_yaw > target_yaw && heading_error < -0.05) {
            desired_steering_angle = steeringLeft(heading_error);   // turn left
        } else {
            desired_steering_angle = 0.0;  // straight
        }
    }

}

// --- Control Loop ---
void controlLoop(const ros::TimerEvent&) {
    simulation::VehicleControl control;

    control.Steering = desired_steering_angle;

    float speed_error = desired_speed - current_speed;

    // if (std::abs(desired_speed) < speed_threshold && std::abs(current_speed) < speed_threshold) {
    //     control.Throttle = 0.0;
    //     control.Brake = 1.0;
    // } else if (current_speed < desired_speed) {
    //     control.Throttle = computeThrottle(speed_error);
    //     control.Brake = 0.0;
    // } else if (current_speed > desired_speed) {
    //     control.Throttle = computeThrottle(speed_error);
    //     control.Brake = computeBrake(-speed_error);
    // }

    // if (std::abs(current_speed) < speed_threshold && std::abs(desired_speed) < speed_threshold) {
    //     // Full stop
    //     control.Throttle = 0.0;
    //     control.Brake = 1.0;
    // }
    // else if (desired_speed >= 0) {
    //     // Moving forward
    //     if (current_speed < desired_speed) {
    //         control.Throttle = computeThrottle(speed_error);
    //         control.Brake = 0.0;
    //     } else {
    //         control.Throttle = 0.0;
    //         control.Brake = computeBrake(-speed_error);  // Apply brake to slow down
    //     }
    // }
    // else if (desired_speed < 0) {
    //     // Moving in reverse
    //     if (current_speed > desired_speed) {
    //         control.Throttle = -computeThrottle(speed_error);  // negative throttle for reverse
    //         control.Brake = 0.0;
    //     } else {
    //         control.Throttle = 0.0;
    //         control.Brake = computeBrake(speed_error);  // Apply brake if too fast in reverse
    //     }
    // }
    if (std::abs(desired_speed) < speed_threshold) {
        // Desired to stop, apply brake if still moving
        control.Throttle = -computeThrottle(speed_error);
        //control.Brake = computeBrake(current_speed);
        control.Brake = 1.0;
    }
    else if (desired_speed > 0) {
        // Moving forward
        if (current_speed < desired_speed) {
            control.Throttle = computeThrottle(speed_error);
            control.Brake = 0.0;
        } else {
            control.Throttle = 0.0;
            control.Brake = computeBrake(current_speed - desired_speed);
        }
    }
    else {
        // Moving in reverse
        if (current_speed > desired_speed) {
            control.Throttle = -computeThrottle(speed_error);  // Reverse throttle
            control.Brake = 0.0;
        } else {
            control.Throttle = 0.0;
            control.Brake = computeBrake(desired_speed - current_speed);
        }
    }

    control.Reserved = 0.0f;

    ROS_INFO("Throttle: %.2f | Brake: %.2f | Steering: %.2f",
             control.Throttle, control.Brake, control.Steering);
    ROS_INFO("Ref Speed: %.2f | Cur Speed: %.2f | Err: %.2f",
             desired_speed, current_speed, speed_error);

    control_pub.publish(control);
}

// --- Main ---
int main(int argc, char** argv) {
    ros::init(argc, argv, "controller_combined_pid");
    ros::NodeHandle nh;
    
    dynamic_reconfigure::Server<dummy_controller::PIDConfig> server;
    dynamic_reconfigure::Server<dummy_controller::PIDConfig>::CallbackType f;

    f = boost::bind(&configCallback, _1, _2);
    server.setCallback(f);


    ros::Subscriber cmd_sub = nh.subscribe("/cmd_vel", 1, cmdVelCallback);
    ros::Subscriber odom_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, odomCallback);
    ros::Subscriber pose_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, poseCallback);
    ros::Subscriber plan_sub = nh.subscribe("/move_base/TebLocalPlannerROS/local_plan", 1, localPlanCallback);

    control_pub = nh.advertise<simulation::VehicleControl>("/car_command", 1);
    
    ros::Timer control_timer = nh.createTimer(ros::Duration(0.05), controlLoop);  // 20 Hz

    ros::spin();
    return 0;
}