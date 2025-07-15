#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <simulation/VehicleControl.h>
#include <cmath>
#include <tf/tf.h>
#include <algorithm>

class PID {
public:
    PID(float kp, float ki, float kd, float min_out, float max_out)
        : kp_(kp), ki_(ki), kd_(kd), min_out_(min_out), max_out_(max_out),
          prev_error_(0.0), integral_(0.0), last_time_initialized_(false) {}

    float clamp(float value, float min, float max) {
        return std::min(std::max(value, min), max);
    }
    float compute(float error) {
        ros::Time now = ros::Time::now();
        float dt;
        if (!last_time_initialized_) {
            dt = 1e-6;
            last_time_ = now;
            last_time_initialized_ = true;
        } else {
            dt = (now - last_time_).toSec();
            if (dt <= 0.0) dt = 1e-6;
        }

        integral_ += error * dt;
        float derivative = (error - prev_error_) / dt;

        float output = kp_ * error + ki_ * integral_ + kd_ * derivative;
        output = clamp(output, min_out_, max_out_);

        prev_error_ = error;
        last_time_ = now;
        return output;
    }

private:
    float kp_, ki_, kd_;
    float min_out_, max_out_;
    float prev_error_, integral_;
    ros::Time last_time_;
    bool last_time_initialized_;
};

class VelocityControllerNode {
public:
    VelocityControllerNode()
        : speed_pid_(2.0, 0.0, 0.1, -1.0, 1.0),
          steering_pid_(3.0, 0.0, 0.2, -1.0, 1.0),
          current_vx_(0.0), current_vy_(0.0),
          target_vx_(0.0), target_vy_(0.0),
          odom_received_(false), target_received_(false)
    {
        ros::NodeHandle nh;
        odom_sub_ = nh.subscribe("/odometry", 1, &VelocityControllerNode::odomCallback, this);
        target_sub_ = nh.subscribe("/target_velocity", 1, &VelocityControllerNode::targetCallback, this);
        cmd_pub_ = nh.advertise<simulation::VehicleControl>("car_command", 1);
    }

    void spin() {
        ros::Rate rate(20);
        while (ros::ok()) {
            ros::spinOnce();
            controlStep();
            rate.sleep();
        }
    }

private:
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_pose_ = msg->pose.pose;
        current_vx_ = msg->twist.twist.linear.x;
        current_vy_ = msg->twist.twist.linear.y;
        odom_received_ = true;
    }

    void targetCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        target_vx_ = msg->linear.x;
        target_vy_ = msg->linear.y;
        target_received_ = true;
    }

    void controlStep() {
        if (!odom_received_ || !target_received_) {
            return;
        }
        float current_speed = std::hypot(current_vx_, current_vy_);
        float target_speed = std::hypot(target_vx_, target_vy_);
        float speed_error = target_speed - current_speed;

        float throttle_output = speed_pid_.compute(speed_error);

        // Use normalized quaternion for heading
        geometry_msgs::Quaternion q = current_pose_.orientation;
        tf::Quaternion tf_q(q.x, q.y, q.z, q.w);
        tf_q.normalize();
        double current_yaw = tf::getYaw(tf_q);

        double target_yaw = atan2(target_vy_, target_vx_);
        double heading_error = target_yaw - current_yaw;

        // Normalize heading error to [-π, π]
        while (heading_error > M_PI) heading_error -= 2 * M_PI;
        while (heading_error < -M_PI) heading_error += 2 * M_PI;

        float steering_output = steering_pid_.compute(heading_error);

        simulation::VehicleControl cmd;
        cmd.Steering = steering_output;
        cmd.Reserved = 0.0;

        if (throttle_output >= 0.0f) {
            cmd.Throttle = throttle_output;
            cmd.Brake = 0.0f;
        } else {
            cmd.Throttle = 0.0f;
            cmd.Brake = -throttle_output;
        }

        cmd_pub_.publish(cmd);
    }

    ros::Subscriber odom_sub_, target_sub_;
    ros::Publisher cmd_pub_;

    float current_vx_, current_vy_;
    float target_vx_, target_vy_;
    geometry_msgs::Pose current_pose_;

    PID speed_pid_;
    PID steering_pid_;
    bool odom_received_, target_received_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "nav_goal_car_controller");
    VelocityControllerNode node;
    node.spin();
    return 0;
}