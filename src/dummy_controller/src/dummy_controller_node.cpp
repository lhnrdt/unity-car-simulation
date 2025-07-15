#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <simulation/VehicleControl.h>
#include <algorithm>
#include <cmath>

class CmdVelToControl {
public:
    CmdVelToControl(ros::NodeHandle& nh)
        : wheelbase_(2.0), max_speed_(5.0), max_steering_angle_rad_(0.5)
    {
        cmd_sub_ = nh.subscribe("/cmd_vel", 1, &CmdVelToControl::cmdVelCallback, this);
        control_pub_ = nh.advertise<simulation::VehicleControl>("/car_command", 1);
    }

    void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        simulation::VehicleControl control;
        float desired_speed = msg->linear.x;     // forward velocity
        float desired_yaw_rate = msg->angular.z; // yaw rate (rad/s)

        // --- Steering calculation ---
        float steering_angle_rad = 0.0;
        if (std::abs(desired_speed) > 0.1) {
            steering_angle_rad = std::atan((wheelbase_ * desired_yaw_rate) / desired_speed);
        }

        // Normalize to [-1, 1] assuming max_steering_angle_rad_ = 0.5 rad
        control.Steering = std::clamp(steering_angle_rad / max_steering_angle_rad_, -1.0f, 1.0f);

        // --- Throttle / Brake / Reverse ---
        if (std::abs(desired_speed) < 0.05) {
            // Consider car stopped → apply brake
            control.Throttle = 0.0f;
            control.Brake = 1.0f;
            //control.Reverse = false;
        }
        else if (desired_speed > 0) {
            control.Throttle = std::min(desired_speed / max_speed_, 1.0f);
            control.Brake = 0.0f;
            //control.Reverse = false;
        }
        else {
            control.Throttle = std::min(-desired_speed / max_speed_, 1.0f);  // reverse throttle
            control.Brake = 0.0f;
            //control.Reverse = true;
        }

        control.Reserved = 0.0;
        control_pub_.publish(control);
    }

private:
    ros::Subscriber cmd_sub_;
    ros::Publisher control_pub_;

    // Vehicle parameters
    float wheelbase_;               // meters
    float max_speed_;              // m/s
    float max_steering_angle_rad_; // e.g., ~0.5 rad = ~28 degrees
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "dummy_controller_node");
    ros::NodeHandle nh;
    CmdVelToControl node(nh);
    ros::spin();
    return 0;
}
