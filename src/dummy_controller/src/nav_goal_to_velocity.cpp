#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include <cmath>

class NavGoalToCmdVel {
public:
    NavGoalToCmdVel() : goal_received_(false) {
        ros::NodeHandle nh;
        goal_sub_ = nh.subscribe("/move_base_simple/goal", 1, &NavGoalToCmdVel::goalCallback, this);
        odom_sub_ = nh.subscribe("/odometry", 1, &NavGoalToCmdVel::odomCallback, this);
        cmd_pub_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
    }

    void spin() {
        ros::Rate rate(20);
        while (ros::ok()) {
            ros::spinOnce();
            if (goal_received_) {
                publishCmdVelTowardGoal();
            }
            rate.sleep();
        }
    }

private:
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        goal_x_ = msg->pose.position.x;
        goal_y_ = msg->pose.position.y;
        goal_received_ = true;
        ROS_INFO("Received 2D Nav Goal at (%.2f, %.2f)", goal_x_, goal_y_);
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        current_yaw_ = tf::getYaw(msg->pose.pose.orientation);
    }

    void publishCmdVelTowardGoal() {
        double dx = goal_x_ - current_x_;
        double dy = goal_y_ - current_y_;
        double dist = std::hypot(dx, dy);

        geometry_msgs::Twist cmd;

        if (dist > 0.3) {
            // Compute target heading
            double target_yaw = std::atan2(dy, dx);
            double heading_error = target_yaw - current_yaw_;

            // Normalize heading error to [-π, π]
            while (heading_error > M_PI) heading_error -= 2 * M_PI;
            while (heading_error < -M_PI) heading_error += 2 * M_PI;

            cmd.linear.x = 2.0;               // Fixed forward speed
            cmd.angular.z = heading_error;    // Steering correction
        } else {
            // Stop near goal
            cmd.linear.x = 0.0;
            cmd.angular.z = 0.0;
            goal_received_ = false;
            ROS_INFO("Reached goal, stopping.");
        }

        cmd_pub_.publish(cmd);
    }

    ros::Subscriber goal_sub_, odom_sub_;
    ros::Publisher cmd_pub_;

    double goal_x_ = 0.0, goal_y_ = 0.0;
    double current_x_ = 0.0, current_y_ = 0.0, current_yaw_ = 0.0;
    bool goal_received_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "nav_goal_to_cmd_vel");
    NavGoalToCmdVel node;
    node.spin();
    return 0;
}
