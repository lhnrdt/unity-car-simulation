
#include <control/PID.h>
#include <control/PIDConfig.h>
#include <dynamic_reconfigure/server.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>

#include <geometry_msgs/TransformStamped.h>
#include <simulation/VehicleControl.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32MultiArray.h>
#include <tf/transform_listener.h>
#include <cstdlib>
#include <string>

class PIDControllerNode {
  double getYawFromPose(const geometry_msgs::Pose& pose) {
    tf::Quaternion q(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    return tf::getYaw(q);
  }
  double computeThrottle(double desired_speed, double actual_speed, double dt) {
    double speed_error = desired_speed - actual_speed;
    if (speed_error > 0.0) {
      // Need to accelerate (forward or backward)
      double throttle = throttle_pid_.compute(desired_speed, actual_speed, dt);
      // Allow negative throttle for reverse
      if (desired_speed < 0.0) {
        throttle = -std::abs(throttle_pid_.compute(desired_speed, actual_speed, dt));
      }
      return std::max(-1.0, std::min(1.0, throttle));
    }
    return 0.0;
  }

  double computeBrake(double desired_speed, double actual_speed, double dt) {
    double speed_error = desired_speed - actual_speed;
    if (speed_error < 0.0) {
      // Need to decelerate (apply brake)
      double brake = brake_pid_.compute(-speed_error, 0.0, dt);  // Use error magnitude for brake
      return std::max(0.0, std::min(1.0, brake));
    }
    return 0.0;
  }

  double computeSteering() {
    // TODO: Implement steering control logic
    return 0.0;
  }
  tf::TransformListener tf_listener_;

 public:
  PIDControllerNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
      : nh_(nh),
        pnh_(pnh),
        throttle_pid_(0, 0, 0),
        steering_pid_(0, 0, 0),
        brake_pid_(0, 0, 0),
        controller_rate_(20.0),
        tf_listener_() {
    // Parameters
    pnh_.param("controller_rate", controller_rate_, 20.0);

    // Publisher (must be before timer)
    control_pub_ = nh_.advertise<simulation::VehicleControl>("/car_command", 1);

    // Subscribers
    cmd_vel_sub_ = nh_.subscribe("/cmd_vel", 1, &PIDControllerNode::cmdVelCallback, this);
    pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &PIDControllerNode::poseCallback, this);
    twist_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, &PIDControllerNode::twistCallback, this);

    // Timer for control loop (must be after publisher)st.linear.x;
    double dt = 1.0 / controller_rate_;
    control_timer_ = nh_.createTimer(ros::Duration(1.0 / controller_rate_), &PIDControllerNode::timerCallback, this);

    // Dynamic reconfigure
    dynamic_reconfigure::Server<control::PIDConfig>::CallbackType f;
    f = boost::bind(&PIDControllerNode::reconfigCallback, this, _1, _2);
    dr_srv_.setCallback(f);
  }

  void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    // TODO: Store desired velocity/steering for control
    last_cmd_vel_ = *msg;
  }

  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    // TODO: Store current pose
    last_pose_ = *msg;
  }

  void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    // Store current velocity
    last_twist_ = *msg;
    // No longer call computeAndPublishControl here; timer will handle it
  }

  void timerCallback(const ros::TimerEvent&) { computeAndPublishControl(); }

  void reconfigCallback(control::PIDConfig& config, uint32_t level) {
    // Update PID gains from dynamic reconfigure
    throttle_pid_.setGains(config.throttle_kp, config.throttle_ki, config.throttle_kd);
    steering_pid_.setGains(config.steering_kp, config.steering_ki, config.steering_kd);
    brake_pid_.setGains(config.brake_kp, config.brake_ki, config.brake_kd);
    // Optionally update output limits here
  }

  simulation::VehicleControl computeControlMsg() {
    simulation::VehicleControl ctrl_msg;
    double desired_speed = last_cmd_vel_.linear.x;
    double actual_speed = last_twist_.twist.linear.x;
    double dt = 1.0 / controller_rate_;

    double throttle = computeThrottle(desired_speed, actual_speed, dt);
    double brake = computeBrake(desired_speed, actual_speed, dt);
    double steering = computeSteering();

    ctrl_msg.Throttle = static_cast<float>(throttle);
    ctrl_msg.Brake = static_cast<float>(brake);
    ctrl_msg.Steering = static_cast<float>(steering);
    ctrl_msg.Reserved = 0.0f;
    return ctrl_msg;
  }

  void publishControlMsg(const simulation::VehicleControl& ctrl_msg) {
    // Print formatted controller output
    double desired_speed = last_cmd_vel_.linear.x;
    double current_speed = last_twist_.twist.linear.x;
    double speed_error = desired_speed - current_speed;
    double ref_heading = last_cmd_vel_.angular.z;
    double cur_heading = getYawFromPose(last_pose_.pose);
    ROS_INFO("================ Controller Output ================");
    ROS_INFO("  Throttle: %7.3f", ctrl_msg.Throttle);
    ROS_INFO("  Brake:    %7.3f", ctrl_msg.Brake);
    ROS_INFO("  Steering: %7.3f", ctrl_msg.Steering);
    ROS_INFO("  Ref Speed: %7.3f | Cur Speed: %7.3f | Error: %7.3f", desired_speed, current_speed, speed_error);
    ROS_INFO("  Ref Heading: %7.3f | Cur Heading: %7.3f", ref_heading, cur_heading);
    ROS_INFO("==============================================
    // Parameters
    pnh_.param("controller_rate", controller_rate_, 20.=====");
    control_pub_.publish(ctrl_msg);
  }

  void computeAndPublishControl() {
    simulation::VehicleControl ctrl_msg = computeControlMsg();
    publishControlMsg(ctrl_msg);
  }

 private:
  ros::NodeHandle nh_, pnh_;
  ros::Subscriber cmd_vel_sub_, pose_sub_, twist_sub_;
  ros::Publisher control_pub_;
  // ros::Publisher plot_pub_;
  dynamic_reconfigure::Server<control::PIDConfig> dr_srv_;
  ros::Timer control_timer_;

  control::PID throttle_pid_, steering_pid_, brake_pid_;
  double controller_rate_;

  geometry_msgs::Twist last_cmd_vel_;
  geometry_msgs::PoseStamped last_pose_;
  geometry_msgs::TwistStamped last_twist_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "PIDcontrol");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  PIDControllerNode node(nh, pnh);
  ros::spin();
  return 0;
}
