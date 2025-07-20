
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
    // Use throttle for both forward and reverse
    if (std::abs(desired_speed) > 1e-3) {
      // If actual speed is less than desired in the same direction, or moving in the wrong direction
      if ((desired_speed > 0 && actual_speed < desired_speed) || (desired_speed < 0 && actual_speed > desired_speed)) {
        double throttle = throttle_pid_.compute(desired_speed, actual_speed, dt);
        // Clamp and scale to -100..100
        throttle = std::max(-100.0, std::min(100.0, throttle * 100.0));
        return throttle;
      }
    }
    return 0.0;
  }

  double computeBrake(double desired_speed, double actual_speed, double dt) {
    // Apply brake if we are going faster than desired in the same direction,
    // or if we are moving in the opposite direction of the desired speed
    if ((desired_speed >= 0 && actual_speed > desired_speed) || (desired_speed < 0 && actual_speed < desired_speed)) {
      double brake = brake_pid_.compute(std::abs(actual_speed - desired_speed), 0.0, dt);
      brake = std::max(0.0, std::min(100.0, brake * 100.0));
      return brake;
    }
    return 0.0;
  }

  double computeSteering(double desired_steering, double actual_heading, double actual_speed, double dt) {
    // PID on heading error (desired - current)

    // Clamp to -100..100 (assume PID output is already in correct range)
    double steering = std::max(-100.0, std::min(100.0, 100.0 * -desired_steering));

    // if (actual_speed > 0.0) {
    //   steering = -steering;  // Reverse steering direction if moving backwards
    // }
    return steering;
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

    // Timer for control loop (must be after publisher)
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
    // Store current velocity (in world frame)
    last_twist_ = *msg;
    // Compute speed in OurCar/INS (local) frame
    if (last_pose_.header.stamp != ros::Time(0)) {
      // Get yaw from pose
      double yaw = getYawFromPose(last_pose_.pose);
      double vx_world = msg->twist.linear.x;
      double vy_world = msg->twist.linear.y;
      // Transform world velocity to local frame
      double vx_local = std::cos(-yaw) * vx_world - std::sin(-yaw) * vy_world;
      // Overwrite last_twist_.twist.linear.x with local x velocity
      last_twist_.twist.linear.x = vx_local;
    }
  }

  void timerCallback(const ros::TimerEvent&) { computeAndPublishControl(); }

  void reconfigCallback(control::PIDConfig& config, uint32_t level) {
    // Update PID gains from dynamic reconfigure
    throttle_pid_.setGains(config.throttle_kp, config.throttle_ki, config.throttle_kd);
    steering_pid_.setGains(config.steering_kp, config.steering_ki, config.steering_kd);
    brake_pid_.setGains(config.brake_kp, config.brake_ki, config.brake_kd);
    // Optionally update output limits here
  }

  struct ControlComputation {
    simulation::VehicleControl ctrl_msg;
    double desired_speed;
    double actual_speed;
    double speed_error;
    double desired_angular_vel;
    double actual_heading;
    double heading_error;
    double throttle;
    double brake;
    double steering;
  };

  ControlComputation computeControlMsg() {
    ControlComputation result;
    result.desired_speed = last_cmd_vel_.linear.x;
    result.actual_speed = last_twist_.twist.linear.x;
    result.speed_error = result.desired_speed - result.actual_speed;
    double dt = 1.0 / controller_rate_;

    result.desired_angular_vel = last_cmd_vel_.angular.z;
    result.actual_heading = getYawFromPose(last_pose_.pose);
    result.heading_error = result.desired_angular_vel - result.actual_heading;
    while (result.heading_error > M_PI)
      result.heading_error -= 2 * M_PI;
    while (result.heading_error < -M_PI)
      result.heading_error += 2 * M_PI;

    result.throttle = computeThrottle(result.desired_speed, result.actual_speed, dt);
    result.brake = computeBrake(result.desired_speed, result.actual_speed, dt);
    result.steering = computeSteering(result.desired_angular_vel, result.actual_heading, result.desired_speed, dt);

    // // Ensure mutual exclusivity: if brake is pressed, release throttle
    // if (result.brake > 1e-3) {
    //   result.throttle = 0.0;
    // }

    result.ctrl_msg.Throttle = static_cast<float>(result.throttle);
    result.ctrl_msg.Brake = static_cast<float>(result.brake);
    result.ctrl_msg.Steering = static_cast<float>(result.steering);
    result.ctrl_msg.Reserved = 0.0f;
    return result;
  }

  void publishControlMsg(const ControlComputation& cc) {
    // Print formatted controller output using precomputed values
    ROS_INFO("================ Controller Output ================");
    ROS_INFO("  Throttle: %7.3f", cc.throttle);
    ROS_INFO("  Brake:    %7.3f", cc.brake);
    ROS_INFO("  Steering: %7.3f", cc.steering);
    ROS_INFO("  Ref Speed: %7.3f | Cur Speed: %7.3f | Error: %7.3f", cc.desired_speed, cc.actual_speed, cc.speed_error);
    ROS_INFO("  Ref Heading: %7.3f | Cur Heading: %7.3f | Heading Error: %7.3f", cc.desired_angular_vel, cc.actual_heading,
             cc.heading_error);
    ROS_INFO("===================================================");
    control_pub_.publish(cc.ctrl_msg);
  }

  void computeAndPublishControl() {
    ControlComputation cc = computeControlMsg();
    publishControlMsg(cc);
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
