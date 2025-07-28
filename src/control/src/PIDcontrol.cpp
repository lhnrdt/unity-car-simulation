
#include <control/PID.h>
#include <control/PIDConfig.h>
#include <dynamic_reconfigure/server.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>

#include <actionlib/server/simple_action_server.h>
#include <actionlib_msgs/GoalStatus.h>
#include <communication/StartStopAction.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>

#include <geometry_msgs/TransformStamped.h>
#include <simulation/VehicleControl.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32MultiArray.h>
#include <tf/transform_listener.h>
#include <cstdlib>
#include <string>

class PIDControllerNode {
  typedef actionlib::SimpleActionServer<communication::StartStopAction> ActionServerType;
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

  double computeSteering(double angular_vel_error, double actual_heading, double actual_speed, double dt) {
    // PID on heading error (desired - current)

    // Clamp to -100..100 (assume PID output is already in correct range)
    double steering = steering_pid_.compute(0.0, angular_vel_error, dt);

    //steering = std::max(-100.0, std::min(100.0, 100.0 * -angular_vel_error));

    return steering;
  }
  tf::TransformListener tf_listener_;

  bool running_ = false;
  bool logging_enabled_ = false;
  bool drive_forward_mode_ = false;
  double drive_forward_start_x_ = 0.0;
  double drive_forward_start_y_ = 0.0;
  double drive_forward_distance_ = 2.0;  // meters
  double drive_forward_speed_ = 7.0;      // m/s
  std::unique_ptr<ActionServerType> action_server_;
  void actionCallback() {
    auto goal = action_server_->acceptNewGoal();
    communication::StartStopResult result;
    communication::StartStopFeedback feedback;
    if (goal->start) {
      if (!running_) {
        // On first start, trigger drive forward mode
        drive_forward_mode_ = true;
        if (last_pose_.header.stamp != ros::Time(0)) {
          drive_forward_start_x_ = last_pose_.pose.position.x;
          drive_forward_start_y_ = last_pose_.pose.position.y;
        } else {
          drive_forward_start_x_ = 0.0;
          drive_forward_start_y_ = 0.0;
        }
        if (goal->enable_logging) {
          logging_enabled_ = true;
          ROS_INFO("PIDController: Logging ENABLED via action interface");
        } else {
          logging_enabled_ = false;
        }
        ROS_INFO("PIDController: STARTED via action interface, will drive forward for %.1fm", drive_forward_distance_);
        feedback.status = "Started and driving forward";
      } else {
        if (goal->enable_logging != logging_enabled_) {
          logging_enabled_ = goal->enable_logging;
          if (logging_enabled_) {
            ROS_INFO("PIDController: Logging ENABLED via action interface");
          } else {
            ROS_INFO("PIDController: Logging DISABLED via action interface");
          }
        }
        ROS_INFO("PIDController: STARTED via action interface");
        feedback.status = "Started";
      }
      running_ = true;
    } else {
      running_ = false;
      drive_forward_mode_ = false;
      logging_enabled_ = false;
      ROS_INFO("PIDController: STOPPED via action interface");
      feedback.status = "Stopped";
    }
    action_server_->publishFeedback(feedback);
    result.success = true;
    action_server_->setSucceeded(result);
  }

 public:
  PIDControllerNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
      : nh_(nh),
        pnh_(pnh),
        throttle_pid_(0, 0, 0),
        steering_pid_(0, 0, 0),
        brake_pid_(0, 0, 0),
        controller_rate_(20.0),
        tf_listener_() {
    // Action server for start/stop
    action_server_.reset(new ActionServerType(nh_, "controller_action", false));
    action_server_->registerGoalCallback([this]() { this->actionCallback(); });
    action_server_->start();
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

  // --- Modularized drive forward logic ---
  bool isDriveForwardActive() const { return drive_forward_mode_; }

  double getDriveForwardDistance() const {
    double dx = last_pose_.pose.position.x - drive_forward_start_x_;
    double dy = last_pose_.pose.position.y - drive_forward_start_y_;
    return std::sqrt(dx * dx + dy * dy);
  }

  void updateDriveForwardCompletion() {
    if (isDriveForwardActive() && getDriveForwardDistance() >= drive_forward_distance_) {
      drive_forward_mode_ = false;
      ROS_INFO("PIDController: Finished driving forward for %.1fm, switching to normal control",
               drive_forward_distance_);
    }
  }

  void computeDriveForward(ControlComputation& result) {
    result.desired_speed = drive_forward_speed_;
    result.desired_angular_vel = 0.0;
    result.actual_speed = last_twist_.twist.linear.x;
    result.actual_heading = getYawFromPose(last_pose_.pose);
    result.speed_error = result.desired_speed - result.actual_speed;
    result.heading_error = -result.actual_heading;
  }

  ControlComputation computeControlMsg() {
    ControlComputation result;
    double dt = 1.0 / controller_rate_;

    if (isDriveForwardActive()) {
      computeDriveForward(result);
      updateDriveForwardCompletion();
      // If just finished, fall through to normal control for this cycle
      if (!isDriveForwardActive()) {
        // Normal control resumes
        result.desired_speed = last_cmd_vel_.linear.x;
        result.desired_angular_vel = last_cmd_vel_.angular.z;
        result.actual_speed = last_twist_.twist.linear.x;
        result.actual_heading = getYawFromPose(last_pose_.pose);
        result.speed_error = result.desired_speed - result.actual_speed;
        result.heading_error = result.desired_angular_vel - result.actual_heading;
        while (result.heading_error > M_PI)
          result.heading_error -= 2 * M_PI;
        while (result.heading_error < -M_PI)
          result.heading_error += 2 * M_PI;
      }
    } else {
      result.desired_speed = last_cmd_vel_.linear.x;
      result.actual_speed = last_twist_.twist.linear.x;
      result.speed_error = result.desired_speed - result.actual_speed;
      result.desired_angular_vel = last_cmd_vel_.angular.z;
      result.actual_heading = getYawFromPose(last_pose_.pose);
      result.heading_error = result.desired_angular_vel - result.actual_heading;
      while (result.heading_error > M_PI)
        result.heading_error -= 2 * M_PI;
      while (result.heading_error < -M_PI)
        result.heading_error += 2 * M_PI;
    }

    result.throttle = computeThrottle(result.desired_speed, result.actual_speed, dt);
    result.brake = computeBrake(result.desired_speed, result.actual_speed, dt);
    result.steering = computeSteering(result.desired_angular_vel, result.actual_heading, result.desired_speed, dt);

    result.ctrl_msg.Throttle = static_cast<float>(result.throttle);
    result.ctrl_msg.Brake = static_cast<float>(result.brake);
    result.ctrl_msg.Steering = static_cast<float>(result.steering);
    result.ctrl_msg.Reserved = 0.0f;
    return result;
  }

  void publishControlMsg(const ControlComputation& cc) {
    // Print formatted controller output using precomputed values
    if (logging_enabled_) {
      ROS_INFO("================ Controller Output ================");
      ROS_INFO("  Throttle: %7.3f", cc.throttle);
      ROS_INFO("  Brake:    %7.3f", cc.brake);
      ROS_INFO("  Steering: %7.3f", cc.steering);
      ROS_INFO("  Ref Speed: %7.3f | Cur Speed: %7.3f | Error: %7.3f", cc.desired_speed, cc.actual_speed,
               cc.speed_error);
      ROS_INFO("  Ref Heading: %7.3f | Cur Heading: %7.3f | Heading Error: %7.3f", cc.desired_angular_vel,
               cc.actual_heading, cc.heading_error);
      ROS_INFO("===================================================");
    }
    control_pub_.publish(cc.ctrl_msg);
  }

  void computeAndPublishControl() {
    if (!running_)
      return;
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
