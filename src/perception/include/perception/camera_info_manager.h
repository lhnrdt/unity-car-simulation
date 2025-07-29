#pragma once
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <Eigen/Dense>
#include "image_transport/image_transport.h"
#include "perception/config.h"

namespace perception {
namespace traffic_light {

/// Manages subscriptions to camera_info topics and stores camera intrinsics.
class CameraInfoManager {
 public:

  /// Subscribe to the three camera_info topics defined in cfg.
  void subscribe(const Config& cfg, ros::NodeHandle& nh);

  /// Returns true when all three camera_info callbacks have been invoked.
  bool ready() const;

  /// Accessors for the intrinsic matrices (3×3).
  const Eigen::Matrix3f& depthMatrix() const;
  const Eigen::Matrix3f& leftMatrix() const;
  const Eigen::Matrix3f& rightMatrix() const;

 private:
  void depthCallback(const sensor_msgs::CameraInfoConstPtr& msg);
  void leftCallback(const sensor_msgs::CameraInfoConstPtr& msg);
  void rightCallback(const sensor_msgs::CameraInfoConstPtr& msg);

  /// Internal: process a CameraInfo message into a matrix, set flag, and warn once.
  void processCameraInfo(const sensor_msgs::CameraInfoConstPtr& msg, Eigen::Matrix3f& mat, bool& ok_flag);
  /// Internal: warn once if matrices differ.
  void warnOnce();

  // ...existing code...
  ros::Subscriber depth_sub_, left_sub_, right_sub_;
  Eigen::Matrix3f depth_{}, left_{}, right_{};
  bool depth_ok_{false}, left_ok_{false}, right_ok_{false};
  bool warned_{false};
};

}  // namespace traffic_light
}  // namespace perception
