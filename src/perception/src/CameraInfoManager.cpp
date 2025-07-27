#include "perception/CameraInfoManager.h"
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include "perception/Config.h"

namespace perception {
namespace traffic_light {

void CameraInfoManager::subscribe(const Config& cfg, ros::NodeHandle& nh) {
  depth_sub_ = nh.subscribe(cfg.camera_info_depth_topic, 1, &CameraInfoManager::depth_callback, this);
  left_sub_ = nh.subscribe(cfg.camera_info_left_topic, 1, &CameraInfoManager::left_callback, this);
  right_sub_ = nh.subscribe(cfg.camera_info_right_topic, 1, &CameraInfoManager::right_callback, this);
}

// Helper to process camera info messages by filling matrix, setting flag, and warning once.
void CameraInfoManager::process_camera_info(const sensor_msgs::CameraInfoConstPtr& msg, Eigen::Matrix3f& mat,
                                            bool& ok_flag) {

  for (int i = 0; i < 9; ++i) {
    mat(i / 3, i % 3) = msg->K[i];
  }
  ok_flag = true;

  warn_once();
}

bool CameraInfoManager::ready() const {
  return depth_ok_ && left_ok_ && right_ok_;
}

const Eigen::Matrix3f& CameraInfoManager::depth_matrix() const {
  return depth_;
}

const Eigen::Matrix3f& CameraInfoManager::left_matrix() const {
  return left_;
}

const Eigen::Matrix3f& CameraInfoManager::right_matrix() const {
  return right_;
}

void CameraInfoManager::depth_callback(const sensor_msgs::CameraInfoConstPtr& msg) {
  process_camera_info(msg, depth_, depth_ok_);
}

void CameraInfoManager::left_callback(const sensor_msgs::CameraInfoConstPtr& msg) {
  process_camera_info(msg, left_, left_ok_);
}

void CameraInfoManager::right_callback(const sensor_msgs::CameraInfoConstPtr& msg) {
  process_camera_info(msg, right_, right_ok_);
}

void CameraInfoManager::warn_once() {
  if (!warned_ && ready()) {
    if (!left_.isApprox(right_) || !left_.isApprox(depth_)) {
      ROS_WARN("CameraInfo matrices for left, right, and depth differ; stereo/depth results may be inaccurate.");
    }
    warned_ = true;
  }
}

}  // namespace traffic_light
}  // namespace perception
