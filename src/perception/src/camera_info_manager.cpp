#include "perception/camera_info_manager.h"
#include <sensor_msgs/CameraInfo.h>
#include <ros/ros.h>
#include "perception/config.h"

namespace perception {
namespace traffic_light {

void CameraInfoManager::subscribe(const Config& cfg, ros::NodeHandle& nh) {
  depth_sub_ = nh.subscribe(cfg.camera_info_depth_topic, 1, &CameraInfoManager::depthCallback, this);
  left_sub_ = nh.subscribe(cfg.camera_info_left_topic, 1, &CameraInfoManager::leftCallback, this);
  right_sub_ = nh.subscribe(cfg.camera_info_right_topic, 1, &CameraInfoManager::rightCallback, this);
}

// Helper to process camera info messages by filling matrix, setting flag, and warning once.
void CameraInfoManager::processCameraInfo(const sensor_msgs::CameraInfoConstPtr& msg, Eigen::Matrix3f& mat,
                                            bool& ok_flag) {

  for (int i = 0; i < 9; ++i) {
    mat(i / 3, i % 3) = msg->K[i];
  }
  ok_flag = true;

  warnOnce();
}

bool CameraInfoManager::ready() const {
  return depth_ok_ && left_ok_ && right_ok_;
}

const Eigen::Matrix3f& CameraInfoManager::depthMatrix() const {
  return depth_;
}

const Eigen::Matrix3f& CameraInfoManager::leftMatrix() const {
  return left_;
}

const Eigen::Matrix3f& CameraInfoManager::rightMatrix() const {
  return right_;
}

void CameraInfoManager::depthCallback(const sensor_msgs::CameraInfoConstPtr& msg) {
  processCameraInfo(msg, depth_, depth_ok_);
}

void CameraInfoManager::leftCallback(const sensor_msgs::CameraInfoConstPtr& msg) {
  processCameraInfo(msg, left_, left_ok_);
}

void CameraInfoManager::rightCallback(const sensor_msgs::CameraInfoConstPtr& msg) {
  processCameraInfo(msg, right_, right_ok_);
}

void CameraInfoManager::warnOnce() {
  if (!warned_ && ready()) {
    if (!left_.isApprox(right_) || !left_.isApprox(depth_)) {
      ROS_WARN("CameraInfo matrices for left, right, and depth differ; stereo/depth results may be inaccurate.");
    }
    warned_ = true;
  }
}

}  // namespace traffic_light
}  // namespace perception
