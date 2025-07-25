#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <Eigen/Dense>
#include "image_transport/image_transport.h"
#include "perception/Config.h"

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
  const Eigen::Matrix3f& depth_matrix() const;
  const Eigen::Matrix3f& left_matrix() const;
  const Eigen::Matrix3f& right_matrix() const;

 private:
  void depth_callback(const sensor_msgs::CameraInfoConstPtr& msg);
  void left_callback(const sensor_msgs::CameraInfoConstPtr& msg);
  void right_callback(const sensor_msgs::CameraInfoConstPtr& msg);

  /// Internal: process a CameraInfo message into a matrix, set flag, and warn once.
  void process_camera_info(const sensor_msgs::CameraInfoConstPtr& msg, Eigen::Matrix3f& mat, bool& ok_flag);
  /// Internal: warn once if matrices differ.
  void warn_once();

  // ...existing code...
  ros::Subscriber depth_sub_, left_sub_, right_sub_;
  Eigen::Matrix3f depth_{}, left_{}, right_{};
  bool depth_ok_{false}, left_ok_{false}, right_ok_{false};
  bool warned_{false};
};

}  // namespace traffic_light
}  // namespace perception
