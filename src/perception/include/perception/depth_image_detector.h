#pragma once
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include "perception/traffic_light_image_classifier.h"
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <vector>
#include <unordered_set>
#include "perception/camera_info_manager.h"
#include "perception/config.h"
#include <communication/TrafficLight.h>
#include <communication/TrafficLights.h>

namespace perception {
namespace traffic_light {

class DepthImageDetector {
 public:
  DepthImageDetector(const Config& cfg, const ros::NodeHandle& nh, CameraInfoManager& camera_info_manager);

 private:
  void semanticCallback(const sensor_msgs::ImageConstPtr& msg);
  void allImagesReceivedCallback(const sensor_msgs::ImageConstPtr& depth_msg,
                                    const sensor_msgs::ImageConstPtr& left_msg,
                                    const sensor_msgs::ImageConstPtr& right_msg);

  void process(cv::Mat& depth_img, cv::Mat& left_img, cv::Mat& right_img);
  // Process a single candidate region: expand ROI, classify, compute distance, draw, and message
  bool processRegion(cv::Rect region, const cv::Mat& rgb_img, const cv::Mat& depth_img, cv::Mat& annotated_img,
                      communication::TrafficLight& out_msg);
  void findRegions(cv::Mat depth_normalized, cv::Mat depth_meters_cropped, std::vector<cv::Rect>& regions, int x_offset) const;

  communication::TrafficLight buildTrafficLightMsg(const cv::Rect& roi_rect, const TrafficLightState& state,
                                                      const cv::Mat& depth_img) const;

  bool expandROI(cv::Rect& roi_rect, const cv::Size& img_size) const;
  // Draw the detected ROI and label on an annotated image
  void drawRegion(const cv::Rect& roi_rect, cv::Mat& annotated_img, const TrafficLightState& state) const;

  cv::Mat createCenterImage(const cv::Mat& left_img, const cv::Mat& right_img, const cv::Mat& depth_img,
                              const Eigen::Matrix3f& camera_matrix_left) const;
  bool cropAndProcessDepthImage
(const cv::Mat& depth_img, cv::Mat& depth_meters_cropped,
                                    cv::Mat& depth_normalized) const;

  std::vector<std::vector<cv::Point>> groupCornersIntoCandidates
(const std::vector<cv::Point>& corners,
                                                                    const cv::Mat& corner_mask) const;

  Config cfg_;
  ros::NodeHandle nh_;
  image_transport::ImageTransport it_;

  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image, sensor_msgs::Image>
      SyncPolicy;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> depth_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> left_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> right_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  CameraInfoManager& cam_info_;
  ros::Publisher lights_pub_;
  image_transport::Publisher vis_pub_;

  // Throttle control
  ros::Time last_process_time_;
  ros::Duration throttle_interval_;
};

}  // namespace traffic_light
}  // namespace perception
