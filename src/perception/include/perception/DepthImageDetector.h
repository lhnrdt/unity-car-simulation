#pragma once

#include <communication/TrafficLight.h>
#include <communication/TrafficLights.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <vector>
#include "perception/CameraInfoManager.h"
#include "perception/Config.h"

namespace perception {
namespace traffic_light {

class DepthImageDetector {
 public:
  DepthImageDetector(const Config& config, const ros::NodeHandle& nh, CameraInfoManager& camera_info_manager);

 private:
  void syncCallback(const sensor_msgs::ImageConstPtr& depth_msg, const sensor_msgs::ImageConstPtr& left_msg,
                    const sensor_msgs::ImageConstPtr& right_msg);

  cv::Mat process(const cv::Mat& depth_img, const cv::Mat& left_img, const cv::Mat& right_img);

  std::vector<std::vector<cv::Point>> groupCorners(const std::vector<cv::Point>& corners, int cropped_height) const;
  cv::Mat createCenterImage(const cv::Mat& left_img, const cv::Mat& right_img, const cv::Mat& depth_img) const;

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
};

}  // namespace traffic_light
}  // namespace perception
