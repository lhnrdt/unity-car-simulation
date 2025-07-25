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
#include <opencv2/opencv.hpp>
#include <vector>
#include "perception/Config.h"
#include "perception/TrafficLightImageClassifier.h"

namespace perception {
namespace traffic_light {
/// Detects traffic lights by segmenting on semantic/color images.
class SegmentationDetector {
 public:
  SegmentationDetector(const Config& cfg, const ros::NodeHandle& nh);

 private:
  void all_images_received_callback(const sensor_msgs::ImageConstPtr& semantic_msg,
                                    const sensor_msgs::ImageConstPtr& rgb_msg,
                                    const sensor_msgs::ImageConstPtr& depth_msg);

  void process(cv::Mat& depth_img, cv::Mat& rgb_img, cv::Mat& semantic_img);
  // Process a single region: returns true and fills out_msg if detection succeeds
  bool process_region(const cv::Rect& region, const cv::Mat& rgb_img, const cv::Mat& depth_img,
                      const cv::Mat& semantic_img, const cv::Mat& annotated_img, communication::TrafficLight& out_msg);

  void find_regions(const cv::Mat& semantic, std::vector<cv::Rect>& regions) const;

  communication::TrafficLight build_traffic_light_msg(const cv::Rect& roiRect, const TrafficLightState& state,
                                                      const cv::Mat& depth_img) const;
  bool expand_roi(cv::Rect& roiRect, const cv::Size& imgSize) const;
  void draw_region(const cv::Rect& roiRect, const cv::Mat& annotated_img, const TrafficLightState& state) const;

  Config cfg_;
  ros::NodeHandle nh_;
  image_transport::ImageTransport it_;

  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image, sensor_msgs::Image>
      SyncPolicy;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> semantic_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> rgb_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> depth_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  ros::Publisher lights_pub_;
  image_transport::Publisher vis_pub_;
  // Throttle control
  ros::Time last_process_time_;
  ros::Duration throttle_interval_;
};
}  // namespace traffic_light
}  // namespace perception