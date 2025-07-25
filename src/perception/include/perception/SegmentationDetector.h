#pragma once
#include <communication/TrafficLight.h>
#include <communication/TrafficLights.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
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
  void semantic_callback(const sensor_msgs::ImageConstPtr& msg);
  void rgb_callback(const sensor_msgs::ImageConstPtr& msg);
  void depth_callback(const sensor_msgs::ImageConstPtr& msg);

  void process(const ros::TimerEvent& event);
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
  image_transport::Subscriber semantic_sub_;
  image_transport::Subscriber rgb_sub_;
  image_transport::Subscriber depth_sub_;
  ros::Publisher lights_pub_;
  image_transport::Publisher vis_pub_;
  ros::Timer process_timer_;
  cv::Mat semantic_img_, rgb_img_, depth_img_;
  bool semantic_ready_{false}, rgb_ready_{false}, depth_ready_{false};
};
}  // namespace traffic_light
}  // namespace perception