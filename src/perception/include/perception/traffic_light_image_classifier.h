#pragma once
#include <geometry_msgs/Point.h>
#include <ros/ros.h>
#include <opencv2/opencv.hpp>  
#include "perception/config.h"

namespace perception {
namespace traffic_light {

struct TrafficLightState {
  int state;
  float confidence;
  geometry_msgs::Point position;
  float distance;
};

class ImageClassifier {
 public:
  static TrafficLightState classifyImage(const cv::Rect& roi_rect, const cv::Mat& depth_img, const cv::Mat& image,
                                          const Config& cfg);
  // Classify color state and confidence
  static int classifyState(const cv::Mat& image, const Config& cfg, float& confidence);
  // Compute confidence that traffic light is facing the camera (1.0 = square view)
  static float computeFacingConfidence(const cv::Rect& roi_rect, const cv::Mat& depth_img, const Config& cfg_);
  static float computeDistance(const cv::Rect& roi_rect, const cv::Mat& depth_img, const Config& cfg = Config());
};

}  // namespace traffic_light
}  // namespace perception
