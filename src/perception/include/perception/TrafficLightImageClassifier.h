#pragma once
#include <geometry_msgs/Point.h>
#include <ros/ros.h>
#include <opencv2/opencv.hpp>  // for cv::Mat, cv::Rect
#include "perception/Config.h"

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
  static TrafficLightState classify_image(const cv::Rect& roiRect, const cv::Mat& depth_img, const cv::Mat& image,
                                          const Config& cfg);
  // Classify color state and confidence
  static int classify_state(const cv::Mat& image, const Config& cfg, float& confidence);
  // Compute confidence that traffic light is facing the camera (1.0 = square view)
  static float compute_facing_confidence(const cv::Rect& roiRect, const cv::Mat& depth_img, const Config& cfg_);
  static float compute_distance(const cv::Rect& roiRect, const cv::Mat& depth_img, const Config& cfg = Config());

 private:
};

}  // namespace traffic_light
}  // namespace perception
