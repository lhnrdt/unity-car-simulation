#pragma once
#include <geometry_msgs/Point.h>
#include <ros/ros.h>
#include "perception/Config.h"
#include <opencv2/opencv.hpp>  // for cv::Mat, cv::Rect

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
  static TrafficLightState classify_image(const cv::Mat& image, const Config& cfg);
  static float compute_distance(const cv::Rect& roiRect, const cv::Mat& depth_img, const Config& cfg = Config());

 private:
};

}  // namespace traffic_light
}  // namespace perception
