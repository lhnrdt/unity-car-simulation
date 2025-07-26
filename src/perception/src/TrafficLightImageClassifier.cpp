#include "perception/TrafficLightImageClassifier.h"
#include <communication/TrafficLight.h>
#include <opencv2/opencv.hpp>
#include <cstdint>
#include "perception/Config.h"

namespace perception {
namespace traffic_light {

TrafficLightState ImageClassifier::classify_image(const cv::Mat& image, const Config& cfg) {
  int height = image.rows, width = image.cols;
  int radius = std::min(width/3, 1);

  // Assume vertical light: red at top, yellow middle, green bottom
  cv::Point center_red(width/2, height/6);
  cv::Point center_yellow(width/2, height/2);
  cv::Point center_green(width/2, 5*height/6);

  // --- Create circular masks for each color ---
  cv::Mat mask_circle_red = cv::Mat::zeros(height, width, CV_8U);
  cv::Mat mask_circle_yellow = cv::Mat::zeros(height, width, CV_8U);
  cv::Mat mask_circle_green = cv::Mat::zeros(height, width, CV_8U);
  cv::circle(mask_circle_red, center_red, radius, 255, -1);
  cv::circle(mask_circle_yellow, center_yellow, radius, 255, -1);
  cv::circle(mask_circle_green, center_green, radius, 255, -1);

  TrafficLightState state;
  state.state = communication::TrafficLight::UNKNOWN;
  state.confidence = 0.0;
  if (image.empty())
    return state;
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask_red1, mask_red2, mask_red, mask_yellow, mask_green;
  cv::inRange(hsv, cv::Scalar(0, 120, 100), cv::Scalar(10, 255, 255), mask_red1);
  cv::inRange(hsv, cv::Scalar(170, 120, 100), cv::Scalar(180, 255, 255), mask_red2);
  cv::bitwise_or(mask_red1, mask_red2, mask_red);
  cv::inRange(hsv, cv::Scalar(20, 120, 120), cv::Scalar(35, 255, 255), mask_yellow);
  cv::inRange(hsv, cv::Scalar(45, 120, 120), cv::Scalar(85, 255, 255), mask_green);
  int total = image.rows * image.cols;
  if (total <= 0)
    return state;

  // --- Only count pixels inside the respective circles ---
  int red_area = cv::countNonZero(mask_circle_red);
  int yellow_area = cv::countNonZero(mask_circle_yellow);
  int green_area = cv::countNonZero(mask_circle_green);

  double r = red_area > 0 ? (double)cv::countNonZero(mask_red & mask_circle_red) / red_area : 0.0;
  double y = yellow_area > 0 ? (double)cv::countNonZero(mask_yellow & mask_circle_yellow) / yellow_area : 0.0;
  double g = green_area > 0 ? (double)cv::countNonZero(mask_green & mask_circle_green) / green_area : 0.0;

  double min_thr = 0.005;
  if (r > min_thr && r > y && r > g) {
    state.state = communication::TrafficLight::RED;
    state.confidence = std::min(0.9, r * 20);
  } else if (y > min_thr && y > r && y > g) {
    state.state = communication::TrafficLight::YELLOW;
    state.confidence = std::min(0.9, y * 20);
  } else if (g > min_thr && g > r && g > y) {
    state.state = communication::TrafficLight::GREEN;
    state.confidence = std::min(0.9, g * 20);
  }

  // distance will be computed later with real depth data
  state.distance = -1.0f;

  return state;
}

float ImageClassifier::compute_distance(const cv::Rect& roiRect, const cv::Mat& depth_img, const Config& cfg_) {
  // require valid depth map
  if (depth_img.empty())
    return -1.0f;

  // compute center pixel of ROI
  cv::Point center(roiRect.x + roiRect.width/2, roiRect.y + roiRect.height/2);
  if (center.x < 0 || center.y < 0 || center.x >= depth_img.cols || center.y >= depth_img.rows)
    return -1.0f;

  // fetch depth value depending on type
  float meters = -1.0f;
  int type = depth_img.type();
  if (type == CV_16UC1) {
    uint16_t raw = depth_img.at<uint16_t>(center.y, center.x);
    meters = raw / 1000.0f;
  } else if (type == CV_32FC1) {
    meters = depth_img.at<float>(center.y, center.x);
  } else {
    // unsupported format
    return -1.0f;
  }

  // validate range
  if (std::isnan(meters) || meters < cfg_.min_distance || meters > cfg_.max_distance)
    return -1.0f;

  return meters;
}

}  // namespace traffic_light
}  // namespace perception
