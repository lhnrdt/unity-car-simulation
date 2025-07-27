#include "perception/TrafficLightImageClassifier.h"
#include <communication/TrafficLight.h>
#include <cstdint>
#include <opencv2/opencv.hpp>
#include <cmath>
#include "perception/Config.h"

namespace perception {
namespace traffic_light {

TrafficLightState ImageClassifier::classify_image(const cv::Mat& image, const Config& cfg) {
  TrafficLightState state;
  state.state = communication::TrafficLight::UNKNOWN;
  state.confidence = 0.0;
  state.distance = -1.0f;
  if (image.empty())
    return state;
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask_red1, mask_red2, mask_red, mask_yellow, mask_green;
  // red ranges
  cv::inRange(hsv, cv::Scalar(0, 120, 100), cv::Scalar(10, 255, 255), mask_red1);
  cv::inRange(hsv, cv::Scalar(170, 120, 100), cv::Scalar(180, 255, 255), mask_red2);
  cv::bitwise_or(mask_red1, mask_red2, mask_red);
  // yellow range
  cv::inRange(hsv, cv::Scalar(20, 120, 120), cv::Scalar(35, 255, 255), mask_yellow);
  // green range
  cv::inRange(hsv, cv::Scalar(45, 100, 100), cv::Scalar(85, 255, 255), mask_green);
  int total = image.rows * image.cols;
  double red_frac = total > 0 ? (double)cv::countNonZero(mask_red) / total : 0.0;
  double yellow_frac = total > 0 ? (double)cv::countNonZero(mask_yellow) / total : 0.0;
  double green_frac = total > 0 ? (double)cv::countNonZero(mask_green) / total : 0.0;
  const double strong_thr = 0.05;     // 5% of pixels
  const double presence_thr = 0.005;  // 0.5% for absence check
  // Compute normalized probabilities
  double sum = red_frac + yellow_frac + green_frac;
  if (sum > 0) {
    double p_red = red_frac / sum;
    double p_yellow = yellow_frac / sum;
    double p_green = green_frac / sum;
    // Amplify sensitivity to red and green
    const double sensitivity_factor = 10.0;

    double w_red = p_red * sensitivity_factor;
    double w_yellow = p_yellow;
    double w_green = p_green * sensitivity_factor;
    double w_sum = w_red + w_yellow + w_green;
    if (w_sum > 0) {
      p_red = w_red / w_sum;
      p_yellow = w_yellow / w_sum;
      p_green = w_green / w_sum;
    }
    // Only choose yellow if red and green are equally likely
    constexpr double epsilon = 1e-6;
    bool red_eq_green = std::fabs(p_red - p_green) < epsilon;
    if (red_eq_green && p_yellow > 0) {
      state.state = communication::TrafficLight::YELLOW;
      // ensure yellow confidence is below red/green
      state.confidence = static_cast<float>(p_red * 0.99);
    } else {
      // otherwise pick between red and green
      if (p_red >= p_green) {
        state.state = communication::TrafficLight::RED;
        state.confidence = static_cast<float>(p_red);
      } else {
        state.state = communication::TrafficLight::GREEN;
        state.confidence = static_cast<float>(p_green);
      }
    }
  }
  return state;
}

float ImageClassifier::compute_distance(const cv::Rect& roiRect, const cv::Mat& depth_img, const Config& cfg_) {
  // require valid depth map
  if (depth_img.empty())
    return -1.0f;

  // compute center pixel of ROI
  cv::Point center(roiRect.x + roiRect.width / 2, roiRect.y + roiRect.height / 2);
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
