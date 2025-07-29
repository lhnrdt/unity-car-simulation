#include "perception/traffic_light_image_classifier.h"
#include <cmath>
#include <cstdint>
#include <opencv2/opencv.hpp>
#include <communication/TrafficLight.h>
#include "perception/config.h"

namespace perception {
namespace traffic_light {

// Classify only the color state and its confidence
int ImageClassifier::classifyState(const cv::Mat& image, const Config& cfg, float& confidence) {
  if (image.empty())
    return communication::TrafficLight::UNKNOWN;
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
  double p_red = 0, p_yellow = 0, p_green = 0;
  double sum = red_frac + yellow_frac + green_frac;
  if (sum > 0) {
    p_red = red_frac / sum;
    p_yellow = yellow_frac / sum;
    p_green = green_frac / sum;
    // Amplify sensitivity
    p_red *= cfg.sensitivity_factor;
    p_green *= cfg.sensitivity_factor;
    double wsum = p_red + p_yellow + p_green;
    if (wsum > 0) {
      p_red /= wsum;
      p_yellow /= wsum;
      p_green /= wsum;
    }

    // Set confidence based on the maximum color fraction
    confidence = std::max({p_red, p_yellow, p_green});
  }
  // decide state exactly as original logic: yellow only if red==green, confidence = red*factor
  bool eq = std::fabs(p_red - p_green) < cfg.epsilon;
  if (eq && p_yellow > 0) {
    confidence = 0.0f;  // no clear state
    return communication::TrafficLight::UNKNOWN;
  } else if (p_red >= p_green) {
    return communication::TrafficLight::RED;
  } else {
    return communication::TrafficLight::GREEN;
  }
}

float ImageClassifier::computeFacingConfidence(const cv::Rect& roi_rect, const cv::Mat& depth_img,
                                                 const Config& cfg_) {
  // require valid depth image and ROI
  if (depth_img.empty())
    return 0.0f;
  if (roi_rect.x < 0 || roi_rect.y < 0 || roi_rect.x + roi_rect.width > depth_img.cols ||
      roi_rect.y + roi_rect.height > depth_img.rows)
    return 0.0f;
  // shrink ROI by 20% around its center
  int new_w = static_cast<int>(roi_rect.width * 0.2);
  int new_h = static_cast<int>(roi_rect.height * 0.2);
  int offset_x = roi_rect.x + (roi_rect.width - new_w) / 2;
  int offset_y = roi_rect.y + (roi_rect.height - new_h) / 2;
  cv::Rect shrinkRect(offset_x, offset_y, new_w, new_h);
  cv::Mat roi = depth_img(shrinkRect);
  double sum = 0.0, sum_sq = 0.0;
  size_t count = 0;
  int type = depth_img.type();
  for (int y = 0; y < roi.rows; ++y) {
    for (int x = 0; x < roi.cols; ++x) {
      float d;
      if (type == CV_16UC1) {
        d = roi.at<uint16_t>(y, x) / 1000.0f;
      } else if (type == CV_32FC1) {
        d = roi.at<float>(y, x);
      } else {
        continue;
      }
      if (std::isnan(d) || d <= 0.0f)
        continue;
      sum += d;
      sum_sq += double(d) * d;
      ++count;
    }
  }
  if (count == 0)
    return 0.0f;
  double mean = sum / count;
  double var = sum_sq / count - mean * mean;
  // Confidence inversely proportional to variance: [0,1]
  float conf = static_cast<float>(1.0 / (1.0 + var));
  // Penalty for square ROI: compute rectangularity factor (1 = elongated, 0 = square)
  float ar = std::min(static_cast<float>(new_w), static_cast<float>(new_h)) /
             std::max(static_cast<float>(new_w), static_cast<float>(new_h));
  float rect_factor = 1.0f - ar;
  conf *= rect_factor;
  // Clamp to [0,1]
  conf = std::min(1.0f, std::max(0.0f, conf));
  return conf;
}

TrafficLightState ImageClassifier::classifyImage(const cv::Rect& roi_rect, const cv::Mat& depth_img,
                                                  const cv::Mat& image, const Config& cfg) {
  // classify color state
  float state_confidence = 0.0f;
  int st = classifyState(image, cfg, state_confidence);
  float facing_conf = computeFacingConfidence(roi_rect, depth_img, cfg);
  float distance = computeDistance(roi_rect, depth_img, cfg);

  TrafficLightState state;
  state.state = st;
  state.confidence = 0.99f * state_confidence + 0.01f * facing_conf;  // combine state and facing confidence
  state.position = geometry_msgs::Point();
  state.distance = distance;
  // original computeDistance is unchanged
  return state;
}

float ImageClassifier::computeDistance(const cv::Rect& roi_rect, const cv::Mat& depth_img, const Config& cfg_) {
  // require valid depth map
  if (depth_img.empty())
    return -1.0f;

  // compute center pixel of ROI
  cv::Point center(roi_rect.x + roi_rect.width / 2, roi_rect.y + roi_rect.height / 2);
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
