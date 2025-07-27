#include "perception/TrafficLightImageClassifier.h"
#include <communication/TrafficLight.h>
#include <cmath>
#include <cstdint>
#include <opencv2/opencv.hpp>
#include "perception/Config.h"

namespace perception {
namespace traffic_light {

bool has_circular_blob(const cv::Mat& mask, float roundness_threshold = 0.52) {
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);


  for (const auto& contour : contours) {
    float area = cv::contourArea(contour);

    cv::Point2f center;
    float radius;
    cv::minEnclosingCircle(contour, center, radius);

    float circle_area = CV_PI * radius * radius;
    float roundness = area / circle_area;
    if (roundness > roundness_threshold)
      return true;
  }
  return false;
}

int ImageClassifier::classify_state(const cv::Mat& image, const Config& cfg, float& confidence) {
  if (image.empty()) {
    confidence = 0.0f;
    return communication::TrafficLight::UNKNOWN;
  }

  // Convert to HSV
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);

  // Define masks for red and green
  cv::Mat mask_red1, mask_red2, mask_red, mask_green;

  // Red HSV range (note: H is 0-179 in OpenCV)
  cv::inRange(hsv, cv::Scalar(0, 120, 220), cv::Scalar(10, 255, 255), mask_red1);
  cv::inRange(hsv, cv::Scalar(170, 120, 220), cv::Scalar(179, 255, 255), mask_red2);
  cv::bitwise_or(mask_red1, mask_red2, mask_red);

  // Green HSV range
  cv::inRange(hsv, cv::Scalar(55, 120, 220), cv::Scalar(70, 255, 255), mask_green);

  // Optional: clean up the masks using morphology to reduce noise
  cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
  cv::morphologyEx(mask_red, mask_red, cv::MORPH_OPEN, kernel);
  cv::morphologyEx(mask_green, mask_green, cv::MORPH_OPEN, kernel);

  /*
  bool red_blob_valid = has_circular_blob(mask_red);
  bool green_blob_valid = has_circular_blob(mask_green);
  
  if (!red_blob_valid && !green_blob_valid) {
    confidence = 0.0f;
    return communication::TrafficLight::UNKNOWN;
  }
  */
  

  // Count non-zero pixels in masks
  int total_pixels = image.rows * image.cols;
  double red_frac = total_pixels > 0 ? (double)cv::countNonZero(mask_red) / total_pixels : 0.0;
  double green_frac = total_pixels > 0 ? (double)cv::countNonZero(mask_green) / total_pixels : 0.0;

  // Apply sensitivity scaling
  double p_red = red_frac * cfg.sensitivity_factor;
  double p_green = green_frac * cfg.sensitivity_factor;

  // Normalize between red and green only
  double sum = p_red + p_green;
  if (sum > 0.0) {
    p_red /= sum;
    p_green /= sum;
    confidence = std::max(p_red, p_green);
    return (p_red >= p_green) ? communication::TrafficLight::RED : communication::TrafficLight::GREEN;
  } else {
    confidence = 0.0f;
    return communication::TrafficLight::UNKNOWN;
  }

}

float ImageClassifier::compute_facing_confidence(const cv::Rect& roiRect, const cv::Mat& depth_img,
                                                 const Config& cfg_) {
  // require valid depth image and ROI
  if (depth_img.empty())
    return 0.0f;
  if (roiRect.x < 0 || roiRect.y < 0 || roiRect.x + roiRect.width > depth_img.cols ||
      roiRect.y + roiRect.height > depth_img.rows)
    return 0.0f;
  // shrink ROI by 20% around its center
  int new_w = static_cast<int>(roiRect.width * 0.2);
  int new_h = static_cast<int>(roiRect.height * 0.2);
  int offset_x = roiRect.x + (roiRect.width - new_w) / 2;
  int offset_y = roiRect.y + (roiRect.height - new_h) / 2;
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

TrafficLightState ImageClassifier::classify_image(const cv::Rect& roiRect, const cv::Mat& depth_img,
                                                  const cv::Mat& image, const Config& cfg) {
  // classify color state
  float state_confidence = 0.0f;
  int st = classify_state(image, cfg, state_confidence);
  float facing_conf = compute_facing_confidence(roiRect, depth_img, cfg);
  float distance = compute_distance(roiRect, depth_img, cfg);

  TrafficLightState state;
  state.state = st;
  state.confidence = state_confidence;  // combine state and facing confidence
  state.position = geometry_msgs::Point();
  state.distance = distance;
  // original compute_distance is unchanged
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
