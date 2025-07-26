#include "perception/DepthImageDetector.h"
#include <iomanip>
#include <opencv2/opencv.hpp>
#include <sstream>
#include <unordered_set>

namespace perception {

namespace traffic_light {

DepthImageDetector::DepthImageDetector(const Config& cfg, const ros::NodeHandle& nh,
                                       CameraInfoManager& camera_info_manager)
    : cfg_(cfg), nh_(nh), it_(nh), cam_info_(camera_info_manager) {
  // Initialize subscribers and publishers
  depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, cfg.depth_topic, 1);
  left_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, cfg.rgb_left_topic, 1);
  right_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, cfg.rgb_right_topic, 1);

  sync_ =
      std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), *depth_sub_, *left_sub_, *right_sub_);
  sync_->registerCallback(boost::bind(&DepthImageDetector::all_images_received_callback, this, _1, _2, _3));

  lights_pub_ = nh_.advertise<communication::TrafficLights>(cfg.traffic_lights_topic, 1);
  vis_pub_ = it_.advertise("vis_img", 1);

  throttle_interval_ = ros::Duration(1.0 / cfg_.throttle_rate);
  last_process_time_ = ros::Time(0);
}

void DepthImageDetector::all_images_received_callback(const sensor_msgs::ImageConstPtr& depth_msg,
                                                      const sensor_msgs::ImageConstPtr& left_msg,
                                                      const sensor_msgs::ImageConstPtr& right_msg) {
  // Throttle callback invocation
  ros::Time now = ros::Time::now();
  if ((now - last_process_time_) < throttle_interval_)
    return;
  last_process_time_ = now;

  // Process the received images
  cv::Mat depth_img = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;
  cv::Mat left_img = cv_bridge::toCvCopy(left_msg, sensor_msgs::image_encodings::BGR8)->image;
  cv::Mat right_img = cv_bridge::toCvCopy(right_msg, sensor_msgs::image_encodings::BGR8)->image;

  // Call the processing function
  process(depth_img, left_img, right_img);
}

void DepthImageDetector::process(cv::Mat& depth_img, cv::Mat& left_img, cv::Mat& right_img) {
  std::vector<cv::Rect> traffic_light_regions;
  communication::TrafficLights traffic_light_msgs;

  // convert and crop depth_image
  cv::Mat depth_normalized;
  cv::Mat depth_meters_cropped;

  if (!crop_and_process_depth_image(depth_img, depth_meters_cropped, depth_normalized)) {
    ROS_WARN("Failed to process depth image.");
    return;  // Skip processing if depth image is invalid
  }

  // create a centered image from left and right images
  cv::Mat center_img = create_center_image(left_img, right_img, depth_img, cam_info_.left_matrix());
  cv::Mat annotated_image = center_img.clone();  // For visualization

  // Find regions of interest in the depth image
  int x_offset = (depth_img.cols - depth_meters_cropped.cols) >> 1;
  find_regions(depth_normalized, depth_meters_cropped, traffic_light_regions, x_offset);

  ROS_WARN_STREAM("Detected " << traffic_light_regions.size() << " traffic light regions.");

  // Sort regions by area in descending order to prioritize larger regions
  std::sort(traffic_light_regions.begin(), traffic_light_regions.end(),
            [](const cv::Rect& a, const cv::Rect& b) { return a.area() > b.area(); });

  // Process each traffic light region
  for (const auto& region : traffic_light_regions) {
    communication::TrafficLight tl_msg;
    if (process_region(region, center_img, depth_img, annotated_image, tl_msg)) {
      traffic_light_msgs.lights.push_back(tl_msg);
    }
  }

  lights_pub_.publish(traffic_light_msgs);

  // Publish the annotated image for visualization
  cv_bridge::CvImage vis_msg;
  vis_msg.header.stamp = ros::Time::now();
  vis_msg.header.frame_id = "camera_frame";  // Adjust as needed
  vis_msg.encoding = sensor_msgs::image_encodings::BGR8;
  vis_msg.image = annotated_image;
  vis_pub_.publish(vis_msg.toImageMsg());
}

bool DepthImageDetector::process_region(cv::Rect region, const cv::Mat& rgb_img, const cv::Mat& depth_img,
                                        cv::Mat& annotated_img, communication::TrafficLight& out_msg) {
  // Ensure the region is within bounds
  if (region.empty()) {
    ROS_WARN("Empty region detected, skipping processing.");
    return false;
  }

  // // expand and clamp ROI via helper
  if (!expand_roi(region, rgb_img.size())) {
    ROS_WARN("Failed to expand ROI, skipping processing.");
    return false;  // Skip processing if ROI expansion fails
  }

  // Extract the region of interest from the RGB image
  cv::Mat roi = annotated_img(region);
  // Classify the traffic light state using the image classifier
  TrafficLightState current_state = ImageClassifier::classify_image(roi, cfg_);

  // Discard low-confidence classifications based on config TODO: reactive
  // if (current_state.confidence < cfg_.min_confidence) {
  //   ROS_WARN("Low confidence classification (%f), skipping region.", current_state.confidence);
  //   return false;  // Skip processing if confidence is below threshold
  // }

  // calculate distance
  current_state.distance = ImageClassifier::compute_distance(region, depth_img, cfg_);

  // Draw the rectangle on the annotated image
  draw_region(region, annotated_img, current_state);

  // Build and populate the traffic-light message
  out_msg = build_traffic_light_msg(region, current_state, depth_img);
  return true;
}

communication::TrafficLight DepthImageDetector::build_traffic_light_msg(const cv::Rect& roiRect,
                                                                        const TrafficLightState& state,
                                                                        const cv::Mat& depth_img) const {
  communication::TrafficLight tl_msg;

  tl_msg.detected = true;
  tl_msg.state = state.state;
  tl_msg.confidence = state.confidence;
  // compute actual distance using depth image
  tl_msg.distance = state.distance;
  tl_msg.isNew = false;

  return tl_msg;
}

bool DepthImageDetector::expand_roi(cv::Rect& roiRect, const cv::Size& imgSize) const {
  const int dw = cvRound(roiRect.width * cfg_.roi_width_expand);
  const int dh = cvRound(roiRect.height * cfg_.roi_height_expand);
  roiRect.x = std::max(0, roiRect.x - dw / 2);
  roiRect.y = std::max(0, roiRect.y - dh / 2);
  roiRect.width = std::min(imgSize.width - roiRect.x, roiRect.width + dw);
  roiRect.height = std::min(imgSize.height - roiRect.y, roiRect.height + dh);
  return !roiRect.empty();
}

// Draw the detected ROI and label on the annotated image
void DepthImageDetector::draw_region(const cv::Rect& roiRect, cv::Mat& annotated_img,
                                     const TrafficLightState& state) const {
  cv::Scalar draw_color;
  std::string label;
  switch (state.state) {
    case communication::TrafficLight::RED:
      draw_color = cv::Scalar(0, 0, 255);
      label = "RED";
      break;
    case communication::TrafficLight::YELLOW:
      draw_color = cv::Scalar(0, 255, 255);
      label = "YELLOW";
      break;
    case communication::TrafficLight::GREEN:
      draw_color = cv::Scalar(0, 255, 0);
      label = "GREEN";
      break;
    default:
      draw_color = cv::Scalar(255, 255, 255);
      label = "UNKNOWN";
  }
  // Draw bounding box
  cv::rectangle(annotated_img, roiRect, draw_color, 2);
  // Add confidence percentage
  label += " (" + std::to_string(int(state.confidence * 100)) + "%)";
  // Add distance
  if (state.distance >= 0.0f) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1) << state.distance << "m";
    label += " - " + oss.str();
  } else {
    label += " - N/A m";
  }
  // Render text
  cv::putText(annotated_img, label, roiRect.tl(), cv::FONT_HERSHEY_SIMPLEX, 0.5, draw_color, 1);
}

void DepthImageDetector::find_regions(cv::Mat depth_normalized, cv::Mat depth_meters_cropped,
                                      std::vector<cv::Rect>& regions, int x_offset) const {

  cv::Mat corners;
  cv::cornerHarris(depth_normalized, corners, 3, 3, 0.04);
  double max_corners;
  cv::minMaxLoc(corners, nullptr, &max_corners);

  cv::Mat valid_depth_mask = (depth_meters_cropped > cfg_.min_distance) & (depth_meters_cropped < cfg_.max_distance);
  cv::Mat corner_mask = (corners > cfg_.min_corner_quality * max_corners) & valid_depth_mask;

  std::vector<cv::Point> corner_coords;
  for (int x = 0; x < corner_mask.cols; ++x)
    for (int y = 0; y < corner_mask.rows; ++y)
      if (corner_mask.at<uchar>(y, x))
        corner_coords.emplace_back(x, y);
  if (corner_coords.empty()) {
    ROS_WARN("No valid corner points found in the depth image.");
    return;  // No corners found, exit early
  }

  auto candidates = group_corners_into_candidates(corner_coords, corner_mask);

  ROS_WARN_STREAM("Found " << candidates.size() << " candidate regions in the depth image.");
  std::vector<std::map<std::string, cv::Point>> valid_candidates;

  ROS_WARN_STREAM("Filtering candidates based on depth and size thresholds.");
  for (const auto& candidate : candidates) {

    std::vector<int> ys, xs;
    for (const auto& pt : candidate) {
      ys.push_back(pt.y);
      xs.push_back(pt.x);
    }
    int min_y = candidate[0].y;
    int max_y = candidate[2].y + 1;
    int min_x = candidate[2].x;
    int max_x = candidate[3].x + 1;
    int center_y = (min_y + max_y) / 2;
    int center_x = (min_x + max_x) / 2;
    float center_depth = depth_meters_cropped.at<float>(center_y, center_x);
    if (center_depth <= 0)
      continue;

    if (max_y <= depth_meters_cropped.rows && max_x <= depth_meters_cropped.cols) {
      cv::Mat bbox_region = depth_meters_cropped(cv::Range(min_y, max_y), cv::Range(min_x, max_x));
      cv::Mat diff;
      cv::absdiff(bbox_region, center_depth, diff);
      int num_deviating_pixels = cv::countNonZero(diff > cfg_.max_depth_deviation);
      int total_pixels = bbox_region.rows * bbox_region.cols;
      if (total_pixels > 0 && num_deviating_pixels > cfg_.depth_deviation_tol * total_pixels)
        continue;
    }

    int height_pixels = max_y - min_y, width_pixels = max_x - min_x;
    
    float fy = cam_info_.left_matrix()(1, 1), fx = cam_info_.left_matrix()(0, 0);
    float height_meters = (height_pixels * center_depth) / fy;
    float width_meters = (width_pixels * center_depth) / fx;
    if (cfg_.min_traffic_light_height <= height_meters && height_meters <= cfg_.max_traffic_light_height &&
        cfg_.min_traffic_light_width <= width_meters && width_meters <= cfg_.max_traffic_light_width) {
      std::map<std::string, cv::Point> cand;
      cand["min"] = cv::Point(min_x + x_offset, min_y);
      cand["max"] = cv::Point(max_x + x_offset, max_y);
      cand["center"] = cv::Point(center_x + x_offset, center_y);
      valid_candidates.push_back(cand);
    }
  }

  ROS_WARN_STREAM("Found " << valid_candidates.size() << " valid candidates after filtering.");
  std::vector<std::map<std::string, cv::Point>> approved_candidates;

  ROS_WARN_STREAM("Removing near-duplicates and similar candidates.");
  std::unordered_set<int> rejected_candidates;
  for (size_t i = 0; i < valid_candidates.size(); ++i) {
    auto& cand = valid_candidates[i];
    if (rejected_candidates.count(i)) continue;
    for (size_t r = 0; r < valid_candidates.size() - i - 1; ++r) {
      size_t rival_idx = r + i + 1;
      auto& rival_cand = valid_candidates[rival_idx];
      if (rejected_candidates.count(rival_idx)) continue;
      if (rival_cand.at("min").x == cand.at("min").x && rival_cand.at("max").x == cand.at("max").x && rival_cand.at("max").y == cand.at("max").y) {
        rejected_candidates.insert(rival_idx);
        continue;
      }
      if (std::max(std::abs(cand.at("center").x - rival_cand.at("center").x), std::abs(cand.at("center").y - rival_cand.at("center").y)) < 5) {
        if (cand.at("min").y > rival_cand.at("min").y) {
          rejected_candidates.insert(rival_idx);
          continue;
        } else {
          rejected_candidates.insert(i);
          break;
        }
      }
    }
  }
  for (size_t i = 0; i < valid_candidates.size(); ++i) {
    if (rejected_candidates.count(i) == 0) {
      approved_candidates.push_back(valid_candidates[i]);
    }
  }

  // convert approved candidates to cv::Rect
  regions.clear();
  for (const auto& cand : approved_candidates) {
    int min_x = cand.at("min").x, min_y = cand.at("min").y;
    int max_x = cand.at("max").x, max_y = cand.at("max").y;
    regions.emplace_back(min_x, min_y, max_x - min_x, max_y - min_y);
  }
}

bool DepthImageDetector::crop_and_process_depth_image(const cv::Mat& depth_img, cv::Mat& depth_meters_cropped,
                                                      cv::Mat& depth_normalized) const {

  cv::Mat depth_meters;
  if (depth_img.type() == CV_16U) {
    depth_img.convertTo(depth_meters, CV_32F, 0.001);  // Convert to meters
  } else if (depth_img.type() == CV_32F) {
    depth_meters = depth_img;  // Already in meters
  } else {
    depth_img.convertTo(depth_meters, CV_32F);  // Convert to float if needed
  }
  // Crop top and side margins from depth map using configured ratios
  int height = depth_img.rows, width = depth_img.cols;
  int upper_percent = int(height * cfg_.top_percent);
  int left_percent = int(width * cfg_.side_percent);
  int right_percent = int(width * (1 - cfg_.side_percent));
  depth_meters_cropped = depth_meters(cv::Range(0, upper_percent), cv::Range(left_percent, right_percent));

  // Validate cropped depth map against configured distance thresholds
  cv::Mat valid_depth_mask = (depth_meters_cropped > cfg_.min_distance) & (depth_meters_cropped < cfg_.max_distance);
  if (cv::countNonZero(valid_depth_mask) == 0)
    return false;

  // Normalize the depth map for visualization
  cv::normalize(depth_meters_cropped, depth_normalized, 0, 255, cv::NORM_MINMAX, CV_8U);

  return true;
}

std::vector<std::vector<cv::Point>> DepthImageDetector::group_corners_into_candidates(
    const std::vector<cv::Point>& corners, const cv::Mat& corner_mask) const {
  
  std::vector<std::vector<cv::Point>> traffic_light_candidates;

  for (size_t i = corners.size() - 1; i >= 0; --i) {
    cv::Point fourth_corner = corners[i];
    int y4 = corners[i].y, x4 = corners[i].x;
    if (y4 < cfg_.min_height_pix) break;
    std::vector<std::pair<cv::Point, int>> third_corner_candidates, second_corner_candidates;

    for (size_t width = cfg_.min_width_pix; width <= cfg_.max_width_pix; ++width) {
      int x3 = x4 - width + 1;
      if (corner_mask.at<uchar>(y4, x3)){
        cv::Point third_corner(x3, y4);
        third_corner_candidates.emplace_back(third_corner, width);
      } else if (corner_mask.at<uchar>(y4 - 1, x3)){
        cv::Point third_corner(x3, y4);
        third_corner_candidates.emplace_back(third_corner, width);
      } else if (corner_mask.at<uchar>(y4 + 1, x3)){
        cv::Point third_corner(x3, y4);
        third_corner_candidates.emplace_back(third_corner, width);
      }
    }
    if (third_corner_candidates.empty()) continue;
              
    for (size_t j = i; j < corners.size(); --j) {
      int y2 = corners[j].y, x2 = corners[j].x;
      int height = y4 - y2 + 1;
      if (x2 != x4 || height > cfg_.max_height_pix) break;
      if (height >= cfg_.min_height_pix)
        second_corner_candidates.emplace_back(corners[j], height);
    }
    if (second_corner_candidates.empty()) continue;

    for (size_t idx = 0; idx < third_corner_candidates.size(); ++idx) {
      const cv::Point& third_corner = third_corner_candidates[idx].first;
      int width = third_corner_candidates[idx].second;
      int x3 = third_corner.x;
      for (size_t jdx = 0; jdx < second_corner_candidates.size(); ++jdx) {
        const cv::Point& second_corner = second_corner_candidates[jdx].first;
        int height = second_corner_candidates[jdx].second;
        int y2 = second_corner.y;
        float aspect_ratio = height / float(width);
        if (aspect_ratio >= cfg_.min_aspect_ratio && aspect_ratio <= cfg_.max_aspect_ratio) {
          cv::Point first_corner(x3, y2);
          bool first_corner_exists = (std::find(corners.begin(), corners.begin() + i + 1, first_corner) != corners.begin() + i + 1);
          if (first_corner_exists) traffic_light_candidates.push_back({first_corner, second_corner, third_corner, fourth_corner});
        }
      }
    }
  }
  return traffic_light_candidates;
}

cv::Mat DepthImageDetector::create_center_image(const cv::Mat& left_img, const cv::Mat& right_img,
                                                const cv::Mat& depth_img,
                                                const Eigen::Matrix3f& camera_matrix_left) const {
  // Assumes all images are CV_8UC3 except depth_img (CV_32F or CV_16U)
  const float baseline = cfg_.stereo_baseline * 1e-3f;  // meters (converted from mm)
  int height = left_img.rows, width = left_img.cols;
  cv::Mat center_img = cv::Mat::zeros(height, width, CV_8UC3);

  // Convert depth to float32 if needed
  cv::Mat depth;
  if (depth_img.type() == CV_16U)
    depth_img.convertTo(depth, CV_32F, 1.0 / 1000.0);  // mm to meters
  else if (depth_img.type() == CV_32F)
    depth = depth_img;
  else
    depth_img.convertTo(depth, CV_32F);

  // Use left camera matrix for shift calculation
  float fx = camera_matrix_left(0, 0);

  // Precompute shift for each pixel
  cv::Mat shift = (baseline / (depth + 1e-6f)) * fx / 2.0f;  // shape: (H, W)

  // Remap left and right images using both map_x and map_y
  cv::Mat map_x_left(height, width, CV_32FC1);
  cv::Mat map_y_left(height, width, CV_32FC1);
  cv::Mat map_x_right(height, width, CV_32FC1);
  cv::Mat map_y_right(height, width, CV_32FC1);

  // Fill the mapping matrices
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      float s = shift.at<float>(y, x);
      map_x_left.at<float>(y, x) = x + s;
      map_y_left.at<float>(y, x) = y;
      map_x_right.at<float>(y, x) = x - s;
      map_y_right.at<float>(y, x) = y;
    }
  }

  // Remap left and right images using the computed maps
  cv::Mat left_sampled, right_sampled;
  // Use cv::remap to sample pixels from left and right images
  cv::remap(left_img, left_sampled, map_x_left, map_y_left, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
  cv::remap(right_img, right_sampled, map_x_right, map_y_right, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
            cv::Scalar(0, 0, 0));
  // Validity masks for remapped pixels
  cv::Mat left_valid = (map_x_left >= 0) & (map_x_left < width - 1);
  cv::Mat right_valid = (map_x_right >= 0) & (map_x_right < width - 1);
  // Combine left and right samples: left-only, right-only, and both
  cv::Mat both_valid, only_left, only_right;
  cv::bitwise_and(left_valid, right_valid, both_valid);
  cv::bitwise_and(left_valid, ~both_valid, only_left);
  cv::bitwise_and(right_valid, ~both_valid, only_right);
  // center_img initialized to zero
  // copy pixels
  left_sampled.copyTo(center_img, only_left);
  right_sampled.copyTo(center_img, only_right);
  // average where both valid
  cv::Mat avg;
  cv::addWeighted(left_sampled, 0.5, right_sampled, 0.5, 0.0, avg);
  avg.copyTo(center_img, both_valid);
  // Sharpening kernel
  cv::Mat kernel = (cv::Mat_<float>(3, 3) << 0, -1, 0, -1, 5, -1, 0, -1, 0);
  cv::filter2D(center_img, center_img, -1, kernel);
  return center_img;
}

}  // namespace traffic_light
}  // namespace perception