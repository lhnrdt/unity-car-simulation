// depth_traffic_light_node.cpp
// Fully ported from depth_traffic_light_detector.py

#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include <algorithm>
#include <vector>
#include <cmath>
#include <map>
#include <limits> // Added for std::numeric_limits

using sensor_msgs::Image;
using sensor_msgs::CameraInfo;
using message_filters::Subscriber;
using message_filters::Synchronizer;
using message_filters::sync_policies::ApproximateTime;

struct TrafficLightState {
  int state;        // 0=red, 1=yellow, 2=green, 3=unknown
  double confidence;
};

class DepthTrafficLightDetectorNode {
 public:
  DepthTrafficLightDetectorNode()
      : nh_(),
        depth_sub_(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1),
        rgb_left_sub_(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1),
        rgb_right_sub_(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw", 1),
        sync_(SyncPolicy(10), depth_sub_, rgb_left_sub_, rgb_right_sub_),
        vis_pub_(nh_.advertise<Image>("/traffic_light_detector/vis_img", 1)),
        center_pub_(nh_.advertise<Image>("/traffic_light_detector/center_img", 1)),
        rgb_vis_pub_(nh_.advertise<Image>("/traffic_light_detector/rgb_vis_img", 1)) {

    sync_.registerCallback(
        boost::bind(&DepthTrafficLightDetectorNode::ImageCallback, this, _1, _2, _3));

    depth_info_sub_ = nh_.subscribe(
        "/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info", 1,
        &DepthTrafficLightDetectorNode::DepthInfoCallback, this);
    rgb_left_info_sub_ = nh_.subscribe(
        "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/camera_info", 1,
        &DepthTrafficLightDetectorNode::RgbLeftInfoCallback, this);
    rgb_right_info_sub_ = nh_.subscribe(
        "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info", 1,
        &DepthTrafficLightDetectorNode::RgbRightInfoCallback, this);

    camera_info_depth_received_ = false;
    camera_info_left_received_ = false;
    camera_info_right_received_ = false;
    warned_camera_matrices_ = false;

    ROS_INFO("DepthTrafficLightDetectorNode initialized.");
  }

  void Spin() {
    ros::spin();
  }

 private:
  typedef ApproximateTime<Image, Image, Image> SyncPolicy;

  // Camera matrices
  Eigen::Matrix3f camera_matrix_depth_;
  Eigen::Matrix3f camera_matrix_left_;
  Eigen::Matrix3f camera_matrix_right_;

  bool camera_info_depth_received_;
  bool camera_info_left_received_;
  bool camera_info_right_received_;
  bool warned_camera_matrices_;

  ros::NodeHandle nh_;
  Subscriber<Image> depth_sub_;
  Subscriber<Image> rgb_left_sub_;
  Subscriber<Image> rgb_right_sub_;
  Synchronizer<SyncPolicy> sync_;

  ros::Subscriber depth_info_sub_;
  ros::Subscriber rgb_left_info_sub_;
  ros::Subscriber rgb_right_info_sub_;
  ros::Publisher vis_pub_;
  ros::Publisher center_pub_;
  ros::Publisher rgb_vis_pub_;

  // CameraInfo callbacks
  void DepthInfoCallback(const CameraInfo::ConstPtr& msg) {
    for (int i = 0; i < 9; ++i) camera_matrix_depth_(i/3, i%3) = static_cast<float>(msg->K[i]);
    camera_info_depth_received_ = true;
    ROS_INFO_THROTTLE(60, "Received depth camera_info.");
    CheckCameraMatrixConsistency();
  }
  void RgbLeftInfoCallback(const CameraInfo::ConstPtr& msg) {
    for (int i = 0; i < 9; ++i) camera_matrix_left_(i/3, i%3) = static_cast<float>(msg->K[i]);
    camera_info_left_received_ = true;
    ROS_INFO_THROTTLE(60, "Received left RGB camera_info.");
    CheckCameraMatrixConsistency();
  }
  void RgbRightInfoCallback(const CameraInfo::ConstPtr& msg) {
    for (int i = 0; i < 9; ++i) camera_matrix_right_(i/3, i%3) = static_cast<float>(msg->K[i]);
    camera_info_right_received_ = true;
    ROS_INFO_THROTTLE(60, "Received right RGB camera_info.");
    CheckCameraMatrixConsistency();
  }
  void CheckCameraMatrixConsistency() {
    if (camera_info_left_received_ && camera_info_right_received_ && camera_info_depth_received_ && !warned_camera_matrices_) {
      if (!camera_matrix_left_.isApprox(camera_matrix_right_) || !camera_matrix_left_.isApprox(camera_matrix_depth_)) {
        ROS_WARN("CameraInfo matrices for left, right, and depth cameras are NOT identical! This may cause errors in stereo/center image computation.");
      }
      warned_camera_matrices_ = true;
    }
  }

  // Main image callback
  void ImageCallback(const Image::ConstPtr& depth_msg,
                     const Image::ConstPtr& left_msg,
                     const Image::ConstPtr& right_msg) {
    if (!(camera_info_left_received_ && camera_info_right_received_ && camera_info_depth_received_)) {
      ROS_WARN_THROTTLE(10, "Not all CameraInfo messages received. Skipping image processing.");
      return;
    }
    try {
      cv_bridge::CvImagePtr depth_ptr = cv_bridge::toCvCopy(depth_msg, depth_msg->encoding);
      cv_bridge::CvImagePtr left_ptr = cv_bridge::toCvCopy(left_msg, "bgr8");
      cv_bridge::CvImagePtr right_ptr = cv_bridge::toCvCopy(right_msg, "bgr8");

      cv::Mat depth_img = depth_ptr->image;
      cv::Mat rgb_left_img = left_ptr->image;
      cv::Mat rgb_right_img = right_ptr->image;

      cv::Mat vis_img = ProcessImages(depth_img, rgb_left_img, rgb_right_img);

      if (!vis_img.empty()) {
        // Publish original visualization with all debug info
        cv_bridge::CvImage out_msg;
        out_msg.header = left_msg->header;
        out_msg.encoding = "bgr8";
        out_msg.image = vis_img;
        vis_pub_.publish(out_msg.toImageMsg());
        
        ROS_INFO("Published vis_img, center_img, and rgb_vis_img.");
      }
    } catch (cv_bridge::Exception& e) {
      ROS_WARN("cv_bridge exception: %s", e.what());
    } catch (std::exception& e) {
      ROS_WARN("Exception in ImageCallback: %s", e.what());
    }
  }

  // Center image creation (port of create_center_image)
  cv::Mat CreateCenterImage(const cv::Mat& left_img, const cv::Mat& right_img, const cv::Mat& depth_img) {
    // Assumes all images are CV_8UC3 except depth_img (CV_32F or CV_16U)
    const float baseline = 400.0f; // mm
    int height = left_img.rows, width = left_img.cols;
    cv::Mat center_img = cv::Mat::zeros(height, width, CV_8UC3);

    // Convert depth to float32 if needed
    cv::Mat depth;
    if (depth_img.type() == CV_16U)
      depth_img.convertTo(depth, CV_32F, 1.0 / 1000.0); // mm to meters
    else if (depth_img.type() == CV_32F)
      depth = depth_img;
    else
      depth_img.convertTo(depth, CV_32F);

    // Use left camera matrix for shift calculation
    float fx = camera_matrix_left_(0, 0);

    // Precompute shift for each pixel
    cv::Mat shift = (baseline / (depth + 1e-6f)) * fx / 2.0f; // shape: (H, W)

    // Remap left and right images using both map_x and map_y
    cv::Mat map_x_left(height, width, CV_32FC1);
    cv::Mat map_y_left(height, width, CV_32FC1);
    cv::Mat map_x_right(height, width, CV_32FC1);
    cv::Mat map_y_right(height, width, CV_32FC1);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        float s = shift.at<float>(y, x);
        map_x_left.at<float>(y, x) = x + s;
        map_y_left.at<float>(y, x) = y;
        map_x_right.at<float>(y, x) = x - s;
        map_y_right.at<float>(y, x) = y;
      }
    }
    cv::Mat left_sampled, right_sampled;
    cv::remap(left_img, left_sampled, map_x_left, map_y_left, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0,0,0));
    cv::remap(right_img, right_sampled, map_x_right, map_y_right, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0,0,0));

    // Validity masks
    cv::Mat left_valid = (map_x_left >= 0) & (map_x_left < width - 1);
    cv::Mat right_valid = (map_x_right >= 0) & (map_x_right < width - 1);

    // Combine
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        bool lv = left_valid.at<uchar>(y, x) > 0;
        bool rv = right_valid.at<uchar>(y, x) > 0;
        if (lv && rv) {
          for (int c = 0; c < 3; ++c)
            center_img.at<cv::Vec3b>(y, x)[c] = (left_sampled.at<cv::Vec3b>(y, x)[c] + right_sampled.at<cv::Vec3b>(y, x)[c]) / 2;
        } else if (lv) {
          center_img.at<cv::Vec3b>(y, x) = left_sampled.at<cv::Vec3b>(y, x);
        } else if (rv) {
          center_img.at<cv::Vec3b>(y, x) = right_sampled.at<cv::Vec3b>(y, x);
        }
      }
    }
    // Sharpening kernel
    cv::Mat kernel = (cv::Mat_<float>(3,3) << 0, -1, 0, -1, 5, -1, 0, -1, 0);
    cv::filter2D(center_img, center_img, -1, kernel);
    return center_img;
  }

  // Group corners into candidates (port of group_corners_into_candidates)
  std::vector<std::vector<cv::Point>> GroupCornersIntoCandidates(const std::vector<cv::Point>& corners, int cropped_img_height) {
    std::vector<cv::Point> corners_filtered;
    std::vector<cv::Point> points2delete;
    // Remove near-duplicates
    for (size_t i = 0; i < corners.size(); ++i) {
      if (std::find(points2delete.begin(), points2delete.end(), corners[i]) != points2delete.end()) continue;
      for (size_t j = i+1; j < corners.size(); ++j) {
        if (std::abs(corners[j].y - corners[i].y) < 2 && std::abs(corners[j].x - corners[i].x) < 2)
          points2delete.push_back(corners[j]);
        else if (corners[j].y - corners[i].y > 2)
          break;
      }
    }
    for (const auto& pt : corners)
      if (std::find(points2delete.begin(), points2delete.end(), pt) == points2delete.end())
        corners_filtered.push_back(pt);

    // Parameters
    int min_height_pix = 10, max_height_pix = 50;
    int min_width_pix = 4, max_width_pix = 20;
    float min_aspect_ratio = 2.8, max_aspect_ratio = 4.5;
    int tol = 4;
    std::vector<std::vector<cv::Point>> traffic_light_candidates;

    for (size_t i = 0; i < corners_filtered.size(); ++i) {
      int y1 = corners_filtered[i].y, x1 = corners_filtered[i].x;
      if (y1 > cropped_img_height - min_height_pix) break;
      std::vector<std::pair<cv::Point, size_t>> second_corner_candidates, third_corner_candidates;
      for (size_t j = i+1; j < corners_filtered.size(); ++j) {
        int y2 = corners_filtered[j].y, x2 = corners_filtered[j].x;
        if (y2 - y1 > tol) break;
        int width = x2 - x1;
        if (min_width_pix < width && width < max_width_pix)
          second_corner_candidates.emplace_back(corners_filtered[j], j);
      }
      if (second_corner_candidates.empty()) continue;
      for (size_t k = second_corner_candidates.back().second+1; k < corners_filtered.size(); ++k) {
        int y3 = corners_filtered[k].y, x3 = corners_filtered[k].x;
        int height = y3 - y1;
        if (height < min_height_pix || std::abs(x3 - x1) > tol) continue;
        if (height > max_height_pix) break;
        third_corner_candidates.emplace_back(corners_filtered[k], k);
      }
      if (third_corner_candidates.empty()) continue;
      for (const auto& [second_corner, id2] : second_corner_candidates) {
        int y2 = second_corner.y, x2 = second_corner.x;
        int width = x2 - x1;
        for (const auto& [third_corner, id3] : third_corner_candidates) {
          int y3 = third_corner.y, x3 = third_corner.x;
          int height = y3 - y1;
          if (height / float(width) > min_aspect_ratio && height / float(width) < max_aspect_ratio) {
            for (size_t l = id3+1; l < corners_filtered.size(); ++l) {
              int y4 = corners_filtered[l].y, x4 = corners_filtered[l].x;
              if (std::abs(x4 - (x3 + width)) > 2*tol || y2 + height - y4 > 2*tol) continue;
              if (y4 > y2 + height + 2*tol) break;
              traffic_light_candidates.push_back({corners_filtered[i], second_corner, third_corner, corners_filtered[l]});
            }
          }
        }
      }
    }
    return traffic_light_candidates;
  }

  // Enhanced color detection using HSV analysis
  TrafficLightState determineTrafficLightState(const cv::Mat& roi) {
    TrafficLightState current_state_;
    
    if (roi.empty()) {
      current_state_.state = 3;
      current_state_.confidence = 0.0;
      return current_state_;
    }
    
    cv::Mat hsv;
    cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);
    cv::Mat mask_red1, mask_red2, mask_red, mask_yellow, mask_green;
    
    // Red: Handle wrap-around hue
    cv::inRange(hsv, cv::Scalar(0, 120, 100), cv::Scalar(10, 255, 255), mask_red1);
    cv::inRange(hsv, cv::Scalar(170, 120, 100), cv::Scalar(180, 255, 255), mask_red2);
    cv::bitwise_or(mask_red1, mask_red2, mask_red);
    
    // Yellow: Around hue 30
    cv::inRange(hsv, cv::Scalar(20, 120, 120), cv::Scalar(35, 255, 255), mask_yellow);
    
    // Green: Around hue 60-90
    cv::inRange(hsv, cv::Scalar(45, 120, 120), cv::Scalar(85, 255, 255), mask_green);
    
    int total = roi.rows * roi.cols;
    if (total <= 0) {
      current_state_.state = 3;
      current_state_.confidence = 0.0;
      return current_state_;
    }
    
    double r = (double)cv::countNonZero(mask_red) / total;
    double y = (double)cv::countNonZero(mask_yellow) / total;
    double g = (double)cv::countNonZero(mask_green) / total;
    double min_thr = 0.005;
    
    if (r > min_thr && r > y && r > g) {
      current_state_.state = 0;
      current_state_.confidence = std::min(0.9, r * 20);
    } else if (y > min_thr && y > r && y > g) {
      current_state_.state = 1;
      current_state_.confidence = std::min(0.9, y * 20);
    } else if (g > min_thr && g > r && g > y) {
      current_state_.state = 2;
      current_state_.confidence = std::min(0.9, g * 20);
    } else {
      current_state_.state = 3;
      current_state_.confidence = 0.0;
    }
    
    return current_state_;
  }

  // Simple color checker (kept for reference - replaced by determineTrafficLightState)
  char LightChecker(const cv::Mat& vis_img, const cv::Point& box_center, int box_height) {
    cv::Vec3b red(58, 57, 255), yellow(74, 255, 255), green(114, 255, 100);
    int tol = 30;
    int center_x = box_center.x, center_y = box_center.y + 2;
    int height_increments = box_height / 3;
    if (center_y - height_increments >= 0 && center_x >= 0 && center_x < vis_img.cols) {
      cv::Vec3b pix = vis_img.at<cv::Vec3b>(center_y - height_increments, center_x);
      if (cv::norm(pix - red) < tol) return 'r';
    }
    if (center_y + height_increments < vis_img.rows && center_x >= 0 && center_x < vis_img.cols) {
      cv::Vec3b pix = vis_img.at<cv::Vec3b>(center_y + height_increments, center_x);
      if (cv::norm(pix - green) < tol) return 'g';
    }
    if (center_y >= 0 && center_y < vis_img.rows && center_x >= 0 && center_x < vis_img.cols) {
      cv::Vec3b pix = vis_img.at<cv::Vec3b>(center_y, center_x);
      if (cv::norm(pix - yellow) < tol) return 'y';
    }
    return 'n';
  }

  // Main processing logic (port of process_images)
  cv::Mat ProcessImages(const cv::Mat& depth_img, const cv::Mat& rgb_left_img, const cv::Mat& rgb_right_img) {
    try {
      // Parameters
      float min_corner_quality = 0.0001f;
      float min_distance = 1.5f, max_distance = 150.0f;
      float min_traffic_light_height = 1.5f, max_traffic_light_height = 2.0f;
      float min_traffic_light_width = 0.35f, max_traffic_light_width = 0.65f;
      float top_percent = 0.45f, side_percent = 0.3f;

      // Convert depth to meters
      cv::Mat depth_meters;
      if (depth_img.type() == CV_16U)
        depth_img.convertTo(depth_meters, CV_32F, 1.0 / 1000.0);
      else if (depth_img.type() == CV_32F)
        depth_meters = depth_img;
      else
        depth_img.convertTo(depth_meters, CV_32F);

      int height = depth_img.rows, width = depth_img.cols;
      int upper_percent = int(height * top_percent);
      int left_percent = int(width * side_percent);
      int right_percent = int(width * (1 - side_percent));

      cv::Mat depth_meters_cropped = depth_meters(cv::Range(0, upper_percent), cv::Range(left_percent, right_percent));
      cv::Mat valid_depth_mask = (depth_meters_cropped > min_distance) & (depth_meters_cropped < max_distance);
      if (cv::countNonZero(valid_depth_mask) == 0) {
        ROS_INFO("No valid depth pixels found in the specified range");
        return cv::Mat();
      }

      cv::Mat center_img = CreateCenterImage(rgb_left_img, rgb_right_img, depth_img);

      // Normalize depth for Harris
      cv::Mat depth_normalized;
      cv::normalize(depth_meters_cropped, depth_normalized, 0, 255, cv::NORM_MINMAX, CV_8U);

      // Harris corner detection
      cv::Mat corners;
      cv::cornerHarris(depth_normalized, corners, 3, 3, 0.04);
      double max_corners;
      cv::minMaxLoc(corners, nullptr, &max_corners);
      cv::Mat corner_mask = (corners > min_corner_quality * max_corners) & valid_depth_mask;

      // Get corner coordinates
      std::vector<cv::Point> corner_coords;
      for (int y = 0; y < corner_mask.rows; ++y)
        for (int x = 0; x < corner_mask.cols; ++x)
          if (corner_mask.at<uchar>(y, x))
            corner_coords.emplace_back(x, y);

      if (corner_coords.empty()) return center_img;

      // Group corners into candidates
      auto candidates = GroupCornersIntoCandidates(corner_coords, depth_normalized.rows);
      ROS_INFO("Traffic light candidates: %zu", candidates.size());

      std::vector<std::map<std::string, cv::Point>> valid_candidates;
      for (const auto& candidate : candidates) {
        std::vector<int> ys, xs;
        for (const auto& pt : candidate) { ys.push_back(pt.y); xs.push_back(pt.x); }
        int min_y = *std::min_element(ys.begin(), ys.end());
        int max_y = *std::max_element(ys.begin(), ys.end());
        int min_x = *std::min_element(xs.begin(), xs.end());
        int max_x = *std::max_element(xs.begin(), xs.end());
        int center_y = (min_y + max_y) / 2;
        int center_x = (min_x + max_x) / 2;
        float center_depth = depth_meters_cropped.at<float>(center_y, center_x);
        if (center_depth <= 0) continue;

        // Count how many pixels in the bounding box deviate more than 0.35m from center_depth
        int bbox_min_y = min_y + 1;
        int bbox_max_y = max_y;
        int bbox_min_x = min_x + 1;
        int bbox_max_x = max_x;
        if (bbox_min_y < bbox_max_y && bbox_min_x < bbox_max_x &&
            bbox_max_y <= depth_meters_cropped.rows && bbox_max_x <= depth_meters_cropped.cols) {
          cv::Mat bbox_region = depth_meters_cropped(cv::Range(bbox_min_y, bbox_max_y), cv::Range(bbox_min_x, bbox_max_x));
          cv::Mat diff;
          cv::absdiff(bbox_region, center_depth, diff);
          int num_deviating_pixels = cv::countNonZero(diff > 0.35f);
          int total_pixels = bbox_region.rows * bbox_region.cols;
          if (total_pixels > 0 && num_deviating_pixels > 0.1 * total_pixels) {
            continue;
          }
        }

        int height_pixels = max_y - min_y;
        int width_pixels = max_x - min_x;
        float fy = camera_matrix_left_(1, 1), fx = camera_matrix_left_(0, 0);
        float height_meters = (height_pixels * center_depth) / fy;
        float width_meters = (width_pixels * center_depth) / fx;
        
        // Enhanced color check using HSV analysis (commented out for now)
        // cv::Rect roi_rect(left_percent + min_x, min_y, max_x - min_x, max_y - min_y);
        // if (roi_rect.x >= 0 && roi_rect.y >= 0 && 
        //     roi_rect.x + roi_rect.width <= center_img.cols && 
        //     roi_rect.y + roi_rect.height <= center_img.rows) {
        //   cv::Mat roi = center_img(roi_rect);
        //   TrafficLightState state = determineTrafficLightState(roi);
        //   if (state.state == 3 || state.confidence < 0.3) continue; // Filter out unknown/low confidence
        // }
        
        // Simple color check (original method)
        // char color = LightChecker(center_img, cv::Point(left_percent + center_x, center_y), height_pixels);
        // if (color == 'n') continue;
        
        // Dimension check
        if (min_traffic_light_height <= height_meters && height_meters <= max_traffic_light_height &&
            min_traffic_light_width <= width_meters && width_meters <= max_traffic_light_width) {
          std::map<std::string, cv::Point> cand;
          cand["min"] = cv::Point(left_percent + min_x, min_y);
          cand["max"] = cv::Point(left_percent + max_x, max_y);
          cand["center"] = cv::Point(left_percent + center_x, center_y);
          valid_candidates.push_back(cand);
        }
      }
      ROS_INFO("Valid traffic lights: %zu", valid_candidates.size());

      // Remove duplicates
      std::vector<std::map<std::string, cv::Point>> approved_candidates;
      for (size_t i = 0; i < valid_candidates.size(); ++i) {
        bool skip = false;
        auto& cand = valid_candidates[i];
        int min_x = cand["min"].x, min_y = cand["min"].y, max_x = cand["max"].x, max_y = cand["max"].y;
        cv::Point center = cand["center"];
        for (size_t j = i+1; j < valid_candidates.size(); ++j) {
          auto& riv = valid_candidates[j];
          int min_x_riv = riv["min"].x, min_y_riv = riv["min"].y, max_x_riv = riv["max"].x, max_y_riv = riv["max"].y;
          cv::Point center_riv = riv["center"];
          if (min_x_riv == min_x && max_x_riv == max_x && max_y_riv == max_y) {
            skip = true; break;
          }
          if (std::abs(center.x - center_riv.x) < 3 && std::abs(center.y - center_riv.y) < 3) {
            skip = true; break;
          }
        }
        if (!skip) approved_candidates.push_back(cand);
      }

      ROS_INFO("Approved traffic lights: %zu", approved_candidates.size());

      // Publish the center image separately
      cv_bridge::CvImage center_msg;
      center_msg.header.stamp = ros::Time::now();
      center_msg.encoding = "bgr8";
      center_msg.image = center_img;
      center_pub_.publish(center_msg.toImageMsg());

      // Create clean RGB visualization image - use left RGB image as base
      cv::Mat rgb_vis_img = rgb_left_img.clone();
      for (const auto& cand : approved_candidates) {
        // Expand bounding box as in traffic_light_detector.cpp
        int min_x = cand.at("min").x;
        int min_y = cand.at("min").y;
        int max_x = cand.at("max").x;
        int max_y = cand.at("max").y;
        int width = max_x - min_x;
        int height = max_y - min_y;
        int extra_width = static_cast<int>(0.5 * width);
        int extra_height = static_cast<int>(0.1 * height);
        int new_x = std::max(0, min_x - extra_width / 2);
        int new_y = std::max(0, min_y - extra_height / 2);
        int new_width = std::min(width + extra_width, rgb_vis_img.cols - new_x);
        int new_height = std::min(height + extra_height, rgb_vis_img.rows - new_y);
        cv::Rect expanded_box(new_x, new_y, new_width, new_height);
        // Run determineTrafficLightState on the expanded ROI
        cv::Mat roi = rgb_vis_img(expanded_box);
        TrafficLightState state = determineTrafficLightState(roi);
        // Compute distance to traffic light (center of box)
        float traffic_light_distance = std::numeric_limits<float>::max();
        int cx = new_x + new_width / 2;
        int cy = new_y + new_height / 2;
        if (cx >= 0 && cy >= 0 && cx < depth_img.cols && cy < depth_img.rows) {
          float d = depth_img.type() == CV_16U ? depth_img.at<uint16_t>(cy, cx) / 1000.0f : depth_img.at<float>(cy, cx);
          if (!std::isnan(d) && d > 0.1 && d < 50.0) traffic_light_distance = d;
        }
        // Draw expanded bounding box
        cv::Scalar color_viz;
        std::string state_text;
        switch(state.state) {
          case 0: color_viz = cv::Scalar(0,0,255); state_text = "RED"; break;
          case 1: color_viz = cv::Scalar(0,255,255); state_text = "YELLOW"; break;
          case 2: color_viz = cv::Scalar(0,255,0); state_text = "GREEN"; break;
          default: color_viz = cv::Scalar(128,128,128); state_text = "UNKNOWN"; break;
        }
        cv::rectangle(rgb_vis_img, expanded_box, color_viz, 2);
        // Add label with state and confidence
        std::string label = state_text + " (" + std::to_string(int(state.confidence*100)) + "%";
        if (traffic_light_distance < std::numeric_limits<float>::max()) {
          char buf[32];
          snprintf(buf, sizeof(buf), ", %.2fm)", traffic_light_distance);
          label += buf;
        } else {
          label += ", No depth)";
        }
        int baseLine = 0;
        cv::Size textSize = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 2, &baseLine);
        cv::Point textOrg(new_x, std::max(0, new_y - 5));
        cv::putText(rgb_vis_img, label, textOrg, cv::FONT_HERSHEY_SIMPLEX, 0.5, color_viz, 2);
      }
      // Publish the annotated RGB visualization
      cv_bridge::CvImage rgb_vis_msg;
      rgb_vis_msg.header.stamp = ros::Time::now();
      rgb_vis_msg.encoding = "bgr8";
      rgb_vis_msg.image = rgb_vis_img;
      rgb_vis_pub_.publish(rgb_vis_msg.toImageMsg());

      // Create original visualization image with all debug info (center_img with corners and boxes)
      cv::Mat vis_img = center_img.clone();
      
      // Draw results on center_img 
      for (const auto& cand : approved_candidates) {
        cv::rectangle(vis_img, cand.at("min"), cand.at("max"), cv::Scalar(0,255,255), 2);
        cv::circle(vis_img, cand.at("center"), 5, cv::Scalar(255,0,0), -1);
      }
      
      // Draw all corners on center_img for debug
      for (const auto& pt : corner_coords) {
        int x_full = pt.x + left_percent;
        if (x_full >= 0 && x_full < vis_img.cols && pt.y >= 0 && pt.y < vis_img.rows)
          vis_img.at<cv::Vec3b>(pt.y, x_full) = cv::Vec3b(0,255,0);
      }
      return vis_img;
    } catch (std::exception& e) {
      ROS_WARN("Error in ProcessImages: %s", e.what());
      return cv::Mat();
    }
  }
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "depth_traffic_light_detector");
  DepthTrafficLightDetectorNode node;
  node.Spin();
  return 0;
}