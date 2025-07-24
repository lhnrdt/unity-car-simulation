// depth_traffic_light_node.cpp
// Fully ported from depth_traffic_light_detector.py

//bboxes at lines 560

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
#include <unordered_set>

using sensor_msgs::Image;
using sensor_msgs::CameraInfo;
using message_filters::Subscriber;
using message_filters::Synchronizer;
using message_filters::sync_policies::ApproximateTime;

class DepthTrafficLightDetectorNode {
 public:
  DepthTrafficLightDetectorNode()
      : nh_(),
        depth_sub_(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1),
        rgb_left_sub_(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1),
        rgb_right_sub_(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw", 1),
        sync_(SyncPolicy(10), depth_sub_, rgb_left_sub_, rgb_right_sub_),
        vis_pub_(nh_.advertise<Image>("/traffic_light_detector/vis_img", 1)) {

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

    current_state_.state = 3;
    current_state_.confidence = 0.0;

    ROS_INFO("DepthTrafficLightDetectorNode initialized.");
  }

  void Spin() {
    ros::spin();
  }

 private:
  typedef ApproximateTime<Image, Image, Image> SyncPolicy;

  // Add traffic light state struct and member
  struct TrafficLightState {
    int state;
    float confidence;
  };

  struct TrafficLightCandidate {
    cv::Point min;
    cv::Point max;
    cv::Point center;
    TrafficLightState state;
  };
  TrafficLightState current_state_;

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
        cv_bridge::CvImage out_msg;
        out_msg.header = left_msg->header;
        out_msg.encoding = "bgr8";
        out_msg.image = vis_img;
        vis_pub_.publish(out_msg.toImageMsg());
        ROS_INFO("Published vis_img.");
      }
    } catch (cv_bridge::Exception& e) {
      ROS_WARN("cv_bridge exception: %s", e.what());
    } catch (std::exception& e) {
      ROS_WARN("Exception in ImageCallback: %s", e.what());
    }
  }



  // Center image creation (port of create_center_image)
  cv::Mat CreateCenterImage(const cv::Mat& left_img_in, const cv::Mat& right_img_in, const cv::Mat& depth_img) {
    // Ensure input images are 3-channel color
    cv::Mat left_img, right_img;
    if (left_img_in.channels() == 1)
      cv::cvtColor(left_img_in, left_img, cv::COLOR_GRAY2BGR);
    else
      left_img = left_img_in;
    if (right_img_in.channels() == 1)
      cv::cvtColor(right_img_in, right_img, cv::COLOR_GRAY2BGR);
    else
      right_img = right_img_in;

    // Use baseline in meters to match depth units
    const float baseline = 0.4f; // meters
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

    // Debug: Print input image types and sizes
    ROS_INFO("left_img: %d x %d, channels: %d", left_img.cols, left_img.rows, left_img.channels());
    ROS_INFO("right_img: %d x %d, channels: %d", right_img.cols, right_img.rows, right_img.channels());
    ROS_INFO("depth: %d x %d, type: %d", depth.cols, depth.rows, depth.type());

    // Clamp depth to avoid huge shifts (set all values <0.1m to 0.1m)
    cv::Mat depth_clamped = depth.clone();
    for (int y = 0; y < depth_clamped.rows; ++y) {
      for (int x = 0; x < depth_clamped.cols; ++x) {
        float& d = depth_clamped.at<float>(y, x);
        if (d < 0.1f)
          d = 0.1f;
      }
    }

    double min_depth, max_depth;
    cv::minMaxLoc(depth_clamped, &min_depth, &max_depth);
    ROS_INFO("depth_clamped min: %f, max: %f", min_depth, max_depth);

    float fx = camera_matrix_left_(0, 0);

    // Precompute shift for each pixel
    cv::Mat shift = (baseline / (depth_clamped + 1e-6f)) * fx / 2.0f; // shape: (H, W)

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
    // Clamp mapping coordinates to image bounds
    cv::min(map_x_left, float(width-1), map_x_left);
    cv::max(map_x_left, 0.0f, map_x_left);
    cv::min(map_x_right, float(width-1), map_x_right);
    cv::max(map_x_right, 0.0f, map_x_right);
    // Save shift map for debugging
    // cv::Mat shift_vis;
    // cv::normalize(shift, shift_vis, 0, 255, cv::NORM_MINMAX, CV_8U);
    // cv::imwrite("/tmp/shift_map.png", shift_vis);

    cv::Mat left_sampled, right_sampled;
    cv::remap(left_img, left_sampled, map_x_left, map_y_left, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0,0,0));
    cv::remap(right_img, right_sampled, map_x_right, map_y_right, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0,0,0));

    // Validity masks (CV_8U)
    cv::Mat left_valid = (map_x_left >= 0) & (map_x_left < width - 1);
    left_valid.convertTo(left_valid, CV_8U);
    cv::Mat right_valid = (map_x_right >= 0) & (map_x_right < width - 1);
    right_valid.convertTo(right_valid, CV_8U);

    // Combine using masks
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        // If original depth is zero, set output pixel to black
        if (depth.at<float>(y, x) == 0.0f) {
          center_img.at<cv::Vec3b>(y, x) = cv::Vec3b(0, 0, 0);
          continue;
        }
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
        // else: leave as black
      }
    }
    // Sharpening kernel
    cv::Mat kernel = (cv::Mat_<float>(3,3) << 0, -1, 0, -1, 5, -1, 0, -1, 0);
    cv::filter2D(center_img, center_img, -1, kernel);
    return center_img;
  }

  // Group corners into candidates (port of group_corners_into_candidates)
  std::vector<std::vector<cv::Point>> GroupCornersIntoCandidates(const std::vector<cv::Point>& corners, const cv::Mat& corner_mask) {

    int min_height_pix = 5, max_height_pix = 50;
    int min_width_pix = 3, max_width_pix = 15;
    float min_aspect_ratio = 2.9, max_aspect_ratio = 3.6;
    std::vector<std::vector<cv::Point>> traffic_light_candidates;

    for (size_t i = corners.size() - 1; i >= 0; --i) {
      cv::Point fourth_corner = corners[i];
      int y4 = corners[i].y, x4 = corners[i].x;
      if (y4 < min_height_pix) break;
      std::vector<std::pair<cv::Point, int>> third_corner_candidates, second_corner_candidates;

      for (size_t width = min_width_pix; width <= max_width_pix; ++width) {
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
        if (x2 != x4 || height > max_height_pix) break;
        if (height >= min_height_pix)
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
          if (height / float(width) >= min_aspect_ratio && height / float(width) <= max_aspect_ratio) {
            cv::Point first_corner(x3, y2);
            bool first_corner_exists = (std::find(corners.begin(), corners.begin() + i + 1, first_corner) != corners.begin() + i + 1);
            if (first_corner_exists) traffic_light_candidates.push_back({first_corner, second_corner, third_corner, fourth_corner});
          }
        }
      }
    }
    return traffic_light_candidates;
  }

  TrafficLightState determineTrafficLightState(const cv::Mat& roi)
  {
    TrafficLightState state;
    if (roi.empty()) {
        state.state = 3;
        state.confidence = 0.0;
        return state;
    }

    // --- Parameters: adjust as needed for your traffic light layout ---
    int h = roi.rows, w = roi.cols;
    int radius = std::min(w / 3, 1); // Example: 1/6th of min dimension

    // Assume vertical light: red at top, yellow middle, green bottom
    cv::Point center_red(w/2, h/6);
    cv::Point center_yellow(w/2, h/2);
    cv::Point center_green(w/2, 5*h/6);

    // --- Create circular masks for each color ---
    cv::Mat mask_circle_red = cv::Mat::zeros(h, w, CV_8U);
    cv::Mat mask_circle_yellow = cv::Mat::zeros(h, w, CV_8U);
    cv::Mat mask_circle_green = cv::Mat::zeros(h, w, CV_8U);
    cv::circle(mask_circle_red, center_red, radius, 255, -1);
    cv::circle(mask_circle_yellow, center_yellow, radius, 255, -1);
    cv::circle(mask_circle_green, center_green, radius, 255, -1);

    // --- HSV thresholding as before ---
    cv::Mat hsv;
    cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask_red1, mask_red2, mask_red, mask_yellow, mask_green;
    cv::inRange(hsv, cv::Scalar(0, 120, 100), cv::Scalar(10, 255, 255), mask_red1);
    cv::inRange(hsv, cv::Scalar(170, 120, 100), cv::Scalar(180, 255, 255), mask_red2);
    cv::bitwise_or(mask_red1, mask_red2, mask_red);
    cv::inRange(hsv, cv::Scalar(20, 120, 120), cv::Scalar(35, 255, 255), mask_yellow);
    cv::inRange(hsv, cv::Scalar(45, 120, 120), cv::Scalar(85, 255, 255), mask_green);

    // --- Only count pixels inside the respective circles ---
    int red_area = cv::countNonZero(mask_circle_red);
    int yellow_area = cv::countNonZero(mask_circle_yellow);
    int green_area = cv::countNonZero(mask_circle_green);

    double r = red_area > 0 ? (double)cv::countNonZero(mask_red & mask_circle_red) / red_area : 0.0;
    double y = yellow_area > 0 ? (double)cv::countNonZero(mask_yellow & mask_circle_yellow) / yellow_area : 0.0;
    double g = green_area > 0 ? (double)cv::countNonZero(mask_green & mask_circle_green) / green_area : 0.0;

    double min_thr = 0.3;

    if (r > min_thr && r > y && r > g) {
        state.state = 0;
        state.confidence = std::min(0.9, r * 20);
    } else if (y > min_thr && y > r && y > g) {
        state.state = 1;
        state.confidence = std::min(0.9, y * 20);
    } else if (g > min_thr && g > r && g > y) {
        state.state = 2;
        state.confidence = std::min(0.9, g * 20);
    } else {
        state.state = 3;
        state.confidence = 0.0;
    }

    if (state.state == 3) return state;

    ROS_INFO("r: %.4f, y: %.4f, g: %.4f", r, y, g);

    // Optional: Save masks for debugging
    // cv::imwrite("mask_circle_red.png", mask_circle_red);
    // cv::imwrite("mask_circle_yellow.png", mask_circle_yellow);
    // cv::imwrite("mask_circle_green.png", mask_circle_green);
    // cv::imwrite("full_box.png", roi);

    return state;
  }

  // Main processing logic (port of process_images)
  cv::Mat ProcessImages(const cv::Mat& depth_img, const cv::Mat& rgb_left_img, const cv::Mat& rgb_right_img) {
    try {
      // Parameters
      float min_corner_quality = 0.00005f;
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
      cv::Mat vis_img = center_img.clone();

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
      for (int x = 0; x < corner_mask.cols; ++x)
        for (int y = 0; y < corner_mask.rows; ++y){
          if (corner_mask.at<uchar>(y, x))
            corner_coords.emplace_back(x, y);
        }
      if (corner_coords.empty()) return vis_img;

      // Group corners into candidates
      auto candidates = GroupCornersIntoCandidates(corner_coords, corner_mask);
      ROS_INFO("Traffic light candidates: %zu", candidates.size());

      std::vector<TrafficLightCandidate> valid_candidates;
      for (const auto& candidate : candidates) {
        std::vector<int> ys, xs;
        for (const auto& pt : candidate) { ys.push_back(pt.y); xs.push_back(pt.x); }
        int min_y = candidate[0].y;
        int max_y = candidate[2].y + 1;
        int min_x = candidate[2].x;
        int max_x = candidate[3].x + 1;
        int center_y = (min_y + max_y) / 2;
        int center_x = (min_x + max_x) / 2;
        float center_depth = depth_meters_cropped.at<float>(center_y, center_x);
        if (center_depth <= 0) continue;

        int bbox_min_y = min_y;
        int bbox_max_y = max_y;
        int bbox_min_x = min_x;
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
        if (min_traffic_light_height <= height_meters && height_meters <= max_traffic_light_height && min_traffic_light_width <= width_meters && width_meters <= max_traffic_light_width) {
          TrafficLightCandidate cand;
          cand.min = cv::Point(left_percent + min_x, min_y);
          cand.max = cv::Point(left_percent + max_x, max_y);
          cand.center = cv::Point(left_percent + center_x, center_y);
          cand.state = {3, 0.0f}; // Unknown by default
          valid_candidates.push_back(cand);
        }
      }
      ROS_INFO("Valid traffic lights: %zu", valid_candidates.size());

      // Remove duplicates using logic translated from Python
      typedef TrafficLightCandidate CandidateType;
      std::unordered_set<int> rejected_candidates;
      for (size_t i = 0; i < valid_candidates.size(); ++i) {
          if (rejected_candidates.count(i)) continue;
          int min_x = valid_candidates[i].min.x;
          int min_y = valid_candidates[i].min.y;
          int max_x = valid_candidates[i].max.x;
          int max_y = valid_candidates[i].max.y;
          for (size_t r = 0; r < valid_candidates.size() - i - 1; ++r) {
              size_t rival_idx = r + i + 1;
              if (rejected_candidates.count(rival_idx)) continue;
              int min_x_riv = valid_candidates[rival_idx].min.x;
              int min_y_riv = valid_candidates[rival_idx].min.y;
              int max_x_riv = valid_candidates[rival_idx].max.x;
              int max_y_riv = valid_candidates[rival_idx].max.y;
              if (min_x_riv == min_x && max_x_riv == max_x && max_y_riv == max_y) {
                  rejected_candidates.insert(rival_idx);
                  continue;
              }
              int c_x = valid_candidates[i].center.x;
              int c_y = valid_candidates[i].center.y;
              int c_x_riv = valid_candidates[rival_idx].center.x;
              int c_y_riv = valid_candidates[rival_idx].center.y;
              if (std::max(std::abs(c_x - c_x_riv), std::abs(c_y - c_y_riv)) < 5) {
                  if (min_y > min_y_riv) {
                      rejected_candidates.insert(rival_idx);
                      continue;
                  } else {
                      rejected_candidates.insert(i);
                      break;
                  }
              }
          }
      }
      std::vector<CandidateType> selected_candidates;
      for (size_t i = 0; i < valid_candidates.size(); ++i) {
          if (rejected_candidates.count(i) == 0) {
              selected_candidates.push_back(valid_candidates[i]);
          }
      }

      std::vector<CandidateType> approved_candidates;
      approved_candidates.reserve(valid_candidates.size());
      for (size_t i = 0; i < selected_candidates.size(); ++i) {
        auto& cand = selected_candidates[i];
        int min_x = cand.min.x;
        int min_y = cand.min.y;
        int max_x = cand.max.x;
        int max_y = cand.max.y;
        cv::Point center = cand.center;
        
        // Build ROI rect and clip it to image bounds
        cv::Rect roi_rect(min_x, min_y, max_x - min_x, max_y - min_y);
        roi_rect &= cv::Rect(0, 0, vis_img.cols, vis_img.rows);
        if (roi_rect.width <= 0 || roi_rect.height <= 0) continue;
        
        cv::Mat roi = vis_img(roi_rect);
        
        // Determine traffic light color for this candidate
        TrafficLightState state = determineTrafficLightState(roi);
        cand.state = state;
        
        // Skip if color is unknown
        if (state.state == 0 || state.state == 1 || state.state == 2){
            approved_candidates.push_back(cand);
            ROS_INFO("Color %d, Conf %f", state.state, state.confidence);
            float height = cand.max.y - cand.min.y;
            float width = cand.max.x - cand.min.x;
            float aspect_ratio = height / float(width);
            ROS_INFO("Aspect Ratio: %f", aspect_ratio);
        }
      }
    
      ROS_INFO("Approved traffic lights: %zu", approved_candidates.size());

      // Draw results
      for (const auto& cand : approved_candidates) {
        cv::rectangle(vis_img, cand.min, cand.max, cv::Scalar(0,255,255), 2);
        cv::circle(vis_img, cand.center, 5, cv::Scalar(255,0,0), -1);
      }
      // Draw all corners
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
