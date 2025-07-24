// unified_traffic_light_detector.cpp
#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <geometry_msgs/Point.h>
#include <opencv2/opencv.hpp>
#include <Eigen/Dense>
#include <limits>
#include <algorithm>
#include <vector>
#include <map>
#include <sstream>
#include "communication/TrafficLight.h"
#include "communication/TrafficLights.h"
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

class UnifiedTrafficLightDetector {
private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    // Subscribers
    image_transport::Subscriber rgb_sub_, semantic_sub_, depth_sub_, rgb_right_sub_;
    ros::Subscriber depth_info_sub_, rgb_left_info_sub_, rgb_right_info_sub_;
    // Publishers
    ros::Publisher state_pub_, detected_pub_, distance_pub_, new_traffic_light_pub_, image_pub_, traffic_lights_pub_, vis_pub_;
    // Parameters
    bool using_segmentation_image_;
    bool use_semantic_camera_;
    int pixel_threshold_;
    float area_change_threshold_;
    // State
    cv::Mat current_rgb_image_, current_semantic_image_, current_depth_image_, current_rgb_right_image_;
    bool rgb_received_ = false, semantic_received_ = false, depth_received_ = false, rgb_right_received_ = false;
    cv::Rect last_detected_region_;
    bool has_detected_region_ = false;
    int previous_detection_area_ = 0;
    bool new_traffic_light_detected_ = false;
    float last_traffic_light_distance_ = -1.0;
    struct TrafficLightState {
        int state; // 0=red, 1=yellow, 2=green, 3=unknown
        float confidence;
        geometry_msgs::Point position;
    } current_state_;
    // For depth mode
    Eigen::Matrix3f camera_matrix_depth_, camera_matrix_left_, camera_matrix_right_;
    bool camera_info_depth_received_ = false, camera_info_left_received_ = false, camera_info_right_received_ = false, warned_camera_matrices_ = false;
    // For depth mode synchronization
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image, sensor_msgs::Image> SyncPolicy;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> depth_sync_sub_;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> left_sync_sub_;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::Image>> right_sync_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

public:
    UnifiedTrafficLightDetector() : nh_("~"), it_(nh_) {
        nh_.param("using_segmentation_image", using_segmentation_image_, true);
        nh_.param("use_semantic_camera", use_semantic_camera_, true);
        nh_.param("pixel_threshold", pixel_threshold_, 10);
        nh_.param("area_change_threshold", area_change_threshold_, 0.5f);
        if (using_segmentation_image_) {
            semantic_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", 1, &UnifiedTrafficLightDetector::semanticCallback, this);
            rgb_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, &UnifiedTrafficLightDetector::rgbCallback, this);
            depth_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1, &UnifiedTrafficLightDetector::depthCallback, this);
        } else {
            rgb_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, &UnifiedTrafficLightDetector::rgbCallback, this);
            rgb_right_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw", 1, &UnifiedTrafficLightDetector::rgbRightCallback, this);
            depth_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1, &UnifiedTrafficLightDetector::depthCallback, this);
            depth_info_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info", 1, &UnifiedTrafficLightDetector::DepthInfoCallback, this);
            rgb_left_info_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/camera_info", 1, &UnifiedTrafficLightDetector::RgbLeftInfoCallback, this);
            rgb_right_info_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info", 1, &UnifiedTrafficLightDetector::RgbRightInfoCallback, this);
        }
        state_pub_ = nh_.advertise<std_msgs::String>("/perception/traffic_light/state", 1);
        detected_pub_ = nh_.advertise<std_msgs::Bool>("/perception/traffic_light/detected", 1);
        distance_pub_ = nh_.advertise<std_msgs::Float64>("/perception/traffic_light/distance", 1);
        new_traffic_light_pub_ = nh_.advertise<std_msgs::Bool>("/perception/traffic_light/newTrafficLight", 1);
        image_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/image", 1);
        traffic_lights_pub_ = nh_.advertise<communication::TrafficLights>("/perception/traffic_light", 1);
        vis_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/vis_img", 1);
        current_state_.state = 3;
        current_state_.confidence = 0.0;
        ROS_INFO("Unified Traffic Light Detector initialized. Segmentation mode: %s", using_segmentation_image_ ? "true" : "false");
        if (!using_segmentation_image_) {
            depth_sync_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1);
            left_sync_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1);
            right_sync_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, "/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw", 1);
            sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), *depth_sync_sub_, *left_sync_sub_, *right_sync_sub_);
            sync_->registerCallback(boost::bind(&UnifiedTrafficLightDetector::DepthSyncCallback, this, _1, _2, _3));
        }
    }

    // --- Segmentation mode callbacks ---
    void semanticCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            current_semantic_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
            semantic_received_ = true;
            if (rgb_received_) processSegmentationDetection();
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge semantic exception: %s", e.what());
        }
    }
    void rgbCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            current_rgb_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
            rgb_received_ = true;
            if (using_segmentation_image_ && semantic_received_) processSegmentationDetection();
            if (!using_segmentation_image_ && rgb_right_received_ && depth_received_) processDepthDetection();
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge rgb exception: %s", e.what());
        }
    }
    void rgbRightCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            current_rgb_right_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
            rgb_right_received_ = true;
            if (rgb_received_ && depth_received_) processDepthDetection();
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge rgb right exception: %s", e.what());
        }
    }
    void depthCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            current_depth_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_32FC1)->image;
            depth_received_ = true;
            if (using_segmentation_image_ && rgb_received_ && semantic_received_) processSegmentationDetection();
            if (!using_segmentation_image_ && rgb_received_ && rgb_right_received_) processDepthDetection();
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge depth exception: %s", e.what());
        }
    }
    // --- CameraInfo callbacks for depth mode ---
    void DepthInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
        for (int i = 0; i < 9; ++i) camera_matrix_depth_(i/3, i%3) = static_cast<float>(msg->K[i]);
        camera_info_depth_received_ = true;
        CheckCameraMatrixConsistency();
    }
    void RgbLeftInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
        for (int i = 0; i < 9; ++i) camera_matrix_left_(i/3, i%3) = static_cast<float>(msg->K[i]);
        camera_info_left_received_ = true;
        CheckCameraMatrixConsistency();
    }
    void RgbRightInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
        for (int i = 0; i < 9; ++i) camera_matrix_right_(i/3, i%3) = static_cast<float>(msg->K[i]);
        camera_info_right_received_ = true;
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

    // --- Shared color/state estimation ---
    TrafficLightState determineTrafficLightState(const cv::Mat& roi) {
        TrafficLightState state;
        state.state = 3;
        state.confidence = 0.0;
        if (roi.empty()) return state;
        cv::Mat hsv;
        cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);
        cv::Mat mask_red1, mask_red2, mask_red, mask_yellow, mask_green;
        cv::inRange(hsv, cv::Scalar(0, 120, 100), cv::Scalar(10, 255, 255), mask_red1);
        cv::inRange(hsv, cv::Scalar(170, 120, 100), cv::Scalar(180, 255, 255), mask_red2);
        cv::bitwise_or(mask_red1, mask_red2, mask_red);
        cv::inRange(hsv, cv::Scalar(20, 120, 120), cv::Scalar(35, 255, 255), mask_yellow);
        cv::inRange(hsv, cv::Scalar(45, 120, 120), cv::Scalar(85, 255, 255), mask_green);
        int total = roi.rows * roi.cols;
        if (total <= 0) return state;
        double r = (double)cv::countNonZero(mask_red) / total;
        double y = (double)cv::countNonZero(mask_yellow) / total;
        double g = (double)cv::countNonZero(mask_green) / total;
        double min_thr = 0.005;
        if (r > min_thr && r > y && r > g) {
            state.state = 0;
            state.confidence = std::min(0.9, r * 20);
        } else if (y > min_thr && y > r && y > g) {
            state.state = 1;
            state.confidence = std::min(0.9, y * 20);
        } else if (g > min_thr && g > r && g > y) {
            state.state = 2;
            state.confidence = std::min(0.9, g * 20);
        }
        return state;
    }

    // --- Segmentation-based detection ---
    void processSegmentationDetection() {
        std::vector<cv::Rect> traffic_light_regions;
        findAllTrafficLightRegions(current_semantic_image_, traffic_light_regions);
        if (traffic_light_regions.empty()) return;
        std::sort(traffic_light_regions.begin(), traffic_light_regions.end(), [](const cv::Rect& a, const cv::Rect& b) {
            return a.area() > b.area();
        });
        communication::TrafficLights lights_msg;
        bool published = false;
        for (const auto& semantic_region : traffic_light_regions) {
            float scale_x = static_cast<float>(current_rgb_image_.cols) / current_semantic_image_.cols;
            float scale_y = static_cast<float>(current_rgb_image_.rows) / current_semantic_image_.rows;
            cv::Rect search_region;
            search_region.x = static_cast<int>(semantic_region.x * scale_x);
            search_region.y = static_cast<int>(semantic_region.y * scale_y);
            search_region.width = static_cast<int>(semantic_region.width * scale_x);
            search_region.height = static_cast<int>(semantic_region.height * scale_y);
            if (search_region.width <= 0 || search_region.height <= 0) continue;
            int extra_width = static_cast<int>(0.5 * search_region.width);
            int extra_height = static_cast<int>(0.1 * search_region.height);
            search_region.width = std::min(search_region.width + extra_width, current_rgb_image_.cols - search_region.x);
            search_region.height = std::min(search_region.height + extra_height, current_rgb_image_.rows - search_region.y);
            search_region &= cv::Rect(0, 0, current_rgb_image_.cols, current_rgb_image_.rows);
            if (search_region.width <= 0 || search_region.height <= 0) continue;
            cv::Mat roi = current_rgb_image_(search_region);
            TrafficLightState state = determineTrafficLightState(roi);
            if (state.confidence < 0.35) continue;
            if (state.confidence < 0.5) continue;
            // Fill message for this light
            communication::TrafficLight tl_msg;
            tl_msg.detected = true;
            tl_msg.state = state.state;
            tl_msg.confidence = state.confidence;
            float traffic_light_distance = -1.0;
            if (depth_received_ && !current_depth_image_.empty()) {
                int cx = search_region.x + search_region.width / 2;
                int cy = search_region.y + search_region.height / 2;
                if (cx >= 0 && cy >= 0 && cx < current_depth_image_.cols && cy < current_depth_image_.rows) {
                    traffic_light_distance = current_depth_image_.at<float>(cy, cx) / 1000.0;
                    if (std::isnan(traffic_light_distance) || traffic_light_distance <= 0.1 || traffic_light_distance > 50.0) {
                        traffic_light_distance = -1.0;
                    }
                }
            }
            tl_msg.distance = traffic_light_distance;
            tl_msg.isNew = new_traffic_light_detected_;
            lights_msg.lights.push_back(tl_msg);
            // --- Publish only the first with confidence >= 0.5 ---
            std_msgs::String state_msg;
            switch (state.state) {
                case 0: state_msg.data = "RED"; break;
                case 1: state_msg.data = "YELLOW"; break;
                case 2: state_msg.data = "GREEN"; break;
                default: state_msg.data = "UNKNOWN"; break;
            }
            state_pub_.publish(state_msg);
            std_msgs::Bool detected_msg;
            detected_msg.data = true;
            detected_pub_.publish(detected_msg);
            int current_detection_area = search_region.width * search_region.height;
            new_traffic_light_detected_ = false;
            if (has_detected_region_ && previous_detection_area_ > 0) {
                float area_change_ratio = std::abs(current_detection_area - previous_detection_area_) / static_cast<float>(previous_detection_area_);
                if (area_change_ratio > area_change_threshold_) {
                    new_traffic_light_detected_ = true;
                }
            }
            last_detected_region_ = search_region;
            has_detected_region_ = true;
            previous_detection_area_ = current_detection_area;
            last_traffic_light_distance_ = traffic_light_distance;
            std_msgs::Float64 distance_msg;
            distance_msg.data = last_traffic_light_distance_;
            distance_pub_.publish(distance_msg);
            std_msgs::Bool new_traffic_light_msg;
            new_traffic_light_msg.data = new_traffic_light_detected_;
            new_traffic_light_pub_.publish(new_traffic_light_msg);
            publishAnnotatedImage(current_rgb_image_, search_region, state, traffic_light_distance);
            published = true;
            break;
        }
        static ros::Publisher lights_pub = nh_.advertise<communication::TrafficLights>("/perception/traffic_light", 1);
        lights_pub.publish(lights_msg);
        if (!published) {
            has_detected_region_ = false;
        }
    }
    void findAllTrafficLightRegions(const cv::Mat& semantic, std::vector<cv::Rect>& regions) {
        cv::Mat mask;
        cv::inRange(semantic, cv::Scalar(4, 235, 255), cv::Scalar(4, 235, 255), mask);
        if (cv::countNonZero(mask) < pixel_threshold_) return;
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto& c : contours) {
            cv::Rect r = cv::boundingRect(c);
            if (r.area() > pixel_threshold_) {
                regions.push_back(r);
            }
        }
    }
    void publishAnnotatedImage(const cv::Mat& image, const cv::Rect& region, const TrafficLightState& state, float distance) {
        try {
            cv::Mat annotated = image.clone();
            cv::rectangle(annotated, region, cv::Scalar(0, 255, 0), 2);
            std::string label;
            switch (state.state) {
                case 0: label = "RED"; break;
                case 1: label = "YELLOW"; break;
                case 2: label = "GREEN"; break;
                default: label = "UNKNOWN"; break;
            }
            label += " (" + std::to_string(int(state.confidence * 100)) + "%";
            if (distance > 0) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2) << distance;
                label += ", " + oss.str() + "m)";
            } else {
                label += ", No depth)";
            }
            cv::putText(annotated, label, {region.x, std::max(0, region.y - 10)}, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255,255,255), 2);
            cv_bridge::CvImage image_msg;
            image_msg.header.stamp = ros::Time::now();
            image_msg.header.frame_id = "camera_frame";
            image_msg.encoding = sensor_msgs::image_encodings::BGR8;
            image_msg.image = annotated;
            image_pub_.publish(image_msg.toImageMsg());
        } catch (cv_bridge::Exception& e) {
            ROS_WARN("Failed to publish annotated image: %s", e.what());
        }
    }

    // --- Depth-based detection ---
    // Main processing logic (1:1 copy from original depth_traffic_light_node)
    cv::Mat ProcessImages(const cv::Mat& depth_img, const cv::Mat& rgb_left_img, const cv::Mat& rgb_right_img) {
        try {
            communication::TrafficLights lights_msg;
            float min_corner_quality = 0.0001f;
            float min_distance = 1.5f, max_distance = 150.0f;
            float min_traffic_light_height = 1.5f, max_traffic_light_height = 2.0f;
            float min_traffic_light_width = 0.35f, max_traffic_light_width = 0.65f;
            float top_percent = 0.45f, side_percent = 0.3f;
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
            if (cv::countNonZero(valid_depth_mask) == 0) return cv::Mat();
            cv::Mat center_img = CreateCenterImage(rgb_left_img, rgb_right_img, depth_img);
            cv::Mat depth_normalized;
            cv::normalize(depth_meters_cropped, depth_normalized, 0, 255, cv::NORM_MINMAX, CV_8U);
            cv::Mat corners;
            cv::cornerHarris(depth_normalized, corners, 3, 3, 0.04);
            double max_corners;
            cv::minMaxLoc(corners, nullptr, &max_corners);
            cv::Mat corner_mask = (corners > min_corner_quality * max_corners) & valid_depth_mask;
            std::vector<cv::Point> corner_coords;
            for (int y = 0; y < corner_mask.rows; ++y)
                for (int x = 0; x < corner_mask.cols; ++x)
                    if (corner_mask.at<uchar>(y, x))
                        corner_coords.emplace_back(x, y);
            if (corner_coords.empty()) return center_img;
            auto candidates = GroupCornersIntoCandidates(corner_coords, depth_normalized.rows);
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
                int bbox_min_y = min_y + 1, bbox_max_y = max_y, bbox_min_x = min_x + 1, bbox_max_x = max_x;
                if (bbox_min_y < bbox_max_y && bbox_min_x < bbox_max_x && bbox_max_y <= depth_meters_cropped.rows && bbox_max_x <= depth_meters_cropped.cols) {
                    cv::Mat bbox_region = depth_meters_cropped(cv::Range(bbox_min_y, bbox_max_y), cv::Range(bbox_min_x, bbox_max_x));
                    cv::Mat diff;
                    cv::absdiff(bbox_region, center_depth, diff);
                    int num_deviating_pixels = cv::countNonZero(diff > 0.35f);
                    int total_pixels = bbox_region.rows * bbox_region.cols;
                    if (total_pixels > 0 && num_deviating_pixels > 0.1 * total_pixels) continue;
                }
                int height_pixels = max_y - min_y, width_pixels = max_x - min_x;
                float fy = camera_matrix_left_(1, 1), fx = camera_matrix_left_(0, 0);
                float height_meters = (height_pixels * center_depth) / fy;
                float width_meters = (width_pixels * center_depth) / fx;
                if (min_traffic_light_height <= height_meters && height_meters <= max_traffic_light_height && min_traffic_light_width <= width_meters && width_meters <= max_traffic_light_width) {
                    std::map<std::string, cv::Point> cand;
                    cand["min"] = cv::Point(left_percent + min_x, min_y);
                    cand["max"] = cv::Point(left_percent + max_x, max_y);
                    cand["center"] = cv::Point(left_percent + center_x, center_y);
                    valid_candidates.push_back(cand);
                }
            }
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
                    if (min_x_riv == min_x && max_x_riv == max_x && max_y_riv == max_y) { skip = true; break; }
                    if (std::abs(center.x - center_riv.x) < 3 && std::abs(center.y - center_riv.y) < 3) { skip = true; break; }
                }
                if (!skip) approved_candidates.push_back(cand);
            }
            cv::Mat vis_img = center_img.clone(), rgb_vis_img = rgb_left_img.clone();
            // Prepare depth debug image
            cv::Mat depth_debug;
            if (depth_img.type() == CV_16U) {
                double minVal, maxVal;
                cv::minMaxLoc(depth_img, &minVal, &maxVal);
                depth_img.convertTo(depth_debug, CV_8U, 255.0 / (maxVal > 0 ? maxVal : 1000.0));
            } else if (depth_img.type() == CV_32F) {
                double minVal, maxVal;
                cv::minMaxLoc(depth_img, &minVal, &maxVal);
                depth_img.convertTo(depth_debug, CV_8U, 255.0 / (maxVal > 0 ? maxVal : 100.0));
            } else {
                depth_img.convertTo(depth_debug, CV_8U);
            }
            cv::applyColorMap(depth_debug, depth_debug, cv::COLORMAP_JET);
            for (const auto& cand : approved_candidates) {
                int min_x = cand.at("min").x, min_y = cand.at("min").y, max_x = cand.at("max").x, max_y = cand.at("max").y;
                int width = max_x - min_x, height = max_y - min_y;
                int extra_width = static_cast<int>(0.5 * width), extra_height = static_cast<int>(0.1 * height);
                int new_x = std::max(0, min_x - extra_width / 2), new_y = std::max(0, min_y - extra_height / 2);
                int new_width = std::min(width + extra_width, rgb_vis_img.cols - new_x), new_height = std::min(height + extra_height, rgb_vis_img.rows - new_y);
                cv::Rect expanded_box(new_x, new_y, new_width, new_height);
                cv::Mat roi = rgb_vis_img(expanded_box);
                TrafficLightState state = determineTrafficLightState(roi);
                if (state.confidence < 0.5) continue;
                cv::rectangle(vis_img, expanded_box, cv::Scalar(0,255,255), 2);
                cv::circle(vis_img, cand.at("center"), 5, cv::Scalar(255,0,0), -1);
                cv::Scalar color_viz;
                std::string state_text;
                switch(state.state) {
                    case 0: color_viz = cv::Scalar(0,0,255); state_text = "RED"; break;
                    case 1: color_viz = cv::Scalar(0,255,255); state_text = "YELLOW"; break;
                    case 2: color_viz = cv::Scalar(0,255,0); state_text = "GREEN"; break;
                    default: color_viz = cv::Scalar(128,128,128); state_text = "UNKNOWN"; break;
                }
                cv::rectangle(rgb_vis_img, expanded_box, color_viz, 2);
                std::string label = state_text + " (" + std::to_string(int(state.confidence*100)) + "%";
                int baseLine = 0;
                cv::Size textSize = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 2, &baseLine);
                cv::Point textOrg(new_x, std::max(0, new_y - 5));
                cv::putText(rgb_vis_img, label, textOrg, cv::FONT_HERSHEY_SIMPLEX, 0.5, color_viz, 2);
                // Project center to depth image and draw
                int cx = new_x + new_width / 2;
                int cy = new_y + new_height / 2;
                if (cx >= 0 && cy >= 0 && cx < depth_debug.cols && cy < depth_debug.rows)
                    cv::circle(depth_debug, cv::Point(cx, cy), 6, color_viz, 2);
                // Fill message for this light
                communication::TrafficLight tl_msg;
                tl_msg.detected = true;
                tl_msg.state = state.state;
                tl_msg.confidence = state.confidence;
                float traffic_light_distance = -1.0;
                if (cx >= 0 && cy >= 0 && cx < depth_img.cols && cy < depth_img.rows) {
                    if (depth_img.type() == CV_16U)
                        traffic_light_distance = depth_img.at<uint16_t>(cy, cx) / 1000.0f;
                    else if (depth_img.type() == CV_32F)
                        traffic_light_distance = depth_img.at<float>(cy, cx);
                }
                tl_msg.distance = traffic_light_distance;
                tl_msg.isNew = false;
                lights_msg.lights.push_back(tl_msg);
            }
            for (const auto& pt : corner_coords) {
                int x_full = pt.x + left_percent;
                if (x_full >= 0 && x_full < vis_img.cols && pt.y >= 0 && pt.y < vis_img.rows)
                    vis_img.at<cv::Vec3b>(pt.y, x_full) = cv::Vec3b(0,255,0);
            }
            static ros::Publisher rgb_vis_pub = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/image", 1);
            cv_bridge::CvImage rgb_vis_msg;
            rgb_vis_msg.header.stamp = ros::Time::now();
            rgb_vis_msg.encoding = "bgr8";
            rgb_vis_msg.image = rgb_vis_img;
            rgb_vis_pub.publish(rgb_vis_msg.toImageMsg());
            // Publish depth debug image
            static ros::Publisher depth_debug_pub = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/depth_debug", 1);
            cv_bridge::CvImage depth_debug_msg;
            depth_debug_msg.header.stamp = ros::Time::now();
            depth_debug_msg.encoding = "bgr8";
            depth_debug_msg.image = depth_debug;
            depth_debug_pub.publish(depth_debug_msg.toImageMsg());
            // Always publish the message
            static ros::Publisher lights_pub = nh_.advertise<communication::TrafficLights>("/perception/traffic_light", 1);
            lights_pub.publish(lights_msg);
            return vis_img;
        } catch (std::exception& e) {
            return cv::Mat();
        }
    }

    void processDepthDetection() {
        if (!(camera_info_left_received_ && camera_info_right_received_ && camera_info_depth_received_)) return;
        if (!rgb_received_ || !rgb_right_received_ || !depth_received_) return;
        cv::Mat vis_img = ProcessImages(current_depth_image_, current_rgb_image_, current_rgb_right_image_);
        if (!vis_img.empty()) {
            cv_bridge::CvImage vis_msg;
            vis_msg.header.stamp = ros::Time::now();
            vis_msg.encoding = "bgr8";
            vis_msg.image = vis_img;
            vis_pub_.publish(vis_msg.toImageMsg());
        }
        // Publish standardized message
        // communication::TrafficLights lights_msg; // This line is now handled within ProcessImages
    }
    void DepthSyncCallback(const sensor_msgs::ImageConstPtr& depth_msg,
                          const sensor_msgs::ImageConstPtr& left_msg,
                          const sensor_msgs::ImageConstPtr& right_msg) {
        if (!(camera_info_left_received_ && camera_info_right_received_ && camera_info_depth_received_)) return;
        try {
            cv_bridge::CvImagePtr depth_ptr = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::TYPE_16UC1);
            cv_bridge::CvImagePtr left_ptr = cv_bridge::toCvCopy(left_msg, "bgr8");
            cv_bridge::CvImagePtr right_ptr = cv_bridge::toCvCopy(right_msg, "bgr8");
            cv::Mat vis_img = ProcessImages(depth_ptr->image, left_ptr->image, right_ptr->image);
            if (!vis_img.empty()) {
                cv_bridge::CvImage vis_msg;
                vis_msg.header = left_msg->header;
                vis_msg.encoding = "bgr8";
                vis_msg.image = vis_img;
                vis_pub_.publish(vis_msg.toImageMsg());
            }
        } catch (cv_bridge::Exception& e) {
            ROS_WARN("cv_bridge exception in DepthSyncCallback: %s", e.what());
        }
    }
    // Helper function to group corners into candidate traffic light regions (original geometric/aspect-ratio-based, no structured bindings)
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
                    second_corner_candidates.push_back(std::make_pair(corners_filtered[j], j));
            }
            if (second_corner_candidates.empty()) continue;
            for (size_t k = second_corner_candidates.back().second+1; k < corners_filtered.size(); ++k) {
                int y3 = corners_filtered[k].y, x3 = corners_filtered[k].x;
                int height = y3 - y1;
                if (height < min_height_pix || std::abs(x3 - x1) > tol) continue;
                if (height > max_height_pix) break;
                third_corner_candidates.push_back(std::make_pair(corners_filtered[k], k));
            }
            if (third_corner_candidates.empty()) continue;
            for (size_t idx2 = 0; idx2 < second_corner_candidates.size(); ++idx2) {
                const cv::Point& second_corner = second_corner_candidates[idx2].first;
                size_t id2 = second_corner_candidates[idx2].second;
                int y2 = second_corner.y, x2 = second_corner.x;
                int width = x2 - x1;
                for (size_t idx3 = 0; idx3 < third_corner_candidates.size(); ++idx3) {
                    const cv::Point& third_corner = third_corner_candidates[idx3].first;
                    size_t id3 = third_corner_candidates[idx3].second;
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

    // Helper function to create a centered image for visualization (1:1 with original node)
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
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "unified_traffic_light_detector");
    UnifiedTrafficLightDetector detector;
    ros::spin();
    return 0;
} 