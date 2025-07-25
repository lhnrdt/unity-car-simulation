#include "perception/CarDetectorCore.h"
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/Float64.h>
#include <geometry_msgs/PolygonStamped.h>
#include <limits>
#include <sstream>
#include "perception/Config.h"
#include "communication/Cars.h"
#include "communication/Car.h"
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PolygonStamped.h>

namespace perception {
namespace carDetection {

CarDetectorCore::CarDetectorCore(const perception::traffic_light::Config& cfg, const ros::NodeHandle& nh)
    : nh_(nh), it_(nh), cfg_(cfg) {
    nh_.param("pixel_threshold", pixel_threshold_, cfg.pixel_threshold);
    semantic_sub_ = it_.subscribe(cfg.semantic_topic, 1, &CarDetectorCore::semanticCallback, this);
    rgb_sub_ = it_.subscribe(cfg.rgb_topic, 1, &CarDetectorCore::rgbCallback, this);
    depth_sub_ = it_.subscribe(cfg.depth_topic, 1, &CarDetectorCore::depthCallback, this);
    debug_image_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/carDetection/image", 1);
    cars_pub_ = nh_.advertise<communication::Cars>("/perception/cars", 1);
}

void CarDetectorCore::semanticCallback(const sensor_msgs::ImageConstPtr& msg) {
    try {
        current_semantic_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
        semantic_received_ = true;
        if (rgb_received_ && depth_received_) processDetection();
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge semantic exception: %s", e.what());
    }
}

void CarDetectorCore::rgbCallback(const sensor_msgs::ImageConstPtr& msg) {
    try {
        current_rgb_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
        rgb_received_ = true;
        if (semantic_received_ && depth_received_) processDetection();
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge rgb exception: %s", e.what());
    }
}

void CarDetectorCore::depthCallback(const sensor_msgs::ImageConstPtr& msg) {
    try {
        current_depth_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;
        depth_received_ = true;
        if (semantic_received_ && rgb_received_) processDetection();
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge depth exception: %s", e.what());
    }
}

// Move compute_distance as a private static method in CarDetectorCore
float CarDetectorCore::compute_distance(const cv::Rect& bbox, const cv::Mat& depth_img, float min_distance, float max_distance) {
    if (depth_img.empty())
        return -1.0f;
    cv::Point center(bbox.x + bbox.width/2, bbox.y + bbox.height/2);
    if (center.x < 0 || center.y < 0 || center.x >= depth_img.cols || center.y >= depth_img.rows)
        return -1.0f;
    float meters = -1.0f;
    int type = depth_img.type();
    if (type == CV_16UC1) {
        uint16_t raw = depth_img.at<uint16_t>(center.y, center.x);
        meters = raw / 1000.0f;
    } else if (type == CV_32FC1) {
        meters = depth_img.at<float>(center.y, center.x);
    } else {
        ROS_WARN_STREAM("Unsupported depth image type: " << type);
        return -1.0f;
    }
    if (std::isnan(meters) || meters < min_distance || meters > max_distance)
        return -1.0f;
    return meters;
}

std::vector<CarDetectionResult> CarDetectorCore::findCarsRegion(const cv::Mat& semantic, const cv::Mat& depth) {
    std::vector<CarDetectionResult> results;
    cv::Mat mask;
    cv::inRange(semantic, cv::Scalar(0, 0, 255), cv::Scalar(0, 0, 255), mask);
    int nonzero = cv::countNonZero(mask);
    if (nonzero < pixel_threshold_) return results;
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    float scale_x = static_cast<float>(depth.cols) / semantic.cols;
    float scale_y = static_cast<float>(depth.rows) / semantic.rows;
    for (const auto& c : contours) {
        cv::Rect bbox_sem = cv::boundingRect(c);
        cv::Rect bbox;
        bbox.x = static_cast<int>(bbox_sem.x * scale_x);
        bbox.y = static_cast<int>(bbox_sem.y * scale_y);
        bbox.width = static_cast<int>(bbox_sem.width * scale_x);
        bbox.height = static_cast<int>(bbox_sem.height * scale_y);
        float car_distance = CarDetectorCore::compute_distance(bbox, depth, cfg_.min_distance, cfg_.max_distance);
        if (car_distance > 0.0f) {
            results.push_back({bbox, car_distance});
        }
    }
    return results;
}

void CarDetectorCore::processDetection() {
    auto cars = findCarsRegion(current_semantic_image_, current_depth_image_);
    if (!cars.empty() && !current_depth_image_.empty()) {
        cv::Mat depth_vis;
        double min_val, max_val;
        cv::minMaxLoc(current_depth_image_, &min_val, &max_val);
        cv::Mat normalized_depth;
        if (max_val > min_val) {
            current_depth_image_.convertTo(normalized_depth, CV_8UC1, 255.0 / (max_val - min_val), -min_val * 255.0 / (max_val - min_val));
        } else {
            normalized_depth = cv::Mat::zeros(current_depth_image_.size(), CV_8UC1);
        }
        cv::cvtColor(normalized_depth, depth_vis, cv::COLOR_GRAY2BGR);
        for (const auto& car : cars) {
            cv::rectangle(depth_vis, car.bbox, cv::Scalar(0, 255, 0), 2);
            int cx = car.bbox.x + car.bbox.width / 2;
            int cy = car.bbox.y + car.bbox.height / 2;
            cv::circle(depth_vis, cv::Point(cx, cy), 5, cv::Scalar(0, 0, 255), -1);
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2) << car.depth << "m";
            cv::putText(depth_vis, oss.str(), cv::Point(cx + 10, cy), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0,255,0), 2);
        }
        cv_bridge::CvImage depth_msg;
        depth_msg.header.stamp = ros::Time::now();
        depth_msg.header.frame_id = "camera_frame";
        depth_msg.encoding = sensor_msgs::image_encodings::BGR8;
        depth_msg.image = depth_vis;
        debug_image_pub_.publish(depth_msg.toImageMsg());
    }

    if (!cars.empty()) {
        try {
            cv::Mat annotated = current_rgb_image_.clone();
            for (const auto& car : cars) {
                cv::rectangle(annotated, car.bbox, cv::Scalar(0, 255, 0), 2);
                std::string label = "Car";
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2) << car.depth;
                label += " - " + oss.str() + "m";
                cv::putText(annotated, label,
                            {car.bbox.x, std::max(0, car.bbox.y - 10)},
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255,255,255), 2);
            }
            cv_bridge::CvImage debug_msg;
            debug_msg.header.stamp = ros::Time::now();
            debug_msg.header.frame_id = "camera_frame";
            debug_msg.encoding = sensor_msgs::image_encodings::BGR8;
            debug_msg.image = annotated;
            debug_image_pub_.publish(debug_msg.toImageMsg());
        } catch (cv_bridge::Exception& e) {
            ROS_WARN("Failed to publish debug image: %s", e.what());
        }
    }

    communication::Cars cars_msg;
    for (const auto& car : cars) {
        communication::Car car_msg;
        car_msg.isObstacle = true;
        car_msg.distance = car.depth;

        // Center of bbox
        car_msg.position.x = car.bbox.x + car.bbox.width / 2.0;
        car_msg.position.y = car.bbox.y + car.bbox.height / 2.0;
        car_msg.position.z = 0.0;

        // Bounding box as polygon
        geometry_msgs::PolygonStamped poly;
        poly.header.stamp = ros::Time::now();
        poly.header.frame_id = "camera_frame";
        geometry_msgs::Point32 p1, p2, p3, p4;
        p1.x = car.bbox.x;                  p1.y = car.bbox.y;                  p1.z = 0;
        p2.x = car.bbox.x + car.bbox.width; p2.y = car.bbox.y;                  p2.z = 0;
        p3.x = car.bbox.x + car.bbox.width; p3.y = car.bbox.y + car.bbox.height; p3.z = 0;
        p4.x = car.bbox.x;                  p4.y = car.bbox.y + car.bbox.height; p4.z = 0;
        poly.polygon.points.push_back(p1);
        poly.polygon.points.push_back(p2);
        poly.polygon.points.push_back(p3);
        poly.polygon.points.push_back(p4);
        car_msg.bbox = poly;

        cars_msg.cars.push_back(car_msg);
    }
    cars_pub_.publish(cars_msg);
}

} // namespace carDetection
} // namespace perception 