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
#include <visualization_msgs/Marker.h>
#include "perception/ImageToWorldProjector.h"

namespace perception {
namespace carDetection {

CarDetectorCore::CarDetectorCore(const perception::traffic_light::Config& cfg, const ros::NodeHandle& nh)
    : nh_(nh), it_(nh), cfg_(cfg), tf_buffer_(), tf_listener_(tf_buffer_) {
    nh_.param("pixel_threshold", pixel_threshold_, cfg.pixel_threshold);
    semantic_sub_ = it_.subscribe(cfg.semantic_topic, 1, &CarDetectorCore::semanticCallback, this);
    rgb_sub_ = it_.subscribe(cfg.rgb_left_topic, 1, &CarDetectorCore::rgbCallback, this);
    depth_sub_ = it_.subscribe(cfg.depth_topic, 1, &CarDetectorCore::depthCallback, this);
    debug_image_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/carDetection/image", 1);
    cars_pub_ = nh_.advertise<communication::Cars>("/perception/cars", 1);
    marker_pub_ = nh_.advertise<visualization_msgs::Marker>("/perception/carDetection/marker", 1);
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
    const float fx = 240.0f; // Replace with your actual camera fx
    const float fy = 240.0f; // Replace with your actual camera fy
    const float cx_intr = 320.0f; // Or your actual cx
    const float cy_intr = 240.0f; // Or your actual cy
    for (const auto& car : cars) {
        communication::Car car_msg;
        car_msg.isObstacle = true;
        car_msg.distance = car.depth;

        // int cx_pix = car.bbox.x + car.bbox.width / 2;
        // int cy_pix = car.bbox.y + car.bbox.height / 2;
        // float Z = car.depth;
        // float X = (cx_pix - cx_intr) * Z / fx;
        // float Y = (cy_pix - cy_intr) * Z / fy;
        // geometry_msgs::PointStamped point_cam, point_world;
        // point_cam.header.frame_id = "OurCar/Sensors/DepthCamera";
        // point_cam.header.stamp = ros::Time::now();
        // point_cam.point.x = X;
        // point_cam.point.y = Y;
        // point_cam.point.z = Z;
        // try {
        //     point_cam.header.stamp = ros::Time(0); // Use latest available
        //     tf_buffer_.transform(point_cam, point_world, "world", ros::Duration(0.1));
        //     car_msg.position = point_world.point;
        // } 
        // // Bounding box as polygon
        // geometry_msgs::PolygonStamped poly;
        // poly.header.stamp = ros::Time::now();
        // poly.header.frame_id = "camera_frame";
        // geometry_msgs::Point32 p1, p2, p3, p4;
        // p1.x = car.bbox.x;                  p1.y = car.bbox.y;                  p1.z = 0;
        // p2.x = car.bbox.x + car.bbox.width; p2.y = car.bbox.y;                  p2.z = 0;
        // p3.x = car.bbox.x + car.bbox.width; p3.y = car.bbox.y + car.bbox.height; p3.z = 0;
        // p4.x = car.bbox.x;                  p4.y = car.bbox.y + car.bbox.height; p4.z = 0;
        // poly.polygon.points.push_back(p1);
        // poly.polygon.points.push_back(p2);
        // poly.polygon.points.push_back(p3);
        // poly.polygon.points.push_back(p4);
        // car_msg.bbox = poly;

        // Use the new projector
        static perception::ImageToWorldProjector projector;
        auto proj_result = projector.projectToWorld(
            car.bbox, car.depth,
            "OurCar/Sensors/DepthCamera", "world",
            ros::Time::now(), tf_buffer_
        );
        car_msg.position = proj_result.world_point;
        car_msg.bbox = proj_result.bbox_poly;

        cars_msg.cars.push_back(car_msg);
    }
    
  
    cars_pub_.publish(cars_msg);
}

} // namespace carDetection
} // namespace perception 