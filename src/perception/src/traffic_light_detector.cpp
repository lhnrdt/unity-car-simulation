#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <geometry_msgs/Point.h>
#include <opencv2/opencv.hpp>
#include <iomanip>
#include <sstream>
#include <limits>
#include "communication/TrafficLight.h"
#include "communication/TrafficLights.h"

class TrafficLightDetector {
private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber rgb_sub_, semantic_sub_, depth_sub_;
    ros::Publisher traffic_light_pub_, new_traffic_light_pub_, image_pub_;

    bool use_semantic_camera_;
    cv::Mat current_rgb_image_, current_semantic_image_ , current_depth_image_;
    bool rgb_received_ = false, semantic_received_ = false, depth_received_ = false;
    cv::Rect last_detected_region_;
    bool has_detected_region_ = false;
    int pixel_threshold_;
    float last_traffic_light_distance_ = std::numeric_limits<float>::max();
    
    // New traffic light detection variables
    int previous_detection_area_ = 0;
    bool new_traffic_light_detected_ = false;
    float area_change_threshold_;

    struct TrafficLightState {
        int state; // 0=red, 1=yellow, 2=green, 3=unknown
        float confidence;
        geometry_msgs::Point position;
    } current_state_;

    // Helper struct for visualization
    struct DetectedLightViz {
        cv::Rect region;
        int state;
        float confidence;
        float distance;
    };

public:
    TrafficLightDetector() : nh_("~"), it_(nh_) {
        nh_.param("use_semantic_camera", use_semantic_camera_, true);
        nh_.param("pixel_threshold", pixel_threshold_, 10);
        nh_.param("area_change_threshold", area_change_threshold_, 0.5f); // 50% area change threshold

        semantic_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", 1, &TrafficLightDetector::semanticCallback, this);
        rgb_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, &TrafficLightDetector::rgbCallback, this);
        depth_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1, &TrafficLightDetector::depthCallback, this);

        traffic_light_pub_ = nh_.advertise<communication::TrafficLights>("/perception/traffic_light", 1);
        image_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/image", 1);

        current_state_.state = 3;
        current_state_.confidence = 0.0;

        ROS_INFO("Traffic Light Detector initialized. Using %s camera, pixel threshold: %d",
                 use_semantic_camera_ ? "semantic" : "RGB", pixel_threshold_);
    }

    void semanticCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            current_semantic_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
            semantic_received_ = true;
            if (rgb_received_) processDetection();
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge semantic exception: %s", e.what());
        }
    }

    void rgbCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            current_rgb_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
            rgb_received_ = true;
            if (semantic_received_) processDetection();
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge rgb exception: %s", e.what());
        }
    }
    void depthCallback(const sensor_msgs::ImageConstPtr& msg) {
        try {
            current_depth_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_32FC1)->image;
            depth_received_ = true;
    
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge depth exception: %s", e.what());
        }
    }

    void processDetection() {
        std::vector<cv::Rect> traffic_light_regions;
        findAllTrafficLightRegions(current_semantic_image_, traffic_light_regions);
        if (traffic_light_regions.empty()) {
            has_detected_region_ = false;
            // Optionally publish empty message
            return;
        }
        std::vector<communication::TrafficLight> detected_lights;
        std::vector<DetectedLightViz> viz_lights;
        for (const auto& semantic_region : traffic_light_regions) {
            // Scale semantic region to RGB resolution
            float scale_x = static_cast<float>(current_rgb_image_.cols) / current_semantic_image_.cols;
            float scale_y = static_cast<float>(current_rgb_image_.rows) / current_semantic_image_.rows;
            cv::Rect search_region;
            search_region.x = static_cast<int>(semantic_region.x * scale_x);
            search_region.y = static_cast<int>(semantic_region.y * scale_y);
            search_region.width = static_cast<int>(semantic_region.width * scale_x);
            search_region.height = static_cast<int>(semantic_region.height * scale_y);
            // Ensure minimum dimensions
            if (search_region.width <= 0 || search_region.height <= 0) continue;
            int extra_width = static_cast<int>(0.5 * search_region.width);
            int extra_height = static_cast<int>(0.1 * search_region.height);
            search_region.width = std::min(search_region.width + extra_width, current_rgb_image_.cols - search_region.x);
            search_region.height = std::min(search_region.height + extra_height, current_rgb_image_.rows - search_region.y);
            search_region &= cv::Rect(0, 0, current_rgb_image_.cols, current_rgb_image_.rows);
            if (search_region.width <= 0 || search_region.height <= 0) continue;
            cv::Mat roi = current_rgb_image_(search_region);
            determineTrafficLightState(roi);
            // Calculate distance to traffic light
            float traffic_light_distance = std::numeric_limits<float>::max();
            if (depth_received_ && !current_depth_image_.empty()) {
                int cx = search_region.x + search_region.width / 2;
                int cy = search_region.y + search_region.height / 2;
                if (cx >= 0 && cy >= 0 && cx < current_depth_image_.cols && cy < current_depth_image_.rows) {
                    traffic_light_distance = current_depth_image_.at<float>(cy, cx) / 1000.0;
                    if (std::isnan(traffic_light_distance) || traffic_light_distance <= 0.1 || traffic_light_distance > 50.0) {
                        traffic_light_distance = std::numeric_limits<float>::max();
                    }
                }
            }
            // Fill message for this light
            communication::TrafficLight tl_msg;
            tl_msg.detected = true;
            switch (current_state_.state) {
                case 0: tl_msg.state = communication::TrafficLight::RED; break;
                case 1: tl_msg.state = communication::TrafficLight::YELLOW; break;
                case 2: tl_msg.state = communication::TrafficLight::GREEN; break;
                default: tl_msg.state = communication::TrafficLight::UNKNOWN; break;
            }
            tl_msg.confidence = current_state_.confidence;
            tl_msg.distance = traffic_light_distance;
            tl_msg.isNew = false; // You may want to update this logic
            detected_lights.push_back(tl_msg);
            viz_lights.push_back({search_region, current_state_.state, current_state_.confidence, traffic_light_distance});
        }
        // Publish all detected lights as a list
        communication::TrafficLights msg;
        msg.lights = detected_lights;
        traffic_light_pub_.publish(msg);
        // Visualize all detected lights
        publishAnnotatedImage(current_rgb_image_, viz_lights);
    }

    // Find all traffic light regions in the semantic image
    void findAllTrafficLightRegions(const cv::Mat& semantic, std::vector<cv::Rect>& regions) {
        cv::Mat mask;
        cv::inRange(semantic, cv::Scalar(4, 235, 255), cv::Scalar(4, 235, 255), mask);
        if (cv::countNonZero(mask) < pixel_threshold_) return;
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto& c : contours) {
            cv::Rect r = cv::boundingRect(c);
            if (r.area() > 0) regions.push_back(r);
        }
    }

    void determineTrafficLightState(const cv::Mat& roi)
{
    if (roi.empty()) {
        current_state_.state = 3;
        current_state_.confidence = 0.0;
        return;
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
        return;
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
}

    // Visualize all detected lights
    void publishAnnotatedImage(const cv::Mat& image, const std::vector<DetectedLightViz>& lights) {
        try {
            cv::Mat annotated = image.clone();
            for (const auto& light : lights) {
                cv::Scalar color;
                std::string label;
                switch (light.state) {
                    case 0: color = cv::Scalar(0,0,255); label = "RED"; break;
                    case 1: color = cv::Scalar(0,255,255); label = "YELLOW"; break;
                    case 2: color = cv::Scalar(0,255,0); label = "GREEN"; break;
                    default: color = cv::Scalar(128,128,128); label = "UNKNOWN"; break;
                }
                // Draw rectangle
                cv::rectangle(annotated, light.region, color, 2);
                // Add confidence
                label += " (" + std::to_string(int(light.confidence * 100)) + "%";
                // Add distance
                if (light.distance < std::numeric_limits<float>::max()) {
                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(2) << light.distance;
                    label += ", " + oss.str() + "m)";
                } else {
                    label += ", No depth)";
                }
                // Put text above rectangle
                int baseLine = 0;
                cv::Size textSize = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 2, &baseLine);
                cv::Point textOrg(light.region.x, std::max(0, light.region.y - 5));
                cv::putText(annotated, label, textOrg, cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 2);
            }
            // Publish annotated image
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
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "traffic_light_detector");
    TrafficLightDetector detector;
    ros::spin();
    return 0;
}