#pragma once
#include <vector>                           
#include <opencv2/opencv.hpp>             
#include <ros/ros.h>                      
#include <image_transport/image_transport.h>
#include <sensor_msgs/Image.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include "perception/config.h"         
#include "communication/Cars.h"


namespace perception {
namespace car_detection {
struct CarDetectionResult  {
    cv::Rect bbox;
    float depth; // in meters
};

class CarDetectorCore {
public:
    CarDetectorCore(const perception::traffic_light::Config& cfg, const ros::NodeHandle& nh);
    void semanticCallback(const sensor_msgs::ImageConstPtr& msg);
    void rgbCallback(const sensor_msgs::ImageConstPtr& msg);
    void depthCallback(const sensor_msgs::ImageConstPtr& msg);
    void processDetection();
    std::vector<CarDetectionResult > findCarsRegion(const cv::Mat& semantic, const cv::Mat& depth);
    // Optionally: add publisher methods for debug/visualization

private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber rgb_sub_, semantic_sub_, depth_sub_;
    ros::Publisher debug_image_pub_;
    ros::Publisher bbox_pub_;
    ros::Publisher masked_depth_pub_;
    ros::Publisher masked_depth_car_pub_;
    ros::Publisher cars_pub_;
    ros::Publisher marker_pub_;
    ros::Publisher debug_depth_image_pub_;
    ros::Publisher original_depth_image_pub_;

    bool use_semantic_camera_;
    cv::Mat current_rgb_image_, current_semantic_image_, current_depth_image_;
    bool rgb_received_ = false, semantic_received_ = false, depth_received_ = false;
    int pixel_threshold_;
    float last_car_distance_ = std::numeric_limits<float>::max();
    int previous_detection_area_ = 0;
    bool new_car_detected_ = false;
    float area_change_threshold_;
    perception::traffic_light::Config cfg_;
    static float computeDistance(const cv::Rect& bbox, const cv::Mat& depth_img, float min_distance, float max_distance);
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
};

} // namespace car_detection
} // namespace perception 