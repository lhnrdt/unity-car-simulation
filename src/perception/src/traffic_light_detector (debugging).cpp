#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/Point.h>
#include <opencv2/opencv.hpp>
#include <iomanip>
#include <sstream>

class TrafficLightDetector {
private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber rgb_sub_, semantic_sub_, depth_sub_;
    ros::Publisher state_pub_, detected_pub_, debug_image_pub_, debug_mask_pub_, debug_roi_pub_, debug_search_pub_, debug_depth_pub_;

    bool use_semantic_camera_, debug_mode_;
    cv::Mat current_rgb_image_, current_semantic_image_ , current_depth_image_;
    bool rgb_received_ = false, semantic_received_ = false, depth_received_ = false;
    cv::Rect last_detected_region_;
    bool has_detected_region_ = false;
    int pixel_threshold_;
    float last_traffic_light_distance_ = -1.0;

    struct TrafficLightState {
        int state; // 0=red, 1=yellow, 2=green, 3=unknown
        float confidence;
        geometry_msgs::Point position;
    } current_state_;

public:
    TrafficLightDetector() : nh_("~"), it_(nh_) {
        nh_.param("use_semantic_camera", use_semantic_camera_, true);
        nh_.param("debug_mode", debug_mode_, false);
        nh_.param("pixel_threshold", pixel_threshold_, 10);

        semantic_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", 1, &TrafficLightDetector::semanticCallback, this);
        rgb_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, &TrafficLightDetector::rgbCallback, this);
        depth_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1, &TrafficLightDetector::depthCallback, this);


        state_pub_ = nh_.advertise<std_msgs::String>("/perception/traffic_light/state", 1);
        detected_pub_ = nh_.advertise<std_msgs::Bool>("/perception/traffic_light/detected", 1);

        if (debug_mode_) {
            debug_image_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/debug_image", 1);
            debug_mask_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/debug_mask", 1);
            debug_roi_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/debug_roi", 1);
            debug_search_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/debug_search_region", 1);
            debug_depth_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/traffic_light/debug_depth", 1);
        }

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
            ROS_DEBUG_STREAM_THROTTLE(5.0, "Depth image received: " << current_depth_image_.cols << "x" << current_depth_image_.rows 
                                    << ", encoding: " << msg->encoding);
            
            // Check for valid depth values
            if (!current_depth_image_.empty()) {
                double min_val, max_val;
                cv::minMaxLoc(current_depth_image_, &min_val, &max_val);
                ROS_DEBUG_STREAM_THROTTLE(5.0, "Depth range: " << min_val << " to " << max_val << " meters");
            }
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge depth exception: %s", e.what());
        }
    }

    void processDetection() {
        cv::Rect semantic_region;
        if (!findTrafficLightRegion(current_semantic_image_, semantic_region)) return;

        // Scale semantic region to RGB resolution
        float scale_x = static_cast<float>(current_rgb_image_.cols) / current_semantic_image_.cols;
        float scale_y = static_cast<float>(current_rgb_image_.rows) / current_semantic_image_.rows;

        ROS_DEBUG_STREAM_THROTTLE(2.0, "Camera resolutions - RGB: " << current_rgb_image_.cols << "x" << current_rgb_image_.rows 
                                << ", Semantic: " << current_semantic_image_.cols << "x" << current_semantic_image_.rows
                                << ", Depth: " << (depth_received_ ? std::to_string(current_depth_image_.cols) + "x" + std::to_string(current_depth_image_.rows) : "not received"));
        ROS_DEBUG_STREAM_THROTTLE(2.0, "Scaling factors - X: " << scale_x << ", Y: " << scale_y);

        cv::Rect search_region;
        search_region.x = static_cast<int>(semantic_region.x * scale_x);
        search_region.y = static_cast<int>(semantic_region.y * scale_y);
        search_region.width = static_cast<int>(semantic_region.width * scale_x);
        search_region.height = static_cast<int>(semantic_region.height * scale_y);
        
        ROS_DEBUG_STREAM_THROTTLE(2.0, "Semantic region: " << semantic_region.x << "," << semantic_region.y 
                                << " " << semantic_region.width << "x" << semantic_region.height);
        ROS_DEBUG_STREAM_THROTTLE(2.0, "Scaled search region: " << search_region.x << "," << search_region.y 
                                << " " << search_region.width << "x" << search_region.height);
        
        // Ensure minimum dimensions
        if (search_region.width <= 0 || search_region.height <= 0) {
            ROS_WARN("Invalid search region dimensions after scaling: %dx%d", search_region.width, search_region.height);
            return;
        }
        
        int extra_width = static_cast<int>(0.5 * search_region.width);
        int extra_height = static_cast<int>(0.1 * search_region.height);
        search_region.width = std::min(search_region.width + extra_width, current_rgb_image_.cols - search_region.x);
        search_region.height = std::min(search_region.height + extra_height, current_rgb_image_.rows - search_region.y);
        search_region &= cv::Rect(0, 0, current_rgb_image_.cols, current_rgb_image_.rows);

        // Final boundary check
        if (search_region.width <= 0 || search_region.height <= 0) {
            ROS_WARN("Search region outside image boundaries after adjustment");
            return;
        }

        cv::Mat roi = current_rgb_image_(search_region);
        determineTrafficLightState(roi);

        // Publish traffic light state
        std_msgs::String state_msg;
        switch (current_state_.state) {
            case 0: state_msg.data = "RED"; break;
            case 1: state_msg.data = "YELLOW"; break;
            case 2: state_msg.data = "GREEN"; break;
            default: state_msg.data = "UNKNOWN"; break;
        }
        state_pub_.publish(state_msg);

        std_msgs::Bool detected_msg;
        detected_msg.data = true;
        detected_pub_.publish(detected_msg);
        
        last_detected_region_ = search_region;
        has_detected_region_ = true;

        // Calculate distance to traffic light
        float traffic_light_distance = -1.0;
        if (depth_received_ && !current_depth_image_.empty()) {
            // Depth camera has same resolution as RGB camera (640x480), so use search_region directly
            // No scaling needed since search_region is already in RGB camera coordinates
            int cx = search_region.x + search_region.width / 2;
            int cy = search_region.y + search_region.height / 2;

            // Validate bounds for depth image (should match RGB resolution)
            if (cx >= 0 && cy >= 0 && cx < current_depth_image_.cols && cy < current_depth_image_.rows) {
                traffic_light_distance = current_depth_image_.at<float>(cy, cx);
                // Convert from raw scale to meters (divide by 1000)
                traffic_light_distance = traffic_light_distance / 1000.0;
                // Validate distance value
                if (std::isnan(traffic_light_distance) || traffic_light_distance <= 0.1 || traffic_light_distance > 50.0) {
                    traffic_light_distance = -1.0;
                    ROS_DEBUG_STREAM_THROTTLE(2.0, "Invalid distance value: " << traffic_light_distance);
                } else {
                    ROS_INFO_STREAM_THROTTLE(2.0, "Traffic light distance: " << traffic_light_distance << " meters");
                }
            } else {
                ROS_DEBUG_STREAM_THROTTLE(2.0, "Traffic light center (" << cx << "," << cy << ") outside depth image bounds (" 
                                        << current_depth_image_.cols << "x" << current_depth_image_.rows << ")");
            }
        } else {
            ROS_DEBUG_STREAM_THROTTLE(2.0, "Depth not available - received: " << depth_received_ 
                                    << ", empty: " << current_depth_image_.empty());
        }
        
        // Store distance for debug display
        last_traffic_light_distance_ = traffic_light_distance;
        
        if (debug_mode_) {
            publishDebugImage(current_rgb_image_);
            publishDebugSearchRegion(roi);
            publishDebugDepthImage(search_region);
        }
    }

    bool findTrafficLightRegion(const cv::Mat& semantic, cv::Rect& region) {
        cv::Mat mask;
        cv::inRange(semantic, cv::Scalar(4, 235, 255), cv::Scalar(4, 235, 255), mask);
        if (cv::countNonZero(mask) < pixel_threshold_) return false;

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (contours.empty()) return false;

        region = cv::boundingRect(contours[0]);
        for (const auto& c : contours) {
            cv::Rect r = cv::boundingRect(c);
            if (r.area() > region.area()) region = r;
        }

        if (debug_mode_) publishDebugMask(mask);
        return true;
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

    ROS_INFO_THROTTLE(2.0, "ROI size: %dx%d, Color ratios - R: %.3f, Y: %.3f, G: %.3f", 
                     roi.cols, roi.rows, r, y, g);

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

void publishDebugImage(const cv::Mat& image)
{
    try {
        cv::Mat annotated = image.clone();

        if (has_detected_region_) {
            cv::rectangle(annotated, last_detected_region_, cv::Scalar(0, 255, 0), 2);

            // Label for state
            std::string label;
            if (current_state_.state != 3) {
                switch (current_state_.state) {
                    case 0: label = "RED"; break;
                    case 1: label = "YELLOW"; break;
                    case 2: label = "GREEN"; break;
                    default: label = "UNKNOWN"; break;
                }
                label += " (" + std::to_string(int(current_state_.confidence * 100)) + "%)";
            } else {
                label = "UNKNOWN";
            }

            // Append distance to label
            if (last_traffic_light_distance_ > 0) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2) << last_traffic_light_distance_;
                label += " - " + oss.str() + "m";
                ROS_DEBUG_STREAM_THROTTLE(2.0, "Adding distance to label: " << last_traffic_light_distance_ << "m");
            } else {
                label += " - No depth";
                ROS_DEBUG_STREAM_THROTTLE(2.0, "No valid distance available: " << last_traffic_light_distance_);
            }

            // Put text on the image
            cv::putText(annotated, label,
                        {last_detected_region_.x, std::max(0, last_detected_region_.y - 10)},
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255,255,255), 2);
        }

        // Publish annotated image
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


    void publishDebugROI(const cv::Mat& roi, const std::string& label)
    {
        try {
            // Create a larger image to show the ROI with context
            cv::Mat debug_roi = cv::Mat::zeros(200, 200, CV_8UC3);
            
            // Resize ROI to fit in debug image while maintaining aspect ratio
            cv::Size roi_size = roi.size();
            float scale = std::min(150.0f / roi_size.width, 150.0f / roi_size.height);
            cv::Size scaled_size(roi_size.width * scale, roi_size.height * scale);
            
            cv::Mat scaled_roi;
            cv::resize(roi, scaled_roi, scaled_size, 0, 0, cv::INTER_NEAREST);
            
            // Center the scaled ROI in the debug image
            int x_offset = (debug_roi.cols - scaled_roi.cols) / 2;
            int y_offset = (debug_roi.rows - scaled_roi.rows) / 2;
            
            scaled_roi.copyTo(debug_roi(cv::Rect(x_offset, y_offset, scaled_roi.cols, scaled_roi.rows)));
            
            // Add label
            cv::putText(debug_roi, label, cv::Point(5, 15), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
            
            // Add size info
            std::string size_info = "Size: " + std::to_string(roi.cols) + "x" + std::to_string(roi.rows);
            cv::putText(debug_roi, size_info, cv::Point(5, 190), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 255), 1);

            cv_bridge::CvImage roi_msg;
            roi_msg.header.stamp = ros::Time::now();
            roi_msg.header.frame_id = "camera_frame";
            roi_msg.encoding = sensor_msgs::image_encodings::BGR8;
            roi_msg.image = debug_roi;
            debug_roi_pub_.publish(roi_msg.toImageMsg());
        } catch (cv_bridge::Exception& e) {
            ROS_WARN("Failed to publish debug ROI: %s", e.what());
        }
    }

    void publishDebugSearchRegion(const cv::Mat& search_roi)
    {
        try {
            cv_bridge::CvImage search_msg;
            search_msg.header.stamp = ros::Time::now();
            search_msg.header.frame_id = "camera_frame";
            search_msg.encoding = sensor_msgs::image_encodings::BGR8;
            search_msg.image = search_roi;
            debug_search_pub_.publish(search_msg.toImageMsg());
            
            ROS_INFO_THROTTLE(2.0, "Published search region: %dx%d", search_roi.cols, search_roi.rows);
        } catch (cv_bridge::Exception& e) {
            ROS_WARN("Failed to publish debug search region: %s", e.what());
        }
    }

    void publishDebugMask(const cv::Mat& mask)
    {
        try {
            cv_bridge::CvImage mask_msg;
            mask_msg.header.stamp = ros::Time::now();
            mask_msg.header.frame_id = "camera_frame";
            mask_msg.encoding = sensor_msgs::image_encodings::MONO8;
            mask_msg.image = mask;
            debug_mask_pub_.publish(mask_msg.toImageMsg());
        } catch (cv_bridge::Exception& e) {
            ROS_WARN("Failed to publish debug mask: %s", e.what());
        }
    }

    void publishDebugDepthImage(const cv::Rect& search_region)
    {
        try {
            if (!depth_received_ || current_depth_image_.empty()) {
                ROS_DEBUG_STREAM_THROTTLE(2.0, "Cannot publish debug depth image - depth not available");
                return;
            }

            // Convert depth image to BGR for visualization
            cv::Mat depth_visualization;
            cv::Mat normalized_depth;
            
            // Normalize depth values to 0-255 range for visualization
            double min_val, max_val;
            cv::minMaxLoc(current_depth_image_, &min_val, &max_val);
            
            if (max_val > min_val) {
                current_depth_image_.convertTo(normalized_depth, CV_8UC1, 255.0 / (max_val - min_val), -min_val * 255.0 / (max_val - min_val));
            } else {
                normalized_depth = cv::Mat::zeros(current_depth_image_.size(), CV_8UC1);
            }
            
            // Convert to BGR
            cv::cvtColor(normalized_depth, depth_visualization, cv::COLOR_GRAY2BGR);
            
            // Calculate the sampling point (center of search region)
            int cx = search_region.x + search_region.width / 2;
            int cy = search_region.y + search_region.height / 2;
            
            // Draw the search region rectangle
            cv::rectangle(depth_visualization, search_region, cv::Scalar(0, 255, 0), 2);
            
            // Draw the sampling point with a red circle
            cv::circle(depth_visualization, cv::Point(cx, cy), 5, cv::Scalar(0, 0, 255), -1);
            cv::circle(depth_visualization, cv::Point(cx, cy), 8, cv::Scalar(0, 0, 255), 2);
            
            // Add text with depth value and coordinates
            std::string depth_text;
            if (cx >= 0 && cy >= 0 && cx < current_depth_image_.cols && cy < current_depth_image_.rows) {
                float depth_value = current_depth_image_.at<float>(cy, cx);
                // Convert from raw scale to meters (divide by 1000)
                depth_value = depth_value / 1000.0;
                if (!std::isnan(depth_value) && depth_value > 0.1 && depth_value <= 50.0) {
                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(2) << depth_value;
                    depth_text = "Depth: " + oss.str() + "m";
                } else {
                    depth_text = "Depth: Invalid (" + std::to_string(depth_value) + ")";
                }
            } else {
                depth_text = "Depth: Out of bounds";
            }
            
            depth_text += " at (" + std::to_string(cx) + "," + std::to_string(cy) + ")";
            
            // Add text to image
            cv::putText(depth_visualization, depth_text, cv::Point(10, 30), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
            cv::putText(depth_visualization, depth_text, cv::Point(10, 30), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 0), 1);
            
            // Add depth range info
            std::ostringstream range_oss;
            range_oss << std::fixed << std::setprecision(2) << "Range: " << min_val << " to " << max_val << "m";
            std::string range_text = range_oss.str();
            cv::putText(depth_visualization, range_text, cv::Point(10, 60), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);
            cv::putText(depth_visualization, range_text, cv::Point(10, 60), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);
            
            // Add image size info
            std::string size_text = "Size: " + std::to_string(current_depth_image_.cols) + "x" + std::to_string(current_depth_image_.rows);
            cv::putText(depth_visualization, size_text, cv::Point(10, 90), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);
            cv::putText(depth_visualization, size_text, cv::Point(10, 90), 
                       cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);

            cv_bridge::CvImage depth_msg;
            depth_msg.header.stamp = ros::Time::now();
            depth_msg.header.frame_id = "camera_frame";
            depth_msg.encoding = sensor_msgs::image_encodings::BGR8;
            depth_msg.image = depth_visualization;
            debug_depth_pub_.publish(depth_msg.toImageMsg());
            
            ROS_INFO_STREAM_THROTTLE(2.0, "Published debug depth image with sampling point at (" << cx << "," << cy << ")");
            
        } catch (cv_bridge::Exception& e) {
            ROS_WARN("Failed to publish debug depth image: %s", e.what());
        } catch (const std::exception& e) {
            ROS_WARN("Exception in publishDebugDepthImage: %s", e.what());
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
