#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PolygonStamped.h>
#include <opencv2/opencv.hpp>
#include <iomanip>
#include <sstream>
#include "communication/Cars.h"
#include "communication/Car.h"

class CarDetector {
private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber rgb_sub_, semantic_sub_, depth_sub_;
    ros::Publisher debug_image_pub_; //debug_mask_pub_  debug_depth_pub_
    ros::Publisher bbox_pub_;
    ros::Publisher masked_depth_pub_;
    ros::Publisher masked_depth_car_pub_;
    ros::Publisher cars_pub_;

    bool use_semantic_camera_;
    cv::Mat current_rgb_image_, current_semantic_image_ , current_depth_image_;
    bool rgb_received_ = false, semantic_received_ = false, depth_received_ = false;
    cv::Rect last_detected_region_;
    bool has_detected_region_ = false;
    int pixel_threshold_;
    float last_car_distance_ = std::numeric_limits<float>::max();
    
    // New car detection variables
    int previous_detection_area_ = 0;
    bool new_car_detected_ = false;
    float area_change_threshold_;


public:
    CarDetector() : nh_("~"), it_(nh_) {
        nh_.param("use_semantic_camera", use_semantic_camera_, true);
        nh_.param("pixel_threshold", pixel_threshold_, 10);
        nh_.param("area_change_threshold", area_change_threshold_, 0.5f); // 50% area change threshold

        semantic_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", 1, &CarDetector::semanticCallback, this);
        rgb_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, &CarDetector::rgbCallback, this);
        depth_sub_ = it_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1, &CarDetector::depthCallback, this);

        debug_image_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/carDetection/image", 1);
        bbox_pub_ = nh_.advertise<geometry_msgs::PolygonStamped>("/perception/carDetection/bbox", 1);
        masked_depth_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/carDetection/depth_masked", 1);
        masked_depth_car_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/carDetection/masked_depth_car", 1);
        cars_pub_ = nh_.advertise<communication::Cars>("/perception/cars", 1);
        // debug_mask_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/carDetection/mask", 1); // commented out
        // debug_depth_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/car/debug_depth", 1); // commented out

        ROS_INFO("Car Detector initialized. Using %s camera, pixel threshold: %d",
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
            // Republish the depth image as-is, in 16UC1, but mask out car region if available
            current_depth_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;
            depth_received_ = true;
            cv::Mat masked_depth = current_depth_image_.clone();
            if (has_detected_region_) {
                maskOutRect16U(masked_depth, last_detected_region_);
            }
            sensor_msgs::ImagePtr passthrough_depth_msg = cv_bridge::CvImage(msg->header, sensor_msgs::image_encodings::TYPE_16UC1, masked_depth).toImageMsg();
            masked_depth_pub_.publish(passthrough_depth_msg);

            // Publish car-only masked depth image
            if (has_detected_region_) {
                cv::Mat car_only = cv::Mat::zeros(current_depth_image_.size(), current_depth_image_.type());
                current_depth_image_(last_detected_region_).copyTo(car_only(last_detected_region_));
                sensor_msgs::ImagePtr car_only_msg = cv_bridge::CvImage(msg->header, sensor_msgs::image_encodings::TYPE_16UC1, car_only).toImageMsg();
                masked_depth_car_pub_.publish(car_only_msg);
            }
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge depth exception: %s", e.what());
        }
    }

    // Add a new function for masking 16UC1 images
    void maskOutRect16U(cv::Mat& depth_img, const cv::Rect& rect) {
        for (int y = rect.y; y < rect.y + rect.height && y < depth_img.rows; ++y) {
            for (int x = rect.x; x < rect.x + rect.width && x < depth_img.cols; ++x) {
                depth_img.at<uint16_t>(y, x) = 0;
            }
        }
    }

    void processDetection() {
        cv::Rect semantic_region;
        if (!findCarRegion(current_semantic_image_, semantic_region)) return;

        // Scale semantic region to RGB resolution
        float scale_x = static_cast<float>(current_rgb_image_.cols) / current_semantic_image_.cols;
        float scale_y = static_cast<float>(current_rgb_image_.rows) / current_semantic_image_.rows;



        cv::Rect search_region;
        search_region.x = static_cast<int>(semantic_region.x * scale_x);
        search_region.y = static_cast<int>(semantic_region.y * scale_y);
        search_region.width = static_cast<int>(semantic_region.width * scale_x);
        search_region.height = static_cast<int>(semantic_region.height * scale_y);
        

        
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

        // Calculate current detection area
        int current_detection_area = search_region.width * search_region.height;
        
        // Check for new car detection based on area change
        new_car_detected_ = false;
        if (has_detected_region_ && previous_detection_area_ > 0) {
            float area_change_ratio = std::abs(current_detection_area - previous_detection_area_) / 
                                    static_cast<float>(previous_detection_area_);
            
            if (area_change_ratio > area_change_threshold_) {
                new_car_detected_ = true;
            }
        }
        
        

        last_detected_region_ = search_region;
        has_detected_region_ = true;
        previous_detection_area_ = current_detection_area;

        

        // Calculate distance to car
        float car_distance = std::numeric_limits<float>::max();
        if (depth_received_ && !current_depth_image_.empty()) {
            // Depth camera has same resolution as RGB camera (640x480), so use search_region directly
            // No scaling needed since search_region is already in RGB camera coordinates
            int cx = search_region.x + search_region.width / 2;
            int cy = search_region.y + search_region.height / 2;

            // Validate bounds for depth image (should match RGB resolution)
            if (cx >= 0 && cy >= 0 && cx < current_depth_image_.cols && cy < current_depth_image_.rows) {
                car_distance = current_depth_image_.at<float>(cy, cx);
                // Convert from raw scale to meters (divide by 1000)
                car_distance = car_distance / 1000.0;
                // Validate distance value
                if (std::isnan(car_distance) || car_distance <= 0.1 || car_distance > 50.0) {
                    car_distance = std::numeric_limits<float>::max();
                }
            }
        }
        // Store distance for debug display
        last_car_distance_ = car_distance;
        
        
        // Always publish debug image
        publishDebugImage(current_rgb_image_);
        // publishDebugDepthImage(search_region); // commented out

        // Publish bounding box as PolygonStamped
        geometry_msgs::PolygonStamped bbox_msg = rectToPolygonStamped(search_region, "camera_frame");
        bbox_pub_.publish(bbox_msg);

        // In processDetection or equivalent, after detecting a car:
        communication::Cars cars_msg;
        communication::Car car_msg;
        car_msg.isObstacle = true;
        car_msg.distance = last_car_distance_;
        car_msg.position.x = last_detected_region_.x + last_detected_region_.width / 2.0;
        car_msg.position.y = last_detected_region_.y + last_detected_region_.height / 2.0;
        car_msg.position.z = 0.0;
        // Fill bbox as geometry_msgs::PolygonStamped
        car_msg.bbox = bbox_msg;
        cars_msg.cars.push_back(car_msg);
        cars_pub_.publish(cars_msg);
    }

    bool findCarRegion(const cv::Mat& semantic, cv::Rect& region) {
        cv::Mat mask;
        cv::inRange(semantic, cv::Scalar(0, 0, 255), cv::Scalar(0, 0, 255), mask);
        if (cv::countNonZero(mask) < pixel_threshold_) return false;

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (contours.empty()) return false;

        region = cv::boundingRect(contours[0]);
        for (const auto& c : contours) {
            cv::Rect r = cv::boundingRect(c);
            if (r.area() > region.area()) region = r;
        }

        // if (debug_mode_) publishDebugMask(mask); // commented out
        return true;
    }


void publishDebugImage(const cv::Mat& image)
{
    try {
        cv::Mat annotated = image.clone();

        if (has_detected_region_) {
            cv::rectangle(annotated, last_detected_region_, cv::Scalar(0, 255, 0), 2);

            // Create label for car detection
            std::string label = "Car";
            
            // Add new car indicator
            if (new_car_detected_) {
                label += " [NEW]";
            }
            
            // Append distance to label
            if (last_car_distance_ > 0) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2) << last_car_distance_;
                label += " - " + oss.str() + "m";
            } else {
                label += " - No depth";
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



    // void publishDebugMask(const cv::Mat& mask)
    // {
    //     try {
    //         cv_bridge::CvImage mask_msg;
    //         mask_msg.header.stamp = ros::Time::now();
    //         mask_msg.header.frame_id = "camera_frame";
    //         mask_msg.encoding = sensor_msgs::image_encodings::MONO8;
    //         mask_msg.image = mask;
    //         debug_mask_pub_.publish(mask_msg.toImageMsg());
    //     } catch (cv_bridge::Exception& e) {
    //         ROS_WARN("Failed to publish debug mask: %s", e.what());
    //     }
    // }

    // void publishDebugDepthImage(const cv::Rect& search_region)
    // {
    //     try {
    //         if (!depth_received_ || current_depth_image_.empty()) {
    //             ROS_DEBUG_STREAM_THROTTLE(2.0, "Cannot publish debug depth image - depth not available");
    //             return;
    //         }

    //         // Convert depth image to BGR for visualization
    //         cv::Mat depth_visualization;
    //         cv::Mat normalized_depth;
            
    //         // Normalize depth values to 0-255 range for visualization
    //         double min_val, max_val;
    //         cv::minMaxLoc(current_depth_image_, &min_val, &max_val);
            
    //         if (max_val > min_val) {
    //             current_depth_image_.convertTo(normalized_depth, CV_8UC1, 255.0 / (max_val - min_val), -min_val * 255.0 / (max_val - min_val));
    //         } else {
    //             normalized_depth = cv::Mat::zeros(current_depth_image_.size(), CV_8UC1);
    //         }
            
    //         // Convert to BGR
    //         cv::cvtColor(normalized_depth, depth_visualization, cv::COLOR_GRAY2BGR);
            
    //         // Calculate the sampling point (center of search region)
    //         int cx = search_region.x + search_region.width / 2;
    //         int cy = search_region.y + search_region.height / 2;
            
    //         // Draw the search region rectangle
    //         cv::rectangle(depth_visualization, search_region, cv::Scalar(0, 255, 0), 2);
            
    //         // Draw the sampling point with a red circle
    //         cv::circle(depth_visualization, cv::Point(cx, cy), 5, cv::Scalar(0, 0, 255), -1);
    //         cv::circle(depth_visualization, cv::Point(cx, cy), 8, cv::Scalar(0, 0, 255), 2);
            
    //         // Add text with depth value and coordinates
    //         std::string depth_text;
    //         if (cx >= 0 && cy >= 0 && cx < current_depth_image_.cols && cy < current_depth_image_.rows) {
    //                 float depth_value = current_depth_image_.at<float>(cy, cx);
    //                 // Convert from raw scale to meters (divide by 1000)
    //                 depth_value = depth_value / 1000.0;
    //                 if (!std::isnan(depth_value) && depth_value > 0.1 && depth_value <= 50.0) {
    //                         std::ostringstream oss;
    //                         oss << std::fixed << std::setprecision(2) << depth_value;
    //                         depth_text = "Depth: " + oss.str() + "m";
    //                         } else {
    //                                 depth_text = "Depth: Invalid (" + std::to_string(depth_value) + ")";
    //                         }
    //         } else {
    //                 depth_text = "Depth: Out of bounds";
    //         }
            
    //         depth_text += " at (" + std::to_string(cx) + "," + std::to_string(cy) + ")";
            
    //         // Add text to image
    //         cv::putText(depth_visualization, depth_text, cv::Point(10, 30), 
    //                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
    //         cv::putText(depth_visualization, depth_text, cv::Point(10, 30), 
    //                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 0), 1);
            
    //         // Add depth range info
    //         std::ostringstream range_oss;
    //         range_oss << std::fixed << std::setprecision(2) << "Range: " << min_val << " to " << max_val << "m";
    //         std::string range_text = range_oss.str();
    //         cv::putText(depth_visualization, range_text, cv::Point(10, 60), 
    //                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);
    //         cv::putText(depth_visualization, range_text, cv::Point(10, 60), 
    //                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);
            
    //         // Add image size info
    //         std::string size_text = "Size: " + std::to_string(current_depth_image_.cols) + "x" + std::to_string(current_depth_image_.rows);
    //         cv::putText(depth_visualization, size_text, cv::Point(10, 90), 
    //                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);
    //         cv::putText(depth_visualization, size_text, cv::Point(10, 90), 
    //                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);

    //         cv_bridge::CvImage depth_msg;
    //         depth_msg.header.stamp = ros::Time::now();
    //         depth_msg.header.frame_id = "camera_frame";
    //         depth_msg.encoding = sensor_msgs::image_encodings::BGR8;
    //         depth_msg.image = depth_visualization;
    //         debug_depth_pub_.publish(depth_msg.toImageMsg());
            
    //         ROS_INFO_STREAM_THROTTLE(2.0, "Published debug depth image with sampling point at (" << cx << "," << cy << ")");
            
    //     } catch (cv_bridge::Exception& e) {
    //         ROS_WARN("Failed to publish debug depth image: %s", e.what());
    //     } catch (const std::exception& e) {
    //         ROS_WARN("Exception in publishDebugDepthImage: %s", e.what());
    //     }
    // }

    geometry_msgs::PolygonStamped rectToPolygonStamped(const cv::Rect& rect, const std::string& /*frame_id*/) {
        geometry_msgs::PolygonStamped poly;
        poly.header.stamp = ros::Time::now();
        poly.header.frame_id = "OurCar/Sensors/DepthCamera";
        geometry_msgs::Point32 p1, p2, p3, p4;
        p1.x = rect.x;             p1.y = rect.y;             p1.z = 0;
        p2.x = rect.x + rect.width; p2.y = rect.y;             p2.z = 0;
        p3.x = rect.x + rect.width; p3.y = rect.y + rect.height; p3.z = 0;
        p4.x = rect.x;             p4.y = rect.y + rect.height; p4.z = 0;
        poly.polygon.points.push_back(p1);
        poly.polygon.points.push_back(p2);
        poly.polygon.points.push_back(p3);
        poly.polygon.points.push_back(p4);
        return poly;
    }

    void maskOutRect(cv::Mat& depth_img, const cv::Rect& rect) {
        // Set depth to 0 (or NaN) in the bounding box region
        for (int y = rect.y; y < rect.y + rect.height && y < depth_img.rows; ++y) {
            for (int x = rect.x; x < rect.x + rect.width && x < depth_img.cols; ++x) {
                depth_img.at<float>(y, x) = 0.0f; // or NAN if you prefer
            }
        }
    }
};
int main(int argc, char** argv)
{
    ros::init(argc, argv, "car_detector");
    CarDetector detector;
    ros::spin();
    return 0;
}
