#pragma once
#include <ros/ros.h>
#include <string>


namespace perception {
namespace traffic_light {
struct Config {
  // Mode
  bool use_semantic;

  // Segmentation thresholds
  int pixel_threshold;
  float min_confidence;
  // Traffic light detection confidence threshold
  float detection_confidence;

  // Depth‐mode thresholds
  float area_change_threshold;
  float min_distance;
  float max_distance;
  // Traffic light size thresholds (meters)
  float min_traffic_light_height;
  float max_traffic_light_height;
  float min_traffic_light_width;
  float max_traffic_light_width;

  // Traffic light size thresholds (pixels)
  int min_height_pix;      // minimum traffic light height (pix)
  int max_height_pix;      // maximum traffic light height (pix)
  int min_width_pix;       // minimum traffic light width (pix)
  int max_width_pix;       // maximum traffic light width (pix)
  float min_aspect_ratio;  // minimum traffic light aspect ratio (height/width)
  float max_aspect_ratio;  // maximum traffic light aspect ratio (height/width)

  // Traffic light search parameters
  float top_percent;          // relative height of window where traffic lights are searched
  float side_percent;         // relative width that is discarded for traffic light search (left & right)
  float min_corner_quality;   // sensitivity of the Harrison corner detection
  float max_depth_deviation;  // max allowed depth deviation of each traffic light pixel wrt to the center (m)
  float depth_deviation_tol;  // Fraction of pixels allowed to exceed the max depth deviation threshold

  // ROI expansion fractions
  float roi_width_expand;
  float roi_height_expand;

  // Topic names (optional to override)
  std::string semantic_topic;
  std::string depth_topic;
  std::string rgb_left_topic;
  std::string rgb_right_topic;
  std::string camera_info_depth_topic;
  std::string camera_info_left_topic;
  std::string camera_info_right_topic;
  std::string traffic_lights_topic;
  std::string visualization_topic;

  // Depth image crop ratios for focused processing
  float depth_crop_top_ratio;
  float depth_crop_side_ratio;
  // Baseline for stereo remapping (same units as configured depth image, e.g. mm)
  float stereo_baseline;
  // Processing throttle rate in Hz (optional)
  float throttle_rate;

  // Classifier sensitivity parameters
  float sensitivity_factor;        // factor to adjust classifier sensitivity
  float epsilon;                   // small value to avoid division by zero
  float yellow_confidence_factor;  // factor to adjust yellow confidence

  // Load ALL params from the ~ namespace
  static Config fromRos(const ros::NodeHandle& nh) {
    Config c;
    nh.param("use_semantic", c.use_semantic, true);
    nh.param("pixel_threshold", c.pixel_threshold, 10);
    nh.param("min_confidence", c.min_confidence, 0.35f);
    nh.param("detection_confidence", c.detection_confidence, 0.5f);
    nh.param("area_change_threshold", c.area_change_threshold, 0.5f);
    nh.param("min_distance", c.min_distance, 1.5f);
    nh.param("max_distance", c.max_distance, 150.0f);
    nh.param("roi_width_expand", c.roi_width_expand, 0.5f);
    nh.param("roi_height_expand", c.roi_height_expand, 0.1f);
    nh.param("min_traffic_light_height", c.min_traffic_light_height, 1.5f);
    nh.param("max_traffic_light_height", c.max_traffic_light_height, 2.0f);
    nh.param("min_traffic_light_width", c.min_traffic_light_width, 0.35f);
    nh.param("max_traffic_light_width", c.max_traffic_light_width, 0.65f);
    nh.param("min_height_pix", c.min_height_pix, 10);        // minimum traffic light height (pix)
    nh.param("max_height_pix", c.max_height_pix, 50);        // maximum traffic light height (pix)
    nh.param("min_width_pix", c.min_width_pix, 4);           // minimum traffic light width (pix)
    nh.param("max_width_pix", c.max_width_pix, 20);          // maximum traffic light width (pix)
    nh.param("min_aspect_ratio", c.min_aspect_ratio, 2.8f);  // minimum traffic light aspect ratio (height/width)
    nh.param("max_aspect_ratio", c.max_aspect_ratio, 4.5f);  // maximum traffic light aspect ratio (height/width)
    nh.param("semantic_topic", c.semantic_topic,
             std::string("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw"));
    nh.param("depth_topic", c.depth_topic, std::string("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw"));
    nh.param("rgb_left_topic", c.rgb_left_topic,
             std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw"));
    nh.param("rgb_right_topic", c.rgb_right_topic,
             std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw"));
    nh.param("camera_info_depth_topic", c.camera_info_depth_topic,
             std::string("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info"));
    nh.param("camera_info_left_topic", c.camera_info_left_topic,
             std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/camera_info"));
    nh.param("camera_info_right_topic", c.camera_info_right_topic,
             std::string("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/camera_info"));
    nh.param("visualization_topic", c.visualization_topic, std::string("/perception/visualization"));
    nh.param("traffic_lights_topic", c.traffic_lights_topic, std::string("/perception/traffic_lights"));
    nh.param("throttle_rate", c.throttle_rate, 10.0f);
    nh.param("depth_crop_top_ratio", c.depth_crop_top_ratio, 0.45f);
    nh.param("depth_crop_side_ratio", c.depth_crop_side_ratio, 0.3f);
    nh.param("stereo_baseline", c.stereo_baseline, 400.0f);
    nh.param("top_percent", c.top_percent, 0.45f);  // relative height of window where traffic lights are searched
    nh.param("side_percent", c.side_percent,
             0.3f);  // relative width that is discarded for traffic light search (left & right)
    nh.param("min_corner_quality", c.min_corner_quality, 0.00005f);  // sensitivity of the Harrison corner detection
    nh.param("max_depth_deviation", c.max_depth_deviation,
             0.35f);  // max allowed depth deviation of each traffic light pixel wrt to the center (m)
    nh.param("depth_deviation_tol", c.depth_deviation_tol,
             0.1f);  // Fraction of pixels allowed to exceed the max depth deviation threshold
    // Classifier sensitivity parameters
    nh.param("sensitivity_factor", c.sensitivity_factor, 10.0f);
    nh.param("epsilon", c.epsilon, 1e-6f);
    nh.param("yellow_confidence_factor", c.yellow_confidence_factor, 0.99f);
    return c;
  }
};
}  // namespace traffic_light
}  // namespace perception