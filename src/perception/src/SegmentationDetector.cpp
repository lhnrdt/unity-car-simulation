#include "perception/SegmentationDetector.h"
#include <sensor_msgs/image_encodings.h>
#include <iomanip>
#include <opencv2/opencv.hpp>
#include <sstream>
#include "perception/TrafficLightImageClassifier.h"
#include "perception/ImageToWorldProjector.h"

namespace perception {
namespace traffic_light {

SegmentationDetector::SegmentationDetector(const Config& cfg, const ros::NodeHandle& nh)
    : cfg_(cfg), nh_(nh), it_(nh_) {
  // Subscribe to semantic, RGB, and depth streams
  semantic_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, cfg.semantic_topic, 1);
  rgb_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, cfg.rgb_left_topic, 1);
  depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::Image>>(nh_, cfg.depth_topic, 1);
  // Synchronize the image streams
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), *semantic_sub_, *rgb_sub_,
                                                                      *depth_sub_);
  sync_->registerCallback(boost::bind(&SegmentationDetector::all_images_received_callback, this, _1, _2, _3));
  // Publisher for detected lights and visualization
  lights_pub_ = nh_.advertise<communication::TrafficLights>(cfg.traffic_lights_topic, 1);
  vis_pub_ = it_.advertise("vis_img", 1);
  // Throttle processing rate from configuration
  throttle_interval_ = ros::Duration(1.0 / cfg_.throttle_rate);
  last_process_time_ = ros::Time(0);
}

void SegmentationDetector::all_images_received_callback(const sensor_msgs::ImageConstPtr& semantic_msg,
                                                        const sensor_msgs::ImageConstPtr& rgb_msg,
                                                        const sensor_msgs::ImageConstPtr& depth_msg) {
  // Throttle callback invocation
  ros::Time now = ros::Time::now();
  if ((now - last_process_time_) < throttle_interval_)
    return;
  last_process_time_ = now;

  ROS_WARN("HELLO!");

  // Convert ROS images to OpenCV format
  // semantic camera publishes color-coded segmentation (BGR8)
  cv::Mat semantic_img = cv_bridge::toCvCopy(semantic_msg, sensor_msgs::image_encodings::BGR8)->image;
  cv::Mat rgb_img = cv_bridge::toCvCopy(rgb_msg, sensor_msgs::image_encodings::BGR8)->image;
  cv::Mat depth_img = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;

  // dispatch to processing function with OpenCV images
  process(depth_img, rgb_img, semantic_img);
}

void SegmentationDetector::process(cv::Mat& depth_img, cv::Mat& rgb_img, cv::Mat& semantic_img) {
  std::vector<cv::Rect> traffic_light_regions;
  communication::TrafficLights traffic_light_msgs;

  cv::Mat annotated_image = rgb_img.clone();

  // Find traffic light regions in the semantic image
  find_regions(semantic_img, traffic_light_regions);

  if (traffic_light_regions.empty())
    return;

  // Sort regions by area in descending order to prioritize larger regions
  std::sort(traffic_light_regions.begin(), traffic_light_regions.end(),
            [](const cv::Rect& a, const cv::Rect& b) { return a.area() > b.area(); });

  // Process each traffic light region
  for (const auto& region : traffic_light_regions) {
    communication::TrafficLight tl_msg;
    if (process_region(region, rgb_img, depth_img, semantic_img, annotated_image, tl_msg)) {
      traffic_light_msgs.lights.push_back(tl_msg);
    }
  }

  // Publish the lights message
  lights_pub_.publish(traffic_light_msgs);

  // Publish the annotated image with detected regions
  cv_bridge::CvImage vis_msg;
  vis_msg.header.stamp = ros::Time::now();
  vis_msg.header.frame_id = "camera_frame";  // Adjust as needed
  vis_msg.encoding = sensor_msgs::image_encodings::BGR8;
  vis_msg.image = annotated_image;
  vis_pub_.publish(vis_msg.toImageMsg());
}

bool SegmentationDetector::process_region(const cv::Rect& region, const cv::Mat& rgb_img, const cv::Mat& depth_img,
                                          const cv::Mat& semantic_img, const cv::Mat& annotated_img,
                                          communication::TrafficLight& out_msg) {
  // scale and expand the region from semantic to RGB coords
  const auto scale = cv::Point2f(float(rgb_img.cols) / semantic_img.cols, float(rgb_img.rows) / semantic_img.rows);
  cv::Rect roiRect(cvRound(region.x * scale.x), cvRound(region.y * scale.y), cvRound(region.width * scale.x),
                   cvRound(region.height * scale.y));

  // Ensure the region is within bounds
  if (roiRect.empty())
    return false;

  // expand and clamp ROI via helper
  if (!expand_roi(roiRect, rgb_img.size()))
    return false;

  // Extract the region of interest from the RGB image
  cv::Mat roi = rgb_img(roiRect);
  // Classify the traffic light state using the image classifier
  TrafficLightState current_state = ImageClassifier::classify_image(roi, cfg_);

  // Discard low-confidence classifications based on config
  if (current_state.confidence < cfg_.min_confidence)
    return false;

  // calculate distance
  current_state.distance = ImageClassifier::compute_distance(roiRect, depth_img, cfg_);

  // Draw the rectangle on the annotated image
  draw_region(roiRect, annotated_img, current_state);

  // Build and populate the traffic-light message
  out_msg = build_traffic_light_msg(roiRect, current_state, depth_img);
  return true;
}

void SegmentationDetector::find_regions(const cv::Mat& semantic, std::vector<cv::Rect>& regions) const {

  // Create a mask for the traffic light class in the semantic image
  cv::Mat mask;
  cv::inRange(semantic, cv::Scalar(4, 235, 255), cv::Scalar(4, 235, 255), mask);
  if (cv::countNonZero(mask) < cfg_.pixel_threshold) {
    return;
  }

  // Find contours in the mask
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  // Filter contours based on area and convert to bounding rectangles
  for (const auto& c : contours) {
    cv::Rect r = cv::boundingRect(c);
    if (r.area() > cfg_.pixel_threshold) {
      regions.push_back(r);
    }
  }
}

// Helper to expand ROI by configured fractions and clamp to image bounds.
// Returns false if the expanded ROI is empty.
bool SegmentationDetector::expand_roi(cv::Rect& roiRect, const cv::Size& imgSize) const {
  const int dw = cvRound(roiRect.width * cfg_.roi_width_expand);
  const int dh = cvRound(roiRect.height * cfg_.roi_height_expand);
  roiRect.x = std::max(0, roiRect.x - dw / 2);
  roiRect.y = std::max(0, roiRect.y - dh / 2);
  roiRect.width = std::min(imgSize.width - roiRect.x, roiRect.width + dw);
  roiRect.height = std::min(imgSize.height - roiRect.y, roiRect.height + dh);
  return !roiRect.empty();
}

// Construct a TrafficLight message using the ROI, classifier state, and optional depth image
communication::TrafficLight SegmentationDetector::build_traffic_light_msg(const cv::Rect& roiRect,
                                                                          const TrafficLightState& state,
                                                                          const cv::Mat& depth_img) const {
  communication::TrafficLight tl_msg;

  tl_msg.detected = true;
  tl_msg.state = state.state;
  tl_msg.confidence = state.confidence;
  // compute actual distance using depth image
  tl_msg.distance = state.distance;
  tl_msg.isNew = false;

  // Add projection to world
 /*static perception::ImageToWorldProjector projector;
  auto proj_result = projector.projectToWorld(
      roiRect, state.distance,
      "OurCar/Sensors/DepthCamera, "world",
      ros::Time::now(), tf_buffer_ // Make sure tf_buffer_ is accessible here
  );
  tl_msg.position = proj_result.world_point;
  tl_msg.bbox = proj_result.bbox_poly;*/

  return tl_msg;
}

void SegmentationDetector::draw_region(const cv::Rect& roiRect, const cv::Mat& annotated_img,
                                       const TrafficLightState& state) const {
  // choose draw color and label based on light state
  cv::Scalar draw_color;
  std::string label;
  switch (state.state) {
    case communication::TrafficLight::RED:
      draw_color = cv::Scalar(0, 0, 255);
      label = "RED";
      break;
    case communication::TrafficLight::YELLOW:
      draw_color = cv::Scalar(0, 255, 255);
      label = "YELLOW";
      break;
    case communication::TrafficLight::GREEN:
      draw_color = cv::Scalar(0, 255, 0);
      label = "GREEN";
      break;
    default:
      draw_color = cv::Scalar(255, 255, 255);
      label = "UNKNOWN";
  }
  cv::rectangle(annotated_img, roiRect, draw_color, 2);
  // Add confidence percentage to the label
  label += " (" + std::to_string(int(state.confidence * 100)) + "%)";

  // add distance if available
  if (state.distance >= 0.0f) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1) << state.distance << "m";
    label += " - " + oss.str();
  } else {
    label += " - N/A m";
  }

  cv::putText(annotated_img, label, roiRect.tl(), cv::FONT_HERSHEY_SIMPLEX, 0.5, draw_color, 1);
}

}  // namespace traffic_light

}  // namespace perception
