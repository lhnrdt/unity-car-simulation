#include <iomanip>                            
#include <sstream>
#include <opencv2/opencv.hpp>                
#include <sensor_msgs/image_encodings.h>
#include "perception/image_to_world_projector.h"  
#include "perception/traffic_light_image_classifier.h"
#include "perception/segmentation_detector.h"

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
  sync_->registerCallback(boost::bind(&SegmentationDetector::allImagesReceivedCallback, this, _1, _2, _3));
  // Publisher for detected lights and visualization
  lights_pub_ = nh_.advertise<communication::TrafficLights>(cfg.traffic_lights_topic, 1);
  vis_pub_ = it_.advertise(cfg_.visualization_topic, 1);
  // Throttle processing rate from configuration
  throttle_interval_ = ros::Duration(1.0 / cfg_.throttle_rate);
  last_process_time_ = ros::Time(0);
}

void SegmentationDetector::allImagesReceivedCallback(const sensor_msgs::ImageConstPtr& semantic_msg,
                                                        const sensor_msgs::ImageConstPtr& rgb_msg,
                                                        const sensor_msgs::ImageConstPtr& depth_msg) {
  // Throttle callback invocation
  ros::Time now = ros::Time::now();
  if ((now - last_process_time_) < throttle_interval_)
    return;
  last_process_time_ = now;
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
  findRegions(semantic_img, traffic_light_regions);

  if (traffic_light_regions.empty())
    return;

  // Sort regions by area in descending order to prioritize larger regions
  std::sort(traffic_light_regions.begin(), traffic_light_regions.end(),
            [](const cv::Rect& a, const cv::Rect& b) { return a.area() > b.area(); });

  // Process each traffic light region
  for (const auto& region : traffic_light_regions) {
    communication::TrafficLight tl_msg;
    if (processRegion(region, rgb_img, depth_img, semantic_img, annotated_image, tl_msg)) {
      traffic_light_msgs.lights.push_back(tl_msg);
    }
  }

  // Publish the lights message
  if (!traffic_light_msgs.lights.empty()) {
    lights_pub_.publish(traffic_light_msgs);

    // Publish the annotated image with detected regions
    cv_bridge::CvImage vis_msg;
    vis_msg.header.stamp = ros::Time::now();
    vis_msg.header.frame_id = "camera_frame";  // Adjust as needed
    vis_msg.encoding = sensor_msgs::image_encodings::BGR8;
    vis_msg.image = annotated_image;
    vis_pub_.publish(vis_msg.toImageMsg());
  }
}

bool SegmentationDetector::processRegion(const cv::Rect& region, const cv::Mat& rgb_img, const cv::Mat& depth_img,
                                          const cv::Mat& semantic_img, const cv::Mat& annotated_img,
                                          communication::TrafficLight& out_msg) {
  // scale and expand the region from semantic to RGB coords
  const auto scale = cv::Point2f(float(rgb_img.cols) / semantic_img.cols, float(rgb_img.rows) / semantic_img.rows);
  cv::Rect roi_rect(cvRound(region.x * scale.x), cvRound(region.y * scale.y), cvRound(region.width * scale.x),
                   cvRound(region.height * scale.y));

  // Ensure the region is within bounds
  if (roi_rect.empty())
    return false;

  // expand and clamp ROI via helper
  if (!expandROI(roi_rect, rgb_img.size()))
    return false;

  // Extract the region of interest from the RGB image
  cv::Mat roi = rgb_img(roi_rect);
  // Classify the traffic light state using the image classifier
  TrafficLightState current_state = ImageClassifier::classifyImage(roi_rect, depth_img, roi, cfg_);

  if (current_state.confidence < cfg_.min_confidence) {
    return false;  // Skip processing if confidence is below threshold
  }

  // Draw the rectangle on the annotated image
  drawRegion(roi_rect, annotated_img, current_state);

  // Build and populate the traffic-light message
  out_msg = buildTrafficLightMsg(roi_rect, current_state, depth_img);
  return true;
}

void SegmentationDetector::findRegions(const cv::Mat& semantic, std::vector<cv::Rect>& regions) const {

  // Create a mask for the traffic light class in the semantic image
  cv::Mat mask;
  static const cv::Scalar kTrafficLightSemanticColor(4, 235, 255);
  cv::inRange(semantic, kTrafficLightSemanticColor, kTrafficLightSemanticColor, mask);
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
bool SegmentationDetector::expandROI(cv::Rect& roi_rect, const cv::Size& img_size) const {
  const int dw = cvRound(roi_rect.width * cfg_.roi_width_expand);
  const int dh = cvRound(roi_rect.height * cfg_.roi_height_expand);
  roi_rect.x = std::max(0, roi_rect.x - dw / 2);
  roi_rect.y = std::max(0, roi_rect.y - dh / 2);
  roi_rect.width = std::min(img_size.width - roi_rect.x, roi_rect.width + dw);
  roi_rect.height = std::min(img_size.height - roi_rect.y, roi_rect.height + dh);
  return !roi_rect.empty();
}

// Construct a TrafficLight message using the ROI, classifier state, and optional depth image
communication::TrafficLight SegmentationDetector::buildTrafficLightMsg(const cv::Rect& roi_rect,
                                                                        const TrafficLightState& state,
                                                                        const cv::Mat& depth_img) const {
  communication::TrafficLight tl_msg;

  tl_msg.detected = true;
  tl_msg.state = state.state;
  tl_msg.confidence = state.confidence;
  // compute actual distance using depth image
  tl_msg.distance = state.distance;
  tl_msg.isNew = false;

  return tl_msg;
}

void SegmentationDetector::drawRegion(const cv::Rect& roi_rect, const cv::Mat& annotated_img,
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
  cv::rectangle(annotated_img, roi_rect, draw_color, 2);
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

  cv::putText(annotated_img, label, roi_rect.tl(), cv::FONT_HERSHEY_SIMPLEX, 0.5, draw_color, 1);
}

}  // namespace traffic_light

}  // namespace perception
