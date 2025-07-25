#pragma once
#include <geometry_msgs/PointStamped.h>
#include <tf2_ros/buffer.h>
#include <string>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PolygonStamped.h>
#include <opencv2/core.hpp>

namespace perception {

struct ProjectionResult {
    geometry_msgs::Point world_point;
    geometry_msgs::PolygonStamped bbox_poly;
};

class ImageToWorldProjector {
public:
    ImageToWorldProjector(); // No parameters needed

    // Projects a pixel and depth to a 3D point in the camera frame
    geometry_msgs::Point projectToCameraFrame(int u, int v, float depth) const;

    // Projects to world frame using TF
    ProjectionResult projectToWorld(
        const cv::Rect& bbox,
        float depth,
        const std::string& camera_frame,
        const std::string& world_frame,
        const ros::Time& stamp,
        tf2_ros::Buffer& tf_buffer) const;

private:
    static constexpr float fx_ = 240.0f;
    static constexpr float fy_ = 240.0f;
    static constexpr float cx_ = 320.0f;
    static constexpr float cy_ = 240.0f;
};

} // namespace perception 