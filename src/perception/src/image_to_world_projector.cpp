#include "perception/image_to_world_projector.h"
#include <string> 
#include <opencv2/core.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/Point32.h>


namespace perception {

ImageToWorldProjector::ImageToWorldProjector() {}

geometry_msgs::Point ImageToWorldProjector::projectToCameraFrame(int u, int v, float depth) const {
    geometry_msgs::Point pt;
    pt.x = (u - kCx) * depth / kFx;
    pt.y = (v - kCy) * depth / kFy;
    pt.z = depth;
    return pt;
}

ProjectionResult ImageToWorldProjector::projectToWorld(
    const cv::Rect& bbox,
    float depth,
    const std::string& camera_frame,
    const std::string& world_frame,
    const ros::Time& stamp,
    tf2_ros::Buffer& tf_buffer) const
{
    // Center pixel
    int cx_pix = bbox.x + bbox.width / 2;
    int cy_pix = bbox.y + bbox.height / 2;

    // Project to camera frame
    geometry_msgs::PointStamped point_cam, point_world;
    point_cam.header.frame_id = camera_frame;
    point_cam.header.stamp = stamp;
    point_cam.point = projectToCameraFrame(cx_pix, cy_pix, depth);

    try {
        tf_buffer.transform(point_cam, point_world, world_frame, ros::Duration(0.1));
    } catch (tf2::TransformException&) {
        point_world = point_cam; // fallback
    }

    // Build polygon
    geometry_msgs::PolygonStamped poly;
    poly.header.stamp = stamp;
    poly.header.frame_id = camera_frame;
    geometry_msgs::Point32 p1, p2, p3, p4;
    p1.x = bbox.x;                  p1.y = bbox.y;                  p1.z = 0;
    p2.x = bbox.x + bbox.width;     p2.y = bbox.y;                  p2.z = 0;
    p3.x = bbox.x + bbox.width;     p3.y = bbox.y + bbox.height;    p3.z = 0;
    p4.x = bbox.x;                  p4.y = bbox.y + bbox.height;    p4.z = 0;
    poly.polygon.points = {p1, p2, p3, p4};

    return {point_world.point, poly};
}

} // namespace perception 