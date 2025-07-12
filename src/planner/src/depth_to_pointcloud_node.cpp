#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/CameraInfo.h>
#include <image_geometry/pinhole_camera_model.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

class DepthToPointCloudNode {
 public:
  DepthToPointCloudNode() : nh_("~") {
    // Initialize camera model
    camera_model_ = std::make_unique<image_geometry::PinholeCameraModel>();
    
    // Subscribe to depth image and camera info
    depth_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 
                               1, &DepthToPointCloudNode::depthCallback, this);
    camera_info_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/camera_info", 
                                     1, &DepthToPointCloudNode::cameraInfoCallback, this);
    
    // Advertise point cloud topic
    pointcloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("depth_camera_point_cloud", 1);
    
    ROS_INFO("Depth to PointCloud converter initialized");
  }

 private:
  void cameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
    camera_model_->fromCameraInfo(*msg);
    camera_info_received_ = true;
    ROS_INFO("Camera info received");
  }

  void depthCallback(const sensor_msgs::Image::ConstPtr& msg) {
    if (!camera_info_received_) {
      ROS_WARN_THROTTLE(5, "Waiting for camera info...");
      return;
    }

    try {
      // Convert ROS image to OpenCV format
      cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1);
      
      // Create point cloud
      pcl::PointCloud<pcl::PointXYZ> cloud;
      cloud.header.frame_id = "depth_camera_link";
      cloud.header.stamp = pcl_conversions::toPCL(msg->header.stamp);
      
      // Convert depth image to point cloud
      for (int v = 0; v < cv_ptr->image.rows; v++) {
        for (int u = 0; u < cv_ptr->image.cols; u++) {
          float depth = cv_ptr->image.at<uint16_t>(v, u) / 1000.0f;  // Convert mm to meters
          
          // Skip invalid depth values
          if (depth <= 0.1f || depth > 10.0f) continue;
          
          // Project pixel to 3D point
          cv::Point3d ray = camera_model_->projectPixelTo3dRay(cv::Point2d(u, v));
          cv::Point3d point = ray * depth;
          
          // Add point to cloud
          pcl::PointXYZ pcl_point;
          pcl_point.x = point.x;
          pcl_point.y = point.y;
          pcl_point.z = point.z;
          cloud.points.push_back(pcl_point);
        }
      }
      
      // Publish point cloud
      sensor_msgs::PointCloud2 cloud_msg;
      pcl::toROSMsg(cloud, cloud_msg);
      cloud_msg.header.frame_id = "depth_camera_link";
      cloud_msg.header.stamp = msg->header.stamp;
      pointcloud_pub_.publish(cloud_msg);
      
    } catch (cv_bridge::Exception& e) {
      ROS_ERROR("cv_bridge exception: %s", e.what());
    }
  }

  ros::NodeHandle nh_;
  ros::Subscriber depth_sub_;
  ros::Subscriber camera_info_sub_;
  ros::Publisher pointcloud_pub_;
  std::unique_ptr<image_geometry::PinholeCameraModel> camera_model_;
  bool camera_info_received_ = false;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "depth_to_pointcloud_node");
  DepthToPointCloudNode node;
  ros::spin();
  return 0;
} 