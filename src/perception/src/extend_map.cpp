#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/PointStamped.h>
#include <vector>

class MapWithCarsOverlay {
public:
    MapWithCarsOverlay() : tf_listener_(tf_buffer_) {
        ros::NodeHandle nh;
        map_sub_ = nh.subscribe("/projected_map", 1, &MapWithCarsOverlay::mapCallback, this);
        car_depth_sub_ = nh.subscribe("/perception/carDetection/masked_depth_car", 1, &MapWithCarsOverlay::carDepthCallback, this);
        cam_info_sub_ = nh.subscribe("/perception/carDetection/camera_info", 1, &MapWithCarsOverlay::cameraInfoCallback, this);
        pub_ = nh.advertise<nav_msgs::OccupancyGrid>("maps/extended_map", 1);
    }

    void cameraInfoCallback(const sensor_msgs::CameraInfoConstPtr& msg) {
        cam_info_ = *msg;
        has_cam_info_ = true;
    }

    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        latest_map_ = *msg;
        publishOverlay();
    }

    void carDepthCallback(const sensor_msgs::ImageConstPtr& msg) {
        latest_car_depth_ = *msg;
        publishOverlay();
    }

    void publishOverlay() {
        if (latest_map_.data.empty() || !has_cam_info_ || latest_car_depth_.data.empty()) return;

        nav_msgs::OccupancyGrid overlay = latest_map_; // Copy static map

        // Convert depth image to OpenCV
        cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(boost::make_shared<sensor_msgs::Image>(latest_car_depth_), sensor_msgs::image_encodings::TYPE_16UC1);
        const cv::Mat& depth_img = cv_ptr->image;

        // Camera intrinsics
        double fx = cam_info_.K[0];
        double fy = cam_info_.K[4];
        double cx = cam_info_.K[2];
        double cy = cam_info_.K[5];

        std::string camera_frame = latest_car_depth_.header.frame_id;
        std::string map_frame = overlay.header.frame_id;

        for (int v = 0; v < depth_img.rows; ++v) {
            for (int u = 0; u < depth_img.cols; ++u) {
                uint16_t d = depth_img.at<uint16_t>(v, u);
                if (d == 0) continue; // skip non-car pixels

                // Back-project to 3D (in meters)
                double z = d / 1000.0;
                double x = (u - cx) * z / fx;
                double y = (v - cy) * z / fy;

                geometry_msgs::PointStamped pt_cam, pt_map;
                pt_cam.header.frame_id = camera_frame;
                pt_cam.header.stamp = latest_car_depth_.header.stamp;
                pt_cam.point.x = x;
                pt_cam.point.y = y;
                pt_cam.point.z = z;

                try {
                    tf_buffer_.transform(pt_cam, pt_map, map_frame, ros::Duration(0.1));
                    // Project to 2D map
                    int mx = (pt_map.point.x - overlay.info.origin.position.x) / overlay.info.resolution;
                    int my = (pt_map.point.y - overlay.info.origin.position.y) / overlay.info.resolution;
                    if (mx >= 0 && mx < (int)overlay.info.width && my >= 0 && my < (int)overlay.info.height) {
                        int idx = my * overlay.info.width + mx;
                        overlay.data[idx] = 100;
                    }
                } catch (tf2::TransformException& ex) {
                    ROS_WARN_THROTTLE(1.0, "TF transform failed: %s", ex.what());
                }
            }
        }
        pub_.publish(overlay);
    }

private:
    ros::Subscriber map_sub_, car_depth_sub_, cam_info_sub_;
    ros::Publisher pub_;
    nav_msgs::OccupancyGrid latest_map_;
    sensor_msgs::Image latest_car_depth_;
    sensor_msgs::CameraInfo cam_info_;
    bool has_cam_info_ = false;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "map_with_cars_overlay");
    MapWithCarsOverlay node;
    ros::spin();
    return 0;
}