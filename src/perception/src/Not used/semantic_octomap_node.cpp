#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/PointCloud2.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <octomap/octomap.h>
#include <octomap/ColorOcTree.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>

using namespace message_filters;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

class SemanticColorOctoMapper {
public:
    SemanticColorOctoMapper(ros::NodeHandle& nh)
        : tf_listener_(tf_buffer_) {

        // Parameters
        double resolution;
        std::string frame_id;
        nh.param("resolution", resolution, 0.2);
        nh.param("frame_id", frame_id, std::string("world"));
        frame_id_ = frame_id;

        tree_ = std::make_shared<octomap::ColorOcTree>(resolution);
        tree_->setProbHit(0.7);
        tree_->setProbMiss(0.4);
        tree_->setClampingThresMin(0.12);
        tree_->setClampingThresMax(0.97);

        // Publishers
        octo_pub_ = nh.advertise<octomap_msgs::Octomap>("semantic_colored_octomap", 1);

        // Subscribers
        sub_label_.subscribe(nh, "/perception/semantic_labels", 1);
        sub_info_.subscribe(nh, "/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/camera_info", 1);
        sub_cloud_.subscribe(nh, "/perception/pcl/points", 1);

        using SyncPolicy = sync_policies::ApproximateTime<
            sensor_msgs::Image, sensor_msgs::CameraInfo, sensor_msgs::PointCloud2>;
        sync_ = std::make_shared<Synchronizer<SyncPolicy>>(SyncPolicy(10), sub_label_, sub_info_, sub_cloud_);
        sync_->registerCallback(boost::bind(&SemanticColorOctoMapper::callback, this, _1, _2, _3));

        ROS_INFO("SemanticColorOctoMapper initialized.");
    }

private:
    void callback(const sensor_msgs::ImageConstPtr& label_msg,
                  const sensor_msgs::CameraInfoConstPtr& info_msg,
                  const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        sensor_msgs::PointCloud2 cloud_tf;
        if (!transformCloud(cloud_msg, cloud_tf)) return;

        cv::Mat label_image = cv_bridge::toCvShare(label_msg, "mono8")->image;

        // Intrinsics
        const double fx = info_msg->K[0], fy = info_msg->K[4];
        const double cx = info_msg->K[2], cy = info_msg->K[5];

        PointCloud::Ptr pcl_cloud(new PointCloud);
        pcl::fromROSMsg(cloud_tf, *pcl_cloud);

        int valid_points = 0;
        for (const auto& pt : pcl_cloud->points) {
            if (pt.z <= 0 || !std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;

            int u = static_cast<int>((fx * pt.x) / pt.z + cx);
            int v = static_cast<int>((fy * pt.y) / pt.z + cy);

            if (u < 0 || v < 0 || u >= label_image.cols || v >= label_image.rows) continue;

            uint8_t label = label_image.at<uchar>(v, u);
            if (label == 255) continue;  // unknown

            octomap::point3d point(pt.x, pt.y, pt.z);
            tree_->updateNode(point, true);  // mark occupied

            octomap::ColorOcTreeNode* node = tree_->search(point);
            if (node) {
                const auto color = getColorForLabel(label);
                node->setColor(color[0], color[1], color[2]);
            }

            valid_points++;
        }

        tree_->updateInnerOccupancy();
        ROS_INFO_THROTTLE(1.0, "Integrated %d semantic points with color", valid_points);
        publishOctomap();
    }

    std::array<uint8_t, 3> getColorForLabel(uint8_t label) const {
    switch (label) {
        case 0: return {128, 128, 128};  // Road (gray)
        case 1: return {255, 0, 0};      // Car (red)
        case 2: return {255, 235, 4};    // Traffic Light (yellow)
        case 3: return {0, 0, 0};        // Not Drivable (black)
        default: return {255, 255, 255}; // Unknown (white)
    }
}

    bool transformCloud(const sensor_msgs::PointCloud2ConstPtr& cloud_in, sensor_msgs::PointCloud2& cloud_out) {
        if (cloud_in->header.frame_id == frame_id_) {
            cloud_out = *cloud_in;
            return true;
        }

        try {
            if (!tf_buffer_.canTransform(frame_id_, cloud_in->header.frame_id, ros::Time(0), ros::Duration(1.0))) {
                ROS_WARN_THROTTLE(1.0, "TF lookup failed: %s -> %s", cloud_in->header.frame_id.c_str(), frame_id_.c_str());
                return false;
            }
            tf_buffer_.transform(*cloud_in, cloud_out, frame_id_);
            return true;
        } catch (tf2::TransformException& ex) {
            ROS_WARN_THROTTLE(1.0, "TF transform exception: %s", ex.what());
            return false;
        }
    }

    void publishOctomap() {
        if (tree_->size() == 0) {
            ROS_WARN_THROTTLE(2.0, "Tree is empty — nothing to publish.");
            return;
        }

        octomap_msgs::Octomap msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = frame_id_;

        if (octomap_msgs::binaryMapToMsg(*tree_, msg)) {
            msg.id = "ColorOcTree";
            msg.binary = true;
            octo_pub_.publish(msg);
            ROS_INFO_THROTTLE(2.0, "Published colored semantic octomap (%zu nodes)", tree_->size());
        } else {
            ROS_ERROR("Failed to serialize colored octree.");
        }
    }

    // TF and octree
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    std::string frame_id_;
    std::shared_ptr<octomap::ColorOcTree> tree_;

    // ROS interface
    ros::Publisher octo_pub_;
    message_filters::Subscriber<sensor_msgs::Image> sub_label_;
    message_filters::Subscriber<sensor_msgs::CameraInfo> sub_info_;
    message_filters::Subscriber<sensor_msgs::PointCloud2> sub_cloud_;
    std::shared_ptr<Synchronizer<sync_policies::ApproximateTime<
        sensor_msgs::Image,
        sensor_msgs::CameraInfo,
        sensor_msgs::PointCloud2>>> sync_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "semantic_colored_octomap_node");
    ros::NodeHandle nh("~");
    SemanticColorOctoMapper mapper(nh);
    ros::spin();
    return 0;
}

