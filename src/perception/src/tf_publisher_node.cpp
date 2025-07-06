#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>

class TFPublisherNode
{
private:
    ros::NodeHandle nh_;
    tf2_ros::StaticTransformBroadcaster static_broadcaster_;
    std::vector<geometry_msgs::TransformStamped> static_transforms_;

public:
    TFPublisherNode() : nh_("~")
    {
        // Create all transforms
        createTransforms();
        
        // Publish all transforms
        publishTransforms();
        
        ROS_INFO("TF Publisher Node initialized and transforms published");
    }

private:
    void createTransforms()
    {
        // Transform from INS to Center (nominal center)
        // INS is 0.718m above ground, center is at ground level
        geometry_msgs::TransformStamped tf_center = createTransform(
            "OurCar/INS",
            "OurCar/Center",
            0.0, 0.0, -0.7180116,  // translation [x, y, z]
            0.0, 0.0, 0.0, 1.0     // quaternion [x, y, z, w]
        );
        static_transforms_.push_back(tf_center);
        
        // Transform from Center to Sensor Base
        // Sensors are 0.82m forward and 1.269m up from center
        geometry_msgs::TransformStamped tf_sensor_base = createTransform(
            "OurCar/Center",
            "OurCar/Sensors/SensorBase",
            0.8199998, 0.0, 1.269,  // translation
            0.0, 0.0, 0.0, 1.0      // quaternion
        );
        static_transforms_.push_back(tf_sensor_base);
        
        // Camera rotation quaternion (from launch file)
        // This rotates from ROS camera convention to vehicle convention
        double camera_quat_x = 0.5;
        double camera_quat_y = -0.5;
        double camera_quat_z = 0.5;
        double camera_quat_w = -0.5;
        
        // Segmentation Camera
        geometry_msgs::TransformStamped tf_seg_camera = createTransform(
            "OurCar/Sensors/SensorBase",
            "OurCar/Sensors/SegCamera",
            0.0, 0.0, 0.0,  // translation
            camera_quat_x, camera_quat_y, camera_quat_z, camera_quat_w
        );
        static_transforms_.push_back(tf_seg_camera);
        
        // Depth Camera
        geometry_msgs::TransformStamped tf_depth_camera = createTransform(
            "OurCar/Sensors/SensorBase",
            "OurCar/Sensors/DepthCamera",
            0.0, 0.0, 0.0,  // translation
            camera_quat_x, camera_quat_y, camera_quat_z, camera_quat_w
        );
        static_transforms_.push_back(tf_depth_camera);
        
        // RGB Camera Left (0.2m to the left)
        geometry_msgs::TransformStamped tf_rgb_left = createTransform(
            "OurCar/Sensors/SensorBase",
            "OurCar/Sensors/RGBCameraLeft",
            0.0, 0.2, 0.0,  // translation
            camera_quat_x, camera_quat_y, camera_quat_z, camera_quat_w
        );
        static_transforms_.push_back(tf_rgb_left);
        
        // RGB Camera Right (0.2m to the right)
        geometry_msgs::TransformStamped tf_rgb_right = createTransform(
            "OurCar/Sensors/SensorBase",
            "OurCar/Sensors/RGBCameraRight",
            0.0, -0.2, 0.0,  // translation
            camera_quat_x, camera_quat_y, camera_quat_z, camera_quat_w
        );
        static_transforms_.push_back(tf_rgb_right);
    }
    
    geometry_msgs::TransformStamped createTransform(
        const std::string& parent_frame,
        const std::string& child_frame,
        double tx, double ty, double tz,
        double qx, double qy, double qz, double qw)
    {
        geometry_msgs::TransformStamped transform;
        
        // Header
        transform.header.stamp = ros::Time::now();
        transform.header.frame_id = parent_frame;
        transform.child_frame_id = child_frame;
        
        // Translation
        transform.transform.translation.x = tx;
        transform.transform.translation.y = ty;
        transform.transform.translation.z = tz;
        
        // Rotation (quaternion)
        transform.transform.rotation.x = qx;
        transform.transform.rotation.y = qy;
        transform.transform.rotation.z = qz;
        transform.transform.rotation.w = qw;
        
        return transform;
    }
    
    void publishTransforms()
    {
        static_broadcaster_.sendTransform(static_transforms_);
        ROS_INFO("Published %zu static transforms", static_transforms_.size());
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "tf_publisher_node");
    
    try
    {
        TFPublisherNode tf_publisher;
        ros::spin();
    }
    catch (const std::exception& e)
    {
        ROS_ERROR("TF Publisher Node error: %s", e.what());
        return 1;
    }
    
    return 0;
}
