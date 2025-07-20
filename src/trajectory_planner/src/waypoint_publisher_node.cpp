// Publishes the next waypoint as a geometry_msgs/PoseStamped for navigation
#include <XmlRpcValue.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf/tf.h>
#include <vector>
#include <string>
#include <cmath>

namespace {
constexpr double kWaypointReachedDist = 1.0;  // meters
const std::string kFrameId = "world";
}

// Helper to robustly cast XmlRpcValue to double
inline double getXmlRpcNumberAsDouble(const XmlRpc::XmlRpcValue& value) {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        return static_cast<double>(value);
    } else if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        return static_cast<int>(value);
    } else if (value.getType() == XmlRpc::XmlRpcValue::TypeString) {
        try {
            return std::stod(static_cast<std::string>(value));
        } catch (...) {
            ROS_WARN("Could not convert string '%s' to double", static_cast<std::string>(value).c_str());
            return 0.0;
        }
    } else {
        ROS_WARN("Waypoint coordinate is not a number or string, defaulting to 0.0");
        return 0.0;
    }
}

// Loads waypoints from the ROS parameter server
std::vector<geometry_msgs::PoseStamped> loadWaypointsFromParam(const ros::NodeHandle& nh) {
    std::vector<geometry_msgs::PoseStamped> waypoints;
    XmlRpc::XmlRpcValue raw_waypoint_list;

    // Retrieve the 'waypoints' parameter (should be a list of [x, y] pairs)
    const std::string kWaypointsParam = "waypoints";
    if (!nh.getParam(kWaypointsParam, raw_waypoint_list)) {
        ROS_ERROR("Failed to get '%s' parameter.", kWaypointsParam.c_str());
        return waypoints;
    }
    if (raw_waypoint_list.getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ROS_ERROR("Parameter '%s' is not a list.", kWaypointsParam.c_str());
        return waypoints;
    }

    int num_waypoints = raw_waypoint_list.size();
    waypoints.reserve(num_waypoints);
    for (int waypoint_idx = 0; waypoint_idx < num_waypoints; ++waypoint_idx) {
        XmlRpc::XmlRpcValue& waypoint_entry = raw_waypoint_list[waypoint_idx];
        if (waypoint_entry.getType() != XmlRpc::XmlRpcValue::TypeArray || waypoint_entry.size() < 2) {
            ROS_WARN("Skipping invalid waypoint at index %d", waypoint_idx);
            continue;
        }
        double waypoint_x = getXmlRpcNumberAsDouble(waypoint_entry[0]);
        double waypoint_y = getXmlRpcNumberAsDouble(waypoint_entry[1]);
        double waypoint_yaw = 0.0;
        // Compute yaw to next waypoint (if available)
        if (waypoint_idx < num_waypoints - 1) {
            XmlRpc::XmlRpcValue& next_waypoint_entry = raw_waypoint_list[waypoint_idx + 1];
            if (next_waypoint_entry.getType() == XmlRpc::XmlRpcValue::TypeArray && next_waypoint_entry.size() >= 2) {
                double next_waypoint_x = getXmlRpcNumberAsDouble(next_waypoint_entry[0]);
                double next_waypoint_y = getXmlRpcNumberAsDouble(next_waypoint_entry[1]);
                waypoint_yaw = std::atan2(next_waypoint_y - waypoint_y, next_waypoint_x - waypoint_x);
            }
        }
        geometry_msgs::PoseStamped waypoint_pose;
        waypoint_pose.header.frame_id = kFrameId;
        waypoint_pose.header.stamp = ros::Time::now();
        waypoint_pose.pose.position.x = waypoint_x;
        waypoint_pose.pose.position.y = waypoint_y;
        waypoint_pose.pose.position.z = 0.0;
        waypoint_pose.pose.orientation = tf::createQuaternionMsgFromYaw(waypoint_yaw);
        waypoints.push_back(waypoint_pose);
    }
    return waypoints;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "waypoint_publisher");
    ros::NodeHandle nh;

    const std::string kNextWaypointTopic = "next_waypoint_p";
    const std::string kPathTopic = "waypoint_path";
    const std::string kAmclPoseTopic = "amcl_pose";

    ros::Publisher next_waypoint_pub = nh.advertise<geometry_msgs::PoseStamped>(kNextWaypointTopic, 1, true);
    ros::Publisher path_pub = nh.advertise<nav_msgs::Path>(kPathTopic, 1, true);

    geometry_msgs::PoseStamped robot_pose;
    bool robot_pose_valid = false;
    auto amcl_pose_callback = [&](const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
        robot_pose.header = msg->header;
        robot_pose.pose = msg->pose.pose;
        robot_pose_valid = true;
    };
    ros::Subscriber amcl_pose_sub = nh.subscribe<geometry_msgs::PoseWithCovarianceStamped>(kAmclPoseTopic, 1, amcl_pose_callback);

    ros::Rate publish_rate(1);  // 1 Hz

    // Load all waypoints at startup
    std::vector<geometry_msgs::PoseStamped> waypoints = loadWaypointsFromParam(nh);
    if (waypoints.empty()) {
        ROS_ERROR("No valid waypoints loaded. Exiting.");
        return 1;
    }
    size_t current_waypoint_idx = 0;

    // Publish the full route as a path once at startup
    nav_msgs::Path full_path_msg;
    full_path_msg.header.frame_id = kFrameId;
    full_path_msg.header.stamp = ros::Time::now();
    full_path_msg.poses = waypoints;
    path_pub.publish(full_path_msg);
    ROS_INFO_STREAM("Published full route as nav_msgs::Path with " << waypoints.size() << " waypoints");

    while (ros::ok()) {
        if (current_waypoint_idx < waypoints.size()) {
            geometry_msgs::PoseStamped current_waypoint = waypoints[current_waypoint_idx];
            current_waypoint.header.stamp = ros::Time::now();
            next_waypoint_pub.publish(current_waypoint);

            // Check if robot is close enough to the current waypoint
            if (robot_pose_valid) {
                double dx = current_waypoint.pose.position.x - robot_pose.pose.position.x;
                double dy = current_waypoint.pose.position.y - robot_pose.pose.position.y;
                double distance_to_waypoint = std::hypot(dx, dy);
                if (distance_to_waypoint < kWaypointReachedDist) {
                    ++current_waypoint_idx;
                    ROS_INFO_STREAM("Advancing to waypoint " << current_waypoint_idx << "/" << waypoints.size());
                }
            }
        } else {
            ROS_INFO_THROTTLE(5.0, "All waypoints reached.");
        }
        ros::spinOnce();
        publish_rate.sleep();
    }
    return 0;
}
