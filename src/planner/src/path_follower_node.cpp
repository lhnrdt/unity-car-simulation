#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf/transform_listener.h>
#include <vector>

class PathFollowerNode {
 public:
  PathFollowerNode() : nh_("~"), ac_("move_base", true) {
    // Initialize the action client
    ROS_INFO("Waiting for move_base action server...");
    ac_.waitForServer();
    ROS_INFO("Move base action server connected!");

    // Initialize TF listener
    tf_listener_ = std::make_unique<tf::TransformListener>();

    // Define the path waypoints (you can modify these)
    // Format: [x, y, yaw_angle_in_radians]
    waypoints_ = {
      {- 56.1, 45.8, 0.8},     // Move north
      { 122.4, 52.5, 0.8},	// Move east
      { 122.4,  3.4, 0.8},     // Move south
      { 229.3,  3.4, 0.8},     // Move east again
      { 221.6, 45.8, 0.8},     // Move north
      {  46.0, 52.5, 0.8},	// Move west
      {  46.0,  3.4, 0.8},	// Move south
      {- 62.8,  3.4, 0.8},	// Move west again
      {- 62.8,-12.3, 0.8}	// Move to Goal
    };
0	-62.8	-12.3	0.8	start
1	-62.8	 52.5	0.8	up left
2	122.4	 52.5	0.8	up mid-right
3	122.4	  3.4	0.8	down mid-right
4	229.3	  3.4	0.8	down right
5	229.3	 52.5	0.8	up right
6	 46.0	 52.5	0.8	up mid-left
7	 46.0	  3.4	0.8	down mid-left
8	-62.8	  3.4	0.8	down left
9	-62.8	-12.3	0.8	end

    current_waypoint_index_ = 0;
    path_completed_ = false;

    // Start the path following
    ROS_INFO("Starting path following...");
    sendNextGoal();
  }

  void run() {
    ros::Rate rate(10);  // 10 Hz

    while (ros::ok() && !path_completed_) {
      // Check if current goal is completed
      if (ac_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
        ROS_INFO("Waypoint %d reached!", current_waypoint_index_);
        current_waypoint_index_++;
        
        if (current_waypoint_index_ >= waypoints_.size()) {
          ROS_INFO("Path completed!");
          path_completed_ = true;
        } else {
          sendNextGoal();
        }
      } else if (ac_.getState() == actionlib::SimpleClientGoalState::ABORTED) {
        ROS_WARN("Failed to reach waypoint %d, trying again...", current_waypoint_index_);
        sendNextGoal();
      }

      ros::spinOnce();
      rate.sleep();
    }
  }

 private:
  void sendNextGoal() {
    if (current_waypoint_index_ >= waypoints_.size()) {
      return;
    }

    const auto& waypoint = waypoints_[current_waypoint_index_];
    
    // Create goal pose
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    
    goal.target_pose.pose.position.x = waypoint[0];
    goal.target_pose.pose.position.y = waypoint[1];
    goal.target_pose.pose.position.z = 0.0;
    
    // Convert yaw to quaternion
    tf::Quaternion q;
    q.setRPY(0, 0, waypoint[2]);
    goal.target_pose.pose.orientation.x = q.x();
    goal.target_pose.pose.orientation.y = q.y();
    goal.target_pose.pose.orientation.z = q.z();
    goal.target_pose.pose.orientation.w = q.w();

    ROS_INFO("Sending goal %d: x=%.2f, y=%.2f, yaw=%.2f", 
             current_waypoint_index_, waypoint[0], waypoint[1], waypoint[2]);

    ac_.sendGoal(goal);
  }

  ros::NodeHandle nh_;
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> ac_;
  std::unique_ptr<tf::TransformListener> tf_listener_;
  
  std::vector<std::vector<double>> waypoints_;
  int current_waypoint_index_;
  bool path_completed_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "path_follower_node");
  PathFollowerNode node;
  node.run();
  return 0;
} 
