# install dependencies
sudo apt install ros-noetic-move-base ros-noetic-teb-local-planner\
 ros-noetic-octomap-rviz-plugins ros-noetic-global-planner ros-noetic-pointcloud-to-laserscan

# run the main framework
In directory /project-phase/$

roslaunch trajectory_planner planner_demo.launch

In another terminal:

roslaunch trajectory_planner planner.launch

If the performance is too slow, decrease the map resolution

# In RVIZ

use "2D Nav Goal" and click-drag on the map to create a new goal pose for the planner

info: the vehicle needs to move forward slightly to be within the bounds of the global map, or you will get errors

OR: run waypoint_publisher_node to publish a series of waypoints for the vehicle to follow

# Controller
You can start the controller_1 node to control the vehicle