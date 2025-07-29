# Planning Package
## Key Features
- **Waypoint Publishing**: Publishes waypoints to the move_base action server.
- **Global Planning**: Plans a path from the current position to the goal position using the global costmap and GlobalPlanner.
- **Trajectory Generation**: Generates trajectories based on waypoints using teb_local_planner.
- **Mode Management**: Handles different trajectory planning modes (e.g., STRICT, LOOSE) and adjusts behavior accordingly.
- **Costmap Management**: Manages costmaps for global and local planning, including dynamic updates.
- **Odometry Provider**: Provides odometry information for the navigation stack.