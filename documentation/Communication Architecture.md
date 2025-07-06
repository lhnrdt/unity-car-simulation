# System/Communication Architecture

## Nodes & Responsibilities

| **Node**               | **Responsibility** |
|:----------------------|:-------------------|
| **car_controller**      | Receives and executes low-level control commands (velocity, steering angle) based on trajectories. |
| **perception_pipeline** | Processes raw sensor data (camera, LiDAR) to detect obstacles, traffic lights, and lane markings. Publishes processed perception data. |
| **state_machine**       | Central orchestrator that manages high-level driving states (e.g., Follow Path, Stop, Avoid Obstacle). Decides what the vehicle should do next based on perception and current state. |
| **path_planner**        | Plans a global route from start to goal, considering static map data and high-level constraints. |
| **trajectory_planner**  | Generates a collision-free, dynamically feasible local trajectory based on the global path and perception data. |

---

## Communication Interfaces

### Topics  
*For continuous, decoupled data streams*

| **Topic**                      | **Type**               | **Publisher**         | **Subscriber(s)**             | **Reason** |
|:-------------------------------|:------------------------|:----------------------|:-------------------------------|:-----------|
| `/perception/pcl/points`       | `sensor_msgs/PointCloud2` | perception_pipeline | mapping, planners             | Publishes point cloud for spatial reasoning and mapping. |
| `/octomap_binary`              | `octomap_msgs/Octomap` | perception_pipeline   | RViz, planners                 | Semantic occupancy grid for 3D map representation and planning. |
| `/traffic_light/image`         | `sensor_msgs/Image`    | perception_pipeline   | debug GUI, vision modules      | Cropped traffic light image for vision-based detection or debugging. |
| `/traffic_light/detected`      | `std_msgs/Bool`        | perception_pipeline   | state_machine                  | Indicates whether a traffic light is currently detected. |
| `/traffic_light/state`         | `std_msgs/String`      | perception_pipeline   | state_machine                  | Traffic light color/state: "RED", "YELLOW", "GREEN", or "UNKNOWN". |
| `/traffic_light/distance`      | `std_msgs/Float32`     | perception_pipeline   | state_machine, planners        | Distance to detected traffic light (meters). |
| `/odometry`                    | `nav_msgs/Odometry`    | simulator / car       | state_machine, planners        | Vehicle position and velocity. |
| `/global_path`                 | `nav_msgs/Path`        | path_planner          | trajectory_planner             | Global navigation route. |
| `/trajectory`                  | `Trajectory`           | trajectory_planner    | car_controller                 | Executable local trajectory. |
| `/current_state`              | `std_msgs/String` (or custom enum) | state_machine | debug GUI / logger | Exposes vehicle’s high-level driving state for debugging or monitoring. |

---

### Services  
*For synchronous, immediate-response interactions*

| **Service Name**      | **Type**           | **Caller**        | **Provider**     | **Reason** |
|:----------------------|:-------------------|:------------------|:------------------|:-----------|
| `/reset_planner`      | `std_srvs/Empty`   | state_machine     | path_planner      | Reset planner in case of failure or recovery. |

---

### Actions  
*For long-running, cancellable, feedback-based operations (via `actionlib`)*

| **Action Name**       | **Type**               | **Client**          | **Server**           | **Reason** |
|:----------------------|:------------------------|:--------------------|:---------------------|:-----------|
| `/follow_trajectory`  | `FollowTrajectory.action` | state_machine     | trajectory_planner   | Trajectory execution requires feedback and cancellation support. |

---

## Full System Diagram

| **From (Node)**         | **Interface Type**     | **Topic/Service/Action**        | **To (Node)**                  |
|:------------------------|:------------------------|:--------------------------------|:-------------------------------|
| Perception Pipeline     | Topic                  | `/perception/objects`           | State Machine, Trajectory Planner |
| Perception Pipeline     | Topic                  | `/perception/pcl/points`        | Mapping, Trajectory Planner    |
| Perception Pipeline     | Topic                  | `/octomap_binary`               | RViz, Trajectory Planner       |
| Perception Pipeline     | Topic                  | `/traffic_light/image`          | Debug GUI, Vision Modules      |
| Perception Pipeline     | Topic                  | `/traffic_light/detected`       | State Machine                  |
| Perception Pipeline     | Topic                  | `/traffic_light/state`          | State Machine                  |
| Perception Pipeline     | Topic                  | `/traffic_light/distance`       | State Machine, Trajectory Planner |
| Simulator / Car         | Topic                  | `/odometry`                     | State Machine, Trajectory Planner |
| Path Planner            | Topic                  | `/global_path`                  | Trajectory Planner             |
| Trajectory Planner      | Topic                  | `/trajectory`                   | Car Controller                 |
| State Machine           | Topic                  | `/current_state`                | Debug GUI / Logger             |
| State Machine           | Service (Client)       | `/reset_planner`                | Path Planner (Service Server)  |
| State Machine           | Action (Client)        | `/follow_trajectory`            | Trajectory Planner (Action Server) |
| Car Controller          | (Direct Execution)     | *Control Commands*              | Vehicle Actuators              |

