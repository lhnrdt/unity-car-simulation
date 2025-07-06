# System/Communication Architecture


## Nodes & Responsibilities

| **Node**               | **Responsibility** |
|:----------------------|:-----------------|
| **car_controller**      | Receives and executes low-level control commands (velocity, steering angle) based on trajectories. |
| **perception_pipeline** | Processes raw sensor data (camera, LiDAR) to detect obstacles, traffic lights, and lane markings. Publishes processed perception data. |
| **state_machine**       | Central orchestrator that manages high-level driving states (e.g., Follow Path, Stop, Avoid Obstacle). Decides what the vehicle should do next based on perception and current state. |
| **path_planner**        | Plans a global route from start to goal, considering static map data and high-level constraints. |
| **trajectory_planner**  | Generates a collision-free, dynamically feasible local trajectory based on the global path and perception data. |

---

## Communication Interfaces 

### Topics
_For continuous, decoupled data streams_

| **Topic**                   | **Type**            | **Publisher**         | **Subscriber(s)**             | **Reason** |
|:----------------------------|:-------------------|:---------------------|:------------------------------|:-----------|
| `/perception/objects`        | `ObjectArray`       | perception_pipeline   | state_machine, trajectory_planner | Decouples perception from decision and planning. Keeps object detections as continuous, asynchronous streams. |
| `/perception/traffic_light`  | `TrafficLightState` | perception_pipeline   | state_machine                  | Traffic light status affects decisions; topic allows asynchronous, decoupled updates. |
| `/odometry`                  | `Odometry`          | simulator / car        | state_machine, planners        | Vehicle position and speed as continuous stream — essential for control and decision making. |
| `/global_path`               | `Path`              | path_planner          | trajectory_planner             | Allows global path to be continuously or periodically updated independently of local planning. |
| `/trajectory`                | `Trajectory`        | trajectory_planner    | car_controller                 | Trajectory as a continuous command stream for control execution. |
| `/current_state`             | `String` (or custom enum) | state_machine   | optional debug GUIs or logs   | Exposes vehicle’s high-level driving state for debugging, logging or status monitoring. |

---

### Services
_For synchronous, immediate-response interactions_

| **Service Name**            | **Type** | **Caller**        | **Provider**     | **Reason** |
|:----------------------------|:---------|:-----------------|:----------------|:-----------|
| `/reset_planner`             | `std_srvs/Empty` | state_machine | path_planner     | Occasionally, the state machine may need to synchronously reset the planner (e.g., on errors, recovery scenarios). |

---

### Actions
_For long-running, cancellable, feedback-based operations (via `actionlib`)_

| **Action Name**             | **Type**               | **Client**          | **Server**           | **Reason** |
|:----------------------------|:----------------------|:-------------------|:---------------------|:-----------|
| `/follow_trajectory`         | `FollowTrajectory.action` | state_machine     | trajectory_planner    | Trajectory following is a long-running task. The state machine sends a trajectory goal, receives feedback (progress, deviation, error), and can cancel it if needed (e.g., obstacle or traffic light detected). |

---

## Full System Diagram

| **From (Node)**        | **Interface Type**     | **Topic/Service/Action**        | **To (Node)**            |
|:----------------------|:----------------------|:--------------------------------|:-------------------------|
| Perception Pipeline    | Topic                  | `/perception/objects`           | State Machine, Trajectory Planner |
| Perception Pipeline    | Topic                  | `/perception/traffic_light`     | State Machine             |
| Simulator/Car          | Topic                  | `/odometry`                     | State Machine, Trajectory Planner |
| State Machine          | Topic                  | `/current_state`                | Debug GUI / Loggers       |
| State Machine          | Service (Client)       | `/reset_planner`                | Path Planner (Service Server) |
| State Machine          | Action (Client)        | `/follow_trajectory` (Goal/Feedback/Result) | Trajectory Planner (Action Server) |
| Path Planner           | Topic                  | `/global_path`                  | Trajectory Planner        |
| Trajectory Planner     | Topic                  | `/trajectory`                   | Car Controller            |
| Car Controller         | (Direct command execution) | *Control commands*         | Vehicle Actuators         |


