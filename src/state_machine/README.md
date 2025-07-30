# State Machine Package

## Overview

The `state_machine` package implements the central orchestrator for the autonomous driving system. It manages high-level driving states and coordinates between perception, planning, and control components.

## Architecture

The state machine operates as a single ROS node that:

1. **Subscribes** to perception data (traffic lights), vehicle state (odometry), and planning data (waypoints)
2. **Publishes** the current driving state for debugging and monitoring
3. **Calls services** to interacts with the planner
4. **Sends action goals** to start the controller

## Driving States

The state machine implements the following driving states:

| State | Description | Trigger Conditions |
|-------|-------------|-------------------|
| **IDLE** | Waiting for path or initial state | No global path/ waypoints available |
| **FOLLOW_PATH** | Following planned trajectory | Global path/waypoints available |
| **STOP_AT_TRAFFIC_LIGHT** | Stopping at red traffic light | Red traffic light detected within stop distance |
| **ERROR** | Error state | System errors |

## State Transitions

The state machine follows this priority order for state transitions:

1. **STOP_AT_TRAFFIC_LIGHT**
2. **FOLLOW_PATH**
3. **IDLE**

## Topics

### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/perception/traffic_lights` | `communication/TrafficLights` | Detected Traffic Lights with confidence, state (Green, Red) and distance |
| `/odometry` | `nav_msgs/Odometry` | Vehicle position and velocity |
| `/planning/waypoint_path` | `nav_msgs/Path` | Global path/waypoints from planner |

### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/state_machine/driving_state` | `communication/DrivingState` | Current driving state |
| `/cmd_vel` | `geometry_msgs/Twist` | For direct interaction with controller |

## Services

### Service Clients

| Service | Type | Description |
|---------|------|-------------|
| `/planning/set_mode` | `communication/SetPlannerMode` | Sets the state of the planner to set strictness for following set goals -> has to be strict when trying to stop at red light |

## Actions

### Action Clients

| Action | Type | Description |
|--------|------|-------------|
| `/control/controller_action` | `communication/StartStopAction` | Action to start and stop the controller |

## Parameters

The state machine can be configured with the following parameters:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `state_update_rate` | 10.0 Hz | Rate at which state machine updates |
| `traffic_light_consideration_distance` | 35.0 m | Distance threshold for traffic light stopping |
| `traffic_light_stop_distance` | 17.0 m | Distance to stop in front of red traffic light |
| `traffic_light_confidence_threshold` | 55% | Threshold for confidence of traffic light detection |
| `traffic_light_detection_count_threshold` | 10 times | Count of traffic light detections to accept detection |
| `no_traffic_light_seen_timeout` | 10.0 s | Time until traffic light data gets reset when no newdata received |
| `ignore_red_duration` | 10.0 s | Duration to ignore red light (for workaround at intersections with many traffic lights) |

# State Machine parameters
state_update_rate: 10.0 # Hz
# Distances and timeouts
traffic_light_consideration_distance: 35.0 # how many meters before a traffic light is considered for stopping
traffic_light_stop_distance: 17.0 # how many meters before traffic light to stop
traffic_light_confidence_threshold: 0.55 # minimum confidence to consider a traffic light
traffic_light_detection_count_threshold: 10 # number of detections to confirm a traffic light state
no_traffic_light_seen_timeout: 10.0 # seconds before resetting stale data
ignore_red_duration: 10.0 # seconds to ignore red lights after a green transition

## Dependencies

- `roscpp` - ROS C++ client library
- `std_msgs` - Standard ROS messages
- `geometry_msgs` - Geometry messages
- `nav_msgs` - Navigation messages
- `actionlib` - Action library
- `actionlib_msgs` - Action messages
- `communication` - Custom messages and services
- `trajectory_planner` - Package for trajectory planning
