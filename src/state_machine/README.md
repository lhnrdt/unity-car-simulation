# State Machine Package

## Overview

The `state_machine` package implements the central orchestrator for the autonomous driving system. It manages high-level driving states and coordinates between perception, planning, and control components.

## Architecture

The state machine operates as a single ROS node that:

1. **Subscribes** to perception data (objects, traffic lights), vehicle state (odometry), and planning data (global path)
2. **Publishes** the current driving state for debugging and monitoring
3. **Calls services** to reset planners when needed
4. **Sends action goals** to the trajectory planner for path following

## Driving States

The state machine implements the following driving states:

| State | Description | Trigger Conditions |
|-------|-------------|-------------------|
| **IDLE** | Waiting for path or initial state | No global path available |
| **FOLLOW_PATH** | Following planned trajectory | Global path available, no obstacles |
| **STOP_AT_TRAFFIC_LIGHT** | Stopping at red traffic light | Red traffic light detected within stop distance |
| **AVOID_OBSTACLE** | Avoiding detected obstacles | Obstacles detected within threshold distance |
| **EMERGENCY_STOP** | Immediate stop for safety | Objects very close (emergency distance) |
| **ERROR** | Error recovery state | System errors, attempting recovery |

## State Transitions

The state machine follows this priority order for state transitions:

1. **EMERGENCY_STOP** (highest priority)
2. **STOP_AT_TRAFFIC_LIGHT**
3. **AVOID_OBSTACLE**
4. **FOLLOW_PATH**
5. **IDLE** (lowest priority)

## Topics

### Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/perception/objects` | `communication/ObjectArray` | Detected objects from perception |
| `/perception/traffic_light` | `communication/TrafficLightState` | Traffic light state |
| `/odometry` | `nav_msgs/Odometry` | Vehicle position and velocity |
| `/global_path` | `communication/Path` | Global path from path planner |

### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/current_state` | `std_msgs/String` | Current driving state for debugging |

## Services

### Service Clients

| Service | Type | Description |
|---------|------|-------------|
| `/reset_planner` | `communication/reset_planner` | Resets the path planner (called in ERROR state) |

## Actions

### Action Clients

| Action | Type | Description |
|--------|------|-------------|
| `/follow_trajectory` | `communication/FollowTrajectoryAction` | Sends trajectory goals to trajectory planner |

## Parameters

The state machine can be configured with the following parameters:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `obstacle_detection_threshold` | 5.0 m | Distance threshold for obstacle detection |
| `traffic_light_consideration_distance` | 10.0 m | Distance threshold for traffic light stopping |
| `emergency_stop_distance` | 2.0 m | Distance threshold for emergency stop |
| `state_update_rate` | 10.0 Hz | Rate at which state machine updates |

## Building

To build the state machine package:

```bash
cd ~/code/project-phase
catkin build state_machine
```

## Running

### Standalone
```bash
roslaunch state_machine state_machine.launch
```

### With Simulation
Add the state machine to your simulation launch file:

```xml
<launch>
  <!-- Include simulation launch file -->
  <include file="$(find simulation)/launch/simulation.launch" />
  
  <!-- Launch state machine -->
  <include file="$(find state_machine)/launch/state_machine.launch" />
</launch>
```

## Testing

To test the state machine:

1. **Start the simulation:**
   ```bash
   roslaunch simulation simulation.launch
   ```

2. **Launch the state machine:**
   ```bash
   roslaunch state_machine state_machine.launch
   ```

3. **Monitor the current state:**
   ```bash
   rostopic echo /current_state
   ```

4. **Publish test data:**
   ```bash
   # Test object detection
   rostopic pub /perception/objects communication/ObjectArray "objects: []"
   
   # Test traffic light
   rostopic pub /perception/traffic_light communication/TrafficLightState "state: 1"
   ```

## Dependencies

- `roscpp` - ROS C++ client library
- `std_msgs` - Standard ROS messages
- `geometry_msgs` - Geometry messages
- `nav_msgs` - Navigation messages
- `actionlib` - Action library
- `actionlib_msgs` - Action messages
- `communication` - Custom messages and services

## Troubleshooting

### Common Issues

1. **Action server not connected:**
   - Ensure the trajectory planner node is running
   - Check that the action server is advertising the `/follow_trajectory` action

2. **No state transitions:**
   - Verify that perception topics are publishing data
   - Check parameter values for detection thresholds

3. **Build errors:**
   - Ensure all dependencies are installed
   - Run `catkin build` from the workspace root

### Debugging

Enable debug output by setting the ROS log level:
```bash
rosservice call /state_machine/set_logger_level ros.state_machine DEBUG
```

## Contributing

When modifying the state machine:

1. Update the state transition logic in `updateState()`
2. Add new states to the `DrivingState` enum
3. Implement state-specific behavior in `executeCurrentState()`
4. Update the `stateToString()` function
5. Test with simulation data 