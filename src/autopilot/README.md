## Autopilot Package
This package serves as an entrypoint for the autopilot system, integrating various components such as perception, planning, and control. It provides the necessary infrastructure to run the autopilot functionalities, including launching the required nodes and providing an rviz configuration for visualization.


### Launching A Full Run:
To launch the autopilot system, use the following command:

```bash
roslaunch autopilot follow_waypoints.launch
```

To start the car:
```bash
rostopic pub -1 /control/controller_action/goal communication/StartStopActionGoal '{goal: {start: true, enable_logging: false}}'
```

Further details in the [Control Package](../control/README.md).