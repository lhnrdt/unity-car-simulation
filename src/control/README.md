# Control Package
This package contains the implementation of the control system for the car. It includes various controllers, such as PID controllers, to manage the car's speed and steering.

## Action interface
The control package provides an action interface to start and stop the controller.

example:
```bash
rostopic pub -1 /control/controller_action/goal communication/StartStopActionGoal '{goal: {start: true, enable_logging: false}}'
```
- The action can be stopped by publishing a goal with `start: false`.
- Debugging information can be enabled by setting `enable_logging: true`.