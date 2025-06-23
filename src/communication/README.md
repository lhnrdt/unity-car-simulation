# communication

This package contains all shared ROS message, service, and action definitions for the Autonomous Driving project. It is intended to be used by all nodes that need to communicate using custom interfaces, ensuring consistency and modularity across the system.

## Structure
- `msg/` – Custom message definitions
- `srv/` – Service definitions
- `action/` – Action definitions

## Usage
Add this package as a dependency in your node's `package.xml` and `CMakeLists.txt` to use the shared interfaces. 