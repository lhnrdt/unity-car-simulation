# Intro2ROS: Autonomous Driving Project – Group 1

This project was developed as part of the TUM course **Introduction to ROS**. It implements an autonomous driving system for an ego vehicle that follows a predefined path in a Unity simulation. It is implemented using ROS1 (Noetic) and C++.



## 🧰 Prerequisites

- Ubuntu **20.04** (fresh installation recommended)
- ROS **Noetic** (installation instructions listed below)
- `catkin_tools` (for `catkin build`)
- Git
- Additional ROS packages and system dependencies (installation instruction listed below)



## ⚙️ Installation Steps (from a fresh Ubuntu 20.04 install)

### 1. Install ROS Noetic

Follow the [official ROS Noetic installation guide](https://wiki.ros.org/noetic/Installation/Ubuntu). In step 1.4 install "ros-noetic-desktop-full".


### 2. Install catkin tools

```bash
sudo apt install python3-catkin-tools
```

### 3. Create and clone the workspace

#### Create workspace
```bash
mkdir -p ~/autonomous_driving_group1_catkin_ws/src
cd ~/autonomous_driving_group1_catkin_ws/src
```

#### Clone this project...
```bash
... via ssh
git clone <git@gitlab.lrz.de:intro-to-ros-team-1/project-phase.git> autonomous_driving-group1

... via https
git clone <https://gitlab.lrz.de/intro-to-ros-team-1/project-phase.git> autonomous_driving-group1
```


#### Go to root of workspace
```bash
cd ~/autonomous_driving_group1_catkin_ws
```

### 4. Install dependencies
#### Use rosdep to install dependencies
```bash
rosdep install --from-paths src --ignore-src -r -y
```
#### Manually install dependecies
```bash
TODO: find out packages
sudo apt install ros-noetic-<missing-package>
sudo apt install lib<missing-library>-dev
```

### 5. Build the workspace

#### Build the project
```bash
catkin build
```

#### Source the setup file
```bash
source devel/setup.bash
```

#### (Optional) To auto-source every time you open a new terminal
```bash
echo "source ~/autonomous_driving_group1_catkin_ws/devel/setup.bash" >> ~/.bashrc
```

## 🚀 Run the Project

```bash
roslaunch autopilot follow_waypoints.launch
```

## 👥 Authors and Responsibilities

| Name              | TUM Email             | Responsibilities                              | 
|-------------------|------------------------|------------------------------------------------|
| Johannes Lehnerdt     | /   | ROS node architecture, `waypoint_follower`     |
| Jonas Werner       | /    | Launch files, testing, integration             |
| Venkata Kotte     | /   | CMake and package setup, dependency management |
| Vincent Weiskopf      | /    | Git repo setup, documentation (`README.md`)    |
| Arigon Demaj      | arigon.demaj@tum.de    | communication and state_machine packages    |