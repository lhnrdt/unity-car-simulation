# Intro2ROS: Autonomous Driving Project – Group 1

This project was developed as part of the TUM course **Introduction to ROS**. It implements an autonomous driving system for an ego vehicle that follows a predefined path in a Unity simulation. It is implemented using ROS1 (Noetic) and C++. For more information check the included [Documentation](./Documentation.pdf).



## Prerequisites

- Ubuntu **20.04** (fresh installation recommended)
- ROS **Noetic** (installation instructions listed below)
- `catkin_tools` (for `catkin build`)
- Git (sudo apt install git)
- Additional ROS packages and system dependencies (installation instruction listed below)



## ⚙️ Installation Steps (from a fresh Ubuntu 20.04 install)

### 1. Install ROS Noetic

Follow the [official ROS Noetic installation guide](https://wiki.ros.org/noetic/Installation/Ubuntu) all the way until, including 1.6.1. In step 1.4 install "ros-noetic-desktop-full". Don't forget to source the ROS setup file (Step 1.5) after installation.

### 2. Install catkin tools

```bash
sudo apt install python3-catkin-tools
```

### 3. Clone the workspace

#### Clone this project...
```bash
... via ssh
git clone git@gitlab.lrz.de:intro-to-ros-team-1/project-phase.git

... via https
git clone https://gitlab.lrz.de/intro-to-ros-team-1/project-phase.git
```


#### Go to root of workspace
```bash
cd project-phase
```

### 4. Install dependencies
#### Manually install dependecies
```bash
sudo apt install ros-noetic-teb-local-planner ros-noetic-pointcloud-to-laserscan ros-noetic-octomap ros-noetic-navigation ros-noetic-octomap-msgs ros-noetic-octomap-server ros-noetic-octomap-rviz-plugins
```
#### Use rosdep to install dependencies (ignore if it complains about missing packages)
```bash
rosdep install --from-paths src --ignore-src -r -y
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
echo "source ~/project-phase/devel/setup.bash" >> ~/.bashrc
```

## 🚀 Run the Project Launch File

```bash
roslaunch autopilot autopilot.launch
```

## 👥 Authors

| Name              | TUM Email           |
| ----------------- | ------------------- |
| Johannes Lehnerdt | j.lehnerdt@tum.de   |
| Jonas Werner      | jonas.werner@tum.de |
| Venkata Kotte     | go56xur@mytum.de    |
| Vincent Weiskopf  | go72vac@mytum.de    |
| Arigon Demaj      | arigon.demaj@tum.de |