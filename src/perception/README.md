# Perception Package

## Package Overview
The perception package contains computer vision algorithms for detecting cars and traffic lights in autonomous driving scenarios.

### Car Detection
The car detection module uses semantic segmentation to identify vehicles and projects their 2D bounding boxes to 3D world coordinates using depth information and camera intrinsics.

### Traffic Light Detection
The traffic light detection module supports both semantic-based and depth-based detection methods, providing traffic light state classification (RED, YELLOW, GREEN) with confidence scores.

### Image Processing Pipeline
The package includes depth image processing, coordinate transformations, and synchronized multi-camera data handling.

## Package Components

### Core Detection Modules
- **CarDetectorCore**: Main car detection logic with semantic segmentation
- **SegmentationDetector**: Traffic light detection using semantic images
- **DepthImageDetector**: Traffic light detection using stereo depth
- **ImageToWorldProjector**: Utility for projecting 2D detections to 3D world coordinates

### Image Processing Utilities
- **CameraInfoManager**: Manages camera intrinsic parameters
- **TrafficLightImageClassifier**: Classifies traffic light states using HSV color analysis
- **DepthZeroTo255**: Python script for depth image preprocessing

### Message Publishers
- **Car Detection**: Publishes `communication/Cars` messages with 3D positions
- **Traffic Light Detection**: Publishes `communication/TrafficLights` messages
- **Visualization**: Publishes annotated images for visualization

## Getting Started

### Prerequisites
Install the required system dependencies:

```bash
# OpenCV
sudo apt install libopencv-dev libopencv-contrib-dev

# Eigen (Linear Algebra)
sudo apt install libeigen3-dev

```

### ROS Dependencies
Install the required ROS packages:

```bash
# Image Processing
sudo apt install ros-noetic-cv-bridge
sudo apt install ros-noetic-image-transport
sudo apt install ros-noetic-image-transport-plugins

# TF (Transform) Packages
sudo apt install ros-noetic-tf2
sudo apt install ros-noetic-tf2-ros
sudo apt install ros-noetic-tf2-geometry-msgs

# Message Filters (for synchronized image processing)
sudo apt install ros-noetic-message-filters

# Nodelet and Depth Processing
sudo apt install ros-noetic-nodelet
sudo apt install ros-noetic-depth-image-proc

# Octomap packages
sudo apt install ros-noetic-octomap-msgs
sudo apt install ros-noetic-octomap-server
sudo apt install ros-noetic-octomap-rviz-plugins

# Visualization
sudo apt install ros-noetic-visualization-msgs
```

### Custom Dependencies
Make sure the `communication` package is built and available in your workspace, as it provides:
- `communication/Cars.msg`
- `communication/Car.msg`
- `communication/TrafficLight.msg`
- `communication/TrafficLights.msg`

### Building and Running
1. Build your workspace:
   ```bash
   catkin build
   ```

2. Source your workspace:
   ```bash
   source devel/setup.bash
   ```

3. Launch the perception package:
   ```bash
   roslaunch perception perception_all.launch
   ```

## Customize the Detection

The perception reads the Config.h file upon launching in which you could customize the detection parameters.

### Use of Semantic Camera
- `use_semantic`: Decides whether we use the provided semantic camera or purely rely on the depth camera for segmentation to find the traffic lights

#### Car Detection
- `pixel_threshold`: Minimum number of pixels for car detection (default: 10)
- `min_distance`: Minimum detection distance in meters
- `max_distance`: Maximum detection distance in meters

#### Traffic Light Detection
- `pixel_threshold`: Minimum number of pixels for traffic light detection
- `min_confidence`: Minimum confidence threshold for classification
- `area_change_threshold`: Threshold for detecting new traffic lights
- `roi_width_expand`: ROI expansion factor for width
- `roi_height_expand`: ROI expansion factor for height

## Integration with Launch Files

To integrate the perception package into your main launch file, add:

```xml
<include file="$(find perception)/launch/perception_all.launch" />
```

## Known Issues

### TF Transform Errors
If you see TF extrapolation errors, ensure that:
- The TF tree is properly configured
- Camera and world frames are correctly defined
- The simulation clock is synchronized

### Message Loading Errors
If you encounter `Cannot load message class for [communication/Cars]` errors:
- Ensure the `communication` package is built
- Source your workspace after building
- Check that all message dependencies are properly declared in `package.xml`
