i think these are the needed libs for my code, please tell me if something is missing

# OpenCV
sudo apt-get install libopencv-dev python3-opencv

# TF packages
sudo apt install ros-noetic-tf2
sudo apt install ros-noetic-tf2-ros

# Nodelet and depth processing
sudo apt install ros-noetic-nodelet
sudo apt install ros-noetic-depth-image-proc

# Octomap packages
sudo apt install ros-noetic-octomap-msgs
sudo apt install ros-noetic-octomap-server



to launch just add:
      <include file="$(find perception)/launch/perception_all.launch" />
to your launch file

i notice somties it doesnt launch and has an error, just relaunch works then
