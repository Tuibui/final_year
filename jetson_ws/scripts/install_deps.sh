#!/usr/bin/env bash
# Install build and runtime packages on the Jetson. JetPack, DeepStream and
# ROS 2 Humble must already be installed.
set -euo pipefail
[ -d /opt/ros/humble ] || { echo "ROS 2 Humble was not found. Run this on the Jetson."; exit 1; }
sudo apt-get update
sudo apt-get install -y build-essential cmake pkg-config python3-colcon-common-extensions \
  libmodbus-dev libgstreamer1.0-dev \
  ros-humble-rosidl-default-generators ros-humble-ament-cmake-gtest ros-humble-rosbridge-server
id -nG | grep -qw dialout ||
  echo "To read the GL-V serial port, run: sudo usermod -aG dialout $USER   then log in again"
