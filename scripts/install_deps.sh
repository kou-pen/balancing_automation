#!/usr/bin/env bash
set -euo pipefail

# ROS 2 Jazzy dependencies required to run xacro, RViz2, Gazebo Harmonic, SLAM, and Nav2.
sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 \
  ros-jazzy-ros-gz \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-pointcloud-to-laserscan \
  ros-jazzy-twist-stamper \
  liburdfdom-tools
