#!/usr/bin/env bash
set -euo pipefail
mode="${1:?expected runtime or devel}"
case "$mode" in runtime|devel) ;; *) exit 2 ;; esac
apt-get update
apt-get install -y --no-install-recommends ca-certificates curl
curl --fail --location --retry 3 \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb" \
  --output /tmp/ros2-apt-source.deb
dpkg -i /tmp/ros2-apt-source.deb
rm /tmp/ros2-apt-source.deb
apt-get update
packages=(
  ros-jazzy-ros-base ros-jazzy-cv-bridge ros-jazzy-message-filters
  ros-jazzy-tf2-ros ros-jazzy-tf2-ros-py ros-jazzy-sensor-msgs-py
  ros-jazzy-rosbag2 libpcl-common1.14 libpcl-io1.14
  ros-jazzy-rviz2 libgl1-mesa-dri libglx-mesa0
  ros-jazzy-rmw-cyclonedds-cpp
  libyaml-cpp0.8
)
if [[ "$mode" == devel ]]; then
  packages+=(python3-colcon-common-extensions ros-jazzy-ament-cmake-gtest
    ros-jazzy-pcl-conversions ros-jazzy-tf2-eigen)
  packages+=(libyaml-cpp-dev)
fi
apt-get install -y --no-install-recommends "${packages[@]}"
rm -rf /var/lib/apt/lists/*
