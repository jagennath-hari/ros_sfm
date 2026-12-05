#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source /opt/lidar_slam/setup.bash
source /ws/install/setup.bash
exec "$@"
