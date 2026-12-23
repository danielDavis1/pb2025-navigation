#!/usr/bin/env bash
set -e

cd /home/tom/Downloads/pb2025_gps_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
