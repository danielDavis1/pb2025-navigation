#!/usr/bin/env bash
set -e

cd /home/tom/Downloads/pb2025_gps_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch pb2025_gps_mission_bringup gps_mission_fake_sim.launch.py
