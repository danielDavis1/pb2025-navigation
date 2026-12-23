#!/bin/bash
#
# Start robot inspection mission with automatic photo capture
# Usage: ./start_inspection.sh <trajectory_number> <interval_minutes> <save_dir>
# 
# Trajectory numbering: 1=first, 2=second, ... N=Nth
# After clear: traj_next selects in order, index = (number of traj_next) - 1
# So for Nth trajectory, need N traj_next publishes
#
# Example: ./start_inspection.sh 2 1 /home/tom/Pictures/ceshi
# Starts 2nd trajectory, 1 photo per minute, saves to /home/tom/Pictures/ceshi

set -e

TRAJECTORY_NUM=$1
INTERVAL_MINUTES=$2
SAVE_DIR=$3
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}

if [ -z "$TRAJECTORY_NUM" ]; then
    TRAJECTORY_NUM=2
fi
if [ -z "$INTERVAL_MINUTES" ]; then
    INTERVAL_MINUTES=1
fi
if [ -z "$SAVE_DIR" ]; then
    SAVE_DIR=/home/tom/Pictures/ceshi
fi

INTERVAL_SECONDS=$(echo "$INTERVAL_MINUTES * 60" | bc)

echo "=========================================="
echo "🤖 Robot Inspection Mission Starting"
echo "=========================================="
echo "Trajectory number:   #$TRAJECTORY_NUM"
echo "Photo interval:      $INTERVAL_MINUTES minutes"
echo "Save directory:      $SAVE_DIR"
echo "ROS Domain ID:       $ROS_DOMAIN_ID"
echo "=========================================="

# Source ROS
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=$ROS_DOMAIN_ID

# Step 1: Clear selected trajectory
echo ""
echo "1/4 Clearing selected trajectory..."
ros2 topic pub /traj_clear_selected std_msgs/msg/Empty -1
sleep 0.5

# Step 2: Load N times to get to the Nth trajectory (index starts at 0)
# After clear: first traj_next = index 0 = 第一条, second traj_next = index 1 = 第二条
# So for Nth trajectory, need N times traj_next
echo ""
echo "2/4 Loading trajectory #$TRAJECTORY_NUM..."
for i in $(seq 1 $TRAJECTORY_NUM); do
    ros2 topic pub /traj_next std_msgs/msg/Empty -1
    sleep 0.5
done

# Step 3: Execute selected trajectory
echo ""
echo "3/4 Starting execution..."
ros2 topic pub /traj_execute_selected std_msgs/msg/Empty -1
sleep 0.5

# Step 4: Create directory and start camera node
echo ""
echo "4/4 Starting automatic photo capture..."
mkdir -p "$SAVE_DIR"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 "$SCRIPT_DIR/inspection_camera.py" --save-dir "$SAVE_DIR" --interval "$INTERVAL_SECONDS"
