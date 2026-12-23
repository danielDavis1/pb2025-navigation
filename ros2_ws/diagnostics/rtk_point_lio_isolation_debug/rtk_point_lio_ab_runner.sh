#!/usr/bin/env bash
set -eo pipefail

WS=${WS:-/home/tom/Downloads/ros2_ws}
OUT=${OUT:-$WS/diagnostics/rtk_point_lio_isolation_debug}
PKG=pb2025_gnss_nav_adapter

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=42
export RMW_FASTRTPS_USE_SHM=0
export ROS_LOCALHOST_ONLY=0
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export RCUTILS_COLORIZED_OUTPUT=0
export GZ_SIM_RESOURCE_PATH="$WS/pb2025_robot_description/rmoss_gz_resources/resource/models:$WS/pb2025_robot_description/rmoss_gz_resources/resource:${GZ_SIM_RESOURCE_PATH:-}"
export IGN_GAZEBO_RESOURCE_PATH="$WS/pb2025_robot_description/rmoss_gz_resources/resource/models:$WS/pb2025_robot_description/rmoss_gz_resources/resource:${IGN_GAZEBO_RESOURCE_PATH:-}"
export IGN_FILE_PATH="$WS/pb2025_robot_description/rmoss_gz_resources/resource/models:$WS/pb2025_robot_description/rmoss_gz_resources/resource:${IGN_FILE_PATH:-}"
export SDF_PATH="$WS/pb2025_robot_description/rmoss_gz_resources/resource/models:${SDF_PATH:-}"

mkdir -p "$OUT"

TOPICS=(
  /tf /tf_static /odom
  /odometry/local /odometry/global /odometry/gps /odometry/gps_map
  /odometry/lidar_raw /aft_mapped_to_init /lidar_odometry
  /imu/data /livox/imu /gps/fix /gps/heading_imu
  /registered_scan /sensor_scan /terrain_map_ext /obstacle_scan
  /local_costmap/costmap /local_costmap/costmap_raw /local_costmap/costmap_updates
  /local_path /vizanti_waypoints_path
  /cmd_vel_controller /cmd_vel_nav2_result /cmd_vel
)

nav_pids() {
  pgrep -f "ros2 launch $PKG gnss_followpath_bringup.launch.py|ros2 launch $PKG gnss_followpath_b_bringup.launch.py|b_bringup_supervisor.py|n100_imu_driver.py|scout_base_node|ros2 launch scout_base chassis_driver.launch.py" || true
}

status() {
  echo "=== launch pids ==="
  nav_pids
  echo "=== ekf_local params ==="
  timeout 10 ros2 param get /ekf_local odom0 || true
  timeout 10 ros2 param get /ekf_local odom0_config || true
  echo "=== key nodes ==="
  ros2 node list | sort | rg "ekf|navsat|point_lio|loam|sensor_scan|controller|collision|velocity|n100|supervisor|localization_ready" || true
}

stop_nav() {
  local pids
  pids=$(nav_pids)
  if [ -z "$pids" ]; then
    echo "No gnss_followpath launch process found"
    return 0
  fi
  echo "$pids" | xargs -r kill -INT
  sleep 8
  pids=$(nav_pids)
  if [ -n "$pids" ]; then
    echo "$pids" | xargs -r kill -TERM
  fi
  sleep 2
  pgrep -f "livox_ros_driver2_node|um982_nmea_driver_node|static_transform_publisher|joint_state_publisher|robot_state_publisher|gnss_heading_to_imu.py|gps_fix_to_map_odometry.py|ekf_node|navsat_transform_node|pointlio_mapping|controller_server|smoother_server|planner_server|behavior_server|bt_navigator|waypoint_follower|collision_monitor|velocity_smoother|terrainAnalysis|pointcloud_to_laserscan_node|loam_interface_node|sensor_scan_generation_node|nav_stack_manager.py|route_task_manager.py|vizanti_followpath_bridge.py|detour_manager_node|localization_ready_gate.py|b_bringup_supervisor.py|n100_imu_driver.py|scout_base_node|ros2 launch scout_base chassis_driver.launch.py" \
    | xargs -r kill -TERM || true
  sleep 2
  pgrep -f "livox_ros_driver2_node|um982_nmea_driver_node|pointlio_mapping|ekf_node|navsat_transform_node|controller_server|collision_monitor|velocity_smoother|terrainAnalysis|pointcloud_to_laserscan_node|loam_interface_node|sensor_scan_generation_node|localization_ready_gate.py|b_bringup_supervisor.py|n100_imu_driver.py|scout_base_node" \
    | xargs -r kill -KILL || true
}

start_nav() {
  local name=$1
  local launch_file=${2:-gnss_followpath_bringup.launch.py}
  shift 2 || true
  mkdir -p "$OUT"
  local launch_args=("$@")
  if [ "$launch_file" = "gnss_followpath_bringup.launch.py" ]; then
    launch_args=(imu_topic:=/livox/imu "${launch_args[@]}")
  fi
  setsid nohup ros2 launch "$PKG" "$launch_file" "${launch_args[@]}" \
    > "$OUT/${name}_launch.log" 2>&1 < /dev/null &
  echo $! > "$OUT/${name}_launch.pid"
  echo "started $name launch pid $(cat "$OUT/${name}_launch.pid")"
  sleep 10
  status > "$OUT/${name}_status_after_start.txt" 2>&1 || true
  cat "$OUT/${name}_status_after_start.txt"
}

snapshot() {
  local name=$1
  {
    echo "=== date ==="
    date
    echo "=== nodes ==="
    ros2 node list | sort
    echo "=== topics ==="
    ros2 topic list | sort
    echo "=== actions ==="
    ros2 action list | sort
    echo "=== processes ==="
    ps -ef | rg "gnss_followpath|ros2 launch|ekf_node|navsat|pointlio|controller_server|collision_monitor" || true
  } > "$OUT/${name}_snapshot.txt"

  for n in /ekf_local /ekf_global /navsat_transform /local_costmap/local_costmap /controller_server /collision_monitor /pointcloud_to_laserscan; do
    safe=$(echo "$n" | tr / _ | sed 's/^_//')
    timeout 15 ros2 param dump "$n" > "$OUT/${name}_params_${safe}.yaml" 2> "$OUT/${name}_params_${safe}.err" || true
  done

  cd "$OUT"
  timeout 25 ros2 run tf2_tools view_frames > "${name}_view_frames.log" 2>&1 || true
  mv frames.pdf "${name}_tf_frames.pdf" 2>/dev/null || true
  mv frames.gv "${name}_tf_frames.gv" 2>/dev/null || true
}

record() {
  local name=$1
  local duration=${2:-180}
  rm -rf "$OUT/${name}_bag"
  echo "Recording $duration seconds to $OUT/${name}_bag"
  timeout -s INT -k 10s "$duration" ros2 bag record -o "$OUT/${name}_bag" "${TOPICS[@]}" \
    > "$OUT/${name}_bag.log" 2>&1 || true
  ros2 bag info "$OUT/${name}_bag" > "$OUT/${name}_bag_info.txt" 2>&1 || true
}

analyze() {
  local name=$1
  python3 "$OUT/analyze_point_lio_isolation.py" \
    --bag "$OUT/${name}_bag" \
    --output-json "$OUT/${name}_analysis.json"
}

case "${1:-}" in
  status)
    status
    ;;
  stop-nav)
    stop_nav
    ;;
  start-baseline)
    shift
    start_nav A_baseline gnss_followpath_bringup.launch.py "$@"
    ;;
  start-isolated)
    shift
    start_nav B_no_point_lio gnss_followpath_b_bringup.launch.py "$@"
    ;;
  snapshot)
    snapshot "${2:-manual}"
    ;;
  record)
    record "${2:?trial name required}" "${3:-180}"
    ;;
  analyze)
    analyze "${2:?trial name required}"
    ;;
  baseline)
    snapshot A_baseline
    record A_baseline "${2:-240}"
    analyze A_baseline
    ;;
  isolated)
    snapshot B_no_point_lio
    record B_no_point_lio "${2:-240}"
    analyze B_no_point_lio
    ;;
  *)
    echo "usage: $0 {status|stop-nav|start-baseline|start-isolated|snapshot <name>|record <name> [sec]|analyze <name>|baseline [sec]|isolated [sec]}" >&2
    exit 2
    ;;
esac
