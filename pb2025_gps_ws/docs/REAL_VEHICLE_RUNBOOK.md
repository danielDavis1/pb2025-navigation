# PB2025 GPS Mission Real Vehicle Runbook

本文档用于真实车辆启动、重启、验收和排障。默认工作区：

```bash
cd /home/tom/Downloads/pb2025_gps_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## 0. 安全前置

启动前先确认：

- 车辆架空或周围安全。
- 急停可用。
- 不要同时运行旧 Nav2 控制链和本 GPS MVP 控制链。
- `/cmd_vel` 只能有一个业务控制发布者，预期是 `/cmd_vel_safety_gate`。

检查 `/cmd_vel` 发布者：

```bash
ros2 topic info /cmd_vel --verbose
```

预期：

- Publisher: `/cmd_vel_safety_gate`
- Subscriber: `/scout_base_node`

如果看到 Nav2、velocity smoother、collision monitor 或其他节点也发布 `/cmd_vel`，先停掉旧控制链。

## 1. 推荐终端布局

建议至少开 5 个终端：

```text
T1  底盘 scout_base
T2  UM982 GPS driver
T3  GNSS heading / GPS odom adapter
T4  pb2025_gps_ws MVP
T5  Vizanti / debug
```

所有终端先执行：

```bash
source /opt/ros/humble/setup.bash
```

如果机器上设置了 `ROS_DOMAIN_ID`，所有终端必须一致：

```bash
echo $ROS_DOMAIN_ID
```

之前现场曾看到 `ROS_DOMAIN_ID=42`，如果你当前系统使用该 domain，则所有终端都执行：

```bash
export ROS_DOMAIN_ID=42
```

## 2. 完整启动顺序

### 2.1 启动底盘

底盘节点提供 `/odom`、`/scout_status`，并订阅最终 `/cmd_vel`。

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/zdw/ros2_ws/install/setup.bash

ros2 run scout_base scout_base_node --ros-args \
  -p can_interface:=can0 \
  -p is_scout_mini:=true \
  -p is_omni_wheel:=false \
  -p base_frame_id:=base_footprint \
  -p odom_frame_id:=odom \
  -p odom_topic:=/odom \
  -p cmd_vel_topic:=/cmd_vel \
  -p publish_tf:=false
```

检查：

```bash
ros2 topic echo /scout_status
ros2 topic hz /odom
ros2 topic info /cmd_vel --verbose
```

注意：当前 GPS MVP 的 `mvp_tf_bridge` 默认 `publish_odom_base_tf: false`，原则上 `odom -> base_footprint` 应由底盘或本地里程计权威节点发布。若底盘也设置 `publish_tf:=false`，则可视化 TF 可能缺 `odom -> base_footprint`，但 follower 控制不依赖 TF。

### 2.2 启动 UM982 GPS

UM982 节点提供 `/gps/fix`、`/gps/heading_deg`、`/gps/vel`、`/gps/diag`。

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/ros2_ws/install/setup.bash

ros2 launch um982_nmea_driver um982_nav_launch.py \
  port:=/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller_EPDNe14A312-if00-port0 \
  baud:=115200 \
  frame_id:=gps_link \
  base_frame_id:=base_footprint
```

检查：

```bash
ros2 topic hz /gps/fix
ros2 topic echo /gps/fix
ros2 topic echo /gps/heading_deg
ros2 topic echo /gps/diag
```

如果串口路径不存在：

```bash
ls -l /dev/serial/by-id/
```

### 2.3 启动 GNSS heading 转 IMU

该节点把 `/gps/heading_deg` 转成 `/gps/heading_imu`。

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/ros2_ws/install/setup.bash

ros2 run pb2025_gnss_nav_adapter gnss_heading_to_imu.py --ros-args \
  -p heading_topic:=/gps/heading_deg \
  -p imu_topic:=/gps/heading_imu \
  -p frame_id:=base_footprint \
  -p yaw_offset_deg:=-167.8
```

检查：

```bash
ros2 topic echo /gps/heading_imu
ros2 topic hz /gps/heading_imu
```

### 2.4 启动 GPS map odometry

该节点输出 `/odometry/gps_map` 和 `/odometry/gps_map_raw`。

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/ros2_ws/install/setup.bash

ros2 run pb2025_gnss_nav_adapter gps_fix_to_map_odometry.py --ros-args \
  -p gps_fix_topic:=/gps/fix \
  -p heading_topic:=/gps/heading_imu \
  -p output_topic:=/odometry/gps_map \
  -p raw_output_topic:=/odometry/gps_map_raw \
  -p base_frame_id:=base_footprint \
  -p gps_frame_id:=gps_link
```

检查：

```bash
ros2 topic hz /odometry/gps_map
ros2 topic echo /odometry/gps_map
ros2 topic echo /gps_map_filter/status
```

### 2.5 启动 PB2025 GPS MVP

该 launch 启动：

- `localization_guard_gps_only`
- `mvp_map_base_tf_bridge`
- `gps_control_pose_filter`
- `smooth_pose_publisher`
- `mission_server`
- `path_processor`
- `gps_path_follower`
- `cmd_vel_safety_gate`

```bash
/home/tom/Downloads/pb2025_gps_ws/scripts/run_mvp_with_existing_localization.sh
```

等价手动命令：

```bash
cd /home/tom/Downloads/pb2025_gps_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pb2025_gps_mission_bringup gps_mission_mvp.launch.py
```

检查：

```bash
ros2 node list | sort
ros2 param get /gps_path_follower odom_topic
ros2 topic echo /pb2025_gps/localization_status
ros2 topic echo /pb2025_gps/odom_control
ros2 topic echo /pb2025_gps/pose_filter_debug
ros2 topic echo /pb2025_gps/map_odom_debug
```

预期：

```text
/gps_path_follower odom_topic = /pb2025_gps/odom_control
/pb2025_gps/localization_status = READY
```

### 2.6 启动 Vizanti

Vizanti 只用于显示、下发路径和调试，不应作为控制稳定性的判断依据。

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/colcon_ws/install/setup.bash

ros2 launch vizanti_server vizanti_server.launch.py
```

可选：如果使用本地瓦片代理：

```bash
python3 /home/tom/Downloads/tile_proxy.py --host 0.0.0.0 --port 5055
```

检查：

```bash
ros2 node list | grep vizanti
ros2 topic echo /vizanti_waypoints_path
```

## 3. 任务控制

### 3.1 加载路径

Vizanti 画路径后，`mission_server` 会订阅 `/vizanti_waypoints_path`。

也可以用服务加载测试路径：

```bash
ros2 service call /gps_mission/load_path pb2025_mission_msgs/srv/LoadMission "{mission_id: 'test_path', overwrite_existing: true, path: {header: {frame_id: 'map'}, poses: [{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}]}}"
```

检查路径链路：

```bash
ros2 topic echo /gps_mission/raw_path
ros2 topic echo /gps_mission/active_path
ros2 topic echo /gps_follower/debug_target
ros2 topic echo /gps_follower/debug_projection
```

### 3.2 开始运动

先确认 gate 状态：

```bash
ros2 topic echo /pb2025_gps/cmd_vel_gate_status
```

允许输出并启动：

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'ENABLE_CMD'}"
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'START'}"
```

暂停、继续、停止：

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'PAUSE'}"
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'RESUME'}"
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'STOP'}"
```

关闭运动输出：

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'DISABLE_CMD'}"
```

## 4. 重启指令

### 4.1 只重启 PB2025 GPS MVP

适用于改了 `pb2025_gps_ws` 配置或代码，但底盘/GPS 驱动仍正常。

1. 在 MVP 终端 `Ctrl+C`。
2. 重新 build：

```bash
/home/tom/Downloads/pb2025_gps_ws/scripts/build_gps_ws.sh
```

3. 重新启动：

```bash
/home/tom/Downloads/pb2025_gps_ws/scripts/run_mvp_with_existing_localization.sh
```

4. 验证：

```bash
ros2 param get /gps_path_follower odom_topic
ros2 topic echo /pb2025_gps/localization_status
ros2 topic echo /pb2025_gps/cmd_vel_gate_status
```

### 4.2 重启 GPS 驱动链

适用于 `/gps/fix`、`/gps/heading_deg`、`/odometry/gps_map` 无数据或明显异常。

停止这些终端：

- UM982 GPS driver
- `gnss_heading_to_imu.py`
- `gps_fix_to_map_odometry.py`

按 2.2、2.3、2.4 顺序重新启动。

验证：

```bash
ros2 topic hz /gps/fix
ros2 topic hz /gps/heading_imu
ros2 topic hz /odometry/gps_map
ros2 topic echo /gps_map_filter/status
```

### 4.3 重启底盘

适用于 `/scout_status`、`/odom` 无数据，或底盘不响应 `/cmd_vel`。

1. 先停止任务：

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'STOP'}"
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'DISABLE_CMD'}"
```

2. 停止 `scout_base_node` 终端。
3. 按 2.1 重新启动底盘。

验证：

```bash
ros2 topic hz /odom
ros2 topic echo /scout_status
ros2 topic info /cmd_vel --verbose
```

### 4.4 停止所有相关节点

优先在各启动终端 `Ctrl+C`。

如果需要查找残留进程：

```bash
ps -eo pid,ppid,stat,etime,cmd | grep -E 'ros2|pb2025|um982|scout|vizanti|gnss|gps_fix' | grep -v grep
```

谨慎 kill 指定 PID：

```bash
kill <PID>
```

不要用 `killall python3`，会误杀无关进程。

## 5. 关键话题总览

### 5.1 传感器和定位输入

```bash
ros2 topic echo /gps/fix
ros2 topic echo /gps/heading_deg
ros2 topic echo /gps/heading_imu
ros2 topic echo /gps/vel
ros2 topic echo /gps/diag
ros2 topic echo /odometry/gps_map
ros2 topic echo /odometry/gps_map_raw
ros2 topic echo /gps_map_filter/status
```

### 5.2 控制用低延迟位姿

```bash
ros2 topic echo /pb2025_gps/odom_control
ros2 topic echo /pb2025_gps/pose_filter_debug
```

重点看：

- `raw_filtered_distance` 不应长期超过 `0.4`
- `rejected_jump_count` 是否持续增加
- `reset_count` 是否频繁增加

### 5.3 TF 和显示用位姿

```bash
ros2 topic echo /tf
ros2 topic echo /pb2025_gps/odom_map_smooth
ros2 topic echo /pb2025_gps/map_odom_debug
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic info /tf --verbose
ros2 run tf2_tools view_frames
```

重点看：

- `mvp_map_base_tf_bridge` 应只负责 `map -> odom`
- `odom -> base_footprint` 应由底盘或本地里程计权威节点发布
- `/pb2025_gps/map_odom_debug` 的 `alpha_used` 在误差变大时应升高

### 5.4 任务和路径

```bash
ros2 topic echo /gps_mission/state
ros2 topic echo /gps_mission/raw_path
ros2 topic echo /gps_mission/active_path
ros2 service list | grep /gps_mission
```

### 5.5 follower 控制状态

```bash
ros2 param get /gps_path_follower odom_topic
ros2 topic echo /gps_follower/progress
ros2 topic echo /gps_follower/event
ros2 topic echo /gps_follower/debug_target
ros2 topic echo /gps_follower/debug_projection
ros2 topic echo /pb2025_gps/cmd_vel_raw
```

重点看：

- `cross_track_error_abs`
- `heading_error_deg`
- `linear_speed_cmd`
- `angular_speed_cmd`
- `/gps_follower/event` 是否有 `ERROR_*`

### 5.6 安全门和最终速度

```bash
ros2 topic echo /pb2025_gps/cmd_vel_gate_status
ros2 topic echo /pb2025_gps/emergency_stop
ros2 topic echo /cmd_vel
ros2 topic info /cmd_vel --verbose
```

如果车不动，优先看 `/pb2025_gps/cmd_vel_gate_status`，它应说明被哪一项条件挡住。

## 6. 常见问题排查

### 6.1 节点互相看不到

检查所有终端：

```bash
echo $ROS_DOMAIN_ID
ros2 node list
```

所有终端 `ROS_DOMAIN_ID` 必须一致。

### 6.2 有 topic 但没有数据

检查频率和连接：

```bash
ros2 topic hz /topic_name
ros2 topic info /topic_name --verbose
```

常见原因：

- topic 名写错
- QoS 不兼容
- 发布节点实际没启动
- 不同 `ROS_DOMAIN_ID`

### 6.3 定位 READY 但车不动

按顺序查：

```bash
ros2 topic echo /gps_mission/state
ros2 topic echo /gps_follower/event
ros2 topic echo /gps_follower/progress
ros2 topic echo /pb2025_gps/cmd_vel_raw
ros2 topic echo /pb2025_gps/cmd_vel_gate_status
ros2 topic echo /cmd_vel
ros2 topic info /cmd_vel --verbose
```

判断：

- `/pb2025_gps/cmd_vel_raw` 有速度但 `/cmd_vel` 没有：安全门挡住。
- `/pb2025_gps/cmd_vel_raw` 没速度：follower 没进入 RUNNING、路径无效、定位超时或误差过大。
- `/cmd_vel` 有速度但车不动：底盘/CAN/驱动链问题。

### 6.4 跟线偏、停车后才发现偏

重点查控制位姿和 GPS 原始位姿：

```bash
ros2 topic echo /odometry/gps_map
ros2 topic echo /pb2025_gps/odom_control
ros2 topic echo /pb2025_gps/pose_filter_debug
ros2 topic echo /gps_follower/progress
```

预期：

- follower 使用 `/pb2025_gps/odom_control`
- `raw_filtered_distance` 不长期超过 `0.4`
- `cross_track_error_abs` 能及时反映偏差

### 6.5 Vizanti/RViz 抖动

当前优先保证控制低延迟，允许显示有一定抖动。

显示相关查：

```bash
ros2 topic echo /pb2025_gps/odom_map_smooth
ros2 topic echo /pb2025_gps/map_odom_debug
ros2 run tf2_ros tf2_echo map base_footprint
```

不要只凭 Vizanti 画面判断控制是否异常，应同时看 `/pb2025_gps/odom_control` 和 `/gps_follower/progress`。

### 6.6 TF 冲突

检查：

```bash
ros2 topic info /tf --verbose
ros2 run tf2_tools view_frames
```

原则：

- `map -> odom`：`mvp_map_base_tf_bridge`
- `odom -> base_footprint`：底盘或本地 odom 权威节点
- 不要让两个节点同时发布同一对 frame

## 7. 快速验收清单

启动完整系统后执行：

```bash
ros2 node list | sort
ros2 param get /gps_path_follower odom_topic
ros2 topic hz /gps/fix
ros2 topic hz /gps/heading_imu
ros2 topic hz /odometry/gps_map
ros2 topic echo /pb2025_gps/localization_status
ros2 topic echo /pb2025_gps/odom_control
ros2 topic echo /pb2025_gps/pose_filter_debug
ros2 topic echo /pb2025_gps/map_odom_debug
ros2 topic echo /gps_follower/progress
ros2 topic echo /gps_follower/event
ros2 topic echo /pb2025_gps/cmd_vel_gate_status
ros2 topic info /cmd_vel --verbose
ros2 topic info /tf --verbose
```

通过标准：

- `/gps_path_follower` 的 `odom_topic` 是 `/pb2025_gps/odom_control`
- `/pb2025_gps/localization_status` 是 `READY`
- `/pb2025_gps/pose_filter_debug` 的 `raw_filtered_distance` 不长期超过 `0.4`
- `/pb2025_gps/map_odom_debug` 在误差大时 `alpha_used` 明显增大
- `/cmd_vel` 只有 `cmd_vel_safety_gate` 一个业务发布者
- 如果停车，`/gps_follower/event` 或 `/pb2025_gps/cmd_vel_gate_status` 能看到明确原因
