# PB2025 户外移动机器人导航

ROS 2 Humble · Scout · Vizanti · Nav2 · OpenClaw

按定位来源分为三种方案。01 和 03 共用雷达与导航代码，02 是独立的 GPS 循迹工作区。编号用于查找源码和演示，三个方案没有统一的运行时切换开关。

| 方案 | 位置与航向 | 任务和绕障 | 入口 |
|---|---|---|---|
| 01 纯雷达（无 RTK） | MID360 + IMU，Point-LIO，先验 PCD 重定位 | Vizanti 画线或 OpenClaw 选轨迹，Nav2 循迹和局部绕障 | [雷达实车启动](ros2_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/launch/rm_navigation_reality_launch.py) |
| 02 RTK + 航向（无雷达） | UM982 位置与双天线航向，航向以 IMU 消息传递 | 自研循迹、安全门，未接入雷达绕障 | [GPS 实车手册](pb2025_gps_ws/docs/REAL_VEHICLE_RUNBOOK.md) |
| 03 RTK + 雷达多传感器 | GNSS 提供全局位置，本地 EKF 可用雷达里程计或轮速 + IMU | Vizanti 卫星图画线、Nav2 跟踪、雷达避障 | [融合入口](ros2_ws/src/pb2025_gnss_nav_adapter/launch/gnss_followpath_bringup.launch.py) |

## 实车录屏

以下 GIF 自动循环播放，覆盖完整录屏。需要查看文字细节时，可下载 1920 × 1080 原片。[原片校验值](media/SHA256SUMS)

### 01 · 雷达导航与 OpenClaw 指令

![OpenClaw 巡检指令与 Vizanti 点云地图](media/01-lidar-openclaw.gif)

16 倍速 · 约 26 秒 · [下载原片（2026-03-27，7 分 04 秒）](media/01-lidar-openclaw.webm?raw=true)

### 03 · RTK 与雷达导航

![Vizanti 卫星图上的车辆运动与循迹](media/03-rtk-lidar.gif)

4 倍速 · 约 23 秒 · [下载原片（2026-06-05，1 分 31 秒）](media/03-rtk-lidar.webm?raw=true)

录像归类来自实车操作者。仓库保存整理时的源码，未锁定录制当天的提交和启动参数。02 暂无对应录屏。

## 系统框架

```mermaid
flowchart TD
  V[Vizanti 手绘轨迹] --> B[03 路径桥接]
  V --> A[01 路径接收]
  O[OpenClaw 巡检指令] --> T[01 选择已存轨迹]
  T --> F[Nav2 FollowPath]
  A --> F
  B --> F
  L[01 Point-LIO + Small GICP] --> F
  E[03 本地 EKF + GNSS 全局 EKF] --> F
  R[雷达障碍物] --> D[局部代价地图与 detour_manager]
  D --> S[SmacPlanner2D 绕行并回线]
  S --> F
  F --> C[底盘速度控制]
  V --> M[02 任务服务与路径处理]
  G[RTK 位置与航向] --> P[GPS 跟踪器]
  M --> P
  P --> H[速度安全门]
  H --> C
```

### 01 · 雷达与 OpenClaw

[定位启动文件](ros2_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py)负责在非建图模式加载先验点云并进行配准。先确认地图匹配有效，再执行轨迹。移动几米可帮助积累点云，不能用行驶距离代替重定位成功判据。

[OpenClaw 巡检脚本](openclaw/robot-inspection/)通过 `/traj_clear_selected`、`/traj_next`、`/traj_execute_selected` 操作 [detour_follow_path](ros2_ws/src/pb2025_sentry_nav/detour_follow_path/)。脚本会实际发出运动任务，拍照功能还需要相机与 cv_bridge。雷达启动文件不会自动启动 OpenClaw。

### 02 · 独立 RTK 循迹

[任务系统](pb2025_gps_ws/)使用 `/vizanti_waypoints_path → mission_server → path_processor → gps_path_follower → cmd_vel_safety_gate → /cmd_vel`。这里的 `/gps/heading_imu` 来自 GNSS 航向，不能据此认定融合了独立惯导。先在无实车连接的环境中验证模拟链路。

```bash
cd pb2025_gps_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch pb2025_gps_mission_bringup gps_mission_fake_sim.launch.py
```

### 03 · RTK 与雷达

- [本地 EKF](ros2_ws/src/pb2025_gnss_nav_adapter/config/robot_localization/ekf_local.yaml)订阅 /odometry/lidar_raw 与 IMU，需另确认雷达里程计发布者在线。[全局 EKF](ros2_ws/src/pb2025_gnss_nav_adapter/config/robot_localization/ekf_global.yaml)使用 /odometry/local 和 /odometry/gps_map，输出 map → odom。
- [隔离配置](ros2_ws/src/pb2025_gnss_nav_adapter/launch/gnss_followpath_b_bringup.launch.py)使用底盘里程计与 N100 IMU，雷达仍负责障碍感知。仅凭录屏无法判定 6 月 5 日使用哪种配置，也无法确认当时启用了 PCD 重定位。
- 卫星底图和 PCD 需要以实测控制点统一原点与朝向。检查 map → odom 只有一个发布者，避免全局 EKF 和 Small GICP 同时修正。地图抖动时先比较 /odometry/gps_map_raw、/odometry/gps_map 和 map → odom 的时间序列。若 RViz 稳定而 Vizanti 抖动，再查 rosbridge 负载和浏览器刷新。

### 循迹与绕障

[雷达配置](ros2_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params.yaml)使用 OmniPidPursuit，[GNSS 配置](ros2_ws/src/pb2025_gnss_nav_adapter/config/nav2_params_gnss_followpath.yaml)使用 RPP。两者的 Detour2D 都配置为 SmacPlanner2D。启用 [detour_manager](ros2_ws/src/pb2025_sentry_nav/detour_manager/config/detour_manager.yaml)后，阻塞时沿原路径搜索回归点，配置要求越过阻塞点 3 米，搜索上限 8 米。绕行成功后恢复主路径。当前配置未启用 MPPI。

## 使用边界

两个工作区分开构建。datum.yaml 和 wms_map.yaml 已将现场坐标置零，服务地址为占位符，必须重新配置。实车部署前按现场补齐底盘驱动、Vizanti、传感器依赖、地图、轨迹与标定，核对脚本绝对路径、串口、CAN 和急停。只允许一套导航链控制底盘。仓库不含现场 PCD、栅格图、历史 rosbag、构建目录或 OpenClaw 账户配置。

雷达工程基于 [SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav)，本地基线为 050cef53bf6c09b569e6aa079c2a976d14f821b4，包含工作区修改。各组件沿用各自的许可和署名。
