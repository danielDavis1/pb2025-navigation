# GNSS_RTK Integration Plan

## Goal

Integrate GNSS/RTK as a side-band observer for diagnosis, recording, and visualization only.

## Principles

- Do not publish `cmd_vel`.
- Do not replace `point_lio`.
- Do not change `detour_follow_path`.
- Do not modify the current navigation chain.

## Stage 1

- Subscribe to `/gps/fix`, `/gps/diag`, `/odom`, `/aft_mapped_to_init`, `/tf`
- Publish:
  - `/gps/quality`
  - `/gps/rtk_available`
  - `/gps/diagnostic`
  - `/gps/status_text`

## Indoor Checks

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic echo /gps/quality
ros2 topic echo /gps/rtk_available
ros2 topic echo /gps/status_text
```

## Outdoor Checks

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic echo /gps/fix
ros2 topic echo /gps/quality
ros2 topic echo /gps/rtk_available
```

## Recording

```bash
source /opt/ros/humble/setup.bash
source /home/tom/Downloads/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 bag record /gps/fix /gps/diag /gps/vel /livox/imu /odom /tf /registered_scan /terrain_map_ext /path /traj_preview /vizanti_waypoints_path /gps/quality /gps/rtk_available /gps/diagnostic
```

## Rollback

Stop only this node:

```bash
pkill -f gps_quality_monitor.py
```

The existing radar navigation chain remains unchanged.
