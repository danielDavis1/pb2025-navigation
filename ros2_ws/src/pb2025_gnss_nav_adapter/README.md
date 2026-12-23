# pb2025_gnss_nav_adapter

External adapter package for running `pb2025_sentry_nav` in GNSS + IMU mode without modifying upstream source code.

## What it does

- Uses `RTK-GNSS + IMU + robot_localization` as the main localization chain
- Uses `/odometry/gps_map(frame_id=map)` as the formal GNSS position input for `ekf_global`
- Reuses existing LiDAR obstacle perception and Nav2 stacks
- Adds a task-manager structure with switchable route execution backends
- Default backend is `detour`: task manager + Vizanti follow-path bridge + existing `detour_manager`
- Adds `nav2_collision_monitor` as a final safety layer
- Supports scheme A: orthophoto/WMS base map + hand-drawn route + local obstacle avoidance
- Provides a datum helper script for map and GNSS alignment

## New structure

- `route_task_manager.py`
  - task management layer
  - patrol mode switching
  - backend selection
  - unified pause / resume / stop topics
- `vizanti_followpath_bridge.py`
  - detour backend route executor
  - subscribes `/vizanti_waypoints_path`
  - sends `FollowPath`
  - cooperates with `detour_manager` takeover
- `detour_manager`
  - local detour decision and detour planning

Future backend slot:

- `mppi`
  - keep task manager unchanged
  - add a second execution backend and switch at runtime

## Main launch

```bash
ros2 launch pb2025_gnss_nav_adapter gnss_followpath_bringup.launch.py imu_topic:=/livox/imu
```

## GNSS Global Chain

- `ekf_local` keeps using `/odometry/local` motion as the odom-layer estimate.
- `gps_fix_to_map_odometry.py` projects `/gps/fix` into `/odometry/gps_map` with `frame_id=map`.
- `ekf_global` fuses:
  - `/odometry/gps_map` x/y
  - `/odometry/local` vx/vy/wz
- `/gps/heading_imu` is not fused directly into `ekf_global`.
- `navsat_transform` remains available for GNSS tooling and diagnostics, but `/odometry/gps(frame_id=odom)` is not the formal global EKF position input anymore.

Current deployment assumption:

- `gps_offset_x=0.0`
- `gps_offset_y=0.0`

Under this assumption, `/odometry/gps_map` must remain valid even if `/gps/heading_imu` is absent during startup.

Formal pre-deployment checks:

- `/odometry/gps_map.header.frame_id == map`
- `/odometry/gps_map.child_frame_id == base_footprint`
- `/odometry/global` no longer shows the previous `map->odom` feedback-style drift amplification in stationary tests
- `/gps/heading_imu` is not used by `ekf_global`, only by `navsat_transform` and future non-zero GPS lever-arm scenarios

## Vizanti Defaults

- The formal Vizanti fixed frame for this project is `map`.
- The factory orthophoto base layer should come from the WMS tile proxy:
  - `http://<browser-host>:5055/tiles/{z}/{x}/{y}.png`
- The formal robot display layer should follow `base_footprint`.
- The project default Vizanti layout is stored at:
  - `config/vizanti_factory_default_layout.json`
- That layout is intended to open with:
  - factory WMS tiles visible
  - robot visible
  - camera centered on the factory block

Current factory default view is derived from `datum.yaml` and `wms_map.yaml` and centers around:

- `x ~= 74.99`
- `y ~= 17.24`

## Datum helper

```bash
ros2 run pb2025_gnss_nav_adapter set_map_gnss_datum.py --help
```

## Scheme A

The intended deployment mode is:

- WMS orthophoto as Vizanti base map
- GNSS projected directly into `EPSG:32651`
- manual route drawing on the orthophoto
- `detour_follow_path + detour_manager` for execution
- LiDAR local obstacle avoidance only

In this mode, the occupancy grid launched in the adapter is only a bootstrap fallback.
The final operator map should come from the WMS layer declared in `config/datum.yaml`.
