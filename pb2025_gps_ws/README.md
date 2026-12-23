# pb2025_gps_mission_system

Independent ROS2 Humble workspace for the PB2025 pure GPS mission MVP.

This workspace is separate from `/home/tom/Downloads/ros2_ws`. The old workspace is only a runtime source for localization topics on the real vehicle; do not copy, modify, or depend on its source code from this workspace.

## Real Vehicle Runbook

Full real-vehicle startup, restart, safety checks, and debugging commands are documented in:

```text
docs/REAL_VEHICLE_RUNBOOK.md
```

## Architecture

```text
/vizanti_waypoints_path or /gps_mission/load_path
  -> mission_server
  -> /gps_mission/raw_path
  -> path_processor
  -> /gps_mission/active_path
  -> gps_path_follower
  -> /pb2025_gps/cmd_vel_raw
  -> cmd_vel_safety_gate
  -> /cmd_vel
```

`gps_path_follower` consumes `/gps/heading_imu`, which is already calibrated as ROS ENU yaw. It does not apply another `/gps/heading_deg` offset.

## Build

```bash
cd /home/tom/Downloads/pb2025_gps_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Shortcut:

```bash
/home/tom/Downloads/pb2025_gps_ws/scripts/build_gps_ws.sh
```

## Fake Sim

Start the full local fake sim stack:

```bash
cd /home/tom/Downloads/pb2025_gps_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pb2025_gps_mission_bringup gps_mission_fake_sim.launch.py
```

Shortcut:

```bash
/home/tom/Downloads/pb2025_gps_ws/scripts/run_fake_sim.sh
```

The fake sim launch starts:

- `fake_gps_vehicle_sim`
- `localization_guard_gps_only`
- `mission_server`
- `path_processor`
- `gps_path_follower`
- `cmd_vel_safety_gate`

## Real Vehicle MVP

Start the old system only for runtime localization inputs:

- `/odometry/gps_map`
- `/gps/heading_imu`

Then start the GPS mission MVP:

```bash
cd /home/tom/Downloads/pb2025_gps_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pb2025_gps_mission_bringup gps_mission_mvp.launch.py
```

Shortcut:

```bash
/home/tom/Downloads/pb2025_gps_ws/scripts/run_mvp_with_existing_localization.sh
```

The MVP launch starts:

- `localization_guard_gps_only`
- `mission_server`
- `path_processor`
- `gps_path_follower`
- `cmd_vel_safety_gate`

It does not start fake GPS, Nav2, detour manager, collision monitor, EKF, GNSS drivers, or chassis drivers.

## Check `/cmd_vel` Ownership

Before moving the real robot, confirm the old Nav2 chain is not also publishing `/cmd_vel`:

```bash
ros2 topic info /cmd_vel --verbose
```

Expected: only `cmd_vel_safety_gate` from this workspace publishes `/cmd_vel`.

If an old Nav2, smoother, collision monitor, or base driver control node is also publishing `/cmd_vel`, stop the old control chain first.

## Load Test Path

Using the mission service:

```bash
ros2 service call /gps_mission/load_path pb2025_mission_msgs/srv/LoadMission "{mission_id: 'test_path', overwrite_existing: true, path: {header: {frame_id: 'map'}, poses: [{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}, {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}]}}"
```

Or publish a Vizanti-style path:

```bash
ros2 topic pub --once /vizanti_waypoints_path nav_msgs/msg/Path "
header:
  frame_id: map
poses:
- header:
    frame_id: map
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {w: 1.0}
- header:
    frame_id: map
  pose:
    position: {x: 2.0, y: 0.0, z: 0.0}
    orientation: {w: 1.0}
"
```

## Mission Commands

Enable command output and start:

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'ENABLE_CMD'}"
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'START'}"
```

Pause, resume, stop:

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'PAUSE'}"
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'RESUME'}"
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'STOP'}"
```

Disable motion output for dry-run:

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'DISABLE_CMD'}"
```

Reload the most recent mission JSON:

```bash
ros2 service call /gps_mission/command pb2025_mission_msgs/srv/MissionCommand "{command: 'RELOAD_LAST'}"
```

## Debug Topics

```bash
ros2 topic echo /gps_mission/state
ros2 topic echo /gps_mission/raw_path
ros2 topic echo /gps_mission/active_path
ros2 topic echo /gps_follower/progress
ros2 topic echo /gps_follower/debug_target
ros2 topic echo /gps_follower/debug_projection
ros2 topic echo /gps_follower/event
ros2 topic echo /pb2025_gps/cmd_vel_raw
ros2 topic echo /cmd_vel
ros2 topic echo /pb2025_gps/cmd_vel_gate_status
ros2 topic echo /pb2025_gps/localization_status
```

## Safety Gates

`cmd_vel_safety_gate` only forwards `/pb2025_gps/cmd_vel_raw` to `/cmd_vel` when all conditions are true:

- mission state is `RUNNING`
- `cmd_vel_enabled == true`
- localization ready is true
- emergency stop is false
- raw command is not timed out
- mission state is not timed out
- localization ready is not timed out

Any blocked condition publishes zero velocity continuously.

## Main Config Files

```text
src/pb2025_gps_mission_bringup/config/mission_server.yaml
src/pb2025_gps_mission_bringup/config/path_processor.yaml
src/pb2025_gps_mission_bringup/config/gps_path_follower.yaml
src/pb2025_gps_mission_bringup/config/localization_guard.yaml
src/pb2025_gps_mission_bringup/config/fake_gps_sim.yaml
src/pb2025_gps_mission_bringup/config/cmd_vel_safety_gate.yaml
```

## Current Scope

Implemented MVP nodes:

- mission load/save and state machine basics
- path validation, deduplication, resampling, yaw, accumulated `s`
- GPS pure pursuit follower
- command velocity safety gate
- localization readiness guard
- fake GPS vehicle simulator
- launch/config/scripts

Reserved for later:

- corner smoothing
- AB line / AB curve modes
- full START pose and heading checks
- REST/MQTT integration
- detour recovery
- coverage planning
- recharge and multi-robot behavior
