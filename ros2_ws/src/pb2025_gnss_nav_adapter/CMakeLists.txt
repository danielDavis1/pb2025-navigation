cmake_minimum_required(VERSION 3.8)
project(pb2025_gnss_nav_adapter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(livox_obstacle_scan_filter
  src/livox_obstacle_scan_filter.cpp
)
ament_target_dependencies(livox_obstacle_scan_filter
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/nav_stack_manager.py
  scripts/route_task_manager.py
  scripts/gnss_heading_to_imu.py
  scripts/gps_fix_to_map_odometry.py
  scripts/analyze_global_drift.py
  scripts/diagnose_heading_chain.py
  scripts/compare_drift_runs.py
  scripts/summarize_heading_offset_calibration.py
  scripts/suggest_map_xy_adjustment.py
  scripts/generate_wms_map_picker.py
  scripts/calibrate_map_yaw.py
  scripts/selftest_followpath_chain.py
  scripts/send_test_path.py
  scripts/vizanti_followpath_bridge.py
  scripts/localization_ready_gate.py
  scripts/b_bringup_supervisor.py
  scripts/set_map_gnss_datum.py
  scripts/verify_heading_enu_convention.py
  scripts/check_tf_publishers.py
  scripts/n100_imu_driver.py
  scripts/livox_obstacle_filter.py
  scripts/diagnose_obstacle_scan_tf.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  livox_obstacle_scan_filter
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
