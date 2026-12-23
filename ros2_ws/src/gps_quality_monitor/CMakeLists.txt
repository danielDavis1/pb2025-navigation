cmake_minimum_required(VERSION 3.20)
project(gps_quality_monitor)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(
  DIRECTORY
    launch
    param
    resource
    docs
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/gps_quality_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
