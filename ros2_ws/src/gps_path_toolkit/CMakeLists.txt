cmake_minimum_required(VERSION 3.20)
project(gps_path_toolkit)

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
    scripts/gps_path_publisher.py
    scripts/fit_map_alignment.py
    scripts/gps_tf_logger.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
