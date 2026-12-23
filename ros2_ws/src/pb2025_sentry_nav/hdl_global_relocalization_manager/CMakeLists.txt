cmake_minimum_required(VERSION 3.8)
project(hdl_global_relocalization_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

# GeographicLib（不同系统可能是 GeographicLib 或 geographiclib）
find_package(GeographicLib REQUIRED)

# hdl_global_localization（提供 QueryGlobalLocalization srv 头文件）
find_package(hdl_global_localization REQUIRED)

add_executable(hdl_global_relocalization_manager_node
  src/hdl_global_relocalization_manager_node.cpp
)

ament_target_dependencies(hdl_global_relocalization_manager_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  hdl_global_localization
)

# GeographicLib 可能需要显式链接
target_link_libraries(hdl_global_relocalization_manager_node
  GeographicLib::GeographicLib
)

install(TARGETS hdl_global_relocalization_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
