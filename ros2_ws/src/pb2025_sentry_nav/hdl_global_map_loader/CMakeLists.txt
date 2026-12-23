cmake_minimum_required(VERSION 3.8)
project(hdl_global_map_loader)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(hdl_global_localization REQUIRED)

add_executable(hdl_global_map_loader_node
  src/hdl_global_map_loader_node.cpp
)


ament_target_dependencies(hdl_global_map_loader_node
  rclcpp
  sensor_msgs
  pcl_conversions
  hdl_global_localization
)

target_include_directories(hdl_global_map_loader_node PRIVATE
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(hdl_global_map_loader_node
  ${PCL_LIBRARIES}
)

install(TARGETS
  hdl_global_map_loader_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
