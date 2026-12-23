cmake_minimum_required(VERSION 3.8)
project(path_to_follow_path)

# 编译选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
# 可执行节点
add_executable(path_to_follow_path_node
  src/path_to_follow_path_node.cpp
)

# 关联依赖
ament_target_dependencies(path_to_follow_path_node
  rclcpp
  rclcpp_action
  nav_msgs
  nav2_msgs
  std_msgs
  geometry_msgs
  tf2_ros
)

# 安装节点
install(
  TARGETS path_to_follow_path_node
  DESTINATION lib/${PROJECT_NAME}
)

# 如果后面有 launch 文件，这里一起安装
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
