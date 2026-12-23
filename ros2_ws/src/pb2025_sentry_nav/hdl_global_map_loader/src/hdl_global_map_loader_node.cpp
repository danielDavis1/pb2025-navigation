#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "hdl_global_localization/srv/set_global_map.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/common.h> 
using namespace std::chrono_literals;
using SetGlobalMap = hdl_global_localization::srv::SetGlobalMap;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("hdl_global_map_loader");

  // 声明参数
  node->declare_parameter<std::string>("map_pcd_path", "/home/tom/Downloads/ros2_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality/yuanqu.pcd");
  node->declare_parameter<std::string>("frame_id", "map");
  node->declare_parameter<std::string>("set_global_map_service",
                                       "/set_global_map");

  // 读取参数
  std::string map_pcd_path;
  std::string frame_id;
  std::string service_name;

  node->get_parameter("map_pcd_path", map_pcd_path);
  node->get_parameter("frame_id", frame_id);
  node->get_parameter("set_global_map_service", service_name);

  if (map_pcd_path.empty()) {
    RCLCPP_ERROR(node->get_logger(),
                 "Parameter 'map_pcd_path' is empty. Please set a valid PCD file path.");
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Loading PCD map from: %s", map_pcd_path.c_str());

  // 加载 PCD 文件（假设点类型为 XYZI，可根据你自己的地图修改）
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
  if (pcl::io::loadPCDFile(map_pcd_path, *cloud) < 0) {
    RCLCPP_ERROR(node->get_logger(), "Failed to load PCD file: %s", map_pcd_path.c_str());
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Loaded PCD: %u points", cloud->points.size());

  pcl::PointXYZI min_pt, max_pt;

  pcl::getMinMax3D(*cloud, min_pt, max_pt);

  RCLCPP_INFO(
    node->get_logger(),
    "PCD bounds x:[%.3f, %.3f] y:[%.3f, %.3f] z:[%.3f, %.3f]",
    min_pt.x, max_pt.x,
    min_pt.y, max_pt.y,
    min_pt.z, max_pt.z
    );
  // 转成 ROS2 的 PointCloud2
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(*cloud, cloud_msg);
  cloud_msg.header.frame_id = frame_id;
  cloud_msg.header.stamp = node->now();

  // 创建 service client
  auto client = node->create_client<SetGlobalMap>(service_name);

  RCLCPP_INFO(node->get_logger(),
              "Waiting for service [%s] ...", service_name.c_str());

  // 等待 service 可用
  while (!client->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(node->get_logger(),
                   "Interrupted while waiting for service. Exiting.");
      rclcpp::shutdown();
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Service not available, waiting again...");
  }

  // 构造请求
  auto request = std::make_shared<SetGlobalMap::Request>();
  request->global_map = cloud_msg;

  RCLCPP_INFO(node->get_logger(),
              "Calling service [%s] to set global map ...", service_name.c_str());

  auto future = client->async_send_request(request);

  // 等待返回
  auto status = rclcpp::spin_until_future_complete(node, future, 30s);
  if (status != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "Failed to call SetGlobalMap service.");
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Global map successfully set on hdl_global_localization.");

  rclcpp::shutdown();
  return 0;
}
