#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"

#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace manual_path_planner
{

class ManualPathPlanner : public nav2_core::GlobalPlanner
{
public:
  ManualPathPlanner() = default;
  ~ManualPathPlanner() override = default;

  // 配置：初始化节点指针、TF、costmap、参数，并订阅手动画 Path
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    node_ = parent;
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("Failed to lock node in ManualPathPlanner::configure");
    }

    name_ = name;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    global_frame_ = costmap_ros_->getGlobalFrameID();

    // 参数：手动画 Path 的 topic + 插值分辨率
    nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".manual_path_topic",
      rclcpp::ParameterValue("/vizanti_waypoints_path"));

    nav2_util::declare_parameter_if_not_declared(
      node, name_ + ".interpolate_resolution",
      rclcpp::ParameterValue(0.1));

    node->get_parameter(name_ + ".manual_path_topic", manual_path_topic_);
    node->get_parameter(name_ + ".interpolate_resolution", interpolate_resolution_);

    RCLCPP_INFO(
      node->get_logger(),
      "[ManualPathPlanner] configure: manual_path_topic=%s, resolution=%.3f, global_frame=%s",
      manual_path_topic_.c_str(), interpolate_resolution_, global_frame_.c_str());

    // 订阅“手动画 Path”
    path_sub_ = node->create_subscription<nav_msgs::msg::Path>(
      manual_path_topic_,
      rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&ManualPathPlanner::pathCallback, this, std::placeholders::_1));
  }

  void cleanup() override
  {
    auto node = node_.lock();
    if (node) {
      RCLCPP_INFO(node->get_logger(), "[ManualPathPlanner] cleanup");
    }
    path_sub_.reset();
    latest_path_.reset();
  }

  void activate() override
  {
    auto node = node_.lock();
    if (node) {
      RCLCPP_INFO(node->get_logger(), "[ManualPathPlanner] activate");
    }
  }

  void deactivate() override
  {
    auto node = node_.lock();
    if (node) {
      RCLCPP_INFO(node->get_logger(), "[ManualPathPlanner] deactivate");
    }
  }

  // ⚠ Humble 的接口返回 nav_msgs::msg::Path
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & /*goal*/) override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("Failed to lock node in ManualPathPlanner::createPlan");
    }

    nav_msgs::msg::Path plan;
    plan.header.frame_id = global_frame_;
    plan.header.stamp = start.header.stamp;

    std::shared_ptr<nav_msgs::msg::Path> path_copy;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_path_) {
        RCLCPP_WARN(
          node->get_logger(),
          "[ManualPathPlanner] No manual path received yet on %s, returning empty plan.",
          manual_path_topic_.c_str());
        return plan;
      }
      path_copy = std::make_shared<nav_msgs::msg::Path>(*latest_path_);
    }

    if (path_copy->poses.size() < 2u) {
      RCLCPP_WARN(
        node->get_logger(),
        "[ManualPathPlanner] Manual path has <2 poses, returning it directly.");
      plan.poses = path_copy->poses;
      return plan;
    }

    RCLCPP_INFO(
      node->get_logger(),
      "[ManualPathPlanner] Using manual path with %zu poses to create plan.",
      path_copy->poses.size());

    // 根据手动画 Path + 当前 start，生成稠密 Path
    nav_msgs::msg::Path dense_path =
      buildDensePathFromManualPath(start, *path_copy, interpolate_resolution_);

    if (dense_path.poses.empty()) {
      RCLCPP_WARN(
        node->get_logger(),
        "[ManualPathPlanner] Dense path is empty after processing, returning empty plan.");
      return plan;
    }

    plan = dense_path;
    RCLCPP_INFO(
      node->get_logger(),
      "[ManualPathPlanner] Final plan size = %zu", plan.poses.size());

    return plan;
  }

protected:
  // 收到手动画 Path 的回调
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    auto node = node_.lock();
    if (!node) {
      return;
    }

    if (msg->poses.empty()) {
      RCLCPP_WARN(
        node->get_logger(),
        "[ManualPathPlanner] Received empty manual path, ignoring.");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    latest_path_ = msg;
    RCLCPP_INFO(
      node->get_logger(),
      "[ManualPathPlanner] Got new manual path with %zu poses.", msg->poses.size());
  }

  // 构建稠密路径：
  // 1. 在手动画 Path 上找离当前 start 最近的点；
  // 2. 从那个点开始往后，按 resolution 插值补点；
  // 3. yaw 按 path 切线方向设置。
  nav_msgs::msg::Path buildDensePathFromManualPath(
    const geometry_msgs::msg::PoseStamped & start,
    const nav_msgs::msg::Path & manual_path,
    double resolution)
  {
    nav_msgs::msg::Path dense;
    dense.header.frame_id = global_frame_;
    dense.header.stamp = start.header.stamp;

    if (manual_path.poses.size() < 2u) {
      dense.poses = manual_path.poses;
      return dense;
    }

    // 1) 找到手动画 Path 上离当前 start 最近的索引
    size_t nearest_idx = 0;
    double min_dist = std::numeric_limits<double>::max();
    for (size_t i = 0; i < manual_path.poses.size(); ++i) {
      double dx = manual_path.poses[i].pose.position.x - start.pose.position.x;
      double dy = manual_path.poses[i].pose.position.y - start.pose.position.y;
      double d = std::hypot(dx, dy);
      if (d < min_dist) {
        min_dist = d;
        nearest_idx = i;
      }
    }

    // 2) 从最近点开始往后插值（你也可以按需往前扩一点）
    for (size_t i = nearest_idx; i + 1 < manual_path.poses.size(); ++i) {
      const auto & p0 = manual_path.poses[i];
      const auto & p1 = manual_path.poses[i + 1];

      const auto & pos0 = p0.pose.position;
      const auto & pos1 = p1.pose.position;

      double dx = pos1.x - pos0.x;
      double dy = pos1.y - pos0.y;
      double dz = pos1.z - pos0.z;
      double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

      if (dist < 1e-6) {
        geometry_msgs::msg::PoseStamped ps = p0;
        ps.header.frame_id = global_frame_;
        ps.header.stamp = start.header.stamp;
        dense.poses.push_back(ps);
        continue;
      }

      int steps = std::max(1, static_cast<int>(dist / resolution));

      for (int k = 0; k < steps; ++k) {
        double t = static_cast<double>(k) / steps;

        geometry_msgs::msg::PoseStamped ps;
        ps.header.frame_id = global_frame_;
        ps.header.stamp = start.header.stamp;

        ps.pose.position.x = pos0.x + t * dx;
        ps.pose.position.y = pos0.y + t * dy;
        ps.pose.position.z = pos0.z + t * dz;

        // 2D：yaw 沿段方向
        double yaw = std::atan2(dy, dx);
        double half_yaw = 0.5 * yaw;
        double sin_h = std::sin(half_yaw);
        double cos_h = std::cos(half_yaw);

        ps.pose.orientation.x = 0.0;
        ps.pose.orientation.y = 0.0;
        ps.pose.orientation.z = sin_h;
        ps.pose.orientation.w = cos_h;

        dense.poses.push_back(ps);
      }
    }

    // 3) 加上最后一个原始点
    geometry_msgs::msg::PoseStamped last = manual_path.poses.back();
    last.header.frame_id = global_frame_;
    last.header.stamp = start.header.stamp;
    dense.poses.push_back(last);

    return dense;
  }

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::string global_frame_;
  std::string manual_path_topic_;
  double interpolate_resolution_{0.1};

  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;

  std::shared_ptr<nav_msgs::msg::Path> latest_path_;
  std::mutex mutex_;
};

}  // namespace manual_path_planner

// 注册为 nav2_core::GlobalPlanner 插件
PLUGINLIB_EXPORT_CLASS(
  manual_path_planner::ManualPathPlanner,
  nav2_core::GlobalPlanner)
