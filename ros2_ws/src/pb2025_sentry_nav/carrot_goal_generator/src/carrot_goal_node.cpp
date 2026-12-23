#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

class CarrotGoalNode : public rclcpp::Node
{
public:
  CarrotGoalNode()
  : Node("carrot_goal_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // -------- 参数（你只需要改默认值或用 launch/yaml 配）--------
    path_topic_ = declare_parameter<std::string>("path_topic", "/vizanti_waypoints_path");
    goal_topic_ = declare_parameter<std::string>("goal_topic", "goal_update");  // GoalUpdater 默认订阅话题
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "gimbal_yaw_fake");
    lookahead_dist_ = declare_parameter<double>("lookahead_dist", 2.0);
    publish_hz_ = declare_parameter<double>("publish_hz", 10.0);
    stop_at_end_ = declare_parameter<bool>("stop_at_end", true);
    end_hold_sec_ = declare_parameter<double>("end_hold_sec", 2.0);

    // -------- 通信 --------
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      path_topic_, rclcpp::QoS(1).transient_local(),
      std::bind(&CarrotGoalNode::on_path, this, std::placeholders::_1));

    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic_, rclcpp::QoS(10));

    // 定时发布
    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_hz_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&CarrotGoalNode::on_timer, this));

    RCLCPP_INFO(get_logger(), "carrot_goal_node started: path_topic=%s goal_topic=%s",
                path_topic_.c_str(), goal_topic_.c_str());
  }

private:
  void on_path(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (msg->poses.size() < 2) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Path too short, ignoring.");
      return;
    }

    path_ = *msg;
    if (path_.header.frame_id.empty()) {
      path_.header.frame_id = global_frame_;
    }

    // 预计算累计弧长，方便快速取“前方 lookahead 的点”
    cum_s_.clear();
    cum_s_.reserve(path_.poses.size());
    cum_s_.push_back(0.0);

    for (size_t i = 1; i < path_.poses.size(); ++i) {
      const auto & p0 = path_.poses[i - 1].pose.position;
      const auto & p1 = path_.poses[i].pose.position;
      const double ds = std::hypot(p1.x - p0.x, p1.y - p0.y);
      cum_s_.push_back(cum_s_.back() + ds);
    }

    reached_end_ = false;
    end_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  }

  void on_timer()
  {
    if (path_.poses.size() < 2 || cum_s_.size() != path_.poses.size()) {
      return;
    }

    // 已到终点：按需保持一段时间后停止发布
    if (reached_end_) {
      if (!stop_at_end_) {
        publish_goal(path_.poses.back());
        return;
      }

      const auto now = this->now();
      if ((now - end_time_).seconds() < end_hold_sec_) {
        publish_goal(path_.poses.back());
      }
      return;
    }

    geometry_msgs::msg::PoseStamped robot_in_map;
    if (!get_robot_pose(robot_in_map)) {
      return;
    }

    // 1) 找最近的 path 索引
    const size_t nearest_idx = find_nearest_index(robot_in_map);

    // 2) 取“前方 lookahead_dist_”对应的弧长位置
    const double target_s = std::min(cum_s_.back(), cum_s_[nearest_idx] + lookahead_dist_);

    // 3) 弧长插值得到目标点
    geometry_msgs::msg::PoseStamped carrot_pose = interpolate_pose(target_s);

    // 4) 到终点判定
    if (std::abs(target_s - cum_s_.back()) < 1e-3) {
      reached_end_ = true;
      end_time_ = this->now();
    }

    goal_pub_->publish(carrot_pose);
  }

  bool get_robot_pose(geometry_msgs::msg::PoseStamped & robot_in_map)
  {
    geometry_msgs::msg::PoseStamped base_pose;
    base_pose.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());  // 关键：0 = latest
    base_pose.header.frame_id = base_frame_;
    base_pose.pose.orientation.w = 1.0;

    try {
        robot_in_map = tf_buffer_.transform(
        base_pose,
        path_.header.frame_id,                 // 通常是 "map"
        tf2::durationFromSec(0.2));            // 超时给大一点更稳
        return true;
    } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "TF transform failed: %s", e.what());
        return false;
    }
   }

  size_t find_nearest_index(const geometry_msgs::msg::PoseStamped & robot_in_map) const
  {
    size_t best_idx = 0;
    double best_d2 = std::numeric_limits<double>::max();

    for (size_t i = 0; i < path_.poses.size(); ++i) {
      const auto & p = path_.poses[i].pose.position;
      const double dx = p.x - robot_in_map.pose.position.x;
      const double dy = p.y - robot_in_map.pose.position.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_idx = i;
      }
    }
    return best_idx;
  }

  geometry_msgs::msg::PoseStamped interpolate_pose(double target_s) const
  {
    geometry_msgs::msg::PoseStamped out;
    out.header.stamp = this->now();
    out.header.frame_id = path_.header.frame_id;

    // 边界
    if (target_s <= 0.0) {
      out = path_.poses.front();
      out.header = out.header;
      return out;
    }
    if (target_s >= cum_s_.back()) {
      out = path_.poses.back();
      out.header = out.header;
      return out;
    }

    // 找到区间 [i-1, i]
    const auto it = std::lower_bound(cum_s_.begin(), cum_s_.end(), target_s);
    const size_t i = static_cast<size_t>(std::distance(cum_s_.begin(), it));
    const size_t i0 = (i == 0) ? 0 : (i - 1);
    const size_t i1 = i;

    const double s0 = cum_s_[i0];
    const double s1 = cum_s_[i1];
    const double ratio = (s1 > s0) ? (target_s - s0) / (s1 - s0) : 0.0;

    const auto & p0 = path_.poses[i0].pose.position;
    const auto & p1 = path_.poses[i1].pose.position;

    out.pose.position.x = p0.x + ratio * (p1.x - p0.x);
    out.pose.position.y = p0.y + ratio * (p1.y - p0.y);
    out.pose.position.z = 0.0;

    // 朝向：按路径切线方向给 yaw（更稳定）
    const double yaw = std::atan2(p1.y - p0.y, p1.x - p0.x);
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    out.pose.orientation = tf2::toMsg(q);

    return out;
  }

  void publish_goal(const geometry_msgs::msg::PoseStamped & pose)
  {
    geometry_msgs::msg::PoseStamped msg = pose;
    msg.header.stamp = this->now();
    msg.header.frame_id = path_.header.frame_id;
    goal_pub_->publish(msg);
  }

private:
  // Topics / frames
  std::string path_topic_;
  std::string goal_topic_;
  std::string global_frame_;
  std::string base_frame_;

  // Params
  double lookahead_dist_{2.0};
  double publish_hz_{10.0};
  bool stop_at_end_{true};
  double end_hold_sec_{2.0};

  // State
  nav_msgs::msg::Path path_;
  std::vector<double> cum_s_;
  bool reached_end_{false};
  rclcpp::Time end_time_;

  // ROS
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CarrotGoalNode>());
  rclcpp::shutdown();
  return 0;
}
