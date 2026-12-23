// Copyright 2025
// Licensed under the Apache License, Version 2.0.
//
// detour_manager_node.cpp (optimized)
//
// Goals:
// 1) When obstacle detected ahead -> immediately take over (publish detour_active=true),
//    cancel existing FollowPath goals if needed, then plan & execute detour.
// 2) During the whole process, detour_manager supervises: HOLD/PLAN/DETOUR/REJOIN.
// 3) Smooth handoff: only release (detour_active=false) when robot is near rejoin
//    AND the reference path ahead is clear enough to avoid controller stop-dead.
// 4) If too close / cannot detour safely -> emergency HOLD (stop) but DO NOT release.
// 5) Keep original framework as much as possible.
//
// IMPORTANT FIX (2026-01):
// - Eliminate costmap_ data race (callback writing while timer reading).
// - Use immutable shared_ptr<const Costmap> snapshot. Timer grabs snapshot under mutex
//   and uses it outside lock safely.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

namespace
{
double wrap_to_pi(double a)
{
  while (a > M_PI) {
    a -= 2.0 * M_PI;
  }
  while (a < -M_PI) {
    a += 2.0 * M_PI;
  }
  return a;
}

std::string result_code_to_string(rclcpp_action::ResultCode c)
{
  switch (c) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      return "SUCCEEDED";
    case rclcpp_action::ResultCode::ABORTED:
      return "ABORTED";
    case rclcpp_action::ResultCode::CANCELED:
      return "CANCELED";
    default:
      return "UNKNOWN";
  }
}

int64_t stamp_to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}

double path_length_xy(const nav_msgs::msg::Path & p)
{
  if (p.poses.size() < 2) {
    return 0.0;
  }
  double len = 0.0;
  for (size_t i = 1; i < p.poses.size(); ++i) {
    const auto & a = p.poses[i - 1].pose.position;
    const auto & b = p.poses[i].pose.position;
    len += std::hypot(b.x - a.x, b.y - a.y);
  }
  return len;
}

void recompute_yaw_orientation_inplace(nav_msgs::msg::Path & p)
{
  if (p.poses.size() < 2) {
    return;
  }

  for (size_t i = 0; i + 1 < p.poses.size(); ++i) {
    const auto & a = p.poses[i].pose.position;
    const auto & b = p.poses[i + 1].pose.position;
    const double yaw = std::atan2(b.y - a.y, b.x - a.x);

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    p.poses[i].pose.orientation = tf2::toMsg(q);
  }

  // last pose keep previous yaw
  p.poses.back().pose.orientation = p.poses[p.poses.size() - 2].pose.orientation;
}
}  // namespace

class DetourManagerNode : public rclcpp::Node
{
public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;

  using GoalHandleFollowPath = rclcpp_action::ClientGoalHandle<FollowPath>;
  using GoalHandleCompute = rclcpp_action::ClientGoalHandle<ComputePathToPose>;

  explicit DetourManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("detour_manager", options),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // -------------------- Params: IO --------------------
    ref_viz_topic_ = declare_parameter<std::string>("ref_viz_topic", "/vizanti_waypoints_path");
    ref_lib_topic_ = declare_parameter<std::string>("ref_lib_topic", "/traj_preview");
    costmap_topic_ = declare_parameter<std::string>("costmap_topic", "/local_costmap/costmap_raw");

    follow_path_action_ = declare_parameter<std::string>("follow_path_action", "/follow_path");
    compute_path_action_ = declare_parameter<std::string>("compute_path_action", "/compute_path_to_pose");

    detour_active_topic_ = declare_parameter<std::string>("detour_active_topic", "/detour_manager/active");
    start_topic_ = declare_parameter<std::string>("start_topic", "/traj_execute_selected");
    detour_path_viz_topic_ = declare_parameter<std::string>("detour_path_viz_topic", "/detour_manager/detour_path");
    check_samples_viz_topic_ = declare_parameter<std::string>(
      "check_samples_viz_topic", "/detour_manager/check_samples_path");

    // -------------------- Frames --------------------
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_footprint");

    // -------------------- Planner/controller --------------------
    planner_id_ = declare_parameter<std::string>("planner_id", "Detour2D");
    detour_controller_id_ = declare_parameter<std::string>("detour_controller_id", "FollowPath");
    detour_goal_checker_id_ = declare_parameter<std::string>("detour_goal_checker_id", "general_goal_checker");

    // -------------------- Detection window --------------------
    check_ahead_start_ = declare_parameter<double>("check_ahead_start", 2.0);
    check_ahead_end_ = declare_parameter<double>("check_ahead_end", 7.0);
    sample_step_ = declare_parameter<double>("sample_step", 0.20);

    // -------------------- Thresholds --------------------
    trigger_cost_threshold_ = declare_parameter<int>("trigger_cost_threshold", 220);
    lethal_cost_threshold_ = declare_parameter<int>("lethal_cost_threshold", 254);

    clearance_radius_ = declare_parameter<double>("clearance_radius", 1.2);
    detour_check_ahead_start_m_ = declare_parameter<double>("detour_check_ahead_start_m", 1.0);
    detour_check_ahead_end_m_ = declare_parameter<double>("detour_check_ahead_end_m", 2.5);
    detour_check_clearance_radius_ = declare_parameter<double>("detour_check_clearance_radius", 0.6);
    detour_block_hold_count_ = declare_parameter<int>("detour_block_hold_count", 8);
    detour_block_min_duration_sec_ = declare_parameter<double>("detour_block_min_duration_sec", 0.5);
    detour_block_grace_sec_ = declare_parameter<double>("detour_block_grace_sec", 0.8);

    detour_check_ahead_start_m_ = std::max(0.0, detour_check_ahead_start_m_);
    detour_check_ahead_end_m_ = std::max(
      detour_check_ahead_start_m_ + 0.1, detour_check_ahead_end_m_);
    detour_check_clearance_radius_ = std::max(0.1, detour_check_clearance_radius_);
    detour_block_hold_count_ = std::max(1, detour_block_hold_count_);
    detour_block_min_duration_sec_ = std::max(0.0, detour_block_min_duration_sec_);
    detour_block_grace_sec_ = std::max(0.0, detour_block_grace_sec_);

    trigger_hold_count_ = declare_parameter<int>("trigger_hold_count", 2);
    clear_hold_count_ = declare_parameter<int>("clear_hold_count", 6);
    trigger_cooldown_sec_ = declare_parameter<double>("trigger_cooldown_sec", 1.0);

    // All-candidate fail backoff (old behavior was "release"; now we HOLD)
    failure_backoff_sec_ = declare_parameter<double>("failure_backoff_sec", 2.0);

    append_ref_tail_ = declare_parameter<bool>("append_ref_tail", false);

    // -------------------- Rejoin candidates --------------------
    rejoin_ahead_dist_ = declare_parameter<double>("rejoin_ahead_dist", 10.0);
    rejoin_ahead_dist_max_ = declare_parameter<double>("rejoin_ahead_dist_max", 40.0);
    rejoin_search_step_ = declare_parameter<double>("rejoin_search_step", 2.0);

    // NEW: ensure rejoin point is beyond blocked location by some margin
    rejoin_after_block_margin_m_ = declare_parameter<double>("rejoin_after_block_margin_m", 2.0);

    rejoin_xy_tolerance_ = declare_parameter<double>("rejoin_xy_tolerance", 0.60);
    min_remaining_path_for_detour_m_ = declare_parameter<double>("min_remaining_path_for_detour_m", 1.0);
    min_remaining_path_for_detour_m_ = std::max(0.0, min_remaining_path_for_detour_m_);

    // NEW: release check window
    release_check_ahead_start_m_ = declare_parameter<double>("release_check_ahead_start_m", 2.0);
    release_check_ahead_end_m_ = declare_parameter<double>("release_check_ahead_end_m", 7.0);

    // NEW: emergency hold if obstacle is too close
    emergency_stop_dist_m_ = declare_parameter<double>("emergency_stop_dist_m", 1.2);
    emergency_clearance_radius_ = declare_parameter<double>("emergency_clearance_radius", 0.55);
    emergency_clearance_radius_ = std::max(0.1, emergency_clearance_radius_);
    // NEW: keep holding and retry planning periodically while blocked
    hold_retry_interval_sec_ = declare_parameter<double>("hold_retry_interval_sec", 1.0);
    resume_release_cooldown_sec_ = declare_parameter<double>("resume_release_cooldown_sec", 3.0);

    // NEW: takeover cancels all existing FollowPath goals
    takeover_cancel_all_goals_ = declare_parameter<bool>("takeover_cancel_all_goals", true);

    // NEW: reject crazy detour path
    max_path_length_ratio_ = declare_parameter<double>("max_path_length_ratio", 4.0);
    min_detour_path_length_m_ = declare_parameter<double>("min_detour_path_length_m", 2.0);
    post_release_cooldown_sec_ = declare_parameter<double>("post_release_cooldown_sec", 3.0);

    // -------------------- Rejoin goal safety check (local costmap) --------------------
    rejoin_goal_clearance_radius_ = declare_parameter<double>("rejoin_goal_clearance_radius", 1.2);
    rejoin_goal_cost_threshold_ = declare_parameter<int>("rejoin_goal_cost_threshold", 220);

    // -------------------- Self obstacle ignore (rear sector) --------------------
    ignore_cost_within_robot_radius_ = declare_parameter<double>("ignore_cost_within_robot_radius", 1.2);
    ignore_only_rear_sector_ = declare_parameter<bool>("ignore_only_rear_sector", true);
    ignore_rear_sector_deg_ = declare_parameter<double>("ignore_rear_sector_deg", 120.0);

    // -------------------- Stall protection --------------------
    detour_stall_timeout_sec_ = declare_parameter<double>("detour_stall_timeout_sec", 8.0);
    detour_stall_speed_threshold_ = declare_parameter<double>("detour_stall_speed_threshold", 0.02);
    detour_progress_epsilon_m_ = declare_parameter<double>("detour_progress_epsilon_m", 0.10);

    // -------------------- External control topics (kept) --------------------
    pause_topic_ = declare_parameter<std::string>("pause_topic", "/pause_follow_path");
    resume_topic_ = declare_parameter<std::string>("resume_topic", "/resume_follow_path");
    stop_topic_ = declare_parameter<std::string>("stop_topic", "/stop_follow_path");

    const double tick_hz = declare_parameter<double>("tick_hz", 10.0);
    tick_period_ = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / std::max(1.0, tick_hz)));

    // -------------------- Subscribers: ref paths --------------------
    auto ref_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    ref_viz_sub_ = create_subscription<nav_msgs::msg::Path>(
      ref_viz_topic_, ref_qos,
      std::bind(&DetourManagerNode::on_ref_viz, this, std::placeholders::_1));

    ref_lib_sub_ = create_subscription<nav_msgs::msg::Path>(
      ref_lib_topic_, ref_qos,
      std::bind(&DetourManagerNode::on_ref_lib, this, std::placeholders::_1));

    // -------------------- Subscriber: costmap --------------------
    costmap_sub_ = create_subscription<nav2_msgs::msg::Costmap>(
      costmap_topic_, rclcpp::QoS(10),
      std::bind(&DetourManagerNode::on_costmap, this, std::placeholders::_1));

    // -------------------- External control: pause/resume/stop (kept) --------------------
    pause_sub_ = create_subscription<std_msgs::msg::Empty>(
      pause_topic_, rclcpp::QoS(10),
      std::bind(&DetourManagerNode::on_pause, this, std::placeholders::_1));

    resume_sub_ = create_subscription<std_msgs::msg::Empty>(
      resume_topic_, rclcpp::QoS(10),
      std::bind(&DetourManagerNode::on_resume, this, std::placeholders::_1));

    stop_sub_ = create_subscription<std_msgs::msg::Empty>(
      stop_topic_, rclcpp::QoS(10),
      std::bind(&DetourManagerNode::on_stop, this, std::placeholders::_1));

    start_sub_ = create_subscription<std_msgs::msg::Empty>(
      start_topic_, rclcpp::QoS(10),
      std::bind(&DetourManagerNode::on_start, this, std::placeholders::_1));

    // -------------------- Publishers: detour_active + visualization --------------------
    detour_active_pub_ = create_publisher<std_msgs::msg::Bool>(
      detour_active_topic_, rclcpp::QoS(1).transient_local());

    auto path_viz_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    detour_path_pub_ = create_publisher<nav_msgs::msg::Path>(detour_path_viz_topic_, path_viz_qos);
    check_samples_pub_ = create_publisher<nav_msgs::msg::Path>(check_samples_viz_topic_, path_viz_qos);

    // -------------------- Action clients --------------------
    follow_client_ = rclcpp_action::create_client<FollowPath>(this, follow_path_action_);
    compute_client_ = rclcpp_action::create_client<ComputePathToPose>(this, compute_path_action_);

    // -------------------- Timer --------------------
    timer_ = create_wall_timer(tick_period_, std::bind(&DetourManagerNode::on_timer, this));

    publish_detour_active(false, true);
    publish_empty_detour_path();
    publish_empty_check_samples();

    RCLCPP_INFO(get_logger(), "detour_manager started:");
    RCLCPP_INFO(get_logger(), "  ref_viz=%s", ref_viz_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  ref_lib=%s", ref_lib_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  costmap=%s", costmap_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  follow_action=%s compute_action=%s",
                follow_path_action_.c_str(), compute_path_action_.c_str());
    RCLCPP_INFO(get_logger(), "  planner_id=%s detour_controller_id=%s",
                planner_id_.c_str(), detour_controller_id_.c_str());
  }

private:
  enum class State
  {
    kIdle,
    kHold,
    kPlanning,
    kDetouring
  };

  enum class ExternalControlState
  {
    kRunning,
    kPaused,
    kStopped
  };

  // ===================== External control (kept) =====================
  void on_pause(const std_msgs::msg::Empty::SharedPtr)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    external_state_ = ExternalControlState::kPaused;
    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;

    publish_detour_active(false, true);
    cancel_all_follow_goals_locked();
    reset_state_locked();

    RCLCPP_WARN(get_logger(), "Externally PAUSED: detour disabled, control released.");
  }

  void on_resume(const std_msgs::msg::Empty::SharedPtr)
  {
    std::lock_guard<std::mutex> lk(mutex_);

    if (external_state_ == ExternalControlState::kStopped) {
      detour_blocked_count_ = 0;
      detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_detour_block_costmap_stamp_ns_ = 0;
      publish_detour_active(false, true);
      RCLCPP_WARN(get_logger(), "Resume ignored while stopped; waiting for /traj_execute_selected.");
      return;
    }

    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;
    publish_detour_active(false, true);
    cancel_all_follow_goals_locked();
    reset_state_locked();

    external_state_ = ExternalControlState::kRunning;
    blocked_count_ = 0;
    clear_count_ = 0;
    last_trigger_time_ = now() + rclcpp::Duration::from_seconds(resume_release_cooldown_sec_);
    last_hold_retry_time_ = now();
    RCLCPP_WARN(get_logger(), "Externally RESUMED: detour released, detection re-enabled after cooldown.");
  }

  void on_stop(const std_msgs::msg::Empty::SharedPtr)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    external_state_ = ExternalControlState::kStopped;
    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;

    publish_detour_active(false, true);
    cancel_all_follow_goals_locked();
    reset_state_locked();
    clear_ref_paths_locked();

    RCLCPP_WARN(get_logger(), "Externally STOPPED: detour disabled until next /traj_execute_selected.");
  }

  void on_start(const std_msgs::msg::Empty::SharedPtr)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    const bool was_stopped = external_state_ == ExternalControlState::kStopped;
    external_state_ = ExternalControlState::kRunning;

    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;
    publish_detour_active(false, true);
    reset_state_locked();
    blocked_count_ = 0;
    clear_count_ = 0;
    last_trigger_time_ = now() + rclcpp::Duration::from_seconds(trigger_cooldown_sec_);
    last_hold_retry_time_ = now();

    if (was_stopped) {
      RCLCPP_WARN(get_logger(), "Start received: detour detection re-enabled after stop.");
    }
  }

  // ===================== Ref path inputs =====================
  void on_ref_viz(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg || msg->poses.size() < 2) {
      RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000, "viz_ref_path too short, ignoring");
      return;
    }

    std::lock_guard<std::mutex> lk(mutex_);
    if (external_state_ == ExternalControlState::kStopped) {
      return;
    }
    ref_viz_path_ = *msg;
    if (ref_viz_path_.header.frame_id.empty()) {
      ref_viz_path_.header.frame_id = global_frame_;
    }
    ref_viz_update_time_ = now();
  }

  void on_ref_lib(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg || msg->poses.size() < 2) {
      RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000, "library_ref_path too short, ignoring");
      return;
    }

    std::lock_guard<std::mutex> lk(mutex_);
    if (external_state_ == ExternalControlState::kStopped) {
      return;
    }
    ref_lib_path_ = *msg;
    if (ref_lib_path_.header.frame_id.empty()) {
      ref_lib_path_.header.frame_id = global_frame_;
    }
    ref_lib_update_time_ = now();
  }

  bool get_active_ref_path_locked(nav_msgs::msg::Path & out, std::string & src) const
  {
    const bool viz_ok = (ref_viz_path_.poses.size() >= 2);
    const bool lib_ok = (ref_lib_path_.poses.size() >= 2);

    if (!viz_ok && !lib_ok) {
      return false;
    }
    if (viz_ok && !lib_ok) {
      out = ref_viz_path_;
      src = "vizanti";
      return true;
    }
    if (!viz_ok && lib_ok) {
      out = ref_lib_path_;
      src = "library";
      return true;
    }

    if (ref_lib_update_time_ >= ref_viz_update_time_) {
      out = ref_lib_path_;
      src = "library";
    } else {
      out = ref_viz_path_;
      src = "vizanti";
    }
    return true;
  }

  // ===================== Costmap (FIX: immutable snapshot) =====================
  void on_costmap(const nav2_msgs::msg::Costmap::SharedPtr msg)
  {
    if (!msg) {
      return;
    }

    std::lock_guard<std::mutex> lk(mutex_);
    costmap_ptr_ = std::make_shared<nav2_msgs::msg::Costmap>(*msg);

    if (!printed_costmap_info_) {
      printed_costmap_info_ = true;
      RCLCPP_INFO(get_logger(), "Costmap received: %ux%u res=%.3f frame=%s",
                  msg->metadata.size_x, msg->metadata.size_y, msg->metadata.resolution,
                  msg->header.frame_id.c_str());
    }
  }

  std::shared_ptr<const nav2_msgs::msg::Costmap> get_costmap_snapshot() const
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return costmap_ptr_;
  }

  // ===================== Timer main loop =====================
  void on_timer()
  {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (external_state_ != ExternalControlState::kRunning) {
        return;
      }
    }

    if (!follow_client_->action_server_is_ready() || !compute_client_->action_server_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000, "Action servers not ready yet");
      return;
    }

    // Grab immutable costmap snapshot (no data race)
    auto costmap_snapshot = get_costmap_snapshot();
    if (!costmap_snapshot) {
      RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000, "Waiting for costmap: %s", costmap_topic_.c_str());
      return;
    }

    // If detouring -> monitor finish/stall
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (state_ == State::kDetouring) {
        if (monitor_detour_path_blocked_locked(*costmap_snapshot)) {
          return;
        }
        monitor_detour_finish_locked(*costmap_snapshot);
        monitor_detour_stall_locked();
        return;
      }
      if (state_ == State::kPlanning) {
        return;
      }
    }

    nav_msgs::msg::Path ref_path;
    std::string ref_src;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (!get_active_ref_path_locked(ref_path, ref_src)) {
        RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000, "Waiting for ref_path: viz=%s lib=%s",
                             ref_viz_topic_.c_str(), ref_lib_topic_.c_str());
        return;
      }
    }

    bool stop_blocked = false;
    double stop_block_s = 0.0;
    double stop_check_s0 = 0.0;
    double stop_check_s1 = 0.0;
    double stop_base_s_nearest = 0.0;
    size_t stop_ref_nearest_idx = 0;
    nav_msgs::msg::Path stop_samples;

    if (!is_ref_blocked_window(
          ref_path, *costmap_snapshot,
          0.0, emergency_stop_dist_m_, emergency_clearance_radius_,
          stop_blocked, stop_block_s, stop_check_s0, stop_check_s1,
          stop_base_s_nearest, stop_ref_nearest_idx, stop_samples)) {
      return;
    }

    bool blocked = false;
    double blocked_s = 0.0;
    double check_s0 = 0.0;
    double check_s1 = 0.0;
    double base_s_nearest = 0.0;
    size_t ref_nearest_idx = 0;
    nav_msgs::msg::Path check_samples;

    if (!is_ref_blocked_ahead(
          ref_path, *costmap_snapshot,
          blocked, blocked_s, check_s0, check_s1, base_s_nearest, ref_nearest_idx, check_samples)) {
      return;
    }

    // Debug log: keep but lower frequency
    RCLCPP_INFO_THROTTLE(
      get_logger(), throttle_clock(), 2000,
      "REF_DEBUG: ref_idx=%zu base_s=%.2f blocked=%d blocked_s=%.2f check[%.2f..%.2f] src=%s",
      ref_nearest_idx, base_s_nearest, blocked ? 1 : 0, blocked_s, check_s0, check_s1, ref_src.c_str());

    if (stop_blocked) {
      check_samples = stop_samples;
    }
    check_samples.header.stamp = now();
    if (check_samples.header.frame_id.empty()) {
      check_samples.header.frame_id = ref_path.header.frame_id;
    }
    check_samples_pub_->publish(check_samples);

    const auto now_t = now();

    // -------------------- HOLD state logic --------------------
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (state_ == State::kHold) {
        if (!stop_blocked && !blocked) {
          clear_count_++;
          blocked_count_ = 0;

          const bool clear_for_release =
            is_ref_clear_ahead_window(ref_path, *costmap_snapshot,
                                      release_check_ahead_start_m_, release_check_ahead_end_m_);

          if (clear_for_release && clear_count_ >= clear_hold_count_) {
            RCLCPP_WARN(get_logger(),
                        "HOLD->RELEASE: ref clear for %.1fm (count=%d). Release control to path_to_follow_path.",
                        release_check_ahead_end_m_, clear_count_);
            publish_detour_active(false);
            state_ = State::kIdle;
            clear_count_ = 0;
            blocked_count_ = 0;
            last_trigger_time_ = now_t + rclcpp::Duration::from_seconds(post_release_cooldown_sec_);
            publish_empty_detour_path();
            return;
          }
        } else {
          blocked_count_++;
          clear_count_ = 0;

          if (stop_blocked) {
            RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 800,
                                 "EMERGENCY HOLD: stop_zone blocked s=%.2f [%.2f..%.2f]",
                                 stop_block_s, stop_check_s0, stop_check_s1);
            return;
          }

          const double since_retry = (now_t - last_hold_retry_time_).seconds();
          if (since_retry >= hold_retry_interval_sec_) {
            last_hold_retry_time_ = now_t;
            RCLCPP_WARN(get_logger(), "HOLD retry planning... (src=%s)", ref_src.c_str());
            start_detour_plan_locked(ref_path, blocked_s, base_s_nearest, ref_nearest_idx, costmap_snapshot);
            return;
          }
        }
        return;
      }
    }

    // -------------------- IDLE monitoring --------------------
    bool do_trigger = false;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (stop_blocked || blocked) {
        blocked_count_++;
        clear_count_ = 0;
      } else {
        clear_count_++;
        blocked_count_ = 0;
      }

      const double since_last = (now_t - last_trigger_time_).seconds();
      if (blocked_count_ >= trigger_hold_count_ && since_last >= trigger_cooldown_sec_) {
        do_trigger = true;
        last_trigger_time_ = now_t;
        blocked_count_ = 0;
        clear_count_ = 0;
      }
    }

    if (!do_trigger) {
      return;
    }

    // Trigger: take over immediately and plan
    {
      std::lock_guard<std::mutex> lk(mutex_);
      RCLCPP_WARN(get_logger(),
                  "Trigger takeover (src=%s): blocked_s=%.2f check[%.2f..%.2f]",
                  ref_src.c_str(), stop_blocked ? stop_block_s : blocked_s,
                  stop_blocked ? stop_check_s0 : check_s0,
                  stop_blocked ? stop_check_s1 : check_s1);

      takeover_locked();

      if (stop_blocked) {
        RCLCPP_ERROR(get_logger(),
                     "EMERGENCY HOLD: stop_zone blocked s=%.2f [%.2f..%.2f]",
                     stop_block_s, stop_check_s0, stop_check_s1);
        state_ = State::kHold;
        last_hold_retry_time_ = now_t;
        return;
      }

      start_detour_plan_locked(ref_path, blocked_s, base_s_nearest, ref_nearest_idx, costmap_snapshot);
    }
  }

  // ===================== Takeover helpers =====================
  void takeover_locked()
  {
    publish_detour_active(true);
    state_ = State::kHold;
    clear_count_ = 0;
    blocked_count_ = 0;
    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;

    if (takeover_cancel_all_goals_) {
      (void)follow_client_->async_cancel_all_goals();
    }
  }

  // ===================== TF: robot pose =====================
  bool get_robot_pose_in_frame(const std::string & target_frame,
                               geometry_msgs::msg::PoseStamped & out_pose) const
  {
    geometry_msgs::msg::PoseStamped base_pose;
    base_pose.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    base_pose.header.frame_id = robot_base_frame_;
    base_pose.pose.orientation.w = 1.0;

    try {
      out_pose = tf_buffer_.transform(base_pose, target_frame, tf2::durationFromSec(0.2));
      return true;
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000,
                           "TF failed (%s->%s): %s",
                           robot_base_frame_.c_str(), target_frame.c_str(), e.what());
      return false;
    }
  }

  // ===================== arc-length =====================
  static void build_ref_arc_length(const nav_msgs::msg::Path & path, std::vector<double> & cum_s)
  {
    cum_s.clear();
    cum_s.reserve(path.poses.size());
    cum_s.push_back(0.0);

    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto & p0 = path.poses[i - 1].pose.position;
      const auto & p1 = path.poses[i].pose.position;
      cum_s.push_back(cum_s.back() + std::hypot(p1.x - p0.x, p1.y - p0.y));
    }
  }

  static size_t find_nearest_ref_index(const nav_msgs::msg::Path & path,
                                       const geometry_msgs::msg::PoseStamped & robot_in_ref)
  {
    size_t best = 0;
    double best_d2 = std::numeric_limits<double>::max();

    for (size_t i = 0; i < path.poses.size(); ++i) {
      const auto & p = path.poses[i].pose.position;
      const double dx = p.x - robot_in_ref.pose.position.x;
      const double dy = p.y - robot_in_ref.pose.position.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }
    return best;
  }

  static double find_nearest_ref_s(const nav_msgs::msg::Path & path,
                                   const std::vector<double> & cum_s,
                                   const geometry_msgs::msg::PoseStamped & robot_in_ref,
                                   size_t & out_index)
  {
    out_index = 0;
    if (path.poses.size() < 2 || cum_s.size() != path.poses.size()) {
      return 0.0;
    }

    const auto & r = robot_in_ref.pose.position;
    double best_s = 0.0;
    double best_d2 = std::numeric_limits<double>::max();

    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      const double vx = b.x - a.x;
      const double vy = b.y - a.y;
      const double len2 = vx * vx + vy * vy;
      if (len2 <= 1e-9) {
        continue;
      }

      const double wx = r.x - a.x;
      const double wy = r.y - a.y;
      const double t = std::clamp((wx * vx + wy * vy) / len2, 0.0, 1.0);
      const double px = a.x + t * vx;
      const double py = a.y + t * vy;
      const double dx = px - r.x;
      const double dy = py - r.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_s = cum_s[i - 1] + t * (cum_s[i] - cum_s[i - 1]);
      }
    }

    auto it = std::lower_bound(cum_s.begin(), cum_s.end(), best_s);
    out_index = static_cast<size_t>(std::distance(cum_s.begin(), it));
    if (out_index >= path.poses.size()) {
      out_index = path.poses.size() - 1;
    }
    return best_s;
  }

  geometry_msgs::msg::PoseStamped interpolate_ref_pose(const nav_msgs::msg::Path & path,
                                                      const std::vector<double> & cum_s,
                                                      double target_s) const
  {
    geometry_msgs::msg::PoseStamped out;
    out.header.frame_id = path.header.frame_id;
    out.header.stamp = now();

    if (target_s <= 0.0) {
      out = path.poses.front();
      return out;
    }
    if (target_s >= cum_s.back()) {
      out = path.poses.back();
      return out;
    }

    auto it = std::lower_bound(cum_s.begin(), cum_s.end(), target_s);
    const size_t i1 = static_cast<size_t>(std::distance(cum_s.begin(), it));
    const size_t i0 = (i1 == 0) ? 0 : (i1 - 1);

    const double s0 = cum_s[i0];
    const double s1 = cum_s[i1];
    const double ratio = (s1 > s0) ? (target_s - s0) / (s1 - s0) : 0.0;

    const auto & p0 = path.poses[i0].pose.position;
    const auto & p1 = path.poses[i1].pose.position;

    out.pose.position.x = p0.x + ratio * (p1.x - p0.x);
    out.pose.position.y = p0.y + ratio * (p1.y - p0.y);
    out.pose.position.z = 0.0;

    const double yaw = std::atan2(p1.y - p0.y, p1.x - p0.x);
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    out.pose.orientation = tf2::toMsg(q);

    return out;
  }

  // ===================== costmap blocking (use snapshot) =====================
  bool cell_is_blocking(const nav2_msgs::msg::Costmap & costmap,
                        int cx, int cy,
                        const geometry_msgs::msg::PoseStamped & robot_in_costmap) const
  {
    const auto & info = costmap.metadata;
    if (cx < 0 || cy < 0 || cx >= static_cast<int>(info.size_x) || cy >= static_cast<int>(info.size_y)) {
      return false;
    }

    const int idx = cy * static_cast<int>(info.size_x) + cx;
    const unsigned char cost = static_cast<unsigned char>(costmap.data[idx]);

    if (cost == 255) {  // unknown
      return false;
    }
    if (static_cast<int>(cost) < trigger_cost_threshold_) {
      return false;
    }

    // ignore "self obstacle" near robot (optionally rear sector only)
    if (ignore_cost_within_robot_radius_ > 1e-6) {
      const double wx = info.origin.position.x + (static_cast<double>(cx) + 0.5) * info.resolution;
      const double wy = info.origin.position.y + (static_cast<double>(cy) + 0.5) * info.resolution;

      const double dx = wx - robot_in_costmap.pose.position.x;
      const double dy = wy - robot_in_costmap.pose.position.y;
      const double d = std::hypot(dx, dy);

      if (d <= ignore_cost_within_robot_radius_) {
        if (!ignore_only_rear_sector_) {
          return false;
        }

        tf2::Quaternion q;
        tf2::fromMsg(robot_in_costmap.pose.orientation, q);
        double roll = 0.0, pitch = 0.0, yaw = 0.0;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

        const double angle = wrap_to_pi(std::atan2(dy, dx) - yaw);
        const double rear_half = (ignore_rear_sector_deg_ * M_PI / 180.0) / 2.0;
        if (std::fabs(angle) > (M_PI - rear_half)) {
          return false;
        }
      }
    }

    return true;
  }

  bool point_is_blocking_in_costmap(const nav2_msgs::msg::Costmap & costmap,
                                    const geometry_msgs::msg::PointStamped & pt_in_costmap,
                                    const geometry_msgs::msg::PoseStamped & robot_in_costmap,
                                    double radius_m) const
  {
    const auto & info = costmap.metadata;
    if (info.size_x == 0 || info.size_y == 0) {
      return false;
    }

    const double wx = pt_in_costmap.point.x;
    const double wy = pt_in_costmap.point.y;

    const double origin_x = info.origin.position.x;
    const double origin_y = info.origin.position.y;

    const int mx = static_cast<int>(std::floor((wx - origin_x) / info.resolution));
    const int my = static_cast<int>(std::floor((wy - origin_y) / info.resolution));
    const int radius_cells = static_cast<int>(std::ceil(radius_m / info.resolution));

    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        if (cell_is_blocking(costmap, mx + dx, my + dy, robot_in_costmap)) {
          return true;
        }
      }
    }
    return false;
  }

  bool pose_is_safe_goal_in_costmap(const nav2_msgs::msg::Costmap & costmap,
                                    const geometry_msgs::msg::PoseStamped & pose_in_costmap,
                                    int cost_threshold,
                                    double radius_m) const
  {
    const auto & info = costmap.metadata;
    if (info.size_x == 0 || info.size_y == 0) {
      return false;
    }

    const double wx = pose_in_costmap.pose.position.x;
    const double wy = pose_in_costmap.pose.position.y;

    const double origin_x = info.origin.position.x;
    const double origin_y = info.origin.position.y;

    const int mx = static_cast<int>(std::floor((wx - origin_x) / info.resolution));
    const int my = static_cast<int>(std::floor((wy - origin_y) / info.resolution));
    const int radius_cells = static_cast<int>(std::ceil(radius_m / info.resolution));

    if (mx < 0 || my < 0 || mx >= static_cast<int>(info.size_x) || my >= static_cast<int>(info.size_y)) {
      return false;
    }

    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        const int cx = mx + dx;
        const int cy = my + dy;
        if (cx < 0 || cy < 0 || cx >= static_cast<int>(info.size_x) || cy >= static_cast<int>(info.size_y)) {
          continue;
        }

        const int idx = cy * static_cast<int>(info.size_x) + cx;
        const unsigned char cost = static_cast<unsigned char>(costmap.data[idx]);
        if (cost == 255) {
          continue;
        }
        if (static_cast<int>(cost) >= cost_threshold) {
          return false;
        }
      }
    }
    return true;
  }

  // ===================== Check ref blocked ahead (use snapshot) =====================
  bool is_ref_blocked_window(const nav_msgs::msg::Path & ref_path,
                             const nav2_msgs::msg::Costmap & costmap,
                             double start_m,
                             double end_m,
                             double clearance_radius,
                             bool & out_blocked,
                             double & out_block_s,
                             double & out_check_s0,
                             double & out_check_s1,
                             double & out_base_s_nearest,
                             size_t & out_ref_nearest_idx,
                             nav_msgs::msg::Path & out_samples)
  {
    out_blocked = false;
    out_block_s = 0.0;
    out_check_s0 = 0.0;
    out_check_s1 = 0.0;
    out_base_s_nearest = 0.0;
    out_ref_nearest_idx = 0;

    out_samples.poses.clear();
    out_samples.header.frame_id = ref_path.header.frame_id;

    geometry_msgs::msg::PoseStamped robot_in_ref;
    if (!get_robot_pose_in_frame(ref_path.header.frame_id, robot_in_ref)) {
      return false;
    }

    geometry_msgs::msg::PoseStamped robot_in_costmap;
    if (!get_robot_pose_in_frame(costmap.header.frame_id, robot_in_costmap)) {
      return false;
    }

    std::vector<double> cum_s;
    build_ref_arc_length(ref_path, cum_s);
    if (cum_s.size() != ref_path.poses.size()) {
      return false;
    }

    size_t nearest = 0;
    const double base_s = find_nearest_ref_s(ref_path, cum_s, robot_in_ref, nearest);
    out_base_s_nearest = base_s;
    out_ref_nearest_idx = nearest;

    const double path_end_s = cum_s.back();
    if (path_end_s - base_s <= std::max(min_remaining_path_for_detour_m_, sample_step_)) {
      out_check_s0 = path_end_s;
      out_check_s1 = path_end_s;
      out_blocked = false;
      return true;
    }

    const double safe_start_m = std::max(0.0, start_m);
    const double safe_end_m = std::max(safe_start_m + 0.05, end_m);
    const double start_s = base_s + safe_start_m;
    const double end_s = std::min(path_end_s, base_s + safe_end_m);

    out_check_s0 = start_s;
    out_check_s1 = end_s;

    const std::string costmap_frame = costmap.header.frame_id;

    // Always query latest TF to avoid "future extrapolation"
    const rclcpp::Time t0(0, 0, get_clock()->get_clock_type());

    for (double s = start_s; s <= end_s; s += sample_step_) {
      const auto pose_ref = interpolate_ref_pose(ref_path, cum_s, s);
      out_samples.poses.push_back(pose_ref);

      geometry_msgs::msg::PointStamped p_ref;
      p_ref.header.frame_id = pose_ref.header.frame_id;
      p_ref.header.stamp = t0;
      p_ref.point = pose_ref.pose.position;

      if (!tf_buffer_.canTransform(costmap_frame, p_ref.header.frame_id, t0, tf2::durationFromSec(0.05))) {
        RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000,
                             "TF not ready (%s->%s) for Time(0) when checking ref samples",
                             p_ref.header.frame_id.c_str(), costmap_frame.c_str());
        return false;
      }

      geometry_msgs::msg::PointStamped p_cost;
      try {
        p_cost = tf_buffer_.transform(p_ref, costmap_frame, tf2::durationFromSec(0.2));
      } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), throttle_clock(), 2000,
                             "TF point failed (%s->%s): %s",
                             p_ref.header.frame_id.c_str(), costmap_frame.c_str(), e.what());
        return false;
      }

      if (point_is_blocking_in_costmap(costmap, p_cost, robot_in_costmap, clearance_radius)) {
        out_blocked = true;
        out_block_s = s;
        return true;
      }
    }

    out_blocked = false;
    return true;
  }

  bool is_ref_blocked_ahead(const nav_msgs::msg::Path & ref_path,
                            const nav2_msgs::msg::Costmap & costmap,
                            bool & out_blocked,
                            double & out_block_s,
                            double & out_check_s0,
                            double & out_check_s1,
                            double & out_base_s_nearest,
                            size_t & out_ref_nearest_idx,
                            nav_msgs::msg::Path & out_samples)
  {
    return is_ref_blocked_window(
      ref_path, costmap, check_ahead_start_, check_ahead_end_, clearance_radius_,
      out_blocked, out_block_s, out_check_s0, out_check_s1,
      out_base_s_nearest, out_ref_nearest_idx, out_samples);
  }

  // release window clearance check (use snapshot)
  bool is_ref_clear_ahead_window(const nav_msgs::msg::Path & ref_path,
                                 const nav2_msgs::msg::Costmap & costmap,
                                 double start_m,
                                 double end_m) const
  {
    geometry_msgs::msg::PoseStamped robot_in_ref;
    if (!get_robot_pose_in_frame(ref_path.header.frame_id, robot_in_ref)) {
      return false;
    }

    geometry_msgs::msg::PoseStamped robot_in_costmap;
    if (!get_robot_pose_in_frame(costmap.header.frame_id, robot_in_costmap)) {
      return false;
    }

    std::vector<double> cum_s;
    build_ref_arc_length(ref_path, cum_s);
    if (cum_s.size() != ref_path.poses.size()) {
      return false;
    }

    size_t nearest = 0;
    const double base_s = find_nearest_ref_s(ref_path, cum_s, robot_in_ref, nearest);

    const double start_s = base_s + std::max(0.0, start_m);
    const double end_s = std::min(cum_s.back(), base_s + std::max(start_m, end_m));

    const std::string costmap_frame = costmap.header.frame_id;
    const rclcpp::Time t0(0, 0, get_clock()->get_clock_type());

    for (double s = start_s; s <= end_s; s += sample_step_) {
      const auto pose_ref = interpolate_ref_pose(ref_path, cum_s, s);

      geometry_msgs::msg::PointStamped p_ref;
      p_ref.header.frame_id = pose_ref.header.frame_id;
      p_ref.header.stamp = t0;
      p_ref.point = pose_ref.pose.position;

      if (!tf_buffer_.canTransform(costmap_frame, p_ref.header.frame_id, t0, tf2::durationFromSec(0.05))) {
        return false;
      }

      geometry_msgs::msg::PointStamped p_cost;
      try {
        p_cost = tf_buffer_.transform(p_ref, costmap_frame, tf2::durationFromSec(0.2));
      } catch (const std::exception &) {
        return false;
      }

      if (point_is_blocking_in_costmap(costmap, p_cost, robot_in_costmap, clearance_radius_)) {
        return false;
      }
    }

    return true;
  }

  // ===================== Start planning (keep behavior; store costmap snapshot) =====================
  void start_detour_plan_locked(const nav_msgs::msg::Path & ref_path,
                                double blocked_s,
                                double base_s_nearest,
                                size_t ref_nearest_idx,
                                const std::shared_ptr<const nav2_msgs::msg::Costmap> & costmap_snapshot)
  {
    state_ = State::kPlanning;
    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;

    if (!costmap_snapshot) {
      state_ = State::kHold;
      return;
    }
    active_costmap_for_detour_ = costmap_snapshot;

    geometry_msgs::msg::PoseStamped robot_in_ref;
    if (!get_robot_pose_in_frame(ref_path.header.frame_id, robot_in_ref)) {
      state_ = State::kHold;
      return;
    }

    std::vector<double> cum_s;
    build_ref_arc_length(ref_path, cum_s);
    if (cum_s.size() != ref_path.poses.size()) {
      state_ = State::kHold;
      return;
    }

    size_t nearest = 0;
    const double base_s = find_nearest_ref_s(ref_path, cum_s, robot_in_ref, nearest);

    const double need_after_block = std::max(0.0, blocked_s - base_s_nearest) + rejoin_after_block_margin_m_;
    const double start_dist = std::max(rejoin_ahead_dist_, need_after_block);

    plan_candidates_.clear();
    const double max_dist = std::max(start_dist, rejoin_ahead_dist_max_);
    const double step = std::max(0.5, rejoin_search_step_);
    for (double d = start_dist; d <= max_dist + 1e-6; d += step) {
      plan_candidates_.push_back(d);
    }
    plan_candidate_index_ = 0;

    active_ref_for_detour_ = ref_path;
    active_ref_cum_s_ = cum_s;
    active_ref_nearest_index_ = nearest;
    active_ref_base_s_ = base_s;

    RCLCPP_WARN(get_logger(),
                "Plan detour: candidates=%zu (start=%.1f..max=%.1f step=%.1f) blocked_ahead=%.2f margin=%.2f",
                plan_candidates_.size(), start_dist, max_dist, step,
                std::max(0.0, blocked_s - base_s_nearest), rejoin_after_block_margin_m_);

    send_compute_for_candidate_locked();
  }

  void send_compute_for_candidate_locked()
  {
    if (plan_candidate_index_ >= plan_candidates_.size()) {
      state_ = State::kHold;
      last_hold_retry_time_ = now() + rclcpp::Duration::from_seconds(failure_backoff_sec_);
      RCLCPP_ERROR(get_logger(), "All detour candidates failed -> HOLD backoff %.2f sec (keep control)",
                   failure_backoff_sec_);
      return;
    }

    if (!active_costmap_for_detour_) {
      state_ = State::kHold;
      return;
    }
    const auto & costmap = *active_costmap_for_detour_;

    const double d = plan_candidates_[plan_candidate_index_];

    geometry_msgs::msg::PoseStamped robot_in_costmap;
    if (!get_robot_pose_in_frame(costmap.header.frame_id, robot_in_costmap)) {
      state_ = State::kHold;
      return;
    }

    const double base_s = active_ref_base_s_;
    const double cand_s = std::min(active_ref_cum_s_.back(), base_s + d);

    auto cand_pose_ref = interpolate_ref_pose(active_ref_for_detour_, active_ref_cum_s_, cand_s);

    const rclcpp::Time t0(0, 0, get_clock()->get_clock_type());
    cand_pose_ref.header.stamp = t0;

    if (!tf_buffer_.canTransform(costmap.header.frame_id, cand_pose_ref.header.frame_id, t0, tf2::durationFromSec(0.05))) {
      plan_candidate_index_++;
      send_compute_for_candidate_locked();
      return;
    }

    geometry_msgs::msg::PoseStamped cand_pose_costmap;
    try {
      cand_pose_costmap = tf_buffer_.transform(cand_pose_ref, costmap.header.frame_id, tf2::durationFromSec(0.2));
    } catch (const std::exception &) {
      plan_candidate_index_++;
      send_compute_for_candidate_locked();
      return;
    }

    const bool safe = pose_is_safe_goal_in_costmap(
      costmap, cand_pose_costmap, rejoin_goal_cost_threshold_, rejoin_goal_clearance_radius_);

    if (!safe) {
      plan_candidate_index_++;
      send_compute_for_candidate_locked();
      return;
    }

    // Record rejoin pose
    rejoin_pose_ = cand_pose_ref;

    ComputePathToPose::Goal goal;
    goal.goal = rejoin_pose_;
    goal.planner_id = planner_id_;

    geometry_msgs::msg::PoseStamped start_in_global;
    if (get_robot_pose_in_frame(active_ref_for_detour_.header.frame_id, start_in_global)) {
      goal.start = start_in_global;
      goal.use_start = true;
    } else {
      goal.use_start = false;
    }

    const double ahead_s = std::max(0.0, cand_s - base_s);
    const auto & gp = goal.goal.pose.position;

    RCLCPP_WARN(get_logger(),
                "PLAN_GOAL: cand[%zu/%zu] d=%.2f ahead_s=%.2f base_s=%.2f cand_s=%.2f ref_idx=%zu "
                "goal_xy=(%.3f,%.3f) frame=%s planner_id=%s use_start=%d",
                plan_candidate_index_ + 1, plan_candidates_.size(),
                d, ahead_s, base_s, cand_s, active_ref_nearest_index_,
                gp.x, gp.y, goal.goal.header.frame_id.c_str(),
                goal.planner_id.c_str(), goal.use_start ? 1 : 0);

    auto opts = rclcpp_action::Client<ComputePathToPose>::SendGoalOptions();
    opts.result_callback = std::bind(&DetourManagerNode::on_plan_result, this, std::placeholders::_1);
    compute_client_->async_send_goal(goal, opts);

    const auto base_pose = interpolate_ref_pose(active_ref_for_detour_, active_ref_cum_s_, base_s);
    const double dx = base_pose.pose.position.x - gp.x;
    const double dy = base_pose.pose.position.y - gp.y;
    const double euclid = std::hypot(dx, dy);

    RCLCPP_WARN(get_logger(), "ComputePathToPose try candidate[%zu/%zu]: ahead=%.2f euclid≈%.2f use_start=%d",
                plan_candidate_index_ + 1, plan_candidates_.size(), d, euclid, goal.use_start ? 1 : 0);
  }

  // ===================== Plan result =====================
  void on_plan_result(const GoalHandleCompute::WrappedResult & result)
  {
    nav_msgs::msg::Path detour_path;

    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (state_ != State::kPlanning) {
        return;
      }

      if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result) {
        RCLCPP_ERROR(get_logger(), "ComputePathToPose %s on candidate[%zu/%zu] -> try next",
                     result_code_to_string(result.code).c_str(),
                     plan_candidate_index_ + 1, plan_candidates_.size());
        plan_candidate_index_++;
        send_compute_for_candidate_locked();
        return;
      }

      detour_path = result.result->path;
      if (detour_path.poses.size() < 2) {
        RCLCPP_ERROR(get_logger(), "ComputePathToPose returned empty path -> try next");
        plan_candidate_index_++;
        send_compute_for_candidate_locked();
        return;
      }
      if (detour_path.header.frame_id.empty()) {
        detour_path.header.frame_id = global_frame_;
      }

      const double plan_t = result.result->planning_time.sec +
                            1e-9 * static_cast<double>(result.result->planning_time.nanosec);
      RCLCPP_WARN(get_logger(), "PLAN_RESULT: %s planning_time=%.3fs path_poses=%zu goal_xy=(%.3f,%.3f)",
                  result_code_to_string(result.code).c_str(),
                  plan_t, detour_path.poses.size(),
                  rejoin_pose_.pose.position.x, rejoin_pose_.pose.position.y);

      // Reject crazy detours (too long)
      const double len = path_length_xy(detour_path);
      const auto & s0 = detour_path.poses.front().pose.position;
      const auto & s1 = detour_path.poses.back().pose.position;
      const double euclid = std::hypot(s1.x - s0.x, s1.y - s0.y);
      const double ratio = (euclid > 1e-3) ? (len / euclid) : 999.0;

      if (len < min_detour_path_length_m_) {
        RCLCPP_ERROR(get_logger(),
                     "Detour path rejected (len=%.2f < min=%.2f) -> try next",
                     len, min_detour_path_length_m_);
        plan_candidate_index_++;
        send_compute_for_candidate_locked();
        return;
      }

      if (ratio > max_path_length_ratio_) {
        RCLCPP_ERROR(get_logger(),
                     "Detour path rejected (len=%.2f euclid=%.2f ratio=%.2f > %.2f) -> try next",
                     len, euclid, ratio, max_path_length_ratio_);
        plan_candidate_index_++;
        send_compute_for_candidate_locked();
        return;
      }

      // Stitch reference tail only after transforming it into the detour path frame.
      if (append_ref_tail_) {
        const double target_s = std::min(active_ref_cum_s_.back(),
                                         active_ref_base_s_ + plan_candidates_[plan_candidate_index_]);
        const size_t idx = static_cast<size_t>(
          std::lower_bound(active_ref_cum_s_.begin(), active_ref_cum_s_.end(), target_s) -
          active_ref_cum_s_.begin());

        if (idx + 1 < active_ref_for_detour_.poses.size()) {
          const std::string target_frame = detour_path.header.frame_id;
          const rclcpp::Time t0(0, 0, get_clock()->get_clock_type());
          for (size_t i = idx + 1; i < active_ref_for_detour_.poses.size(); ++i) {
            auto tail_pose = active_ref_for_detour_.poses[i];
            if (tail_pose.header.frame_id.empty()) {
              tail_pose.header.frame_id = active_ref_for_detour_.header.frame_id;
            }
            tail_pose.header.stamp = t0;
            try {
              detour_path.poses.push_back(
                tf_buffer_.transform(tail_pose, target_frame, tf2::durationFromSec(0.1)));
            } catch (const std::exception & e) {
              RCLCPP_WARN_THROTTLE(
                get_logger(), throttle_clock(), 2000,
                "Skip ref tail append: TF failed (%s->%s): %s",
                tail_pose.header.frame_id.c_str(), target_frame.c_str(), e.what());
              break;
            }
          }
        }
      }
      detour_blocked_count_ = 0;
      detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_detour_block_costmap_stamp_ns_ = 0;
    }

    send_detour_follow_path(detour_path);
  }

  // ===================== Send detour FollowPath =====================
  void send_detour_follow_path(const nav_msgs::msg::Path & path_in)
  {
    nav_msgs::msg::Path path = path_in;

    path.header.stamp = now();
    if (path.header.frame_id.empty()) {
      path.header.frame_id = global_frame_;
    }

    recompute_yaw_orientation_inplace(path);

    detour_path_pub_->publish(path);

    FollowPath::Goal goal;
    goal.path = path;
    goal.controller_id = detour_controller_id_;
    goal.goal_checker_id = detour_goal_checker_id_;

    auto opts = rclcpp_action::Client<FollowPath>::SendGoalOptions();

    opts.goal_response_callback =
      [this](GoalHandleFollowPath::SharedPtr gh) {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!gh) {
          RCLCPP_ERROR(get_logger(), "Detour FollowPath goal rejected -> HOLD (keep control)");
          state_ = State::kHold;
          last_hold_retry_time_ = now() + rclcpp::Duration::from_seconds(failure_backoff_sec_);
          return;
        }
        detour_goal_handle_ = gh;
        detour_last_dist_to_goal_ = std::numeric_limits<double>::infinity();
        detour_last_progress_time_ = now();
        RCLCPP_INFO(get_logger(), "Detour FollowPath goal accepted");
      };

    opts.feedback_callback =
      [this](GoalHandleFollowPath::SharedPtr,
             const std::shared_ptr<const FollowPath::Feedback> fb) {
        if (!fb) {
          return;
        }
        std::lock_guard<std::mutex> lk(mutex_);

        const double dist = fb->distance_to_goal;
        const double speed = fb->speed;

        const bool dist_improved = (detour_last_dist_to_goal_ - dist) > detour_progress_epsilon_m_;
        const bool moving = speed > detour_stall_speed_threshold_;

        if (dist_improved || moving) {
          detour_last_progress_time_ = now();
          detour_last_dist_to_goal_ = dist;
        }
      };

    opts.result_callback = std::bind(&DetourManagerNode::on_follow_result, this, std::placeholders::_1);

    {
      std::lock_guard<std::mutex> lk(mutex_);
      state_ = State::kDetouring;
      current_detour_path_ = path;
      detour_blocked_count_ = 0;
      detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_detour_block_costmap_stamp_ns_ = 0;
      detour_start_time_ = now();
      publish_detour_active(true);
    }

    follow_client_->async_send_goal(goal, opts);

    RCLCPP_WARN(get_logger(), "Detour started: controller_id=%s poses=%zu",
                detour_controller_id_.c_str(), path.poses.size());
  }

  // ===================== Detour FollowPath result =====================
  void on_follow_result(const GoalHandleFollowPath::WrappedResult & result)
  {
    std::lock_guard<std::mutex> lk(mutex_);

    if (state_ != State::kDetouring) {
      return;
    }

    RCLCPP_WARN(get_logger(), "Detour FollowPath finished: %s", result_code_to_string(result.code).c_str());

    detour_goal_handle_.reset();
    publish_empty_detour_path();
    current_detour_path_ = nav_msgs::msg::Path();

    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      last_hold_retry_time_ = now() + rclcpp::Duration::from_seconds(failure_backoff_sec_);
      RCLCPP_ERROR(get_logger(), "Detour failed -> HOLD and retry later (keep control)");
    } else {
      last_hold_retry_time_ = now();
      RCLCPP_INFO(get_logger(), "Detour succeeded -> HOLD and wait for safe release");
    }

    state_ = State::kHold;
    blocked_count_ = 0;
    clear_count_ = 0;
    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;
    current_detour_path_ = nav_msgs::msg::Path();
  }

  bool monitor_detour_path_blocked_locked(const nav2_msgs::msg::Costmap & costmap_snapshot)
  {
    if (current_detour_path_.poses.size() < 2) {
      return false;
    }

    const auto now_t = now();
    if (
      detour_start_time_.nanoseconds() > 0 &&
      (now_t - detour_start_time_).seconds() < detour_block_grace_sec_)
    {
      detour_blocked_count_ = 0;
      detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_detour_block_costmap_stamp_ns_ = 0;
      return false;
    }

    bool blocked = false;
    double blocked_s = 0.0;
    double check_s0 = 0.0;
    double check_s1 = 0.0;
    double base_s = 0.0;
    size_t nearest_idx = 0;
    nav_msgs::msg::Path check_samples;

    if (!is_ref_blocked_window(
          current_detour_path_, costmap_snapshot,
          detour_check_ahead_start_m_, detour_check_ahead_end_m_, detour_check_clearance_radius_,
          blocked, blocked_s, check_s0, check_s1,
          base_s, nearest_idx, check_samples)) {
      return false;
    }

    check_samples.header.stamp = now();
    if (check_samples.header.frame_id.empty()) {
      check_samples.header.frame_id = current_detour_path_.header.frame_id;
    }
    check_samples_pub_->publish(check_samples);

    if (!blocked) {
      detour_blocked_count_ = 0;
      detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_detour_block_costmap_stamp_ns_ = 0;
      return false;
    }

    const int64_t costmap_stamp_ns = stamp_to_ns(costmap_snapshot.header.stamp);
    if (costmap_stamp_ns > 0 && costmap_stamp_ns == last_detour_block_costmap_stamp_ns_) {
      return false;
    }
    last_detour_block_costmap_stamp_ns_ = costmap_stamp_ns;

    if (detour_block_first_time_.nanoseconds() == 0) {
      detour_block_first_time_ = now_t;
    }
    detour_blocked_count_++;
    const double blocked_duration = (now_t - detour_block_first_time_).seconds();
    RCLCPP_WARN_THROTTLE(
      get_logger(), throttle_clock(), 800,
      "Detour path blocked ahead: count=%d/%d duration=%.2f/%.2fs blocked_s=%.2f check[%.2f..%.2f], "
      "keep detouring until threshold",
      detour_blocked_count_, detour_block_hold_count_,
      blocked_duration, detour_block_min_duration_sec_, blocked_s, check_s0, check_s1);

    if (
      detour_blocked_count_ < detour_block_hold_count_ ||
      blocked_duration < detour_block_min_duration_sec_)
    {
      return false;
    }

    RCLCPP_ERROR(
      get_logger(),
      "Detour path blocked confirmed: count=%d/%d. Cancel current detour and switch to HOLD.",
      detour_blocked_count_, detour_block_hold_count_);

    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;
    cancel_detour_goal_locked();
    publish_empty_detour_path();
    current_detour_path_ = nav_msgs::msg::Path();

    blocked_count_ = 0;
    clear_count_ = 0;
    active_costmap_for_detour_ =
      std::make_shared<nav2_msgs::msg::Costmap>(costmap_snapshot);
    plan_candidate_index_++;
    if (plan_candidate_index_ < plan_candidates_.size()) {
      state_ = State::kPlanning;
      RCLCPP_WARN(
        get_logger(),
        "Detour path blocked confirmed -> cancel current detour and try next rejoin candidate[%zu/%zu].",
        plan_candidate_index_ + 1, plan_candidates_.size());
      send_compute_for_candidate_locked();
    } else {
      state_ = State::kHold;
      last_hold_retry_time_ = now();
      RCLCPP_ERROR(
        get_logger(),
        "Detour path blocked confirmed, but no more rejoin candidates. Switch to HOLD.");
    }
    return true;
  }

  // ===================== Finish condition: near rejoin + ref clear =====================
  void monitor_detour_finish_locked(const nav2_msgs::msg::Costmap & costmap_snapshot)
  {
    if (active_ref_for_detour_.poses.size() < 2) {
      return;
    }

    geometry_msgs::msg::PoseStamped robot_in_ref;
    if (!get_robot_pose_in_frame(active_ref_for_detour_.header.frame_id, robot_in_ref)) {
      return;
    }

    const double dx = robot_in_ref.pose.position.x - rejoin_pose_.pose.position.x;
    const double dy = robot_in_ref.pose.position.y - rejoin_pose_.pose.position.y;
    const double dist = std::hypot(dx, dy);

    const bool clear_for_release =
      is_ref_clear_ahead_window(active_ref_for_detour_, costmap_snapshot,
                                release_check_ahead_start_m_, release_check_ahead_end_m_);

    if (clear_for_release) {
      clear_count_++;
    } else {
      clear_count_ = 0;
    }

    if (dist < rejoin_xy_tolerance_ && clear_count_ >= clear_hold_count_) {
      RCLCPP_WARN(get_logger(),
                  "Detour finished by rejoin: dist=%.2f clear_count=%d -> RELEASE control to path_to_follow_path",
                  dist, clear_count_);

      cancel_detour_goal_locked();
      publish_empty_detour_path();
      current_detour_path_ = nav_msgs::msg::Path();
      detour_blocked_count_ = 0;
      detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
      last_detour_block_costmap_stamp_ns_ = 0;

      publish_detour_active(false);
      state_ = State::kIdle;

      blocked_count_ = 0;
      clear_count_ = 0;
      last_trigger_time_ = now() + rclcpp::Duration::from_seconds(post_release_cooldown_sec_);
    }
  }

  // ===================== Stall protection =====================
  void monitor_detour_stall_locked()
  {
    if (state_ != State::kDetouring) {
      return;
    }

    const double stalled = (now() - detour_last_progress_time_).seconds();
    if (stalled < detour_stall_timeout_sec_) {
      return;
    }

    RCLCPP_ERROR(get_logger(), "Detour stalled for %.2f sec -> cancel detour, HOLD and retry later (keep control)",
                 stalled);

    cancel_detour_goal_locked();
    publish_empty_detour_path();
    current_detour_path_ = nav_msgs::msg::Path();

    state_ = State::kHold;
    blocked_count_ = 0;
    clear_count_ = 0;
    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;

    last_hold_retry_time_ = now() + rclcpp::Duration::from_seconds(failure_backoff_sec_);
  }

  // ===================== Cancel / reset =====================
  void cancel_detour_goal_locked()
  {
    if (detour_goal_handle_) {
      (void)follow_client_->async_cancel_goal(detour_goal_handle_);
      detour_goal_handle_.reset();
    } else {
      (void)follow_client_->async_cancel_all_goals();
    }
  }

  void cancel_all_follow_goals_locked()
  {
    (void)follow_client_->async_cancel_all_goals();
    detour_goal_handle_.reset();
  }

  void reset_state_locked()
  {
    state_ = State::kIdle;
    blocked_count_ = 0;
    clear_count_ = 0;
    detour_blocked_count_ = 0;
    detour_block_first_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    last_detour_block_costmap_stamp_ns_ = 0;
    detour_goal_handle_.reset();
    current_detour_path_ = nav_msgs::msg::Path();
    publish_empty_detour_path();
    publish_empty_check_samples();

    plan_candidates_.clear();
    plan_candidate_index_ = 0;

    active_ref_for_detour_ = nav_msgs::msg::Path();
    active_ref_cum_s_.clear();
    active_ref_nearest_index_ = 0;
    active_ref_base_s_ = 0.0;

    active_costmap_for_detour_.reset();
  }

  void clear_ref_paths_locked()
  {
    ref_viz_path_ = nav_msgs::msg::Path();
    ref_lib_path_ = nav_msgs::msg::Path();
    ref_viz_update_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    ref_lib_update_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  }

  // ===================== Publish detour_active =====================
  void publish_detour_active(bool active, bool force = false)
  {
    if (!force && active == detour_active_last_) {
      return;
    }
    detour_active_last_ = active;

    std_msgs::msg::Bool msg;
    msg.data = active;
    detour_active_pub_->publish(msg);
  }

  void publish_empty_detour_path()
  {
    nav_msgs::msg::Path p;
    p.header.stamp = now();
    p.header.frame_id = global_frame_;
    detour_path_pub_->publish(p);
  }

  void publish_empty_check_samples()
  {
    nav_msgs::msg::Path p;
    p.header.stamp = now();
    p.header.frame_id = global_frame_;
    check_samples_pub_->publish(p);
  }

private:
  mutable std::mutex mutex_;

  // Topics
  std::string ref_viz_topic_;
  std::string ref_lib_topic_;
  std::string costmap_topic_;
  std::string follow_path_action_;
  std::string compute_path_action_;
  std::string detour_active_topic_;
  std::string start_topic_;
  std::string detour_path_viz_topic_;
  std::string check_samples_viz_topic_;

  std::string pause_topic_;
  std::string resume_topic_;
  std::string stop_topic_;

  // Frames
  std::string global_frame_;
  std::string robot_base_frame_;

  // Planner/controller
  std::string planner_id_;
  std::string detour_controller_id_;
  std::string detour_goal_checker_id_;

  // Detection params
  double check_ahead_start_{2.0};
  double check_ahead_end_{7.0};
  double sample_step_{0.20};

  // Cost thresholds
  int trigger_cost_threshold_{220};
  int lethal_cost_threshold_{254};

  // Clearance
  double clearance_radius_{0.85};
  double detour_check_ahead_start_m_{1.0};
  double detour_check_ahead_end_m_{2.5};
  double detour_check_clearance_radius_{0.6};
  int detour_block_hold_count_{8};
  double detour_block_min_duration_sec_{0.5};
  double detour_block_grace_sec_{0.8};

  int trigger_hold_count_{2};
  int clear_hold_count_{6};
  double trigger_cooldown_sec_{1.0};
  double failure_backoff_sec_{2.0};
  bool append_ref_tail_{false};

  // Behavior params
  double rejoin_after_block_margin_m_{2.0};
  double min_remaining_path_for_detour_m_{1.0};
  double release_check_ahead_start_m_{0.5};
  double release_check_ahead_end_m_{3.5};
  double emergency_stop_dist_m_{1.2};
  double emergency_clearance_radius_{0.55};
  double hold_retry_interval_sec_{1.0};
  double resume_release_cooldown_sec_{3.0};
  bool takeover_cancel_all_goals_{true};
  double max_path_length_ratio_{4.0};
  double min_detour_path_length_m_{2.0};
  double post_release_cooldown_sec_{3.0};

  // Rejoin candidates
  double rejoin_ahead_dist_{12.0};
  double rejoin_ahead_dist_max_{40.0};
  double rejoin_search_step_{2.0};
  double rejoin_xy_tolerance_{0.60};

  // Goal safety check
  double rejoin_goal_clearance_radius_{0.90};
  int rejoin_goal_cost_threshold_{220};

  // Self obstacle ignore
  double ignore_cost_within_robot_radius_{0.65};
  bool ignore_only_rear_sector_{true};
  double ignore_rear_sector_deg_{120.0};

  // Stall protection
  double detour_stall_timeout_sec_{8.0};
  double detour_stall_speed_threshold_{0.02};
  double detour_progress_epsilon_m_{0.10};

  // Timer period
  std::chrono::milliseconds tick_period_{100};

  // State
  State state_{State::kIdle};
  ExternalControlState external_state_{ExternalControlState::kRunning};

  int blocked_count_{0};
  int clear_count_{0};
  int detour_blocked_count_{0};
  int64_t last_detour_block_costmap_stamp_ns_{0};
  rclcpp::Time last_trigger_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_hold_retry_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time detour_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time detour_block_first_time_{0, 0, RCL_ROS_TIME};

  // Ref paths
  nav_msgs::msg::Path ref_viz_path_;
  nav_msgs::msg::Path ref_lib_path_;
  rclcpp::Time ref_viz_update_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time ref_lib_update_time_{0, 0, RCL_ROS_TIME};

  // Costmap snapshot (FIX)
  std::shared_ptr<const nav2_msgs::msg::Costmap> costmap_ptr_;
  std::shared_ptr<const nav2_msgs::msg::Costmap> active_costmap_for_detour_;
  bool printed_costmap_info_{false};

  // Detour working ref
  nav_msgs::msg::Path active_ref_for_detour_;
  nav_msgs::msg::Path current_detour_path_;
  std::vector<double> active_ref_cum_s_;
  size_t active_ref_nearest_index_{0};
  double active_ref_base_s_{0.0};

  // Plan candidates
  std::vector<double> plan_candidates_;
  size_t plan_candidate_index_{0};

  geometry_msgs::msg::PoseStamped rejoin_pose_;

  // detour active pub state
  bool detour_active_last_{false};

  // Detour goal handle + stall tracking
  GoalHandleFollowPath::SharedPtr detour_goal_handle_;
  rclcpp::Time detour_last_progress_time_{0, 0, RCL_ROS_TIME};
  double detour_last_dist_to_goal_{std::numeric_limits<double>::infinity()};

  // ROS interfaces
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr ref_viz_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr ref_lib_sub_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;

  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr pause_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr resume_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr start_sub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr detour_active_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr detour_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr check_samples_pub_;

  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp_action::Client<ComputePathToPose>::SharedPtr compute_client_;

  rclcpp::TimerBase::SharedPtr timer_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // Throttle clock helper
  rclcpp::Clock & throttle_clock() const
  {
    return *const_cast<rclcpp::Clock *>(this->get_clock().get());
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetourManagerNode>());
  rclcpp::shutdown();
  return 0;
}
