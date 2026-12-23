// Copyright 2025
// Licensed under the Apache License, Version 2.0
//
// detour_follow_path_node.cpp
//
// 目标：
// - 不破坏现有逻辑（轨迹库/预览/暂停恢复/抢占/loop panel 等全部保留）
// - 保留 string 参数 loop_mode（兼容 YAML/命令行）
// - 新增 int 参数 loop_mode_id（给 Vizanti UI 用：0=none, 1=pingpong, 2=closed）
// - 支持“运行中改参立即生效”，但不取消/打断当前 goal
// - 支持 detour_manager 独占：/detour_manager/active=true 时进入 hold，不发 goal；必要时取消自己的 goal
//
// ROS2 Humble 适配点：
// - rclcpp_action::SendGoalOptions.goal_response_callback 签名是 (GoalHandle::SharedPtr)
// - FollowPath Goal 没有 progress_checker_id

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using FollowPath = nav2_msgs::action::FollowPath;
using GoalHandleFP = rclcpp_action::ClientGoalHandle<FollowPath>;
using namespace std::chrono_literals;

namespace fs = std::filesystem;

enum class LoopMode
{
  kNone,
  kPingPong,
  kClosed
};

enum class PendingCause
{
  kNone,
  kResume,
  kPreemptNewPath,
  kExecuteSelected,
  kLoopReset,
  kDetourHoldBuffered
};

// yaw -> quaternion（仅绕 Z 轴旋转）
static geometry_msgs::msg::Quaternion yaw_to_quat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  const double half = 0.5 * yaw;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(half);
  q.w = std::cos(half);
  return q;
}

class PathToFollowPathNode : public rclcpp::Node
{
public:
  PathToFollowPathNode()
  : Node("path_to_follow_path_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // -------------------- 参数（默认能力） --------------------
    path_topic_ = declare_parameter<std::string>("path_topic", "/vizanti_waypoints_path");
    action_name_ = declare_parameter<std::string>("action_name", "/follow_path");
    controller_id_ = declare_parameter<std::string>("controller_id", "FollowPath");
    goal_checker_id_ = declare_parameter<std::string>("goal_checker_id", "general_goal_checker");
    detour_active_topic_ = declare_parameter<std::string>("detour_active_topic", "/detour_manager/active");

    auto_resume_after_detour_ = declare_parameter<bool>("auto_resume_after_detour", true);
    resume_selected_on_detour_release_ = declare_parameter<bool>("resume_selected_on_detour_release", true);

    // Humble 的 FollowPath Goal 没有 progress_checker_id，这个参数保留但不使用
    progress_checker_id_ = declare_parameter<std::string>("progress_checker_id", "Detour2D");

    interpolate_resolution_ = declare_parameter<double>("interpolate_resolution", 0.1);

    preempt_on_new_path_ = declare_parameter<bool>("preempt_on_new_path", true);
    preempt_on_execute_selected_ = declare_parameter<bool>("preempt_on_execute_selected", true);

    trim_from_closest_on_resume_ = declare_parameter<bool>("trim_from_closest_on_resume", true);
    trim_from_closest_on_start_ = declare_parameter<bool>("trim_from_closest_on_start", true);

    robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "gimbal_yaw_fake");

    // -------------------- 循环参数（loop_mode string + loop_mode_id int） --------------------
    pending_loop_mode_str_ = declare_parameter<std::string>("loop_mode", "closed");
    pending_loop_mode_id_ = declare_parameter<int>(
      "loop_mode_id",
      loop_mode_id_from_string(pending_loop_mode_str_));

    pending_loop_count_param_ = declare_parameter<int>("loop_count", -1);  // -1 无限
    pending_pingpong_duplicate_turn_ = declare_parameter<bool>("pingpong_duplicate_turn", true);

    loop_apply_topic_ = declare_parameter<std::string>("loop_apply_topic", "/loop/apply");
    loop_reset_topic_ = declare_parameter<std::string>("loop_reset_topic", "/loop/reset");
    loop_status_topic_ = declare_parameter<std::string>("loop_status_topic", "/loop/status");
    loop_status_period_sec_ = declare_parameter<double>("loop_status_period_sec", 0.2);

    // 参数回调：即时 commit，不 cancel 当前 goal
    param_cb_handle_ = add_on_set_parameters_callback(
      std::bind(&PathToFollowPathNode::on_params_set, this, std::placeholders::_1));

    // 启动时 commit 一次 pending -> active
    {
      std::lock_guard<std::mutex> lock(mutex_);
      normalize_pending_loop_mode_locked(true);
      commit_pending_loop_config_locked("startup_commit");
    }

    // -------------------- 轨迹库参数 --------------------
    traj_dir_ = declare_parameter<std::string>("trajectory_dir", "/home/tom/Downloads/ros2_ws/guiji");
    traj_next_topic_ = declare_parameter<std::string>("traj_next_topic", "/traj_next");
    traj_execute_topic_ = declare_parameter<std::string>("traj_execute_selected_topic", "/traj_execute_selected");
    traj_clear_topic_ = declare_parameter<std::string>("traj_clear_selected_topic", "/traj_clear_selected");
    traj_preview_topic_ = declare_parameter<std::string>("traj_preview_topic", "/traj_preview");
    ensure_directory(traj_dir_);

    if (!progress_checker_id_.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "progress_checker_id is set to [%s], but FollowPath Goal in ROS2 Humble doesn't support it. Ignored.",
        progress_checker_id_.c_str());
    }

    // -------------------- 订阅：Vizanti Path --------------------
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      path_topic_,
      rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::path_callback, this, std::placeholders::_1));

    // -------------------- stop/pause/resume --------------------
    stop_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/stop_follow_path", rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::stop_callback, this, std::placeholders::_1));

    pause_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/pause_follow_path", rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::pause_callback, this, std::placeholders::_1));

    resume_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/resume_follow_path", rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::resume_callback, this, std::placeholders::_1));

    // detour active
    detour_active_sub_ = create_subscription<std_msgs::msg::Bool>(
      detour_active_topic_, rclcpp::QoS(10),
      std::bind(&PathToFollowPathNode::detour_active_callback, this, std::placeholders::_1));

    // -------------------- 轨迹库控制 --------------------
    traj_next_sub_ = create_subscription<std_msgs::msg::Empty>(
      traj_next_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::traj_next_callback, this, std::placeholders::_1));

    traj_execute_sub_ = create_subscription<std_msgs::msg::Empty>(
      traj_execute_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::traj_execute_callback, this, std::placeholders::_1));

    traj_clear_sub_ = create_subscription<std_msgs::msg::Empty>(
      traj_clear_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::traj_clear_callback, this, std::placeholders::_1));

    auto preview_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    traj_preview_pub_ = create_publisher<nav_msgs::msg::Path>(traj_preview_topic_, preview_qos);

    // -------------------- Loop panel --------------------
    loop_apply_sub_ = create_subscription<std_msgs::msg::Empty>(
      loop_apply_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::loop_apply_callback, this, std::placeholders::_1));

    loop_reset_sub_ = create_subscription<std_msgs::msg::Empty>(
      loop_reset_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&PathToFollowPathNode::loop_reset_callback, this, std::placeholders::_1));

    loop_status_pub_ = create_publisher<std_msgs::msg::String>(loop_status_topic_, rclcpp::QoS(10));
    loop_status_timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(std::max(0.05, loop_status_period_sec_) * 1000.0)),
      std::bind(&PathToFollowPathNode::publish_loop_status, this));

    // FollowPath client
    action_client_ = rclcpp_action::create_client<FollowPath>(this, action_name_);
    std::thread([this]() {
      RCLCPP_INFO(get_logger(), "Waiting for FollowPath action server [%s]...", action_name_.c_str());
      action_client_->wait_for_action_server();
      RCLCPP_INFO(get_logger(), "FollowPath action server is ready.");
    }).detach();

    RCLCPP_INFO(
      get_logger(),
      "Started. path_topic=[%s] action=[%s] interp=%.3f preempt_new_path=%d loop=%s(id=%d) loop_count=%d "
      "pingpong_dup=%d traj_dir=[%s] detour_active_topic=[%s]",
      path_topic_.c_str(),
      action_name_.c_str(),
      interpolate_resolution_,
      preempt_on_new_path_ ? 1 : 0,
      loop_mode_string(loop_mode_).c_str(),
      loop_mode_id_from_mode(loop_mode_),
      loop_count_param_,
      pingpong_duplicate_turn_ ? 1 : 0,
      traj_dir_.c_str(),
      detour_active_topic_.c_str());
  }

private:
  // ========== 参数回调 ==========
  rcl_interfaces::msg::SetParametersResult on_params_set(const std::vector<rclcpp::Parameter> & params)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    res.reason = "";

    bool has_mode_id_update = false;

    for (const auto & p : params) {
      if (p.get_name() == "loop_mode_id") {
        has_mode_id_update = true;
        const int v = p.as_int();
        if (!is_valid_loop_mode_id(v)) {
          res.successful = false;
          res.reason = "loop_mode_id must be 0(none)/1(pingpong)/2(closed)";
          return res;
        }
      } else if (p.get_name() == "loop_count") {
        const int v = p.as_int();
        if (v < -1) {
          res.successful = false;
          res.reason = "loop_count must be -1 or >=0";
          return res;
        }
      } else if (p.get_name() == "loop_mode") {
        bool ok = false;
        (void)parse_loop_mode_safe(p.as_string(), &ok);
        if (!ok) {
          res.successful = false;
          res.reason = "loop_mode must be one of: none/pingpong/closed";
          return res;
        }
      }
    }

    for (const auto & p : params) {
      const auto & name = p.get_name();
      if (name == "loop_mode_id") {
        pending_loop_mode_id_ = p.as_int();
        pending_loop_mode_str_ = loop_mode_string_from_id(pending_loop_mode_id_);
      } else if (name == "loop_mode") {
        if (!has_mode_id_update) {
          pending_loop_mode_str_ = p.as_string();
          pending_loop_mode_id_ = loop_mode_id_from_string(pending_loop_mode_str_);
        }
      } else if (name == "loop_count") {
        pending_loop_count_param_ = p.as_int();
      } else if (name == "pingpong_duplicate_turn") {
        pending_pingpong_duplicate_turn_ = p.as_bool();
      }
    }

    normalize_pending_loop_mode_locked(has_mode_id_update);
    commit_pending_loop_config_locked("param_update_immediate");
    return res;
  }

  // ========== Loop Apply ==========
  void loop_apply_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    normalize_pending_loop_mode_locked(true);
    commit_pending_loop_config_locked("apply_button");
  }

  // ========== Loop Reset ==========
  void loop_reset_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    nav_msgs::msg::Path to_restart;
    bool can_restart = false;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      loop_count_runtime_ = loop_count_param_;

      pending_start_path_.reset();
      pending_trim_from_closest_ = false;
      pending_cause_ = PendingCause::kNone;

      if (!has_last_mission_) {
        RCLCPP_WARN(get_logger(), "Loop reset requested but no stored mission to restart.");
        return;
      }

      to_restart = last_mission_path_;
      can_restart = true;

      const bool busy = goal_active_ || cancel_in_progress_;
      if (busy) {
        pending_start_path_ = to_restart;
        pending_trim_from_closest_ = false;
        pending_cause_ = PendingCause::kLoopReset;

        if (goal_active_ && goal_handle_) {
          cancel_in_progress_ = true;
          (void)action_client_->async_cancel_goal(goal_handle_);
          RCLCPP_WARN(get_logger(), "Loop reset queued -> cancel current goal now.");
        } else {
          RCLCPP_WARN(get_logger(), "Loop reset queued -> waiting cancel to complete.");
        }
        return;
      }
    }

    if (can_restart) {
      start_mission_now(to_restart, false);
      RCLCPP_INFO(get_logger(), "Loop reset: restarted last mission from start.");
    }
  }

  // ========== commit pending -> active ==========
  void commit_pending_loop_config_locked(const std::string & reason)
  {
    bool ok = false;
    const LoopMode new_mode = parse_loop_mode_safe(pending_loop_mode_str_, &ok);
    if (!ok) {
      RCLCPP_WARN(get_logger(), "commit ignored: invalid pending loop_mode=[%s]", pending_loop_mode_str_.c_str());
      return;
    }

    loop_mode_ = new_mode;
    loop_count_param_ = pending_loop_count_param_;
    pingpong_duplicate_turn_ = pending_pingpong_duplicate_turn_;

    loop_count_runtime_ = loop_count_param_;

    RCLCPP_INFO(
      get_logger(),
      "Loop config COMMITTED (%s): mode=%s(id=%d) loop_count=%d pingpong_duplicate_turn=%d",
      reason.c_str(),
      loop_mode_string(loop_mode_).c_str(),
      loop_mode_id_from_mode(loop_mode_),
      loop_count_param_,
      pingpong_duplicate_turn_ ? 1 : 0);
  }

  // ========== status ==========
  void publish_loop_status()
  {
    std_msgs::msg::String msg;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::ostringstream ss;
      ss << "active{mode=" << loop_mode_string(loop_mode_)
         << ",id=" << loop_mode_id_from_mode(loop_mode_)
         << ",count=" << loop_count_param_
         << ",dup=" << (pingpong_duplicate_turn_ ? "true" : "false")
         << "} pending{mode=" << pending_loop_mode_str_
         << ",id=" << pending_loop_mode_id_
         << ",count=" << pending_loop_count_param_
         << ",dup=" << (pending_pingpong_duplicate_turn_ ? "true" : "false")
         << "} runtime{count=" << loop_count_runtime_
         << "} state{goal_active=" << (goal_active_ ? "true" : "false")
         << ",canceling=" << (cancel_in_progress_ ? "true" : "false")
         << ",paused=" << (paused_ ? "true" : "false")
         << ",detour_active=" << (detour_active_ ? "true" : "false")
         << ",has_last_mission=" << (has_last_mission_ ? "true" : "false")
         << "} selection{has=" << (has_selection_ ? "true" : "false")
         << ",idx=" << selected_index_
         << "}";
      msg.data = ss.str();
    }
    loop_status_pub_->publish(msg);
  }

  // ========== Vizanti Path 回调 ==========
  void path_callback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg || msg->poses.empty()) {
      RCLCPP_WARN(get_logger(), "Received empty Path, ignoring.");
      return;
    }

    // 插值
    nav_msgs::msg::Path dense = interpolate_path(*msg, interpolate_resolution_);
    if (dense.poses.size() < 2u) {
      RCLCPP_WARN(get_logger(), "Dense path < 2 poses, ignoring.");
      return;
    }

    // 循环构造：用 active
    nav_msgs::msg::Path mission = build_cycle_path(dense);
    refresh_headers_inplace(mission);

    // 保存轨迹库
    const std::string saved = save_mission_to_library(mission);
    if (!saved.empty()) {
      RCLCPP_INFO(get_logger(), "Saved mission to: %s", saved.c_str());
    }

    request_start_mission(
      mission,
      PendingCause::kPreemptNewPath,
      trim_from_closest_on_start_,
      preempt_on_new_path_);
  }

  // ========== STOP ==========
  void stop_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    RCLCPP_INFO(get_logger(), "STOP requested.");

    std::lock_guard<std::mutex> lock(mutex_);
    paused_ = false;
    has_last_mission_ = false;

    pending_start_path_.reset();
    pending_trim_from_closest_ = false;
    pending_cause_ = PendingCause::kNone;

    loop_count_runtime_ = loop_count_param_;

    if (!goal_active_ || !goal_handle_) {
      RCLCPP_WARN(get_logger(), "No active goal to stop.");
      return;
    }

    cancel_in_progress_ = true;
    (void)action_client_->async_cancel_goal(goal_handle_);
  }

  // ========== PAUSE ==========
  void pause_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!goal_active_ || !goal_handle_) {
      RCLCPP_WARN(get_logger(), "No active goal to pause.");
      return;
    }
    if (!has_last_mission_) {
      RCLCPP_WARN(get_logger(), "No stored mission to pause/resume.");
      return;
    }

    paused_ = true;
    pending_start_path_.reset();
    pending_trim_from_closest_ = false;
    pending_cause_ = PendingCause::kNone;

    cancel_in_progress_ = true;
    RCLCPP_INFO(get_logger(), "PAUSE requested -> cancel goal but keep mission path.");
    (void)action_client_->async_cancel_goal(goal_handle_);
  }

  // ========== RESUME ==========
  void resume_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    nav_msgs::msg::Path mission_copy;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_last_mission_) {
        RCLCPP_WARN(get_logger(), "No stored mission to resume.");
        return;
      }
      mission_copy = last_mission_path_;
    }

    request_start_mission(
      mission_copy,
      PendingCause::kResume,
      trim_from_closest_on_resume_,
      true);
  }

  // ========== detour_active：理想模式 ==========
  void detour_active_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (!msg) {
      return;
    }

    // detour takeover
    if (msg->data) {
      bool need_cancel = false;
      {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!detour_active_) {
          detour_active_ = true;

          // 进入 hold：如果不是用户手动 pause，则记录是 detour 触发的 hold
          paused_by_detour_ = !paused_;
          paused_ = true;

          // 取消自己正在跑的 goal，释放 follow_path
          need_cancel = (goal_active_ && goal_handle_);
        }
      }

      if (need_cancel) {
        RCLCPP_WARN(get_logger(), "Detour takeover: cancel current FollowPath goal and enter HOLD.");
        cancel_current_goal();
      } else {
        RCLCPP_WARN(get_logger(), "Detour takeover: enter HOLD (no active goal).");
      }
      return;
    }

    // detour release
    std::optional<nav_msgs::msg::Path> to_start;
    bool to_start_trim = false;

    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (!detour_active_) {
        return;
      }
      detour_active_ = false;

      // 优先：hold 期间缓存的新任务
      if (pending_start_path_.has_value()) {
        to_start = pending_start_path_;
        to_start_trim = pending_trim_from_closest_;
        pending_start_path_.reset();
        pending_trim_from_closest_ = false;
        pending_cause_ = PendingCause::kNone;
        paused_ = false;  // 恢复独占
      }
      // 否则：如果是 detour 导致的暂停，并且允许 auto_resume，则恢复 last_mission
      else if (paused_by_detour_) {
        paused_by_detour_ = false;
        if (auto_resume_after_detour_ && has_last_mission_) {
          paused_ = false;
          to_start = last_mission_path_;
          to_start_trim = trim_from_closest_on_resume_;
        }
      } else if (resume_selected_on_detour_release_ && has_selection_ && selected_path_.poses.size() >= 2) {
        paused_ = false;
        to_start = selected_path_;
        to_start_trim = trim_from_closest_on_resume_;
      }
    }

    if (to_start.has_value()) {
      RCLCPP_WARN(get_logger(), "Detour released: resume/execute buffered mission.");
      request_start_mission(*to_start, PendingCause::kDetourHoldBuffered, to_start_trim, true);
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Detour released: no buffered mission. Nothing resumable from active mission or selection, stay idle.");
    }
  }

  bool cancel_current_goal()
  {
    GoalHandleFP::SharedPtr handle;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (!goal_active_ || !goal_handle_) {
        return false;
      }
      handle = goal_handle_;
      cancel_in_progress_ = true;
    }
    (void)action_client_->async_cancel_goal(handle);
    return true;
  }

  // ========== 轨迹库：next ==========
  void traj_next_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    const auto files = list_library_files(traj_dir_);
    if (files.empty()) {
      RCLCPP_WARN(get_logger(), "Trajectory library is empty: %s", traj_dir_.c_str());
      return;
    }

    size_t new_index = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_selection_) {
        new_index = 0;
      } else {
        const size_t cur = std::min(selected_index_, files.size() - 1);
        new_index = (cur + 1) % files.size();
      }
    }

    nav_msgs::msg::Path loaded;
    if (!load_path_file(files[new_index], &loaded)) {
      RCLCPP_ERROR(get_logger(), "Failed to load path: %s", files[new_index].c_str());
      return;
    }

    refresh_headers_inplace(loaded);

    {
      std::lock_guard<std::mutex> lock(mutex_);
      library_files_ = files;
      selected_index_ = new_index;
      selected_file_ = files[new_index];
      selected_path_ = loaded;
      has_selection_ = true;
    }

    traj_preview_pub_->publish(loaded);
    RCLCPP_INFO(get_logger(), "Selected trajectory [%zu/%zu]: %s", new_index + 1, files.size(), files[new_index].c_str());
  }

  // ========== 轨迹库：execute ==========
  void traj_execute_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    nav_msgs::msg::Path sel;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_selection_) {
        RCLCPP_WARN(get_logger(), "No selected trajectory. Press /traj_next first.");
        return;
      }
      sel = selected_path_;
    }

      // 1) 刷新 header/stamp（可选但推荐，保证 frame_id 和时间戳一致）
    refresh_headers_inplace(sel);

    // 2) 关键：执行时也发布一次 /traj_preview（latched）
    //    这样 detour_manager 无论先后启动，都能获取当前参考线
    traj_preview_pub_->publish(sel);

    request_start_mission(
      sel,
      PendingCause::kExecuteSelected,
      trim_from_closest_on_start_,
      preempt_on_execute_selected_);


    RCLCPP_INFO(get_logger(), "Execute selected trajectory requested.");
  }

  // ========== 轨迹库：clear ==========
  void traj_clear_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      has_selection_ = false;
      selected_index_ = 0;
      selected_file_.clear();
      selected_path_ = nav_msgs::msg::Path();
    }

    nav_msgs::msg::Path empty;
    empty.header.frame_id = "map";
    empty.poses.clear();
    refresh_headers_inplace(empty);
    traj_preview_pub_->publish(empty);

    RCLCPP_INFO(get_logger(), "Cleared selected trajectory.");
  }

  // ========== 请求启动 mission：含 detour hold / 抢占 / 排队 ==========
  void request_start_mission(const nav_msgs::msg::Path & mission_in,
                             PendingCause cause,
                             bool trim_from_closest,
                             bool allow_preempt)
  {
    nav_msgs::msg::Path mission = mission_in;

    {
      std::lock_guard<std::mutex> lock(mutex_);

      // 更新 last_mission（即使在 hold，也要记录，方便 detour release 后执行）
      last_mission_path_ = mission;
      has_last_mission_ = true;

      // 如果 detour 正在独占：进入 hold，只缓存，不 cancel detour
      if (detour_active_) {
        pending_start_path_ = mission;
        pending_trim_from_closest_ = trim_from_closest;
        pending_cause_ = PendingCause::kDetourHoldBuffered;
        RCLCPP_WARN(get_logger(), "Detour active -> HOLD: buffered new mission (no goal sent).");
        return;
      }

      paused_ = false;

      const bool busy = goal_active_ || cancel_in_progress_;
      if (busy) {
        if (!allow_preempt) {
          RCLCPP_WARN(get_logger(), "Mission request ignored (busy and preempt disabled).");
          return;
        }

        pending_start_path_ = mission;
        pending_trim_from_closest_ = trim_from_closest;
        pending_cause_ = cause;

        if (goal_active_ && goal_handle_) {
          cancel_in_progress_ = true;
          (void)action_client_->async_cancel_goal(goal_handle_);
          RCLCPP_WARN(get_logger(), "Mission queued -> cancel current goal now.");
        } else {
          RCLCPP_WARN(get_logger(), "Mission queued -> waiting cancel to complete.");
        }
        return;
      }
    }

    start_mission_now(mission, trim_from_closest);
  }

  // ========== 立即启动 mission ==========
  void start_mission_now(nav_msgs::msg::Path mission, bool trim_from_closest)
  {
    if (trim_from_closest) {
      mission = trim_path_from_closest(mission);
    }
    refresh_headers_inplace(mission);

    FollowPath::Goal goal;
    goal.path = mission;
    goal.controller_id = controller_id_;
    goal.goal_checker_id = goal_checker_id_;

    send_goal(goal);
  }

  // ========== 插值 ==========
  nav_msgs::msg::Path interpolate_path(const nav_msgs::msg::Path & coarse, double resolution)
  {
    nav_msgs::msg::Path dense;
    dense.header = coarse.header;

    if (coarse.poses.size() < 2u || resolution <= 1e-6) {
      dense.poses = coarse.poses;
      return dense;
    }

    for (size_t i = 0; i + 1 < coarse.poses.size(); ++i) {
      const auto & p0 = coarse.poses[i];
      const auto & p1 = coarse.poses[i + 1];

      const auto & a = p0.pose.position;
      const auto & b = p1.pose.position;

      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double dz = b.z - a.z;
      const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

      if (dist < 1e-6) {
        dense.poses.push_back(p0);
        continue;
      }

      const int steps = std::max(1, static_cast<int>(std::ceil(dist / resolution)));
      const double yaw = std::atan2(dy, dx);
      const auto q = yaw_to_quat(yaw);

      for (int k = 0; k < steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);

        geometry_msgs::msg::PoseStamped ps;
        ps.header = p0.header;
        ps.pose.position.x = a.x + t * dx;
        ps.pose.position.y = a.y + t * dy;
        ps.pose.position.z = a.z + t * dz;
        ps.pose.orientation = q;

        dense.poses.push_back(ps);
      }
    }

    geometry_msgs::msg::PoseStamped last = coarse.poses.back();
    if (coarse.poses.size() >= 2u) {
      const auto & prev = coarse.poses[coarse.poses.size() - 2].pose.position;
      const auto & cur = coarse.poses.back().pose.position;
      const double yaw = std::atan2(cur.y - prev.y, cur.x - prev.x);
      last.pose.orientation = yaw_to_quat(yaw);
    }
    dense.poses.push_back(last);

    return dense;
  }

  // ========== 循环构造 ==========
  nav_msgs::msg::Path build_cycle_path(const nav_msgs::msg::Path & base)
  {
    if (loop_mode_ == LoopMode::kNone || base.poses.size() < 2u) {
      return base;
    }

    if (loop_mode_ == LoopMode::kClosed) {
      nav_msgs::msg::Path out = base;
      const auto & first = base.poses.front().pose.position;
      const auto & last = base.poses.back().pose.position;
      const double d2 = (first.x - last.x) * (first.x - last.x) + (first.y - last.y) * (first.y - last.y);
      if (d2 > 1e-6) {
        out.poses.push_back(base.poses.front());
      }
      return out;
    }

    nav_msgs::msg::Path out = base;
    if (pingpong_duplicate_turn_) {
      out.poses.push_back(base.poses.back());
    }
    for (size_t i = base.poses.size() - 1; i-- > 0;) {
      out.poses.push_back(base.poses[i]);
    }
    return out;
  }

  // ========== header ==========
  void refresh_headers_inplace(nav_msgs::msg::Path & path)
  {
    const rclcpp::Time stamp = this->get_clock()->now();

    if (path.header.frame_id.empty()) {
      path.header.frame_id = "map";
    }
    path.header.stamp = stamp;

    for (auto & ps : path.poses) {
      ps.header.frame_id = path.header.frame_id;
      ps.header.stamp = stamp;
    }
  }

  // ========== trim from closest ==========
  nav_msgs::msg::Path trim_path_from_closest(const nav_msgs::msg::Path & in)
  {
    if (in.poses.size() < 2u) {
      return in;
    }

    const std::string frame = in.header.frame_id.empty() ? "map" : in.header.frame_id;

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_.lookupTransform(frame, robot_base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "TF lookup failed (%s -> %s): %s", frame.c_str(), robot_base_frame_.c_str(), e.what());
      return in;
    }

    const double rx = tf.transform.translation.x;
    const double ry = tf.transform.translation.y;

    size_t best_i = 0;
    double best_d2 = std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < in.poses.size(); ++i) {
      const auto & p = in.poses[i].pose.position;
      const double dx = p.x - rx;
      const double dy = p.y - ry;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_i = i;
      }
    }

    if (best_i + 1 >= in.poses.size()) {
      return in;
    }

    nav_msgs::msg::Path out;
    out.header = in.header;
    out.poses.assign(in.poses.begin() + static_cast<long>(best_i), in.poses.end());
    return out;
  }

  // ========== send goal ==========
  void send_goal(const FollowPath::Goal & goal)
  {
    if (!action_client_->wait_for_action_server(1s)) {
      RCLCPP_ERROR(get_logger(), "FollowPath action server not available.");
      return;
    }

    rclcpp_action::Client<FollowPath>::SendGoalOptions options;

    // ✅ Humble 签名：GoalHandle::SharedPtr
    options.goal_response_callback =
      [this](GoalHandleFP::SharedPtr gh) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!gh) {
          RCLCPP_ERROR(get_logger(), "FollowPath goal rejected.");
          goal_active_ = false;
          goal_handle_.reset();
          return;
        }
        goal_handle_ = gh;
        goal_active_ = true;
        RCLCPP_INFO(get_logger(), "FollowPath goal accepted.");
      };

    options.feedback_callback =
      [this](GoalHandleFP::SharedPtr,
             const std::shared_ptr<const FollowPath::Feedback> feedback) {
        if (!feedback) {
          return;
        }
        RCLCPP_INFO(get_logger(), "feedback: dist=%.3f m, speed=%.3f m/s",
                    feedback->distance_to_goal, feedback->speed);
      };

    options.result_callback =
      [this](const GoalHandleFP::WrappedResult & result) {
        std::optional<nav_msgs::msg::Path> to_start;
        bool to_start_trim = false;

        {
          std::lock_guard<std::mutex> lock(mutex_);
          goal_active_ = false;
          goal_handle_.reset();
          cancel_in_progress_ = false;

          if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(get_logger(), "FollowPath SUCCEEDED.");
          } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
            RCLCPP_WARN(get_logger(), "FollowPath CANCELED.");
          } else if (result.code == rclcpp_action::ResultCode::ABORTED) {
            RCLCPP_ERROR(get_logger(), "FollowPath ABORTED.");
          } else {
            RCLCPP_WARN(get_logger(), "FollowPath result UNKNOWN.");
          }

          // pending
          if (pending_start_path_.has_value() && !detour_active_) {
            to_start = pending_start_path_;
            to_start_trim = pending_trim_from_closest_;
            pending_start_path_.reset();
            pending_trim_from_closest_ = false;
            pending_cause_ = PendingCause::kNone;
          }
          // loop
          else if (result.code == rclcpp_action::ResultCode::SUCCEEDED &&
                   loop_mode_ != LoopMode::kNone &&
                   has_last_mission_ &&
                   loop_count_runtime_ != 0 &&
                   !detour_active_) {
            if (loop_count_runtime_ > 0) {
              loop_count_runtime_ -= 1;
            }
            to_start = last_mission_path_;
            to_start_trim = false;
          }
        }

        if (to_start.has_value()) {
          start_mission_now(*to_start, to_start_trim);
        }
      };

    RCLCPP_INFO(get_logger(), "Sending FollowPath goal... poses=%zu", goal.path.poses.size());
    action_client_->async_send_goal(goal, options);
  }

  // ========== 文件/库 ==========
  static void ensure_directory(const std::string & dir)
  {
    try {
      fs::create_directories(dir);
    } catch (...) {
      // ignore
    }
  }

  std::string save_mission_to_library(const nav_msgs::msg::Path & path)
  {
    try {
      fs::create_directories(traj_dir_);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Failed to create traj_dir: %s (%s)", traj_dir_.c_str(), e.what());
      return "";
    }

    const fs::path full = fs::path(traj_dir_) / make_timestamp_filename();
    if (!save_path_file(full.string(), path)) {
      RCLCPP_WARN(get_logger(), "Failed to save path to %s", full.string().c_str());
      return "";
    }
    return full.string();
  }

  static std::string make_timestamp_filename()
  {
    using clock = std::chrono::system_clock;
    const auto now = clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

    const std::time_t t = clock::to_time_t(now);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif

    std::ostringstream ss;
    ss << std::put_time(&tm, "%Y%m%d_%H%M%S")
       << "_" << std::setw(3) << std::setfill('0') << ms.count()
       << ".path";
    return ss.str();
  }

  static bool save_path_file(const std::string & file, const nav_msgs::msg::Path & path)
  {
    std::ofstream out(file);
    if (!out.is_open()) {
      return false;
    }

    out << "# frame_id: " << (path.header.frame_id.empty() ? "map" : path.header.frame_id) << "\n";
    out << "# poses: " << path.poses.size() << "\n";
    out << std::setprecision(10);

    for (const auto & ps : path.poses) {
      const auto & p = ps.pose.position;
      const auto & q = ps.pose.orientation;
      out << p.x << " " << p.y << " " << p.z << " "
          << q.x << " " << q.y << " " << q.z << " " << q.w << "\n";
    }
    return true;
  }

  static bool load_path_file(const std::string & file, nav_msgs::msg::Path * out_path)
  {
    if (!out_path) {
      return false;
    }

    std::ifstream in(file);
    if (!in.is_open()) {
      return false;
    }

    nav_msgs::msg::Path path;
    std::string frame_id = "map";

    std::string line;
    while (std::getline(in, line)) {
      if (line.empty()) {
        continue;
      }
      if (line[0] == '#') {
        const std::string key = "# frame_id:";
        if (line.rfind(key, 0) == 0) {
          frame_id = trim(line.substr(key.size()));
        }
        continue;
      }

      std::istringstream ss(line);
      double x, y, z, qx, qy, qz, qw;
      if (!(ss >> x >> y >> z >> qx >> qy >> qz >> qw)) {
        continue;
      }

      geometry_msgs::msg::PoseStamped ps;
      ps.pose.position.x = x;
      ps.pose.position.y = y;
      ps.pose.position.z = z;
      ps.pose.orientation.x = qx;
      ps.pose.orientation.y = qy;
      ps.pose.orientation.z = qz;
      ps.pose.orientation.w = qw;

      path.poses.push_back(ps);
    }

    path.header.frame_id = frame_id;
    *out_path = path;
    return !out_path->poses.empty();
  }

  static std::string trim(const std::string & s)
  {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) {
      return "";
    }
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
  }

  static std::vector<std::string> list_library_files(const std::string & dir)
  {
    std::vector<std::string> files;
    try {
      if (!fs::exists(dir)) {
        return files;
      }
      for (const auto & entry : fs::directory_iterator(dir)) {
        if (!entry.is_regular_file()) {
          continue;
        }
        const auto p = entry.path();
        if (p.extension() == ".path") {
          files.push_back(p.string());
        }
      }
    } catch (...) {
      return {};
    }

    std::sort(files.begin(), files.end());
    return files;
  }

  // ========== loop_mode parse ==========
  static LoopMode parse_loop_mode_safe(const std::string & s, bool * ok)
  {
    if (ok) {
      *ok = true;
    }
    if (s == "pingpong") {
      return LoopMode::kPingPong;
    }
    if (s == "closed") {
      return LoopMode::kClosed;
    }
    if (s == "none") {
      return LoopMode::kNone;
    }
    if (ok) {
      *ok = false;
    }
    return LoopMode::kNone;
  }

  static std::string loop_mode_string(LoopMode m)
  {
    switch (m) {
      case LoopMode::kPingPong:
        return "pingpong";
      case LoopMode::kClosed:
        return "closed";
      default:
        return "none";
    }
  }

  static bool is_valid_loop_mode_id(int id)
  {
    return id == 0 || id == 1 || id == 2;
  }

  static std::string loop_mode_string_from_id(int id)
  {
    if (id == 1) {
      return "pingpong";
    }
    if (id == 2) {
      return "closed";
    }
    return "none";
  }

  static int loop_mode_id_from_string(const std::string & s)
  {
    if (s == "pingpong") {
      return 1;
    }
    if (s == "closed") {
      return 2;
    }
    return 0;
  }

  static int loop_mode_id_from_mode(LoopMode m)
  {
    if (m == LoopMode::kPingPong) {
      return 1;
    }
    if (m == LoopMode::kClosed) {
      return 2;
    }
    return 0;
  }

  void normalize_pending_loop_mode_locked(bool prefer_id)
  {
    if (prefer_id) {
      if (!is_valid_loop_mode_id(pending_loop_mode_id_)) {
        pending_loop_mode_id_ = 0;
      }
      pending_loop_mode_str_ = loop_mode_string_from_id(pending_loop_mode_id_);
      return;
    }

    bool ok = false;
    (void)parse_loop_mode_safe(pending_loop_mode_str_, &ok);
    if (!ok) {
      pending_loop_mode_str_ = "none";
    }
    pending_loop_mode_id_ = loop_mode_id_from_string(pending_loop_mode_str_);
  }

private:
  // 参数
  std::string path_topic_;
  std::string action_name_;
  std::string controller_id_;
  std::string goal_checker_id_;
  std::string progress_checker_id_;
  double interpolate_resolution_{0.1};

  bool preempt_on_new_path_{true};
  bool preempt_on_execute_selected_{true};
  bool trim_from_closest_on_resume_{true};
  bool trim_from_closest_on_start_{true};
  std::string robot_base_frame_{"gimbal_yaw_fake"};

  // Active loop config
  LoopMode loop_mode_{LoopMode::kNone};
  int loop_count_param_{0};
  int loop_count_runtime_{0};
  bool pingpong_duplicate_turn_{true};

  // Pending loop config
  std::string pending_loop_mode_str_{"closed"};
  int pending_loop_mode_id_{2};
  int pending_loop_count_param_{-1};
  bool pending_pingpong_duplicate_turn_{true};

  // loop panel
  std::string loop_apply_topic_{"/loop/apply"};
  std::string loop_reset_topic_{"/loop/reset"};
  std::string loop_status_topic_{"/loop/status"};
  double loop_status_period_sec_{0.2};

  // traj library
  std::string traj_dir_;
  std::string traj_next_topic_;
  std::string traj_execute_topic_;
  std::string traj_clear_topic_;
  std::string traj_preview_topic_;

  // ROS IO
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr pause_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr resume_sub_;

  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr traj_next_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr traj_execute_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr traj_clear_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr traj_preview_pub_;

  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr loop_apply_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr loop_reset_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr loop_status_pub_;
  rclcpp::TimerBase::SharedPtr loop_status_timer_;

  rclcpp_action::Client<FollowPath>::SharedPtr action_client_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // state
  std::mutex mutex_;
  GoalHandleFP::SharedPtr goal_handle_;
  bool goal_active_{false};
  bool cancel_in_progress_{false};

  bool paused_{false};

  // detour takeover
  bool detour_active_{false};
  bool paused_by_detour_{false};
  bool auto_resume_after_detour_{true};
  bool resume_selected_on_detour_release_{true};
  std::string detour_active_topic_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr detour_active_sub_;

  bool has_last_mission_{false};
  nav_msgs::msg::Path last_mission_path_;

  std::optional<nav_msgs::msg::Path> pending_start_path_;
  bool pending_trim_from_closest_{false};
  PendingCause pending_cause_{PendingCause::kNone};

  // selection
  std::vector<std::string> library_files_;
  bool has_selection_{false};
  size_t selected_index_{0};
  std::string selected_file_;
  nav_msgs::msg::Path selected_path_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathToFollowPathNode>());
  rclcpp::shutdown();
  return 0;
}
