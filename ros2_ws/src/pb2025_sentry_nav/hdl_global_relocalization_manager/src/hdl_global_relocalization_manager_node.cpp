// Copyright 2025
// Licensed under the Apache License, Version 2.0
//
// hdl_global_relocalization_manager_node.cpp
//
// 功能：
// - 订阅点云（多帧累积 -> base_frame）
// - 调用 hdl_global_localization /query 获取候选
// - 选 best candidate，阈值筛选 + 共识
// - 发布 /initialpose (map -> base_frame 的 pose)
//
// GPS prior（仅在 GPS 质量好且连续达标时启用）
// - /gps/fix (NavSatFix) -> UTM (E,N) -> (E_local,N_local) = (UTM - origin_utm)
// - map_xy = A * [E_local, N_local] + t （A/t 来自离线拟合）
// - prior READY 且未过期才会对候选做 gate
// - GPS 质量变差时立即将 prior 置为 NOT READY，保证不影响后续流程
//
// BBS search window 自动控制
// - GPS prior 可用：发布 /bbs/search_window = [prior_x, prior_y, gps_search_window_radius_m]
// - GPS prior 不可用/过期：发布 /bbs/search_window = [default_center_x, default_center_y, default_radius_m]
// - 每次 query 前都根据 getGpsPrior() 做一次同步，避免 stale 导致窗口残留为小窗口

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

#include "GeographicLib/UTMUPS.hpp"
#include "hdl_global_localization/srv/query_global_localization.hpp"

using namespace std::chrono_literals;
using QuerySrv = hdl_global_localization::srv::QueryGlobalLocalization;

namespace {

double NormalizeAngleRad(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

uint64_t HashVoxelKey(int ix, int iy, int iz) {
  const uint64_t x = static_cast<uint32_t>(ix);
  const uint64_t y = static_cast<uint32_t>(iy);
  const uint64_t z = static_cast<uint32_t>(iz);
  return (x << 42) ^ (y << 21) ^ z;
}

struct CandidateMetric {
  bool metric_mode{false};  // true: inlier_fraction(0~1) + error(small better)
  double inlier{0.0};
  double error{1e18};  // 越小越好
  double score{-1.0};  // 越大越好（有些实现把 best_score 塞 errors 里）
};

CandidateMetric ParseCandidateMetric(const QuerySrv::Response& resp, size_t i) {
  CandidateMetric m;

  const bool has_inlier = (i < resp.inlier_fractions.size());
  const bool has_error = (i < resp.errors.size());

  if (has_inlier) m.inlier = resp.inlier_fractions[i];
  if (has_error) m.error = resp.errors[i];

  const bool inlier_is_fraction =
      has_inlier && std::isfinite(m.inlier) && (m.inlier >= 0.0) && (m.inlier <= 1.0);

  m.metric_mode = has_inlier && has_error && inlier_is_fraction;

  // score：优先用 error 字段（不少实现把 best_score 塞在 errors 里）
  if (has_error && std::isfinite(m.error)) {
    m.score = m.error;
  } else if (has_inlier && std::isfinite(m.inlier)) {
    m.score = m.inlier;
  } else {
    m.score = -1.0;
  }

  return m;
}

void PoseToRPY(const geometry_msgs::msg::Pose& pose, double* roll, double* pitch, double* yaw) {
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation, q);
  tf2::Matrix3x3 m(q);
  m.getRPY(*roll, *pitch, *yaw);
}

geometry_msgs::msg::Pose PlanarizePose(const geometry_msgs::msg::Pose& in_pose) {
  geometry_msgs::msg::Pose out = in_pose;

  double r = 0.0, p = 0.0, y = 0.0;
  PoseToRPY(in_pose, &r, &p, &y);

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, y);
  q.normalize();

  out.position.z = 0.0;
  out.orientation = tf2::toMsg(q);
  return out;
}

}  // namespace

class HdlGlobalRelocalizationManager : public rclcpp::Node {
 public:
  HdlGlobalRelocalizationManager()
      : Node("hdl_global_relocalization_manager"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    // --------------------
    // Parameters
    // --------------------
    declare_parameter<std::string>("cloud_topic", "/cloud_registered_body");
    declare_parameter<std::string>("query_service", "/query");

    declare_parameter<std::string>("map_frame", "map");
    declare_parameter<std::string>("base_frame", "base_footprint");

    // metric_mode thresholds
    declare_parameter<double>("min_inlier_fraction", 0.10);
    declare_parameter<double>("max_error", 5.0);

    // score_mode thresholds
    declare_parameter<double>("min_score", 50.0);
    declare_parameter<double>("min_score_per_point", 0.05);

    declare_parameter<int>("max_num_candidates", 5);

    declare_parameter<bool>("auto_on_start", true);
    declare_parameter<int>("max_attempts", 30);
    declare_parameter<double>("attempt_period_sec", 0.5);

    // 输出 pose 只保留平面（z=0, roll/pitch=0）
    declare_parameter<bool>("planarize_pose", true);

    // cloud preprocess
    declare_parameter<int>("accumulate_frames", 10);
    declare_parameter<double>("voxel_leaf", 0.2);
    declare_parameter<double>("range_min", 0.6);
    declare_parameter<double>("range_max", 30.0);

    // consensus (在 map->base 上做共识)
    declare_parameter<int>("required_consensus", 3);
    declare_parameter<double>("consensus_xy_tol_m", 0.8);
    declare_parameter<double>("consensus_yaw_tol_deg", 12.0);

    // TF wait
    declare_parameter<double>("tf_timeout_sec", 0.2);

    // initialpose publish
    declare_parameter<std::string>("initialpose_topic", "/initialpose");
    declare_parameter<double>("initialpose_cov_xy", 0.25);
    declare_parameter<double>("initialpose_cov_yaw", 0.0685);

    // --------------------
    // GPS prior parameters
    // --------------------
    declare_parameter<bool>("use_gps_prior", true);
    declare_parameter<std::string>("gps_topic", "/gps/fix");
    declare_parameter<double>("gps_prior_gate_m", 30.0);
    declare_parameter<double>("gps_prior_timeout_sec", 2.0);

    // sigma_xy (meters)
    declare_parameter<double>("gps_max_sigma", 0.5);
    declare_parameter<int>("gps_min_good_streak", 3);

    // 节流日志（ms）
    declare_parameter<int>("gps_log_throttle_ms", 2000);

    // --------------------
    // GPS -> UTM -> local parameters (NEW, critical)
    // --------------------
    // 你离线拟合的 utm_epsg=32651 => zone=51 north=true
    declare_parameter<int>("utm_zone", 51);
    declare_parameter<bool>("utm_north", true);

    // ★ 关键：必须是拟合时 logger 使用的 origin_utm
    // 你给的 CSV 反推出来大约：
    // origin_utm_E ≈ 310311.0961380815
    // origin_utm_N ≈ 3468578.573209409
    declare_parameter<double>("origin_utm_e", 310311.09613808145);
    declare_parameter<double>("origin_utm_n", 3468578.5732094096);

    // 自检阈值：local EN 过大说明 origin 没减/错了，直接禁用 prior
    declare_parameter<double>("max_abs_local_en_m", 200000.0);  // 200km 足够大

    // --------------------
    // BBS search window control
    // --------------------
    declare_parameter<bool>("control_bbs_search_window", true);
    declare_parameter<std::string>("bbs_search_window_topic", "/bbs/search_window");

    declare_parameter<double>("gps_search_window_radius_m", 10.0);

    declare_parameter<double>("default_search_center_x", 0.0);
    declare_parameter<double>("default_search_center_y", 0.0);
    declare_parameter<double>("default_search_radius_m", 60.0);

    declare_parameter<double>("bbs_pub_min_interval_sec", 2.0);
    declare_parameter<double>("bbs_pub_min_move_m", 3.0);

    declare_parameter<bool>("bbs_publish_default_on_start", true);

    // --------------------
    // Read params
    // --------------------
    cloud_topic_ = get_parameter("cloud_topic").as_string();
    query_service_ = get_parameter("query_service").as_string();

    map_frame_ = get_parameter("map_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();

    max_num_candidates_ = static_cast<int>(get_parameter("max_num_candidates").as_int());

    min_inlier_fraction_ = get_parameter("min_inlier_fraction").as_double();
    max_error_ = get_parameter("max_error").as_double();

    min_score_ = get_parameter("min_score").as_double();
    min_score_per_point_ = get_parameter("min_score_per_point").as_double();

    auto_on_start_ = get_parameter("auto_on_start").as_bool();
    max_attempts_ = static_cast<int>(get_parameter("max_attempts").as_int());
    attempt_period_sec_ = get_parameter("attempt_period_sec").as_double();

    planarize_pose_ = get_parameter("planarize_pose").as_bool();

    accumulate_frames_ = std::max(1, static_cast<int>(get_parameter("accumulate_frames").as_int()));
    voxel_leaf_ = get_parameter("voxel_leaf").as_double();
    range_min_ = get_parameter("range_min").as_double();
    range_max_ = get_parameter("range_max").as_double();

    required_consensus_ =
        std::max(1, static_cast<int>(get_parameter("required_consensus").as_int()));
    consensus_xy_tol_m_ = get_parameter("consensus_xy_tol_m").as_double();
    consensus_yaw_tol_deg_ = get_parameter("consensus_yaw_tol_deg").as_double();

    tf_timeout_sec_ = get_parameter("tf_timeout_sec").as_double();

    initialpose_topic_ = get_parameter("initialpose_topic").as_string();
    cov_xy_ = get_parameter("initialpose_cov_xy").as_double();
    cov_yaw_ = get_parameter("initialpose_cov_yaw").as_double();

    use_gps_prior_ = get_parameter("use_gps_prior").as_bool();
    gps_topic_ = get_parameter("gps_topic").as_string();
    gps_prior_gate_m_ = get_parameter("gps_prior_gate_m").as_double();
    gps_prior_timeout_sec_ = get_parameter("gps_prior_timeout_sec").as_double();
    gps_max_sigma_ = get_parameter("gps_max_sigma").as_double();
    gps_min_good_streak_ = static_cast<int>(get_parameter("gps_min_good_streak").as_int());

    gps_log_throttle_ms_ =
        static_cast<int>(std::max<int64_t>(0, get_parameter("gps_log_throttle_ms").as_int()));

    utm_zone_ = static_cast<int>(get_parameter("utm_zone").as_int());
    utm_north_ = get_parameter("utm_north").as_bool();
    origin_utm_e_ = get_parameter("origin_utm_e").as_double();
    origin_utm_n_ = get_parameter("origin_utm_n").as_double();
    max_abs_local_en_m_ = get_parameter("max_abs_local_en_m").as_double();

    // BBS params
    control_bbs_search_window_ = get_parameter("control_bbs_search_window").as_bool();
    bbs_search_window_topic_ = get_parameter("bbs_search_window_topic").as_string();
    gps_search_window_radius_m_ = get_parameter("gps_search_window_radius_m").as_double();
    default_search_center_x_ = get_parameter("default_search_center_x").as_double();
    default_search_center_y_ = get_parameter("default_search_center_y").as_double();
    default_search_radius_m_ = get_parameter("default_search_radius_m").as_double();
    bbs_pub_min_interval_sec_ = get_parameter("bbs_pub_min_interval_sec").as_double();
    bbs_pub_min_move_m_ = get_parameter("bbs_pub_min_move_m").as_double();
    bbs_publish_default_on_start_ = get_parameter("bbs_publish_default_on_start").as_bool();

    // --------------------
    // ROS interfaces
    // --------------------
    query_client_ = create_client<QuerySrv>(query_service_);

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(cloud_mutex_);
          cloud_queue_.push_back(msg);
          while (static_cast<int>(cloud_queue_.size()) >
                 std::max(50, accumulate_frames_ * 3)) {
            cloud_queue_.pop_front();
          }
        });

    initialpose_pub_ =
        create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(initialpose_topic_, 10);

    // /bbs/search_window publisher
    if (control_bbs_search_window_) {
      bbs_search_window_pub_ =
          create_publisher<std_msgs::msg::Float64MultiArray>(bbs_search_window_topic_, 10);

      if (bbs_publish_default_on_start_) {
        publishBbsSearchWindow(default_search_center_x_, default_search_center_y_,
                               default_search_radius_m_, "startup_default");
        last_bbs_mode_ = BbsMode::kDefault;
      }

      RCLCPP_INFO(get_logger(),
                  "BBS window control enabled. topic=%s gps_r=%.1f default=(%.3f,%.3f,r=%.1f) "
                  "min_interval=%.2fs min_move=%.2fm",
                  bbs_search_window_topic_.c_str(), gps_search_window_radius_m_,
                  default_search_center_x_, default_search_center_y_, default_search_radius_m_,
                  bbs_pub_min_interval_sec_, bbs_pub_min_move_m_);
    } else {
      RCLCPP_INFO(get_logger(), "BBS window control disabled.");
    }

    if (use_gps_prior_) {
      gps_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
          gps_topic_, rclcpp::SensorDataQoS(),
          std::bind(&HdlGlobalRelocalizationManager::onGpsFix, this, std::placeholders::_1));

      RCLCPP_INFO(get_logger(),
                  "GPS prior enabled. Topic=%s gate=%.1fm sigma_max=%.3f streak=%d timeout=%.1fs",
                  gps_topic_.c_str(), gps_prior_gate_m_, gps_max_sigma_, gps_min_good_streak_,
                  gps_prior_timeout_sec_);

      RCLCPP_INFO(get_logger(),
                  "GPS->UTM config: zone=%d north=%d origin_utm=(%.3f,%.3f) max_abs_local=%.1f",
                  utm_zone_, static_cast<int>(utm_north_), origin_utm_e_, origin_utm_n_,
                  max_abs_local_en_m_);
    } else {
      RCLCPP_INFO(get_logger(), "GPS prior disabled.");
    }

    if (auto_on_start_) {
      attempt_timer_ = create_wall_timer(
          std::chrono::milliseconds(static_cast<int>(attempt_period_sec_ * 1000.0)),
          std::bind(&HdlGlobalRelocalizationManager::tryRelocalizeOnce, this));
    }

    RCLCPP_INFO(
        get_logger(),
        "Reloc manager started. cloud_topic=%s query_service=%s base_frame=%s accumulate_frames=%d required_consensus=%d",
        cloud_topic_.c_str(), query_service_.c_str(), base_frame_.c_str(),
        accumulate_frames_, required_consensus_);

    RCLCPP_INFO(
        get_logger(),
        "Thresholds: metric_mode(min_inlier=%.3f max_error=%.3f), score_mode(min_score=%.3f min_spp=%.6f)",
        min_inlier_fraction_, max_error_, min_score_, min_score_per_point_);

    RCLCPP_INFO(
        get_logger(),
        "Will publish initial pose once on topic=%s (frame=%s), planarize=%s",
        initialpose_topic_.c_str(), map_frame_.c_str(), planarize_pose_ ? "true" : "false");
  }

 private:
  // --------------------
  // BBS search window helpers
  // --------------------
  enum class BbsMode : uint8_t { kUnknown = 0, kDefault = 1, kGps = 2 };

  void publishBbsSearchWindow(double cx, double cy, double r, const char* reason) {
    if (!control_bbs_search_window_ || !bbs_search_window_pub_) return;
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(r) || r <= 0.0) return;

    std_msgs::msg::Float64MultiArray msg;
    msg.data = {cx, cy, r};
    bbs_search_window_pub_->publish(msg);

    last_bbs_pub_time_ = this->now();
    last_bbs_center_x_ = cx;
    last_bbs_center_y_ = cy;
    last_bbs_radius_m_ = r;

    RCLCPP_INFO(get_logger(), "Publish /bbs/search_window (%s): center=(%.3f,%.3f) r=%.2f",
                reason, cx, cy, r);
  }

  bool bbsPublishAllowed(double cx, double cy, BbsMode target_mode) const {
    const rclcpp::Time now = this->now();

    // 模式切换：立即允许发布
    if (target_mode != last_bbs_mode_) return true;

    // 时间节流
    const double dt = (now - last_bbs_pub_time_).seconds();
    if (dt >= bbs_pub_min_interval_sec_) return true;

    // 位移触发
    const double dx = cx - last_bbs_center_x_;
    const double dy = cy - last_bbs_center_y_;
    const double dist = std::sqrt(dx * dx + dy * dy);
    return (dist >= bbs_pub_min_move_m_);
  }

  void switchBbsToDefaultIfNeeded(const char* reason) {
    if (!control_bbs_search_window_) return;

    const double cx = default_search_center_x_;
    const double cy = default_search_center_y_;
    const double r = default_search_radius_m_;

    if (bbsPublishAllowed(cx, cy, BbsMode::kDefault)) {
      publishBbsSearchWindow(cx, cy, r, reason);
      last_bbs_mode_ = BbsMode::kDefault;
    }
  }

  void updateBbsFromGpsPrior(double prior_x, double prior_y) {
    if (!control_bbs_search_window_) return;

    const double r = gps_search_window_radius_m_;
    if (bbsPublishAllowed(prior_x, prior_y, BbsMode::kGps)) {
      publishBbsSearchWindow(prior_x, prior_y, r, "gps_good");
      last_bbs_mode_ = BbsMode::kGps;
    }
  }

  void updateBbsWindowByGpsAvailability() {
    if (!control_bbs_search_window_) return;

    double px = 0.0;
    double py = 0.0;
    const bool has_prior = getGpsPrior(&px, &py);

    if (has_prior) {
      updateBbsFromGpsPrior(px, py);
    } else {
      switchBbsToDefaultIfNeeded("gps_not_ready_or_stale");
    }
  }

  // --------------------
  // GPS helpers
  // --------------------
  void setGpsNotReadyLocked(const char* reason) {
    const bool was_ready = gps_prior_ready_;
    gps_prior_ready_ = false;

    if (was_ready) {
      last_prior_ready_logged_ = false;
      RCLCPP_INFO(get_logger(), "GPS prior became NOT READY (%s).", reason);
    }

    if (was_ready) {
      switchBbsToDefaultIfNeeded("gps_bad_restore_default");
    }
  }

  bool gpsToUtm(double lat, double lon, double* utm_e, double* utm_n,
                int* zone_out, bool* north_out) const {
    if (!utm_e || !utm_n || !zone_out || !north_out) return false;
    if (!std::isfinite(lat) || !std::isfinite(lon)) return false;

    try {
      int zone = 0;
      bool northp = true;
      double x = 0.0, y = 0.0;
      // GeographicLib: lat, lon -> UTM/UPS
      GeographicLib::UTMUPS::Forward(lat, lon, zone, northp, x, y);

      *utm_e = x;
      *utm_n = y;
      *zone_out = zone;
      *north_out = northp;
      return true;
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "UTM conversion failed: %s", e.what());
      return false;
    }
  }

  void onGpsFix(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
    if (!msg) return;

    const int64_t throttle_ms = static_cast<int64_t>(gps_log_throttle_ms_);

    // 1) 必须有 fix
    if (msg->status.status < 0) {
      gps_good_streak_ = 0;
      {
        std::lock_guard<std::mutex> lock(gps_mutex_);
        setGpsNotReadyLocked("invalid fix status");
      }
      if (throttle_ms > 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), throttle_ms,
                             "GPS status invalid (%d).", msg->status.status);
      } else {
        RCLCPP_WARN(get_logger(), "GPS status invalid (%d).", msg->status.status);
      }
      return;
    }

    // 2) cov -> sigma_xy
    if (msg->position_covariance.size() != 9) {
      gps_good_streak_ = 0;
      {
        std::lock_guard<std::mutex> lock(gps_mutex_);
        setGpsNotReadyLocked("invalid covariance size");
      }
      if (throttle_ms > 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), throttle_ms,
                             "GPS covariance size invalid (size=%zu).",
                             msg->position_covariance.size());
      } else {
        RCLCPP_WARN(get_logger(), "GPS covariance size invalid (size=%zu).",
                    msg->position_covariance.size());
      }
      return;
    }

    const double covx = msg->position_covariance[0];
    const double covy = msg->position_covariance[4];

    if (!std::isfinite(covx) || !std::isfinite(covy) || covx <= 0.0 || covy <= 0.0) {
      gps_good_streak_ = 0;
      {
        std::lock_guard<std::mutex> lock(gps_mutex_);
        setGpsNotReadyLocked("invalid covariance values");
      }
      if (throttle_ms > 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), throttle_ms,
                             "GPS covariance invalid (covx=%.6f covy=%.6f).", covx, covy);
      } else {
        RCLCPP_WARN(get_logger(), "GPS covariance invalid (covx=%.6f covy=%.6f).", covx, covy);
      }
      return;
    }

    const double sigma_xy = std::sqrt(std::max(covx, covy));
    const bool sigma_ok = (sigma_xy <= gps_max_sigma_);

    if (sigma_ok != last_sigma_ok_) {
      RCLCPP_INFO(get_logger(),
                  "GPS sigma state changed: ok=%d sigma_xy=%.3f threshold=%.3f",
                  static_cast<int>(sigma_ok), sigma_xy, gps_max_sigma_);
      last_sigma_ok_ = sigma_ok;
    } else if (throttle_ms > 0) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), throttle_ms,
                           "GPS sigma_xy=%.3f (threshold=%.3f) ok=%d streak=%d/%d",
                           sigma_xy, gps_max_sigma_, static_cast<int>(sigma_ok),
                           gps_good_streak_, gps_min_good_streak_);
    }

    // sigma 不合格：立刻 NOT READY
    if (!sigma_ok) {
      gps_good_streak_ = 0;
      {
        std::lock_guard<std::mutex> lock(gps_mutex_);
        setGpsNotReadyLocked("sigma too large");
      }
      return;
    }

    // 3) 连续 good streak
    gps_good_streak_++;
    if (gps_good_streak_ < gps_min_good_streak_) {
      std::lock_guard<std::mutex> lock(gps_mutex_);
      setGpsNotReadyLocked("streak not enough yet");
      return;
    }

    // 4) lat/lon -> UTM
    double utm_e = 0.0, utm_n = 0.0;
    int zone = 0;
    bool northp = true;
    if (!gpsToUtm(msg->latitude, msg->longitude, &utm_e, &utm_n, &zone, &northp)) {
      gps_good_streak_ = 0;
      {
        std::lock_guard<std::mutex> lock(gps_mutex_);
        setGpsNotReadyLocked("utm conversion failed");
      }
      return;
    }

    // 5) zone 校验：防止 epsg/zone 用错（典型错误：32650/32651 搞反）
    if (zone != utm_zone_ || northp != utm_north_) {
      if (throttle_ms > 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), throttle_ms,
                             "UTM zone mismatch: got(zone=%d north=%d) expected(zone=%d north=%d). "
                             "Check utm_epsg / lon / config.",
                             zone, static_cast<int>(northp), utm_zone_, static_cast<int>(utm_north_));
      } else {
        RCLCPP_WARN(get_logger(),
                    "UTM zone mismatch: got(zone=%d north=%d) expected(zone=%d north=%d).",
                    zone, static_cast<int>(northp), utm_zone_, static_cast<int>(utm_north_));
      }
      // 这里不强行 return，因为有些设备经常抖一两次；但如果你确定不会跨 zone，可以改成 return
    }

    // 6) local = UTM - origin_utm （★关键）
    const double e_local = utm_e - origin_utm_e_;
    const double n_local = utm_n - origin_utm_n_;

    // 自检：local 太大，说明 origin 没减/错了，直接禁用 prior，避免“百万级 map_xy”
    if (!std::isfinite(e_local) || !std::isfinite(n_local) ||
        std::abs(e_local) > max_abs_local_en_m_ || std::abs(n_local) > max_abs_local_en_m_) {
      gps_good_streak_ = 0;
      {
        std::lock_guard<std::mutex> lock(gps_mutex_);
        setGpsNotReadyLocked("local EN out of range (origin wrong?)");
      }
      RCLCPP_ERROR(get_logger(),
                   "GPS local EN out of range: utm=(%.3f,%.3f) origin=(%.3f,%.3f) local=(%.3f,%.3f). "
                   "This usually means origin_utm is wrong or not subtracted.",
                   utm_e, utm_n, origin_utm_e_, origin_utm_n_, e_local, n_local);
      return;
    }

    // 7) local(ENU-like: E,N) -> map_xy（离线拟合）
    // map_xy = A * [E_local, N_local] + t
    const double px = gps_to_map_a11_ * e_local + gps_to_map_a12_ * n_local + gps_to_map_tx_;
    const double py = gps_to_map_a21_ * e_local + gps_to_map_a22_ * n_local + gps_to_map_ty_;

    bool became_ready = false;
    {
      std::lock_guard<std::mutex> lock(gps_mutex_);
      became_ready = (!gps_prior_ready_);
      gps_prior_ready_ = true;
      gps_prior_x_ = px;
      gps_prior_y_ = py;
      gps_prior_time_ = this->now();
    }

    if (became_ready && !last_prior_ready_logged_) {
      RCLCPP_INFO(get_logger(), "GPS prior became READY (streak %d/%d).",
                  gps_good_streak_, gps_min_good_streak_);
      last_prior_ready_logged_ = true;
    }

    if (throttle_ms > 0) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), throttle_ms,
                           "GPS prior updated: utm(zone=%d north=%d)=(%.3f,%.3f) "
                           "local=(%.3f,%.3f) map_xy=(%.3f,%.3f) sigma_xy=%.3f",
                           zone, static_cast<int>(northp), utm_e, utm_n,
                           e_local, n_local, px, py, sigma_xy);
    }

    // GPS 好时：推送小窗口（tryRelocalizeOnce 前也会兜底同步）
    updateBbsFromGpsPrior(px, py);
  }

  bool getGpsPrior(double* px, double* py) const {
    if (!use_gps_prior_) return false;

    std::lock_guard<std::mutex> lock(gps_mutex_);
    if (!gps_prior_ready_) return false;

    const double age = (this->now() - gps_prior_time_).seconds();
    if (age > gps_prior_timeout_sec_) return false;

    *px = gps_prior_x_;
    *py = gps_prior_y_;
    return true;
  }

  // --------------------
  // Main relocalization flow
  // --------------------
  void tryRelocalizeOnce() {
    if (solved_) {
      if (attempt_timer_) attempt_timer_->cancel();
      return;
    }
    if (query_in_flight_.load()) return;

    // 每次 query 前同步一次 BBS window，确保 stale/断流时能恢复默认窗口
    updateBbsWindowByGpsAvailability();

    attempts_++;
    if (attempts_ > max_attempts_) {
      RCLCPP_WARN(get_logger(), "Reached max_attempts=%d, stop trying.", max_attempts_);
      if (attempt_timer_) attempt_timer_->cancel();
      return;
    }

    if (!query_client_->wait_for_service(0s)) {
      RCLCPP_INFO(get_logger(), "Waiting for query service: %s", query_service_.c_str());
      return;
    }

    // Fetch latest N frames
    std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr> frames;
    frames.reserve(static_cast<size_t>(accumulate_frames_));

    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      if (cloud_queue_.empty()) {
        RCLCPP_INFO(get_logger(), "Waiting for cloud on topic: %s", cloud_topic_.c_str());
        return;
      }

      const int n = std::min(accumulate_frames_, static_cast<int>(cloud_queue_.size()));
      for (int i = 0; i < n; i++) {
        frames.push_back(cloud_queue_[cloud_queue_.size() - 1 - i]);  // newest first
      }
    }

    query_stamp_ = frames.front()->header.stamp;
    has_query_stamp_ = true;

    sensor_msgs::msg::PointCloud2 cloud_in_base;
    if (!buildAccumulatedCloudInBase(frames, &cloud_in_base)) return;

    auto req = std::make_shared<QuerySrv::Request>();
    req->max_num_candidates = static_cast<int64_t>(max_num_candidates_);
    req->cloud = cloud_in_base;
    last_query_points_.store(req->cloud.width);

    RCLCPP_INFO(get_logger(), "Calling %s (attempt %d/%d), cloud frame=%s points=%u",
                query_service_.c_str(), attempts_, max_attempts_,
                req->cloud.header.frame_id.c_str(), req->cloud.width);

    query_in_flight_.store(true);

    query_client_->async_send_request(
        req, [this](rclcpp::Client<QuerySrv>::SharedFuture future) {
          query_in_flight_.store(false);
          const auto resp = future.get();
          handleQueryResponse(resp);
        });
  }

  bool buildAccumulatedCloudInBase(
      const std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr>& frames,
      sensor_msgs::msg::PointCloud2* out_cloud) {
    if (!out_cloud || frames.empty()) return false;

    const auto timeout = tf2::durationFromSec(tf_timeout_sec_);

    std::vector<sensor_msgs::msg::PointCloud2> transformed;
    transformed.reserve(frames.size());

    for (const auto& f : frames) {
      if (!f) continue;

      const std::string src_frame = f->header.frame_id.empty() ? base_frame_ : f->header.frame_id;
      const auto tf_time = tf2_ros::fromMsg(f->header.stamp);

      if (!tf_buffer_.canTransform(base_frame_, src_frame, tf_time, timeout)) {
        if (!tf_buffer_.canTransform(base_frame_, src_frame, tf2::TimePointZero, timeout)) {
          RCLCPP_WARN(get_logger(),
                      "TF not ready (%s <- %s). If '%s' frame doesn't exist, publish a static TF.",
                      base_frame_.c_str(), src_frame.c_str(), src_frame.c_str());
          return false;
        }
      }

      try {
        sensor_msgs::msg::PointCloud2 tmp;
        tf_buffer_.transform(*f, tmp, base_frame_, timeout);
        tmp.header.frame_id = base_frame_;
        transformed.push_back(std::move(tmp));
      } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(get_logger(), "Transform cloud failed: %s", ex.what());
        return false;
      }
    }

    if (transformed.empty()) {
      RCLCPP_WARN(get_logger(), "No transformed clouds available.");
      return false;
    }

    // merge + range filter + voxel(optional)
    std::vector<std::array<float, 3>> points;
    points.reserve(200000);

    for (const auto& c : transformed) {
      if (c.width == 0) continue;

      try {
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(c, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(c, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(c, "z");

        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
          const float x = *iter_x;
          const float y = *iter_y;
          const float z = *iter_z;

          if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

          const double r = std::sqrt(static_cast<double>(x) * x +
                                     static_cast<double>(y) * y +
                                     static_cast<double>(z) * z);

          if (r < range_min_ || r > range_max_) continue;
          points.push_back({x, y, z});
        }
      } catch (const std::runtime_error& e) {
        RCLCPP_ERROR(get_logger(), "PointCloud2 missing xyz fields: %s", e.what());
        return false;
      }
    }

    if (points.empty()) {
      RCLCPP_WARN(get_logger(), "All points filtered out (range/invalid).");
      return false;
    }

    std::vector<std::array<float, 3>> ds_points;
    if (voxel_leaf_ > 1e-6) {
      ds_points.reserve(points.size() / 3);
      std::unordered_set<uint64_t> used;
      used.reserve(points.size());

      const double inv = 1.0 / voxel_leaf_;
      for (const auto& p : points) {
        const int ix = static_cast<int>(std::floor(p[0] * inv));
        const int iy = static_cast<int>(std::floor(p[1] * inv));
        const int iz = static_cast<int>(std::floor(p[2] * inv));
        const uint64_t key = HashVoxelKey(ix, iy, iz);
        if (used.find(key) != used.end()) continue;
        used.insert(key);
        ds_points.push_back(p);
      }
    } else {
      ds_points = std::move(points);
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = base_frame_;

    const rclcpp::Time stamp = has_query_stamp_ ? rclcpp::Time(query_stamp_) : this->now();
    cloud.header.stamp = stamp;

    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(ds_points.size());
    cloud.is_dense = false;

    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(ds_points.size());

    sensor_msgs::PointCloud2Iterator<float> out_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(cloud, "z");

    for (const auto& p : ds_points) {
      *out_x = p[0];
      *out_y = p[1];
      *out_z = p[2];
      ++out_x;
      ++out_y;
      ++out_z;
    }

    *out_cloud = std::move(cloud);
    return true;
  }

  void handleQueryResponse(const QuerySrv::Response::SharedPtr resp) {
    if (!resp) {
      RCLCPP_WARN(get_logger(), "Query response is null.");
      return;
    }
    if (resp->poses.empty()) {
      RCLCPP_WARN(get_logger(), "Query returned 0 poses.");
      return;
    }

    // Select best candidate
    int best_idx = -1;
    CandidateMetric best_metric;
    bool best_valid = false;

    for (size_t i = 0; i < resp->poses.size(); i++) {
      const CandidateMetric cur = ParseCandidateMetric(*resp, i);

      if (!best_valid) {
        best_metric = cur;
        best_idx = static_cast<int>(i);
        best_valid = true;
        continue;
      }

      // Prefer metric_mode
      if (cur.metric_mode && !best_metric.metric_mode) {
        best_metric = cur;
        best_idx = static_cast<int>(i);
        continue;
      }
      if (!cur.metric_mode && best_metric.metric_mode) continue;

      if (cur.metric_mode) {
        if (cur.inlier > best_metric.inlier ||
            (std::abs(cur.inlier - best_metric.inlier) < 1e-12 &&
             cur.error < best_metric.error)) {
          best_metric = cur;
          best_idx = static_cast<int>(i);
        }
      } else {
        if (cur.score > best_metric.score) {
          best_metric = cur;
          best_idx = static_cast<int>(i);
        }
      }
    }

    if (best_idx < 0 || !best_valid) {
      RCLCPP_WARN(get_logger(), "No valid candidate selected.");
      return;
    }

    const uint32_t pts = std::max<uint32_t>(1, last_query_points_.load());
    const double spp = best_metric.score / static_cast<double>(pts);

    // 先做 LiDAR 结果自身阈值判断
    if (best_metric.metric_mode) {
      RCLCPP_INFO(get_logger(),
                  "Best(metric_mode): idx=%d inlier=%.6f error=%.6f (min_inlier=%.3f max_error=%.3f)",
                  best_idx, best_metric.inlier, best_metric.error,
                  min_inlier_fraction_, max_error_);

      if (best_metric.inlier < min_inlier_fraction_ || best_metric.error > max_error_) {
        RCLCPP_WARN(get_logger(),
                    "Best candidate rejected(metric_mode). inlier=%.6f error=%.6f",
                    best_metric.inlier, best_metric.error);
        return;
      }
    } else {
      RCLCPP_INFO(get_logger(),
                  "Best(score_mode): idx=%d score=%.3f points=%u score_per_point=%.6f (min_score=%.3f min_spp=%.6f)",
                  best_idx, best_metric.score, pts, spp, min_score_, min_score_per_point_);

      if (!std::isfinite(best_metric.score) || best_metric.score < min_score_ ||
          spp < min_score_per_point_) {
        RCLCPP_WARN(get_logger(),
                    "Best candidate rejected(score_mode). score=%.3f spp=%.6f",
                    best_metric.score, spp);
        return;
      }
    }

    // 取 pose（输入 cloud 已在 base_frame，服务输出可视为 T_map_base）
    geometry_msgs::msg::Pose map_to_base_pose = resp->poses[best_idx];
    if (planarize_pose_) map_to_base_pose = PlanarizePose(map_to_base_pose);

    // GPS gate：只有 prior READY 且未过期才启用；否则完全不影响后续
    if (use_gps_prior_) {
      double prior_x = 0.0;
      double prior_y = 0.0;
      const bool has_prior = getGpsPrior(&prior_x, &prior_y);

      if (has_prior) {
        const double dx = map_to_base_pose.position.x - prior_x;
        const double dy = map_to_base_pose.position.y - prior_y;
        const double dist = std::sqrt(dx * dx + dy * dy);

        if (dist > gps_prior_gate_m_) {
          RCLCPP_WARN(get_logger(),
                      "Best candidate rejected by GPS gate: dist=%.3f > gate=%.3f (prior=(%.3f,%.3f))",
                      dist, gps_prior_gate_m_, prior_x, prior_y);
          return;
        }

        RCLCPP_INFO(get_logger(),
                    "GPS gate passed: dist=%.3f <= gate=%.3f (prior=(%.3f,%.3f))",
                    dist, gps_prior_gate_m_, prior_x, prior_y);
      } else {
        const int64_t throttle_ms = static_cast<int64_t>(gps_log_throttle_ms_);
        if (throttle_ms > 0) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), throttle_ms,
                               "GPS prior not used (disabled/not-ready/stale). Using LiDAR only.");
        }
      }
    }

    // 共识
    if (!updateConsensusAndCheck(map_to_base_pose)) {
      RCLCPP_WARN(get_logger(), "Candidate accepted but not enough consensus yet (%d/%d).",
                  consensus_count_, required_consensus_);
      return;
    }

    publishInitialPoseOnce(map_to_base_pose);

    solved_ = true;
    if (attempt_timer_) attempt_timer_->cancel();

    double r = 0.0, p = 0.0, y = 0.0;
    PoseToRPY(map_to_base_pose, &r, &p, &y);

    RCLCPP_INFO(
        get_logger(),
        "Relocalization SUCCESS -> published /initialpose (%s in %s): init_pose=[%.3f %.3f %.3f %.4f %.4f %.4f]",
        base_frame_.c_str(), map_frame_.c_str(),
        map_to_base_pose.position.x, map_to_base_pose.position.y, map_to_base_pose.position.z,
        r, p, y);
  }

  bool updateConsensusAndCheck(const geometry_msgs::msg::Pose& candidate_map_base) {
    const double cx = candidate_map_base.position.x;
    const double cy = candidate_map_base.position.y;

    double r = 0.0, p = 0.0, y = 0.0;
    PoseToRPY(candidate_map_base, &r, &p, &y);
    const double cyaw = y;

    if (!has_last_candidate_) {
      last_candidate_x_ = cx;
      last_candidate_y_ = cy;
      last_candidate_yaw_ = cyaw;
      consensus_count_ = 1;
      has_last_candidate_ = true;
      return (consensus_count_ >= required_consensus_);
    }

    const double dx = cx - last_candidate_x_;
    const double dy = cy - last_candidate_y_;
    const double dxy = std::sqrt(dx * dx + dy * dy);

    const double dyaw = std::abs(NormalizeAngleRad(cyaw - last_candidate_yaw_));
    const double yaw_tol = consensus_yaw_tol_deg_ * M_PI / 180.0;

    if (dxy <= consensus_xy_tol_m_ && dyaw <= yaw_tol) {
      consensus_count_++;
    } else {
      last_candidate_x_ = cx;
      last_candidate_y_ = cy;
      last_candidate_yaw_ = cyaw;
      consensus_count_ = 1;
    }

    return (consensus_count_ >= required_consensus_);
  }

  void publishInitialPoseOnce(const geometry_msgs::msg::Pose& map_to_base_pose) {
    if (initialpose_published_) return;

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_;
    msg.pose.pose = map_to_base_pose;

    for (double& v : msg.pose.covariance) v = 0.0;
    msg.pose.covariance[0] = cov_xy_;    // x
    msg.pose.covariance[7] = cov_xy_;    // y
    msg.pose.covariance[35] = cov_yaw_;  // yaw

    initialpose_pub_->publish(msg);
    initialpose_published_ = true;
  }

 private:
  // Parameters
  std::string cloud_topic_;
  std::string query_service_;
  std::string map_frame_;
  std::string base_frame_;

  int max_num_candidates_{5};

  // metric_mode thresholds
  double min_inlier_fraction_{0.10};
  double max_error_{5.0};

  // score_mode thresholds
  double min_score_{50.0};
  double min_score_per_point_{0.05};

  bool auto_on_start_{true};
  int max_attempts_{30};
  double attempt_period_sec_{0.5};

  bool planarize_pose_{true};

  int accumulate_frames_{1};
  double voxel_leaf_{0.0};
  double range_min_{0.3};
  double range_max_{50.0};

  int required_consensus_{1};
  double consensus_xy_tol_m_{0.8};
  double consensus_yaw_tol_deg_{12.0};

  double tf_timeout_sec_{0.2};

  std::string initialpose_topic_{"/initialpose"};
  double cov_xy_{0.25};
  double cov_yaw_{0.0685};

  // GPS parameters
  bool use_gps_prior_{false};
  std::string gps_topic_;
  double gps_prior_gate_m_{30.0};
  double gps_prior_timeout_sec_{2.0};
  double gps_max_sigma_{0.5};
  int gps_min_good_streak_{3};
  int gps_log_throttle_ms_{2000};

  // UTM/origin (NEW)
  int utm_zone_{51};
  bool utm_north_{true};
  double origin_utm_e_{0.0};
  double origin_utm_n_{0.0};
  double max_abs_local_en_m_{200000.0};

  // 离线拟合：map_xy = A * [E_local, N_local] + t
  const double gps_to_map_a11_{0.058018265397942775};
  const double gps_to_map_a12_{0.9983155217065466};
  const double gps_to_map_a21_{-0.9983155217065464};
  const double gps_to_map_a22_{0.05801826539794278};
  const double gps_to_map_tx_{11.430456903011383};
  const double gps_to_map_ty_{35.90366305303303};

  // GPS state
  bool gps_prior_ready_{false};
  double gps_prior_x_{0.0};
  double gps_prior_y_{0.0};
  rclcpp::Time gps_prior_time_{0, 0, RCL_ROS_TIME};
  int gps_good_streak_{0};
  mutable std::mutex gps_mutex_;

  // 日志状态
  bool last_sigma_ok_{false};
  bool last_prior_ready_logged_{false};

  // State
  int attempts_{0};
  bool solved_{false};
  std::atomic_bool query_in_flight_{false};
  std::atomic<uint32_t> last_query_points_{0};

  bool initialpose_published_{false};

  // Consensus
  bool has_last_candidate_{false};
  double last_candidate_x_{0.0};
  double last_candidate_y_{0.0};
  double last_candidate_yaw_{0.0};
  int consensus_count_{0};

  // Cloud cache
  std::mutex cloud_mutex_;
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> cloud_queue_;

  // Query stamp
  builtin_interfaces::msg::Time query_stamp_;
  bool has_query_stamp_{false};

  // ROS
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Client<QuerySrv>::SharedPtr query_client_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_pub_;
  rclcpp::TimerBase::SharedPtr attempt_timer_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // BBS window state
  bool control_bbs_search_window_{true};
  std::string bbs_search_window_topic_{"/bbs/search_window"};
  double gps_search_window_radius_m_{20.0};
  double default_search_center_x_{0.0};
  double default_search_center_y_{0.0};
  double default_search_radius_m_{60.0};
  double bbs_pub_min_interval_sec_{0.5};
  double bbs_pub_min_move_m_{1.0};
  bool bbs_publish_default_on_start_{true};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr bbs_search_window_pub_;

  BbsMode last_bbs_mode_{BbsMode::kUnknown};
  rclcpp::Time last_bbs_pub_time_{0, 0, RCL_ROS_TIME};
  double last_bbs_center_x_{0.0};
  double last_bbs_center_y_{0.0};
  double last_bbs_radius_m_{0.0};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HdlGlobalRelocalizationManager>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
