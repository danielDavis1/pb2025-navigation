// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
#define SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "pcl/io/pcd_io.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace small_gicp_relocalization
{

class SmallGicpRelocalizationNode : public rclcpp::Node
{
public:
  explicit SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options);

private:
  void registeredPcdCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void loadGlobalMap(const std::string & file_name);
  void performRegistration();
  void publishTransform();
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;

  int num_threads_;
  int num_neighbors_;
  float global_leaf_size_;
  float registered_leaf_size_;
  float max_dist_sq_;
  std::vector<double> init_pose_;

  std::string map_frame_;
  std::string odom_frame_;
  std::string prior_pcd_file_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string lidar_frame_;
  std::string current_scan_frame_id_;
  std::string input_cloud_topic_;
  rclcpp::Time last_scan_time_;
  Eigen::Isometry3d result_t_;
  Eigen::Isometry3d previous_result_t_;

  std::mutex cloud_mutex_;
  std::mutex result_mutex_;
  bool planar_mode_, lock_z_, lock_roll_pitch_, enable_smoothing_;
  bool publish_tf_{true};  // 是否发布 map->odom TF

  double alpha_translation_, alpha_rotation_, max_translation_jump_, max_yaw_jump_deg_, tf_lookup_timeout_sec_;


  pcl::PointCloud<pcl::PointXYZ>::Ptr global_map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr registered_scan_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr target_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr source_;

  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> target_tree_;
  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> source_tree_;
  std::shared_ptr<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>
    register_;

  rclcpp::TimerBase::SharedPtr transform_timer_;
  rclcpp::TimerBase::SharedPtr register_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  geometry_msgs::msg::TransformStamped lookupTfClamped(
    const std::string & target_frame,
    const std::string & source_frame,
    const rclcpp::Time & requested_time,
    const rclcpp::Duration & timeout,
    bool * used_fallback_latest);

  bool has_scan_{false};

  rclcpp::Time last_init_pose_time_;
  double reloc_grace_sec_{2.0};
  double grace_max_translation_jump_{10.0};
  double grace_max_yaw_jump_deg_{180.0};
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_

// Copyright 2025 Lihan Chen
// Licensed under the Apache License, Version 2.0

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pcl/common/transforms.h"
#include "pcl/io/pcd_io.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace small_gicp_relocalization
{

namespace
{

double NormalizeAngleRad(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

double YawFromRotation(const Eigen::Matrix3d & r)
{
  const double yaw = std::atan2(r(1, 0), r(0, 0));
  return NormalizeAngleRad(yaw);
}

Eigen::Isometry3d PlanarizeIsometry(
  const Eigen::Isometry3d & t_in,
  bool lock_z,
  bool /*lock_roll_pitch*/)
{
  // 平面化：锁 z，锁 roll/pitch（仅保留 yaw）
  Eigen::Isometry3d t = t_in;

  Eigen::Vector3d trans = t.translation();
  if (lock_z) {
    trans.z() = 0.0;
  }

  const double yaw = YawFromRotation(t.rotation());
  Eigen::Matrix3d r = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  t.setIdentity();
  t.translation() = trans;
  t.linear() = r;
  return t;
}

Eigen::Isometry3d LowPassFilterIsometry(
  const Eigen::Isometry3d & prev,
  const Eigen::Isometry3d & cur,
  double alpha_trans,
  double alpha_rot)
{
  const double a_t = std::clamp(alpha_trans, 0.0, 1.0);
  const double a_r = std::clamp(alpha_rot, 0.0, 1.0);

  const Eigen::Vector3d out_t = (1.0 - a_t) * prev.translation() + a_t * cur.translation();

  Eigen::Quaterniond q_prev(prev.rotation());
  Eigen::Quaterniond q_cur(cur.rotation());
  Eigen::Quaterniond q_out = q_prev.slerp(a_r, q_cur);
  q_out.normalize();

  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = out_t;
  out.linear() = q_out.toRotationMatrix();
  return out;
}

}  // namespace

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity()),
  last_scan_time_(0, 0, this->get_clock()->get_clock_type())
{
  // ---------------- params ----------------
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");

  // 稳定性参数
  this->declare_parameter("planar_mode", true);
  this->declare_parameter("lock_z", true);
  this->declare_parameter("lock_roll_pitch", true);
  this->declare_parameter("enable_smoothing", true);
  this->declare_parameter("alpha_translation", 0.25);
  this->declare_parameter("alpha_rotation", 0.25);
  this->declare_parameter("max_translation_jump", 0.6);
  this->declare_parameter("max_yaw_jump_deg", 12.0);

  // TF 等待时间（别设 0，推荐 0.1~0.3）
  this->declare_parameter("tf_lookup_timeout_sec", 0.2);

  // 初值后“宽松窗口”：避免远距离重定位被 jump gate 锁死
  this->declare_parameter("reloc_grace_sec", 2.0);
  this->declare_parameter("grace_max_translation_jump", 10.0);
  this->declare_parameter("grace_max_yaw_jump_deg", 180.0);

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);

  this->get_parameter("planar_mode", planar_mode_);
  this->get_parameter("lock_z", lock_z_);
  this->get_parameter("lock_roll_pitch", lock_roll_pitch_);
  this->get_parameter("enable_smoothing", enable_smoothing_);
  this->get_parameter("alpha_translation", alpha_translation_);
  this->get_parameter("alpha_rotation", alpha_rotation_);
  this->get_parameter("max_translation_jump", max_translation_jump_);
  this->get_parameter("max_yaw_jump_deg", max_yaw_jump_deg_);
  this->get_parameter("tf_lookup_timeout_sec", tf_lookup_timeout_sec_);

  this->get_parameter("reloc_grace_sec", reloc_grace_sec_);
  this->get_parameter("grace_max_translation_jump", grace_max_translation_jump_);
  this->get_parameter("grace_max_yaw_jump_deg", grace_max_yaw_jump_deg_);

  this->declare_parameter("publish_tf", true);
  this->get_parameter("publish_tf", publish_tf_);


  last_init_pose_time_ = this->now();

  // init_pose: [x,y,z,roll,pitch,yaw]
  if (init_pose_.size() >= 6) {
    Eigen::Isometry3d init = Eigen::Isometry3d::Identity();
    init.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    init.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();

    if (planar_mode_) {
      init = PlanarizeIsometry(init, lock_z_, lock_roll_pitch_);
    }

    result_t_ = init;
    previous_result_t_ = init;
  }

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  // target: global map (map frame)
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  // 订阅：点云（Sensor QoS）
  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  // 订阅：initialpose
  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));

  RCLCPP_INFO(
    this->get_logger(),
    "small_gicp_relocalization ready. map=%s odom=%s robot_base=%s lidar_frame=%s topic=%s",
    map_frame_.c_str(), odom_frame_.c_str(), robot_base_frame_.c_str(),
    lidar_frame_.c_str(), input_cloud_topic_.c_str());
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (file_name.empty()) {
    RCLCPP_ERROR(this->get_logger(), "prior_pcd_file is empty.");
    return;
  }
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  // 注意：不在此处做额外 frame 变换；global_map_ 视作 map frame
}

geometry_msgs::msg::TransformStamped SmallGicpRelocalizationNode::lookupTfClamped(
  const std::string & target_frame,
  const std::string & source_frame,
  const rclcpp::Time & requested_time,
  const rclcpp::Duration & timeout,
  bool * used_fallback_latest)
{
  if (used_fallback_latest) {
    *used_fallback_latest = false;
  }

  // 先取 latest，拿到它的时间戳（避免 future extrapolation）
  geometry_msgs::msg::TransformStamped tf_latest =
    tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);

  rclcpp::Time latest_time(tf_latest.header.stamp, this->get_clock()->get_clock_type());
  rclcpp::Time query_time = requested_time;

  // 如果 requested_time 比 latest 还“新”，钳制到 latest_time
  if (requested_time > latest_time) {
    query_time = latest_time;
  }

  try {
    auto tf = tf_buffer_->lookupTransform(target_frame, source_frame, query_time, timeout);
    return tf;
  } catch (const tf2::TransformException & ex) {
    // 兜底：直接用 latest（保证 initialpose 不会“无响应”）
    if (used_fallback_latest) {
      *used_fallback_latest = true;
    }
    (void)ex;
    return tf_latest;
  }
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  last_scan_time_ = rclcpp::Time(msg->header.stamp, this->get_clock()->get_clock_type());
  current_scan_frame_id_ = msg->header.frame_id;
  has_scan_ = true;

  pcl::PointCloud<pcl::PointXYZ>::Ptr scan_in(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromROSMsg(*msg, *scan_in);

  // 将 scan 从 msg frame 变换到 odom（提高与 map->odom 的一致性）
  pcl::PointCloud<pcl::PointXYZ>::Ptr scan_odom(new pcl::PointCloud<pcl::PointXYZ>());

  try {
    const rclcpp::Duration timeout =
      rclcpp::Duration::from_seconds(std::max(0.0, tf_lookup_timeout_sec_));

    bool fallback_latest = false;
    const auto tf_stamped = lookupTfClamped(
      odom_frame_, msg->header.frame_id, last_scan_time_, timeout, &fallback_latest);

    if (fallback_latest) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Scan TF fallback to latest (odom<- %s). Your TF may be lagging.",
        msg->header.frame_id.c_str());
    }

    const Eigen::Isometry3d t_odom_lidar = tf2::transformToEigen(tf_stamped.transform);
    pcl::transformPointCloud(*scan_in, *scan_odom, t_odom_lidar.matrix().cast<float>());
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "TF lookup failed (need %s <- %s): %s. Drop this scan.",
      odom_frame_.c_str(), msg->header.frame_id.c_str(), ex.what());
    return;
  }

  {
    std::lock_guard<std::mutex> lk(cloud_mutex_);
    *accumulated_cloud_ += *scan_odom;
  }
}

void SmallGicpRelocalizationNode::performRegistration()
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr local_accum(new pcl::PointCloud<pcl::PointXYZ>());

  {
    std::lock_guard<std::mutex> lk(cloud_mutex_);
    if (accumulated_cloud_->empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "No accumulated points to process.");
      return;
    }
    *local_accum = *accumulated_cloud_;
    accumulated_cloud_->clear();
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *local_accum, registered_leaf_size_);
  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);
  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (!source_ || !source_tree_) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = 10;

  Eigen::Isometry3d init_guess;
  {
    std::lock_guard<std::mutex> lk(result_mutex_);
    init_guess = previous_result_t_;
  }

  const auto result = register_->align(*target_, *source_, *target_tree_, init_guess);

  if (!result.converged) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "GICP did not converge.");
    return;
  }

  Eigen::Isometry3d new_t = result.T_target_source;  // map <- odom

  if (planar_mode_) {
    new_t = PlanarizeIsometry(new_t, lock_z_, lock_roll_pitch_);
  }

  // 跳变门限（含 initialpose 后宽松窗口）
  {
    std::lock_guard<std::mutex> lk(result_mutex_);

    const Eigen::Isometry3d prev = previous_result_t_;

    const Eigen::Vector3d dt = new_t.translation() - prev.translation();
    const double trans_jump = dt.norm();

    const double yaw_prev = YawFromRotation(prev.rotation());
    const double yaw_new = YawFromRotation(new_t.rotation());
    const double yaw_jump = std::abs(NormalizeAngleRad(yaw_new - yaw_prev));
    const double yaw_jump_deg = yaw_jump * 180.0 / M_PI;

    // grace window
    const double since_init = (this->now() - last_init_pose_time_).seconds();
    const bool in_grace = (since_init >= 0.0) && (since_init < reloc_grace_sec_);

    const double max_trans = in_grace ? grace_max_translation_jump_ : max_translation_jump_;
    const double max_yaw = in_grace ? grace_max_yaw_jump_deg_ : max_yaw_jump_deg_;

    if (trans_jump > max_trans || yaw_jump_deg > max_yaw) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Reject update: trans_jump=%.3f(th=%.3f) yaw_jump=%.2fdeg(th=%.2f) grace=%d",
        trans_jump, max_trans, yaw_jump_deg, max_yaw, static_cast<int>(in_grace));
      return;
    }

    // 平滑
    if (enable_smoothing_) {
      new_t = LowPassFilterIsometry(prev, new_t, alpha_translation_, alpha_rotation_);
      if (planar_mode_) {
        new_t = PlanarizeIsometry(new_t, lock_z_, lock_roll_pitch_);
      }
    }

    result_t_ = new_t;
    previous_result_t_ = new_t;
  }
}

void SmallGicpRelocalizationNode::publishTransform()
{
  if (!publish_tf_) {
    return;
  }

  Eigen::Isometry3d t;
  {
    std::lock_guard<std::mutex> lk(result_mutex_);
    t = result_t_;
  }

  if (t.matrix().isZero()) {
    return;
  }

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = this->now();
  tf_msg.header.frame_id = map_frame_;
  tf_msg.child_frame_id = odom_frame_;

  const Eigen::Vector3d trans = t.translation();
  const Eigen::Quaterniond rot(t.rotation());

  tf_msg.transform.translation.x = trans.x();
  tf_msg.transform.translation.y = trans.y();
  tf_msg.transform.translation.z = trans.z();
  tf_msg.transform.rotation.x = rot.x();
  tf_msg.transform.rotation.y = rot.y();
  tf_msg.transform.rotation.z = rot.z();
  tf_msg.transform.rotation.w = rot.w();

  tf_broadcaster_->sendTransform(tf_msg);
}


void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  if (robot_base_frame_.empty()) {
    RCLCPP_WARN(this->get_logger(), "robot_base_frame is empty. Cannot set initial pose.");
    return;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Received initial pose (map->%s): [x: %.3f, y: %.3f, z: %.3f]",
    robot_base_frame_.c_str(),
    msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);

  // map -> robot_base (from initialpose)
  Eigen::Isometry3d t_map_robot = Eigen::Isometry3d::Identity();
  t_map_robot.translation() << msg->pose.pose.position.x,
    msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  t_map_robot.linear() =
    Eigen::Quaterniond(
      msg->pose.pose.orientation.w,
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z).toRotationMatrix();

  if (planar_mode_) {
    t_map_robot = PlanarizeIsometry(t_map_robot, lock_z_, lock_roll_pitch_);
  }

  try {
    const rclcpp::Duration timeout =
      rclcpp::Duration::from_seconds(std::max(0.0, tf_lookup_timeout_sec_));

    // 关键：用“钳制时间 + fallback latest”拿 odom <- robot_base
    const rclcpp::Time req_time(msg->header.stamp, this->get_clock()->get_clock_type());

    bool fallback_latest = false;
    const auto tf_odom_robot = lookupTfClamped(
      odom_frame_, robot_base_frame_, req_time, timeout, &fallback_latest);

    if (fallback_latest) {
      RCLCPP_WARN(
        this->get_logger(),
        "Initial pose TF used latest fallback (odom<- %s). This avoids 'future extrapolation'.",
        robot_base_frame_.c_str());
    }

    const Eigen::Isometry3d t_odom_robot = tf2::transformToEigen(tf_odom_robot.transform);
    const Eigen::Isometry3d t_robot_odom = t_odom_robot.inverse();

    Eigen::Isometry3d t_map_odom = t_map_robot * t_robot_odom;

    if (planar_mode_) {
      t_map_odom = PlanarizeIsometry(t_map_odom, lock_z_, lock_roll_pitch_);
    }

    {
      std::lock_guard<std::mutex> lk(result_mutex_);
      previous_result_t_ = t_map_odom;
      result_t_ = t_map_odom;
    }

    last_init_pose_time_ = this->now();

    RCLCPP_INFO(this->get_logger(), "Initial guess set for map->odom (OK).");
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(),
      "Failed to set initial pose: need %s <- %s TF. %s",
      odom_frame_.c_str(), robot_base_frame_.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
