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

#include "sensor_scan_generation/sensor_scan_generation.hpp"

#include <cmath>

#include "pcl_ros/transforms.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sensor_scan_generation
{

SensorScanGenerationNode::SensorScanGenerationNode(const rclcpp::NodeOptions & options)
: Node("sensor_scan_generation", options)
{
  this->declare_parameter<std::string>("lidar_frame", "");
  this->declare_parameter<std::string>("base_frame", "");
  this->declare_parameter<std::string>("robot_base_frame", "");

  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  pub_laser_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sensor_scan", 2);
  pub_chassis_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>("odometry", 2);

  rmw_qos_profile_t qos_profile = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false};

  odometry_sub_.subscribe(this, "lidar_odometry", qos_profile);
  laser_cloud_sub_.subscribe(this, "registered_scan", qos_profile);

  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(100), odometry_sub_, laser_cloud_sub_);
  sync_->registerCallback(
    std::bind(
      &SensorScanGenerationNode::laserCloudAndOdometryHandler, this, std::placeholders::_1,
      std::placeholders::_2));
}

void SensorScanGenerationNode::laserCloudAndOdometryHandler(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odometry_msg,
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & pcd_msg)
{
  tf2::Transform tf_lidar_to_chassis;
  tf2::Transform tf_odom_to_chassis;
  tf2::Transform tf_odom_to_robot_base;
  tf2::Transform tf_odom_to_lidar;

  tf2::fromMsg(odometry_msg->pose.pose, tf_odom_to_lidar);
  tf_lidar_to_robot_base_ = getTransform(lidar_frame_, robot_base_frame_, pcd_msg->header.stamp);
  tf_lidar_to_chassis = getTransform(lidar_frame_, base_frame_, pcd_msg->header.stamp);

  tf_odom_to_chassis = tf_odom_to_lidar * tf_lidar_to_chassis;
  tf_odom_to_robot_base = tf_odom_to_lidar * tf_lidar_to_robot_base_;

  publishOdometry(
    tf_odom_to_robot_base, odometry_msg->header.frame_id, robot_base_frame_, pcd_msg->header.stamp);

  sensor_msgs::msg::PointCloud2 out;
  pcl_ros::transformPointCloud(lidar_frame_, tf_odom_to_lidar.inverse(), *pcd_msg, out);
  pub_laser_cloud_->publish(out);
}

tf2::Transform SensorScanGenerationNode::getTransform(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & time)
{
  try {
    auto transform_stamped = tf_buffer_->lookupTransform(
      target_frame, source_frame, time, rclcpp::Duration::from_seconds(0.5));
    tf2::Transform transform;
    tf2::fromMsg(transform_stamped.transform, transform);
    return transform;
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s. Returning identity.", ex.what());
    return tf2::Transform::getIdentity();
  }
}

void SensorScanGenerationNode::publishTransform(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = stamp;
  transform_msg.header.frame_id = parent_frame;
  transform_msg.child_frame_id = child_frame;
  transform_msg.transform = tf2::toMsg(transform);
  br_->sendTransform(transform_msg);
}

void SensorScanGenerationNode::publishOdometry(
  const tf2::Transform & transform, std::string parent_frame, const std::string & child_frame,
  const rclcpp::Time & stamp)
{
  nav_msgs::msg::Odometry out;
  out.header.stamp = stamp;
  out.header.frame_id = parent_frame;
  out.child_frame_id = child_frame;

  const auto & origin = transform.getOrigin();
  out.pose.pose.position.x = origin.x();
  out.pose.pose.position.y = origin.y();
  out.pose.pose.position.z = origin.z();
  out.pose.pose.orientation = tf2::toMsg(transform.getRotation());
  out.pose.covariance[0] = 0.05;
  out.pose.covariance[7] = 0.05;
  out.pose.covariance[14] = 1e6;
  out.pose.covariance[21] = 1e6;
  out.pose.covariance[28] = 1e6;
  out.pose.covariance[35] = 0.03;

  static tf2::Transform previous_transform;
  static double previous_stamp_sec = 0.0;
  static bool previous_transform_valid = false;

  const double current_stamp_sec = stamp.seconds();

  if (previous_transform_valid) {
    const double dt = current_stamp_sec - previous_stamp_sec;

    if (dt > 0.0) {
      const tf2::Vector3 delta_position_world =
        transform.getOrigin() - previous_transform.getOrigin();
      const tf2::Vector3 linear_velocity_world = delta_position_world / dt;
      const tf2::Vector3 linear_velocity_body =
        transform.getBasis().inverse() * linear_velocity_world;

      const double current_yaw = tf2::getYaw(tf2::toMsg(transform.getRotation()));
      const double previous_yaw = tf2::getYaw(tf2::toMsg(previous_transform.getRotation()));
      const double delta_yaw = std::atan2(
        std::sin(current_yaw - previous_yaw),
        std::cos(current_yaw - previous_yaw));

      out.twist.twist.linear.x = linear_velocity_body.x();
      out.twist.twist.linear.y = linear_velocity_body.y();
      out.twist.twist.linear.z = 0.0;
      out.twist.twist.angular.x = 0.0;
      out.twist.twist.angular.y = 0.0;
      out.twist.twist.angular.z = delta_yaw / dt;

      const double delta_x = delta_position_world.x();
      const double delta_y = delta_position_world.y();
      const double linear_speed =
        std::hypot(out.twist.twist.linear.x, out.twist.twist.linear.y);
      const double angular_speed = std::abs(out.twist.twist.angular.z);

      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "odom_diag dt=%.4f dxy_world=(%.4f, %.4f) v_body=(%.4f, %.4f) speed=%.4f wz=%.4f",
        dt, delta_x, delta_y,
        out.twist.twist.linear.x, out.twist.twist.linear.y, linear_speed, out.twist.twist.angular.z);

      if (dt < 0.02 || dt > 0.20) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "odom_diag abnormal dt=%.4f while deriving twist from message stamps", dt);
      }

      if (linear_speed > 1.0 || angular_speed > 1.0) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "odom_diag velocity spike speed=%.4f wz=%.4f", linear_speed, out.twist.twist.angular.z);
      }

      if (std::abs(delta_x) < 0.01 && std::abs(delta_y) < 0.01 &&
        (linear_speed > 0.03 || angular_speed > 0.05))
      {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "odom_diag residual motion near-static speed=%.4f wz=%.4f", linear_speed,
          out.twist.twist.angular.z);
      }
    }
  }

  out.twist.covariance[0] = 0.2;
  out.twist.covariance[7] = 0.2;
  out.twist.covariance[14] = 1e6;
  out.twist.covariance[21] = 1e6;
  out.twist.covariance[28] = 1e6;
  out.twist.covariance[35] = 0.1;

  previous_transform = transform;
  previous_stamp_sec = current_stamp_sec;
  previous_transform_valid = true;

  publishTransform(transform, parent_frame, child_frame, stamp);
  pub_chassis_odometry_->publish(out);
}

}  // namespace sensor_scan_generation

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(sensor_scan_generation::SensorScanGenerationNode)
