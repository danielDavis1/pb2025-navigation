#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;

double deg_to_rad(double value)
{
  return value * kPi / 180.0;
}

builtin_interfaces::msg::Time time_to_msg(const rclcpp::Time & stamp)
{
  const int64_t stamp_ns = stamp.nanoseconds();
  builtin_interfaces::msg::Time msg;
  msg.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
  msg.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
  return msg;
}

int64_t time_msg_to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}
}  // namespace

class LivoxObstacleScanFilter : public rclcpp::Node
{
public:
  LivoxObstacleScanFilter()
  : Node("livox_obstacle_scan_filter")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/livox/lidar");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/obstacle_scan");
    debug_cloud_topic_ =
      declare_parameter<std::string>("debug_cloud_topic", "/livox/obstacle_cloud_debug");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_footprint");
    min_range_ = declare_parameter<double>("min_range", 0.25);
    max_range_ = declare_parameter<double>("max_range", 8.0);
    min_height_ = declare_parameter<double>("min_height", 0.20);
    max_height_ = declare_parameter<double>("max_height", 1.20);
    body_x_min_ = declare_parameter<double>("body_x_min", -1.0);
    body_x_max_ = declare_parameter<double>("body_x_max", 0.85);
    body_y_min_ = declare_parameter<double>("body_y_min", -0.75);
    body_y_max_ = declare_parameter<double>("body_y_max", 0.75);
    body_z_min_ = declare_parameter<double>("body_z_min", -0.25);
    body_z_max_ = declare_parameter<double>("body_z_max", 1.65);
    angle_min_ = declare_parameter<double>("angle_min", -kPi);
    angle_max_ = declare_parameter<double>("angle_max", kPi);
    angle_increment_ = declare_parameter<double>("angle_increment", deg_to_rad(0.5));
    scan_time_ = declare_parameter<double>("scan_time", 0.05);
    range_min_ = declare_parameter<double>("range_min", 0.3);
    range_max_ = declare_parameter<double>("range_max", 8.0);
    transform_timeout_sec_ = declare_parameter<double>("transform_timeout_sec", 0.05);
    publish_debug_cloud_ = declare_parameter<bool>("publish_debug_cloud", false);
    stats_log_period_sec_ = declare_parameter<double>("stats_log_period_sec", 2.0);
    range_persistence_sec_ = declare_parameter<double>("range_persistence_sec", 0.12);
    output_stamp_mode_ = declare_parameter<std::string>("output_stamp_mode", "cloud");

    if (output_stamp_mode_ != "cloud" && output_stamp_mode_ != "now") {
      RCLCPP_WARN(
        get_logger(), "Unsupported output_stamp_mode='%s'; using 'cloud'.",
        output_stamp_mode_.c_str());
      output_stamp_mode_ = "cloud";
    }

    if (angle_increment_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "angle_increment must be positive; using 0.5deg.");
      angle_increment_ = deg_to_rad(0.5);
    }
    bin_count_ = static_cast<size_t>(std::floor((angle_max_ - angle_min_) / angle_increment_)) + 1;
    if (bin_count_ < 2) {
      bin_count_ = 2;
    }
    persistent_ranges_.assign(bin_count_, std::numeric_limits<float>::infinity());
    persistent_stamp_ns_.assign(bin_count_, 0);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    rclcpp::SensorDataQoS qos;
    qos.keep_last(1);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(scan_topic_, qos);
    if (publish_debug_cloud_) {
      debug_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(debug_cloud_topic_, qos);
    }
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, qos, std::bind(&LivoxObstacleScanFilter::on_cloud, this, std::placeholders::_1));

    last_stats_time_ = now();
    RCLCPP_INFO(
      get_logger(),
      "Fast Livox obstacle scan filter: %s -> %s, target_frame=%s, bins=%zu, "
      "output_stamp_mode=%s",
      input_topic_.c_str(), scan_topic_.c_str(), target_frame_.c_str(), bin_count_,
      output_stamp_mode_.c_str());
  }

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    const auto start = std::chrono::steady_clock::now();
    const auto receive_stamp = now();
    const rclcpp::Time cloud_stamp(msg->header.stamp);
    const bool has_cloud_stamp = cloud_stamp.nanoseconds() > 0;
    const double age_ms = has_cloud_stamp ? (receive_stamp - cloud_stamp).seconds() * 1000.0 : 0.0;
    const auto output_stamp =
      (output_stamp_mode_ == "now" || !has_cloud_stamp) ? time_to_msg(receive_stamp) :
      msg->header.stamp;

    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      if (has_cloud_stamp) {
        tf_msg = tf_buffer_->lookupTransform(
          target_frame_, msg->header.frame_id, cloud_stamp,
          tf2::durationFromSec(transform_timeout_sec_));
      } else {
        tf_msg = tf_buffer_->lookupTransform(
          target_frame_, msg->header.frame_id, tf2::TimePointZero,
          tf2::durationFromSec(transform_timeout_sec_));
      }
    } catch (const tf2::TransformException & ex) {
      if (!has_cloud_stamp) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "TF lookup failed (%s <- %s): %s",
          target_frame_.c_str(), msg->header.frame_id.c_str(), ex.what());
        return;
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "TF lookup at cloud stamp failed (%s <- %s, age_ms=%.1f), falling back to latest: %s",
        target_frame_.c_str(), msg->header.frame_id.c_str(), age_ms, ex.what());
      ++tf_fallback_count_;
      try {
        tf_msg = tf_buffer_->lookupTransform(
          target_frame_, msg->header.frame_id, tf2::TimePointZero,
          tf2::durationFromSec(transform_timeout_sec_));
      } catch (const tf2::TransformException & latest_ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Latest TF fallback failed (%s <- %s): %s",
          target_frame_.c_str(), msg->header.frame_id.c_str(), latest_ex.what());
        return;
      }
    }

    const auto & t = tf_msg.transform.translation;
    const auto & q_msg = tf_msg.transform.rotation;
    tf2::Quaternion q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
    tf2::Matrix3x3 rot(q);

    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = output_stamp;
    scan.header.frame_id = target_frame_;
    scan.angle_min = angle_min_;
    scan.angle_max = angle_max_;
    scan.angle_increment = angle_increment_;
    scan.time_increment = 0.0;
    scan.scan_time = scan_time_;
    scan.range_min = range_min_;
    scan.range_max = range_max_;
    scan.ranges.assign(bin_count_, std::numeric_limits<float>::infinity());

    std::vector<std::array<float, 4>> debug_points;
    if (publish_debug_cloud_) {
      debug_points.reserve(std::min<size_t>(msg->width * msg->height, 20000));
    }

    size_t input_points = 0;
    size_t kept_points = 0;

    try {
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        ++input_points;
        const double x = *iter_x;
        const double y = *iter_y;
        const double z = *iter_z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
          continue;
        }

        const double rx = rot[0][0] * x + rot[0][1] * y + rot[0][2] * z + t.x;
        const double ry = rot[1][0] * x + rot[1][1] * y + rot[1][2] * z + t.y;
        const double rz = rot[2][0] * x + rot[2][1] * y + rot[2][2] * z + t.z;

        const double range = std::hypot(rx, ry);
        if (range < min_range_ || range > max_range_) {
          continue;
        }
        if (rz < min_height_ || rz > max_height_) {
          continue;
        }
        if (
          body_x_min_ <= rx && rx <= body_x_max_ &&
          body_y_min_ <= ry && ry <= body_y_max_ &&
          body_z_min_ <= rz && rz <= body_z_max_)
        {
          continue;
        }

        const double angle = std::atan2(ry, rx);
        const int bin = static_cast<int>(std::floor((angle - angle_min_) / angle_increment_));
        if (bin < 0 || static_cast<size_t>(bin) >= bin_count_) {
          continue;
        }
        auto & current = scan.ranges[static_cast<size_t>(bin)];
        if (range < current) {
          current = static_cast<float>(range);
        }

        ++kept_points;
        if (publish_debug_cloud_) {
          debug_points.push_back({
            static_cast<float>(rx),
            static_cast<float>(ry),
            static_cast<float>(rz),
            0.0F});
        }
      }
    } catch (const std::runtime_error & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "PointCloud2 parse failed: %s", ex.what());
      return;
    }

    size_t valid_bins = 0;
    const int64_t output_stamp_ns = time_msg_to_ns(output_stamp);
    const int64_t persistence_ns = static_cast<int64_t>(range_persistence_sec_ * 1e9);
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      if (std::isfinite(scan.ranges[i])) {
        persistent_ranges_[i] = scan.ranges[i];
        persistent_stamp_ns_[i] = output_stamp_ns;
      } else if (
        persistence_ns > 0 &&
        persistent_stamp_ns_[i] > 0 &&
        output_stamp_ns - persistent_stamp_ns_[i] <= persistence_ns)
      {
        scan.ranges[i] = persistent_ranges_[i];
      }
      if (std::isfinite(scan.ranges[i])) {
        ++valid_bins;
      }
    }

    scan_pub_->publish(scan);
    if (publish_debug_cloud_) {
      publish_debug_cloud(debug_points, output_stamp);
    }

    const auto end = std::chrono::steady_clock::now();
    const double process_ms =
      std::chrono::duration<double, std::milli>(end - start).count();
    record_stats(input_points, kept_points, valid_bins, age_ms, process_ms);
  }

  void publish_debug_cloud(
    const std::vector<std::array<float, 4>> & points,
    const builtin_interfaces::msg::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = target_frame_;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(points.size());
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_i(cloud, "intensity");
    for (const auto & point : points) {
      *iter_x = point[0];
      *iter_y = point[1];
      *iter_z = point[2];
      *iter_i = point[3];
      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_i;
    }
    debug_cloud_pub_->publish(cloud);
  }

  void record_stats(
    size_t input_points,
    size_t kept_points,
    size_t valid_bins,
    double age_ms,
    double process_ms)
  {
    ++stats_frames_;
    last_input_points_ = input_points;
    last_kept_points_ = kept_points;
    last_valid_bins_ = valid_bins;
    last_age_ms_ = age_ms;
    last_process_ms_ = process_ms;

    const auto stamp = now();
    const double elapsed = (stamp - last_stats_time_).seconds();
    if (elapsed < stats_log_period_sec_) {
      return;
    }

    const double publish_hz = static_cast<double>(stats_frames_) / std::max(elapsed, 1e-6);
    RCLCPP_INFO(
      get_logger(),
      "output_stamp_mode=%s input_points=%zu kept_points=%zu valid_bins=%zu age_ms=%.1f "
      "process_ms=%.2f publish_hz=%.2f tf_fallback_count=%zu",
      output_stamp_mode_.c_str(),
      last_input_points_, last_kept_points_, last_valid_bins_, last_age_ms_, last_process_ms_,
      publish_hz, tf_fallback_count_);
    stats_frames_ = 0;
    last_stats_time_ = stamp;
  }

  std::string input_topic_;
  std::string scan_topic_;
  std::string debug_cloud_topic_;
  std::string target_frame_;
  double min_range_;
  double max_range_;
  double min_height_;
  double max_height_;
  double body_x_min_;
  double body_x_max_;
  double body_y_min_;
  double body_y_max_;
  double body_z_min_;
  double body_z_max_;
  double angle_min_;
  double angle_max_;
  double angle_increment_;
  double scan_time_;
  double range_min_;
  double range_max_;
  double transform_timeout_sec_;
  bool publish_debug_cloud_;
  double stats_log_period_sec_;
  double range_persistence_sec_;
  std::string output_stamp_mode_;
  size_t bin_count_;
  std::vector<float> persistent_ranges_;
  std::vector<int64_t> persistent_stamp_ns_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr debug_cloud_pub_;

  rclcpp::Time last_stats_time_;
  size_t stats_frames_{0};
  size_t tf_fallback_count_{0};
  size_t last_input_points_{0};
  size_t last_kept_points_{0};
  size_t last_valid_bins_{0};
  double last_age_ms_{0.0};
  double last_process_ms_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxObstacleScanFilter>());
  rclcpp::shutdown();
  return 0;
}
