// Copyright 2026
// UM982 NMEA0183 driver for ROS2 Humble
//
// 功能：
// - 读取串口 /dev/ttyUSB0 (默认 115200)
// - 校验 NMEA checksum
// - 解析 GGA/RMC/VTG/GST/ZDA/THS
// - 发布 /gps/fix (NavSatFix), /gps/vel (TwistStamped), /gps/course_deg,
//         /gps/time_reference (TimeReference), /gps/heading_deg (THS有效时), /gps/diag
//
// 说明：
// - 你当前输出是 GNxxx（GNRMC/GNGGA/GNVTG/GNGST/GNZDA）+ GPTHS
// - THS 目前一直 V，表示无效（单天线常见）
// - GGA 高程通常是 MSL，高程椭球可用 alt + geoid_sep（参数 use_ellipsoid_height 控制）

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <termios.h>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "sensor_msgs/msg/time_reference.hpp"
#include "std_msgs/msg/float64.hpp"

namespace
{

std::vector<std::string> SplitCsv(const std::string & s)
{
  std::vector<std::string> out;
  out.reserve(32);
  std::string cur;
  for (char c : s) {
    if (c == ',') {
      out.push_back(cur);
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  out.push_back(cur);
  return out;
}

bool ParseDouble(const std::string & s, double * out)
{
  if (!out) {
    return false;
  }
  if (s.empty()) {
    return false;
  }
  char * end = nullptr;
  errno = 0;
  const double v = std::strtod(s.c_str(), &end);
  if (errno != 0 || end == s.c_str()) {
    return false;
  }
  *out = v;
  return true;
}

bool ParseInt(const std::string & s, int * out)
{
  if (!out) {
    return false;
  }
  if (s.empty()) {
    return false;
  }
  char * end = nullptr;
  errno = 0;
  const long v = std::strtol(s.c_str(), &end, 10);
  if (errno != 0 || end == s.c_str()) {
    return false;
  }
  *out = static_cast<int>(v);
  return true;
}

double DegFromDdmm(const double ddmm)
{
  const double deg = std::floor(ddmm / 100.0);
  const double min = ddmm - deg * 100.0;
  return deg + (min / 60.0);
}

bool ParseLatLonDeg(const std::string & ddmm_str, const std::string & hemi, double * out_deg)
{
  if (!out_deg) {
    return false;
  }
  double ddmm = 0.0;
  if (!ParseDouble(ddmm_str, &ddmm)) {
    return false;
  }
  double deg = DegFromDdmm(ddmm);
  if (hemi == "S" || hemi == "W") {
    deg = -deg;
  }
  *out_deg = deg;
  return true;
}

uint8_t ComputeNmeaChecksum(const std::string & payload)
{
  uint8_t cs = 0;
  for (char c : payload) {
    cs ^= static_cast<uint8_t>(c);
  }
  return cs;
}

bool HexByteFrom2Chars(const std::string & s, uint8_t * out)
{
  if (!out || s.size() < 2) {
    return false;
  }
  auto hex_val = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return -1;
  };
  const int hi = hex_val(s[0]);
  const int lo = hex_val(s[1]);
  if (hi < 0 || lo < 0) {
    return false;
  }
  *out = static_cast<uint8_t>((hi << 4) | lo);
  return true;
}

// 从形如 "$GNRMC,....*5C" 中提取：sentence_id="GNRMC"，payload="GNRMC,...."
bool ValidateAndExtractNmea(
  const std::string & line,
  std::string * out_sentence_id,
  std::string * out_payload_no_dollar,
  std::string * out_payload_no_checksum)
{
  if (!out_sentence_id || !out_payload_no_dollar || !out_payload_no_checksum) {
    return false;
  }

  // 允许 line 前面有杂项（例如调试时间戳），找到第一个 $
  const auto dollar_pos = line.find('$');
  if (dollar_pos == std::string::npos) {
    return false;
  }
  std::string s = line.substr(dollar_pos);

  // 去掉 \r\n
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) {
    s.pop_back();
  }
  if (s.size() < 6 || s[0] != '$') {
    return false;
  }

  const auto star_pos = s.find('*');
  if (star_pos == std::string::npos || star_pos + 2 >= s.size()) {
    return false;
  }

  const std::string payload = s.substr(1, star_pos - 1);  // 不含 $
  const std::string cs_hex = s.substr(star_pos + 1, 2);

  uint8_t expected = 0;
  if (!HexByteFrom2Chars(cs_hex, &expected)) {
    return false;
  }
  const uint8_t computed = ComputeNmeaChecksum(payload);
  if (computed != expected) {
    return false;
  }

  // sentence id 是 payload 的第一个字段（逗号前）
  const auto comma_pos = payload.find(',');
  const std::string sid = (comma_pos == std::string::npos) ? payload : payload.substr(0, comma_pos);

  *out_sentence_id = sid;
  *out_payload_no_dollar = payload;
  *out_payload_no_checksum = payload;  // 这里 payload 本身就不含 checksum 片段
  return true;
}

// 获取句子类型：GNRMC -> RMC, GNGGA -> GGA, GPTHS -> THS
std::string SentenceType3(const std::string & sentence_id)
{
  if (sentence_id.size() < 3) {
    return "";
  }
  return sentence_id.substr(sentence_id.size() - 3);
}

speed_t BaudToTermios(int baud)
{
  switch (baud) {
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return B115200;
  }
}

struct GgaData
{
  bool valid{false};
  double lat_deg{0.0};
  double lon_deg{0.0};
  double alt_msl_m{0.0};
  double geoid_sep_m{0.0};
  int fix_quality{0};
  int num_sats{0};
  double hdop{0.0};
};

struct RmcData
{
  bool valid{false};
  char status{'V'};  // A=valid, V=void
  double speed_mps{0.0};
  double course_deg{0.0};
};

struct VtgData
{
  bool valid{false};
  double speed_mps{0.0};
  double course_deg{0.0};
};

struct GstData
{
  bool valid{false};
  double sigma_lat_m{0.0};
  double sigma_lon_m{0.0};
  double sigma_alt_m{0.0};
};

struct ZdaData
{
  bool valid{false};
  int day{0};
  int month{0};
  int year{0};
  std::string hhmmss;
};

struct ThsData
{
  bool valid{false};
  char status{'V'};  // A=valid, V=invalid
  double heading_deg{0.0};
};

}  // namespace

class Um982NmeaDriverNode : public rclcpp::Node
{
public:
  Um982NmeaDriverNode()
  : Node("um982_nmea_driver_node")
  {
    port_ = this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    baud_ = this->declare_parameter<int>("baud", 115200);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "gps_link");
    base_frame_id_ = this->declare_parameter<std::string>("base_frame_id", "base_link");
    use_ellipsoid_height_ = this->declare_parameter<bool>("use_ellipsoid_height", true);
    publish_diag_ = this->declare_parameter<bool>("publish_diag", true);
    log_throttle_sec_ = this->declare_parameter<double>("log_throttle_sec", 1.0);

    fix_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("/gps/fix", 10);
    vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/gps/vel", 10);
    course_pub_ = this->create_publisher<std_msgs::msg::Float64>("/gps/course_deg", 10);
    heading_pub_ = this->create_publisher<std_msgs::msg::Float64>("/gps/heading_deg", 10);
    time_ref_pub_ = this->create_publisher<sensor_msgs::msg::TimeReference>("/gps/time_reference", 10);
    diag_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/gps/diag", 10);

    if (!OpenSerial()) {
      RCLCPP_ERROR(get_logger(), "Failed to open serial %s @ %d", port_.c_str(), baud_);
      throw std::runtime_error("open serial failed");
    }

    running_.store(true);
    read_thread_ = std::thread([this]() { ReadLoop(); });

    publish_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&Um982NmeaDriverNode::PublishLoop, this));

    RCLCPP_INFO(get_logger(), "UM982 NMEA driver started: port=%s baud=%d", port_.c_str(), baud_);
  }

  ~Um982NmeaDriverNode() override
  {
    running_.store(false);
    if (read_thread_.joinable()) {
      read_thread_.join();
    }
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
  }

private:
  bool OpenSerial()
  {
    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "open(%s) failed: %s", port_.c_str(), std::strerror(errno));
      return false;
    }

    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr failed: %s", std::strerror(errno));
      return false;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~PARENB;
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;

    const speed_t spd = BaudToTermios(baud_);
    cfsetispeed(&tio, spd);
    cfsetospeed(&tio, spd);

    tio.c_cc[VTIME] = 0;
    tio.c_cc[VMIN] = 0;

    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr failed: %s", std::strerror(errno));
      return false;
    }

    tcflush(fd_, TCIOFLUSH);
    return true;
  }

  void ReadLoop()
  {
    std::string buffer;
    buffer.reserve(4096);

    while (running_.load()) {
      fd_set readfds;
      FD_ZERO(&readfds);
      FD_SET(fd_, &readfds);

      timeval tv{};
      tv.tv_sec = 0;
      tv.tv_usec = 200 * 1000;  // 200ms

      const int ret = select(fd_ + 1, &readfds, nullptr, nullptr, &tv);
      if (ret < 0) {
        continue;
      }
      if (ret == 0) {
        continue;
      }
      if (!FD_ISSET(fd_, &readfds)) {
        continue;
      }

      char tmp[512];
      const ssize_t n = read(fd_, tmp, sizeof(tmp));
      if (n <= 0) {
        continue;
      }

      buffer.append(tmp, tmp + n);

      // 按行处理
      while (true) {
        const auto pos = buffer.find('\n');
        if (pos == std::string::npos) {
          break;
        }
        std::string line = buffer.substr(0, pos + 1);
        buffer.erase(0, pos + 1);
        HandleLine(line);
      }
    }
  }

  void HandleLine(const std::string & line)
  {
    std::string sid;
    std::string payload;
    std::string payload2;
    if (!ValidateAndExtractNmea(line, &sid, &payload, &payload2)) {
      return;
    }

    const std::string type = SentenceType3(sid);
    const auto tokens = SplitCsv(payload);

    std::lock_guard<std::mutex> lk(data_mtx_);

    if (type == "GGA") {
      ParseGga(tokens);
    } else if (type == "RMC") {
      ParseRmc(tokens);
    } else if (type == "VTG") {
      ParseVtg(tokens);
    } else if (type == "GST") {
      ParseGst(tokens);
    } else if (type == "ZDA") {
      ParseZda(tokens);
    } else if (type == "THS") {
      ParseThs(tokens);
    }
  }

  void ParseGga(const std::vector<std::string> & t)
  {
    // GGA: 0=id,1=utc,2=lat,3=N/S,4=lon,5=E/W,6=fixq,7=sats,8=hdop,9=alt,10=M,11=geoid,12=M,...
    if (t.size() < 12) {
      return;
    }
    GgaData gga;
    gga.valid = ParseLatLonDeg(t[2], t[3], &gga.lat_deg) && ParseLatLonDeg(t[4], t[5], &gga.lon_deg);

    ParseInt(t[6], &gga.fix_quality);
    ParseInt(t[7], &gga.num_sats);
    ParseDouble(t[8], &gga.hdop);
    ParseDouble(t[9], &gga.alt_msl_m);
    ParseDouble(t[11], &gga.geoid_sep_m);

    last_gga_ = gga;
  }

  void ParseRmc(const std::vector<std::string> & t)
  {
    // RMC: 0=id,1=utc,2=status(A/V),3=lat,4=N/S,5=lon,6=E/W,7=sog(knots),8=cog(deg),9=date,...
    if (t.size() < 9) {
      return;
    }
    RmcData rmc;
    rmc.valid = true;
    if (!t[2].empty()) {
      rmc.status = t[2][0];
    }
    double sog_knots = 0.0;
    double cog = 0.0;
    if (ParseDouble(t[7], &sog_knots)) {
      rmc.speed_mps = sog_knots * 0.514444;  // knots->m/s
    }
    if (ParseDouble(t[8], &cog)) {
      rmc.course_deg = cog;
    }
    last_rmc_ = rmc;
  }

  void ParseVtg(const std::vector<std::string> & t)
  {
    // VTG: 0=id,1=track_true,2=T,3=track_mag,4=M,5=speed_knots,6=N,7=speed_kmh,8=K,...
    if (t.size() < 8) {
      return;
    }
    VtgData vtg;
    vtg.valid = true;

    double track_true = 0.0;
    if (ParseDouble(t[1], &track_true)) {
      vtg.course_deg = track_true;
    }

    // 优先用 km/h
    double kmh = 0.0;
    if (ParseDouble(t[7], &kmh)) {
      vtg.speed_mps = kmh / 3.6;
    } else {
      double knots = 0.0;
      if (ParseDouble(t[5], &knots)) {
        vtg.speed_mps = knots * 0.514444;
      }
    }
    last_vtg_ = vtg;
  }

  void ParseGst(const std::vector<std::string> & t)
  {
    // GST: 0=id,1=utc,2=rms,3=semi-major,4=semi-minor,5=orient,6=sigma_lat,7=sigma_lon,8=sigma_alt
    if (t.size() < 9) {
      return;
    }
    GstData gst;
    gst.valid = true;
    ParseDouble(t[6], &gst.sigma_lat_m);
    ParseDouble(t[7], &gst.sigma_lon_m);
    ParseDouble(t[8], &gst.sigma_alt_m);
    last_gst_ = gst;
  }

  void ParseZda(const std::vector<std::string> & t)
  {
    // ZDA: 0=id,1=utc(hhmmss.ss),2=dd,3=mm,4=yyyy
    if (t.size() < 5) {
      return;
    }
    ZdaData zda;
    zda.valid = true;
    zda.hhmmss = t[1];
    ParseInt(t[2], &zda.day);
    ParseInt(t[3], &zda.month);
    ParseInt(t[4], &zda.year);
    last_zda_ = zda;
  }

  void ParseThs(const std::vector<std::string> & t)
  {
    // THS: 常见形态 "$GPTHS,<heading>,<status>*CS"
    // 你目前是 "$GPTHS,,V*.."
    if (t.size() < 3) {
      return;
    }
    ThsData ths;
    ths.valid = true;
    ParseDouble(t[1], &ths.heading_deg);
    if (!t[2].empty()) {
      ths.status = t[2][0];
    }
    last_ths_ = ths;
  }

  sensor_msgs::msg::NavSatStatus ToNavSatStatus(int fix_quality)
  {
    sensor_msgs::msg::NavSatStatus st;
    st.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;

    // 按常见 NMEA GGA fix quality 映射：0=invalid, 1=GPS, 2=DGPS, 4=RTK fixed, 5=RTK float ... 
    if (fix_quality <= 0) {
      st.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;  // 
    } else {
      st.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;     // 
    }
    return st;
  }

  void PublishLoop()
  {
    GgaData gga;
    RmcData rmc;
    VtgData vtg;
    GstData gst;
    ZdaData zda;
    ThsData ths;

    {
      std::lock_guard<std::mutex> lk(data_mtx_);
      gga = last_gga_;
      rmc = last_rmc_;
      vtg = last_vtg_;
      gst = last_gst_;
      zda = last_zda_;
      ths = last_ths_;
    }

    const rclcpp::Time now = this->now();

    // 1) 发布 NavSatFix
    if (gga.valid) {
      sensor_msgs::msg::NavSatFix fix;
      fix.header.stamp = now;
      fix.header.frame_id = frame_id_;

      fix.status = ToNavSatStatus(gga.fix_quality);  // 
      fix.latitude = gga.lat_deg;
      fix.longitude = gga.lon_deg;

      // 高程：默认发布椭球高 = MSL + geoid_sep（可改参数）
      const double alt = use_ellipsoid_height_ ? (gga.alt_msl_m + gga.geoid_sep_m) : gga.alt_msl_m;
      fix.altitude = alt;

      // 协方差：优先用 GST 的 sigma（米），填到 NavSatFix 的 position_covariance（ENU, m^2）
      if (gst.valid && gst.sigma_lat_m > 0.0 && gst.sigma_lon_m > 0.0) {
        const double min_horizontal_sigma_m = 1.0;
        const double sigma_lon_m = std::max(gst.sigma_lon_m, min_horizontal_sigma_m);
        const double sigma_lat_m = std::max(gst.sigma_lat_m, min_horizontal_sigma_m);
        fix.position_covariance[0] = sigma_lon_m * sigma_lon_m;
        fix.position_covariance[4] = sigma_lat_m * sigma_lat_m;
        fix.position_covariance[8] = std::max(0.01, gst.sigma_alt_m * gst.sigma_alt_m);
        fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
      } else {
        fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      }

      fix_pub_->publish(fix);

      // 2) 速度/航向：优先 VTG，其次 RMC
      double speed_mps = 0.0;
      double course_deg = 0.0;
      bool has_vel = false;

      if (vtg.valid && vtg.speed_mps > 0.0) {
        speed_mps = vtg.speed_mps;
        course_deg = vtg.course_deg;
        has_vel = true;
      } else if (rmc.valid && rmc.speed_mps > 0.0) {
        speed_mps = rmc.speed_mps;
        course_deg = rmc.course_deg;
        has_vel = true;
      }

      if (has_vel) {
        geometry_msgs::msg::TwistStamped vel;
        vel.header.stamp = now;
        vel.header.frame_id = base_frame_id_;
        vel.twist.linear.x = speed_mps;
        vel.twist.linear.y = 0.0;
        vel.twist.linear.z = 0.0;
        vel_pub_->publish(vel);

        std_msgs::msg::Float64 course;
        course.data = course_deg;
        course_pub_->publish(course);
      }

      // 3) 航向 THS（仅 A 有效）
      if (ths.valid && (ths.status == 'A' || ths.status == 'a')) {
        std_msgs::msg::Float64 hd;
        hd.data = ths.heading_deg;
        heading_pub_->publish(hd);
      }

      // 4) 时间参考 ZDA
      if (zda.valid) {
        sensor_msgs::msg::TimeReference tr;  // 
        tr.header.stamp = now;
        tr.source = "GNZDA";
        // 这里不强行把 UTC 转 epoch（避免时区/库差异），先把时间字符串放到日志/diag里即可
        time_ref_pub_->publish(tr);
      }

      // 5) Diagnostic
      if (publish_diag_) {
        diagnostic_msgs::msg::DiagnosticArray da;
        da.header.stamp = now;

        diagnostic_msgs::msg::DiagnosticStatus st;
        st.name = "um982_gnss";
        st.hardware_id = port_;

        // level 简化：无 fix -> WARN
        st.level = (gga.fix_quality > 0) ? diagnostic_msgs::msg::DiagnosticStatus::OK
                                         : diagnostic_msgs::msg::DiagnosticStatus::WARN;
        st.message = (gga.fix_quality > 0) ? "GNSS fix OK" : "No GNSS fix";

        auto kv = [](const std::string & k, const std::string & v) {
          diagnostic_msgs::msg::KeyValue x;
          x.key = k;
          x.value = v;
          return x;
        };

        st.values.push_back(kv("fix_quality", std::to_string(gga.fix_quality)));
        st.values.push_back(kv("num_sats", std::to_string(gga.num_sats)));
        st.values.push_back(kv("hdop", std::to_string(gga.hdop)));
        st.values.push_back(kv("alt_msl_m", std::to_string(gga.alt_msl_m)));
        st.values.push_back(kv("geoid_sep_m", std::to_string(gga.geoid_sep_m)));
        st.values.push_back(kv("lat_deg", std::to_string(gga.lat_deg)));
        st.values.push_back(kv("lon_deg", std::to_string(gga.lon_deg)));

        if (gst.valid) {
          st.values.push_back(kv("sigma_lat_m", std::to_string(gst.sigma_lat_m)));
          st.values.push_back(kv("sigma_lon_m", std::to_string(gst.sigma_lon_m)));
          st.values.push_back(kv("sigma_alt_m", std::to_string(gst.sigma_alt_m)));
        }

        if (rmc.valid) {
          st.values.push_back(kv("rmc_status", std::string(1, rmc.status)));
          st.values.push_back(kv("rmc_speed_mps", std::to_string(rmc.speed_mps)));
          st.values.push_back(kv("rmc_course_deg", std::to_string(rmc.course_deg)));
        }

        if (vtg.valid) {
          st.values.push_back(kv("vtg_speed_mps", std::to_string(vtg.speed_mps)));
          st.values.push_back(kv("vtg_course_deg", std::to_string(vtg.course_deg)));
        }

        if (ths.valid) {
          st.values.push_back(kv("ths_status", std::string(1, ths.status)));
          st.values.push_back(kv("ths_heading_deg", std::to_string(ths.heading_deg)));
        }

        if (zda.valid) {
          st.values.push_back(kv("zda_date", std::to_string(zda.year) + "-" +
                                           std::to_string(zda.month) + "-" +
                                           std::to_string(zda.day)));
          st.values.push_back(kv("zda_time", zda.hhmmss));
        }

        da.status.push_back(st);
        diag_pub_->publish(da);
      }

      // 6) 日志：周期性打印 GGA 状态（调试最有用）
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), static_cast<int>(log_throttle_sec_ * 1000.0),
        "GGA: fixq=%d sats=%d hdop=%.2f lat=%.8f lon=%.8f alt_msl=%.2f geoid=%.2f THS=%c",
        gga.fix_quality, gga.num_sats, gga.hdop,
        gga.lat_deg, gga.lon_deg, gga.alt_msl_m, gga.geoid_sep_m,
        ths.valid ? ths.status : '?');
    }
  }

private:
  std::string port_;
  int baud_{115200};
  std::string frame_id_;
  std::string base_frame_id_;
  bool use_ellipsoid_height_{true};
  bool publish_diag_{true};
  double log_throttle_sec_{1.0};

  int fd_{-1};
  std::atomic<bool> running_{false};
  std::thread read_thread_;

  rclcpp::TimerBase::SharedPtr publish_timer_;

  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr course_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr heading_pub_;
  rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr time_ref_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;

  std::mutex data_mtx_;
  GgaData last_gga_;
  RmcData last_rmc_;
  VtgData last_vtg_;
  GstData last_gst_;
  ZdaData last_zda_;
  ThsData last_ths_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Um982NmeaDriverNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
