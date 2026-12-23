// 订阅 /cmd_vel (Twist) 并通过 TCP 透传 linear.x / angular.z
// 监测远端节点 /stop 的参数 up_to_down_control：
// - 参数为 1：正常发送速度（默认按 1）
// - 参数为 0：停止发送，并立即发送一次 0,0 作为停车指令
//
// 说明：不使用 ParameterEventHandler 的 node 过滤（Humble 上容易匹配不到）
//      改为直接订阅 /parameter_events 并自行按 node+param 过滤，同时加 2Hz 轮询兜底。

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <rclcpp/parameter_client.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>

#include <arpa/inet.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <future>
#include <stdexcept>
#include <string>
#include <vector>

using geometry_msgs::msg::Twist;
using namespace std::chrono_literals;

class TcpRos2Client : public rclcpp::Node {
public:
  TcpRos2Client() : Node("tcp_ros2_client") {
    // TCP 参数
    declare_parameter<std::string>("server_ip", "192.168.1.4");
    declare_parameter<int>("server_port", 8080);

    // 远端控制参数源（你的实际：/stop up_to_down_control）
    declare_parameter<std::string>("control_node", "/stop");
    declare_parameter<std::string>("control_param", "up_to_down_control");

    get_parameter("server_ip", server_ip_);
    get_parameter("server_port", server_port_);
    get_parameter("control_node", control_node_);
    get_parameter("control_param", control_param_);

    // 默认：允许发送（默认=1）
    up_to_down_control_.store(true);

    // 建立 TCP 连接
    sockfd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd_ < 0) {
      RCLCPP_FATAL(get_logger(), "socket() failed");
      throw std::runtime_error("socket");
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(server_port_);
    if (::inet_pton(AF_INET, server_ip_.c_str(), &addr.sin_addr) <= 0) {
      RCLCPP_FATAL(get_logger(), "inet_pton() failed for %s", server_ip_.c_str());
      throw std::runtime_error("inet_pton");
    }

    if (::connect(sockfd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      RCLCPP_FATAL(get_logger(), "connect() failed to %s:%d", server_ip_.c_str(), server_port_);
      throw std::runtime_error("connect");
    }

    RCLCPP_INFO(get_logger(), "Connected to %s:%d", server_ip_.c_str(), server_port_);

    // 订阅 /cmd_vel：透传 linear.x / angular.z
    auto qos = rclcpp::SystemDefaultsQoS();
    sub_cmdvel_ = create_subscription<Twist>(
      "/cmd_vel",
      qos,
      [this](const Twist::SharedPtr msg) {
        // 参数为 0 时：停止透传
        if (!up_to_down_control_.load()) {
          return;
        }
        send_velocity(msg->linear.x, msg->linear.y);
      }
    );

    // 连接远端节点参数服务（用于启动读初值 + 轮询兜底）
    param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      this->get_node_base_interface(),
      this->get_node_topics_interface(),
      this->get_node_graph_interface(),
      this->get_node_services_interface(),
      control_node_
    );

    // 订阅 /parameter_events：自行过滤 node + param（最稳）
    sub_param_events_ = create_subscription<rcl_interfaces::msg::ParameterEvent>(
      "/parameter_events",
      rclcpp::SystemDefaultsQoS(),
      [this](const rcl_interfaces::msg::ParameterEvent::SharedPtr event) {
        if (!event) {
          return;
        }

        // 只处理来自指定节点的事件（你的实际：/stop）
        if (!node_name_match(event->node, control_node_)) {
          return;
        }

        // changed / new 都处理
        (void)apply_from_param_list(event->changed_parameters, "Remote(event)");
        (void)apply_from_param_list(event->new_parameters, "Remote(event)");
      }
    );

    // 启动时拉一次初值（非阻塞轮询 future）
    init_timer_ = create_wall_timer(
      500ms,
      [this]() {
        if (!param_client_ || !param_client_->service_is_ready()) {
          RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            3000,
            "Waiting for parameter service of %s ...",
            control_node_.c_str()
          );
          return;
        }

        if (!init_future_.valid()) {
          init_future_ = param_client_->get_parameters({control_param_});
          return;
        }

        if (init_future_.wait_for(0s) != std::future_status::ready) {
          return;
        }

        const auto params = init_future_.get();
        if (!params.empty()) {
          const bool init_state = param_to_bool(params.front(), /*default=*/true);
          apply_control_state(init_state, "Remote(init)");
        } else {
          RCLCPP_WARN(
            get_logger(),
            "Remote param %s not found on %s, keep default=1",
            control_param_.c_str(),
            control_node_.c_str()
          );
        }

        init_timer_->cancel();
      }
    );

    // 轮询兜底：2Hz（防事件丢失/过滤异常/启动顺序问题）
    poll_timer_ = create_wall_timer(
      500ms,
      [this]() {
        if (!param_client_ || !param_client_->service_is_ready()) {
          return;
        }

        // 上一次请求还没返回，不再发新的
        if (poll_future_.valid() &&
            poll_future_.wait_for(0s) != std::future_status::ready) {
          return;
        }

        if (!poll_future_.valid()) {
          poll_future_ = param_client_->get_parameters({control_param_});
          return;
        }

        if (poll_future_.wait_for(0s) != std::future_status::ready) {
          return;
        }

        const auto params = poll_future_.get();
        poll_future_ = std::shared_future<std::vector<rclcpp::Parameter>>{};

        if (!params.empty()) {
          const bool state = param_to_bool(params.front(), /*default=*/true);
          apply_control_state(state, "Remote(poll)");
        }
      }
    );
  }

  ~TcpRos2Client() override {
    if (sockfd_ >= 0) {
      ::close(sockfd_);
    }
  }

private:
  // 兼容 /stop vs stop 以及命名空间结尾匹配
  static bool node_name_match(const std::string & event_node, const std::string & expected_node) {
    auto norm = [](std::string s) -> std::string {
      if (!s.empty() && s.front() == '/') {
        s.erase(0, 1);
      }
      return s;
    };

    const std::string a = norm(event_node);
    const std::string b = norm(expected_node);

    if (a == b) {
      return true;
    }

    // 允许 /ns/stop 末尾匹配 stop
    if (a.size() > b.size() &&
        a.compare(a.size() - b.size(), b.size(), b) == 0 &&
        a[a.size() - b.size() - 1] == '/') {
      return true;
    }

    return false;
  }

  bool apply_from_param_list(const std::vector<rcl_interfaces::msg::Parameter> & params,
                             const char * src) {
    for (const auto & p : params) {
      if (p.name != control_param_) {
        continue;
      }

      const bool new_state = value_to_bool(p.value, /*default=*/true);
      apply_control_state(new_state, src);
      return true;
    }
    return false;
  }

  static bool value_to_bool(const rcl_interfaces::msg::ParameterValue & v, bool default_value) {
    if (v.type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
      return v.integer_value != 0;
    }
    if (v.type == rcl_interfaces::msg::ParameterType::PARAMETER_BOOL) {
      return v.bool_value;
    }
    return default_value;
  }

  static bool param_to_bool(const rclcpp::Parameter & p, bool default_value) {
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      return p.as_int() != 0;
    }
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      return p.as_bool();
    }
    return default_value;
  }

  void apply_control_state(bool new_state, const char * src) {
    const bool old_state = up_to_down_control_.exchange(new_state);
    if (old_state == new_state) {
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "%s %s/%s changed: %d -> %d",
      src,
      control_node_.c_str(),
      control_param_.c_str(),
      old_state ? 1 : 0,
      new_state ? 1 : 0
    );

    // 1 -> 0：立刻发停车
    if (!new_state) {
      send_velocity(0.0, 0.0);
    }
  }

  void send_velocity(double linear_x, double angular_z) {
    if (sockfd_ < 0) {
      return;
    }

    char line[256];
    std::snprintf(line, sizeof(line), "%.3f,%.3f\n", linear_x, angular_z);

    const ssize_t n = ::send(sockfd_, line, std::strlen(line), 0);
    if (n < 0) {
      RCLCPP_ERROR(get_logger(), "Failed to send message");
    } else {
      RCLCPP_DEBUG(get_logger(), "Sent: %s", line);
    }
  }

private:
  // TCP
  std::string server_ip_;
  int server_port_{8080};
  int sockfd_{-1};

  // 远端控制源
  std::string control_node_{"/stop"};
  std::string control_param_{"up_to_down_control"};
  std::atomic<bool> up_to_down_control_{true};

  // ROS 订阅
  rclcpp::Subscription<Twist>::SharedPtr sub_cmdvel_;
  rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr sub_param_events_;

  // 远端参数 client（启动读取 + 轮询兜底）
  std::shared_ptr<rclcpp::AsyncParametersClient> param_client_;

  // 启动读取（非阻塞）
  rclcpp::TimerBase::SharedPtr init_timer_;
  std::shared_future<std::vector<rclcpp::Parameter>> init_future_;

  // 轮询兜底
  rclcpp::TimerBase::SharedPtr poll_timer_;
  std::shared_future<std::vector<rclcpp::Parameter>> poll_future_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TcpRos2Client>());
  rclcpp::shutdown();
  return 0;
}
