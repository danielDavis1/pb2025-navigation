#!/usr/bin/env python3

from typing import Optional

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String


class RouteTaskManager(Node):
    def __init__(self) -> None:
        super().__init__("route_task_manager")

        self.declare_parameter("mode_topic", "/task_manager/mode")
        self.declare_parameter("backend_topic", "/task_manager/backend")
        self.declare_parameter("status_topic", "/task_manager/status")
        self.declare_parameter("selected_backend", "detour")
        self.declare_parameter("selected_mode", "manual_route")
        self.declare_parameter("pause_topic", "/pause_follow_path")
        self.declare_parameter("resume_topic", "/resume_follow_path")
        self.declare_parameter("stop_topic", "/stop_follow_path")
        self.declare_parameter("detour_active_topic", "/detour_manager/active")

        self.mode_topic = self.get_parameter("mode_topic").value
        self.backend_topic = self.get_parameter("backend_topic").value
        self.status_topic = self.get_parameter("status_topic").value
        self.selected_backend = self.get_parameter("selected_backend").value
        self.selected_mode = self.get_parameter("selected_mode").value
        self.pause_topic = self.get_parameter("pause_topic").value
        self.resume_topic = self.get_parameter("resume_topic").value
        self.stop_topic = self.get_parameter("stop_topic").value
        self.detour_active_topic = self.get_parameter("detour_active_topic").value

        self.detour_active = False
        self.last_status: Optional[str] = None

        self.mode_sub = self.create_subscription(String, self.mode_topic, self.on_mode, 10)
        self.backend_sub = self.create_subscription(String, self.backend_topic, self.on_backend, 10)
        self.detour_active_sub = self.create_subscription(Bool, self.detour_active_topic, self.on_detour_active, 10)

        self.pause_pub = self.create_publisher(Empty, self.pause_topic, 10)
        self.resume_pub = self.create_publisher(Empty, self.resume_topic, 10)
        self.stop_pub = self.create_publisher(Empty, self.stop_topic, 10)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)

        self.add_on_set_parameters_callback(self.on_params)
        self.publish_status("initialized")

    def on_params(self, params):
        for p in params:
            if p.name == "selected_backend":
                self.selected_backend = p.value
            elif p.name == "selected_mode":
                self.selected_mode = p.value
        self.publish_status("param_updated")
        result = SetParametersResult()
        result.successful = True
        return result

    def on_detour_active(self, msg: Bool) -> None:
        self.detour_active = bool(msg.data)
        self.publish_status("detouring" if self.detour_active else "tracking")

    def on_mode(self, msg: String) -> None:
        mode = (msg.data or "").strip()
        if not mode:
            return
        self.selected_mode = mode
        if mode == "manual_route":
            self.publish_resume()
        elif mode == "pause":
            self.publish_pause()
        elif mode == "stop":
            self.publish_stop()
        self.publish_status(f"mode:{mode}")

    def on_backend(self, msg: String) -> None:
        backend = (msg.data or "").strip()
        if not backend:
            return
        self.selected_backend = backend
        self.publish_status(f"backend:{backend}")

    def publish_pause(self) -> None:
        self.pause_pub.publish(Empty())

    def publish_resume(self) -> None:
        if self.selected_backend == "detour":
            self.resume_pub.publish(Empty())

    def publish_stop(self) -> None:
        self.stop_pub.publish(Empty())

    def publish_status(self, status: str) -> None:
        composed = f"mode={self.selected_mode};backend={self.selected_backend};detour_active={int(self.detour_active)};status={status}"
        if composed == self.last_status:
            return
        self.last_status = composed
        self.status_pub.publish(String(data=composed))
        self.get_logger().info(composed)


def main() -> None:
    rclpy.init()
    node = RouteTaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
