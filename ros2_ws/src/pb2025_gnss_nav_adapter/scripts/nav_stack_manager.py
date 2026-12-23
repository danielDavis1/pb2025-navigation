#!/usr/bin/env python3

import time
from typing import List

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node


PRIMARY_STATE_UNCONFIGURED = 1
PRIMARY_STATE_INACTIVE = 2
PRIMARY_STATE_ACTIVE = 3


class NavStackManager(Node):
    def __init__(self) -> None:
        super().__init__("nav_stack_manager")
        self.declare_parameter(
            "managed_nodes",
            [
                "/controller_server",
                "/smoother_server",
                "/planner_server",
                "/behavior_server",
                "/bt_navigator",
                "/waypoint_follower",
                "/velocity_smoother",
                "/collision_monitor",
            ],
        )
        self.declare_parameter("wait_service_timeout_sec", 20.0)
        self.declare_parameter("transition_timeout_sec", 8.0)
        self.declare_parameter("retry_period_sec", 1.0)
        self.declare_parameter("settle_period_sec", 0.5)

        self.managed_nodes: List[str] = list(self.get_parameter("managed_nodes").value)
        self.wait_service_timeout = float(self.get_parameter("wait_service_timeout_sec").value)
        self.transition_timeout = float(self.get_parameter("transition_timeout_sec").value)
        self.retry_period = float(self.get_parameter("retry_period_sec").value)
        self.settle_period = float(self.get_parameter("settle_period_sec").value)

    def wait_for_service(self, client, label: str) -> bool:
        deadline = time.time() + self.wait_service_timeout
        while rclpy.ok() and time.time() < deadline:
            if client.wait_for_service(timeout_sec=1.0):
                return True
            self.get_logger().info(f"Waiting for service {label} ...")
        self.get_logger().error(f"Timed out waiting for service {label}")
        return False

    def get_state(self, node_name: str) -> int:
        client = self.create_client(GetState, f"{node_name}/get_state")
        if not self.wait_for_service(client, f"{node_name}/get_state"):
            return -1
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.transition_timeout)
        if not future.done() or future.result() is None:
            self.get_logger().error(f"Failed to get state for {node_name}")
            return -1
        result = future.result()
        return result.current_state.id

    def change_state(self, node_name: str, transition_id: int) -> bool:
        client = self.create_client(ChangeState, f"{node_name}/change_state")
        if not self.wait_for_service(client, f"{node_name}/change_state"):
            return False
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.transition_timeout)
        if not future.done() or future.result() is None:
            self.get_logger().error(f"Transition {transition_id} timed out for {node_name}")
            return False
        ok = bool(future.result().success)
        if not ok:
            self.get_logger().warning(f"Transition {transition_id} rejected for {node_name}")
        return ok

    def ensure_inactive(self, node_name: str) -> bool:
        while rclpy.ok():
            state = self.get_state(node_name)
            if state < 0:
                return False
            if state == PRIMARY_STATE_INACTIVE:
                return True
            if state == PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f"{node_name} already active, skipping configure")
                return True
            if state == PRIMARY_STATE_UNCONFIGURED:
                self.get_logger().info(f"Configuring {node_name}")
                if self.change_state(node_name, Transition.TRANSITION_CONFIGURE):
                    time.sleep(self.settle_period)
                else:
                    time.sleep(self.retry_period)
            else:
                self.get_logger().warning(f"{node_name} in unexpected state {state}, waiting")
                time.sleep(self.retry_period)

    def ensure_active(self, node_name: str) -> bool:
        while rclpy.ok():
            state = self.get_state(node_name)
            if state < 0:
                return False
            if state == PRIMARY_STATE_ACTIVE:
                return True
            if state == PRIMARY_STATE_INACTIVE:
                self.get_logger().info(f"Activating {node_name}")
                if self.change_state(node_name, Transition.TRANSITION_ACTIVATE):
                    time.sleep(self.settle_period)
                else:
                    time.sleep(self.retry_period)
            elif state == PRIMARY_STATE_UNCONFIGURED:
                if not self.ensure_inactive(node_name):
                    return False
            else:
                self.get_logger().warning(f"{node_name} in unexpected state {state}, waiting")
                time.sleep(self.retry_period)

    def run(self) -> int:
        for node in self.managed_nodes:
            if not self.ensure_inactive(node):
                return 1
        for node in self.managed_nodes:
            if not self.ensure_active(node):
                return 1
        self.get_logger().info("Managed nav stack is active.")
        while rclpy.ok():
            for node in self.managed_nodes:
                state = self.get_state(node)
                if state != PRIMARY_STATE_ACTIVE:
                    self.get_logger().warning(f"{node} left active state ({state}), trying to recover.")
                    self.ensure_active(node)
            time.sleep(self.retry_period)
        return 0


def main() -> None:
    rclpy.init()
    node = NavStackManager()
    try:
        rc = node.run()
        if rc == 0:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
