#!/usr/bin/env python3

import math
import struct
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

try:
    import serial
except ImportError as exc:
    serial = None
    SERIAL_IMPORT_ERROR = exc
else:
    SERIAL_IMPORT_ERROR = None


FRAME_HEAD = 0xFC
FRAME_END = 0xFD
TYPE_IMU = 0x40
TYPE_AHRS = 0x41
IMU_LEN = 0x38
AHRS_LEN = 0x30


def crc8(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            if crc & 0x01:
                crc = (crc >> 1) ^ 0x8C
            else:
                crc >>= 1
            crc &= 0xFF
    return crc


def crc16(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def normalize_quaternion(x: float, y: float, z: float, w: float) -> tuple[float, float, float, float]:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    return x / norm, y / norm, z / norm, w / norm


def multiply_quaternion(
    lhs: tuple[float, float, float, float],
    rhs: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    lx, ly, lz, lw = lhs
    rx, ry, rz, rw = rhs
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


class N100ImuDriver(Node):
    def __init__(self) -> None:
        super().__init__("n100_imu_driver")
        if serial is None:
            raise RuntimeError(f"python3-serial is required: {SERIAL_IMPORT_ERROR}")

        self.declare_parameter("port", "/dev/ttyUSB1")
        self.declare_parameter("baudrate", 921600)
        self.declare_parameter("topic", "/imu")
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("timeout_sec", 0.2)
        self.declare_parameter("exclusive", True)
        self.declare_parameter("convert_frd_to_flu", True)
        self.declare_parameter("orientation_covariance", [0.01, 0.01, 0.01])
        self.declare_parameter("angular_velocity_covariance", [0.01, 0.01, 0.01])
        self.declare_parameter("linear_acceleration_covariance", [0.05, 0.05, 0.05])

        self.port = str(self.get_parameter("port").value)
        self.baudrate = int(self.get_parameter("baudrate").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.timeout_sec = float(self.get_parameter("timeout_sec").value)
        self.exclusive = bool(self.get_parameter("exclusive").value)
        self.convert_frd_to_flu = bool(self.get_parameter("convert_frd_to_flu").value)
        topic = str(self.get_parameter("topic").value)
        self.orientation_cov = self._diag_cov("orientation_covariance")
        self.angular_velocity_cov = self._diag_cov("angular_velocity_covariance")
        self.linear_acceleration_cov = self._diag_cov("linear_acceleration_covariance")

        self.pub = self.create_publisher(Imu, topic, qos_profile_sensor_data)
        self.latest_accel: Optional[tuple[float, float, float]] = None
        self.latest_gyro: Optional[tuple[float, float, float]] = None
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f"Reading N100 IMU from {self.port} at {self.baudrate}, publishing {topic}")

    def destroy_node(self) -> bool:
        self._stop_event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        return super().destroy_node()

    def _diag_cov(self, parameter_name: str) -> list[float]:
        values = [float(v) for v in self.get_parameter(parameter_name).value]
        if len(values) != 3:
            raise ValueError(f"{parameter_name} must contain three diagonal values")
        cov = [0.0] * 9
        cov[0], cov[4], cov[8] = values
        return cov

    def _read_loop(self) -> None:
        while rclpy.ok() and not self._stop_event.is_set():
            try:
                with serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=self.timeout_sec,
                    exclusive=self.exclusive,
                ) as ser:
                    rx_buffer = bytearray()
                    while rclpy.ok() and not self._stop_event.is_set():
                        chunk = ser.read(1)
                        if chunk:
                            rx_buffer.extend(chunk)
                            waiting = ser.in_waiting
                            if waiting:
                                rx_buffer.extend(ser.read(waiting))
                            self._consume_buffer(rx_buffer)
            except Exception as exc:
                if rclpy.ok() and not self._stop_event.is_set():
                    self.get_logger().error(f"IMU serial read failed: {exc}")
                self._stop_event.wait(1.0)

    def _consume_buffer(self, rx_buffer: bytearray) -> None:
        while len(rx_buffer) >= 7:
            head_index = rx_buffer.find(bytes([FRAME_HEAD]))
            if head_index < 0:
                rx_buffer.clear()
                return
            if head_index > 0:
                del rx_buffer[:head_index]
            if len(rx_buffer) < 7:
                return

            header = bytes(rx_buffer[:7])
            data_type = header[1]
            data_size = header[2]
            expected_len = {TYPE_IMU: IMU_LEN, TYPE_AHRS: AHRS_LEN}.get(data_type)
            if expected_len is None or data_size != expected_len:
                del rx_buffer[0]
                continue
            if crc8(header[:4]) != header[4]:
                self.get_logger().warn("N100 header CRC8 mismatch", throttle_duration_sec=1.0)
                del rx_buffer[0]
                continue

            frame_size = 7 + data_size + 1
            if len(rx_buffer) < frame_size:
                return

            frame = bytes(rx_buffer[:frame_size])
            payload = frame[7:-1]
            if frame[-1] != FRAME_END:
                self.get_logger().warn("N100 frame end mismatch", throttle_duration_sec=1.0)
                del rx_buffer[0]
                continue

            expected_crc16 = header[6] | (header[5] << 8)
            if crc16(payload) != expected_crc16:
                self.get_logger().warn("N100 payload CRC16 mismatch", throttle_duration_sec=1.0)
                del rx_buffer[0]
                continue

            del rx_buffer[:frame_size]
            if data_type == TYPE_IMU:
                self._handle_imu_payload(payload)
            elif data_type == TYPE_AHRS:
                self._handle_ahrs_payload(payload)

    def _handle_imu_payload(self, payload: bytes) -> None:
        fields = struct.unpack("<12fq", payload)
        gyro = (fields[0], fields[1], fields[2])
        accel = (fields[3], fields[4], fields[5])
        if self.convert_frd_to_flu:
            gyro = (gyro[0], -gyro[1], -gyro[2])
            accel = (accel[0], -accel[1], -accel[2])
        self.latest_gyro = gyro
        self.latest_accel = accel

    def _handle_ahrs_payload(self, payload: bytes) -> None:
        fields = struct.unpack("<10fq", payload)
        roll_speed, pitch_speed, heading_speed = fields[0], fields[1], fields[2]
        qw, qx, qy, qz = fields[6], fields[7], fields[8], fields[9]
        qx, qy, qz, qw = normalize_quaternion(qx, qy, qz, qw)
        if self.convert_frd_to_flu:
            qx, qy, qz, qw = normalize_quaternion(
                *multiply_quaternion((qx, qy, qz, qw), (1.0, 0.0, 0.0, 0.0))
            )
            roll_speed, pitch_speed, heading_speed = roll_speed, -pitch_speed, -heading_speed

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        msg.angular_velocity.x = roll_speed
        msg.angular_velocity.y = pitch_speed
        msg.angular_velocity.z = heading_speed

        accel = self.latest_accel
        if accel is not None:
            msg.linear_acceleration.x = accel[0]
            msg.linear_acceleration.y = accel[1]
            msg.linear_acceleration.z = accel[2]
            msg.linear_acceleration_covariance = self.linear_acceleration_cov
        else:
            msg.linear_acceleration_covariance[0] = -1.0

        msg.orientation_covariance = self.orientation_cov
        msg.angular_velocity_covariance = self.angular_velocity_cov
        if rclpy.ok() and not self._stop_event.is_set():
            self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = N100ImuDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
