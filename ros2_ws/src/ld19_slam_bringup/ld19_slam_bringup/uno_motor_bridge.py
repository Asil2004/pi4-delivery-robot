#!/usr/bin/env python3
"""
ROS 2 node bridging /cmd_vel (geometry_msgs/msg/Twist) on Raspberry Pi 4
to Arduino Uno + L293D Motor Shield V1 over USB serial (/dev/ttyACM0).
"""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
import serial


class UnoMotorBridge(Node):
    """Stream Twist velocity commands to Arduino Uno at 20 Hz with watchdog safety."""

    def __init__(self) -> None:
        super().__init__('uno_motor_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('send_rate_hz', 20.0)

        self._port = str(self.get_parameter('port').value)
        self._baud = int(self.get_parameter('baudrate').value)
        self._timeout = float(self.get_parameter('cmd_timeout_sec').value)
        rate_hz = max(float(self.get_parameter('send_rate_hz').value), 5.0)

        self._ser = None
        self._last_twist = Twist()
        self._last_cmd_time = 0.0
        self._last_reconnect_try = 0.0

        self._connect_serial()
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_timer(1.0 / rate_hz, self._on_timer)

    def _connect_serial(self) -> None:
        now = time.monotonic()
        if now - self._last_reconnect_try < 2.0:
            return
        self._last_reconnect_try = now
        try:
            self._ser = serial.Serial(self._port, self._baud, timeout=0.05)
            # Arduino Uno resets on DTR open; wait briefly for bootloader
            time.sleep(1.8)
            self._ser.reset_input_buffer()
            self.get_logger().info(f'Connected to Arduino Uno on {self._port} @ {self._baud} baud')
        except Exception as exc:
            self._ser = None
            self.get_logger().warn(f'Waiting for Arduino Uno on {self._port}: {exc}')

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_twist = msg
        self._last_cmd_time = time.monotonic()

    def _send_line(self, line: str) -> None:
        if self._ser is None or not self._ser.is_open:
            self._connect_serial()
            return
        try:
            self._ser.write(line.encode('ascii'))
        except Exception as exc:
            self.get_logger().warn(f'Serial write failed ({exc}); reconnecting...')
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _on_timer(self) -> None:
        now = time.monotonic()
        if self._last_cmd_time == 0.0 or (now - self._last_cmd_time) > self._timeout:
            self._send_line('STOP\n')
            return
        vx = float(self._last_twist.linear.x)
        vy = float(self._last_twist.linear.y)
        wz = float(self._last_twist.angular.z)
        self._send_line(f'V,{vx:.3f},{vy:.3f},{wz:.3f}\n')

    def shutdown(self) -> None:
        if self._ser is not None and self._ser.is_open:
            try:
                self._ser.write(b'STOP\n')
                self._ser.flush()
                self._ser.close()
            except Exception:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UnoMotorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
