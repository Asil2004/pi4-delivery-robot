#!/usr/bin/env python3
"""
Fixed-beam REP-117 LaserScan normalizer for LDRobot LD19.

ldlidar_stl_ros2 emits variable beam counts (e.g., 397-435 rays) and NaNs on
every revolution, which causes slam_toolbox (Karto) to drop mismatched scans.
This node bins valid readings into exactly 360 evenly spaced beams covering
[-pi, pi) with no NaNs (empty bins are +inf) and publishes on /scan with
RELIABLE QoS.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

NUM_BEAMS = 360
ANGLE_MIN = -math.pi
ANGLE_INC = 2.0 * math.pi / NUM_BEAMS
ANGLE_MAX = ANGLE_MIN + (NUM_BEAMS - 1) * ANGLE_INC
RANGE_MIN = 0.15
RANGE_MAX = 10.0


class ScanNormalizer(Node):
    def __init__(self) -> None:
        super().__init__('scan_normalizer')
        self.declare_parameter('input_topic', '/scan_raw')
        self.declare_parameter('output_topic', '/scan')
        in_topic = str(self.get_parameter('input_topic').value)
        out_topic = str(self.get_parameter('output_topic').value)

        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.pub = self.create_publisher(LaserScan, out_topic, pub_qos)
        self.sub = self.create_subscription(
            LaserScan,
            in_topic,
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Normalizing {in_topic} -> {out_topic} ({NUM_BEAMS} fixed beams, '
            f'[{RANGE_MIN:.2f}, {RANGE_MAX:.2f}] m, RELIABLE QoS)'
        )

    def _on_scan(self, msg: LaserScan) -> None:
        ranges = [math.inf] * NUM_BEAMS
        has_int = len(msg.intensities) == len(msg.ranges)
        intensities = [0.0] * NUM_BEAMS if has_int else []

        angle = float(msg.angle_min)
        inc = float(msg.angle_increment)
        two_pi = 2.0 * math.pi

        for idx, r in enumerate(msg.ranges):
            if math.isfinite(r) and RANGE_MIN <= r <= RANGE_MAX:
                wrapped = (angle + math.pi) % two_pi
                bin_idx = int(round(wrapped / ANGLE_INC)) % NUM_BEAMS
                if r < ranges[bin_idx]:
                    ranges[bin_idx] = float(r)
                    if has_int:
                        intensities[bin_idx] = float(msg.intensities[idx])
            angle += inc

        out = LaserScan()
        out.header = msg.header
        out.angle_min = ANGLE_MIN
        out.angle_max = ANGLE_MAX
        out.angle_increment = ANGLE_INC
        out.scan_time = float(msg.scan_time)
        out.time_increment = (out.scan_time / NUM_BEAMS) if out.scan_time > 0.0 else 0.0
        out.range_min = RANGE_MIN
        out.range_max = RANGE_MAX
        out.ranges = ranges
        if has_int:
            out.intensities = intensities
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanNormalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
