#!/usr/bin/env python3
"""
ROS 2 Humble Camera + AprilTag 36h11 node for Freenove ESP32-S3 WROOM + OV3660.

Supports simultaneous dual transport:
  - source_mode='usb'  : High-speed framed binary JPEG over USB UART0 (/dev/ttyUSB1) or OTG (/dev/ttyACM*)
  - source_mode='wifi' : Raw TCP MJPEG stream over Wi-Fi (http://<IP>:81/stream)
  - source_mode='auto' : Tries USB first, automatically falls back to Wi-Fi

Published topics:
  /esp32_cam/image_raw/compressed       (sensor_msgs/CompressedImage)
  /esp32_cam/image_raw                  (sensor_msgs/Image, bgr8)
  /esp32_cam/camera_info                (sensor_msgs/CameraInfo)
  /esp32_cam/apriltag_debug/compressed  (sensor_msgs/CompressedImage)
  /esp32_cam/apriltag_pose              (geometry_msgs/PoseStamped)
  /cmd_vel                              (geometry_msgs/Twist, ONLY if enable_follow_cmd_vel=True)
"""

from __future__ import annotations

import math
import socket
import struct
import threading
import time
import urllib.parse
from typing import Optional, Tuple

import cv2
from geometry_msgs.msg import PoseStamped, Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
import serial

USB_MAGIC = b"\xaa\x55JP"
USB_FOOTER = b"\x55\xaa"
USB_HDR_SIZE = 12
USB_FTR_SIZE = 2


def _rot_matrix_to_quat(R: np.ndarray) -> Tuple[float, float, float, float]:
    """Convert 3x3 rotation matrix to (x, y, z, w) quaternion without scipy."""
    t = float(R[0, 0] + R[1, 1] + R[2, 2])
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    return float(qx), float(qy), float(qz), float(qw)


class _UsbStreamClient:
    def __init__(self, port: str, baud: int, framesize: int, quality: int):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 1.5
        self.ser.dsrdtr = False
        self.ser.rtscts = False
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.ser.dtr = False
        self.ser.rts = False
        self.buf = bytearray()

        self._send_cmd("USB_STOP")
        time.sleep(0.08)
        self.ser.reset_input_buffer()
        self._send_cmd(f"SET framesize {int(framesize)}")
        time.sleep(0.05)
        self._send_cmd(f"SET quality {int(quality)}")
        time.sleep(0.05)
        self._send_cmd("USB_START")

    def _send_cmd(self, cmd: str) -> None:
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()

    def read_frame(self, timeout_s: float = 2.5) -> Optional[bytes]:
        t0 = time.time()
        while (time.time() - t0) < timeout_s:
            idx = self.buf.find(USB_MAGIC)
            if idx < 0:
                if len(self.buf) > 4:
                    del self.buf[:-3]
                chunk = self.ser.read(max(1, min(65536, self.ser.in_waiting or 4096)))
                if chunk:
                    self.buf.extend(chunk)
                continue

            if idx > 0:
                del self.buf[:idx]

            if len(self.buf) < USB_HDR_SIZE:
                chunk = self.ser.read(max(1, min(65536, self.ser.in_waiting or 4096)))
                if not chunk:
                    continue
                self.buf.extend(chunk)
                continue

            _, length, _, _ = struct.unpack("<4sIHH", self.buf[:USB_HDR_SIZE])
            if length < 100 or length > 500_000:
                del self.buf[:4]
                continue

            need = USB_HDR_SIZE + length + USB_FTR_SIZE
            if len(self.buf) < need:
                chunk = self.ser.read(max(1, min(65536, self.ser.in_waiting or (need - len(self.buf)))))
                if not chunk:
                    continue
                self.buf.extend(chunk)
                continue

            jpg = bytes(self.buf[USB_HDR_SIZE:USB_HDR_SIZE + length])
            ftr = bytes(self.buf[USB_HDR_SIZE + length:need])
            del self.buf[:need]
            if ftr == USB_FOOTER and jpg[:2] == b"\xff\xd8" and jpg[-2:] == b"\xff\xd9":
                return jpg
        return None

    def close(self) -> None:
        try:
            self._send_cmd("USB_STOP")
        except Exception:
            pass
        try:
            self.ser.close()
        except Exception:
            pass


class _WifiMjpegClient:
    def __init__(self, url: str, timeout: float = 4.0):
        parsed = urllib.parse.urlparse(url)
        host = parsed.hostname or "192.168.61.140"
        port = parsed.port or 81
        path = parsed.path or "/stream"
        if parsed.query:
            path = f"{path}?{parsed.query}"

        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(timeout)
        self.sock.sendall(
            f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nConnection: close\r\n\r\n".encode("ascii")
        )
        self.buf = bytearray()
        self.header_parsed = False

    def read_frame(self, timeout_s: float = 4.0) -> Optional[bytes]:
        t0 = time.time()
        while (time.time() - t0) < timeout_s:
            if not self.header_parsed:
                idx = self.buf.find(b"\r\n\r\n")
                if idx >= 0:
                    del self.buf[: idx + 4]
                    self.header_parsed = True
                else:
                    chunk = self.sock.recv(65536)
                    if not chunk:
                        return None
                    self.buf.extend(chunk)
                    continue

            soi = self.buf.find(b"\xff\xd8")
            if soi >= 0:
                eoi = self.buf.find(b"\xff\xd9", soi + 2)
                if eoi >= 0:
                    jpg = bytes(self.buf[soi:eoi + 2])
                    del self.buf[:eoi + 2]
                    return jpg
                if soi > 0:
                    del self.buf[:soi]
            elif len(self.buf) > 16:
                del self.buf[:-2]

            chunk = self.sock.recv(65536)
            if not chunk:
                return None
            self.buf.extend(chunk)
        return None

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


class Esp32CamNode(Node):
    def __init__(self) -> None:
        super().__init__("esp32_cam_node")

        self.declare_parameter("source_mode", "auto")
        self.declare_parameter("usb_port", "/dev/ttyUSB1")
        self.declare_parameter("usb_baud", 2000000)
        self.declare_parameter("wifi_url", "http://192.168.61.140:81/stream")
        self.declare_parameter("framesize", 10)  # VGA 640x480
        self.declare_parameter("quality", 14)
        self.declare_parameter("frame_id", "esp32_cam_optical_frame")
        self.declare_parameter("enable_apriltag", True)
        self.declare_parameter("apriltag_size_m", 0.08)
        self.declare_parameter("enable_follow_cmd_vel", False)
        self.declare_parameter("follow_target_dist_m", 0.45)

        self.source_mode = str(self.get_parameter("source_mode").value).lower()
        self.usb_port = str(self.get_parameter("usb_port").value)
        self.usb_baud = int(self.get_parameter("usb_baud").value)
        self.wifi_url = str(self.get_parameter("wifi_url").value)
        self.framesize = int(self.get_parameter("framesize").value)
        self.quality = int(self.get_parameter("quality").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.enable_apriltag = bool(self.get_parameter("enable_apriltag").value)
        self.tag_size_m = float(self.get_parameter("apriltag_size_m").value)
        self.enable_follow = bool(self.get_parameter("enable_follow_cmd_vel").value)
        self.target_dist = float(self.get_parameter("follow_target_dist_m").value)

        self.pub_comp = self.create_publisher(CompressedImage, "/esp32_cam/image_raw/compressed", qos_profile_sensor_data)
        self.pub_img = self.create_publisher(Image, "/esp32_cam/image_raw", qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, "/esp32_cam/camera_info", qos_profile_sensor_data)
        self.pub_dbg = self.create_publisher(CompressedImage, "/esp32_cam/apriltag_debug/compressed", qos_profile_sensor_data)
        self.pub_pose = self.create_publisher(PoseStamped, "/esp32_cam/apriltag_pose", 10)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10) if self.enable_follow else None

        # OpenCV AprilTag 36h11 detector (supports OpenCV 4.5.x on Ubuntu 22.04 and 4.7+/5.0)
        self.aruco_dict = None
        self.aruco_params = None
        self.aruco_detector = None
        if self.enable_apriltag and hasattr(cv2, "aruco"):
            if hasattr(cv2.aruco, "getPredefinedDictionary"):
                self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            else:
                self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
            if hasattr(cv2.aruco, "ArucoDetector"):
                self.aruco_params = cv2.aruco.DetectorParameters()
                self.aruco_detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            else:
                self.aruco_params = cv2.aruco.DetectorParameters_create()
        elif self.enable_apriltag:
            self.get_logger().warning("cv2.aruco not available; AprilTag detection disabled.")
            self.enable_apriltag = False

        half = self.tag_size_m / 2.0
        self.obj_pts = np.array(
            [
                [-half,  half, 0.0],
                [ half,  half, 0.0],
                [ half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float32,
        )

        self._stop_evt = threading.Event()
        self._fps = 0.0
        self._prev_t = time.time()
        self._active_transport = "none"
        self._worker = threading.Thread(target=self._capture_loop, daemon=True)
        self._worker.start()

        self.get_logger().info(
            f"esp32_cam_node started (mode={self.source_mode}, usb={self.usb_port}@{self.usb_baud}, "
            f"wifi={self.wifi_url}, apriltag={self.enable_apriltag}, follow={self.enable_follow})"
        )

    def _connect_source(self):
        if self.source_mode in ("usb", "auto"):
            try:
                client = _UsbStreamClient(self.usb_port, self.usb_baud, self.framesize, self.quality)
                self._active_transport = f"USB:{self.usb_port}"
                self.get_logger().info(f"Connected camera via {self._active_transport}")
                return client
            except Exception as exc:
                self.get_logger().warning(f"USB camera connect failed ({self.usb_port}): {exc}")
                if self.source_mode == "usb":
                    return None

        if self.source_mode in ("wifi", "auto"):
            try:
                client = _WifiMjpegClient(self.wifi_url)
                self._active_transport = f"WIFI:{self.wifi_url}"
                self.get_logger().info(f"Connected camera via {self._active_transport}")
                return client
            except Exception as exc:
                self.get_logger().warning(f"Wi-Fi camera connect failed ({self.wifi_url}): {exc}")
        return None

    def _capture_loop(self) -> None:
        while not self._stop_evt.is_set() and rclpy.ok():
            client = self._connect_source()
            if client is None:
                time.sleep(1.5)
                continue

            try:
                while not self._stop_evt.is_set() and rclpy.ok():
                    jpg = client.read_frame()
                    if jpg is None:
                        self.get_logger().warning(f"Stream stalled on {self._active_transport}, reconnecting...")
                        break
                    self._process_and_publish(jpg)
            except Exception as exc:
                self.get_logger().warning(f"Stream error on {self._active_transport}: {exc}")
            finally:
                client.close()
                time.sleep(0.5)

    def _process_and_publish(self, jpg: bytes) -> None:
        stamp = self.get_clock().now().to_msg()
        now = time.time()
        inst_fps = 1.0 / max(1e-3, now - self._prev_t)
        self._prev_t = now
        self._fps = inst_fps if self._fps == 0.0 else (self._fps * 0.8 + inst_fps * 0.2)

        # 1. CompressedImage
        cmsg = CompressedImage()
        cmsg.header.stamp = stamp
        cmsg.header.frame_id = self.frame_id
        cmsg.format = "jpeg"
        cmsg.data = jpg
        self.pub_comp.publish(cmsg)

        # Decode once if needed for Image / CameraInfo / AprilTag
        frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        h, w = frame.shape[:2]

        # 2. Raw Image (bgr8)
        imsg = Image()
        imsg.header.stamp = stamp
        imsg.header.frame_id = self.frame_id
        imsg.height = h
        imsg.width = w
        imsg.encoding = "bgr8"
        imsg.is_bigendian = 0
        imsg.step = w * 3
        imsg.data = frame.tobytes()
        self.pub_img.publish(imsg)

        # 3. Approximate CameraInfo for OV3660 (~60 deg HFOV)
        fx = fy = float(w) * 0.85
        cx, cy = w / 2.0, h / 2.0
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = w
        info.height = h
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(info)

        # 4. AprilTag 36h11 detection + optional /cmd_vel visual follow
        if self.enable_apriltag and self.aruco_dict is not None:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if self.aruco_detector is not None:
                corners, ids, _ = self.aruco_detector.detectMarkers(gray)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

            dbg = frame.copy()
            closest = None
            if ids is not None and len(ids) > 0:
                cam_mtx = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
                dist = np.zeros((4, 1), dtype=np.float64)
                pnp_flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)

                for i, tid in enumerate(ids.flatten()):
                    img_pts = corners[i].reshape(4, 2).astype(np.float32)
                    ok, rvec, tvec = cv2.solvePnP(self.obj_pts, img_pts, cam_mtx, dist, flags=pnp_flag)
                    if not ok:
                        continue
                    tx, ty, tz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
                    dist_m = math.sqrt(tx * tx + ty * ty + tz * tz)
                    if closest is None or dist_m < closest[0]:
                        closest = (dist_m, int(tid), tx, ty, tz, rvec)

                    pts = img_pts.astype(np.int32)
                    cv2.polylines(dbg, [pts], True, (0, 255, 0), 2)
                    cv2.putText(
                        dbg,
                        f"Tag {int(tid)} {dist_m:.2f}m",
                        (int(pts[:, 0].mean()) - 45, max(20, int(pts[:, 1].mean()) - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 255, 0),
                        2,
                        cv2.LINE_AA,
                    )

            if closest is not None:
                dist_m, tid, tx, ty, tz, rvec = closest
                rot_m, _ = cv2.Rodrigues(rvec)
                qx, qy, qz, qw = _rot_matrix_to_quat(rot_m)

                pmsg = PoseStamped()
                pmsg.header.stamp = stamp
                pmsg.header.frame_id = self.frame_id
                pmsg.pose.position.x = tx
                pmsg.pose.position.y = ty
                pmsg.pose.position.z = tz
                pmsg.pose.orientation.x = qx
                pmsg.pose.orientation.y = qy
                pmsg.pose.orientation.z = qz
                pmsg.pose.orientation.w = qw
                self.pub_pose.publish(pmsg)

                if self.pub_cmd is not None:
                    tw = Twist()
                    err_z = tz - self.target_dist
                    if abs(err_z) > 0.05:
                        tw.linear.x = max(-0.18, min(0.18, 0.5 * err_z))
                    yaw_err = math.atan2(tx, max(0.05, tz))
                    tw.angular.z = max(-0.6, min(0.6, -1.2 * yaw_err))
                    self.pub_cmd.publish(tw)
            elif self.pub_cmd is not None:
                self.pub_cmd.publish(Twist())

            cv2.putText(
                dbg,
                f"{self._active_transport} | {w}x{h} | {self._fps:.1f} FPS",
                (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
            ok, buf = cv2.imencode(".jpg", dbg, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                dmsg = CompressedImage()
                dmsg.header.stamp = stamp
                dmsg.header.frame_id = self.frame_id
                dmsg.format = "jpeg"
                dmsg.data = buf.tobytes()
                self.pub_dbg.publish(dmsg)

    def destroy_node(self) -> bool:
        self._stop_evt.set()
        if self._worker.is_alive():
            self._worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Esp32CamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
