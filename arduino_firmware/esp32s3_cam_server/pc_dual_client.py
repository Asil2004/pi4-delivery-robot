#!/usr/bin/env python3
"""
Dual-mode (USB + Wi-Fi) PC Client & Benchmark for Freenove ESP32-S3 WROOM + OV3660.
Supports:
  - USB UART0 (CH343, 2 Mbps) or Native USB-C OTG (HWCDC) framed binary JPEG stream
  - Wi-Fi raw TCP MJPEG stream (:81/stream)
  - Built-in AprilTag 36h11 detection + 3D pose/distance estimation
  - Auto mode: USB first, automatic Wi-Fi fallback
  - Headless benchmark mode: --bench --mode both

Examples:
  python pc_dual_client.py --mode usb  --port COM25 --baud 2000000
  python pc_dual_client.py --mode wifi --url  http://192.168.61.140:81/stream
  python pc_dual_client.py --mode auto --port COM25 --url http://192.168.61.140:81/stream
  python pc_dual_client.py --bench --mode both --port COM25 --baud 2000000 --ip 192.168.61.140
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import struct
import sys
import threading
import time
import urllib.parse
import urllib.request
from typing import Optional, Tuple

import cv2
import numpy as np
import serial
import serial.tools.list_ports

MAGIC = b"\xaa\x55JP"
FOOTER = b"\x55\xaa"
HDR_SIZE = 12
FTR_SIZE = 2

FRAMESIZE_VGA = 10   # 640x480
FRAMESIZE_SVGA = 11  # 800x600
FRAMESIZE_HD = 13    # 1280x720

OUT_DIR = os.path.dirname(os.path.abspath(__file__))


def resolve_usb_port(port_arg: str) -> str:
    if port_arg.lower() != "auto":
        return port_arg
    ports = list(serial.tools.list_ports.comports())
    # Prefer native ESP32-S3 USB-OTG (0x303A) first, then CH343 USB-UART (0x1A86)
    for vid in (0x303A, 0x1A86):
        for p in ports:
            if p.vid == vid:
                return p.device
    raise RuntimeError("No ESP32-S3 USB serial port found (expected VID 0x303A or 0x1A86)")


class AprilTagTracker:
    """OpenCV AprilTag 36h11 detector compatible with OpenCV 4.5+ and 4.7+/5.0."""

    def __init__(self, tag_size_m: float = 0.08):
        self.tag_size_m = tag_size_m
        self.half = tag_size_m / 2.0
        self.obj_pts = np.array(
            [
                [-self.half,  self.half, 0.0],
                [ self.half,  self.half, 0.0],
                [ self.half, -self.half, 0.0],
                [-self.half, -self.half, 0.0],
            ],
            dtype=np.float32,
        )

        if hasattr(cv2.aruco, "getPredefinedDictionary"):
            self.dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        else:
            self.dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)

        if hasattr(cv2.aruco, "ArucoDetector"):
            self.params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.dict, self.params)
        else:
            self.params = cv2.aruco.DetectorParameters_create()
            self.detector = None

    def detect(self, frame: np.ndarray, draw: bool = True) -> list[dict]:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = frame.shape[:2]
        scale = 1.0
        if w > 800:
            scale = 640.0 / float(w)
            det_gray = cv2.resize(gray, (640, max(1, int(h * scale))), interpolation=cv2.INTER_AREA)
        else:
            det_gray = gray

        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(det_gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(det_gray, self.dict, parameters=self.params)

        results: list[dict] = []
        if ids is None or len(ids) == 0:
            return results

        fx = fy = float(w) * 0.85  # Approximate OV3660 ~60 deg HFOV
        cam_mtx = np.array([[fx, 0.0, w / 2.0], [0.0, fy, h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist = np.zeros((4, 1), dtype=np.float64)

        pnp_flag = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)

        for i, tag_id in enumerate(ids.flatten()):
            img_pts = (corners[i].reshape(4, 2) / scale).astype(np.float32)
            ok, rvec, tvec = cv2.solvePnP(self.obj_pts, img_pts, cam_mtx, dist, flags=pnp_flag)
            dist_m = float(np.linalg.norm(tvec)) if ok else -1.0
            tx, ty, tz = (float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])) if ok else (0.0, 0.0, 0.0)
            results.append({"id": int(tag_id), "dist_m": dist_m, "x": tx, "y": ty, "z": tz})

            if draw:
                pts = img_pts.astype(np.int32)
                cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
                cx, cy = int(pts[:, 0].mean()), int(pts[:, 1].mean())
                label = f"ID:{int(tag_id)} {dist_m:.2f}m" if ok else f"ID:{int(tag_id)}"
                cv2.putText(frame, label, (cx - 45, max(20, cy - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)

        return results


class UsbCamReader:
    """Framed binary JPEG reader over CH343 UART0 or native HWCDC USB."""

    def __init__(self, port: str, baud: int = 2000000, timeout: float = 0.05, reset: bool = False):
        self.port = port
        self.baud = baud
        self._write_lock = threading.Lock()
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = timeout
        self.ser.dsrdtr = False
        self.ser.rtscts = False
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()

        if reset:
            self.ser.dtr = False
            self.ser.rts = True
            time.sleep(0.1)
            self.ser.rts = False
            time.sleep(2.5)
        else:
            # Ensure lines stay inactive so board does not reset
            self.ser.dtr = False
            self.ser.rts = False

        self.buf = bytearray()
        self.corrupt_count = 0
        self.send_cmd("USB_STOP")
        time.sleep(0.08)
        self.ser.reset_input_buffer()

    def send_cmd(self, cmd: str) -> None:
        with self._write_lock:
            self.ser.write((cmd.strip() + "\n").encode("ascii"))
            self.ser.flush()

    def set_params(self, framesize: Optional[int] = None, quality: Optional[int] = None) -> None:
        if framesize is not None:
            self.send_cmd(f"SET framesize {int(framesize)}")
            time.sleep(0.05)
        if quality is not None:
            self.send_cmd(f"SET quality {int(quality)}")
            time.sleep(0.05)

    def set_var(self, var: str, val: int) -> None:
        self.send_cmd(f"SET {var} {int(val)}")

    def start_stream(self) -> None:
        self.buf.clear()
        self.ser.reset_input_buffer()
        self.send_cmd("USB_START")

    def read_frame(self, timeout_s: float = 3.0) -> Optional[Tuple[bytes, int, int]]:
        t0 = time.time()
        while (time.time() - t0) < timeout_s:
            idx = self.buf.find(MAGIC)
            if idx < 0:
                if len(self.buf) > 4:
                    del self.buf[:-3]
                chunk = self.ser.read(max(1, min(65536, self.ser.in_waiting or 4096)))
                if chunk:
                    self.buf.extend(chunk)
                continue

            if idx > 0:
                del self.buf[:idx]

            while len(self.buf) < HDR_SIZE:
                chunk = self.ser.read(max(1, min(65536, self.ser.in_waiting or 4096)))
                if not chunk:
                    if (time.time() - t0) >= timeout_s:
                        return None
                    continue
                self.buf.extend(chunk)

            _, length, width, height = struct.unpack("<4sIHH", self.buf[:HDR_SIZE])
            if length < 100 or length > 500_000:
                self.corrupt_count += 1
                del self.buf[:4]
                continue

            need = HDR_SIZE + length + FTR_SIZE
            while len(self.buf) < need:
                chunk = self.ser.read(max(1, min(65536, self.ser.in_waiting or (need - len(self.buf)))))
                if not chunk:
                    if (time.time() - t0) >= timeout_s:
                        return None
                    continue
                self.buf.extend(chunk)

            jpg = bytes(self.buf[HDR_SIZE:HDR_SIZE + length])
            ftr = bytes(self.buf[HDR_SIZE + length:need])
            del self.buf[:need]

            if ftr == FOOTER and jpg[:2] == b"\xff\xd8" and jpg[-2:] == b"\xff\xd9":
                return jpg, width, height
            self.corrupt_count += 1

        return None

    def close(self) -> None:
        try:
            self.send_cmd("USB_STOP")
            time.sleep(0.05)
        except Exception:
            pass
        try:
            self.ser.close()
        except Exception:
            pass


class WifiCamReader:
    """Raw TCP MJPEG reader with TCP_NODELAY for minimal latency."""

    def __init__(self, url: str, timeout: float = 5.0):
        parsed = urllib.parse.urlparse(url)
        host = parsed.hostname or "192.168.61.140"
        port = parsed.port or 81
        path = parsed.path or "/stream"
        if parsed.query:
            path = f"{path}?{parsed.query}"

        self.host = host
        self.port = port
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(timeout)
        self.sock.sendall(
            f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nConnection: close\r\n\r\n".encode("ascii")
        )
        # Short poll timeout so partial JPEG bytes stay buffered across ticks
        self.sock.settimeout(0.35)
        self.buf = bytearray()
        self.header_parsed = False

    def read_frame(self, timeout_s: float = 0.35) -> Optional[Tuple[bytes, int, int]]:
        t0 = time.time()
        while (time.time() - t0) < timeout_s:
            if not self.header_parsed:
                idx = self.buf.find(b"\r\n\r\n")
                if idx >= 0:
                    del self.buf[: idx + 4]
                    self.header_parsed = True
                else:
                    try:
                        chunk = self.sock.recv(65536)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise ConnectionError("Wi-Fi stream closed by server")
                    self.buf.extend(chunk)
                    continue

            soi = self.buf.find(b"\xff\xd8")
            if soi >= 0:
                eoi = self.buf.find(b"\xff\xd9", soi + 2)
                if eoi >= 0:
                    jpg = bytes(self.buf[soi:eoi + 2])
                    del self.buf[:eoi + 2]
                    return jpg, 0, 0
                if soi > 0:
                    del self.buf[:soi]
            elif len(self.buf) > 16:
                del self.buf[:-2]

            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("Wi-Fi stream closed by server")
            self.buf.extend(chunk)

        return None

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


def wifi_set_control(ip: str, var: str, val: int, timeout: float = 2.0) -> None:
    url = f"http://{ip}/control?var={var}&val={val}"
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        resp.read()


def wifi_get_status(ip: str) -> dict:
    with urllib.request.urlopen(f"http://{ip}/status", timeout=5) as resp:
        return json.loads(resp.read().decode("utf-8"))


def run_benchmark(args: argparse.Namespace) -> int:
    tracker = AprilTagTracker()
    overall_ok = True

    if args.mode in ("wifi", "both"):
        try:
            st = wifi_get_status(args.ip)
            print(f"STATUS_INIT: ip={st.get('ip')} rssi={st.get('rssi')}dBm "
                  f"psram={st.get('free_psram')} uart_baud={st.get('uart_baud')}")
        except Exception as exc:
            print(f"STATUS_INIT: WARN ({exc})")

    if args.mode in ("usb", "both"):
        usb_port = resolve_usb_port(args.port)
        print(f"=== USB BENCHMARK ({usb_port} @ {args.baud}) ===")
        usb = UsbCamReader(usb_port, args.baud, timeout=1.5, reset=args.reset)
        try:
            for label, fs, q, dur, save_it in (
                ("VGA_640x480", FRAMESIZE_VGA, 14, 3.0, False),
                ("HD_1280x720", FRAMESIZE_HD, 12, 3.0, True),
            ):
                usb.send_cmd("USB_STOP")
                time.sleep(0.08)
                usb.set_params(framesize=fs, quality=q)
                time.sleep(0.25)
                usb.corrupt_count = 0
                usb.start_stream()

                frames = 0
                total_bytes = 0
                last_jpg = None
                last_wh = (0, 0)
                t0 = time.time()
                while (time.time() - t0) < dur:
                    res = usb.read_frame(timeout_s=2.0)
                    if res is None:
                        continue
                    jpg, w, h = res
                    frames += 1
                    total_bytes += len(jpg)
                    last_jpg = jpg
                    last_wh = (w, h)

                dt = max(0.001, time.time() - t0)
                fps = frames / dt
                avg_kb = (total_bytes / frames / 1024.0) if frames else 0.0
                mbps = (total_bytes * 8.0 / dt) / 1_000_000.0
                print(f"USB_{label}: frames={frames} corrupt={usb.corrupt_count} fps={fps:.2f} "
                      f"avg_kb={avg_kb:.1f} throughput={mbps:.2f} Mbps res={last_wh[0]}x{last_wh[1]}")
                if frames < 3:
                    overall_ok = False
                if save_it and last_jpg is not None:
                    out_p = os.path.join(OUT_DIR, "usb_capture.jpg")
                    with open(out_p, "wb") as f:
                        f.write(last_jpg)
                    img = cv2.imdecode(np.frombuffer(last_jpg, np.uint8), cv2.IMREAD_COLOR)
                    tags = tracker.detect(img, draw=False) if img is not None else []
                    print(f"USB_SAVED: {out_p} size={img.shape[1]}x{img.shape[0] if img is not None else 0} tags={len(tags)}")
            usb.send_cmd("USB_STOP")
        finally:
            usb.close()

    if args.mode in ("wifi", "both"):
        print(f"=== WI-FI BENCHMARK (http://{args.ip}:81/stream) ===")
        for label, fs, q, dur, save_it in (
            ("VGA_640x480", FRAMESIZE_VGA, 14, 3.0, False),
            ("HD_1280x720", FRAMESIZE_HD, 12, 3.0, True),
        ):
            try:
                wifi_set_control(args.ip, "framesize", fs)
                wifi_set_control(args.ip, "quality", q)
                time.sleep(0.35)
                wf = WifiCamReader(f"http://{args.ip}:81/stream", timeout=5.0)
                frames = 0
                total_bytes = 0
                last_jpg = None
                t0 = time.time()
                try:
                    while (time.time() - t0) < dur:
                        res = wf.read_frame(timeout_s=4.0)
                        if res is None:
                            break
                        jpg, _, _ = res
                        frames += 1
                        total_bytes += len(jpg)
                        last_jpg = jpg
                finally:
                    wf.close()

                dt = max(0.001, time.time() - t0)
                fps = frames / dt
                avg_kb = (total_bytes / frames / 1024.0) if frames else 0.0
                mbps = (total_bytes * 8.0 / dt) / 1_000_000.0
                st = wifi_get_status(args.ip)
                print(f"WIFI_{label}: frames={frames} fps={fps:.2f} esp_fps={st.get('fps', 0):.2f} "
                      f"cap_ms={st.get('capture_ms', 0):.2f} tx_ms={st.get('tx_ms', 0):.2f} "
                      f"avg_kb={avg_kb:.1f} throughput={mbps:.2f} Mbps rssi={st.get('rssi')}dBm")
                if frames < 1:
                    overall_ok = False
                if save_it and last_jpg is not None:
                    out_p = os.path.join(OUT_DIR, "wifi_capture.jpg")
                    with open(out_p, "wb") as f:
                        f.write(last_jpg)
                    img = cv2.imdecode(np.frombuffer(last_jpg, np.uint8), cv2.IMREAD_COLOR)
                    tags = tracker.detect(img, draw=False) if img is not None else []
                    print(f"WIFI_SAVED: {out_p} size={img.shape[1]}x{img.shape[0] if img is not None else 0} tags={len(tags)}")
            except Exception as exc:
                print(f"WIFI_{label}: ERROR ({exc})")
                overall_ok = False

        # Restore defaults
        try:
            wifi_set_control(args.ip, "framesize", FRAMESIZE_HD)
            wifi_set_control(args.ip, "quality", 12)
        except Exception:
            pass

    print(f"RESULT: {'PASS' if overall_ok else 'FAIL'}")
    return 0 if overall_ok else 1


RES_PRESETS = [
    (10, "VGA 640x480"),
    (11, "SVGA 800x600"),
    (12, "XGA 1024x768"),
    (13, "HD 1280x720"),
    (15, "UXGA 1600x1200"),
    (16, "FHD 1920x1080"),
    (19, "3MP 2048x1536"),
]


def _render_ctrl_panel(state: dict, active: str, fps_est: float) -> np.ndarray:
    canvas = np.full((235, 380, 3), (25, 33, 42), dtype=np.uint8)
    fs_idx = state["res_idx"]
    fs_label = RES_PRESETS[fs_idx][1]
    lines = [
        (f"OV3660 Sozlamalar ({active})", (126, 231, 135), 0.52),
        (f"O'lcham [1-7]: {fs_label}  |  {fps_est:.1f} FPS", (232, 238, 245), 0.48),
        (f"JPEG sifati: {state['quality']} (past=tiniq, yuqori=tez)", (200, 212, 224), 0.44),
        (f"Brightness: {state['brightness']:+d}   Contrast: {state['contrast']:+d}", (200, 212, 224), 0.46),
        (f"Saturation: {state['saturation']:+d}   Sharpness: {state['sharpness']:+d}", (200, 212, 224), 0.46),
        (f"V-Flip: {'ON' if state['vflip'] else 'OFF'}   H-Mirror: {'ON' if state['hmirror'] else 'OFF'}   Denoise: {'ON' if state['denoise'] else 'OFF'}", (200, 212, 224), 0.44),
        (f"AprilTag 36h11: {'ON' if state['apriltag'] else 'OFF'}", (121, 192, 255), 0.46),
        ("[1-7] O'lcham  [r] Reset  [s] Saqlash  [q] Chiqish", (147, 164, 184), 0.42),
    ]
    y = 28
    for text, color, scale in lines:
        cv2.putText(canvas, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)
        y += 27
    return canvas


def run_viewer(args: argparse.Namespace) -> int:
    tracker = AprilTagTracker(tag_size_m=args.tag_size)
    mode = args.mode
    VIDEO_WIN = "ESP32-S3 OV3660 (USB + Wi-Fi)"
    CTRL_WIN = "OV3660 Sozlamalar"

    init_res_idx = 0
    for idx, (fs_id, _) in enumerate(RES_PRESETS):
        if fs_id == args.framesize:
            init_res_idx = idx
            break

    defaults = {
        "res_idx": init_res_idx,
        "quality": max(6, min(28, int(args.quality))),
        "brightness": 1,
        "contrast": 1,
        "saturation": -1,
        "sharpness": 1,
        "vflip": 1,
        "hmirror": 0,
        "denoise": 0,
        "apriltag": 1 if args.apriltag else 0,
    }
    state = dict(defaults)
    pending: dict[str, int] = {}
    last_change_t = 0.0

    # Shared state between background capture thread and UI thread
    stop_evt = threading.Event()
    frame_lock = threading.Lock()
    latest_frame: dict[str, object] = {"jpg": None, "seq": 0, "ts": 0.0}
    reader_lock = threading.Lock()
    reader_box: dict[str, object] = {"reader": None, "active": "connecting..."}

    def open_source_once():
        if mode in ("usb", "auto"):
            try:
                usb_port = resolve_usb_port(args.port)
                u = UsbCamReader(usb_port, args.baud, timeout=0.05, reset=args.reset)
                u.set_params(framesize=RES_PRESETS[state["res_idx"]][0], quality=state["quality"])
                u.start_stream()
                print(f"Connected: USB ({usb_port})")
                return u, f"USB {usb_port}"
            except Exception as exc:
                print(f"USB open failed: {exc}")
                if mode == "usb":
                    return None, "USB error"
        try:
            host = urllib.parse.urlparse(args.url).hostname or args.ip
            try:
                wifi_set_control(host, "framesize", RES_PRESETS[state["res_idx"]][0], timeout=2.0)
                wifi_set_control(host, "quality", state["quality"], timeout=2.0)
            except Exception:
                pass
            w = WifiCamReader(args.url, timeout=4.0)
            print(f"Connected: Wi-Fi ({args.url})")
            return w, "Wi-Fi"
        except Exception as exc:
            print(f"Wi-Fi open failed: {exc}")
            return None, "Wi-Fi error"

    def apply_var(var: str, val: int) -> None:
        with reader_lock:
            r = reader_box["reader"]
        if r is None:
            return
        try:
            if isinstance(r, UsbCamReader):
                r.set_var(var, val)
            else:
                host = urllib.parse.urlparse(args.url).hostname or args.ip
                wifi_set_control(host, var, val, timeout=1.5)
        except Exception as exc:
            print(f"Control failed ({var}={val}): {exc}")

    def capture_worker() -> None:
        while not stop_evt.is_set():
            r, label = open_source_once()
            if r is None:
                time.sleep(0.8)
                continue
            with reader_lock:
                reader_box["reader"] = r
                reader_box["active"] = label

            last_frame_t = time.time()
            stall_retries = 0
            stall_limit = 1.5 if isinstance(r, UsbCamReader) else 6.0
            try:
                while not stop_evt.is_set():
                    res = r.read_frame(timeout_s=0.35)
                    now = time.time()
                    if res is None:
                        if (now - last_frame_t) >= stall_limit:
                            stall_retries += 1
                            if isinstance(r, UsbCamReader) and stall_retries <= 3:
                                print(f"Watchdog: stream stalled ({stall_retries}/3), re-sending USB_START...")
                                r.send_cmd("USB_START")
                                last_frame_t = now
                                continue
                            print("Watchdog: stream stalled, reconnecting...")
                            break
                        continue

                    jpg, _, _ = res
                    last_frame_t = now
                    stall_retries = 0
                    with frame_lock:
                        latest_frame["jpg"] = jpg
                        latest_frame["seq"] = int(latest_frame["seq"]) + 1
                        latest_frame["ts"] = now
            except Exception as exc:
                print(f"Capture error ({label}): {exc}")
            finally:
                with reader_lock:
                    if reader_box["reader"] is r:
                        reader_box["reader"] = None
                try:
                    r.close()
                except Exception:
                    pass
                if not stop_evt.is_set():
                    time.sleep(0.25)

    worker = threading.Thread(target=capture_worker, daemon=True)
    worker.start()

    def _noop(_val: int) -> None:
        pass

    cv2.namedWindow(VIDEO_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(VIDEO_WIN, 960, 540)
    cv2.namedWindow(CTRL_WIN, cv2.WINDOW_AUTOSIZE)
    cv2.createTrackbar("Resolution", CTRL_WIN, state["res_idx"], len(RES_PRESETS) - 1, _noop)
    cv2.createTrackbar("Quality", CTRL_WIN, state["quality"] - 6, 22, _noop)
    cv2.createTrackbar("Brightness", CTRL_WIN, state["brightness"] + 2, 4, _noop)
    cv2.createTrackbar("Contrast", CTRL_WIN, state["contrast"] + 2, 4, _noop)
    cv2.createTrackbar("Saturation", CTRL_WIN, state["saturation"] + 2, 4, _noop)
    cv2.createTrackbar("Sharpness", CTRL_WIN, state["sharpness"] + 2, 4, _noop)
    cv2.createTrackbar("V-Flip", CTRL_WIN, state["vflip"], 1, _noop)
    cv2.createTrackbar("H-Mirror", CTRL_WIN, state["hmirror"], 1, _noop)
    cv2.createTrackbar("Denoise", CTRL_WIN, state["denoise"], 1, _noop)
    cv2.createTrackbar("AprilTag", CTRL_WIN, state["apriltag"], 1, _noop)

    def sync_trackbars_from_state() -> None:
        cv2.setTrackbarPos("Resolution", CTRL_WIN, state["res_idx"])
        cv2.setTrackbarPos("Quality", CTRL_WIN, state["quality"] - 6)
        cv2.setTrackbarPos("Brightness", CTRL_WIN, state["brightness"] + 2)
        cv2.setTrackbarPos("Contrast", CTRL_WIN, state["contrast"] + 2)
        cv2.setTrackbarPos("Saturation", CTRL_WIN, state["saturation"] + 2)
        cv2.setTrackbarPos("Sharpness", CTRL_WIN, state["sharpness"] + 2)
        cv2.setTrackbarPos("V-Flip", CTRL_WIN, state["vflip"])
        cv2.setTrackbarPos("H-Mirror", CTRL_WIN, state["hmirror"])
        cv2.setTrackbarPos("Denoise", CTRL_WIN, state["denoise"])
        cv2.setTrackbarPos("AprilTag", CTRL_WIN, state["apriltag"])

    fps_est = 0.0
    t_prev = time.time()
    last_panel_t = 0.0
    last_seq = 0
    last_jpg: Optional[bytes] = None
    cv2.imshow(CTRL_WIN, _render_ctrl_panel(state, "starting...", fps_est))
    print("Keys: [1-7]=Resolution  [r]=Reset  [s]=PC Save  [d]=SD Save  [q/ESC]=Quit")

    try:
        while True:
            try:
                if cv2.getWindowProperty(VIDEO_WIN, cv2.WND_PROP_VISIBLE) < 1:
                    break
            except cv2.error:
                break

            try:
                ctrl_open = cv2.getWindowProperty(CTRL_WIN, cv2.WND_PROP_VISIBLE) >= 1
            except cv2.error:
                ctrl_open = False

            with reader_lock:
                active = str(reader_box["active"])

            now_tb = time.time()
            if ctrl_open:
                try:
                    cur = {
                        "res_idx": cv2.getTrackbarPos("Resolution", CTRL_WIN),
                        "quality": max(6, min(28, cv2.getTrackbarPos("Quality", CTRL_WIN) + 6)),
                        "brightness": cv2.getTrackbarPos("Brightness", CTRL_WIN) - 2,
                        "contrast": cv2.getTrackbarPos("Contrast", CTRL_WIN) - 2,
                        "saturation": cv2.getTrackbarPos("Saturation", CTRL_WIN) - 2,
                        "sharpness": cv2.getTrackbarPos("Sharpness", CTRL_WIN) - 2,
                        "vflip": cv2.getTrackbarPos("V-Flip", CTRL_WIN),
                        "hmirror": cv2.getTrackbarPos("H-Mirror", CTRL_WIN),
                        "denoise": cv2.getTrackbarPos("Denoise", CTRL_WIN),
                        "apriltag": cv2.getTrackbarPos("AprilTag", CTRL_WIN),
                    }
                    changed = False
                    for k, v in cur.items():
                        if v != state[k]:
                            state[k] = v
                            changed = True
                            if k == "res_idx":
                                pending["framesize"] = RES_PRESETS[v][0]
                            elif k != "apriltag":
                                pending[k] = v
                    if changed:
                        last_change_t = now_tb
                        cv2.imshow(CTRL_WIN, _render_ctrl_panel(state, active, fps_est))
                except cv2.error:
                    ctrl_open = False

            if pending and (now_tb - last_change_t) >= 0.12:
                to_send = dict(pending)
                pending.clear()
                for var, val in to_send.items():
                    threading.Thread(target=apply_var, args=(var, val), daemon=True).start()

            with frame_lock:
                seq = int(latest_frame["seq"])
                jpg_obj = latest_frame["jpg"] if seq != last_seq else None

            if jpg_obj is not None:
                last_seq = seq
                jpg = jpg_obj  # type: ignore[assignment]
                last_jpg = jpg
                frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    tags = tracker.detect(frame, draw=True) if state["apriltag"] else []
                    now = time.time()
                    inst = 1.0 / max(1e-3, now - t_prev)
                    t_prev = now
                    fps_est = inst if fps_est == 0.0 else (fps_est * 0.8 + inst * 0.2)

                    hud = f"{active} | {frame.shape[1]}x{frame.shape[0]} | {fps_est:.1f} FPS | {len(jpg)/1024:.1f} KB | Tags: {len(tags)}"
                    cv2.putText(frame, hud, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 255), 2, cv2.LINE_AA)
                    cv2.imshow(VIDEO_WIN, frame)

            now_ui = time.time()
            if ctrl_open and (now_ui - last_panel_t) >= 0.5:
                last_panel_t = now_ui
                try:
                    cv2.imshow(CTRL_WIN, _render_ctrl_panel(state, active, fps_est))
                except cv2.error:
                    ctrl_open = False

            key = cv2.waitKey(5) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("s") and last_jpg is not None:
                p = os.path.join(OUT_DIR, f"snap_{int(time.time())}.jpg")
                with open(p, "wb") as f:
                    f.write(last_jpg)
                print(f"Saved: {p}")
            elif key == ord("d"):
                def _save_sd() -> None:
                    with reader_lock:
                        r = reader_box["reader"]
                    try:
                        if isinstance(r, UsbCamReader):
                            r.send_cmd("SD_SAVE")
                            print("SD_SAVE sent over USB")
                        else:
                            host = urllib.parse.urlparse(args.url).hostname or args.ip
                            with urllib.request.urlopen(f"http://{host}/sd/save", timeout=4.0) as resp:
                                print("SD_SAVE:", resp.read().decode("utf-8", errors="replace"))
                    except Exception as exc:
                        print(f"SD_SAVE error: {exc}")
                threading.Thread(target=_save_sd, daemon=True).start()
            elif key == ord("r"):
                state.update(defaults)
                if ctrl_open:
                    try:
                        sync_trackbars_from_state()
                        cv2.imshow(CTRL_WIN, _render_ctrl_panel(state, active, fps_est))
                    except cv2.error:
                        ctrl_open = False
                pending["framesize"] = RES_PRESETS[state["res_idx"]][0]
                for k in ("quality", "brightness", "contrast", "saturation", "sharpness", "vflip", "hmirror", "denoise"):
                    pending[k] = state[k]
                last_change_t = time.time() - 0.2
            elif ord("1") <= key <= ord("7"):
                idx = key - ord("1")
                if idx < len(RES_PRESETS):
                    state["res_idx"] = idx
                    if ctrl_open:
                        try:
                            cv2.setTrackbarPos("Resolution", CTRL_WIN, idx)
                            cv2.imshow(CTRL_WIN, _render_ctrl_panel(state, active, fps_est))
                        except cv2.error:
                            ctrl_open = False
                    pending["framesize"] = RES_PRESETS[idx][0]
                    last_change_t = time.time() - 0.2
    finally:
        stop_evt.set()
        worker.join(timeout=2.0)
        cv2.destroyAllWindows()
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="ESP32-S3 OV3660 Dual (USB + Wi-Fi) Client")
    ap.add_argument("--mode", choices=["auto", "usb", "wifi", "both"], default="auto")
    ap.add_argument("--port", default="auto")
    ap.add_argument("--baud", type=int, default=2000000)
    ap.add_argument("--ip", default="192.168.61.140")
    ap.add_argument("--url", default="http://192.168.61.140:81/stream")
    ap.add_argument("--framesize", type=int, default=FRAMESIZE_VGA)
    ap.add_argument("--quality", type=int, default=14)
    ap.add_argument("--tag-size", type=float, default=0.08)
    ap.add_argument("--no-apriltag", dest="apriltag", action="store_false")
    ap.add_argument("--reset", action="store_true")
    ap.add_argument("--bench", action="store_true")
    args = ap.parse_args()

    if args.bench:
        return run_benchmark(args)
    return run_viewer(args)


if __name__ == "__main__":
    sys.exit(main())
