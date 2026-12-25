#!/usr/bin/env python3
"""
ROS 2 Humble Live Web Control Portal (port 80 by default) for Raspberry Pi 4 AMR:
- Serves live Uzbek Web UI at `/` (live /map + /scan + /odom + HP60C RGB+Depth + Teleop)
- Serves interactive HTML simulator at `/sim` (bundled from /amr_sim/index.html)
- WebSocket `/ws` streams telemetry (~6 Hz) & receives /cmd_vel teleop commands
- MJPEG stream `/stream/hp60c.mjpg` decodes Angstrong Nuwa-HP60C via ffmpeg V4L2
- REST endpoints: GET `/api/status`, POST `/api/save_map`, GET `/maps/<file>`
"""

from __future__ import annotations

import asyncio
import base64
import collections
import glob
import json
import math
import os
import pathlib
import re
import subprocess
import threading
import time
from typing import Deque, Dict, List, Optional, Tuple

from aiohttp import web
from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

PREFIX_BYTES = 2560
DEPTH_STORED_W = 480
DEPTH_STORED_H = 640
DEPTH_BYTES = DEPTH_STORED_W * DEPTH_STORED_H * 2
TRAILER_BYTES = 512
MAPS_DIR = pathlib.Path('/maps')
SIM_HTML_PATH = pathlib.Path('/amr_sim/index.html')


def _read_exact(stream, size: int) -> bytes:
    chunks = []
    remaining = size
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            raise EOFError('stream ended')
        chunks.append(chunk)
        remaining -= len(chunk)
    return b''.join(chunks)


def _find_hp60c_device() -> Optional[str]:
    for name_path in sorted(glob.glob('/sys/class/video4linux/video*/name')):
        try:
            name = pathlib.Path(name_path).read_text(encoding='utf-8', errors='ignore').strip()
        except OSError:
            continue
        if 'ASJ' in name or 'ZNX_NVT' in name or 'HP60C' in name:
            dev = '/dev/' + pathlib.Path(name_path).parent.name
            if pathlib.Path(dev).exists():
                return dev
    return None


def _placeholder_jpeg(text: str) -> bytes:
    img = np.full((240, 640, 3), (22, 26, 34), dtype=np.uint8)
    cv2.putText(img, text, (24, 128), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (190, 200, 215), 2, cv2.LINE_AA)
    ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
    return buf.tobytes() if ok else b''


class HP60CCaptureThread:
    """Background V4L2 MJPG composite decoder for Angstrong Nuwa-HP60C on Linux."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.latest_jpeg: bytes = _placeholder_jpeg('HP60C kamera kutilmoqda...')
        self.center_mm: int = 0
        self.fps: float = 0.0
        self.device: Optional[str] = None
        self.active: bool = False
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self.stop_event.set()

    def get_frame(self) -> Tuple[bytes, int, float, bool, Optional[str]]:
        with self.lock:
            return self.latest_jpeg, self.center_mm, self.fps, self.active, self.device

    def _set_status(self, msg: str) -> None:
        jpg = _placeholder_jpeg(msg)
        with self.lock:
            self.latest_jpeg = jpg
            self.active = False
            self.fps = 0.0
            self.center_mm = 0

    def _run(self) -> None:
        while not self.stop_event.is_set():
            dev = _find_hp60c_device()
            if dev is None:
                self.device = None
                self._set_status('HP60C topilmadi (/dev/video*)')
                time.sleep(2.0)
                continue

            self.device = dev
            cmd = [
                'ffmpeg', '-hide_banner', '-loglevel', 'error',
                '-f', 'v4l2', '-input_format', 'mjpeg',
                '-video_size', '640x642', '-framerate', '30',
                '-i', dev, '-c:v', 'copy', '-f', 'rawvideo', 'pipe:1',
            ]
            proc = None
            try:
                proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=1024 * 1024)
                last_emit = 0.0
                fps_ema = 0.0
                while not self.stop_event.is_set():
                    prefix = _read_exact(proc.stdout, PREFIX_BYTES)
                    words = np.frombuffer(prefix, '<u4')
                    jpeg_len = int(words[268])
                    if not (0 < jpeg_len < 500_000):
                        raise ValueError(f'bad jpeg_len={jpeg_len}')
                    jpeg_bytes = _read_exact(proc.stdout, jpeg_len)
                    depth_raw = _read_exact(proc.stdout, DEPTH_BYTES)
                    _read_exact(proc.stdout, TRAILER_BYTES)

                    now = time.monotonic()
                    if now - last_emit < 0.10:  # Cap UI encoding at ~10 Hz to spare Pi 4 CPU
                        continue
                    dt = now - last_emit if last_emit > 0.0 else 0.12
                    last_emit = now
                    inst_fps = 1.0 / max(dt, 1e-3)
                    fps_ema = inst_fps if fps_ema == 0.0 else (0.8 * fps_ema + 0.2 * inst_fps)

                    bgr = cv2.imdecode(np.frombuffer(jpeg_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if bgr is None:
                        continue
                    rgb = cv2.flip(bgr, 0)

                    stored = np.frombuffer(depth_raw, '<u2').reshape(DEPTH_STORED_H, DEPTH_STORED_W).astype(np.uint32)
                    depth_mm = np.ascontiguousarray((np.rot90(stored, 3) + 8) >> 4).astype(np.uint16)
                    center_val = int(depth_mm[240, 320])

                    clipped = np.clip(depth_mm.astype(np.float32), 200.0, 4000.0)
                    norm = ((clipped - 200.0) / 3800.0 * 255.0).astype(np.uint8)
                    depth_col = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
                    depth_col[depth_mm == 0] = (28, 28, 28)

                    rgb_s = cv2.resize(rgb, (320, 240))
                    dep_s = cv2.resize(depth_col, (320, 240))
                    cv2.drawMarker(dep_s, (160, 120), (255, 255, 255), cv2.MARKER_CROSS, 14, 1)
                    lbl = f'{center_val} mm' if center_val > 0 else 'N/A'
                    cv2.putText(dep_s, lbl, (8, 228), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
                    cv2.putText(rgb_s, 'RGB', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
                    combo = np.hstack([rgb_s, dep_s])

                    ok, enc = cv2.imencode('.jpg', combo, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
                    if ok:
                        with self.lock:
                            self.latest_jpeg = enc.tobytes()
                            self.center_mm = center_val
                            self.fps = fps_ema
                            self.active = True
            except Exception:
                self._set_status(f'HP60C qayta ulanmoqda ({dev})...')
                time.sleep(1.5)
            finally:
                if proc is not None and proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        proc.kill()


def _hz(times: Deque[float]) -> float:
    if len(times) < 2:
        return 0.0
    span = times[-1] - times[0]
    if span <= 0.0:
        return 0.0
    return round((len(times) - 1) / span, 1)


def _sys_metrics() -> Dict[str, object]:
    temp_c = 0.0
    try:
        raw = pathlib.Path('/sys/class/thermal/thermal_zone0/temp').read_text(encoding='utf-8').strip()
        temp_c = round(int(raw) / 1000.0, 1)
    except Exception:
        pass

    ram_pct = 0.0
    ram_used_mb = 0
    ram_total_mb = 0
    try:
        info = {}
        for line in pathlib.Path('/proc/meminfo').read_text(encoding='utf-8').splitlines():
            parts = line.split()
            if len(parts) >= 2:
                info[parts[0].rstrip(':')] = int(parts[1])
        total = info.get('MemTotal', 0)
        avail = info.get('MemAvailable', 0)
        if total > 0:
            ram_total_mb = total // 1024
            ram_used_mb = (total - avail) // 1024
            ram_pct = round((total - avail) / total * 100.0, 1)
    except Exception:
        pass

    return {
        'cpu_temp_c': temp_c,
        'ram_pct': ram_pct,
        'ram_used_mb': ram_used_mb,
        'ram_total_mb': ram_total_mb,
        'usb_devices': {
            'ld19': sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ldlidar')),
            'arduino': sorted(glob.glob('/dev/ttyACM*')),
            'hp60c': _find_hp60c_device(),
        },
    }


class PortalROSNode(Node):
    """Subscribes to /scan, /map, /odom and publishes /cmd_vel for the Web Portal."""

    def __init__(self) -> None:
        super().__init__('amr_web_portal')
        self.lock = threading.Lock()
        self.scan_times: Deque[float] = collections.deque(maxlen=30)
        self.odom_times: Deque[float] = collections.deque(maxlen=30)
        self.pose: List[float] = [0.0, 0.0, 0.0]  # x, y, yaw
        self.vel: List[float] = [0.0, 0.0, 0.0]   # vx, vy, wz
        self.scan_xy: List[List[float]] = []
        self.nearest_mm: int = 0
        self.map_version: int = 0
        self.map_meta: Optional[Dict[str, float]] = None
        self.map_png_b64: Optional[str] = None
        self.map_free_cells: int = 0
        self.map_occ_cells: int = 0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)

    def _on_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        pts: List[List[float]] = []
        nearest = 99999.0
        angle = msg.angle_min
        step = max(1, len(msg.ranges) // 180)
        for idx, r in enumerate(msg.ranges):
            if math.isfinite(r) and msg.range_min <= r <= min(msg.range_max, 12.0):
                if r < nearest:
                    nearest = r
                if idx % step == 0:
                    pts.append([round(r * math.cos(angle), 3), round(r * math.sin(angle), 3)])
            angle += msg.angle_increment
        with self.lock:
            self.scan_times.append(now)
            self.scan_xy = pts
            self.nearest_mm = int(nearest * 1000.0) if nearest < 9000.0 else 0

    def _on_odom(self, msg: Odometry) -> None:
        now = time.monotonic()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        tw = msg.twist.twist
        with self.lock:
            self.odom_times.append(now)
            self.pose = [round(p.x, 3), round(p.y, 3), round(yaw, 3)]
            self.vel = [round(tw.linear.x, 3), round(tw.linear.y, 3), round(tw.angular.z, 3)]

    def _on_map(self, msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            return
        arr = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        free_mask = arr == 0
        occ_mask = arr >= 50
        # OpenCV PNG encoder expects BGRA channel order
        img = np.zeros((h, w, 4), dtype=np.uint8)
        img[free_mask] = (102, 76, 60, 220)      # RGBA (60, 76, 102, 220)
        img[occ_mask] = (252, 250, 248, 255)     # RGBA (248, 250, 252, 255)
        # Flip vertically so PNG top corresponds to +Y in map coordinates
        img = np.flipud(img)
        ok, enc = cv2.imencode('.png', img)
        if not ok:
            return
        free_count = int(np.count_nonzero(free_mask))
        occ_count = int(np.count_nonzero(occ_mask))
        b64 = base64.b64encode(enc.tobytes()).decode('ascii')
        meta = {
            'width': w,
            'height': h,
            'resolution': float(msg.info.resolution),
            'origin_x': float(msg.info.origin.position.x),
            'origin_y': float(msg.info.origin.position.y),
        }
        with self.lock:
            self.map_version += 1
            self.map_meta = meta
            self.map_png_b64 = b64
            self.map_free_cells = free_count
            self.map_occ_cells = occ_count

    def publish_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(np.clip(vx, -0.8, 0.8))
        msg.linear.y = float(np.clip(vy, -0.8, 0.8))
        msg.angular.z = float(np.clip(wz, -2.5, 2.5))
        self.cmd_pub.publish(msg)

    def snapshot(self, last_map_ver: int) -> Tuple[Dict[str, object], int]:
        with self.lock:
            data: Dict[str, object] = {
                'pose': list(self.pose),
                'vel': list(self.vel),
                'scan_xy': list(self.scan_xy),
                'nearest_mm': self.nearest_mm,
                'scan_hz': _hz(self.scan_times),
                'odom_hz': _hz(self.odom_times),
                'map_version': self.map_version,
                'map_meta': self.map_meta,
                'map_free_cells': self.map_free_cells,
                'map_occ_cells': self.map_occ_cells,
            }
            if self.map_version != last_map_ver and self.map_png_b64 is not None:
                data['map_png_b64'] = self.map_png_b64
            return data, self.map_version


def build_web_app(node: PortalROSNode, cam: HP60CCaptureThread, ui_dir: pathlib.Path) -> web.Application:
    app = web.Application()

    async def handle_index(_request: web.Request) -> web.Response:
        return web.FileResponse(ui_dir / 'index.html')

    async def handle_sim(_request: web.Request) -> web.Response:
        if SIM_HTML_PATH.exists():
            return web.FileResponse(SIM_HTML_PATH)
        return web.Response(text='Simulator fayli topilmadi (/amr_sim/index.html)', status=404)

    async def handle_status(_request: web.Request) -> web.Response:
        snap, _ = node.snapshot(last_map_ver=-1)
        snap.pop('map_png_b64', None)
        snap.pop('scan_xy', None)
        _jpg, center_mm, cam_fps, cam_active, cam_dev = cam.get_frame()
        payload = {
            'status': 'ok',
            'ros': snap,
            'hp60c': {'active': cam_active, 'device': cam_dev, 'fps': round(cam_fps, 1), 'center_mm': center_mm},
            'system': _sys_metrics(),
            'saved_maps': sorted(p.name for p in MAPS_DIR.glob('*.yaml')) if MAPS_DIR.exists() else [],
        }
        return web.json_response(payload)

    async def handle_mjpeg(request: web.Request) -> web.StreamResponse:
        resp = web.StreamResponse(
            status=200,
            reason='OK',
            headers={
                'Content-Type': 'multipart/x-mixed-replace; boundary=frame',
                'Cache-Control': 'no-cache, private',
                'Pragma': 'no-cache',
            },
        )
        await resp.prepare(request)
        try:
            while not request.transport.is_closing():
                jpg, *_ = cam.get_frame()
                await resp.write(
                    b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                    + str(len(jpg)).encode('ascii')
                    + b'\r\n\r\n'
                    + jpg
                    + b'\r\n'
                )
                await asyncio.sleep(0.11)
        except (ConnectionResetError, asyncio.CancelledError):
            pass
        return resp

    async def handle_ws(request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=20.0)
        await ws.prepare(request)
        last_ver = -1

        async def sender() -> None:
            nonlocal last_ver
            while not ws.closed:
                snap, ver = node.snapshot(last_ver)
                last_ver = ver
                _jpg, center_mm, cam_fps, cam_active, cam_dev = cam.get_frame()
                snap['hp60c'] = {
                    'active': cam_active,
                    'device': cam_dev,
                    'fps': round(cam_fps, 1),
                    'center_mm': center_mm,
                }
                snap['system'] = _sys_metrics()
                await ws.send_json(snap)
                await asyncio.sleep(0.17)  # ~6 Hz telemetry

        send_task = asyncio.create_task(sender())
        try:
            async for msg in ws:
                if msg.type == web.WSMsgType.TEXT:
                    try:
                        cmd = json.loads(msg.data)
                    except json.JSONDecodeError:
                        continue
                    ctype = cmd.get('cmd')
                    if ctype == 'vel':
                        node.publish_cmd_vel(
                            float(cmd.get('vx', 0.0)),
                            float(cmd.get('vy', 0.0)),
                            float(cmd.get('wz', 0.0)),
                        )
                    elif ctype == 'stop':
                        node.publish_cmd_vel(0.0, 0.0, 0.0)
        finally:
            send_task.cancel()
            node.publish_cmd_vel(0.0, 0.0, 0.0)
        return ws

    async def handle_save_map(request: web.Request) -> web.Response:
        try:
            body = await request.json()
        except Exception:
            body = {}
        raw_name = str(body.get('name') or time.strftime('map_%Y%m%d_%H%M%S'))
        safe_name = re.sub(r'[^A-Za-z0-9_-]', '_', raw_name)[:48] or time.strftime('map_%Y%m%d_%H%M%S')
        MAPS_DIR.mkdir(parents=True, exist_ok=True)
        target = str(MAPS_DIR / safe_name)
        try:
            proc = await asyncio.create_subprocess_exec(
                'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', target,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE,
            )
            _out, err = await asyncio.wait_for(proc.communicate(), timeout=20.0)
            if proc.returncode != 0:
                return web.json_response({'ok': False, 'error': err.decode(errors='replace')[-400:]}, status=500)
            return web.json_response({
                'ok': True,
                'name': safe_name,
                'files': [f'{safe_name}.pgm', f'{safe_name}.yaml'],
            })
        except Exception as exc:
            return web.json_response({'ok': False, 'error': str(exc)}, status=500)

    async def handle_map_file(request: web.Request) -> web.Response:
        fname = pathlib.Path(request.match_info['filename']).name
        fpath = MAPS_DIR / fname
        if fpath.exists() and fpath.is_file():
            return web.FileResponse(fpath)
        return web.Response(status=404, text='Topilmadi')

    app.router.add_get('/', handle_index)
    app.router.add_get('/sim', handle_sim)
    app.router.add_get('/ws', handle_ws)
    app.router.add_get('/api/status', handle_status)
    app.router.add_post('/api/save_map', handle_save_map)
    app.router.add_get('/stream/hp60c.mjpg', handle_mjpeg)
    app.router.add_get('/maps/{filename}', handle_map_file)
    return app


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PortalROSNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    cam = HP60CCaptureThread()
    cam.start()

    pkg_share = pathlib.Path(get_package_share_directory('ld19_slam_bringup'))
    ui_dir = pkg_share / 'web_ui'
    port = int(os.environ.get('WEB_PORT', '80'))
    app = build_web_app(node, cam, ui_dir)
    node.get_logger().info(f'AMR Web Portal starting on http://0.0.0.0:{port}/')

    try:
        web.run_app(app, host='0.0.0.0', port=port, print=None)
    finally:
        cam.stop()
        node.publish_cmd_vel(0.0, 0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
