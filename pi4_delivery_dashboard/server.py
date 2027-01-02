# -*- coding: utf-8 -*-
"""Raspberry Pi 4 Robot Boshqaruv Paneli (Chiziqsiz).

Apparatlar:
  - HP60C 3D chuqurlik + RGB kamera (to'siq/chuqurlik himoyasi va 2D xarita)
  - 4K 30FPS USB kamera (720p / 1080p / 4K MJPG oqim)
  - ESP32 (2x BTS7960 motor kontrolleri, USB Serial)
  - O'zbekcha ovoz (espeak-ng)

Ishga tushirish:
    python3 server.py --port 8090
"""
import argparse
from collections import deque
import glob
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import platform
import re
import signal
import subprocess
import sys
import threading
import time
from urllib.parse import parse_qs, urlparse

try:
    import serial
except ImportError:
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))
INDEX_PATH = os.path.join(HERE, "index.html")
PWA_DIR = os.path.join(HERE, "pwa")
DEPTH_PATH = os.path.join(HERE, "depth_cam.json")
CALIB_PATH = os.path.join(HERE, "calib.json")
STATIONS_PATH = os.path.join(HERE, "stations.json")
DELIVERY_CFG_PATH = os.path.join(HERE, "delivery_config.json")
FLOOR_VISION_CFG_PATH = os.path.join(HERE, "floor_vision.json")
LIDAR_CFG_PATH = os.path.join(HERE, "lidar_cfg.json")
SLAM_MAP_PATH = os.path.join(HERE, "room_map.npz")
SLAM_WP_PATH = os.path.join(HERE, "map_waypoints.json")
DENSE3D_PATH = os.path.join(HERE, "dense_cloud.npz")
GRAPH_FLOOR_PATH = os.path.join(HERE, "graph_floor_state.npz")
MOTOR_CFG_PATH = os.path.join(HERE, "motor_cfg.json")
sys.path.insert(0, HERE)

from calib import Calibrator   # noqa: E402
from speech import Speaker     # noqa: E402

GPIO_IMPORT_ERROR = None
try:
    from gpio_motors import GpioMotorBridge
except ImportError as _e:      # noqa
    GpioMotorBridge = None
    GPIO_IMPORT_ERROR = "gpio_motors yuklanmadi: %s" % _e

QR_IMPORT_ERROR = None
try:
    from qr_stations import QrStationDetector, StationStore, qr_png_bytes, qr_svg, render_printable_sheet
    from delivery import DeliveryNavigator
except ImportError as _e:      # noqa
    QrStationDetector = None
    StationStore = None
    qr_png_bytes = None
    qr_svg = None
    render_printable_sheet = None
    DeliveryNavigator = None
    QR_IMPORT_ERROR = "qr_stations/delivery yuklanmadi: %s" % _e

VISION_IMPORT_ERROR = None
try:
    from floor_vision import FloorVision
except ImportError as _e:      # noqa
    FloorVision = None
    VISION_IMPORT_ERROR = "floor_vision yuklanmadi: %s" % _e

LIDAR_IMPORT_ERROR = None
try:
    from ld19_lidar import Ld19Lidar
except ImportError as _e:      # noqa
    Ld19Lidar = None
    LIDAR_IMPORT_ERROR = "ld19_lidar yuklanmadi: %s" % _e

SLAM_IMPORT_ERROR = None
try:
    from slam_map import SlamMapper
except ImportError as _e:      # noqa
    SlamMapper = None
    SLAM_IMPORT_ERROR = "slam_map yuklanmadi: %s" % _e

DENSE3D_IMPORT_ERROR = None
try:
    from dense_3d import DenseCloudManager
except ImportError as _e:      # noqa
    DenseCloudManager = None
    DENSE3D_IMPORT_ERROR = "dense_3d yuklanmadi: %s" % _e

GRAPH_FLOOR_IMPORT_ERROR = None
try:
    from graph_floor import GraphFloorEngine
except ImportError as _e:      # noqa
    GraphFloorEngine = None
    GRAPH_FLOOR_IMPORT_ERROR = "graph_floor yuklanmadi: %s" % _e

DEPTH_IMPORT_ERROR = None
try:
    from depth_cam import DepthCamera
except ImportError as _e:      # noqa
    DepthCamera = None
    DEPTH_IMPORT_ERROR = "numpy/OpenCV o'rnatilmagan (sudo apt install python3-opencv): %s" % _e

CAM4K_IMPORT_ERROR = None
try:
    from rgb_cam import PRESETS as CAM4K_PRESETS, STREAM_FPS as CAM4K_STREAM_FPS, RgbCamera
except ImportError as _e:      # noqa
    CAM4K_PRESETS = {"720p": (1280, 720, 30), "1080p": (1920, 1080, 30), "4k": (3840, 2160, 30)}
    CAM4K_STREAM_FPS = {"720p": 20, "1080p": 12, "4k": 6}
    RgbCamera = None
    CAM4K_IMPORT_ERROR = "rgb_cam yuklanmadi: %s" % _e

try:
    from markers import MarkerDetector
except ImportError:
    MarkerDetector = None

try:
    from webrtc_pub import H264Publisher
except ImportError:
    H264Publisher = None


class EspBridge:
    """Thread-safe USB Serial bridge to ESP32 motor controller."""

    DRIVE_PERIOD = 0.1
    DRIVE_LEASE = 1.2

    def __init__(self, port, baud=115200):
        self.lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.port = port or ""
        self.baud = int(baud)
        self.ser = None
        self.running = False
        self._thread = None

        self.connected = False
        self.error = None if serial is not None else "pyserial o'rnatilmagan"
        self.left = 0
        self.right = 0
        self.mode = "STOP"
        self.yaw = None
        self.last_rx = 0.0
        self.log = []

        self.drive_lock = threading.Lock()
        self.drive = None
        self.drive_filter = None
        self._ended_drives = deque(maxlen=16)

    def start(self):
        self.running = True
        self._thread = threading.Thread(target=self._run, name="esp-bridge", daemon=True)
        self._thread.start()
        threading.Thread(target=self._drive_loop, name="esp-drive", daemon=True).start()

    def stop(self):
        self.running = False
        self.end_drive()
        try:
            self.send("S")
        except Exception:
            pass
        with self.write_lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
        if self._thread:
            self._thread.join(2.0)

    def set_port(self, new_port):
        new_port = (new_port or "").strip()
        with self.lock:
            if new_port == self.port:
                return
            self.port = new_port
            self.error = None
        with self.write_lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
        with self.lock:
            self.connected = False

    def set_drive(self, drive_id, cmd):
        """Bosib turilgan tugma: buyruq DRIVE_LEASE s amal qiladi va DRIVE_PERIOD da takrorlanadi."""
        with self.drive_lock:
            if drive_id in self._ended_drives:
                return True, "Eskirgan buyruq"
            if self.drive is not None and self.drive[0] != drive_id:
                self._ended_drives.append(self.drive[0])
            first = self.drive is None or self.drive[1] != cmd
            self.drive = (drive_id, cmd, time.monotonic() + self.DRIVE_LEASE)
            if first:
                return self.send(self._filtered(cmd))
            return self.connected, "OK" if self.connected else "ESP32 ulanmagan"

    def end_drive(self, drive_id=None):
        with self.drive_lock:
            if drive_id:
                self._ended_drives.append(drive_id)
            if self.drive is not None:
                self._ended_drives.append(self.drive[0])
            self.drive = None

    def _drive_loop(self):
        while self.running:
            time.sleep(self.DRIVE_PERIOD)
            with self.drive_lock:
                if self.drive is None:
                    continue
                if time.monotonic() > self.drive[2]:
                    self.drive = None
                    self.send("S")
                else:
                    self.send(self._filtered(self.drive[1]))

    def _filtered(self, cmd):
        try:
            if self.drive_filter is not None and self.drive_filter(cmd):
                return "M,0,0"
        except Exception:
            pass
        return cmd

    def _add_log(self, msg):
        line = time.strftime("%H:%M:%S ") + msg
        with self.lock:
            self.log = (self.log + [line])[-40:]

    def send(self, cmd):
        cmd = (cmd or "").strip()
        if not cmd:
            return False, "Bo'sh buyruq"
        with self.write_lock:
            if self.ser is None or not self.ser.is_open:
                return False, "ESP32 ulanmagan"
            try:
                self.ser.write((cmd + "\n").encode("ascii"))
                self.ser.flush()
            except Exception as e:
                return False, str(e)
        if not cmd.startswith(("M,", "SLOW,", "V,")):
            self._add_log("ESP <- " + cmd)
        return True, "OK"

    def _parse_line(self, line):
        with self.lock:
            self.last_rx = time.time()
            lm = re.search(r"L:(-?\d+)\s+R:(-?\d+)", line)
            if lm:
                self.left = int(lm.group(1))
                self.right = int(lm.group(2))
            mm = re.search(r"MODE:(\w+)", line)
            if mm:
                self.mode = mm.group(1)
            ym = re.search(r"YAW:([+-]?\d+(?:\.\d+)?)", line)
            if ym:
                self.yaw = float(ym.group(1))
            if line.startswith("READY:"):
                self.mode, self.left, self.right = "STOP", 0, 0
            elif line == "OK:STOP":
                self.mode, self.left, self.right = "STOP", 0, 0
        if not line.startswith("SENS:") and line not in ("PONG", "OK:MON=1"):
            self._add_log("ESP -> " + line)

    @staticmethod
    def _find_port(port):
        if port.startswith("/dev/tty") and not os.path.exists(port):
            found = glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
            if len(found) == 1:
                return found[0]
        return port

    def _run(self):
        while self.running:
            with self.lock:
                port = wanted = self.port
            if not port:
                with self.lock:
                    self.connected = False
                    self.error = "Serial port kiritilmagan"
                time.sleep(0.6)
                continue
            if serial is None:
                with self.lock:
                    self.connected = False
                    self.error = "pyserial o'rnatilmagan"
                time.sleep(1.5)
                continue

            port = self._find_port(port)
            ser = None
            try:
                ser = serial.Serial(port, self.baud, timeout=0.2, write_timeout=0.5, exclusive=True)
                time.sleep(1.5)
                ser.reset_input_buffer()
                with self.write_lock:
                    self.ser = ser
                with self.lock:
                    self.connected = True
                    self.error = None
                self._add_log(f"ESP32 ulandi ({port})")
                self.send("PING")

                buf = b""
                while self.running:
                    with self.lock:
                        if self.port != wanted:
                            break
                    chunk = ser.read(ser.in_waiting or 1)
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        text = raw.decode("utf-8", "replace").strip()
                        if text:
                            self._parse_line(text)
            except Exception as e:
                with self.lock:
                    self.connected = False
                    self.error = str(e)
                time.sleep(1.5)
            finally:
                with self.write_lock:
                    if self.ser is ser:
                        self.ser = None
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:
                        pass

    def snapshot(self):
        with self.lock:
            return {
                "connected": self.connected,
                "port": self.port,
                "left": self.left,
                "right": self.right,
                "mode": self.mode,
                "yaw": self.yaw,
                "age": round(time.time() - self.last_rx, 2) if self.last_rx else None,
                "error": self.error,
                "log": list(self.log[-15:]),
            }


class LidarGuard:
    """3D chuqurlik masofasi -> xavfsiz tezlik koeffitsiyenti (0 / 0.5 / 1), median + gisterezis."""

    HYST = 0.08
    RELEASE_S = 0.6

    def __init__(self):
        self.reset()

    def reset(self):
        self.hist = deque(maxlen=3)
        self.scale = 1.0
        self.reason = "Tayyor"
        self.last_seq = None
        self._up_since = None
        self._near_t = -1e9
        self._close_t = -1e9
        self._base_blind = 0.40
        self.hidden = False

    def _level(self, front, cliff, hidden, stop_d, slow_d, margin):
        def lim(v):
            return min(v + margin, 3.9)

        if front <= lim(stop_d) or cliff < lim(stop_d + 0.15):
            return 0.0, f"TO'SIQ/CHUQURLIK ({min(front, cliff):.2f} m) — oldinga bloklandi"
        if hidden:
            return 0.0, "To'siq juda yaqin (ko'r zona) — oldinga bloklandi"
        if front < lim(slow_d):
            return 0.5, f"Oldinda to'siq ({front:.2f} m) — yaqin"
        return 1.0, f"Yo'l ochiq ({front:.2f} m)"

    def camera_lost(self):
        self.scale, self._up_since = 0.0, None
        self.reason = "LiDAR/sensor uzildi — oldinga bloklandi"
        self.hist.clear()

    def update(self, st, stop_d, slow_d, now):
        seq = st.get("seq")
        if seq is not None:
            if seq < 0 or seq == self.last_seq:
                return self.scale
            self.last_seq = seq

        def num(key, default):
            v = st.get(key)
            return default if v is None else float(v)

        self.hist.append((num("front", 4.0), num("cliff", 4.0), num("blind", 0.0), num("valid_ratio", 1.0 - num("blind", 0.0))))
        mid = (len(self.hist) - 1) // 2
        front, cliff, blind, valid_ratio = [sorted(v)[mid] for v in zip(*self.hist)]

        if front < max(0.35, stop_d + 0.15):
            self._close_t = now
        if front < slow_d:
            self._near_t = now
        elif front >= slow_d and (now - self._close_t) > 2.5 and valid_ratio >= 0.03:
            self._base_blind += 0.08 * (blind - self._base_blind)

        recently_close = (now - self._close_t) < 2.5
        lens_covered = (valid_ratio < 0.012)
        hidden = lens_covered or (recently_close and blind >= 0.85 and blind > min(0.92, self._base_blind + 0.15))
        self.hidden = hidden

        args = (front, cliff, hidden, stop_d, slow_d)
        level, reason = self._level(*args, 0.0)
        if level < self.scale:
            self.scale, self.reason, self._up_since = level, reason, None
            return self.scale
        up, up_reason = self._level(*args, self.HYST)
        if up > self.scale:
            if self._up_since is None:
                self._up_since = now
            if now - self._up_since >= self.RELEASE_S:
                self.scale, self.reason, self._up_since = up, up_reason, None
            else:
                self.reason = "Yo'l bo'shayapti — tasdiqlanmoqda"
        else:
            self._up_since = None
            self.reason = reason if level == self.scale else up_reason
        return self.scale


class SystemMonitor:
    """Low-overhead Raspberry Pi temperature, CPU, RAM, and throttle monitor."""

    def __init__(self, cache_s=1.0, throttle_s=10.0):
        self._lock = threading.Lock()
        self._cache_s = float(cache_s)
        self._throttle_s = float(throttle_s)
        self._last_t = 0.0
        self._last_throttle_t = 0.0
        self._prev_cpu = None
        self._throttled_hex = "0x0"
        self._throttled_flags = 0
        self._cached = {
            "temp_c": None,
            "cpu_pct": 0.0,
            "ram_used_mb": 0,
            "ram_total_mb": 0,
            "ram_pct": 0.0,
            "load1": 0.0,
            "throttled": "0x0",
            "throttled_now": False,
            "undervoltage_now": False,
        }

    def _read_temp(self):
        try:
            with open("/sys/class/thermal/thermal_zone0/temp", encoding="utf-8") as f:
                return round(float(f.read().strip()) / 1000.0, 1)
        except (OSError, ValueError):
            return None

    def _read_cpu(self):
        try:
            with open("/proc/stat", encoding="utf-8") as f:
                parts = f.readline().split()
            vals = [int(v) for v in parts[1:8]]
            total = sum(vals)
            idle = vals[3] + vals[4]
            if self._prev_cpu is None:
                self._prev_cpu = (total, idle)
                return 0.0
            dt = total - self._prev_cpu[0]
            di = idle - self._prev_cpu[1]
            self._prev_cpu = (total, idle)
            if dt <= 0:
                return 0.0
            return round(max(0.0, min(100.0, (dt - di) * 100.0 / dt)), 1)
        except (OSError, ValueError, IndexError):
            return 0.0

    def _read_mem(self):
        try:
            info = {}
            with open("/proc/meminfo", encoding="utf-8") as f:
                for line in f:
                    k, v = line.split(":", 1)
                    info[k] = int(v.strip().split()[0])
            total_kb = info.get("MemTotal", 0)
            avail_kb = info.get("MemAvailable", info.get("MemFree", 0))
            used_kb = max(0, total_kb - avail_kb)
            pct = round(used_kb * 100.0 / total_kb, 1) if total_kb > 0 else 0.0
            return used_kb // 1024, total_kb // 1024, pct
        except (OSError, ValueError, IndexError):
            return 0, 0, 0.0

    def _read_load1(self):
        try:
            with open("/proc/loadavg", encoding="utf-8") as f:
                return round(float(f.read().split()[0]), 2)
        except (OSError, ValueError, IndexError):
            return 0.0

    def _refresh_throttled(self):
        try:
            res = subprocess.run(
                ["vcgencmd", "get_throttled"],
                capture_output=True,
                text=True,
                timeout=0.4,
            )
            if res.returncode == 0 and "=" in res.stdout:
                val = res.stdout.strip().split("=", 1)[1].strip()
                flags = int(val, 16)
                self._throttled_hex = val
                self._throttled_flags = flags
        except (OSError, subprocess.SubprocessError, ValueError):
            pass

    def snapshot(self):
        now = time.monotonic()
        with self._lock:
            if (now - self._last_t) < self._cache_s and self._last_t > 0.0:
                return dict(self._cached)
            self._last_t = now
            if (now - self._last_throttle_t) >= self._throttle_s or self._last_throttle_t == 0.0:
                self._last_throttle_t = now
                self._refresh_throttled()
            used_mb, total_mb, ram_pct = self._read_mem()
            flags = self._throttled_flags
            self._cached = {
                "temp_c": self._read_temp(),
                "cpu_pct": self._read_cpu(),
                "ram_used_mb": used_mb,
                "ram_total_mb": total_mb,
                "ram_pct": ram_pct,
                "load1": self._read_load1(),
                "throttled": self._throttled_hex,
                "throttled_now": bool(flags & 0x4),
                "undervoltage_now": bool(flags & 0x1),
            }
            return dict(self._cached)


class SafetyLoop:
    """LD19 360° LiDAR + HP60C 3D chuqurlik bo'yicha himoya va avtonom/QR navigatsiya."""

    def __init__(self, cam, esp, nav=None, qr_det=None, speaker=None, floor_vis=None, sensor_mode="hybrid", lidar=None, slam=None):
        self.lock = threading.Lock()
        self.cam = cam
        self.lidar = lidar
        self.slam = slam
        self.esp = esp
        self.nav = nav
        self.qr_det = qr_det
        self.speaker = speaker
        self.floor_vis = floor_vis
        self.sensor_mode = sensor_mode
        self.running = False
        self._thread = None

        self.ok = False
        self.last_ok_t = 0.0

        self.guard_enabled = True
        self.stop_dist = 0.15
        self.slow_dist = 0.45
        self.guard_scale = 1.0
        self.guard_reason = "Tayyor"
        self.guard = LidarGuard()
        self.auto_nav = False
        self.auto_speed = nav.speed if nav is not None else 140
        self.auto_action = "STOP"
        self.auto_hint = "O'chiq"
        self.auto_angle = 0.0
        self.auto_dist = 0.0
        self.auto_cmd = "S"
        self._sync_lock = threading.RLock()

    def is_autonomous(self):
        if self.nav is not None:
            return self.nav.active
        with self.lock:
            return self.auto_nav

    def _say(self, msg):
        if msg and self.speaker is not None:
            try:
                self.speaker.say(msg)
            except Exception:
                pass

    def set_auto_nav(self, enabled, speed=None):
        en = bool(enabled)
        if en and self.slam is not None and self.slam.nav_active:
            self.slam.stop_nav("Avto-nav boshlandi")
        if self.nav is not None:
            if en:
                self.nav.start_free_nav(speed=speed)
            else:
                self.nav.stop("O'chiq")
                self.esp.send("S")
            with self.lock:
                self.auto_nav = en
                self.auto_speed = self.nav.speed
                if not en:
                    self.auto_action = "STOP"
                    self.auto_hint = "O'chiq"
                    self.auto_cmd = "S"
            return
        with self.lock:
            if speed is not None:
                self.auto_speed = max(115, min(200, int(speed)))
            changed = en != self.auto_nav
            self.auto_nav = en
            if not en:
                self.auto_action = "STOP"
                self.auto_hint = "O'chiq"
                self.auto_cmd = "S"
        if not en and changed:
            self.esp.send("S")

    def abort_auto_nav(self, send_stop=False):
        was_slam = False
        if self.slam is not None and self.slam.nav_active:
            was_slam = self.slam.stop_nav("Qo'lda to'xtatildi" if send_stop else "O'chiq")
        was_nav = False
        if self.nav is not None:
            was_nav = self.nav.stop("Qo'lda to'xtatildi" if send_stop else "O'chiq")
        with self.lock:
            was_on = self.auto_nav or was_nav or was_slam
            self.auto_nav = False
            self.auto_action = "STOP"
            self.auto_cmd = "S"
        if was_on and send_stop:
            self.esp.send("S")

    def auto_step(self, st):
        if self.slam is not None and self.slam.nav_active:
            with self.lock:
                stop_d = self.stop_dist
                scale = self.guard_scale
                spd = self.auto_speed
            front_m = float(st.get("front", 4.0)) if st else None
            back_m = float(st.get("back", 2.0)) if (st and "back" in st) else None
            if back_m is None and self.lidar is not None and self.lidar.ok:
                back_m = float(self.lidar.back)
            cmd, speech_msg = self.slam.nav_step(scale, stop_d, speed=spd, now=time.time(), front_m=front_m, back_m=back_m)
            if speech_msg:
                self._say(speech_msg)
            if cmd is not None and self.esp.connected:
                self.esp.send(cmd)
            return cmd
        if self.nav is not None:
            if not self.nav.active:
                with self.lock:
                    self.auto_nav = False
                return None
            with self.lock:
                stop_d = self.stop_dist
                scale = self.guard.scale
            qr_list = self.qr_det.current() if self.qr_det is not None else []
            vision_st = self.floor_vis.status() if self.floor_vis is not None else None
            cmd, speech_msg = self.nav.step(
                st, scale, stop_d, qr_list, time.time(),
                blind_blocked=self.guard.hidden,
                vision_st=vision_st,
            )
            if speech_msg:
                self._say(speech_msg)
            snap = self.nav.snapshot()
            with self.lock:
                self.auto_nav = self.nav.active
                self.auto_speed = snap["speed"]
                self.auto_action = snap["state"]
                self.auto_hint = snap["hint"]
                self.auto_angle = snap["best_angle"]
                self.auto_dist = snap["best_dist"]
                self.auto_cmd = cmd or "S"
            if cmd is not None and self.esp.connected:
                self.esp.send(cmd)
            return cmd

        with self.lock:
            if not self.auto_nav:
                return None
            speed = self.auto_speed
            stop_d = self.stop_dist
            scale = self.guard.scale

        if st is None:
            self.abort_auto_nav(send_stop=True)
            with self.lock:
                self.auto_hint = "HP60C uzildi — avto to'xtatildi"
            return "S"

        front = float(st.get("front", 4.0))
        cliff = float(st.get("cliff", 4.0))
        action = str(st.get("nav_action", "FORWARD"))
        angle = float(st.get("best_angle", 0.0))
        bdist = float(st.get("best_dist", front))
        hint = str(st.get("nav_hint", ""))
        sectors = st.get("sectors") or [4.0] * 9
        left_avg = sum(sectors[:4]) / max(1, len(sectors[:4]))
        right_avg = sum(sectors[5:]) / max(1, len(sectors[5:]))

        t = max(115, int(round(speed * 0.85)))
        if scale == 0.0 or action == "TURN_AROUND" or cliff < stop_d + 0.15:
            cmd = f"M,{-t},{t}" if left_avg >= right_avg else f"M,{t},{-t}"
            act_out = "PIVOT_L" if left_avg >= right_avg else "PIVOT_R"
        elif action == "FORWARD":
            base = max(115, int(round(speed * (0.88 if scale < 1.0 else 1.0))))
            diff = int(round(angle * 1.4))
            l = max(115, min(200, base + diff))
            r = max(115, min(200, base - diff))
            cmd = f"M,{l},{r}"
            act_out = "FORWARD"
        else:
            turn_left = action == "LEFT"
            if front < stop_d + 0.20 or abs(angle) > 22.0:
                cmd = f"M,{-t},{t}" if turn_left else f"M,{t},{-t}"
                act_out = "PIVOT_L" if turn_left else "PIVOT_R"
            else:
                outer = min(200, speed + 20)
                inner = max(115, speed - 20)
                cmd = f"M,{inner},{outer}" if turn_left else f"M,{outer},{inner}"
                act_out = action

        with self.lock:
            self.auto_action = act_out
            self.auto_hint = hint
            self.auto_angle = round(angle, 1)
            self.auto_dist = round(bdist, 2)
            self.auto_cmd = cmd
        if self.esp.connected:
            self.esp.send(cmd)
        return cmd

    def configure(self, data):
        with self.lock:
            if "guard_enabled" in data:
                self.guard_enabled = bool(data["guard_enabled"])
            if "stop_dist" in data:
                self.stop_dist = max(0.10, min(3.0, float(data["stop_dist"])))
            if "slow_dist" in data:
                self.slow_dist = max(self.stop_dist + 0.1, min(4.0, float(data["slow_dist"])))

    def start(self):
        self.running = True
        self._thread = threading.Thread(target=self._run, name="safety", daemon=True)
        self._thread.start()

    def stop(self):
        self.running = False
        if self._thread:
            self._thread.join(2.0)

    def command(self, cmd):
        return self.esp.send(cmd)

    def manual_block(self, cmd):
        """Oldinga yurishni to'siq/chuqurlik yaqin bo'lsa bloklaydi; orqaga va burilish ochiq."""
        m = re.match(r"^[Mm][, ]\s*(-?\d+)\s*[, ]\s*(-?\d+)\s*$", cmd)
        if not m:
            return None
        l, r = int(m.group(1)), int(m.group(2))
        if l <= 0 or r <= 0:
            return None
        with self.lock:
            hp_guard = self.guard_enabled and bool(self.last_ok_t)
        if hp_guard and self.guard.scale <= 0.0:
            return f"{self.guard.reason}. Orqaga (S) yoki burilish (A/D) mumkin."
        if self.floor_vis is not None:
            vst = self.floor_vis.status()
            if vst.get("ok") and vst.get("enabled") and vst.get("guard_manual") and vst.get("calibrated") and vst.get("blocked"):
                c_pct = vst["free"][2] if vst.get("free") else 0
                return "RGB pol to'siq (C=%d%%) — oldinga bloklandi" % c_pct
        if self.nav is not None and self.nav.stop_on_qr and self.qr_det is not None:
            for q in self.qr_det.current():
                if float(q.get("age", 0.0)) < 1.0:
                    qname = q.get("station_name") or q.get("text") or "QR"
                    return "QR ko'rindi: %s (%.2f m) — oldinga to'xtatildi" % (qname, float(q.get("dist", 0.0)))
        return None

    def _update_guard(self, st):
        with self.lock:
            enabled, stop_d, slow_d = self.guard_enabled, self.stop_dist, self.slow_dist
        if st:
            with self._sync_lock:
                self.guard.update(st, stop_d, slow_d, time.time())
        elif self.last_ok_t:
            with self._sync_lock:
                self.guard.camera_lost()

        if not enabled:
            shown, reason = 1.0, "Himoya o'chirilgan"
        elif not self.last_ok_t:
            shown, reason = 1.0, "Sensor kutilmoqda" if self.sensor_mode == "hybrid" else ("LD19 LiDAR kutilmoqda" if self.sensor_mode == "lidar" else "HP60C kutilmoqda")
        else:
            shown, reason = self.guard.scale, self.guard.reason
        with self.lock:
            self.guard_scale = shown
            self.guard_reason = reason

    def _fused_status(self):
        dst = self.cam.status() if self.cam is not None else None
        if dst is not None and not dst.get("ok"):
            dst = None
        lst = self.lidar.status() if self.lidar is not None else None
        if lst is not None and not lst.get("ok"):
            lst = None
        if lst is not None and dst is not None:
            fused = dict(lst)
            fused["front"] = round(min(float(lst.get("front", 4.0)), float(dst.get("front", 4.0))), 2)
            fused["cliff"] = float(dst.get("cliff", 4.0))
            fused["blind"] = float(dst.get("blind", 0.0))
            fused["valid_ratio"] = max(float(lst.get("valid_ratio", 0.0)), float(dst.get("valid_ratio", 0.0)))
            fused["seq"] = int(lst.get("seq", 0)) * 100000 + (int(dst.get("seq", 0)) % 100000)
            return fused
        if lst is not None:
            return lst
        return dst

    def _run(self):
        while self.running:
            st = self._fused_status()
            with self.lock:
                self.ok = st is not None
                if self.ok:
                    self.last_ok_t = time.time()
                    self.auto_angle = round(float(st.get("best_angle", 0.0)), 1)
                    self.auto_dist = round(float(st.get("best_dist", st.get("front", 4.0))), 2)
                    if not self.auto_nav:
                        self.auto_hint = str(st.get("nav_hint", "Tayyor"))
            self._update_guard(st)
            self.auto_step(st)
            time.sleep(0.12)

    def snapshot(self):
        if self.cam is not None:
            depth = self.cam.status()
        elif self.lidar is not None:
            depth = self.lidar.status()
        else:
            depth = {"ok": False, "error": LIDAR_IMPORT_ERROR if self.sensor_mode == "lidar" else DEPTH_IMPORT_ERROR}
        lid_st = self.lidar.status() if self.lidar is not None else None
        mission = self.nav.snapshot() if self.nav is not None else None
        with self.lock:
            auto_enabled = (self.nav.mode == "free_nav" and self.nav.active) if self.nav is not None else self.auto_nav
            return {
                "sensor_mode": self.sensor_mode,
                "lidar": lid_st,
                "depth": depth,
                "guard": {
                    "enabled": self.guard_enabled,
                    "stop_dist": self.stop_dist,
                    "slow_dist": self.slow_dist,
                    "scale": self.guard_scale,
                    "reason": self.guard_reason,
                },
                "auto_nav": {
                    "enabled": auto_enabled,
                    "speed": self.auto_speed,
                    "action": self.auto_action,
                    "hint": self.auto_hint,
                    "best_angle": self.auto_angle,
                    "best_dist": self.auto_dist,
                    "cmd": self.auto_cmd,
                },
                "mission": mission,
                "config": {
                    "serial_port": self.esp.port,
                    "guard_enabled": self.guard_enabled,
                    "stop_dist": self.stop_dist,
                    "slow_dist": self.slow_dist,
                },
            }


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(poller, esp, cam4k=None, calib=None, speaker=None, marker_det=None, webrtc_pub=None, station_store=None, qr_det=None, nav=None, floor_vis=None, sys_mon=None, lidar=None, slam=None, dense3d=None, graph_floor=None):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send_bytes(self, code, data, ctype, extra_headers=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            if extra_headers:
                for hk, hv in extra_headers.items():
                    self.send_header(hk, hv)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _send_json(self, code, obj):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self._send_bytes(code, body, "application/json; charset=utf-8")

        def _read_json(self):
            length = int(self.headers.get("Content-Length", "0") or 0)
            if length <= 0:
                return {}
            raw = self.rfile.read(min(length, 65536))
            return json.loads(raw.decode("utf-8"))

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/":
                with open(INDEX_PATH, "rb") as f:
                    self._send_bytes(200, f.read(), "text/html; charset=utf-8")
                return

            pwa_routes = {
                "/manifest.webmanifest": ("manifest.webmanifest", "application/manifest+json; charset=utf-8"),
                "/sw.js": ("sw.js", "application/javascript; charset=utf-8"),
                "/icons/icon-192.png": ("icon-192.png", "image/png"),
                "/icons/icon-512.png": ("icon-512.png", "image/png"),
                "/icons/icon-maskable-512.png": ("icon-maskable-512.png", "image/png"),
                "/icons/icon.svg": ("icon.svg", "image/svg+xml; charset=utf-8"),
                "/favicon.ico": ("icon-192.png", "image/png"),
            }
            if u.path in pwa_routes:
                fname, ctype = pwa_routes[u.path]
                fpath = os.path.join(PWA_DIR, fname)
                if os.path.isfile(fpath):
                    with open(fpath, "rb") as f:
                        self._send_bytes(200, f.read(), ctype)
                else:
                    self._send_json(404, {"ok": False, "error": "PWA fayli topilmadi"})
                return

            if u.path == "/api/state":
                snap = poller.snapshot()
                c4 = cam4k.status() if cam4k is not None else {"ok": False, "error": CAM4K_IMPORT_ERROR}
                if webrtc_pub is not None:
                    c4["webrtc"] = webrtc_pub.status()
                else:
                    c4["webrtc"] = {"enabled": False, "available": False}
                snap["cam4k"] = c4
                snap["esp"] = esp.snapshot()
                snap["calib"] = calib.snapshot() if calib is not None else None
                snap["speech"] = speaker.status() if speaker is not None else None
                snap["markers"] = marker_det.current() if marker_det is not None else []
                snap["qr"] = qr_det.current() if qr_det is not None else []
                snap["stations"] = station_store.list() if station_store is not None else []
                snap["vision"] = floor_vis.status() if floor_vis is not None else {"ok": False, "enabled": False, "error": VISION_IMPORT_ERROR}
                snap["slam"] = slam.status() if slam is not None else None
                snap["dense3d"] = dense3d.status() if dense3d is not None else {"ok": False, "error": DENSE3D_IMPORT_ERROR}
                snap["graph_floor"] = graph_floor.status() if graph_floor is not None else {"ok": False, "error": GRAPH_FLOOR_IMPORT_ERROR}
                snap["sys"] = sys_mon.snapshot() if sys_mon is not None else None
                snap["ts"] = time.time()
                self._send_json(200, snap)
                return

            if u.path == "/api/qr/svg":
                if qr_svg is None:
                    self._send_json(503, {"ok": False, "error": QR_IMPORT_ERROR or "QR moduli yo'q"})
                    return
                qs = parse_qs(u.query)
                txt = (qs.get("text", [""])[0] or "").strip()
                try:
                    sz = max(120, min(900, int(qs.get("size", ["280"])[0])))
                    svg = qr_svg(txt, size_px=sz)
                except (ValueError, TypeError) as e:
                    self._send_json(400, {"ok": False, "error": str(e)})
                    return
                data = svg.encode("utf-8")
                dl = qs.get("download", ["0"])[0] in ("1", "true", "yes")
                self.send_response(200)
                self.send_header("Content-Type", "image/svg+xml; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                if dl:
                    fname = re.sub(r"[^A-Za-z0-9_\-]+", "_", txt).strip("_") or "qr_code"
                    self.send_header("Content-Disposition", f'attachment; filename="qr_{fname}.svg"')
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return

            if u.path == "/api/qr/png":
                if qr_png_bytes is None:
                    self._send_json(503, {"ok": False, "error": QR_IMPORT_ERROR or "QR moduli yo'q"})
                    return
                qs = parse_qs(u.query)
                txt = (qs.get("text", [""])[0] or "").strip()
                label = (qs.get("label", [""])[0] or "").strip()
                try:
                    sz = max(160, min(1200, int(qs.get("size", ["420"])[0])))
                    data = qr_png_bytes(txt, size_px=sz, label=label or None)
                except (ValueError, TypeError, RuntimeError) as e:
                    self._send_json(400, {"ok": False, "error": str(e)})
                    return
                dl = qs.get("download", ["0"])[0] in ("1", "true", "yes")
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                if dl:
                    fname = re.sub(r"[^A-Za-z0-9_\-]+", "_", txt).strip("_") or "qr_code"
                    self.send_header("Content-Disposition", f'attachment; filename="qr_{fname}.png"')
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return

            if u.path == "/api/qr/print":
                if station_store is None or render_printable_sheet is None:
                    self._send_json(503, {"ok": False, "error": QR_IMPORT_ERROR or "QR moduli yo'q"})
                    return
                qs = parse_qs(u.query)
                custom_text = (qs.get("text", [""])[0] or "").strip()
                try:
                    qr_cm = float(qs.get("cm", [nav.qr_size_cm if nav is not None else 14.0])[0])
                except (ValueError, TypeError):
                    qr_cm = nav.qr_size_cm if nav is not None else 14.0
                if custom_text:
                    custom_name = (qs.get("name", [custom_text])[0] or custom_text).strip()
                    custom_id = re.sub(r"[^A-Za-z0-9_\-]+", "_", custom_text.upper()).strip("_")[:24] or "QR"
                    items = [{"id": custom_id, "name": custom_name, "qr": custom_text, "dwell": 8}]
                else:
                    items = station_store.list()
                try:
                    html_doc = render_printable_sheet(items, qr_size_cm=qr_cm)
                except ValueError as e:
                    self._send_json(400, {"ok": False, "error": str(e)})
                    return
                self._send_bytes(200, html_doc.encode("utf-8"), "text/html; charset=utf-8")
                return

            if u.path == "/api/slam/map.jpg":
                data = slam.jpeg()[0] if slam is not None else None
                if data:
                    self._send_bytes(200, data, "image/jpeg")
                else:
                    self._send_json(503, {"ok": False, "error": SLAM_IMPORT_ERROR or "SLAM moduli yo'q"})
                return

            if u.path == "/api/slam/map3d.jpg":
                qs = parse_qs(u.query)
                try:
                    yaw = float(qs.get("yaw", ["35"])[0])
                except (ValueError, TypeError):
                    yaw = 35.0
                data = slam.jpeg_3d(yaw_deg=yaw)[0] if slam is not None else None
                if data:
                    self._send_bytes(200, data, "image/jpeg")
                else:
                    self._send_json(503, {"ok": False, "error": SLAM_IMPORT_ERROR or "SLAM moduli yo'q"})
                return

            if u.path == "/api/slam/stream":
                self._stream_slam()
                return

            if u.path == "/api/slam/stream3d":
                qs = parse_qs(u.query)
                try:
                    yaw = float(qs.get("yaw", ["35"])[0])
                except (ValueError, TypeError):
                    yaw = 35.0
                self._stream_slam3d(yaw_deg=yaw)
                return

            if u.path == "/api/lidar/frame.jpg":
                src = lidar if lidar is not None else (poller.cam if poller.sensor_mode == "lidar" else None)
                data = src.jpeg()[0] if src is not None else None
                if data:
                    self._send_bytes(200, data, "image/jpeg")
                else:
                    self._send_json(503, {"ok": False, "error": LIDAR_IMPORT_ERROR or "LD19 kadr yo'q"})
                return

            if u.path == "/api/lidar/stream":
                self._stream_lidar()
                return

            if u.path == "/api/vision/frame.jpg":
                if floor_vis is not None:
                    floor_vis.touch()
                    wait_end = time.time() + 0.8
                    while floor_vis.enabled and floor_vis.seq < 0 and time.time() < wait_end and poller.running:
                        time.sleep(0.05)
                    data = floor_vis.jpeg()[0]
                else:
                    data = None
                if data:
                    self._send_bytes(200, data, "image/jpeg")
                else:
                    self._send_json(503, {"ok": False, "error": VISION_IMPORT_ERROR or "RGB to'siq kadri yo'q"})
                return

            if u.path == "/api/vision/stream":
                self._stream_vision()
                return

            if u.path == "/api/cam4k/frame.jpg":
                data = cam4k.jpeg()[0] if cam4k is not None else None
                if data:
                    self._send_bytes(200, data, "image/jpeg")
                else:
                    self._send_json(503, {"ok": False, "error": "4K kadr yo'q"})
                return

            if u.path == "/api/cam4k/snapshot.jpg":
                data = cam4k.jpeg()[0] if cam4k is not None else None
                if data:
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Disposition", 'attachment; filename="robot_4k.jpg"')
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                else:
                    self._send_json(503, {"ok": False, "error": "4K kadr yo'q"})
                return

            if u.path == "/api/cam4k/stream":
                self._stream_cam4k()
                return

            if u.path == "/api/depth/probe":
                qs = parse_qs(u.query)
                try:
                    pu = float(qs.get("u", ["0.5"])[0])
                    pv = float(qs.get("v", ["0.5"])[0])
                except ValueError:
                    self._send_json(400, {"ok": False, "error": "u va v son bo'lishi kerak"})
                    return
                if poller.cam is None or not poller.cam.ok:
                    self._send_json(200, {"ok": False, "valid": False, "error": "HP60C ishlamayapti"})
                    return
                res = poller.cam.probe(pu, pv)
                res["ok"] = True
                self._send_json(200, res)
                return

            if u.path == "/api/graph_floor/graph":
                if graph_floor is None:
                    self._send_json(503, {"ok": False, "error": GRAPH_FLOOR_IMPORT_ERROR or "Graph-Floor moduli yo'q"})
                    return
                self._send_json(200, graph_floor.graph_json())
                return

            if u.path == "/api/dense3d/data":
                if dense3d is None:
                    self._send_json(503, {"ok": False, "error": DENSE3D_IMPORT_ERROR or "3D bulut moduli yo'q"})
                    return
                qs = parse_qs(u.query)
                try:
                    max_pts = max(5000, min(80000, int(qs.get("max_pts", ["60000"])[0])))
                except (ValueError, TypeError):
                    max_pts = 60000
                self._send_json(200, dense3d.webgl_payload(max_pts=max_pts))
                return

            if u.path == "/api/dense3d/export.ply":
                if dense3d is None:
                    self._send_json(503, {"ok": False, "error": DENSE3D_IMPORT_ERROR or "3D bulut moduli yo'q"})
                    return
                data = dense3d.ply_bytes()
                self._send_bytes(
                    200,
                    data,
                    "application/octet-stream",
                    extra_headers={"Content-Disposition": 'attachment; filename="room_3d_cloud.ply"'},
                )
                return

            if u.path == "/api/depth/rgbd_bundle":
                if poller.cam is None or not poller.cam.ok:
                    self._send_json(503, {"ok": False, "error": "HP60C ishlamayapti"})
                    return
                qs = parse_qs(u.query)
                try:
                    max_pts = max(500, min(40000, int(qs.get("max_pts", ["25000"])[0])))
                except (ValueError, TypeError):
                    max_pts = 25000
                try:
                    import io as _io
                    import cv2 as _cv2
                    import numpy as _np
                    pts7, dseq = poller.cam.colored_points_3d(max_pts=max_pts)
                    bgr, _ = poller.cam.color()
                    if bgr is None:
                        self._send_json(503, {"ok": False, "error": "HP60C RGB kadr yo'q"})
                        return
                    okj, enc = _cv2.imencode(".jpg", bgr, [_cv2.IMWRITE_JPEG_QUALITY, 90])
                    if not okj:
                        self._send_json(500, {"ok": False, "error": "JPEG kodlash xatosi"})
                        return
                    rgb_jpg = enc.tobytes()
                    dst = poller.cam.status()
                    sl_st = slam.status() if slam is not None else {}
                    if lidar is not None and lidar.ok:
                        la, ld, _ = lidar.scan_polar()
                        l_ang = _np.asarray(la, dtype=_np.float32)
                        l_dst = _np.asarray(ld, dtype=_np.float32)
                    else:
                        l_ang = _np.empty(0, dtype=_np.float32)
                        l_dst = _np.empty(0, dtype=_np.float32)
                    meta = {
                        "ts": time.time(),
                        "depth_seq": int(dseq),
                        "img_w": int(bgr.shape[1]),
                        "img_h": int(bgr.shape[0]),
                        "color_fx": float(getattr(poller.cam, "color_fx", 590.0)),
                        "height": float(dst.get("height") or 0.10),
                        "pitch": float(dst.get("pitch") or 0.0),
                        "roll": float(dst.get("roll") or 0.0),
                        "pose": sl_st.get("pose") or {"x": 0.0, "y": 0.0, "deg": 0.0},
                        "match_q": float(sl_st.get("match_q") or 0.0),
                        "pts_count": int(pts7.shape[0]),
                    }
                    buf = _io.BytesIO()
                    _np.savez_compressed(
                        buf,
                        pts7=pts7.astype(_np.float32),
                        rgb_jpg=_np.frombuffer(rgb_jpg, dtype=_np.uint8),
                        lidar_ang=l_ang,
                        lidar_dist=l_dst,
                        meta_json=_np.array(json.dumps(meta, ensure_ascii=False)),
                    )
                    self._send_bytes(200, buf.getvalue(), "application/octet-stream")
                except Exception as e:
                    self._send_json(500, {"ok": False, "error": str(e)})
                return

            if u.path in ("/api/depth/frame.jpg", "/api/depth/stream"):
                view = parse_qs(u.query).get("v", ["depth"])[0]
                if view not in ("camera", "depth", "map", "overlay"):
                    view = "depth"
                if poller.cam is None and lidar is not None:
                    if u.path.endswith("stream"):
                        self._stream_lidar()
                        return
                    data = lidar.jpeg()[0]
                    if data:
                        self._send_bytes(200, data, "image/jpeg")
                    else:
                        self._send_json(503, {"ok": False, "error": "LD19 kadr yo'q"})
                    return
                if u.path.endswith("stream"):
                    self._stream_depth(view)
                    return
                markers = marker_det.current() if (marker_det is not None and view == "overlay") else None
                qr_codes = qr_det.current() if (qr_det is not None and view == "overlay") else None
                data = poller.cam.view(view, markers=markers, qr_codes=qr_codes)[0] if poller.cam is not None else None
                if data:
                    self._send_bytes(200, data, "image/jpeg")
                else:
                    self._send_json(503, {"ok": False, "error": "HP60C kadr yo'q"})
                return

            self._send_json(404, {"ok": False, "error": "Topilmadi"})

        def _stream_cam4k(self):
            if cam4k is None:
                self._send_json(503, {"ok": False, "error": "4K kamera mavjud emas"})
                return
            cam4k.touch()
            # On-demand rejimda birinchi kadrni kutamiz
            wait_end = time.time() + (4.5 if getattr(cam4k, "on_demand", False) else 0.0)
            while not cam4k.ok and time.time() < wait_end and poller.running:
                time.sleep(0.05)
            if not cam4k.ok:
                self._send_json(503, {"ok": False, "error": "4K kamera ishlamayapti"})
                return
            self.close_connection = True
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                last_sent = 0.0
                miss_since = None
                while poller.running:
                    target_fps = CAM4K_STREAM_FPS.get(getattr(cam4k, "preset", "1080p"), 12)
                    min_dt = 1.0 / max(1, target_fps)
                    if hasattr(cam4k, "preview_jpeg"):
                        data, seq = cam4k.preview_jpeg(max_w=1280, quality=72)
                    else:
                        data, seq = cam4k.jpeg()
                    if data is None:
                        if miss_since is None:
                            miss_since = time.time()
                        elif time.time() - miss_since > 2.5:
                            break
                        time.sleep(0.04)
                        continue
                    miss_since = None
                    if seq == last:
                        time.sleep(0.015)
                        continue
                    now = time.time()
                    wait_s = min_dt - (now - last_sent)
                    if wait_s > 0.005:
                        time.sleep(wait_s)
                        continue
                    last = seq
                    last_sent = time.time()
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data)
                        + data + b"\r\n"
                    )
                    self.wfile.flush()
            except OSError:
                pass

        def _stream_slam(self):
            if slam is None:
                self._send_json(503, {"ok": False, "error": SLAM_IMPORT_ERROR or "SLAM moduli yo'q"})
                return
            self.close_connection = True
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                while poller.running:
                    cur = slam.status()["seq"]
                    if cur == last:
                        time.sleep(0.08)
                        continue
                    data, last = slam.jpeg()
                    if data:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data)
                            + data + b"\r\n"
                        )
                        self.wfile.flush()
                    time.sleep(0.16)
            except OSError:
                pass

        def _stream_slam3d(self, yaw_deg=35.0):
            if slam is None:
                self._send_json(503, {"ok": False, "error": SLAM_IMPORT_ERROR or "SLAM moduli yo'q"})
                return
            self.close_connection = True
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                while poller.running:
                    cur = slam.status()["seq"]
                    if cur == last:
                        time.sleep(0.12)
                        continue
                    data, last = slam.jpeg_3d(yaw_deg=yaw_deg)
                    if data:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data)
                            + data + b"\r\n"
                        )
                        self.wfile.flush()
                    time.sleep(0.25)
            except OSError:
                pass

        def _stream_lidar(self):
            src = lidar if lidar is not None else (poller.cam if poller.sensor_mode == "lidar" else None)
            if src is None:
                self._send_json(503, {"ok": False, "error": LIDAR_IMPORT_ERROR or "LD19 moduli yo'q"})
                return
            self.close_connection = True
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                while poller.running:
                    data, _ = src.jpeg()
                    if data:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data)
                            + data + b"\r\n"
                        )
                        self.wfile.flush()
                    time.sleep(0.065 if src.ok else 0.22)
            except OSError:
                pass

        def _stream_vision(self):
            if floor_vis is None:
                self._send_json(503, {"ok": False, "error": VISION_IMPORT_ERROR or "RGB vision moduli yo'q"})
                return
            floor_vis.touch()
            self.close_connection = True
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                while poller.running:
                    floor_vis.touch()
                    if floor_vis.seq == last:
                        time.sleep(0.03)
                        continue
                    data, last = floor_vis.jpeg()
                    if data:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data)
                            + data + b"\r\n"
                        )
                        self.wfile.flush()
                    time.sleep(0.07)
            except OSError:
                pass

        def _stream_depth(self, view):
            cam = poller.cam
            if cam is None or not cam.ok:
                self._send_json(503, {"ok": False, "error": "HP60C ishlamayapti"})
                return
            self.close_connection = True
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                miss_since = None
                while poller.running:
                    if not cam.ok:
                        if miss_since is None:
                            miss_since = time.time()
                        elif time.time() - miss_since > 1.8:
                            break
                        time.sleep(0.06)
                        continue
                    miss_since = None
                    if cam.seq == last:
                        time.sleep(0.02)
                        continue
                    markers = marker_det.current() if (marker_det is not None and view == "overlay") else None
                    qr_codes = qr_det.current() if (qr_det is not None and view == "overlay") else None
                    data, last = cam.view(view, markers=markers, qr_codes=qr_codes)
                    if data:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data)
                            + data + b"\r\n"
                        )
                        self.wfile.flush()
                    time.sleep(0.05)
            except OSError:
                pass

        def do_POST(self):
            u = urlparse(self.path)
            try:
                data = self._read_json()
            except Exception as e:
                self._send_json(400, {"ok": False, "error": f"Noto'g'ri JSON: {e}"})
                return

            if u.path == "/api/esp/cmd":
                cmd = str(data.get("cmd", "")).strip()
                drive_id = str(data.get("drive") or "")
                if cmd not in ("PING", "READ"):
                    poller.abort_auto_nav(send_stop=False)
                    if dense3d is not None:
                        dense3d.stop_scan()
                    if calib is not None:
                        calib.abort()
                block = poller.manual_block(cmd)
                if drive_id and cmd.startswith("M,"):
                    ok, msg = esp.set_drive(drive_id, cmd)
                elif block:
                    ok, msg = esp.send("M,0,0")
                else:
                    if cmd in ("S", "STOP"):
                        esp.end_drive(drive_id)
                    ok, msg = poller.command(cmd)
                if block:
                    self._send_json(200, {"ok": False, "message": block, "cmd": cmd, "blocked": True})
                    return
                self._send_json(200, {"ok": ok, "message": msg, "cmd": cmd})
                return

            if u.path == "/api/nav":
                try:
                    enabled = bool(data.get("enabled", False))
                    speed = data.get("speed")
                    if enabled:
                        esp.end_drive()
                        if calib is not None:
                            calib.abort()
                    poller.set_auto_nav(enabled, speed)
                    self._send_json(200, {"ok": True, "auto_nav": poller.snapshot()["auto_nav"]})
                except (TypeError, ValueError) as e:
                    self._send_json(200, {"ok": False, "error": str(e)})
                return

            if u.path == "/api/cam4k":
                if cam4k is None:
                    self._send_json(200, {"ok": False, "error": CAM4K_IMPORT_ERROR})
                    return
                try:
                    if "preset" in data:
                        cam4k.set_preset(data["preset"])
                    self._send_json(200, {"ok": True, "cam4k": cam4k.status()})
                except ValueError as e:
                    self._send_json(200, {"ok": False, "error": str(e)})
                return

            if u.path == "/api/depth":
                cam = poller.cam
                try:
                    if cam is None:
                        raise ValueError(DEPTH_IMPORT_ERROR)
                    if data.get("action") == "level":
                        cam.level()
                    elif "width" in data:
                        cam.set_width(data["width"])
                    else:
                        cam.set_mount(data.get("height"), data.get("pitch"), data.get("roll"))
                    self._send_json(200, {"ok": True, "depth": cam.status()})
                except (TypeError, ValueError, OSError) as e:
                    self._send_json(200, {"ok": False, "error": str(e)})
                return

            if u.path == "/api/speech":
                if speaker is None or not speaker.available:
                    self._send_json(200, {"ok": False, "error": "espeak-ng o'rnatilmagan"})
                    return
                if "enabled" in data:
                    speaker.set_enabled(data["enabled"])
                    self._send_json(200, {"ok": True})
                    return
                ok = speaker.say(str(data.get("say", "")))
                self._send_json(200, {"ok": ok, "error": None if ok else "ovoz o'chiq yoki navbat to'la"})
                return

            if u.path == "/api/calib":
                action = data.get("action")
                try:
                    if action == "run":
                        poller.abort_auto_nav(send_stop=False)
                        esp.end_drive()
                        calib.run(data.get("left"), data.get("right"), data.get("seconds"))
                    elif action == "go":
                        poller.abort_auto_nav(send_stop=False)
                        esp.end_drive()
                        calib.go(str(data.get("key", "")), data.get("value"))
                    elif action == "abort":
                        calib.abort()
                    elif action == "record":
                        calib.record(data.get("measured"), data.get("id"))
                    elif action == "delete":
                        calib.delete(data.get("id"))
                    else:
                        raise ValueError("action: run, go, abort, record yoki delete")
                    self._send_json(200, {"ok": True, "calib": calib.snapshot()})
                except (TypeError, ValueError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "calib": calib.snapshot()})
                return

            if u.path == "/api/stations":
                if station_store is None:
                    self._send_json(200, {"ok": False, "error": QR_IMPORT_ERROR or "QR moduli yo'q"})
                    return
                action = str(data.get("action", "")).strip()
                try:
                    if action == "upsert":
                        rec = station_store.upsert(
                            data.get("id") or data.get("name"),
                            data.get("name") or data.get("id"),
                            data.get("qr"),
                            data.get("dwell", 8),
                        )
                        self._send_json(200, {"ok": True, "station": rec, "stations": station_store.list()})
                    elif action == "delete":
                        station_store.delete(data.get("id"))
                        self._send_json(200, {"ok": True, "stations": station_store.list()})
                    elif action == "reset":
                        self._send_json(200, {"ok": True, "stations": station_store.reset_defaults()})
                    else:
                        raise ValueError("action: upsert, delete yoki reset")
                except (TypeError, ValueError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "stations": station_store.list()})
                return

            if u.path == "/api/mission":
                if nav is None:
                    self._send_json(200, {"ok": False, "error": QR_IMPORT_ERROR or "Navigatsiya moduli yo'q"})
                    return
                action = str(data.get("action", "")).strip()
                try:
                    speech_msg = None
                    if action == "start":
                        esp.end_drive()
                        if calib is not None:
                            calib.abort()
                        _, speech_msg = nav.start_mission(
                            data.get("route") or [],
                            return_base=data.get("return_base"),
                            speed=data.get("speed"),
                            dwell_sec=data.get("dwell_sec"),
                            approach_dist=data.get("approach_dist"),
                        )
                    elif action == "goto":
                        esp.end_drive()
                        if calib is not None:
                            calib.abort()
                        _, speech_msg = nav.goto_station(
                            data.get("station_id"),
                            speed=data.get("speed"),
                            dwell_sec=data.get("dwell_sec"),
                            approach_dist=data.get("approach_dist"),
                        )
                    elif action == "confirm":
                        ok_c, speech_msg = nav.confirm_continue()
                        if not ok_c:
                            raise ValueError("Hozir bekatda kutilmayapti")
                    elif action == "pause":
                        nav.pause()
                        esp.send("S")
                    elif action == "resume":
                        esp.end_drive()
                        if calib is not None:
                            calib.abort()
                        nav.resume()
                    elif action == "stop":
                        nav.stop("To'xtatildi")
                        esp.send("S")
                    elif action == "config":
                        nav.update_config(
                            speed=data.get("speed"),
                            approach_dist=data.get("approach_dist"),
                            dwell_sec=data.get("dwell_sec"),
                            qr_size_cm=data.get("qr_size_cm"),
                            return_base=data.get("return_base"),
                            stop_on_qr=data.get("stop_on_qr") if "stop_on_qr" in data else None,
                        )
                        if qr_det is not None and "qr_size_cm" in data and data["qr_size_cm"] is not None:
                            qr_det.set_qr_size(nav.qr_size_cm)
                    else:
                        raise ValueError("action: start, goto, confirm, pause, resume, stop yoki config")
                    if speech_msg and speaker is not None:
                        speaker.say(speech_msg)
                    self._send_json(200, {"ok": True, "mission": nav.snapshot()})
                except (TypeError, ValueError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "mission": nav.snapshot()})
                return

            if u.path == "/api/graph_floor":
                if graph_floor is None:
                    self._send_json(200, {"ok": False, "error": GRAPH_FLOOR_IMPORT_ERROR or "Graph-Floor moduli yo'q"})
                    return
                action = str(data.get("action", "")).strip()
                try:
                    if action == "rebuild":
                        n_nodes = slam.rebuild_graph_floor() if slam is not None else 0
                        self._send_json(200, {"ok": True, "nodes": n_nodes, "graph_floor": graph_floor.status()})
                        return
                    elif action == "config":
                        graph_floor.set_config(
                            enabled=data.get("enabled") if "enabled" in data else None,
                            show_overlay=data.get("show_overlay") if "show_overlay" in data else None,
                            risk_weight=data.get("risk_weight") if "risk_weight" in data else None,
                        )
                        if slam is not None:
                            with slam.lock:
                                slam._cache_seq = -1
                                slam._map_seq += 1
                    elif action == "report_event":
                        ev = graph_floor.observe_obstacle(
                            float(data.get("x", 0.0)),
                            float(data.get("y", 0.0)),
                            severity=float(data.get("severity", 1.0)),
                        )
                        if slam is not None:
                            with slam.lock:
                                slam._cache_seq = -1
                                slam._map_seq += 1
                        self._send_json(200, {"ok": True, "event": ev, "graph_floor": graph_floor.status()})
                        return
                    elif action == "peer_update":
                        graph_floor.update_peer(
                            robot_id=data.get("robot_id", "peer_1"),
                            x=float(data.get("x", 0.0)),
                            y=float(data.get("y", 0.0)),
                            vx=float(data.get("vx", 0.0)),
                            vy=float(data.get("vy", 0.0)),
                            target_x=data.get("target_x"),
                            target_y=data.get("target_y"),
                        )
                        if slam is not None:
                            with slam.lock:
                                slam._cache_seq = -1
                                slam._map_seq += 1
                    elif action == "peer_clear":
                        graph_floor.clear_peers()
                        if slam is not None:
                            with slam.lock:
                                slam._cache_seq = -1
                                slam._map_seq += 1
                    elif action == "reset_learning":
                        graph_floor.reset_learning()
                        if slam is not None:
                            with slam.lock:
                                slam._cache_seq = -1
                                slam._map_seq += 1
                    elif action == "save":
                        graph_floor.save()
                    else:
                        raise ValueError("Noma'lum Graph-Floor action: " + action)
                    self._send_json(200, {"ok": True, "graph_floor": graph_floor.status()})
                except (TypeError, ValueError, OSError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "graph_floor": graph_floor.status()})
                return

            if u.path == "/api/dense3d":
                if dense3d is None:
                    self._send_json(200, {"ok": False, "error": DENSE3D_IMPORT_ERROR or "3D bulut moduli yo'q"})
                    return
                action = str(data.get("action", "")).strip()
                try:
                    if action == "capture":
                        st_d, info_d = dense3d.capture_now(
                            max_pts=int(data.get("max_pts", 25000)),
                            auto_save=bool(data.get("auto_save", True)),
                        )
                        self._send_json(200, {"ok": True, "capture": info_d, "dense3d": st_d})
                        return
                    elif action == "start_scan":
                        mode = str(data.get("mode", "pano360"))
                        clear_first = bool(data.get("clear_first", False))
                        st_d = dense3d.start_auto_scan(mode=mode, clear_first=clear_first)
                        self._send_json(200, {"ok": True, "dense3d": st_d})
                        return
                    elif action == "stop_scan":
                        dense3d.stop_scan()
                    elif action == "clear":
                        dense3d.stop_scan()
                        dense3d.clear(delete_file=bool(data.get("delete_file", False)))
                    elif action == "save":
                        dense3d.save()
                    elif action == "load":
                        ok_l = dense3d.load()
                        self._send_json(200, {"ok": ok_l, "dense3d": dense3d.status()})
                        return
                    elif action == "config":
                        dense3d.set_config(
                            include_floor=data.get("include_floor") if "include_floor" in data else None,
                        )
                    else:
                        raise ValueError("Noma'lum 3D action: " + action)
                    self._send_json(200, {"ok": True, "dense3d": dense3d.status()})
                except (TypeError, ValueError, RuntimeError, OSError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "dense3d": dense3d.status()})
                return

            if u.path == "/api/slam":
                if slam is None:
                    self._send_json(200, {"ok": False, "error": SLAM_IMPORT_ERROR or "SLAM moduli yo'q"})
                    return
                action = str(data.get("action", "")).strip()
                try:
                    speech_msg = None
                    if action == "start_mapping":
                        slam.start_mapping()
                    elif action == "stop_mapping":
                        slam.stop_mapping()
                    elif action == "clear":
                        slam.stop_nav("Xarita tozalandi")
                        slam.clear()
                    elif action == "save":
                        slam.save()
                    elif action == "save_as":
                        rec = slam.save_map_as(data.get("name"))
                        self._send_json(200, {"ok": True, "map": rec, "slam": slam.status()})
                        return
                    elif action == "new_map":
                        slam.new_map()
                    elif action == "select_map":
                        rec = slam.select_map(str(data.get("id", "")))
                        self._send_json(200, {"ok": True, "map": rec, "slam": slam.status()})
                        return
                    elif action == "delete_map":
                        slam.delete_map(str(data.get("id", "")))
                    elif action == "load":
                        slam.load()
                    elif action == "add_point":
                        rec = slam.add_waypoint(
                            name=data.get("name"),
                            x=data.get("x"),
                            y=data.get("y"),
                            yaw=data.get("yaw"),
                            u=data.get("u"),
                            v=data.get("v"),
                            use_robot=bool(data.get("use_robot", False)),
                        )
                        self._send_json(200, {"ok": True, "waypoint": rec, "slam": slam.status()})
                        return
                    elif action == "delete_point":
                        slam.delete_waypoint(str(data.get("id", "")))
                    elif action == "goto":
                        esp.end_drive()
                        poller.abort_auto_nav(send_stop=False)
                        if "speed" in data and data["speed"] is not None:
                            with poller.lock:
                                poller.auto_speed = max(115, min(220, int(data["speed"])))
                        speech_msg = slam.goto_point(str(data.get("id", "")))
                    elif action == "route":
                        esp.end_drive()
                        poller.abort_auto_nav(send_stop=False)
                        if "speed" in data and data["speed"] is not None:
                            with poller.lock:
                                poller.auto_speed = max(115, min(220, int(data["speed"])))
                        speech_msg = slam.start_route(data.get("ids") or [])
                    elif action == "confirm":
                        ok_c, speech_msg = slam.confirm_continue()
                        if not ok_c:
                            raise ValueError("Hozir nuqtada kutilmayapti")
                    elif action == "stop_nav":
                        slam.stop_nav("To'xtatildi")
                        esp.send("S")
                    elif action == "relocalize":
                        res = slam.relocalize()
                        self._send_json(200, {"ok": True, "relocalize": res, "slam": slam.status()})
                        return
                    elif action == "enrich_3d":
                        slam.set_enrich_3d(bool(data.get("enabled", False)))
                    elif action == "realistic_rgb":
                        slam.set_realistic_rgb(bool(data.get("enabled", True)))
                    elif action == "erase":
                        res = slam.erase_at(
                            u=data.get("u"),
                            v=data.get("v"),
                            x=data.get("x"),
                            y=data.get("y"),
                            radius_m=data.get("radius_m", 0.35),
                            target=data.get("target", "all"),
                        )
                        self._send_json(200, {"ok": True, "erase": res, "slam": slam.status()})
                        return
                    elif action == "clean_noise":
                        res = slam.clean_noise(
                            min_2d_blob=int(data.get("min_2d", 4)),
                            min_3d_blob=int(data.get("min_3d", 4)),
                        )
                        self._send_json(200, {"ok": True, "clean": res, "slam": slam.status()})
                        return
                    elif action == "undo":
                        ok_u = slam.undo_edit()
                        self._send_json(200, {"ok": ok_u, "slam": slam.status()})
                        return
                    elif action == "config":
                        slam.set_config(bypass_wait_s=data.get("bypass_wait_s"))
                    else:
                        raise ValueError("Noma'lum SLAM action: " + action)
                    if speech_msg and speaker is not None:
                        speaker.say(speech_msg)
                    self._send_json(200, {"ok": True, "slam": slam.status()})
                except (TypeError, ValueError, OSError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "slam": slam.status()})
                return

            if u.path == "/api/lidar":
                src = lidar if lidar is not None else (poller.cam if poller.sensor_mode == "lidar" else None)
                if src is None:
                    self._send_json(200, {"ok": False, "error": LIDAR_IMPORT_ERROR or "LD19 moduli yo'q"})
                    return
                try:
                    src.update_config(
                        port=data.get("port") if "port" in data else None,
                        angle_offset=data.get("angle_offset") if "angle_offset" in data else None,
                        max_range=data.get("max_range") if "max_range" in data else None,
                    )
                    self._send_json(200, {"ok": True, "lidar": src.status()})
                except (TypeError, ValueError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "lidar": src.status()})
                return

            if u.path == "/api/vision":
                if floor_vis is None:
                    self._send_json(200, {"ok": False, "error": VISION_IMPORT_ERROR or "RGB vision moduli yo'q"})
                    return
                try:
                    if data.get("action") == "calibrate":
                        floor_vis.request_calibrate()
                    else:
                        floor_vis.update_config(
                            enabled=data.get("enabled") if "enabled" in data else None,
                            fuse_nav=data.get("fuse_nav") if "fuse_nav" in data else None,
                            guard_manual=data.get("guard_manual") if "guard_manual" in data else None,
                            auto_horizon=data.get("auto_horizon") if "auto_horizon" in data else None,
                            color_thresh=data.get("color_thresh") if "color_thresh" in data else None,
                            edge_thresh=data.get("edge_thresh") if "edge_thresh" in data else None,
                            block_pct=data.get("block_pct") if "block_pct" in data else None,
                            kp=data.get("kp") if "kp" in data else None,
                            horizon_pct=data.get("horizon_pct") if "horizon_pct" in data else None,
                        )
                    self._send_json(200, {"ok": True, "vision": floor_vis.status()})
                except (TypeError, ValueError) as e:
                    self._send_json(200, {"ok": False, "error": str(e), "vision": floor_vis.status()})
                return

            if u.path == "/api/config":
                if "serial_port" in data:
                    esp.set_port(str(data["serial_port"]))
                if hasattr(esp, "configure"):
                    motor_cfg = {}
                    if isinstance(data.get("motor"), dict):
                        motor_cfg.update(data["motor"])
                    for k in ("invert_left", "invert_right", "swap_lr", "pwm_hz"):
                        if k in data:
                            motor_cfg[k] = data[k]
                    if motor_cfg:
                        esp.configure(motor_cfg)
                poller.configure(data)
                snap = poller.snapshot()
                snap["ok"] = True
                snap["cam4k"] = cam4k.status() if cam4k is not None else None
                snap["esp"] = esp.snapshot()
                self._send_json(200, snap)
                return

            self._send_json(404, {"ok": False, "error": "Topilmadi"})

    return Handler


def parse_args():
    is_win = platform.system().lower().startswith("win")
    p = argparse.ArgumentParser(description="Pi 4 Robot Panel: HP60C 3D + 4K USB + ESP32")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8090)
    p.add_argument("--depth-cam", default=os.environ.get("DEPTH_CAM", "auto"))
    p.add_argument("--depth-width", type=int, choices=(160, 320, 640),
                   default=int(os.environ.get("DEPTH_WIDTH", 640)))
    p.add_argument("--depth-grid", type=int, choices=(160, 240, 320),
                   default=int(os.environ.get("DEPTH_GRID", 240)))
    p.add_argument("--cam4k", default=os.environ.get("CAM4K", "auto"))
    p.add_argument("--cam4k-preset", choices=tuple(CAM4K_PRESETS.keys()),
                   default=os.environ.get("CAM4K_PRESET", "720p"))
    p.add_argument("--cam4k-ondemand", action="store_true",
                   default=os.environ.get("CAM4K_ONDEMAND", "") in ("1", "true", "yes"))
    p.add_argument("--webrtc-port", type=int, default=int(os.environ.get("WEBRTC_PORT", 8889)))
    p.add_argument("--no-webrtc", action="store_true")
    p.add_argument("--sensor-mode", choices=("hybrid", "lidar", "hp60c"),
                   default=os.environ.get("SENSOR_MODE", "hybrid"))
    p.add_argument("--lidar-port", default=os.environ.get("LIDAR_PORT", "auto"))
    p.add_argument("--enable-apriltag", action="store_true",
                   default=os.environ.get("ENABLE_APRILTAG", "") in ("1", "true", "yes"))
    p.add_argument("--motor-driver", choices=("auto", "gpio", "esp32"),
                   default=os.environ.get("MOTOR_DRIVER", "auto"))
    p.add_argument("--serial-port", default=os.environ.get("ESP_SERIAL_PORT", "" if is_win else "/dev/ttyUSB0"))
    p.add_argument("--baud", type=int, default=115200)
    return p.parse_args()


def _create_motor_bridge(args):
    cfg = {}
    if os.path.exists(MOTOR_CFG_PATH):
        try:
            with open(MOTOR_CFG_PATH, "r", encoding="utf-8") as f:
                loaded = json.load(f)
            if isinstance(loaded, dict):
                cfg = loaded
        except Exception:
            cfg = {}

    lgpio_ok = False
    if GpioMotorBridge is not None:
        try:
            import lgpio as _lgpio  # noqa: F401
            lgpio_ok = True
        except ImportError:
            lgpio_ok = False

    has_serial_dev = bool(
        (args.serial_port and os.path.exists(args.serial_port))
        or glob.glob("/dev/ttyUSB*")
        or glob.glob("/dev/ttyACM*")
    )

    use_gpio = (
        args.motor_driver == "gpio"
        or (
            args.motor_driver == "auto"
            and GpioMotorBridge is not None
            and (cfg.get("driver") == "gpio" or (not has_serial_dev and lgpio_ok))
        )
    )
    if use_gpio and GpioMotorBridge is not None:
        return GpioMotorBridge(cfg_path=MOTOR_CFG_PATH)
    return EspBridge(args.serial_port, args.baud)


def main():
    try:
        import cv2 as _cv2
        _cv2.setNumThreads(2)
    except Exception:
        pass
    args = parse_args()
    esp = _create_motor_bridge(args)
    speaker = Speaker()
    sys_mon = SystemMonitor()
    use_lidar = args.sensor_mode in ("hybrid", "lidar")
    use_hp60c = args.sensor_mode in ("hybrid", "hp60c")
    lidar = Ld19Lidar(args.lidar_port, LIDAR_CFG_PATH) if (use_lidar and Ld19Lidar is not None) else None
    hp_grid = min(args.depth_grid, 160) if args.sensor_mode == "hybrid" else args.depth_grid
    hp_period = 0.12 if args.sensor_mode == "hybrid" else 0.05
    hp_vis_fps = 5.0 if args.sensor_mode == "hybrid" else 10.0
    cam = DepthCamera(args.depth_cam, DEPTH_PATH, width=args.depth_width, target_w=hp_grid, period=hp_period) if (use_hp60c and DepthCamera is not None) else None
    cam4k = RgbCamera(args.cam4k, preset=args.cam4k_preset, on_demand=args.cam4k_ondemand) if RgbCamera is not None else None
    floor_vis = FloorVision(cam, None, FLOOR_VISION_CFG_PATH, fps=hp_vis_fps) if (use_hp60c and FloorVision is not None) else None
    graph_floor = GraphFloorEngine(save_path=GRAPH_FLOOR_PATH) if GraphFloorEngine is not None else None
    if graph_floor is not None:
        graph_floor.load()
    slam = SlamMapper(lidar, cam, esp, map_path=SLAM_MAP_PATH, wp_path=SLAM_WP_PATH, hz=9.5, graph_floor=graph_floor) if (SlamMapper is not None and lidar is not None) else None
    dense3d = DenseCloudManager(cam=cam, lidar=lidar, slam=slam, esp=esp, poller=None, sys_mon=sys_mon, save_path=DENSE3D_PATH) if DenseCloudManager is not None else None
    station_store = StationStore(STATIONS_PATH) if StationStore is not None else None
    nav = DeliveryNavigator(station_store, DELIVERY_CFG_PATH) if (station_store is not None and DeliveryNavigator is not None) else None
    qr_det = None
    poller = SafetyLoop(cam, esp, nav=nav, qr_det=None, speaker=speaker, floor_vis=floor_vis, sensor_mode=args.sensor_mode, lidar=lidar, slam=slam)
    if dense3d is not None:
        dense3d.poller = poller
        dense3d.load()
    if floor_vis is not None:
        floor_vis.active_fn = lambda: floor_vis.viewed or floor_vis.guard_manual or poller.is_autonomous()
    def _esp_moving():
        es = esp.snapshot()
        return abs(es.get("left", 0)) > 0 or abs(es.get("right", 0)) > 0 or es.get("mode") != "STOP"
    if QrStationDetector is not None and station_store is not None:
        qr_cm = nav.qr_size_cm if nav is not None else 14.0
        qr_det = QrStationDetector(
            cam4k,
            cam,
            station_store,
            lambda: (cam4k.viewed if cam4k is not None else False) or (cam.viewed if cam is not None else False) or poller.is_autonomous() or (nav is not None and nav.stop_on_qr and _esp_moving()),
            qr_size_m=qr_cm / 100.0,
            fps=2.0,
        )
        poller.qr_det = qr_det
    esp.drive_filter = lambda cmd: poller.manual_block(cmd) is not None
    marker_det = None
    if args.enable_apriltag and cam is not None and MarkerDetector is not None:
        marker_det = MarkerDetector(cam, lambda: cam.viewed or poller.is_autonomous(), fps=3)
    webrtc_pub = None
    if cam4k is not None and H264Publisher is not None and not args.no_webrtc:
        webrtc_pub = H264Publisher(cam4k, webrtc_port=args.webrtc_port)

    esp.start()
    if lidar is not None:
        lidar.start()
    if cam is not None:
        cam.start()
    if marker_det is not None:
        marker_det.start()
    if cam4k is not None:
        cam4k.start()
    if floor_vis is not None:
        floor_vis.start()
    if slam is not None:
        slam.start()
    if qr_det is not None:
        qr_det.start()
    if webrtc_pub is not None:
        webrtc_pub.start()
    poller.start()

    calib = Calibrator(esp, CALIB_PATH)
    srv = DashboardServer(
        (args.host, args.port),
        make_handler(poller, esp, cam4k, calib, speaker, marker_det, webrtc_pub, station_store, qr_det, nav, floor_vis, sys_mon, lidar, slam, dense3d, graph_floor),
    )

    restart_requested = {"flag": False}

    def _shutdown(signum, frame):
        poller.running = False
        threading.Thread(target=srv.shutdown, daemon=True).start()

    def _reload(signum, frame):
        restart_requested["flag"] = True
        poller.running = False
        threading.Thread(target=srv.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)
    if hasattr(signal, "SIGUSR1"):
        signal.signal(signal.SIGUSR1, _reload)

    if getattr(esp, "port", "").startswith("GPIO"):
        motor_desc = f"MOTOR=gpio({esp.l_rpwm},{esp.l_lpwm}/{esp.r_rpwm},{esp.r_lpwm})"
    else:
        motor_desc = f"ESP={args.serial_port or 'ochiq'}"
    print(
        f"Dashboard tayyor: http://localhost:{args.port} "
        f"(MODE={args.sensor_mode}, "
        f"LD19={args.lidar_port if lidar is not None else 'off'}, "
        f"HP60C={'off' if cam is None else f'{args.depth_cam}/{args.depth_width}/grid={args.depth_grid}'}, "
        f"4K={args.cam4k}/{args.cam4k_preset}{'/ondemand' if args.cam4k_ondemand else ''}, "
        f"QR={'on' if qr_det is not None else 'off'}, "
        f"SLAM={'on' if slam is not None else 'off'}, "
        f"RGB5={'on' if floor_vis is not None else 'off'}, "
        f"AprilTag={'on' if marker_det is not None else 'off'}, "
        f"WebRTC={'off' if args.no_webrtc else args.webrtc_port}, "
        f"{motor_desc})",
        flush=True,
    )
    try:
        srv.serve_forever()
    finally:
        poller.abort_auto_nav(send_stop=True)
        calib.abort()
        poller.stop()
        esp.stop()
        if webrtc_pub is not None:
            webrtc_pub.stop()
        if qr_det is not None:
            qr_det.stop()
        if floor_vis is not None:
            floor_vis.stop()
        if dense3d is not None:
            dense3d.stop_scan()
        if graph_floor is not None:
            try:
                graph_floor.save()
            except Exception:
                pass
        if slam is not None:
            slam.stop()
        if marker_det is not None:
            marker_det.stop()
        if cam4k is not None:
            cam4k.stop()
        if lidar is not None:
            lidar.stop()
        if cam is not None:
            cam.stop()
        srv.server_close()
    if restart_requested["flag"]:
        sys.exit(42)


if __name__ == "__main__":
    main()
