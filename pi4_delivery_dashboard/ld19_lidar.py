# -*- coding: utf-8 -*-
"""LDRobot LD19 360° 2D LiDAR drayveri (Pi 4 GPIO /dev/serial0 yoki USB-UART @ 230400).

To'g'ridan-to'g'ri 47 baytli 0x54 0x2C paketlarini CRC-8 bilan tekshiradi,
burchak despike + vaqt bo'yicha asimmetrik filtr qo'llaydi va:
  - LidarGuard / DeliveryNavigator bilan to'liq mos status()
  - VFH-uslubidagi bo'sh yo'lak (gap) navigatsiyasi
  - On-demand 360° radar xarita (JPEG)
qaytaradi.
"""
import glob
import json
import math
import os
import struct
import threading
import time

import numpy as np

try:
    import cv2
except ImportError:          # pragma: no cover
    cv2 = None

try:
    import serial
except ImportError:          # pragma: no cover
    serial = None

# Official LDRobot LD19 CRC-8 table (poly 0x4D)
CRC_TABLE = (
    0x00, 0x4D, 0x9A, 0xD7, 0x79, 0x34, 0xE3, 0xAE, 0xF2, 0xBF, 0x68, 0x25, 0x8B, 0xC6, 0x11, 0x5C,
    0xA9, 0xE4, 0x33, 0x7E, 0xD0, 0x9D, 0x4A, 0x07, 0x5B, 0x16, 0xC1, 0x8C, 0x22, 0x6F, 0xB8, 0xF5,
    0x1F, 0x52, 0x85, 0xC8, 0x66, 0x2B, 0xFC, 0xB1, 0xED, 0xA0, 0x77, 0x3A, 0x94, 0xD9, 0x0E, 0x43,
    0xB6, 0xFB, 0x2C, 0x61, 0xCF, 0x82, 0x55, 0x18, 0x44, 0x09, 0xDE, 0x93, 0x3D, 0x70, 0xA7, 0xEA,
    0x3E, 0x73, 0xA4, 0xE9, 0x47, 0x0A, 0xDD, 0x90, 0xCC, 0x81, 0x56, 0x1B, 0xB5, 0xF8, 0x2F, 0x62,
    0x97, 0xDA, 0x0D, 0x40, 0xEE, 0xA3, 0x74, 0x39, 0x65, 0x28, 0xFF, 0xB2, 0x1C, 0x51, 0x86, 0xCB,
    0x21, 0x6C, 0xBB, 0xF6, 0x58, 0x15, 0xC2, 0x8F, 0xD3, 0x9E, 0x49, 0x04, 0xAA, 0xE7, 0x30, 0x7D,
    0x88, 0xC5, 0x12, 0x5F, 0xF1, 0xBC, 0x6B, 0x26, 0x7A, 0x37, 0xE0, 0xAD, 0x03, 0x4E, 0x99, 0xD4,
    0x7C, 0x31, 0xE6, 0xAB, 0x05, 0x48, 0x9F, 0xD2, 0x8E, 0xC3, 0x14, 0x59, 0xF7, 0xBA, 0x6D, 0x20,
    0xD5, 0x98, 0x4F, 0x02, 0xAC, 0xE1, 0x36, 0x7B, 0x27, 0x6A, 0xBD, 0xF0, 0x5E, 0x13, 0xC4, 0x89,
    0x63, 0x2E, 0xF9, 0xB4, 0x1A, 0x57, 0x80, 0xCD, 0x91, 0xDC, 0x0B, 0x46, 0xE8, 0xA5, 0x72, 0x3F,
    0xCA, 0x87, 0x50, 0x1D, 0xB3, 0xFE, 0x29, 0x64, 0x38, 0x75, 0xA2, 0xEF, 0x41, 0x0C, 0xDB, 0x96,
    0x42, 0x0F, 0xD8, 0x95, 0x3B, 0x76, 0xA1, 0xEC, 0xB0, 0xFD, 0x2A, 0x67, 0xC9, 0x84, 0x53, 0x1E,
    0xEB, 0xA6, 0x71, 0x3C, 0x92, 0xDF, 0x08, 0x45, 0x19, 0x54, 0x83, 0xCE, 0x60, 0x2D, 0xFA, 0xB7,
    0x5D, 0x10, 0xC7, 0x8A, 0x24, 0x69, 0xBE, 0xF3, 0xAF, 0xE2, 0x35, 0x78, 0xD6, 0x9B, 0x4C, 0x01,
    0xF4, 0xB9, 0x6E, 0x23, 0x8D, 0xC0, 0x17, 0x5A, 0x06, 0x4B, 0x9C, 0xD1, 0x7F, 0x32, 0xE5, 0xA8,
)

PACKET_LEN = 47
BAUD = 230400
ROBOT_WIDTH = 0.50
ROBOT_LENGTH = 0.50
FRONT_BUMPER_OFFSET = 0.25   # LD19 markazidan old temir bampergacha masofa (m)
BACK_BUMPER_OFFSET = 0.25    # LD19 markazidan orqa bampergacha masofa (m)
HALF_CORR = ROBOT_WIDTH / 2.0 + 0.08
MIN_CONF = 15
MIN_RANGE = 0.12
SCAN_RAYS = 25
HALF_FOV = 60.0
SCAN_ANGLES = np.linspace(-HALF_FOV, HALF_FOV, SCAN_RAYS)
SCAN_STEP_DEG = float(SCAN_ANGLES[1] - SCAN_ANGLES[0])
SECTORS = 9


def crc8(data):
    c = 0
    for b in data:
        c = CRC_TABLE[(c ^ b) & 0xFF]
    return c


def build_ld19_packet(speed_dps, start_deg, end_deg, points_mm_conf, ts=0):
    """Testlar uchun haqiqiy 47-baytli LD19 paketini quradi."""
    if len(points_mm_conf) != 12:
        raise ValueError("LD19 paketida aniq 12 ta nuqta bo'lishi kerak")
    out = bytearray()
    out.extend(struct.pack("<BBHH", 0x54, 0x2C, int(speed_dps) & 0xFFFF, int(round(start_deg * 100.0)) % 36000))
    for d_mm, conf in points_mm_conf:
        out.extend(struct.pack("<HB", int(d_mm) & 0xFFFF, int(conf) & 0xFF))
    out.extend(struct.pack("<HH", int(round(end_deg * 100.0)) % 36000, int(ts) & 0xFFFF))
    out.append(crc8(out))
    return bytes(out)


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _nav_color(action):
    if action == "FORWARD":
        return (80, 235, 100)
    if action in ("LEFT", "RIGHT"):
        return (40, 200, 250)
    return (55, 65, 245)


class Ld19Lidar:
    """Thread-safe 360° LDRobot LD19 driver with angular despike, EMA, VFH nav, and radar JPEG."""

    STALE = 2.0

    def __init__(self, port="auto", config_path=None):
        self.lock = threading.Lock()
        self.config_path = config_path

        self.port = (port or "auto").strip()
        self.angle_offset = 0.0
        self.max_range = 12.0
        self._load_config()
        if port and port != "auto":
            self.port = port.strip()

        self.running = False
        self._thread = None
        self._reopen = threading.Event()

        self.opened = None
        self.error = None if serial is not None else "pyserial o'rnatilmagan"
        self.seq = -1
        self.ts = 0.0
        self.fps = 0.0
        self.spin_hz = 0.0
        self.points = 0
        self.bad_crc = 0
        self.good_pkts = 0

        # 360-degree raw & smoothed range bins (index 0..359, 0 = front, +90 = right)
        self._raw_buf = bytearray()
        self._sweep_bins = [math.inf] * 360
        self._sweep_speeds = []
        self._last_start_deg = None
        self._sweep_pkts = 0
        self._sweep_head_deg = 0.0

        self._bins = [self.max_range] * 360
        self._despiked_bins = [self.max_range] * 360
        self._bins_valid = [False] * 360
        self._ema_bins = None

        self.front = self.max_range
        self.back = self.max_range
        self.left_min = self.max_range
        self.right_min = self.max_range
        self.cliff = 4.0
        self.blind = 0.0
        self.valid_ratio = 0.0
        self.sectors = [self.max_range] * SECTORS
        self.scan = [self.max_range] * SCAN_RAYS
        self.best_angle = 0.0
        self.best_dist = self.max_range
        self.nav_action = "FORWARD"
        self.nav_hint = "LD19 LiDAR kutilmoqda"

        self._stable_action = None
        self._pending_action = None
        self._pending_cnt = 0
        self._angle_ema = 0.0

        self._last_view_t = 0.0
        self._cache_seq = -999
        self._cache_head_deg = -999.0
        self._cache_t = 0.0
        self._cache_jpg = None

    # ------------------------------------------------------------ config
    def _load_config(self):
        if not self.config_path or not os.path.exists(self.config_path):
            return
        try:
            with open(self.config_path, encoding="utf-8") as f:
                d = json.load(f)
            if d.get("port"):
                self.port = str(d["port"]).strip()
            if "angle_offset" in d:
                self.angle_offset = round(float(_clamp(float(d["angle_offset"]), -180.0, 360.0)), 1)
            if "max_range" in d:
                self.max_range = round(float(_clamp(float(d["max_range"]), 2.0, 12.0)), 2)
        except (OSError, ValueError, TypeError):
            pass

    def _save_config(self):
        if not self.config_path:
            return
        with self.lock:
            payload = {
                "port": self.port,
                "angle_offset": self.angle_offset,
                "max_range": self.max_range,
            }
        tmp = self.config_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.config_path)

    def update_config(self, port=None, angle_offset=None, max_range=None):
        reopen = False
        with self.lock:
            if port is not None:
                np_str = str(port).strip() or "auto"
                if np_str != self.port:
                    self.port = np_str
                    reopen = True
            if angle_offset is not None:
                self.angle_offset = round(float(_clamp(float(angle_offset), -180.0, 360.0)), 1)
                self._ema_bins = None
            if max_range is not None:
                self.max_range = round(float(_clamp(float(max_range), 2.0, 12.0)), 2)
                self._ema_bins = None
            self._cache_seq = -999
        self._save_config()
        if reopen:
            self._reopen.set()

    # ------------------------------------------------------------ port discovery & thread
    def _candidate_ports(self):
        with self.lock:
            pref = self.port
        if pref and pref != "auto":
            return [pref]
        cands = []
        for p in ("/dev/serial0", "/dev/ttyAMA0", "/dev/ttyS0"):
            if os.path.exists(p):
                cands.append(p)
        for pat in ("/dev/serial/by-id/*CP2102*", "/dev/serial/by-id/*LD19*", "/dev/serial/by-id/*Silicon_Labs*"):
            for p in sorted(glob.glob(pat)):
                if p not in cands:
                    cands.append(p)
        return cands

    def start(self):
        if serial is None:
            return
        self.running = True
        self._thread = threading.Thread(target=self._run, name="ld19-lidar", daemon=True)
        self._thread.start()

    def stop(self):
        self.running = False
        self._reopen.set()
        if self._thread:
            self._thread.join(2.0)

    def _run(self):
        while self.running:
            self._reopen.clear()
            cands = self._candidate_ports()
            if not cands:
                with self.lock:
                    self.opened = None
                    self.error = "/dev/serial0 yo'q - UART yoqib reboot qiling"
                time.sleep(1.5)
                continue

            ser = None
            opened_path = None
            last_err = None
            for path in cands:
                try:
                    ser = serial.Serial(path, BAUD, timeout=0.15, exclusive=True)
                    opened_path = path
                    break
                except Exception as e:
                    last_err = e

            if ser is None:
                with self.lock:
                    self.opened = None
                    self.error = f"LD19 ochilmadi: {last_err}"
                time.sleep(1.5)
                continue

            with self.lock:
                self.opened = opened_path
                self.error = None
                self._raw_buf.clear()

            try:
                ser.reset_input_buffer()
                last_data_t = time.time()
                sweep_cnt = 0
                t_fps = time.time()
                prev_seq = self.seq
                while self.running and not self._reopen.is_set():
                    chunk = ser.read(ser.in_waiting or 256)
                    if chunk:
                        last_data_t = time.time()
                        self.feed_bytes(chunk, now=last_data_t)
                        if self.seq != prev_seq:
                            sweep_cnt += 1
                            prev_seq = self.seq
                    elif time.time() - last_data_t > 2.5:
                        with self.lock:
                            self.error = f"LD19 ma'lumot kelmayapti ({opened_path} @ {BAUD})"
                        break
                    now = time.time()
                    if now - t_fps >= 1.0:
                        with self.lock:
                            self.fps = sweep_cnt / max(1e-6, now - t_fps)
                        sweep_cnt = 0
                        t_fps = now
            except Exception as e:
                with self.lock:
                    self.error = f"LD19 o'qish xatosi: {e}"
            finally:
                try:
                    ser.close()
                except Exception:
                    pass
                with self.lock:
                    self.opened = None
            if self.running and not self._reopen.is_set():
                time.sleep(0.8)

    # ------------------------------------------------------------ packet parsing & sweep fusion
    def feed_bytes(self, data, now=None):
        """Serial bayt oqimini tahlil qiladi va 360° aylanish yakunlanganda yangilaydi."""
        if not data:
            return
        ts = time.time() if now is None else float(now)
        self._raw_buf.extend(data)
        buf = self._raw_buf
        i = 0
        n = len(buf)
        max_r = self.max_range
        offset = self.angle_offset

        while i + PACKET_LEN <= n:
            if buf[i] == 0x54 and buf[i + 1] == 0x2C:
                pkt = bytes(buf[i:i + PACKET_LEN])
                if crc8(pkt[:-1]) == pkt[-1]:
                    self.good_pkts += 1
                    spd, start_a = struct.unpack_from("<HH", pkt, 2)
                    end_a, _ = struct.unpack_from("<HH", pkt, 42)
                    sa = start_a / 100.0
                    ea = end_a / 100.0
                    diff = (ea - sa) % 360.0
                    if 0.1 <= diff <= 30.0:
                        # Detect wrap-around (0 deg crossing) -> finalize sweep
                        if self._last_start_deg is not None and (self._last_start_deg - sa) > 180.0 and self._sweep_pkts >= 6:
                            self._finalize_sweep(ts)
                        self._last_start_deg = sa
                        self._sweep_head_deg = (ea + offset) % 360.0
                        self._sweep_speeds.append(spd)
                        self._sweep_pkts += 1
                        step = diff / 11.0
                        for k in range(12):
                            d_mm, conf = struct.unpack_from("<HB", pkt, 6 + k * 3)
                            if d_mm > 0 and conf >= MIN_CONF:
                                dm = d_mm * 0.001
                                if MIN_RANGE <= dm <= max_r:
                                    ang = (sa + step * k + offset) % 360.0
                                    bidx = int(round(ang)) % 360
                                    if dm < self._sweep_bins[bidx]:
                                        self._sweep_bins[bidx] = dm
                    i += PACKET_LEN
                    continue
                else:
                    self.bad_crc += 1
            i += 1

        # Keep trailing unprocessed bytes (prevent unbounded growth)
        if i > 0:
            del buf[:i]
        if len(buf) > 4096:
            del buf[:-PACKET_LEN]

    def finalize_sweep(self, now=None):
        """To'plangan joriy aylanishni majburan yakunlash (testlar uchun ham qulay)."""
        self._finalize_sweep(time.time() if now is None else float(now))

    def _finalize_sweep(self, ts):
        raw_bins = self._sweep_bins
        speeds = self._sweep_speeds
        self._sweep_bins = [math.inf] * 360
        self._sweep_speeds = []
        self._sweep_pkts = 0

        max_r = self.max_range
        valid_raw = [math.isfinite(d) for d in raw_bins]
        valid_count = sum(valid_raw)
        if valid_count < 12:
            return

        # Convert missing rays to max_r for despiking
        vals = [d if math.isfinite(d) else max_r for d in raw_bins]

        # Single-sweep 3-beam angular despike ONLY (zero cross-sweep EMA cache)
        despiked = list(vals)
        for idx in range(360):
            l_v = vals[(idx - 1) % 360]
            r_v = vals[(idx + 1) % 360]
            nb_min = min(l_v, r_v)
            if vals[idx] < nb_min - 0.45:
                despiked[idx] = nb_min

        smoothed = despiked
        self._ema_bins = None

        # Compute corridor distances (require >= 2 bins for front/back safety)
        front_vals = []
        back_vals = []
        left_vals = []
        right_vals = []
        for deg in range(360):
            d = smoothed[deg]
            if not valid_raw[deg] and d >= max_r - 0.05:
                continue
            rad = math.radians(deg)
            x = d * math.sin(rad)
            fwd = d * math.cos(rad)
            if abs(x) <= HALF_CORR:
                if fwd >= MIN_RANGE:
                    front_vals.append(fwd)
                elif fwd <= -MIN_RANGE:
                    back_vals.append(-fwd)
            if 45 <= deg <= 130:
                right_vals.append(d)
            elif 230 <= deg <= 315:
                left_vals.append(d)

        front_vals.sort()
        back_vals.sort()
        left_vals.sort()
        right_vals.sort()
        raw_front = front_vals[1] if len(front_vals) >= 2 else max_r
        raw_back = back_vals[1] if len(back_vals) >= 2 else max_r
        front_m = max(0.0, raw_front - FRONT_BUMPER_OFFSET) if raw_front < max_r else max_r
        back_m = max(0.0, raw_back - BACK_BUMPER_OFFSET) if raw_back < max_r else max_r
        left_m = left_vals[1] if len(left_vals) >= 2 else (left_vals[0] if left_vals else max_r)
        right_m = right_vals[1] if len(right_vals) >= 2 else (right_vals[0] if right_vals else max_r)

        # Forward 25 rays (-60..+60 deg) and 9 sectors
        scan_25 = []
        for ang_deg in SCAN_ANGLES:
            center = int(round(float(ang_deg))) % 360
            window = [smoothed[(center + off) % 360] for off in (-2, -1, 0, 1, 2)]
            window.sort()
            scan_25.append(round(min(max_r, window[1]), 2))

        sectors_9 = []
        sec_span = (2.0 * HALF_FOV) / SECTORS
        for s in range(SECTORS):
            a0 = -HALF_FOV + s * sec_span
            a1 = a0 + sec_span
            s_vals = []
            for deg_off in range(int(math.floor(a0)), int(math.ceil(a1)) + 1):
                s_vals.append(smoothed[deg_off % 360])
            s_vals.sort()
            sectors_9.append(round(min(max_r, s_vals[1] if len(s_vals) >= 2 else (s_vals[0] if s_vals else max_r)), 2))

        cand_act, cand_ang, cand_dist, cand_hint = self._compute_vhf(scan_25, sectors_9, front_m)

        with self.lock:
            self._bins = smoothed
            self._despiked_bins = list(despiked)
            self._bins_valid = valid_raw
            self.points = valid_count
            self.spin_hz = round((sum(speeds) / len(speeds) / 360.0), 2) if speeds else self.spin_hz
            self.front = round(min(max_r, front_m), 2)
            self.back = round(min(max_r, back_m), 2)
            self.left_min = round(min(max_r, left_m), 2)
            self.right_min = round(min(max_r, right_m), 2)
            self.valid_ratio = round(valid_count / 360.0, 3)
            self.sectors = sectors_9
            self.scan = scan_25
            self._apply_nav_hysteresis(cand_act, cand_ang, cand_dist, cand_hint)
            self.seq += 1
            self.ts = ts
            self.error = None

    def _compute_vhf(self, scan, sectors, front_m):
        blocked_front = front_m < 0.20
        if front_m >= 1.80:
            d = min(self.max_range, front_m)
            return "FORWARD", 0.0, d, f"To'g'riga ochiq ({d:.1f} m)"

        need_w = ROBOT_WIDTH + 0.12
        best = None
        for thresh in (1.20, 0.80):
            i = 0
            while i < SCAN_RAYS:
                if scan[i] < thresh:
                    i += 1
                    continue
                j = i
                while j < SCAN_RAYS and scan[j] >= thresh:
                    j += 1
                seg = scan[i:j]
                gap_min = min(seg)
                span_rad = math.radians((j - i) * SCAN_STEP_DEG)
                width_m = 2.0 * gap_min * math.sin(span_rad / 2.0)
                if width_m >= need_w:
                    for k in range(i, j):
                        ang = float(SCAN_ANGLES[k])
                        edge_margin = min(k - i, j - 1 - k)
                        if (j - i) >= 3 and edge_margin == 0:
                            continue
                        dist = float(scan[k])
                        score = dist - 0.015 * abs(ang) + 0.03 * min(edge_margin, 3)
                        if best is None or score > best[0]:
                            best = (score, ang, dist)
                i = j
            if best is not None:
                break

        if best is None:
            return "TURN_AROUND", 0.0, front_m, "Oldi yopiq — joyida buriling"

        _, ang, dist = best
        if blocked_front and abs(ang) <= 10.0:
            left_avg = sum(sectors[:4]) / 4.0
            right_avg = sum(sectors[5:]) / 4.0
            if max(left_avg, right_avg) < 0.90:
                return "TURN_AROUND", 0.0, front_m, "Oldi yopiq — joyida buriling"
            ang = -28.0 if left_avg >= right_avg else 28.0

        if abs(ang) <= 10.0 and not blocked_front:
            return "FORWARD", ang, dist, f"To'g'riga ochiq ({front_m:.1f} m)"
        if ang < 0:
            return "LEFT", ang, dist, f"Chapdan o'ting ({ang:+.0f}°, {dist:.1f} m)"
        return "RIGHT", ang, dist, f"O'ngdan o'ting ({ang:+.0f}°, {dist:.1f} m)"

    def _apply_nav_hysteresis(self, cand_act, cand_ang, cand_dist, cand_hint):
        if self._stable_action is None or cand_act == "TURN_AROUND":
            self._stable_action = cand_act
            self._pending_action = None
            self._pending_cnt = 0
            self._angle_ema = float(cand_ang)
        elif cand_act == self._stable_action:
            self._pending_action = None
            self._pending_cnt = 0
            self._angle_ema = 0.35 * float(cand_ang) + 0.65 * self._angle_ema
        else:
            if cand_act == self._pending_action:
                self._pending_cnt += 1
            else:
                self._pending_action = cand_act
                self._pending_cnt = 1
            if self._pending_cnt >= 3:
                self._stable_action = cand_act
                self._pending_action = None
                self._pending_cnt = 0
                self._angle_ema = float(cand_ang)

        self.nav_action = self._stable_action
        self.best_dist = round(min(self.max_range, float(cand_dist)), 2)
        if self.nav_action == "TURN_AROUND":
            self.best_angle = 0.0
            self.nav_hint = "Oldi yopiq — joyida buriling"
        elif self.nav_action == "FORWARD":
            self.best_angle = round(self._angle_ema if abs(self._angle_ema) <= 10.0 else 0.0, 1)
            self.nav_hint = f"To'g'riga ochiq ({self.front:.1f} m)"
        else:
            self.best_angle = round(self._angle_ema, 1)
            side = "Chapdan" if self.nav_action == "LEFT" else "O'ngdan"
            self.nav_hint = f"{side} o'ting ({self.best_angle:+.0f}°, {self.best_dist:.1f} m)"

    # ------------------------------------------------------------ status & view
    @property
    def ok(self):
        return self.seq >= 0 and (time.time() - self.ts) < self.STALE

    @property
    def viewed(self):
        return (time.time() - self._last_view_t) < 3.0

    def scan_polar(self):
        """Barcha yaroqli 360° nurlar: (angles_rad ndarray, dists_m ndarray, seq)."""
        with self.lock:
            if self.seq < 0:
                return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32), self.seq
            max_r = self.max_range
            angs = []
            dists = []
            for deg in range(360):
                d = self._despiked_bins[deg]
                if self._bins_valid[deg] and MIN_RANGE <= d <= max_r:
                    angs.append(math.radians(deg))
                    dists.append(d)
            return np.asarray(angs, dtype=np.float32), np.asarray(dists, dtype=np.float32), self.seq

    def status(self):
        ok = self.ok
        with self.lock:
            return {
                "ok": ok,
                "source": "ld19",
                "port": self.port,
                "opened": self.opened,
                "error": None if ok else (self.error or "LD19 ma'lumot kutilmoqda"),
                "spin_hz": self.spin_hz if ok else 0.0,
                "fps": round(self.fps, 1) if ok else 0.0,
                "points": self.points if ok else 0,
                "bad_crc": self.bad_crc,
                "good_pkts": self.good_pkts,
                "head_deg": round(self._sweep_head_deg, 1),
                "seq": self.seq,
                "front": self.front,
                "back": self.back,
                "left_min": self.left_min,
                "right_min": self.right_min,
                "cliff": self.cliff,
                "blind": self.blind,
                "valid_ratio": self.valid_ratio,
                "sectors": list(self.sectors),
                "scan": list(self.scan),
                "best_angle": self.best_angle,
                "best_dist": self.best_dist,
                "nav_action": self.nav_action,
                "nav_hint": self.nav_hint if ok else (self.error or "LD19 LiDAR kutilmoqda"),
                "angle_offset": self.angle_offset,
                "max_range": self.max_range,
                "calibrated": True,
                "width": 360,
                "height": 0.25,
                "pitch": 0.0,
                "roll": 0.0,
            }

    def view(self, name="map", markers=None, qr_codes=None):
        """DepthCamera bilan mos interfeys (har doim 360° radar xarita qaytaradi)."""
        return self.jpeg()

    def jpeg(self, size=540):
        """On-demand 360° top-down radar xarita (jonli aylanuvchi lazer nuri bilan)."""
        now = time.time()
        self._last_view_t = now
        if cv2 is None:
            return None, self.seq
        with self.lock:
            ok = self.seq >= 0 and (now - self.ts) < self.STALE
            seq = self.seq
            head_deg = self._sweep_head_deg if ok else ((now * 55.0) % 360.0)
            cache_key = seq if ok else -1
            ang_diff = abs(((head_deg - self._cache_head_deg + 180.0) % 360.0) - 180.0)
            if (
                self._cache_jpg is not None
                and self._cache_seq == cache_key
                and ((ok and ang_diff < 5.0) or (not ok and (now - self._cache_t) < 0.16))
            ):
                return self._cache_jpg, seq
            bins = list(self._bins)
            valid = list(self._bins_valid)
            max_r = self.max_range
            front = self.front
            hz = self.spin_hz
            pts_n = self.points
            act = self.nav_action
            ang = self.best_angle
            bdist = self.best_dist
            err = self.error or "LD19 ma'lumot kutilmoqda"

        img = np.full((size, size, 3), 12, dtype=np.uint8)
        cx, cy = size // 2, size // 2
        radius = size // 2 - 40
        scale = radius / max(1.0, max_r)

        # Range rings
        step_m = 1 if max_r <= 6.5 else 2
        for m in range(step_m, int(max_r) + 1, step_m):
            rr = int(m * scale)
            cv2.circle(img, (cx, cy), rr, (38, 52, 68), 1, cv2.LINE_AA)
            cv2.putText(img, f"{m}m", (cx + 5, cy - rr + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (130, 150, 175), 1, cv2.LINE_AA)

        # Outer 360 compass ring + 15 deg ticks + 45 deg diagonals
        cv2.circle(img, (cx, cy), radius, (62, 92, 118), 1, cv2.LINE_AA)
        for deg in range(0, 360, 15):
            rad = math.radians(deg)
            sn, cs = math.sin(rad), math.cos(rad)
            is_card = (deg % 90 == 0)
            is_diag = (deg % 45 == 0)
            if is_diag:
                col_ax = (44, 58, 76) if is_card else (28, 38, 50)
                cv2.line(img, (cx, cy), (int(cx + radius * sn), int(cy - radius * cs)), col_ax, 1, cv2.LINE_AA)
            t_in = radius - (10 if is_card else (7 if is_diag else 4))
            cv2.line(
                img,
                (int(cx + t_in * sn), int(cy - t_in * cs)),
                (int(cx + radius * sn), int(cy - radius * cs)),
                (110, 150, 185) if is_diag else (60, 82, 102),
                1,
                cv2.LINE_AA,
            )

        # 360 degree labels around compass perimeter
        deg_labels = (
            (0, "0 OLD"),
            (45, "45"),
            (90, "90"),
            (135, "135"),
            (180, "180 ORQA"),
            (225, "225"),
            (270, "270"),
            (315, "315"),
        )
        for deg, txt in deg_labels:
            rad = math.radians(deg)
            lr = radius + 16
            lx = int(cx + lr * math.sin(rad))
            ly = int(cy - lr * math.cos(rad))
            (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.36, 1)
            tx = max(3, min(size - tw - 3, lx - tw // 2))
            ty = max(th + 2, min(size - 4, ly + th // 2))
            col_lbl = (165, 220, 255) if deg == 0 else (130, 155, 180)
            cv2.putText(img, txt, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.36, col_lbl, 1, cv2.LINE_AA)

        # Rotating 360 radar sweep wedge (32 deg trail behind head_deg)
        sweep_pts = [(cx, cy)]
        for off in range(32, -1, -2):
            rad = math.radians((head_deg - off) % 360.0)
            sweep_pts.append((int(cx + radius * math.sin(rad)), int(cy - radius * math.cos(rad))))
        ov_sw = img.copy()
        cv2.fillPoly(ov_sw, [np.asarray(sweep_pts, dtype=np.int32)], (55, 195, 90) if ok else (45, 130, 165))
        cv2.addWeighted(ov_sw, 0.16 if ok else 0.12, img, 0.84 if ok else 0.88, 0, img)
        hr = math.radians(head_deg)
        cv2.line(
            img,
            (cx, cy),
            (int(cx + radius * math.sin(hr)), int(cy - radius * math.cos(hr))),
            (95, 255, 135) if ok else (65, 200, 240),
            2,
            cv2.LINE_AA,
        )

        if ok:
            # 360 free-space polygon
            poly_pts = []
            dot_pts = []
            for deg in range(360):
                d = min(max_r, bins[deg])
                rad = math.radians(deg)
                px = int(cx + d * math.sin(rad) * scale)
                py = int(cy - d * math.cos(rad) * scale)
                poly_pts.append((px, py))
                if valid[deg]:
                    col = (55, 65, 245) if d < 1.0 else ((40, 200, 250) if d < 2.5 else (235, 215, 75))
                    dot_pts.append((px, py, col))
            poly = np.asarray(poly_pts, dtype=np.int32)
            ov = img.copy()
            cv2.fillPoly(ov, [poly], (36, 72, 42))
            cv2.addWeighted(ov, 0.44, img, 0.56, 0, img)
            cv2.polylines(img, [poly], True, (90, 205, 125), 1, cv2.LINE_AA)

            for px, py, col in dot_pts:
                cv2.circle(img, (px, py), 2, col, -1, cv2.LINE_AA)

            # Steering arrow
            s_col = _nav_color(act)
            if act != "TURN_AROUND" and bdist > 0.25:
                rad = math.radians(ang)
                ad = min(bdist, max_r * 0.65)
                tx = int(cx + ad * math.sin(rad) * scale)
                ty = int(cy - ad * math.cos(rad) * scale)
                cv2.arrowedLine(img, (cx, cy), (tx, ty), (0, 0, 0), 6, cv2.LINE_AA, tipLength=0.18)
                cv2.arrowedLine(img, (cx, cy), (tx, ty), s_col, 3, cv2.LINE_AA, tipLength=0.18)

            hud = f"LD19 360 | {hz:.1f}Hz | {int(head_deg):3d}deg | {pts_n}pt | Old:{front:.2f}m | {act}"
            cv2.rectangle(img, (8, 22), (size - 8, 44), (10, 16, 24), -1)
            cv2.rectangle(img, (8, 22), (size - 8, 44), s_col, 1)
            cv2.putText(img, hud, (14, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.40, s_col, 1, cv2.LINE_AA)

            # Robot body marker at center
            hw = max(8, int(ROBOT_WIDTH / 2.0 * scale))
            hl = max(10, int(0.30 * scale))
            cv2.rectangle(img, (cx - hw, cy - hl), (cx + hw, cy + hl), (225, 200, 75), -1)
            cv2.rectangle(img, (cx - hw, cy - hl), (cx + hw, cy + hl), (255, 245, 190), 1)
            cv2.arrowedLine(img, (cx, cy), (cx, cy - hl - 6), (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.45)
        else:
            # Clean waiting banner centered on top (never overlaps compass labels or robot box)
            err_ascii = str(err).replace("—", "-").replace("–", "-").encode("ascii", "ignore").decode("ascii").strip()
            bw = 360
            cv2.rectangle(img, (cx - bw // 2, cy - 36), (cx + bw // 2, cy + 36), (18, 22, 28), -1)
            cv2.rectangle(img, (cx - bw // 2, cy - 36), (cx + bw // 2, cy + 36), (40, 185, 245), 1)
            t1 = "LD19 360 LIDAR KUTILMOQDA"
            (w1, _), _ = cv2.getTextSize(t1, cv2.FONT_HERSHEY_SIMPLEX, 0.50, 2)
            cv2.putText(img, t1, (cx - w1 // 2, cy - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (40, 200, 250), 2, cv2.LINE_AA)
            t2 = err_ascii[:48]
            (w2, _), _ = cv2.getTextSize(t2, cv2.FONT_HERSHEY_SIMPLEX, 0.39, 1)
            cv2.putText(img, t2, (cx - w2 // 2, cy + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (210, 220, 235), 1, cv2.LINE_AA)

        okj, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 78])
        data = enc.tobytes() if okj else None
        with self.lock:
            self._cache_seq = cache_key if ok else -1
            self._cache_head_deg = head_deg
            self._cache_t = now
            self._cache_jpg = data if ok else None
        return data, seq
