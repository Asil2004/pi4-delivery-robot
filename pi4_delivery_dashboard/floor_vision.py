# -*- coding: utf-8 -*-
"""Faqat HP60C uchun 5-zonali pol/devor/to'siq aniqlash moduli (3D + CIE Lab + plintus).

4K kamera bu modulda ishlatilmaydi — faqat kuzatish uchun.
Pol va devorni aniq ajratish uchun 3 ta mustaqil tekshiruv birlashtirilgan:
  1) HP60C 3D chuqurlik yorliqlari (OBSTACLE / CLIFF / HIGH)
  2) HP60C pitch burchagidan geometrik pol gorizonti (avto-gorizont)
  3) CIE Lab pol rangi konverti + gorizontal plintus/chegara (seam) detektori
"""
import json
import math
import os
import threading
import time

import numpy as np

try:
    import cv2
except ImportError:          # pragma: no cover
    cv2 = None

IMG_W = 320
IMG_H = 240
NUM_SECTORS = 5
RAYS_PER_SECTOR = 8
SECTOR_LABELS = ("L2", "L1", "C", "R1", "R2")

CAL_X0, CAL_X1 = 56, 264
Y_BOT = 232


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _align_labels(depth_labels, out_w, out_h, color_fx=590.0, depth_fx=443.6):
    """HP60C chuqurlik yorliqlarini rangli kadr FOV siga markazdan moslashtiradi."""
    if depth_labels is None or depth_labels.size == 0 or cv2 is None:
        return None
    scale = max(0.5, min(2.0, float(color_fx) / max(1.0, float(depth_fx))))
    lab_full = cv2.resize(depth_labels.astype(np.uint8), (out_w, out_h), interpolation=cv2.INTER_NEAREST)
    if abs(scale - 1.0) <= 0.03:
        return lab_full
    nw, nh = max(8, int(round(out_w * scale))), max(8, int(round(out_h * scale)))
    scaled = cv2.resize(lab_full, (nw, nh), interpolation=cv2.INTER_NEAREST)
    aligned = np.zeros((out_h, out_w), np.uint8)
    if nw >= out_w and nh >= out_h:
        x0, y0 = (nw - out_w) // 2, (nh - out_h) // 2
        aligned = scaled[y0:y0 + out_h, x0:x0 + out_w]
    else:
        sx0 = max(0, (nw - out_w) // 2)
        sy0 = max(0, (nh - out_h) // 2)
        dx0 = max(0, (out_w - nw) // 2)
        dy0 = max(0, (out_h - nh) // 2)
        cw = min(out_w - dx0, nw - sx0)
        ch = min(out_h - dy0, nh - sy0)
        aligned[dy0:dy0 + ch, dx0:dx0 + cw] = scaled[sy0:sy0 + ch, sx0:sx0 + cw]
    return aligned


def _geometric_horizon_y(color_fx=590.0, pitch_deg=0.0):
    """HP60C calibrated pitch burchagidan polning tekis gorizont chizig'i (px, 0..240)."""
    v_frac = 0.5 + (float(color_fx) / 480.0) * math.tan(math.radians(float(pitch_deg)))
    return int(_clamp(round(v_frac * IMG_H), 80, 192))


class FloorVision:
    """Thread-safe HP60C-only 5-sector floor/wall/obstacle detector."""

    STALE = 1.5
    AUTO_CAL_FRAMES = 12

    def __init__(self, depth_cam=None, cam4k=None, config_path=None, fps=10.0, active_fn=None):
        # cam4k qasddan ishlatilmaydi (4K faqat atrofni kuzatish uchun)
        self.depth_cam = depth_cam
        self.config_path = config_path
        self.period = 1.0 / max(1.0, float(fps))
        self.active_fn = active_fn

        self.lock = threading.Lock()
        self.running = False
        self._thread = None

        # Persistent config
        self.enabled = True
        self.fuse_nav = True
        self.guard_manual = False
        self.source = "hp60c"
        self.auto_horizon = True
        self.color_thresh = 105     # 40..220
        self.edge_thresh = 65       # 20..150
        self.block_pct = 45         # 20..70
        self.kp = 1.65              # 0.5..3.0
        self.horizon_pct = 45       # 35..80
        self._load_config()

        # CIE Lab floor envelope calibration
        self._lab_lo = np.array([60.0, 118.0, 118.0], dtype=np.float32)
        self._lab_hi = np.array([200.0, 138.0, 138.0], dtype=np.float32)
        self.calibrated = False
        self._req_calibrate = False
        self._frame_count = 0

        # Precomputed ray x-coordinates (40 rays across 5 sectors)
        xs = []
        sec_w = IMG_W // NUM_SECTORS
        for s in range(NUM_SECTORS):
            x0 = s * sec_w
            for ri in range(RAYS_PER_SECTOR):
                xs.append(x0 + 4 + ri * 8)
        self._ray_xs = np.asarray(xs, dtype=np.int32)

        # Runtime state
        self.active_source = None
        self.geom_horizon_pct = None
        self.free = [100] * NUM_SECTORS
        self._free_ema = None
        self.action = "KUTILMOQDA"
        self.blocked = False
        self.all_blocked = False
        self.steer_wz = 0.0
        self.vision_ms = 0.0
        self.fps = 0.0
        self.seq = -1
        self.ts = 0.0
        self.error = None if cv2 is not None else "OpenCV o'rnatilmagan"

        self._prev_err = 0.0
        self._latch_dir = 0
        self._latch_until = 0.0

        self._last_bgr = None
        self._last_hit_y = None
        self._last_y_top = int(IMG_H * self.horizon_pct / 100)
        self._last_cal_y0 = 176
        self._cache_seq = -1
        self._cache_jpg = None

        self._last_hp_seq = -1
        self._last_view_t = 0.0

    # ------------------------------------------------------------ config
    def _load_config(self):
        if not self.config_path or not os.path.exists(self.config_path):
            return
        try:
            with open(self.config_path, encoding="utf-8") as f:
                d = json.load(f)
            if "enabled" in d:
                self.enabled = bool(d["enabled"])
            if "fuse_nav" in d:
                self.fuse_nav = bool(d["fuse_nav"])
            if "guard_manual" in d:
                self.guard_manual = bool(d["guard_manual"])
            if "auto_horizon" in d:
                self.auto_horizon = bool(d["auto_horizon"])
            if "color_thresh" in d:
                self.color_thresh = int(_clamp(int(d["color_thresh"]), 40, 220))
            if "edge_thresh" in d:
                self.edge_thresh = int(_clamp(int(d["edge_thresh"]), 20, 150))
            if "block_pct" in d:
                self.block_pct = int(_clamp(int(d["block_pct"]), 20, 70))
            if "kp" in d:
                self.kp = round(float(_clamp(float(d["kp"]), 0.5, 3.0)), 2)
            if "horizon_pct" in d:
                self.horizon_pct = int(_clamp(int(d["horizon_pct"]), 35, 80))
        except (OSError, ValueError, TypeError):
            pass

    def _save_config(self):
        if not self.config_path:
            return
        with self.lock:
            payload = {
                "enabled": self.enabled,
                "fuse_nav": self.fuse_nav,
                "guard_manual": self.guard_manual,
                "source": "hp60c",
                "auto_horizon": self.auto_horizon,
                "color_thresh": self.color_thresh,
                "edge_thresh": self.edge_thresh,
                "block_pct": self.block_pct,
                "kp": self.kp,
                "horizon_pct": self.horizon_pct,
            }
        tmp = self.config_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.config_path)

    def update_config(self, **kwargs):
        with self.lock:
            if "enabled" in kwargs and kwargs["enabled"] is not None:
                self.enabled = bool(kwargs["enabled"])
                if not self.enabled:
                    self.blocked = False
                    self.all_blocked = False
                    self.steer_wz = 0.0
                    self.action = "O'CHIQ"
            if "fuse_nav" in kwargs and kwargs["fuse_nav"] is not None:
                self.fuse_nav = bool(kwargs["fuse_nav"])
            if "guard_manual" in kwargs and kwargs["guard_manual"] is not None:
                self.guard_manual = bool(kwargs["guard_manual"])
            if "auto_horizon" in kwargs and kwargs["auto_horizon"] is not None:
                self.auto_horizon = bool(kwargs["auto_horizon"])
            if "color_thresh" in kwargs and kwargs["color_thresh"] is not None:
                self.color_thresh = int(_clamp(int(kwargs["color_thresh"]), 40, 220))
            if "edge_thresh" in kwargs and kwargs["edge_thresh"] is not None:
                self.edge_thresh = int(_clamp(int(kwargs["edge_thresh"]), 20, 150))
            if "block_pct" in kwargs and kwargs["block_pct"] is not None:
                self.block_pct = int(_clamp(int(kwargs["block_pct"]), 20, 70))
            if "kp" in kwargs and kwargs["kp"] is not None:
                self.kp = round(float(_clamp(float(kwargs["kp"]), 0.5, 3.0)), 2)
            if "horizon_pct" in kwargs and kwargs["horizon_pct"] is not None:
                self.horizon_pct = int(_clamp(int(kwargs["horizon_pct"]), 35, 80))
            self._cache_seq = -1
        self._save_config()

    def request_calibrate(self):
        with self.lock:
            self._req_calibrate = True
            self._cache_seq = -1

    # ------------------------------------------------------------ core vision
    def _ensure_size(self, bgr):
        if bgr.shape[1] != IMG_W or bgr.shape[0] != IMG_H:
            return cv2.resize(bgr, (IMG_W, IMG_H), interpolation=cv2.INTER_AREA)
        return bgr

    @staticmethod
    def _calc_cal_y0(y_top):
        return int(_clamp(max(int(y_top) + 10, int(y_top + (Y_BOT - y_top) * 0.35)), 120, Y_BOT - 24))

    def calibrate_bgr(self, bgr, y_top=None):
        """Pol zonasining CIE Lab 3..97% rang konvertini o'rganadi."""
        if bgr is None or bgr.size == 0 or cv2 is None:
            return False
        small = self._ensure_size(bgr)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB)
        if y_top is None:
            with self.lock:
                y_top = int(IMG_H * self.horizon_pct / 100)
        cal_y0 = self._calc_cal_y0(y_top)
        roi = lab[cal_y0:Y_BOT:2, CAL_X0:CAL_X1:2].reshape(-1, 3)
        if roi.size < 30:
            return False
        lo = np.percentile(roi, 3, axis=0).astype(np.float32)
        hi = np.percentile(roi, 97, axis=0).astype(np.float32)
        with self.lock:
            self._lab_lo = lo
            self._lab_hi = hi
            self._last_cal_y0 = cal_y0
            self.calibrated = True
            self._req_calibrate = False
            self._free_ema = None
            self._cache_seq = -1
        return True

    def process_bgr(
        self,
        bgr,
        now=None,
        depth_labels=None,
        color_fx=590.0,
        depth_fx=443.6,
        pitch=None,
        depth_calibrated=False,
    ):
        """3-tekshiruvli (HP60C 3D + CIE Lab + plintus) 2-px vektorlashgan raycast."""
        if bgr is None or bgr.size == 0 or cv2 is None:
            return None
        t0 = time.perf_counter()
        ts = time.time() if now is None else float(now)
        small = self._ensure_size(bgr)

        with self.lock:
            self._frame_count += 1
            auto_h = self.auto_horizon
            h_pct = self.horizon_pct
            c_thresh = self.color_thresh
            e_thresh = self.edge_thresh
            blk = self.block_pct
            kp = self.kp
            do_cal = self._req_calibrate or (not self.calibrated and self._frame_count >= self.AUTO_CAL_FRAMES)

        manual_y_top = int(_clamp(int(IMG_H * h_pct / 100), 60, Y_BOT - 28))
        geom_y_top = None
        if depth_calibrated and pitch is not None:
            geom_y_top = _geometric_horizon_y(color_fx=color_fx, pitch_deg=pitch)
        if auto_h and geom_y_top is not None:
            y_top = int(_clamp(max(manual_y_top, geom_y_top), 60, Y_BOT - 28))
        else:
            y_top = manual_y_top

        cal_y0 = self._calc_cal_y0(y_top)
        if do_cal:
            self.calibrate_bgr(small, y_top=y_top)

        with self.lock:
            calibrated = self.calibrated
            lab_lo = self._lab_lo
            lab_hi = self._lab_hi

        span_y = max(1, Y_BOT - y_top)
        ys = np.arange(Y_BOT, y_top - 1, -2, dtype=np.int32)
        n_rays = NUM_SECTORS * RAYS_PER_SECTOR
        hit_y = np.full(n_rays, y_top, dtype=np.int32)

        if calibrated and ys.size >= 4:
            smooth = cv2.GaussianBlur(small, (3, 3), 0)
            lab_img = cv2.cvtColor(smooth, cv2.COLOR_BGR2LAB)
            samples = lab_img[ys[:, None], self._ray_xs[None, :]].astype(np.float32)  # (N_y, 40, 3)

            # Check 1: HP60C 3D obstacle / cliff / high-wall labels (2-sample streak = 4 px)
            hit_idx = np.full(n_rays, ys.size, dtype=np.int32)
            is_3d_floor = None
            if depth_labels is not None:
                aligned = _align_labels(depth_labels, IMG_W, IMG_H, color_fx=color_fx, depth_fx=depth_fx)
                if aligned is not None:
                    d_samp = aligned[ys[:, None], self._ray_xs[None, :]]
                    is_3d_floor = (d_samp == 1)
                    depth_bad = (d_samp == 2) | (d_samp == 3) | (d_samp == 4)
                    d_streak = depth_bad[:-1] & depth_bad[1:]
                    d_has = np.any(d_streak, axis=0)
                    d_first = np.argmax(d_streak, axis=0)
                    hit_idx = np.where(d_has, np.minimum(hit_idx, d_first), hit_idx)

            # Check 2: CIE Lab floor color envelope (4-sample streak = 8 px, skips 3D-confirmed flat floor)
            tol_l = np.float32(c_thresh * 0.36)
            tol_ab = np.float32(c_thresh * 0.14)
            s_l, s_a, s_b = samples[..., 0], samples[..., 1], samples[..., 2]
            d_l = np.maximum(np.maximum(lab_lo[0] - s_l, s_l - lab_hi[0]), 0.0)
            d_a = np.maximum(np.maximum(lab_lo[1] - s_a, s_a - lab_hi[1]), 0.0)
            d_b = np.maximum(np.maximum(lab_lo[2] - s_b, s_b - lab_hi[2]), 0.0)
            color_bad = (d_l > tol_l) | (np.hypot(d_a, d_b) > tol_ab)
            if is_3d_floor is not None:
                color_bad = color_bad & (~is_3d_floor)
            if ys.size >= 5:
                c_streak = color_bad[:-3] & color_bad[1:-2] & color_bad[2:-1] & color_bad[3:]
            else:
                c_streak = color_bad[:-2] & color_bad[1:-1] & color_bad[2:]
            c_has = np.any(c_streak, axis=0)
            c_first = np.argmax(c_streak, axis=0)
            hit_idx = np.where(c_has, np.minimum(hit_idx, c_first), hit_idx)

            # Check 3: Horizontal baseboard / wall-floor seam detector (skips 3D-confirmed flat floor)
            if e_thresh < 145:
                grad2 = np.zeros_like(s_l)
                grad4 = np.zeros_like(s_l)
                grad2[1:] = np.abs(s_l[1:] - s_l[:-1])
                grad4[2:] = np.abs(s_l[2:] - s_l[:-2])
                seam_bad = (
                    (grad2 > (e_thresh * 0.52))
                    | (grad4 > (e_thresh * 0.70))
                    | ((s_l < (lab_lo[0] - 24.0)) & (grad4 > (e_thresh * 0.34)))
                )
                seam_bad[:2, :] = False
                if is_3d_floor is not None:
                    seam_bad = seam_bad & (~is_3d_floor)
                e_streak = seam_bad[:-1] & seam_bad[1:]
                e_has = np.any(e_streak, axis=0)
                e_first = np.argmax(e_streak, axis=0)
                hit_idx = np.where(e_has, np.minimum(hit_idx, e_first), hit_idx)

            found = hit_idx < ys.size
            hit_y[found] = ys[hit_idx[found]]

            # 1-nurlik yakka pol dog'i (V-spike) ni qo'shni nurlar bo'yicha tozalash
            hy = hit_y.copy()
            for i in range(1, n_rays - 1):
                nb = max(int(hit_y[i - 1]), int(hit_y[i + 1]))
                if int(hit_y[i]) > nb + 6:
                    hy[i] = nb
            if n_rays >= 2:
                if int(hit_y[0]) > int(hit_y[1]) + 8:
                    hy[0] = hit_y[1]
                if int(hit_y[-1]) > int(hit_y[-2]) + 8:
                    hy[-1] = hit_y[-2]
            hit_y = hy

        pct_per_ray = np.clip(((Y_BOT - hit_y) * 100.0) / float(span_y), 0.0, 100.0)
        raw_free = pct_per_ray.reshape(NUM_SECTORS, RAYS_PER_SECTOR).mean(axis=1)

        with self.lock:
            if self._free_ema is None:
                ema = raw_free.astype(np.float64)
            else:
                ema = 0.55 * raw_free + 0.45 * self._free_ema
            self._free_ema = ema
            free_pct = [int(_clamp(int(round(v)), 0, 100)) for v in ema]

            left_score = (free_pct[0] * 0.6 + free_pct[1] * 0.4) / 100.0
            right_score = (free_pct[4] * 0.6 + free_pct[3] * 0.4) / 100.0
            err = left_score - right_score
            d_err = err - self._prev_err
            self._prev_err = err

            all_blk = (free_pct[1] < blk and free_pct[2] < blk and free_pct[3] < blk)
            center_blk = (free_pct[2] < blk)

            if not calibrated:
                target_wz = 0.0
                act = "KALIBROVKA..."
            elif all_blk:
                if ts >= self._latch_until or self._latch_dir == 0:
                    self._latch_dir = 1 if left_score >= right_score else -1
                    self._latch_until = ts + 0.55
                target_wz = self._latch_dir * 1.45
                act = "BLOK: CHAP" if self._latch_dir > 0 else "BLOK: O'NG"
            elif center_blk:
                d = 1 if left_score >= right_score else -1
                target_wz = d * 1.25
                act = "AYLAN: CHAP" if d > 0 else "AYLAN: O'NG"
            else:
                self._latch_dir = 0
                target_wz = float(_clamp(kp * err + 0.25 * d_err, -1.55, 1.55))
                if target_wz > 0.25:
                    act = "CHAPGA"
                elif target_wz < -0.25:
                    act = "O'NGGA"
                else:
                    act = "OLDINGA"

            self.free = free_pct
            self.action = act
            self.blocked = bool(calibrated and center_blk)
            self.all_blocked = bool(calibrated and all_blk)
            self.steer_wz = round(target_wz, 2)
            self.geom_horizon_pct = round(geom_y_top * 100.0 / IMG_H, 1) if geom_y_top is not None else None
            ms = (time.perf_counter() - t0) * 1000.0
            self.vision_ms = ms if self.vision_ms <= 0.05 else (self.vision_ms * 0.7 + ms * 0.3)
            self._last_bgr = small.copy()
            self._last_hit_y = hit_y.copy()
            self._last_y_top = y_top
            self._last_cal_y0 = cal_y0
            self.seq += 1
            self.ts = ts
            self.error = None
            return list(free_pct)

    # ------------------------------------------------------------ camera loop (HP60C only)
    @property
    def ok(self):
        with self.lock:
            return self.enabled and self.seq >= 0 and (time.time() - self.ts) < self.STALE

    @property
    def viewed(self):
        return (time.time() - self._last_view_t) < 3.0

    def touch(self):
        self._last_view_t = time.time()

    def start(self):
        if cv2 is None:
            return
        self.running = True
        self._thread = threading.Thread(target=self._loop, name="floor-vision", daemon=True)
        self._thread.start()

    def stop(self):
        self.running = False
        if self._thread:
            self._thread.join(2.0)

    def _loop(self):
        n, t_fps = 0, time.time()
        while self.running:
            t0 = time.time()
            with self.lock:
                enabled = self.enabled
            if not enabled or (self.active_fn is not None and not self.active_fn()):
                time.sleep(0.10)
                continue
            try:
                if self.depth_cam is not None and self.depth_cam.ok:
                    if self.depth_cam.seq != self._last_hp_seq:
                        bgr, labels, color_fx, depth_fx, pitch, d_cal, seq = self.depth_cam.rgb_and_depth()
                        if bgr is not None:
                            self._last_hp_seq = seq
                            with self.lock:
                                self.active_source = "hp60c"
                            self.process_bgr(
                                bgr,
                                now=t0,
                                depth_labels=labels,
                                color_fx=color_fx,
                                depth_fx=depth_fx,
                                pitch=pitch,
                                depth_calibrated=d_cal,
                            )
                            n += 1
                else:
                    with self.lock:
                        self.active_source = None
                        self.error = "HP60C kutilmoqda"
            except Exception as e:
                with self.lock:
                    self.error = str(e)
            now = time.time()
            if now - t_fps >= 1.0:
                with self.lock:
                    self.fps = n / max(1e-6, now - t_fps)
                n, t_fps = 0, now
            dt = time.time() - t0
            time.sleep(max(0.01, self.period - dt))

    # ------------------------------------------------------------ rendering
    def jpeg(self):
        """Render annotated 640x480 JPEG on demand (cached by seq)."""
        self._last_view_t = time.time()
        if cv2 is None:
            return None, -1
        with self.lock:
            if self._last_bgr is None or self._last_hit_y is None:
                return None, self.seq
            if self._cache_seq == self.seq and self._cache_jpg is not None:
                return self._cache_jpg, self.seq
            seq = self.seq
            small = self._last_bgr.copy()
            hit_y = self._last_hit_y.copy()
            y_top = int(self._last_y_top)
            cal_y0 = int(self._last_cal_y0)
            free_pct = list(self.free)
            blk = self.block_pct
            act = self.action
            wz = self.steer_wz
            vms = self.vision_ms
            calibrated = self.calibrated
            auto_h = self.auto_horizon

        out = cv2.resize(small, (640, 480), interpolation=cv2.INTER_LINEAR)
        sx, sy = 2.0, 2.0

        # Translucent green drivable polygon strictly under detected hits / floor horizon
        pts = [(0, int(Y_BOT * sy))]
        for x, hy in zip(self._ray_xs, hit_y):
            pts.append((int(x * sx), int(hy * sy)))
        pts.append((639, int(Y_BOT * sy)))
        poly = np.asarray(pts, dtype=np.int32)
        ov = out.copy()
        cv2.fillPoly(ov, [poly], (60, 190, 75) if calibrated else (180, 160, 50))
        cv2.addWeighted(ov, 0.28, out, 0.72, 0, out)
        cv2.polylines(out, [poly[1:-1]], False, (80, 240, 120), 2, cv2.LINE_AA)

        # 40 colored ray-hit dots
        for x, hy in zip(self._ray_xs, hit_y):
            if hy <= y_top + 6:
                col = (80, 235, 95)
            elif hy <= (y_top + Y_BOT) // 2 + 6:
                col = (40, 200, 250)
            else:
                col = (55, 65, 245)
            cv2.circle(out, (int(x * sx), int(hy * sy)), 4, (0, 0, 0), -1, cv2.LINE_AA)
            cv2.circle(out, (int(x * sx), int(hy * sy)), 3, col, -1, cv2.LINE_AA)

        # Cyan horizon line & dynamic floor calibration ROI box
        hy_px = int(y_top * sy)
        cv2.line(out, (0, hy_px), (639, hy_px), (255, 220, 40), 2, cv2.LINE_AA)
        cv2.rectangle(
            out,
            (int(CAL_X0 * sx), int(cal_y0 * sy)),
            (int(CAL_X1 * sx), int(Y_BOT * sy)),
            (255, 215, 60),
            1,
            cv2.LINE_AA,
        )

        # Sector dividers & 5 bottom sector bars
        sec_px = 640 // NUM_SECTORS
        for s in range(NUM_SECTORS):
            x0 = s * sec_px
            if s > 0:
                for yy in range(hy_px, 476, 16):
                    cv2.line(out, (x0, yy), (x0, min(476, yy + 7)), (225, 235, 245), 1)
            pct = free_pct[s]
            col = (80, 225, 95) if pct >= 62 else ((40, 195, 250) if pct >= blk else (60, 65, 245))
            bar_h = max(4, int(pct * 38 / 100))
            cv2.rectangle(out, (x0 + 8, 472 - 38), (x0 + sec_px - 8, 472), (16, 22, 30), -1)
            cv2.rectangle(out, (x0 + 8, 472 - bar_h), (x0 + sec_px - 8, 472), col, -1)
            cv2.rectangle(out, (x0 + 8, 472 - 38), (x0 + sec_px - 8, 472), (90, 110, 130), 1)
            lbl = "%s:%d%%" % (SECTOR_LABELS[s], pct)
            cv2.putText(out, lbl, (x0 + 16, 464), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(out, lbl, (x0 + 16, 464), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 1, cv2.LINE_AA)

        # Top steering indicator dot
        steer_x = int(_clamp(320 - wz * 180.0, 24, 616))
        s_col = (60, 65, 245) if "BLOK" in act else ((40, 200, 250) if ("CHAP" in act or "O'NG" in act) else (80, 235, 95))
        cv2.line(out, (320, 44), (steer_x, 44), s_col, 3, cv2.LINE_AA)
        cv2.circle(out, (steer_x, 44), 9, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.circle(out, (steer_x, 44), 7, s_col, -1, cv2.LINE_AA)

        # Top-left HUD badge
        h_tag = "AVTO-H" if auto_h else "QO'L-H"
        hud = "HP60C RGB+3D (%s) | %s | %.1f ms" % (h_tag, act, vms)
        (tw, _), _ = cv2.getTextSize(hud, cv2.FONT_HERSHEY_SIMPLEX, 0.50, 2)
        cv2.rectangle(out, (10, 8), (min(630, 28 + tw), 36), (12, 18, 26), -1)
        cv2.rectangle(out, (10, 8), (min(630, 28 + tw), 36), s_col, 1)
        cv2.putText(out, hud, (18, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.50, s_col, 2, cv2.LINE_AA)

        okj, enc = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 72])
        data = enc.tobytes() if okj else None
        with self.lock:
            self._cache_seq = seq
            self._cache_jpg = data
        return data, seq

    def status(self):
        now = time.time()
        with self.lock:
            live = self.enabled and self.seq >= 0 and (now - self.ts) < self.STALE
            return {
                "ok": live,
                "enabled": self.enabled,
                "fuse_nav": self.fuse_nav,
                "guard_manual": self.guard_manual,
                "source": "hp60c",
                "active_source": self.active_source,
                "auto_horizon": self.auto_horizon,
                "geom_horizon_pct": self.geom_horizon_pct,
                "calibrated": self.calibrated,
                "color_thresh": self.color_thresh,
                "edge_thresh": self.edge_thresh,
                "block_pct": self.block_pct,
                "kp": self.kp,
                "horizon_pct": self.horizon_pct,
                "free": list(self.free),
                "action": self.action,
                "blocked": self.blocked,
                "all_blocked": self.all_blocked,
                "steer_wz": self.steer_wz,
                "vision_ms": round(self.vision_ms, 1),
                "fps": round(self.fps, 1) if live else 0.0,
                "error": None if live else self.error,
            }
