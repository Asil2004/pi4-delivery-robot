# -*- coding: utf-8 -*-
"""2D (LD19 LiDAR) + 3D (HP60C RGB-D) Occupancy Grid SLAM, Waypoints & A* Navigator.

Robot o'lchami: 50 × 50 sm (radius = 0.354 m, A* xavfsiz shishirish = 0.38 m).
Koordinatalar:
  +x = Sharq (o'ng), +y = Shimol (old), theta = 0 (+y ga qaraydi), +theta soat miliga.
"""
from collections import deque
import heapq
import json
import math
import os
import re
import threading
import time

import numpy as np

try:
    import cv2
except ImportError:          # pragma: no cover
    cv2 = None

GRID_SIZE = 2000
RES = 0.05                 # 5 sm / katak -> 100 × 100 m xarita (-50..+50 m)
ORIGIN = GRID_SIZE // 2    # (1000, 1000) -> (0.0, 0.0) m
ROBOT_W = 0.50
ROBOT_L = 0.50
INFLATE_M = 0.38           # 50×50 sm robot diagonali yarim (0.354 m) + zaxira
HP60C_FWD_OFFSET = 0.25    # old bamperda turgan HP60C ofseti (m)

L_FREE = -0.35
L_OCC = 0.85
L_MIN = -4.0
L_MAX = 6.0
OBS_3D_HIT = 0.70
OBS_3D_MAX = 5.0
DYN_TTL_S = 25.0
DEFAULT_BYPASS_WAIT_S = 7.0

MIN_PWM = 135
MAX_PWM = 220
MAX_STEP = 32


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _world_to_cell(wx, wy):
    c = int(round(ORIGIN + wx / RES))
    r = int(round(ORIGIN - wy / RES))
    return c, r


def _cell_to_world(c, r):
    return (c - ORIGIN) * RES, (ORIGIN - r) * RES


def _fit_grid_array(arr, dtype=np.float32):
    """Legacy (masalan 400×400 / 1200×1200) yoki kattaroq 2D/3D gridni markaz bo'yicha (GRID_SIZE, GRID_SIZE[, C]) ga moslashtiradi."""
    a = np.asarray(arr, dtype=dtype)
    if a.ndim == 2:
        if a.shape == (GRID_SIZE, GRID_SIZE):
            return a
        out = np.zeros((GRID_SIZE, GRID_SIZE), dtype=dtype)
    elif a.ndim == 3:
        if a.shape[0] == GRID_SIZE and a.shape[1] == GRID_SIZE:
            return a
        out = np.zeros((GRID_SIZE, GRID_SIZE, a.shape[2]), dtype=dtype)
    else:
        return a
    sh, sw = a.shape[:2]
    ch = min(sh, GRID_SIZE)
    cw = min(sw, GRID_SIZE)
    sr0 = (sh - ch) // 2
    sc0 = (sw - cw) // 2
    dr0 = (GRID_SIZE - ch) // 2
    dc0 = (GRID_SIZE - cw) // 2
    out[dr0:dr0 + ch, dc0:dc0 + cw] = a[sr0:sr0 + ch, sc0:sc0 + cw]
    return out


class SlamMapper:
    """Thread-safe 2D LD19 + 3D HP60C Occupancy Grid SLAM + A* Waypoint Navigator."""

    def __init__(self, lidar=None, depth_cam=None, esp=None, map_path=None, wp_path=None, maps_dir=None, hz=9.5, graph_floor=None):
        self.lidar = lidar
        self.depth_cam = depth_cam
        self.esp = esp
        self.graph_floor = graph_floor
        self._gf_step_t = 0.0
        self._gf_built_seq = -999
        self.map_path = map_path
        self.wp_path = wp_path
        self.maps_dir = maps_dir or (
            os.path.join(os.path.dirname(os.path.abspath(self.map_path)), "saved_maps")
            if self.map_path else None
        )
        self.active_map_id = None
        self.active_map_name = ""
        self._maps_index = []
        self.period = 1.0 / max(1.0, float(hz))

        self.lock = threading.Lock()
        self.running = False
        self._thread = None

        # Occupancy layers & realistic HP60C RGB texture layers
        self.log_odds_2d = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
        self.obs_3d = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
        self.height_3d = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
        self.color_bgr = np.zeros((GRID_SIZE, GRID_SIZE, 3), dtype=np.uint8)
        self.has_color = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.uint8)
        self._dyn_until = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float64)
        self._score_field = None
        self._sf_coarse = None
        self._sf_wide = None
        self._sf_net = None
        self._sf_c_net = None
        self._sf_w_net = None
        self._free_deep = None
        self._sf_3d = None
        self._wall_hard = None
        self._peak_f = 0.20
        self._peak_c = 0.20
        self._peak_w = 0.20
        self._sf_dirty_bbox = None
        self._sf3_dirty_bbox = None
        self._score_dirty = True
        self._counts_seq = -999
        self._cells_2d = 0
        self._cells_3d = 0
        self._cells_free = 0
        self._cells_rgb = 0

        # Pose (x, y in meters, th in radians; 0 = +y, +th clockwise)
        self.px = 0.0
        self.py = 0.0
        self.th = 0.0
        self.has_map = False
        self.map_locked = False
        self.localized = False
        self.enrich_3d = False
        self.realistic_rgb = True
        self._need_global_reloc = False
        self._low_q_streak = 0
        self._last_check_t = 0.0
        self._last_rx = np.empty(0, dtype=np.float32)
        self._last_ry = np.empty(0, dtype=np.float32)
        self._last_reloc_ms = 0.0
        self.mode = "idle"          # "idle" | "mapping" | "localize"
        self.trail = deque(maxlen=600)
        self.scan_count = 0
        self.last_match_ms = 0.0
        self.last_match_q = 1.0
        self.last_conflict = 0.0
        self._vx = 0.0
        self._vy = 0.0
        self._omega = 0.0
        self._last_pose_t = None
        self._kf_pose = None
        self._still_scans = 0
        self._still_since = time.time()
        self.last_lidar_seq = -1
        self.last_hp_seq = -1

        # Waypoints & A* route
        self.waypoints = []         # list of {id, name, x, y, yaw}
        self._next_wp_num = 1
        self.active_path = []       # list of (x, y)
        self.route_ids = []
        self.route_index = 0
        self.nav_state = "IDLE"     # IDLE | DRIVING | ARRIVED_WAIT | COMPLETED | BLOCKED
        self.nav_hint = "Tayyor"
        self.dwell_sec = 8.0
        self._wait_until = None
        self._last_l = 0
        self._last_r = 0
        self._replan_t = 0.0
        self._seg_idx = 0
        self._pivoting = False
        self._pivot_t = 0.0
        self.bypass_wait_s = DEFAULT_BYPASS_WAIT_S
        self._block_since = None
        self._block_announced = False
        self._bypass_active = False
        self._backup_until = 0.0
        self._replan_after_backup = False
        self._last_rem_s = -1

        # Rendering cache & interactive click mapping bounds
        self._view_bounds = (-6.0, 6.0, -6.0, 6.0)
        self._map_seq = 0
        self._cache_seq = -1
        self._cache_jpg = None
        self._cache_3d_seq = -1
        self._cache_3d_jpg = None
        self._last_view_t = 0.0
        self._undo_stack = deque(maxlen=10)

        # Auto-load persisted map if present
        if self.map_path and os.path.exists(self.map_path):
            try:
                self.load()
            except Exception:
                pass
        elif self.wp_path and os.path.exists(self.wp_path):
            try:
                self._load_waypoints()
            except Exception:
                pass
        try:
            self._init_map_library()
        except Exception:
            pass

    # ------------------------------------------------------------ threading
    def start(self):
        if cv2 is None:
            return
        self.running = True
        self._thread = threading.Thread(target=self._loop, name="slam-mapper", daemon=True)
        self._thread.start()

    def stop(self):
        self.running = False
        if self._thread:
            self._thread.join(2.0)

    def _loop(self):
        while self.running:
            t0 = time.time()
            try:
                with self.lock:
                    mode = self.mode
                if mode in ("mapping", "localize") and self.lidar is not None and self.lidar.ok:
                    angs, dists, lseq = self.lidar.scan_polar()
                    if lseq != self.last_lidar_seq and angs.size >= 12:
                        self.last_lidar_seq = lseq
                        esp_moving = True
                        esp_rotating = False
                        if self.esp is not None:
                            es = self.esp.snapshot()
                            left = es.get("left", 0)
                            right = es.get("right", 0)
                            mode_e = es.get("mode")
                            esp_moving = (abs(left) > 0 or abs(right) > 0 or mode_e != "STOP")
                            esp_rotating = (abs(left - right) > 50)
                        if esp_moving:
                            self._still_since = t0
                        hp_pts = None
                        hp_col_pts = None
                        with self.lock:
                            want_hp = ((mode == "mapping") or self.enrich_3d)
                        if want_hp and (not esp_rotating) and (not esp_moving) and (t0 - self._still_since) >= 0.45:
                            if self.depth_cam is not None and self.depth_cam.ok:
                                if hasattr(self.depth_cam, "colored_points_3d"):
                                    cpts, hseq = self.depth_cam.colored_points_3d(max_pts=600)
                                    if hseq != self.last_hp_seq and cpts.size > 0:
                                        self.last_hp_seq = hseq
                                        hp_col_pts = cpts
                                else:
                                    pts, hseq = self.depth_cam.obstacle_points_3d(max_pts=300)
                                    if hseq != self.last_hp_seq and pts.size > 0:
                                        self.last_hp_seq = hseq
                                        hp_pts = pts
                        with self.lock:
                            need_reloc = (mode in ("localize", "mapping") and self.has_map and self._need_global_reloc)
                        if need_reloc and angs.size >= 16:
                            self.relocalize(angs, dists, hp_pts_3d=hp_pts)
                        else:
                            self.update_scan(angs, dists, hp_pts_3d=hp_pts, hp_color_pts=hp_col_pts, esp_moving=esp_moving, esp_rotating=esp_rotating, now=t0)
                if self.graph_floor is not None and (t0 - self._gf_step_t) >= 1.0:
                    self._gf_step_t = t0
                    with self.lock:
                        has_m = self.has_map
                        mseq = self._map_seq
                        gf_bseq = self._gf_built_seq
                        ego_xy = (self.px, self.py)
                        ego_v = (self._vx, self._vy)
                        dyn_ref = self._dyn_until
                    if has_m:
                        if gf_bseq < 0 or (mseq - gf_bseq) >= 40:
                            self.rebuild_graph_floor()
                        self.graph_floor.step(ego_xy, ego_v, dyn_until=dyn_ref, now=t0)
            except Exception:
                pass
            dt = time.time() - t0
            time.sleep(max(0.02, self.period - dt))

    # ------------------------------------------------------------ modes & persistence
    def start_mapping(self):
        with self.lock:
            self.map_locked = False
            self.mode = "mapping"
            self._map_seq += 1

    def stop_mapping(self):
        with self.lock:
            if self.has_map:
                self.mode = "localize"
                self.map_locked = True
            else:
                self.mode = "idle"
                self.map_locked = False
            self._map_seq += 1

    def clear(self):
        with self.lock:
            self.log_odds_2d.fill(0.0)
            self.obs_3d.fill(0.0)
            self.height_3d.fill(0.0)
            self.color_bgr.fill(0)
            self.has_color.fill(0)
            self._dyn_until.fill(0.0)
            self._score_field = None
            self._sf_coarse = None
            self._sf_wide = None
            self._sf_net = None
            self._sf_c_net = None
            self._sf_w_net = None
            self._free_deep = None
            self._sf_3d = None
            self._wall_hard = None
            self._peak_f = 0.20
            self._peak_c = 0.20
            self._peak_w = 0.20
            self._sf_dirty_bbox = None
            self._sf3_dirty_bbox = None
            self._score_dirty = True
            self._counts_seq = -999
            self.px = self.py = self.th = 0.0
            self.has_map = False
            self.map_locked = False
            self.localized = False
            self._need_global_reloc = False
            self._low_q_streak = 0
            self._last_rx = np.empty(0, dtype=np.float32)
            self._last_ry = np.empty(0, dtype=np.float32)
            self._cache_3d_seq = -1
            self._undo_stack.clear()
            self.trail.clear()
            self.scan_count = 0
            self.last_match_q = 1.0
            self.last_conflict = 0.0
            self._vx = 0.0
            self._vy = 0.0
            self._omega = 0.0
            self._last_pose_t = None
            self._kf_pose = None
            self._still_scans = 0
            self._still_since = time.time()
            self.active_path = []
            self.route_ids = []
            self.route_index = 0
            self.nav_state = "IDLE"
            self.nav_hint = "Xarita tozalandi"
            self._seg_idx = 0
            self._pivoting = False
            self._pivot_t = 0.0
            self._block_since = None
            self._block_announced = False
            self._bypass_active = False
            self._backup_until = 0.0
            self._replan_after_backup = False
            self._last_rem_s = -1
            self._map_seq += 1
            self._cache_seq = -1
            self._gf_built_seq = -999
        if self.graph_floor is not None:
            self.graph_floor.clear_graph()

    @staticmethod
    def _slugify_map_id(name):
        s = re.sub(r"[^a-z0-9]+", "_", str(name or "").strip().lower()).strip("_")
        return (s[:32] or "xarita")

    def _map_files(self, map_id):
        return (
            os.path.join(self.maps_dir, f"{map_id}.npz"),
            os.path.join(self.maps_dir, f"{map_id}.waypoints.json"),
        )

    def _index_path(self):
        return os.path.join(self.maps_dir, "index.json")

    def _write_npz(self, path, lo, o3, h3, col=None, hcol=None):
        tmp = path + ".tmp"
        with open(tmp, "wb") as f:
            if col is not None and hcol is not None:
                np.savez_compressed(f, log_odds_2d=lo, obs_3d=o3, height_3d=h3, color_bgr=col, has_color=hcol)
            else:
                np.savez_compressed(f, log_odds_2d=lo, obs_3d=o3, height_3d=h3)
        os.replace(tmp, path)

    def _write_wp_file(self, path, payload):
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)

    def _wp_payload_locked(self):
        return {
            "robot_size_m": [ROBOT_W, ROBOT_L],
            "pose": [round(self.px, 3), round(self.py, 3), round(self.th, 4)],
            "waypoints": [dict(w) for w in self.waypoints],
            "next_num": self._next_wp_num,
        }

    def _save_index(self):
        if not self.maps_dir:
            return
        os.makedirs(self.maps_dir, exist_ok=True)
        with self.lock:
            payload = {
                "active_id": self.active_map_id,
                "maps": [dict(m) for m in self._maps_index],
            }
        self._write_wp_file(self._index_path(), payload)

    def _load_index(self):
        if not self.maps_dir:
            return
        ip = self._index_path()
        if not os.path.exists(ip):
            return
        with open(ip, encoding="utf-8") as f:
            d = json.load(f)
        if not isinstance(d, dict):
            return
        maps = d.get("maps") or []
        valid = []
        for m in maps:
            if not isinstance(m, dict) or not m.get("id"):
                continue
            npz_p, _ = self._map_files(m["id"])
            if os.path.exists(npz_p):
                valid.append(dict(m))
        active_id = d.get("active_id")
        active_name = ""
        if active_id:
            hit = next((m for m in valid if m["id"] == active_id), None)
            if hit:
                active_name = str(hit.get("name") or active_id)
            else:
                active_id = None
        with self.lock:
            self._maps_index = valid
            self.active_map_id = active_id
            self.active_map_name = active_name

    def _init_map_library(self):
        if not self.maps_dir:
            return
        os.makedirs(self.maps_dir, exist_ok=True)
        self._load_index()
        with self.lock:
            need_migrate = (not self._maps_index) and self.has_map
        if need_migrate:
            mid = "asosiy_xona"
            name = "Asosiy xona"
            npz_p, wp_p = self._map_files(mid)
            with self.lock:
                lo = self.log_odds_2d.copy()
                o3 = self.obs_3d.copy()
                h3 = self.height_3d.copy()
                col = self.color_bgr.copy()
                hcol = self.has_color.copy()
                wp_payload = self._wp_payload_locked()
                occ2d = int(np.count_nonzero(lo > 0.75))
                occ3d = int(np.count_nonzero(o3 > 1.35))
                rec = {
                    "id": mid,
                    "name": name,
                    "updated_at": round(time.time(), 1),
                    "cells_2d": occ2d,
                    "cells_3d": occ3d,
                    "wp_count": len(wp_payload["waypoints"]),
                }
            self._write_npz(npz_p, lo, o3, h3, col, hcol)
            self._write_wp_file(wp_p, wp_payload)
            with self.lock:
                self._maps_index = [rec]
                self.active_map_id = mid
                self.active_map_name = name
            self._save_index()

    def _next_auto_map_name_locked(self):
        existing = {str(m.get("name", "")).strip().lower() for m in self._maps_index}
        n = len(self._maps_index) + 1
        while f"xarita {n}" in existing:
            n += 1
        return f"Xarita {n}"

    def _unique_map_id_locked(self, name):
        base = self._slugify_map_id(name)
        existing_ids = {m["id"] for m in self._maps_index}
        if base not in existing_ids:
            return base
        n = 2
        while f"{base}_{n}" in existing_ids:
            n += 1
        return f"{base}_{n}"

    def _list_maps_locked(self):
        items = [
            dict(m, active=(m["id"] == self.active_map_id))
            for m in self._maps_index
        ]
        items.sort(key=lambda x: float(x.get("updated_at") or 0.0), reverse=True)
        return items

    def list_maps(self):
        with self.lock:
            return self._list_maps_locked()

    def save_map_as(self, name=None):
        with self.lock:
            if not self.has_map:
                raise ValueError("Saqlash uchun avval xarita skanerlang")
            clean_name = str(name or "").strip()[:32]
            if not clean_name:
                clean_name = self._next_auto_map_name_locked()
            reuse_id = None
            if self.active_map_id:
                cur = next((m for m in self._maps_index if m["id"] == self.active_map_id), None)
                if cur and str(cur.get("name", "")).strip().lower() == clean_name.lower():
                    reuse_id = self.active_map_id
            mid = reuse_id or self._unique_map_id_locked(clean_name)

            self.mode = "localize"
            self.map_locked = True
            self._still_scans = 0
            self._dyn_until.fill(0.0)
            self._map_seq += 1
            self._cache_seq = -1
            lo = self.log_odds_2d.copy()
            o3 = self.obs_3d.copy()
            h3 = self.height_3d.copy()
            col = self.color_bgr.copy()
            hcol = self.has_color.copy()
            wp_payload = self._wp_payload_locked()
            rec = {
                "id": mid,
                "name": clean_name,
                "updated_at": round(time.time(), 1),
                "cells_2d": int(np.count_nonzero(lo > 0.75)),
                "cells_3d": int(np.count_nonzero(o3 > 1.35)),
                "wp_count": len(wp_payload["waypoints"]),
            }

        if self.maps_dir:
            os.makedirs(self.maps_dir, exist_ok=True)
            npz_p, wp_p = self._map_files(mid)
            self._write_npz(npz_p, lo, o3, h3, col, hcol)
            self._write_wp_file(wp_p, wp_payload)
        if self.map_path:
            self._write_npz(self.map_path, lo, o3, h3, col, hcol)
        if self.wp_path:
            self._write_wp_file(self.wp_path, wp_payload)

        with self.lock:
            self._maps_index = [m for m in self._maps_index if m["id"] != mid] + [rec]
            self.active_map_id = mid
            self.active_map_name = clean_name
        self._save_index()
        return dict(rec, active=True)

    def select_map(self, map_id):
        map_id = str(map_id or "").strip()
        if not self.maps_dir or not map_id:
            raise ValueError("Xarita ID topilmadi")
        npz_p, wp_p = self._map_files(map_id)
        if not os.path.exists(npz_p):
            raise ValueError("Xarita fayli topilmadi: " + map_id)
        with self.lock:
            rec = next((dict(m) for m in self._maps_index if m["id"] == map_id), None)
        if rec is None:
            raise ValueError("Xarita ro'yxatda topilmadi: " + map_id)

        self.stop_nav("Xarita almashtirildi")
        d = np.load(npz_p)
        lo = _fit_grid_array(d["log_odds_2d"], np.float32)
        o3 = _fit_grid_array(d["obs_3d"], np.float32) if "obs_3d" in d else np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
        h3 = _fit_grid_array(d["height_3d"], np.float32) if "height_3d" in d else np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
        col = _fit_grid_array(d["color_bgr"], np.uint8) if "color_bgr" in d else np.zeros((GRID_SIZE, GRID_SIZE, 3), dtype=np.uint8)
        hcol = _fit_grid_array(d["has_color"], np.uint8) if "has_color" in d else np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.uint8)

        wps = []
        next_num = 1
        pose = (0.0, 0.0, 0.0)
        if os.path.exists(wp_p):
            try:
                with open(wp_p, encoding="utf-8") as f:
                    wd = json.load(f)
                wps = [w for w in (wd.get("waypoints") or []) if isinstance(w, dict) and "x" in w and "y" in w]
                next_num = int(wd.get("next_num", len(wps) + 1))
                p = wd.get("pose")
                if isinstance(p, list) and len(p) == 3:
                    pose = (float(p[0]), float(p[1]), float(p[2]))
            except Exception:
                wps = []

        with self.lock:
            self.log_odds_2d = lo
            self.obs_3d = o3
            self.height_3d = h3
            self.color_bgr = col
            self.has_color = hcol
            self._dyn_until.fill(0.0)
            self._score_dirty = True
            self._counts_seq = -999
            self.has_map = bool(np.any(lo > 0.5))
            self.mode = "localize" if self.has_map else "idle"
            self.map_locked = self.has_map
            self.localized = False
            self._need_global_reloc = self.has_map
            self._low_q_streak = 0
            self._still_scans = 0
            self.last_conflict = 0.0
            self._vx = 0.0
            self._vy = 0.0
            self._omega = 0.0
            self._last_pose_t = None
            self.waypoints = wps
            self._next_wp_num = next_num
            self.px, self.py, self.th = pose
            self.trail.clear()
            self._undo_stack.clear()
            self.active_map_id = map_id
            self.active_map_name = str(rec.get("name") or map_id)
            self._map_seq += 1
            self._cache_seq = -1
            self._cache_3d_seq = -1
            self._gf_built_seq = -999
            wp_payload = self._wp_payload_locked()

        if self.map_path:
            self._write_npz(self.map_path, lo, o3, h3, col, hcol)
        if self.wp_path:
            self._write_wp_file(self.wp_path, wp_payload)
        self._save_index()
        return dict(rec, active=True)

    def new_map(self):
        self.stop_nav("Yangi xarita boshlandi")
        self.clear()
        with self.lock:
            self.waypoints = []
            self._next_wp_num = 1
            self.active_map_id = None
            self.active_map_name = ""
            self._map_seq += 1
            self._cache_seq = -1
            self._cache_3d_seq = -1
        self.start_mapping()

    def delete_map(self, map_id):
        map_id = str(map_id or "").strip()
        if not self.maps_dir or not map_id:
            raise ValueError("Xarita ID topilmadi")
        npz_p, wp_p = self._map_files(map_id)
        for p in (npz_p, wp_p):
            if os.path.exists(p):
                os.remove(p)
        with self.lock:
            self._maps_index = [m for m in self._maps_index if m["id"] != map_id]
            if self.active_map_id == map_id:
                self.active_map_id = None
                self.active_map_name = ""
            self._map_seq += 1
        self._save_index()

    def save(self):
        if self.maps_dir and self.has_map:
            if self.active_map_id:
                self.save_map_as(self.active_map_name)
                return
            self.save_map_as("")
            return
        if self.map_path:
            with self.lock:
                if self.has_map:
                    self.mode = "localize"
                    self.map_locked = True
                    self._still_scans = 0
                    self._dyn_until.fill(0.0)
                    self._map_seq += 1
                    self._cache_seq = -1
                lo = self.log_odds_2d.copy()
                o3 = self.obs_3d.copy()
                h3 = self.height_3d.copy()
                col = self.color_bgr.copy()
                hcol = self.has_color.copy()
            self._write_npz(self.map_path, lo, o3, h3, col, hcol)
        self._save_waypoints()

    def load(self):
        if self.map_path and os.path.exists(self.map_path):
            d = np.load(self.map_path)
            with self.lock:
                self.log_odds_2d = _fit_grid_array(d["log_odds_2d"], np.float32)
                self.obs_3d = _fit_grid_array(d["obs_3d"], np.float32) if "obs_3d" in d else np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
                self.height_3d = _fit_grid_array(d["height_3d"], np.float32) if "height_3d" in d else np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
                self.color_bgr = _fit_grid_array(d["color_bgr"], np.uint8) if "color_bgr" in d else np.zeros((GRID_SIZE, GRID_SIZE, 3), dtype=np.uint8)
                self.has_color = _fit_grid_array(d["has_color"], np.uint8) if "has_color" in d else np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.uint8)
                self._score_dirty = True
                self._counts_seq = -999
                self.has_map = bool(np.any(self.log_odds_2d > 0.5))
                if self.has_map:
                    self.mode = "localize"
                    self.map_locked = True
                    self.localized = False
                    self._need_global_reloc = True
                self._still_scans = 0
                self._low_q_streak = 0
                self.last_conflict = 0.0
                self._vx = 0.0
                self._vy = 0.0
                self._omega = 0.0
                self._last_pose_t = None
                self._map_seq += 1
                self._cache_seq = -1
                self._cache_3d_seq = -1
                self._gf_built_seq = -999
                self._undo_stack.clear()
        self._load_waypoints()

    def _save_waypoints(self):
        if not self.wp_path and not (self.maps_dir and self.active_map_id):
            return
        with self.lock:
            payload = self._wp_payload_locked()
            active_id = self.active_map_id
        if self.wp_path:
            self._write_wp_file(self.wp_path, payload)
        if self.maps_dir and active_id:
            os.makedirs(self.maps_dir, exist_ok=True)
            _, wp_p = self._map_files(active_id)
            self._write_wp_file(wp_p, payload)
            changed = False
            with self.lock:
                for m in self._maps_index:
                    if m["id"] == active_id:
                        m["wp_count"] = len(payload["waypoints"])
                        m["updated_at"] = round(time.time(), 1)
                        changed = True
                        break
            if changed:
                self._save_index()

    def _load_waypoints(self):
        if not self.wp_path or not os.path.exists(self.wp_path):
            return
        with open(self.wp_path, encoding="utf-8") as f:
            d = json.load(f)
        with self.lock:
            wps = d.get("waypoints") or []
            self.waypoints = [w for w in wps if isinstance(w, dict) and "x" in w and "y" in w]
            self._next_wp_num = int(d.get("next_num", len(self.waypoints) + 1))
            pose = d.get("pose")
            if isinstance(pose, list) and len(pose) == 3:
                self.px, self.py, self.th = float(pose[0]), float(pose[1]), float(pose[2])

    # ------------------------------------------------------------ map editing (erase, clean, undo)
    def _push_undo_locked(self):
        self._undo_stack.append((
            self.log_odds_2d.copy(),
            self.obs_3d.copy(),
            self.height_3d.copy(),
        ))

    def undo_edit(self):
        with self.lock:
            if not self._undo_stack:
                return False
            lo, o3, h3 = self._undo_stack.pop()
            self.log_odds_2d = lo
            self.obs_3d = o3
            self.height_3d = h3
            self._score_dirty = True
            self.has_map = bool(np.any(self.log_odds_2d > 0.5))
            self._map_seq += 1
            self._cache_seq = -1
            self._cache_3d_seq = -1
            return True

    def erase_at(self, u=None, v=None, x=None, y=None, radius_m=0.35, target="all"):
        with self.lock:
            if u is not None and v is not None:
                xmin, xmax, ymin, ymax = self._view_bounds
                uu = _clamp(float(u), 0.0, 1.0)
                vv = _clamp(float(v), 0.0, 1.0)
                wx = xmin + uu * (xmax - xmin)
                wy = ymax - vv * (ymax - ymin)
            elif x is not None and y is not None:
                wx, wy = float(x), float(y)
            else:
                raise ValueError("u/v yoki x/y kerak")

            rad = _clamp(float(radius_m), 0.10, 1.50)
            rad_px = max(1, int(round(rad / RES)))
            cc, cr = _world_to_cell(wx, wy)
            r0, r1 = max(0, cr - rad_px), min(GRID_SIZE, cr + rad_px + 1)
            c0, c1 = max(0, cc - rad_px), min(GRID_SIZE, cc + rad_px + 1)
            if r0 >= r1 or c0 >= c1:
                return {"erased_2d": 0, "erased_3d": 0, "x": round(wx, 2), "y": round(wy, 2), "radius_m": round(rad, 2)}

            yy, xx = np.ogrid[r0:r1, c0:c1]
            circ = ((yy - cr) ** 2 + (xx - cc) ** 2) <= (rad_px ** 2)

            lo_sub = self.log_odds_2d[r0:r1, c0:c1]
            o3_sub = self.obs_3d[r0:r1, c0:c1]
            h3_sub = self.height_3d[r0:r1, c0:c1]
            has_2d = (target in ("all", "2d")) and bool(np.any(circ & (lo_sub > 0.0)))
            has_3d = (target in ("all", "3d")) and bool(np.any(circ & ((o3_sub > 0.0) | (h3_sub > 0.0))))
            if has_2d or has_3d:
                self._push_undo_locked()

            erased_2d = 0
            erased_3d = 0
            if target in ("all", "2d"):
                free_near = cv2.dilate((lo_sub < -0.35).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
                m2 = circ & (lo_sub > 0.0)
                erased_2d = int(np.count_nonzero(m2))
                if erased_2d > 0:
                    lo_sub[m2 & free_near] = -1.5
                    lo_sub[m2 & (~free_near)] = 0.0
            if target in ("all", "3d"):
                m3 = circ & ((o3_sub > 0.0) | (h3_sub > 0.0))
                erased_3d = int(np.count_nonzero(m3))
                o3_sub[circ] = 0.0
                h3_sub[circ] = 0.0
            self.has_color[r0:r1, c0:c1][circ] = 0
            self.color_bgr[r0:r1, c0:c1][circ] = 0
            self._dyn_until[r0:r1, c0:c1][circ] = 0.0

            if erased_2d or erased_3d:
                self._score_dirty = True
                self._map_seq += 1
                self._cache_seq = -1
                self._cache_3d_seq = -1
        return {"erased_2d": erased_2d, "erased_3d": erased_3d, "x": round(wx, 2), "y": round(wy, 2), "radius_m": round(rad, 2)}

    def clean_noise(self, min_2d_blob=4, min_3d_blob=4):
        """Mayda yakka 2D/3D shovqin nuqtalarini avtomatik tozalaydi."""
        min2 = max(2, int(min_2d_blob))
        min3 = max(2, int(min_3d_blob))
        with self.lock:
            occ2 = (self.log_odds_2d > 0.75).astype(np.uint8)
            occ3 = (self.obs_3d > 1.35).astype(np.uint8)
            rem2_mask = np.zeros_like(occ2, dtype=bool)
            rem3_mask = np.zeros_like(occ3, dtype=bool)

            if np.any(occ2):
                n2, lab2, st2, _ = cv2.connectedComponentsWithStats(occ2, connectivity=8)
                if n2 > 1:
                    areas2 = st2[:, cv2.CC_STAT_AREA]
                    drop2 = (areas2 >= 1) & (areas2 < min2)
                    drop2[0] = False
                    rem2_mask = drop2[lab2]
            if np.any(occ3):
                n3, lab3, st3, _ = cv2.connectedComponentsWithStats(occ3, connectivity=8)
                if n3 > 1:
                    areas3 = st3[:, cv2.CC_STAT_AREA]
                    drop3 = (areas3 >= 1) & (areas3 < min3)
                    drop3[0] = False
                    rem3_mask = drop3[lab3]

            rem2 = int(np.count_nonzero(rem2_mask))
            rem3 = int(np.count_nonzero(rem3_mask))
            if rem2 > 0 or rem3 > 0:
                self._push_undo_locked()
                if rem2 > 0:
                    free_near = cv2.dilate((self.log_odds_2d < -0.35).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
                    self.log_odds_2d[rem2_mask & free_near] = -1.5
                    self.log_odds_2d[rem2_mask & (~free_near)] = 0.0
                if rem3 > 0:
                    self.obs_3d[rem3_mask] = 0.0
                    self.height_3d[rem3_mask] = 0.0
                self._score_dirty = True
                self._map_seq += 1
                self._cache_seq = -1
                self._cache_3d_seq = -1
        return {"removed_2d": rem2, "removed_3d": rem3}

    # ------------------------------------------------------------ scan matcher & fusion
    def set_enrich_3d(self, enabled):
        with self.lock:
            self.enrich_3d = bool(enabled)
            self._map_seq += 1

    def set_realistic_rgb(self, enabled):
        with self.lock:
            self.realistic_rgb = bool(enabled)
            self._cache_seq = -1
            self._cache_3d_seq = -1
            self._map_seq += 1

    def _ensure_score_field(self):
        if not self._score_dirty and self._score_field is not None:
            return
        if self._score_field is None:
            self._score_field = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._sf_coarse = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._sf_wide = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._sf_net = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._sf_c_net = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._sf_w_net = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._free_deep = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._wall_hard = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            self._sf_dirty_bbox = None
        if self._sf_dirty_bbox is not None:
            pr0, pr1, pc0, pc1 = self._sf_dirty_bbox
            self._score_field[pr0:pr1, pc0:pc1] = 0.0
            self._sf_coarse[pr0:pr1, pc0:pc1] = 0.0
            self._sf_wide[pr0:pr1, pc0:pc1] = 0.0
            self._sf_net[pr0:pr1, pc0:pc1] = 0.0
            self._sf_c_net[pr0:pr1, pc0:pc1] = 0.0
            self._sf_w_net[pr0:pr1, pc0:pc1] = 0.0
            self._free_deep[pr0:pr1, pc0:pc1] = 0.0
            self._wall_hard[pr0:pr1, pc0:pc1] = 0.0
            self._sf_dirty_bbox = None

        occ = ((self.log_odds_2d > 0.60) | (self.obs_3d > 1.35))
        rs, cs = np.nonzero(occ)
        self._peak_f = 0.20
        self._peak_c = 0.20
        self._peak_w = 0.20
        if rs.size > 0:
            pad = 36
            r0 = max(0, int(rs.min()) - pad)
            r1 = min(GRID_SIZE, int(rs.max()) + pad + 1)
            c0 = max(0, int(cs.min()) - pad)
            c1 = min(GRID_SIZE, int(cs.max()) + pad + 1)
            occ_roi = occ[r0:r1, c0:c1].astype(np.float32)
            sf_roi = cv2.GaussianBlur(occ_roi, (7, 7), 1.5)
            sfc_roi = cv2.GaussianBlur(occ_roi, (15, 15), 3.8)
            sfw_roi = cv2.GaussianBlur(occ_roi, (25, 25), 6.5)
            free_raw = (self.log_odds_2d[r0:r1, c0:c1] < -0.50).astype(np.uint8)
            free_closed = cv2.morphologyEx(free_raw, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
            fd_roi = cv2.erode(free_closed, np.ones((5, 5), np.uint8)).astype(np.float32)
            self._peak_f = max(0.20, float(sf_roi.max()))
            self._peak_c = max(0.20, float(sfc_roi.max()))
            self._peak_w = max(0.20, float(sfw_roi.max()))
            self._score_field[r0:r1, c0:c1] = sf_roi
            self._sf_coarse[r0:r1, c0:c1] = sfc_roi
            self._sf_wide[r0:r1, c0:c1] = sfw_roi
            self._free_deep[r0:r1, c0:c1] = fd_roi
            self._sf_net[r0:r1, c0:c1] = sf_roi - (0.55 * self._peak_f) * fd_roi
            self._sf_c_net[r0:r1, c0:c1] = sfc_roi - (0.50 * self._peak_c) * fd_roi
            self._sf_w_net[r0:r1, c0:c1] = sfw_roi - (0.65 * self._peak_w) * fd_roi
            self._wall_hard[r0:r1, c0:c1] = (self.log_odds_2d[r0:r1, c0:c1] > 0.75).astype(np.float32)
            self._sf_dirty_bbox = (r0, r1, c0, c1)

        o3_bin = (self.obs_3d > 1.0)
        r3, c3 = np.nonzero(o3_bin)
        if r3.size > 0:
            if self._sf_3d is None:
                self._sf_3d = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.float32)
            elif self._sf3_dirty_bbox is not None:
                pr0, pr1, pc0, pc1 = self._sf3_dirty_bbox
                self._sf_3d[pr0:pr1, pc0:pc1] = 0.0
            pad3 = 16
            r0 = max(0, int(r3.min()) - pad3)
            r1 = min(GRID_SIZE, int(r3.max()) + pad3 + 1)
            c0 = max(0, int(c3.min()) - pad3)
            c1 = min(GRID_SIZE, int(c3.max()) + pad3 + 1)
            self._sf_3d[r0:r1, c0:c1] = cv2.GaussianBlur(o3_bin[r0:r1, c0:c1].astype(np.float32), (9, 9), 2.0)
            self._sf3_dirty_bbox = (r0, r1, c0, c1)
        else:
            self._sf_3d = None
            self._sf3_dirty_bbox = None
        self._score_dirty = False

    def _eval_pose_metrics(self, rx, ry, px, py, th):
        self._ensure_score_field()
        sf = self._score_field
        fd = self._free_deep
        wh = self._wall_hard
        k = len(rx)
        if k < 12:
            return 0.0, 0.0, 0.0
        if k > 96:
            idx = np.linspace(0, k - 1, 96, dtype=np.int32)
            rx, ry = rx[idx], ry[idx]
        peak = self._peak_f
        ct, st = math.cos(th), math.sin(th)
        wx = px + rx * ct + ry * st
        wy = py - rx * st + ry * ct
        col = np.clip(np.rint(ORIGIN + wx / RES).astype(np.int32), 0, GRID_SIZE - 1)
        row = np.clip(np.rint(ORIGIN - wy / RES).astype(np.int32), 0, GRID_SIZE - 1)
        hit_sc = float(sf[row, col].sum())
        q = hit_sc / max(1e-6, len(rx) * peak)
        free_hits = float(fd[row, col].sum())
        conflict = free_hits / max(1.0, float(len(rx)))
        wall_cross = 0.0
        d = np.hypot(rx, ry)
        mid_m = d >= 0.70
        if np.any(mid_m):
            mx = 0.5 * rx[mid_m]
            my = 0.5 * ry[mid_m]
            mc = np.clip(np.rint(ORIGIN + (px + mx * ct + my * st) / RES).astype(np.int32), 0, GRID_SIZE - 1)
            mr = np.clip(np.rint(ORIGIN - (py - mx * st + my * ct) / RES).astype(np.int32), 0, GRID_SIZE - 1)
            wall_cross = float(wh[mr, mc].sum())
        net_sc = hit_sc - 0.55 * peak * free_hits - 0.90 * peak * wall_cross
        return q, conflict, net_sc

    def _eval_pose_q(self, rx, ry, px, py, th):
        q, _, _ = self._eval_pose_metrics(rx, ry, px, py, th)
        return q

    def relocalize(self, angles_rad=None, dists_m=None, hp_pts_3d=None):
        """360° Global Localization (LD19 2D + HP60C 3D balandlik ajratish)."""
        t0 = time.perf_counter()
        if angles_rad is None or dists_m is None:
            if self.lidar is None or not self.lidar.ok:
                return {"ok": False, "error": "LD19 LiDAR kutilmoqda", "pose": self.status()["pose"], "match_q": self.last_match_q, "ms": 0.0}
            angles_rad, dists_m, _ = self.lidar.scan_polar()
        if hp_pts_3d is None and self.depth_cam is not None and self.depth_cam.ok:
            pts, _ = self.depth_cam.obstacle_points_3d(max_pts=200)
            if pts.size > 0:
                hp_pts_3d = pts

        angs = np.asarray(angles_rad, dtype=np.float32)
        dists = np.asarray(dists_m, dtype=np.float32)
        ok = np.isfinite(dists) & (dists >= 0.15) & (dists <= 11.5)
        angs, dists = angs[ok], dists[ok]
        if angs.size < 16:
            return {"ok": False, "error": "Yetarli LD19 nuqta yo'q", "pose": self.status()["pose"], "match_q": self.last_match_q, "ms": 0.0}

        rx_all = dists * np.sin(angs)
        ry_all = dists * np.cos(angs)

        with self.lock:
            if not self.has_map:
                return {"ok": False, "error": "Saqlangan xarita yo'q", "pose": self.status()["pose"], "match_q": 0.0, "ms": 0.0}
            self._ensure_score_field()
            lo = self.log_odds_2d.copy()
            sf_coarse = self._sf_coarse.copy()
            sf_sharp = self._score_field.copy()
            wall_hard = self._wall_hard.copy()
            peak_c = self._peak_c
            peak_f = self._peak_f
            sf_3d = self._sf_3d.copy() if self._sf_3d is not None else None
            h3_map = self.height_3d.copy()

        # Build candidate robot positions inside explored free space (8-cell = 0.40 m stride)
        free_m = (lo < -0.35).astype(np.uint8)
        if int(np.count_nonzero(free_m)) < 20:
            occ_ys, occ_xs = np.nonzero(lo > 0.60)
            free_m = np.zeros_like(lo, dtype=np.uint8)
            if occ_ys.size > 0:
                free_m[occ_ys.min():occ_ys.max() + 1, occ_xs.min():occ_xs.max() + 1] = 1
        else:
            # Close 1-px gaps between sparse LD19 ray lines so far room corners remain valid candidates
            free_m = cv2.morphologyEx(free_m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        k_er = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        free_e = cv2.erode(free_m, k_er)
        if int(np.count_nonzero(free_e)) < 12:
            free_e = free_m
        sub = free_e[::8, ::8]
        rs_s, cs_s = np.nonzero(sub > 0)
        if rs_s.size == 0:
            rs_s, cs_s = np.nonzero(free_m[::4, ::4] > 0)
            rs = rs_s * 4
            cs = cs_s * 4
        else:
            rs = rs_s * 8
            cs = cs_s * 8
        if rs.size == 0:
            return {"ok": False, "error": "Xaritada bo'sh joy topilmadi", "pose": self.status()["pose"], "match_q": 0.0, "ms": 0.0}
        if rs.size > 650:
            pick = np.linspace(0, rs.size - 1, 650, dtype=np.int32)
            rs, cs = rs[pick], cs[pick]
        cand_x = ((cs - ORIGIN) * RES).astype(np.float32)[:, None]
        cand_y = ((ORIGIN - rs) * RES).astype(np.float32)[:, None]

        # Stage 1: full 360 deg coarse grid search (48 rays, 36 headings @ 10 deg)
        idx_c = np.linspace(0, len(rx_all) - 1, min(48, len(rx_all)), dtype=np.int32)
        rx_c, ry_c = rx_all[idx_c], ry_all[idx_c]
        d_c = np.hypot(rx_c, ry_c)
        mid_mask = d_c >= 0.70
        mx_c = (0.5 * rx_c[mid_mask]) if np.any(mid_mask) else np.empty(0, dtype=np.float32)
        my_c = (0.5 * ry_c[mid_mask]) if np.any(mid_mask) else np.empty(0, dtype=np.float32)

        raw_cands = []
        for deg in range(0, 360, 10):
            th = math.radians(deg)
            ct, st = math.cos(th), math.sin(th)
            wx = cand_x + (rx_c * ct + ry_c * st)[None, :]
            wy = cand_y + (-rx_c * st + ry_c * ct)[None, :]
            col = np.clip(np.rint(ORIGIN + wx / RES).astype(np.int32), 0, GRID_SIZE - 1)
            row = np.clip(np.rint(ORIGIN - wy / RES).astype(np.int32), 0, GRID_SIZE - 1)
            scores = sf_coarse[row, col].sum(axis=1)
            if mx_c.size > 0:
                mwx = cand_x + (mx_c * ct + my_c * st)[None, :]
                mwy = cand_y + (-mx_c * st + my_c * ct)[None, :]
                mc = np.clip(np.rint(ORIGIN + mwx / RES).astype(np.int32), 0, GRID_SIZE - 1)
                mr = np.clip(np.rint(ORIGIN - mwy / RES).astype(np.int32), 0, GRID_SIZE - 1)
                scores = scores - 1.8 * peak_c * wall_hard[mr, mc].sum(axis=1)
            top_n = min(2, scores.size)
            top_idx = np.argpartition(scores, -top_n)[-top_n:]
            for bi in top_idx:
                raw_cands.append((float(scores[bi]), float(cand_x[bi, 0]), float(cand_y[bi, 0]), th))

        raw_cands.sort(key=lambda t: t[0], reverse=True)
        chosen = []
        for sc, x, y, th in raw_cands:
            distinct = True
            for _, ex, ey, eth in chosen:
                if math.hypot(x - ex, y - ey) < 0.50 and abs(math.degrees(_wrap_angle(th - eth))) < 25.0:
                    distinct = False
                    break
            if distinct:
                chosen.append((sc, x, y, th))
                if len(chosen) >= 8:
                    break

        # Stage 2: sharp 2D refinement + HP60C 3D height disambiguation
        idx_f = np.linspace(0, len(rx_all) - 1, min(96, len(rx_all)), dtype=np.int32)
        rx_f, ry_f = rx_all[idx_f], ry_all[idx_f]
        d_f = np.hypot(rx_f, ry_f)
        mf_mask = d_f >= 0.70
        mx_f = (0.5 * rx_f[mf_mask]) if np.any(mf_mask) else np.empty(0, dtype=np.float32)
        my_f = (0.5 * ry_f[mf_mask]) if np.any(mf_mask) else np.empty(0, dtype=np.float32)
        norm_f = max(1e-6, len(rx_f) * peak_f)

        hp_use = None
        if hp_pts_3d is not None and sf_3d is not None and len(hp_pts_3d) >= 8:
            p3 = np.asarray(hp_pts_3d, dtype=np.float32)
            if p3.ndim == 2 and p3.shape[1] >= 3:
                mk3 = np.isfinite(p3[:, 1]) & (p3[:, 1] >= 0.20) & (p3[:, 1] <= 2.50)
                p3 = p3[mk3]
                if len(p3) >= 8:
                    if len(p3) > 60:
                        p3 = p3[np.linspace(0, len(p3) - 1, 60, dtype=np.int32)]
                    hp_use = p3

        def _refine(c_px, c_py, c_th, ang_offs_deg, xy_offs):
            best_s = -1e9
            best_p = (c_px, c_py, c_th)
            gx, gy = np.meshgrid(xy_offs, xy_offs)
            dx = gx.ravel()[:, None]
            dy = gy.ravel()[:, None]
            for ad in ang_offs_deg:
                th = c_th + math.radians(float(ad))
                ct, st = math.cos(th), math.sin(th)
                wx = (c_px + rx_f * ct + ry_f * st)[None, :] + dx
                wy = (c_py - rx_f * st + ry_f * ct)[None, :] + dy
                col = np.clip(np.rint(ORIGIN + wx / RES).astype(np.int32), 0, GRID_SIZE - 1)
                row = np.clip(np.rint(ORIGIN - wy / RES).astype(np.int32), 0, GRID_SIZE - 1)
                scs = sf_sharp[row, col].sum(axis=1)
                bi = int(np.argmax(scs))
                if float(scs[bi]) > best_s:
                    best_s = float(scs[bi])
                    best_p = (c_px + float(dx[bi, 0]), c_py + float(dy[bi, 0]), _wrap_angle(th))
            return best_p[0], best_p[1], best_p[2], best_s

        m_ang = np.linspace(-12.0, 12.0, 13)
        m_xy = np.linspace(-0.24, 0.24, 5)
        f_ang = np.linspace(-3.0, 3.0, 7)
        f_xy = np.linspace(-0.06, 0.06, 5)

        best_total = -1e9
        best_res = (self.px, self.py, self.th, 0.0)
        for _, cx, cy, cth in chosen:
            mx, my, mth, _ = _refine(cx, cy, cth, m_ang, m_xy)
            fx, fy, fth, f_sc = _refine(mx, my, mth, f_ang, f_xy)
            q_2d = f_sc / norm_f
            pen = 0.0
            if mx_f.size > 0:
                ct, st = math.cos(fth), math.sin(fth)
                mc = np.clip(np.rint(ORIGIN + (fx + mx_f * ct + my_f * st) / RES).astype(np.int32), 0, GRID_SIZE - 1)
                mr = np.clip(np.rint(ORIGIN - (fy - mx_f * st + my_f * ct) / RES).astype(np.int32), 0, GRID_SIZE - 1)
                pen = 0.02 * float(wall_hard[mr, mc].sum())
            q_3d = 0.0
            if hp_use is not None:
                ct, st = math.cos(fth), math.sin(fth)
                rx3 = hp_use[:, 0]
                ry3 = hp_use[:, 1] + HP60C_FWD_OFFSET
                rh3 = hp_use[:, 2]
                c3 = np.clip(np.rint(ORIGIN + (fx + rx3 * ct + ry3 * st) / RES).astype(np.int32), 0, GRID_SIZE - 1)
                r3 = np.clip(np.rint(ORIGIN - (fy - rx3 * st + ry3 * ct) / RES).astype(np.int32), 0, GRID_SIZE - 1)
                ov = sf_3d[r3, c3]
                h_map = h3_map[r3, c3]
                h_ok = np.where(h_map > 0.05, np.exp(-np.abs(rh3 - h_map) / 0.30), 0.35)
                q_3d = float(np.mean(ov * h_ok)) / max(0.20, float(sf_3d.max()))
            total = q_2d - pen + 0.25 * q_3d
            if total > best_total:
                best_total = total
                best_res = (fx, fy, fth, q_2d)

        bx, by, bth, bq = best_res
        ms = round((time.perf_counter() - t0) * 1000.0, 1)
        with self.lock:
            self.px, self.py, self.th = bx, by, bth
            self.last_match_q = round(bq, 3)
            self.last_conflict = 0.0
            self._vx = 0.0
            self._vy = 0.0
            self._omega = 0.0
            self._last_pose_t = time.time()
            self.localized = bool(bq >= 0.28)
            self._need_global_reloc = False
            self._low_q_streak = 0
            self._still_scans = 0
            self._last_rx = rx_all
            self._last_ry = ry_all
            if self.mode != "mapping":
                self.trail.clear()
            self.trail.append((self.px, self.py))
            self._last_reloc_ms = ms
            self._map_seq += 1
            loc_ok = self.localized
            pose_out = {"x": round(self.px, 2), "y": round(self.py, 2), "deg": round(math.degrees(self.th), 1)}
        if loc_ok and self.wp_path:
            try:
                self._save_waypoints()
            except Exception:
                pass
        return {"ok": loc_ok, "pose": pose_out, "match_q": round(bq, 3), "ms": ms}

    def _match_pose(self, rx, ry, esp_moving=True, dt=0.11):
        """4-bosqichli FAST_INT tezlik-bashoratli + bo'shliq-jarimali scan-to-map qidiruv."""
        self._ensure_score_field()
        sf_net = self._sf_net
        sf_c_net = self._sf_c_net
        sf_w_net = self._sf_w_net
        wh = self._wall_hard
        k = len(rx)
        if k < 12:
            return self.px, self.py, self.th, 0.0, 0.0
        if k > 64:
            idx_f = np.linspace(0, k - 1, 64, dtype=np.int32)
            rx_f, ry_f = rx[idx_f], ry[idx_f]
        else:
            rx_f, ry_f = rx, ry
        if len(rx_f) > 32:
            idx_c = np.linspace(0, len(rx_f) - 1, 32, dtype=np.int32)
            rx_c, ry_c = rx_f[idx_c], ry_f[idx_c]
        else:
            rx_c, ry_c = rx_f, ry_f
        if len(rx_c) > 24:
            idx_w = np.linspace(0, len(rx_c) - 1, 24, dtype=np.int32)
            rx_w, ry_w = rx_c[idx_w], ry_c[idx_w]
        else:
            rx_w, ry_w = rx_c, ry_c

        inv_res = 1.0 / RES
        rx_f_c = (rx_f * inv_res).astype(np.float32)
        ry_f_c = (ry_f * inv_res).astype(np.float32)
        rx_c_c = (rx_c * inv_res).astype(np.float32)
        ry_c_c = (ry_c * inv_res).astype(np.float32)
        rx_w_c = (rx_w * inv_res).astype(np.float32)
        ry_w_c = (ry_w * inv_res).astype(np.float32)

        d_f = np.hypot(rx_f, ry_f)
        mf_mask = d_f >= 0.70
        mx_f = (0.5 * rx_f[mf_mask]) if np.any(mf_mask) else np.empty(0, dtype=np.float32)
        my_f = (0.5 * ry_f[mf_mask]) if np.any(mf_mask) else np.empty(0, dtype=np.float32)
        mx_f_c = (mx_f * inv_res).astype(np.float32)
        my_f_c = (my_f * inv_res).astype(np.float32)

        peak_f = self._peak_f

        def _search_int(field, pts_x_c, pts_y_c, c_px, c_py, c_th, ang_offs_deg, cell_offs,
                        wall_w=0.0, m_x_c=None, m_y_c=None, pk=1.0, top_k=1):
            gx, gy = np.meshgrid(cell_offs, cell_offs)
            dc = gx.ravel()[:, None]
            dr = (-gy.ravel())[:, None]
            n_xy = dc.shape[0]
            bc = ORIGIN + c_px * inv_res
            br = ORIGIN - c_py * inv_res
            best_sc = -1e18
            best_pose = (c_px, c_py, c_th)
            cands = [] if top_k > 1 else None
            use_mid = (wall_w > 0.0 and m_x_c is not None and m_x_c.size > 0)
            w_scale = wall_w * pk
            for ad in ang_offs_deg:
                th = _wrap_angle(c_th + math.radians(float(ad)))
                ct, st = math.cos(th), math.sin(th)
                rc_b = np.rint(bc + pts_x_c * ct + pts_y_c * st).astype(np.int32)[None, :]
                rr_b = np.rint(br - (-pts_x_c * st + pts_y_c * ct)).astype(np.int32)[None, :]
                col = np.clip(rc_b + dc, 0, GRID_SIZE - 1)
                row = np.clip(rr_b + dr, 0, GRID_SIZE - 1)
                scores = field[row, col].sum(axis=1)
                if use_mid:
                    mrc_b = np.rint(bc + m_x_c * ct + m_y_c * st).astype(np.int32)[None, :]
                    mrr_b = np.rint(br - (-m_x_c * st + m_y_c * ct)).astype(np.int32)[None, :]
                    mc = np.clip(mrc_b + dc, 0, GRID_SIZE - 1)
                    mr = np.clip(mrr_b + dr, 0, GRID_SIZE - 1)
                    scores = scores - w_scale * wh[mr, mc].sum(axis=1)
                if top_k > 1:
                    tn = min(2, n_xy)
                    tidx = np.argpartition(scores, -tn)[-tn:]
                    for bi in tidx:
                        cands.append((
                            float(scores[bi]),
                            c_px + float(dc[bi, 0]) * RES,
                            c_py - float(dr[bi, 0]) * RES,
                            th,
                        ))
                else:
                    bi = int(np.argmax(scores))
                    sc = float(scores[bi])
                    if sc > best_sc:
                        best_sc = sc
                        best_pose = (c_px + float(dc[bi, 0]) * RES, c_py - float(dr[bi, 0]) * RES, th)
            if top_k > 1:
                cands.sort(key=lambda t: t[0], reverse=True)
                chosen = []
                for sc, cx, cy, cth in cands:
                    if all(math.hypot(cx - ex, cy - ey) >= 0.25 or abs(math.degrees(_wrap_angle(cth - eth))) >= 12.0
                           for _, ex, ey, eth in chosen):
                        chosen.append((sc, cx, cy, cth))
                        if len(chosen) >= top_k:
                            break
                return chosen
            return best_pose[0], best_pose[1], best_pose[2], best_sc

        def _search_subcell(c_px, c_py, c_th):
            xy_offs = np.linspace(-0.04, 0.04, 5, dtype=np.float32)
            gx, gy = np.meshgrid(xy_offs, xy_offs)
            dx = gx.ravel()[:, None]
            dy = gy.ravel()[:, None]
            best_sc = -1e18
            best_pose = (c_px, c_py, c_th)
            use_mid = mx_f.size > 0
            w_scale = 0.90 * peak_f
            for ad in (-2.0, -1.0, 0.0, 1.0, 2.0):
                th = _wrap_angle(c_th + math.radians(ad))
                ct, st = math.cos(th), math.sin(th)
                wx = (c_px + rx_f * ct + ry_f * st)[None, :] + dx
                wy = (c_py - rx_f * st + ry_f * ct)[None, :] + dy
                col = np.clip(np.rint(ORIGIN + wx * inv_res).astype(np.int32), 0, GRID_SIZE - 1)
                row = np.clip(np.rint(ORIGIN - wy * inv_res).astype(np.int32), 0, GRID_SIZE - 1)
                scores = sf_net[row, col].sum(axis=1)
                if use_mid:
                    mwx = (c_px + mx_f * ct + my_f * st)[None, :] + dx
                    mwy = (c_py - mx_f * st + my_f * ct)[None, :] + dy
                    mc = np.clip(np.rint(ORIGIN + mwx * inv_res).astype(np.int32), 0, GRID_SIZE - 1)
                    mr = np.clip(np.rint(ORIGIN - mwy * inv_res).astype(np.int32), 0, GRID_SIZE - 1)
                    scores = scores - w_scale * wh[mr, mc].sum(axis=1)
                bi = int(np.argmax(scores))
                sc = float(scores[bi])
                if sc > best_sc:
                    best_sc = sc
                    best_pose = (c_px + float(dx[bi, 0]), c_py + float(dy[bi, 0]), th)
            return best_pose[0], best_pose[1], best_pose[2], best_sc

        def _refine_cands(cands):
            m_ang = np.linspace(-6.0, 6.0, 7)
            m_offs = np.array([-2, -1, 0, 1, 2], dtype=np.int32)
            best_m_sc = -1e18
            best_m = None
            for _, cx, cy, cth in cands:
                mx, my, mth, msc = _search_int(
                    sf_net, rx_f_c, ry_f_c, cx, cy, cth, m_ang, m_offs,
                    wall_w=0.90, m_x_c=mx_f_c, m_y_c=my_f_c, pk=peak_f, top_k=1,
                )
                if msc > best_m_sc:
                    best_m_sc = msc
                    best_m = (mx, my, mth)
            if best_m is None:
                return None
            fx, fy, fth, _ = _search_subcell(best_m[0], best_m[1], best_m[2])
            fq, fconf, fnet = self._eval_pose_metrics(rx_f, ry_f, fx, fy, fth)
            return fx, fy, fth, fq, fconf, fnet

        base_px, base_py, base_th = self.px, self.py, self.th
        base_q, base_conf, base_net = self._eval_pose_metrics(rx_f, ry_f, base_px, base_py, base_th)

        dt_c = _clamp(dt, 0.02, 0.35)
        pred_x = base_px + self._vx * dt_c
        pred_y = base_py + self._vy * dt_c
        pred_th = _wrap_angle(base_th + self._omega * dt_c)
        fast = esp_moving or (math.hypot(self._vx, self._vy) > 0.15) or (abs(self._omega) > 0.25)

        # Stage 1: broad adaptive FAST_INT coarse search around velocity-predicted pose
        if fast:
            c_offs = np.array([-12, -9, -6, -3, 0, 3, 6, 9, 12], dtype=np.int32)
            c_ang = np.linspace(-36.0, 36.0, 15)
        else:
            c_offs = np.array([-4, -2, 0, 2, 4], dtype=np.int32)
            c_ang = np.linspace(-20.0, 20.0, 9)

        coarse_cands = _search_int(
            sf_c_net, rx_c_c, ry_c_c, pred_x, pred_y, pred_th, c_ang, c_offs, top_k=2,
        )
        # Also check compact window around base pose so sudden braking never overshoots
        if math.hypot(pred_x - base_px, pred_y - base_py) >= 0.12 or abs(math.degrees(_wrap_angle(pred_th - base_th))) >= 6.0:
            b_cands = _search_int(
                sf_c_net, rx_c_c, ry_c_c, base_px, base_py, base_th,
                np.linspace(-16.0, 16.0, 7), np.array([-4, -2, 0, 2, 4], dtype=np.int32), top_k=2,
            )
            for sc, cx, cy, cth in b_cands:
                if all(math.hypot(cx - ex, cy - ey) >= 0.25 or abs(math.degrees(_wrap_angle(cth - eth))) >= 12.0
                       for _, ex, ey, eth in coarse_cands):
                    coarse_cands.append((sc, cx, cy, cth))
            coarse_cands.sort(key=lambda t: t[0], reverse=True)
            coarse_cands = coarse_cands[:2]

        # Stage 2 & 3: medium (Top-2) -> sub-cell fine (best 1)
        best_res = (base_px, base_py, base_th, base_q, base_conf, base_net)
        r1 = _refine_cands(coarse_cands)
        if r1 is not None and r1[5] > best_res[5]:
            best_res = r1
        fp_x, fp_y, fp_th, q, conf, net_sc = best_res

        # Stage 4: instant wide recovery (±1.50 m / ±90 deg, 24 rays on pre-combined _sf_w_net)
        if q < 0.30 or conf >= 0.20:
            e_offs = np.arange(-30, 31, 6, dtype=np.int32)
            e_ang = np.linspace(-90.0, 90.0, 21)
            wide_cands = _search_int(
                sf_w_net, rx_w_c, ry_w_c, base_px, base_py, base_th, e_ang, e_offs, top_k=2,
            )
            rw = _refine_cands(wide_cands)
            if rw is not None and rw[5] > net_sc:
                fp_x, fp_y, fp_th, q, conf, net_sc = rw

        # Anti-jitter margin against base pose
        margin = 0.08 if (esp_moving or base_conf >= 0.15) else (max(0.0, base_net) * 0.02 + 0.20)
        if net_sc > base_net + margin:
            return fp_x, fp_y, fp_th, q, conf
        return base_px, base_py, base_th, base_q, base_conf

    def _integrate_2d(self, px, py, th, rx, ry):
        rc, rr = _world_to_cell(px, py)
        if not (0 <= rc < GRID_SIZE and 0 <= rr < GRID_SIZE):
            return
        r_len = np.hypot(rx, ry)
        keep = (r_len >= 0.18) & (r_len <= 11.5)
        rx, ry = rx[keep], ry[keep]
        if rx.size == 0:
            return
        ct, st = math.cos(th), math.sin(th)
        wx = px + rx * ct + ry * st
        wy = py - rx * st + ry * ct
        hc = np.rint(ORIGIN + wx / RES).astype(np.int32)
        hr = np.rint(ORIGIN - wy / RES).astype(np.int32)
        ok = (hc >= 0) & (hc < GRID_SIZE) & (hr >= 0) & (hr < GRID_SIZE)
        hc, hr = hc[ok], hr[ok]
        if hc.size == 0:
            return

        c0 = max(0, min(rc, int(hc.min())) - 1)
        c1 = min(GRID_SIZE, max(rc, int(hc.max())) + 2)
        r0 = max(0, min(rr, int(hr.min())) - 1)
        r1 = min(GRID_SIZE, max(rr, int(hr.max())) + 2)

        free_mask = np.zeros((r1 - r0, c1 - c0), dtype=np.uint8)
        rc_l, rr_l = rc - c0, rr - r0
        for c, r in zip(hc.tolist(), hr.tolist()):
            cv2.line(free_mask, (rc_l, rr_l), (c - c0, r - r0), 1, 1)
        # Clear hit cells from free mask so hits get +L_OCC cleanly
        free_mask[hr - r0, hc - c0] = 0
        roi = self.log_odds_2d[r0:r1, c0:c1]
        roi[free_mask > 0] = np.maximum(L_MIN, roi[free_mask > 0] + L_FREE)
        self.log_odds_2d[hr, hc] = np.minimum(L_MAX, self.log_odds_2d[hr, hc] + L_OCC)
        self._score_dirty = True

    def _integrate_3d(self, px, py, th, hp_pts_3d):
        if hp_pts_3d is None or len(hp_pts_3d) == 0:
            return
        pts = np.asarray(hp_pts_3d, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] < 3:
            return
        rfwd_raw = pts[:, 1]
        rh_raw = pts[:, 2]
        keep = np.isfinite(rfwd_raw) & (rfwd_raw >= 0.20) & (rfwd_raw <= 2.50) & (rh_raw >= 0.08) & (rh_raw <= 1.80)
        pts = pts[keep]
        if pts.shape[0] == 0:
            return
        rx = pts[:, 0]
        rfwd = pts[:, 1] + HP60C_FWD_OFFSET
        rh = pts[:, 2]
        ct, st = math.cos(th), math.sin(th)
        wx = px + rx * ct + rfwd * st
        wy = py - rx * st + rfwd * ct
        hc = np.rint(ORIGIN + wx / RES).astype(np.int32)
        hr = np.rint(ORIGIN - wy / RES).astype(np.int32)
        ok = (hc >= 0) & (hc < GRID_SIZE) & (hr >= 0) & (hr < GRID_SIZE)
        if not np.any(ok):
            return
        hc, hr, rh = hc[ok], hr[ok], rh[ok]
        np.maximum.at(self.height_3d, (hr, hc), np.clip(rh, 0.0, 2.0))
        low_m = rh <= (ROBOT_L + 0.15)
        if np.any(low_m):
            self.obs_3d[hr[low_m], hc[low_m]] = np.minimum(OBS_3D_MAX, self.obs_3d[hr[low_m], hc[low_m]] + OBS_3D_HIT)
            self._score_dirty = True

    def _integrate_color_3d(self, px, py, th, hp_color_pts):
        """HP60C RGB+3D nuqtalarni (N, 7) [x, fwd, h, is_floor, b, g, r] real rangli xaritaga qo'shadi."""
        if hp_color_pts is None or len(hp_color_pts) == 0:
            return
        pts = np.asarray(hp_color_pts, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] < 7:
            return
        rfwd_raw = pts[:, 1]
        rh_raw = pts[:, 2]
        keep = np.isfinite(rfwd_raw) & (rfwd_raw >= 0.20) & (rfwd_raw <= 3.20) & (rh_raw >= -0.10) & (rh_raw <= 1.80)
        pts = pts[keep]
        if pts.shape[0] == 0:
            return
        rx = pts[:, 0]
        rfwd = pts[:, 1] + HP60C_FWD_OFFSET
        rh = pts[:, 2]
        is_floor = pts[:, 3] >= 0.5
        bgr = np.clip(pts[:, 4:7], 0.0, 255.0)
        ct, st = math.cos(th), math.sin(th)
        wx = px + rx * ct + rfwd * st
        wy = py - rx * st + rfwd * ct
        hc = np.rint(ORIGIN + wx / RES).astype(np.int32)
        hr = np.rint(ORIGIN - wy / RES).astype(np.int32)
        ok = (hc >= 0) & (hc < GRID_SIZE) & (hr >= 0) & (hr < GRID_SIZE)
        if not np.any(ok):
            return
        hc, hr, rh, is_floor, bgr = hc[ok], hr[ok], rh[ok], is_floor[ok], bgr[ok]

        # Blend real HP60C colors (direct assign on first sight, smooth 35% EMA thereafter)
        prev_has = self.has_color[hr, hc] > 0
        if np.any(~prev_has):
            self.color_bgr[hr[~prev_has], hc[~prev_has]] = bgr[~prev_has].astype(np.uint8)
        if np.any(prev_has):
            old = self.color_bgr[hr[prev_has], hc[prev_has]].astype(np.float32)
            self.color_bgr[hr[prev_has], hc[prev_has]] = np.clip(old * 0.65 + bgr[prev_has] * 0.35, 0, 255).astype(np.uint8)
        self.has_color[hr, hc] = 1

        # Update 3D height & obstacle occupancy for non-floor points
        obs_m = (~is_floor) & (rh >= 0.08)
        if np.any(obs_m):
            np.maximum.at(self.height_3d, (hr[obs_m], hc[obs_m]), np.clip(rh[obs_m], 0.0, 2.0))
            low_m = obs_m & (rh <= (ROBOT_L + 0.15))
            if np.any(low_m):
                self.obs_3d[hr[low_m], hc[low_m]] = np.minimum(OBS_3D_MAX, self.obs_3d[hr[low_m], hc[low_m]] + OBS_3D_HIT)
                self._score_dirty = True

    def update_scan(self, angles_rad, dists_m, hp_pts_3d=None, hp_color_pts=None, esp_moving=True, esp_rotating=False, now=None):
        """Bitta LD19 360° skan + ixtiyoriy HP60C 3D to'siqlarni xaritaga birlashtiradi."""
        t0 = time.perf_counter()
        angs = np.asarray(angles_rad, dtype=np.float32)
        dists = np.asarray(dists_m, dtype=np.float32)
        ok = np.isfinite(dists) & (dists >= 0.12) & (dists <= 11.8)
        angs, dists = angs[ok], dists[ok]
        if angs.size < 12:
            return False

        # Local sensor coords: x right (+sin), y fwd (+cos)
        rx = dists * np.sin(angs)
        ry = dists * np.cos(angs)
        ts = time.time() if now is None else float(now)

        with self.lock:
            self._last_rx = rx
            self._last_ry = ry
            if not self.has_map:
                self.px = self.py = self.th = 0.0
                self._integrate_2d(0.0, 0.0, 0.0, rx, ry)
                self._integrate_3d(0.0, 0.0, 0.0, hp_pts_3d)
                self._integrate_color_3d(0.0, 0.0, 0.0, hp_color_pts)
                self.has_map = True
                self.localized = True
                self._kf_pose = (0.0, 0.0, 0.0)
                self._still_scans = 1
                self.last_match_q = 1.0
                self.last_conflict = 0.0
                self._vx = self._vy = self._omega = 0.0
                self._last_pose_t = ts
                self.trail.append((0.0, 0.0))
                self.scan_count += 1
                self._map_seq += 1
                self.last_match_ms = round((time.perf_counter() - t0) * 1000.0, 1)
                return True

            dt = (ts - self._last_pose_t) if self._last_pose_t is not None else 0.11
            dt_c = _clamp(dt, 0.03, 0.35)
            q = self.last_match_q
            conf = self.last_conflict

            need_match = esp_moving or self._still_scans < 4
            if not need_match and (ts - self._last_check_t) >= 0.60:
                self._last_check_t = ts
                q_chk, conf_chk, _ = self._eval_pose_metrics(rx, ry, self.px, self.py, self.th)
                self.last_match_q = round(q_chk, 3)
                self.last_conflict = round(conf_chk, 3)
                q, conf = q_chk, conf_chk
                if q_chk < 0.35 or conf_chk >= 0.18:
                    need_match = True
                else:
                    self._low_q_streak = 0
                    self.localized = True

            if need_match:
                prev_x, prev_y, prev_th = self.px, self.py, self.th
                nx, ny, nth, q, conf = self._match_pose(rx, ry, esp_moving=esp_moving, dt=dt_c)
                if q >= 0.24 and conf < 0.28:
                    self.px, self.py, self.th = nx, ny, nth
                    self.localized = True
                    self._low_q_streak = 0
                    if esp_moving:
                        ivx = _clamp((nx - prev_x) / dt_c, -2.2, 2.2)
                        ivy = _clamp((ny - prev_y) / dt_c, -2.2, 2.2)
                        iom = _clamp(_wrap_angle(nth - prev_th) / dt_c, -4.0, 4.0)
                        self._vx = 0.55 * self._vx + 0.45 * ivx
                        self._vy = 0.55 * self._vy + 0.45 * ivy
                        self._omega = 0.55 * self._omega + 0.45 * iom
                    else:
                        self._vx *= 0.25
                        self._vy *= 0.25
                        self._omega *= 0.25
                elif self.scan_count >= 5:
                    self._low_q_streak += 1
                    self._vx *= 0.4
                    self._vy *= 0.4
                    self._omega *= 0.4
                    if self._low_q_streak >= 2:
                        self._need_global_reloc = True
                self.last_match_q = round(q, 3)
                self.last_conflict = round(conf, 3)
                self._last_pose_t = ts
                if esp_moving:
                    self._still_scans = 0
                elif q >= 0.24 and conf < 0.28:
                    self._still_scans += 1

            if self.mode == "mapping" and (not self.map_locked):
                moved = (
                    self._kf_pose is None
                    or math.hypot(self.px - self._kf_pose[0], self.py - self._kf_pose[1]) >= 0.06
                    or abs(math.degrees(_wrap_angle(self.th - self._kf_pose[2]))) >= 5.0
                )
                if moved:
                    self._still_scans = 0
                good_map_scan = ((q >= 0.30 and conf < 0.22) or self.scan_count < 6)
                low_rot = (not esp_rotating) and (abs(math.degrees(self._omega)) < 55.0)
                if good_map_scan and low_rot and (moved or ((not esp_moving) and self._still_scans < 3)):
                    self._integrate_2d(self.px, self.py, self.th, rx, ry)
                    self._kf_pose = (self.px, self.py, self.th)
                    if not esp_moving:
                        self._still_scans += 1
                if hp_pts_3d is not None and good_map_scan and low_rot and ((not esp_moving) or self.esp is None):
                    self._integrate_3d(self.px, self.py, self.th, hp_pts_3d)
                if hp_color_pts is not None and good_map_scan and low_rot and ((not esp_moving) or self.esp is None):
                    self._integrate_color_3d(self.px, self.py, self.th, hp_color_pts)
            elif self.enrich_3d and self.has_map and self.localized and q >= 0.32 and conf < 0.22 and (not esp_rotating) and ((not esp_moving) or self.esp is None):
                if hp_pts_3d is not None:
                    self._integrate_3d(self.px, self.py, self.th, hp_pts_3d)
                if hp_color_pts is not None:
                    self._integrate_color_3d(self.px, self.py, self.th, hp_color_pts)

            if not self.trail or math.hypot(self.px - self.trail[-1][0], self.py - self.trail[-1][1]) >= 0.08:
                self.trail.append((self.px, self.py))
            self.scan_count += 1
            self._map_seq += 1
            self.last_match_ms = round((time.perf_counter() - t0) * 1000.0, 1)
            return True

    # ------------------------------------------------------------ waypoints
    def list_waypoints(self):
        with self.lock:
            return [dict(w) for w in self.waypoints]

    def add_waypoint(self, name=None, x=None, y=None, yaw=None, u=None, v=None, use_robot=False):
        with self.lock:
            if use_robot:
                wx, wy, wyaw = self.px, self.py, self.th
            elif u is not None and v is not None:
                xmin, xmax, ymin, ymax = self._view_bounds
                uu = _clamp(float(u), 0.0, 1.0)
                vv = _clamp(float(v), 0.0, 1.0)
                wx = xmin + uu * (xmax - xmin)
                wy = ymax - vv * (ymax - ymin)
                wyaw = 0.0 if yaw is None else float(yaw)
            elif x is not None and y is not None:
                wx, wy = float(x), float(y)
                wyaw = 0.0 if yaw is None else float(yaw)
            else:
                raise ValueError("x/y, u/v yoki use_robot kerak")
            num = self._next_wp_num
            self._next_wp_num += 1
            wid = f"WP_{num}"
            wname = (str(name or "").strip() or f"Nuqta {num}")[:36]
            rec = {"id": wid, "name": wname, "x": round(wx, 3), "y": round(wy, 3), "yaw": round(wyaw, 3)}
            self.waypoints.append(rec)
            self._map_seq += 1
        self._save_waypoints()
        return rec

    def delete_waypoint(self, wid):
        with self.lock:
            before = len(self.waypoints)
            self.waypoints = [w for w in self.waypoints if w["id"] != wid]
            changed = len(self.waypoints) != before
            if changed:
                self._map_seq += 1
        if changed:
            self._save_waypoints()
        return changed

    def _find_wp(self, wid):
        for w in self.waypoints:
            if w["id"] == wid:
                return w
        return None

    def set_config(self, bypass_wait_s=None):
        with self.lock:
            if bypass_wait_s is not None:
                self.bypass_wait_s = round(float(_clamp(float(bypass_wait_s), 3.0, 15.0)), 1)

    def _stamp_dynamic_obstacle(self, px, py, th, front_m, now):
        """Oldindagi vaqtinchalik to'siqni _dyn_until qatlamiga yozadi (xaritani buzmaydi)."""
        exp = float(now) + DYN_TTL_S
        ct, st = math.cos(th), math.sin(th)
        wxs = []
        wys = []
        # Include live LD19 front arc points when available
        if self.lidar is not None and self.lidar.ok:
            angs, dists, _ = self.lidar.scan_polar()
            if angs.size > 0:
                max_d = min(1.30, float(front_m) + 0.70)
                m = (np.cos(angs) > 0.55) & (dists >= 0.15) & (dists <= max_d)
                if np.any(m):
                    rx = dists[m] * np.sin(angs[m])
                    ry = dists[m] * np.cos(angs[m])
                    wxs.append(px + rx * ct + ry * st)
                    wys.append(py - rx * st + ry * ct)
        # Always stamp a compact synthetic block right ahead of the front bumper
        d0 = _clamp(float(front_m), 0.15, 0.90) + HP60C_FWD_OFFSET
        gx, gy = np.meshgrid(
            np.arange(-0.20, 0.21, 0.05, dtype=np.float32),
            np.arange(d0, d0 + 0.31, 0.05, dtype=np.float32),
        )
        rx_b = gx.ravel()
        ry_b = gy.ravel()
        wxs.append(px + rx_b * ct + ry_b * st)
        wys.append(py - rx_b * st + ry_b * ct)

        wx = np.concatenate(wxs)
        wy = np.concatenate(wys)
        # Exclude cells within 0.26 m of robot center so robot does not trap itself
        far = np.hypot(wx - px, wy - py) >= 0.26
        wx, wy = wx[far], wy[far]
        if wx.size == 0:
            return
        hc = np.rint(ORIGIN + wx / RES).astype(np.int32)
        hr = np.rint(ORIGIN - wy / RES).astype(np.int32)
        ok = (hc >= 0) & (hc < GRID_SIZE) & (hr >= 0) & (hr < GRID_SIZE)
        if not np.any(ok):
            return
        with self.lock:
            np.maximum.at(self._dyn_until, (hr[ok], hc[ok]), exp)
            self._map_seq += 1
        if self.graph_floor is not None:
            try:
                obs_x = float(np.median(wx))
                obs_y = float(np.median(wy))
                self.graph_floor.observe_obstacle(obs_x, obs_y, severity=1.0, now=now)
            except Exception:
                pass

    def rebuild_graph_floor(self):
        if self.graph_floor is None:
            return 0
        with self.lock:
            if not self.has_map:
                return 0
            lo = self.log_odds_2d.copy()
            o3 = self.obs_3d.copy()
            wps = [dict(w) for w in self.waypoints]
            mseq = self._map_seq
            inflated, dist_m = self._build_inflated_costmap(now=time.time())
        n = self.graph_floor.build_from_slam(
            lo, obs_3d=o3, waypoints=wps, inflated=inflated, dist_m=dist_m, line_clear_fn=self._line_clear,
        )
        with self.lock:
            self._gf_built_seq = mseq
            self._cache_seq = -1
            self._map_seq += 1
        return n

    # ------------------------------------------------------------ A* path planning (50×50 cm)
    def _build_inflated_costmap(self, now=None, extra_cells=None):
        ts = time.time() if now is None else float(now)
        occ = ((self.log_odds_2d > 0.75) | (self.obs_3d > 1.35) | (self._dyn_until > ts))
        rad_px = int(math.ceil(INFLATE_M / RES))
        inflated = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.uint8)
        dist_m = np.full((GRID_SIZE, GRID_SIZE), 5.0, dtype=np.float32)

        rs, cs = np.nonzero(occ)
        if rs.size == 0:
            return inflated, dist_m

        pad = rad_px + 24
        r0, r1 = int(rs.min()), int(rs.max())
        c0, c1 = int(cs.min()), int(cs.max())
        if extra_cells:
            for ec, er in extra_cells:
                c0, c1 = min(c0, int(ec)), max(c1, int(ec))
                r0, r1 = min(r0, int(er)), max(r1, int(er))
        r0 = max(0, r0 - pad)
        r1 = min(GRID_SIZE, r1 + pad + 1)
        c0 = max(0, c0 - pad)
        c1 = min(GRID_SIZE, c1 + pad + 1)

        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rad_px + 1, 2 * rad_px + 1))
        inf_roi = cv2.dilate(occ[r0:r1, c0:c1].astype(np.uint8), k)
        inflated[r0:r1, c0:c1] = inf_roi
        free_roi = (inf_roi == 0).astype(np.uint8)
        dist_m[r0:r1, c0:c1] = cv2.distanceTransform(free_roi, cv2.DIST_L2, 3) * RES
        return inflated, dist_m

    @staticmethod
    def _nudge_free(inflated, c, r, max_rad=20):
        c = max(0, min(GRID_SIZE - 1, c))
        r = max(0, min(GRID_SIZE - 1, r))
        if inflated[r, c] == 0:
            return c, r
        r0, r1 = max(0, r - max_rad), min(GRID_SIZE, r + max_rad + 1)
        c0, c1 = max(0, c - max_rad), min(GRID_SIZE, c + max_rad + 1)
        sub = inflated[r0:r1, c0:c1]
        ys, xs = np.nonzero(sub == 0)
        if ys.size == 0:
            return None
        d2 = (xs + c0 - c) ** 2 + (ys + r0 - r) ** 2
        bi = int(np.argmin(d2))
        return int(xs[bi] + c0), int(ys[bi] + r0)

    @staticmethod
    def _line_clear(inflated, c0, r0, c1, r1):
        """Ikki katak orasidagi to'g'ri chiziq to'siqlardan xolimi."""
        n = max(abs(c1 - c0), abs(r1 - r0)) + 1
        cs = np.rint(np.linspace(c0, c1, n)).astype(np.int32)
        rs = np.rint(np.linspace(r0, r1, n)).astype(np.int32)
        cs = np.clip(cs, 0, GRID_SIZE - 1)
        rs = np.clip(rs, 0, GRID_SIZE - 1)
        return bool(np.all(inflated[rs, cs] == 0))

    def plan_path(self, goal_x, goal_y, now=None):
        """50×50 sm robot uchun to'g'ri chiziqli (yoki string-pulled A*) xavfsiz yo'l."""
        with self.lock:
            sx, sy = self.px, self.py
            sc, sr = _world_to_cell(sx, sy)
            gc, gr = _world_to_cell(goal_x, goal_y)
            inflated, dist_m = self._build_inflated_costmap(now=now, extra_cells=((sc, sr), (gc, gr)))
        start = self._nudge_free(inflated, sc, sr, max_rad=18)
        goal = self._nudge_free(inflated, gc, gr, max_rad=22)
        if start is None or goal is None:
            return []

        start_w = (round(float(sx), 3), round(float(sy), 3))
        start_nudged = (start != (sc, sr))
        sx_f, sy_f = _cell_to_world(*start)
        start_free_w = (round(float(sx_f), 3), round(float(sy_f), 3))
        if (gc, gr) == goal:
            end_w = (round(float(goal_x), 3), round(float(goal_y), 3))
        else:
            gx, gy = _cell_to_world(*goal)
            end_w = (round(float(gx), 3), round(float(gy), 3))

        if start == goal:
            return [start_w, end_w] if math.hypot(end_w[0] - start_w[0], end_w[1] - start_w[1]) > 0.05 else [end_w]

        # Graph-Floor (GF) ST-GNN risk-weighted macro routing (avoids hotspots & peer robots)
        gf_direct_risk = 0.0
        if self.graph_floor is not None and self.graph_floor.enabled:
            with self.lock:
                need_gf_build = (self._gf_built_seq < 0 and self.has_map)
            if need_gf_build:
                self.rebuild_graph_floor()
            gf_direct_risk = self.graph_floor.segment_risk(start_w[0], start_w[1], end_w[0], end_w[1])
            gf_res = self.graph_floor.plan_guided_path(start_w, end_w, inflated, line_clear_fn=self._line_clear)
            if gf_res is not None:
                gf_path, gf_meta = gf_res
                if gf_meta.get("mode") == "gf_stgnn" and len(gf_path) >= 2:
                    return gf_path

        # Direct straight-line fast path when line-of-sight is clear and low predicted risk
        if self._line_clear(inflated, start[0], start[1], goal[0], goal[1]) and gf_direct_risk < 0.40:
            if (
                start_nudged
                and math.hypot(start_free_w[0] - start_w[0], start_free_w[1] - start_w[1]) >= 0.08
                and math.hypot(end_w[0] - start_free_w[0], end_w[1] - start_free_w[1]) >= 0.08
            ):
                return [start_w, start_free_w, end_w]
            return [start_w, end_w]

        g_score = {start: 0.0}
        came = {}
        pq = [(math.hypot(goal[0] - start[0], goal[1] - start[1]), 0.0, start)]
        nbrs = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (-1, -1, 1.4142),
        )
        found = False
        iters = 0
        max_iter = 180000
        while pq and iters < max_iter:
            iters += 1
            _, cur_g, cur = heapq.heappop(pq)
            if cur == goal:
                found = True
                break
            if cur_g > g_score.get(cur, 1e18):
                continue
            cc, cr = cur
            for dc, dr, step_cost in nbrs:
                nc, nr = cc + dc, cr + dr
                if not (0 <= nc < GRID_SIZE and 0 <= nr < GRID_SIZE):
                    continue
                if inflated[nr, nc] != 0:
                    continue
                # Gentle wall-avoidance preference (keeps segments straight)
                clr = float(dist_m[nr, nc])
                pen = 0.35 * max(0.0, 0.35 - clr)
                ng = cur_g + step_cost + pen
                nxt = (nc, nr)
                if ng < g_score.get(nxt, 1e18):
                    g_score[nxt] = ng
                    came[nxt] = cur
                    h = math.hypot(goal[0] - nc, goal[1] - nr)
                    heapq.heappush(pq, (ng + h, ng, nxt))

        if not found:
            return []

        raw = [goal]
        cur = goal
        while cur in came:
            cur = came[cur]
            raw.append(cur)
        raw.reverse()

        # Greedy line-of-sight string-pulling -> minimum straight segments
        pulled = [raw[0]]
        idx = 0
        last_idx = len(raw) - 1
        while idx < last_idx:
            nxt_idx = idx + 1
            for j in range(last_idx, idx, -1):
                if self._line_clear(inflated, raw[idx][0], raw[idx][1], raw[j][0], raw[j][1]):
                    nxt_idx = j
                    break
            pulled.append(raw[nxt_idx])
            idx = nxt_idx

        path = [start_w]
        if start_nudged and math.hypot(start_free_w[0] - start_w[0], start_free_w[1] - start_w[1]) >= 0.08:
            path.append(start_free_w)
        for c, r in pulled[1:-1]:
            wx, wy = _cell_to_world(c, r)
            pt = (round(wx, 3), round(wy, 3))
            if math.hypot(pt[0] - path[-1][0], pt[1] - path[-1][1]) >= 0.08:
                path.append(pt)
        if math.hypot(end_w[0] - path[-1][0], end_w[1] - path[-1][1]) >= 0.08:
            path.append(end_w)
        elif len(path) >= 2:
            path[-1] = end_w
        else:
            path = [end_w]
        return path

    # ------------------------------------------------------------ map navigation
    @property
    def nav_active(self):
        with self.lock:
            return self.nav_state in ("DRIVING", "ARRIVED_WAIT")

    def start_route(self, wp_ids):
        clean = [str(x).strip() for x in (wp_ids or []) if self._find_wp(str(x).strip()) is not None]
        if not clean:
            raise ValueError("Kamida bitta nuqta tanlang")
        first = self._find_wp(clean[0])
        path = self.plan_path(first["x"], first["y"])
        if not path:
            raise ValueError(f"{first['name']} ga 50x50 sm robot uchun xavfsiz yo'l topilmadi")
        with self.lock:
            self.route_ids = clean
            self.route_index = 0
            self.active_path = path
            self.nav_state = "DRIVING"
            self.nav_hint = f"{first['name']} ga yo'l ({len(path)} nuqta)"
            self._wait_until = None
            self._last_l = self._last_r = 0
            self._seg_idx = 0
            self._pivoting = False
            self._pivot_t = 0.0
            self._block_since = None
            self._block_announced = False
            self._bypass_active = False
            self._backup_until = 0.0
            self._replan_after_backup = False
            self._last_rem_s = -1
            self._dyn_until.fill(0.0)
            self._map_seq += 1
        return f"{first['name']} ga yo'l oldim"

    def goto_point(self, wp_id):
        return self.start_route([wp_id])

    def confirm_continue(self, now=None):
        ts = time.time() if now is None else float(now)
        with self.lock:
            if self.nav_state != "ARRIVED_WAIT":
                return False, None
            return True, self._advance_locked(ts)

    def stop_nav(self, reason="To'xtatildi"):
        with self.lock:
            was = self.nav_state in ("DRIVING", "ARRIVED_WAIT")
            self.nav_state = "IDLE"
            self.active_path = []
            self.nav_hint = reason
            self._last_l = self._last_r = 0
            self._wait_until = None
            self._seg_idx = 0
            self._pivoting = False
            self._pivot_t = 0.0
            self._block_since = None
            self._block_announced = False
            self._bypass_active = False
            self._backup_until = 0.0
            self._replan_after_backup = False
            self._last_rem_s = -1
            self._dyn_until.fill(0.0)
            self._map_seq += 1
        return was

    def _advance_locked(self, now):
        self._wait_until = None
        self.route_index += 1
        if self.route_index >= len(self.route_ids):
            self.nav_state = "COMPLETED"
            self.active_path = []
            self.nav_hint = "Barcha nuqtalar yakunlandi"
            self._seg_idx = 0
            self._pivoting = False
            self._pivot_t = 0.0
            self._block_since = None
            self._block_announced = False
            self._bypass_active = False
            self._backup_until = 0.0
            self._replan_after_backup = False
            self._last_rem_s = -1
            self._dyn_until.fill(0.0)
            return "Barcha nuqtalarga yetib bordim"
        nxt = self._find_wp(self.route_ids[self.route_index])
        if nxt is None:
            self.nav_state = "COMPLETED"
            self._seg_idx = 0
            self._pivoting = False
            self._pivot_t = 0.0
            self._block_since = None
            self._block_announced = False
            self._bypass_active = False
            self._backup_until = 0.0
            self._replan_after_backup = False
            self._last_rem_s = -1
            self._dyn_until.fill(0.0)
            return "Yetkazib berish yakunlandi"
        self.nav_state = "DRIVING"
        self.nav_hint = f"{nxt['name']} ga yo'l rejalashtirilmoqda"
        self.active_path = []
        self._replan_t = 0.0
        self._seg_idx = 0
        self._pivoting = False
        self._pivot_t = 0.0
        self._block_since = None
        self._block_announced = False
        self._bypass_active = False
        self._backup_until = 0.0
        self._replan_after_backup = False
        self._last_rem_s = -1
        self._dyn_until.fill(0.0)
        return f"Keyingi nuqta: {nxt['name']}"

    def _ramp(self, tl, tr):
        if tl == 0 and tr == 0:
            self._last_l = self._last_r = 0
            return "S"
        nl = self._last_l + int(_clamp(tl - self._last_l, -MAX_STEP, MAX_STEP))
        nr = self._last_r + int(_clamp(tr - self._last_r, -MAX_STEP, MAX_STEP))
        self._last_l, self._last_r = nl, nr
        return f"M,{nl},{nr}"

    def nav_step(self, guard_scale, stop_dist, speed=160, now=None, front_m=None, back_m=None):
        """To'g'ri chiziq (segment + Stanley CTE), kutish (5-10s) va aylanib o'tish."""
        ts = time.time() if now is None else float(now)
        front_eff = 0.25 if front_m is None else float(front_m)
        back_eff = 2.0 if back_m is None else float(back_m)
        pending_speech = None

        with self.lock:
            if self.nav_state == "ARRIVED_WAIT":
                if self._wait_until is not None and ts >= self._wait_until:
                    return self._ramp(0, 0), self._advance_locked(ts)
                return self._ramp(0, 0), None
            if self.nav_state != "DRIVING":
                return None, None
            if self.route_index >= len(self.route_ids):
                self.nav_state = "COMPLETED"
                return self._ramp(0, 0), "Yetkazib berish yakunlandi"
            wp = self._find_wp(self.route_ids[self.route_index])
            if wp is None:
                self.nav_state = "COMPLETED"
                return self._ramp(0, 0), None
            px, py, th = self.px, self.py, self.th
            path = list(self.active_path)
            need_replan = not path

        if need_replan:
            new_path = self.plan_path(wp["x"], wp["y"], now=ts)
            with self.lock:
                self._replan_t = ts + 1.5
                if new_path:
                    self.active_path = new_path
                    path = new_path
                    self._seg_idx = 0
                    self._pivoting = False
                    self._map_seq += 1
                else:
                    self.nav_hint = f"To'siq: {wp['name']} ga yo'l topilmadi"
                    return self._ramp(0, 0), None

        goal_pt = path[-1] if path else (wp["x"], wp["y"])
        dist_goal = math.hypot(goal_pt[0] - px, goal_pt[1] - py)
        if dist_goal <= 0.22:
            with self.lock:
                self.nav_state = "ARRIVED_WAIT"
                self.active_path = []
                self._pivoting = False
                self._block_since = None
                self._block_announced = False
                self._bypass_active = False
                self._backup_until = 0.0
                self._replan_after_backup = False
                self._last_rem_s = -1
                self._wait_until = (ts + self.dwell_sec) if self.dwell_sec > 0 else None
                self.nav_hint = f"{wp['name']} ga yetib keldi"
                self._map_seq += 1
            return self._ramp(0, 0), f"{wp['name']} ga yetib keldim. Yukni oling."

        # Active brief backup before pivoting onto a bypass path
        with self.lock:
            backing = ts < self._backup_until
            need_replan_backup = (not backing) and self._replan_after_backup
        if backing:
            if back_eff >= 0.45:
                with self.lock:
                    self.nav_hint = f"{wp['name']}: aylanib o'tish uchun orqaga"
                return self._ramp(-150, -150), None
            with self.lock:
                self._backup_until = 0.0
                need_replan_backup = self._replan_after_backup
        if need_replan_backup:
            with self.lock:
                self._replan_after_backup = False
            new_path = self.plan_path(wp["x"], wp["y"], now=ts)
            if new_path:
                with self.lock:
                    self.active_path = new_path
                    path = new_path
                    self._seg_idx = 0
                    self._pivoting = False
                    self._bypass_active = True
                    self._map_seq += 1

        def _compute_steering(cur_path):
            with self.lock:
                while len(cur_path) >= 2 and self._seg_idx < len(cur_path) - 2:
                    ax, ay = cur_path[self._seg_idx]
                    bx, by = cur_path[self._seg_idx + 1]
                    dx, dy = bx - ax, by - ay
                    seg_len2 = dx * dx + dy * dy
                    t_proj = ((px - ax) * dx + (py - ay) * dy) / max(1e-6, seg_len2)
                    if t_proj >= 0.95 or math.hypot(bx - px, by - py) <= 0.28:
                        self._seg_idx += 1
                    else:
                        break
                seg_idx = self._seg_idx
            if len(cur_path) >= 2:
                ax, ay = cur_path[seg_idx]
                bx, by = cur_path[min(seg_idx + 1, len(cur_path) - 1)]
            else:
                ax, ay = px, py
                bx, by = goal_pt
            dx, dy = bx - ax, by - ay
            seg_len = math.hypot(dx, dy)
            dist_b = math.hypot(bx - px, by - py)
            if seg_len < 0.10 or dist_b <= 0.55:
                t_ang = math.atan2(bx - px, by - py)
                cte_v = 0.0
            else:
                s_ang = math.atan2(dx, dy)
                cte_v = ((px - ax) * dy - (py - ay) * dx) / seg_len
                t_ang = _wrap_angle(s_ang + math.atan2(-1.6 * cte_v, 0.70))
            return math.degrees(_wrap_angle(t_ang - th)), cte_v

        err_deg, cte = _compute_steering(path)

        is_blocked = (guard_scale == 0.0) or (front_eff <= max(float(stop_dist), 0.15))
        with self.lock:
            still_waiting = (self._block_since is not None) and (front_eff < max(float(stop_dist) + 0.18, 0.38))
            blocked_now = is_blocked or still_waiting
            allow_bypass_pivot = self._bypass_active and (self._pivoting or abs(err_deg) > 18.0)

        if blocked_now:
            if not allow_bypass_pivot:
                with self.lock:
                    if self._block_since is None:
                        self._block_since = ts
                        self._block_announced = False
                        self._last_rem_s = -1
                    waited = ts - self._block_since
                    wait_lim = self.bypass_wait_s
                    if waited < wait_lim:
                        rem = max(0.0, wait_lim - waited)
                        rem_i = int(math.ceil(rem))
                        if not self._block_announced:
                            self._block_announced = True
                            pending_speech = "Oldinda to'siq, yo'l bering"
                        self.nav_hint = f"To'siq: kutilmoqda ({rem_i}s) — {wp['name']}"
                        if rem_i != self._last_rem_s:
                            self._last_rem_s = rem_i
                            self._map_seq += 1
                        return self._ramp(0, 0), pending_speech

                self._stamp_dynamic_obstacle(px, py, th, front_eff, ts)
                if front_eff < 0.30 and back_eff >= 0.45:
                    preview = self.plan_path(wp["x"], wp["y"], now=ts)
                    with self.lock:
                        if preview:
                            self.active_path = preview
                            self._seg_idx = 0
                        self._backup_until = ts + 0.60
                        self._replan_after_backup = True
                        self._block_since = None
                        self._block_announced = False
                        self._last_rem_s = -1
                        self._pivoting = False
                        self._bypass_active = True
                        self.nav_hint = f"{wp['name']}: aylanib o'tish uchun orqaga"
                        self._map_seq += 1
                    return self._ramp(-150, -150), "To'siqni aylanib o'tmoqdaman"

                new_path = self.plan_path(wp["x"], wp["y"], now=ts)
                if new_path:
                    with self.lock:
                        self.active_path = new_path
                        path = new_path
                        self._seg_idx = 0
                        self._pivoting = False
                        self._block_since = None
                        self._block_announced = False
                        self._last_rem_s = -1
                        self._bypass_active = True
                        self._map_seq += 1
                        pending_speech = "To'siqni aylanib o'tmoqdaman"
                    err_deg, cte = _compute_steering(path)
                else:
                    with self.lock:
                        self._block_since = ts - max(0.0, self.bypass_wait_s - 3.0)
                        self._last_rem_s = -1
                        self.nav_hint = f"Aylanib o'tish yo'li yo'q — kutmoqda ({wp['name']})"
                    return self._ramp(0, 0), None
        else:
            with self.lock:
                self._block_since = None
                self._block_announced = False
                self._last_rem_s = -1

        spd = int(_clamp(int(speed), MIN_PWM, MAX_PWM))

        # Hysteresis pulsed pivot keeps SLAM angular lock crisp
        with self.lock:
            if not self._pivoting and abs(err_deg) > 18.0:
                self._pivoting = True
                self._pivot_t = ts
            elif self._pivoting and abs(err_deg) <= 8.0:
                self._pivoting = False
            pivoting = self._pivoting
            pivot_t = self._pivot_t

        if pivoting:
            phase = (ts - pivot_t) % 0.52
            with self.lock:
                self.nav_hint = f"{wp['name']}: burilish ({err_deg:+.0f}°)"
            if phase < 0.26:
                t_pwm = int(_clamp(round(spd * 0.85), 145, 168))
                tl, tr = (t_pwm, -t_pwm) if err_deg > 0 else (-t_pwm, t_pwm)
                self._last_l = self._last_r = 0
                return f"M,{tl},{tr}", pending_speech
            return self._ramp(0, 0), pending_speech

        # Hard forward safety invariant: NEVER drive forward while blocked
        if is_blocked:
            with self.lock:
                self.nav_hint = f"To'siq: to'xtab kutmoqda ({wp['name']})"
            return self._ramp(0, 0), pending_speech

        with self.lock:
            if self._seg_idx >= 1 or (not self._pivoting and not is_blocked and front_eff >= 0.40):
                self._bypass_active = False

        base = int(_clamp(round(spd * (0.80 if guard_scale < 1.0 else 1.0)), MIN_PWM, MAX_PWM))
        if dist_goal < 0.60:
            base = min(base, max(MIN_PWM, 150))
        diff = int(_clamp(round(err_deg * 2.2), -55, 55))
        tl = int(_clamp(base + diff, 110, MAX_PWM))
        tr = int(_clamp(base - diff, 110, MAX_PWM))

        with self.lock:
            self.nav_hint = f"{wp['name']}: {dist_goal:.2f}m (og'ish {err_deg:+.0f}°, chiziq {cte*100:+.0f}sm)"
        return self._ramp(tl, tr), pending_speech

    # ------------------------------------------------------------ status & JPEG renderer
    def status(self):
        with self.lock:
            if self._counts_seq != self._map_seq:
                self._cells_2d = int(np.count_nonzero(self.log_odds_2d > 0.75))
                self._cells_3d = int(np.count_nonzero(self.obs_3d > 1.35))
                self._cells_free = int(np.count_nonzero(self.log_odds_2d < -0.50))
                self._cells_rgb = int(np.count_nonzero(self.has_color > 0))
                self._counts_seq = self._map_seq
            target = self._find_wp(self.route_ids[self.route_index]) if (0 <= self.route_index < len(self.route_ids)) else None
            return {
                "mode": self.mode,
                "has_map": self.has_map,
                "map_locked": self.map_locked,
                "localized": self.localized,
                "enrich_3d": self.enrich_3d,
                "realistic_rgb": self.realistic_rgb,
                "reloc_ms": self._last_reloc_ms,
                "pose": {"x": round(self.px, 2), "y": round(self.py, 2), "deg": round(math.degrees(self.th), 1)},
                "robot_size_cm": [int(ROBOT_W * 100), int(ROBOT_L * 100)],
                "map_size_m": round(GRID_SIZE * RES, 1),
                "inflate_m": INFLATE_M,
                "scan_count": self.scan_count,
                "match_ms": self.last_match_ms,
                "match_q": self.last_match_q,
                "conflict": round(self.last_conflict, 3),
                "cells_2d": self._cells_2d,
                "cells_3d": self._cells_3d,
                "cells_free": self._cells_free,
                "cells_rgb": self._cells_rgb,
                "waypoints": [dict(w) for w in self.waypoints],
                "nav_state": self.nav_state,
                "nav_hint": self.nav_hint,
                "target_name": target["name"] if target else None,
                "path_len": len(self.active_path),
                "bypass_wait_s": self.bypass_wait_s,
                "blocked_sec": round(time.time() - self._block_since, 1) if self._block_since else 0.0,
                "bypassing": self._bypass_active,
                "undo_count": len(self._undo_stack),
                "active_map_id": self.active_map_id,
                "active_map_name": self.active_map_name,
                "saved_maps": self._list_maps_locked(),
                "seq": self._map_seq,
            }

    def jpeg(self, size=600):
        """2D (LD19) + 3D (HP60C) birlashgan interaktiv xarita (JPEG)."""
        self._last_view_t = time.time()
        if cv2 is None:
            return None, self._map_seq
        with self.lock:
            if self._cache_seq == self._map_seq and self._cache_jpg is not None:
                return self._cache_jpg, self._map_seq
            seq = self._map_seq
            lo = self.log_odds_2d.copy()
            o3 = self.obs_3d.copy()
            px, py, th = self.px, self.py, self.th
            mode = self.mode
            has_map = self.has_map
            trail = list(self.trail)
            path = list(self.active_path)
            wps = [dict(w) for w in self.waypoints]
            ms = self.last_match_ms
            lrx = self._last_rx.copy()
            lry = self._last_ry.copy()

        # Smart centered viewport covering explored area, robot, and waypoints
        max_half = GRID_SIZE * RES * 0.5
        explored = (lo < -0.40) | (lo > 0.65) | (o3 > 1.0)
        if np.any(explored):
            rs, cs = np.nonzero(explored)
            xs = (cs - ORIGIN) * RES
            ys = (ORIGIN - rs) * RES
            x_min, x_max = float(xs.min()), float(xs.max())
            y_min, y_max = float(ys.min()), float(ys.max())
            x_min, x_max = min(x_min, px), max(x_max, px)
            y_min, y_max = min(y_min, py), max(y_max, py)
            for w in wps:
                wx_i, wy_i = float(w["x"]), float(w["y"])
                x_min, x_max = min(x_min, wx_i), max(x_max, wx_i)
                y_min, y_max = min(y_min, wy_i), max(y_max, wy_i)
            cx = 0.5 * (x_min + x_max)
            cy = 0.5 * (y_min + y_max)
            half = max(5.5, max(x_max - x_min, y_max - y_min) * 0.5 + 1.2)
            half = min(max_half, math.ceil(half * 2.0) / 2.0)
            cx = _clamp(cx, -max_half + half, max_half - half)
            cy = _clamp(cy, -max_half + half, max_half - half)
            xmin, xmax = cx - half, cx + half
            ymin, ymax = cy - half, cy + half
        else:
            half = 6.0
            xmin, xmax, ymin, ymax = -half, half, -half, half
        with self.lock:
            self._view_bounds = (xmin, xmax, ymin, ymax)

        # Slice grid corresponding to bounds
        c0 = max(0, int(round(ORIGIN + xmin / RES)))
        c1 = min(GRID_SIZE, int(round(ORIGIN + xmax / RES)))
        r0 = max(0, int(round(ORIGIN - ymax / RES)))
        r1 = min(GRID_SIZE, int(round(ORIGIN - ymin / RES)))
        lo_s = lo[r0:r1, c0:c1]
        o3_s = o3[r0:r1, c0:c1]
        dyn_s = self._dyn_until[r0:r1, c0:c1] > time.time()

        canvas = np.full((lo_s.shape[0], lo_s.shape[1], 3), (18, 22, 28), dtype=np.uint8)
        free_vis = (lo_s < -0.45).astype(np.uint8)
        free_vis = cv2.morphologyEx(free_vis, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        canvas[free_vis > 0] = (46, 56, 44)            # explored free floor
        canvas[o3_s > 1.35] = (55, 165, 255)           # 3D HP60C obstacles (orange)
        if self.realistic_rgb:
            hcol_s = self.has_color[r0:r1, c0:c1] > 0
            if np.any(hcol_s):
                canvas[hcol_s] = self.color_bgr[r0:r1, c0:c1][hcol_s]
        canvas[dyn_s] = (90, 75, 255)                  # temporary dynamic obstacle (red-magenta)
        canvas[lo_s > 0.75] = (235, 240, 245)          # 2D LD19 walls (crisp white on top)

        img = cv2.resize(canvas, (size, size), interpolation=cv2.INTER_NEAREST)

        def to_px(wx, wy):
            ix = int(round((wx - xmin) / (xmax - xmin) * size))
            iy = int(round((ymax - wy) / (ymax - ymin) * size))
            return ix, iy

        # Adaptive metric grid lines (1m / 2m / 5m / 10m)
        step = 1 if half <= 7.0 else (2 if half <= 15.0 else (5 if half <= 32.0 else 10))
        gx = math.ceil(xmin / step) * step
        while gx <= xmax:
            x0, y0 = to_px(gx, ymin)
            x1, y1 = to_px(gx, ymax)
            cv2.line(img, (x0, y0), (x1, y1), (36, 44, 54), 1)
            gx += step
        gy = math.ceil(ymin / step) * step
        while gy <= ymax:
            x0, y0 = to_px(xmin, gy)
            x1, y1 = to_px(xmax, gy)
            cv2.line(img, (x0, y0), (x1, y1), (36, 44, 54), 1)
            gy += step

        # Graph-Floor (GF) topological risk overlay
        if self.graph_floor is not None:
            gf_ov = self.graph_floor.overlay_data()
            if gf_ov is not None:
                nxy = gf_ov["nodes_xy"]
                nbn = gf_ov["nodes_bn"]
                nrisk = gf_ov["risk"]
                esrc, edst = gf_ov["edge_src"], gf_ov["edge_dst"]
                for k in range(0, esrc.size):
                    a, b = int(esrc[k]), int(edst[k])
                    if a >= b:
                        continue
                    p1 = to_px(float(nxy[a, 0]), float(nxy[a, 1]))
                    p2 = to_px(float(nxy[b, 0]), float(nxy[b, 1]))
                    er = max(float(nrisk[a]), float(nrisk[b]))
                    ecol = (70, 95, 255) if er >= 0.55 else ((55, 190, 245) if er >= 0.25 else (115, 165, 175))
                    cv2.line(img, p1, p2, ecol, 1, cv2.LINE_AA)
                for i in range(nxy.shape[0]):
                    nx, ny = to_px(float(nxy[i, 0]), float(nxy[i, 1]))
                    if not (0 <= nx < size and 0 <= ny < size):
                        continue
                    rk = float(nrisk[i])
                    ncol = (70, 75, 255) if rk >= 0.55 else ((45, 195, 255) if rk >= 0.25 else (95, 220, 140))
                    cv2.circle(img, (nx, ny), 4, ncol, -1, cv2.LINE_AA)
                    if float(nbn[i]) >= 0.55:
                        cv2.circle(img, (nx, ny), 7, (55, 200, 255), 1, cv2.LINE_AA)
                for pr in gf_ov.get("peers") or ():
                    px_, py_ = to_px(float(pr["x"]), float(pr["y"]))
                    dia = np.asarray([[px_, py_ - 8], [px_ + 8, py_], [px_, py_ + 8], [px_ - 8, py_]], dtype=np.int32)
                    cv2.fillPoly(img, [dia], (235, 80, 230))
                    cv2.polylines(img, [dia], True, (255, 225, 255), 1, cv2.LINE_AA)

        # Trajectory trail
        if len(trail) >= 2:
            tpts = np.asarray([to_px(x, y) for x, y in trail], dtype=np.int32)
            cv2.polylines(img, [tpts], False, (220, 165, 70), 2, cv2.LINE_AA)

        # Planned A* path
        if len(path) >= 2:
            ppts = np.asarray([to_px(x, y) for x, y in path], dtype=np.int32)
            cv2.polylines(img, [ppts], False, (255, 225, 45), 3, cv2.LINE_AA)

        # Waypoints
        for i, wp in enumerate(wps):
            wx, wy = to_px(wp["x"], wp["y"])
            cv2.circle(img, (wx, wy), 10, (0, 0, 0), -1, cv2.LINE_AA)
            cv2.circle(img, (wx, wy), 8, (80, 235, 115), -1, cv2.LINE_AA)
            lbl = wp.get("name", f"P{i+1}")
            cv2.putText(img, lbl, (wx + 12, wy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, lbl, (wx + 12, wy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (140, 255, 175), 1, cv2.LINE_AA)

        # Scaled 50x50 cm robot footprint
        ct, st = math.cos(th), math.sin(th)
        if lrx.size > 0:
            lwx = px + lrx * ct + lry * st
            lwy = py - lrx * st + lry * ct
            for i in range(0, lrx.size, max(1, lrx.size // 220)):
                lx, ly = to_px(float(lwx[i]), float(lwy[i]))
                if 0 <= lx < size and 0 <= ly < size:
                    cv2.circle(img, (lx, ly), 2, (85, 255, 125), -1)

        hw, hl = ROBOT_W / 2.0, ROBOT_L / 2.0
        corners = [(-hw, -hl), (hw, -hl), (hw, hl), (-hw, hl)]
        rpts = np.asarray([to_px(px + cx_ * ct + cy_ * st, py - cx_ * st + cy_ * ct) for cx_, cy_ in corners], dtype=np.int32)
        cv2.fillPoly(img, [rpts], (225, 200, 75))
        cv2.polylines(img, [rpts], True, (255, 245, 190), 2, cv2.LINE_AA)
        rcx, rcy = to_px(px, py)
        fx, fy = to_px(px + 0.42 * st, py + 0.42 * ct)
        cv2.arrowedLine(img, (rcx, rcy), (fx, fy), (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)

        # Legend & HUD (right-aligned so browser overlays on left never collide)
        mode_lbl = "SAQLANGAN" if (mode == "localize" and self.map_locked) else mode.upper()
        prefix = ""
        border_col = (90, 210, 130) if has_map else (40, 185, 245)
        if self._block_since is not None:
            rem_hud = max(0, int(math.ceil(self.bypass_wait_s - (time.time() - self._block_since))))
            prefix = f"KUT {rem_hud}s | "
            border_col = (40, 185, 250)
        elif self._bypass_active:
            prefix = "AYLANMOQDA | "
            border_col = (40, 215, 255)
        hud = f"{prefix}{mode_lbl} | x={px:.2f} y={py:.2f} {math.degrees(th):.0f}deg | 50x50sm | q={self.last_match_q:.2f} | {ms:.0f}ms"
        cv2.rectangle(img, (8, 8), (size - 8, 34), (10, 16, 24), -1)
        cv2.rectangle(img, (8, 8), (size - 8, 34), border_col, 1)
        (tw, _), _ = cv2.getTextSize(hud, cv2.FONT_HERSHEY_SIMPLEX, 0.40, 1)
        cv2.putText(img, hud, (max(14, size - tw - 14), 26), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (215, 235, 250), 1, cv2.LINE_AA)

        # Bottom-right compact legend
        lx0 = size - 332
        cv2.rectangle(img, (lx0, size - 28), (size - 8, size - 6), (10, 16, 24), -1)
        cv2.circle(img, (lx0 + 12, size - 17), 4, (235, 240, 245), -1)
        cv2.putText(img, "LD19 2D", (lx0 + 20, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (220, 230, 240), 1)
        cv2.circle(img, (lx0 + 90, size - 17), 4, (55, 165, 255), -1)
        cv2.putText(img, "HP60C 3D", (lx0 + 98, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (120, 195, 255), 1)
        cv2.circle(img, (lx0 + 174, size - 17), 4, (80, 235, 115), -1)
        cv2.putText(img, "Nuqta", (lx0 + 182, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (140, 255, 175), 1)
        cv2.circle(img, (lx0 + 234, size - 17), 4, (255, 225, 45), -1)
        cv2.putText(img, "A* Yo'l", (lx0 + 242, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 235, 120), 1)

        if not has_map and mode == "idle":
            bw = 370
            cx_, cy_ = size // 2, size // 2
            cv2.rectangle(img, (cx_ - bw // 2, cy_ - 28), (cx_ + bw // 2, cy_ + 28), (18, 22, 28), -1)
            cv2.rectangle(img, (cx_ - bw // 2, cy_ - 28), (cx_ + bw // 2, cy_ + 28), (40, 185, 245), 1)
            t1 = "Xarita yaratish uchun 'Xarita Yaratish' bosing"
            (w1, _), _ = cv2.getTextSize(t1, cv2.FONT_HERSHEY_SIMPLEX, 0.43, 1)
            cv2.putText(img, t1, (cx_ - w1 // 2, cy_ + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (220, 235, 250), 1, cv2.LINE_AA)

        okj, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 78])
        data = enc.tobytes() if okj else None
        with self.lock:
            self._cache_seq = seq
            self._cache_jpg = data
        return data, seq

    def jpeg_3d(self, size=600, yaw_deg=35.0):
        """LD19 2D devorlar + HP60C 3D balandliklar asosida izometrik 3D xarita (JPEG)."""
        self._last_view_t = time.time()
        if cv2 is None:
            return None, self._map_seq
        yaw_i = int(round(float(yaw_deg)))
        with self.lock:
            if self._cache_3d_seq == (self._map_seq, yaw_i) and self._cache_3d_jpg is not None:
                return self._cache_3d_jpg, self._map_seq
            seq = self._map_seq
            lo = self.log_odds_2d.copy()
            o3 = self.obs_3d.copy()
            h3 = self.height_3d.copy()
            px, py, th = self.px, self.py, self.th
            mode = self.mode
            locked = self.map_locked
            loc_ok = self.localized
            path = list(self.active_path)
            wps = [dict(w) for w in self.waypoints]
            lrx = self._last_rx.copy()
            lry = self._last_ry.copy()

        img = np.full((size, size, 3), (18, 22, 28), dtype=np.uint8)
        explored = (lo < -0.40) | (lo > 0.65) | (o3 > 1.0)
        if not np.any(explored):
            cv2.putText(img, "3D xarita uchun avval xarita yarating", (size // 2 - 150, size // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (190, 215, 240), 1, cv2.LINE_AA)
            okj, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 78])
            return (enc.tobytes() if okj else None), seq

        rs, cs = np.nonzero(explored)
        x_min, x_max = float((cs.min() - ORIGIN) * RES), float((cs.max() - ORIGIN) * RES)
        y_min, y_max = float((ORIGIN - rs.max()) * RES), float((ORIGIN - rs.min()) * RES)
        cx_w, cy_w = 0.5 * (x_min + x_max), 0.5 * (y_min + y_max)
        span = max(3.5, x_max - x_min, y_max - y_min)
        scale = (size * 0.64) / span
        z_scale = 1.25

        yr_rad = math.radians(float(yaw_deg))
        cyaw, syaw = math.cos(yr_rad), math.sin(yr_rad)
        sin_p = 0.54

        def proj(wx, wy, wz=0.0):
            dx, dy = wx - cx_w, wy - cy_w
            xr = dx * cyaw - dy * syaw
            yr = dx * syaw + dy * cyaw
            sx = int(round(size * 0.5 + xr * scale))
            sy = int(round(size * 0.58 - (yr * sin_p + wz * z_scale) * scale))
            return sx, sy, yr

        # Adaptive floor grid lines (1m / 2m / 5m / 10m)
        g_step = 1 if span <= 14.0 else (2 if span <= 30.0 else (5 if span <= 65.0 else 10))
        gx = math.ceil(x_min / g_step) * g_step
        while gx <= x_max:
            p0 = proj(gx, y_min, 0.0)[:2]
            p1 = proj(gx, y_max, 0.0)[:2]
            cv2.line(img, p0, p1, (32, 42, 36), 1, cv2.LINE_AA)
            gx += g_step
        gy = math.ceil(y_min / g_step) * g_step
        while gy <= y_max:
            p0 = proj(x_min, gy, 0.0)[:2]
            p1 = proj(x_max, gy, 0.0)[:2]
            cv2.line(img, p0, p1, (32, 42, 36), 1, cv2.LINE_AA)
            gy += g_step

        # Adaptive voxel stride (keeps large 100×100 m maps super fast on Pi 4)
        span_cells = max(int(rs.max()) - int(rs.min()) + 1, int(cs.max()) - int(cs.min()) + 1)
        vstep = max(2, int(math.ceil(span_cells / 140.0)))
        r0 = max(0, (int(rs.min()) // vstep) * vstep)
        r1 = min(GRID_SIZE, int(rs.max()) + vstep)
        c0 = max(0, (int(cs.min()) // vstep) * vstep)
        c1 = min(GRID_SIZE, int(cs.max()) + vstep)
        lo_d = lo[r0:r1:vstep, c0:c1:vstep]
        o3_d = o3[r0:r1:vstep, c0:c1:vstep]
        h3_d = h3[r0:r1:vstep, c0:c1:vstep]
        col_d = self.color_bgr[r0:r1:vstep, c0:c1:vstep]
        hcol_d = self.has_color[r0:r1:vstep, c0:c1:vstep] > 0
        use_rgb = bool(self.realistic_rgb)

        hw = RES * vstep * 0.5
        gh, gw = lo_d.shape

        # Realistic colored floor quads where HP60C RGB texture exists
        if use_rgb and np.any(hcol_d):
            frs, fcs = np.nonzero(hcol_d & (lo_d <= 0.75) & (o3_d <= 1.35) & (h3_d <= 0.12))
            for ir, ic in zip(frs.tolist(), fcs.tolist()):
                wx, wy = _cell_to_world(c0 + ic * vstep, r0 + ir * vstep)
                b, g, r_ = int(col_d[ir, ic, 0]), int(col_d[ir, ic, 1]), int(col_d[ir, ic, 2])
                p0 = proj(wx - hw, wy - hw, 0.0)[:2]
                p1 = proj(wx + hw, wy - hw, 0.0)[:2]
                p2 = proj(wx + hw, wy + hw, 0.0)[:2]
                p3 = proj(wx - hw, wy + hw, 0.0)[:2]
                cv2.fillPoly(img, [np.asarray([p0, p1, p2, p3], dtype=np.int32)], (b, g, r_))

        cols = []
        for ir in range(gh):
            for ic in range(gw):
                is_wall = lo_d[ir, ic] > 0.75
                is_3d = (o3_d[ir, ic] > 1.35) or (h3_d[ir, ic] > 0.12)
                if not (is_wall or is_3d):
                    continue
                wx, wy = _cell_to_world(c0 + ic * vstep, r0 + ir * vstep)
                if is_wall and is_3d:
                    hz = max(0.85, float(h3_d[ir, ic]))
                elif is_wall:
                    hz = 0.85
                else:
                    hz = max(0.25, float(h3_d[ir, ic]))
                depth_y = (wx - cx_w) * syaw + (wy - cy_w) * cyaw
                rgb_t = (int(col_d[ir, ic, 0]), int(col_d[ir, ic, 1]), int(col_d[ir, ic, 2])) if (use_rgb and hcol_d[ir, ic]) else None
                cols.append((depth_y, wx, wy, hz, is_wall, is_3d, rgb_t))

        # Painter's algorithm: far -> near
        cols.sort(key=lambda t: t[0], reverse=True)
        for _, wx, wy, hz, is_wall, is_3d, rgb_t in cols:
            if rgb_t is not None:
                tb, tg, tr = rgb_t
                top_c = (tb, tg, tr)
                s1_c = (int(tb * 0.78), int(tg * 0.78), int(tr * 0.78))
                s2_c = (int(tb * 0.60), int(tg * 0.60), int(tr * 0.60))
            elif is_wall and not is_3d:
                top_c = (232, 238, 245)
                s1_c = (172, 182, 194)
                s2_c = (135, 146, 160)
            elif hz < 0.40:
                top_c = (85, 190, 255)
                s1_c = (48, 138, 215)
                s2_c = (32, 96, 160)
            elif hz <= 0.90:
                top_c = (240, 220, 75)
                s1_c = (185, 165, 45)
                s2_c = (130, 115, 30)
            else:
                top_c = (235, 165, 220)
                s1_c = (175, 115, 165)
                s2_c = (125, 78, 118)
            b0 = proj(wx - hw, wy - hw, 0.0)[:2]
            b1 = proj(wx + hw, wy - hw, 0.0)[:2]
            b2 = proj(wx + hw, wy + hw, 0.0)[:2]
            b3 = proj(wx - hw, wy + hw, 0.0)[:2]
            t0 = proj(wx - hw, wy - hw, hz)[:2]
            t1 = proj(wx + hw, wy - hw, hz)[:2]
            t2 = proj(wx + hw, wy + hw, hz)[:2]
            t3 = proj(wx - hw, wy + hw, hz)[:2]
            cv2.fillPoly(img, [np.asarray([b0, b1, t1, t0], dtype=np.int32)], s1_c)
            cv2.fillPoly(img, [np.asarray([b1, b2, t2, t1], dtype=np.int32)], s2_c)
            cv2.fillPoly(img, [np.asarray([b3, b0, t0, t3], dtype=np.int32)], s2_c)
            cv2.fillPoly(img, [np.asarray([t0, t1, t2, t3], dtype=np.int32)], top_c)

        # Planned path at z=0.06
        if len(path) >= 2:
            ppts = np.asarray([proj(x, y, 0.06)[:2] for x, y in path], dtype=np.int32)
            cv2.polylines(img, [ppts], False, (255, 225, 45), 3, cv2.LINE_AA)

        # Live green LD19 points at z=0.42
        ct, st = math.cos(th), math.sin(th)
        if lrx.size > 0:
            lwx = px + lrx * ct + lry * st
            lwy = py - lrx * st + lry * ct
            for i in range(0, lrx.size, max(1, lrx.size // 180)):
                lx, ly, _ = proj(float(lwx[i]), float(lwy[i]), 0.42)
                if 0 <= lx < size and 0 <= ly < size:
                    cv2.circle(img, (lx, ly), 2, (85, 255, 125), -1)

        # Waypoint 3D pins
        for wp in wps:
            pb = proj(wp["x"], wp["y"], 0.0)[:2]
            pt = proj(wp["x"], wp["y"], 0.95)[:2]
            cv2.line(img, pb, pt, (80, 235, 115), 2, cv2.LINE_AA)
            cv2.circle(img, pt, 6, (80, 235, 115), -1, cv2.LINE_AA)
            cv2.putText(img, wp.get("name", "WP"), (pt[0] + 8, pt[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (165, 255, 190), 1, cv2.LINE_AA)

        # 3D 50x50x45 cm robot prism
        rhw, rhl, rhz = ROBOT_W / 2.0, ROBOT_L / 2.0, 0.45
        rcorn = [(-rhw, -rhl), (rhw, -rhl), (rhw, rhl), (-rhw, rhl)]
        rb = [proj(px + cx_ * ct + cy_ * st, py - cx_ * st + cy_ * ct, 0.0)[:2] for cx_, cy_ in rcorn]
        rt = [proj(px + cx_ * ct + cy_ * st, py - cx_ * st + cy_ * ct, rhz)[:2] for cx_, cy_ in rcorn]
        for i in range(4):
            j = (i + 1) % 4
            cv2.fillPoly(img, [np.asarray([rb[i], rb[j], rt[j], rt[i]], dtype=np.int32)], (180, 155, 45))
        cv2.fillPoly(img, [np.asarray(rt, dtype=np.int32)], (235, 215, 95))
        cv2.polylines(img, [np.asarray(rt, dtype=np.int32)], True, (255, 250, 210), 2, cv2.LINE_AA)
        rp0 = proj(px, py, rhz + 0.04)[:2]
        rp1 = proj(px + 0.55 * st, py + 0.55 * ct, rhz + 0.04)[:2]
        cv2.arrowedLine(img, rp0, rp1, (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)

        mode_lbl = "SAQLANGAN" if (mode == "localize" and locked) else mode.upper()
        loc_lbl = "TOPILDI" if loc_ok else "QIDIRMOQDA"
        hud = f"3D | {mode_lbl} ({loc_lbl}) | x={px:.2f} y={py:.2f} {math.degrees(th):.0f}deg | q={self.last_match_q:.2f}"
        cv2.rectangle(img, (8, 8), (size - 8, 34), (10, 16, 24), -1)
        cv2.rectangle(img, (8, 8), (size - 8, 34), (90, 210, 130) if loc_ok else (40, 185, 245), 1)
        (tw, _), _ = cv2.getTextSize(hud, cv2.FONT_HERSHEY_SIMPLEX, 0.39, 1)
        cv2.putText(img, hud, (max(14, size - tw - 14), 26), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (215, 235, 250), 1, cv2.LINE_AA)

        lx0 = size - 340
        cv2.rectangle(img, (lx0, size - 28), (size - 8, size - 6), (10, 16, 24), -1)
        cv2.putText(img, "Devor", (lx0 + 10, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (230, 235, 245), 1)
        cv2.putText(img, "<0.4m", (lx0 + 62, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (85, 190, 255), 1)
        cv2.putText(img, "0.4-0.9m", (lx0 + 116, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (240, 220, 75), 1)
        cv2.putText(img, ">0.9m", (lx0 + 190, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (235, 165, 220), 1)
        cv2.putText(img, "LD19", (lx0 + 252, size - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (85, 255, 125), 1)

        okj, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 78])
        data = enc.tobytes() if okj else None
        with self.lock:
            self._cache_3d_seq = (seq, yaw_i)
            self._cache_3d_jpg = data
        return data, seq
