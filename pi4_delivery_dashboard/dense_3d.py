# -*- coding: utf-8 -*-
"""1-usul: Zich Rangli 3D Nuqtali Bulut (HP60C RGB-D + LD19) boshqaruvchisi.

- 2.5 sm voksel-o'rtachalash (numpy vektorli, Pi 4 uchun tez va tejamkor)
- Pol rangini qo'shish/o'chirish (include_floor)
- LD19 12m devor konturi (4 sm dedupe) + robot trayektoriyasi
- Standart ASCII .PLY eksport (CloudCompare / MeshLab / Blender)
- Oflayn interaktiv WebGL 360° ko'ruvchi uchun siqilgan base64 paket
- Avtonom 360° panorama va to'liq xona 3D skan oqimi (xavfsiz stop/watchdog bilan)
"""
import base64
import json
import math
import os
import threading
import time

import numpy as np

HP60C_FWD_OFFSET = 0.25
DEFAULT_VOXEL_M = 0.025
LIDAR_VOXEL_M = 0.04
Z_MIN = -0.12
Z_MAX = 2.40
MAX_CNT = 65000
MAX_VOXELS_HARD = 250000


def _pack_voxel_keys(xyz, voxel_m=DEFAULT_VOXEL_M):
    """(N,3) -> int64 kalitlar (±800m XY, ±12m Z @ 2.5sm)."""
    q = np.floor(xyz / float(voxel_m)).astype(np.int64)
    qx = np.clip(q[:, 0] + 32768, 0, 65535)
    qy = np.clip(q[:, 1] + 32768, 0, 65535)
    qz = np.clip(q[:, 2] + 512, 0, 2047)
    return (qx << 27) | (qy << 11) | qz


def _pack_lidar_keys(xy, voxel_m=LIDAR_VOXEL_M):
    """(N,2) -> int64 kalitlar (±1300m XY @ 4sm)."""
    q = np.floor(xy / float(voxel_m)).astype(np.int64)
    qx = np.clip(q[:, 0] + 32768, 0, 65535)
    qy = np.clip(q[:, 1] + 32768, 0, 65535)
    return (qx << 16) | qy


def _fnum(val, default=9.9):
    try:
        v = float(val)
        return v if math.isfinite(v) else default
    except Exception:
        return default


def _circ_diff_deg(a, b):
    d = abs(float(a) - float(b)) % 360.0
    return min(d, 360.0 - d)


def _encode_i16_mm_b64(xyz):
    if xyz is None or len(xyz) == 0:
        return ""
    mm = np.clip(np.rint(xyz * 1000.0), -32767, 32767).astype("<i2")
    return base64.b64encode(mm.tobytes()).decode("ascii")


def _encode_u8_b64(rgb):
    if rgb is None or len(rgb) == 0:
        return ""
    arr = np.clip(rgb, 0, 255).astype(np.uint8)
    return base64.b64encode(arr.tobytes()).decode("ascii")


class DenseCloudManager(object):
    def __init__(
        self,
        cam=None,
        lidar=None,
        slam=None,
        esp=None,
        poller=None,
        sys_mon=None,
        save_path=None,
        voxel_m=DEFAULT_VOXEL_M,
    ):
        self.cam = cam
        self.lidar = lidar
        self.slam = slam
        self.esp = esp
        self.poller = poller
        self.sys_mon = sys_mon
        self.save_path = save_path
        self.voxel_m = float(voxel_m)
        self.lock = threading.Lock()

        self._keys = np.empty(0, dtype=np.int64)
        self._xyz = np.empty((0, 3), dtype=np.float32)
        self._rgb = np.empty((0, 3), dtype=np.uint8)
        self._cnt = np.empty(0, dtype=np.uint16)

        self._lidar_keys = np.empty(0, dtype=np.int64)
        self._lidar_xy = np.empty((0, 2), dtype=np.float32)

        self._traj = []
        self._frames = 0
        self._raw_pts_total = 0
        self._version = 0
        self._include_floor = True

        self._scanning = False
        self._scan_mode = ""
        self._scan_step = 0
        self._scan_total = 0
        self._scan_msg = "Tayyor"
        self._stop_ev = threading.Event()
        self._scan_thread = None

        self._payload_cache = None  # (cache_key, dict)
        self._ply_cache = None      # (version, bytes)

    def _invalidate_locked(self):
        self._version += 1
        self._payload_cache = None
        self._ply_cache = None

    def _merge_voxels_locked(self, new_xyz, new_rgb):
        """Incoming (N,3) float32 xyz, (N,3) uint8/float32 rgb -> weighted voxel average."""
        if new_xyz.shape[0] == 0:
            return
        n_keys = _pack_voxel_keys(new_xyz, self.voxel_m)
        u_new, inv_new = np.unique(n_keys, return_inverse=True)
        m_new = u_new.size
        c_new = np.bincount(inv_new, minlength=m_new).astype(np.float64)
        xyz_new = np.zeros((m_new, 3), dtype=np.float64)
        rgb_new = np.zeros((m_new, 3), dtype=np.float64)
        rgb_f = np.clip(new_rgb, 0, 255).astype(np.float64)
        for k in range(3):
            xyz_new[:, k] = np.bincount(inv_new, weights=new_xyz[:, k], minlength=m_new)
            rgb_new[:, k] = np.bincount(inv_new, weights=rgb_f[:, k], minlength=m_new)
        xyz_new /= np.maximum(1.0, c_new)[:, None]
        rgb_new /= np.maximum(1.0, c_new)[:, None]
        c_new_u = np.clip(c_new, 1, MAX_CNT).astype(np.float64)

        if self._keys.size == 0:
            self._keys = u_new.astype(np.int64)
            self._xyz = xyz_new.astype(np.float32)
            self._rgb = np.clip(np.rint(rgb_new), 0, 255).astype(np.uint8)
            self._cnt = c_new_u.astype(np.uint16)
            return

        # Combine old + new using sorted np.unique on concatenated keys
        all_keys = np.concatenate([self._keys, u_new.astype(np.int64)])
        all_cnt = np.concatenate([self._cnt.astype(np.float64), c_new_u])
        all_xyz = np.vstack([self._xyz.astype(np.float64), xyz_new])
        all_rgb = np.vstack([self._rgb.astype(np.float64), rgb_new])

        uniq, inv = np.unique(all_keys, return_inverse=True)
        m = uniq.size
        w_sum = np.bincount(inv, weights=all_cnt, minlength=m)
        w_safe = np.maximum(1.0, w_sum)[:, None]
        out_xyz = np.zeros((m, 3), dtype=np.float64)
        out_rgb = np.zeros((m, 3), dtype=np.float64)
        for k in range(3):
            out_xyz[:, k] = np.bincount(inv, weights=all_xyz[:, k] * all_cnt, minlength=m)
            out_rgb[:, k] = np.bincount(inv, weights=all_rgb[:, k] * all_cnt, minlength=m)
        out_xyz /= w_safe
        out_rgb /= w_safe

        if m > MAX_VOXELS_HARD:
            keep = np.linspace(0, m - 1, MAX_VOXELS_HARD, dtype=np.int32)
            uniq = uniq[keep]
            out_xyz = out_xyz[keep]
            out_rgb = out_rgb[keep]
            w_sum = w_sum[keep]

        self._keys = uniq.astype(np.int64)
        self._xyz = out_xyz.astype(np.float32)
        self._rgb = np.clip(np.rint(out_rgb), 0, 255).astype(np.uint8)
        self._cnt = np.clip(np.rint(w_sum), 1, MAX_CNT).astype(np.uint16)

    def _merge_lidar_locked(self, new_xy):
        if new_xy.shape[0] == 0:
            return
        nk = _pack_lidar_keys(new_xy, LIDAR_VOXEL_M)
        u_new, inv_new = np.unique(nk, return_inverse=True)
        m_new = u_new.size
        cnt_new = np.bincount(inv_new, minlength=m_new).astype(np.float32)[:, None]
        xy_new = np.zeros((m_new, 2), dtype=np.float32)
        xy_new[:, 0] = np.bincount(inv_new, weights=new_xy[:, 0], minlength=m_new)
        xy_new[:, 1] = np.bincount(inv_new, weights=new_xy[:, 1], minlength=m_new)
        xy_new /= np.maximum(1.0, cnt_new)

        if self._lidar_keys.size == 0:
            self._lidar_keys = u_new.astype(np.int64)
            self._lidar_xy = xy_new.astype(np.float32)
            return

        all_k = np.concatenate([self._lidar_keys, u_new.astype(np.int64)])
        all_xy = np.vstack([self._lidar_xy, xy_new])
        uniq, first_idx = np.unique(all_k, return_index=True)
        self._lidar_keys = uniq.astype(np.int64)
        self._lidar_xy = all_xy[first_idx].astype(np.float32)

    def add_points(self, pts7, pose, lidar_ang=None, lidar_dist=None, match_q=1.0, include_floor=None):
        """Bir kadr HP60C pts7 + LD19 skanini dunyo koordinatasiga o'girib bulutga qo'shadi."""
        if isinstance(pose, dict):
            px = _fnum(pose.get("x", 0.0), 0.0)
            py = _fnum(pose.get("y", 0.0), 0.0)
            deg = _fnum(pose.get("deg", 0.0), 0.0)
        else:
            px, py, deg = float(pose[0]), float(pose[1]), float(pose[2])
        th = math.radians(deg)
        ct, st = math.cos(th), math.sin(th)

        with self.lock:
            use_floor = self._include_floor if include_floor is None else bool(include_floor)

        w_xyz = np.empty((0, 3), dtype=np.float32)
        w_rgb = np.empty((0, 3), dtype=np.float32)
        added_raw = 0
        if pts7 is not None:
            arr = np.asarray(pts7, dtype=np.float32)
            if arr.ndim == 2 and arr.shape[0] > 0 and arr.shape[1] >= 7:
                rx = arr[:, 0]
                rfwd = arr[:, 1] + HP60C_FWD_OFFSET
                rh = arr[:, 2]
                is_floor = arr[:, 3] > 0.5
                wx = px + rx * ct + rfwd * st
                wy = py - rx * st + rfwd * ct
                ok = np.isfinite(wx) & np.isfinite(wy) & np.isfinite(rh) & (rh >= Z_MIN) & (rh <= Z_MAX)
                if not use_floor:
                    ok &= ~is_floor
                if np.any(ok):
                    w_xyz = np.stack([wx[ok], wy[ok], rh[ok]], axis=1).astype(np.float32)
                    # pts7[:, 4:7] is BGR -> convert to RGB
                    bgr = np.clip(arr[ok, 4:7], 0, 255).astype(np.float32)
                    w_rgb = bgr[:, ::-1].copy()
                    added_raw = int(w_xyz.shape[0])

        l_xy = np.empty((0, 2), dtype=np.float32)
        if lidar_ang is not None and lidar_dist is not None:
            la = np.asarray(lidar_ang, dtype=np.float32)
            ld = np.asarray(lidar_dist, dtype=np.float32)
            if la.size > 0 and la.size == ld.size:
                lok = np.isfinite(la) & np.isfinite(ld) & (ld >= 0.15) & (ld <= 11.8)
                if np.any(lok):
                    lx = ld[lok] * np.sin(la[lok])
                    ly = ld[lok] * np.cos(la[lok])
                    lwx = px + lx * ct + ly * st
                    lwy = py - lx * st + ly * ct
                    l_xy = np.stack([lwx, lwy], axis=1).astype(np.float32)

        with self.lock:
            self._merge_voxels_locked(w_xyz, w_rgb)
            self._merge_lidar_locked(l_xy)
            self._traj.append({
                "x": round(px, 3),
                "y": round(py, 3),
                "deg": round(deg, 1),
                "q": round(_fnum(match_q, 0.0), 3),
                "ts": round(time.time(), 2),
            })
            self._frames += 1
            self._raw_pts_total += added_raw
            self._invalidate_locked()
            return {
                "added_raw": added_raw,
                "total_voxels": int(self._keys.size),
                "frames": int(self._frames),
            }

    def capture_now(self, max_pts=25000, auto_save=True):
        """Hozirgi HP60C RGB-D + LD19 kadrini 3D bulutga qo'shadi."""
        if self.cam is None or not getattr(self.cam, "ok", False):
            raise RuntimeError("HP60C 3D kamera tayyor emas")
        pts7, _ = self.cam.colored_points_3d(max_pts=int(max_pts))
        pose = {"x": 0.0, "y": 0.0, "deg": 0.0}
        match_q = 1.0
        if self.slam is not None:
            sl = self.slam.status() or {}
            if sl.get("pose"):
                pose = sl["pose"]
            match_q = _fnum(sl.get("match_q", 0.0), 0.0)
        la, ld = None, None
        if self.lidar is not None and getattr(self.lidar, "ok", False):
            try:
                la, ld, _ = self.lidar.scan_polar()
            except Exception:
                la, ld = None, None
        info = self.add_points(pts7, pose, lidar_ang=la, lidar_dist=ld, match_q=match_q)
        if auto_save and self.save_path:
            try:
                self.save()
            except Exception:
                pass
        return self.status(), info

    def clear(self, delete_file=False):
        with self.lock:
            self._keys = np.empty(0, dtype=np.int64)
            self._xyz = np.empty((0, 3), dtype=np.float32)
            self._rgb = np.empty((0, 3), dtype=np.uint8)
            self._cnt = np.empty(0, dtype=np.uint16)
            self._lidar_keys = np.empty(0, dtype=np.int64)
            self._lidar_xy = np.empty((0, 2), dtype=np.float32)
            self._traj = []
            self._frames = 0
            self._raw_pts_total = 0
            self._scan_msg = "Bulut tozalandi"
            self._invalidate_locked()
        if delete_file and self.save_path and os.path.isfile(self.save_path):
            try:
                os.remove(self.save_path)
            except OSError:
                pass

    def set_config(self, include_floor=None):
        with self.lock:
            if include_floor is not None:
                self._include_floor = bool(include_floor)

    def save(self, path=None):
        target = path or self.save_path
        if not target:
            raise ValueError("Saqlash yo'li ko'rsatilmagan")
        os.makedirs(os.path.dirname(os.path.abspath(target)), exist_ok=True)
        with self.lock:
            keys = self._keys.copy()
            xyz = self._xyz.copy()
            rgb = self._rgb.copy()
            cnt = self._cnt.copy()
            l_keys = self._lidar_keys.copy()
            l_xy = self._lidar_xy.copy()
            meta = {
                "frames": int(self._frames),
                "raw_pts_total": int(self._raw_pts_total),
                "include_floor": bool(self._include_floor),
                "voxel_m": float(self.voxel_m),
                "traj": list(self._traj),
                "saved_ts": time.time(),
            }
        # np.savez_compressed appends .npz if missing, so end tmp with .npz
        tmp = target + ".tmp.npz"
        np.savez_compressed(
            tmp,
            keys=keys,
            xyz=xyz,
            rgb=rgb,
            cnt=cnt,
            lidar_keys=l_keys,
            lidar_xy=l_xy,
            meta_json=np.array(json.dumps(meta, ensure_ascii=False)),
        )
        os.replace(tmp, target)
        return target

    def load(self, path=None):
        target = path or self.save_path
        if not target or not os.path.isfile(target):
            return False
        try:
            d = np.load(target, allow_pickle=False)
            meta = json.loads(str(d["meta_json"])) if "meta_json" in d else {}
            keys = np.asarray(d["keys"], dtype=np.int64)
            xyz = np.asarray(d["xyz"], dtype=np.float32)
            rgb = np.asarray(d["rgb"], dtype=np.uint8)
            cnt = np.asarray(d["cnt"], dtype=np.uint16)
            l_keys = np.asarray(d["lidar_keys"], dtype=np.int64) if "lidar_keys" in d else np.empty(0, dtype=np.int64)
            l_xy = np.asarray(d["lidar_xy"], dtype=np.float32) if "lidar_xy" in d else np.empty((0, 2), dtype=np.float32)
            if xyz.shape[0] != keys.shape[0] or rgb.shape[0] != keys.shape[0]:
                return False
            with self.lock:
                self._keys = keys
                self._xyz = xyz
                self._rgb = rgb
                self._cnt = cnt
                self._lidar_keys = l_keys
                self._lidar_xy = l_xy
                self._frames = int(meta.get("frames", 0))
                self._raw_pts_total = int(meta.get("raw_pts_total", xyz.shape[0]))
                self._include_floor = bool(meta.get("include_floor", True))
                self._traj = list(meta.get("traj", []))
                if meta.get("voxel_m"):
                    self.voxel_m = float(meta["voxel_m"])
                self._scan_msg = f"Yuklandi: {xyz.shape[0]} voksel ({self._frames} kadr)"
                self._invalidate_locked()
            return True
        except Exception:
            return False

    def _span_and_path_locked(self):
        if self._xyz.shape[0] == 0:
            span = {"x": 0.0, "y": 0.0, "z": 0.0}
        else:
            mn = self._xyz.min(axis=0)
            mx = self._xyz.max(axis=0)
            span = {
                "x": round(float(mx[0] - mn[0]), 2),
                "y": round(float(mx[1] - mn[1]), 2),
                "z": round(float(mx[2] - mn[2]), 2),
            }
        plen = 0.0
        for i in range(1, len(self._traj)):
            plen += math.hypot(
                float(self._traj[i]["x"]) - float(self._traj[i - 1]["x"]),
                float(self._traj[i]["y"]) - float(self._traj[i - 1]["y"]),
            )
        return span, round(plen, 2)

    def status(self):
        with self.lock:
            n = int(self._keys.size)
            span, plen = self._span_and_path_locked()
            ply_kb = int(round((140 + n * 33) / 1024.0)) if n > 0 else 0
            return {
                "ok": True,
                "frames": int(self._frames),
                "raw_points": int(self._raw_pts_total),
                "voxels": n,
                "lidar_pts": int(self._lidar_keys.size),
                "ply_kb_est": ply_kb,
                "voxel_m": round(self.voxel_m, 4),
                "include_floor": bool(self._include_floor),
                "version": int(self._version),
                "scanning": bool(self._scanning),
                "scan_mode": self._scan_mode,
                "scan_step": int(self._scan_step),
                "scan_total": int(self._scan_total),
                "scan_msg": self._scan_msg,
                "span_m": span,
                "path_len_m": plen,
                "saved": bool(self.save_path and os.path.isfile(self.save_path)),
            }

    def webgl_payload(self, max_pts=60000, max_lidar=12000):
        max_pts = max(1000, min(80000, int(max_pts)))
        max_lidar = max(500, min(20000, int(max_lidar)))
        with self.lock:
            ck = (self._version, max_pts, max_lidar)
            if self._payload_cache and self._payload_cache[0] == ck:
                return self._payload_cache[1]
            n_all = int(self._xyz.shape[0])
            if n_all == 0:
                out = {
                    "ok": True,
                    "n_pts": 0,
                    "n_all": 0,
                    "n_lidar": 0,
                    "frames": int(self._frames),
                    "version": int(self._version),
                    "pos_b64": "",
                    "col_b64": "",
                    "lid_b64": "",
                    "traj": [],
                    "z_min": 0.0,
                    "z_max": 2.0,
                    "span_m": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "cam_dist": 5.0,
                    "voxel_m": round(self.voxel_m, 4),
                }
                self._payload_cache = (ck, out)
                return out

            xyz = self._xyz.copy()
            rgb = self._rgb.copy()
            l_xy = self._lidar_xy.copy()
            traj = list(self._traj)
            frames = int(self._frames)
            ver = int(self._version)

        c_mid = np.array([float(np.median(xyz[:, 0])), float(np.median(xyz[:, 1])), 0.0], dtype=np.float32)
        if n_all > max_pts:
            idx = np.linspace(0, n_all - 1, max_pts, dtype=np.int32)
            v_xyz = xyz[idx] - c_mid[None, :]
            v_rgb = rgb[idx]
        else:
            v_xyz = xyz - c_mid[None, :]
            v_rgb = rgb

        if l_xy.shape[0] > 0:
            if l_xy.shape[0] > max_lidar:
                li = np.linspace(0, l_xy.shape[0] - 1, max_lidar, dtype=np.int32)
                l_xy = l_xy[li]
            l_xyz = np.column_stack([
                l_xy[:, 0] - c_mid[0],
                l_xy[:, 1] - c_mid[1],
                np.full(l_xy.shape[0], 0.42, dtype=np.float32),
            ])
        else:
            l_xyz = np.empty((0, 3), dtype=np.float32)

        t_pts = [
            [round(float(t["x"]) - float(c_mid[0]), 3), round(float(t["y"]) - float(c_mid[1]), 3), 0.14]
            for t in traj
        ]
        mn = xyz.min(axis=0)
        mx = xyz.max(axis=0)
        rad = float(max(2.0, np.percentile(np.linalg.norm(v_xyz[:, :2], axis=1), 92)))
        out = {
            "ok": True,
            "n_pts": int(v_xyz.shape[0]),
            "n_all": n_all,
            "n_lidar": int(l_xyz.shape[0]),
            "frames": frames,
            "version": ver,
            "pos_b64": _encode_i16_mm_b64(v_xyz),
            "col_b64": _encode_u8_b64(v_rgb),
            "lid_b64": _encode_i16_mm_b64(l_xyz),
            "traj": t_pts,
            "z_min": round(float(v_xyz[:, 2].min()), 2),
            "z_max": round(float(v_xyz[:, 2].max()), 2),
            "span_m": {
                "x": round(float(mx[0] - mn[0]), 2),
                "y": round(float(mx[1] - mn[1]), 2),
                "z": round(float(mx[2] - mn[2]), 2),
            },
            "cam_dist": round(max(4.5, rad * 2.1), 2),
            "voxel_m": round(self.voxel_m, 4),
        }
        with self.lock:
            if self._version == ver:
                self._payload_cache = (ck, out)
        return out

    def ply_bytes(self):
        with self.lock:
            ver = self._version
            if self._ply_cache and self._ply_cache[0] == ver:
                return self._ply_cache[1]
            xyz = self._xyz.copy()
            rgb = self._rgb.copy()

        n = int(xyz.shape[0])
        header = (
            "ply\n"
            "format ascii 1.0\n"
            f"element vertex {n}\n"
            "property float x\n"
            "property float y\n"
            "property float z\n"
            "property uchar red\n"
            "property uchar green\n"
            "property uchar blue\n"
            "end_header\n"
        )
        lines = [header]
        for i in range(n):
            lines.append(
                f"{xyz[i, 0]:.4f} {xyz[i, 1]:.4f} {xyz[i, 2]:.4f} "
                f"{int(rgb[i, 0])} {int(rgb[i, 1])} {int(rgb[i, 2])}\n"
            )
        data = "".join(lines).encode("ascii")
        with self.lock:
            if self._version == ver:
                self._ply_cache = (ver, data)
        return data

    # --- Avtonom 360° panorama & xona 3D skan ---
    def _send_stop(self):
        if self.esp is None:
            return
        for _ in range(2):
            try:
                self.esp.send("S")
            except Exception:
                pass
            time.sleep(0.15)

    def _sleep_abortable(self, dur):
        end = time.time() + max(0.0, float(dur))
        while time.time() < end:
            if self._stop_ev.is_set():
                return False
            time.sleep(min(0.05, max(0.0, end - time.time())))
        return not self._stop_ev.is_set()

    def _sensor_snapshot(self):
        lf = ll = lr = df = 9.9
        dc = 4.0
        lidar_ok = True
        temp_c = 0.0
        pose = {"x": 0.0, "y": 0.0, "deg": 0.0}
        match_q = 1.0
        if self.lidar is not None:
            lst = self.lidar.status() or {}
            lidar_ok = bool(lst.get("ok"))
            lf = _fnum(lst.get("front_min", lst.get("front", 9.9)), 9.9)
            ll = _fnum(lst.get("left_min", lst.get("left", 9.9)), 9.9)
            lr = _fnum(lst.get("right_min", lst.get("right", 9.9)), 9.9)
        if self.cam is not None:
            dst = self.cam.status() or {}
            df = _fnum(dst.get("front", 9.9), 9.9)
            dc = _fnum(dst.get("cliff", 4.0), 4.0)
        if self.sys_mon is not None:
            try:
                temp_c = _fnum((self.sys_mon.snapshot() or {}).get("temp_c", 0.0), 0.0)
            except Exception:
                temp_c = 0.0
        if self.slam is not None:
            sl = self.slam.status() or {}
            if sl.get("pose"):
                pose = sl["pose"]
            match_q = _fnum(sl.get("match_q", 0.0), 0.0)
        return {
            "lidar_ok": lidar_ok,
            "lf": lf, "ll": ll, "lr": lr,
            "df": df, "dc": dc,
            "temp_c": temp_c,
            "pose": pose,
            "match_q": match_q,
        }

    def _pivot(self, direction, dur=0.50):
        cmd = "M,175,-175" if direction == "R" else "M,-175,175"
        if self.esp is None:
            return
        self.esp.send(cmd)
        try:
            self._sleep_abortable(dur)
        finally:
            self._send_stop()

    def _drive_forward(self, max_dur=0.65):
        if self.poller is not None and self.poller.manual_block("M,170,170") is not None:
            return False
        if self.esp is None:
            return False
        self.esp.send("M,170,170")
        t0 = time.time()
        try:
            while time.time() - t0 < max_dur:
                if self._stop_ev.is_set():
                    break
                time.sleep(0.10)
                mm = self._sensor_snapshot()
                if not mm["lidar_ok"] or min(mm["lf"], mm["df"]) < 0.50 or mm["dc"] < 0.45:
                    break
        finally:
            self._send_stop()
        return True

    def start_auto_scan(self, mode="pano360", clear_first=False):
        mode = str(mode or "pano360").strip().lower()
        if mode not in ("pano360", "room"):
            raise ValueError("Noma'lum 3D scan rejimi: " + mode)
        if self.cam is None or not getattr(self.cam, "ok", False):
            raise RuntimeError("HP60C 3D kamera tayyor emas")
        if self.esp is None or not (self.esp.snapshot() or {}).get("connected"):
            raise RuntimeError("Motor drayveri ulanmagan")
        with self.lock:
            if self._scanning:
                raise RuntimeError("3D skan allaqachon ketmoqda")
            self._scanning = True
            self._scan_mode = mode
            self._scan_step = 0
            self._scan_total = 12 if mode == "pano360" else 30
            self._scan_msg = "Boshlanmoqda..."
            self._stop_ev.clear()

        if clear_first:
            self.clear()
        if self.poller is not None:
            try:
                self.poller.abort_auto_nav(send_stop=False)
            except Exception:
                pass
        if self.slam is not None:
            try:
                self.slam.stop_nav("3D skan boshlandi")
            except Exception:
                pass

        th = threading.Thread(target=self._run_scan, args=(mode,), daemon=True)
        self._scan_thread = th
        th.start()
        return self.status()

    def stop_scan(self):
        self._stop_ev.set()
        with self.lock:
            was = self._scanning
            if was:
                self._scan_msg = "To'xtatilmoqda..."
        if was:
            self._send_stop()
        return was

    def _run_scan(self, mode):
        captured_poses = []
        max_frames = 36
        try:
            # Phase A: 12-stop 360° panorama
            for i in range(12):
                if self._stop_ev.is_set():
                    break
                mm = self._sensor_snapshot()
                if mm["temp_c"] >= 75.0:
                    with self.lock:
                        self._scan_msg = f"Harorat yuqori ({mm['temp_c']:.1f}°C) — to'xtatildi"
                    break
                if i > 0:
                    self._pivot("R", dur=0.50)
                    if not self._sleep_abortable(1.0):
                        break
                    mm = self._sensor_snapshot()
                with self.lock:
                    self._scan_step = i + 1
                    self._scan_msg = f"360° panorama {i + 1}/12"
                if self.cam is not None and getattr(self.cam, "ok", False):
                    self.capture_now(max_pts=25000, auto_save=False)
                    captured_poses.append((
                        _fnum(mm["pose"].get("x", 0.0), 0.0),
                        _fnum(mm["pose"].get("y", 0.0), 0.0),
                        _fnum(mm["pose"].get("deg", 0.0), 0.0),
                    ))

            # Phase B: autonomous room exploration
            if mode == "room" and not self._stop_ev.is_set():
                turn_dir = "R"
                fwd_streak = 0
                for step in range(1, 19):
                    if self._stop_ev.is_set():
                        break
                    with self.lock:
                        if self._frames >= max_frames:
                            break
                        self._scan_step = 12 + step
                        self._scan_msg = f"Xona skan {step}/18"
                    mm = self._sensor_snapshot()
                    if not mm["lidar_ok"] or mm["temp_c"] >= 75.0:
                        break
                    if fwd_streak >= 2:
                        if abs(mm["ll"] - mm["lr"]) >= 0.15:
                            turn_dir = "L" if mm["ll"] > mm["lr"] else "R"
                        self._pivot(turn_dir, dur=0.55)
                        fwd_streak = 0
                    elif min(mm["lf"], mm["df"]) >= 0.78 and mm["dc"] >= 0.45:
                        if self._drive_forward(max_dur=0.65):
                            fwd_streak += 1
                        else:
                            if abs(mm["ll"] - mm["lr"]) >= 0.15:
                                turn_dir = "L" if mm["ll"] > mm["lr"] else "R"
                            self._pivot(turn_dir, dur=0.50)
                            fwd_streak = 0
                    else:
                        if abs(mm["ll"] - mm["lr"]) >= 0.15:
                            turn_dir = "L" if mm["ll"] > mm["lr"] else "R"
                        self._pivot(turn_dir, dur=0.50)
                        fwd_streak = 0

                    if not self._sleep_abortable(1.0):
                        break
                    mm2 = self._sensor_snapshot()
                    cx = _fnum(mm2["pose"].get("x", 0.0), 0.0)
                    cy = _fnum(mm2["pose"].get("y", 0.0), 0.0)
                    cd = _fnum(mm2["pose"].get("deg", 0.0), 0.0)
                    novel = True
                    for px, py, pd in captured_poses:
                        if math.hypot(cx - px, cy - py) < 0.35 and _circ_diff_deg(cd, pd) < 28.0:
                            novel = False
                            break
                    if novel and self.cam is not None and getattr(self.cam, "ok", False):
                        self.capture_now(max_pts=25000, auto_save=False)
                        captured_poses.append((cx, cy, cd))

            if self.save_path:
                try:
                    self.save()
                except Exception:
                    pass
            with self.lock:
                if self._stop_ev.is_set():
                    self._scan_msg = f"To'xtatildi ({self._keys.size} voksel)"
                else:
                    self._scan_msg = f"Tayyor: {self._keys.size} voksel ({self._frames} kadr)"
        except Exception as e:
            with self.lock:
                self._scan_msg = f"Xato: {e}"
        finally:
            self._send_stop()
            with self.lock:
                self._scanning = False
                self._scan_mode = ""
