#!/usr/bin/env python3
"""
PC test & live viewer for the Angstrong Nuwa-HP60C (ASC60CG36 / ASJ ZNX_NVT)
RGB-D structured-light depth camera on Windows via ffmpeg DirectShow.

Includes:
- Upright RGB + Depth visualization with cursor distance readout
- Virtual 2D LiDAR (horizontal depth slice -> top-down radar scan)
- Colored 3D Point Cloud projection + binary PLY export
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import subprocess
import time
from typing import Dict, Optional, Tuple

import cv2
import numpy as np

PREFIX_BYTES = 2560
DEPTH_STORED_W = 480
DEPTH_STORED_H = 640
DEPTH_BYTES = DEPTH_STORED_W * DEPTH_STORED_H * 2
TRAILER_BYTES = 512
DEFAULT_DEVICE = "ASJ ZNX_NVT"


def read_exact(stream, size: int) -> bytes:
    """Read exactly `size` bytes from a binary stream or raise EOFError."""
    chunks = []
    remaining = size
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            raise EOFError(f"Unexpected EOF: needed {size} bytes, got {size - remaining}")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def parse_calibration(prefix: bytes) -> Dict[str, object]:
    """Extract factory depth/colour intrinsics and depth-to-colour extrinsics."""
    f = np.frombuffer(prefix[:128], "<f4").astype(np.float64)
    t_mm = f[29:32].copy()
    return {
        "depth_K": [float(x) for x in f[2:6]],
        "colour_K": [float(x) for x in f[11:15]],
        "R": [[float(v) for v in row] for row in f[20:29].reshape(3, 3)],
        "t_mm": [float(x) for x in t_mm],
        "baseline_mm": float(np.linalg.norm(t_mm)),
    }


def parse_frame_meta(prefix: bytes) -> Dict[str, int]:
    """Extract per-frame device timestamp (us) and JPEG payload size (bytes)."""
    w = np.frombuffer(prefix, "<u4")
    return {
        "stamp_us": int(w[256]) | (int(w[257]) << 32),
        "jpeg_len": int(w[268]),
    }


def open_ffmpeg_stream(device: str) -> subprocess.Popen:
    """Start ffmpeg DirectShow raw MJPG stream for the 640x642 composite mode."""
    cmd = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "error",
        "-f",
        "dshow",
        "-vcodec",
        "mjpeg",
        "-video_size",
        "640x642",
        "-framerate",
        "30",
        "-i",
        f"video={device}",
        "-c:v",
        "copy",
        "-f",
        "rawvideo",
        "pipe:1",
    ]
    return subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        bufsize=1024 * 1024,
    )


def stop_ffmpeg_stream(proc: Optional[subprocess.Popen]) -> None:
    """Terminate the ffmpeg subprocess cleanly."""
    if proc is None:
        return
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2)


def read_composite_frame(stream) -> Tuple[Dict[str, object], Dict[str, int], bytes, bytes]:
    """Read one 640x642 composite packet: prefix, JPEG, depth_raw, trailer."""
    prefix = read_exact(stream, PREFIX_BYTES)
    calib = parse_calibration(prefix)
    meta = parse_frame_meta(prefix)
    jpeg_len = meta["jpeg_len"]
    if not (0 < jpeg_len < 500_000):
        raise ValueError(f"Invalid JPEG length in frame header: {jpeg_len}")

    jpeg_bytes = read_exact(stream, jpeg_len)
    if jpeg_bytes[:2] != b"\xff\xd8" or jpeg_bytes[-2:] != b"\xff\xd9":
        raise ValueError(
            f"JPEG marker mismatch: SOI={jpeg_bytes[:2].hex()} EOI={jpeg_bytes[-2:].hex()}"
        )

    depth_raw = read_exact(stream, DEPTH_BYTES)
    _trailer = read_exact(stream, TRAILER_BYTES)
    return calib, meta, jpeg_bytes, depth_raw


def decode_rgb(jpeg_bytes: bytes) -> np.ndarray:
    """Decode JPEG payload and flip vertically so the colour image is upright."""
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError("cv2.imdecode failed to decode JPEG payload")
    return cv2.flip(bgr, 0)


def decode_depth_mm(depth_raw: bytes) -> np.ndarray:
    """Decode rotated 480x640 1/16-mm depth into upright 640x480 uint16 millimetres."""
    stored = np.frombuffer(depth_raw, "<u2").reshape(DEPTH_STORED_H, DEPTH_STORED_W).astype(np.uint32)
    upright = (np.rot90(stored, 3) + 8) >> 4
    return np.ascontiguousarray(upright).astype(np.uint16)


def register_depth_to_rgb(depth_mm: np.ndarray, calib: Dict[str, object]) -> np.ndarray:
    """Forward-project depth (mm) into the colour camera frame using a z-buffer."""
    fxd, fyd, cxd, cyd = calib["depth_K"]
    fxc, fyc, cxc, cyc = calib["colour_K"]
    rot = np.asarray(calib["R"], dtype=np.float64)
    trans = np.asarray(calib["t_mm"], dtype=np.float64)

    h, w = depth_mm.shape
    v, u = np.mgrid[0:h, 0:w]
    valid = depth_mm > 0
    if not np.any(valid):
        return np.zeros_like(depth_mm)

    z = depth_mm[valid].astype(np.float64)
    pts = np.stack([(u[valid] - cxd) / fxd * z, (v[valid] - cyd) / fyd * z, z])
    pc = rot @ pts + trans[:, None]

    uc = np.round(pc[0] / pc[2] * fxc + cxc).astype(int)
    vc = np.round(pc[1] / pc[2] * fyc + cyc).astype(int)
    ok = (pc[2] > 0) & (uc >= 0) & (uc < w) & (vc >= 0) & (vc < h)

    out = np.full((h, w), np.inf)
    np.minimum.at(out, (vc[ok], uc[ok]), pc[2][ok])
    out[np.isinf(out)] = 0.0
    return np.round(out).astype(np.uint16)


def colorize_depth(depth_mm: np.ndarray, min_mm: int = 200, max_mm: int = 4000) -> np.ndarray:
    """Render uint16 mm depth using Turbo colormap with invalid (0) pixels in dark gray."""
    clipped = np.clip(depth_mm.astype(np.float32), min_mm, max_mm)
    norm = ((clipped - min_mm) / float(max(max_mm - min_mm, 1)) * 255.0).astype(np.uint8)
    colored = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
    colored[depth_mm == 0] = (28, 28, 28)
    return colored


def compute_depth_stats(depth_mm: np.ndarray) -> Dict[str, float]:
    """Compute summary metrics over valid (>0) depth pixels."""
    h, w = depth_mm.shape
    valid = depth_mm[depth_mm > 0]
    center_mm = int(depth_mm[h // 2, w // 2])
    if valid.size == 0:
        return {
            "valid_pct": 0.0,
            "min_mm": 0.0,
            "median_mm": 0.0,
            "max_mm": 0.0,
            "center_mm": float(center_mm),
        }
    return {
        "valid_pct": float(valid.size) / float(depth_mm.size) * 100.0,
        "min_mm": float(valid.min()),
        "median_mm": float(np.median(valid)),
        "max_mm": float(valid.max()),
        "center_mm": float(center_mm),
    }


def extract_virtual_lidar(
    depth_mm: np.ndarray,
    calib: Dict[str, object],
    band_half_height: int = 12,
    min_mm: int = 200,
    max_mm: int = 4000,
) -> Dict[str, object]:
    """Convert a horizontal depth band around cy into a 2D virtual laser scan."""
    fx, _fy, cx, cy = calib["depth_K"]
    h, w = depth_mm.shape
    y0 = max(0, int(round(cy)) - band_half_height)
    y1 = min(h, int(round(cy)) + band_half_height + 1)

    band = depth_mm[y0:y1, :].astype(np.float32)
    valid_mask = (band >= min_mm) & (band <= max_mm)
    valid_counts = np.count_nonzero(valid_mask, axis=0)

    # Replace invalid depths with NaN so per-column nanpercentile ignores them cleanly
    band_nan = np.where(valid_mask, band, np.nan)
    cols_ok = valid_counts >= 3
    z_mm_cols = np.zeros(w, dtype=np.float64)
    if np.any(cols_ok):
        z_mm_cols[cols_ok] = np.nanpercentile(band_nan[:, cols_ok], 20, axis=0)

    u = np.arange(w, dtype=np.float64)[cols_ok]
    z_m = z_mm_cols[cols_ok] / 1000.0
    x_m = (u - cx) / fx * z_m
    range_m = np.hypot(x_m, z_m)
    angle_deg = np.degrees(np.arctan2(-x_m, z_m))

    hfov_deg = math.degrees(math.atan2(cx, fx) + math.atan2((w - 1) - cx, fx))
    if range_m.size > 0:
        nearest_idx = int(np.argmin(range_m))
        nearest_mm = float(range_m[nearest_idx] * 1000.0)
        nearest_deg = float(angle_deg[nearest_idx])
    else:
        nearest_mm = 0.0
        nearest_deg = 0.0

    return {
        "x_m": x_m,
        "z_m": z_m,
        "range_m": range_m,
        "angle_deg": angle_deg,
        "band_y0": y0,
        "band_y1": y1,
        "valid_beams": int(range_m.size),
        "total_beams": int(w),
        "hfov_deg": float(hfov_deg),
        "nearest_mm": nearest_mm,
        "nearest_deg": nearest_deg,
    }


def render_lidar_radar(
    lidar: Dict[str, object],
    width: int = 640,
    height: int = 480,
    max_range_m: float = 4.0,
) -> np.ndarray:
    """Render top-down 2D virtual LiDAR radar plot (+Z forward/up, +X right)."""
    canvas = np.full((height, width, 3), (20, 22, 26), dtype=np.uint8)
    ox, oy = width // 2, height - 34
    px_per_m = (height - 74) / max_range_m

    # Concentric range rings
    for r_m in (0.5, 1.0, 2.0, 3.0, 4.0):
        rad = int(round(r_m * px_per_m))
        cv2.circle(canvas, (ox, oy), rad, (52, 56, 64), 1, cv2.LINE_AA)
        cv2.putText(
            canvas,
            f"{r_m:.1f}m",
            (ox + 6, oy - rad + 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (130, 138, 150),
            1,
            cv2.LINE_AA,
        )

    # Angle guides
    for deg in (-30, -15, 0, 15, 30):
        rad_ang = math.radians(deg)
        gx = int(round(ox - math.sin(rad_ang) * max_range_m * px_per_m))
        gy = int(round(oy - math.cos(rad_ang) * max_range_m * px_per_m))
        cv2.line(canvas, (ox, oy), (gx, gy), (44, 48, 56), 1, cv2.LINE_AA)

    # HP60C HFOV sector boundaries
    half_fov = math.radians(float(lidar["hfov_deg"]) / 2.0)
    for sign in (-1.0, 1.0):
        fx_end = int(round(ox + sign * math.sin(half_fov) * max_range_m * px_per_m))
        fy_end = int(round(oy - math.cos(half_fov) * max_range_m * px_per_m))
        cv2.line(canvas, (ox, oy), (fx_end, fy_end), (0, 130, 160), 1, cv2.LINE_AA)

    x_m = lidar["x_m"]
    z_m = lidar["z_m"]
    if x_m.size > 0:
        px = np.clip(np.round(ox + x_m * px_per_m).astype(int), 0, width - 1)
        py = np.clip(np.round(oy - z_m * px_per_m).astype(int), 0, height - 1)

        # Subtle laser fan rays (every 10th valid beam)
        for i in range(0, px.size, 10):
            cv2.line(canvas, (ox, oy), (int(px[i]), int(py[i])), (45, 55, 95), 1, cv2.LINE_AA)

        # Obstacle hit points
        for i in range(px.size):
            cv2.circle(canvas, (int(px[i]), int(py[i])), 2, (40, 85, 255), -1)

        # Highlight nearest obstacle
        nearest_idx = int(np.argmin(lidar["range_m"]))
        nx, ny = int(px[nearest_idx]), int(py[nearest_idx])
        cv2.circle(canvas, (nx, ny), 6, (0, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(
            canvas,
            f"Nearest: {lidar['nearest_mm']:.0f} mm @ {lidar['nearest_deg']:+.1f} deg",
            (12, height - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
    else:
        cv2.putText(
            canvas,
            "Nearest: N/A",
            (12, height - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (160, 160, 160),
            1,
            cv2.LINE_AA,
        )

    # Camera origin triangle
    tri = np.array([[ox, oy - 8], [ox - 6, oy + 5], [ox + 6, oy + 5]], dtype=np.int32)
    cv2.fillPoly(canvas, [tri], (0, 220, 120))

    cv2.putText(
        canvas,
        f"Virtual 2D LiDAR (Top-Down, {lidar['hfov_deg']:.1f} deg FOV | {lidar['valid_beams']}/{lidar['total_beams']} beams)",
        (12, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (230, 230, 230),
        1,
        cv2.LINE_AA,
    )
    return canvas


def build_point_cloud(
    rgb: np.ndarray,
    depth_mm: np.ndarray,
    calib: Dict[str, object],
    stride: int = 3,
    min_mm: int = 200,
    max_mm: int = 4000,
) -> Tuple[np.ndarray, np.ndarray]:
    """Build coloured 3D point cloud (meters, BGR) from upright RGB and raw depth."""
    fxd, fyd, cxd, cyd = calib["depth_K"]
    fxc, fyc, cxc, cyc = calib["colour_K"]
    rot = np.asarray(calib["R"], dtype=np.float64)
    t_m = np.asarray(calib["t_mm"], dtype=np.float64) / 1000.0

    h, w = depth_mm.shape
    v_grid, u_grid = np.mgrid[0:h:stride, 0:w:stride]
    d_sub = depth_mm[::stride, ::stride]
    valid = (d_sub >= min_mm) & (d_sub <= max_mm)
    if not np.any(valid):
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.uint8)

    z = d_sub[valid].astype(np.float64) / 1000.0
    x = (u_grid[valid].astype(np.float64) - cxd) / fxd * z
    y = (v_grid[valid].astype(np.float64) - cyd) / fyd * z
    pts_d = np.stack([x, y, z], axis=0)

    pts_c = rot @ pts_d + t_m[:, None]
    zc = np.maximum(pts_c[2], 1e-4)
    uc = np.round(pts_c[0] / zc * fxc + cxc).astype(int)
    vc = np.round(pts_c[1] / zc * fyc + cyc).astype(int)

    in_rgb = (uc >= 0) & (uc < w) & (vc >= 0) & (vc < h)
    colors = np.full((z.size, 3), 128, dtype=np.uint8)
    colors[in_rgb] = rgb[vc[in_rgb], uc[in_rgb]]

    points_xyz = pts_d.T.astype(np.float32)
    return points_xyz, colors


def render_point_cloud(
    points_xyz: np.ndarray,
    colors_bgr: np.ndarray,
    width: int = 640,
    height: int = 480,
    yaw_deg: float = 25.0,
    pitch_deg: float = -18.0,
) -> np.ndarray:
    """Render an orbit-rotated 3D point cloud preview onto a 640x480 canvas."""
    canvas = np.full((height, width, 3), (18, 20, 24), dtype=np.uint8)
    n_pts = int(points_xyz.shape[0])
    if n_pts == 0:
        cv2.putText(
            canvas,
            "3D Point Cloud (0 pts)",
            (12, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (230, 230, 230),
            1,
            cv2.LINE_AA,
        )
        return canvas

    pivot = np.array([0.0, 0.0, float(np.median(points_xyz[:, 2]))], dtype=np.float32)
    centered = points_xyz - pivot

    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float32)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cp, -sp], [0.0, sp, cp]], dtype=np.float32)
    rot = rx @ ry

    cam_pts = centered @ rot.T
    cam_pts[:, 2] += float(pivot[2]) + 0.35

    in_front = cam_pts[:, 2] > 0.15
    cam_pts = cam_pts[in_front]
    cols = colors_bgr[in_front]

    if cam_pts.shape[0] > 0:
        # Painter's order: draw farthest points first
        order = np.argsort(-cam_pts[:, 2])
        cam_pts = cam_pts[order]
        cols = cols[order]

        focal = 520.0
        px = np.round(cam_pts[:, 0] / cam_pts[:, 2] * focal + width / 2.0).astype(int)
        py = np.round(cam_pts[:, 1] / cam_pts[:, 2] * focal + height / 2.0).astype(int)

        ok = (px >= 0) & (px < width - 1) & (py >= 0) & (py < height - 1)
        px = px[ok]
        py = py[ok]
        cols = cols[ok]

        canvas[py, px] = cols
        canvas[py, px + 1] = cols
        canvas[py + 1, px] = cols
        canvas[py + 1, px + 1] = cols

    cv2.putText(
        canvas,
        f"3D Point Cloud ({n_pts} pts) | Yaw:{yaw_deg:+.0f} Pitch:{pitch_deg:+.0f} | Keys: a/d, w/x, 0",
        (12, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (230, 230, 230),
        1,
        cv2.LINE_AA,
    )
    return canvas


def save_ply(path: pathlib.Path, points_xyz: np.ndarray, colors_bgr: np.ndarray) -> None:
    """Write a binary little-endian PLY point cloud (x, y, z float32 + RGB uint8)."""
    n_pts = int(points_xyz.shape[0])
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"element vertex {n_pts}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property uchar red\n"
        "property uchar green\n"
        "property uchar blue\n"
        "end_header\n"
    ).encode("ascii")

    dtype = np.dtype(
        [
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            ("red", "u1"),
            ("green", "u1"),
            ("blue", "u1"),
        ]
    )
    buf = np.empty(n_pts, dtype=dtype)
    if n_pts > 0:
        buf["x"] = points_xyz[:, 0]
        buf["y"] = points_xyz[:, 1]
        buf["z"] = points_xyz[:, 2]
        buf["red"] = colors_bgr[:, 2]
        buf["green"] = colors_bgr[:, 1]
        buf["blue"] = colors_bgr[:, 0]

    with path.open("wb") as f:
        f.write(header)
        buf.tofile(f)


def make_preview(
    rgb: np.ndarray,
    display_depth_mm: np.ndarray,
    raw_depth_mm: np.ndarray,
    calib: Dict[str, object],
    fps: float,
    registered: bool,
    yaw_deg: float = 25.0,
    pitch_deg: float = -18.0,
    cursor: Optional[Tuple[int, int]] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, Dict[str, object], np.ndarray, np.ndarray]:
    """Create 2x2 quad dashboard (HUD + RGB / Depth / Virtual 2D LiDAR / 3D Point Cloud)."""
    depth_color = colorize_depth(display_depth_mm)
    stats = compute_depth_stats(display_depth_mm)
    lidar = extract_virtual_lidar(raw_depth_mm, calib)
    lidar_img = render_lidar_radar(lidar)
    points_xyz, colors_bgr = build_point_cloud(rgb, raw_depth_mm, calib)
    pc_img = render_point_cloud(points_xyz, colors_bgr, yaw_deg=yaw_deg, pitch_deg=pitch_deg)

    h, w = rgb.shape[:2]
    cx, cy = w // 2, h // 2

    rgb_vis = rgb.copy()
    depth_vis = depth_color.copy()

    # Draw virtual 2D LiDAR scan band guide lines on RGB and Depth
    y0, y1 = int(lidar["band_y0"]), int(lidar["band_y1"])
    for img in (rgb_vis, depth_vis):
        cv2.line(img, (0, y0), (w - 1, y0), (0, 220, 220), 1)
        cv2.line(img, (0, y1), (w - 1, y1), (0, 220, 220), 1)
        cv2.drawMarker(img, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 18, 1)

    cv2.putText(rgb_vis, "RGB (640x480)", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2)
    center_mm = int(stats["center_mm"])
    center_label = f"Center: {center_mm} mm ({center_mm / 10.0:.1f} cm)" if center_mm > 0 else "Center: N/A"
    cv2.putText(depth_vis, center_label, (12, h - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2)

    if cursor is not None:
        mx, my = cursor
        if mx >= w:
            mx -= w
        if 0 <= mx < w and 0 <= my < h:
            d_val = int(display_depth_mm[my, mx])
            for img in (rgb_vis, depth_vis):
                cv2.circle(img, (mx, my), 5, (0, 255, 255), 1)
            cur_text = (
                f"Cursor ({mx},{my}): {d_val} mm ({d_val / 10.0:.1f} cm)"
                if d_val > 0
                else f"Cursor ({mx},{my}): N/A"
            )
            cv2.putText(depth_vis, cur_text, (12, h - 44), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (0, 255, 255), 2)

    hud = np.zeros((40, w * 2, 3), dtype=np.uint8)
    hud[:] = (30, 30, 30)
    mode_str = "Registered" if registered else "Raw Depth"
    nearest_str = f"{lidar['nearest_mm']:.0f}mm @ {lidar['nearest_deg']:+.1f}deg" if lidar["valid_beams"] > 0 else "N/A"
    hud_text = (
        f"HP60C RGB-D | FPS: {fps:.1f} | Depth: {stats['valid_pct']:.1f}% | "
        f"LiDAR Nearest: {nearest_str} | Cloud: {points_xyz.shape[0]} pts | Mode: {mode_str}"
    )
    cv2.putText(hud, hud_text, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 235, 235), 1, cv2.LINE_AA)

    top_row = np.hstack([rgb_vis, depth_vis])
    bottom_row = np.hstack([lidar_img, pc_img])
    combined = np.vstack([hud, top_row, bottom_row])
    return combined, depth_color, lidar_img, pc_img, lidar, points_xyz, colors_bgr


def save_outputs(
    out_dir: pathlib.Path,
    rgb: np.ndarray,
    raw_depth_mm: np.ndarray,
    depth_color: np.ndarray,
    lidar_img: np.ndarray,
    pc_img: np.ndarray,
    combined: np.ndarray,
    points_xyz: np.ndarray,
    colors_bgr: np.ndarray,
    calib: Dict[str, object],
    diagnostics: Dict[str, object],
) -> None:
    """Write snapshot images, raw uint16 depth array, PLY cloud, and calibration JSON."""
    out_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_dir / "rgb.png"), rgb)
    cv2.imwrite(str(out_dir / "depth_color.png"), depth_color)
    cv2.imwrite(str(out_dir / "lidar_2d.png"), lidar_img)
    cv2.imwrite(str(out_dir / "pointcloud_preview.png"), pc_img)
    cv2.imwrite(str(out_dir / "combined_preview.png"), combined)
    np.save(out_dir / "depth_mm.npy", raw_depth_mm)
    save_ply(out_dir / "pointcloud.ply", points_xyz, colors_bgr)
    payload = {"calibration": calib, "diagnostics": diagnostics}
    (out_dir / "calibration.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")


def run_snapshot(device: str, out_dir: pathlib.Path, frames: int, register: bool) -> int:
    """Capture N frames from HP60C, print diagnostics, and save outputs."""
    proc = open_ffmpeg_stream(device)
    stamps = []
    t_first_wall = None
    last = None
    try:
        for _ in range(frames):
            calib, meta, jpeg_bytes, depth_raw = read_composite_frame(proc.stdout)
            if t_first_wall is None:
                t_first_wall = time.perf_counter()
            stamps.append(meta["stamp_us"])
            rgb = decode_rgb(jpeg_bytes)
            raw_depth_mm = decode_depth_mm(depth_raw)
            display_depth_mm = register_depth_to_rgb(raw_depth_mm, calib) if register else raw_depth_mm
            last = (calib, meta, rgb, raw_depth_mm, display_depth_mm)
        t_last_wall = time.perf_counter()
    finally:
        stop_ffmpeg_stream(proc)

    if last is None:
        raise RuntimeError("No frames captured from HP60C")

    calib, meta, rgb, raw_depth_mm, display_depth_mm = last
    wall_fps = (frames - 1) / max(t_last_wall - (t_first_wall or t_last_wall), 1e-6) if frames > 1 else 0.0
    dev_fps = (
        (frames - 1) / ((stamps[-1] - stamps[0]) / 1e6)
        if len(stamps) > 1 and stamps[-1] > stamps[0]
        else 0.0
    )
    stats = compute_depth_stats(display_depth_mm)
    rgb_mean = float(rgb.mean())
    combined, depth_color, lidar_img, pc_img, lidar, points_xyz, colors_bgr = make_preview(
        rgb,
        display_depth_mm,
        raw_depth_mm,
        calib,
        dev_fps or wall_fps,
        register,
    )

    diagnostics = {
        "device": device,
        "frames_captured": frames,
        "device_fps": round(dev_fps, 2),
        "wall_fps": round(wall_fps, 2),
        "rgb_shape": list(rgb.shape),
        "rgb_mean_brightness": round(rgb_mean, 2),
        "depth_shape": list(raw_depth_mm.shape),
        "registered": register,
        "last_stamp_us": meta["stamp_us"],
        "virtual_lidar": {
            "valid_beams": lidar["valid_beams"],
            "total_beams": lidar["total_beams"],
            "hfov_deg": round(float(lidar["hfov_deg"]), 2),
            "nearest_mm": round(float(lidar["nearest_mm"]), 1),
            "nearest_deg": round(float(lidar["nearest_deg"]), 2),
            "band_rows": [lidar["band_y0"], lidar["band_y1"]],
        },
        "pointcloud_points": int(points_xyz.shape[0]),
        **{k: round(v, 2) for k, v in stats.items()},
    }
    save_outputs(
        out_dir,
        rgb,
        raw_depth_mm,
        depth_color,
        lidar_img,
        pc_img,
        combined,
        points_xyz,
        colors_bgr,
        calib,
        diagnostics,
    )

    print("=== HP60C PC Hardware Test Report ===")
    print(f"Device:             {device}")
    print(f"Frames captured:    {frames}")
    print(f"Device FPS:         {dev_fps:.2f} Hz (Wall FPS: {wall_fps:.2f} Hz)")
    print(f"Baseline:           {calib['baseline_mm']:.2f} mm")
    print(f"Depth intrinsics:   {[round(x, 2) for x in calib['depth_K']]}")
    print(f"Colour intrinsics:  {[round(x, 2) for x in calib['colour_K']]}")
    print(f"RGB shape / mean:   {rgb.shape} / {rgb_mean:.2f}")
    print(
        f"Depth valid:        {stats['valid_pct']:.1f}% | "
        f"min={stats['min_mm']:.0f} mm, median={stats['median_mm']:.0f} mm, "
        f"max={stats['max_mm']:.0f} mm, center={stats['center_mm']:.0f} mm"
    )
    print(
        f"Virtual 2D LiDAR:   {lidar['valid_beams']}/{lidar['total_beams']} beams | "
        f"HFOV={lidar['hfov_deg']:.1f} deg | "
        f"nearest={lidar['nearest_mm']:.0f} mm @ {lidar['nearest_deg']:+.1f} deg"
    )
    print(f"3D Point Cloud:     {points_xyz.shape[0]} points (saved to pointcloud.ply)")
    print(f"Saved outputs to:   {out_dir.resolve()}")
    return 0


def run_live(device: str, out_dir: pathlib.Path, register: bool) -> int:
    """Open interactive 2x2 OpenCV live RGB + Depth + Virtual LiDAR + 3D Point Cloud viewer."""
    win_name = "HP60C RGB-D + Virtual LiDAR + 3D Cloud (r=reg, a/d/w/x/0=3D, s=save, q=quit)"
    cursor_pos = {"pt": None}

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_MOUSEMOVE and 40 <= y < 520:
            cursor_pos["pt"] = (x, y - 40)

    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win_name, 1120, 875)
    cv2.setMouseCallback(win_name, on_mouse)

    proc = open_ffmpeg_stream(device)
    prev_stamp = None
    fps = 0.0
    reg_mode = register
    yaw_deg = 25.0
    pitch_deg = -18.0
    try:
        while True:
            calib, meta, jpeg_bytes, depth_raw = read_composite_frame(proc.stdout)
            if prev_stamp is not None and meta["stamp_us"] > prev_stamp:
                inst_fps = 1e6 / float(meta["stamp_us"] - prev_stamp)
                fps = inst_fps if fps == 0.0 else (0.85 * fps + 0.15 * inst_fps)
            prev_stamp = meta["stamp_us"]

            rgb = decode_rgb(jpeg_bytes)
            raw_depth_mm = decode_depth_mm(depth_raw)
            display_depth_mm = register_depth_to_rgb(raw_depth_mm, calib) if reg_mode else raw_depth_mm

            combined, depth_color, lidar_img, pc_img, lidar, points_xyz, colors_bgr = make_preview(
                rgb,
                display_depth_mm,
                raw_depth_mm,
                calib,
                fps,
                reg_mode,
                yaw_deg=yaw_deg,
                pitch_deg=pitch_deg,
                cursor=cursor_pos["pt"],
            )
            cv2.imshow(win_name, combined)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("r"):
                reg_mode = not reg_mode
            elif key == ord("a"):
                yaw_deg -= 8.0
            elif key == ord("d"):
                yaw_deg += 8.0
            elif key == ord("w"):
                pitch_deg = max(-85.0, pitch_deg - 6.0)
            elif key == ord("x"):
                pitch_deg = min(85.0, pitch_deg + 6.0)
            elif key == ord("0"):
                yaw_deg, pitch_deg = 25.0, -18.0
            elif key == ord("s"):
                stats = compute_depth_stats(display_depth_mm)
                save_outputs(
                    out_dir,
                    rgb,
                    raw_depth_mm,
                    depth_color,
                    lidar_img,
                    pc_img,
                    combined,
                    points_xyz,
                    colors_bgr,
                    calib,
                    {
                        "device": device,
                        "registered": reg_mode,
                        "virtual_lidar": {
                            "valid_beams": lidar["valid_beams"],
                            "total_beams": lidar["total_beams"],
                            "nearest_mm": round(float(lidar["nearest_mm"]), 1),
                            "nearest_deg": round(float(lidar["nearest_deg"]), 2),
                        },
                        "pointcloud_points": int(points_xyz.shape[0]),
                        **{k: round(v, 2) for k, v in stats.items()},
                    },
                )
                print(f"[Saved snapshot + pointcloud.ply to {out_dir.resolve()}]")
    finally:
        stop_ffmpeg_stream(proc)
        cv2.destroyAllWindows()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="HP60C RGB-D, Virtual 2D LiDAR & 3D Point Cloud tool")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--snapshot", type=pathlib.Path, help="Capture frames and save diagnostic outputs to directory")
    mode.add_argument("--live", action="store_true", help="Open live interactive 4-panel viewer window")
    parser.add_argument("--device", default=DEFAULT_DEVICE, help="DirectShow camera name (default: ASJ ZNX_NVT)")
    parser.add_argument("--frames", type=int, default=20, help="Number of frames to capture in --snapshot mode")
    parser.add_argument("--out", type=pathlib.Path, default=pathlib.Path("hp60c_pc_test/output"), help="Snapshot directory in --live mode")
    parser.add_argument("--register", action="store_true", help="Project depth into RGB camera frame")
    args = parser.parse_args()

    if args.snapshot is not None:
        return run_snapshot(args.device, args.snapshot, max(args.frames, 1), args.register)
    return run_live(args.device, args.out, args.register)


if __name__ == "__main__":
    raise SystemExit(main())
