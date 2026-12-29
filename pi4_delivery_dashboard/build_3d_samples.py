# -*- coding: utf-8 -*-
"""Build all 3 realistic HP60C + LD19 map samples from real captured .npz bundles:
  1. Dense Colored 3D Point Cloud (room_dense_3d.ply + iso/top previews + Web/Canvas JSON)
  2. 1.5 cm/px 2D Orthophoto Mosaic + Street-View photo pins & 4x2 contact sheet
  3. 3D Gaussian Splatting / NeRF Dataset (images/, transforms.json, sparse_pc.ply + frustum preview)
"""
import argparse
import glob
import json
import math
import os
import shutil

import cv2
import numpy as np

HP60C_FWD_OFFSET = 0.25


def write_ply_ascii(path, xyz, rgb):
    """Write standard ASCII PLY (x, y, z, red, green, blue)."""
    n = int(xyz.shape[0])
    with open(path, "w", encoding="ascii") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {n}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write("end_header\n")
        for i in range(n):
            f.write(
                f"{xyz[i, 0]:.4f} {xyz[i, 1]:.4f} {xyz[i, 2]:.4f} "
                f"{int(rgb[i, 0])} {int(rgb[i, 1])} {int(rgb[i, 2])}\n"
            )


def voxel_average(xyz, bgr, voxel_m=0.025):
    """Quantize 3D points into voxel grid and average position & color per voxel."""
    q = np.floor(xyz / voxel_m).astype(np.int64)
    # Shift keys to non-negative & pack into single int64 key
    qmin = q.min(axis=0)
    qs = q - qmin
    span = qs.max(axis=0) + 1
    keys = (qs[:, 0] * int(span[1]) + qs[:, 1]) * int(span[2]) + qs[:, 2]
    uniq, inv = np.unique(keys, return_inverse=True)
    m = uniq.size
    cnt = np.bincount(inv, minlength=m).astype(np.float32)[:, None]
    out_xyz = np.zeros((m, 3), dtype=np.float32)
    out_bgr = np.zeros((m, 3), dtype=np.float32)
    for k in range(3):
        out_xyz[:, k] = np.bincount(inv, weights=xyz[:, k], minlength=m)
        out_bgr[:, k] = np.bincount(inv, weights=bgr[:, k], minlength=m)
    out_xyz /= np.maximum(1.0, cnt)
    out_bgr = np.clip(out_bgr / np.maximum(1.0, cnt), 0, 255).astype(np.uint8)
    return out_xyz, out_bgr


def render_point_cloud_view(
    xyz, bgr, out_path, title, subtitle="",
    w=960, h=720, yaw_deg=38.0, pitch_deg=26.0, fov_scale=1.0, pt_r=2,
    frustums=None, lidar_xyz=None,
):
    """Fast perspective 3D renderer with depth-sorting, floor grid, and optional camera frustums."""
    img = np.full((h, w, 3), (20, 16, 12), dtype=np.uint8)
    # Slight vertical gradient backdrop
    grad = np.linspace(0, 16, h, dtype=np.uint8)[:, None, None]
    img = np.clip(img.astype(np.int16) + grad, 0, 255).astype(np.uint8)

    center = np.array([
        float(np.median(xyz[:, 0])),
        float(np.median(xyz[:, 1])),
        float(np.clip(np.percentile(xyz[:, 2], 45), 0.15, 0.85)),
    ], dtype=np.float32)
    rad = float(max(1.2, np.percentile(np.linalg.norm(xyz[:, :2] - center[:2], axis=1), 95)))
    cam_dist = max(3.6, rad * 2.15)

    yr = math.radians(yaw_deg)
    pr = math.radians(pitch_deg)
    cam_off = np.array([
        cam_dist * math.cos(pr) * math.sin(yr),
        -cam_dist * math.cos(pr) * math.cos(yr),
        cam_dist * math.sin(pr),
    ], dtype=np.float32)
    cam_pos = center + cam_off
    fwd = center - cam_pos
    fwd /= max(1e-6, np.linalg.norm(fwd))
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0], dtype=np.float32))
    rn = np.linalg.norm(right)
    if rn < 1e-4:
        right = np.array([1.0, 0.0, 0.0], dtype=np.float32)
    else:
        right /= rn
    up = np.cross(right, fwd)
    f_px = (min(w, h) * 0.92) * fov_scale

    def project(pts):
        rel = pts - cam_pos
        cx = rel @ right
        cy = rel @ up
        cz = rel @ fwd
        ok = cz > 0.15
        u = (w * 0.5) + (cx / np.maximum(0.15, cz)) * f_px
        v = (h * 0.53) - (cy / np.maximum(0.15, cz)) * f_px
        return u, v, cz, ok

    # Floor grid at z=0
    gx0 = math.floor(float(xyz[:, 0].min()) - 0.5)
    gx1 = math.ceil(float(xyz[:, 0].max()) + 0.5)
    gy0 = math.floor(float(xyz[:, 1].min()) - 0.5)
    gy1 = math.ceil(float(xyz[:, 1].max()) + 0.5)
    gstep = 0.5 if max(gx1 - gx0, gy1 - gy0) <= 6.0 else 1.0
    gv = gx0
    while gv <= gx1 + 1e-3:
        p = np.array([[gv, gy0, 0.0], [gv, gy1, 0.0]], dtype=np.float32)
        u, v, _, ok = project(p)
        if np.all(ok):
            cv2.line(img, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (42, 48, 56), 1, cv2.LINE_AA)
        gv += gstep
    gv = gy0
    while gv <= gy1 + 1e-3:
        p = np.array([[gx0, gv, 0.0], [gx1, gv, 0.0]], dtype=np.float32)
        u, v, _, ok = project(p)
        if np.all(ok):
            cv2.line(img, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (42, 48, 56), 1, cv2.LINE_AA)
        gv += gstep

    # Optional LD19 green laser points at z=0.42
    if lidar_xyz is not None and len(lidar_xyz) > 0:
        lu, lv, _, lok = project(lidar_xyz)
        for ix, iy in zip(lu[lok].astype(np.int32), lv[lok].astype(np.int32)):
            if 0 <= ix < w and 0 <= iy < h:
                cv2.circle(img, (int(ix), int(iy)), 2, (95, 245, 125), -1)

    # Depth-sorted colored 3D points (far -> near)
    u, v, cz, ok = project(xyz)
    u, v, cz, col = u[ok], v[ok], cz[ok], bgr[ok]
    in_b = (u >= -4) & (u < w + 4) & (v >= -4) & (v < h + 4)
    u, v, cz, col = u[in_b], v[in_b], cz[in_b], col[in_b]
    order = np.argsort(cz)[::-1]
    u = np.rint(u[order]).astype(np.int32)
    v = np.rint(v[order]).astype(np.int32)
    col = col[order]
    if pt_r <= 1:
        okp = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        img[v[okp], u[okp]] = col[okp]
    else:
        r = int(pt_r)
        for ix, iy, cc in zip(u.tolist(), v.tolist(), col.tolist()):
            if r <= ix < w - r and r <= iy < h - r:
                img[iy - r:iy + r, ix - r:ix + r] = cc

    # Optional camera frustums
    if frustums:
        for idx, (cpos, corners, label) in enumerate(frustums, 1):
            allp = np.vstack([cpos[None, :], corners])
            fu, fv, _, fok = project(allp)
            if not np.all(fok):
                continue
            pts_i = [(int(fu[k]), int(fv[k])) for k in range(5)]
            col_f = (248, 189, 56) if idx % 2 else (94, 210, 255)
            for k in range(1, 5):
                cv2.line(img, pts_i[0], pts_i[k], col_f, 2, cv2.LINE_AA)
            for k in range(1, 5):
                kn = 1 + (k % 4)
                cv2.line(img, pts_i[k], pts_i[kn], col_f, 2, cv2.LINE_AA)
            cv2.circle(img, pts_i[0], 5, (75, 240, 120), -1, cv2.LINE_AA)
            cv2.putText(img, label, (pts_i[0][0] + 8, pts_i[0][1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, label, (pts_i[0][0] + 8, pts_i[0][1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 250, 255), 1, cv2.LINE_AA)

    # HUD bar
    cv2.rectangle(img, (12, 12), (w - 12, 62), (10, 14, 22), -1)
    cv2.rectangle(img, (12, 12), (w - 12, 62), (248, 189, 56), 1)
    cv2.putText(img, title, (24, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (240, 248, 255), 2, cv2.LINE_AA)
    if subtitle:
        cv2.putText(img, subtitle, (24, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (170, 200, 225), 1, cv2.LINE_AA)

    cv2.imwrite(out_path, img, [cv2.IMWRITE_JPEG_QUALITY, 90])


def build_orthophoto(frames, all_xyz, all_bgr, lidar_xy, out_path, res=0.015):
    """Build 1.5 cm/px top-down colored orthophoto mosaic + Street-View camera pins."""
    low = all_xyz[:, 2] <= 0.90
    px_y = all_xyz[low]
    p_bgr = all_bgr[low]

    x_min = min(float(px_y[:, 0].min()), float(lidar_xy[:, 0].min()) if len(lidar_xy) else 0.0) - 0.5
    x_max = max(float(px_y[:, 0].max()), float(lidar_xy[:, 0].max()) if len(lidar_xy) else 0.0) + 0.5
    y_min = min(float(px_y[:, 1].min()), float(lidar_xy[:, 1].min()) if len(lidar_xy) else 0.0) - 0.5
    y_max = max(float(px_y[:, 1].max()), float(lidar_xy[:, 1].max()) if len(lidar_xy) else 0.0) + 0.5
    # Crop reasonably around colored region (+1.2m margin) so floor mosaic is large and sharp
    x_min = max(x_min, float(px_y[:, 0].min()) - 0.9)
    x_max = min(x_max, float(px_y[:, 0].max()) + 0.9)
    y_min = max(y_min, float(px_y[:, 1].min()) - 0.9)
    y_max = min(y_max, float(px_y[:, 1].max()) + 0.9)

    gw = max(320, min(1400, int(math.ceil((x_max - x_min) / res))))
    gh = max(320, min(1400, int(math.ceil((y_max - y_min) / res))))

    canvas = np.full((gh, gw, 3), (22, 26, 32), dtype=np.uint8)
    valid_m = np.zeros((gh, gw), dtype=np.uint8)

    # Sort low -> high so low objects/tables naturally sit on top of floor texture
    order = np.argsort(px_y[:, 2])
    px_y = px_y[order]
    p_bgr = p_bgr[order]
    cc = np.rint((px_y[:, 0] - x_min) / res).astype(np.int32)
    rr = np.rint((y_max - px_y[:, 1]) / res).astype(np.int32)
    ok = (cc >= 0) & (cc < gw) & (rr >= 0) & (rr < gh)
    canvas[rr[ok], cc[ok]] = p_bgr[ok]
    valid_m[rr[ok], cc[ok]] = 255

    # Gentle hole-fill for small gaps inside dense mosaic
    k = np.ones((3, 3), np.uint8)
    dil = cv2.dilate(canvas, k)
    dil_m = cv2.dilate(valid_m, k)
    fill_m = (valid_m == 0) & (dil_m > 0)
    canvas[fill_m] = dil[fill_m]
    valid_m[fill_m] = 255

    # Upscale nicely to min 900px width for crisp labels
    scale_out = max(1.0, 960.0 / max(gw, gh))
    ow, oh = int(round(gw * scale_out)), int(round(gh * scale_out))
    out = cv2.resize(canvas, (ow, oh), interpolation=cv2.INTER_NEAREST)

    def to_px(wx, wy):
        return (
            int(round((wx - x_min) / res * scale_out)),
            int(round((y_max - wy) / res * scale_out)),
        )

    # Subtle 1m grid
    for gx in range(int(math.floor(x_min)), int(math.ceil(x_max)) + 1):
        cv2.line(out, to_px(gx, y_min), to_px(gx, y_max), (48, 56, 66), 1)
    for gy in range(int(math.floor(y_min)), int(math.ceil(y_max)) + 1):
        cv2.line(out, to_px(x_min, gy), to_px(x_max, gy), (48, 56, 66), 1)

    # Overlay crisp LD19 wall points (white/cyan dots)
    if len(lidar_xy) > 0:
        for wx, wy in lidar_xy:
            ix, iy = to_px(float(wx), float(wy))
            if 0 <= ix < ow and 0 <= iy < oh:
                cv2.circle(out, (ix, iy), 2, (235, 248, 255), -1)

    # Draw Street-View viewing cones & numbered pins
    for idx, fr in enumerate(frames, 1):
        p = fr["meta"]["pose"]
        th = math.radians(float(p["deg"]))
        rx, ry = float(p["x"]), float(p["y"])
        cx_w = rx + HP60C_FWD_OFFSET * math.sin(th)
        cy_w = ry + HP60C_FWD_OFFSET * math.cos(th)
        p0 = to_px(cx_w, cy_w)
        ang_l = th - math.radians(31.0)
        ang_r = th + math.radians(31.0)
        pl = to_px(cx_w + 1.35 * math.sin(ang_l), cy_w + 1.35 * math.cos(ang_l))
        pr_ = to_px(cx_w + 1.35 * math.sin(ang_r), cy_w + 1.35 * math.cos(ang_r))
        ov = out.copy()
        cv2.fillPoly(ov, [np.asarray([p0, pl, pr_], dtype=np.int32)], (248, 189, 56))
        cv2.addWeighted(ov, 0.14, out, 0.86, 0, out)
        cv2.line(out, p0, pl, (248, 189, 56), 1, cv2.LINE_AA)
        cv2.line(out, p0, pr_, (248, 189, 56), 1, cv2.LINE_AA)

    # Pins drawn on top
    for idx, fr in enumerate(frames, 1):
        p = fr["meta"]["pose"]
        th = math.radians(float(p["deg"]))
        cx_w = float(p["x"]) + 0.60 * math.sin(th)
        cy_w = float(p["y"]) + 0.60 * math.cos(th)
        px_i, py_i = to_px(cx_w, cy_w)
        cv2.circle(out, (px_i, py_i), 13, (12, 18, 28), -1, cv2.LINE_AA)
        cv2.circle(out, (px_i, py_i), 11, (34, 197, 94), 2, cv2.LINE_AA)
        cv2.putText(out, str(idx), (px_i - 5, py_i + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 2, cv2.LINE_AA)

    cv2.rectangle(out, (12, 12), (ow - 12, 60), (10, 14, 22), -1)
    cv2.rectangle(out, (12, 12), (ow - 12, 60), (34, 197, 94), 1)
    cv2.putText(out, "TIZIM 2: 2D Foto-Xarita (Ortofoto 1.5 sm/px) + Street-View", (22, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (240, 248, 255), 2, cv2.LINE_AA)
    cv2.putText(out, f"{len(frames)} real HP60C kadr · Yashil #1..#{len(frames)} foto-nuqtalar · Oq nuqtalar = LD19 12m devor", (22, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (175, 220, 195), 1, cv2.LINE_AA)
    cv2.imwrite(out_path, out, [cv2.IMWRITE_JPEG_QUALITY, 90])


def build_streetview_sheet(frames, out_path, thumbs_dir):
    os.makedirs(thumbs_dir, exist_ok=True)
    tw, th = 320, 240
    sheet = np.full((th * 2, tw * 4, 3), (12, 16, 22), dtype=np.uint8)
    for i, fr in enumerate(frames[:8]):
        bgr = fr["bgr"]
        thumb = cv2.resize(bgr, (tw, th), interpolation=cv2.INTER_AREA)
        p = fr["meta"]["pose"]
        lbl = f"#{i+1} | {p['deg']:.0f} deg | x={p['x']:.2f} y={p['y']:.2f} | q={fr['meta']['match_q']:.2f}"
        cv2.imwrite(os.path.join(thumbs_dir, f"sv_{i+1:02d}.jpg"), thumb, [cv2.IMWRITE_JPEG_QUALITY, 84])
        ov = thumb.copy()
        cv2.rectangle(ov, (0, th - 28), (tw, th), (10, 14, 22), -1)
        cv2.addWeighted(ov, 0.72, thumb, 0.28, 0, thumb)
        cv2.putText(thumb, lbl, (8, th - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (235, 250, 245), 1, cv2.LINE_AA)
        cv2.circle(thumb, (22, 22), 14, (12, 18, 28), -1, cv2.LINE_AA)
        cv2.circle(thumb, (22, 22), 12, (34, 197, 94), 2, cv2.LINE_AA)
        cv2.putText(thumb, str(i + 1), (17, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 2, cv2.LINE_AA)
        r_i, c_i = i // 4, i % 4
        sheet[r_i * th:(r_i + 1) * th, c_i * tw:(c_i + 1) * tw] = thumb
    cv2.imwrite(out_path, sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])


def build_c2w_matrix(px, py, th_rad, cam_h, pitch_deg=0.0):
    """Build verified orthonormal 4x4 c2w matrix (OpenGL/Nerfstudio: +X right, +Y up, -Z forward)."""
    right = np.array([math.cos(th_rad), -math.sin(th_rad), 0.0], dtype=np.float64)
    fwd = np.array([math.sin(th_rad), math.cos(th_rad), 0.0], dtype=np.float64)
    up0 = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    # Apply camera pitch around right axis
    a = math.radians(-pitch_deg)
    fwd_p = fwd * math.cos(a) + up0 * math.sin(a)
    fwd_p /= np.linalg.norm(fwd_p)
    cam_z = -fwd_p                       # OpenGL looks along -Z
    cam_x = right / np.linalg.norm(right)
    cam_y = np.cross(cam_z, cam_x)
    cam_y /= np.linalg.norm(cam_y)
    R = np.column_stack([cam_x, cam_y, cam_z])
    det = float(np.linalg.det(R))
    assert abs(det - 1.0) < 1e-4, f"Non-orthonormal rotation det={det}"
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [px + HP60C_FWD_OFFSET * math.sin(th_rad), py + HP60C_FWD_OFFSET * math.cos(th_rad), cam_h]
    return T, det


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw-dir", default=r"d:\antigravity\ROS2\samples_3d\raw")
    ap.add_argument("--out-dir", default=r"d:\antigravity\ROS2\samples_3d")
    ap.add_argument("--artifact-dir", default=r"C:\Users\MSI\.gemini\antigravity\brain\ccfe9d51-2667-4678-b7d5-edd6eee09b0f")
    args = ap.parse_args()

    paths = sorted(glob.glob(os.path.join(args.raw_dir, "frame_*.npz")))
    assert paths, f"No frames found in {args.raw_dir}"

    frames = []
    xyz_list, bgr_list, lidar_list = [], [], []
    for p in paths:
        d = np.load(p)
        meta = json.loads(str(d["meta_json"]))
        bgr = cv2.imdecode(d["rgb_jpg"], cv2.IMREAD_COLOR)
        pts7 = d["pts7"].astype(np.float32)
        pose = meta["pose"]
        px, py, th = float(pose["x"]), float(pose["y"]), math.radians(float(pose["deg"]))
        ct, st = math.cos(th), math.sin(th)

        if pts7.size > 0:
            rx = pts7[:, 0]
            rfwd = pts7[:, 1] + HP60C_FWD_OFFSET
            rh = pts7[:, 2]
            wx = px + rx * ct + rfwd * st
            wy = py - rx * st + rfwd * ct
            xyz_list.append(np.stack([wx, wy, rh], axis=1))
            bgr_list.append(np.clip(pts7[:, 4:7], 0, 255).astype(np.float32))

        la = d["lidar_ang"].astype(np.float32)
        ld = d["lidar_dist"].astype(np.float32)
        lok = np.isfinite(ld) & (ld >= 0.15) & (ld <= 11.8)
        if np.any(lok):
            lx = ld[lok] * np.sin(la[lok])
            ly = ld[lok] * np.cos(la[lok])
            lwx = px + lx * ct + ly * st
            lwy = py - lx * st + ly * ct
            lidar_list.append(np.stack([lwx, lwy], axis=1))

        frames.append({"path": p, "meta": meta, "bgr": bgr, "pts_count": int(pts7.shape[0])})

    raw_xyz = np.vstack(xyz_list)
    raw_bgr = np.vstack(bgr_list)
    lidar_xy = np.vstack(lidar_list) if lidar_list else np.empty((0, 2), dtype=np.float32)
    lidar_xyz = np.hstack([lidar_xy, np.full((len(lidar_xy), 1), 0.42, dtype=np.float32)]) if len(lidar_xy) else None

    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.artifact_dir, exist_ok=True)

    # ---- SYSTEM 1: Dense Colored 3D Point Cloud (.ply + previews + interactive JSON)
    vox_xyz, vox_bgr = voxel_average(raw_xyz, raw_bgr, voxel_m=0.025)
    vox_rgb = vox_bgr[:, ::-1]
    ply_path = os.path.join(args.out_dir, "room_dense_3d.ply")
    write_ply_ascii(ply_path, vox_xyz, vox_rgb)

    iso_path = os.path.join(args.out_dir, "sample1_dense_3d_iso.jpg")
    top_path = os.path.join(args.out_dir, "sample1_dense_3d_top.jpg")
    render_point_cloud_view(
        vox_xyz, vox_bgr, iso_path,
        title="TIZIM 1: Zich Rangli 3D Bulut (HP60C + LD19)",
        subtitle=f"{len(raw_xyz):,} xom nuqta -> {len(vox_xyz):,} ta 2.5 sm voksel · {len(frames)} kadr · room_dense_3d.ply",
        yaw_deg=118.0, pitch_deg=24.0, fov_scale=1.12, pt_r=2, lidar_xyz=lidar_xyz,
    )
    render_point_cloud_view(
        vox_xyz, vox_bgr, top_path,
        title="TIZIM 1: Zich Rangli 3D Bulut — Yuqoridan Ko'rinish",
        subtitle=f"{len(vox_xyz):,} nuqta · Yashil chiziq = LD19 12m devorlar",
        yaw_deg=0.0, pitch_deg=82.0, fov_scale=1.05, pt_r=2, lidar_xyz=lidar_xyz,
    )

    # Compact interactive preview JSON (~10k points centered on median)
    n_prev = min(11000, len(vox_xyz))
    idx_p = np.linspace(0, len(vox_xyz) - 1, n_prev, dtype=np.int32)
    c_mid = np.array([float(np.median(vox_xyz[:, 0])), float(np.median(vox_xyz[:, 1])), 0.0], dtype=np.float32)
    prev_pts = [
        [
            round(float(vox_xyz[i, 0] - c_mid[0]), 2),
            round(float(vox_xyz[i, 1] - c_mid[1]), 2),
            round(float(vox_xyz[i, 2]), 2),
            int(vox_rgb[i, 0]), int(vox_rgb[i, 1]), int(vox_rgb[i, 2]),
        ]
        for i in idx_p
    ]
    prev_json_path = os.path.join(args.out_dir, "points_preview.json")
    with open(prev_json_path, "w", encoding="utf-8") as f:
        json.dump(prev_pts, f, separators=(",", ":"))

    # ---- SYSTEM 2: 2D Orthophoto + Street-View grid
    ortho_path = os.path.join(args.out_dir, "sample2_orthophoto.jpg")
    sv_grid_path = os.path.join(args.out_dir, "sample2_streetview_grid.jpg")
    thumbs_dir = os.path.join(args.out_dir, "thumbs")
    build_orthophoto(frames, vox_xyz, vox_bgr, lidar_xy, ortho_path, res=0.015)
    build_streetview_sheet(frames, sv_grid_path, thumbs_dir)

    # ---- SYSTEM 3: Nerfstudio / 3D Gaussian Splatting Dataset
    gs_dir = os.path.join(args.out_dir, "gs_dataset")
    gs_img_dir = os.path.join(gs_dir, "images")
    os.makedirs(gs_img_dir, exist_ok=True)
    seed_n = min(10000, len(vox_xyz))
    idx_s = np.linspace(0, len(vox_xyz) - 1, seed_n, dtype=np.int32)
    sparse_ply_path = os.path.join(gs_dir, "sparse_pc.ply")
    write_ply_ascii(sparse_ply_path, vox_xyz[idx_s], vox_rgb[idx_s])

    first_meta = frames[0]["meta"]
    w_img, h_img = int(first_meta["img_w"]), int(first_meta["img_h"])
    fl = float(first_meta.get("color_fx") or 590.0)
    ns_frames = []
    frustums = []
    dets = []
    for i, fr in enumerate(frames, 1):
        fname = f"frame_{i:04d}.jpg"
        cv2.imwrite(os.path.join(gs_img_dir, fname), fr["bgr"], [cv2.IMWRITE_JPEG_QUALITY, 92])
        p = fr["meta"]["pose"]
        th_rad = math.radians(float(p["deg"]))
        T, det = build_c2w_matrix(float(p["x"]), float(p["y"]), th_rad, float(fr["meta"].get("height") or 0.11), float(fr["meta"].get("pitch") or 0.0))
        dets.append(det)
        ns_frames.append({
            "file_path": f"images/{fname}",
            "transform_matrix": [[round(float(v), 6) for v in row] for row in T.tolist()],
            "pose_slam": p,
            "match_q": fr["meta"]["match_q"],
        })
        # Frustum geometry for visual preview
        cpos = T[:3, 3].astype(np.float32)
        R = T[:3, :3].astype(np.float32)
        fd = 0.55
        fh, fw = 0.24, 0.32
        local_corners = np.array([
            [-fw,  fh, -fd],
            [ fw,  fh, -fd],
            [ fw, -fh, -fd],
            [-fw, -fh, -fd],
        ], dtype=np.float32)
        world_corners = (local_corners @ R.T) + cpos[None, :]
        frustums.append((cpos, world_corners, f"C{i}"))

    transforms = {
        "camera_model": "OPENCV",
        "w": w_img,
        "h": h_img,
        "fl_x": round(fl, 3),
        "fl_y": round(fl, 3),
        "cx": round(w_img * 0.5, 2),
        "cy": round(h_img * 0.5, 2),
        "k1": 0.0,
        "k2": 0.0,
        "p1": 0.0,
        "p2": 0.0,
        "ply_file_path": "sparse_pc.ply",
        "frames": ns_frames,
    }
    tf_path = os.path.join(gs_dir, "transforms.json")
    with open(tf_path, "w", encoding="utf-8") as f:
        json.dump(transforms, f, indent=2)

    gs_prev_path = os.path.join(args.out_dir, "sample3_gs_dataset.jpg")
    render_point_cloud_view(
        vox_xyz[idx_s], vox_bgr[idx_s], gs_prev_path,
        title="TIZIM 3: 3DGS / NeRF Dataset (Nerfstudio · RTX 2050 4GB)",
        subtitle=f"{len(frames)} kadr (C1..C8) · det(R)={min(dets):.4f}..{max(dets):.4f} · {seed_n:,} seed nuqta · transforms.json",
        yaw_deg=118.0, pitch_deg=30.0, fov_scale=1.18, pt_r=1, frustums=frustums,
    )

    # Copy previews to artifact directory
    for src in (iso_path, top_path, ortho_path, sv_grid_path, gs_prev_path):
        shutil.copy2(src, os.path.join(args.artifact_dir, os.path.basename(src)))

    summary = {
        "frames": len(frames),
        "raw_points": int(len(raw_xyz)),
        "voxel_points_2_5cm": int(len(vox_xyz)),
        "preview_points": int(n_prev),
        "seed_points": int(seed_n),
        "ply_bytes": os.path.getsize(ply_path),
        "sparse_ply_bytes": os.path.getsize(sparse_ply_path),
        "det_min": round(min(dets), 6),
        "det_max": round(max(dets), 6),
        "fl": round(fl, 2),
        "img_size": [w_img, h_img],
        "yaw_span_deg": [round(frames[0]["meta"]["pose"]["deg"], 1), round(frames[-1]["meta"]["pose"]["deg"], 1)],
        "q_range": [round(min(f["meta"]["match_q"] for f in frames), 3), round(max(f["meta"]["match_q"] for f in frames), 3)],
        "files": {
            "ply": ply_path,
            "ortho": ortho_path,
            "sv_grid": sv_grid_path,
            "transforms": tf_path,
            "sparse_ply": sparse_ply_path,
            "gs_preview": gs_prev_path,
            "points_preview": prev_json_path,
        },
    }
    with open(os.path.join(args.out_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
