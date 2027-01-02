# -*- coding: utf-8 -*-
"""DeepFleet Graph-Floor (GF) — Fazoviy-vaqt GNN + Temporal Attention moduli.

Sof NumPy + OpenCV (PyTorch siz, Pi 4 ARM64 da <10 ms xulosa):
  1. Topologik Pol Grafi: SLAM xaritasidan tor joylar (bottleneck), xona markazlari
     va tashish nuqtalarini (50x50 sm robot uchun xavfsiz qirralar bilan) ajratadi.
  2. Multi-Head Temporal Self-Attention: T=12 qadamlik tarix bo'yicha vaqtinchalik
     tirbandlik va takrorlanuvchi to'siqlarni aniqlaydi.
  3. 2-Hop Edge-Aware Spatial GAT (GNN): Xavf va tirbandlikni ulangan yo'laklar
     bo'ylab 1-2 qadam oldindan qo'shni tugunlarga tarqatadi.
  4. Onlayn O'z-o'zini O'qitish (BCE SGD): Real to'siq/kutish va silliq o'tishlardan
     to'g'ridan-to'g'ri vaznlarni moslashtiradi va diskka atomik saqlaydi.
  5. Fleet / Peer Robot Muvofiqlashtirish: Boshqa robotlarning joriy o'rni va maqsad
     yo'lagini hisobga olib xavf-vaznli A* marshrut beradi.
"""
import heapq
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

GRID_SIZE = 2000
RES = 0.05
ORIGIN = GRID_SIZE // 2
INFLATE_M = 0.38

T_WINDOW = 12
D_IN = 8          # [clearance_norm, bottleneck, degree_norm, ego_occ, peer_occ, dyn_obs, block_ema, speed_drop]
D_HID = 16
N_HEADS = 2
D_HEAD = D_HID // N_HEADS
MAX_NODES = 320
PEER_TTL_S = 10.0


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def _world_to_cell(wx, wy):
    return int(round(ORIGIN + wx / RES)), int(round(ORIGIN - wy / RES))


def _cell_to_world(c, r):
    return (c - ORIGIN) * RES, (ORIGIN - r) * RES


def _sigmoid(x):
    xc = np.clip(x, -20.0, 20.0)
    return 1.0 / (1.0 + np.exp(-xc))


def _layer_norm(x, eps=1e-5):
    m = x.mean(axis=-1, keepdims=True)
    v = ((x - m) ** 2).mean(axis=-1, keepdims=True)
    return (x - m) / np.sqrt(v + eps)


def _softmax_rows(logits):
    mx = logits.max(axis=-1, keepdims=True)
    ex = np.exp(np.clip(logits - mx, -30.0, 30.0))
    return ex / np.maximum(1e-9, ex.sum(axis=-1, keepdims=True))


def _segment_softmax(logits, dst, n_nodes):
    """Per-destination softmax over edge array logits of shape (E,)."""
    if logits.size == 0:
        return logits
    max_per = np.full(n_nodes, -1e9, dtype=np.float32)
    np.maximum.at(max_per, dst, logits)
    ex = np.exp(np.clip(logits - max_per[dst], -30.0, 30.0))
    sum_per = np.zeros(n_nodes, dtype=np.float32)
    np.add.at(sum_per, dst, ex)
    return ex / np.maximum(1e-9, sum_per[dst])


def _default_line_clear(inflated, c0, r0, c1, r1):
    n = max(abs(c1 - c0), abs(r1 - r0)) + 1
    cs = np.clip(np.rint(np.linspace(c0, c1, n)).astype(np.int32), 0, GRID_SIZE - 1)
    rs = np.clip(np.rint(np.linspace(r0, r1, n)).astype(np.int32), 0, GRID_SIZE - 1)
    return bool(np.all(inflated[rs, cs] == 0))


class GraphFloorEngine:
    """Thread-safe Spatial-Temporal Graph-Floor engine for large-area SLAM routing."""

    def __init__(self, save_path=None, enabled=True, show_overlay=True, risk_weight=2.0):
        self.save_path = save_path
        self.lock = threading.Lock()

        self.enabled = bool(enabled)
        self.show_overlay = bool(show_overlay)
        self.risk_weight = round(float(_clamp(risk_weight, 0.0, 4.0)), 2)

        # Graph structure
        self.nodes_xy = np.empty((0, 2), dtype=np.float32)
        self.nodes_clr = np.empty(0, dtype=np.float32)
        self.nodes_bn = np.empty(0, dtype=np.float32)
        self.nodes_wp = np.empty(0, dtype=np.float32)
        self.nodes_deg = np.empty(0, dtype=np.float32)
        self.edge_src = np.empty(0, dtype=np.int32)
        self.edge_dst = np.empty(0, dtype=np.int32)
        self.edge_len = np.empty(0, dtype=np.float32)
        self.edge_clr = np.empty(0, dtype=np.float32)
        self.edge_feat = np.empty((0, 2), dtype=np.float32)
        self.adj = []

        # Temporal window & dynamic memory
        self._hist = np.zeros((T_WINDOW, 0, D_IN), dtype=np.float32)
        self._hist_len = 0
        self._hotspot_ema = np.empty(0, dtype=np.float32)
        self._dyn_ema = np.empty(0, dtype=np.float32)
        self._speed_drop = np.empty(0, dtype=np.float32)
        self._node_risk = np.empty(0, dtype=np.float32)
        self._node_speed = np.empty(0, dtype=np.float32)
        self._node_peer = np.empty(0, dtype=np.float32)
        self._last_obs = np.empty((0, D_IN), dtype=np.float32)
        self._last_h_spatial = np.empty((0, D_HID), dtype=np.float32)

        # Fleet peer robots: id -> {x, y, vx, vy, target_x, target_y, ts}
        self._peers = {}
        self._last_ego_xy = None
        self._last_build_t = 0.0
        self._last_infer_ms = 0.0
        self._last_build_ms = 0.0
        self._steps = 0
        self._train_updates = 0
        self._last_loss = 0.0
        self._last_event = "Tayyor"
        self._graph_ver = 0
        self._stride_m = 1.2

        self._init_weights()

    def _init_weights(self):
        rng = np.random.RandomState(42)
        sc = 0.14
        # Input projection + Multi-Head Temporal Attention
        self.W_in = (rng.randn(D_IN, D_HID) * sc).astype(np.float32)
        # Physically meaningful inductive bias into hidden channels
        self.W_in[1, 0] = 0.55   # bottleneck
        self.W_in[4, 1] = 0.85   # peer_occ
        self.W_in[5, 2] = 0.90   # dyn_obs
        self.W_in[6, 3] = 0.80   # block_ema
        self.W_in[7, 4] = 0.65   # speed_drop
        self.W_in[0, 5] = -0.35  # clearance (wider = safer)

        self.W_q = (rng.randn(D_HID, D_HID) * sc + np.eye(D_HID) * 0.45).astype(np.float32)
        self.W_k = (rng.randn(D_HID, D_HID) * sc + np.eye(D_HID) * 0.45).astype(np.float32)
        self.W_v = (rng.randn(D_HID, D_HID) * sc + np.eye(D_HID) * 0.65).astype(np.float32)
        # Recency bias across temporal positions (index T-1 is newest)
        pos = np.arange(T_WINDOW, dtype=np.float32)
        self._recency_bias = ((pos - (T_WINDOW - 1)) * 0.14).astype(np.float32)

        # 2-Hop Edge-Aware Spatial GAT weights
        self.W_att_s = []
        self.W_att_d = []
        self.w_edge = []
        self.W_msg = []
        for hop in range(2):
            ws = (rng.randn(D_HID) * 0.15).astype(np.float32)
            wd = (rng.randn(D_HID) * 0.15).astype(np.float32)
            ws[1:5] = 0.55
            wd[0:2] = 0.20
            we = np.array([0.85, -0.30], dtype=np.float32)  # short edge = stronger wave, wide = softer
            wm = (rng.randn(D_HID, D_HID) * 0.08 + np.eye(D_HID) * (0.58 if hop == 0 else 0.42)).astype(np.float32)
            self.W_att_s.append(ws)
            self.W_att_d.append(wd)
            self.w_edge.append(we)
            self.W_msg.append(wm)

        # Readout head + direct skip calibration (clear corridor stays low ~0.08-0.15, hotspot hits ~0.88-0.98)
        self.w_out = (rng.randn(D_HID) * 0.05).astype(np.float32)
        self.w_out[0] = 0.18
        self.w_out[1] = 0.32
        self.w_out[2] = 0.36
        self.w_out[3] = 0.30
        self.w_out[4] = 0.22
        self.w_out[5] = -0.15
        self.b_out = np.float32(-2.45)
        # Direct interpretable feature shortcut [clr, bn, deg, ego, peer, dyn, block_ema, speed_drop]
        self.w_direct = np.array([-0.65, 0.90, 0.05, 0.0, 2.80, 3.00, 2.30, 1.10], dtype=np.float32)

    def reset_learning(self):
        with self.lock:
            self._init_weights()
            if self._hotspot_ema.size > 0:
                self._hotspot_ema.fill(0.0)
                self._dyn_ema.fill(0.0)
                self._speed_drop.fill(0.0)
            self._train_updates = 0
            self._last_loss = 0.0
            self._last_event = "O'rganish tozalandi"
            if self.nodes_xy.shape[0] > 0:
                self._forward_locked()

    def set_config(self, enabled=None, show_overlay=None, risk_weight=None):
        with self.lock:
            if enabled is not None:
                self.enabled = bool(enabled)
            if show_overlay is not None:
                self.show_overlay = bool(show_overlay)
            if risk_weight is not None:
                self.risk_weight = round(float(_clamp(float(risk_weight), 0.0, 4.0)), 2)
        if self.save_path:
            try:
                self.save()
            except Exception:
                pass

    # ------------------------------------------------------------ graph construction
    def _build_costmap_fallback(self, log_odds_2d, obs_3d):
        occ = (log_odds_2d > 0.75) | (obs_3d > 1.35)
        rad_px = int(math.ceil(INFLATE_M / RES))
        inflated = np.zeros((GRID_SIZE, GRID_SIZE), dtype=np.uint8)
        dist_m = np.full((GRID_SIZE, GRID_SIZE), 5.0, dtype=np.float32)
        rs, cs = np.nonzero(occ)
        if rs.size == 0 or cv2 is None:
            return inflated, dist_m
        pad = rad_px + 20
        r0 = max(0, int(rs.min()) - pad)
        r1 = min(GRID_SIZE, int(rs.max()) + pad + 1)
        c0 = max(0, int(cs.min()) - pad)
        c1 = min(GRID_SIZE, int(cs.max()) + pad + 1)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rad_px + 1, 2 * rad_px + 1))
        inf_roi = cv2.dilate(occ[r0:r1, c0:c1].astype(np.uint8), k)
        inflated[r0:r1, c0:c1] = inf_roi
        dist_m[r0:r1, c0:c1] = cv2.distanceTransform((inf_roi == 0).astype(np.uint8), cv2.DIST_L2, 3) * RES
        return inflated, dist_m

    def build_from_slam(self, log_odds_2d, obs_3d=None, waypoints=None, inflated=None, dist_m=None, line_clear_fn=None):
        """2D/3D SLAM xaritasidan xavfsiz topologik Graph-Floor grafigini quradi."""
        t0 = time.perf_counter()
        if obs_3d is None:
            obs_3d = np.zeros_like(log_odds_2d, dtype=np.float32)
        if inflated is None or dist_m is None:
            inflated, dist_m = self._build_costmap_fallback(log_odds_2d, obs_3d)
        lc_fn = line_clear_fn or _default_line_clear

        free_mask = (log_odds_2d < -0.40) & (inflated == 0)
        rs_f, cs_f = np.nonzero(free_mask)
        if rs_f.size < 20:
            return 0

        r_min, r_max = int(rs_f.min()), int(rs_f.max())
        c_min, c_max = int(cs_f.min()), int(cs_f.max())
        span_m = max((r_max - r_min) * RES, (c_max - c_min) * RES, 2.0)
        stride_m = _clamp(span_m / 12.0, 1.2, 3.0)
        stride_px = max(12, int(round(stride_m / RES)))

        cand_cells = []
        cand_wp = []
        min_sep_m = max(0.75, stride_m * 0.58)

        # 1. Always add waypoints first (snapped to closest safe free cell)
        for wp in (waypoints or []):
            try:
                wx, wy = float(wp["x"]), float(wp["y"])
            except Exception:
                continue
            wc, wr = _world_to_cell(wx, wy)
            if not (0 <= wc < GRID_SIZE and 0 <= wr < GRID_SIZE):
                continue
            if inflated[wr, wc] != 0:
                sr0, sr1 = max(0, wr - 16), min(GRID_SIZE, wr + 17)
                sc0, sc1 = max(0, wc - 16), min(GRID_SIZE, wc + 17)
                ys, xs = np.nonzero(inflated[sr0:sr1, sc0:sc1] == 0)
                if ys.size == 0:
                    continue
                d2 = (xs + sc0 - wc) ** 2 + (ys + sr0 - wr) ** 2
                bi = int(np.argmin(d2))
                wc, wr = int(xs[bi] + sc0), int(ys[bi] + sr0)
            cand_cells.append((wc, wr))
            cand_wp.append(1.0)

        # 2. Sample adaptive grid cells snapped to highest local clearance peak
        sampled = []
        half_w = max(6, stride_px // 2)
        for r0 in range(r_min, r_max + 1, stride_px):
            r1 = min(r_max + 1, r0 + stride_px)
            for c0 in range(c_min, c_max + 1, stride_px):
                c1 = min(c_max + 1, c0 + stride_px)
                fm = free_mask[r0:r1, c0:c1]
                if not np.any(fm):
                    continue
                dm = dist_m[r0:r1, c0:c1]
                sc_sub = np.where(fm, dm, -1.0)
                bi = int(np.argmax(sc_sub))
                lr, lc = divmod(bi, sc_sub.shape[1])
                clr = float(dm[lr, lc])
                gc, gr = c0 + lc, r0 + lr
                sampled.append((clr, gc, gr))
        # Prioritize wide room hubs & corridor spines, then fill bottlenecks
        sampled.sort(key=lambda t: t[0], reverse=True)
        for clr, gc, gr in sampled:
            if len(cand_cells) >= MAX_NODES:
                break
            wx, wy = _cell_to_world(gc, gr)
            too_close = False
            for ec, er in cand_cells:
                ex, ey = _cell_to_world(ec, er)
                if math.hypot(wx - ex, wy - ey) < min_sep_m:
                    too_close = True
                    break
            if not too_close:
                cand_cells.append((gc, gr))
                cand_wp.append(0.0)
                _ = half_w

        n = len(cand_cells)
        if n == 0:
            return 0

        nodes_xy = np.zeros((n, 2), dtype=np.float32)
        nodes_clr = np.zeros(n, dtype=np.float32)
        nodes_wp = np.asarray(cand_wp, dtype=np.float32)
        for i, (cc, cr) in enumerate(cand_cells):
            wx, wy = _cell_to_world(cc, cr)
            nodes_xy[i, 0] = wx
            nodes_xy[i, 1] = wy
            nodes_clr[i] = float(dist_m[cr, cc])

        # Connect each node to up to k=6 nearest line-of-sight safe neighbors
        max_edge_m = max(3.6, stride_m * 2.6)
        edge_set = set()
        src_l, dst_l, len_l, clr_l = [], [], [], []
        adj = [[] for _ in range(n)]
        for i in range(n):
            dx = nodes_xy[:, 0] - nodes_xy[i, 0]
            dy = nodes_xy[:, 1] - nodes_xy[i, 1]
            ds = np.hypot(dx, dy)
            order = np.argsort(ds)
            added = 0
            ci, ri = cand_cells[i]
            for j in order:
                j = int(j)
                if j == i:
                    continue
                d_ij = float(ds[j])
                if d_ij > max_edge_m:
                    break
                if (i, j) in edge_set:
                    added += 1
                    if added >= 6:
                        break
                    continue
                cj, rj = cand_cells[j]
                if not lc_fn(inflated, ci, ri, cj, rj):
                    continue
                # Sample minimum clearance along edge
                ns = max(3, int(d_ij / 0.25))
                ecs = np.clip(np.rint(np.linspace(ci, cj, ns)).astype(np.int32), 0, GRID_SIZE - 1)
                ers = np.clip(np.rint(np.linspace(ri, rj, ns)).astype(np.int32), 0, GRID_SIZE - 1)
                e_clr = float(dist_m[ers, ecs].min())
                for a, b in ((i, j), (j, i)):
                    edge_set.add((a, b))
                    src_l.append(a)
                    dst_l.append(b)
                    len_l.append(d_ij)
                    clr_l.append(e_clr)
                    adj[a].append((b, d_ij, e_clr))
                added += 1
                if added >= 6:
                    break

        nodes_deg = np.array([min(1.0, len(adj[i]) / 6.0) for i in range(n)], dtype=np.float32)
        nodes_bn = np.zeros(n, dtype=np.float32)
        for i in range(n):
            c_i = float(nodes_clr[i])
            nbr_clrs = [float(nodes_clr[nb]) for nb, _, _ in adj[i]]
            narrow = 1.0 if c_i < 0.85 else max(0.0, (1.25 - c_i) / 0.85 * 0.45)
            pinch = 1.0 if (nbr_clrs and max(nbr_clrs) > c_i + 0.55 and c_i < 1.15) else 0.0
            nodes_bn[i] = _clamp(max(narrow, pinch), 0.0, 1.0)

        e_src = np.asarray(src_l, dtype=np.int32)
        e_dst = np.asarray(dst_l, dtype=np.int32)
        e_len = np.asarray(len_l, dtype=np.float32)
        e_clr = np.asarray(clr_l, dtype=np.float32)
        if e_len.size > 0:
            e_feat = np.stack([
                np.exp(-e_len / 3.0),
                np.clip(e_clr / 1.5, 0.0, 1.0),
            ], axis=1).astype(np.float32)
        else:
            e_feat = np.empty((0, 2), dtype=np.float32)

        with self.lock:
            # Transfer learned hotspot_ema & dyn_ema from previous graph within 1.2 m
            new_hot = np.zeros(n, dtype=np.float32)
            new_dyn = np.zeros(n, dtype=np.float32)
            new_spd = np.zeros(n, dtype=np.float32)
            if self.nodes_xy.shape[0] > 0 and self._hotspot_ema.size == self.nodes_xy.shape[0]:
                for i in range(n):
                    d_old = np.hypot(self.nodes_xy[:, 0] - nodes_xy[i, 0], self.nodes_xy[:, 1] - nodes_xy[i, 1])
                    bi = int(np.argmin(d_old))
                    if float(d_old[bi]) <= 1.20:
                        new_hot[i] = self._hotspot_ema[bi]
                        new_dyn[i] = self._dyn_ema[bi]
                        new_spd[i] = self._speed_drop[bi]

            self.nodes_xy = nodes_xy
            self.nodes_clr = nodes_clr
            self.nodes_bn = nodes_bn
            self.nodes_wp = nodes_wp
            self.nodes_deg = nodes_deg
            self.edge_src = e_src
            self.edge_dst = e_dst
            self.edge_len = e_len
            self.edge_clr = e_clr
            self.edge_feat = e_feat
            self.adj = adj
            self._hotspot_ema = new_hot
            self._dyn_ema = new_dyn
            self._speed_drop = new_spd
            self._hist = np.zeros((T_WINDOW, n, D_IN), dtype=np.float32)
            self._hist_len = 0
            self._node_risk = np.zeros(n, dtype=np.float32)
            self._node_speed = np.ones(n, dtype=np.float32)
            self._node_peer = np.zeros(n, dtype=np.float32)
            self._last_obs = np.zeros((n, D_IN), dtype=np.float32)
            self._last_h_spatial = np.zeros((n, D_HID), dtype=np.float32)
            self._stride_m = round(stride_m, 2)
            self._last_build_t = time.time()
            self._last_build_ms = round((time.perf_counter() - t0) * 1000.0, 1)
            self._graph_ver += 1
            # Prime initial feature snapshot & forward pass immediately
            self._push_obs_locked(self._build_obs_locked(self._last_ego_xy, None, time.time()))
            self._forward_locked()
        return n

    def clear_graph(self):
        with self.lock:
            self.nodes_xy = np.empty((0, 2), dtype=np.float32)
            self.nodes_clr = np.empty(0, dtype=np.float32)
            self.nodes_bn = np.empty(0, dtype=np.float32)
            self.nodes_wp = np.empty(0, dtype=np.float32)
            self.nodes_deg = np.empty(0, dtype=np.float32)
            self.edge_src = np.empty(0, dtype=np.int32)
            self.edge_dst = np.empty(0, dtype=np.int32)
            self.edge_len = np.empty(0, dtype=np.float32)
            self.edge_clr = np.empty(0, dtype=np.float32)
            self.edge_feat = np.empty((0, 2), dtype=np.float32)
            self.adj = []
            self._hist = np.zeros((T_WINDOW, 0, D_IN), dtype=np.float32)
            self._hist_len = 0
            self._hotspot_ema = np.empty(0, dtype=np.float32)
            self._dyn_ema = np.empty(0, dtype=np.float32)
            self._speed_drop = np.empty(0, dtype=np.float32)
            self._node_risk = np.empty(0, dtype=np.float32)
            self._node_speed = np.empty(0, dtype=np.float32)
            self._node_peer = np.empty(0, dtype=np.float32)
            self._last_obs = np.empty((0, D_IN), dtype=np.float32)
            self._last_h_spatial = np.empty((0, D_HID), dtype=np.float32)
            self._graph_ver += 1

    # ------------------------------------------------------------ ST-GNN + Temporal Attention
    def _expire_peers_locked(self, now):
        dead = [rid for rid, p in self._peers.items() if (now - float(p.get("ts", 0.0))) > PEER_TTL_S]
        for rid in dead:
            del self._peers[rid]

    def _build_obs_locked(self, ego_xy, dyn_until, now):
        n = self.nodes_xy.shape[0]
        obs = np.zeros((n, D_IN), dtype=np.float32)
        if n == 0:
            return obs
        obs[:, 0] = np.clip(self.nodes_clr / 1.5, 0.0, 1.0)
        obs[:, 1] = self.nodes_bn
        obs[:, 2] = self.nodes_deg

        # Ego presence
        if ego_xy is not None:
            ex, ey = float(ego_xy[0]), float(ego_xy[1])
            d_ego = np.hypot(self.nodes_xy[:, 0] - ex, self.nodes_xy[:, 1] - ey)
            obs[:, 3] = np.exp(-(d_ego ** 2) / (2.0 * 0.90 ** 2))

        # Active peer robots + forward velocity/target lookahead
        peer_occ = np.zeros(n, dtype=np.float32)
        for p in self._peers.values():
            px, py = float(p["x"]), float(p["y"])
            dp = np.hypot(self.nodes_xy[:, 0] - px, self.nodes_xy[:, 1] - py)
            peer_occ = np.maximum(peer_occ, np.exp(-(dp ** 2) / (2.0 * 0.95 ** 2)))
            vx, vy = float(p.get("vx", 0.0)), float(p.get("vy", 0.0))
            if math.hypot(vx, vy) > 0.08:
                fx, fy = px + vx * 2.0, py + vy * 2.0
                df = np.hypot(self.nodes_xy[:, 0] - fx, self.nodes_xy[:, 1] - fy)
                peer_occ = np.maximum(peer_occ, 0.70 * np.exp(-(df ** 2) / (2.0 * 0.85 ** 2)))
            tx, ty = p.get("target_x"), p.get("target_y")
            if tx is not None and ty is not None:
                dtg = np.hypot(self.nodes_xy[:, 0] - float(tx), self.nodes_xy[:, 1] - float(ty))
                peer_occ = np.maximum(peer_occ, 0.45 * np.exp(-(dtg ** 2) / (2.0 * 0.90 ** 2)))
        obs[:, 4] = peer_occ
        self._node_peer = peer_occ

        # Live dynamic obstacle layer overlap around each node
        dyn_live = self._dyn_ema.copy()
        if dyn_until is not None:
            for i in range(n):
                cc, cr = _world_to_cell(float(self.nodes_xy[i, 0]), float(self.nodes_xy[i, 1]))
                r0, r1 = max(0, cr - 14), min(GRID_SIZE, cr + 15)
                c0, c1 = max(0, cc - 14), min(GRID_SIZE, cc + 15)
                if r0 < r1 and c0 < c1:
                    hits = int(np.count_nonzero(dyn_until[r0:r1, c0:c1] > now))
                    if hits > 0:
                        dyn_live[i] = max(float(dyn_live[i]), min(1.0, hits / 8.0))
        obs[:, 5] = dyn_live
        obs[:, 6] = self._hotspot_ema
        obs[:, 7] = self._speed_drop
        return obs

    def _push_obs_locked(self, obs):
        n = obs.shape[0]
        if n == 0:
            return
        if self._hist.shape[1] != n:
            self._hist = np.zeros((T_WINDOW, n, D_IN), dtype=np.float32)
            self._hist_len = 0
        if self._hist_len == 0:
            self._hist[:] = obs[None, :, :]
            self._hist_len = 1
        else:
            self._hist[:-1] = self._hist[1:]
            self._hist[-1] = obs
            self._hist_len = min(T_WINDOW, self._hist_len + 1)
        self._last_obs = obs

    def _forward_locked(self):
        t0 = time.perf_counter()
        n = self.nodes_xy.shape[0]
        if n == 0:
            self._last_infer_ms = 0.0
            return

        # Layer 1: Multi-Head Temporal Self-Attention -> H_temp (N, D_HID)
        # _hist is (T, N, D_IN)
        X = np.einsum("tni,ih->tnh", self._hist, self.W_in)        # (T, N, D_HID)
        Q_last = (X[-1] @ self.W_q).reshape(n, N_HEADS, D_HEAD)     # (N, H, Dh)
        K_all = np.einsum("tnh,hd->tnd", X, self.W_k).reshape(T_WINDOW, n, N_HEADS, D_HEAD)
        V_all = np.einsum("tnh,hd->tnd", X, self.W_v).reshape(T_WINDOW, n, N_HEADS, D_HEAD)

        # Attention score per (node, head, time) -> (N, H, T)
        scale = 1.0 / math.sqrt(float(D_HEAD))
        logits_t = np.einsum("nhd,tnhd->nht", Q_last, K_all) * scale + self._recency_bias[None, None, :]
        attn_t = _softmax_rows(logits_t)
        ctx = np.einsum("nht,tnhd->nhd", attn_t, V_all).reshape(n, D_HID)
        H = _layer_norm(X[-1] + ctx)

        # Layer 2: 2-Hop Edge-Aware Spatial Graph Attention (GAT)
        if self.edge_src.size > 0:
            src, dst, ef = self.edge_src, self.edge_dst, self.edge_feat
            for hop in range(2):
                h_src = H[src]
                h_dst = H[dst]
                e_lin = (h_src * self.W_att_s[hop]).sum(axis=1) + (h_dst * self.W_att_d[hop]).sum(axis=1) + (ef @ self.w_edge[hop])
                e_act = np.where(e_lin >= 0.0, e_lin, 0.2 * e_lin).astype(np.float32)
                alpha = _segment_softmax(e_act, dst, n)
                msg = (h_src @ self.W_msg[hop]) * alpha[:, None]
                agg = np.zeros_like(H)
                np.add.at(agg, dst, msg)
                H = _layer_norm(H + np.maximum(0.0, agg))

        # Readout + interpretable direct skip connection
        logit = (H @ self.w_out) + self.b_out + (self._last_obs @ self.w_direct)
        risk = _sigmoid(logit).astype(np.float32)

        # Explicit 1-hop/2-hop risk wave propagation along connected corridor edges
        if self.edge_src.size > 0:
            src, dst = self.edge_src, self.edge_dst
            edge_w = np.exp(-self.edge_len / 2.6).astype(np.float32)
            prop1 = np.zeros(n, dtype=np.float32)
            np.maximum.at(prop1, dst, risk[src] * 0.42 * edge_w)
            prop2 = np.zeros(n, dtype=np.float32)
            np.maximum.at(prop2, dst, prop1[src] * 0.45 * edge_w)
            risk = np.clip(np.maximum(risk, np.maximum(prop1, prop2)), 0.0, 1.0)

        self._last_h_spatial = H
        self._node_risk = risk
        self._node_speed = np.clip(1.0 - 0.55 * risk, 0.40, 1.0).astype(np.float32)
        self._last_infer_ms = round((time.perf_counter() - t0) * 1000.0, 2)

    # ------------------------------------------------------------ live events & learning
    def step(self, ego_pose=None, ego_vel=(0.0, 0.0), dyn_until=None, now=None):
        ts = time.time() if now is None else float(now)
        with self.lock:
            self._expire_peers_locked(ts)
            if ego_pose is not None:
                self._last_ego_xy = (float(ego_pose[0]), float(ego_pose[1]))
            if self.nodes_xy.shape[0] == 0:
                return
            # Gentle temporal decay on transient dynamic obstacle & speed-drop EMAs
            self._dyn_ema *= 0.90
            self._speed_drop *= 0.92
            self._hotspot_ema *= 0.996
            obs = self._build_obs_locked(self._last_ego_xy, dyn_until, ts)
            self._push_obs_locked(obs)
            self._forward_locked()
            self._steps += 1
        _ = ego_vel

    def _nearest_node_locked(self, wx, wy):
        if self.nodes_xy.shape[0] == 0:
            return -1, 1e9
        d = np.hypot(self.nodes_xy[:, 0] - float(wx), self.nodes_xy[:, 1] - float(wy))
        bi = int(np.argmin(d))
        return bi, float(d[bi])

    def _online_sgd_locked(self, idx, target_y, lr=0.04):
        """Online BCE SGD step on readout head (w_out, b_out, w_direct)."""
        if idx < 0 or idx >= self.nodes_xy.shape[0]:
            return
        h_i = self._last_h_spatial[idx]
        x_i = self._last_obs[idx]
        logit = float(h_i @ self.w_out + self.b_out + x_i @ self.w_direct)
        pred = float(_sigmoid(logit))
        y = _clamp(float(target_y), 0.0, 1.0)
        err = _clamp(pred - y, -1.0, 1.0)
        loss = -(y * math.log(max(1e-6, pred)) + (1.0 - y) * math.log(max(1e-6, 1.0 - pred)))
        self.w_out = np.clip(self.w_out - lr * err * h_i, -2.5, 2.5).astype(np.float32)
        self.b_out = np.float32(_clamp(float(self.b_out) - lr * err * 0.15, -4.0, 1.0))
        self.w_direct = np.clip(self.w_direct - lr * 0.6 * err * x_i, -4.0, 5.0).astype(np.float32)
        self._train_updates += 1
        self._last_loss = round(0.8 * self._last_loss + 0.2 * loss if self._train_updates > 1 else loss, 4)

    def observe_obstacle(self, wx, wy, severity=1.0, now=None):
        """Dinamik to'siq/kutish hodisasini ST-GNN ga kiritadi va onlayn kalibrlaydi."""
        ts = time.time() if now is None else float(now)
        sev = _clamp(float(severity), 0.1, 1.0)
        with self.lock:
            self._expire_peers_locked(ts)
            if self.nodes_xy.shape[0] == 0:
                return None
            d = np.hypot(self.nodes_xy[:, 0] - float(wx), self.nodes_xy[:, 1] - float(wy))
            bi = int(np.argmin(d))
            near = d <= 1.25
            if not np.any(near):
                near[bi] = True
            self._dyn_ema[near] = np.clip(np.maximum(self._dyn_ema[near], sev), 0.0, 1.0)
            self._hotspot_ema[bi] = min(1.0, float(self._hotspot_ema[bi]) * 0.65 + 0.42 * sev)
            self._speed_drop[near] = np.clip(np.maximum(self._speed_drop[near], 0.65 * sev), 0.0, 1.0)
            obs = self._build_obs_locked(self._last_ego_xy, None, ts)
            self._push_obs_locked(obs)
            self._forward_locked()
            self._online_sgd_locked(bi, sev, lr=0.045)
            self._forward_locked()
            self._last_event = f"To'siq ({wx:.1f}, {wy:.1f}) -> xavf {float(self._node_risk[bi]):.2f}"
            return {"node": bi, "risk": round(float(self._node_risk[bi]), 3)}

    def observe_clear(self, wx, wy, now=None):
        """To'siqsiz silliq o'tishni qayd etib yolg'on xavfni pasaytiradi."""
        ts = time.time() if now is None else float(now)
        with self.lock:
            bi, dist = self._nearest_node_locked(wx, wy)
            if bi < 0 or dist > 2.0:
                return
            self._hotspot_ema[bi] = max(0.0, float(self._hotspot_ema[bi]) * 0.85)
            self._dyn_ema[bi] = max(0.0, float(self._dyn_ema[bi]) * 0.50)
            self._speed_drop[bi] = max(0.0, float(self._speed_drop[bi]) * 0.50)
            obs = self._build_obs_locked(self._last_ego_xy, None, ts)
            self._push_obs_locked(obs)
            self._forward_locked()
            self._online_sgd_locked(bi, 0.0, lr=0.025)
            self._forward_locked()

    def update_peer(self, robot_id, x, y, vx=0.0, vy=0.0, target_x=None, target_y=None, now=None):
        rid = str(robot_id or "").strip()
        if not rid:
            raise ValueError("robot_id kerak")
        ts = time.time() if now is None else float(now)
        with self.lock:
            self._peers[rid] = {
                "id": rid,
                "x": float(x),
                "y": float(y),
                "vx": float(vx),
                "vy": float(vy),
                "target_x": float(target_x) if target_x is not None else None,
                "target_y": float(target_y) if target_y is not None else None,
                "ts": ts,
            }
            self._last_event = f"Peer robot {rid} ({float(x):.1f}, {float(y):.1f})"
            if self.nodes_xy.shape[0] > 0:
                obs = self._build_obs_locked(self._last_ego_xy, None, ts)
                self._push_obs_locked(obs)
                self._forward_locked()

    def clear_peers(self):
        with self.lock:
            self._peers.clear()
            self._last_event = "Peer robotlar tozalandi"
            if self.nodes_xy.shape[0] > 0:
                obs = self._build_obs_locked(self._last_ego_xy, None, time.time())
                self._push_obs_locked(obs)
                self._forward_locked()

    # ------------------------------------------------------------ risk-weighted macro routing
    def segment_risk(self, x0, y0, x1, y1):
        """To'g'ri kesma yaqinidagi maksimal bashorat qilingan ST-GNN xavfi."""
        with self.lock:
            if self.nodes_xy.shape[0] == 0 or self._node_risk.size == 0:
                return 0.0
            ax, ay = float(x0), float(y0)
            bx, by = float(x1), float(y1)
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            if l2 < 1e-6:
                d = np.hypot(self.nodes_xy[:, 0] - ax, self.nodes_xy[:, 1] - ay)
            else:
                t = np.clip(((self.nodes_xy[:, 0] - ax) * dx + (self.nodes_xy[:, 1] - ay) * dy) / l2, 0.0, 1.0)
                px = ax + t * dx
                py = ay + t * dy
                d = np.hypot(self.nodes_xy[:, 0] - px, self.nodes_xy[:, 1] - py)
            near = d <= 0.85
            if not np.any(near):
                return 0.0
            return float(self._node_risk[near].max())

    def speed_scale_at(self, wx, wy):
        with self.lock:
            bi, dist = self._nearest_node_locked(wx, wy)
            if bi < 0 or dist > 2.2:
                return 1.0
            return float(self._node_speed[bi])

    def plan_guided_path(self, start_xy, goal_xy, inflated, line_clear_fn=None):
        """Xavf-vaznli Graph-Floor A* marshruti (tirbandlik va peer robotlarni aylanib o'tadi)."""
        lc_fn = line_clear_fn or _default_line_clear
        sx, sy = float(start_xy[0]), float(start_xy[1])
        gx, gy = float(goal_xy[0]), float(goal_xy[1])
        sc, sr = _world_to_cell(sx, sy)
        gc, gr = _world_to_cell(gx, gy)

        with self.lock:
            if not self.enabled or self.nodes_xy.shape[0] < 2 or self.edge_src.size == 0:
                return None
            nxy = self.nodes_xy.copy()
            bn = self.nodes_bn.copy()
            risk = self._node_risk.copy()
            peer = self._node_peer.copy()
            adj = list(self.adj)
            rw = float(self.risk_weight)

        n = nxy.shape[0]
        # Direct clear line check: skip macro graph if straight path has low risk
        if lc_fn(inflated, sc, sr, gc, gr):
            if self.segment_risk(sx, sy, gx, gy) < 0.40:
                return [(round(sx, 3), round(sy, 3)), (round(gx, 3), round(gy, 3))], {"mode": "direct", "nodes": 2}

        def _snap_entry(wx, wy, wc, wr):
            d = np.hypot(nxy[:, 0] - wx, nxy[:, 1] - wy)
            order = np.argsort(d)[:12]
            best_i = -1
            best_c = 1e18
            for idx in order:
                idx = int(idx)
                nc, nr = _world_to_cell(float(nxy[idx, 0]), float(nxy[idx, 1]))
                if lc_fn(inflated, wc, wr, nc, nr):
                    score = float(d[idx]) * (1.0 + 0.5 * rw * float(risk[idx]))
                    if score < best_c:
                        best_c = score
                        best_i = idx
            return best_i

        s_idx = _snap_entry(sx, sy, sc, sr)
        g_idx = _snap_entry(gx, gy, gc, gr)
        if s_idx < 0 or g_idx < 0:
            return None

        # Risk-weighted A* over topological floor graph
        g_cost = {s_idx: 0.0}
        came = {}
        pq = [(math.hypot(float(nxy[g_idx, 0] - nxy[s_idx, 0]), float(nxy[g_idx, 1] - nxy[s_idx, 1])), 0.0, s_idx)]
        found = False
        while pq:
            _, cg, u = heapq.heappop(pq)
            if u == g_idx:
                found = True
                break
            if cg > g_cost.get(u, 1e18):
                continue
            for v, e_len, _ in adj[u]:
                r_edge = 0.35 * float(risk[u]) + 0.65 * float(risk[v])
                step = e_len * (1.0 + rw * r_edge + 1.5 * float(peer[v])) + 0.25 * float(bn[v])
                ng = cg + step
                if ng < g_cost.get(v, 1e18):
                    g_cost[v] = ng
                    came[v] = u
                    h = math.hypot(float(nxy[g_idx, 0] - nxy[v, 0]), float(nxy[g_idx, 1] - nxy[v, 1]))
                    heapq.heappush(pq, (ng + h, ng, v))
        if not found:
            return None

        seq = [g_idx]
        cur = g_idx
        while cur in came:
            cur = came[cur]
            seq.append(cur)
        seq.reverse()

        pts = [(round(sx, 3), round(sy, 3))]
        for idx in seq:
            p = (round(float(nxy[idx, 0]), 3), round(float(nxy[idx, 1]), 3))
            if math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) >= 0.08:
                pts.append(p)
        end_w = (round(gx, 3), round(gy, 3))
        if math.hypot(end_w[0] - pts[-1][0], end_w[1] - pts[-1][1]) >= 0.08:
            pts.append(end_w)

        # Risk-aware string-pulling: only shortcut if clear AND low predicted risk
        pulled = [pts[0]]
        i = 0
        last = len(pts) - 1
        while i < last:
            nxt = i + 1
            for j in range(last, i, -1):
                c0, r0 = _world_to_cell(*pts[i])
                c1, r1 = _world_to_cell(*pts[j])
                if lc_fn(inflated, c0, r0, c1, r1) and self.segment_risk(pts[i][0], pts[i][1], pts[j][0], pts[j][1]) < 0.40:
                    nxt = j
                    break
            pulled.append(pts[nxt])
            i = nxt

        avg_r = float(np.mean([risk[k] for k in seq])) if seq else 0.0
        return pulled, {"mode": "gf_stgnn", "nodes": len(seq), "avg_risk": round(avg_r, 3)}

    # ------------------------------------------------------------ persistence & telemetry
    def save(self, path=None):
        target = path or self.save_path
        if not target:
            raise ValueError("Saqlash yo'li ko'rsatilmagan")
        os.makedirs(os.path.dirname(os.path.abspath(target)), exist_ok=True)
        with self.lock:
            tmp = target + ".tmp.npz"
            meta = {
                "enabled": self.enabled,
                "show_overlay": self.show_overlay,
                "risk_weight": self.risk_weight,
                "train_updates": self._train_updates,
                "last_loss": self._last_loss,
                "saved_ts": time.time(),
            }
            np.savez_compressed(
                tmp,
                W_in=self.W_in, W_q=self.W_q, W_k=self.W_k, W_v=self.W_v,
                W_att_s0=self.W_att_s[0], W_att_s1=self.W_att_s[1],
                W_att_d0=self.W_att_d[0], W_att_d1=self.W_att_d[1],
                w_edge0=self.w_edge[0], w_edge1=self.w_edge[1],
                W_msg0=self.W_msg[0], W_msg1=self.W_msg[1],
                w_out=self.w_out, b_out=np.array([self.b_out], dtype=np.float32),
                w_direct=self.w_direct,
                hot_xy=self.nodes_xy.copy(),
                hot_ema=self._hotspot_ema.copy(),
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
            with self.lock:
                self.W_in = np.asarray(d["W_in"], dtype=np.float32)
                self.W_q = np.asarray(d["W_q"], dtype=np.float32)
                self.W_k = np.asarray(d["W_k"], dtype=np.float32)
                self.W_v = np.asarray(d["W_v"], dtype=np.float32)
                self.W_att_s = [np.asarray(d["W_att_s0"], dtype=np.float32), np.asarray(d["W_att_s1"], dtype=np.float32)]
                self.W_att_d = [np.asarray(d["W_att_d0"], dtype=np.float32), np.asarray(d["W_att_d1"], dtype=np.float32)]
                self.w_edge = [np.asarray(d["w_edge0"], dtype=np.float32), np.asarray(d["w_edge1"], dtype=np.float32)]
                self.W_msg = [np.asarray(d["W_msg0"], dtype=np.float32), np.asarray(d["W_msg1"], dtype=np.float32)]
                self.w_out = np.asarray(d["w_out"], dtype=np.float32)
                self.b_out = np.float32(float(np.asarray(d["b_out"]).ravel()[0]))
                self.w_direct = np.asarray(d["w_direct"], dtype=np.float32)
                self.enabled = bool(meta.get("enabled", True))
                self.show_overlay = bool(meta.get("show_overlay", True))
                self.risk_weight = round(float(_clamp(meta.get("risk_weight", 2.0), 0.0, 4.0)), 2)
                self._train_updates = int(meta.get("train_updates", 0))
                self._last_loss = float(meta.get("last_loss", 0.0))
                if "hot_xy" in d and "hot_ema" in d and self.nodes_xy.shape[0] > 0:
                    hxy = np.asarray(d["hot_xy"], dtype=np.float32)
                    hema = np.asarray(d["hot_ema"], dtype=np.float32)
                    if hxy.shape[0] > 0 and hxy.shape[0] == hema.shape[0]:
                        for i in range(self.nodes_xy.shape[0]):
                            ds = np.hypot(hxy[:, 0] - self.nodes_xy[i, 0], hxy[:, 1] - self.nodes_xy[i, 1])
                            bi = int(np.argmin(ds))
                            if float(ds[bi]) <= 1.20:
                                self._hotspot_ema[i] = float(hema[bi])
                self._last_event = f"Yuklandi ({self._train_updates} o'rganish)"
                if self.nodes_xy.shape[0] > 0:
                    self._forward_locked()
            return True
        except Exception:
            return False

    def overlay_data(self):
        with self.lock:
            if not self.show_overlay or self.nodes_xy.shape[0] == 0:
                return None
            return {
                "nodes_xy": self.nodes_xy.copy(),
                "nodes_bn": self.nodes_bn.copy(),
                "risk": self._node_risk.copy(),
                "edge_src": self.edge_src.copy(),
                "edge_dst": self.edge_dst.copy(),
                "peers": [dict(p) for p in self._peers.values()],
            }

    def status(self):
        with self.lock:
            n = int(self.nodes_xy.shape[0])
            e = int(self.edge_src.size // 2)
            max_r = float(self._node_risk.max()) if self._node_risk.size > 0 else 0.0
            avg_r = float(self._node_risk.mean()) if self._node_risk.size > 0 else 0.0
            bn_cnt = int(np.count_nonzero(self.nodes_bn >= 0.55)) if self.nodes_bn.size > 0 else 0
            return {
                "ok": True,
                "enabled": self.enabled,
                "show_overlay": self.show_overlay,
                "risk_weight": self.risk_weight,
                "nodes": n,
                "edges": e,
                "bottlenecks": bn_cnt,
                "peers": len(self._peers),
                "max_risk": round(max_r, 3),
                "avg_risk": round(avg_r, 3),
                "infer_ms": self._last_infer_ms,
                "build_ms": self._last_build_ms,
                "stride_m": self._stride_m,
                "window_t": T_WINDOW,
                "steps": self._steps,
                "train_updates": self._train_updates,
                "last_loss": self._last_loss,
                "last_event": self._last_event,
                "graph_ver": self._graph_ver,
            }

    def graph_json(self):
        with self.lock:
            nodes = [
                {
                    "id": i,
                    "x": round(float(self.nodes_xy[i, 0]), 2),
                    "y": round(float(self.nodes_xy[i, 1]), 2),
                    "clr": round(float(self.nodes_clr[i]), 2),
                    "bn": round(float(self.nodes_bn[i]), 2),
                    "wp": bool(self.nodes_wp[i] > 0.5),
                    "risk": round(float(self._node_risk[i]), 3) if i < self._node_risk.size else 0.0,
                    "speed_scale": round(float(self._node_speed[i]), 2) if i < self._node_speed.size else 1.0,
                }
                for i in range(self.nodes_xy.shape[0])
            ]
            seen = set()
            edges = []
            for k in range(self.edge_src.size):
                a, b = int(self.edge_src[k]), int(self.edge_dst[k])
                key = (a, b) if a < b else (b, a)
                if key in seen:
                    continue
                seen.add(key)
                edges.append([a, b, round(float(self.edge_len[k]), 2)])
            return {
                "ok": True,
                "status": self.status(),
                "nodes": nodes,
                "edges": edges,
                "peers": [dict(p) for p in self._peers.values()],
            }
