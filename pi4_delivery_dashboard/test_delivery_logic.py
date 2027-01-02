# -*- coding: utf-8 -*-
"""Offline unit & simulation test suite (does NOT touch /dev/ttyUSB0 or move motors)."""
import os
import sys
import tempfile

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from qr_stations import StationStore, qr_matrix, qr_png_bytes, render_printable_sheet
from delivery import DeliveryNavigator, MAX_STEP
from floor_vision import FloorVision
from ld19_lidar import Ld19Lidar, build_ld19_packet
from perception import OBSTACLE, Perception
from server import LidarGuard, SafetyLoop, SystemMonitor
from slam_map import DYN_TTL_S, INFLATE_M, SlamMapper


def _render_qr_img(text, scale=8):
    mat = qr_matrix(text, quiet=4)
    arr = np.array(mat, dtype=np.uint8)
    img = np.where(arr == 1, 0, 255).astype(np.uint8)
    return cv2.resize(img, (img.shape[1] * scale, img.shape[0] * scale), interpolation=cv2.INTER_NEAREST)


def _parse_cmd_pwm(cmd):
    if cmd == "S":
        return 0, 0
    assert cmd.startswith("M,"), f"Unexpected cmd: {cmd}"
    _, l, r = cmd.split(",")
    return int(l), int(r)


def _depth_st(front=2.5, cliff=4.0, blind=0.1, action="FORWARD", angle=0.0, best_dist=2.5, sectors=None):
    return {
        "front": front,
        "cliff": cliff,
        "blind": blind,
        "nav_action": action,
        "best_angle": angle,
        "best_dist": best_dist,
        "nav_hint": "test",
        "sectors": sectors if sectors is not None else [2.5] * 9,
    }


def test_qr_roundtrip():
    det_aruco = cv2.QRCodeDetectorAruco() if hasattr(cv2, "QRCodeDetectorAruco") else None
    det_std = cv2.QRCodeDetector()
    samples = ["BAZA", "BEKAT_A", "BEKAT_B", "BEKAT_C", "BEKAT_OMBOR_1"]
    for txt in samples:
        img = _render_qr_img(txt, scale=8)
        decoded_std, _, _ = det_std.detectAndDecode(img)
        assert decoded_std == txt, f"QRCodeDetector mismatch for {txt!r}: got {decoded_std!r}"
        if det_aruco is not None:
            decoded_aruco, _, _ = det_aruco.detectAndDecode(img)
            assert decoded_aruco == txt, f"QRCodeDetectorAruco mismatch for {txt!r}: got {decoded_aruco!r}"
    # Also test longer string (v2-v4 range)
    long_txt = "STATION:BEKAT_MARKAZIY_OMBOR_2026_TEST_LONG_ID_01"
    img_long = _render_qr_img(long_txt, scale=6)
    d_long, _, _ = det_std.detectAndDecode(img_long)
    assert d_long == long_txt, f"Long QR mismatch: got {d_long!r}"
    print("PASS: QR round-trip (v1..v4, QRCodeDetector + QRCodeDetectorAruco)")


def test_printable_sheet():
    with tempfile.TemporaryDirectory() as td:
        store = StationStore(os.path.join(td, "stations.json"))
        stations = store.list()
        assert len(stations) == 4
        html_out = render_printable_sheet(stations, qr_size_cm=14.0)
        assert html_out.count("<svg") == 4, f"Expected 4 <svg> blocks, got {html_out.count('<svg')}"
        for s in stations:
            assert s["name"] in html_out
        assert store.match("station: bekat_a")["id"] == "BEKAT_A"
    print("PASS: StationStore + render_printable_sheet")


def test_delivery_fsm_and_safety():
    with tempfile.TemporaryDirectory() as td:
        store = StationStore(os.path.join(td, "stations.json"))
        nav = DeliveryNavigator(store, os.path.join(td, "delivery_config.json"))
        nav.update_config(stop_on_qr=False)
        t = 1000.0
        _, speech = nav.start_mission(["BEKAT_A", "BEKAT_B"], return_base=False, speed=140, dwell_sec=8.0, approach_dist=0.65)
        assert speech and "Bekat A" in speech
        assert nav.state == "CRUISE_SEARCH"

        # Step 1: Cruise forward
        cmd, sp = nav.step(_depth_st(front=2.5), 1.0, 0.75, [], now=t)
        assert nav.state == "CRUISE_SEARCH"
        prev_l, prev_r = _parse_cmd_pwm(cmd)
        assert abs(prev_l) <= MAX_STEP and abs(prev_r) <= MAX_STEP, f"Initial ramp too large: {cmd}"

        # Step 2: Genuine blind zone -> RECOVER_BACK
        t += 0.12
        cmd, sp = nav.step(_depth_st(front=0.32, blind=0.90), 0.0, 0.75, [], now=t, blind_blocked=True)
        assert nav.state == "RECOVER_BACK", f"Expected RECOVER_BACK, got {nav.state}"
        l, r = _parse_cmd_pwm(cmd)
        assert abs(l - prev_l) <= MAX_STEP and abs(r - prev_r) <= MAX_STEP
        prev_l, prev_r = l, r

        # Step 3: After 0.6s backup -> AVOID_OBSTACLE, verify NO oscillation across fluctuating sectors
        t += 0.65
        cmd, _ = nav.step(_depth_st(front=0.55, blind=0.2, sectors=[3.0, 3.0, 3.0, 3.0, 0.5, 1.0, 1.0, 1.0, 1.0]), 0.0, 0.75, [], now=t)
        assert nav.state == "AVOID_OBSTACLE"
        prev_l, prev_r = _parse_cmd_pwm(cmd)
        chosen_dir = nav._avoid_dir
        for i in range(6):
            t += 0.12
            # Flip left/right averages intentionally to confirm committed turn dir doesn't oscillate
            secs = [1.0, 1.0, 1.0, 1.0, 0.6, 3.0, 3.0, 3.0, 3.0] if i % 2 == 0 else [3.0, 3.0, 3.0, 3.0, 0.6, 1.0, 1.0, 1.0, 1.0]
            cmd, _ = nav.step(_depth_st(front=0.60, blind=0.2, best_dist=0.65, sectors=secs), 0.0, 0.75, [], now=t)
            assert nav.state == "AVOID_OBSTACLE"
            assert nav._avoid_dir == chosen_dir, "Oscillation detected during AVOID_OBSTACLE!"
            l, r = _parse_cmd_pwm(cmd)
            assert abs(l - prev_l) <= MAX_STEP and abs(r - prev_r) <= MAX_STEP, f"Ramp exceeded: {prev_l},{prev_r} -> {l},{r}"
            prev_l, prev_r = l, r

        # Step 4: Clear path -> CRUISE_SEARCH
        t += 0.12
        cmd, _ = nav.step(_depth_st(front=2.0, best_dist=2.5), 1.0, 0.75, [], now=t)
        assert nav.state == "CRUISE_SEARCH"

        # Step 5: Safety override during APPROACH_QR when cliff/obstacle far from QR
        qr_far = [{"text": "BEKAT_A", "norm": "BEKAT_A", "station_id": "BEKAT_A", "station_name": "Bekat A", "dist": 2.2, "cx": 0.25, "age": 0.1}]
        for _ in range(10):
            t += 0.12
            cmd, _ = nav.step(_depth_st(front=2.0, cliff=4.0), 1.0, 0.75, qr_far, now=t)
        assert nav.state == "APPROACH_QR"
        l, r = _parse_cmd_pwm(cmd)
        assert l > r, f"Expected right-biased steering for positive cx, got L={l} R={r}"

        # Unexpected obstacle while QR is still 2.2 m away -> must AVOID_OBSTACLE
        t += 0.12
        cmd, _ = nav.step(_depth_st(front=0.55, cliff=4.0), 0.0, 0.75, qr_far, now=t)
        assert nav.state == "AVOID_OBSTACLE", f"Safety must override far APPROACH_QR, got {nav.state}"

        # Clear again & approach QR on right/left -> verify visual servoing
        t += 0.12
        qr_near = [{"text": "BEKAT_A", "norm": "BEKAT_A", "station_id": "BEKAT_A", "station_name": "Bekat A", "dist": 0.90, "cx": -0.50, "age": 0.1}]
        cmd, _ = nav.step(_depth_st(front=1.5, best_dist=1.5, cliff=4.0), 1.0, 0.75, qr_near, now=t)
        assert nav.state == "APPROACH_QR"

        # Step 6: Wall-is-station arrival rule! Guard=0 (wall behind QR), qr_dist=0.90 <= 0.65+0.35
        t += 0.12
        cmd, sp = nav.step(_depth_st(front=0.60, cliff=4.0), 0.0, 0.75, qr_near, now=t)
        assert nav.state == "ARRIVED_WAIT", f"Expected ARRIVED_WAIT via wall-is-station rule, got {nav.state}"
        assert cmd == "S"
        assert sp and "Bekat A" in sp

        # Step 7: Confirm continue -> LEAVE_STATION -> CRUISE_SEARCH for BEKAT_B
        ok, sp2 = nav.confirm_continue(now=t)
        assert ok and sp2 and "Bekat B" in sp2
        assert nav.state == "LEAVE_STATION"
        t += 0.10
        cmd, _ = nav.step(_depth_st(front=0.70, cliff=4.0), 0.0, 0.75, [], now=t)
        assert cmd.startswith("M,-")
        t += 2.0
        cmd, _ = nav.step(_depth_st(front=2.0, cliff=4.0), 1.0, 0.75, [], now=t)
        assert nav.state == "CRUISE_SEARCH"
        assert nav._target_id() == "BEKAT_B"

        # Step 8: Arrive at BEKAT_B directly -> confirm -> COMPLETED
        qr_b = [{"text": "BEKAT_B", "norm": "BEKAT_B", "station_id": "BEKAT_B", "station_name": "Bekat B", "dist": 0.58, "cx": 0.0, "age": 0.05}]
        t += 0.12
        cmd, sp3 = nav.step(_depth_st(front=0.58, cliff=4.0), 0.0, 0.75, qr_b, now=t)
        assert nav.state == "ARRIVED_WAIT" and cmd == "S" and "Bekat B" in sp3
        ok, sp4 = nav.confirm_continue(now=t)
        assert ok and nav.state == "COMPLETED" and nav.mode == "off" and "yakunlandi" in sp4

        # Step 9: stop() immediately yields zero PWM
        nav.start_free_nav(speed=150)
        nav.step(_depth_st(front=2.0), 1.0, 0.75, [], now=t + 0.12)
        was_on = nav.stop("Test stop")
        assert was_on and nav.cmd == "S" and nav._last_l == 0 and nav._last_r == 0

    print("PASS: Delivery FSM, anti-oscillation, PWM ramp, wall-is-station & safety overrides")


def test_lidar_guard_blind_zone():
    g = LidarGuard()
    t = 100.0
    # 1. Open glossy room: blind=0.98 in center, BUT front=4.0 and side walls valid (valid_ratio=0.22)
    for seq in range(5):
        t += 0.1
        sc = g.update({"seq": seq, "front": 4.0, "cliff": 4.0, "blind": 0.98, "valid_ratio": 0.22}, 0.75, 1.4, t)
    assert sc == 1.0 and not g.hidden, f"Open glossy room must NOT be blocked! scale={sc} reason={g.reason}"

    # 2. Genuine close obstacle followed immediately by dead-zone blind spike
    for seq in range(5, 8):
        t += 0.1
        g.update({"seq": seq, "front": 0.55, "cliff": 4.0, "blind": 0.40, "valid_ratio": 0.35}, 0.75, 1.4, t)
    for seq in range(8, 12):
        t += 0.1
        sc = g.update({"seq": seq, "front": 4.0, "cliff": 4.0, "blind": 0.97, "valid_ratio": 0.10}, 0.75, 1.4, t)
    assert sc == 0.0 and g.hidden, f"Close-approach blind zone MUST be blocked! scale={sc} reason={g.reason}"

    # 3. Whole lens covered (valid_ratio < 0.012)
    g2 = LidarGuard()
    for seq in range(4):
        t += 0.1
        sc = g2.update({"seq": seq, "front": 4.0, "cliff": 4.0, "blind": 1.0, "valid_ratio": 0.005}, 0.75, 1.4, t)
    assert sc == 0.0 and g2.hidden, f"Covered lens MUST be blocked! scale={sc} reason={g2.reason}"

    # 4. 15 cm bumper stop threshold (stop_dist=0.15, slow_dist=0.45; 3-frame median requires 2 frames <= 0.15)
    g3 = LidarGuard()
    assert g3.update({"seq": 1, "front": 0.50, "cliff": 4.0, "blind": 0.0, "valid_ratio": 0.9}, 0.15, 0.45, t + 0.1) == 1.0
    assert g3.update({"seq": 2, "front": 0.30, "cliff": 4.0, "blind": 0.0, "valid_ratio": 0.9}, 0.15, 0.45, t + 0.2) == 0.5
    assert g3.update({"seq": 3, "front": 0.15, "cliff": 4.0, "blind": 0.0, "valid_ratio": 0.9}, 0.15, 0.45, t + 0.3) == 0.5
    sc15 = g3.update({"seq": 4, "front": 0.15, "cliff": 4.0, "blind": 0.0, "valid_ratio": 0.9}, 0.15, 0.45, t + 0.4)
    assert sc15 == 0.0, f"front=0.15m (2 frames) with stop_dist=0.15m must STOP (0.0), got {sc15} ({g3.reason})"
    print("PASS: LidarGuard open glossy room, close-approach, covered lens & 15cm stop")


def test_floor_vision():
    fv = FloorVision(config_path=None)
    # Synthetic textured light-gray floor
    rng = np.random.RandomState(42)
    floor = np.full((240, 320, 3), 185, dtype=np.uint8)
    noise = rng.randint(-10, 11, size=(240, 320, 3))
    floor = np.clip(floor.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    assert fv.calibrate_bgr(floor)
    free = fv.process_bgr(floor, now=100.0)
    assert free[2] >= 85, f"Clear floor center should be >=85%, got {free}"
    assert fv.action == "OLDINGA", f"Clear floor should be OLDINGA, got {fv.action}"
    assert not fv.blocked

    # Place dark obstacle block in center sector (x=130..190, y=135..225)
    obs_c = floor.copy()
    obs_c[135:225, 130:190] = (25, 25, 200)
    fv._free_ema = None
    free_c = fv.process_bgr(obs_c, now=100.2)
    assert free_c[2] < 45, f"Center obstacle should drop C < 45%, got {free_c}"
    assert fv.blocked

    # Place obstacle on left (L2 + L1), verify steering right
    obs_l = floor.copy()
    obs_l[130:225, 10:125] = (30, 30, 190)
    fv._free_ema = None
    fv._prev_err = 0.0
    free_l = fv.process_bgr(obs_l, now=100.4)
    assert free_l[0] < 45 and free_l[4] >= 80, f"Expected left blocked, right open: {free_l}"
    assert fv.action == "O'NGGA", f"Expected right steering on left obstacle, got {fv.action}"

    fv._last_view_t = 0.0
    assert fv.viewed is False
    fv.touch()
    assert fv.viewed is True

    jpg, seq = fv.jpeg()
    assert jpg is not None and seq >= 0 and jpg[:2] == b"\xff\xd8" and jpg[-2:] == b"\xff\xd9"
    print(f"PASS: FloorVision ({fv.vision_ms:.1f} ms/frame, clear={free[2]}%, obs={free_c[2]}%)")


def test_hybrid_rgb_3d_fusion():
    with tempfile.TemporaryDirectory() as td:
        store = StationStore(os.path.join(td, "stations.json"))
        nav = DeliveryNavigator(store, os.path.join(td, "delivery_config.json"))
        nav.start_free_nav(speed=140)
        t = 500.0
        vis_blk = {
            "ok": True, "enabled": True, "fuse_nav": True, "calibrated": True,
            "free": [20, 25, 15, 30, 85], "block_pct": 45, "kp": 1.65,
        }
        # Open HP60C glossy floor (front=4.0), BUT RGB detects obstacle blocking L1, C, R1 -> right side wider!
        cmd, _ = nav.step(_depth_st(front=4.0, cliff=4.0, best_dist=4.0), 1.0, 0.75, [], now=t, vision_st=vis_blk)
        assert nav.state == "AVOID_OBSTACLE", f"Expected AVOID_OBSTACLE via RGB fusion, got {nav.state}"
        assert nav._avoid_dir == 1, f"Expected pivot right (+1) toward wider R2=85%, got {nav._avoid_dir}"

        # Center stays blocked in RGB -> must stay in AVOID_OBSTACLE
        vis_still = dict(vis_blk, free=[40, 40, 35, 60, 85])
        t += 0.2
        nav.step(_depth_st(front=4.0, cliff=4.0, best_dist=4.0), 1.0, 0.75, [], now=t, vision_st=vis_still)
        assert nav.state == "AVOID_OBSTACLE", "Should stay in AVOID_OBSTACLE while RGB center not cleared"

        # RGB clears -> returns to CRUISE_SEARCH
        vis_clear = dict(vis_blk, free=[85, 90, 95, 90, 85])
        t += 0.2
        nav.step(_depth_st(front=4.0, cliff=4.0, best_dist=4.0), 1.0, 0.75, [], now=t, vision_st=vis_clear)
        assert nav.state == "CRUISE_SEARCH", f"Expected CRUISE_SEARCH after RGB clear, got {nav.state}"
    print("PASS: Hybrid RGB + 3D obstacle fusion")


def test_qr_png_roundtrip():
    png = qr_png_bytes("BEKAT_TEST_1", size_px=420, label="Bekat Test")
    assert png[:8] == b"\x89PNG\r\n\x1a\n", "Invalid PNG header"
    arr = np.frombuffer(png, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    assert img is not None
    det = cv2.QRCodeDetector()
    decoded, _, _ = det.detectAndDecode(img)
    assert decoded == "BEKAT_TEST_1", f"PNG QR mismatch: got {decoded!r}"
    print("PASS: QR PNG export round-trip")


def test_floor_vs_wall_separation():
    # 1. Identical beige floor + beige wall separated by thin 4-px dark baseboard
    fv = FloorVision(config_path=None)
    fv.update_config(auto_horizon=False, horizon_pct=45)
    scene = np.full((240, 320, 3), (180, 195, 200), dtype=np.uint8)
    scene[166:170, :] = (65, 70, 75)  # thin baseboard seam
    assert fv.calibrate_bgr(scene, y_top=108)
    fv.process_bgr(scene, now=200.0)
    assert int(np.max(fv._last_hit_y)) <= 180 and int(np.min(fv._last_hit_y)) >= 158, \
        f"Baseboard should stop rays near y=166..170, got range {fv._last_hit_y.min()}..{fv._last_hit_y.max()}"
    assert fv.free[2] < 65, f"Wall above baseboard must NOT be counted as 100% floor, got {fv.free}"

    # 2. Identical floor color with NO baseboard, but HP60C 3D OBSTACLE label on wall
    fv2 = FloorVision(config_path=None)
    fv2.update_config(auto_horizon=False, horizon_pct=45)
    flat = np.full((240, 320, 3), (180, 195, 200), dtype=np.uint8)
    dlab = np.zeros((180, 240), dtype=np.uint8)
    dlab[:120, :] = OBSTACLE  # upper ~67% is 3D wall/obstacle
    assert fv2.calibrate_bgr(flat, y_top=108)
    fv2.process_bgr(flat, now=201.0, depth_labels=dlab, color_fx=443.6, depth_fx=443.6)
    assert int(np.median(fv2._last_hit_y)) >= 150, \
        f"3D OBSTACLE wall label must stop rays, got median hit_y={np.median(fv2._last_hit_y)}"

    # 3. Calibrated pitch=+11.5 deg with auto_horizon=True clamps rays at geometric floor horizon (~75%)
    fv3 = FloorVision(config_path=None)
    fv3.update_config(auto_horizon=True, horizon_pct=45)
    assert fv3.calibrate_bgr(flat, y_top=180)
    fv3.process_bgr(flat, now=202.0, color_fx=590.0, pitch=11.5, depth_calibrated=True)
    assert fv3._last_y_top >= 172 and fv3._last_y_top <= 188, \
        f"Geometric floor horizon for pitch=+11.5 deg should be ~180px, got {fv3._last_y_top}"
    assert int(np.min(fv3._last_hit_y)) >= fv3._last_y_top
    print(f"PASS: Floor vs wall separation (seam={int(np.median(fv._last_hit_y))}px, 3d={int(np.median(fv2._last_hit_y))}px, geom_h={fv3._last_y_top}px)")


def test_floor_stains_ignored():
    # 1. Small dark-gray scuff/footprint spots on beige floor (no depth_labels) -> zero V-spikes
    fv = FloorVision(config_path=None)
    fv.update_config(auto_horizon=False, horizon_pct=45)
    base = np.full((240, 320, 3), (180, 195, 200), dtype=np.uint8)
    assert fv.calibrate_bgr(base, y_top=108)
    scuffed = base.copy()
    scuffed[185:191, 145:151] = (110, 115, 120)   # 6x6 px spot
    scuffed[195:201, 190:200] = (110, 115, 120)   # 10x6 px scuff
    fv._free_ema = None
    fv.process_bgr(scuffed, now=300.0)
    assert min(fv.free) >= 98 and fv.action == "OLDINGA" and not fv.blocked, \
        f"Small floor scuffs must be ignored, got free={fv.free} action={fv.action}"

    # 2. Large dark stain where HP60C 3D confirms flat FLOOR (label=1) -> 100% ignored
    big_stain = base.copy()
    big_stain[165:200, 130:190] = (75, 80, 85)
    dlab_floor = np.ones((180, 240), dtype=np.uint8)
    fv._free_ema = None
    fv.process_bgr(big_stain, now=301.0, depth_labels=dlab_floor, color_fx=443.6, depth_fx=443.6)
    assert min(fv.free) == 100 and not fv.blocked, \
        f"3D-confirmed flat FLOOR stain must be 100% ignored, got free={fv.free}"

    # 3. Real obstacle (60x70 px) with UNKNOWN (0) or OBSTACLE (2) depth label -> still detected
    obs = base.copy()
    obs[150:220, 130:190] = (25, 25, 200)
    dlab_obs = np.zeros((180, 240), dtype=np.uint8)
    dlab_obs[110:165, 95:145] = OBSTACLE
    fv._free_ema = None
    fv.process_bgr(obs, now=302.0, depth_labels=dlab_obs, color_fx=443.6, depth_fx=443.6)
    assert fv.free[2] < 45 and fv.blocked, \
        f"Real obstacle must still be detected, got free={fv.free} blocked={fv.blocked}"
    print(f"PASS: Floor stains ignored (scuff={min(fv.free)}, real_obs_C={fv.free[2]}%)")


def test_lidar_noise_filtering():
    import math
    h_cam = 0.10
    pitch_deg = 11.5
    p_rad = math.radians(pitch_deg)
    cp, sp = math.cos(p_rad), math.sin(p_rad)
    k = (443.6, 443.3, 321.8, 238.2)
    per = Perception(height=h_cam, pitch=pitch_deg, roll=0.0, target_w=240)

    # Synthetic 480x640 depth map of flat floor (y_w = -h_cam -> solve z from h=0)
    u, v = np.meshgrid(np.arange(640), np.arange(480))
    yr = (k[3] - v) / k[1]
    denom = yr * cp + sp
    mm = np.zeros((480, 640), dtype=np.uint16)
    floor_m = denom < -0.04
    z_floor = (-h_cam) / denom[floor_m]
    ok_z = (z_floor > 0.25) & (z_floor < 3.5)
    mm_vals = np.zeros_like(z_floor)
    mm_vals[ok_z] = z_floor[ok_z] * 1000.0
    mm[floor_m] = mm_vals.astype(np.uint16)

    # Inject isolated 1-2 px floor/cliff speckles & flying edge pixels
    mm[340, 120] = 650
    mm[341, 120] = 650
    mm[360, 200] = 3200  # isolated cliff speckle
    mm[300, 150] = 750   # isolated left ghost spike

    # Inject ONE real solid box obstacle on right at 1.2 m (height spans 0..0.40 m)
    mm[180:310, 440:540] = 1200

    # Feed 2 identical frames (for 2-frame scan confirmation)
    per.process(mm, k)
    per.process(mm, k)

    assert per.cliff == 4.0, f"Isolated cliff speckles must be filtered out, got cliff={per.cliff}"
    # Left side must stay completely clear (no 0.75 m ghost spike!)
    assert min(per.scan[:10]) >= 3.5, f"Left Virtual LiDAR must have NO ghost spike, got {per.scan[:10]}"
    # Right side must clearly detect the solid 1.2 m box
    assert min(per.scan[14:]) <= 1.6, f"Real solid 1.2m box on right must be detected, got {per.scan[14:]}"
    print(f"PASS: LiDAR noise filtering (cliff={per.cliff}, left_min={min(per.scan[:10])}, right_min={min(per.scan[14:])})")


def test_stop_on_qr_sight():
    class _FakeQrDet:
        def __init__(self, items):
            self.items = items
        def current(self):
            return list(self.items)

    with tempfile.TemporaryDirectory() as td:
        store = StationStore(os.path.join(td, "stations.json"))
        nav = DeliveryNavigator(store, os.path.join(td, "delivery_config.json"))
        assert nav.stop_on_qr is True, "stop_on_qr must default to True"

        # 1. free_nav (AVTO) stops immediately on ANY fresh QR
        nav.start_free_nav(speed=140)
        qr_fresh = [{"text": "BEKAT_A", "norm": "BEKAT_A", "station_id": "BEKAT_A", "station_name": "Bekat A", "dist": 2.2, "cx": 0.0, "age": 0.1}]
        cmd, sp = nav.step(_depth_st(front=3.0), 1.0, 0.75, qr_fresh, now=100.0)
        assert cmd == "S" and nav.state == "PAUSED" and sp and "Bekat A" in sp, f"AVTO must stop on QR sight: cmd={cmd} state={nav.state} sp={sp}"

        # 2. delivery stops immediately on seeing target QR even at 2.2 m
        nav.start_mission(["BEKAT_A"], return_base=False, speed=140, dwell_sec=8.0, approach_dist=0.65)
        cmd, sp = nav.step(_depth_st(front=3.0), 1.0, 0.75, qr_fresh, now=101.0)
        assert cmd == "S" and nav.state == "ARRIVED_WAIT" and sp and "Bekat A" in sp, f"Delivery must stop on QR sight: cmd={cmd} state={nav.state}"

        # 3. manual_block blocks forward on fresh QR, allows reverse & turn, unblocks when stale or stop_on_qr=False
        fake_qr = _FakeQrDet(qr_fresh)
        sl = SafetyLoop(None, None, nav=nav, qr_det=fake_qr)
        blk_fwd = sl.manual_block("M,140,140")
        assert blk_fwd and "Bekat A" in blk_fwd, f"Forward must be blocked on fresh QR: {blk_fwd}"
        assert sl.manual_block("M,-140,-140") is None, "Reverse must stay allowed"
        assert sl.manual_block("M,-140,140") is None, "Turn must stay allowed"

        fake_qr.items = [dict(qr_fresh[0], age=1.5)]
        assert sl.manual_block("M,140,140") is None, "Stale QR must NOT block forward"

        fake_qr.items = qr_fresh
        nav.update_config(stop_on_qr=False)
        assert sl.manual_block("M,140,140") is None, "stop_on_qr=False must NOT block forward"
    print("PASS: stop_on_qr (AVTO, Delivery, manual guard)")


def test_ld19_lidar():
    import time
    now = time.time()
    lid = Ld19Lidar(port="auto", config_path=None)
    raw = bytearray()
    for p in range(30):
        sa = p * 12.0
        ea = sa + 11.0
        pts = []
        for k in range(12):
            ang = sa + k
            if ang <= 20 or ang >= 340:
                d_mm = 1100
            elif 45 <= ang <= 135:
                d_mm = 1600
            elif 155 <= ang <= 205:
                d_mm = 2500
            else:
                d_mm = 5000
            if int(ang) == 270:
                d_mm = 300
            pts.append((d_mm, 200))
        raw.extend(build_ld19_packet(3600, sa, ea, pts, ts=p * 3))
    lid.feed_bytes(bytes(raw), now=now)
    lid.finalize_sweep(now=now)

    assert lid.good_pkts == 30 and lid.bad_crc == 0, f"pkt err: good={lid.good_pkts} bad={lid.bad_crc}"
    st = lid.status()
    assert st["ok"] is True
    assert 0.75 <= st["front"] <= 0.95, f"Expected bumper-adjusted front ~0.85m, got {st['front']}"
    assert 2.10 <= st["back"] <= 2.40, f"Expected bumper-adjusted back ~2.25m, got {st['back']}"
    assert st["left_min"] >= 4.0, f"Isolated 0.30m left spike must be filtered, got {st['left_min']}"
    assert st["nav_action"] == "LEFT", f"Expected LEFT toward open side, got {st['nav_action']}"

    jpg, seq = lid.jpeg()
    assert jpg is not None and seq >= 0 and jpg[:2] == b"\xff\xd8" and jpg[-2:] == b"\xff\xd9"

    g = LidarGuard()
    sc = g.update(st, 0.15, 0.45, now)
    assert sc == 1.0, f"Bumper front=0.85m with slow_dist=0.45m should yield scale=1.0, got {sc}"

    # Verify zero cross-sweep caching: clearing the 1.10m front obstacle immediately clears front on 1 single sweep
    raw_clear = bytearray()
    for p in range(30):
        sa = p * 12.0
        ea = sa + 11.0
        raw_clear.extend(build_ld19_packet(3600, sa, ea, [(5000, 200)] * 12, ts=p * 3))
    lid.feed_bytes(bytes(raw_clear), now=now + 0.1)
    lid.finalize_sweep(now=now + 0.1)
    st_clr = lid.status()
    assert st_clr["front"] >= 4.5, f"Expected immediate clear with zero EMA cache, got front={st_clr['front']}"
    print(f"PASS: LD19 LiDAR (front={st['front']}m -> clear={st_clr['front']}m, back={st['back']}m, left={st['left_min']}m, nav={st['nav_action']})")


def test_hybrid_sensor_fusion():
    class _Stub:
        def __init__(self, st):
            self._st = st
        def status(self):
            return dict(self._st)

    hp_ok = {"ok": True, "seq": 12, "front": 0.90, "cliff": 0.65, "blind": 0.1, "valid_ratio": 0.35, "nav_hint": "hp"}
    lid_ok = {"ok": True, "seq": 5, "front": 1.80, "cliff": 4.0, "blind": 0.0, "valid_ratio": 0.85, "nav_hint": "lid"}
    sl = SafetyLoop(_Stub(hp_ok), None, sensor_mode="hybrid", lidar=_Stub(lid_ok))
    f = sl._fused_status()
    assert f["front"] == 0.90 and f["cliff"] == 0.65 and f["nav_hint"] == "lid"

    # When LD19 is offline, HP60C protects automatically
    sl2 = SafetyLoop(_Stub(hp_ok), None, sensor_mode="hybrid", lidar=_Stub({"ok": False}))
    f2 = sl2._fused_status()
    assert f2["front"] == 0.90 and f2["cliff"] == 0.65 and f2["nav_hint"] == "hp"
    print("PASS: Hybrid LD19 + HP60C sensor fusion & fallback")


def test_slam_2d_3d_and_astar():
    import math
    def synth_room_scan(px, py, th, room_half=3.5, divider_y=1.2, divider_x_max=0.6):
        angs = np.deg2rad(np.arange(0, 360, 2, dtype=np.float32))
        dists = np.full(angs.shape, 8.0, dtype=np.float32)
        for i, a in enumerate(angs):
            wa = a + th
            dx, dy = math.sin(wa), math.cos(wa)
            ts = []
            if abs(dx) > 1e-4:
                for xw in (-room_half, room_half):
                    t = (xw - px) / dx
                    if t > 0.12 and abs(py + t * dy) <= room_half + 0.05:
                        ts.append(t)
            if abs(dy) > 1e-4:
                for yw in (-room_half, room_half):
                    t = (yw - py) / dy
                    if t > 0.12 and abs(px + t * dx) <= room_half + 0.05:
                        ts.append(t)
                # Internal divider wall along y = divider_y, x in [-room_half, divider_x_max]
                t = (divider_y - py) / dy
                if t > 0.12 and -room_half <= (px + t * dx) <= divider_x_max:
                    ts.append(t)
            if ts:
                dists[i] = min(ts)
        return angs, dists

    with tempfile.TemporaryDirectory() as td:
        mp = os.path.join(td, "room_map.npz")
        wp = os.path.join(td, "map_waypoints.json")
        sm = SlamMapper(map_path=mp, wp_path=wp)
        sm.start_mapping()

        # 1. Seed initial room scan at (0,0,0) + 3D HP60C box at x=2.0, fwd=0.95 (world y=1.20)
        a0, d0 = synth_room_scan(0.0, 0.0, 0.0)
        hp_pts = np.array([[2.0 + ix * 0.04, 0.95, 0.30] for ix in range(-4, 5)], dtype=np.float32)
        assert sm.update_scan(a0, d0, hp_pts_3d=hp_pts, esp_moving=True)
        assert sm.update_scan(a0, d0, hp_pts_3d=hp_pts, esp_moving=False)
        assert sm.has_map
        st = sm.status()
        assert st["cells_2d"] > 80 and st["cells_3d"] >= 4, f"Expected 2D+3D cells, got {st}"

        # 2. Shift robot by (0.12, 0.15, +24 deg) and verify widened +-30 deg scan matcher recovers pose
        true_x, true_y, true_th = 0.12, 0.15, math.radians(24.0)
        a1, d1 = synth_room_scan(true_x, true_y, true_th)
        sm.update_scan(a1, d1, esp_moving=True)
        err_pos = math.hypot(sm.px - true_x, sm.py - true_y)
        err_deg = abs(math.degrees(sm.th - true_th))
        assert err_pos <= 0.12 and err_deg <= 4.0, f"Scan matcher drift: pos={err_pos:.3f}m deg={err_deg:.1f} q={sm.last_match_q}"

        # 2b. Verify esp_rotating=True blocks 3D integration (no smear while turning)
        bad_hp = np.array([[-2.2, 0.90, 0.35], [-2.2, 0.92, 0.35]], dtype=np.float32)
        c3_before = sm.status()["cells_3d"]
        o3_before = float(sm.obs_3d.sum())
        sm.update_scan(a1, d1, hp_pts_3d=bad_hp, esp_moving=True, esp_rotating=True)
        assert sm.status()["cells_3d"] == c3_before and float(sm.obs_3d.sum()) == o3_before, "esp_rotating=True must NOT integrate 3D points!"

        # 3a. Direct clear line-of-sight must return an exact 2-point straight line
        sm.px, sm.py, sm.th = 0.0, 0.0, 0.0
        direct_path = sm.plan_path(1.6, 0.0)
        assert len(direct_path) == 2, f"Clear line-of-sight must return 2-point straight line, got {direct_path}"

        # 3b. Add waypoint across divider wall & verify string-pulled A* path clears 2D wall + 3D box (50x50 cm)
        rec = sm.add_waypoint(name="Ombor", x=0.0, y=2.3)
        path = sm.plan_path(rec["x"], rec["y"])
        assert len(path) >= 3, f"Expected string-pulled multi-segment path around divider, got len={len(path)}: {path}"
        # Check along every interpolated segment (not just vertices!)
        for i in range(len(path) - 1):
            ax, ay = path[i]
            bx, by = path[i + 1]
            for s in np.linspace(0.0, 1.0, 21):
                wx = ax + (bx - ax) * float(s)
                wy = ay + (by - ay) * float(s)
                assert not (-3.5 <= wx <= 0.55 and abs(wy - 1.2) < 0.25), f"Segment collided with 2D wall at ({wx:.2f},{wy:.2f})"
                assert not (abs(wx - 2.0) < 0.25 and abs(wy - 1.2) < 0.25), f"Segment collided with 3D box at ({wx:.2f},{wy:.2f})"

        # 4. Persistence, permanent map lock after save(), + JPEG rendering
        sm.save()
        assert sm.map_locked is True and sm.mode == "localize", "save() must lock map into localize mode"
        lo_saved = sm.log_odds_2d.copy()
        o3_saved = sm.obs_3d.copy()
        sm.update_scan(a1, d1, hp_pts_3d=bad_hp, esp_moving=True, esp_rotating=False)
        assert np.array_equal(sm.log_odds_2d, lo_saved) and np.array_equal(sm.obs_3d, o3_saved), "Locked map must NEVER change!"
        sm2 = SlamMapper(map_path=mp, wp_path=wp)
        assert sm2.has_map and sm2.map_locked and len(sm2.waypoints) == 1 and sm2.waypoints[0]["name"] == "Ombor"
        jpg, seq = sm.jpeg()
        assert jpg is not None and seq >= 1 and jpg[:2] == b"\xff\xd8" and jpg[-2:] == b"\xff\xd9"
    print(f"PASS: 2D+3D SLAM (err={err_pos:.3f}m/{err_deg:.1f}deg, A*={len(path)} pts, inflate={INFLATE_M}m, 50x50cm)")


def test_slam_straight_line_nav():
    import math
    with tempfile.TemporaryDirectory() as td:
        mp = os.path.join(td, "room_map.npz")
        wp = os.path.join(td, "map_waypoints.json")
        sm = SlamMapper(map_path=mp, wp_path=wp)
        sm.has_map = True
        sm.mode = "localize"
        sm.px = sm.py = sm.th = 0.0
        rec = sm.add_waypoint(name="Goal", x=0.0, y=3.0)
        sm.start_route([rec["id"]])
        assert len(sm.active_path) == 2, f"Expected straight 2-point path, got {sm.active_path}"

        # 1. After moving 1.2 m forward, nav_step MUST keep driving FORWARD (not back to path[0]!)
        sm.px, sm.py, sm.th = 0.0, 1.2, 0.0
        cmd, _ = sm.nav_step(1.0, 0.15, speed=170, now=100.0)
        l, r = _parse_cmd_pwm(cmd)
        assert l > 0 and r > 0 and not sm._pivoting, f"Must drive straight forward at y=1.2m, got {cmd}"

        # 2. Offset +0.12 m RIGHT of line -> must steer smoothly LEFT (0 < l < r)
        sm.px, sm.py, sm.th = 0.12, 1.2, 0.0
        sm._last_l = sm._last_r = 160
        cmd2, _ = sm.nav_step(1.0, 0.15, speed=170, now=100.1)
        l2, r2 = _parse_cmd_pwm(cmd2)
        assert 0 < l2 < r2, f"Right offset (+0.12m) must steer LEFT (0<l<r), got L={l2} R={r2}"

        # 3. Large heading error (+30 deg) enters pulsed pivot (pivot during 0..0.26s, STOP during 0.26..0.52s)
        sm.px, sm.py, sm.th = 0.0, 1.2, math.radians(-30.0)
        cmd_p1, _ = sm.nav_step(1.0, 0.15, speed=170, now=101.0)
        lp1, rp1 = _parse_cmd_pwm(cmd_p1)
        assert sm._pivoting and lp1 > 0 and rp1 == -lp1, f"Expected clockwise pivot pulse, got {cmd_p1}"
        cmd_p2, _ = sm.nav_step(1.0, 0.15, speed=170, now=101.30)
        assert cmd_p2 == "S", f"Expected settle pause 'S' in pivot cycle, got {cmd_p2}"

        # 4. Heading aligned within <= 8 deg exits pivot
        sm.th = math.radians(-5.0)
        cmd_ex, _ = sm.nav_step(1.0, 0.15, speed=170, now=101.6)
        assert not sm._pivoting and cmd_ex.startswith("M,"), f"Should exit pivot within 8 deg, got {cmd_ex}"

        # 5. Arrival within 0.22 m transitions to ARRIVED_WAIT and stops
        sm.px, sm.py = 0.0, 2.85
        cmd_ar, sp_ar = sm.nav_step(1.0, 0.15, speed=170, now=102.0)
        assert cmd_ar == "S" and sm.nav_state == "ARRIVED_WAIT" and sp_ar, f"Expected ARRIVED_WAIT, got {cmd_ar}/{sm.nav_state}"
    print("PASS: SLAM straight-line CTE tracking, pulsed pivot & arrival")


def test_slam_dynamic_obstacle_wait_and_bypass():
    import math
    with tempfile.TemporaryDirectory() as td:
        mp = os.path.join(td, "room_map.npz")
        wp = os.path.join(td, "map_waypoints.json")
        sm = SlamMapper(map_path=mp, wp_path=wp)
        sm.has_map = True
        sm.mode = "localize"
        sm.px = sm.py = sm.th = 0.0
        rec = sm.add_waypoint(name="Goal", x=0.0, y=3.0)
        sm.start_route([rec["id"]])
        assert len(sm.active_path) == 2

        t0 = 1000.0
        # 1. Wait countdown (0..6.5s) stays 'S' and announces 'yo'l bering' once
        c0, sp0 = sm.nav_step(0.0, 0.15, speed=170, now=t0, front_m=0.15, back_m=2.0)
        assert c0 == "S" and sp0 and "yo'l bering" in sp0, f"Expected initial wait speech, got {c0}/{sp0}"
        # 1b. Brief distance jitter (0.22m, guard_scale=0.5) must NOT reset countdown!
        c_jit, _ = sm.nav_step(0.5, 0.15, speed=170, now=t0 + 2.0, front_m=0.22, back_m=2.0)
        assert c_jit == "S" and sm._block_since == t0, f"Jitter must NOT reset countdown! cmd={c_jit} since={sm._block_since}"
        c1, sp1 = sm.nav_step(0.0, 0.15, speed=170, now=t0 + 4.0, front_m=0.15, back_m=2.0)
        assert c1 == "S" and sp1 is None, f"Should wait silently before timeout, got {c1}/{sp1}"
        assert float(sm._dyn_until.max()) == 0.0, "Must NOT stamp dynamic obstacle before timeout"

        # 2. Early full clear at t+5.0s resumes straight forward with zero dynamic obstacle cells
        c_clr, _ = sm.nav_step(1.0, 0.15, speed=170, now=t0 + 5.0, front_m=2.5, back_m=2.0)
        assert c_clr.startswith("M,") and sm._block_since is None and float(sm._dyn_until.max()) == 0.0

        # 3. Persistent obstacle >= 7.0s stamps temporary _dyn_until (without touching static map!),
        #    backs up safely, then replans bypass from backed-up pose and pivots sideways
        t1 = 1010.0
        lo_sum = float(np.abs(sm.log_odds_2d).sum())
        o3_sum = float(sm.obs_3d.sum())
        sm.nav_step(0.0, 0.15, speed=170, now=t1, front_m=0.15, back_m=2.0)
        c_bp, sp_bp = sm.nav_step(0.0, 0.15, speed=170, now=t1 + 7.2, front_m=0.15, back_m=2.0)
        assert sp_bp and "aylanib" in sp_bp, f"Expected bypass announcement, got {sp_bp}"
        assert c_bp.startswith("M,-") and sm._replan_after_backup is True, f"Expected safe backup & replan flag, got {c_bp}"
        assert float(sm._dyn_until.max()) > t1 + 20.0, "Temporary _dyn_until must be stamped"
        assert float(np.abs(sm.log_odds_2d).sum()) == lo_sum and float(sm.obs_3d.sum()) == o3_sum, "Static map must stay untouched!"

        # Simulate backing up 0.20 m -> after backup ends (0.60s), replans sideways bypass & pivots
        sm.px, sm.py, sm.th = 0.0, -0.20, 0.0
        c_pv, _ = sm.nav_step(0.0, 0.15, speed=170, now=t1 + 7.9, front_m=0.15, back_m=2.0)
        assert len(sm.active_path) >= 3, f"Expected bypass path with >=3 pts, got {sm.active_path}"
        p1x, p1y = sm.active_path[1]
        err1 = abs(math.degrees(math.atan2(p1x - sm.px, p1y - sm.py)))
        assert err1 > 18.0, f"Bypass must turn sideways around obstacle, got err={err1:.1f}deg path={sm.active_path}"
        lp, rp = _parse_cmd_pwm(c_pv)
        assert lp == -rp, f"While guard_scale=0.0, must pulsed-pivot sideways, got {c_pv}"

        # 3b. No-backup case (back_m=0.20) must STILL preserve nudged start_free_w and go sideways
        sm2 = SlamMapper(map_path=os.path.join(td, "r2.npz"), wp_path=os.path.join(td, "w2.json"))
        sm2.has_map = True
        sm2.mode = "localize"
        sm2.px = sm2.py = sm2.th = 0.0
        r2 = sm2.add_waypoint(name="Goal", x=0.0, y=3.0)
        sm2.start_route([r2["id"]])
        sm2.nav_step(0.0, 0.15, speed=170, now=t1, front_m=0.15, back_m=0.20)
        c_nb, sp_nb = sm2.nav_step(0.0, 0.15, speed=170, now=t1 + 7.2, front_m=0.15, back_m=0.20)
        assert sp_nb and "aylanib" in sp_nb and len(sm2.active_path) >= 3, f"No-backup bypass failed: {sm2.active_path}"
        assert c_nb == "S" or (_parse_cmd_pwm(c_nb)[0] == -_parse_cmd_pwm(c_nb)[1])

        # 4. Once clear, completes bypass and arrives at goal
        sm.px, sm.py = 0.0, 2.85
        c_ar, sp_ar = sm.nav_step(1.0, 0.15, speed=170, now=t1 + 12.0, front_m=0.3, back_m=2.0)
        assert c_ar == "S" and sm.nav_state == "ARRIVED_WAIT" and sp_ar

        # 5. After DYN_TTL_S expires, plan_path returns original 2-point straight line
        sm.px = sm.py = sm.th = 0.0
        p_after = sm.plan_path(0.0, 3.0, now=t1 + 7.2 + DYN_TTL_S + 1.0)
        assert len(p_after) == 2, f"Expired dynamic obstacle must restore 2-pt straight line, got {p_after}"
    print("PASS: SLAM dynamic obstacle 7s wait, jitter-hysteresis, backup-replan & sideways bypass")


def test_slam_global_relocalization_and_3d_map():
    import math
    def synth_asym_scan(px, py, th):
        # Asymmetric room: [-3, 3] x [-2.5, 2.5] + internal divider y=0.6 for x in [-3, 0.4]
        angs = np.deg2rad(np.arange(0, 360, 2, dtype=np.float32))
        dists = np.full(angs.shape, 8.0, dtype=np.float32)
        for i, a in enumerate(angs):
            wa = a + th
            dx, dy = math.sin(wa), math.cos(wa)
            ts = []
            if abs(dx) > 1e-4:
                for xw in (-3.0, 3.0):
                    t = (xw - px) / dx
                    if t > 0.12 and abs(py + t * dy) <= 2.55:
                        ts.append(t)
            if abs(dy) > 1e-4:
                for yw in (-2.5, 2.5):
                    t = (yw - py) / dy
                    if t > 0.12 and abs(px + t * dx) <= 3.05:
                        ts.append(t)
                t = (0.6 - py) / dy
                if t > 0.12 and -3.0 <= (px + t * dx) <= 0.4:
                    ts.append(t)
            if ts:
                dists[i] = min(ts)
        return angs, dists

    with tempfile.TemporaryDirectory() as td:
        mp = os.path.join(td, "room_map.npz")
        wp = os.path.join(td, "map_waypoints.json")
        sm = SlamMapper(map_path=mp, wp_path=wp)
        sm.start_mapping()

        # Seed map from multiple poses so room is thoroughly explored
        for px0, py0, th0 in ((0.0, 0.0, 0.0), (1.0, -0.5, 0.0), (1.2, 1.4, 0.0), (-1.2, -1.0, 0.0)):
            a, d = synth_asym_scan(px0, py0, th0)
            sm.px, sm.py, sm.th = px0, py0, th0
            rx, ry = d * np.sin(a), d * np.cos(a)
            sm._integrate_2d(px0, py0, th0, rx, ry)
            sm.has_map = True
        sm.px, sm.py, sm.th = 0.0, 0.0, 0.0
        hp_box = np.array([[2.0 + ix * 0.05, 0.85, 0.35] for ix in range(-4, 5)], dtype=np.float32)
        sm._integrate_3d(0.0, 0.0, 0.0, hp_box)
        sm._integrate_3d(0.0, 0.0, 0.0, hp_box)
        sm.save()
        lo_orig = sm.log_odds_2d.copy()

        # Corrupt pose to completely wrong location & heading
        sm.px, sm.py, sm.th = -2.0, -1.8, math.radians(165.0)
        true_x, true_y, true_th = 1.10, -0.80, math.radians(-72.0)
        a_t, d_t = synth_asym_scan(true_x, true_y, true_th)
        res = sm.relocalize(a_t, d_t)
        err_p = math.hypot(sm.px - true_x, sm.py - true_y)
        err_d = abs(math.degrees((sm.th - true_th + math.pi) % (2.0 * math.pi) - math.pi))
        assert res["ok"] and sm.localized, f"Global relocalize failed: {res}"
        assert err_p <= 0.20 and err_d <= 6.0, f"Global reloc inaccurate: err_p={err_p:.3f}m err_d={err_d:.1f}deg res={res}"
        assert np.array_equal(sm.log_odds_2d, lo_orig), "relocalize() must NOT alter saved 2D map!"

        # Test enrich_3d adds tall 3D height (>1.0 m) without modifying 2D walls
        sm.set_enrich_3d(True)
        tall_pts = np.array([[0.0, 1.0, 1.40], [0.05, 1.0, 1.40], [-0.05, 1.0, 1.40]], dtype=np.float32)
        sm.update_scan(a_t, d_t, hp_pts_3d=tall_pts, esp_moving=False, esp_rotating=False)
        assert float(sm.height_3d.max()) >= 1.35, f"enrich_3d should store tall height, got {sm.height_3d.max()}"
        assert np.array_equal(sm.log_odds_2d, lo_orig), "enrich_3d must NOT alter saved 2D walls!"

        # Test 3D isometric JPEG renderer
        jpg3d, _ = sm.jpeg_3d()
        assert jpg3d is not None and jpg3d[:2] == b"\xff\xd8" and jpg3d[-2:] == b"\xff\xd9"
    print(f"PASS: 360 global relocalize (err={err_p:.3f}m/{err_d:.1f}deg, q={res['match_q']}, {res['ms']}ms) & 3D map")


def test_slam_map_erase_clean_and_undo():
    from slam_map import ORIGIN as O
    with tempfile.TemporaryDirectory() as td:
        mp = os.path.join(td, "room_map.npz")
        wp = os.path.join(td, "map_waypoints.json")
        sm = SlamMapper(map_path=mp, wp_path=wp)
        sm.has_map = True
        sm.mode = "localize"
        sm.log_odds_2d[O - 50:O + 30, O - 50:O + 30] = -1.5  # explored floor
        # Real 30-cell 2D wall
        sm.log_odds_2d[O - 40, O - 40:O - 10] = 2.0
        # Real 12-cell 3D box near (1.0, 1.0) -> c=O+20, r=O-20
        sm.obs_3d[O - 21:O - 18, O + 19:O + 23] = 2.5
        sm.height_3d[O - 21:O - 18, O + 19:O + 23] = 0.45
        # Isolated 2-cell 2D and 3D specks
        sm.log_odds_2d[O - 5, O - 5:O - 3] = 2.0
        sm.obs_3d[O + 5, O + 5:O + 7] = 2.5
        sm.height_3d[O + 5, O + 5:O + 7] = 0.30

        lo_orig = sm.log_odds_2d.copy()
        o3_orig = sm.obs_3d.copy()

        res_c = sm.clean_noise(min_2d_blob=4, min_3d_blob=4)
        assert res_c["removed_2d"] == 2 and res_c["removed_3d"] == 2, f"Unexpected clean counts: {res_c}"
        assert float(sm.log_odds_2d[O - 40, O - 25]) > 0.75, "Real 2D wall must remain"
        assert float(sm.obs_3d[O - 20, O + 20]) > 1.35, "Real 3D box must remain"

        res_e = sm.erase_at(x=1.0, y=1.0, radius_m=0.35)
        assert res_e["erased_3d"] > 0 and float(sm.obs_3d[O - 20, O + 20]) == 0.0, f"Erase failed: {res_e}"

        assert sm.undo_edit() is True
        assert float(sm.obs_3d[O - 20, O + 20]) > 1.35, "Undo 1 must restore 3D box"
        assert sm.undo_edit() is True
        assert np.array_equal(sm.log_odds_2d, lo_orig) and np.array_equal(sm.obs_3d, o3_orig), "Undo 2 must restore specks"
        assert sm.undo_edit() is False
    print(f"PASS: SLAM map clean_noise, erase_at & multi-step undo")


def test_gpio_motor_bridge():
    import time
    from gpio_motors import GpioMotorBridge

    class FakeLgpio:
        def __init__(self):
            self.opened = False
            self.closed = False
            self.levels = {}
            self.pwm = {}
            self.freed = []
            self.events = []

        def gpiochip_open(self, chip):
            self.opened = True
            return 99

        def gpio_claim_output(self, h, pin, level=0):
            assert h == 99
            self.levels[pin] = level
            self.pwm[pin] = 0.0
            self.events.append(("claim", pin, level))

        def gpio_write(self, h, pin, level):
            assert h == 99
            self.levels[pin] = level
            self.events.append(("write", pin, level))

        def tx_pwm(self, h, pin, freq, duty):
            assert h == 99
            self.pwm[pin] = float(duty) if freq > 0 else 0.0
            self.events.append(("pwm", pin, freq, round(float(duty), 2)))

        def gpio_free(self, h, pin):
            assert h == 99
            self.freed.append(pin)

        def gpiochip_close(self, h):
            assert h == 99
            self.closed = True

    def assert_no_shoot_through(fg):
        assert not (fg.pwm.get(17, 0.0) > 0 and fg.pwm.get(27, 0.0) > 0), f"Left shoot-through: {fg.pwm}"
        assert not (fg.pwm.get(22, 0.0) > 0 and fg.pwm.get(23, 0.0) > 0), f"Right shoot-through: {fg.pwm}"

    def assert_all_low(fg):
        for p in (17, 27, 22, 23):
            assert fg.pwm.get(p, 0.0) == 0.0 and fg.levels.get(p, 0) == 0, f"Pin {p} not LOW: pwm={fg.pwm.get(p)} lvl={fg.levels.get(p)}"

    fg = FakeLgpio()
    with tempfile.TemporaryDirectory() as td:
        cfg_p = os.path.join(td, "motor_cfg.json")
        gm = GpioMotorBridge(cfg_path=cfg_p, watchdog_s=0.12, gpio_lib=fg)
        gm.start()
        try:
            assert fg.opened and gm.snapshot()["connected"] is True and gm.snapshot()["driver"] == "gpio"
            assert_all_low(fg)

            ok, msg = gm.send("PING")
            assert ok and msg == "PONG (GPIO)"

            # Forward
            gm.send("M,180,180")
            assert_no_shoot_through(fg)
            assert abs(fg.pwm[17] - (180 / 255.0 * 100.0)) < 0.05 and fg.pwm[27] == 0.0
            assert abs(fg.pwm[22] - (180 / 255.0 * 100.0)) < 0.05 and fg.pwm[23] == 0.0

            # Reverse
            gm.send("M,-150,-150")
            assert_no_shoot_through(fg)
            assert fg.pwm[17] == 0.0 and abs(fg.pwm[27] - (150 / 255.0 * 100.0)) < 0.05
            assert fg.pwm[22] == 0.0 and abs(fg.pwm[23] - (150 / 255.0 * 100.0)) < 0.05

            # Spin left
            gm.send("M,-140,140")
            assert_no_shoot_through(fg)
            assert fg.pwm[27] > 0 and fg.pwm[17] == 0.0 and fg.pwm[22] > 0 and fg.pwm[23] == 0.0

            # Stop
            gm.send("S")
            assert_all_low(fg)
            assert gm.snapshot()["mode"] == "STOP"

            # Invert & swap
            gm.configure({"invert_left": True, "invert_right": False, "swap_lr": True})
            assert_all_low(fg)
            gm.send("M,120,200")
            assert_no_shoot_through(fg)
            # swap: hw_l gets 200 then inverted -> -200 (pin 27); hw_r gets 120 -> +120 (pin 22)
            assert abs(fg.pwm[27] - (200 / 255.0 * 100.0)) < 0.05 and fg.pwm[17] == 0.0
            assert abs(fg.pwm[22] - (120 / 255.0 * 100.0)) < 0.05 and fg.pwm[23] == 0.0

            # SLOW scaling
            gm.send("SLOW,0.5")
            assert abs(fg.pwm[27] - (100 / 255.0 * 100.0)) < 0.05
            assert abs(fg.pwm[22] - (60 / 255.0 * 100.0)) < 0.05
            gm.send("SLOW,0.0")
            assert_all_low(fg)

            # Reset scale and test watchdog timeout
            gm.send("SLOW,1.0")
            gm.configure({"invert_left": False, "invert_right": False, "swap_lr": False})
            gm.send("M,160,160")
            assert fg.pwm[17] > 0 and fg.pwm[22] > 0
            time.sleep(0.28)
            assert_all_low(fg)
            assert gm.snapshot()["mode"] == "STOP" and gm.snapshot()["left"] == 0 and gm.snapshot()["right"] == 0
        finally:
            gm.stop()
        assert_all_low(fg)
        assert sorted(fg.freed) == [17, 22, 23, 27] and fg.closed
    print("PASS: GpioMotorBridge (always-LOW, no shoot-through, invert/swap, SLOW, watchdog, cleanup)")


def test_slam_multi_map_library():
    import json
    from slam_map import GRID_SIZE, ORIGIN as O
    with tempfile.TemporaryDirectory() as td:
        mp = os.path.join(td, "room_map.npz")
        wp = os.path.join(td, "map_waypoints.json")

        # Seed legacy 400x400 room_map.npz + map_waypoints.json directly (pre-library layout)
        lo0 = np.zeros((400, 400), dtype=np.float32)
        o30 = np.zeros((400, 400), dtype=np.float32)
        h30 = np.zeros((400, 400), dtype=np.float32)
        lo0[180, 180:220] = 2.0   # world y=+1.0m, x=-1.0..+1.0m
        o30[190, 190:195] = 2.5
        np.savez_compressed(mp, log_odds_2d=lo0, obs_3d=o30, height_3d=h30)
        with open(wp, "w", encoding="utf-8") as f:
            json.dump({"waypoints": [{"id": "wp_1", "name": "Bekat A", "x": 0.5, "y": 0.5, "yaw": 0.0}], "next_num": 2}, f)

        # Open -> must auto-pad legacy 400x400 to GRID_SIZE & auto-migrate into saved_maps/asosiy_xona
        sm = SlamMapper(map_path=mp, wp_path=wp)
        assert sm.log_odds_2d.shape == (GRID_SIZE, GRID_SIZE)
        assert float(sm.log_odds_2d[O - 20, O]) > 1.0, "Legacy wall must stay at world (0, +1.0m)"
        assert sm.active_map_id == "asosiy_xona", f"Expected asosiy_xona, got {sm.active_map_id}"
        assert len(sm.list_maps()) == 1 and sm.list_maps()[0]["wp_count"] == 1

        # new_map() must clear working grid & waypoints WITHOUT touching asosiy_xona on disk
        sm.new_map()
        assert sm.mode == "mapping" and sm.active_map_id is None and sm.waypoints == []
        assert len(sm.list_maps()) == 1

        # Build second room and save_map_as("2-xona")
        sm.has_map = True
        sm.log_odds_2d[O - 50, O - 50:O] = 2.2
        sm.waypoints = [{"id": "wp_2", "name": "Oshxona", "x": 1.0, "y": -0.5, "yaw": 0.0}]
        rec2 = sm.save_map_as("2-xona")
        assert rec2["id"] != "asosiy_xona" and rec2["name"] == "2-xona" and rec2["wp_count"] == 1
        assert len(sm.list_maps()) == 2

        # select_map("asosiy_xona") restores first map and waypoints, locked + reloc armed
        sm.select_map("asosiy_xona")
        assert sm.active_map_id == "asosiy_xona" and sm.map_locked is True and sm._need_global_reloc is True
        assert [w["name"] for w in sm.waypoints] == ["Bekat A"]
        assert float(sm.log_odds_2d[O - 20, O]) > 1.0 and float(sm.log_odds_2d[O - 50, O - 25]) == 0.0

        # Plain save() after new_map() auto-creates a new slot instead of overwriting asosiy_xona
        sm.new_map()
        sm.has_map = True
        sm.log_odds_2d[O + 10, O + 10:O + 40] = 2.0
        sm.save()
        assert sm.active_map_id not in (None, "asosiy_xona", rec2["id"])
        assert len(sm.list_maps()) == 3
        auto_id = sm.active_map_id

        # delete_map() removes only targeted map
        sm.delete_map(auto_id)
        assert {m["id"] for m in sm.list_maps()} == {"asosiy_xona", rec2["id"]}
    print("PASS: SLAM multi-map library (auto-migrate, legacy 400x400 pad, new_map, save_as, select_map, delete)")


def test_slam_large_area_100x100m_and_realistic_rgb():
    from slam_map import GRID_SIZE, RES, ORIGIN
    from perception import Perception, FLOOR, OBSTACLE

    assert GRID_SIZE * RES == 100.0, f"Expected 100m map span, got {GRID_SIZE * RES}"
    assert Ld19Lidar().max_range == 12.0, f"Expected default LD19 max_range=12.0, got {Ld19Lidar().max_range}"

    with tempfile.TemporaryDirectory() as td:
        mp = os.path.join(td, "room_map.npz")
        wp = os.path.join(td, "map_waypoints.json")
        sm = SlamMapper(map_path=mp, wp_path=wp)
        sm.has_map = True
        sm.px, sm.py, sm.th = 36.0, -36.0, 0.0
        angs = np.linspace(-np.pi, np.pi, 180, endpoint=False).astype(np.float32)
        keep = np.abs(angs) > 0.45   # leave north doorway open toward (36, -16)
        angs = angs[keep]
        dists = np.full(angs.size, 11.0, dtype=np.float32)
        rx = dists * np.sin(angs)
        ry = dists * np.cos(angs)
        with sm.lock:
            sm._integrate_2d(36.0, -36.0, 0.0, rx, ry)
        # South wall at (36, -47) -> c=ORIGIN+720, r=ORIGIN+940 (beyond old 60x60m ±30m limit!)
        assert float(sm.log_odds_2d[ORIGIN + 940, ORIGIN + 720]) > 0.5, "Far 36m+11m wall not mapped!"
        st = sm.status()
        assert st["map_size_m"] == 100.0 and st["realistic_rgb"] is True

        # Test Perception.colored_points_3d()
        per = Perception()
        per.labels = np.zeros((120, 160), dtype=np.uint8)
        per.x = np.linspace(-0.8, 0.8, 160, dtype=np.float32)[None, :].repeat(120, axis=0)
        per.fwd = np.full((120, 160), 1.5, dtype=np.float32)
        per.h = np.full((120, 160), 0.0, dtype=np.float32)
        per.labels[70:100, 50:110] = FLOOR
        per.labels[35:65, 65:95] = OBSTACLE
        per.h[35:65, 65:95] = 0.55
        bgr = np.zeros((240, 320, 3), dtype=np.uint8)
        bgr[:, :] = (40, 180, 90)        # green floor tint
        bgr[70:130, 130:190] = (30, 60, 220)  # red obstacle
        cpts = per.colored_points_3d(bgr, color_fx=443.6, max_pts=400)
        assert cpts.ndim == 2 and cpts.shape[1] == 7 and cpts.shape[0] > 50, f"Bad colored_points_3d shape: {cpts.shape}"

        with sm.lock:
            sm._integrate_color_3d(36.0, -36.0, 0.0, cpts)
            sm._map_seq += 1
        assert sm.status()["cells_rgb"] > 10, "RGB cells should be populated!"

        # Persist & reload color layers
        rec = sm.save_map_as("katta_zal")
        sm.new_map()
        assert sm.status()["cells_rgb"] == 0
        sm.select_map(rec["id"])
        assert sm.status()["cells_rgb"] > 10, "RGB texture must persist across save/select!"

        jpg2d, _ = sm.jpeg()
        jpg3d, _ = sm.jpeg_3d()
        assert jpg2d is not None and jpg2d[:2] == b"\xff\xd8" and jpg2d[-2:] == b"\xff\xd9"
        assert jpg3d is not None and jpg3d[:2] == b"\xff\xd8" and jpg3d[-2:] == b"\xff\xd9"
        xmin, xmax, ymin, ymax = sm._view_bounds
        assert xmin > 15.0 and ymax < -15.0, f"Viewport not centered on far area: {sm._view_bounds}"

        path = sm.plan_path(36.0, -16.0)
        assert len(path) >= 2, "Long-range plan_path failed!"
    print(f"PASS: SLAM 100x100m, 12m LD19 & HP60C RGB texture (rgb_cells={st['cells_rgb'] if False else len(cpts)}, bounds={[round(v, 1) for v in sm._view_bounds]})")


def test_dense3d_accumulate_voxel_and_floor_filter():
    import math
    from dense_3d import DenseCloudManager

    dm = DenseCloudManager(voxel_m=0.025)
    # 2 points in the same 2.5cm voxel (wall) + 1 floor point (is_floor=1)
    pts7 = np.array([
        [0.105, 1.005, 0.505, 0.0, 20.0, 40.0, 200.0],   # BGR
        [0.110, 1.010, 0.510, 0.0, 40.0, 60.0, 220.0],   # same voxel -> avg RGB=(210,50,30)
        [0.000, 1.200, 0.000, 1.0, 120.0, 130.0, 140.0], # floor
    ], dtype=np.float32)
    la = np.array([0.0, math.pi / 2.0, 0.0], dtype=np.float32)
    ld = np.array([2.0, 1.5, 0.05], dtype=np.float32)  # 0.05m filtered out

    r1 = dm.add_points(pts7, {"x": 1.0, "y": 2.0, "deg": 0.0}, lidar_ang=la, lidar_dist=ld, match_q=0.72)
    assert r1["added_raw"] == 3 and r1["total_voxels"] == 2 and r1["frames"] == 1
    st = dm.status()
    assert st["lidar_pts"] == 2 and st["include_floor"] is True

    # With floor disabled, floor point must be excluded
    dm.clear()
    dm.set_config(include_floor=False)
    r2 = dm.add_points(pts7, {"x": 0.0, "y": 0.0, "deg": 90.0}, match_q=0.65)
    assert r2["added_raw"] == 2 and r2["total_voxels"] == 1
    ply = dm.ply_bytes().decode("ascii")
    assert "element vertex 1\n" in ply and "210 50 30" in ply
    print("PASS: DenseCloudManager accumulation, voxel average & floor filter")


def test_dense3d_save_load_ply_and_webgl_payload():
    import math
    from dense_3d import DenseCloudManager

    with tempfile.TemporaryDirectory() as td:
        sp = os.path.join(td, "dense_cloud.npz")
        dm = DenseCloudManager(save_path=sp, voxel_m=0.025)
        rng = np.random.RandomState(42)
        pts = np.zeros((200, 7), dtype=np.float32)
        pts[:, 0] = rng.uniform(-1.0, 1.0, 200)
        pts[:, 1] = rng.uniform(0.4, 2.5, 200)
        pts[:, 2] = rng.uniform(0.0, 1.4, 200)
        pts[:, 4:7] = rng.uniform(30, 230, (200, 3))
        dm.add_points(
            pts,
            {"x": 1.2, "y": 0.8, "deg": 30.0},
            lidar_ang=np.linspace(-math.pi, math.pi, 36, endpoint=False, dtype=np.float32),
            lidar_dist=np.full(36, 2.2, dtype=np.float32),
            match_q=0.66,
        )
        dm.save()
        assert os.path.isfile(sp)

        dm2 = DenseCloudManager(save_path=sp, voxel_m=0.025)
        assert dm2.load() is True
        st2 = dm2.status()
        assert st2["frames"] == 1 and st2["voxels"] == dm.status()["voxels"] and st2["lidar_pts"] == 36

        wp = dm2.webgl_payload(max_pts=1000)
        assert wp["ok"] is True and wp["n_pts"] == st2["voxels"] and wp["n_lidar"] == 36
        assert len(wp["pos_b64"]) > 20 and len(wp["col_b64"]) > 20 and len(wp["lid_b64"]) > 20
        assert len(wp["traj"]) == 1

        ply = dm2.ply_bytes()
        assert ply.startswith(b"ply\nformat ascii 1.0\n")
        assert f"element vertex {st2['voxels']}\n".encode("ascii") in ply
    print("PASS: DenseCloudManager save/load, PLY export & WebGL payload")


def test_dense3d_auto_scan_stops_cleanly():
    import time
    from dense_3d import DenseCloudManager

    class FakeCam:
        ok = True
        def colored_points_3d(self, max_pts=25000):
            return np.array([[0.0, 1.0, 0.5, 0.0, 100.0, 150.0, 200.0]], dtype=np.float32), 1
        def status(self):
            return {"ok": True, "front": 2.0, "cliff": 4.0}

    class FakeEsp:
        def __init__(self):
            self.cmds = []
        def snapshot(self):
            return {"connected": True}
        def send(self, cmd):
            self.cmds.append(cmd)
            return True, "OK"

    esp = FakeEsp()
    dm = DenseCloudManager(cam=FakeCam(), esp=esp, voxel_m=0.025)
    dm.start_auto_scan(mode="pano360")
    time.sleep(0.18)
    assert dm.stop_scan() is True or dm.status()["scanning"] is False
    deadline = time.time() + 2.5
    while dm.status()["scanning"] and time.time() < deadline:
        time.sleep(0.05)
    assert dm.status()["scanning"] is False
    assert esp.cmds and esp.cmds[-1] == "S", f"Expected final STOP command, got {esp.cmds}"
    print("PASS: DenseCloudManager auto_scan clean abort & STOP safety")


def _sim_room_scan(px, py, th, walls, n_rays=180):
    """Ray-cast synthetic 2D wall segments [(x1, y1, x2, y2), ...] -> (angs, dists)."""
    import math
    angs = np.linspace(-math.pi, math.pi, n_rays, endpoint=False, dtype=np.float32)
    dists = np.full(n_rays, 11.8, dtype=np.float32)
    for i, a in enumerate(angs):
        wa = th + float(a)
        dx, dy = math.sin(wa), math.cos(wa)
        best = 11.8
        for x1, y1, x2, y2 in walls:
            sx, sy = x2 - x1, y2 - y1
            denom = dx * sy - dy * sx
            if abs(denom) < 1e-8:
                continue
            qx, qy = x1 - px, y1 - py
            t = (qx * sy - qy * sx) / denom
            u = (qx * dy - qy * dx) / denom
            if t > 0.05 and 0.0 <= u <= 1.0 and t < best:
                best = t
        dists[i] = best
    return angs, dists


def test_slam_fast_motion_and_corridor_no_slip():
    import math
    # Asymmetric 6x10 m rectangular room with doorway recess on right wall (mirrors user's real room)
    walls = [
        (-3.0, -5.0,  3.0, -5.0),
        (-3.0,  5.0,  3.0,  5.0),
        (-3.0, -5.0, -3.0,  5.0),
        ( 3.0, -5.0,  3.0,  1.2),
        ( 3.0,  1.2,  3.9,  1.2),
        ( 3.9,  1.2,  3.9,  2.8),
        ( 3.9,  2.8,  3.0,  2.8),
        ( 3.0,  2.8,  3.0,  5.0),
        ( 0.8, -1.8,  1.6, -1.8),  # internal pillar/table front
        ( 0.8, -1.8,  0.8, -0.9),
        ( 1.6, -1.8,  1.6, -0.9),
        ( 0.8, -0.9,  1.6, -0.9),
    ]
    sm = SlamMapper()
    sm.start_mapping()
    # Bootstrap initial map cleanly from (0, 0, 0)
    a0, d0 = _sim_room_scan(0.0, 0.0, 0.0, walls)
    sm.update_scan(a0, d0, esp_moving=False, now=1.0)
    for k in range(3):
        sm.update_scan(a0, d0, esp_moving=False, now=1.1 + 0.1 * k)
    sm.stop_mapping()
    assert sm.mode == "localize" and sm.has_map

    # 1. Fast straight driving: 0.45 m per scan x 6 scans (~4.5 m/s @ 10 Hz!)
    t = 2.0
    for step in range(1, 7):
        tx, ty, tth = 0.0, 0.45 * step, 0.0
        a, d = _sim_room_scan(tx, ty, tth, walls)
        sm.update_scan(a, d, esp_moving=True, now=t)
        t += 0.10
        err_m = math.hypot(sm.px - tx, sm.py - ty)
        err_deg = abs(math.degrees((sm.th - tth + math.pi) % (2 * math.pi) - math.pi))
        assert err_m < 0.08 and err_deg < 3.0, f"Fast straight step {step} drifted: err={err_m:.3f}m / {err_deg:.1f}deg (q={sm.last_match_q})"
        assert sm.last_match_q >= 0.28, f"Low q={sm.last_match_q} on fast straight step {step}"

    # 2. Fast spin: 30 deg per scan x 4 scans
    base_y = 0.45 * 6
    for step in range(1, 5):
        tx, ty, tth = 0.0, base_y, math.radians(30.0 * step)
        a, d = _sim_room_scan(tx, ty, tth, walls)
        sm.update_scan(a, d, esp_moving=True, now=t)
        t += 0.10
        err_m = math.hypot(sm.px - tx, sm.py - ty)
        err_deg = abs(math.degrees((sm.th - tth + math.pi) % (2 * math.pi) - math.pi))
        assert err_m < 0.08 and err_deg < 3.0, f"Fast turn step {step} drifted: err={err_m:.3f}m / {err_deg:.1f}deg (q={sm.last_match_q})"

    # 3. Inject sudden 1.15 m corridor slip (screenshot #1 scenario)
    with sm.lock:
        sm.py = base_y - 1.15
        sm._vx = sm._vy = sm._omega = 0.0
    a, d = _sim_room_scan(0.0, base_y, math.radians(120.0), walls)
    sm.update_scan(a, d, esp_moving=True, now=t)
    t += 0.10
    err_m = math.hypot(sm.px - 0.0, sm.py - base_y)
    err_deg = abs(math.degrees((sm.th - math.radians(120.0) + math.pi) % (2 * math.pi) - math.pi))
    assert err_m < 0.08 and err_deg < 3.0, f"Corridor 1.15m slip failed recovery: err={err_m:.3f}m / {err_deg:.1f}deg (q={sm.last_match_q}, conf={sm.last_conflict})"
    assert sm.last_conflict < 0.10, f"Expected low conflict after snap-back, got {sm.last_conflict}"

    # 4. Inject sudden 45 deg + 0.90 m spin+shift in mapping mode (screenshot #2 scenario)
    sm.start_mapping()
    before_occ = int(np.count_nonzero(sm.log_odds_2d > 0.75))
    tx, ty, tth = 0.40, 1.50, math.radians(30.0)
    with sm.lock:
        sm.px = tx - 0.90
        sm.py = ty
        sm.th = tth - math.radians(45.0)
        sm._vx = sm._vy = sm._omega = 0.0
    a, d = _sim_room_scan(tx, ty, tth, walls)
    sm.update_scan(a, d, esp_moving=True, esp_rotating=True, now=t)
    err_m = math.hypot(sm.px - tx, sm.py - ty)
    err_deg = abs(math.degrees((sm.th - tth + math.pi) % (2 * math.pi) - math.pi))
    after_occ = int(np.count_nonzero(sm.log_odds_2d > 0.75))
    assert err_m < 0.08 and err_deg < 3.0, f"45deg+0.90m mapping recovery failed: err={err_m:.3f}m / {err_deg:.1f}deg"
    assert after_occ == before_occ, "Rotating/recovery scan must not write ghost walls!"
    print(f"PASS: Fast-motion SLAM (0.45m/scan, 30deg/scan, 1.15m slip & 45deg+0.90m recovery, q={sm.last_match_q}, conf={sm.last_conflict}, ms={sm.last_match_ms})")


def test_slam_mapping_auto_relocalize_on_lost_track():
    import math
    walls = [
        (-2.5, -4.0,  2.5, -4.0),
        (-2.5,  4.0,  2.5,  4.0),
        (-2.5, -4.0, -2.5,  4.0),
        ( 2.5, -4.0,  2.5,  0.5),
        ( 2.5,  0.5,  3.5,  0.5),
        ( 3.5,  0.5,  3.5,  2.0),
        ( 3.5,  2.0,  2.5,  2.0),
        ( 2.5,  2.0,  2.5,  4.0),
        (-1.4,  2.4, -0.4,  2.4),  # asymmetric interior L-block (breaks 180° symmetry)
        (-0.4,  2.4, -0.4,  3.3),
    ]
    sm = SlamMapper()
    sm.start_mapping()
    a0, d0 = _sim_room_scan(0.0, 0.0, 0.0, walls)
    for k in range(6):
        sm.update_scan(a0, d0, esp_moving=False, now=1.0 + 0.1 * k)
    before_occ = int(np.count_nonzero(sm.log_odds_2d > 0.75))

    # Totally mismatched scan (e.g., kidnapped to a different hallway) must trigger auto-relocalize
    # without corrupting the map in mapping mode
    angs_bad = np.linspace(-math.pi, math.pi, 180, endpoint=False, dtype=np.float32)
    dists_bad = np.where(np.abs(angs_bad) < 1.2, 0.65, 9.5).astype(np.float32)
    sm.update_scan(angs_bad, dists_bad, esp_moving=True, now=2.0)
    sm.update_scan(angs_bad, dists_bad, esp_moving=True, now=2.1)
    assert sm._need_global_reloc is True, f"Mapping mode must trigger auto-relocalize after lost track (q={sm.last_match_q}, conf={sm.last_conflict}, streak={sm._low_q_streak})!"
    after_lost_occ = int(np.count_nonzero(sm.log_odds_2d > 0.75))
    assert after_lost_occ == before_occ, "Lost-track scans must not corrupt map in mapping mode!"

    true_x, true_y, true_th = -0.8, 1.4, math.radians(170.0)
    a_far, d_far = _sim_room_scan(true_x, true_y, true_th, walls)
    res = sm.relocalize(a_far, d_far)
    err_m = math.hypot(sm.px - true_x, sm.py - true_y)
    err_deg = abs(math.degrees((sm.th - true_th + math.pi) % (2 * math.pi) - math.pi))
    assert sm.mode == "mapping", f"relocalize must preserve mapping mode, got {sm.mode}"
    assert res["ok"] and err_m < 0.15 and err_deg < 5.0, f"Auto-reloc failed: err={err_m:.3f}m / {err_deg:.1f}deg res={res}"
    print(f"PASS: Mapping auto-relocalize (mode={sm.mode}, err={err_m:.3f}m/{err_deg:.1f}deg, q={res['match_q']}, ms={res['ms']})")


def _build_two_corridor_slam(gf=None, half_m=8.0, pillar_y0=-3.0, pillar_y1=3.0):
    """Create a symmetric/asymmetric 2-corridor map: shorter Corridor A (x=-1.6), longer clear Corridor B (x=+2.2)."""
    from slam_map import ORIGIN, RES, GRID_SIZE
    sm = SlamMapper(graph_floor=gf)
    sm.log_odds_2d.fill(0.0)
    def rect(x0, x1, y0, y1, val):
        c0 = max(0, int(round(ORIGIN + x0 / RES)))
        c1 = min(GRID_SIZE, int(round(ORIGIN + x1 / RES)))
        r0 = max(0, int(round(ORIGIN - y1 / RES)))
        r1 = min(GRID_SIZE, int(round(ORIGIN - y0 / RES)))
        sm.log_odds_2d[r0:r1, c0:c1] = val
    # Free floor interior
    rect(-half_m + 0.5, half_m - 0.5, -half_m + 0.5, half_m - 0.5, -1.8)
    # Outer walls
    rect(-half_m, half_m, half_m - 0.3, half_m, 3.0)
    rect(-half_m, half_m, -half_m, -half_m + 0.3, 3.0)
    rect(-half_m, -half_m + 0.3, -half_m, half_m, 3.0)
    rect(half_m - 0.3, half_m, -half_m, half_m, 3.0)
    # Central divider separating Corridor A (left, x=-2.2..0) and Corridor B (right, x=1.4..4.5)
    rect(-0.3, 0.9, pillar_y0, pillar_y1, 3.0)
    # Narrow bottleneck pinch in Corridor A (leaves ~1.1 m clear for 50x50cm robot!)
    rect(-half_m + 0.3, -2.5, -0.4, 0.4, 3.0)
    sm.has_map = True
    sm.mode = "localize"
    sm.map_locked = True
    sm.px, sm.py, sm.th = -1.3, -5.2, 0.0
    sm._score_dirty = True
    return sm


def test_graph_floor_extraction_and_stgnn_inference():
    from graph_floor import GraphFloorEngine

    gf = GraphFloorEngine(enabled=True, show_overlay=True, risk_weight=2.0)
    sm = _build_two_corridor_slam(gf=gf, half_m=8.0)
    sm.add_waypoint("Start", x=-1.3, y=-5.2)
    sm.add_waypoint("Goal", x=-1.0, y=5.2)
    n = sm.rebuild_graph_floor()
    st0 = gf.status()
    assert n >= 10 and st0["edges"] >= n, f"Expected rich corridor graph, got {st0}"
    assert st0["bottlenecks"] >= 1, f"Expected bottleneck detection in narrow Corridor A, got {st0}"
    assert st0["infer_ms"] < 25.0, f"ST-GNN inference too slow on PC: {st0['infer_ms']}ms"

    # Inject obstacle inside Corridor A and verify bounded risk + 2-hop spatial wave propagation
    ev = gf.observe_obstacle(-1.4, 0.0, severity=1.0, now=100.0)
    assert ev is not None
    bi = ev["node"]
    risk = gf._node_risk.copy()
    assert np.all((risk >= 0.0) & (risk <= 1.0)), "Risk must be bounded in [0, 1]"
    nbrs = [nb for nb, _, _ in gf.adj[bi]]
    assert nbrs, "Hotspot node must have neighbors"
    # Far nodes (> 7 m away) must have strictly lower risk than hotspot & immediate neighbor
    dists_from_hot = np.hypot(gf.nodes_xy[:, 0] - gf.nodes_xy[bi, 0], gf.nodes_xy[:, 1] - gf.nodes_xy[bi, 1])
    far_idx = int(np.argmax(dists_from_hot))
    max_nbr_risk = max(float(risk[j]) for j in nbrs)
    assert float(risk[bi]) > float(risk[far_idx]) + 0.25, f"Hotspot must exceed far risk: hot={risk[bi]:.3f}, far={risk[far_idx]:.3f}"
    assert max_nbr_risk > float(risk[far_idx]) + 0.05, f"2-hop wave must lift neighbor risk: nbr={max_nbr_risk:.3f}, far={risk[far_idx]:.3f}"
    print(f"PASS: Graph-Floor extraction & ST-GNN ({n} nodes, {st0['edges']} edges, bn={st0['bottlenecks']}, hot={risk[bi]:.2f} > nbr={max_nbr_risk:.2f} > far={risk[far_idx]:.2f}, {st0['infer_ms']:.2f}ms)")


def test_graph_floor_temporal_learning_and_reroute():
    from graph_floor import GraphFloorEngine

    gf = GraphFloorEngine(enabled=True, show_overlay=True, risk_weight=3.0)
    sm = _build_two_corridor_slam(gf=gf, half_m=8.0)
    sm.rebuild_graph_floor()

    # Clear path: robot at (-1.3, -5.2) -> goal at (-1.0, 5.2) goes straight through shorter Corridor A
    p_clear = sm.plan_path(-1.0, 5.2)
    assert len(p_clear) >= 2
    min_x_clear = min(p[0] for p in p_clear)

    # Repeatedly report congestion/blocks + peer robot in Corridor A
    for k in range(5):
        gf.observe_obstacle(-1.4, 0.0, severity=1.0, now=200.0 + k)
    gf.update_peer("robot_2", x=-1.4, y=0.2, vx=0.0, vy=-0.2, target_x=-1.3, target_y=-3.0, now=205.0)
    st = gf.status()
    assert st["train_updates"] >= 5 and st["peers"] == 1
    risk_a = gf.segment_risk(-1.4, -2.5, -1.4, 2.5)
    risk_b = gf.segment_risk(2.6, -2.5, 2.6, 2.5)
    assert risk_a > risk_b + 0.25, f"Corridor A risk ({risk_a:.3f}) must clearly exceed Corridor B ({risk_b:.3f})"

    # Now plan_path MUST reroute around congested Corridor A via Corridor B (x > 1.0)!
    p_reroute = sm.plan_path(-1.0, 5.2)
    assert len(p_reroute) >= 3, f"Expected multi-segment reroute around Corridor A, got {p_reroute}"
    max_x_mid = max(p[0] for p in p_reroute)
    assert max_x_mid > 1.0, f"Expected reroute through Corridor B (x > 1.0), got path={p_reroute} (clear min_x={min_x_clear:.2f})"
    print(f"PASS: Graph-Floor online learning & reroute (risk_A={risk_a:.2f} vs B={risk_b:.2f}, updates={st['train_updates']}, max_x={max_x_mid:.2f}m)")


def test_graph_floor_large_60m_planning_speed_and_persistence():
    import time
    from graph_floor import GraphFloorEngine

    with tempfile.TemporaryDirectory() as td:
        gp = os.path.join(td, "gf_state.npz")
        gf = GraphFloorEngine(save_path=gp, enabled=True, show_overlay=True, risk_weight=2.2)
        sm = _build_two_corridor_slam(gf=gf, half_m=28.0, pillar_y0=-8.0, pillar_y1=8.0)
        n = sm.rebuild_graph_floor()
        assert 20 <= n <= 320, f"Adaptive stride must keep node count bounded on 60m map, got {n}"
        gf.observe_obstacle(-1.5, 0.0, severity=1.0, now=300.0)
        gf.update_peer("fleet_b", x=5.0, y=10.0, now=300.0)

        t0 = time.perf_counter()
        path = sm.plan_path(12.0, 18.0)
        route_ms = (time.perf_counter() - t0) * 1000.0
        assert len(path) >= 2 and route_ms < 250.0, f"60m GF route check failed: len={len(path)}, ms={route_ms:.1f}"

        # Overlay JPEG renders cleanly
        jpg, _ = sm.jpeg()
        assert jpg is not None and jpg[:2] == b"\xff\xd8" and jpg[-2:] == b"\xff\xd9"

        # Save / load round-trip preserves weights, config, and hotspot memory
        gf.save()
        assert os.path.isfile(gp)
        gf2 = GraphFloorEngine(save_path=gp)
        assert gf2.load() is True
        assert gf2.status()["train_updates"] == gf.status()["train_updates"]
        assert abs(gf2.risk_weight - 2.2) < 1e-3
        print(f"PASS: Graph-Floor 60m hall & persistence ({n} nodes, route={route_ms:.1f}ms, infer={gf.status()['infer_ms']:.2f}ms, jpg={len(jpg)//1024}KB)")


def test_system_monitor():
    mon = SystemMonitor(cache_s=0.1, throttle_s=1.0)
    s = mon.snapshot()
    for key in ("temp_c", "cpu_pct", "ram_pct", "throttled", "throttled_now"):
        assert key in s, f"Missing key in SystemMonitor snapshot: {key}"
    print(f"PASS: SystemMonitor (temp={s['temp_c']}C, cpu={s['cpu_pct']}%, ram={s['ram_pct']}%)")


if __name__ == "__main__":
    test_qr_roundtrip()
    test_qr_png_roundtrip()
    test_printable_sheet()
    test_floor_vision()
    test_floor_vs_wall_separation()
    test_floor_stains_ignored()
    test_lidar_noise_filtering()
    test_ld19_lidar()
    test_hybrid_sensor_fusion()
    test_slam_2d_3d_and_astar()
    test_slam_straight_line_nav()
    test_slam_dynamic_obstacle_wait_and_bypass()
    test_slam_global_relocalization_and_3d_map()
    test_slam_map_erase_clean_and_undo()
    test_slam_multi_map_library()
    test_slam_large_area_100x100m_and_realistic_rgb()
    test_hybrid_rgb_3d_fusion()
    test_delivery_fsm_and_safety()
    test_stop_on_qr_sight()
    test_lidar_guard_blind_zone()
    test_gpio_motor_bridge()
    test_dense3d_accumulate_voxel_and_floor_filter()
    test_dense3d_save_load_ply_and_webgl_payload()
    test_dense3d_auto_scan_stops_cleanly()
    test_slam_fast_motion_and_corridor_no_slip()
    test_slam_mapping_auto_relocalize_on_lost_track()
    test_graph_floor_extraction_and_stgnn_inference()
    test_graph_floor_temporal_learning_and_reroute()
    test_graph_floor_large_60m_planning_speed_and_persistence()
    test_system_monitor()
    print("ALL_TESTS_PASSED")
