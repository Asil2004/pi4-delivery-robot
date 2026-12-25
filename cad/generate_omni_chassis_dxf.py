"""
generate_omni_chassis_dxf.py
----------------------------
Mechanically verified parametric laser-cut DXF generator for the
Parallel Omni (210 x 165 mm) 2-deck autonomous robot prototype (3 mm stock).

Shared Z-stack (Z = 0 = floor):
  Wheels (Ø60 mm omni): axle Z = 30.0 mm (X = ±60, |Y| = 72..94)
  TT gearmotors:        Z = 18.75..41.25 mm (|Y| = 44.6..63.4; shaft -> well)
  P1_BOTTOM_DECK (3mm): Z = 42.0..45.0 mm (clears TT motors by 0.75 mm)
  P3_PILLAR / P4 (50mm):Z = 45.0..95.0 mm (double-locked front bulkhead!)
  P2_TOP_DECK (3mm):    Z = 95.0..98.0 mm (solid deck, 35 mm above wheels!)
  P6/P7 OV3660 mast:    Z = 98.0..133.0 mm (31 mm inner gap, 18° down, Ø7.2)

Layers (mm units, DXF R2010):
  CUT     -> ACI 1 (Red)   : through-cuts
  ENGRAVE -> ACI 5 (Blue)  : labels, joint IDs, component placement outlines
  FRAME   -> ACI 3 (Green) : outer sheet boundary (540 x 380 mm)
"""

import math
import os
import ezdxf
from ezdxf.enums import TextEntityAlignment
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle as MplCircle

# ---------------------------------------------------------------------------
# PARAMETRIC SETTINGS (edit T / CLEARANCE for 4 mm material if needed)
# ---------------------------------------------------------------------------
T = 3.0                 # Material thickness (mm)
CLEARANCE = -0.10       # Slot clearance (mm); negative = press-fit for ~0.15 mm kerf
SLOT_W = T + CLEARANCE  # Actual cut slot width (2.90 mm for 3 mm stock)
TAB_L = 10.0            # Standard tab length (mm)
M3_D = 3.2              # M3 screw clearance hole diameter (mm)

DECK_L = 210.0          # X dimension (mm)
DECK_W = 165.0          # Y dimension (mm)
HALF_L = DECK_L / 2.0
HALF_W = DECK_W / 2.0
DECK_GAP = 50.0         # Clear height between Deck 1 top (45) and Deck 2 bottom (95)

SHEET_W = 540.0
SHEET_H = 380.0

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
DXF_PATH = os.path.join(OUT_DIR, "omni_robot_chassis_3mm.dxf")
PNG_PATH = os.path.join(OUT_DIR, "omni_robot_chassis_3mm_preview.png")

PART_BBOXES = []


def add_bbox(name, x0, y0, x1, y1):
    PART_BBOXES.append((name, min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))


def arc_pts(cx, cy, r, a0_deg, a1_deg, steps=8):
    return [
        (cx + r * math.cos(math.radians(a0_deg + (a1_deg - a0_deg) * (i / steps))),
         cy + r * math.sin(math.radians(a0_deg + (a1_deg - a0_deg) * (i / steps))))
        for i in range(steps + 1)
    ]


def poly_cut(msp, pts, layer="CUT", close=True):
    return msp.add_lwpolyline(pts, close=close, dxfattribs={"layer": layer})


def rect_pts(cx, cy, w, h, r=0.0):
    hw, hh = w / 2.0, h / 2.0
    if r <= 0.01:
        return [(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)]
    r = min(r, hw, hh)
    pts = []
    pts += arc_pts(cx + hw - r, cy - hh + r, r, -90, 0, 8)
    pts += arc_pts(cx + hw - r, cy + hh - r, r, 0, 90, 8)
    pts += arc_pts(cx - hw + r, cy + hh - r, r, 90, 180, 8)
    pts += arc_pts(cx - hw + r, cy - hh + r, r, 180, 270, 8)
    return pts


def slot(msp, cx, cy, length, width, horiz=True, layer="CUT"):
    w, h = (length, width) if horiz else (width, length)
    poly_cut(msp, rect_pts(cx, cy, w, h, r=0.0), layer=layer)


def hole(msp, cx, cy, d, layer="CUT"):
    msp.add_circle((cx, cy), d / 2.0, dxfattribs={"layer": layer})


def label(msp, txt, x, y, height=3.4, rot=0.0, layer="ENGRAVE"):
    t = msp.add_text(txt, dxfattribs={"layer": layer, "height": height, "rotation": rot})
    t.set_placement((x, y), align=TextEntityAlignment.MIDDLE_CENTER)
    return t


def engrave_rect(msp, cx, cy, w, h, layer="ENGRAVE"):
    poly_cut(msp, rect_pts(cx, cy, w, h, r=0.0), layer=layer)


def bottom_deck_outer_pts(ox, oy):
    """210 x 165 mm with R6 outer corners & 4 wheel wells recessed to |Y|=63.5 mm."""
    r = 6.0
    wx0, wx1 = 26.0, 94.0
    wy = 63.5   # Flush with outer face of TT gearbox (63.4 mm) for full shaft reach
    rf = 2.5

    p = []
    # Bottom edge: left -> right (strictly monotonic in X)
    p += arc_pts(-HALF_L + r, -HALF_W + r, r, 180, 270, 8)
    p += [(-wx1 - rf, -HALF_W), (-wx1, -HALF_W + rf)]
    p += [(-wx1, -wy - rf), (-wx1 + rf, -wy), (-wx0 - rf, -wy), (-wx0, -wy - rf)]
    p += [(-wx0, -HALF_W + rf), (-wx0 + rf, -HALF_W)]
    p += [(wx0 - rf, -HALF_W), (wx0, -HALF_W + rf)]
    p += [(wx0, -wy - rf), (wx0 + rf, -wy), (wx1 - rf, -wy), (wx1, -wy - rf)]
    p += [(wx1, -HALF_W + rf), (wx1 + rf, -HALF_W)]
    p += arc_pts(HALF_L - r, -HALF_W + r, r, -90, 0, 8)
    # Right edge (FRONT) -> Top edge: right -> left
    p += arc_pts(HALF_L - r, HALF_W - r, r, 0, 90, 8)
    p += [(wx1 + rf, HALF_W), (wx1, HALF_W - rf)]
    p += [(wx1, wy + rf), (wx1 - rf, wy), (wx0 + rf, wy), (wx0, wy + rf)]
    p += [(wx0, HALF_W - rf), (wx0 - rf, HALF_W)]
    p += [(-wx0 + rf, HALF_W), (-wx0, HALF_W - rf)]
    p += [(-wx0, wy + rf), (-wx0 - rf, wy), (-wx1 + rf, wy), (-wx1, wy + rf)]
    p += [(-wx1, HALF_W - rf), (-wx1 - rf, HALF_W)]
    p += arc_pts(-HALF_L + r, HALF_W - r, r, 90, 180, 8)
    return [(ox + x, oy + y) for (x, y) in p]


def build_bottom_deck(msp, ox, oy):
    poly_cut(msp, bottom_deck_outer_pts(ox, oy))
    add_bbox("P1_BOTTOM_DECK", ox - HALF_L, oy - HALF_W, ox + HALF_L, oy + HALF_W)

    label(msp, "P1_BOTTOM_DECK (1x) 210x165", ox, oy - 35.0, height=3.1)
    label(msp, "OLD ->", ox + 78, oy + 36, height=3.4)

    # Inter-deck pillar slots (J1..J4) + backup M3 holes
    for jid, px, py in [("J1", 96.0, 52.0), ("J2", 96.0, -52.0), ("J3", -96.0, 52.0), ("J4", -96.0, -52.0)]:
        slot(msp, ox + px, oy + py, TAB_L, SLOT_W, horiz=False)
        label(msp, jid, ox + px - 6.5, oy + py, height=2.9)

    for sx, sy in [(98.0, 34.0), (98.0, -34.0), (-98.0, 34.0), (-98.0, -34.0), (0.0, 74.0), (0.0, -74.0)]:
        hole(msp, ox + sx, oy + sy, M3_D)

    # Front HC-SR04 bulkhead bottom slots (J5B)
    for py in (20.0, -20.0):
        slot(msp, ox + 96.0, oy + py, TAB_L, SLOT_W, horiz=False)
    label(msp, "J5B", ox + 88.0, oy, height=2.9)

    # 4x TT motor mounting: inner vertical tab (P5_TT_TAB) + rear can cradle (P5_TT_SADDLE)
    for mname, sx, sy in [("M1", 1, 1), ("M2", 1, -1), ("M3", -1, 1), ("M4", -1, -1)]:
        # Inner tab slot flush with gearbox inner face (44.6 mm)
        slot(msp, ox + sx * 40.0, oy + sy * 43.0, TAB_L, SLOT_W, horiz=True)
        # Rear DC motor can cradle slot
        slot(msp, ox + sx * 16.0, oy + sy * 54.0, TAB_L, SLOT_W, horiz=False)
        label(msp, mname, ox + sx * 56.0, oy + sy * 54.0, height=3.2)
        label(msp, "TT", ox + sx * 40.0, oy + sy * 37.5, height=2.6)
        label(msp, "S", ox + sx * 16.0, oy + sy * 63.0, height=2.6)

    # REAR: Arduino Uno R3 + L293D (USB-B faces -X back edge for easy flashing!)
    ux0, uy0 = -88.0, -26.65
    engrave_rect(msp, ox + ux0 + 34.3, oy + uy0 + 26.65, 68.6, 53.3)
    label(msp, "UNO+L293D", ox + ux0 + 36.0, oy, height=3.5)
    label(msp, "<-USB", ox + ux0 + 9.0, oy + 14.0, height=2.6)
    for hx, hy in [(14.0, 2.5), (15.2, 50.8), (66.0, 7.6), (66.0, 35.6)]:
        hole(msp, ox + ux0 + hx, oy + uy0 + hy, M3_D)

    # EXACT CENTER (0, 0): MPU6050 IMU
    engrave_rect(msp, ox, oy, 21.0, 16.0)
    label(msp, "IMU", ox, oy + 12.0, height=2.9)
    hole(msp, ox, oy + 7.62, M3_D)
    hole(msp, ox, oy - 7.62, M3_D)

    # FRONT: 2S 18650 Battery pack (transverse 41 x 76 mm, X in [24, 65])
    bx = 44.5
    engrave_rect(msp, ox + bx, oy, 41.0, 76.0)
    label(msp, "2S 18650", ox + bx, oy, height=3.3, rot=90)
    for hy in (20.0, -20.0):
        hole(msp, ox + bx, oy + hy, M3_D)
    for sx in (19.5, 69.5):
        slot(msp, ox + sx, oy, 14.0, 3.5, horiz=False)

    # Wire tie / routing slots
    for cx, cy in [(-14.0, 28.0), (-14.0, -28.0), (76.0, 22.0), (76.0, -22.0)]:
        slot(msp, ox + cx, oy + cy, 10.0, 3.5, horiz=False)


def build_top_deck(msp, ox, oy):
    """Solid 210 x 165 mm deck with R8 corners (35 mm above Ø60 mm wheels!)."""
    poly_cut(msp, rect_pts(ox, oy, DECK_L, DECK_W, r=8.0))
    add_bbox("P2_TOP_DECK", ox - HALF_L, oy - HALF_W, ox + HALF_L, oy + HALF_W)

    label(msp, "P2_TOP_DECK (1x) 210x165 (BUTUN)", ox - 28, oy + 65, height=3.5)
    label(msp, "OLD ->", ox + 76, oy + 52, height=3.4)

    # Matching inter-deck pillar slots (J1..J4) + backup M3 holes
    for jid, px, py in [("J1", 96.0, 52.0), ("J2", 96.0, -52.0), ("J3", -96.0, 52.0), ("J4", -96.0, -52.0)]:
        slot(msp, ox + px, oy + py, TAB_L, SLOT_W, horiz=False)
        label(msp, jid, ox + px - 6.5, oy + py, height=2.9)

    for sx, sy in [(98.0, 34.0), (98.0, -34.0), (-98.0, 34.0), (-98.0, -34.0), (0.0, 74.0), (0.0, -74.0)]:
        hole(msp, ox + sx, oy + sy, M3_D)

    # Matching HC-SR04 bulkhead top slots (J5T)
    for py in (20.0, -20.0):
        slot(msp, ox + 96.0, oy + py, TAB_L, SLOT_W, horiz=False)
    label(msp, "J5T", ox + 96.0, oy, height=2.8)

    # Cargo zone (114 x 114 mm) + 4 strap slots
    engrave_rect(msp, ox - 35.0, oy, 114.0, 114.0)
    label(msp, "YUK <= 400g", ox - 35.0, oy + 6.0, height=4.2)
    label(msp, "114x114 mm", ox - 35.0, oy - 6.0, height=3.2)
    for sx, sy in [(-78.0, 48.0), (-78.0, -48.0), (8.0, 48.0), (8.0, -48.0)]:
        slot(msp, ox + sx, oy + sy, 14.0, 3.5, horiz=True)

    # Wire pass-through slot between cargo & ESP32
    slot(msp, ox + 31.0, oy, 22.0, 8.0, horiz=False)

    # Freenove ESP32-S3 WROOM (28 x 64 mm transverse, camera FPC faces +X!)
    engrave_rect(msp, ox + 56.0, oy, 28.0, 64.0)
    label(msp, "ESP32-S3", ox + 56.0, oy, height=3.4, rot=90)

    # Camera mast slots (J6): X=+85, Y=±17 mm (31.0 mm clear gap for P7_CAM_PLATE!)
    for py in (17.0, -17.0):
        slot(msp, ox + 85.0, oy + py, TAB_L, SLOT_W, horiz=True)
    label(msp, "J6", ox + 85.0, oy, height=2.9)


def build_pillar(msp, x0, y0, jid):
    """P3_PILLAR: 50 mm clear between decks, 18 mm wide, 10xT tabs top & bottom."""
    w, h, tw, th = 18.0, DECK_GAP, TAB_L, T
    pts = [
        (x0 + (w - tw) / 2, y0),
        (x0 + (w + tw) / 2, y0),
        (x0 + (w + tw) / 2, y0 + th),
        (x0 + w, y0 + th),
        (x0 + w, y0 + th + h),
        (x0 + (w + tw) / 2, y0 + th + h),
        (x0 + (w + tw) / 2, y0 + 2 * th + h),
        (x0 + (w - tw) / 2, y0 + 2 * th + h),
        (x0 + (w - tw) / 2, y0 + th + h),
        (x0, y0 + th + h),
        (x0, y0 + th),
        (x0 + (w - tw) / 2, y0 + th),
    ]
    poly_cut(msp, pts)
    add_bbox(f"P3_{jid}", x0, y0, x0 + w, y0 + h + 2 * th)
    label(msp, "P3", x0 + w / 2, y0 + th + h / 2 + 4.5, height=3.1)
    label(msp, jid, x0 + w / 2, y0 + th + h / 2 - 4.5, height=3.3)


def build_hcsr04_bulkhead(msp, x0, y0):
    """P4_HCSR04_MOUNT: exact 50 mm height matching Deck 1->2, double-locked J5B/J5T."""
    w, h, th, tw = 56.0, DECK_GAP, T, TAB_L
    # Tabs centered at x0+8 and x0+48 (40 mm c/c matching Y=±20 mm on BOTH decks!)
    pts = [
        (x0, y0 + th),
        (x0 + 8.0 - tw / 2, y0 + th), (x0 + 8.0 - tw / 2, y0),
        (x0 + 8.0 + tw / 2, y0), (x0 + 8.0 + tw / 2, y0 + th),
        (x0 + 48.0 - tw / 2, y0 + th), (x0 + 48.0 - tw / 2, y0),
        (x0 + 48.0 + tw / 2, y0), (x0 + 48.0 + tw / 2, y0 + th),
        (x0 + w, y0 + th),
        (x0 + w, y0 + th + h),
        (x0 + 48.0 + tw / 2, y0 + th + h), (x0 + 48.0 + tw / 2, y0 + 2 * th + h),
        (x0 + 48.0 - tw / 2, y0 + 2 * th + h), (x0 + 48.0 - tw / 2, y0 + th + h),
        (x0 + 8.0 + tw / 2, y0 + th + h), (x0 + 8.0 + tw / 2, y0 + 2 * th + h),
        (x0 + 8.0 - tw / 2, y0 + 2 * th + h), (x0 + 8.0 - tw / 2, y0 + th + h),
        (x0, y0 + th + h),
    ]
    poly_cut(msp, pts)
    add_bbox("P4_HCSR04", x0, y0, x0 + w, y0 + 2 * th + h)

    # Ø16.5 mm holes centered at 25 mm above Deck 1 top -> Z = 70.0 mm above floor!
    cy = y0 + th + 25.0
    hole(msp, x0 + w / 2 - 13.0, cy, 16.5)
    hole(msp, x0 + w / 2 + 13.0, cy, 16.5)
    slot(msp, x0 + w / 2, y0 + th + 9.0, 14.0, 6.0, horiz=True)
    label(msp, "P4 HC-SR04", x0 + w / 2, y0 + th + 42.5, height=3.0)
    label(msp, "J5B / J5T", x0 + w / 2, y0 + th + 3.8, height=2.4)


def build_tt_tab(msp, x0, y0, name):
    """P5_TT_TAB: inner vertical tab, 2x M3 holes at 3.25 & 20.75 mm below Deck 1."""
    w, h, tw, th = 14.0, 27.0, TAB_L, T
    pts = [
        (x0, y0), (x0 + w, y0), (x0 + w, y0 + h),
        (x0 + (w + tw) / 2, y0 + h), (x0 + (w + tw) / 2, y0 + h + th),
        (x0 + (w - tw) / 2, y0 + h + th), (x0 + (w - tw) / 2, y0 + h),
        (x0, y0 + h),
    ]
    poly_cut(msp, pts)
    add_bbox(f"P5_{name}", x0, y0, x0 + w, y0 + h + th)

    hole(msp, x0 + w / 2, y0 + h - 3.25, M3_D)   # Z = 38.75 mm
    hole(msp, x0 + w / 2, y0 + h - 20.75, M3_D)  # Z = 21.25 mm (exact 17.5 mm c/c!)
    label(msp, name, x0 + w / 2, y0 + h - 12.0, height=2.8)


def build_tt_saddle(msp, x0, y0, name):
    """P5_TT_SADDLE: rear DC-motor-can anti-twist cradle (15.6 mm U-notch)."""
    w, h, tw, th = 24.0, 26.0, TAB_L, T
    nw, nd = 15.6, 22.0  # Motor can flat width 15.4 mm -> 15.6 mm snug cradle
    pts = [
        (x0, y0),
        (x0 + (w - nw) / 2, y0),
        (x0 + (w - nw) / 2, y0 + nd),
        (x0 + (w + nw) / 2, y0 + nd),
        (x0 + (w + nw) / 2, y0),
        (x0 + w, y0),
        (x0 + w, y0 + h),
        (x0 + (w + tw) / 2, y0 + h), (x0 + (w + tw) / 2, y0 + h + th),
        (x0 + (w - tw) / 2, y0 + h + th), (x0 + (w - tw) / 2, y0 + h),
        (x0, y0 + h),
    ]
    poly_cut(msp, pts)
    add_bbox(f"P5S_{name}", x0, y0, x0 + w, y0 + h + th)
    label(msp, name, x0 + w / 2, y0 + h - 2.0, height=2.3)


def build_cam_side(msp, x0, y0, name):
    """P6_CAM_SIDE: 35 mm tall above Deck 2 (Z=98..133 mm), 18° downward J7 slot."""
    th, tw = T, TAB_L
    by = y0 + th
    pts = [
        (x0, by),
        (x0 + 5.0, by), (x0 + 5.0, y0), (x0 + 5.0 + tw, y0), (x0 + 5.0 + tw, by),
        (x0 + 20.0, by),
        (x0 + 24.0, by + 29.0),
        (x0 + 15.0, by + 35.5),
        (x0 + 3.0, by + 31.0),
        (x0, by + 16.0),
    ]
    poly_cut(msp, pts)
    add_bbox(f"P6_{name}", x0, y0, x0 + 24.0, by + 35.5)

    # 18° downward angled J7 slot (10.0 x SLOT_W)
    ang = math.radians(-18.0)
    scx, scy = x0 + 15.0, by + 25.5
    hw, hh = SLOT_W / 2.0, 5.0
    rect = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
    spts = [(scx + rx * math.cos(ang) - ry * math.sin(ang),
             scy + rx * math.sin(ang) + ry * math.cos(ang)) for (rx, ry) in rect]
    poly_cut(msp, spts)
    label(msp, "P6", x0 + 10.0, by + 12.0, height=2.8)
    label(msp, "J6/7", x0 + 10.0, by + 5.5, height=2.4)


def build_cam_plate(msp, x0, y0):
    """P7_CAM_PLATE: exact 31.0 mm body width (37 w/ tabs), Ø7.2 mm OV3660 lens hole."""
    w, h, tw, th = 31.0, 24.0, 10.0, T
    pts = [
        (x0 + th, y0),
        (x0 + th + w, y0),
        (x0 + th + w, y0 + (h - tw) / 2),
        (x0 + 2 * th + w, y0 + (h - tw) / 2),
        (x0 + 2 * th + w, y0 + (h + tw) / 2),
        (x0 + th + w, y0 + (h + tw) / 2),
        (x0 + th + w, y0 + h),
        (x0 + th, y0 + h),
        (x0 + th, y0 + (h + tw) / 2),
        (x0, y0 + (h + tw) / 2),
        (x0, y0 + (h - tw) / 2),
        (x0 + th, y0 + (h - tw) / 2),
    ]
    poly_cut(msp, pts)
    add_bbox("P7_CAM_PLATE", x0, y0, x0 + w + 2 * th, y0 + h)

    cx, cy = x0 + th + w / 2, y0 + h / 2
    hole(msp, cx, cy + 2.0, 7.2)              # Tight aperture for 8.5x8.5 mm OV3660!
    slot(msp, cx, y0 + 4.5, 10.0, 2.5, True)  # FPC ribbon slot
    label(msp, "P7 Ø7.2", cx, y0 + h - 3.2, height=2.6)


def build_test_card(msp, x0, y0):
    """P8_TEST_CARD: 5 slot widths (2.7..3.1 mm) + 10x10 mm kerf square & plug."""
    w, h = 80.0, 36.0
    poly_cut(msp, rect_pts(x0 + w / 2, y0 + h / 2, w, h, r=3.0))
    add_bbox("P8_TEST_CARD", x0, y0, x0 + w, y0 + h)

    label(msp, "P8 KERF TEST (3mm)", x0 + 32.0, y0 + h - 5.5, height=2.9)
    for i, sw in enumerate([2.7, 2.8, 2.9, 3.0, 3.1]):
        sx = x0 + 10.0 + i * 11.0
        slot(msp, sx, y0 + 11.0, 14.0, sw, horiz=False)
        label(msp, f"{sw:.1f}", sx, y0 + 22.0, height=2.7)

    slot(msp, x0 + 68.5, y0 + 17.5, 10.0, 10.0, horiz=True)
    label(msp, "10", x0 + 68.5, y0 + 26.5, height=2.7)

    px, py = x0 + w + 8.0, y0 + 12.5
    slot(msp, px + 5.0, py + 5.0, 10.0, 10.0, horiz=True)
    add_bbox("P8_PLUG", px, py, px + 10.0, py + 10.0)
    label(msp, "PLUG", px + 5.0, py - 4.0, height=2.7)


def render_preview(doc, png_path):
    msp = doc.modelspace()
    fig, ax = plt.subplots(figsize=(12, 8.4), dpi=150)
    ax.set_aspect("equal")
    ax.set_facecolor("#ffffff")
    fig.patch.set_facecolor("#ffffff")

    color_map = {"CUT": "#d62728", "ENGRAVE": "#1f77b4", "FRAME": "#2ca02c"}
    for e in msp:
        layer = e.dxf.layer
        col = color_map.get(layer, "#333333")
        lw = 1.15 if layer == "CUT" else (0.75 if layer == "ENGRAVE" else 1.0)
        et = e.dxftype()
        if et == "LWPOLYLINE":
            pts = list(e.get_points("xy"))
            if e.closed and pts:
                pts.append(pts[0])
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, linewidth=lw)
        elif et == "CIRCLE":
            c = e.dxf.center
            ax.add_patch(MplCircle((c.x, c.y), e.dxf.radius, fill=False, edgecolor=col, linewidth=lw))
        elif et == "TEXT":
            pos = e.dxf.insert
            fs = max(4.6, e.dxf.height * 1.45)
            ax.text(pos.x, pos.y, e.dxf.text, color=col, fontsize=fs,
                    ha="center", va="center", rotation=e.dxf.rotation, family="monospace")

    ax.set_xlim(-10, SHEET_W + 10)
    ax.set_ylim(-10, SHEET_H + 10)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_title(
        f"Parallel Omni 210x165 mm (v2) | T={T:.1f}mm SLOT={SLOT_W:.2f}mm GAP={DECK_GAP:.0f}mm | "
        f"540x380 mm (RED=CUT, BLUE=ENGRAVE, GREEN=FRAME)",
        fontsize=10.5, fontweight="bold"
    )
    ax.grid(True, linestyle=":", linewidth=0.5, color="#cccccc")
    plt.tight_layout()
    plt.savefig(png_path, dpi=150)
    plt.close(fig)


def check_overlaps():
    ov = []
    for i in range(len(PART_BBOXES)):
        n1, ax0, ay0, ax1, ay1 = PART_BBOXES[i]
        for j in range(i + 1, len(PART_BBOXES)):
            n2, bx0, by0, bx1, by1 = PART_BBOXES[j]
            if ax0 < bx1 and ax1 > bx0 and ay0 < by1 and ay1 > by0:
                ov.append((n1, n2))
    return ov


def main():
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.MM
    doc.layers.add("CUT", color=1)
    doc.layers.add("ENGRAVE", color=5)
    doc.layers.add("FRAME", color=3)
    msp = doc.modelspace()

    poly_cut(msp, rect_pts(SHEET_W / 2, SHEET_H / 2, SHEET_W, SHEET_H), layer="FRAME")

    # Row 1: Both main decks (210 x 165 mm each)
    build_bottom_deck(msp, 128.0, 276.0)
    build_top_deck(msp, 358.0, 276.0)

    # Row 2 Left: 4x P3_PILLAR (50 mm clear)
    for i, jid in enumerate(["J1", "J2", "J3", "J4"]):
        build_pillar(msp, 22.0 + i * 24.0, 108.0, jid)

    # HC-SR04 Front Bulkhead (50 mm, double-locked J5B / J5T)
    build_hcsr04_bulkhead(msp, 128.0, 108.0)

    # OV3660 Camera Faceplate (31 mm inner gap, Ø7.2 mm aperture)
    build_cam_plate(msp, 137.0, 56.0)

    # OV3660 Camera Mast Arms (2x, 35 mm tall, 18° down)
    build_cam_side(msp, 200.0, 114.0, "L")
    build_cam_side(msp, 234.0, 114.0, "R")

    # 4x P5_TT_TAB (inner M3 motor tabs)
    for i in range(4):
        build_tt_tab(msp, 272.0 + i * 20.0, 130.0, f"TT{i+1}")

    # 4x P5_TT_SADDLE (rear motor-can anti-twist cradles)
    for i in range(4):
        build_tt_saddle(msp, 272.0 + i * 30.0, 74.0, f"S{i+1}")

    # Kerf & Slot-Fit Test Card (1x + plug)
    build_test_card(msp, 396.0, 122.0)

    label(
        msp,
        f"PARALLEL OMNI v2  210x165mm  |  T={T:.1f}mm  SLOT={SLOT_W:.2f}mm  GAP={DECK_GAP:.0f}mm  |  "
        f"18 DETAL + TEST CARD + PLUG",
        SHEET_W / 2, 24.0, height=4.0
    )
    label(
        msp,
        "Deck1 Z=42..45 (TT tepasida) | P4=50mm (J5B/J5T qulflangan) | Deck2 BUTUN Z=95..98 | "
        "P6/P7: 31mm, OV3660 Ø7.2 (18 deg)",
        SHEET_W / 2, 12.0, height=3.0
    )

    doc.saveas(DXF_PATH)
    auditor = doc.audit()
    overlaps = check_overlaps()
    render_preview(doc, PNG_PATH)

    print(f"DXF_SAVED: {DXF_PATH}")
    print(f"PNG_SAVED: {PNG_PATH}")
    print(f"PARTS_COUNT: {len(PART_BBOXES)}")
    print(f"SHEET_SIZE: {SHEET_W:.0f} x {SHEET_H:.0f} mm")
    print(f"AUDIT_ERRORS: {len(auditor.errors)}")
    print(f"BBOX_OVERLAPS: {overlaps}")


if __name__ == "__main__":
    main()
