"""
generate_phone_mount_dxf.py
---------------------------
Parametric 3 mm plywood smartphone mount DXF generator designed to drop DIRECTLY
onto the existing 210 x 165 mm 2-deck chassis (cad/omni_robot_chassis_3mm.dxf)!

Existing P2_TOP_DECK cargo strap slots (no new deck cutting needed!):
  X = -78.0 mm and X = +8.0 mm  (86.0 mm center-to-center)
  Y = +48.0 mm and Y = -48.0 mm (96.0 mm center-to-center)
  Slot size: 14.0 x 3.5 mm (horiz=True -> 14 mm along X, 3.5 mm along Y)

Key mechanical clearances:
  - Bridge arch height: 36.0 mm clear above P2_TOP_DECK so the 3x18650 battery
    pack and rocker switch sit comfortably underneath.
  - Phone cradle backplate: 106 x 150 mm, angled 20 deg forward-downward
    (with alternate 12 deg slot) for optimal sidewalk + litter camera FOV.
  - Large open rear camera cutout (48 x 48 mm) at top + side strap notches
    compatible with 68..84 mm wide Android phones + bottom USB-C cutout.
  - Built-in bbox overlap check + matplotlib preview PNG.
"""

import math
import os
import ezdxf
from ezdxf.enums import TextEntityAlignment
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

T = 3.0                  # Stock thickness (mm)
CLEARANCE = -0.10        # Press-fit slot clearance (mm)
SLOT_W = T + CLEARANCE   # 2.90 mm
TAB_L = 13.0             # Fits cleanly inside existing 14.0 x 3.5 mm cargo slots!
TAB_H = T + 1.0          # 4.0 mm tab drop (locks through 3 mm P2_TOP_DECK)
BRIDGE_SPAN_X = 86.0     # X=-78 -> X=+8 center-to-center
FRAME_SPACING_Y = 96.0   # Y=-48 -> Y=+48 center-to-center
ARCH_CLEAR_H = 36.0      # Clearance above P2_TOP_DECK for 3x18650 battery pack

SHEET_W = 420.0
SHEET_H = 300.0

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
DXF_PATH = os.path.join(OUT_DIR, "phone_mount_3mm.dxf")
PNG_PATH = os.path.join(OUT_DIR, "phone_mount_3mm_preview.png")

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


def slot(msp, cx, cy, length, width, angle_deg=0.0, layer="CUT"):
    hw, hh = length / 2.0, width / 2.0
    ang = math.radians(angle_deg)
    ca, sa = math.cos(ang), math.sin(ang)
    base = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
    pts = [(cx + rx * ca - ry * sa, cy + rx * sa + ry * ca) for rx, ry in base]
    poly_cut(msp, pts, layer=layer)


def hole(msp, cx, cy, d, layer="CUT"):
    msp.add_circle((cx, cy), d / 2.0, dxfattribs={"layer": layer})


def label(msp, txt, x, y, height=3.2, rot=0.0, layer="ENGRAVE"):
    t = msp.add_text(txt, dxfattribs={"layer": layer, "height": height, "rotation": rot})
    t.set_placement((x, y), align=TextEntityAlignment.MIDDLE_CENTER)
    return t


def build_side_bridge(msp, x0, y0, name):
    """PM1_SIDE_L / R: spans X=-78..+8 (86 mm c/c), 36 mm battery clearance arch."""
    foot_w = 20.0
    total_w = BRIDGE_SPAN_X + foot_w  # 106 mm
    base_y = y0 + TAB_H
    top_y = base_y + ARCH_CLEAR_H + 56.0  # 92 mm tall above deck

    # Centers of bottom mounting tabs (exact 86.0 mm spacing!)
    t1_cx = x0 + foot_w / 2.0
    t2_cx = t1_cx + BRIDGE_SPAN_X
    half_tab = TAB_L / 2.0

    # Arch cutout clears 3x18650 battery holder underneath
    arch_x0 = x0 + 18.0
    arch_x1 = x0 + total_w - 18.0
    arch_top = base_y + ARCH_CLEAR_H

    pts = [
        (x0, base_y),
        (t1_cx - half_tab, base_y), (t1_cx - half_tab, y0),
        (t1_cx + half_tab, y0), (t1_cx + half_tab, base_y),
        # Arch over 3x18650 battery pack
        (arch_x0, base_y), (arch_x0, arch_top),
        (arch_x1, arch_top), (arch_x1, base_y),
        # Front foot tab
        (t2_cx - half_tab, base_y), (t2_cx - half_tab, y0),
        (t2_cx + half_tab, y0), (t2_cx + half_tab, base_y),
        (x0 + total_w, base_y),
        # Front angled slope toward camera view
        (x0 + total_w, arch_top + 12.0),
        (x0 + total_w - 18.0, top_y),
        (x0 + 22.0, top_y),
        (x0, arch_top + 14.0),
    ]
    poly_cut(msp, pts)
    add_bbox(name, x0, y0, x0 + total_w, top_y)

    # Primary 20 deg forward-downward cradle slot (+70 deg leans TOP forward toward +X!)
    slot(msp, x0 + total_w * 0.58, arch_top + 30.0, 26.0, SLOT_W, angle_deg=70.0)
    # Alternate 12 deg tilt slot
    slot(msp, x0 + total_w * 0.34, arch_top + 30.0, 26.0, SLOT_W, angle_deg=78.0)
    # Cross-brace locking slot (connects PM5_BRACE at Y=±48)
    slot(msp, x0 + total_w * 0.50, arch_top + 7.5, 14.0, SLOT_W, angle_deg=0.0)
    # Zip-tie backup holes for deck fastening
    hole(msp, t1_cx, base_y + 10.0, 3.4)
    hole(msp, t2_cx, base_y + 10.0, 3.4)

    label(msp, name, x0 + total_w / 2.0, arch_top + 50.0, height=3.4)
    label(msp, "20deg ↓", x0 + total_w * 0.61, arch_top + 13.5, height=2.4)
    label(msp, "12deg ↓", x0 + total_w * 0.33, arch_top + 13.5, height=2.4)
    label(msp, "86mm c/c -> P2", x0 + total_w / 2.0, arch_top + 2.8, height=2.3)


def build_backplate(msp, x0, y0):
    """PM2_BACKPLATE: 93 mm body (+2x 3mm interlocking tabs -> 99 mm total) x 150 mm."""
    w, h = 93.0, 150.0  # Exact 93 mm clear gap between PM1_SIDE_L/R at Y=+-48 mm!
    tab_out = T         # 3.0 mm protruding side tabs fit straight into PM1_SIDE slots
    tab_len = 26.0
    tab_cy = y0 + h / 2.0 - 12.0
    cx, cy = x0 + tab_out + w / 2.0, y0 + h / 2.0
    bx0 = x0 + tab_out
    bx1 = bx0 + w
    r = 5.0

    # Outer contour with protruding side tenons (matches closed 26x2.90mm slots on PM1_SIDE)
    pts = []
    pts += arc_pts(bx0 + r, y0 + r, r, 180, 270, 6)
    pts += arc_pts(bx1 - r, y0 + r, r, -90, 0, 6)
    pts += [(bx1, tab_cy - tab_len / 2.0), (bx1 + tab_out, tab_cy - tab_len / 2.0),
            (bx1 + tab_out, tab_cy + tab_len / 2.0), (bx1, tab_cy + tab_len / 2.0)]
    pts += arc_pts(bx1 - r, y0 + h - r, r, 0, 90, 6)
    pts += arc_pts(bx0 + r, y0 + h - r, r, 90, 180, 6)
    pts += [(bx0, tab_cy + tab_len / 2.0), (x0, tab_cy + tab_len / 2.0),
            (x0, tab_cy - tab_len / 2.0), (bx0, tab_cy - tab_len / 2.0)]
    poly_cut(msp, pts)
    add_bbox("PM2_BACKPLATE", x0, y0, bx1 + tab_out, y0 + h)

    # Lower ledge slot (PM3_LEDGE)
    slot(msp, cx, y0 + 18.0, 46.0, SLOT_W, angle_deg=0.0)

    # Large open rear camera cutout (clears corner & center camera bumps)
    poly_cut(msp, rect_pts(cx - 6.0, y0 + h - 26.0, 52.0, 38.0, r=4.0))

    # Elastic / velcro strap slots (fits 68..84 mm wide Android phones)
    for sy in (cy - 28.0, cy + 14.0):
        slot(msp, cx - 38.5, sy, 20.0, 4.0, angle_deg=90.0)
        slot(msp, cx + 38.5, sy, 20.0, 4.0, angle_deg=90.0)

    # Bottom USB-C cable relief slot
    poly_cut(msp, rect_pts(cx, y0 + 7.0, 24.0, 8.0, r=2.0))

    # Cooling / weight relief cutout
    poly_cut(msp, rect_pts(cx, cy - 6.0, 34.0, 24.0, r=4.0))

    label(msp, "PM2_BACKPLATE", cx, cy + 15.0, height=3.2)
    label(msp, "KAMERA OYNASI", cx - 6.0, y0 + h - 26.0, height=2.5)
    label(msp, "68-84mm tel", cx, cy - 26.0, height=2.7)


def build_ledge(msp, x0, y0):
    """PM3_LEDGE: bottom phone shelf locking into PM2_BACKPLATE."""
    w, h = 84.0, 22.0
    tw, th = 46.0, T
    pts = [
        (x0, y0 + th),
        (x0 + (w - tw) / 2, y0 + th), (x0 + (w - tw) / 2, y0),
        (x0 + (w + tw) / 2, y0), (x0 + (w + tw) / 2, y0 + th),
        (x0 + w, y0 + th),
        (x0 + w, y0 + th + h),
        (x0, y0 + th + h),
    ]
    poly_cut(msp, pts)
    add_bbox("PM3_LEDGE", x0, y0, x0 + w, y0 + th + h)
    # USB-C pass-through notch
    poly_cut(msp, rect_pts(x0 + w / 2, y0 + th + h - 6.0, 18.0, 8.0, r=2.0))
    label(msp, "PM3_LEDGE", x0 + w / 2, y0 + th + 6.5, height=3.0)


def build_cross_brace(msp, x0, y0):
    """PM5_BRACE: locks left & right side bridges at exact 96 mm c/c."""
    inner_w = FRAME_SPACING_Y - T  # 93.0 mm inner gap
    tw = 14.0
    h = 20.0
    pts = [
        (x0 + T, y0),
        (x0 + T + inner_w, y0),
        (x0 + T + inner_w, y0 + (h - tw) / 2),
        (x0 + 2 * T + inner_w, y0 + (h - tw) / 2),
        (x0 + 2 * T + inner_w, y0 + (h + tw) / 2),
        (x0 + T + inner_w, y0 + (h + tw) / 2),
        (x0 + T + inner_w, y0 + h),
        (x0 + T, y0 + h),
        (x0 + T, y0 + (h + tw) / 2),
        (x0, y0 + (h + tw) / 2),
        (x0, y0 + (h - tw) / 2),
        (x0 + T, y0 + (h - tw) / 2),
    ]
    poly_cut(msp, pts)
    add_bbox("PM5_BRACE", x0, y0, x0 + inner_w + 2 * T, y0 + h)
    label(msp, "PM5_BRACE (96mm c/c)", x0 + T + inner_w / 2, y0 + h / 2, height=3.0)


def build_retainer_clip(msp, x0, y0, name):
    """PM4_CLIP_L/R: L-bracket corner stops for phone side grip."""
    w, h = 24.0, 26.0
    pts = [
        (x0, y0), (x0 + w, y0), (x0 + w, y0 + 8.0),
        (x0 + 8.0, y0 + 8.0), (x0 + 8.0, y0 + h), (x0, y0 + h),
    ]
    poly_cut(msp, pts)
    add_bbox(name, x0, y0, x0 + w, y0 + h)
    label(msp, name, x0 + 13.0, y0 + 4.0, height=2.2)


def check_overlaps():
    overlaps = []
    for i in range(len(PART_BBOXES)):
        n1, ax0, ay0, ax1, ay1 = PART_BBOXES[i]
        for j in range(i + 1, len(PART_BBOXES)):
            n2, bx0, by0, bx1, by1 = PART_BBOXES[j]
            if ax0 < bx1 and ax1 > bx0 and ay0 < by1 and ay1 > by0:
                overlaps.append((n1, n2))
        if ax0 < 0 or ay0 < 0 or ax1 > SHEET_W or ay1 > SHEET_H:
            overlaps.append((n1, "SHEET_OUT_OF_BOUNDS"))
    return overlaps


def render_preview(doc):
    fig, ax = plt.subplots(figsize=(10.5, 7.5), dpi=130)
    ax.set_facecolor("#0d1117")
    fig.patch.set_facecolor("#0d1117")

    msp = doc.modelspace()
    color_map = {"CUT": "#ff5555", "ENGRAVE": "#58a6ff", "FRAME": "#3fb950"}
    for ent in msp:
        dxft = ent.dxftype()
        col = color_map.get(ent.dxf.layer, "#e6edf3")
        if dxft == "LWPOLYLINE":
            pts = list(ent.get_points("xy"))
            if ent.closed and pts:
                pts.append(pts[0])
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            ax.plot(xs, ys, color=col, linewidth=1.2 if ent.dxf.layer == "CUT" else 0.9)
        elif dxft == "CIRCLE":
            c = ent.dxf.center
            r = ent.dxf.radius
            circ = plt.Circle((c.x, c.y), r, fill=False, edgecolor=col, linewidth=1.1)
            ax.add_patch(circ)
        elif dxft == "TEXT":
            pos = ent.dxf.insert
            ax.text(pos.x, pos.y, ent.dxf.text, color=col, fontsize=7,
                    ha="center", va="center", rotation=ent.dxf.rotation)

    ax.set_aspect("equal")
    ax.set_xlim(-10, SHEET_W + 10)
    ax.set_ylim(-10, SHEET_H + 10)
    ax.set_title("3 mm Fanera Smartfon Tutqich (210x165 mm Shassi P2_TOP_DECK uchun)", color="#e6edf3", fontsize=11)
    ax.tick_params(colors="#8b949e")
    for sp in ax.spines.values():
        sp.set_color("#30363d")
    plt.tight_layout()
    fig.savefig(PNG_PATH, dpi=130)
    plt.close(fig)


def main():
    doc = ezdxf.new("R2010")
    doc.header["$INSUNITS"] = 4  # mm
    doc.layers.add("CUT", color=1)
    doc.layers.add("ENGRAVE", color=5)
    doc.layers.add("FRAME", color=3)

    msp = doc.modelspace()
    # Sheet frame
    poly_cut(msp, [(0, 0), (SHEET_W, 0), (SHEET_W, SHEET_H), (0, SHEET_H)], layer="FRAME")

    # Nest parts cleanly on 420 x 300 mm sheet
    build_side_bridge(msp, 20.0, 22.0, "PM1_SIDE_L")
    build_side_bridge(msp, 20.0, 150.0, "PM1_SIDE_R")
    build_backplate(msp, 152.0, 24.0)
    build_ledge(msp, 286.0, 24.0)
    build_cross_brace(msp, 286.0, 74.0)
    build_retainer_clip(msp, 286.0, 120.0, "PM4_L")
    build_retainer_clip(msp, 326.0, 120.0, "PM4_R")

    # Mounting note engraved in corner
    label(msp, "3mm Fanera • 0.15mm kerf • P2_TOP_DECK X=-78/+8, Y=+-48 slotlariga to'g'ridan-to'g'ri tushadi", 210.0, 284.0, height=3.4)

    overlaps = check_overlaps()
    if overlaps:
        raise RuntimeError(f"DXF overlap / bounds error: {overlaps}")

    doc.saveas(DXF_PATH)
    render_preview(doc)
    print(f"OK: {DXF_PATH}")
    print(f"OK: {PNG_PATH}")
    print(f"PARTS: {len(PART_BBOXES)}, OVERLAPS: 0")


if __name__ == "__main__":
    main()
