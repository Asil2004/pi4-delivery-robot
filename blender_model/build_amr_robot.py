"""
Blender 5.3+ headless CAD generator for the complete ROS 2 AMR Robot:
- Differential drive chassis (2x 68mm wheels, 2x 25D gearmotors + encoders, 2x ball casters)
- Power & control deck (12V 3S Li-Ion, dual motor driver, ESP32 micro-ROS, WitMotion IMU)
- Compute deck (Raspberry Pi 4 Model B 8GB + heatsink + ports, Red E-Stop mushroom button)
- Sensors (Angstrong Nuwa-HP60C ASC60CG36 3D RGB-D camera with 17 fins & 4 lenses + LDRobot LD19 360 LiDAR)

Coordinate convention: ROS 2 REP-103 (+X forward, +Y left, +Z up, Z=0 ground plane, 1 unit = 1 meter).
Run via:
  blender --background --python build_amr_robot.py
"""

import math
import os
import pathlib

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector

OUT_DIR = pathlib.Path(__file__).resolve().parent
RENDER_DIR = OUT_DIR / "renders"


# ---------------------------------------------------------------------------
# Material & Mesh Helpers (Blender 5.x Safe)
# ---------------------------------------------------------------------------
def set_bsdf(bsdf, name, value):
    """Safely assign a Principled BSDF socket if it exists in this Blender version."""
    if name in bsdf.inputs:
        bsdf.inputs[name].default_value = value


def make_material(
    name,
    base_color=(0.5, 0.5, 0.5, 1.0),
    metallic=0.0,
    roughness=0.5,
    coat_weight=0.0,
    alpha=1.0,
    ior=1.45,
    emission_color=None,
    emission_strength=0.0,
):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    if bsdf is None:
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    set_bsdf(bsdf, "Base Color", base_color)
    set_bsdf(bsdf, "Metallic", metallic)
    set_bsdf(bsdf, "Roughness", roughness)
    set_bsdf(bsdf, "Coat Weight", coat_weight)
    set_bsdf(bsdf, "Alpha", alpha)
    set_bsdf(bsdf, "IOR", ior)
    if emission_color is not None and emission_strength > 0.0:
        set_bsdf(bsdf, "Emission Color", emission_color)
        set_bsdf(bsdf, "Emission Strength", emission_strength)
    return mat


def create_collection(name, parent=None):
    col = bpy.data.collections.new(name)
    if parent is None:
        bpy.context.scene.collection.children.link(col)
    else:
        parent.children.link(col)
    return col


def link_to_collection(obj, col):
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    col.objects.link(obj)


def apply_bevel(obj, width=0.0012, segments=2):
    mod = obj.modifiers.new(name="Bevel", type="BEVEL")
    mod.width = width
    mod.segments = segments
    mod.limit_method = "ANGLE"
    mod.angle_limit = math.radians(35.0)
    return mod


def set_smooth(obj, auto=True):
    mesh = obj.data
    for poly in mesh.polygons:
        poly.use_smooth = True
    if not auto:
        return


def add_box(col, name, center, size, mat=None, bevel=0.0008, rot_euler=(0.0, 0.0, 0.0)):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=size, verts=bm.verts)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()

    obj = bpy.data.objects.new(name, mesh)
    obj.location = center
    obj.rotation_euler = rot_euler
    link_to_collection(obj, col)
    if mat is not None:
        obj.data.materials.append(mat)
    if bevel > 0:
        apply_bevel(obj, width=bevel, segments=2)
    return obj


def add_cylinder(
    col,
    name,
    center,
    radius,
    depth,
    segments=36,
    mat=None,
    axis="Z",
    bevel=0.0,
    smooth=True,
):
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        cap_tris=False,
        segments=segments,
        radius1=radius,
        radius2=radius,
        depth=depth,
    )
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()

    obj = bpy.data.objects.new(name, mesh)
    obj.location = center
    if axis == "X":
        obj.rotation_euler = (0.0, math.pi / 2.0, 0.0)
    elif axis == "Y":
        obj.rotation_euler = (math.pi / 2.0, 0.0, 0.0)
    link_to_collection(obj, col)
    if mat is not None:
        obj.data.materials.append(mat)
    if smooth:
        set_smooth(obj)
    if bevel > 0:
        apply_bevel(obj, width=bevel, segments=2)
    return obj


def add_sphere(col, name, center, radius, segments=24, rings=16, mat=None):
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=segments, v_segments=rings, radius=radius)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()

    obj = bpy.data.objects.new(name, mesh)
    obj.location = center
    link_to_collection(obj, col)
    if mat is not None:
        obj.data.materials.append(mat)
    set_smooth(obj)
    return obj


def add_pill_extrude(col, name, center, length_y, depth_x, height_z, mat=None, bevel=0.001):
    """Create a rounded-end pill shape in the Y-Z plane, extruded along X (for HP60C body)."""
    bm = bmesh.new()
    r = height_z / 2.0
    half_straight = max(0.001, (length_y - height_z) / 2.0)
    pts = []
    arc_steps = 16
    # Right semicircle (+Y)
    for i in range(arc_steps + 1):
        a = -math.pi / 2.0 + math.pi * (i / arc_steps)
        pts.append((half_straight + r * math.cos(a), r * math.sin(a)))
    # Left semicircle (-Y)
    for i in range(arc_steps + 1):
        a = math.pi / 2.0 + math.pi * (i / arc_steps)
        pts.append((-half_straight + r * math.cos(a), r * math.sin(a)))

    verts = [bm.verts.new((-depth_x / 2.0, py, pz)) for (py, pz) in pts]
    face = bm.faces.new(verts)
    res = bmesh.ops.extrude_face_region(bm, geom=[face])
    ext_verts = [g for g in res["geom"] if isinstance(g, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, verts=ext_verts, vec=(depth_x, 0.0, 0.0))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)

    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()

    obj = bpy.data.objects.new(name, mesh)
    obj.location = center
    link_to_collection(obj, col)
    if mat is not None:
        obj.data.materials.append(mat)
    set_smooth(obj)
    if bevel > 0:
        apply_bevel(obj, width=bevel, segments=2)
    return obj


def add_extruded_polygon_z(col, name, pts_xy, z_bottom, thickness, mat=None, bevel=0.001):
    """Extrude a 2D XY polygon upward from z_bottom by thickness."""
    bm = bmesh.new()
    verts = [bm.verts.new((x, y, z_bottom)) for (x, y) in pts_xy]
    face = bm.faces.new(verts)
    res = bmesh.ops.extrude_face_region(bm, geom=[face])
    ext_verts = [g for g in res["geom"] if isinstance(g, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, verts=ext_verts, vec=(0.0, 0.0, thickness))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)

    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()

    obj = bpy.data.objects.new(name, mesh)
    link_to_collection(obj, col)
    if mat is not None:
        obj.data.materials.append(mat)
    if bevel > 0:
        apply_bevel(obj, width=bevel, segments=2)
    return obj


def add_cable_curve(col, name, points, radius=0.0022, mat=None):
    curve_data = bpy.data.curves.new(name=name, type="CURVE")
    curve_data.dimensions = "3D"
    curve_data.bevel_depth = radius
    curve_data.bevel_resolution = 4
    spline = curve_data.splines.new("NURBS")
    spline.points.add(len(points) - 1)
    for i, pt in enumerate(points):
        spline.points[i].co = (pt[0], pt[1], pt[2], 1.0)
    spline.use_endpoint_u = True

    obj = bpy.data.objects.new(name, curve_data)
    link_to_collection(obj, col)
    if mat is not None:
        obj.data.materials.append(mat)
    return obj


# ---------------------------------------------------------------------------
# Clear Default Scene & Create Materials
# ---------------------------------------------------------------------------
def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def create_materials():
    return {
        "carbon": make_material("Mat_CarbonPlate", (0.045, 0.048, 0.055, 1.0), metallic=0.15, roughness=0.42),
        "dark_alu": make_material("Mat_DarkAnodizedAlu", (0.11, 0.12, 0.14, 1.0), metallic=0.85, roughness=0.35),
        "silver_alu": make_material("Mat_SilverAnodizedAlu", (0.72, 0.74, 0.77, 1.0), metallic=0.92, roughness=0.28),
        "gunmetal": make_material("Mat_Gunmetal", (0.26, 0.28, 0.31, 1.0), metallic=0.88, roughness=0.30),
        "chrome": make_material("Mat_ChromeSteel", (0.85, 0.87, 0.90, 1.0), metallic=1.0, roughness=0.12),
        "brass": make_material("Mat_BrassHex", (0.76, 0.57, 0.22, 1.0), metallic=0.95, roughness=0.28),
        "gold": make_material("Mat_GoldPin", (0.88, 0.68, 0.20, 1.0), metallic=0.98, roughness=0.22),
        "rubber": make_material("Mat_TireRubber", (0.025, 0.026, 0.028, 1.0), metallic=0.0, roughness=0.84),
        "pcb_green": make_material("Mat_PCBGreen", (0.02, 0.24, 0.09, 1.0), metallic=0.05, roughness=0.38, coat_weight=0.3),
        "pcb_black": make_material("Mat_PCBBlack", (0.025, 0.028, 0.032, 1.0), metallic=0.05, roughness=0.40, coat_weight=0.2),
        "blue_wrap": make_material("Mat_BatteryBlue", (0.04, 0.24, 0.68, 1.0), metallic=0.05, roughness=0.30, coat_weight=0.4),
        "imu_blue": make_material("Mat_IMUBlue", (0.06, 0.30, 0.72, 1.0), metallic=0.78, roughness=0.32),
        "usb3_blue": make_material("Mat_USB3Blue", (0.04, 0.28, 0.85, 1.0), metallic=0.0, roughness=0.35),
        "estop_yellow": make_material("Mat_EStopYellow", (0.90, 0.72, 0.03, 1.0), metallic=0.0, roughness=0.35),
        "estop_red": make_material("Mat_EStopRed", (0.78, 0.03, 0.03, 1.0), metallic=0.0, roughness=0.22, coat_weight=0.5),
        "gloss_black": make_material("Mat_GlossBlack", (0.015, 0.015, 0.018, 1.0), metallic=0.05, roughness=0.08, coat_weight=0.8),
        "lidar_window": make_material("Mat_LiDARWindow", (0.03, 0.01, 0.015, 1.0), metallic=0.1, roughness=0.05, coat_weight=0.9),
        "lens_ar": make_material("Mat_LensAR", (0.14, 0.04, 0.22, 1.0), metallic=0.2, roughness=0.04, coat_weight=1.0),
        "lens_ir": make_material("Mat_LensIR", (0.03, 0.02, 0.04, 1.0), metallic=0.15, roughness=0.05, coat_weight=0.9),
        "white_label": make_material("Mat_WhiteLabel", (0.92, 0.92, 0.90, 1.0), metallic=0.0, roughness=0.55),
        "led_cyan": make_material(
            "Mat_LEDCyan",
            (0.05, 0.75, 0.95, 1.0),
            roughness=0.2,
            emission_color=(0.05, 0.75, 0.95, 1.0),
            emission_strength=4.5,
        ),
        "led_green": make_material(
            "Mat_LEDGreen",
            (0.10, 0.85, 0.25, 1.0),
            roughness=0.2,
            emission_color=(0.10, 0.85, 0.25, 1.0),
            emission_strength=3.0,
        ),
        "studio_floor": make_material("Mat_StudioFloor", (0.14, 0.15, 0.17, 1.0), metallic=0.0, roughness=0.72),
    }


# ---------------------------------------------------------------------------
# Sub-Assemblies
# ---------------------------------------------------------------------------
def build_chassis_drive(col, mats):
    """Deck 1 (Z=0.030..0.034), 2x 68mm wheels (Z=0.034), 2x 25D motors, 2x ball casters."""
    # Deck 1 polygon with wheel/motor cutouts around X=-0.028..+0.008, |Y| > 0.058
    hx, hy = 0.120, 0.088
    cx0, cx1, cy_in = -0.028, 0.008, 0.058
    deck1_pts = [
        (-hx, -hy),
        (cx0, -hy),
        (cx0, -cy_in),
        (cx1, -cy_in),
        (cx1, -hy),
        (hx, -hy),
        (hx, hy),
        (cx1, hy),
        (cx1, cy_in),
        (cx0, cy_in),
        (cx0, hy),
        (-hx, hy),
    ]
    add_extruded_polygon_z(col, "Deck1_BasePlate", deck1_pts, 0.030, 0.004, mat=mats["carbon"], bevel=0.0008)

    # Front bumper & cyan status LED bar
    add_box(col, "FrontBumper", (0.122, 0.0, 0.032), (0.006, 0.140, 0.008), mat=mats["dark_alu"], bevel=0.001)
    add_box(col, "FrontLED_Bar", (0.1255, 0.0, 0.032), (0.0015, 0.095, 0.003), mat=mats["led_cyan"], bevel=0.0)

    # 2x Drive Wheels + 25D Gearmotors + Encoder Caps
    for side_name, sign in [("Left", 1.0), ("Right", -1.0)]:
        wy = sign * 0.106
        wx, wz = -0.010, 0.034
        # Tire
        add_cylinder(col, f"Wheel_{side_name}_Tire", (wx, wy, wz), 0.034, 0.026, segments=48, mat=mats["rubber"], axis="Y", bevel=0.0015)
        # 16 tread ribs
        for i in range(16):
            ang = i * (2.0 * math.pi / 16.0)
            rx = wx + 0.0338 * math.cos(ang)
            rz = wz + 0.0338 * math.sin(ang)
            add_box(
                col,
                f"Wheel_{side_name}_Tread_{i}",
                (rx, wy, rz),
                (0.0025, 0.024, 0.003),
                mat=mats["rubber"],
                bevel=0.0003,
                rot_euler=(0.0, -ang, 0.0),
            )
        # Rim & 5 spokes
        add_cylinder(col, f"Wheel_{side_name}_RimOuter", (wx, wy, wz), 0.023, 0.0265, segments=36, mat=mats["silver_alu"], axis="Y")
        add_cylinder(col, f"Wheel_{side_name}_Hub", (wx, wy, wz), 0.008, 0.028, segments=24, mat=mats["brass"], axis="Y")
        add_cylinder(col, f"Wheel_{side_name}_Axle", (wx, sign * 0.092, wz), 0.003, 0.030, segments=16, mat=mats["chrome"], axis="Y")
        for s in range(5):
            ang = s * (2.0 * math.pi / 5.0)
            sx_off = 0.013 * math.cos(ang)
            sz_off = 0.013 * math.sin(ang)
            add_box(
                col,
                f"Wheel_{side_name}_Spoke_{s}",
                (wx + sx_off, wy + sign * 0.008, wz + sz_off),
                (0.015, 0.012, 0.004),
                mat=mats["silver_alu"],
                bevel=0.0004,
                rot_euler=(0.0, -ang, 0.0),
            )

        # 25D Gearmotor + Encoder (coaxial with wheel at Z=0.034, sitting inside Deck 1 notch)
        add_cylinder(col, f"Motor25D_{side_name}_Gearbox", (wx, sign * 0.072, wz), 0.0125, 0.022, segments=28, mat=mats["silver_alu"], axis="Y")
        add_cylinder(col, f"Motor25D_{side_name}_Body", (wx, sign * 0.048, wz), 0.0122, 0.026, segments=28, mat=mats["gunmetal"], axis="Y")
        add_cylinder(col, f"Motor25D_{side_name}_Encoder", (wx, sign * 0.031, wz), 0.0115, 0.008, segments=24, mat=mats["pcb_black"], axis="Y")
        # Motor mount saddle clamped to Deck 1 inner edge (Y = +/-0.058)
        add_box(col, f"MotorBracket_{side_name}", (wx, sign * 0.058, 0.032), (0.034, 0.004, 0.028), mat=mats["dark_alu"], bevel=0.0005)

    # 2x Ball Casters (Front + Rear, touching Z=0.000)
    for cname, cx in [("Front", 0.095), ("Rear", -0.095)]:
        add_cylinder(col, f"Caster_{cname}_Base", (cx, 0.0, 0.027), 0.014, 0.006, segments=24, mat=mats["dark_alu"])
        add_cylinder(col, f"Caster_{cname}_Cup", (cx, 0.0, 0.016), 0.010, 0.016, segments=24, mat=mats["silver_alu"])
        add_sphere(col, f"Caster_{cname}_Ball", (cx, 0.0, 0.008), 0.008, segments=24, rings=16, mat=mats["chrome"])


def build_power_control(col, mats):
    """Deck 1 top Z=0.034: Battery, Dual Motor Driver, ESP32, WitMotion IMU, 4x M3 standoffs."""
    # 12V 3S Li-Ion Battery Pack
    add_box(col, "Battery_12V_3S", (-0.052, 0.0, 0.045), (0.070, 0.054, 0.022), mat=mats["blue_wrap"], bevel=0.002)
    add_box(col, "Battery_Strap_1", (-0.070, 0.0, 0.045), (0.008, 0.056, 0.023), mat=mats["pcb_black"], bevel=0.0005)
    add_box(col, "Battery_Strap_2", (-0.034, 0.0, 0.045), (0.008, 0.056, 0.023), mat=mats["pcb_black"], bevel=0.0005)

    # Dual Motor Driver (left side of middle bay)
    add_box(col, "MotorDriver_PCB", (0.024, 0.036, 0.0365), (0.048, 0.040, 0.003), mat=mats["pcb_green"], bevel=0.0004)
    add_box(col, "MotorDriver_Heatsink", (0.024, 0.036, 0.043), (0.022, 0.020, 0.010), mat=mats["dark_alu"], bevel=0.0004)
    add_box(col, "MotorDriver_Terminals", (0.005, 0.036, 0.041), (0.008, 0.030, 0.006), mat=mats["usb3_blue"], bevel=0.0003)

    # ESP32 micro-ROS MCU (right side of middle bay)
    add_box(col, "ESP32_PCB", (0.024, -0.036, 0.0365), (0.052, 0.028, 0.003), mat=mats["pcb_black"], bevel=0.0004)
    add_box(col, "ESP32_RFShield", (0.010, -0.036, 0.0395), (0.018, 0.016, 0.003), mat=mats["silver_alu"], bevel=0.0003)
    add_box(col, "ESP32_USBC", (0.048, -0.036, 0.0395), (0.007, 0.009, 0.0035), mat=mats["silver_alu"], bevel=0.0003)

    # WitMotion IMU (front center)
    add_box(col, "WitMotion_IMU", (0.078, 0.0, 0.0415), (0.051, 0.036, 0.015), mat=mats["imu_blue"], bevel=0.0012)
    add_box(col, "WitMotion_TopPlate", (0.078, 0.0, 0.0492), (0.034, 0.022, 0.001), mat=mats["white_label"], bevel=0.0)

    # 4x Brass M3 Standoffs supporting Deck 2 (Z=0.034..0.076)
    for sx in (-0.092, 0.092):
        for sy in (-0.064, 0.064):
            add_cylinder(col, f"Standoff_D1D2_{sx:+.3f}_{sy:+.3f}", (sx, sy, 0.055), 0.0035, 0.042, segments=6, mat=mats["brass"], smooth=False)


def build_raspberry_pi_deck(col, mats):
    """Deck 2 (Z=0.076..0.080), Raspberry Pi 4 Model B (8GB), E-Stop, upper standoffs."""
    add_box(col, "Deck2_ComputePlate", (0.0, 0.0, 0.078), (0.236, 0.172, 0.004), mat=mats["dark_alu"], bevel=0.001)

    # Raspberry Pi 4 Model B (8GB) centered at (-0.012, +0.008) on 6mm M2.5 standoffs
    px, py = -0.012, 0.008
    z_pcb = 0.0868  # bottom 0.086, top 0.0876
    for dx in (-0.029, 0.029):
        for dy in (-0.0245, 0.0245):
            add_cylinder(col, f"RPi4_Standoff_{dx:+.3f}_{dy:+.3f}", (px + dx, py + dy, 0.083), 0.0022, 0.006, segments=6, mat=mats["brass"], smooth=False)

    add_box(col, "RPi4_PCB", (px, py, z_pcb), (0.085, 0.056, 0.0016), mat=mats["pcb_green"], bevel=0.0004)
    # Rear ports facing -X (RJ45 + USB 3.0 + USB 2.0)
    add_box(col, "RPi4_RJ45", (px - 0.034, py + 0.018, z_pcb + 0.0075), (0.021, 0.016, 0.0135), mat=mats["silver_alu"], bevel=0.0004)
    add_box(col, "RPi4_USB3", (px - 0.035, py - 0.001, z_pcb + 0.0085), (0.017, 0.014, 0.0155), mat=mats["silver_alu"], bevel=0.0004)
    add_box(col, "RPi4_USB3_Tongue", (px - 0.0436, py - 0.001, z_pcb + 0.0085), (0.001, 0.011, 0.011), mat=mats["usb3_blue"], bevel=0.0)
    add_box(col, "RPi4_USB2", (px - 0.035, py - 0.019, z_pcb + 0.0085), (0.017, 0.014, 0.0155), mat=mats["silver_alu"], bevel=0.0004)
    # Side ports (USB-C + 2x micro-HDMI)
    add_box(col, "RPi4_USBC_Pwr", (px + 0.031, py - 0.026, z_pcb + 0.0025), (0.009, 0.007, 0.0035), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "RPi4_MicroHDMI_1", (px + 0.016, py - 0.026, z_pcb + 0.0022), (0.007, 0.006, 0.003), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "RPi4_MicroHDMI_2", (px + 0.002, py - 0.026, z_pcb + 0.0022), (0.007, 0.006, 0.003), mat=mats["silver_alu"], bevel=0.0002)
    # 40-pin GPIO header along +Y edge
    add_box(col, "RPi4_GPIO_Base", (px + 0.006, py + 0.024, z_pcb + 0.002), (0.051, 0.005, 0.0025), mat=mats["pcb_black"], bevel=0.0002)
    add_box(col, "RPi4_GPIO_Pins", (px + 0.006, py + 0.024, z_pcb + 0.0055), (0.049, 0.0035, 0.005), mat=mats["gold"], bevel=0.0)
    # Wi-Fi RF Shield & SoC Finned Heatsink + Status LED
    add_box(col, "RPi4_WiFiShield", (px + 0.029, py + 0.008, z_pcb + 0.0022), (0.012, 0.010, 0.0028), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "RPi4_Heatsink_Base", (px + 0.008, py - 0.004, z_pcb + 0.0025), (0.016, 0.016, 0.003), mat=mats["dark_alu"], bevel=0.0002)
    for f in range(5):
        fy = (py - 0.009) + f * 0.003
        add_box(col, f"RPi4_Heatsink_Fin_{f}", (px + 0.008, fy, z_pcb + 0.0065), (0.016, 0.0012, 0.005), mat=mats["dark_alu"], bevel=0.0)
    add_box(col, "RPi4_PowerLED", (px + 0.039, py - 0.021, z_pcb + 0.0015), (0.002, 0.002, 0.0012), mat=mats["led_green"], bevel=0.0)

    # Red Mushroom E-Stop Button (rear-right on Deck 2, clear of M3 standoff and RPi4)
    ex, ey = -0.092, -0.038
    add_box(col, "EStop_YellowBase", (ex, ey, 0.088), (0.032, 0.032, 0.016), mat=mats["estop_yellow"], bevel=0.0015)
    add_cylinder(col, "EStop_Stem", (ex, ey, 0.100), 0.007, 0.010, segments=24, mat=mats["pcb_black"])
    add_cylinder(col, "EStop_Cap", (ex, ey, 0.108), 0.016, 0.010, segments=32, mat=mats["estop_red"], bevel=0.0025)

    # 4x Brass M3 Standoffs supporting Deck 3 (Z=0.080..0.132)
    for sx in (-0.085, 0.085):
        for sy in (-0.062, 0.062):
            add_cylinder(col, f"Standoff_D2D3_{sx:+.3f}_{sy:+.3f}", (sx, sy, 0.106), 0.0035, 0.052, segments=6, mat=mats["brass"], smooth=False)


def build_sensors(col, mats):
    """HP60C Depth Camera at front of Deck 2 + Deck 3 + LD19 360 LiDAR on top."""
    # --- 1. Angstrong Nuwa-HP60C (ASC60CG36) ---
    # L-bracket bolted flush onto Deck 2 (Z=0.080)
    add_box(col, "HP60C_Bracket_Base", (0.106, 0.0, 0.0815), (0.022, 0.054, 0.003), mat=mats["dark_alu"], bevel=0.0005)
    add_box(col, "HP60C_Bracket_Vert", (0.097, 0.0, 0.092), (0.003, 0.050, 0.020), mat=mats["dark_alu"], bevel=0.0005)

    # Main silver anodized pill housing (90mm wide Y x 19mm deep X x 25mm tall Z)
    hx, hy, hz = 0.111, 0.0, 0.098
    add_pill_extrude(col, "HP60C_Body", (hx, hy, hz), length_y=0.090, depth_x=0.019, height_z=0.025, mat=mats["silver_alu"], bevel=0.0008)

    # 17 thin aluminum cooling fins along upper/rear ridge (matching user's photo)
    for i in range(17):
        fy = -0.029 + i * 0.0029
        add_box(col, f"HP60C_Fin_{i}", (hx - 0.003, fy, hz + 0.0145), (0.014, 0.0012, 0.006), mat=mats["silver_alu"], bevel=0.0002)

    # White spec label on top-right of housing (visible in user photo, clear of fins)
    add_box(col, "HP60C_Label", (hx + 0.001, 0.029, hz + 0.0128), (0.010, 0.018, 0.0005), mat=mats["white_label"], bevel=0.0)

    # Glossy black front optical visor & 4 lenses
    add_pill_extrude(col, "HP60C_FrontVisor", (hx + 0.0085, hy, hz), length_y=0.082, depth_x=0.0035, height_z=0.020, mat=mats["gloss_black"], bevel=0.0004)
    lens_specs = [
        ("HP60C_IR_Projector", 0.026, 0.0055, mats["lens_ir"]),
        ("HP60C_RGB_Lens", 0.002, 0.0048, mats["lens_ar"]),
        ("HP60C_IR_Left", -0.016, 0.0045, mats["lens_ir"]),
        ("HP60C_IR_Right", -0.030, 0.0045, mats["lens_ir"]),
    ]
    for lname, ly, lr, lmat in lens_specs:
        add_cylinder(col, lname + "_Ring", (hx + 0.0102, ly, hz), lr + 0.0012, 0.0015, segments=24, mat=mats["gunmetal"], axis="X")
        add_cylinder(col, lname + "_Glass", (hx + 0.0108, ly, hz), lr, 0.001, segments=24, mat=lmat, axis="X")

    # Side USB-C plug & curved cable back into Pi 4 deck
    add_box(col, "HP60C_USBC_Plug", (hx, -0.052, hz), (0.011, 0.014, 0.007), mat=mats["pcb_black"], bevel=0.001)
    add_cable_curve(
        col,
        "HP60C_Cable",
        [
            (hx, -0.058, hz),
            (hx - 0.012, -0.072, hz - 0.004),
            (0.065, -0.068, 0.086),
            (0.020, -0.030, 0.086),
        ],
        radius=0.0020,
        mat=mats["pcb_black"],
    )

    # --- 2. Deck 3 (Z=0.132..0.136) + Pedestal + LDRobot LD19 ---
    add_box(col, "Deck3_LiDARPlate", (0.0, 0.0, 0.134), (0.196, 0.148, 0.004), mat=mats["carbon"], bevel=0.001)

    lx, ly = 0.010, 0.0
    # Raised pedestal
    add_cylinder(col, "LD19_Pedestal", (lx, ly, 0.141), 0.024, 0.010, segments=36, mat=mats["dark_alu"], bevel=0.0005)
    # LD19 square base (38.6 x 38.6 x 10mm) + 4 corner tabs/screws
    add_box(col, "LD19_Base", (lx, ly, 0.151), (0.0386, 0.0386, 0.010), mat=mats["pcb_black"], bevel=0.0012)
    for sx in (-0.016, 0.016):
        for sy in (-0.016, 0.016):
            add_cylinder(col, f"LD19_Screw_{sx:+.3f}_{sy:+.3f}", (lx + sx, ly + sy, 0.1565), 0.0018, 0.002, segments=12, mat=mats["chrome"])

    # Rotating turret optical window & gunmetal top cap (Z=0.156..0.180)
    add_cylinder(col, "LD19_LowerCollar", (lx, ly, 0.159), 0.0193, 0.006, segments=48, mat=mats["gunmetal"])
    add_cylinder(col, "LD19_OpticalBand", (lx, ly, 0.168), 0.0190, 0.014, segments=48, mat=mats["lidar_window"])
    # Internal dual optical barrels visible slightly / structural core
    add_cylinder(col, "LD19_Core", (lx, ly, 0.168), 0.011, 0.012, segments=24, mat=mats["dark_alu"])
    add_cylinder(col, "LD19_TopCap", (lx, ly, 0.1775), 0.0193, 0.005, segments=48, mat=mats["gunmetal"], bevel=0.0008)
    add_cylinder(col, "LD19_TopRing", (lx, ly, 0.1802), 0.012, 0.0008, segments=36, mat=mats["silver_alu"])

    # Rear serial cable from LD19 down through Deck 3 toward Pi 4
    add_cable_curve(
        col,
        "LD19_SerialCable",
        [
            (lx - 0.019, 0.0, 0.150),
            (lx - 0.036, -0.012, 0.142),
            (-0.045, -0.018, 0.125),
            (-0.046, -0.012, 0.095),
        ],
        radius=0.0018,
        mat=mats["pcb_black"],
    )


def build_studio_and_cameras(col, mats):
    """Studio ground plane, 3-point Cycles area lighting, and 4 verification cameras."""
    add_cylinder(col, "Studio_Floor", (0.0, 0.0, -0.001), 0.85, 0.002, segments=64, mat=mats["studio_floor"])

    # World shader
    scene = bpy.context.scene
    if scene.world is None:
        scene.world = bpy.data.worlds.new("StudioWorld")
    scene.world.use_nodes = True
    bg = scene.world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.08, 0.09, 0.11, 1.0)
        bg.inputs["Strength"].default_value = 0.45

    def add_area_light(name, loc, target, energy, size, color=(1.0, 1.0, 1.0)):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        lobj.location = loc
        direction = Vector(target) - Vector(loc)
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        link_to_collection(lobj, col)
        return lobj

    add_area_light("Light_Key", (0.45, -0.45, 0.55), (0.0, 0.0, 0.09), 22.0, 0.45, (1.0, 0.98, 0.95))
    add_area_light("Light_Fill", (-0.40, -0.50, 0.35), (0.0, 0.0, 0.08), 11.0, 0.60, (0.88, 0.94, 1.0))
    add_area_light("Light_Rim", (-0.35, 0.45, 0.48), (0.0, 0.0, 0.10), 16.0, 0.40, (0.95, 0.97, 1.0))

    def add_camera(name, loc, target, lens=50.0, ortho_scale=None):
        cdata = bpy.data.cameras.new(name=name)
        if ortho_scale is not None:
            cdata.type = "ORTHO"
            cdata.ortho_scale = ortho_scale
        else:
            cdata.lens = lens
        cdata.clip_start = 0.01
        cobj = bpy.data.objects.new(name, cdata)
        cobj.location = loc
        direction = Vector(target) - Vector(loc)
        cobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        link_to_collection(cobj, col)
        return cobj

    cams = {
        "01_hero_34": add_camera("Cam_Hero_34", (0.42, -0.35, 0.28), (0.0, 0.0, 0.09), lens=50.0),
        "02_front_sensors": add_camera("Cam_Front_Sensors", (0.33, -0.11, 0.15), (0.06, 0.0, 0.12), lens=55.0),
        "03_rear_rpi4": add_camera("Cam_Rear_RPi4", (-0.38, 0.28, 0.24), (-0.01, 0.0, 0.09), lens=50.0),
        "04_top_ortho": add_camera("Cam_Top_Ortho", (0.0, 0.0, 0.60), (0.0, 0.0, 0.0), ortho_scale=0.33),
    }
    return cams


def configure_render():
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 48
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1024
    scene.render.resolution_y = 768
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"


def select_robot_objects(robot_collections):
    bpy.ops.object.select_all(action="DESELECT")
    for col in robot_collections:
        for obj in col.objects:
            obj.select_set(True)


def main():
    clear_scene()
    mats = create_materials()

    c_chassis = create_collection("01_Chassis_Drive")
    c_power = create_collection("02_Power_Control")
    c_rpi = create_collection("03_RaspberryPi4")
    c_sensors = create_collection("04_Sensors_LD19_HP60C")
    c_studio = create_collection("05_Studio_Lighting")

    build_chassis_drive(c_chassis, mats)
    build_power_control(c_power, mats)
    build_raspberry_pi_deck(c_rpi, mats)
    build_sensors(c_sensors, mats)
    cams = build_studio_and_cameras(c_studio, mats)

    configure_render()
    bpy.context.scene.camera = cams["01_hero_34"]

    # Save native .blend file
    blend_path = OUT_DIR / "amr_robot.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))

    # Export GLB & STL (robot assembly only, without studio floor/lights/cameras)
    robot_cols = [c_chassis, c_power, c_rpi, c_sensors]
    select_robot_objects(robot_cols)
    bpy.ops.export_scene.gltf(
        filepath=str(OUT_DIR / "amr_robot.glb"),
        export_format="GLB",
        use_selection=True,
    )
    bpy.ops.wm.stl_export(
        filepath=str(OUT_DIR / "amr_robot.stl"),
        export_selected_objects=True,
    )
    bpy.ops.object.select_all(action="DESELECT")

    # Render 4 verification views
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    for tag, cam_obj in cams.items():
        bpy.context.scene.camera = cam_obj
        bpy.context.scene.render.filepath = str(RENDER_DIR / f"{tag}.png")
        bpy.ops.render.render(write_still=True)

    print("AMR Robot Blender build, exports, and 4 renders complete!")


if __name__ == "__main__":
    main()
