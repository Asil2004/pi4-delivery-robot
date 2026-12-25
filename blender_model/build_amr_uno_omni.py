"""
Blender 5.3+ headless CAD generator for the MentorPi-inspired Budget 4-Wheel Omni AMR:
- Compact folded black-aluminum MentorPi-style chassis + 4x Dual-Row Omni Wheels (60mm, 16 rollers each)
- 4x Yellow TT DC Gearmotors + 7.4V 2S Li-Ion Battery + 5V/5A UBEC Buck Regulator
- Arduino Uno R3 + stacked L293D 4-Channel Motor Shield V1 (2x L293D, 74HC595, M1-M4 terminals)
- Raspberry Pi 4 Model B (8GB) mounted side-by-side with USB link to Arduino Uno
- Angstrong Nuwa-HP60C (ASC60CG36) 3D RGB-D camera on front shelf + LDRobot LD19 360 LiDAR on top arch bridge

Coordinate convention: ROS 2 REP-103 (+X forward, +Y left, +Z up, Z=0 ground plane, 1 unit = 1 meter).
Run via:
  blender --background --python build_amr_uno_omni.py
"""

import math
import pathlib

import bmesh
import bpy
from mathutils import Vector

OUT_DIR = pathlib.Path(__file__).resolve().parent
RENDER_DIR = OUT_DIR / "renders_uno_omni"


def set_bsdf(bsdf, name, value):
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
    if not mat.node_tree:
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


def create_collection(name):
    col = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(col)
    return col


def link_to_collection(obj, col):
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    col.objects.link(obj)


def apply_bevel(obj, width=0.001, segments=2):
    mod = obj.modifiers.new(name="Bevel", type="BEVEL")
    mod.width = width
    mod.segments = segments
    mod.limit_method = "ANGLE"
    mod.angle_limit = math.radians(35.0)
    return mod


def set_smooth(obj):
    for poly in obj.data.polygons:
        poly.use_smooth = True


def add_box(col, name, center, size, mat=None, bevel=0.0007, rot_euler=(0.0, 0.0, 0.0)):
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
    segments=32,
    mat=None,
    axis="Z",
    rot_euler=None,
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
    if rot_euler is not None:
        obj.rotation_euler = rot_euler
    elif axis == "X":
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


def add_pill_extrude(col, name, center, length_y, depth_x, height_z, mat=None, bevel=0.0008):
    bm = bmesh.new()
    r = height_z / 2.0
    half_straight = max(0.001, (length_y - height_z) / 2.0)
    pts = []
    arc_steps = 16
    for i in range(arc_steps + 1):
        a = -math.pi / 2.0 + math.pi * (i / arc_steps)
        pts.append((half_straight + r * math.cos(a), r * math.sin(a)))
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


def add_cable_curve(col, name, points, radius=0.0020, mat=None):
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


def create_materials():
    return {
        "chassis_black": make_material("Mat_ChassisBlack", (0.045, 0.048, 0.054, 1.0), metallic=0.65, roughness=0.38),
        "dark_alu": make_material("Mat_DarkAlu", (0.10, 0.11, 0.13, 1.0), metallic=0.82, roughness=0.34),
        "silver_alu": make_material("Mat_SilverAlu", (0.74, 0.76, 0.79, 1.0), metallic=0.92, roughness=0.26),
        "gunmetal": make_material("Mat_Gunmetal", (0.24, 0.26, 0.29, 1.0), metallic=0.88, roughness=0.30),
        "chrome": make_material("Mat_Chrome", (0.86, 0.88, 0.90, 1.0), metallic=1.0, roughness=0.14),
        "brass": make_material("Mat_Brass", (0.76, 0.57, 0.22, 1.0), metallic=0.95, roughness=0.28),
        "gold": make_material("Mat_Gold", (0.88, 0.68, 0.20, 1.0), metallic=0.98, roughness=0.22),
        "rubber": make_material("Mat_RollerRubber", (0.028, 0.030, 0.033, 1.0), metallic=0.0, roughness=0.82),
        "wheel_red": make_material("Mat_WheelRed", (0.78, 0.07, 0.07, 1.0), metallic=0.25, roughness=0.28, coat_weight=0.4),
        "tt_yellow": make_material("Mat_TTMotorYellow", (0.92, 0.72, 0.04, 1.0), metallic=0.0, roughness=0.38),
        "uno_teal": make_material("Mat_ArduinoTeal", (0.015, 0.34, 0.39, 1.0), metallic=0.05, roughness=0.35, coat_weight=0.3),
        "shield_blue": make_material("Mat_L293DShieldBlue", (0.03, 0.19, 0.54, 1.0), metallic=0.05, roughness=0.35, coat_weight=0.3),
        "term_blue": make_material("Mat_TerminalBlue", (0.05, 0.35, 0.85, 1.0), metallic=0.0, roughness=0.36),
        "ic_black": make_material("Mat_ICBlack", (0.025, 0.026, 0.028, 1.0), metallic=0.05, roughness=0.42),
        "pcb_green": make_material("Mat_RPiGreen", (0.02, 0.25, 0.09, 1.0), metallic=0.05, roughness=0.36, coat_weight=0.3),
        "usb3_blue": make_material("Mat_USB3Blue", (0.04, 0.28, 0.85, 1.0), metallic=0.0, roughness=0.35),
        "battery_blue": make_material("Mat_BatteryBlue", (0.05, 0.26, 0.72, 1.0), metallic=0.05, roughness=0.28, coat_weight=0.4),
        "jumper_yellow": make_material("Mat_JumperYellow", (0.95, 0.78, 0.05, 1.0), metallic=0.0, roughness=0.35),
        "gloss_black": make_material("Mat_GlossBlack", (0.015, 0.015, 0.018, 1.0), metallic=0.05, roughness=0.08, coat_weight=0.8),
        "lidar_window": make_material("Mat_LiDARWindow", (0.04, 0.012, 0.018, 1.0), metallic=0.1, roughness=0.05, coat_weight=0.9),
        "lens_ar": make_material("Mat_LensAR", (0.16, 0.04, 0.24, 1.0), metallic=0.2, roughness=0.04, coat_weight=1.0),
        "lens_ir": make_material("Mat_LensIR", (0.03, 0.02, 0.04, 1.0), metallic=0.15, roughness=0.05, coat_weight=0.9),
        "white_label": make_material("Mat_WhiteLabel", (0.92, 0.92, 0.90, 1.0), metallic=0.0, roughness=0.55),
        "led_green": make_material(
            "Mat_LEDGreen",
            (0.10, 0.88, 0.25, 1.0),
            roughness=0.2,
            emission_color=(0.10, 0.88, 0.25, 1.0),
            emission_strength=3.5,
        ),
        "studio_floor": make_material("Mat_StudioFloor", (0.14, 0.15, 0.17, 1.0), metallic=0.0, roughness=0.72),
    }


def add_dual_row_omni_wheel(col, prefix, center, side_sign, mats):
    """60mm diameter (R=0.030m) dual-row omni wheel with red-accent hub and 16 barrel rollers."""
    wx, wy, wz = center
    add_cylinder(col, f"{prefix}_HubInner", (wx, wy - side_sign * 0.006, wz), 0.0225, 0.009, segments=32, mat=mats["chassis_black"], axis="Y")
    add_cylinder(col, f"{prefix}_HubOuter", (wx, wy + side_sign * 0.006, wz), 0.0225, 0.009, segments=32, mat=mats["chassis_black"], axis="Y")
    add_cylinder(col, f"{prefix}_RedRing", (wx, wy + side_sign * 0.0112, wz), 0.020, 0.0022, segments=32, mat=mats["wheel_red"], axis="Y")
    add_cylinder(col, f"{prefix}_CoreCap", (wx, wy + side_sign * 0.0124, wz), 0.009, 0.0025, segments=24, mat=mats["gunmetal"], axis="Y")
    for s in range(6):
        ang = s * (2.0 * math.pi / 6.0)
        add_box(
            col,
            f"{prefix}_Spoke_{s}",
            (wx + 0.012 * math.cos(ang), wy + side_sign * 0.0125, wz + 0.012 * math.sin(ang)),
            (0.012, 0.0025, 0.0028),
            mat=mats["chassis_black"],
            bevel=0.0002,
            rot_euler=(0.0, -ang, 0.0),
        )

    r_roller = 0.0068
    r_ring = 0.0232  # r_ring + r_roller = 0.0300m -> touches Z=0.000!
    for row_idx, (y_off, phase) in enumerate([(-0.007, 0.0), (0.007, math.pi / 8.0)]):
        for i in range(8):
            ang = phase + i * (2.0 * math.pi / 8.0)
            rx = wx + r_ring * math.cos(ang)
            rz = wz + r_ring * math.sin(ang)
            rot = (0.0, -ang, 0.0)
            add_cylinder(
                col,
                f"{prefix}_Roller_R{row_idx}_{i}",
                (rx, wy + y_off, rz),
                r_roller,
                0.0115,
                segments=16,
                mat=mats["rubber"],
                rot_euler=rot,
                bevel=0.0012,
            )

    add_cylinder(col, f"{prefix}_Shaft", (wx, wy - side_sign * 0.018, wz), 0.0032, 0.024, segments=16, mat=mats["chrome"], axis="Y")


def build_chassis_omni_drive(col, mats):
    """MentorPi-style compact black folded-aluminum lower chassis + 4x Omni Wheels + 4x TT Motors."""
    add_box(col, "Chassis_BottomPlate", (0.0, 0.0, 0.0155), (0.204, 0.136, 0.003), mat=mats["chassis_black"], bevel=0.0006)
    add_box(col, "Chassis_SideWall_L", (0.0, 0.0665, 0.0345), (0.200, 0.003, 0.035), mat=mats["chassis_black"], bevel=0.0005)
    add_box(col, "Chassis_SideWall_R", (0.0, -0.0665, 0.0345), (0.200, 0.003, 0.035), mat=mats["chassis_black"], bevel=0.0005)
    add_box(col, "Chassis_RearWall", (-0.1005, 0.0, 0.0345), (0.003, 0.136, 0.035), mat=mats["chassis_black"], bevel=0.0005)

    add_box(col, "Chassis_FrontApron", (0.1015, 0.0, 0.033), (0.004, 0.118, 0.038), mat=mats["chassis_black"], bevel=0.0008)
    for i in range(5):
        by = -0.024 + i * 0.012
        add_cylinder(col, f"FrontApron_Vent_{i}", (0.1038, by, 0.026), 0.0022, 0.001, segments=12, mat=mats["chrome"], axis="X")

    corners = [
        ("FL", 0.068, 1.0),
        ("FR", 0.068, -1.0),
        ("RL", -0.068, 1.0),
        ("RR", -0.068, -1.0),
    ]
    for tag, cx, side_sign in corners:
        add_dual_row_omni_wheel(col, f"OmniWheel_{tag}", (cx, side_sign * 0.092, 0.030), side_sign, mats)
        add_box(col, f"TTMotor_{tag}_Gearbox", (cx, side_sign * 0.044, 0.030), (0.022, 0.038, 0.019), mat=mats["tt_yellow"], bevel=0.0006)
        add_cylinder(col, f"TTMotor_{tag}_Can", (cx, side_sign * 0.018, 0.030), 0.0095, 0.020, segments=20, mat=mats["silver_alu"], axis="Y")

    add_box(col, "Battery_2S_LiIon", (-0.005, 0.0, 0.029), (0.068, 0.038, 0.020), mat=mats["battery_blue"], bevel=0.0018)
    add_box(col, "UBEC_5V5A", (0.048, 0.0, 0.024), (0.024, 0.022, 0.010), mat=mats["ic_black"], bevel=0.0006)


def build_arduino_l293d_deck(col, mats):
    """Deck 2 (Z=0.052..0.0555) + Arduino Uno R3 + stacked L293D 4-Channel Motor Shield V1."""
    add_box(col, "Deck2_MainPlate", (0.0, 0.0, 0.05375), (0.218, 0.150, 0.0035), mat=mats["chassis_black"], bevel=0.0008)

    ux, uy = -0.028, 0.036
    z_uno = 0.0613
    for dx in (-0.026, 0.026):
        for dy in (-0.021, 0.021):
            add_cylinder(col, f"Uno_Standoff_{dx:+.3f}_{dy:+.3f}", (ux + dx, uy + dy, 0.058), 0.0022, 0.005, segments=6, mat=mats["brass"], smooth=False)

    add_box(col, "ArduinoUno_PCB", (ux, uy, z_uno), (0.0686, 0.0534, 0.0016), mat=mats["uno_teal"], bevel=0.0004)
    add_box(col, "ArduinoUno_USBB", (ux - 0.030, uy + 0.012, z_uno + 0.006), (0.016, 0.012, 0.011), mat=mats["silver_alu"], bevel=0.0004)
    add_box(col, "ArduinoUno_DCJack", (ux - 0.029, uy - 0.017, z_uno + 0.006), (0.014, 0.009, 0.011), mat=mats["ic_black"], bevel=0.0004)
    add_box(col, "ArduinoUno_ATmega328P", (ux + 0.010, uy - 0.008, z_uno + 0.003), (0.035, 0.008, 0.004), mat=mats["ic_black"], bevel=0.0003)
    add_box(col, "Uno_Header_Left", (ux + 0.005, uy + 0.024, z_uno + 0.0065), (0.048, 0.003, 0.0115), mat=mats["ic_black"], bevel=0.0)
    add_box(col, "Uno_Header_Right", (ux + 0.005, uy - 0.024, z_uno + 0.0065), (0.048, 0.003, 0.0115), mat=mats["ic_black"], bevel=0.0)

    z_sh = 0.0745
    add_box(col, "L293D_Shield_PCB", (ux, uy, z_sh), (0.0686, 0.0534, 0.0016), mat=mats["shield_blue"], bevel=0.0004)
    add_box(col, "L293D_IC_1", (ux + 0.004, uy + 0.014, z_sh + 0.003), (0.020, 0.008, 0.0045), mat=mats["ic_black"], bevel=0.0003)
    add_box(col, "L293D_IC_2", (ux + 0.004, uy - 0.014, z_sh + 0.003), (0.020, 0.008, 0.0045), mat=mats["ic_black"], bevel=0.0003)
    add_box(col, "L293D_74HC595", (ux + 0.006, uy, z_sh + 0.0028), (0.019, 0.007, 0.004), mat=mats["ic_black"], bevel=0.0003)
    add_box(col, "L293D_Term_M1M2", (ux + 0.006, uy + 0.0225, z_sh + 0.006), (0.026, 0.008, 0.0105), mat=mats["term_blue"], bevel=0.0004)
    add_box(col, "L293D_Term_M3M4", (ux + 0.006, uy - 0.0225, z_sh + 0.006), (0.026, 0.008, 0.0105), mat=mats["term_blue"], bevel=0.0004)
    add_box(col, "L293D_Term_ExtPwr", (ux - 0.027, uy - 0.005, z_sh + 0.006), (0.008, 0.011, 0.0105), mat=mats["term_blue"], bevel=0.0004)
    add_cylinder(col, "L293D_Cap_1", (ux - 0.015, uy + 0.012, z_sh + 0.0055), 0.0038, 0.009, segments=18, mat=mats["ic_black"])
    add_cylinder(col, "L293D_Cap_2", (ux - 0.015, uy - 0.012, z_sh + 0.0055), 0.0038, 0.009, segments=18, mat=mats["ic_black"])
    add_box(col, "L293D_PWR_Jumper", (ux - 0.020, uy + 0.002, z_sh + 0.004), (0.003, 0.006, 0.006), mat=mats["jumper_yellow"], bevel=0.0002)
    add_box(col, "L293D_PowerLED", (ux + 0.026, uy + 0.004, z_sh + 0.002), (0.0025, 0.0025, 0.002), mat=mats["led_green"], bevel=0.0)
    add_box(col, "L293D_ResetBtn", (ux + 0.026, uy - 0.016, z_sh + 0.0025), (0.006, 0.006, 0.0035), mat=mats["silver_alu"], bevel=0.0003)


def build_raspberry_pi4(col, mats):
    """Raspberry Pi 4 Model B (8GB) mounted side-by-side at (-0.024, -0.036) with USB link to Uno."""
    px, py = -0.024, -0.036
    z_pcb = 0.0613
    for dx in (-0.029, 0.029):
        for dy in (-0.0245, 0.0245):
            add_cylinder(col, f"RPi4_Standoff_{dx:+.3f}_{dy:+.3f}", (px + dx, py + dy, 0.058), 0.0022, 0.005, segments=6, mat=mats["brass"], smooth=False)

    add_box(col, "RPi4_PCB", (px, py, z_pcb), (0.085, 0.056, 0.0016), mat=mats["pcb_green"], bevel=0.0004)
    add_box(col, "RPi4_RJ45", (px - 0.034, py - 0.018, z_pcb + 0.0075), (0.021, 0.016, 0.0135), mat=mats["silver_alu"], bevel=0.0004)
    add_box(col, "RPi4_USB3", (px - 0.035, py + 0.001, z_pcb + 0.0085), (0.017, 0.014, 0.0155), mat=mats["silver_alu"], bevel=0.0004)
    add_box(col, "RPi4_USB3_Tongue", (px - 0.0436, py + 0.001, z_pcb + 0.0085), (0.001, 0.011, 0.011), mat=mats["usb3_blue"], bevel=0.0)
    add_box(col, "RPi4_USB2", (px - 0.035, py + 0.019, z_pcb + 0.0085), (0.017, 0.014, 0.0155), mat=mats["silver_alu"], bevel=0.0004)
    add_box(col, "RPi4_USBC_Pwr", (px + 0.031, py - 0.026, z_pcb + 0.0025), (0.009, 0.007, 0.0035), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "RPi4_MicroHDMI_1", (px + 0.016, py - 0.026, z_pcb + 0.0022), (0.007, 0.006, 0.003), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "RPi4_MicroHDMI_2", (px + 0.002, py - 0.026, z_pcb + 0.0022), (0.007, 0.006, 0.003), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "RPi4_GPIO_Base", (px + 0.006, py + 0.024, z_pcb + 0.002), (0.051, 0.005, 0.0025), mat=mats["ic_black"], bevel=0.0002)
    add_box(col, "RPi4_GPIO_Pins", (px + 0.006, py + 0.024, z_pcb + 0.0055), (0.049, 0.0035, 0.005), mat=mats["gold"], bevel=0.0)
    add_box(col, "RPi4_WiFiShield", (px + 0.029, py + 0.008, z_pcb + 0.0022), (0.012, 0.010, 0.0028), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "RPi4_Heatsink_Base", (px + 0.008, py - 0.004, z_pcb + 0.0025), (0.016, 0.016, 0.003), mat=mats["dark_alu"], bevel=0.0002)
    for f in range(5):
        fy = (py - 0.009) + f * 0.003
        add_box(col, f"RPi4_Heatsink_Fin_{f}", (px + 0.008, fy, z_pcb + 0.0065), (0.016, 0.0012, 0.005), mat=mats["dark_alu"], bevel=0.0)
    add_box(col, "RPi4_PowerLED", (px + 0.039, py - 0.021, z_pcb + 0.0015), (0.002, 0.002, 0.0012), mat=mats["led_green"], bevel=0.0)

    add_cable_curve(
        col,
        "USB_Pi4_to_Uno_Cable",
        [
            (px - 0.044, py + 0.019, z_pcb + 0.0085),
            (-0.088, -0.012, z_pcb + 0.0085),
            (-0.090, 0.024, z_pcb + 0.0085),
            (-0.066, 0.048, z_pcb + 0.006),
        ],
        radius=0.0022,
        mat=mats["ic_black"],
    )


def build_mentorpi_arch_and_sensors(col, mats):
    """MentorPi-style front camera shelf (Nuwa-HP60C) + folded top LiDAR arch bridge (LD19)."""
    for sign, sname in [(1.0, "L"), (-1.0, "R")]:
        add_box(col, f"FrontShelf_Leg_{sname}", (0.078, sign * 0.056, 0.074), (0.042, 0.003, 0.037), mat=mats["chassis_black"], bevel=0.0005)
    add_box(col, "FrontShelf_Plate", (0.081, 0.0, 0.0935), (0.052, 0.118, 0.003), mat=mats["chassis_black"], bevel=0.0006)
    add_box(col, "HP60C_Saddle", (0.098, 0.0, 0.0965), (0.016, 0.044, 0.003), mat=mats["dark_alu"], bevel=0.0004)

    hx, hy, hz = 0.104, 0.0, 0.1095
    add_pill_extrude(col, "HP60C_Body", (hx, hy, hz), length_y=0.090, depth_x=0.019, height_z=0.025, mat=mats["silver_alu"], bevel=0.0008)
    for i in range(17):
        fy = -0.029 + i * 0.0029
        add_box(col, f"HP60C_Fin_{i}", (hx - 0.003, fy, hz + 0.0145), (0.014, 0.0012, 0.006), mat=mats["silver_alu"], bevel=0.0002)
    add_box(col, "HP60C_Label", (hx + 0.001, 0.029, hz + 0.0128), (0.010, 0.018, 0.0005), mat=mats["white_label"], bevel=0.0)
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

    add_box(col, "HP60C_USBC_Plug", (hx, -0.052, hz), (0.011, 0.014, 0.007), mat=mats["ic_black"], bevel=0.001)
    add_cable_curve(
        col,
        "HP60C_Cable",
        [
            (hx, -0.058, hz),
            (0.082, -0.072, 0.098),
            (0.032, -0.072, 0.074),
            (-0.064, -0.035, 0.070),
        ],
        radius=0.0019,
        mat=mats["ic_black"],
    )

    for sign, sname in [(1.0, "L"), (-1.0, "R")]:
        add_box(col, f"Arch_PillarFront_{sname}", (0.038, sign * 0.070, 0.090), (0.016, 0.0035, 0.070), mat=mats["chassis_black"], bevel=0.0005)
        add_box(col, f"Arch_PillarRear_{sname}", (-0.034, sign * 0.070, 0.090), (0.016, 0.0035, 0.070), mat=mats["chassis_black"], bevel=0.0005)
        add_box(col, f"Arch_SideRail_{sname}", (0.002, sign * 0.070, 0.118), (0.092, 0.0035, 0.014), mat=mats["chassis_black"], bevel=0.0005)
    add_box(col, "Arch_TopPlate", (0.002, 0.0, 0.126), (0.104, 0.144, 0.004), mat=mats["chassis_black"], bevel=0.0008)

    lx, ly = 0.004, 0.0
    add_cylinder(col, "LD19_Pedestal", (lx, ly, 0.132), 0.023, 0.008, segments=36, mat=mats["dark_alu"], bevel=0.0005)
    add_box(col, "LD19_Base", (lx, ly, 0.141), (0.0386, 0.0386, 0.010), mat=mats["ic_black"], bevel=0.0012)
    for sx in (-0.016, 0.016):
        for sy in (-0.016, 0.016):
            add_cylinder(col, f"LD19_Screw_{sx:+.3f}_{sy:+.3f}", (lx + sx, ly + sy, 0.1465), 0.0018, 0.002, segments=12, mat=mats["chrome"])
    add_cylinder(col, "LD19_LowerCollar", (lx, ly, 0.149), 0.0193, 0.006, segments=48, mat=mats["gunmetal"])
    add_cylinder(col, "LD19_OpticalBand", (lx, ly, 0.158), 0.0190, 0.014, segments=48, mat=mats["lidar_window"])
    add_cylinder(col, "LD19_Core", (lx, ly, 0.158), 0.011, 0.012, segments=24, mat=mats["dark_alu"])
    add_cylinder(col, "LD19_TopCap", (lx, ly, 0.1675), 0.0193, 0.005, segments=48, mat=mats["gunmetal"], bevel=0.0008)
    add_cylinder(col, "LD19_TopRing", (lx, ly, 0.1702), 0.012, 0.0008, segments=36, mat=mats["silver_alu"])

    add_cable_curve(
        col,
        "LD19_SerialCable",
        [
            (lx - 0.019, 0.0, 0.140),
            (-0.044, -0.020, 0.130),
            (-0.058, -0.032, 0.105),
            (-0.064, -0.035, 0.074),
        ],
        radius=0.0018,
        mat=mats["ic_black"],
    )


def build_studio_and_cameras(col, mats):
    add_cylinder(col, "Studio_Floor", (0.0, 0.0, -0.001), 0.85, 0.002, segments=64, mat=mats["studio_floor"])

    scene = bpy.context.scene
    if scene.world is None:
        scene.world = bpy.data.worlds.new("StudioWorld")
    if not scene.world.node_tree:
        scene.world.use_nodes = True
    bg = scene.world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.09, 0.10, 0.12, 1.0)
        bg.inputs["Strength"].default_value = 0.5

    def add_area_light(name, loc, target, energy, size, color=(1.0, 1.0, 1.0)):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        lobj.location = loc
        lobj.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        link_to_collection(lobj, col)

    add_area_light("Light_Key", (0.45, -0.45, 0.55), (0.0, 0.0, 0.08), 24.0, 0.45, (1.0, 0.98, 0.95))
    add_area_light("Light_Fill", (-0.42, -0.45, 0.35), (0.0, 0.0, 0.08), 12.0, 0.60, (0.88, 0.94, 1.0))
    add_area_light("Light_Rim", (-0.32, 0.48, 0.48), (0.0, 0.0, 0.09), 18.0, 0.40, (0.95, 0.97, 1.0))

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
        cobj.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        link_to_collection(cobj, col)
        return cobj

    return {
        "01_hero_34": add_camera("Cam_Hero_34", (0.39, -0.34, 0.25), (0.0, 0.0, 0.085), lens=50.0),
        "02_front_sensors": add_camera("Cam_Front_Sensors", (0.34, -0.10, 0.14), (0.05, 0.0, 0.115), lens=55.0),
        "03_arduino_l293d_pi4": add_camera("Cam_Rear_Boards", (-0.36, 0.26, 0.22), (-0.02, 0.0, 0.08), lens=50.0),
        "04_top_ortho": add_camera("Cam_Top_Ortho", (0.0, 0.0, 0.58), (0.0, 0.0, 0.0), ortho_scale=0.31),
    }


def configure_render():
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 32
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
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mats = create_materials()

    c_chassis = create_collection("01_Chassis_OmniDrive")
    c_uno = create_collection("02_ArduinoUno_L293D_Power")
    c_rpi = create_collection("03_RaspberryPi4")
    c_sensors = create_collection("04_Sensors_LD19_HP60C")
    c_studio = create_collection("05_Studio_Lighting")

    build_chassis_omni_drive(c_chassis, mats)
    build_arduino_l293d_deck(c_uno, mats)
    build_raspberry_pi4(c_rpi, mats)
    build_mentorpi_arch_and_sensors(c_sensors, mats)
    cams = build_studio_and_cameras(c_studio, mats)

    configure_render()
    bpy.context.scene.camera = cams["01_hero_34"]

    bpy.ops.wm.save_as_mainfile(filepath=str(OUT_DIR / "amr_uno_omni.blend"))

    robot_cols = [c_chassis, c_uno, c_rpi, c_sensors]
    select_robot_objects(robot_cols)
    bpy.ops.export_scene.gltf(
        filepath=str(OUT_DIR / "amr_uno_omni.glb"),
        export_format="GLB",
        use_selection=True,
    )
    bpy.ops.wm.stl_export(
        filepath=str(OUT_DIR / "amr_uno_omni.stl"),
        export_selected_objects=True,
    )
    bpy.ops.object.select_all(action="DESELECT")

    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    for tag, cam_obj in cams.items():
        bpy.context.scene.camera = cam_obj
        bpy.context.scene.render.filepath = str(RENDER_DIR / f"{tag}.png")
        bpy.ops.render.render(write_still=True)

    print("Budget Uno + L293D + 4x Omni AMR Blender build complete!")


if __name__ == "__main__":
    main()
