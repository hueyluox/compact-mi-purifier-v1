"""
v6.0.0 多视角高清工程渲染脚本（Blender 5.x Cycles + OpenImageDenoise，适配 8 GB RAM Mac mini）。

从 cad/purifier_assembly.blend 输出 4 张 v6.0.0 极简模块化工程展示图：
  1. renders/assembly_iso.png      — 整机等轴测成品图（6 大打印件 + 3×M6 柱套侧窗手拧）
  2. renders/cutaway_airflow.png   — 1/2 竖向半剖图（含风道流线：滤芯→一体倒角护栅→喇叭口→FLH175P叶轮→R26→15导叶→r=119无掐喉直壁→整流锥→深格栅→旋扣顶盖）
  3. renders/exploded_view.png     — 6 大核心件竖向爆炸装配图
  4. renders/a1_print_plates.png   — 拓竹 A1 (256×256 mm) 2×2 四盘全免支撑 PETG 摆盘示意图（从 v5.2 九盘砍至四盘！）

调用示例：
  blender --background --python cad/render_views.py -- --blend cad/purifier_assembly.blend --out-dir renders
"""

from __future__ import annotations

import argparse
import gc
import math
import os
import shutil
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import bpy
import bmesh
from mathutils import Matrix, Vector

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from cad_utils import (
    apply_boolean,
    bm_to_object,
    compute_assembly_datums,
    load_params,
    make_box,
    make_cylinder,
)


def configure_render_engine(res_x: int = 1600, res_y: int = 1200, samples: int = 48):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.render.resolution_x = res_x
    scene.render.resolution_y = res_y
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.compression = 15
    scene.render.use_stamp_date = False
    scene.render.use_stamp_time = False
    scene.render.use_stamp_render_time = False
    scene.render.use_stamp_frame = False
    scene.render.use_stamp_scene = False
    scene.render.use_stamp_camera = False
    scene.render.use_stamp_filename = False
    scene.render.use_stamp_note = False
    if hasattr(scene.render, "use_stamp_hostname"):
        scene.render.use_stamp_hostname = False
    if hasattr(scene.render, "use_stamp_memory"):
        scene.render.use_stamp_memory = False

    cycles = scene.cycles
    cycles.samples = samples
    cycles.use_adaptive_sampling = True
    cycles.adaptive_threshold = 0.025
    cycles.use_denoising = True
    if hasattr(cycles, "denoiser"):
        try:
            cycles.denoiser = "OPENIMAGEDENOISE"
        except Exception:
            pass
    cycles.max_bounces = 6
    cycles.diffuse_bounces = 3
    cycles.glossy_bounces = 3
    cycles.transmission_bounces = 4
    cycles.transparent_max_bounces = 4
    cycles.use_auto_tile = True
    cycles.tile_size = 512

    device_used = "CPU"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        gpu_devs = [dev for dev in prefs.devices if dev.type == "METAL"]
        if gpu_devs:
            for dev in prefs.devices:
                dev.use = (dev.type == "METAL")
            cycles.device = "GPU"
            device_used = f"GPU (METAL: {gpu_devs[0].name})"
    except Exception:
        pass
    if device_used == "CPU":
        cycles.device = "CPU"

    for look_view in ("AgX", "Filmic"):
        try:
            scene.view_settings.view_transform = look_view
            break
        except Exception:
            continue
    scene.view_settings.exposure = 0.42
    print(f"[render_views v6.0] Cycles {res_x}x{res_y} @ {samples}spp | device={device_used}")


def strip_png_text_metadata(png_path: str) -> None:
    """无损剔除 PNG 中的 tEXt/zTXt/iTXt 元数据块，防止 Blender 写入本机绝对路径。"""
    import struct as _st
    raw = Path(png_path).read_bytes()
    if raw[:8] != b"\x89PNG\r\n\x1a\n":
        return
    out = bytearray(raw[:8])
    pos = 8
    while pos + 8 <= len(raw):
        length = _st.unpack(">I", raw[pos:pos + 4])[0]
        ctype = raw[pos + 4:pos + 8]
        chunk_end = pos + 12 + length
        if ctype not in (b"tEXt", b"zTXt", b"iTXt"):
            out.extend(raw[pos:chunk_end])
        pos = chunk_end
    Path(png_path).write_bytes(bytes(out))


def make_studio_material(
    name: str,
    rgba: Tuple[float, float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.45,
    coat: float = 0.0,
    emission: Optional[Tuple[float, float, float]] = None,
    emission_strength: float = 0.0,
) -> bpy.types.Material:
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        if "Coat Weight" in bsdf.inputs:
            bsdf.inputs["Coat Weight"].default_value = coat
        if emission and "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
            bsdf.inputs["Emission Strength"].default_value = emission_strength
    return mat


def upgrade_scene_materials():
    mats = {
        "charcoal": make_studio_material("R_PETG_Charcoal", (0.10, 0.11, 0.13, 1.0), metallic=0.02, roughness=0.42, coat=0.10),
        "slate": make_studio_material("R_PETG_Slate", (0.21, 0.23, 0.27, 1.0), metallic=0.02, roughness=0.40, coat=0.10),
        "lid_ivory": make_studio_material("R_PETG_Lid_WarmGray", (0.76, 0.73, 0.68, 1.0), metallic=0.02, roughness=0.34, coat=0.14),
        "amber_sleeve": make_studio_material("R_PETG_Amber_Sleeve", (0.80, 0.42, 0.09, 1.0), metallic=0.02, roughness=0.35, coat=0.14),
        "knob_bronze": make_studio_material("R_Anodized_Bronze", (0.62, 0.38, 0.16, 1.0), metallic=0.72, roughness=0.25),
        "purple_filter": make_studio_material("R_Mi_Purple_Filter", (0.31, 0.13, 0.49, 1.0), metallic=0.0, roughness=0.66),
        "fan_metal": make_studio_material("R_Fan_FLH175P_Metal", (0.64, 0.68, 0.74, 1.0), metallic=0.88, roughness=0.24),
        "rod_ss304": make_studio_material("R_SS304_Rod", (0.85, 0.87, 0.90, 1.0), metallic=0.95, roughness=0.15),
        "hw_ss": make_studio_material("R_Hardware_SS", (0.78, 0.74, 0.56, 1.0), metallic=0.88, roughness=0.24),
        "cny_pcb": make_studio_material("R_CNY_PCB_Green", (0.09, 0.36, 0.20, 1.0), metallic=0.15, roughness=0.38),
        "cable_dark": make_studio_material("R_Cable_PVC", (0.04, 0.04, 0.05, 1.0), metallic=0.0, roughness=0.60),
        "coupon_teal": make_studio_material("R_Coupon_Teal", (0.14, 0.48, 0.56, 1.0), metallic=0.0, roughness=0.40, coat=0.10),
    }

    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        n = obj.name
        if n.startswith("P01") or n.startswith("P04"):
            m = mats["charcoal"]
        elif n.startswith("P02"):
            m = mats["slate"]
        elif n.startswith("P05"):
            m = mats["lid_ivory"]
        elif n.startswith("P06"):
            m = mats["amber_sleeve"]
        elif n.startswith("P07"):
            m = mats["knob_bronze"]
        elif n.startswith("P00"):
            m = mats["coupon_teal"]
        elif n == "REF_filter":
            m = mats["purple_filter"]
        elif n.startswith("REF_fan"):
            m = mats["fan_metal"]
        elif n == "REF_rods_M6":
            m = mats["rod_ss304"]
        elif n == "REF_fasteners_M4x16":
            m = mats["hw_ss"]
        elif n == "REF_cny_fa5_pro":
            m = mats["cny_pcb"]
        elif n == "REF_dc5525_cable":
            m = mats["cable_dark"]
        else:
            continue
        obj.data.materials.clear()
        obj.data.materials.append(m)


def setup_studio_lighting_and_backdrop(floor_z: float, scale: float = 1.0):
    for o in list(bpy.data.objects):
        if o.type in ("LIGHT", "CAMERA") or o.name.startswith("STUDIO_"):
            bpy.data.objects.remove(o, do_unlink=True)

    world = bpy.context.scene.world or bpy.data.worlds.new("StudioWorld")
    bpy.context.scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.89, 0.90, 0.92, 1.0)
        bg.inputs["Strength"].default_value = 0.74

    floor_sz = 2600.0 * scale
    bm_fl = bmesh.new()
    v0 = bm_fl.verts.new((-floor_sz, -floor_sz, floor_z))
    v1 = bm_fl.verts.new((floor_sz, -floor_sz, floor_z))
    v2 = bm_fl.verts.new((floor_sz, floor_sz, floor_z))
    v3 = bm_fl.verts.new((-floor_sz, floor_sz, floor_z))
    bm_fl.faces.new([v0, v1, v2, v3])
    floor_obj = bm_to_object(bm_fl, "STUDIO_Floor")
    floor_obj.data.materials.append(
        make_studio_material("STUDIO_Floor_Mat", (0.90, 0.91, 0.92, 1.0), metallic=0.0, roughness=0.78)
    )

    def add_area_light(name: str, loc, target, energy: float, size: float, color=(1.0, 1.0, 1.0)):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        bpy.context.scene.collection.objects.link(lobj)
        lobj.location = Vector(loc)
        lobj.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        return lobj

    c_z = floor_z + 260.0 * scale
    add_area_light("KeyLight", (750 * scale, -850 * scale, floor_z + 820 * scale), (0, 0, c_z), energy=145.0 * scale * scale, size=560 * scale, color=(1.0, 0.98, 0.95))
    add_area_light("FillLight", (-820 * scale, -500 * scale, floor_z + 520 * scale), (0, 0, c_z), energy=75.0 * scale * scale, size=680 * scale, color=(0.92, 0.96, 1.0))
    add_area_light("RimLight", (-200 * scale, 900 * scale, floor_z + 750 * scale), (0, 0, c_z), energy=98.0 * scale * scale, size=500 * scale, color=(1.0, 0.97, 0.93))


def setup_auto_camera(
    target_objs: Sequence[bpy.types.Object],
    azim_deg: float,
    elev_deg: float,
    lens_mm: float = 55.0,
    fill_ratio: float = 0.80,
) -> bpy.types.Object:
    bpy.context.view_layer.update()
    pts = []
    for o in target_objs:
        if o.type not in ("MESH", "FONT") or o.hide_render:
            continue
        mw = o.matrix_world
        for corner in o.bound_box:
            pts.append(mw @ Vector(corner))

    min_v = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    max_v = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    center = 0.5 * (min_v + max_v)

    az = math.radians(azim_deg)
    el = math.radians(elev_deg)
    view_dir = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))).normalized()

    cam_data = bpy.data.cameras.new("StudioCam")
    cam_data.lens = lens_mm
    cam_data.sensor_width = 36.0
    cam_data.clip_start = 1.0
    cam_data.clip_end = 25000.0
    cam_obj = bpy.data.objects.new("StudioCam", cam_data)
    bpy.context.scene.collection.objects.link(cam_obj)
    bpy.context.scene.camera = cam_obj

    rot_q = (-view_dir).to_track_quat("-Z", "Y")
    cam_right = rot_q @ Vector((1, 0, 0))
    cam_up = rot_q @ Vector((0, 1, 0))

    scene = bpy.context.scene
    aspect = scene.render.resolution_x / scene.render.resolution_y
    half_fov_x = math.atan((cam_data.sensor_width * 0.5) / lens_mm)
    half_fov_y = math.atan(math.tan(half_fov_x) / aspect)

    req_dist = 100.0
    for p in pts:
        rel = p - center
        px = abs(rel.dot(cam_right))
        py = abs(rel.dot(cam_up))
        pz = rel.dot(view_dir)
        dx = px / (math.tan(half_fov_x) * fill_ratio) + pz
        dy = py / (math.tan(half_fov_y) * fill_ratio) + pz
        req_dist = max(req_dist, dx, dy)

    cam_obj.location = center + view_dir * req_dist
    cam_obj.rotation_euler = rot_q.to_euler()
    return cam_obj


def get_assembly_objects() -> List[bpy.types.Object]:
    skip = {"P06_rod_sleeve_split_pair", "P00_fit_test_coupons"}
    return [
        o for o in bpy.data.objects
        if o.type == "MESH" and o.name not in skip and (o.name.startswith("P0") or o.name.startswith("REF_"))
    ]


def get_print_matrix(obj: bpy.types.Object) -> Matrix:
    flat = obj.get("print_matrix_flat")
    if flat and len(flat) == 16:
        return Matrix([flat[0:4], flat[4:8], flat[8:12], flat[12:16]])
    return Matrix.Identity(4)


def hide_helpers():
    for name in ("P06_rod_sleeve_split_pair", "P00_fit_test_coupons"):
        o = bpy.data.objects.get(name)
        if o:
            o.hide_render = True
            o.hide_viewport = True


def render_assembly_iso(blend_path: str, d: dict, out_path: str):
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    hide_helpers()
    upgrade_scene_materials()
    configure_render_engine(1600, 1200, samples=48)
    setup_studio_lighting_and_backdrop(floor_z=d["z_p01_bot"], scale=1.0)

    targets = [o for o in get_assembly_objects() if not o.hide_render]
    setup_auto_camera(targets, azim_deg=-38.0, elev_deg=22.0, lens_mm=58.0, fill_ratio=0.82)
    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 1/4] {out_path}")


def _build_airflow_arrow_strip(pts_rz: Sequence[Tuple[float, float]], side: float, col) -> bpy.types.Object:
    bm = bmesh.new()
    thick_y = 2.6
    half_w = 1.8
    rings = []
    n = len(pts_rz)
    for i, (r, z) in enumerate(pts_rz):
        if i == 0:
            dr, dz = pts_rz[1][0] - r, pts_rz[1][1] - z
        elif i == n - 1:
            dr, dz = r - pts_rz[i - 1][0], z - pts_rz[i - 1][1]
        else:
            dr, dz = pts_rz[i + 1][0] - pts_rz[i - 1][0], pts_rz[i + 1][1] - pts_rz[i - 1][1]
        L = max(math.hypot(dr, dz), 1e-6)
        nr, nz = -dz / L, dr / L
        cx, nx, y_mid = side * r, side * nr, 3.0
        rings.append([
            bm.verts.new((cx - nx * half_w, y_mid - thick_y * 0.5, z - nz * half_w)),
            bm.verts.new((cx + nx * half_w, y_mid - thick_y * 0.5, z + nz * half_w)),
            bm.verts.new((cx + nx * half_w, y_mid + thick_y * 0.5, z + nz * half_w)),
            bm.verts.new((cx - nx * half_w, y_mid + thick_y * 0.5, z - nz * half_w)),
        ])
    for i in range(n - 1):
        rA, rB = rings[i], rings[i + 1]
        for j in range(4):
            jn = (j + 1) % 4
            bm.faces.new([rA[j], rA[jn], rB[jn], rB[j]])
    bm.faces.new(list(reversed(rings[0])))

    r_last, z_last = pts_rz[-1]
    r_prev, z_prev = pts_rz[-2]
    dr, dz = r_last - r_prev, z_last - z_prev
    L = max(math.hypot(dr, dz), 1e-6)
    tr, tz = dr / L, dz / L
    nr, nz = -tz, tr
    cx, tx, nx, y_mid = side * r_last, side * tr, side * nr, 3.0
    aw, ah = 5.2, 11.0
    base = [
        bm.verts.new((cx - nx * aw, y_mid - aw * 0.6, z_last - nz * aw)),
        bm.verts.new((cx + nx * aw, y_mid - aw * 0.6, z_last + nz * aw)),
        bm.verts.new((cx + nx * aw, y_mid + aw * 0.6, z_last + nz * aw)),
        bm.verts.new((cx - nx * aw, y_mid + aw * 0.6, z_last - nz * aw)),
    ]
    tip = bm.verts.new((cx + tx * ah, y_mid, z_last + tz * ah))
    bm.faces.new(list(reversed(rings[-1])))
    bm.faces.new(list(reversed(base)))
    for j in range(4):
        jn = (j + 1) % 4
        bm.faces.new([base[j], base[jn], tip])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    obj = bm_to_object(bm, f"STUDIO_Flow_{int(side)}", col)
    obj.data.materials.append(
        make_studio_material(
            "R_Airflow_Cyan", (0.08, 0.72, 0.95, 1.0),
            roughness=0.25, emission=(0.06, 0.78, 1.0), emission_strength=3.5,
        )
    )
    return obj


def render_cutaway_airflow(blend_path: str, d: dict, out_path: str):
    """1/2 竖向半剖图：切去 Y < 0 的外筒/滤芯/顶盖，完整保留叶轮、CNY 调速盒与右侧 θ=0° M6+P06 柱套侧窗手拧结构。"""
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    hide_helpers()
    upgrade_scene_materials()
    configure_render_engine(1600, 1200, samples=52)
    setup_studio_lighting_and_backdrop(floor_z=d["z_p01_bot"], scale=1.0)

    cut_box = bm_to_object(make_box(-220.0, 220.0, -220.0, 0.0, d["z_p01_bot"] - 20.0, d["z_knob_top"] + 20.0), "_tmp_cut_half")
    for o in list(get_assembly_objects()):
        if o.hide_render:
            continue
        if o.name.startswith("REF_fan") or o.name.startswith("P07") or o.name == "REF_cny_fa5_pro":
            continue
        if o.name == "REF_rods_M6" or o.name.startswith("P06_rod_sleeve"):
            rod_cut = bm_to_object(make_box(-220.0, 220.0, -220.0, -14.0, d["z_p01_bot"] - 20.0, d["z_knob_top"] + 20.0), "_tmp_rod_cut")
            ys = [v.co.y for v in o.data.vertices]
            if max(ys) <= -14.0:
                o.hide_render = True
                o.hide_viewport = True
            elif min(ys) < -14.0:
                apply_boolean(o, rod_cut, operation="DIFFERENCE", remove_tool=False)
            bpy.data.objects.remove(rod_cut, do_unlink=True)
            continue
        ys = [v.co.y for v in o.data.vertices]
        if max(ys) <= 0.1:
            o.hide_render = True
            o.hide_viewport = True
            continue
        if min(ys) < 0.0:
            apply_boolean(o, cut_box, operation="DIFFERENCE", remove_tool=False)
    bpy.data.objects.remove(cut_box, do_unlink=True)

    z_f_mid = 0.5 * (d["z_filter_bot"] + d["z_filter_top"])
    flow_col = bpy.context.scene.collection
    arrows = []
    for side in (-1.0, 1.0):
        intake_pts = [
            (126.0, z_f_mid - 15.0),
            (86.0, z_f_mid - 10.0),
            (55.0, z_f_mid + 18.0),
            (46.0, z_f_mid + 62.0),
            (46.0, d["z_seal"] - 14.0),
            (50.0, d["z_nozzle_top"] + 4.0),
        ]
        z_diff_mid = 0.5 * (d["z_fairing_bot"] + d["z_grille_bot"])
        exhaust_pts = [
            (92.0, 44.0),
            (107.0, 48.0),
            (110.0, 74.0),
            (107.0, 114.0),
            (102.0, z_diff_mid),
            (96.0, d["z_grille_bot"] + 2.0),
            (84.0, d["z_grille_top"] + 4.0),
            (84.0, d["z_grille_top"] + 34.0),
        ]
        arrows.append(_build_airflow_arrow_strip(intake_pts, side, flow_col))
        arrows.append(_build_airflow_arrow_strip(exhaust_pts, side, flow_col))

    targets = [o for o in get_assembly_objects() if not o.hide_render] + arrows
    setup_auto_camera(targets, azim_deg=-80.0, elev_deg=11.0, lens_mm=65.0, fill_ratio=0.84)
    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 2/4] {out_path}")


def render_exploded_view(blend_path: str, d: dict, out_path: str):
    """v6.0.0 6 核心件竖向爆炸装配图（零热熔螺母、12 颗 M4×16 单规格螺丝、3×P06 柱套硬限位）。"""
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    hide_helpers()
    upgrade_scene_materials()
    configure_render_engine(1600, 1200, samples=44)

    z_offsets = {
        "P01_base": 0.0,
        "REF_rods_M6": 22.0,
        "REF_filter": 62.0,
        "P06_rod_sleeve": 122.0,
        "P06_rod_sleeve_2": 122.0,
        "P06_rod_sleeve_3": 122.0,
        "P02_body_guard_vanes": 225.0,
        "REF_fan_FLH175P": 325.0,
        "P04_hub_grille": 445.0,
        "REF_cny_fa5_pro": 530.0,
        "P05_pod_lid": 575.0,
        "P07_limit_knob": 640.0,
    }
    for obj in get_assembly_objects():
        if obj.name in ("REF_fasteners_M4x16", "REF_dc5525_cable"):
            obj.hide_render = True
            obj.hide_viewport = True
            continue
        obj.location.z += z_offsets.get(obj.name, 0.0)

    setup_studio_lighting_and_backdrop(floor_z=d["z_p01_bot"] - 24.0, scale=2.1)
    axis_obj = bm_to_object(make_cylinder(0.8, d["z_p01_bot"] - 18.0, d["z_knob_top"] + 650.0, segments=12), "STUDIO_AxisGuide")
    axis_obj.data.materials.append(make_studio_material("R_Axis_Guide", (0.55, 0.58, 0.62, 1.0), roughness=0.5))

    targets = [o for o in get_assembly_objects() if not o.hide_render]
    setup_auto_camera(targets, azim_deg=-38.0, elev_deg=15.0, lens_mm=58.0, fill_ratio=0.86)
    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 3/4] {out_path}")


def _add_a1_plate_mesh(cx: float, cy: float, label: str, mat_bed, mat_border, mat_safe) -> List[bpy.types.Object]:
    objs = []
    bed = bm_to_object(make_box(cx - 128.0, cx + 128.0, cy - 128.0, cy + 128.0, -3.5, -0.1), f"STUDIO_Plate_{label}")
    bed.data.materials.append(mat_bed)
    objs.append(bed)

    for half_s, t_w, z_h, mat, tag in (
        (128.0, 1.6, 0.15, mat_border, "Outer256"),
        (125.0, 0.9, 0.12, mat_safe, "Safe250"),
    ):
        bm = bmesh.new()
        strips = [
            make_box(cx - half_s, cx + half_s, cy - half_s, cy - half_s + t_w, -0.05, z_h),
            make_box(cx - half_s, cx + half_s, cy + half_s - t_w, cy + half_s, -0.05, z_h),
            make_box(cx - half_s, cx - half_s + t_w, cy - half_s, cy + half_s, -0.05, z_h),
            make_box(cx + half_s - t_w, cx + half_s, cy - half_s, cy + half_s, -0.05, z_h),
        ]
        for s_bm in strips:
            m = bpy.data.meshes.new("_tmp_st")
            s_bm.to_mesh(m)
            s_bm.free()
            bm.from_mesh(m)
            bpy.data.meshes.remove(m)
        frm = bm_to_object(bm, f"STUDIO_Frame_{label}_{tag}")
        frm.data.materials.append(mat)
        objs.append(frm)

    font_curve = bpy.data.curves.new(type="FONT", name=f"STUDIO_Text_{label}")
    font_curve.body = label
    font_curve.size = 15.0
    font_curve.align_x = "CENTER"
    font_curve.extrude = 0.4
    txt_obj = bpy.data.objects.new(f"STUDIO_Label_{label}", font_curve)
    bpy.context.scene.collection.objects.link(txt_obj)
    txt_obj.location = (cx, cy - 148.0, 0.2)
    txt_obj.data.materials.append(make_studio_material("R_Label_Dark", (0.12, 0.14, 0.18, 1.0), roughness=0.4))
    objs.append(txt_obj)
    return objs


def render_a1_print_plates(blend_path: str, d: dict, out_path: str):
    """
    拓竹 A1 (256×256 mm) v6.0.0 官方 6 盘全免支撑防倒 PETG 摆盘示意图（3×2 整齐布局，与正式 .3mf 1:1 一致）：
      - Plate 1 (左上): P00_fit_test_coupons 四合一公差试块 (20g / 51m)
      - Plate 2 (中上): P01_base 三叶蛛形防翘边底座 (180g / 5h08m)
      - Plate 3 (右上): P02_body_guard_vanes 拱形减重一体壳+护栅+导叶 (660g / 18h29m)
      - Plate 4 (左下): P04_hub_grille 倒放格栅贴床，锁定 4 墙 15% (848g / 25h00m)
      - Plate 5 (中下): P05_pod_lid + P07_limit_knob 矮件独立稳打盘 (85g / 2h43m)
      - Plate 6 (右下): 9× P06 三段短柱套 (<=86.14mm) 3×3 融合 10mm 大底裙防晃盘 (95g / 6h18m)
    """
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    upgrade_scene_materials()
    configure_render_engine(1920, 1280, samples=44)

    canonical = [
        "P00_fit_test_coupons",
        "P01_base",
        "P02_body_guard_vanes",
        "P04_hub_grille",
        "P05_pod_lid",
        "P07_limit_knob",
    ]
    for o in list(bpy.data.objects):
        if o.type == "MESH" and o.name not in canonical:
            bpy.data.objects.remove(o, do_unlink=True)

    for name in canonical:
        o = bpy.data.objects[name]
        o.hide_viewport = False
        o.hide_render = False
        tf = get_print_matrix(o)
        bm = bmesh.new()
        bm.from_mesh(o.data)
        bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
        bm.to_mesh(o.data)
        bm.free()
        o.data.update()
        o.matrix_world = Matrix.Identity(4)

    # 导入真实的 3 段防晃短柱套 STL (stl/P06_3seg_short_A1/) 组成 Plate 6 的 3×3 矩阵
    import struct as _struct

    def _import_binary_stl(stl_path: str, obj_name: str, mat) -> bpy.types.Object:
        bm_s = bmesh.new()
        with open(stl_path, "rb") as f:
            f.read(80)
            n_tri = _struct.unpack("<I", f.read(4))[0]
            for _ in range(n_tri):
                data = _struct.unpack("<12fH", f.read(50))
                v1 = bm_s.verts.new(data[3:6])
                v2 = bm_s.verts.new(data[6:9])
                v3 = bm_s.verts.new(data[9:12])
                try:
                    bm_s.faces.new((v1, v2, v3))
                except ValueError:
                    pass
        bmesh.ops.remove_doubles(bm_s, verts=bm_s.verts[:], dist=1e-4)
        bmesh.ops.recalc_face_normals(bm_s, faces=bm_s.faces[:])
        # 居中 XY 并把 Z_min 落到 0
        xs = [v.co.x for v in bm_s.verts]
        ys = [v.co.y for v in bm_s.verts]
        zs = [v.co.z for v in bm_s.verts]
        cx0, cy0, z0 = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys)), min(zs)
        for v in bm_s.verts:
            v.co.x -= cx0
            v.co.y -= cy0
            v.co.z -= z0
        obj_s = bm_to_object(bm_s, obj_name)
        obj_s.data.materials.append(mat)
        return obj_s

    mat_p06_amber = make_studio_material("R_P06_3Seg_Amber", (0.85, 0.58, 0.24, 1.0), roughness=0.38)
    mat_brim_pad = make_studio_material("R_P06_FusedBrim", (0.76, 0.52, 0.22, 1.0), roughness=0.45)

    setup_studio_lighting_and_backdrop(floor_z=-4.5, scale=2.8)

    xs_col = [-335.0, 0.0, 335.0]
    ys_row = [185.0, -185.0]
    plates = [
        (xs_col[0], ys_row[0], "P1: P00 Fit Test (20g / 51m)"),
        (xs_col[1], ys_row[0], "P2: P01 Base (180g / 5h08m)"),
        (xs_col[2], ys_row[0], "P3: P02 Body+Guard (660g / 18h29m)"),
        (xs_col[0], ys_row[1], "P4: P04 Hub 4w/15% (848g / 25h00m)"),
        (xs_col[1], ys_row[1], "P5: P05 + P07 (85g / 2h43m)"),
        (xs_col[2], ys_row[1], "P6: 9x P06 <=86mm (95g / 6h18m)"),
    ]
    mat_bed = make_studio_material("R_A1_PEI_Bed", (0.14, 0.14, 0.15, 1.0), metallic=0.22, roughness=0.52)
    mat_border = make_studio_material("R_A1_Border_Gold", (0.88, 0.64, 0.16, 1.0), metallic=0.35, roughness=0.32)
    mat_safe = make_studio_material("R_A1_Safe250", (0.28, 0.72, 0.88, 1.0), roughness=0.38)
    for cx, cy, label in plates:
        _add_a1_plate_mesh(cx, cy, label, mat_bed, mat_border, mat_safe)

    bpy.data.objects["P00_fit_test_coupons"].location = (xs_col[0], ys_row[0], 0.0)
    bpy.data.objects["P01_base"].location = (xs_col[1], ys_row[0], 0.0)
    bpy.data.objects["P02_body_guard_vanes"].location = (xs_col[2], ys_row[0], 0.0)
    bpy.data.objects["P04_hub_grille"].location = (xs_col[0], ys_row[1], 0.0)

    c5x, c5y = xs_col[1], ys_row[1]
    bpy.data.objects["P05_pod_lid"].location = (c5x - 36.0, c5y + 10.0, 0.0)
    bpy.data.objects["P07_limit_knob"].location = (c5x + 62.0, c5y - 8.0, 0.0)

    # Plate 6: 3×3 融合 10mm 大底裙 + 9 根 <=86.14mm 三段短柱套
    c6x, c6y = xs_col[2], ys_row[1]
    brim_pad = bm_to_object(make_box(c6x - 45.0, c6x + 45.0, c6y - 45.0, c6y + 45.0, 0.0, 0.35), "P06_Fused_Brim_Pad")
    brim_pad.data.materials.append(mat_brim_pad)

    seg_dir = PROJECT_ROOT / "stl" / "P06_3seg_short_A1"
    seg_templates = {
        "bottom": _import_binary_stl(str(seg_dir / "P06_3seg_bottom.stl"), "P06_3seg_bottom_0", mat_p06_amber),
        "middle": _import_binary_stl(str(seg_dir / "P06_3seg_middle.stl"), "P06_3seg_middle_0", mat_p06_amber),
        "top": _import_binary_stl(str(seg_dir / "P06_3seg_top.stl"), "P06_3seg_top_0", mat_p06_amber),
    }
    row_keys = [("bottom", -27.0), ("middle", 0.0), ("top", 27.0)]
    for key, oy in row_keys:
        src = seg_templates[key]
        src.location = (c6x - 27.0, c6y + oy, 0.2)
        for idx, ox in enumerate((0.0, 27.0), start=1):
            dup = src.copy()
            dup.data = src.data
            dup.name = f"P06_3seg_{key}_{idx}"
            bpy.context.scene.collection.objects.link(dup)
            dup.location = (c6x + ox, c6y + oy, 0.2)

    targets = [o for o in bpy.data.objects if o.type in ("MESH", "FONT") and not o.name.startswith("STUDIO_Floor")]
    setup_auto_camera(targets, azim_deg=-90.0, elev_deg=54.0, lens_mm=52.0, fill_ratio=0.90)
    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 4/4] {out_path}")


def main(argv: List[str]):
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = []
    parser = argparse.ArgumentParser(description="Render 4 high-res engineering views of DIY Air Purifier v6.0.0")
    parser.add_argument("--params", default=str(PROJECT_ROOT / "config" / "params.json"))
    parser.add_argument("--blend", default=str(PROJECT_ROOT / "cad" / "purifier_assembly.blend"))
    parser.add_argument("--out-dir", default=str(PROJECT_ROOT / "renders"))
    parser.add_argument("--copy-to", default=None)
    parser.add_argument("--only", choices=("all", "iso", "cutaway", "exploded", "plates"), default="all")
    args = parser.parse_args(argv)

    params, _ = load_params(args.params)
    d = compute_assembly_datums(params)
    os.makedirs(args.out_dir, exist_ok=True)

    outputs = [
        ("iso", "assembly_iso.png", render_assembly_iso),
        ("cutaway", "cutaway_airflow.png", render_cutaway_airflow),
        ("exploded", "exploded_view.png", render_exploded_view),
        ("plates", "a1_print_plates.png", render_a1_print_plates),
    ]
    for key, fname, fn in outputs:
        if args.only != "all" and args.only != key:
            continue
        out_path = os.path.join(args.out_dir, fname)
        fn(args.blend, d, out_path)
        strip_png_text_metadata(out_path)
        gc.collect()
        if args.copy_to:
            os.makedirs(args.copy_to, exist_ok=True)
            shutil.copy2(out_path, os.path.join(args.copy_to, fname))

    print(f"[render_views v6.0] Completed ({args.only}) successfully.")


if __name__ == "__main__":
    main(sys.argv)
