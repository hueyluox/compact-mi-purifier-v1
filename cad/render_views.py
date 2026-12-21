"""
多视角高清工程渲染脚本（Blender 5.x Cycles + OpenImageDenoise，适配 8 GB RAM Mac mini）。

从 cad/purifier_assembly.blend（或按需重新生成）输出 4 张工程展示图：
  1. renders/assembly_iso.png      — 整机等轴测成品图
  2. renders/cutaway_airflow.png   — 1/2 竖向半剖图（含风道流线箭头，直观展示滤芯→密封面→喇叭口→19069叶轮→R20→13导叶→整流锥→深格栅→电控仓）
  3. renders/exploded_view.png     — 竖向爆炸装配图
  4. renders/a1_print_plates.png   — 拓竹 A1 256×256 热床多盘打印摆盘示意图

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
from typing import Dict, List, Optional, Sequence, Tuple

import bpy
import bmesh
from mathutils import Euler, Matrix, Vector

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from cad_utils import (
    apply_boolean,
    bm_to_object,
    compute_assembly_datums,
    get_boolean_solver,
    load_params,
    make_box,
    make_cylinder,
    make_revolve,
)


# =============================================================================
# 渲染引擎、影棚灯光、材质与自动构图相机
# =============================================================================

def configure_render_engine(res_x: int = 1600, res_y: int = 1200, samples: int = 48):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.render.resolution_x = res_x
    scene.render.resolution_y = res_y
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.compression = 15

    # 8 GB Mac mini 内存友好设置：限制光路反弹与 tile，优先启用 Apple Metal GPU 或 CPU + OIDN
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

    # 探测 Metal GPU（Apple Silicon 极速渲染且省内存），失败回退 CPU
    device_used = "CPU"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for compute_type in ("METAL",):
            try:
                prefs.compute_device_type = compute_type
                prefs.get_devices()
                gpu_devs = [dev for dev in prefs.devices if dev.type == compute_type]
                if gpu_devs:
                    for dev in prefs.devices:
                        dev.use = (dev.type == compute_type)
                    cycles.device = "GPU"
                    device_used = f"GPU ({compute_type}: {gpu_devs[0].name})"
                    break
            except Exception:
                pass
    except Exception:
        pass
    if device_used == "CPU":
        cycles.device = "CPU"

    # 色彩管理：AgX / Filmic 保证金属高光与哑光深灰层次清晰
    for look_view in ("AgX", "Filmic"):
        try:
            scene.view_settings.view_transform = look_view
            break
        except Exception:
            continue
    scene.view_settings.exposure = 0.40
    print(f"[render_views] Cycles {res_x}x{res_y} @ {samples}spp | device={device_used}")


def make_studio_material(
    name: str,
    rgba: Tuple[float, float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.45,
    coat: float = 0.0,
    emission: Optional[Tuple[float, float, float]] = None,
    emission_strength: float = 0.0,
    alpha: float = 1.0,
) -> bpy.types.Material:
    if name in bpy.data.materials:
        mat = bpy.data.materials[name]
    else:
        mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        if "Coat Weight" in bsdf.inputs:
            bsdf.inputs["Coat Weight"].default_value = coat
        if "Alpha" in bsdf.inputs:
            bsdf.inputs["Alpha"].default_value = alpha
        if emission and "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
            bsdf.inputs["Emission Strength"].default_value = emission_strength
    return mat


def upgrade_scene_materials():
    """赋予高对比、真实物理质感（哑光深灰/石板灰 PETG、经典紫芯、金属感叶轮/不锈钢丝杆、琥珀色电控/LED 环）。"""
    mats = {
        "charcoal": make_studio_material("R_PETG_Charcoal", (0.09, 0.10, 0.12, 1.0), metallic=0.0, roughness=0.46, coat=0.08),
        "slate": make_studio_material("R_PETG_Slate", (0.20, 0.22, 0.26, 1.0), metallic=0.0, roughness=0.42, coat=0.10),
        "amber_pod": make_studio_material("R_PETG_Amber_Pod", (0.76, 0.38, 0.09, 1.0), metallic=0.05, roughness=0.35, coat=0.15),
        "lid_frosted": make_studio_material("R_PETG_Lid_WarmGray", (0.68, 0.64, 0.58, 1.0), metallic=0.04, roughness=0.34, coat=0.12),
        "amber_lug": make_studio_material("R_PETG_Amber_Accent", (0.82, 0.45, 0.10, 1.0), metallic=0.0, roughness=0.38, coat=0.10),
        "knob_bronze": make_studio_material("R_Anodized_Bronze", (0.58, 0.36, 0.16, 1.0), metallic=0.70, roughness=0.28),
        "tpu": make_studio_material("R_TPU_95A", (0.03, 0.03, 0.04, 1.0), metallic=0.0, roughness=0.78),
        "purple_filter": make_studio_material("R_Mi_Purple_Filter", (0.31, 0.13, 0.49, 1.0), metallic=0.0, roughness=0.66),
        "fan_metal": make_studio_material("R_Fan_19069_Metal", (0.64, 0.68, 0.74, 1.0), metallic=0.88, roughness=0.24),
        "rod_ss304": make_studio_material("R_SS304_Rod", (0.84, 0.86, 0.89, 1.0), metallic=0.95, roughness=0.16),
        "wire_orange": make_studio_material("R_Interlock_Wire", (0.92, 0.30, 0.06, 1.0), metallic=0.0, roughness=0.45),
        "hw_brass": make_studio_material("R_Hardware_Brass_SS", (0.78, 0.70, 0.35, 1.0), metallic=0.88, roughness=0.25),
        "kw11_red": make_studio_material("R_KW11_Switch_Red", (0.78, 0.12, 0.10, 1.0), metallic=0.10, roughness=0.38),
    }

    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        n = obj.name
        if n.startswith("P01") or n.startswith("P03"):
            m = mats["charcoal"]
        elif n.startswith("P02b"):
            m = mats["amber_lug"]
        elif n.startswith("P02") or n.startswith("P04"):
            m = mats["slate"]
        elif n.startswith("P05c"):
            m = mats["knob_bronze"]
        elif n.startswith("P05b"):
            m = mats["lid_frosted"]
        elif n.startswith("P05a"):
            m = mats["amber_pod"]
        elif n.startswith("P06") or n.startswith("P08") or n.startswith("P09"):
            m = mats["amber_lug"]
        elif n.startswith("P10"):
            m = mats["slate"]
        elif n.startswith("P07"):
            m = mats["tpu"]
        elif n == "REF_filter":
            m = mats["purple_filter"]
        elif n.startswith("REF_fan"):
            m = mats["fan_metal"]
        elif n == "REF_rods_M6":
            m = mats["rod_ss304"]
        elif n == "REF_interlock_wire":
            m = mats["wire_orange"]
        elif n == "REF_hardware_fasteners":
            m = mats["hw_brass"]
        elif n == "REF_kw11_switch":
            m = mats["kw11_red"]
        else:
            continue
        obj.data.materials.clear()
        obj.data.materials.append(m)


def setup_studio_lighting_and_backdrop(floor_z: float, scale: float = 1.0):
    """搭建柔和明亮的工业设计影棚（洁净浅暖灰背景 + 三点柔光面灯 + 漫反射地面）。"""
    # 删除旧灯光与背景
    for o in list(bpy.data.objects):
        if o.type in ("LIGHT", "CAMERA") or o.name.startswith("STUDIO_"):
            bpy.data.objects.remove(o, do_unlink=True)

    # 世界环境光（柔和浅暖灰）
    world = bpy.context.scene.world
    if world is None:
        world = bpy.data.worlds.new("StudioWorld")
        bpy.context.scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.88, 0.89, 0.91, 1.0)
        bg.inputs["Strength"].default_value = 0.72

    # 大面积漫反射影棚底板
    floor_sz = 2600.0 * scale
    bm_fl = bmesh.new()
    v0 = bm_fl.verts.new((-floor_sz, -floor_sz, floor_z))
    v1 = bm_fl.verts.new((floor_sz, -floor_sz, floor_z))
    v2 = bm_fl.verts.new((floor_sz, floor_sz, floor_z))
    v3 = bm_fl.verts.new((-floor_sz, floor_sz, floor_z))
    bm_fl.faces.new([v0, v1, v2, v3])
    floor_obj = bm_to_object(bm_fl, "STUDIO_Floor")
    floor_obj.data.materials.append(
        make_studio_material("STUDIO_Floor_Mat", (0.89, 0.90, 0.92, 1.0), metallic=0.0, roughness=0.78)
    )

    # 三点柔光面积灯（注意 1 Blender unit = 1 mm，但 Cycles 灯光 energy 按 scene scale_length 0.001 物理换算！）
    # 在 scale_length = 0.001 时，距目标 1000 unit = 1.0 m，energy ~ 80-200 W 恰好自然曝光
    def add_area_light(name: str, loc: Tuple[float, float, float], target: Tuple[float, float, float], energy: float, size: float, color=(1.0, 1.0, 1.0)):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        bpy.context.scene.collection.objects.link(lobj)
        lobj.location = Vector(loc)
        direction = Vector(target) - Vector(loc)
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        return lobj

    c_z = floor_z + 260.0 * scale
    add_area_light("KeyLight", (750 * scale, -850 * scale, floor_z + 820 * scale), (0, 0, c_z), energy=140.0 * scale * scale, size=550 * scale, color=(1.0, 0.98, 0.95))
    add_area_light("FillLight", (-820 * scale, -500 * scale, floor_z + 520 * scale), (0, 0, c_z), energy=70.0 * scale * scale, size=680 * scale, color=(0.92, 0.96, 1.0))
    add_area_light("RimLight", (-200 * scale, 900 * scale, floor_z + 750 * scale), (0, 0, c_z), energy=95.0 * scale * scale, size=500 * scale, color=(1.0, 0.97, 0.93))


def add_led_ring_accent(d: dict):
    """在 P05 顶面灯环槽位置添加发光琥珀色 WS2812B 灯环装饰，增强成品与剖视图视觉辨识度。"""
    z_top = d["z_p05_top"]
    bm = make_revolve(
        [(12.0, z_top - 0.1), (18.0, z_top - 0.1), (18.0, z_top + 0.35), (12.0, z_top + 0.35)],
        segments=72,
    )
    led = bm_to_object(bm, "STUDIO_LED_Ring")
    led.data.materials.append(
        make_studio_material(
            "R_LED_Amber_Glow",
            (1.0, 0.62, 0.15, 1.0),
            roughness=0.2,
            emission=(1.0, 0.55, 0.10),
            emission_strength=6.5,
        )
    )
    return led


def setup_auto_camera(
    target_objs: Sequence[bpy.types.Object],
    azim_deg: float,
    elev_deg: float,
    lens_mm: float = 55.0,
    fill_ratio: float = 0.80,
) -> bpy.types.Object:
    """根据目标物体组世界包围盒自动计算精确视角与距离，确保画面构图饱满且绝不裁边。"""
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

    # 计算所需距离使全部包围盒角点落入 fill_ratio 视锥内
    req_dist = 100.0
    for p in pts:
        rel = p - center
        px = abs(rel.dot(cam_right))
        py = abs(rel.dot(cam_up))
        pz = rel.dot(view_dir)  # 朝向相机方向的分量
        dx = px / (math.tan(half_fov_x) * fill_ratio) + pz
        dy = py / (math.tan(half_fov_y) * fill_ratio) + pz
        req_dist = max(req_dist, dx, dy)

    cam_obj.location = center + view_dir * req_dist
    cam_obj.rotation_euler = rot_q.to_euler()
    return cam_obj


def get_part_objects() -> List[bpy.types.Object]:
    return [
        o for o in bpy.data.objects
        if o.type == "MESH" and (o.name.startswith("P0") or o.name.startswith("P1") or o.name.startswith("REF_"))
    ]


def get_print_matrix(obj: bpy.types.Object) -> Matrix:
    flat = obj.get("print_matrix_flat")
    if flat and len(flat) == 16:
        return Matrix([flat[0:4], flat[4:8], flat[8:12], flat[12:16]])
    return Matrix.Identity(4)


# =============================================================================
# 4 张工程视图渲染器
# =============================================================================

def render_assembly_iso(blend_path: str, d: dict, out_path: str):
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    upgrade_scene_materials()
    configure_render_engine(1600, 1200, samples=48)
    setup_studio_lighting_and_backdrop(floor_z=d["z_p07_bot"], scale=1.0)
    led = add_led_ring_accent(d)

    targets = get_part_objects() + [led]
    setup_auto_camera(targets, azim_deg=-42.0, elev_deg=24.0, lens_mm=58.0, fill_ratio=0.82)

    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 1/4] {out_path}")


def _build_airflow_arrow_strip(pts_rz: Sequence[Tuple[float, float]], side: float, col) -> bpy.types.Object:
    """沿半剖面 (x = side * r, y = 4.0, z) 生成柔和发光青色气动流线箭头带。"""
    bm = bmesh.new()
    thick_y = 2.6
    half_w = 1.8

    # 沿路径生成方形管道 + 末端锥形箭头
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
        # 法向 (-dz/L, dr/L)
        nr, nz = -dz / L, dr / L
        cx = side * r
        nx = side * nr
        y_mid = 3.0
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

    # 末端箭头尖锥
    r_last, z_last = pts_rz[-1]
    r_prev, z_prev = pts_rz[-2]
    dr, dz = r_last - r_prev, z_last - z_prev
    L = max(math.hypot(dr, dz), 1e-6)
    tr, tz = dr / L, dz / L
    nr, nz = -tz, tr
    cx = side * r_last
    tx, nx = side * tr, side * nr
    y_mid = 3.0
    aw = 5.2
    ah = 11.0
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
            "R_Airflow_Cyan",
            (0.08, 0.72, 0.95, 1.0),
            roughness=0.25,
            emission=(0.06, 0.78, 1.0),
            emission_strength=3.5,
        )
    )
    return obj


def render_cutaway_airflow(blend_path: str, d: dict, out_path: str):
    """1/2 竖向半剖图：切去 Y < 0 的外壳/滤芯/密封盘/电控仓，保留叶轮全貌与单根完整丝杆+流线箭头。"""
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    upgrade_scene_materials()
    configure_render_engine(1600, 1200, samples=52)
    setup_studio_lighting_and_backdrop(floor_z=d["z_p07_bot"], scale=1.0)
    led = add_led_ring_accent(d)

    # 剖面高亮材质（给剖切面增加清晰可读边界）
    cut_box_bm = make_box(-220.0, 220.0, -220.0, 0.0, d["z_p07_bot"] - 20.0, d["z_knob_top"] + 20.0)
    cutter = bm_to_object(cut_box_bm, "_tmp_cut_half")

    # 对外壳/底座/滤芯/电控仓(P05a/P05b/P10)做干净 1/2 剖切；保留 REF_fan 与 P05c 旋钮完整展现！
    # 对 REF_rods_M6 仅裁掉前侧 Y < -10 的一根丝杆（保留右侧 θ=0° 剖面内丝杆+螺母+P06 卡口完整结构！）
    for o in list(get_part_objects()) + [led]:
        if o.hide_render:
            continue
        if o.name.startswith("REF_fan") or o.name.startswith("P05c") or o.name == "REF_kw11_switch":
            continue
        if o.name == "REF_rods_M6":
            rod_cut = bm_to_object(make_box(-220.0, 220.0, -220.0, -10.0, d["z_p07_bot"] - 20.0, d["z_knob_top"] + 20.0), "_tmp_rod_cut")
            apply_boolean(o, rod_cut, operation="DIFFERENCE", remove_tool=True)
            continue
        ys = [v.co.y for v in o.data.vertices]
        if max(ys) <= 0.1:
            o.hide_render = True
            o.hide_viewport = True
            continue
        if min(ys) < 0.0:
            apply_boolean(o, cutter, operation="DIFFERENCE", remove_tool=False)
    bpy.data.objects.remove(cutter, do_unlink=True)

    # 在剖切平面 Y = +3 mm 两侧添加发光青色气动风道流线（v5 实拍 1:1 叶轮 Z=26.5..68.5 → R24 碗转弯 → 导叶 Z=88..128 → 整流锥 → 深格栅！）
    z_f_mid = 0.5 * (d["z_filter_bot"] + d["z_filter_top"])
    flow_col = bpy.context.scene.collection
    arrows = []
    for side in (-1.0, 1.0):
        intake_pts = [
            (126.0, z_f_mid - 15.0),
            (86.0, z_f_mid - 10.0),
            (55.0, z_f_mid + 18.0),
            (46.0, z_f_mid + 62.0),
            (46.0, d["z_seal"] - 18.0),
            (50.0, d["z_nozzle_top"] + 4.0),
        ]
        z_diff_mid = 0.5 * (d["z_fairing_bot"] + d["z_grille_bot"])
        exhaust_pts = [
            (92.0, 44.0),
            (107.0, 48.0),
            (110.0, 74.0),
            (107.0, 114.0),
            (100.0, z_diff_mid),
            (95.0, d["z_grille_bot"] + 2.0),
            (84.0, d["z_grille_top"] + 4.0),
            (84.0, d["z_grille_top"] + 34.0),
        ]
        arrows.append(_build_airflow_arrow_strip(intake_pts, side, flow_col))
        arrows.append(_build_airflow_arrow_strip(exhaust_pts, side, flow_col))

    targets = [o for o in get_part_objects() if not o.hide_render] + arrows
    # 正面微斜 14° 视角，既看清完整 2D 剖面轮廓又能感受 3D 深度与扭转导叶！
    setup_auto_camera(targets, azim_deg=-80.0, elev_deg=11.0, lens_mm=65.0, fill_ratio=0.84)

    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 2/4] {out_path}")


def render_exploded_view(blend_path: str, d: dict, out_path: str):
    """竖向爆炸装配图：按装配次序沿 Z 轴拉开全部 9 个打印零件与 3 个参考组件。"""
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    upgrade_scene_materials()
    configure_render_engine(1600, 1200, samples=44)

    # 按自下而上装配顺序施加清晰紧凑爆炸位移（mm，清晰展示 P05a 底盒 → P10 顶口直落托盘 → P05b 顶盖 → P05c 旋钮！）
    z_offsets = {
        "P07_tpu_foot": -32.0,
        "P07_tpu_foot_2": -32.0,
        "P07_tpu_foot_3": -32.0,
        "P01_base": 0.0,
        "REF_rods_M6": 28.0,
        "REF_filter": 42.0,
        "P06_bayonet_lug": 96.0,
        "P06_bayonet_lug_2": 96.0,
        "P06_bayonet_lug_3": 96.0,
        "P08_interlock_bracket": 96.0,
        "REF_kw11_switch": 96.0,
        "P02b_mesh_retainer": 124.0,
        "P02_seal_bellmouth": 162.0,
        "REF_fan_19069": 225.0,
        "REF_fan_FLH175P": 225.0,
        "P03_housing_vanes": 320.0,
        "P09_wire_cover": 320.0,
        "P04_grille_fairing_hub": 455.0,
        "P05a_pod_base": 560.0,
        "P10_module_tray": 635.0,
        "P05b_pod_lid": 700.0,
        "P05c_knob_D6": 765.0,
    }
    for obj in get_part_objects():
        if obj.name in ("REF_interlock_wire", "REF_hardware_fasteners", "P02b_petg_guard_11spoke", "P05c_knob_knurled6"):
            obj.hide_render = True
            obj.hide_viewport = True
            continue
        dz = z_offsets.get(obj.name, 0.0)
        obj.location.z += dz
        if obj.name == "P09_wire_cover":
            obj.location.x -= 42.0

    setup_studio_lighting_and_backdrop(floor_z=d["z_p07_bot"] - 42.0, scale=2.3)

    z_bot_line = d["z_p07_bot"] - 36.0
    z_top_line = d["z_knob_top"] + 740.0
    axis_obj = bm_to_object(make_cylinder(0.8, z_bot_line, z_top_line, segments=12), "STUDIO_AxisGuide")
    axis_obj.data.materials.append(
        make_studio_material("R_Axis_Guide", (0.55, 0.58, 0.62, 1.0), roughness=0.5)
    )

    targets = get_part_objects()
    setup_auto_camera(targets, azim_deg=-38.0, elev_deg=15.0, lens_mm=58.0, fill_ratio=0.86)

    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 3/4] {out_path}")


def _add_a1_plate_mesh(cx: float, cy: float, label: str, mat_bed, mat_border, mat_safe) -> List[bpy.types.Object]:
    """生成一块 256×256 mm 拓竹 A1 纹理 PEI 热床板（含 246 mm 安全打印框与 3D 标识文字）。"""
    objs = []
    # 热床底板 256×256×3 mm（顶面在 Z=0）
    bed = bm_to_object(make_box(cx - 128.0, cx + 128.0, cy - 128.0, cy + 128.0, -3.5, -0.1), f"STUDIO_Plate_{label}")
    bed.data.materials.append(mat_bed)
    objs.append(bed)

    # 256 mm 外框（金黄色）与 246 mm 安全线框（浅青白）
    for half_s, t_w, z_h, mat, tag in (
        (128.0, 1.6, 0.15, mat_border, "Outer256"),
        (123.0, 0.9, 0.12, mat_safe, "Safe246"),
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

    # 3D 板号文字标识（放在热床前缘外侧）
    font_curve = bpy.data.curves.new(type="FONT", name=f"STUDIO_Text_{label}")
    font_curve.body = label
    font_curve.size = 16.0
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
    拓竹 A1 (256×256 mm) v5.2 分盘打印摆盘示意图（全 15 件 STL 零重叠 3×3 九盘展示）：
    - Row 1：Plate 1 P01 / Plate 2 P02 / Plate 3 P03
    - Row 2：Plate 4 P04 (倒放) / Plate 5 P05a+P05b+2×P05c+P08+P09 / Plate 6 3×P06 独立防倾覆盘（旋转 90° 使 38.9 mm 长边沿 A1 床动 Y 轴！）
    - Row 3：Plate 7 P10+P02b 压环 / Plate 8 P02b 11辐条备用护栅 / Plate 9 3×P07 (TPU 95A)
    """
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    upgrade_scene_materials()
    configure_render_engine(1920, 1440, samples=44)

    canonical = [
        "P01_base",
        "P02_seal_bellmouth",
        "P02b_mesh_retainer",
        "P02b_petg_guard_11spoke",
        "P03_housing_vanes",
        "P04_grille_fairing_hub",
        "P05a_pod_base",
        "P05b_pod_lid",
        "P05c_knob_D6",
        "P05c_knob_knurled6",
        "P06_bayonet_lug",
        "P07_tpu_foot",
        "P08_interlock_bracket",
        "P09_wire_cover",
        "P10_module_tray",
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

    setup_studio_lighting_and_backdrop(floor_z=-4.5, scale=3.1)

    # 3×3 整齐九盘阵列（每盘 256×256 mm，中心距 X=330 mm / Y=350 mm）
    xs_col = [-330.0, 0.0, 330.0]
    ys_row = [350.0, 0.0, -350.0]
    plates = [
        (xs_col[0], ys_row[0], "Plate 1: P01 Base (PETG)"),
        (xs_col[1], ys_row[0], "Plate 2: P02 Bellmouth (PETG)"),
        (xs_col[2], ys_row[0], "Plate 3: P03 Housing+Vanes (PETG)"),
        (xs_col[0], ys_row[1], "Plate 4: P04 Grille+Hub (UpsideDown)"),
        (xs_col[1], ys_row[1], "Plate 5: P05a+P05b+2xP05c+P08+P09"),
        (xs_col[2], ys_row[1], "Plate 6: 3xP06 Lugs (Rot90 along Y!)"),
        (xs_col[0], ys_row[2], "Plate 7: P10 Tray + P02b Retainer"),
        (xs_col[1], ys_row[2], "Plate 8: P02b 11-Spoke Guard (Alt)"),
        (xs_col[2], ys_row[2], "Plate 9: 3xP07 Feet (TPU 95A)"),
    ]

    mat_bed = make_studio_material("R_A1_PEI_Bed", (0.14, 0.14, 0.15, 1.0), metallic=0.22, roughness=0.52)
    mat_border = make_studio_material("R_A1_Border_Gold", (0.88, 0.64, 0.16, 1.0), metallic=0.35, roughness=0.32)
    mat_safe = make_studio_material("R_A1_Safe246", (0.28, 0.72, 0.88, 1.0), roughness=0.38)

    for cx, cy, label in plates:
        _add_a1_plate_mesh(cx, cy, label, mat_bed, mat_border, mat_safe)

    # Row 1 + Plate 4：4 盘 Ø246 大件
    bpy.data.objects["P01_base"].location = (xs_col[0], ys_row[0], 0.0)
    bpy.data.objects["P02_seal_bellmouth"].location = (xs_col[1], ys_row[0], 0.0)
    bpy.data.objects["P03_housing_vanes"].location = (xs_col[2], ys_row[0], 0.0)
    bpy.data.objects["P04_grille_fairing_hub"].location = (xs_col[0], ys_row[1], 0.0)

    # Plate 5（电控仓双件 + 双旋钮 + P08 + P09 燕尾盖板，零重叠布局）
    c5x, c5y = xs_col[1], ys_row[1]
    bpy.data.objects["P05a_pod_base"].location = (c5x - 52.0, c5y + 52.0, 0.0)
    bpy.data.objects["P05b_pod_lid"].location = (c5x + 58.0, c5y - 32.0, 0.0)
    bpy.data.objects["P05c_knob_D6"].location = (c5x + 62.0, c5y + 82.0, 0.0)
    bpy.data.objects["P05c_knob_knurled6"].location = (c5x + 102.0, c5y + 52.0, 0.0)
    bpy.data.objects["P08_interlock_bracket"].location = (c5x - 82.0, c5y - 52.0, 0.0)
    bpy.data.objects["P09_wire_cover"].location = (c5x, c5y - 110.0, 0.0)

    # Plate 6（v5.2 拆盘防倾覆优化：3×P06 绕 Z 轴旋转 90°，让 38.9 mm 长边严格沿 A1 热床运动 Y 轴单独排盘！）
    c6x, c6y = xs_col[2], ys_row[1]
    p06_src = bpy.data.objects["P06_bayonet_lug"]
    p06_src.rotation_euler = Euler((0.0, 0.0, math.pi * 0.5), "XYZ")
    p06_src.location = (c6x - 68.0, c6y, 0.0)
    for k, off_x in enumerate((0.0, 68.0), start=2):
        dup = p06_src.copy()
        dup.data = p06_src.data
        dup.name = f"P06_bayonet_lug_plate_{k}"
        bpy.context.scene.collection.objects.link(dup)
        dup.rotation_euler = Euler((0.0, 0.0, math.pi * 0.5), "XYZ")
        dup.location = (c6x + off_x, c6y, 0.0)

    # Plate 7（P10 Ø116 双层托盘 + 默认 P02b 钢网压环）
    c7x, c7y = xs_col[0], ys_row[2]
    bpy.data.objects["P10_module_tray"].location = (c7x - 58.0, c7y + 58.0, 0.0)
    bpy.data.objects["P02b_mesh_retainer"].location = (c7x + 54.0, c7y - 54.0, 0.0)

    # Plate 8（备用 11 辐条防手指护栅独立选装盘）
    c8x, c8y = xs_col[1], ys_row[2]
    bpy.data.objects["P02b_petg_guard_11spoke"].location = (c8x, c8y, 0.0)

    # Plate 9（TPU 95A）：3×P07 脚垫
    c9x, c9y = xs_col[2], ys_row[2]
    p07_src = bpy.data.objects["P07_tpu_foot"]
    p07_src.location = (c9x - 55.0, c9y, 0.0)
    for k, off_x in enumerate((0.0, 55.0), start=2):
        dup = p07_src.copy()
        dup.data = p07_src.data
        dup.name = f"P07_tpu_foot_plate_{k}"
        bpy.context.scene.collection.objects.link(dup)
        dup.location = (c9x + off_x, c9y, 0.0)

    targets = [o for o in bpy.data.objects if o.type in ("MESH", "FONT") and not o.name.startswith("STUDIO_Floor")]
    setup_auto_camera(targets, azim_deg=-90.0, elev_deg=56.0, lens_mm=50.0, fill_ratio=0.88)

    bpy.context.scene.render.filepath = out_path
    bpy.ops.render.render(write_still=True)
    print(f"  [RENDER 4/4] {out_path}")


def main(argv: List[str]):
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = []
    parser = argparse.ArgumentParser(description="Render 4 high-res engineering views of DIY Air Purifier")
    parser.add_argument("--params", default=str(PROJECT_ROOT / "config" / "params.json"))
    parser.add_argument("--blend", default=str(PROJECT_ROOT / "cad" / "purifier_assembly.blend"))
    parser.add_argument("--out-dir", default=str(PROJECT_ROOT / "renders"))
    parser.add_argument("--copy-to", default=None, help="Optional second directory (e.g. brain artifacts dir) to copy PNGs")
    args = parser.parse_args(argv)

    params, _ = load_params(args.params)
    d = compute_assembly_datums(params)
    os.makedirs(args.out_dir, exist_ok=True)

    outputs = [
        ("assembly_iso.png", render_assembly_iso),
        ("cutaway_airflow.png", render_cutaway_airflow),
        ("exploded_view.png", render_exploded_view),
        ("a1_print_plates.png", render_a1_print_plates),
    ]

    for fname, fn in outputs:
        out_path = os.path.join(args.out_dir, fname)
        fn(args.blend, d, out_path)
        gc.collect()
        if args.copy_to:
            os.makedirs(args.copy_to, exist_ok=True)
            shutil.copy2(out_path, os.path.join(args.copy_to, fname))

    print("[render_views] All 4 engineering renders completed successfully.")


if __name__ == "__main__":
    main(sys.argv)
