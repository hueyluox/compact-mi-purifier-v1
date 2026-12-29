#!/usr/bin/env python3
"""
v9.1 无瑕终极版（Flawless Edition · Apex-Top Monocoque）— 工业级 Cycles 美学定妆渲染脚本（适配 8 GB RAM Mac mini）。

严格单进程串行渲染，每镜独立清理场景并 gc.collect()，生成原始高清分镜后由 compose_renders_v9.py 合成四套交付大片：
  1. v6_v7_v8_v91_evolution.png  — v6 → v7 → v8 → v9.1 四代 1:1 真实毫米尺度同框进化图（重点展示砍掉蜘蛛脚收进 Ø222 纯净投影柱体）
  2. v91_apex_hero_studio.png    — v9.1 3/4 英雄照 + 顶面特写（0 外露顶面黑线 + 0° 刀口 11 叶径向顶栅 + 10 条对称抗扭筋）+ 无蜘蛛脚 Ø222 底座特写
  3. v91_engineering_fixes.png   — v9.1 工程升级剖视四宫格：
                                   ① 180° 主梁空心内走线管 + 44° 刀口静子 + 顶栅抗扭拉筋；
                                   ② 旋卡 1.2 mm 闭孔 EVA 软垫槽 + 2.00 mm P05 槽后壁 + 防象脚倒角；
                                   ③ Ø222 齐平 6 脚底座 + 1.2 kg 配重定位位 + 滤芯微调垫圈；
                                   ④ 全直径 Ø222 旋卡测试环对 + 三厚度 XY-KPWM 试片 + P00 公差块
  4. v91_plates_and_test_kit.png — 4 核心盘（含 Plate 4 5 mm brim 防翘与滤芯垫圈）+ 2 试件盘（T1+T2）1:1 排盘预览

用法（运行前确认无 Gmsh / 其他 Blender 进程）：
  /opt/homebrew/bin/blender --background --python v9/cad/render_views_v9.py -- --raw-dir v9/renders/_raw_tmp
"""

from __future__ import annotations

import argparse
import gc
import math
import struct
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import bpy
import bmesh
from mathutils import Matrix, Vector

V9_CAD_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_CAD_DIR.parent
REPO_ROOT = V9_ROOT.parent
if str(V9_CAD_DIR) not in sys.path:
    sys.path.insert(0, str(V9_CAD_DIR))

from cad_utils_v9 import (
    apply_boolean,
    bm_to_object,
    compute_assembly_datums_v9,
    load_params_v9,
    make_box,
    make_cylinder,
    make_rounded_rect_prism,
)
from build_bambu_3mf_v9_06mm import get_plate4_placements, get_test_kit_placements


V91_SKIP_HELPERS = {
    "P01_outrigger_foot_v9",
    "P06_flat_std_v9",
    "P06_flat_wire_v9",
    "P06_filter_shims_v91",
    "P00_fit_test_v9",
    "P00_bayonet_ring_p02_v91",
    "P00_bayonet_ring_p04_v91",
    "P00_bayonet_ring_test_v91",
    "P00_kpwm_3thick_test_v91",
    "P05_pod_lid_knob_v9",
}


def configure_render_engine(res_x: int = 1600, res_y: int = 1200, samples: int = 52, exposure: float = 0.28):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.render.resolution_x = res_x
    scene.render.resolution_y = res_y
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.compression = 15
    for attr in (
        "use_stamp_date", "use_stamp_time", "use_stamp_render_time", "use_stamp_frame",
        "use_stamp_scene", "use_stamp_camera", "use_stamp_filename", "use_stamp_note",
        "use_stamp_hostname", "use_stamp_memory",
    ):
        if hasattr(scene.render, attr):
            setattr(scene.render, attr, False)

    cycles = scene.cycles
    cycles.samples = samples
    cycles.use_adaptive_sampling = True
    cycles.adaptive_threshold = 0.02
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
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    scene.view_settings.exposure = exposure
    print(f"[render_views_v91] Cycles {res_x}x{res_y} @ {samples}spp | device={device_used}", flush=True)


def strip_png_text_metadata(png_path: str | Path) -> None:
    """无损清除 PNG tEXt/zTXt/iTXt，防本机路径泄露。"""
    p = Path(png_path)
    raw = p.read_bytes()
    if raw[:8] != b"\x89PNG\r\n\x1a\n":
        return
    out = bytearray(raw[:8])
    pos = 8
    while pos + 8 <= len(raw):
        length = struct.unpack(">I", raw[pos:pos + 4])[0]
        ctype = raw[pos + 4:pos + 8]
        chunk_end = pos + 12 + length
        if ctype not in (b"tEXt", b"zTXt", b"iTXt"):
            out.extend(raw[pos:chunk_end])
        pos = chunk_end
    p.write_bytes(bytes(out))


def make_studio_material(
    name: str,
    rgba: Tuple[float, float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.36,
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
        if "Specular IOR Level" in bsdf.inputs:
            bsdf.inputs["Specular IOR Level"].default_value = 0.48
        if emission and "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
            bsdf.inputs["Emission Strength"].default_value = emission_strength
    return mat


def make_pleated_purple_filter_material(name: str = "R91_Mi_Purple_HEPA") -> bpy.types.Material:
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    if not bsdf:
        return mat
    bsdf.inputs["Base Color"].default_value = (0.215, 0.078, 0.355, 1.0)
    bsdf.inputs["Metallic"].default_value = 0.0
    bsdf.inputs["Roughness"].default_value = 0.78
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.22

    tex_coord = nt.nodes.new("ShaderNodeTexCoord")
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 42.0
    noise.inputs["Detail"].default_value = 5.0
    noise.inputs["Roughness"].default_value = 0.65
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.14
    bump.inputs["Distance"].default_value = 0.25
    nt.links.new(tex_coord.outputs["Object"], noise.inputs["Vector"])
    nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def get_apex_materials() -> Dict[str, bpy.types.Material]:
    return {
        "beige": make_studio_material("R91_PETG_DeepBeige", (0.60, 0.51, 0.37, 1.0), metallic=0.0, roughness=0.31, coat=0.18),
        "beige_light": make_studio_material("R91_PETG_IvoryContrast", (0.72, 0.64, 0.52, 1.0), metallic=0.0, roughness=0.30, coat=0.16),
        "brown": make_studio_material("R91_PETG_DarkBrown", (0.082, 0.044, 0.026, 1.0), metallic=0.0, roughness=0.32, coat=0.22),
        "brown_detail": make_studio_material("R91_PETG_BrownDetail", (0.145, 0.082, 0.050, 1.0), metallic=0.0, roughness=0.32, coat=0.20),
        "brown_light": make_studio_material("R91_PETG_BrownLight", (0.205, 0.120, 0.074, 1.0), metallic=0.0, roughness=0.30, coat=0.20),
        "v6_beige": make_studio_material("R91_V6_DeepBeige", (0.55, 0.47, 0.34, 1.0), metallic=0.0, roughness=0.40, coat=0.08),
        "v6_brown": make_studio_material("R91_V6_DarkBrown", (0.092, 0.050, 0.030, 1.0), metallic=0.0, roughness=0.40, coat=0.10),
        "v7_beige": make_studio_material("R91_V7_DeepBeige", (0.57, 0.48, 0.35, 1.0), metallic=0.0, roughness=0.37, coat=0.12),
        "v7_brown": make_studio_material("R91_V7_DarkBrown", (0.085, 0.045, 0.027, 1.0), metallic=0.0, roughness=0.37, coat=0.14),
        "v8_beige": make_studio_material("R91_V8_DeepBeige", (0.585, 0.495, 0.36, 1.0), metallic=0.0, roughness=0.34, coat=0.15),
        "v8_brown": make_studio_material("R91_V8_DarkBrown", (0.082, 0.044, 0.026, 1.0), metallic=0.0, roughness=0.34, coat=0.18),
        "purple_filter": make_pleated_purple_filter_material("R91_Mi_Purple_HEPA"),
        "fan_metal": make_studio_material("R91_Fan_Aluminum", (0.68, 0.72, 0.78, 1.0), metallic=0.88, roughness=0.22),
        "rod_ss304": make_studio_material("R91_SS304_Steel", (0.86, 0.88, 0.91, 1.0), metallic=0.95, roughness=0.14),
        "hw_ss": make_studio_material("R91_Fastener_Steel", (0.82, 0.84, 0.87, 1.0), metallic=0.92, roughness=0.18),
        "cast_iron": make_studio_material("R91_CastIron_Weight", (0.14, 0.15, 0.17, 1.0), metallic=0.78, roughness=0.46),
        "eva_gasket": make_studio_material("R91_EVA_Gasket_Coral", (0.74, 0.22, 0.14, 1.0), metallic=0.0, roughness=0.68),
        "kpwm_body": make_studio_material("R91_XY_KPWM_Matte", (0.036, 0.040, 0.048, 1.0), metallic=0.12, roughness=0.25, coat=0.38),
        "kpwm_glass": make_studio_material("R91_XY_KPWM_Glass", (0.010, 0.012, 0.016, 1.0), metallic=0.05, roughness=0.07, coat=0.88),
        "kpwm_led": make_studio_material("R91_XY_KPWM_LED", (0.98, 0.94, 0.86, 1.0), roughness=0.15, emission=(1.0, 0.90, 0.74), emission_strength=3.6),
        "kpwm_knob_ring": make_studio_material("R91_XY_KPWM_Ring", (0.78, 0.70, 0.56, 1.0), metallic=0.88, roughness=0.22),
        "cable_pvc": make_studio_material("R91_Cable_Charcoal", (0.042, 0.046, 0.055, 1.0), metallic=0.05, roughness=0.34, coat=0.28),
        "cable_highlight": make_studio_material("R91_Cable_BlueHighlight", (0.14, 0.32, 0.48, 1.0), metallic=0.08, roughness=0.28, coat=0.38),
        "silicone_foot": make_studio_material("R91_Silicone_Rubber", (0.062, 0.062, 0.072, 1.0), metallic=0.0, roughness=0.78),
        "brim_amber": make_studio_material("R91_Brim_Amber", (0.58, 0.34, 0.14, 1.0), metallic=0.0, roughness=0.45),
    }


def assign_studio_materials_to_objs(
    objs: Sequence[bpy.types.Object],
    gen: str = "v9",
    cable_highlight: bool = False,
):
    mats = get_apex_materials()
    if gen == "v6":
        m_beige, m_brown = mats["v6_beige"], mats["v6_brown"]
    elif gen == "v7":
        m_beige, m_brown = mats["v7_beige"], mats["v7_brown"]
    elif gen == "v8":
        m_beige, m_brown = mats["v8_beige"], mats["v8_brown"]
    else:
        m_beige, m_brown = mats["beige"], mats["brown"]
    m_cable = mats["cable_highlight"] if cable_highlight else mats["cable_pvc"]

    for obj in objs:
        if obj.type != "MESH":
            continue
        n = obj.name
        if "P01" in n or "P06" in n or "P07" in n or (gen != "v6" and "P05" in n):
            m = m_brown
        elif "P02" in n or "P04" in n or (gen == "v6" and "P05" in n) or "P00" in n:
            m = m_beige
        elif "filter" in n.lower():
            m = mats["purple_filter"]
        elif "fan" in n.lower():
            m = mats["fan_metal"]
        elif "rods" in n.lower():
            m = mats["rod_ss304"]
        elif "fasteners" in n.lower():
            m = mats["hw_ss"]
        elif "kpwm" in n.lower() or "cny" in n.lower():
            m = mats["kpwm_body"]
        elif "cable" in n.lower():
            m = m_cable
        elif "feet" in n.lower():
            m = mats["silicone_foot"]
        else:
            continue
        obj.data.materials.clear()
        obj.data.materials.append(m)


def add_kpwm_display_cosmetic(
    z_p05_top: float,
    offset_xy: Tuple[float, float] = (0.0, 0.0),
    tag: str = "",
) -> List[bpy.types.Object]:
    mats = get_apex_materials()
    ox, oy = offset_xy
    created = []
    glass = bm_to_object(
        make_rounded_rect_prism(ox, oy + 11.0, 26.0, 34.0, 1.5, z_p05_top + 2.22, z_p05_top + 2.48, arc_segs=6),
        f"PROP_KPWM_Glass{tag}",
    )
    glass.data.materials.append(mats["kpwm_glass"])
    created.append(glass)

    bm_led = bmesh.new()
    def _add_seg(x0, x1, y0, y1):
        b = make_box(ox + x0, ox + x1, oy + y0, oy + y1, z_p05_top + 2.46, z_p05_top + 2.60)
        m = bpy.data.meshes.new("_tmp_seg91")
        b.to_mesh(m)
        b.free()
        bm_led.from_mesh(m)
        bpy.data.meshes.remove(m)

    # '20' (20% daily silent mode)
    _add_seg(-7.0, -5.5, 1.2, 8.8)
    _add_seg(-0.8, 0.8, 1.2, 8.8)
    _add_seg(5.5, 7.0, 1.2, 8.8)
    _add_seg(-7.0, 0.8, 7.3, 8.8)
    _add_seg(-0.8, 7.0, 1.2, 2.7)
    _add_seg(-7.0, -5.5, 12.2, 19.8)
    _add_seg(5.5, 7.0, 12.2, 19.8)
    _add_seg(-7.0, 7.0, 12.2, 13.7)
    _add_seg(-7.0, 7.0, 18.3, 19.8)
    led_obj = bm_to_object(bm_led, f"PROP_KPWM_LED{tag}")
    led_obj.data.materials.append(mats["kpwm_led"])
    created.append(led_obj)

    bm_ring = bmesh.new()
    cyl_o = make_cylinder(7.65, z_p05_top + 11.4, z_p05_top + 13.05, segments=36, center_xy=(ox, oy - 18.0))
    m_r = bpy.data.meshes.new("_tmp_ring91")
    cyl_o.to_mesh(m_r)
    cyl_o.free()
    bm_ring.from_mesh(m_r)
    bpy.data.meshes.remove(m_r)
    ring_obj = bm_to_object(bm_ring, f"PROP_KPWM_KnobCap{tag}")
    ring_obj.data.materials.append(mats["kpwm_knob_ring"])
    created.append(ring_obj)
    return created


def setup_studio_lighting_and_backdrop(
    floor_z: float,
    center_xy: Tuple[float, float] = (0.0, 0.0),
    scale: float = 1.0,
    warm_mood: bool = True,
):
    for o in list(bpy.data.objects):
        if o.type in ("LIGHT", "CAMERA") or o.name.startswith("STUDIO_"):
            bpy.data.objects.remove(o, do_unlink=True)

    world = bpy.context.scene.world or bpy.data.worlds.new("StudioWorld")
    bpy.context.scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        if warm_mood:
            bg.inputs["Color"].default_value = (0.945, 0.932, 0.910, 1.0)
            bg.inputs["Strength"].default_value = 0.62
        else:
            bg.inputs["Color"].default_value = (0.938, 0.928, 0.912, 1.0)
            bg.inputs["Strength"].default_value = 0.68

    cx, cy = center_xy
    floor_sz = 4800.0 * scale
    bm_fl = bmesh.new()
    v0 = bm_fl.verts.new((cx - floor_sz, cy - floor_sz, floor_z))
    v1 = bm_fl.verts.new((cx + floor_sz, cy - floor_sz, floor_z))
    v2 = bm_fl.verts.new((cx + floor_sz, cy + floor_sz, floor_z))
    v3 = bm_fl.verts.new((cx - floor_sz, cy + floor_sz, floor_z))
    bm_fl.faces.new([v0, v1, v2, v3])
    floor_obj = bm_to_object(bm_fl, "STUDIO_Floor")
    fl_col = (0.930, 0.916, 0.892, 1.0) if warm_mood else (0.922, 0.912, 0.894, 1.0)
    floor_obj.data.materials.append(
        make_studio_material("STUDIO_Floor_Mat", fl_col, metallic=0.0, roughness=0.70, coat=0.05)
    )

    def add_area_light(name: str, loc, target, energy: float, size: float, color=(1.0, 1.0, 1.0), size_y: Optional[float] = None):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        if size_y is not None:
            ldata.shape = "RECTANGLE"
            ldata.size = size
            ldata.size_y = size_y
        else:
            ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        bpy.context.scene.collection.objects.link(lobj)
        lobj.location = Vector(loc)
        lobj.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        return lobj

    c_z = floor_z + 235.0 * scale
    add_area_light("KeyLight", (cx + 900 * scale, cy - 720 * scale, floor_z + 790 * scale), (cx, cy, c_z), energy=182.0 * scale * scale, size=540 * scale, size_y=780 * scale, color=(1.0, 0.976, 0.942))
    add_area_light("FillLight", (cx + 540 * scale, cy + 940 * scale, floor_z + 520 * scale), (cx, cy, c_z), energy=74.0 * scale * scale, size=760 * scale, color=(0.93, 0.965, 1.0))
    add_area_light("RimLight", (cx - 900 * scale, cy + 360 * scale, floor_z + 780 * scale), (cx, cy, c_z), energy=152.0 * scale * scale, size=250 * scale, size_y=860 * scale, color=(1.0, 0.972, 0.915))
    add_area_light("RearFill", (cx - 760 * scale, cy - 660 * scale, floor_z + 450 * scale), (cx, cy, c_z), energy=80.0 * scale * scale, size=620 * scale, color=(0.96, 0.98, 1.0))
    add_area_light("TopSoft", (cx + 120 * scale, cy - 60 * scale, floor_z + 1120 * scale), (cx, cy, c_z + 160 * scale), energy=72.0 * scale * scale, size=680 * scale, color=(1.0, 0.99, 0.97))


def setup_auto_camera(
    target_objs: Sequence[bpy.types.Object],
    azim_deg: float,
    elev_deg: float,
    lens_mm: float = 72.0,
    fill_ratio: float = 0.80,
    explicit_bbox: Optional[Tuple[Vector, Vector]] = None,
) -> bpy.types.Object:
    bpy.context.view_layer.update()
    if explicit_bbox is not None:
        min_v, max_v = explicit_bbox
        pts = [
            Vector((x, y, z))
            for x in (min_v.x, max_v.x)
            for y in (min_v.y, max_v.y)
            for z in (min_v.z, max_v.z)
        ]
    else:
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
    cam_data.clip_end = 50000.0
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

    req_dist = 40.0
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


def get_v91_assembly_objects() -> List[bpy.types.Object]:
    return [
        o for o in bpy.data.objects
        if o.type == "MESH" and o.name not in V91_SKIP_HELPERS and (
            o.name.startswith("P0") or o.name.startswith("ASM_") or o.name.startswith("REF_")
        )
    ]


def hide_v91_helpers():
    for name in V91_SKIP_HELPERS:
        o = bpy.data.objects.get(name)
        if o:
            o.hide_render = True
            o.hide_viewport = True


def actual_min_z(objs: Sequence[bpy.types.Object]) -> float:
    bpy.context.view_layer.update()
    return min((o.matrix_world @ Vector(c)).z for o in objs if not o.hide_render for c in o.bound_box)


def _import_binary_stl(stl_path: str | Path, obj_name: str, mat) -> bpy.types.Object:
    bm_s = bmesh.new()
    with open(stl_path, "rb") as f:
        f.read(80)
        n_tri = struct.unpack("<I", f.read(4))[0]
        for _ in range(n_tri):
            data = struct.unpack("<12fH", f.read(50))
            v1 = bm_s.verts.new(data[3:6])
            v2 = bm_s.verts.new(data[6:9])
            v3 = bm_s.verts.new(data[9:12])
            try:
                bm_s.faces.new((v1, v2, v3))
            except ValueError:
                pass
    bmesh.ops.remove_doubles(bm_s, verts=bm_s.verts[:], dist=1e-4)
    bmesh.ops.recalc_face_normals(bm_s, faces=bm_s.faces[:])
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


def _make_annulus_bm(r_in: float, r_out: float, z0: float, z1: float, segs: int = 96) -> bmesh.types.BMesh:
    bm = bmesh.new()
    verts_b_in, verts_b_out, verts_t_in, verts_t_out = [], [], [], []
    for i in range(segs):
        a = 2.0 * math.pi * i / segs
        ca, sa = math.cos(a), math.sin(a)
        verts_b_in.append(bm.verts.new((r_in * ca, r_in * sa, z0)))
        verts_b_out.append(bm.verts.new((r_out * ca, r_out * sa, z0)))
        verts_t_in.append(bm.verts.new((r_in * ca, r_in * sa, z1)))
        verts_t_out.append(bm.verts.new((r_out * ca, r_out * sa, z1)))
    for i in range(segs):
        j = (i + 1) % segs
        bm.faces.new((verts_b_out[i], verts_b_out[j], verts_t_out[j], verts_t_out[i]))
        bm.faces.new((verts_b_in[j], verts_b_in[i], verts_t_in[i], verts_t_in[j]))
        bm.faces.new((verts_t_in[i], verts_t_out[i], verts_t_out[j], verts_t_in[j]))
        bm.faces.new((verts_b_out[i], verts_b_in[i], verts_b_in[j], verts_b_out[j]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


# =============================================================================
# 1. v6 → v7 → v8 → v9.1 四代 1:1 真实毫米尺度同框进化图
# =============================================================================
def render_quadrilogy_evolution_raw(
    v6_blend: str, v7_blend: str, v8_blend: str, v9_blend: str, out_raw: Path
):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    configure_render_engine(2400, 1080, samples=52, exposure=0.28)

    def _load_gen(blend_path: str, prefix: str, skip_set: set):
        with bpy.data.libraries.load(blend_path, link=False) as (data_from, data_to):
            data_to.objects = [
                n for n in data_from.objects
                if n not in skip_set and (n.startswith("P0") or n.startswith("ASM_") or n.startswith("REF_"))
            ]
        objs = []
        for o in data_to.objects:
            if o is None or o.type != "MESH":
                continue
            o.name = f"{prefix}_{o.name}"
            bpy.context.scene.collection.objects.link(o)
            o.hide_viewport = False
            o.hide_render = False
            objs.append(o)
        return objs

    v6_objs = _load_gen(v6_blend, "V6", {"P06_rod_sleeve_split_pair", "P00_fit_test_coupons"})
    v7_objs = _load_gen(v7_blend, "V7", {"P06_rod_sleeve_std_v7", "P06_rod_sleeve_wire_v7", "P00_fit_test_v7", "P05_pod_lid_knob_v7"})
    v8_objs = _load_gen(v8_blend, "V8", {"P06_rod_sleeve_std_v8", "P06_rod_sleeve_wire_v8", "P00_fit_test_v8", "P05_pod_lid_knob_v8"})
    v9_objs = _load_gen(v9_blend, "V91", V91_SKIP_HELPERS)

    bpy.context.view_layer.update()
    def _min_z(objs):
        return min((o.matrix_world @ Vector(c)).z for o in objs for c in o.bound_box)

    z6, z7, z8, z9 = _min_z(v6_objs), _min_z(v7_objs), _min_z(v8_objs), _min_z(v9_objs)
    has_v6_feet = any("feet" in o.name.lower() for o in v6_objs)
    v6_lift = 4.0 if not has_v6_feet else 0.0

    y_pos = (-510.0, -170.0, 170.0, 510.0)
    for o in v6_objs:
        o.location.y += y_pos[0]
        o.location.z += (-z6 + v6_lift)
    if not has_v6_feet:
        bm_f6 = bmesh.new()
        for ang in (0.0, 120.0, 240.0):
            rad = math.radians(ang)
            fx, fy = 92.0 * math.cos(rad), 92.0 * math.sin(rad)
            fc = make_cylinder(10.0, 0.0, 5.0, segments=28)
            bmesh.ops.translate(fc, vec=(fx, fy + y_pos[0], 0.0), verts=fc.verts[:])
            m = bpy.data.meshes.new("_tmp_f6_91")
            fc.to_mesh(m)
            fc.free()
            bm_f6.from_mesh(m)
            bpy.data.meshes.remove(m)
        v6_objs.append(bm_to_object(bm_f6, "V6_REF_silicone_feet_3x"))

    for o in v7_objs:
        o.location.y += y_pos[1]
        o.location.z += (-z7)
    for o in v8_objs:
        o.location.y += y_pos[2]
        o.location.z += (-z8)
    for o in v9_objs:
        o.location.y += y_pos[3]
        o.location.z += (-z9)

    assign_studio_materials_to_objs(v6_objs, gen="v6", cable_highlight=False)
    assign_studio_materials_to_objs(v7_objs, gen="v7", cable_highlight=False)
    assign_studio_materials_to_objs(v8_objs, gen="v8", cable_highlight=False)
    assign_studio_materials_to_objs(v9_objs, gen="v9", cable_highlight=False)

    bpy.context.view_layer.update()
    v8_top_z = max((o.matrix_world @ Vector(c)).z for o in v8_objs if "P05" in o.name for c in o.bound_box)
    v9_top_z = max((o.matrix_world @ Vector(c)).z for o in v9_objs if "P05" in o.name for c in o.bound_box)
    v8_cos = add_kpwm_display_cosmetic(v8_top_z, offset_xy=(0.0, y_pos[2]), tag="_v8")
    v9_cos = add_kpwm_display_cosmetic(v9_top_z, offset_xy=(0.0, y_pos[3]), tag="_v91")

    setup_studio_lighting_and_backdrop(floor_z=0.0, center_xy=(0.0, 0.0), scale=2.0, warm_mood=True)

    all_objs = v6_objs + v7_objs + v8_objs + v9_objs + v8_cos + v9_cos
    bpy.context.view_layer.update()
    pts = [o.matrix_world @ Vector(c) for o in all_objs for c in o.bound_box]
    bb = (
        Vector((min(p.x for p in pts), min(p.y for p in pts) - 24.0, 0.0)),
        Vector((max(p.x for p in pts), max(p.y for p in pts) + 24.0, max(p.z for p in pts) + 52.0)),
    )
    setup_auto_camera(all_objs, azim_deg=-6.5, elev_deg=6.0, lens_mm=135.0, fill_ratio=0.87, explicit_bbox=bb)
    bpy.context.scene.render.filepath = str(out_raw)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(out_raw)
    print(f"  [RAW 1] {out_raw}", flush=True)
    gc.collect()


# =============================================================================
# 2. v9.1 旗舰级 3/4 英雄照 + 顶面特写 (0 外露黑线 + 0° 刀口 11 叶顶栅) + 无蜘蛛脚 Ø222 底座特写
# =============================================================================
def render_v91_hero_studio_raws(v9_blend: str, d: dict, tmp_dir: Path) -> Tuple[Path, Path, Path]:
    p_main = tmp_dir / "v91_hero_main_34.png"
    p_top = tmp_dir / "v91_hero_top_radial.png"
    p_base = tmp_dir / "v91_hero_flush_base.png"

    bpy.ops.wm.open_mainfile(filepath=v9_blend)
    hide_v91_helpers()
    objs = get_v91_assembly_objects()
    assign_studio_materials_to_objs(objs, gen="v9", cable_highlight=False)
    cosmetics = add_kpwm_display_cosmetic(d["z_p05_top"], offset_xy=(0.0, 0.0), tag="_hero")
    all_vis = objs + cosmetics
    fz = actual_min_z(all_vis)

    setup_studio_lighting_and_backdrop(floor_z=fz, center_xy=(0.0, 0.0), scale=1.08, warm_mood=True)

    # 2a. 主产品定妆 3/4 英雄照（纯净 Ø222 无蜘蛛脚柱体 + 0 外露顶线）
    configure_render_engine(1440, 1340, samples=60, exposure=0.30)
    bpy.context.view_layer.update()
    pts = [o.matrix_world @ Vector(c) for o in all_vis for c in o.bound_box]
    bb_hero = (
        Vector((min(p.x for p in pts), min(p.y for p in pts), fz - 6.0)),
        Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts) + 28.0)),
    )
    setup_auto_camera(all_vis, azim_deg=-31.0, elev_deg=13.5, lens_mm=80.0, fill_ratio=0.80, explicit_bbox=bb_hero)
    bpy.context.scene.render.filepath = str(p_main)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(p_main)
    print(f"  [RAW 2a] {p_main}", flush=True)

    # 2b. 顶面高视点特写：完整展现 0 外露顶面电源线（180° 主梁顶部全封闭）+ 0° 径向 11 叶顶栅 + 10 条对称 ±34° 抗扭拉筋 + 齐平 Ø106 表盘
    configure_render_engine(1020, 640, samples=58, exposure=0.31)
    bb_top = (Vector((-122.0, -116.0, 92.0)), Vector((114.0, 116.0, 156.0)))
    setup_auto_camera(all_vis, azim_deg=-42.0, elev_deg=50.0, lens_mm=76.0, fill_ratio=0.86, explicit_bbox=bb_top)
    bpy.context.scene.render.filepath = str(p_top)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(p_top)
    print(f"  [RAW 2b] {p_top}", flush=True)

    # 2c. 正面低姿底座特写：聚焦无蜘蛛脚 Ø222 纯净投影底座（6 脚垫 100% 藏回投影内）+ 立柱根部，上方留白防遮挡标签
    configure_render_engine(1020, 640, samples=56, exposure=0.33)
    bb_base = (Vector((-126.0, -122.0, fz - 4.0)), Vector((122.0, 122.0, -188.0)))
    setup_auto_camera(all_vis, azim_deg=-22.0, elev_deg=18.0, lens_mm=76.0, fill_ratio=0.80, explicit_bbox=bb_base)
    bpy.context.scene.render.filepath = str(p_base)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(p_base)
    print(f"  [RAW 2c] {p_base}", flush=True)
    gc.collect()

    return p_main, p_top, p_base


# =============================================================================
# 3. v9.1 核心工程升级剖视四宫格
#    ① 180° 主梁空心内走线管 + 44° 刀口静子 + 顶栅 10 条 ±34° 抗扭筋
#    ② 旋卡 1.2 mm 闭孔 EVA 软垫槽 + 2.00 mm P05 槽后壁 + 防象脚倒角
#    ③ Ø222 齐平 6 脚底座 + 1.2 kg 配重盘 3 止挡定位位 + 滤芯微调垫圈
#    ④ 全直径 Ø222 旋卡测试环对 + 三厚度 XY-KPWM 试片 + P00 公差块
# =============================================================================
def render_v91_engineering_fixes_raws(v9_blend: str, stl_dir: Path, d: dict, tmp_dir: Path) -> List[Path]:
    panels: List[Path] = []

    # 3a. 面板①：沿 Y=0 精准剖切 180° 主梁，直击空心拱顶暗线管内穿 DC5525 线（顶面 2.40 mm 严密全封）+ 0° 44° 刀口静子 + 顶栅抗扭拉筋
    p1 = tmp_dir / "fix1_conduit_knife_stator.png"
    bpy.ops.wm.open_mainfile(filepath=v9_blend)
    hide_v91_helpers()
    keep1 = {"P04_monocoque_v9", "P05_pod_lid_kpwm_v9", "REF_dc5525_cable_v9", "REF_fan_FLH175P_v9", "REF_fasteners_M4x16_v9"}
    for o in list(bpy.data.objects):
        if o.type == "MESH" and o.name not in keep1:
            o.hide_render = True
            o.hide_viewport = True
    objs1 = [bpy.data.objects[k] for k in keep1 if k in bpy.data.objects]
    assign_studio_materials_to_objs(objs1, gen="v9", cable_highlight=True)
    mats1 = get_apex_materials()

    p04 = bpy.data.objects["P04_monocoque_v9"]
    p05 = bpy.data.objects["P05_pod_lid_kpwm_v9"]
    cab = bpy.data.objects["REF_dc5525_cable_v9"]
    m4_1 = bpy.data.objects["REF_fasteners_M4x16_v9"]

    # 剖切 Y < 0 一半，正好把 180° 主梁空心拱顶暗线管沿纵中轴剖开，同时截去管外下方多余电缆聚焦机头
    apply_boolean(p04, bm_to_object(make_box(-160.0, 160.0, -160.0, 0.0, 60.0, 165.0), "_c1_p04"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(p05, bm_to_object(make_box(-80.0, 80.0, -80.0, 0.0, 100.0, 165.0), "_c1_p05"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(cab, bm_to_object(make_box(-200.0, 100.0, -100.0, 100.0, -350.0, 74.0), "_c1_cab"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(m4_1, bm_to_object(make_box(-160.0, 160.0, -160.0, 0.0, -40.0, 165.0), "_c1_m4"), operation="DIFFERENCE", remove_tool=True)
    p05.data.materials.clear()
    p05.data.materials.append(mats1["brown_detail"])

    configure_render_engine(1200, 820, samples=54, exposure=0.32)
    setup_studio_lighting_and_backdrop(floor_z=4.0, scale=0.82, warm_mood=False)
    bb1 = (Vector((-130.0, -25.0, 42.0)), Vector((114.0, 114.0, 148.0)))
    # 从前右下方微仰/俯结合（-76°, 19°）正视 Y=0 纵剖面：左侧 180° 空心管内蓝灰电缆 + 顶面全封，右侧 0° 44° 刀口静子 + 顶栅抗扭拉筋一览无余！
    setup_auto_camera(objs1, azim_deg=-76.0, elev_deg=19.0, lens_mm=76.0, fill_ratio=0.87, explicit_bbox=bb1)
    bpy.context.scene.render.filepath = str(p1)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(p1)
    panels.append(p1)
    print(f"  [RAW 3a] {p1}", flush=True)
    gc.collect()

    # 3b. 面板②：沿 30° 剖切展示旋卡 1.2 mm 闭孔 EVA 软垫槽 + 6 爪压实 + P05 2.00 mm 加厚槽后壁 + P04 贴床缸口 0.5×44° 防象脚倒角
    p2 = tmp_dir / "fix2_gasket_p05wall.png"
    bpy.ops.wm.open_mainfile(filepath=v9_blend)
    hide_v91_helpers()
    keep2 = {"P02_drum_v9", "P04_monocoque_v9", "P05_pod_lid_kpwm_v9", "REF_fasteners_M4x16_v9"}
    for o in list(bpy.data.objects):
        if o.type == "MESH" and o.name not in keep2:
            o.hide_render = True
            o.hide_viewport = True
    p02_2 = bpy.data.objects["P02_drum_v9"]
    p04_2 = bpy.data.objects["P04_monocoque_v9"]
    p05_2 = bpy.data.objects["P05_pod_lid_kpwm_v9"]
    m4_2 = bpy.data.objects["REF_fasteners_M4x16_v9"]
    objs2 = [p02_2, p04_2, p05_2, m4_2]
    assign_studio_materials_to_objs(objs2, gen="v9")
    mats2 = get_apex_materials()
    p04_2.data.materials.clear()
    p04_2.data.materials.append(mats2["beige_light"])
    p05_2.data.materials.clear()
    p05_2.data.materials.append(mats2["brown_detail"])

    # 在 P02 z=75.5 软垫槽 (r=106.56..109.76, z=74.9..75.6) 放入可视化珊瑚色 1.2 mm 压实 EVA 软垫环示意件（纯渲染演示，不改 STL！）
    eva_ring = bm_to_object(_make_annulus_bm(106.66, 109.66, 74.92, 75.58, segs=96), "PROP_EVA_Gasket_Ring")
    eva_ring.data.materials.append(mats2["eva_gasket"])
    objs2.append(eva_ring)

    # 沿 +30° 平面剖切（直穿 30°/210° 旋卡爪、EVA 软垫槽与顶部 P04 r=53.0 / 2.00 mm P05 槽后壁）
    for tgt, tag in ((p02_2, "p02"), (p04_2, "p04"), (p05_2, "p05"), (m4_2, "m4"), (eva_ring, "eva")):
        bm_c = make_box(-160.0, 160.0, -160.0, 0.0, -40.0, 165.0)
        bmesh.ops.rotate(bm_c, verts=bm_c.verts[:], matrix=Matrix.Rotation(math.radians(30.0), 3, "Z"))
        apply_boolean(tgt, bm_to_object(bm_c, f"_c2_{tag}"), operation="DIFFERENCE", remove_tool=True)

    # 将 P04 上抬 +6.0 mm（清晰亮出下方 P02 z=75.5 珊瑚色 1.2 mm EVA 软垫槽与 6 爪旋卡压合位！）
    # 同步将 P05 再上抬 +18.0 mm 清晰亮出 P04 顶仓 r=53.0 与 2.00 mm ≥ 1.60 mm 卡口槽后壁！
    p04_2.location.z += 6.0
    p05_2.location.z += 22.0

    configure_render_engine(1200, 820, samples=54, exposure=0.32)
    setup_studio_lighting_and_backdrop(floor_z=-26.0, scale=0.86, warm_mood=False)
    bb2 = (Vector((-122.0, -80.0, 44.0)), Vector((118.0, 118.0, 166.0)))
    setup_auto_camera(objs2, azim_deg=-52.0, elev_deg=23.0, lens_mm=78.0, fill_ratio=0.86, explicit_bbox=bb2)
    bpy.context.scene.render.filepath = str(p2)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(p2)
    panels.append(p2)
    print(f"  [RAW 3b] {p2}", flush=True)
    gc.collect()

    # 3c. 面板③：Ø222 齐平 6 脚底座 + 中央 3 处 Ø134.2 配重定位止挡 + 1.2 kg 铸铁配重盘对位示意 + 滤芯微调垫圈套组
    p3 = tmp_dir / "fix3_flush_base_counterweight.png"
    bpy.ops.wm.open_mainfile(filepath=v9_blend)
    hide_v91_helpers()
    keep3 = {"P01_spider_hub_v9", "REF_silicone_feet_6x_v9"}
    for o in list(bpy.data.objects):
        if o.type == "MESH" and o.name not in keep3:
            o.hide_render = True
            o.hide_viewport = True
    p01_3 = bpy.data.objects["P01_spider_hub_v9"]
    feet_3 = bpy.data.objects["REF_silicone_feet_6x_v9"]
    objs3 = [p01_3, feet_3]
    assign_studio_materials_to_objs(objs3, gen="v9")
    mats3 = get_apex_materials()
    p01_3.data.materials.clear()
    p01_3.data.materials.append(mats3["brown_detail"])

    fz3 = actual_min_z(objs3)
    # 铸铁 1.2 kg 配重盘视觉参考（Ø132 × 16 mm 带 Ø26 中心哑铃孔，悬浮在 P01 正上方 +34 mm 对准 3 处 Ø134.2 止挡，绝不穿模！）
    cw_bm = _make_annulus_bm(13.0, 66.0, d["z_p01_bot"] + 34.0, d["z_p01_bot"] + 50.0, segs=72)
    cw_obj = bm_to_object(cw_bm, "PROP_CastIron_1p2kg_Disc")
    cw_obj.data.materials.append(mats3["cast_iron"])
    objs3.append(cw_obj)

    # 在前右空白地面平放 1 套 P06_filter_shims_v91（0.5/1.0 mm 垫圈 ×3）展示滤芯高度微调件
    shims_3 = _import_binary_stl(stl_dir / "P06_filter_shims_v91.stl", "PROP_Shims_Showcase", mats3["beige"])
    shims_3.location = (132.0, -76.0, fz3)
    objs3.append(shims_3)

    configure_render_engine(1200, 820, samples=54, exposure=0.35)
    setup_studio_lighting_and_backdrop(floor_z=fz3, scale=0.90, warm_mood=True)
    bb3 = (Vector((-126.0, -118.0, fz3 - 2.0)), Vector((160.0, 118.0, d["z_p01_bot"] + 56.0)))
    setup_auto_camera(objs3, azim_deg=-36.0, elev_deg=35.0, lens_mm=74.0, fill_ratio=0.86, explicit_bbox=bb3)
    bpy.context.scene.render.filepath = str(p3)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(p3)
    panels.append(p3)
    print(f"  [RAW 3c] {p3}", flush=True)
    gc.collect()

    # 3d. 面板④：开印前必打试件全家福（全直径 Ø222 P02/P04 旋卡验证环对 + 1.6/1.9/2.2 mm KPWM 三厚试片 + P00 公差块）
    p4 = tmp_dir / "fix4_test_kit_closeup.png"
    bpy.ops.wm.read_factory_settings(use_empty=True)
    configure_render_engine(1200, 820, samples=54, exposure=0.33)
    mats4 = get_apex_materials()
    setup_studio_lighting_and_backdrop(floor_z=0.0, scale=1.15, warm_mood=True)

    # 后排左：P02 全直径旋卡环（露出 3.2×0.6 mm 软垫槽与 6 爪螺旋槽）
    ring_p02 = _import_binary_stl(stl_dir / "P00_bayonet_ring_p02_v91.stl", "TK_Ring_P02", mats4["beige"])
    ring_p02.location = (-124.0, 56.0, 0.0)
    # 在 P02 测试环软垫槽里放一圈珊瑚色 EVA 演示软垫条，一目了然！
    eva_tk = bm_to_object(_make_annulus_bm(106.66, 109.66, 5.95, 6.75, segs=96), "TK_EVA_Demo")
    eva_tk.data.materials.append(mats4["eva_gasket"])
    eva_tk.location = (-124.0, 56.0, 0.0)

    # 后排右：P04 全直径旋卡环（正扣翻面略抬露出 6 爪或按打印姿展示 4 墙 5 壳实体环）
    ring_p04 = _import_binary_stl(stl_dir / "P00_bayonet_ring_p04_v91.stl", "TK_Ring_P04", mats4["beige_light"])
    ring_p04.location = (124.0, 56.0, 0.0)

    # 前排左中：三厚度 XY-KPWM 卡扣试片（1.6 / 1.9 / 2.2 mm，清晰三阶梯 + 工字孔）
    kpwm3 = _import_binary_stl(stl_dir / "P00_kpwm_3thick_test_v91.stl", "TK_KPWM_3Thick", mats4["brown_detail"])
    kpwm3.location = (-68.0, -116.0, 0.0)

    # 前排右中：P00 精简公差试块
    p00_fit = _import_binary_stl(stl_dir / "P00_fit_test_v9.stl", "TK_P00_Fit", mats4["brown_light"])
    p00_fit.location = (108.0, -116.0, 0.0)

    objs4 = [ring_p02, eva_tk, ring_p04, kpwm3, p00_fit]
    bb4 = (Vector((-242.0, -168.0, 0.0)), Vector((242.0, 174.0, 26.0)))
    setup_auto_camera(objs4, azim_deg=-90.0, elev_deg=44.0, lens_mm=68.0, fill_ratio=0.88, explicit_bbox=bb4)
    bpy.context.scene.render.filepath = str(p4)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(p4)
    panels.append(p4)
    print(f"  [RAW 3d] {p4}", flush=True)
    gc.collect()

    return panels


# =============================================================================
# 4. v9.1 4 核心盘 + 开印前必打试件 2 盘 (共 6 块 256×256 A1 PEI 热床 3×2 矩阵排盘预览)
# =============================================================================
def _add_a1_plate_mesh(cx: float, cy: float, label: str, mat_bed, mat_border, mat_safe):
    bed = bm_to_object(make_box(cx - 128.0, cx + 128.0, cy - 128.0, cy + 128.0, -3.5, -0.1), f"STUDIO_Plate_{label}")
    bed.data.materials.append(mat_bed)
    for half_s, t_w, z_h, mat, tag in (
        (128.0, 1.8, 0.16, mat_border, "Outer256"),
        (125.0, 0.9, 0.12, mat_safe, "Safe250"),
    ):
        bm = bmesh.new()
        for s_bm in (
            make_box(cx - half_s, cx + half_s, cy - half_s, cy - half_s + t_w, -0.05, z_h),
            make_box(cx - half_s, cx + half_s, cy + half_s - t_w, cy + half_s, -0.05, z_h),
            make_box(cx - half_s, cx - half_s + t_w, cy - half_s, cy + half_s, -0.05, z_h),
            make_box(cx + half_s - t_w, cx + half_s, cy - half_s, cy + half_s, -0.05, z_h),
        ):
            m = bpy.data.meshes.new("_tmp_st91")
            s_bm.to_mesh(m)
            s_bm.free()
            bm.from_mesh(m)
            bpy.data.meshes.remove(m)
        frm = bm_to_object(bm, f"STUDIO_Frame_{label}_{tag}")
        frm.data.materials.append(mat)


def _add_flat_p06_brim_visual(cx: float, cy: float, length_mm: float, width_mm: float, mat_brim, tag: str):
    """在 Plate 4 的 45° 对角卧打 P06 底部渲染 0.28 mm 厚 5 mm outer brim 可视化防翘裙边。"""
    bm_b = make_box(
        -0.5 * length_mm - 5.0, 0.5 * length_mm + 5.0,
        -0.5 * width_mm - 5.0, 0.5 * width_mm + 5.0,
        0.02, 0.28,
    )
    bmesh.ops.rotate(bm_b, verts=bm_b.verts[:], matrix=Matrix.Rotation(math.radians(45.0), 3, "Z"))
    bmesh.ops.translate(bm_b, vec=(cx, cy, 0.0), verts=bm_b.verts[:])
    obj_b = bm_to_object(bm_b, f"STUDIO_Brim5mm_{tag}")
    obj_b.data.materials.append(mat_brim)
    return obj_b


def render_v91_plates_and_test_kit_raw(stl_dir: Path, out_raw: Path):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    configure_render_engine(2280, 1280, samples=52, exposure=0.31)
    mats = get_apex_materials()
    mat_bed = make_studio_material("R91_A1_PEI_Bed", (0.115, 0.115, 0.125, 1.0), metallic=0.22, roughness=0.50)
    mat_border_core = make_studio_material("R91_A1_Gold", (0.86, 0.64, 0.18, 1.0), metallic=0.35, roughness=0.32)
    mat_border_test = make_studio_material("R91_A1_Teal", (0.18, 0.62, 0.56, 1.0), metallic=0.25, roughness=0.34)
    mat_safe = make_studio_material("R91_A1_Safe", (0.28, 0.72, 0.86, 1.0), roughness=0.38)
    mat_brown_bed = make_studio_material("R91_Brown_On_PEI", (0.20, 0.118, 0.072, 1.0), metallic=0.0, roughness=0.34, coat=0.20)

    setup_studio_lighting_and_backdrop(floor_z=-4.5, center_xy=(16.0, 0.0), scale=2.7, warm_mood=False)

    # 左 2×2 核心 4 盘（列 x = -336, -32），右侧略拉宽间距放 1×2 试件 2 盘（列 x = +312）
    xs_col = [-336.0, -32.0, 312.0]
    ys_row = [158.0, -158.0]

    # 6 块 256×256 PEI 热床
    _add_a1_plate_mesh(xs_col[0], ys_row[0], "Core_P1", mat_bed, mat_border_core, mat_safe)
    _add_a1_plate_mesh(xs_col[1], ys_row[0], "Core_P2", mat_bed, mat_border_core, mat_safe)
    _add_a1_plate_mesh(xs_col[0], ys_row[1], "Core_P3", mat_bed, mat_border_core, mat_safe)
    _add_a1_plate_mesh(xs_col[1], ys_row[1], "Core_P4", mat_bed, mat_border_core, mat_safe)
    _add_a1_plate_mesh(xs_col[2], ys_row[0], "Test_T1", mat_bed, mat_border_test, mat_safe)
    _add_a1_plate_mesh(xs_col[2], ys_row[1], "Test_T2", mat_bed, mat_border_test, mat_safe)

    # Core Plate 1 (左上): P01 + P05 同心嵌套 (dx=+8.6)
    o_p01 = _import_binary_stl(stl_dir / "P01_spider_hub_v9.stl", "Pl_P01", mat_brown_bed)
    o_p01.location = (xs_col[0], ys_row[0], 0.0)
    o_p05 = _import_binary_stl(stl_dir / "P05_pod_lid_kpwm_v9.stl", "Pl_P05", mat_brown_bed)
    o_p05.location = (xs_col[0] + 8.6, ys_row[0], 0.0)

    # Core Plate 2 (中上): P02 (深米, 3 墙)
    o_p02 = _import_binary_stl(stl_dir / "P02_drum_v9.stl", "Pl_P02", mats["beige"])
    o_p02.location = (xs_col[1], ys_row[0], 0.0)

    # Core Plate 3 (左下): P04 (深米, 4 墙 5 壳)
    o_p04 = _import_binary_stl(stl_dir / "P04_monocoque_v9.stl", "Pl_P04", mats["beige"])
    o_p04.location = (xs_col[0], ys_row[1], 0.0)

    # Core Plate 4 (中下): 3× 卧打 P06 (带 5 mm outer brim 可视化裙边) + P06_filter_shims_v91
    c4x, c4y = xs_col[1], ys_row[1]
    stl_cache: Dict[str, bpy.types.Object] = {}
    for obj_n, stl_fn, px, py in get_plate4_placements():
        dx, dy = px - 128.0, py - 128.0
        if stl_fn not in stl_cache:
            mat_use = mats["beige_light"] if obj_n == "P06_filter_shims_v91" else mat_brown_bed
            o_p4 = _import_binary_stl(stl_dir / stl_fn, f"Pl4_{obj_n}", mat_use)
            o_p4.location = (c4x + dx, c4y + dy, 0.0)
            stl_cache[stl_fn] = o_p4
        else:
            src = stl_cache[stl_fn]
            dup = src.copy()
            dup.data = src.data
            dup.name = f"Pl4_{obj_n}"
            bpy.context.scene.collection.objects.link(dup)
            dup.location = (c4x + dx, c4y + dy, 0.0)
        if obj_n.startswith("P06_flat_"):
            w_p06 = 11.0 if "wire" in obj_n else 10.6
            _add_flat_p06_brim_visual(c4x + dx, c4y + dy, 265.42, w_p06, mats["brim_amber"], obj_n)

    # Test Kit Plate 1 & 2 (右列上/下): 1:1 复刻 get_test_kit_placements()
    tk_centers = {1: (xs_col[2], ys_row[0]), 2: (xs_col[2], ys_row[1])}
    for pid, _, entries in get_test_kit_placements():
        tx, ty = tk_centers[pid]
        for oname, sfn, px, py in entries:
            dx, dy = px - 128.0, py - 128.0
            mat_t = mats["beige"] if "ring" in oname else mats["beige_light"]
            o_tk = _import_binary_stl(stl_dir / sfn, f"Tk_{oname}", mat_t)
            o_tk.location = (tx + dx, ty + dy, 0.0)

    targets = [o for o in bpy.data.objects if o.type == "MESH" and not o.name.startswith("STUDIO_Floor")]
    # fill_ratio=0.80 在上下四周留出充足浅灰背景，保证 6 枚盘标与分区徽标 0 遮挡 PEI 热床边框！
    setup_auto_camera(targets, azim_deg=-90.0, elev_deg=70.0, lens_mm=68.0, fill_ratio=0.80)
    bpy.context.scene.render.filepath = str(out_raw)
    bpy.ops.render.render(write_still=True)
    strip_png_text_metadata(out_raw)
    print(f"  [RAW 4] {out_raw}", flush=True)
    gc.collect()


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser(description="Render v9.1 Flawless studio raw passes via Blender Cycles (Single-Process Serial)")
    ap.add_argument("--params", default=str(V9_ROOT / "config" / "params_v9.json"))
    ap.add_argument("--v6-blend", default=str(REPO_ROOT / "cad" / "purifier_assembly.blend"))
    ap.add_argument("--v7-blend", default=str(REPO_ROOT / "v7" / "cad" / "purifier_v7_assembly.blend"))
    ap.add_argument("--v8-blend", default=str(REPO_ROOT / "v8" / "cad" / "purifier_v8_assembly.blend"))
    ap.add_argument("--v9-blend", default=str(V9_CAD_DIR / "purifier_v9_assembly.blend"))
    ap.add_argument("--stl-dir", default=str(V9_ROOT / "stl" / "h293"))
    ap.add_argument("--raw-dir", default=str(V9_ROOT / "renders" / "_raw_tmp"))
    ap.add_argument("--patch-3", action="store_true", help="仅快速重渲微调的 3 个分镜（底座特写/剖视2/6盘排盘）")
    args = ap.parse_args(argv)

    params, _ = load_params_v9(args.params)
    d = compute_assembly_datums_v9(params)
    raw_dir = Path(args.raw_dir)
    raw_dir.mkdir(parents=True, exist_ok=True)

    if args.patch_3:
        print("=== Re-rendering 3 refined passes only ===", flush=True)
        # 1) Base close-up
        p_base = raw_dir / "v91_hero_flush_base.png"
        bpy.ops.wm.open_mainfile(filepath=args.v9_blend)
        hide_v91_helpers()
        objs = get_v91_assembly_objects()
        assign_studio_materials_to_objs(objs, gen="v9", cable_highlight=False)
        fz = actual_min_z(objs)
        setup_studio_lighting_and_backdrop(floor_z=fz, center_xy=(0.0, 0.0), scale=1.08, warm_mood=True)
        configure_render_engine(1020, 640, samples=56, exposure=0.33)
        bb_base = (Vector((-126.0, -122.0, fz - 4.0)), Vector((122.0, 122.0, -188.0)))
        setup_auto_camera(objs, azim_deg=-22.0, elev_deg=18.0, lens_mm=76.0, fill_ratio=0.80, explicit_bbox=bb_base)
        bpy.context.scene.render.filepath = str(p_base)
        bpy.ops.render.render(write_still=True)
        strip_png_text_metadata(p_base)
        gc.collect()
        # 2) Cut 2 gasket + P05 wall
        p2 = raw_dir / "fix2_gasket_p05wall.png"
        bpy.ops.wm.open_mainfile(filepath=args.v9_blend)
        hide_v91_helpers()
        keep2 = {"P02_drum_v9", "P04_monocoque_v9", "P05_pod_lid_kpwm_v9", "REF_fasteners_M4x16_v9"}
        for o in list(bpy.data.objects):
            if o.type == "MESH" and o.name not in keep2:
                o.hide_render = True
                o.hide_viewport = True
        p02_2 = bpy.data.objects["P02_drum_v9"]
        p04_2 = bpy.data.objects["P04_monocoque_v9"]
        p05_2 = bpy.data.objects["P05_pod_lid_kpwm_v9"]
        m4_2 = bpy.data.objects["REF_fasteners_M4x16_v9"]
        objs2 = [p02_2, p04_2, p05_2, m4_2]
        assign_studio_materials_to_objs(objs2, gen="v9")
        mats2 = get_apex_materials()
        p04_2.data.materials.clear(); p04_2.data.materials.append(mats2["beige_light"])
        p05_2.data.materials.clear(); p05_2.data.materials.append(mats2["brown_detail"])
        eva_ring = bm_to_object(_make_annulus_bm(106.66, 109.66, 74.92, 75.58, segs=96), "PROP_EVA_Gasket_Ring")
        eva_ring.data.materials.append(mats2["eva_gasket"])
        objs2.append(eva_ring)
        for tgt, tag in ((p02_2, "p02"), (p04_2, "p04"), (p05_2, "p05"), (m4_2, "m4"), (eva_ring, "eva")):
            bm_c = make_box(-160.0, 160.0, -160.0, 0.0, -40.0, 165.0)
            bmesh.ops.rotate(bm_c, verts=bm_c.verts[:], matrix=Matrix.Rotation(math.radians(30.0), 3, "Z"))
            apply_boolean(tgt, bm_to_object(bm_c, f"_c2_{tag}"), operation="DIFFERENCE", remove_tool=True)
        p04_2.location.z += 6.0
        p05_2.location.z += 22.0
        configure_render_engine(1200, 820, samples=54, exposure=0.32)
        setup_studio_lighting_and_backdrop(floor_z=-26.0, scale=0.86, warm_mood=False)
        bb2 = (Vector((-122.0, -80.0, 44.0)), Vector((118.0, 118.0, 166.0)))
        setup_auto_camera(objs2, azim_deg=-52.0, elev_deg=23.0, lens_mm=78.0, fill_ratio=0.86, explicit_bbox=bb2)
        bpy.context.scene.render.filepath = str(p2)
        bpy.ops.render.render(write_still=True)
        strip_png_text_metadata(p2)
        gc.collect()
        # 3) Plates 6-bed
        render_v91_plates_and_test_kit_raw(Path(args.stl_dir), raw_dir / "v91_plates_6bed_raw.png")
        print("=== 3 refined passes done ===", flush=True)
        return

    print("=== v9.1 Flawless Industrial Studio Render Pipeline (Single-Process Serial) ===", flush=True)
    render_quadrilogy_evolution_raw(args.v6_blend, args.v7_blend, args.v8_blend, args.v9_blend, raw_dir / "evolution_4gen_raw.png")
    render_v91_hero_studio_raws(args.v9_blend, d, raw_dir)
    render_v91_engineering_fixes_raws(args.v9_blend, Path(args.stl_dir), d, raw_dir)
    render_v91_plates_and_test_kit_raw(Path(args.stl_dir), raw_dir / "v91_plates_6bed_raw.png")
    print("=== All v9.1 Flawless raw Cycles passes rendered successfully ===", flush=True)


if __name__ == "__main__":
    main()
