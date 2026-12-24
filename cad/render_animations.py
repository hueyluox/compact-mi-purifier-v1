"""
工业设计级 3D 动效渲染与德味 DIN 标注合成管线（OPEN-COMPACT-500 v6.0.0 极简模块化分发版）。

输出两张 GitHub 秒开的高清工程动图（900×675 @ 14 fps，每张 <= 4.5 MB）：
  1. renders/anim_exploded_assembly.gif — 6 大核心件（8 次免支撑打印、0 热熔螺母、单一 M4×16 螺丝）平滑爆炸循环
  2. renders/anim_filter_swap.gif       — 方案 A 侧窗 Ø24 滚花手拧螺母 + P06 硬限位柱套免工具换芯循环（露出 P02 一体 PETG 护栅）

运行示例：
  /opt/homebrew/bin/blender --background cad/purifier_assembly.blend \
      --python cad/render_animations.py
"""

from __future__ import annotations

import argparse
import gc
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
RENDERS_DIR = PROJECT_ROOT / "renders"
TMP_ROOT = Path("/tmp/purifier_anim_frames_v6")

RES_W = 900
RES_H = 675
FPS = 14
MAX_GIF_BYTES = int(4.5 * 1024 * 1024)

BG_HEX = (242, 241, 238)
INK_DARK = (26, 28, 32)
INK_MID = (94, 98, 106)
INK_FAINT = (162, 160, 154)
RULE_GRAY = (212, 210, 203)
LEADER_GRAY = (54, 57, 64)
BRAUN_RED = (200, 52, 42)
BRAUN_AMBER = (196, 104, 24)
BRAUN_GREEN = (36, 114, 74)
PURPLE_ACCENT = (112, 62, 168)

FONT_DIN_CANDIDATES = [
    "/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf",
    "/System/Library/Fonts/Supplemental/DIN Condensed Bold.ttf",
    "/System/Library/Fonts/Helvetica.ttc",
]
FONT_MONO_CANDIDATES = [
    "/System/Library/Fonts/Menlo.ttc",
    "/System/Library/Fonts/SFNSMono.ttf",
]
FONT_CJK_CANDIDATES = [
    "/System/Library/AssetsV2/com_apple_MobileAsset_Font8/86ba2c91f017a3749571a82f2c6d890ac7ffb2fb.asset/AssetData/PingFang.ttc",
    "/System/Library/Fonts/PingFang.ttc",
    "/System/Library/Fonts/Hiragino Sans GB.ttc",
    "/System/Library/Fonts/STHeiti Medium.ttc",
]


def clamp(v: float, lo: float = 0.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, v))


def smootherstep(t: float) -> float:
    t = clamp(t, 0.0, 1.0)
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def run_blender_pipeline(
    preview_only: bool = False,
    only_anim: Optional[str] = None,
    keep_tmp: bool = False,
):
    import bpy
    import bmesh
    from mathutils import Vector
    from bpy_extras.object_utils import world_to_camera_view

    if str(SCRIPT_DIR) not in sys.path:
        sys.path.insert(0, str(SCRIPT_DIR))
    from cad_utils import bm_to_object, compute_assembly_datums, load_params, make_cylinder

    params, _ = load_params(str(PROJECT_ROOT / "config" / "params.json"))
    d = compute_assembly_datums(params)

    def build_braun_material(
        name: str,
        rgba: Tuple[float, float, float, float],
        metallic: float = 0.0,
        roughness: float = 0.42,
        coat: float = 0.08,
        ao_strength: float = 0.55,
        ao_dist: float = 28.0,
        pleat_bump: bool = False,
    ):
        mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        if "Coat Weight" in bsdf.inputs:
            bsdf.inputs["Coat Weight"].default_value = coat

        if ao_strength > 0.001:
            ao = nt.nodes.new("ShaderNodeAmbientOcclusion")
            ao.samples = 16
            ao.inputs["Distance"].default_value = ao_dist
            ao.inputs["Color"].default_value = rgba
            gamma = nt.nodes.new("ShaderNodeGamma")
            gamma.inputs["Gamma"].default_value = 1.35
            nt.links.new(ao.outputs["AO"], gamma.inputs["Color"])
            mix = nt.nodes.new("ShaderNodeMix")
            mix.data_type = "RGBA"
            mix.blend_type = "MULTIPLY"
            mix.inputs["Factor"].default_value = ao_strength
            mix.inputs["A"].default_value = rgba
            nt.links.new(gamma.outputs["Color"], mix.inputs["B"])
            nt.links.new(mix.outputs["Result"], bsdf.inputs["Base Color"])
        else:
            bsdf.inputs["Base Color"].default_value = rgba

        if pleat_bump:
            tc = nt.nodes.new("ShaderNodeTexCoord")
            sep = nt.nodes.new("ShaderNodeSeparateXYZ")
            nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])
            atan2 = nt.nodes.new("ShaderNodeMath")
            atan2.operation = "ARCTAN2"
            nt.links.new(sep.outputs["Y"], atan2.inputs[0])
            nt.links.new(sep.outputs["X"], atan2.inputs[1])
            mul = nt.nodes.new("ShaderNodeMath")
            mul.operation = "MULTIPLY"
            mul.inputs[1].default_value = 96.0
            nt.links.new(atan2.outputs["Value"], mul.inputs[0])
            sin_n = nt.nodes.new("ShaderNodeMath")
            sin_n.operation = "SINE"
            nt.links.new(mul.outputs["Value"], sin_n.inputs[0])
            bump = nt.nodes.new("ShaderNodeBump")
            bump.inputs["Strength"].default_value = 0.28
            bump.inputs["Distance"].default_value = 0.8
            nt.links.new(sin_n.outputs["Value"], bump.inputs["Height"])
            nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
        return mat

    mats = {
        "charcoal": build_braun_material("ANIM_Charcoal", (0.145, 0.155, 0.172, 1.0), metallic=0.04, roughness=0.36, coat=0.16, ao_strength=0.56),
        "slate": build_braun_material("ANIM_Slate", (0.275, 0.300, 0.340, 1.0), metallic=0.05, roughness=0.34, coat=0.16, ao_strength=0.58),
        "amber_sleeve": build_braun_material("ANIM_AmberSleeve", (0.84, 0.45, 0.10, 1.0), metallic=0.02, roughness=0.34, coat=0.16, ao_strength=0.55),
        "lid_ivory": build_braun_material("ANIM_LidIvory", (0.87, 0.85, 0.80, 1.0), metallic=0.02, roughness=0.28, coat=0.20, ao_strength=0.42),
        "knob_bronze": build_braun_material("ANIM_KnobBronze", (0.64, 0.40, 0.18, 1.0), metallic=0.80, roughness=0.22, coat=0.15, ao_strength=0.42),
        "filter_new": build_braun_material("ANIM_FilterNew", (0.37, 0.16, 0.58, 1.0), metallic=0.0, roughness=0.62, coat=0.0, ao_strength=0.48, pleat_bump=True),
        "filter_used": build_braun_material("ANIM_FilterUsed", (0.26, 0.20, 0.32, 1.0), metallic=0.0, roughness=0.76, coat=0.0, ao_strength=0.52, pleat_bump=True),
        "fan_metal": build_braun_material("ANIM_FanMetal", (0.68, 0.72, 0.78, 1.0), metallic=0.88, roughness=0.22, coat=0.10, ao_strength=0.55),
        "rod_ss304": build_braun_material("ANIM_RodSS304", (0.87, 0.89, 0.92, 1.0), metallic=0.95, roughness=0.15, coat=0.10, ao_strength=0.38),
        "knurl_red": build_braun_material("ANIM_KnurlNutAccent", (0.78, 0.22, 0.16, 1.0), metallic=0.78, roughness=0.24, coat=0.12, ao_strength=0.40),
        "cny_pcb": build_braun_material("ANIM_CNY_PCB", (0.10, 0.42, 0.22, 1.0), metallic=0.18, roughness=0.36, coat=0.12, ao_strength=0.45),
    }

    def assign_mat(obj, mat):
        obj.data.materials.clear()
        obj.data.materials.append(mat)

    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        n = obj.name
        if n.startswith("P01") or n.startswith("P04"):
            assign_mat(obj, mats["charcoal"])
        elif n.startswith("P02"):
            assign_mat(obj, mats["slate"])
        elif n.startswith("P05"):
            assign_mat(obj, mats["lid_ivory"])
        elif n.startswith("P06"):
            assign_mat(obj, mats["amber_sleeve"])
        elif n.startswith("P07"):
            assign_mat(obj, mats["knob_bronze"])
        elif n == "REF_filter":
            assign_mat(obj, mats["filter_new"])
        elif n.startswith("REF_fan"):
            assign_mat(obj, mats["fan_metal"])
        elif n == "REF_rods_M6":
            assign_mat(obj, mats["rod_ss304"])
        elif n == "REF_cny_fa5_pro":
            assign_mat(obj, mats["cny_pcb"])

    for name in ("P06_rod_sleeve_split_pair", "P00_fit_test_coupons", "REF_fasteners_M4x16", "REF_dc5525_cable"):
        o = bpy.data.objects.get(name)
        if o:
            o.hide_render = True
            o.hide_viewport = True

    # Build 3 separate animated DIN 467 Ø24×6 mm thin knurled thumb nuts on 1.6 mm DIN 125 washers
    # and clean bare rods without the baked-in top knurled nuts (so the nuts can visibly unscrew & slide out!)
    pc = params["posts_and_clamping"]
    r_post = float(pc["r"])
    z_lp = d["z_load_plate_top"]
    knurl_nuts = []
    for idx, ang_deg in enumerate(d["post_angles_deg"], start=1):
        ang = math.radians(ang_deg)
        cx, cy = r_post * math.cos(ang), r_post * math.sin(ang)
        bm_kn = make_cylinder(12.0, z_lp + 1.6, z_lp + 7.6, segments=36, center_xy=(cx, cy))
        kn = bm_to_object(bm_kn, f"ANIM_KnurledNut_{idx}")
        assign_mat(kn, mats["knurl_red"])
        knurl_nuts.append((kn, ang))

    # Build clean bare 3xM6 rods (without merged knurled nut caps) for anim2
    bm_bare = bmesh.new()
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_post * math.cos(ang), r_post * math.sin(ang)
        rc = make_cylinder(3.0, d["z_rod_bot"], d["z_rod_top"], segments=24, center_xy=(cx, cy))
        tm = bpy.data.meshes.new("_tmp_rb")
        rc.to_mesh(tm)
        rc.free()
        bm_bare.from_mesh(tm)
        bpy.data.meshes.remove(tm)
    bare_rods = bm_to_object(bm_bare, "ANIM_BareRods_M6")
    assign_mat(bare_rods, mats["rod_ss304"])
    bpy.data.objects["REF_rods_M6"].hide_render = True
    bpy.data.objects["REF_rods_M6"].hide_viewport = True

    # Duplicate filter for swap animation
    ref_filter = bpy.data.objects["REF_filter"]
    new_filter_obj = ref_filter.copy()
    new_filter_obj.data = ref_filter.data.copy()
    new_filter_obj.name = "ANIM_REF_filter_new"
    bpy.context.scene.collection.objects.link(new_filter_obj)
    assign_mat(new_filter_obj, mats["filter_new"])
    new_filter_obj.hide_render = True
    new_filter_obj.hide_viewport = True

    # Studio lighting & EEVEE setup
    for o in list(bpy.data.objects):
        if o.type in ("LIGHT", "CAMERA") or o.name.startswith("STUDIO_"):
            bpy.data.objects.remove(o, do_unlink=True)

    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = RES_W
    scene.render.resolution_y = RES_H
    scene.render.resolution_percentage = 100
    scene.render.film_transparent = True
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.compression = 15

    scene.eevee.taa_render_samples = 36
    if hasattr(scene.eevee, "use_raytracing"):
        scene.eevee.use_raytracing = True
    if hasattr(scene.eevee, "use_shadows"):
        scene.eevee.use_shadows = True

    for vt in ("AgX", "Filmic"):
        try:
            scene.view_settings.view_transform = vt
            break
        except Exception:
            continue
    for lk in ("AgX - Medium High Contrast", "Medium High Contrast", "None"):
        try:
            scene.view_settings.look = lk
            break
        except Exception:
            continue
    scene.view_settings.exposure = 0.24

    world = scene.world or bpy.data.worlds.new("AnimStudioWorld")
    scene.world = world
    world.use_nodes = True
    wnt = world.node_tree
    wnt.nodes.clear()
    w_out = wnt.nodes.new("ShaderNodeOutputWorld")
    w_bg = wnt.nodes.new("ShaderNodeBackground")
    w_tc = wnt.nodes.new("ShaderNodeTexCoord")
    w_sep = wnt.nodes.new("ShaderNodeSeparateXYZ")
    wnt.links.new(w_tc.outputs["Generated"], w_sep.inputs["Vector"])
    w_ramp = wnt.nodes.new("ShaderNodeValToRGB")
    cr = w_ramp.color_ramp
    cr.elements[0].position = 0.15
    cr.elements[0].color = (0.36, 0.37, 0.40, 1.0)
    cr.elements[1].position = 0.85
    cr.elements[1].color = (0.98, 0.97, 0.94, 1.0)
    e_mid = cr.elements.new(0.50)
    e_mid.color = (0.74, 0.76, 0.79, 1.0)
    wnt.links.new(w_sep.outputs["Z"], w_ramp.inputs["Fac"])
    wnt.links.new(w_ramp.outputs["Color"], w_bg.inputs["Color"])
    w_bg.inputs["Strength"].default_value = 0.48
    wnt.links.new(w_bg.outputs["Background"], w_out.inputs["Surface"])

    def create_shadow_disc(z_floor: float, radius: float = 225.0):
        bm = bmesh.new()
        v_c = bm.verts.new((0.0, 0.0, z_floor))
        segs = 72
        ring = [bm.verts.new((radius * math.cos(2 * math.pi * i / segs), radius * math.sin(2 * math.pi * i / segs), z_floor)) for i in range(segs)]
        for i in range(segs):
            bm.faces.new([v_c, ring[i], ring[(i + 1) % segs]])
        disc = bm_to_object(bm, "STUDIO_ShadowDisc")
        mat = bpy.data.materials.new("STUDIO_ShadowMat")
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        tc = nt.nodes.new("ShaderNodeTexCoord")
        vl = nt.nodes.new("ShaderNodeVectorMath")
        vl.operation = "LENGTH"
        nt.links.new(tc.outputs["Object"], vl.inputs[0])
        mc = nt.nodes.new("ShaderNodeMapRange")
        mc.clamp = True
        mc.interpolation_type = "SMOOTHERSTEP"
        mc.inputs["From Min"].default_value = 96.0
        mc.inputs["From Max"].default_value = 155.0
        mc.inputs["To Min"].default_value = 0.34
        mc.inputs["To Max"].default_value = 0.0
        nt.links.new(vl.outputs["Value"], mc.inputs["Value"])
        tr = nt.nodes.new("ShaderNodeBsdfTransparent")
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = (0.04, 0.042, 0.048, 1.0)
        em.inputs["Strength"].default_value = 0.05
        mx = nt.nodes.new("ShaderNodeMixShader")
        nt.links.new(mc.outputs["Result"], mx.inputs["Fac"])
        nt.links.new(tr.outputs["BSDF"], mx.inputs[1])
        nt.links.new(em.outputs["Emission"], mx.inputs[2])
        nt.links.new(mx.outputs["Shader"], out.inputs["Surface"])
        disc.data.materials.append(mat)
        return disc

    shadow_disc = create_shadow_disc(z_floor=d["z_p01_bot"] - 0.5)

    def add_area_light(name, loc, target, energy, size, color=(1.0, 1.0, 1.0), cast_shadow=True):
        ld = bpy.data.lights.new(name=name, type="AREA")
        ld.energy = energy
        ld.size = size
        ld.color = color
        if hasattr(ld, "use_shadow"):
            ld.use_shadow = cast_shadow
        lo = bpy.data.objects.new(name, ld)
        scene.collection.objects.link(lo)
        lo.location = Vector(loc)
        lo.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        return lo

    lights = {
        "key": add_area_light("STUDIO_Key", (180.0, -960.0, 680.0), (0, 0, 40), 420.0, 520.0, (1.0, 0.985, 0.96), True),
        "fill": add_area_light("STUDIO_Fill", (-960.0, -280.0, 440.0), (0, 0, 20), 160.0, 720.0, (0.94, 0.97, 1.0), False),
        "rim": add_area_light("STUDIO_Rim", (620.0, 820.0, 680.0), (0, 0, 80), 295.0, 520.0, (1.0, 0.98, 0.95), False),
        "under": add_area_light("STUDIO_UnderBounce", (-340.0, -340.0, -200.0), (0, 0, 280), 75.0, 440.0, (1.0, 0.99, 0.97), False),
    }

    cam_data = bpy.data.cameras.new("AnimCam")
    cam_data.lens = 58.0
    cam_data.sensor_width = 36.0
    cam_data.clip_start = 1.0
    cam_data.clip_end = 25000.0
    cam_obj = bpy.data.objects.new("AnimCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    def set_camera_orbit(center: Vector, azim_deg: float, elev_deg: float, dist: float, lens_mm: float = 58.0, shift_y: float = 0.022):
        cam_data.lens = lens_mm
        cam_data.shift_x = 0.0
        cam_data.shift_y = shift_y
        az, el = math.radians(azim_deg), math.radians(elev_deg)
        vdir = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))).normalized()
        cam_obj.location = center + vdir * dist
        cam_obj.rotation_euler = (-vdir).to_track_quat("-Z", "Y").to_euler()

    def project_3d_to_px(pt: Vector) -> Tuple[float, float]:
        ndc = world_to_camera_view(scene, cam_obj, pt)
        return (float(ndc.x * RES_W), float((1.0 - ndc.y) * RES_H))

    def compute_required_distance(target_objs, center: Vector, azim_deg: float, elev_deg: float, lens_mm: float = 58.0, fill_x: float = 0.72, fill_y: float = 0.75) -> float:
        bpy.context.view_layer.update()
        az, el = math.radians(azim_deg), math.radians(elev_deg)
        vdir = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))).normalized()
        rq = (-vdir).to_track_quat("-Z", "Y")
        cr, cu = rq @ Vector((1, 0, 0)), rq @ Vector((0, 1, 0))
        hf_x = math.atan((cam_data.sensor_width * 0.5) / lens_mm)
        hf_y = math.atan(math.tan(hf_x) / (RES_W / RES_H))
        req = 200.0
        for o in target_objs:
            if o.type != "MESH" or o.hide_render:
                continue
            mw = o.matrix_world
            for corner in o.bound_box:
                rel = (mw @ Vector(corner)) - center
                req = max(
                    req,
                    abs(rel.dot(cr)) / (math.tan(hf_x) * fill_x) + rel.dot(vdir),
                    abs(rel.dot(cu)) / (math.tan(hf_y) * fill_y) + rel.dot(vdir),
                )
        return req

    ALL_NAMES = [
        "P01_base", "ANIM_BareRods_M6", "REF_filter", "ANIM_REF_filter_new",
        "P06_rod_sleeve", "P06_rod_sleeve_2", "P06_rod_sleeve_3",
        "ANIM_KnurledNut_1", "ANIM_KnurledNut_2", "ANIM_KnurledNut_3",
        "P02_body_guard_vanes", "REF_fan_FLH175P", "P04_hub_grille",
        "REF_cny_fa5_pro", "P05_pod_lid", "P07_limit_knob",
    ]
    objs = {n: bpy.data.objects[n] for n in ALL_NAMES if n in bpy.data.objects}

    def reset_all():
        for o in objs.values():
            o.location = (0, 0, 0)
            o.rotation_euler = (0, 0, 0)
            o.hide_render = False
            o.hide_viewport = False
        objs["ANIM_REF_filter_new"].hide_render = True
        objs["ANIM_REF_filter_new"].hide_viewport = True
        assign_mat(objs["REF_filter"], mats["filter_new"])
        shadow_disc.location = (0, 0, 0)

    # =========================================================================
    # Animation 1: v6.0.0 6-Part Modular Exploded Assembly (60 frames @ 14 fps)
    # =========================================================================
    def render_anim1_exploded():
        out_dir = TMP_ROOT / "anim1_raw"
        out_dir.mkdir(parents=True, exist_ok=True)
        reset_all()

        explode_dz = {
            "P01_base": 0.0,
            "ANIM_BareRods_M6": 18.0,
            "REF_filter": 42.0,
            "P06_rod_sleeve": 110.0,
            "P06_rod_sleeve_2": 110.0,
            "P06_rod_sleeve_3": 110.0,
            "ANIM_KnurledNut_1": 182.0,
            "ANIM_KnurledNut_2": 182.0,
            "ANIM_KnurledNut_3": 182.0,
            "P02_body_guard_vanes": 205.0,
            "REF_fan_FLH175P": 300.0,
            "P04_hub_grille": 415.0,
            "REF_cny_fa5_pro": 495.0,
            "P05_pod_lid": 540.0,
            "P07_limit_knob": 605.0,
        }
        active_objs = [o for n, o in objs.items() if n != "ANIM_REF_filter_new"]

        def apply_exp(e: float):
            for name, dz in explode_dz.items():
                if name in objs:
                    objs[name].location = (0.0, 0.0, dz * e)
            # Knurled nuts slide radially outward 26 mm when exploded so they shine clearly!
            for kn, ang in knurl_nuts:
                kn.location.x = math.cos(ang) * 26.0 * e
                kn.location.y = math.sin(ang) * 26.0 * e

        apply_exp(0.0)
        c_asm = Vector((0, 0, 0.5 * (d["z_p01_bot"] + d["z_knob_top"])))
        d_asm = compute_required_distance(active_objs, c_asm, -136.0, 19.0, 58.0, 0.72, 0.75)

        apply_exp(1.0)
        c_exp = Vector((0, 0, 0.5 * (d["z_p01_bot"] + d["z_knob_top"] + 605.0)))
        d_exp = compute_required_distance(active_objs, c_exp, -135.0, 13.5, 58.0, 0.72, 0.76)

        total_frames = 60
        frame_indices = [0, 18, 36, 52] if preview_only else list(range(total_frames))
        meta_frames = {}
        t0 = time.time()

        for f in frame_indices:
            if f <= 8:
                e = 0.0
                azim = lerp(-143.0, -135.0, smootherstep(f / 8.0))
                elev = 19.0
                stage = "ASSEMBLED"
                cal_a = 0.0
            elif f <= 27:
                u = smootherstep((f - 9) / 18.0)
                e = u
                azim = -135.0
                elev = lerp(19.0, 13.5, u)
                stage = "EXPLODING"
                cal_a = 0.0
            elif f <= 44:
                e = 1.0
                azim = -135.0
                elev = 13.5
                stage = "6-PART STACK"
                if f < 31:
                    cal_a = smootherstep((f - 28) / 3.0)
                elif f > 41:
                    cal_a = 1.0 - smootherstep((f - 41) / 3.0)
                else:
                    cal_a = 1.0
            else:
                u = smootherstep((f - 45) / 15.0)
                e = 1.0 - u
                azim = lerp(-135.0, -143.0, u)
                elev = lerp(13.5, 19.0, u)
                stage = "REASSEMBLING"
                cal_a = 0.0

            apply_exp(e)
            center = c_asm.lerp(c_exp, e)
            dist = lerp(d_asm, d_exp, e)
            set_camera_orbit(center, azim, elev, dist, 58.0, 0.022)
            lzs = center.z - c_asm.z
            lights["key"].location = Vector((180.0, -960.0, 680.0 + lzs * 1.15))
            lights["fill"].location = Vector((-960.0, -280.0, 440.0 + lzs))
            lights["rim"].location = Vector((620.0, 820.0, 680.0 + lzs * 1.1))
            bpy.context.view_layer.update()

            az_r = math.radians(azim)
            cr_xy = Vector((-math.sin(az_r), math.cos(az_r), 0.0)).normalized()
            anchors = {}
            if cal_a > 0.0 or f == 36:
                adefs = {
                    "p05_p07": (Vector((0, 0, 225.0 + explode_dz["P05_pod_lid"] * e)) + cr_xy * 58.0, "right"),
                    "p04_hub": (Vector((0, 0, 168.0 + explode_dz["P04_hub_grille"] * e)) - cr_xy * 124.0, "left"),
                    "fan": (Vector((0, 0, 48.0 + explode_dz["REF_fan_FLH175P"] * e)) - cr_xy * 89.0, "left"),
                    "p02_body": (Vector((0, 0, 56.0 + explode_dz["P02_body_guard_vanes"] * e)) + cr_xy * 124.0, "right"),
                    "p06_sleeves": (Vector((0, 0, -135.0 + explode_dz["P06_rod_sleeve"] * e)) - cr_xy * 114.0, "left"),
                    "p01_filter": (Vector((0, 0, -185.0 + explode_dz["REF_filter"] * e)) + cr_xy * 105.0, "right"),
                }
                for key, (pt, side) in adefs.items():
                    px, py = project_3d_to_px(pt)
                    anchors[key] = {"px": round(px, 1), "py": round(py, 1), "side": side}

            xs_p, ys_p = [], []
            for o in active_objs:
                mw = o.matrix_world
                for c in o.bound_box:
                    px, py = project_3d_to_px(mw @ Vector(c))
                    xs_p.append(px)
                    ys_p.append(py)

            scene.render.filepath = str(out_dir / f"frame_{f:04d}.png")
            bpy.ops.render.render(write_still=True)
            meta_frames[str(f)] = {
                "frame": f, "total": total_frames, "stage": stage, "explode": round(e, 4),
                "callout_alpha": round(cal_a, 4), "anchors": anchors,
                "model_bbox_px": [round(min(xs_p), 1), round(min(ys_p), 1), round(max(xs_p), 1), round(max(ys_p), 1)],
            }
            if (f % 10 == 0) or preview_only:
                print(f"[anim1 v6] frame {f:02d}/{total_frames-1} stage={stage:12s} t={time.time()-t0:.1f}s")

        (out_dir / "meta.json").write_text(json.dumps({"anim": "exploded", "total_frames": total_frames, "frames": meta_frames}, indent=2))
        print(f"[anim1 v6] Rendered {len(frame_indices)} frames in {time.time()-t0:.1f}s")

    # =========================================================================
    # Animation 2: v6.0.0 Side-Window Knurled Nut + P06 Hard-Stop Filter Swap (60 frames)
    # =========================================================================
    def render_anim2_filter_swap():
        out_dir = TMP_ROOT / "anim2_raw"
        out_dir.mkdir(parents=True, exist_ok=True)
        reset_all()

        HEAD_NAMES = ["P02_body_guard_vanes", "REF_fan_FLH175P", "P04_hub_grille", "REF_cny_fa5_pro", "P05_pod_lid", "P07_limit_knob"]
        head_objs = [objs[n] for n in HEAD_NAMES if n in objs]
        old_flt = objs["REF_filter"]
        new_flt = objs["ANIM_REF_filter_new"]
        assign_mat(old_flt, mats["filter_used"])
        assign_mat(new_flt, mats["filter_new"])

        HEAD_LIFT_Z = 372.0
        FILTER_EXTRACT_Z = 312.0
        # Camera at azim=-125 deg looks squarely into the front-left 240 deg side window & front 0 deg side window!
        azim_cam = -125.0
        az_r = math.radians(azim_cam)
        cr_xy = Vector((-math.sin(az_r), math.cos(az_r), 0.0)).normalized()

        all_vis = [o for n, o in objs.items() if n != "ANIM_REF_filter_new"]
        c_low = Vector((0, 0, -28.0))
        d_low = compute_required_distance(all_vis, c_low, azim_cam, 14.0, 58.0, 0.72, 0.76)

        for o in head_objs:
            o.location = (0, 0, HEAD_LIFT_Z)
        c_high = Vector((0, 0, 0.5 * (d["z_p01_bot"] + d["z_knob_top"] + HEAD_LIFT_Z)))
        d_high = compute_required_distance(all_vis, c_high, azim_cam, -5.0, 58.0, 0.72, 0.76)
        for o in head_objs:
            o.location = (0, 0, 0)

        total_frames = 60
        frame_indices = [0, 12, 24, 33, 41, 55] if preview_only else list(range(total_frames))
        meta_frames = {}
        t0 = time.time()

        for f in frame_indices:
            head_dz = 0.0
            nut_z_off = 0.0
            nut_r_off = 0.0
            cam_t = 0.0
            guard_a = 0.0
            nut_a = 0.0
            filter_tag = None

            old_flt.hide_render = False
            old_flt.hide_viewport = False
            old_flt.location = (0, 0, 0)
            new_flt.hide_render = True
            new_flt.hide_viewport = True
            new_flt.location = (0, 0, 0)

            if f <= 6:
                stage_badge = "CLAMPED · P06 HARD-STOP SEAL"
                stage_color = "green"
                sub_note = "3× Ø24 KNURLED NUTS · 1.58mm (35%) ZERO-GUESSWORK SEAL"
            elif f <= 16:
                u = smootherstep((f - 7) / 9.0)
                nut_z_off = 12.0 * min(1.0, u / 0.55)
                nut_r_off = 32.0 * smootherstep(max(0.0, (u - 0.45) / 0.55))
                nut_a = clamp(min((f - 7) / 2.0, (16.5 - f) / 2.0), 0.25, 1.0)
                stage_badge = "UNSCREW 3× Ø24 KNURLED NUTS"
                stage_color = "red"
                sub_note = "TOOL-FREE HAND REMOVAL THROUGH 32mm SIDE WINDOWS"
            elif f <= 26:
                u = smootherstep((f - 17) / 9.0)
                nut_z_off = 12.0
                nut_r_off = 38.0
                head_dz = HEAD_LIFT_Z * u
                cam_t = u
                guard_a = smootherstep((u - 0.35) / 0.45)
                stage_badge = "LIFT HEAD · INTEGRATED PETG GUARD"
                stage_color = "amber"
                sub_note = "11-SPOKE 9-RING GUARD (4.65mm GAP) STAYS WITH P02"
            elif f <= 41:
                nut_z_off = 12.0
                nut_r_off = 38.0
                head_dz = HEAD_LIFT_Z
                cam_t = 1.0
                guard_a = 1.0
                stage_badge = "SWAP FILTER · MCR-FLG"
                stage_color = "purple"
                if f <= 34:
                    sub_note = "EXTRACT USED FILTER ABOVE 3× M6+P06 COLUMNS"
                    t_o = (f - 27) / 7.0
                    if t_o <= 0.55:
                        old_flt.location = (0, 0, FILTER_EXTRACT_Z * smootherstep(t_o / 0.55))
                    else:
                        sh = cr_xy * (390.0 * smootherstep((t_o - 0.55) / 0.45))
                        old_flt.location = (sh.x, sh.y, FILTER_EXTRACT_Z)
                    filter_tag = ("USED", old_flt)
                else:
                    sub_note = "DROP NEW FILTER INTO P01 SEAT (SAME P06 FOR h293/h310)"
                    old_flt.hide_render = True
                    old_flt.hide_viewport = True
                    new_flt.hide_render = False
                    new_flt.hide_viewport = False
                    t_n = (f - 35) / 6.0
                    if t_n <= 0.45:
                        sh = -cr_xy * (390.0 * (1.0 - smootherstep(t_n / 0.45)))
                        new_flt.location = (sh.x, sh.y, FILTER_EXTRACT_Z)
                    else:
                        new_flt.location = (0, 0, FILTER_EXTRACT_Z * (1.0 - smootherstep((t_n - 0.45) / 0.55)))
                    filter_tag = ("NEW", new_flt)
            elif f <= 51:
                u = smootherstep((f - 42) / 9.0)
                nut_z_off = 12.0
                nut_r_off = 38.0
                head_dz = HEAD_LIFT_Z * (1.0 - u)
                cam_t = 1.0 - u
                guard_a = 1.0 - smootherstep(u / 0.35)
                old_flt.hide_render = True
                old_flt.hide_viewport = True
                new_flt.hide_render = False
                new_flt.hide_viewport = False
                stage_badge = "SEAT ON 3× P06 HARD-STOP SLEEVES"
                stage_color = "dark"
                sub_note = "AUTOMATIC 1.58mm COMPRESSION · ZERO OVER-CRUSHING"
            else:
                u = smootherstep((f - 52) / 7.0)
                nut_r_off = 38.0 * (1.0 - min(1.0, u / 0.55))
                nut_z_off = 12.0 * (1.0 - smootherstep(max(0.0, (u - 0.45) / 0.55)))
                old_flt.hide_render = True
                old_flt.hide_viewport = True
                new_flt.hide_render = False
                new_flt.hide_viewport = False
                stage_badge = "HAND-TIGHTEN 3× Ø24 NUTS · LOCKED"
                stage_color = "green"
                sub_note = "CAT-PROOF RIGID CLAMP · SEALED 35% COMPRESSION"

            for o in head_objs:
                o.location = (0, 0, head_dz)
            for kn, ang in knurl_nuts:
                kn.location = (math.cos(ang) * nut_r_off, math.sin(ang) * nut_r_off, nut_z_off)
                kn.hide_render = (nut_r_off > 34.0)
                kn.hide_viewport = (nut_r_off > 34.0)

            center = c_low.lerp(c_high, cam_t)
            dist = lerp(d_low, d_high, cam_t)
            elev = lerp(14.0, -5.0, cam_t)
            set_camera_orbit(center, azim_cam, elev, dist, 58.0, 0.020)
            lights["under"].data.energy = lerp(55.0, 270.0, cam_t)
            lights["under"].location = Vector((-280.0, -280.0, lerp(-180.0, 40.0, cam_t)))
            lights["key"].location = Vector((180.0, -960.0, 680.0 + head_dz * 0.65))
            bpy.context.view_layer.update()

            # Anchors: front-left 240 deg knurled nut & bottom integrated PETG guard
            ang_front = math.radians(240.0)
            nut_pt = Vector(((r_post + nut_r_off) * math.cos(ang_front), (r_post + nut_r_off) * math.sin(ang_front), z_lp + 5.0 + nut_z_off))
            nut_px = project_3d_to_px(nut_pt)
            guard_pt = Vector((0.0, 0.0, d["z_seal"] + 2.0 + head_dz)) - cr_xy * 6.0
            guard_px = project_3d_to_px(guard_pt)

            ftag_px = None
            if filter_tag is not None:
                lbl, fo = filter_tag
                fmz = 0.5 * (d["z_filter_bot"] + d["z_filter_top"]) + fo.location.z
                fx, fy = project_3d_to_px(Vector((fo.location.x, fo.location.y, fmz)))
                if 70 < fx < RES_W - 70 and 95 < fy < RES_H - 60:
                    ftag_px = {"label": lbl, "px": round(fx, 1), "py": round(fy, 1)}

            xs_p, ys_p = [], []
            for o in head_objs + [objs["P01_base"], objs["ANIM_BareRods_M6"]]:
                mw = o.matrix_world
                for c in o.bound_box:
                    px, py = project_3d_to_px(mw @ Vector(c))
                    xs_p.append(px)
                    ys_p.append(py)

            scene.render.filepath = str(out_dir / f"frame_{f:04d}.png")
            bpy.ops.render.render(write_still=True)
            meta_frames[str(f)] = {
                "frame": f, "total": total_frames, "stage_badge": stage_badge,
                "stage_color": stage_color, "sub_note": sub_note, "head_dz": round(head_dz, 1),
                "nut_px": [round(nut_px[0], 1), round(nut_px[1], 1)], "nut_alpha": round(nut_a, 3),
                "guard_px": [round(guard_px[0], 1), round(guard_px[1], 1)], "guard_alpha": round(guard_a, 3),
                "filter_tag_px": ftag_px,
                "model_bbox_px": [round(min(xs_p), 1), round(min(ys_p), 1), round(max(xs_p), 1), round(max(ys_p), 1)],
            }
            if (f % 10 == 0) or preview_only:
                print(f"[anim2 v6] frame {f:02d}/{total_frames-1} dz={head_dz:5.1f}mm t={time.time()-t0:.1f}s")

        (out_dir / "meta.json").write_text(json.dumps({"anim": "filter_swap", "total_frames": total_frames, "frames": meta_frames}, indent=2))
        print(f"[anim2 v6] Rendered {len(frame_indices)} frames in {time.time()-t0:.1f}s")

    if only_anim in (None, "exploded"):
        render_anim1_exploded()
        gc.collect()
    if only_anim in (None, "swap", "filter_swap"):
        render_anim2_filter_swap()
        gc.collect()

    cmd = ["uv", "run", "--with", "pillow", "python3", str(Path(__file__).resolve()), "--composite-only"]
    if preview_only:
        cmd.append("--preview-only")
    if only_anim:
        cmd.extend(["--only", only_anim])
    if keep_tmp:
        cmd.append("--keep-tmp")
    subprocess.run(cmd, check=True)


# =============================================================================
# PART 2: 2× Supersampled Braun / DIN Vector Overlay + Two-Pass Palette GIF
# =============================================================================

def _pick_font(candidates: Sequence[str], size: int, index: int = 0):
    from PIL import ImageFont
    for path in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size=size, index=index)
            except Exception:
                try:
                    return ImageFont.truetype(path, size=size)
                except Exception:
                    continue
    return ImageFont.load_default()


def _rgba(rgb: Tuple[int, int, int], alpha: float = 1.0) -> Tuple[int, int, int, int]:
    return (rgb[0], rgb[1], rgb[2], int(round(clamp(alpha, 0.0, 1.0) * 255)))


def _draw_header_and_progress(draw, S, title_top, title_sub, badge_text, badge_rgb, progress, footer_left, footer_right, fonts):
    W, H = RES_W * S, RES_H * S
    pad_x = 28 * S
    draw.text((pad_x, 16 * S), title_top, fill=_rgba(INK_DARK), font=fonts["din_title"])
    draw.text((pad_x, 42 * S), title_sub, fill=_rgba(INK_MID), font=fonts["mono_sub"])

    b_font = fonts["mono_badge"]
    tb = draw.textbbox((0, 0), badge_text, font=b_font)
    tw, th = tb[2] - tb[0], tb[3] - tb[1]
    dot_r = 3.5 * S
    pill_pad_x = 11 * S
    pill_h = 26 * S
    pill_w = tw + pill_pad_x * 2 + 12 * S
    px1 = W - pad_x
    px0 = px1 - pill_w
    py0, py1 = 20 * S, 20 * S + pill_h

    bg_tint = tuple(int(BG_HEX[i] * 0.90 + badge_rgb[i] * 0.10) for i in range(3))
    draw.rounded_rectangle([px0, py0, px1, py1], radius=3 * S, fill=_rgba(bg_tint, 0.96), outline=_rgba(badge_rgb, 0.55), width=max(1, S))
    dot_cx, dot_cy = px0 + pill_pad_x + dot_r, 0.5 * (py0 + py1)
    draw.ellipse([dot_cx - dot_r, dot_cy - dot_r, dot_cx + dot_r, dot_cy + dot_r], fill=_rgba(badge_rgb))
    draw.text((dot_cx + dot_r + 7 * S, py0 + (pill_h - th) * 0.5 - 1 * S), badge_text, fill=_rgba(badge_rgb), font=b_font)

    draw.line([(pad_x, 66 * S), (W - pad_x, 66 * S)], fill=_rgba(RULE_GRAY), width=max(1, S))
    y_prog = H - 28 * S
    draw.line([(pad_x, y_prog), (W - pad_x, y_prog)], fill=_rgba(RULE_GRAY), width=max(1, int(1.5 * S)))
    prog_x = pad_x + (W - 2 * pad_x) * clamp(progress, 0.0, 1.0)
    draw.line([(pad_x, y_prog), (prog_x, y_prog)], fill=_rgba(badge_rgb), width=max(2, int(2.2 * S)))
    draw.line([(prog_x, y_prog - 3 * S), (prog_x, y_prog + 3 * S)], fill=_rgba(badge_rgb), width=max(2, int(1.5 * S)))

    draw.text((pad_x, H - 20 * S), footer_left, fill=_rgba(INK_FAINT), font=fonts["mono_foot"])
    fb = draw.textbbox((0, 0), footer_right, font=fonts["mono_foot"])
    draw.text((W - pad_x - (fb[2] - fb[0]), H - 20 * S), footer_right, fill=_rgba(INK_FAINT), font=fonts["mono_foot"])


def _resolve_vertical_slots(items: List[dict], y_min: float, y_max: float, min_gap: float) -> List[dict]:
    if not items:
        return items
    items = sorted(items, key=lambda it: it["anchor_y"])
    ys = [clamp(it["anchor_y"], y_min, y_max) for it in items]
    n = len(ys)
    for _ in range(12):
        for i in range(1, n):
            if ys[i] - ys[i - 1] < min_gap:
                mid = 0.5 * (ys[i] + ys[i - 1])
                ys[i - 1], ys[i] = mid - 0.5 * min_gap, mid + 0.5 * min_gap
        if ys[0] < y_min:
            ys = [y + (y_min - ys[0]) for y in ys]
        if ys[-1] > y_max:
            ys = [y - (ys[-1] - y_max) for y in ys]
        for i in range(n - 2, -1, -1):
            if ys[i + 1] - ys[i] < min_gap:
                ys[i] = ys[i + 1] - min_gap
    for it, y in zip(items, ys):
        it["label_y"] = y
    return items


def _draw_callout_leader(draw, S, ax, ay, ly, side, code_text, desc_text, alpha, fonts, accent_rgb=LEADER_GRAY, text_edge_left=285.0, text_edge_right=615.0):
    if alpha <= 0.01:
        return
    ax_s, ay_s, ly_s = ax * S, ay * S, ly * S
    line_col = _rgba(accent_rgb, 0.85 * alpha)
    code_col = _rgba(INK_DARK if accent_rgb == LEADER_GRAY else accent_rgb, alpha)
    desc_col = _rgba(INK_MID, alpha)

    if side == "left":
        tx_edge = text_edge_left * S
        elbow_x = (text_edge_left + 32.0) * S
        draw.line([(tx_edge + 6 * S, ly_s), (elbow_x, ly_s), (ax_s, ay_s)], fill=line_col, width=max(1, int(1.1 * S)), joint="curve")
        cb = draw.textbbox((0, 0), code_text, font=fonts["din_code"])
        db = draw.textbbox((0, 0), desc_text, font=fonts["cjk_desc"])
        draw.text((tx_edge - (cb[2] - cb[0]), ly_s - 15 * S), code_text, fill=code_col, font=fonts["din_code"])
        draw.text((tx_edge - (db[2] - db[0]), ly_s + 2 * S), desc_text, fill=desc_col, font=fonts["cjk_desc"])
    else:
        tx_edge = text_edge_right * S
        elbow_x = (text_edge_right - 32.0) * S
        draw.line([(ax_s, ay_s), (elbow_x, ly_s), (tx_edge - 6 * S, ly_s)], fill=line_col, width=max(1, int(1.1 * S)), joint="curve")
        draw.text((tx_edge, ly_s - 15 * S), code_text, fill=code_col, font=fonts["din_code"])
        draw.text((tx_edge, ly_s + 2 * S), desc_text, fill=desc_col, font=fonts["cjk_desc"])

    r_o, r_i = 3.8 * S, 2.4 * S
    draw.ellipse([ax_s - r_o, ay_s - r_o, ax_s + r_o, ay_s + r_o], fill=_rgba(BG_HEX, 0.92 * alpha))
    draw.ellipse([ax_s - r_i, ay_s - r_i, ax_s + r_i, ay_s + r_i], fill=_rgba(accent_rgb, alpha))


def _encode_gif_ffmpeg(frames_dir: Path, out_gif: Path, fps: int = FPS):
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    palette_png = frames_dir / "palette.png"
    for max_colors in (192, 160, 128, 96):
        subprocess.run([
            "ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps),
            "-i", str(frames_dir / "frame_%04d.png"),
            "-vf", f"palettegen=max_colors={max_colors}:stats_mode=diff:reserve_transparent=0",
            str(palette_png),
        ], check=True)
        subprocess.run([
            "ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps),
            "-i", str(frames_dir / "frame_%04d.png"), "-i", str(palette_png),
            "-lavfi", "paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle",
            "-loop", "0", str(out_gif),
        ], check=True)
        sz = out_gif.stat().st_size
        print(f"[ffmpeg] {out_gif.name} (colors={max_colors}): {sz / (1024*1024):.2f} MB")
        if sz <= MAX_GIF_BYTES:
            return
    raise RuntimeError(f"GIF {out_gif} exceeded 4.5 MB")


def run_composite_pipeline(preview_only: bool = False, only_anim: Optional[str] = None, keep_tmp: bool = False):
    from PIL import Image, ImageDraw
    S = 2
    fonts = {
        "din_title": _pick_font(FONT_DIN_CANDIDATES, 21 * S),
        "mono_sub": _pick_font(FONT_MONO_CANDIDATES, 11 * S),
        "mono_badge": _pick_font(FONT_MONO_CANDIDATES, 11 * S),
        "mono_foot": _pick_font(FONT_MONO_CANDIDATES, 10 * S),
        "din_code": _pick_font(FONT_DIN_CANDIDATES, 13 * S),
        "cjk_desc": _pick_font(FONT_CJK_CANDIDATES, 12 * S),
    }

    preview_dir = TMP_ROOT / "preview"
    if preview_only:
        preview_dir.mkdir(parents=True, exist_ok=True)

    def composite_anim1():
        raw_dir = TMP_ROOT / "anim1_raw"
        comp_dir = TMP_ROOT / "anim1_comp"
        comp_dir.mkdir(parents=True, exist_ok=True)
        meta = json.loads((raw_dir / "meta.json").read_text())

        CALLOUTS = {
            "p05_p07":     ("P05 + P07",            "旋扣顶盖 · 85% 机械限位旋钮"),
            "p04_hub":     ("P04  /  8 OUTER EARS", "电机吊座 + 出风格栅 (4墙15%)"),
            "fan":         ("FLH175P-A2",           "Ø176 后倾离心叶轮 (24V 72W)"),
            "p02_body":    ("P02 BODY + GUARD (660g)", "拱形减重 + 一体护栅 + 15 导叶"),
            "p06_sleeves": ("P06 ×3  /  243.42mm",  "硬限位柱套 · A1 推荐三段短管 (≤86mm)"),
            "p01_filter":  ("P01 + MCR-FLG",        "米家紫芯 · 三叶防翘边实底底座"),
        }
        stage_colors = {"ASSEMBLED": INK_DARK, "EXPLODING": BRAUN_AMBER, "6-PART STACK": BRAUN_AMBER, "REASSEMBLING": INK_DARK}

        ref_f = meta["frames"].get("36") or next((v for v in meta["frames"].values() if v.get("anchors")), None)
        resolved = []
        if ref_f and ref_f.get("anchors"):
            l_items, r_items = [], []
            for key, (ct, dt) in CALLOUTS.items():
                anc = ref_f["anchors"].get(key)
                if not anc:
                    continue
                it = {"key": key, "code": ct, "desc": dt, "anchor_x": anc["px"], "anchor_y": anc["py"], "side": anc["side"]}
                (l_items if anc["side"] == "left" else r_items).append(it)
            resolved = _resolve_vertical_slots(l_items, 155.0, 540.0, 96.0) + _resolve_vertical_slots(r_items, 128.0, 560.0, 96.0)

        for f_str, fm in sorted(meta["frames"].items(), key=lambda kv: int(kv[0])):
            f = int(f_str)
            raw_img = Image.open(raw_dir / f"frame_{f:04d}.png").convert("RGBA")
            canvas = Image.new("RGBA", (RES_W, RES_H), (*BG_HEX, 255))
            canvas.alpha_composite(raw_img)
            ov = Image.new("RGBA", (RES_W * S, RES_H * S), (0, 0, 0, 0))
            draw = ImageDraw.Draw(ov)

            stage = fm["stage"]
            _draw_header_and_progress(
                draw, S,
                "OPEN-COMPACT-500  /  v6.0.0",
                "6-PART MODULAR ARCHITECTURE · 0 INSERTS · 12x M4x16 ONLY",
                stage, stage_colors.get(stage, INK_DARK), f / max(1, meta["total_frames"] - 1),
                "Ø245-250 × 593 mm · 6 ANTI-WOBBLE PETG PLATES (1.87 kg)",
                f"EXPLODE {int(round(fm['explode']*100)):3d}%  |  {f+1:02d}/{meta['total_frames']:02d}",
                fonts,
            )

            cal_a = float(fm.get("callout_alpha", 0.0))
            if cal_a > 0.01 and resolved:
                bx0, _, bx1, _ = fm["model_bbox_px"]
                edge_l = min(296.0, bx0 - 48.0)
                edge_r = max(604.0, bx1 + 48.0)
                for it in resolved:
                    _draw_callout_leader(
                        draw, S, it["anchor_x"], it["anchor_y"], it["label_y"], it["side"],
                        it["code"], it["desc"], cal_a, fonts, LEADER_GRAY, edge_l, edge_r,
                    )

            canvas.alpha_composite(ov.resize((RES_W, RES_H), Image.Resampling.LANCZOS))
            rgb = canvas.convert("RGB")
            rgb.save(comp_dir / f"frame_{f:04d}.png")
            if preview_only:
                rgb.save(preview_dir / f"anim1_f{f:02d}.png")

        if not preview_only:
            _encode_gif_ffmpeg(comp_dir, RENDERS_DIR / "anim_exploded_assembly.gif", fps=FPS)

    def composite_anim2():
        raw_dir = TMP_ROOT / "anim2_raw"
        comp_dir = TMP_ROOT / "anim2_comp"
        comp_dir.mkdir(parents=True, exist_ok=True)
        meta = json.loads((raw_dir / "meta.json").read_text())
        cmap = {"green": BRAUN_GREEN, "red": BRAUN_RED, "amber": BRAUN_AMBER, "purple": PURPLE_ACCENT, "dark": INK_DARK}

        for f_str, fm in sorted(meta["frames"].items(), key=lambda kv: int(kv[0])):
            f = int(f_str)
            raw_img = Image.open(raw_dir / f"frame_{f:04d}.png").convert("RGBA")
            canvas = Image.new("RGBA", (RES_W, RES_H), (*BG_HEX, 255))
            canvas.alpha_composite(raw_img)
            ov = Image.new("RGBA", (RES_W * S, RES_H * S), (0, 0, 0, 0))
            draw = ImageDraw.Draw(ov)

            _draw_header_and_progress(
                draw, S,
                "TOOL-FREE HARD-STOP FILTER SWAP",
                "3× M6 TIE-RODS + Ø20-24 THUMB NUTS + P06 SLEEVES (CAT-PROOF)",
                fm["stage_badge"], cmap.get(fm["stage_color"], INK_DARK), f / max(1, meta["total_frames"] - 1),
                fm["sub_note"],
                f"HEAD Z +{fm['head_dz']:5.1f}mm  |  {f+1:02d}/{meta['total_frames']:02d}",
                fonts,
            )

            bx0, _, bx1, _ = fm["model_bbox_px"]
            if fm["nut_alpha"] > 0.02:
                nx, ny = fm["nut_px"]
                _draw_callout_leader(
                    draw, S, nx, ny, clamp(ny - 18.0, 140.0, 480.0), "left",
                    "M6 THUMB NUT ×3", "32mm 侧窗免工具手拧松开",
                    fm["nut_alpha"], fonts, BRAUN_RED, min(286.0, bx0 - 44.0),
                )
            if fm["guard_alpha"] > 0.02:
                gx, gy = fm["guard_px"]
                _draw_callout_leader(
                    draw, S, gx, gy, clamp(gy + 8.0, 140.0, 320.0), "right",
                    "INTEGRATED PETG GUARD", "11 辐条 9 环净缝 4.65mm · 永不露叶轮",
                    fm["guard_alpha"], fonts, BRAUN_AMBER, text_edge_right=clamp(max(600.0, bx1 + 42.0), 590.0, 622.0),
                )

            ftag = fm.get("filter_tag_px")
            if ftag:
                lbl = "OLD FILTER" if ftag["label"] == "USED" else "NEW MCR-FLG"
                tcol = INK_MID if ftag["label"] == "USED" else PURPLE_ACCENT
                fx, fy = ftag["px"] * S, ftag["py"] * S
                tb = draw.textbbox((0, 0), lbl, font=fonts["mono_badge"])
                tw, th = tb[2] - tb[0], tb[3] - tb[1]
                pad = 8 * S
                draw.rounded_rectangle(
                    [fx - tw * 0.5 - pad, fy - th * 0.5 - 4 * S, fx + tw * 0.5 + pad, fy + th * 0.5 + 4 * S],
                    radius=3 * S, fill=_rgba(BG_HEX, 0.90), outline=_rgba(tcol, 0.85), width=max(1, S),
                )
                draw.text((fx - tw * 0.5, fy - th * 0.5 - 1 * S), lbl, fill=_rgba(tcol), font=fonts["mono_badge"])

            canvas.alpha_composite(ov.resize((RES_W, RES_H), Image.Resampling.LANCZOS))
            rgb = canvas.convert("RGB")
            rgb.save(comp_dir / f"frame_{f:04d}.png")
            if preview_only:
                rgb.save(preview_dir / f"anim2_f{f:02d}.png")

        if not preview_only:
            _encode_gif_ffmpeg(comp_dir, RENDERS_DIR / "anim_filter_swap.gif", fps=FPS)

    if only_anim in (None, "exploded"):
        composite_anim1()
    if only_anim in (None, "swap", "filter_swap"):
        composite_anim2()
    if not preview_only and not keep_tmp:
        shutil.rmtree(TMP_ROOT, ignore_errors=True)


def main():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    elif "bpy" in sys.modules:
        argv = []
    else:
        argv = argv[1:]

    parser = argparse.ArgumentParser(description="Render 3D industrial animations for OPEN-COMPACT-500 v6.0.0")
    parser.add_argument("--preview-only", action="store_true")
    parser.add_argument("--composite-only", action="store_true")
    parser.add_argument("--only", choices=("exploded", "swap", "filter_swap"), default=None)
    parser.add_argument("--keep-tmp", action="store_true")
    args = parser.parse_args(argv)

    if args.composite_only:
        run_composite_pipeline(preview_only=args.preview_only, only_anim=args.only, keep_tmp=args.keep_tmp)
    else:
        run_blender_pipeline(preview_only=args.preview_only, only_anim=args.only, keep_tmp=args.keep_tmp)


if __name__ == "__main__":
    main()
