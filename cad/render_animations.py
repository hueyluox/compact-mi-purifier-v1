"""
工业设计级 3D 动效渲染与德味 DIN 标注合成管线（OPEN-COMPACT-500 v5.2）。

输出两张 GitHub 秒开的高清工程动图（900×675 @ 14 fps，每张 <= 4.5 MB）：
  1. renders/anim_exploded_assembly.gif — 15 件免支撑全结构平滑爆炸展开与合拢循环
  2. renders/anim_bayonet_swap.gif      — 10 秒 20° 弹性卡口换芯与 KW11 24V 硬件互锁循环

设计原则：
  - 只读打开 cad/purifier_assembly.blend，绝不覆写保存原模型文件。
  - Blender 5.3 BLENDER_EEVEE + Raytracing + AO 材质增强 + 原生 Shadow Catcher 地板，
    适配 8 GB Apple Silicon 内存，单帧 ~1 秒，零噪点且边沿锋利。
  - 2× 超采样 Pillow 矢量绘制德味 Braun / DIN 极简标头、3D 投影细引线与透视弧形箭头，
    再用 ffmpeg 两遍调色板（diff + bayer）压制高清轻量 GIF。

运行示例：
  /opt/homebrew/bin/blender --background cad/purifier_assembly.blend \
      --python cad/render_animations.py
  # 仅渲染关键预览帧（快速视觉核验）：
  /opt/homebrew/bin/blender --background cad/purifier_assembly.blend \
      --python cad/render_animations.py -- --preview-only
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
TMP_ROOT = Path("/tmp/purifier_anim_frames")

RES_W = 900
RES_H = 675
FPS = 14
MAX_GIF_BYTES = int(4.5 * 1024 * 1024)

# 德味 Braun / DIN 极简配色
BG_HEX = (242, 241, 238)        # #F2F1EE 暖工程纸灰
INK_DARK = (26, 28, 32)         # #1A1C20 深炭主字
INK_MID = (94, 98, 106)         # #5E626A 工程次级字
INK_FAINT = (162, 160, 154)     # #A2A09A 弱辅助字
RULE_GRAY = (212, 210, 203)     # #D4D2CB 1px 分割线
LEADER_GRAY = (54, 57, 64)      # #363940 细引线
BRAUN_RED = (200, 52, 42)       # #C8342A Braun 信号红（20° 旋拧 / KW11 断电）
BRAUN_AMBER = (196, 104, 24)    # #C46818 阳极暖琥珀
BRAUN_GREEN = (36, 114, 74)     # #24724A 工程墨绿（锁紧密封）
PURPLE_ACCENT = (112, 62, 168)  # #703EA8 紫芯点缀色

# 字体路径（按优先级回退）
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


# =============================================================================
# 通用缓动与数学工具（Blender 与 Pillow 阶段共用）
# =============================================================================

def clamp(v: float, lo: float = 0.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, v))


def smootherstep(t: float) -> float:
    """五次平滑缓动（起止一阶与二阶导数均为 0，工业动效无顿挫感）。"""
    t = clamp(t, 0.0, 1.0)
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


def ease_in_out_cubic(t: float) -> float:
    t = clamp(t, 0.0, 1.0)
    return 4.0 * t * t * t if t < 0.5 else 1.0 - ((-2.0 * t + 2.0) ** 3) / 2.0


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


# =============================================================================
# PART 1: Blender 3D 场景搭建与逐帧渲染（仅在 Blender 环境中运行）
# =============================================================================

def run_blender_pipeline(
    preview_only: bool = False,
    only_anim: Optional[str] = None,
    keep_tmp: bool = False,
):
    import bpy
    import bmesh
    from mathutils import Euler, Matrix, Vector
    from bpy_extras.object_utils import world_to_camera_view

    if str(SCRIPT_DIR) not in sys.path:
        sys.path.insert(0, str(SCRIPT_DIR))
    from cad_utils import bm_to_object, compute_assembly_datums, load_params, make_box, make_revolve

    params, _ = load_params(str(PROJECT_ROOT / "config" / "params.json"))
    d = compute_assembly_datums(params)

    # -------------------------------------------------------------------------
    # 1. 构造工业棚拍材质（含真实 AO 缝隙阴影、紫芯打褶肌理、磨砂半透明顶盖）
    # -------------------------------------------------------------------------
    def build_braun_material(
        name: str,
        rgba: Tuple[float, float, float, float],
        metallic: float = 0.0,
        roughness: float = 0.42,
        coat: float = 0.08,
        ao_strength: float = 0.55,
        ao_dist: float = 28.0,
        emission: Optional[Tuple[float, float, float]] = None,
        emission_strength: float = 0.0,
        pleat_bump: bool = False,
        alpha: float = 1.0,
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
        if "Alpha" in bsdf.inputs:
            bsdf.inputs["Alpha"].default_value = alpha
        if emission and "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
            bsdf.inputs["Emission Strength"].default_value = emission_strength

        if ao_strength > 0.001 and emission_strength <= 0.0:
            ao = nt.nodes.new("ShaderNodeAmbientOcclusion")
            ao.samples = 16
            ao.inputs["Distance"].default_value = ao_dist
            ao.inputs["Color"].default_value = rgba

            # 用 Gamma 略微锐化缝隙阴影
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
            # 沿圆柱周向生成 96 道真实 HEPA 滤纸竖向微褶皱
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
        "amber_pod": build_braun_material("ANIM_AmberPod", (0.78, 0.38, 0.09, 1.0), metallic=0.06, roughness=0.32, coat=0.18, ao_strength=0.55),
        "amber_lug": build_braun_material("ANIM_AmberLug", (0.84, 0.45, 0.10, 1.0), metallic=0.02, roughness=0.34, coat=0.16, ao_strength=0.58),
        "lid_translucent": build_braun_material("ANIM_LidWhite", (0.91, 0.895, 0.865, 1.0), metallic=0.0, roughness=0.26, coat=0.24, ao_strength=0.40, alpha=0.90),
        "knob_bronze": build_braun_material("ANIM_KnobBronze", (0.62, 0.39, 0.18, 1.0), metallic=0.80, roughness=0.22, coat=0.15, ao_strength=0.42),
        "tpu": build_braun_material("ANIM_TPU", (0.045, 0.048, 0.055, 1.0), metallic=0.0, roughness=0.72, coat=0.0, ao_strength=0.45),
        "filter_new": build_braun_material("ANIM_FilterNew", (0.37, 0.16, 0.58, 1.0), metallic=0.0, roughness=0.62, coat=0.0, ao_strength=0.48, pleat_bump=True),
        "filter_used": build_braun_material("ANIM_FilterUsed", (0.26, 0.20, 0.32, 1.0), metallic=0.0, roughness=0.76, coat=0.0, ao_strength=0.52, pleat_bump=True),
        "fan_metal": build_braun_material("ANIM_FanMetal", (0.68, 0.72, 0.78, 1.0), metallic=0.88, roughness=0.22, coat=0.10, ao_strength=0.55),
        "rod_ss304": build_braun_material("ANIM_RodSS304", (0.87, 0.89, 0.92, 1.0), metallic=0.95, roughness=0.15, coat=0.10, ao_strength=0.38),
        "mesh_ss304": build_braun_material("ANIM_MeshSS304", (0.92, 0.94, 0.96, 1.0), metallic=0.92, roughness=0.16, coat=0.12, ao_strength=0.28),
        "tray_slate": build_braun_material("ANIM_TraySlate", (0.32, 0.35, 0.40, 1.0), metallic=0.08, roughness=0.34, coat=0.12, ao_strength=0.52),
        "kw11_red": build_braun_material("ANIM_KW11Red", (0.85, 0.11, 0.09, 1.0), metallic=0.10, roughness=0.32, coat=0.16, ao_strength=0.45),
        "led_on": build_braun_material("ANIM_LED_On", (1.0, 0.64, 0.18, 1.0), roughness=0.16, ao_strength=0.0, emission=(1.0, 0.56, 0.09), emission_strength=7.2),
        "led_off": build_braun_material("ANIM_LED_Off", (0.28, 0.27, 0.25, 1.0), roughness=0.35, ao_strength=0.38),
    }

    def assign_mat(obj, mat):
        obj.data.materials.clear()
        obj.data.materials.append(mat)

    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        n = obj.name
        if n.startswith("P01") or n.startswith("P03"):
            assign_mat(obj, mats["charcoal"])
        elif n.startswith("P02b"):
            assign_mat(obj, mats["amber_lug"])
        elif n.startswith("P02") or n.startswith("P04"):
            assign_mat(obj, mats["slate"])
        elif n.startswith("P05c"):
            assign_mat(obj, mats["knob_bronze"])
        elif n.startswith("P05b"):
            assign_mat(obj, mats["lid_translucent"])
        elif n.startswith("P05a"):
            assign_mat(obj, mats["amber_pod"])
        elif n.startswith("P06") or n.startswith("P08") or n.startswith("P09"):
            assign_mat(obj, mats["amber_lug"])
        elif n.startswith("P10"):
            assign_mat(obj, mats["tray_slate"])
        elif n.startswith("P07"):
            assign_mat(obj, mats["tpu"])
        elif n == "REF_filter":
            assign_mat(obj, mats["filter_new"])
        elif n.startswith("REF_fan"):
            assign_mat(obj, mats["fan_metal"])
        elif n == "REF_rods_M6":
            assign_mat(obj, mats["rod_ss304"])
        elif n == "REF_kw11_switch":
            assign_mat(obj, mats["kw11_red"])

    # 隐藏备用选装件与杂乱参考件（不删除原数据）
    hide_always = {
        "P02b_petg_guard_11spoke",
        "P05c_knob_knurled6",
        "REF_hardware_fasteners",
        "REF_interlock_wire",
    }
    for name in hide_always:
        o = bpy.data.objects.get(name)
        if o:
            o.hide_render = True
            o.hide_viewport = True

    # -------------------------------------------------------------------------
    # 2. 在内存中增建 3 个精巧表现辅助件（绝不写回 .blend）：
    #    - ANIM_REF_steel_mesh_130: Ø130 304 5mm 网格防手指钢网（坐落于 P02 底部止口槽内）
    #    - ANIM_LED_Ring: P05b 顶部琥珀 LED 灯环
    #    - ANIM_REF_filter_new: 动图 2 专用新紫芯（动图 1 隐藏）
    # -------------------------------------------------------------------------
    def build_steel_mesh_130() -> bpy.types.Object:
        """构建真实 Ø130 mm 304 不锈钢防手指圆网（外箍环 + 5mm 孔距正交细钢丝，Z=z_seal+1.45..+2.35）。"""
        z0 = d["z_seal"] + 1.45   # -13.05 mm（紧贴 P02b 压环顶面 -13.10）
        z1 = z0 + 0.90            # -12.15 mm
        r_out = 65.0              # Ø130 mm
        r_in = 62.6               # 外包边宽 2.4 mm

        combined = bmesh.new()
        # 外包边圆环
        ring_bm = make_revolve([(r_in, z0), (r_out, z0), (r_out, z1), (r_in, z1)], segments=64)
        tmp_m = bpy.data.meshes.new("_tmp_ring")
        ring_bm.to_mesh(tmp_m)
        ring_bm.free()
        combined.from_mesh(tmp_m)
        bpy.data.meshes.remove(tmp_m)

        # 正交金属丝（间距 6.5 mm 视觉清晰不摩尔纹，丝宽 1.1 mm，在 900x675 下清锐可见）
        pitch = 6.5
        hw = 0.55
        r_lim = r_in + 0.5
        coords = [k * pitch for k in range(-9, 10)]
        for c in coords:
            if abs(c) >= r_lim - 1.0:
                continue
            half_len = math.sqrt(max(1.0, r_lim * r_lim - c * c))
            for bx in (
                make_box(-half_len, half_len, c - hw, c + hw, z0 + 0.08, z1 - 0.08),
                make_box(c - hw, c + hw, -half_len, half_len, z0 + 0.14, z1 - 0.02),
            ):
                tm = bpy.data.meshes.new("_tmp_w")
                bx.to_mesh(tm)
                bx.free()
                combined.from_mesh(tm)
                bpy.data.meshes.remove(tm)

        obj = bm_to_object(combined, "ANIM_REF_steel_mesh_130")
        assign_mat(obj, mats["mesh_ss304"])
        return obj

    def build_led_ring() -> bpy.types.Object:
        z_top = d["z_p05_top"]
        bm = make_revolve(
            [(12.2, z_top - 0.2), (18.2, z_top - 0.2), (18.2, z_top + 0.45), (12.2, z_top + 0.45)],
            segments=64,
        )
        obj = bm_to_object(bm, "ANIM_LED_Ring")
        assign_mat(obj, mats["led_on"])
        return obj

    steel_mesh_obj = build_steel_mesh_130()
    led_ring_obj = build_led_ring()

    # 复制一份新滤芯用于动图 2 换芯展示
    ref_filter = bpy.data.objects["REF_filter"]
    new_filter_obj = ref_filter.copy()
    new_filter_obj.data = ref_filter.data.copy()
    new_filter_obj.name = "ANIM_REF_filter_new"
    bpy.context.scene.collection.objects.link(new_filter_obj)
    assign_mat(new_filter_obj, mats["filter_new"])
    new_filter_obj.hide_render = True
    new_filter_obj.hide_viewport = True

    # -------------------------------------------------------------------------
    # 3. 德味影棚照明、程序化金属反射环境与原生 EEVEE 柔光 Shadow Catcher 地板
    # -------------------------------------------------------------------------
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
    if hasattr(scene.eevee, "shadow_resolution_scale"):
        scene.eevee.shadow_resolution_scale = 1.0
    if hasattr(scene.eevee, "shadow_ray_count"):
        scene.eevee.shadow_ray_count = 3
    if hasattr(scene.eevee, "shadow_step_count"):
        scene.eevee.shadow_step_count = 8

    for vt in ("AgX", "Filmic"):
        try:
            scene.view_settings.view_transform = vt
            break
        except Exception:
            continue
    for look_name in ("AgX - Medium High Contrast", "Medium High Contrast", "None"):
        try:
            scene.view_settings.look = look_name
            break
        except Exception:
            continue
    scene.view_settings.exposure = 0.22

    # 程序化 Studio HDRI World（竖向柔光反光带，给金属件提供高级工业高光）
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

    # 根据方向角构造柔和影棚亮暗渐变，金属丝杆与铝叶轮立显拉丝立体感
    w_ramp = wnt.nodes.new("ShaderNodeValToRGB")
    cr = w_ramp.color_ramp
    cr.elements[0].position = 0.15
    cr.elements[0].color = (0.35, 0.36, 0.39, 1.0)
    cr.elements[1].position = 0.85
    cr.elements[1].color = (0.98, 0.97, 0.94, 1.0)
    e_mid = cr.elements.new(0.50)
    e_mid.color = (0.72, 0.74, 0.78, 1.0)
    wnt.links.new(w_sep.outputs["Z"], w_ramp.inputs["Fac"])
    wnt.links.new(w_ramp.outputs["Color"], w_bg.inputs["Color"])
    w_bg.inputs["Strength"].default_value = 0.48
    wnt.links.new(w_bg.outputs["Background"], w_out.inputs["Surface"])

    # 零噪点解析式平滑接触柔光阴影圆盘（无颗粒、无接缝、GIF 压缩极小）
    def create_shadow_catcher_disc(z_floor: float, radius: float = 220.0):
        bm = bmesh.new()
        v_c = bm.verts.new((0.0, 0.0, z_floor))
        segs = 72
        ring = [
            bm.verts.new((radius * math.cos(2.0 * math.pi * i / segs),
                          radius * math.sin(2.0 * math.pi * i / segs),
                          z_floor))
            for i in range(segs)
        ]
        for i in range(segs):
            bm.faces.new([v_c, ring[i], ring[(i + 1) % segs]])
        disc = bm_to_object(bm, "STUDIO_ShadowDisc")

        mat = bpy.data.materials.new("STUDIO_ShadowCatcherMat")
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")

        tc = nt.nodes.new("ShaderNodeTexCoord")
        vec_len = nt.nodes.new("ShaderNodeVectorMath")
        vec_len.operation = "LENGTH"
        nt.links.new(tc.outputs["Object"], vec_len.inputs[0])

        # 双层同心柔光阴影：底座核心深接触影 (r<118) + 外围柔和弥散影 (r=118..215)
        m_core = nt.nodes.new("ShaderNodeMapRange")
        m_core.clamp = True
        m_core.interpolation_type = "SMOOTHERSTEP"
        m_core.inputs["From Min"].default_value = 96.0
        m_core.inputs["From Max"].default_value = 148.0
        m_core.inputs["To Min"].default_value = 0.32
        m_core.inputs["To Max"].default_value = 0.0
        nt.links.new(vec_len.outputs["Value"], m_core.inputs["Value"])

        m_soft = nt.nodes.new("ShaderNodeMapRange")
        m_soft.clamp = True
        m_soft.interpolation_type = "SMOOTHERSTEP"
        m_soft.inputs["From Min"].default_value = 72.0
        m_soft.inputs["From Max"].default_value = radius * 0.96
        m_soft.inputs["To Min"].default_value = 0.16
        m_soft.inputs["To Max"].default_value = 0.0
        nt.links.new(vec_len.outputs["Value"], m_soft.inputs["Value"])

        add_a = nt.nodes.new("ShaderNodeMath")
        add_a.operation = "ADD"
        nt.links.new(m_core.outputs["Result"], add_a.inputs[0])
        nt.links.new(m_soft.outputs["Result"], add_a.inputs[1])

        transp = nt.nodes.new("ShaderNodeBsdfTransparent")
        shad_emit = nt.nodes.new("ShaderNodeEmission")
        shad_emit.inputs["Color"].default_value = (0.04, 0.042, 0.048, 1.0)
        shad_emit.inputs["Strength"].default_value = 0.05

        mix_sh = nt.nodes.new("ShaderNodeMixShader")
        nt.links.new(add_a.outputs["Value"], mix_sh.inputs["Fac"])
        nt.links.new(transp.outputs["BSDF"], mix_sh.inputs[1])
        nt.links.new(shad_emit.outputs["Emission"], mix_sh.inputs[2])
        nt.links.new(mix_sh.outputs["Shader"], out.inputs["Surface"])

        disc.data.materials.append(mat)
        return disc

    shadow_disc = create_shadow_catcher_disc(z_floor=d["z_p07_bot"] - 0.5, radius=225.0)

    # 三点主灯 + 底部微补光（专为钢网与下吊筋服务，主光靠右前侧拉出圆柱丝绸高光带）
    def add_area_light(name: str, loc, target, energy: float, size: float, color=(1.0, 1.0, 1.0), cast_shadow: bool = True):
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

    # 相机从 azim ≈ -135° (-X, -Y) 观察：主光位于前偏右 (+180, -960) 给圆柱拉出高级高光带
    lights = {
        "key": add_area_light("STUDIO_Key", (180.0, -960.0, 680.0), (0.0, 0.0, 40.0), energy=420.0, size=520.0, color=(1.0, 0.985, 0.96), cast_shadow=True),
        "fill": add_area_light("STUDIO_Fill", (-960.0, -280.0, 440.0), (0.0, 0.0, 20.0), energy=155.0, size=720.0, color=(0.94, 0.97, 1.0), cast_shadow=False),
        "rim": add_area_light("STUDIO_Rim", (620.0, 820.0, 680.0), (0.0, 0.0, 80.0), energy=290.0, size=520.0, color=(1.0, 0.98, 0.95), cast_shadow=False),
        "under": add_area_light("STUDIO_UnderBounce", (-360.0, -360.0, -200.0), (0.0, 0.0, 280.0), energy=65.0, size=440.0, color=(1.0, 0.99, 0.97), cast_shadow=False),
    }

    # 相机对象
    cam_data = bpy.data.cameras.new("AnimCam")
    cam_data.lens = 58.0
    cam_data.sensor_width = 36.0
    cam_data.clip_start = 1.0
    cam_data.clip_end = 25000.0
    cam_obj = bpy.data.objects.new("AnimCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    def set_camera_orbit(
        center: Vector,
        azim_deg: float,
        elev_deg: float,
        dist: float,
        lens_mm: float = 58.0,
        shift_x: float = 0.0,
        shift_y: float = 0.0,
    ):
        cam_data.lens = lens_mm
        cam_data.shift_x = shift_x
        cam_data.shift_y = shift_y
        az = math.radians(azim_deg)
        el = math.radians(elev_deg)
        view_dir = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))).normalized()
        cam_obj.location = center + view_dir * dist
        cam_obj.rotation_euler = (-view_dir).to_track_quat("-Z", "Y").to_euler()

    def project_3d_to_px(world_pt: Vector) -> Tuple[float, float]:
        """将 3D 世界坐标精确投影为 900×675 像素坐标 (px, py)，左上角为原点。"""
        co_ndc = world_to_camera_view(scene, cam_obj, world_pt)
        return (float(co_ndc.x * RES_W), float((1.0 - co_ndc.y) * RES_H))

    def compute_required_distance(
        target_objs: Sequence[bpy.types.Object],
        center: Vector,
        azim_deg: float,
        elev_deg: float,
        lens_mm: float = 58.0,
        fill_x: float = 0.78,
        fill_y: float = 0.76,
    ) -> float:
        bpy.context.view_layer.update()
        az = math.radians(azim_deg)
        el = math.radians(elev_deg)
        view_dir = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))).normalized()
        rot_q = (-view_dir).to_track_quat("-Z", "Y")
        cam_right = rot_q @ Vector((1, 0, 0))
        cam_up = rot_q @ Vector((0, 1, 0))
        aspect = RES_W / RES_H
        half_fov_x = math.atan((cam_data.sensor_width * 0.5) / lens_mm)
        half_fov_y = math.atan(math.tan(half_fov_x) / aspect)

        req_dist = 200.0
        for o in target_objs:
            if o.type != "MESH" or o.hide_render:
                continue
            mw = o.matrix_world
            for corner in o.bound_box:
                rel = (mw @ Vector(corner)) - center
                px = abs(rel.dot(cam_right))
                py = abs(rel.dot(cam_up))
                pz = rel.dot(view_dir)
                dx = px / (math.tan(half_fov_x) * fill_x) + pz
                dy = py / (math.tan(half_fov_y) * fill_y) + pz
                req_dist = max(req_dist, dx, dy)
        return req_dist

    # 所有参与动画的零件表
    ALL_ANIM_NAMES = [
        "P07_tpu_foot", "P07_tpu_foot_2", "P07_tpu_foot_3",
        "P01_base", "REF_rods_M6", "REF_filter", "ANIM_REF_filter_new",
        "P06_bayonet_lug", "P06_bayonet_lug_2", "P06_bayonet_lug_3",
        "P08_interlock_bracket", "REF_kw11_switch",
        "P02b_mesh_retainer", "ANIM_REF_steel_mesh_130",
        "P02_seal_bellmouth", "REF_fan_FLH175P",
        "P03_housing_vanes", "P09_wire_cover",
        "P04_grille_fairing_hub",
        "P05a_pod_base", "P10_module_tray",
        "P05b_pod_lid", "ANIM_LED_Ring", "P05c_knob_D6",
    ]
    objs = {n: bpy.data.objects[n] for n in ALL_ANIM_NAMES if n in bpy.data.objects}

    def reset_all_transforms():
        for o in objs.values():
            o.location = (0.0, 0.0, 0.0)
            o.rotation_euler = (0.0, 0.0, 0.0)
            o.scale = (1.0, 1.0, 1.0)
        objs["ANIM_REF_filter_new"].hide_render = True
        objs["ANIM_REF_filter_new"].hide_viewport = True
        objs["REF_filter"].hide_render = False
        objs["REF_filter"].hide_viewport = False
        assign_mat(objs["REF_filter"], mats["filter_new"])
        assign_mat(objs["ANIM_LED_Ring"], mats["led_on"])
        shadow_disc.location = (0.0, 0.0, 0.0)
        shadow_disc.hide_render = False

    # =========================================================================
    # 动画 1：anim_exploded_assembly（64 帧 @ 14 fps）
    # =========================================================================
    def render_anim1_exploded():
        out_dir = TMP_ROOT / "anim1_raw"
        out_dir.mkdir(parents=True, exist_ok=True)
        reset_all_transforms()

        # 爆炸展开各层 Z 位移（mm，严格按自下而上物理装配次序）
        explode_dz = {
            "P07_tpu_foot": -28.0,
            "P07_tpu_foot_2": -28.0,
            "P07_tpu_foot_3": -28.0,
            "P01_base": 0.0,
            "REF_rods_M6": 18.0,
            "REF_filter": 32.0,
            "P06_bayonet_lug": 92.0,
            "P06_bayonet_lug_2": 92.0,
            "P06_bayonet_lug_3": 92.0,
            "P08_interlock_bracket": 92.0,
            "REF_kw11_switch": 92.0,
            "P02b_mesh_retainer": 134.0,
            "ANIM_REF_steel_mesh_130": 139.0,
            "P02_seal_bellmouth": 176.0,
            "REF_fan_FLH175P": 236.0,
            "P03_housing_vanes": 342.0,
            "P09_wire_cover": 342.0,
            "P04_grille_fairing_hub": 468.0,
            "P05a_pod_base": 546.0,
            "P10_module_tray": 612.0,
            "P05b_pod_lid": 656.0,
            "ANIM_LED_Ring": 656.0,
            "P05c_knob_D6": 706.0,
        }
        # P09 燕尾盖板沿安装角 168.5° 向径向外侧滑出 50 mm
        ang_p09 = math.radians(d["wire_channel_angle_deg"])
        p09_slide_dir = Vector((math.cos(ang_p09), math.sin(ang_p09), 0.0))

        active_objs = [o for n, o in objs.items() if n != "ANIM_REF_filter_new"]

        # 预计算装配态与完全展开态的精准包围中心与距离（确保 0 裁边、视觉呼吸感极佳）
        def apply_explode(e: float):
            for name, dz in explode_dz.items():
                if name in objs:
                    objs[name].location = (0.0, 0.0, dz * e)
            if "P09_wire_cover" in objs:
                objs["P09_wire_cover"].location.x = p09_slide_dir.x * 52.0 * e
                objs["P09_wire_cover"].location.y = p09_slide_dir.y * 52.0 * e
            shadow_disc.location.z = -28.0 * e

        apply_explode(0.0)
        c_asm = Vector((0.0, 0.0, 0.5 * (d["z_p07_bot"] + d["z_knob_top"])))
        d_asm = compute_required_distance(active_objs, c_asm, azim_deg=-136.0, elev_deg=19.0, lens_mm=58.0, fill_x=0.72, fill_y=0.74)

        apply_explode(1.0)
        z_exp_min = d["z_p07_bot"] - 28.0
        z_exp_max = d["z_knob_top"] + 706.0
        c_exp = Vector((0.0, 0.0, 0.5 * (z_exp_min + z_exp_max)))
        d_exp = compute_required_distance(active_objs, c_exp, azim_deg=-135.0, elev_deg=13.5, lens_mm=58.0, fill_x=0.72, fill_y=0.76)

        total_frames = 64
        if preview_only:
            frame_indices = [0, 20, 38, 56]
        else:
            frame_indices = list(range(total_frames))

        meta_frames = {}
        t_start = time.time()
        for f in frame_indices:
            # 时间轴：
            # 0..9   : 装配态轻柔环绕（azim -143° -> -135°）
            # 10..29 : 平滑展开 0 -> 1
            # 30..47 : 完全展开定格（标注淡入/保持/淡出）
            # 48..63 : 平滑合拢 1 -> 0（azim -135° -> -143° 无缝衔接帧 0）
            if f <= 9:
                e = 0.0
                azim = lerp(-143.0, -135.0, smootherstep(f / 9.0))
                elev = 19.0
                stage = "ASSEMBLED"
                callout_alpha = 0.0
            elif f <= 29:
                u = smootherstep((f - 10) / 19.0)
                e = u
                azim = -135.0
                elev = lerp(19.0, 13.5, u)
                stage = "EXPLODING"
                callout_alpha = 0.0
            elif f <= 47:
                e = 1.0
                azim = -135.0
                elev = 13.5
                stage = "15-PART STACK"
                if f < 34:
                    callout_alpha = smootherstep((f - 30) / 4.0)
                elif f > 44:
                    callout_alpha = 1.0 - smootherstep((f - 44) / 3.0)
                else:
                    callout_alpha = 1.0
            else:
                u = smootherstep((f - 48) / 16.0)
                e = 1.0 - u
                azim = lerp(-135.0, -143.0, u)
                elev = lerp(13.5, 19.0, u)
                stage = "REASSEMBLING"
                callout_alpha = 0.0

            apply_explode(e)

            # 相机轻微向上 shift_y = +0.025，把模型完美落于标头(0..74px)与底条(636..675px)的视觉中心！
            center = c_asm.lerp(c_exp, e)
            dist = lerp(d_asm, d_exp, e)
            set_camera_orbit(center, azim_deg=azim, elev_deg=elev, dist=dist, lens_mm=58.0, shift_x=0.0, shift_y=0.022)

            # 灯光平滑跟随展开高度保持均匀立体塑形
            light_z_shift = center.z - c_asm.z
            lights["key"].location = Vector((180.0, -960.0, 680.0 + light_z_shift * 1.15))
            lights["fill"].location = Vector((-960.0, -280.0, 440.0 + light_z_shift))
            lights["rim"].location = Vector((620.0, 820.0, 680.0 + light_z_shift * 1.1))
            bpy.context.view_layer.update()

            # 计算展开态精确 3D -> 2D 锚点投影（左右边缘外扩方向）
            az_r = math.radians(azim)
            cam_right_xy = Vector((-math.sin(az_r), math.cos(az_r), 0.0)).normalized()
            anchors = {}
            if callout_alpha > 0.0 or f == 38:
                anchor_defs = {
                    # 右侧 4 条（自上而下）
                    "pod_stack": (Vector((0, 0, 240.0 + explode_dz["P05a_pod_base"] * e)) + cam_right_xy * 63.0, "right"),
                    "p03_vanes": (Vector((0, 0, 72.0 + explode_dz["P03_housing_vanes"] * e)) + cam_right_xy * 124.0, "right"),
                    "p02_mesh": (Vector((0, 0, -10.0 + explode_dz["P02_seal_bellmouth"] * e)) + cam_right_xy * 124.0, "right"),
                    "filter_base": (Vector((0, 0, -175.0 + explode_dz["REF_filter"] * e)) + cam_right_xy * 106.0, "right"),
                    # 左侧 3 条（自上而下）
                    "p04_grille": (Vector((0, 0, 165.0 + explode_dz["P04_grille_fairing_hub"] * e)) - cam_right_xy * 124.0, "left"),
                    "fan_wheel": (Vector((0, 0, 48.0 + explode_dz["REF_fan_FLH175P"] * e)) - cam_right_xy * 89.0, "left"),
                    "p06_interlock": (Vector((0, 0, -26.0 + explode_dz["P06_bayonet_lug"] * e)) - cam_right_xy * 118.0, "left"),
                }
                for key, (pt3d, side) in anchor_defs.items():
                    px, py = project_3d_to_px(pt3d)
                    anchors[key] = {"px": round(px, 1), "py": round(py, 1), "side": side}

            # 统计模型整体屏幕水平包络，确保标注绝不入侵模型
            xs_proj, ys_proj = [], []
            for o in active_objs:
                mw = o.matrix_world
                for corner in o.bound_box:
                    px, py = project_3d_to_px(mw @ Vector(corner))
                    xs_proj.append(px)
                    ys_proj.append(py)

            raw_path = out_dir / f"frame_{f:04d}.png"
            scene.render.filepath = str(raw_path)
            bpy.ops.render.render(write_still=True)

            meta_frames[str(f)] = {
                "frame": f,
                "total": total_frames,
                "stage": stage,
                "explode": round(e, 4),
                "callout_alpha": round(callout_alpha, 4),
                "anchors": anchors,
                "model_bbox_px": [round(min(xs_proj), 1), round(min(ys_proj), 1), round(max(xs_proj), 1), round(max(ys_proj), 1)],
            }
            if (f % 8 == 0) or preview_only:
                print(f"[anim1] frame {f:02d}/{total_frames-1} stage={stage:14s} bbox_y=[{min(ys_proj):.0f},{max(ys_proj):.0f}] elapsed={time.time()-t_start:.1f}s")

        meta_path = out_dir / "meta.json"
        meta_path.write_text(json.dumps({"anim": "exploded", "total_frames": total_frames, "frames": meta_frames}, indent=2, ensure_ascii=False))
        print(f"[anim1] Done rendering {len(frame_indices)} frames in {time.time()-t_start:.1f}s")

    # =========================================================================
    # 动画 2：anim_bayonet_swap（60 帧 @ 14 fps）
    # =========================================================================
    def render_anim2_bayonet():
        out_dir = TMP_ROOT / "anim2_raw"
        out_dir.mkdir(parents=True, exist_ok=True)
        reset_all_transforms()

        # 刚体联体机头（严格不含 REF_rods_M6, REF_filter, ANIM_REF_filter_new, P01_base, P07_tpu_foot*！）
        HEAD_NAMES = [
            "P02_seal_bellmouth",
            "P02b_mesh_retainer",
            "ANIM_REF_steel_mesh_130",
            "P03_housing_vanes",
            "P04_grille_fairing_hub",
            "P05a_pod_base",
            "P05b_pod_lid",
            "P05c_knob_D6",
            "ANIM_LED_Ring",
            "P06_bayonet_lug",
            "P06_bayonet_lug_2",
            "P06_bayonet_lug_3",
            "P08_interlock_bracket",
            "P09_wire_cover",
            "P10_module_tray",
            "REF_fan_FLH175P",
            "REF_kw11_switch",
        ]
        head_objs = [objs[n] for n in HEAD_NAMES if n in objs]
        old_filter = objs["REF_filter"]
        new_filter = objs["ANIM_REF_filter_new"]

        # 旧滤芯偏旧暗灰紫，新滤芯饱满清新米家紫
        assign_mat(old_filter, mats["filter_used"])
        assign_mat(new_filter, mats["filter_new"])

        # 机头抬升净空严格验算（100% 物理零穿模！）：
        #   丝杆顶 = -19.71 mm，滤芯底 = -305.92 mm，滤芯高 = 291.42 mm
        #   滤芯垂直抽出 +298 mm -> 滤芯底 = -7.92 mm (高于丝杆顶 +11.8 mm!), 滤芯顶 = +283.5 mm
        #   机头抬升 +364 mm -> P06 底面 = -42.5 + 364 = +321.5 mm (高于滤芯顶 +38.0 mm!)
        HEAD_LIFT_Z = 364.0
        FILTER_EXTRACT_Z = 298.0
        BAYONET_ROT_DEG = 20.0
        BAYONET_RAMP_MM = 2.0

        azim_cam = -134.0
        az_r = math.radians(azim_cam)
        cam_right_xy = Vector((-math.sin(az_r), math.cos(az_r), 0.0)).normalized()

        # 计算低位锁紧态 & 高位换芯态的相机参数（平稳推拉 + 低仰角清晰露出底部 Ø130 304 钢网！）
        all_static_plus_head = [objs[n] for n in ALL_ANIM_NAMES if n in objs and n != "ANIM_REF_filter_new"]

        # 低位态（锁紧 & 旋拧 20°）：饱满中近景
        c_low = Vector((0.0, 0.0, -20.0))
        d_low = compute_required_distance(all_static_plus_head, c_low, azim_deg=azim_cam, elev_deg=15.0, lens_mm=58.0, fill_x=0.72, fill_y=0.76)

        # 高位态（机头提起 +364mm & 换芯）：相机仰角柔和降至 -4.5° 微仰视，一眼清晰看穿机头底面 Ø130 304 钢网与 P02b 压环！
        for o in head_objs:
            o.location = (0.0, 0.0, HEAD_LIFT_Z)
        c_high = Vector((0.0, 0.0, 0.5 * (d["z_p07_bot"] + d["z_knob_top"] + HEAD_LIFT_Z)))
        d_high = compute_required_distance(all_static_plus_head, c_high, azim_deg=azim_cam, elev_deg=-4.5, lens_mm=58.0, fill_x=0.72, fill_y=0.76)
        for o in head_objs:
            o.location = (0.0, 0.0, 0.0)

        total_frames = 60
        if preview_only:
            frame_indices = [0, 14, 26, 34, 41, 56]
        else:
            frame_indices = list(range(total_frames))

        meta_frames = {}
        t_start = time.time()

        for f in frame_indices:
            # 默认状态
            head_rot_deg = 0.0
            head_dz = 0.0
            cam_zoom_t = 0.0
            led_on = True
            arrow_mode = "none"   # "unlock" | "lock" | "none"
            arrow_alpha = 0.0
            mesh_callout_alpha = 0.0
            kw11_callout_alpha = 0.0
            filter_tag = None     # None | ("used", px, py) | ("new", px, py)

            old_filter.hide_render = False
            old_filter.hide_viewport = False
            old_filter.location = (0.0, 0.0, 0.0)
            new_filter.hide_render = True
            new_filter.hide_viewport = True
            new_filter.location = (0.0, 0.0, 0.0)

            # 锁紧完成态后显示新紫芯（循环尾与帧 0 一致，因此帧 0..7 显示待换紫芯过渡极自然）
            if f <= 7:
                # 阶段 1：锁紧密封运行态
                stage_badge = "LOCKED · 1.58mm SEAL"
                stage_color = "green"
                sub_note = "KW11 CLOSED · 24V ON"
                head_rot_deg = 0.0
                head_dz = 0.0
                cam_zoom_t = 0.0
                led_on = True
            elif f <= 17:
                # 阶段 2：逆时针旋拧 20° 解锁，沿螺旋坡上升 2.0 mm，KW11 瞬间断电！
                u = smootherstep((f - 8) / 9.0)
                head_rot_deg = BAYONET_ROT_DEG * u     # +20° CCW（将 -20° 钥匙孔旋对 0° 丝杆！）
                head_dz = BAYONET_RAMP_MM * u          # +2.0 mm 释放海绵压缩
                cam_zoom_t = 0.0
                led_on = (u < 0.18)
                arrow_mode = "unlock"
                arrow_alpha = clamp(min((f - 8) / 2.0, (17.5 - f) / 2.0), 0.25, 1.0)
                kw11_callout_alpha = clamp((f - 9) / 2.5, 0.0, 1.0)
                stage_badge = "TWIST -20° · KW11 CUTS 24V"
                stage_color = "red"
                sub_note = "RAMP +2.0mm · POWER CUT <10ms"
            elif f <= 27:
                # 阶段 3：垂直向上平提机头脱离 3×M6×300 丝杆，亮出 Ø130 304 钢网底面！
                u = smootherstep((f - 18) / 9.0)
                head_rot_deg = BAYONET_ROT_DEG
                head_dz = lerp(BAYONET_RAMP_MM, HEAD_LIFT_Z, u)
                cam_zoom_t = u
                led_on = False
                mesh_callout_alpha = smootherstep((u - 0.35) / 0.45)
                stage_badge = "LIFT HEAD · STEEL MESH STAYS WITH HEAD"
                stage_color = "amber"
                sub_note = "Ø130 304 SS MESH LOCKED TO P02"
            elif f <= 41:
                # 阶段 4：物理零穿模换紫芯（旧芯垂直抽出丝杆笼再右滑出，新芯左滑入再垂直落回 P01 定位环）
                head_rot_deg = BAYONET_ROT_DEG
                head_dz = HEAD_LIFT_Z
                cam_zoom_t = 1.0
                led_on = False
                mesh_callout_alpha = 1.0
                stage_badge = "SWAP FILTER · MCR-FLG"
                stage_color = "purple"
                if f <= 34:
                    # 帧 28..34：旧芯先垂直抽出丝杆笼 (28..31.5)，再向右侧滑离 (31.5..34)
                    sub_note = "EXTRACT USED FILTER ABOVE M6 RODS"
                    t_old = (f - 28) / 6.0
                    if t_old <= 0.55:
                        uz = smootherstep(t_old / 0.55)
                        old_filter.location = (0.0, 0.0, FILTER_EXTRACT_Z * uz)
                    else:
                        ux = smootherstep((t_old - 0.55) / 0.45)
                        shift = cam_right_xy * (390.0 * ux)
                        old_filter.location = (shift.x, shift.y, FILTER_EXTRACT_Z)
                    filter_tag = ("USED", old_filter)
                else:
                    # 帧 35..41：新紫芯从左侧高空滑入丝杆笼正上方 (35..37.5)，再垂直落回 P01 底座定位环 (37.5..41)
                    sub_note = "DROP NEW FILTER INTO P01 SEAT"
                    old_filter.hide_render = True
                    old_filter.hide_viewport = True
                    new_filter.hide_render = False
                    new_filter.hide_viewport = False
                    t_new = (f - 35) / 6.0
                    if t_new <= 0.45:
                        ux = 1.0 - smootherstep(t_new / 0.45)
                        shift = -cam_right_xy * (390.0 * ux)
                        new_filter.location = (shift.x, shift.y, FILTER_EXTRACT_Z)
                    else:
                        uz = 1.0 - smootherstep((t_new - 0.45) / 0.55)
                        new_filter.location = (0.0, 0.0, FILTER_EXTRACT_Z * uz)
                    filter_tag = ("NEW", new_filter)
            elif f <= 51:
                # 阶段 5：机头垂直落下套回 3 根丝杆
                u = smootherstep((f - 42) / 9.0)
                head_rot_deg = BAYONET_ROT_DEG
                head_dz = lerp(HEAD_LIFT_Z, BAYONET_RAMP_MM, u)
                cam_zoom_t = 1.0 - u
                led_on = False
                mesh_callout_alpha = 1.0 - smootherstep(u / 0.35)
                old_filter.hide_render = True
                old_filter.hide_viewport = True
                new_filter.hide_render = False
                new_filter.hide_viewport = False
                new_filter.location = (0.0, 0.0, 0.0)
                stage_badge = "LOWER HEAD · ALIGN 3×M6 KEYHOLES"
                stage_color = "dark"
                sub_note = "KEYHOLE Ø16.4 CLEARS DIN 6923 NUT"
            else:
                # 阶段 6：顺时针旋紧 20° 同时下降 2.0 mm 压实海绵 1.58 mm (35%)，KW11 恢复通电！
                u = smootherstep((f - 52) / 7.0)
                head_rot_deg = BAYONET_ROT_DEG * (1.0 - u)
                head_dz = BAYONET_RAMP_MM * (1.0 - u)
                cam_zoom_t = 0.0
                led_on = (u >= 0.80)
                arrow_mode = "lock"
                arrow_alpha = clamp(min((f - 52) / 1.5, (59.5 - f) / 1.5), 0.25, 1.0)
                old_filter.hide_render = True
                old_filter.hide_viewport = True
                new_filter.hide_render = False
                new_filter.hide_viewport = False
                new_filter.location = (0.0, 0.0, 0.0)
                stage_badge = "LOCK +20° · 35% COMPRESSION"
                stage_color = "green"
                sub_note = "SEAL 1.58mm · KW11 CLOSED · 24V ON" if led_on else "CLOSING BAYONET · COMPRESSING SEAL 35%"

            # 施加刚体变换到机头全组（严格绕世界原点 Z 轴）
            head_rot_rad = math.radians(head_rot_deg)
            for o in head_objs:
                o.location = (0.0, 0.0, head_dz)
                o.rotation_euler = (0.0, 0.0, head_rot_rad)

            # LED 亮灭实时反馈 KW11 24V 硬件断电
            assign_mat(objs["ANIM_LED_Ring"], mats["led_on"] if led_on else mats["led_off"])

            # 相机平滑衔接（提机头后 -4.5° 微仰清晰展示机头底面 Ø130 304 钢网！）
            center = c_low.lerp(c_high, cam_zoom_t)
            dist = lerp(d_low, d_high, cam_zoom_t)
            elev = lerp(15.0, -4.5, cam_zoom_t)
            set_camera_orbit(center, azim_deg=azim_cam, elev_deg=elev, dist=dist, lens_mm=58.0, shift_x=0.0, shift_y=0.020)

            # 底部柔光在提机头时提亮并直照机头底面，确保 Ø130 304 钢网网格闪亮锐利
            lights["under"].data.energy = lerp(45.0, 260.0, cam_zoom_t)
            lights["under"].location = Vector((-280.0, -280.0, lerp(-180.0, 40.0, cam_zoom_t)))
            lights["key"].location = Vector((180.0, -960.0, 680.0 + head_dz * 0.65))
            bpy.context.view_layer.update()

            # 实时投影 3D 辅助图形坐标（弧形 20° 旋拧箭头、KW11 互锁锚点、底部钢网锚点）
            arc_pts_px = []
            if arrow_mode != "none":
                # 在机头卡口腰围 r = 148 mm, z = z_seal - 14 + head_dz 处沿镜头前侧采样真实 3D 圆弧
                z_arc = d["z_seal"] - 14.0 + head_dz
                r_arc = 146.0
                # 镜头在 azim=-134°，面向镜头的扇区为 -168° 到 -100°
                # 解锁(CCW +θ): 箭头方向从 -166° -> -102°（向右下方旋拧！）
                # 锁紧(CW  -θ): 箭头方向从 -102° -> -166°（向左回旋锁紧！）
                n_seg = 28
                a0, a1 = (-166.0, -102.0) if arrow_mode == "unlock" else (-102.0, -166.0)
                for k in range(n_seg + 1):
                    ang = math.radians(lerp(a0, a1, k / n_seg))
                    pt = Vector((r_arc * math.cos(ang), r_arc * math.sin(ang), z_arc))
                    px, py = project_3d_to_px(pt)
                    arc_pts_px.append([round(px, 1), round(py, 1)])

            # KW11 微动开关位置（原始 θ=180°, r=112, z=z_seal-8，随刚体机头旋转与升降）
            ang_kw = math.radians(180.0 + head_rot_deg)
            kw_pt = Vector((114.0 * math.cos(ang_kw), 114.0 * math.sin(ang_kw), d["z_seal"] - 8.0 + head_dz))
            kw_px = project_3d_to_px(kw_pt)

            # 底部 Ø130 304 钢网网格正中心位置（精准落在大窗口中央亮银钢网区域，不压前景 P06 卡口）
            mesh_pt = Vector((0.0, 0.0, d["z_seal"] + 1.8 + head_dz)) - cam_right_xy * 6.0
            mesh_px = project_3d_to_px(mesh_pt)

            # 滤芯标签投影点（仅在换芯阶段显示极简 USED / NEW 标签）
            filter_tag_px = None
            if filter_tag is not None:
                tag_lbl, flt_obj = filter_tag
                f_mid_z = 0.5 * (d["z_filter_bot"] + d["z_filter_top"]) + flt_obj.location.z
                f_pt = Vector((flt_obj.location.x, flt_obj.location.y, f_mid_z))
                fx, fy = project_3d_to_px(f_pt)
                if 70 < fx < RES_W - 70 and 95 < fy < RES_H - 60:
                    filter_tag_px = {"label": tag_lbl, "px": round(fx, 1), "py": round(fy, 1)}

            # 记录主机头+底座静态水平包络（故意排除滑出画面的滤芯，防止右侧引线被推出裁边！）
            xs_proj, ys_proj = [], []
            for o in head_objs + [objs["P01_base"], objs["REF_rods_M6"]]:
                if o.hide_render:
                    continue
                mw = o.matrix_world
                for corner in o.bound_box:
                    px, py = project_3d_to_px(mw @ Vector(corner))
                    xs_proj.append(px)
                    ys_proj.append(py)

            raw_path = out_dir / f"frame_{f:04d}.png"
            scene.render.filepath = str(raw_path)
            bpy.ops.render.render(write_still=True)

            meta_frames[str(f)] = {
                "frame": f,
                "total": total_frames,
                "stage_badge": stage_badge,
                "stage_color": stage_color,
                "sub_note": sub_note,
                "head_rot_deg": round(head_rot_deg, 2),
                "head_dz": round(head_dz, 1),
                "led_on": led_on,
                "arrow_mode": arrow_mode,
                "arrow_alpha": round(arrow_alpha, 3),
                "arc_pts_px": arc_pts_px,
                "kw11_px": [round(kw_px[0], 1), round(kw_px[1], 1)],
                "kw11_callout_alpha": round(kw11_callout_alpha, 3),
                "mesh_px": [round(mesh_px[0], 1), round(mesh_px[1], 1)],
                "mesh_callout_alpha": round(mesh_callout_alpha, 3),
                "filter_tag_px": filter_tag_px,
                "model_bbox_px": [round(min(xs_proj), 1), round(min(ys_proj), 1), round(max(xs_proj), 1), round(max(ys_proj), 1)],
            }
            if (f % 8 == 0) or preview_only:
                print(f"[anim2] frame {f:02d}/{total_frames-1} rot={head_rot_deg:4.1f}° dz={head_dz:5.1f}mm bbox_y=[{min(ys_proj):.0f},{max(ys_proj):.0f}] elapsed={time.time()-t_start:.1f}s")

        meta_path = out_dir / "meta.json"
        meta_path.write_text(json.dumps({"anim": "bayonet", "total_frames": total_frames, "frames": meta_frames}, indent=2, ensure_ascii=False))
        print(f"[anim2] Done rendering {len(frame_indices)} frames in {time.time()-t_start:.1f}s")

    # 执行所选动画渲染
    if only_anim in (None, "exploded"):
        render_anim1_exploded()
        gc.collect()
    if only_anim in (None, "bayonet"):
        render_anim2_bayonet()
        gc.collect()

    # 调起外部 uv + Pillow 完成 2× 超采样德味 DIN 标头/引线合成与 ffmpeg 两遍调色板压制
    cmd = [
        "uv", "run", "--with", "pillow", "python3", str(Path(__file__).resolve()),
        "--composite-only",
    ]
    if preview_only:
        cmd.append("--preview-only")
    if only_anim:
        cmd.extend(["--only", only_anim])
    if keep_tmp:
        cmd.append("--keep-tmp")
    print("[pipeline] Launching Pillow composite + ffmpeg GIF encoder:", " ".join(cmd))
    subprocess.run(cmd, check=True)


# =============================================================================
# PART 2: 2× 超采样德味 DIN 工程图形合成与 ffmpeg 高清调色板编码（Pillow）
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


def _draw_header_and_progress(
    draw,
    S: int,
    title_top: str,
    title_sub: str,
    badge_text: str,
    badge_rgb: Tuple[int, int, int],
    progress: float,
    footer_left: str,
    footer_right: str,
    fonts: dict,
):
    """在 2× 超采样画布上绘制极克制德味 Braun / DIN 标头、细水平分割线、状态徽章与底部进度条。"""
    W, H = RES_W * S, RES_H * S
    pad_x = 28 * S

    # 左上极简工程标头：主标（DIN）+ 细副标（等宽/DIN）
    draw.text((pad_x, 16 * S), title_top, fill=_rgba(INK_DARK), font=fonts["din_title"])
    draw.text((pad_x, 42 * S), title_sub, fill=_rgba(INK_MID), font=fonts["mono_sub"])

    # 右上角实时状态微徽章（细边框 + 实心 5px 信号点 + 等宽大写状态字）
    b_font = fonts["mono_badge"]
    tb = draw.textbbox((0, 0), badge_text, font=b_font)
    tw = tb[2] - tb[0]
    th = tb[3] - tb[1]
    dot_r = 3.5 * S
    pill_pad_x = 11 * S
    pill_h = 26 * S
    pill_w = tw + pill_pad_x * 2 + 12 * S
    px1 = W - pad_x
    px0 = px1 - pill_w
    py0 = 20 * S
    py1 = py0 + pill_h

    # 极淡底色 + 1px 细边框（Braun 仪器面板风）
    bg_tint = (
        int(BG_HEX[0] * 0.90 + badge_rgb[0] * 0.10),
        int(BG_HEX[1] * 0.90 + badge_rgb[1] * 0.10),
        int(BG_HEX[2] * 0.90 + badge_rgb[2] * 0.10),
    )
    draw.rounded_rectangle([px0, py0, px1, py1], radius=3 * S, fill=_rgba(bg_tint, 0.96), outline=_rgba(badge_rgb, 0.55), width=max(1, S))
    dot_cx = px0 + pill_pad_x + dot_r
    dot_cy = 0.5 * (py0 + py1)
    draw.ellipse([dot_cx - dot_r, dot_cy - dot_r, dot_cx + dot_r, dot_cy + dot_r], fill=_rgba(badge_rgb))
    draw.text((dot_cx + dot_r + 7 * S, py0 + (pill_h - th) * 0.5 - 1 * S), badge_text, fill=_rgba(badge_rgb if badge_rgb != INK_DARK else INK_DARK), font=b_font)

    # 顶部细水平分割线
    y_rule_top = 66 * S
    draw.line([(pad_x, y_rule_top), (W - pad_x, y_rule_top)], fill=_rgba(RULE_GRAY), width=max(1, S))

    # 底部细水平轨道进度条 + 极简工程参数脚注
    y_prog = H - 28 * S
    bar_x0 = pad_x
    bar_x1 = W - pad_x
    draw.line([(bar_x0, y_prog), (bar_x1, y_prog)], fill=_rgba(RULE_GRAY), width=max(1, int(1.5 * S)))
    prog_x = bar_x0 + (bar_x1 - bar_x0) * clamp(progress, 0.0, 1.0)
    draw.line([(bar_x0, y_prog), (prog_x, y_prog)], fill=_rgba(badge_rgb), width=max(2, int(2.2 * S)))
    # 进度指示小竖刻度
    draw.line([(prog_x, y_prog - 3 * S), (prog_x, y_prog + 3 * S)], fill=_rgba(badge_rgb), width=max(2, int(1.5 * S)))

    # 底部脚注（左/右对齐）
    draw.text((pad_x, H - 20 * S), footer_left, fill=_rgba(INK_FAINT), font=fonts["mono_foot"])
    fb = draw.textbbox((0, 0), footer_right, font=fonts["mono_foot"])
    draw.text((W - pad_x - (fb[2] - fb[0]), H - 20 * S), footer_right, fill=_rgba(INK_FAINT), font=fonts["mono_foot"])


def _resolve_vertical_slots(items: List[dict], y_min: float, y_max: float, min_gap: float) -> List[dict]:
    """按目标锚点 Y 从小到大排序，并迭代求解保证所有标签严格 >= min_gap、0 重叠。"""
    if not items:
        return items
    items = sorted(items, key=lambda it: it["anchor_y"])
    ys = [clamp(it["anchor_y"], y_min, y_max) for it in items]
    n = len(ys)
    for _ in range(12):
        # 向下推开碰撞
        for i in range(1, n):
            if ys[i] - ys[i - 1] < min_gap:
                mid = 0.5 * (ys[i] + ys[i - 1])
                ys[i - 1] = mid - 0.5 * min_gap
                ys[i] = mid + 0.5 * min_gap
        # 拉回上下边界
        if ys[0] < y_min:
            shift = y_min - ys[0]
            ys = [y + shift for y in ys]
        if ys[-1] > y_max:
            shift = ys[-1] - y_max
            ys = [y - shift for y in ys]
        # 再次自底向上推开防边界压缩碰撞
        for i in range(n - 2, -1, -1):
            if ys[i + 1] - ys[i] < min_gap:
                ys[i] = ys[i + 1] - min_gap
    for it, y in zip(items, ys):
        it["label_y"] = y
    return items


def _draw_callout_leader(
    draw,
    S: int,
    anchor_x: float,
    anchor_y: float,
    label_y: float,
    side: str,
    code_text: str,
    desc_text: str,
    alpha: float,
    fonts: dict,
    accent_rgb: Tuple[int, int, int] = LEADER_GRAY,
    text_edge_left: float = 285.0,
    text_edge_right: float = 615.0,
):
    """绘制极细德味 DIN 折线引线 + 实心锚点 + 代码/中文双行精炼说明。"""
    if alpha <= 0.01:
        return
    ax, ay = anchor_x * S, anchor_y * S
    ly = label_y * S

    line_col = _rgba(accent_rgb, 0.85 * alpha)
    code_col = _rgba(INK_DARK if accent_rgb == LEADER_GRAY else accent_rgb, alpha)
    desc_col = _rgba(INK_MID, alpha)

    if side == "left":
        tx_edge = text_edge_left * S
        elbow_x = (text_edge_left + 34.0) * S
        # 折线：文字末端 → 水平段 → 斜段到模型锚点
        draw.line([(tx_edge + 6 * S, ly), (elbow_x, ly), (ax, ay)], fill=line_col, width=max(1, int(1.1 * S)), joint="curve")
        # 右对齐代码与中文描述（严格留在模型左侧安全区）
        cb = draw.textbbox((0, 0), code_text, font=fonts["din_code"])
        db = draw.textbbox((0, 0), desc_text, font=fonts["cjk_desc"])
        cw = cb[2] - cb[0]
        dw = db[2] - db[0]
        draw.text((tx_edge - cw, ly - 15 * S), code_text, fill=code_col, font=fonts["din_code"])
        draw.text((tx_edge - dw, ly + 2 * S), desc_text, fill=desc_col, font=fonts["cjk_desc"])
    else:
        tx_edge = text_edge_right * S
        elbow_x = (text_edge_right - 34.0) * S
        draw.line([(ax, ay), (elbow_x, ly), (tx_edge - 6 * S, ly)], fill=line_col, width=max(1, int(1.1 * S)), joint="curve")
        draw.text((tx_edge, ly - 15 * S), code_text, fill=code_col, font=fonts["din_code"])
        draw.text((tx_edge, ly + 2 * S), desc_text, fill=desc_col, font=fonts["cjk_desc"])

    # 锚点精巧双环圆点（外浅纸白描边 + 内深实心点，落在深浅模型边缘都锐利清晰）
    r_o = 3.8 * S
    r_i = 2.4 * S
    draw.ellipse([ax - r_o, ay - r_o, ax + r_o, ay + r_o], fill=_rgba(BG_HEX, 0.92 * alpha))
    draw.ellipse([ax - r_i, ay - r_i, ax + r_i, ay + r_i], fill=_rgba(accent_rgb, alpha))


def _draw_perspective_arc_arrow(
    draw,
    S: int,
    arc_pts_px: List[List[float]],
    color_rgb: Tuple[int, int, int],
    alpha: float,
    label_text: str,
    fonts: dict,
):
    """基于 3D 真实圆柱圆弧投影点绘制 Braun 信号红/墨绿透视旋拧弧形箭头 + 角度微标签。"""
    if alpha <= 0.02 or len(arc_pts_px) < 4:
        return
    pts = [(p[0] * S, p[1] * S) for p in arc_pts_px]

    # 先画一层极细浅底轮廓提亮对比度（跨越深炭与紫芯边界时依然锋利！）
    draw.line(pts, fill=_rgba(BG_HEX, 0.72 * alpha), width=int(5.2 * S), joint="curve")
    draw.line(pts, fill=_rgba(color_rgb, alpha), width=int(2.6 * S), joint="curve")

    # 末端锐利三角形箭头
    p_end = pts[-1]
    p_prev = pts[-3]
    dx = p_end[0] - p_prev[0]
    dy = p_end[1] - p_prev[1]
    L = max(1e-5, math.hypot(dx, dy))
    tx, ty = dx / L, dy / L
    nx, ny = -ty, tx
    head_len = 13.0 * S
    head_w = 5.8 * S
    tip = (p_end[0] + tx * 4.0 * S, p_end[1] + ty * 4.0 * S)
    left_v = (tip[0] - tx * head_len + nx * head_w, tip[1] - ty * head_len + ny * head_w)
    right_v = (tip[0] - tx * head_len - nx * head_w, tip[1] - ty * head_len - ny * head_w)
    draw.polygon([tip, left_v, right_v], fill=_rgba(color_rgb, alpha))

    # 弧线下缘居中精致小胶囊标（如 "↺ -20° UNLOCK" / "↻ +20° LOCK"）
    mid_pt = pts[len(pts) // 2]
    tb = draw.textbbox((0, 0), label_text, font=fonts["din_arrow"])
    tw, th = tb[2] - tb[0], tb[3] - tb[1]
    lx = mid_pt[0] - tw * 0.5
    ly = mid_pt[1] + 10 * S
    pad = 7 * S
    draw.rounded_rectangle(
        [lx - pad, ly - 3 * S, lx + tw + pad, ly + th + 5 * S],
        radius=3 * S,
        fill=_rgba(BG_HEX, 0.94 * alpha),
        outline=_rgba(color_rgb, 0.85 * alpha),
        width=max(1, S),
    )
    draw.text((lx, ly), label_text, fill=_rgba(color_rgb, alpha), font=fonts["din_arrow"])


def _encode_gif_ffmpeg(frames_dir: Path, out_gif: Path, fps: int = FPS):
    """使用 ffmpeg 两遍调色板（stats_mode=diff + bayer_scale=3）压制高清小体积 GIF，并校验 <= 4.5 MB。"""
    RENDERS_DIR.mkdir(parents=True, exist_ok=True)
    palette_png = frames_dir / "palette.png"

    for max_colors in (192, 160, 128, 96):
        subprocess.run(
            [
                "ffmpeg", "-y", "-loglevel", "error",
                "-framerate", str(fps),
                "-i", str(frames_dir / "frame_%04d.png"),
                "-vf", f"palettegen=max_colors={max_colors}:stats_mode=diff:reserve_transparent=0",
                str(palette_png),
            ],
            check=True,
        )
        subprocess.run(
            [
                "ffmpeg", "-y", "-loglevel", "error",
                "-framerate", str(fps),
                "-i", str(frames_dir / "frame_%04d.png"),
                "-i", str(palette_png),
                "-lavfi", "paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle",
                "-loop", "0",
                str(out_gif),
            ],
            check=True,
        )
        sz = out_gif.stat().st_size
        print(f"[ffmpeg] {out_gif.name} (max_colors={max_colors}): {sz / (1024*1024):.2f} MB")
        if sz <= MAX_GIF_BYTES:
            return
    raise RuntimeError(f"GIF {out_gif} exceeded 4.5 MB even at 96 colors ({out_gif.stat().st_size} bytes)")


def run_composite_pipeline(
    preview_only: bool = False,
    only_anim: Optional[str] = None,
    keep_tmp: bool = False,
):
    from PIL import Image, ImageDraw

    S = 2  # 2× 超采样抗锯齿绘制倍数
    fonts = {
        "din_title": _pick_font(FONT_DIN_CANDIDATES, 21 * S),
        "mono_sub": _pick_font(FONT_MONO_CANDIDATES, 11 * S),
        "mono_badge": _pick_font(FONT_MONO_CANDIDATES, 11 * S),
        "mono_foot": _pick_font(FONT_MONO_CANDIDATES, 10 * S),
        "din_code": _pick_font(FONT_DIN_CANDIDATES, 13 * S),
        "cjk_desc": _pick_font(FONT_CJK_CANDIDATES, 12 * S),
        "din_arrow": _pick_font(FONT_MONO_CANDIDATES, 12 * S, index=1),
        "mono_code_bold": _pick_font(FONT_MONO_CANDIDATES, 12 * S, index=1),
    }

    # 硬核字形防豆腐块自检：确保所有即将渲染到 DIN / Menlo / PingFang 的字符 100% 有真实字形
    def assert_glyphs(font, text: str, label: str):
        m_miss = font.getmask("\u0378")
        miss_list = list(m_miss)
        for ch in set(text):
            if ch.isspace():
                continue
            m = font.getmask(ch)
            if m.size == m_miss.size and list(m) == miss_list:
                raise ValueError(f"Missing glyph {ch!r} (U+{ord(ch):04X}) in font for {label}: {text!r}")

    preview_dir = TMP_ROOT / "preview"
    if preview_only:
        preview_dir.mkdir(parents=True, exist_ok=True)

    # -------------------------------------------------------------------------
    # 合成动图 1：anim_exploded_assembly
    # -------------------------------------------------------------------------
    def composite_anim1():
        raw_dir = TMP_ROOT / "anim1_raw"
        comp_dir = TMP_ROOT / "anim1_comp"
        comp_dir.mkdir(parents=True, exist_ok=True)
        meta = json.loads((raw_dir / "meta.json").read_text())

        # 7 条德味精简双语结构标注（DIN 仅用实测原生字形 / • — ° Ø ×，绝对零豆腐块！）
        CALLOUT_SPECS = {
            "pod_stack":     ("P05a/b/c + P10",      "双件开盖电控仓 · 顶落托盘"),
            "p04_grille":    ("P04  /  24° GRILLE",  "24° 格栅 + 6 下筋电机吊座"),
            "p03_vanes":     ("P03 + P09",           "4mm 壳体 · 15 Wiesner 导叶 · 侧滑盖板"),
            "fan_wheel":     ("FLH175P-A2",          "Ø176 后倾离心叶轮 (24V PWM)"),
            "p02_mesh":      ("P02 + P02b",          "集流器 + Ø130 304 防手指钢网"),
            "p06_interlock": ("P06 ×3 + P08/KW11",   "20° 弹性卡口 + 24V 硬件互锁"),
            "filter_base":   ("MCR-FLG + P01/P07",   "紫芯 · 3×M6×300 丝杆 · TPU 底座"),
        }
        assert_glyphs(fonts["din_title"], "OPEN-COMPACT-500  /  v5.2", "anim1_title")
        for k, (ct, dt) in CALLOUT_SPECS.items():
            assert_glyphs(fonts["din_code"], ct, f"anim1_code_{k}")
            assert_glyphs(fonts["cjk_desc"], dt, f"anim1_desc_{k}")

        stage_colors = {
            "ASSEMBLED": INK_DARK,
            "EXPLODING": BRAUN_AMBER,
            "15-PART STACK": BRAUN_AMBER,
            "REASSEMBLING": INK_DARK,
        }

        # 预先基于完全展开帧 (f=38) 计算稳定不变的标注槽位，杜绝帧间抖动！
        ref_f = meta["frames"].get("38") or next(
            (v for v in meta["frames"].values() if v.get("anchors")), None
        )
        resolved_callouts = []
        if ref_f and ref_f.get("anchors"):
            left_items, right_items = [], []
            for key, (code_txt, desc_txt) in CALLOUT_SPECS.items():
                anc = ref_f["anchors"].get(key)
                if not anc:
                    continue
                item = {
                    "key": key,
                    "code": code_txt,
                    "desc": desc_txt,
                    "anchor_x": anc["px"],
                    "anchor_y": anc["py"],
                    "side": anc["side"],
                }
                (left_items if anc["side"] == "left" else right_items).append(item)
            left_items = _resolve_vertical_slots(left_items, y_min=145.0, y_max=555.0, min_gap=86.0)
            right_items = _resolve_vertical_slots(right_items, y_min=112.0, y_max=580.0, min_gap=82.0)
            resolved_callouts = left_items + right_items

        for f_str, fm in sorted(meta["frames"].items(), key=lambda kv: int(kv[0])):
            f = int(f_str)
            raw_img = Image.open(raw_dir / f"frame_{f:04d}.png").convert("RGBA")
            canvas = Image.new("RGBA", (RES_W, RES_H), (*BG_HEX, 255))
            canvas.alpha_composite(raw_img)

            # 2× 超采样绘制矢量层
            ov = Image.new("RGBA", (RES_W * S, RES_H * S), (0, 0, 0, 0))
            draw = ImageDraw.Draw(ov)

            stage = fm["stage"]
            badge_rgb = stage_colors.get(stage, INK_DARK)
            progress = f / max(1, meta["total_frames"] - 1)
            _draw_header_and_progress(
                draw, S,
                title_top="OPEN-COMPACT-500  /  v5.2",
                title_sub="MODULAR EXPLODED ARCHITECTURE (15 SUPPORT-FREE PARTS)",
                badge_text=stage,
                badge_rgb=badge_rgb,
                progress=progress,
                footer_left="Ø246 × 601 mm · BAMBU A1 256×256 BED COMPATIBLE",
                footer_right=f"EXPLODE {int(round(fm['explode']*100)):3d}%  |  {f+1:02d}/{meta['total_frames']:02d}",
                fonts=fonts,
            )

            cal_a = float(fm.get("callout_alpha", 0.0))
            if cal_a > 0.01 and resolved_callouts:
                # 依据当前帧模型左右边界自适应外移文字边界，保证绝对不碰模型！
                bx0, _, bx1, _ = fm["model_bbox_px"]
                edge_l = min(296.0, bx0 - 52.0)
                edge_r = max(604.0, bx1 + 52.0)
                for it in resolved_callouts:
                    _draw_callout_leader(
                        draw, S,
                        anchor_x=it["anchor_x"],
                        anchor_y=it["anchor_y"],
                        label_y=it["label_y"],
                        side=it["side"],
                        code_text=it["code"],
                        desc_text=it["desc"],
                        alpha=cal_a,
                        fonts=fonts,
                        accent_rgb=LEADER_GRAY,
                        text_edge_left=edge_l,
                        text_edge_right=edge_r,
                    )

            ov_ds = ov.resize((RES_W, RES_H), Image.Resampling.LANCZOS)
            canvas.alpha_composite(ov_ds)
            out_rgb = canvas.convert("RGB")
            out_rgb.save(comp_dir / f"frame_{f:04d}.png")
            if preview_only:
                out_rgb.save(preview_dir / f"anim1_f{f:02d}.png")

        if not preview_only:
            _encode_gif_ffmpeg(comp_dir, RENDERS_DIR / "anim_exploded_assembly.gif", fps=FPS)

    # -------------------------------------------------------------------------
    # 合成动图 2：anim_bayonet_swap
    # -------------------------------------------------------------------------
    def composite_anim2():
        raw_dir = TMP_ROOT / "anim2_raw"
        comp_dir = TMP_ROOT / "anim2_comp"
        comp_dir.mkdir(parents=True, exist_ok=True)
        meta = json.loads((raw_dir / "meta.json").read_text())

        color_map = {
            "green": BRAUN_GREEN,
            "red": BRAUN_RED,
            "amber": BRAUN_AMBER,
            "purple": PURPLE_ACCENT,
            "dark": INK_DARK,
        }

        for f_str, fm in sorted(meta["frames"].items(), key=lambda kv: int(kv[0])):
            f = int(f_str)
            raw_img = Image.open(raw_dir / f"frame_{f:04d}.png").convert("RGBA")
            canvas = Image.new("RGBA", (RES_W, RES_H), (*BG_HEX, 255))
            canvas.alpha_composite(raw_img)

            ov = Image.new("RGBA", (RES_W * S, RES_H * S), (0, 0, 0, 0))
            draw = ImageDraw.Draw(ov)

            badge_rgb = color_map.get(fm["stage_color"], INK_DARK)
            progress = f / max(1, meta["total_frames"] - 1)
            pwr_str = "24V: ON " if fm["led_on"] else "24V: OFF"
            _draw_header_and_progress(
                draw, S,
                title_top="10-SECOND BAYONET FILTER SWAP",
                title_sub="INTRINSIC SAFETY INTERLOCK · 3×M6×300 STAINLESS POSTS",
                badge_text=fm["stage_badge"],
                badge_rgb=badge_rgb,
                progress=progress,
                footer_left=fm["sub_note"],
                footer_right=f"ROT {fm['head_rot_deg']:4.1f}°  ·  Z +{fm['head_dz']:5.1f}mm  ·  {pwr_str}",
                fonts=fonts,
            )

            bx0, _, bx1, _ = fm["model_bbox_px"]

            # 1. 透视 3D 弧形旋拧箭头（Menlo Bold 原生 100% 支持 ↺/↻/·，零豆腐块！）
            if fm["arrow_mode"] == "unlock" and fm["arrow_alpha"] > 0.02:
                lbl_u = "↺ -20° UNLOCK · +2.0mm RAMP"
                assert_glyphs(fonts["din_arrow"], lbl_u, "anim2_unlock_arrow")
                _draw_perspective_arc_arrow(
                    draw, S, fm["arc_pts_px"], BRAUN_RED, fm["arrow_alpha"],
                    lbl_u, fonts,
                )
            elif fm["arrow_mode"] == "lock" and fm["arrow_alpha"] > 0.02:
                lbl_l = "↻ +20° LOCK · 1.58mm SEAL (35%)"
                assert_glyphs(fonts["din_arrow"], lbl_l, "anim2_lock_arrow")
                _draw_perspective_arc_arrow(
                    draw, S, fm["arc_pts_px"], BRAUN_GREEN, fm["arrow_alpha"],
                    lbl_l, fonts,
                )

            # 2. KW11 硬件断电醒目小引线（Menlo Bold 渲染 KW11 → 24V OFF，零豆腐块！）
            kw_a = float(fm.get("kw11_callout_alpha", 0.0))
            if kw_a > 0.02:
                kx, ky = fm["kw11_px"]
                edge_l = min(286.0, bx0 - 44.0)
                fonts_kw = dict(fonts, din_code=fonts["mono_code_bold"])
                assert_glyphs(fonts_kw["din_code"], "KW11 → 24V OFF", "anim2_kw11")
                _draw_callout_leader(
                    draw, S,
                    anchor_x=kx,
                    anchor_y=ky,
                    label_y=clamp(ky - 16.0, 120.0, 480.0),
                    side="left",
                    code_text="KW11 → 24V OFF",
                    desc_text="机械微动开关毫秒切断风机电源",
                    alpha=kw_a,
                    fonts=fonts_kw,
                    accent_rgb=BRAUN_RED,
                    text_edge_left=edge_l,
                )

            # 3. 提机头与换芯期间，右侧清晰引出底部刚性锁住的 Ø130 304 钢网（严格锁在画布安全区内永不裁边！）
            m_a = float(fm.get("mesh_callout_alpha", 0.0))
            if m_a > 0.02:
                mx, my = fm["mesh_px"]
                edge_r = clamp(max(600.0, bx1 + 42.0), 590.0, 622.0)
                assert_glyphs(fonts["din_code"], "Ø130 304 STEEL MESH", "anim2_mesh")
                _draw_callout_leader(
                    draw, S,
                    anchor_x=mx,
                    anchor_y=my,
                    label_y=clamp(my + 6.0, 140.0, 320.0),
                    side="right",
                    code_text="Ø130 304 STEEL MESH",
                    desc_text="刚性锁于 P02 机头底面 · 永不露叶轮",
                    alpha=m_a,
                    fonts=fonts,
                    accent_rgb=BRAUN_AMBER,
                    text_edge_right=edge_r,
                )

            # 4. 换芯阶段极简 USED / NEW 胶囊徽标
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
                    radius=3 * S,
                    fill=_rgba(BG_HEX, 0.90),
                    outline=_rgba(tcol, 0.85),
                    width=max(1, S),
                )
                draw.text((fx - tw * 0.5, fy - th * 0.5 - 1 * S), lbl, fill=_rgba(tcol), font=fonts["mono_badge"])

            ov_ds = ov.resize((RES_W, RES_H), Image.Resampling.LANCZOS)
            canvas.alpha_composite(ov_ds)
            out_rgb = canvas.convert("RGB")
            out_rgb.save(comp_dir / f"frame_{f:04d}.png")
            if preview_only:
                out_rgb.save(preview_dir / f"anim2_f{f:02d}.png")

        if not preview_only:
            _encode_gif_ffmpeg(comp_dir, RENDERS_DIR / "anim_bayonet_swap.gif", fps=FPS)

    if only_anim in (None, "exploded"):
        composite_anim1()
    if only_anim in (None, "bayonet"):
        composite_anim2()

    if not preview_only and not keep_tmp:
        shutil.rmtree(TMP_ROOT, ignore_errors=True)
        print(f"[cleanup] Removed temporary frames directory {TMP_ROOT}")


# =============================================================================
# CLI 入口（自动区分 Blender 渲染模式与 Pillow 合成模式）
# =============================================================================

def main():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    elif "bpy" in sys.modules:
        argv = []
    else:
        argv = argv[1:]

    parser = argparse.ArgumentParser(description="Render 3D industrial animations for OPEN-COMPACT-500")
    parser.add_argument("--preview-only", action="store_true", help="Render & composite key preview frames only")
    parser.add_argument("--composite-only", action="store_true", help="Run Pillow overlay & ffmpeg encoding only")
    parser.add_argument("--only", choices=("exploded", "bayonet"), default=None, help="Run only one animation")
    parser.add_argument("--keep-tmp", action="store_true", help="Keep /tmp/purifier_anim_frames after encoding")
    args = parser.parse_args(argv)

    if args.composite_only:
        run_composite_pipeline(preview_only=args.preview_only, only_anim=args.only, keep_tmp=args.keep_tmp)
    else:
        run_blender_pipeline(preview_only=args.preview_only, only_anim=args.only, keep_tmp=args.keep_tmp)


if __name__ == "__main__":
    main()
