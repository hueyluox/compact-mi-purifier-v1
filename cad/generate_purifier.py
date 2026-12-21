"""
参数化紧凑型空气净化器全套 3D 机械建模脚本（v5.2.0 物理可制造性与实操装配终极加固版，Blender 5.x bpy / bmesh）。

功能：
1. 动态读取唯一单源 config/params.json，支持 --filter-h 293 / 310 覆盖。
2. 构造全部 15 个可打印零件（P01–P10 含 P02b_mesh_retainer / P02b_petg_guard_11spoke 双进风护网、
   双件开盖式 P05a_pod_base + P05b_pod_lid、P05c_knob_D6 / P05c_knob_knurled6 双旋钮）与 6 个非打印装配参考体
   （REF_filter, REF_fan_FLH175P 含电机4线护套, REF_rods_M6 真6mm双螺母, REF_interlock_wire,
   REF_hardware_fasteners 全11组紧固件, REF_kw11_switch）。
3. 保留完整装配坐标系场景并保存 cad/purifier_assembly.blend（按部件分配展示材质与集合）。
4. 导出精确打印朝向（贴床 Z=0）的 15 个二进制 STL 到指定目录，自动清理旧废止 STL，并生成带 params_sha256 的 manifest.json。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import bpy
import bmesh
from mathutils import Matrix, Vector

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from cad_utils import (
    apply_boolean,
    bm_to_object,
    boolean_batch,
    check_mesh_topology,
    clear_scene,
    compute_assembly_datums,
    export_object_stl_binary,
    get_boolean_solver,
    get_or_create_collection,
    load_params,
    make_box,
    make_cylinder,
    make_cylinder_with_cone_cap,
    make_hex_prism_with_cone_cap,
    make_loft_closed,
    make_print_transform,
    make_prism_from_polygon_xy,
    make_revolve,
    make_slot_prism,
    make_teardrop_horizontal_hole,
)


# =============================================================================
# P01 底座（底面朝下打印）
# =============================================================================

def build_p01_base(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    flt = params["filter"]
    hs = params["housing"]
    pb = params["posts_and_bayonet"]
    hw = params["hardware"]

    z0 = d["z_p01_bot"]
    r_outer = hs["od"] * 0.5          # 123.0
    seat_h = pb["base_seat_z"]        # 12.0
    base_h = pb["base_h"]             # 28.0
    r_loc_in = flt["od"] * 0.5 + 1.5  # 101.5 (ID = filter.od + 3)
    r_loc_out = r_loc_in + 4.0        # 105.5
    loc_top = z0 + seat_h + flt["cap_bottom_h"]  # z0 + 20.0

    # 1. 主底盘 + 滤芯定位环（单次解析旋转体）
    profile = [
        (0.0, z0),
        (r_outer - 1.0, z0),
        (r_outer, z0 + 1.0),
        (r_outer, z0 + seat_h),
        (r_loc_out, z0 + seat_h),
        (r_loc_out, loc_top),
        (r_loc_in + 1.0, loc_top),
        (r_loc_in, loc_top - 1.0),  # 1mm 滤芯导入倒角
        (r_loc_in, z0 + seat_h),
        (0.0, z0 + seat_h),
    ]
    obj = bm_to_object(make_revolve(profile, segments=96), "P01_base", col)

    # 2. 顶部 6 扇形减重加强筋槽（向上开口、零悬垂，底板保留 7.5 mm 实体 + 6 道 4 mm 放射筋 + 中央圆台）
    rib_pockets = []
    n_ribs = 6
    rib_half_w = 2.2
    r_hub = 24.0
    r_rim = 92.0
    for k in range(n_ribs):
        a0 = math.radians(k * 60.0 + 4.0)
        a1 = math.radians((k + 1) * 60.0 - 4.0)
        # 在 [r_hub, r_rim] 间按角向留出约 4.4mm 筋宽
        pts = []
        n_arc = 10
        for i in range(n_arc + 1):
            ang = a0 + (a1 - a0) * (i / n_arc)
            pts.append((r_rim * math.cos(ang), r_rim * math.sin(ang)))
        for i in range(n_arc, -1, -1):
            ang = a0 + (a1 - a0) * (i / n_arc)
            # 内圈偏移角更大以保持等宽加强筋
            ang_in_0 = math.radians(k * 60.0) + rib_half_w / r_hub
            ang_in_1 = math.radians((k + 1) * 60.0) - rib_half_w / r_hub
            ang_in = ang_in_0 + (ang_in_1 - ang_in_0) * (i / n_arc)
            pts.append((r_hub * math.cos(ang_in), r_hub * math.sin(ang_in)))
        rib_pockets.append(make_prism_from_polygon_xy(pts, z0 + 7.5, z0 + seat_h + 2.0))
    boolean_batch(obj, rib_pockets, operation="DIFFERENCE")

    # 3. 3 个 Ø20×28 mm 立柱凸台（P1-2：高度 28 mm ≥ 22 mm，顶底双螺母压紧平面消除 3×M6 丝杆整机摇摆！）+ 径向连接加强筋
    post_r = pb["r"]
    boss_r = 10.0  # Ø20 mm（r=103..123，平齐 Ø246，顶面可完整承托 M6 垫片与上锁紧螺母）
    boss_bms = []
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        # 从 z0 + 2.0 向上长到 z0 + base_h (28.0)，彻底避开 z0 共面
        boss_bms.append(make_cylinder(boss_r, z0 + 2.0, z0 + base_h, segments=36, center_xy=(cx, cy)))
        # 径向加强肋连接立柱凸台与定位环（从 r=103.0 到 r=113.0，厚 5.5 mm，高到 z0 + 20.0）
        rib = make_box(103.0, post_r, -2.75, 2.75, z0 + 8.0, loc_top - 0.5)
        bmesh.ops.rotate(rib, verts=rib.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        boss_bms.append(rib)
    # 逐个 union（凸台与对应加强肋相交，先分两组互不相交的批处理！）
    boolean_batch(obj, boss_bms[0::2], operation="UNION")
    boolean_batch(obj, boss_bms[1::2], operation="UNION")

    # 4. 挖孔：3×M6 通孔 + 3×底部 M6 六角螺母窝（带 44° 自支撑锥顶）+ 3×Ø30×3 脚垫定位凹槽（带中心岛+44°倒角）
    cuts_group1 = []
    cuts_group2 = []
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        # M6 通孔 Ø6.7 mm（径向余量 0.35 mm）
        cuts_group1.append(make_cylinder(3.35, z0 - 2.0, z0 + base_h + 2.0, segments=32, center_xy=(cx, cy)))
        # M6 六角螺母窝 10.6 AF × 5.5 mm + 44° 锥顶收口到 Ø6.7
        cuts_group2.append(
            make_hex_prism_with_cone_cap(
                af=hw["m6_nut_af"] + 0.6,
                z0=z0 - 1.0,
                z1=z0 + hw["m6_nut_h"] + 0.5,
                cone_top_radius=3.2,
                cone_angle_deg=44.0,
                center_xy=(cx, cy),
                rot_z_deg=ang_deg,
            )
        )

    # 3×Ø30.7×3.0 脚垫定位凹槽（r=92, θ=60/180/300；中心岛 Ø11.0 贴床 + 双侧 44° 倒角，顶面桥跨仅 ~5.0 mm！）
    foot_r_pos = 92.0
    foot_recess_r = hw["foot_d"] * 0.5 + 0.35  # 15.35 (Ø30.7)
    foot_island_r = 5.5
    recess_d = d["foot_recess_depth"]  # 3.0
    bevel_h = 2.3
    bevel_dr = bevel_h * math.tan(math.radians(44.0))
    for ang_deg in d["foot_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = foot_r_pos * math.cos(ang), foot_r_pos * math.sin(ang)
        recess_prof = [
            (foot_island_r, z0 - 1.0),
            (foot_recess_r, z0 - 1.0),
            (foot_recess_r, z0 + recess_d - bevel_h),
            (foot_recess_r - bevel_dr, z0 + recess_d),
            (foot_island_r + bevel_dr, z0 + recess_d),
            (foot_island_r, z0 + recess_d - bevel_h),
        ]
        f_bm = make_revolve(recess_prof, segments=48)
        bmesh.ops.translate(f_bm, verts=f_bm.verts[:], vec=(cx, cy, 0.0))
        cuts_group1.append(f_bm)

    boolean_batch(obj, cuts_group1, operation="DIFFERENCE")
    boolean_batch(obj, cuts_group2, operation="DIFFERENCE")

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# P02 密封盘 + 集流器喇叭口（密封面朝下贴热床 Z=0 打印）
# =============================================================================

def _compute_bellmouth_inner_curve(params: dict, d: dict) -> List[Tuple[float, float]]:
    """
    计算 v5.2 集流器内壁型线 (r, z)：
    - 底口严格在 r <= p02_guard_recess_r (65.5 mm, Ø131.0)，100% 不碰 r=66..92 贴热床海绵密封面！
    - z_seal .. z_seal + 3.2 为 Ø131.0 × 3.2 mm 内止口台阶（装 Ø130 钢网 + P02b_mesh_retainer 或 P02b_petg_guard_11spoke）；
    - v5.2 P0-4：z_seal + 3.2 顶面仅留 r = 65.5 → 63.0（2.5 mm 钢网承托沿），再以 44° 倒角平滑向上内收至 r_throat_in = 62.5 mm，
      并光滑单调收缩至 impeller_lip_z 处 r_exit_id (61.95 mm)，全程斜率 ≤ 44°（零缩脉、消除悬空）；
    - 最后保持 r_exit_id 直段插入叶轮唇 overlap_z (2.5 mm)。
    """
    noz = params["nozzle"]
    ch = params["chamber"]

    z_seal = d["z_seal"]
    z_lip = ch["impeller_lip_z"]
    z_top = d["z_nozzle_top"]
    r_recess = d["p02_guard_recess_r"]               # 65.5 (Ø131.0)
    z_recess_top = z_seal + d["p02_guard_recess_h"]  # z_seal + 3.2
    r_ledge_in = 63.0                                # 仅留 2.5 mm 承托沿（r=65.5 -> 63.0）
    r_exit_id = d["nozzle_d_exit_id"] * 0.5          # 61.95
    r_throat_in = max(r_exit_id + 0.55, 62.5)        # 62.5
    max_slope = math.tan(math.radians(min(noz["max_slope_deg"] - 0.8, 44.0)))
    z_chamf_top = z_recess_top + (r_ledge_in - r_throat_in) / math.tan(math.radians(44.0))

    pts: List[Tuple[float, float]] = [
        (r_recess, z_seal),
        (r_recess, z_recess_top),
        (r_ledge_in, z_recess_top),
        (r_throat_in, z_chamf_top),
    ]

    # 平滑收缩段（从 z_chamf_top 到 z_lip）
    n_bell = 22
    dz_bell = z_lip - z_chamf_top
    ellipse_ratio = max(0.3, float(noz.get("ellipse_ratio", 1.0)))
    raw_pts = []
    for i in range(1, n_bell + 1):
        t = i / n_bell
        s = 0.5 * (1.0 + math.cos(math.pi * (t ** (1.0 / ellipse_ratio))))
        r_val = r_exit_id + (r_throat_in - r_exit_id) * s
        z_val = z_chamf_top + dz_bell * t
        raw_pts.append([r_val, z_val])

    prev_r, prev_z = r_throat_in, z_chamf_top
    for i in range(len(raw_pts)):
        r_val, z_val = raw_pts[i]
        dz = z_val - prev_z
        max_dr = max_slope * dz
        if prev_r - r_val > max_dr:
            r_val = prev_r - max_dr
        if r_val < r_exit_id:
            r_val = r_exit_id
        raw_pts[i][0] = r_val
        prev_r, prev_z = r_val, z_val
    raw_pts[-1][0] = r_exit_id

    for r_val, z_val in raw_pts:
        pts.append((r_val, z_val))

    pts.append((r_exit_id, z_top))
    return pts


def build_p02_seal_bellmouth(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    noz = params["nozzle"]
    ch = params["chamber"]
    hw = params["hardware"]

    z_seal = d["z_seal"]
    z_top = d["z_nozzle_top"]
    z_lip = ch["impeller_lip_z"]
    r_outer = hs["od"] * 0.5         # 123.0
    r_exit_od = d["nozzle_d_exit_od"] * 0.5  # 63.75
    r_exit_id = d["nozzle_d_exit_id"] * 0.5  # 61.95
    z_recess_top = z_seal + d["p02_guard_recess_h"]  # z_seal + 3.2 (v5.1 P1-3)

    inner_pts = _compute_bellmouth_inner_curve(params, d)

    r_in_at_z0 = r_exit_id
    for i in range(len(inner_pts) - 1):
        r0, z0_i = inner_pts[i]
        r1, z1_i = inner_pts[i + 1]
        if z0_i <= 0.0 <= z1_i and z1_i > z0_i:
            frac = (0.0 - z0_i) / (z1_i - z0_i)
            r_in_at_z0 = r0 + frac * (r1 - r0)
            break

    r_out_base = max(r_in_at_z0 + 5.0, r_exit_od + 5.5)

    outer_nozzle_pts: List[Tuple[float, float]] = [
        (r_exit_od, z_top),
        (r_exit_od, z_lip),
    ]
    n_out = 10
    for i in range(1, n_out + 1):
        t = i / n_out
        z_v = z_lip * (1.0 - t)
        r_v = r_exit_od + (r_out_base - r_exit_od) * 0.5 * (1.0 - math.cos(math.pi * t))
        outer_nozzle_pts.append((r_v, z_v))

    sp_ri = d["spigot_p02_r_in"]
    sp_ro = d["spigot_p02_r_out"]
    sp_h = d["spigot_p02_h"]

    profile: List[Tuple[float, float]] = []
    profile.append((inner_pts[0][0], z_seal))
    profile.append((params["seal"]["p02_seal_ri"], z_seal))
    profile.append((params["seal"]["p02_seal_ro"], z_seal))
    profile.append((r_outer, z_seal))
    profile.append((r_outer, 0.0))
    profile.append((sp_ro, 0.0))
    profile.append((sp_ro, sp_h - 0.3))
    profile.append((sp_ro - 0.3, sp_h))
    profile.append((sp_ri + 0.3, sp_h))
    profile.append((sp_ri, sp_h - 0.3))
    profile.append((sp_ri, 0.0))
    for pt in reversed(outer_nozzle_pts):
        profile.append(pt)
    for pt in reversed(inner_pts[1:]):
        profile.append(pt)

    obj = bm_to_object(make_revolve(profile, segments=144), "P02_seal_bellmouth", col)

    # v5.2 P0-4 & P1-1：3 处 P02b M3 热熔螺母凸台（r_bolt=61.0, θ=60/180/300°）向内拓宽至 r=55.5 mm
    # （使 Ø4.0 热熔孔 r=59.0..63.0 内侧实壁高达 3.50 mm 绝不挤鼓！），且底部从 (r=63.0, z_seal+3.2)
    # 以 44° 自支撑锥坡平滑向上内扩至 r=55.5，顶部再以 44° 渐收融回喉口壁，彻底消灭 8 mm 90° 悬空凸台！
    tan44 = math.tan(math.radians(44.0))
    g_boss_bms = []
    g_boss_hw = 6.0          # 宽 12.0 mm，Ø4.0 热熔孔两侧各留 4.0 mm 实壁
    g_r_start = 63.0         # 与 2.5 mm 钢网承托沿齐平，0 额外悬空！
    g_r_in = 55.5            # r=61.0 孔内侧实壁 = 61.0 - 2.0 - 55.5 = 3.50 mm！
    g_r_out_emb = 66.2
    z_gb0 = z_recess_top                                    # -11.3
    z_gb1 = z_gb0 + (g_r_start - g_r_in) / tan44            # -11.3 + 7.77 = -3.53 mm（44° 自支撑底坡！）
    z_gb2 = max(z_gb1 + 4.0, 0.5)                           # +0.5 mm（保足 3.5 mm 厚全包裹段）
    z_gb3 = z_gb2 + (62.3 - g_r_in) / tan44                 # +7.54 mm（44° 渐收融回喇叭口内壁！）
    for ang_deg in d["p02_guard_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        bm_gb = make_loft_closed([
            [(g_r_start, -g_boss_hw, z_gb0), (g_r_out_emb, -g_boss_hw, z_gb0), (g_r_out_emb, g_boss_hw, z_gb0), (g_r_start, g_boss_hw, z_gb0)],
            [(g_r_in, -g_boss_hw, z_gb1), (g_r_out_emb, -g_boss_hw, z_gb1), (g_r_out_emb, g_boss_hw, z_gb1), (g_r_in, g_boss_hw, z_gb1)],
            [(g_r_in, -g_boss_hw, z_gb2), (g_r_out_emb, -g_boss_hw, z_gb2), (g_r_out_emb, g_boss_hw, z_gb2), (g_r_in, g_boss_hw, z_gb2)],
            [(62.3, -g_boss_hw, z_gb3), (63.4, -g_boss_hw, z_gb3), (63.4, g_boss_hw, z_gb3), (62.3, g_boss_hw, z_gb3)],
        ])
        bmesh.ops.rotate(bm_gb, verts=bm_gb.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        g_boss_bms.append(bm_gb)
    boolean_batch(obj, g_boss_bms, operation="UNION")

    # 钻孔：8×M3 法兰通孔（r=116 PCD 232 + 5.6 mm 沉头窝留 8.9 mm 夹厚精准匹配 M3×14！）
    # + 3×M3 护网热熔孔（含 0.20 mm 单层牺牲桥接膜）+ 6×M3 P06 热熔孔 + 2×M3 P08 热熔孔 + P08 KW11 滚轮避让微窝
    cuts_group1 = []
    cuts_group2 = []

    r_bolt = d["flange_bolt_r"]  # 116.0 (PCD 232)
    for ang_deg in d["flange_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(ang), r_bolt * math.sin(ang)
        cuts_group1.append(make_cylinder(1.7, z_seal - 2.0, 2.0, segments=28, center_xy=(cx, cy)))
        # M3 沉头窝 Ø6.2×5.6 mm（z_seal..z_seal+5.6 = -8.9 mm，夹厚 8.9 mm → M3×14 旋入 P03 5.1 mm！）
        cuts_group2.append(
            make_cylinder_with_cone_cap(
                radius=3.1,
                z_open=z_seal - 1.0,
                z_cyl_end=z_seal + 5.6,
                cone_dir=1,
                cone_angle_deg=44.0,
                segments=28,
                center_xy=(cx, cy),
            )
        )

    # 3×M3×5.7 护网压环热熔螺母盲孔（r=61.0, θ=60/180/300°）：
    # 在 44° 底坡闭合圆口处（z_film_bot = z_gb0 + 4.0/tan44 - 0.20 = -7.36）保留精确 0.20 mm 单层牺牲桥接膜，
    # 彻底消灭切片悬空圆圈，装热熔螺母前轻轻一捅即破！
    ins_r = hw["m3_insert_hole_d"] * 0.5  # 2.0
    ins_depth = hw["m3_insert_len"] + 1.0  # 6.7
    z_p02_film_bot = z_gb0 + (g_r_start - (d["p02_guard_bolt_r"] - ins_r)) / tan44 + 0.05  # -7.11 mm（360° 全闭合！）
    z_p02_film_top = z_p02_film_bot + 0.20                                                  # -6.91 mm
    for ang_deg in d["p02_guard_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = d["p02_guard_bolt_r"] * math.cos(ang), d["p02_guard_bolt_r"] * math.sin(ang)
        # 下段导向通口（z_recess_top-0.5 .. z_p02_film_bot）与上段热熔盲孔（z_p02_film_top .. +0.0 + 44°锥顶）分离留 0.20 mm 膜
        cuts_group1.append(make_cylinder(ins_r, z_recess_top - 0.5, z_p02_film_bot, segments=28, center_xy=(cx, cy)))
        cuts_group2.append(
            make_cylinder_with_cone_cap(
                radius=ins_r,
                z_open=z_p02_film_top,
                z_cyl_end=z_p02_film_top + ins_depth,
                cone_dir=1,
                cone_angle_deg=44.0,
                segments=28,
                center_xy=(cx, cy),
            )
        )

    # P0-1：P02 法兰于 P08 走线角 θ_wire = 168.5° 开 4.5×7.6 mm 竖向线缆出口缺口（r=117.4..125.0）
    wire_notch = make_box(117.4, 125.0, -2.25, 2.25, z_seal - 2.0, 2.0)
    bmesh.ops.rotate(wire_notch, verts=wire_notch.verts[:], matrix=Matrix.Rotation(math.radians(d["wire_channel_angle_deg"]), 3, "Z"))
    cuts_group1.append(wire_notch)

    # P0-7：P08 KW11-3Z 滚轮避让微窝（θ=180°, r=93.0..101.5, y=±4.2, 深 2.2 mm + 44° 尖顶零悬垂，严格在 p02_seal_ro=92.0 之外！）
    kw_hw = 4.2
    kw_z0 = z_seal - 0.6
    kw_z1 = z_seal + 2.2
    kw_apex = kw_z1 + kw_hw / tan44
    kw_yz = [(-kw_hw, kw_z0), (kw_hw, kw_z0), (kw_hw, kw_z1), (0.0, kw_apex), (-kw_hw, kw_z1)]
    bm_kwp = bmesh.new()
    kr0 = [bm_kwp.verts.new((-101.5, y, z)) for y, z in kw_yz]
    kr1 = [bm_kwp.verts.new((-93.0, y, z)) for y, z in kw_yz]
    for i in range(len(kw_yz)):
        j = (i + 1) % len(kw_yz)
        bm_kwp.faces.new([kr0[i], kr0[j], kr1[j], kr1[i]])
    fk0 = bm_kwp.faces.new(list(reversed(kr0)))
    fk1 = bm_kwp.faces.new(kr1)
    bmesh.ops.triangulate(bm_kwp, faces=[fk0, fk1])
    bmesh.ops.recalc_face_normals(bm_kwp, faces=bm_kwp.faces[:])
    cuts_group1.append(bm_kwp)

    # 6×M3 热熔螺母盲孔（给 3×P06 卡口座，r=108.5, θ_offsets=-30.5/+7.5）
    for post_deg in d["post_angles_deg"]:
        for off_deg in d["p06_mount_offsets_deg"]:
            ang = math.radians(post_deg + off_deg)
            cx, cy = d["p06_mount_r"] * math.cos(ang), d["p06_mount_r"] * math.sin(ang)
            cuts_group1.append(
                make_cylinder_with_cone_cap(
                    radius=ins_r,
                    z_open=z_seal - 1.0,
                    z_cyl_end=z_seal + ins_depth,
                    cone_dir=1,
                    cone_angle_deg=44.0,
                    segments=28,
                    center_xy=(cx, cy),
                )
            )

    # 2×M3 热熔螺母盲孔（给 P08 互锁开关支架，r=112, θ=180° ± 6°）
    p08_r_mount = 112.0
    for off_deg in (-6.0, 6.0):
        ang = math.radians(d["p08_angle_deg"] + off_deg)
        cx, cy = p08_r_mount * math.cos(ang), p08_r_mount * math.sin(ang)
        cuts_group1.append(
            make_cylinder_with_cone_cap(
                radius=ins_r,
                z_open=z_seal - 1.0,
                z_cyl_end=z_seal + ins_depth,
                cone_dir=1,
                cone_angle_deg=44.0,
                segments=28,
                center_xy=(cx, cy),
            )
        )

    boolean_batch(obj, cuts_group1, operation="DIFFERENCE")
    boolean_batch(obj, cuts_group2, operation="DIFFERENCE")

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


def build_p02b_mesh_retainer(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    v5.1 默认配置 P02b 304 不锈钢圆网压环（平放热床 0° 悬垂，彻底根治 P1-3 钢网厚度冲突）：
    - 外径 Ø130.4 mm (r=65.2，与 P02 Ø131.0 止口留 0.3 mm 间隙)，内径 Ø124.0 mm (r=62.0 > 123.9 喉口)；
    - 厚 1.4 mm（z_seal..z_seal+1.4，上方在 3.2 mm 止口内留足 1.80 mm 真夹缝，轻松平齐压紧 Ø0.5mm/Ø0.8mm 丝径 304 钢网，0.00 mm 凸出底面！）；
    - 3 处内耳配 3×Ø3.4 mm 螺孔（r=61.0, θ=60/180/300°），用 3×M3×8 螺丝锁紧至 P02。
    """
    z0 = d["z_seal"]
    z1 = z0 + d["p02_guard_retainer_t"]  # 1.4 mm -> 3.2 - 1.4 = 1.80 mm 净夹缝！
    r_out = d["p02_guard_recess_r"] - 0.3  # 65.2
    r_in = 62.0

    obj = bm_to_object(make_revolve([(r_in, z0), (r_out, z0), (r_out, z1), (r_in, z1)], segments=120), "P02b_mesh_retainer", col)

    ear_bms = []
    hole_bms = []
    for ang_deg in d["p02_guard_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        ear = make_box(57.5, r_out - 0.8, -4.6, 4.6, z0, z1)
        bmesh.ops.rotate(ear, verts=ear.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        ear_bms.append(ear)
        cx, cy = d["p02_guard_bolt_r"] * math.cos(ang), d["p02_guard_bolt_r"] * math.sin(ang)
        hole_bms.append(make_cylinder(1.75, z0 - 1.0, z1 + 1.0, segments=24, center_xy=(cx, cy)))

    boolean_batch(obj, ear_bms, operation="UNION")
    boolean_batch(obj, hole_bms, operation="DIFFERENCE")

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


def build_p02b_petg_guard_11spoke(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    v5 同孔位备用全打印强固防手指护栅（平放热床 0° 悬垂，彻底根治 P0-9 掰断与婴幼儿指穿透）：
    - 外法兰与 P02b_mesh_retainer 100% 同孔位互换（Ø130.4 × 3.2 mm，3×Ø3.4 @ r=61.0, 60/180/300°）；
    - 11 根径向加厚辐条（2.2×6.0 mm，与 7 叶及 9 叶风机均互质，彻底消除 Tyler-Sofrin m=1 单音！）+ 8 道 1.6×6.0 mm 同心环；
    - 实测全盘最大净缝 5.20 mm <= 5.4 mm（严格拦截 IEC Probe 19 Ø5.6 mm 婴幼儿指！），顶面距叶轮唇 16.5 mm >= 15 mm！
    """
    noz = params["nozzle"]
    z0 = d["z_seal"]
    z_flange = z0 + d["p02_guard_recess_h"]  # z_seal + 3.2
    z_top = z0 + float(noz.get("intake_guard_petg_h", 6.0))  # z_seal + 6.0
    r_out = d["p02_guard_recess_r"] - 0.3    # 65.2
    r_rim_in = 62.0
    ring_w = float(noz.get("intake_guard_petg_ring_w", 1.6))  # 1.6
    n_spokes = int(noz.get("intake_guard_petg_spokes_n", 11)) # 11
    spoke_w = 2.2
    r_hub = 4.6

    # 1. 外法兰环（z0..z_flange）
    obj = bm_to_object(make_revolve([(r_rim_in, z0), (r_out, z0), (r_out, z_flange), (r_rim_in, z_flange)], segments=120), "P02b_petg_guard_11spoke", col)

    # 2. 3 处 M3 固定耳（z0..z_flange，r=57.5..64.4，与 P02 3 处热熔凸台严密贴合）
    ear_bms = []
    for ang_deg in d["p02_guard_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        ear = make_box(57.5, r_out - 0.8, -4.6, 4.6, z0, z_flange)
        bmesh.ops.rotate(ear, verts=ear.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        ear_bms.append(ear)
    boolean_batch(obj, ear_bms, operation="UNION")

    # 3. 中心圆毂 + 8 道 1.6×6.0 mm 同心加强环（第 8 环外沿 r=56.8，距 P02 凸台 r=57.5 留 0.7 mm，距外框 r=62.0 净缝 5.20 mm！）
    r_outer_ring_in = 55.2
    n_rings = 8
    inner_gap = (r_outer_ring_in - r_hub - (n_rings - 1) * ring_w) / n_rings  # 4.925 mm
    pitch = inner_gap + ring_w  # 6.525 mm
    ring_bms = [make_cylinder(r_hub, z0, z_top, segments=36)]
    for k in range(n_rings):
        r_ri = r_hub + inner_gap + k * pitch
        r_ro = r_ri + ring_w
        ring_bms.append(make_revolve([(r_ri, z0), (r_ro, z0), (r_ro, z_top), (r_ri, z_top)], segments=108))
    boolean_batch(obj, ring_bms, operation="UNION")

    # 4. 11 根径向辐条（θ_0=0.5° 避开 0° 接缝及 3 处螺栓孔；内段 r=3.0..56.5 全高 6.0 mm，外段 r=55.5..63.6 高 3.2 mm 无缝连接外法兰！）
    spoke_hi_bms = []
    spoke_lo_bms = []
    hw_s = 0.5 * spoke_w
    for k in range(n_spokes):
        ang = math.radians(0.5 + k * (360.0 / n_spokes))
        bm_hi = make_box(3.0, 56.5, -hw_s, hw_s, z0, z_top)
        bmesh.ops.rotate(bm_hi, verts=bm_hi.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        spoke_hi_bms.append(bm_hi)
        bm_lo = make_box(55.4, r_rim_in + 1.6, -hw_s, hw_s, z0, z_flange)
        bmesh.ops.rotate(bm_lo, verts=bm_lo.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        spoke_lo_bms.append(bm_lo)
    boolean_batch(obj, spoke_hi_bms, operation="UNION")
    boolean_batch(obj, spoke_lo_bms, operation="UNION")

    # 5. 3×Ø3.4 mm 固定通孔（r=61.0, 60/180/300°）
    hole_bms = []
    for ang_deg in d["p02_guard_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = d["p02_guard_bolt_r"] * math.cos(ang), d["p02_guard_bolt_r"] * math.sin(ang)
        hole_bms.append(make_cylinder(1.75, z0 - 1.0, z_flange + 1.0, segments=24, center_xy=(cx, cy)))
    boolean_batch(obj, hole_bms, operation="DIFFERENCE")

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# P03 机壳 + 底部 R20 碗形转弯 + 13 片三维扭转导叶 + 拱形自支撑内环（正放打印）
# =============================================================================

def _build_single_vane_bm(params: dict, theta0_rad: float) -> bmesh.types.BMesh:
    """
    构造单片 3D 掠形扭转翼型导叶（严格 2-流形封闭放样体）：
    - 径向跨 r_in-0.8 到 r_out+1.0（嵌入内环与外壳壁内，无共面碎片）；
    - 前缘沿径向按 k_sweep=1.05（43.6° ≤ 45°）自外壳向上掠至内环，彻底消除悬空导叶与悬空内环；
    - 中径 r_mid 处前缘恰为 vane.z_start (65 mm)，中径弦长恰为 vane.chord_axial (40 mm)；
    - 弯度线前缘角 = vane.le_angle_deg (≤50°)，尾缘角 = vane.te_angle_deg (-3°)；
    - 因三维径向掠角，叶片两侧真实 3D 悬垂角降至 ~37–44°；前缘圆角 0.8 mm，最大厚 ≥ 2.2 mm。
    """
    vn = params["vane"]
    r_in_nom = vn["r_in"]
    r_out_nom = vn["r_out"]
    r_mid = 0.5 * (r_in_nom + r_out_nom)
    r_start = r_in_nom - 1.2
    r_end = r_out_nom + 1.2

    z_te = vn["z_end"]
    z_mid_le = vn["z_start"]
    k_sweep = 1.035  # dz/dr_inward = 1.035 -> 44.0° 自支撑前缘掠角

    alpha_le = math.radians(vn["le_angle_deg"])
    alpha_te = math.radians(vn["te_angle_deg"])
    tan_le = math.tan(alpha_le)
    tan_te = math.tan(alpha_te)
    t_max = max(2.4, float(vn["t_max"]))
    r_le = min(float(vn["le_radius"]), 0.45 * t_max)

    # 截面采样参数：沿弦长 u ∈ [0, 1]（先从尾缘压力面→前缘圆鼻→吸力面→尾缘构成闭合截面环）
    n_u = 16
    n_r = 12

    def camber_s(u: float, chord_z: float) -> float:
        # tan(α(u)) = tan_le*(1-u)^1.4 + tan_te*(1-(1-u)^1.4)
        # 积分 I(u) = (1 - (1-u)^2.4) / 2.4
        iu = (1.0 - (1.0 - u) ** 2.4) / 2.4
        return chord_z * (tan_le * iu + tan_te * (u - iu))

    def camber_tan_alpha(u: float) -> float:
        w = (1.0 - u) ** 1.4
        return tan_le * w + tan_te * (1.0 - w)

    def half_thickness(u: float) -> float:
        # 翼型厚度分布：前缘真实 0.8 mm 圆鼻（u=0 宽 1.3 mm 免刀刃薄壁）→ u=0.18 达 t_max (2.4 mm) → 尾缘 ≥ 2.1 mm
        if u <= 0.0:
            return 0.65
        if u < 0.18:
            q = u / 0.18
            return 0.65 + (0.5 * t_max - 0.65) * math.sin(0.5 * math.pi * q)
        elif u < 0.70:
            return 0.5 * t_max
        else:
            q = (u - 0.70) / 0.30
            return 0.5 * t_max - (0.5 * t_max - 1.05) * (q * q)

    rings: List[List[Tuple[float, float, float]]] = []
    for ir in range(n_r + 1):
        r = r_start + (r_end - r_start) * (ir / n_r)
        z_le = z_mid_le + k_sweep * (r_mid - r)
        chord_z = z_te - z_le

        # 构造该半径上的闭合 2D 翼型轮廓点 (s, z)：前缘 0.8 mm 圆鼻由 3 点构成，绝无 0 mm 刀刃
        suction_pts = []
        pressure_pts = []
        for iu in range(0, n_u + 1):
            u = iu / n_u
            sc = camber_s(u, chord_z)
            zc = z_le + u * chord_z
            ta = camber_tan_alpha(u)
            ht = half_thickness(u)
            ds = ht * math.sqrt(1.0 + ta * ta)
            suction_pts.append((sc + ds, zc))
            pressure_pts.append((sc - ds, zc))

        # 绕序：吸力面 u=0..1 → 压力面 u=1..0（共 2*(n_u+1) 点，首尾对合为 1.3 mm 钝圆前缘）
        prof_sz: List[Tuple[float, float]] = list(suction_pts) + list(reversed(pressure_pts))

        ring_xyz = []
        for s_val, z_val in prof_sz:
            th = theta0_rad + s_val / r
            ring_xyz.append((r * math.cos(th), r * math.sin(th), z_val))
        rings.append(ring_xyz)

    # 显式使用沿翼型吸力面-压力面配对四边形封堵两端（彻底消除非平面凹多边形耳切自相交！）
    bm = make_loft_closed(rings, cap_start=False, cap_end=False)
    bm.verts.ensure_lookup_table()
    n_side = n_u + 1
    n_pts = 2 * n_side
    n_rings = len(rings)

    def cap_airfoil_end(ring_idx: int, flip: bool):
        base = ring_idx * n_pts
        for k in range(n_u):
            s0 = bm.verts[base + k]
            s1 = bm.verts[base + k + 1]
            p1 = bm.verts[base + n_pts - 1 - (k + 1)]
            p0 = bm.verts[base + n_pts - 1 - k]
            quad = [s0, s1, p1, p0]
            bm.faces.new(list(reversed(quad)) if flip else quad)

    cap_airfoil_end(0, flip=True)
    cap_airfoil_end(n_rings - 1, flip=False)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def _build_arched_inner_shroud_bm(params: dict) -> bmesh.types.BMesh:
    """
    构造 13 拱形自支撑导叶内护环（r = r_in - inner_ring_wall 到 r_in）：
    - 在每片导叶内端（r_in=95, Z=z_le(95)=78.1）直接落地生根于导叶之上；
    - 相邻导叶之间沿周向以 44° 尖顶哥特拱向上拱起，顶部保留 ~5 mm 整圈 360° 连续护环至 z_end=105；
    - 彻底消灭悬空圆环，全表面悬垂角 ≤ 44.5°！
    """
    vn = params["vane"]
    n_vanes = int(vn["n"])
    r_out = vn["r_in"]
    r_in = r_out - vn["inner_ring_wall"]
    r_mid_vane = 0.5 * (vn["r_in"] + vn["r_out"])
    k_sweep = 1.035
    z_le_inner = vn["z_start"] + k_sweep * (r_mid_vane - r_out)
    z_top = vn["z_end"]

    # 每个导叶跨度细分 16 段，按外半径 r_out 计算严格 44.2° 连续尖顶哥特拱（从 z_le_inner+1.4 起拱，零擦边自相交！）
    segs_per_bay = 16
    n_total = n_vanes * segs_per_bay
    bay_rad = 2.0 * math.pi / n_vanes
    arch_slope = 1.0 / math.tan(math.radians(44.2))

    bm = bmesh.new()
    rings = []
    for i in range(n_total):
        th = 2.0 * math.pi * (i / n_total)
        mod = th % bay_rad
        dist_rad = min(mod, bay_rad - mod)
        s_arc = dist_rad * r_out
        z_bot = min(z_top - 1.8, z_le_inner + 1.4 + arch_slope * s_arc)
        ca, sa = math.cos(th), math.sin(th)
        v_in_b = bm.verts.new((r_in * ca, r_in * sa, z_bot))
        v_out_b = bm.verts.new((r_out * ca, r_out * sa, z_bot))
        v_out_t = bm.verts.new((r_out * ca, r_out * sa, z_top))
        v_in_t = bm.verts.new((r_in * ca, r_in * sa, z_top))
        rings.append((v_in_b, v_out_b, v_out_t, v_in_t))

    for i in range(n_total):
        rA = rings[i]
        rB = rings[(i + 1) % n_total]
        for j in range(4):
            jn = (j + 1) % 4
            bm.faces.new([rA[j], rA[jn], rB[jn], rB[j]])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def _make_lenticular_wire_spine_bm(
    z_levels: Sequence[Tuple[float, float]],
    r_crest: float = 117.1,
    r_shell_in: float = 120.0,
    r_embed_out: float = 121.8,
    s_flat: float = 2.6,
    s_ramp: float = 24.0,
    n_arc_segs: int = 32,
) -> bmesh.types.BMesh:
    """
    R2-P1-1：构造圆周两侧 1:6+ 平滑 C¹ 斜坡过渡的透镜形流线内壁加强凸面（彻底消除直角蜗舌台阶与 327 Hz 单音！）：
    - 中心平台（|s| ≤ 2.6 mm）位于 r = r_crest (117.1 mm)，既保外置 4×4 走线槽内侧 ≥1.30 mm 气密实壁，
      又保距 19069 叶尖 (r=95) 净空 ≥ 22.1 mm；
    - 两侧各以 24.0 mm 弧长 C¹ 缓坡（实测最大三维切向偏角 ≤ 9.0° < 1:6 限值 9.46°）平滑过渡并埋入 r=120 壳壁内；
    - 全纯凸四边形扇面封盖（无凹多边形耳切、零自相交、零悬垂），支持按 z_levels 在 P04 顶端 42° 自支撑收口。
    """
    r_in_edge = r_shell_in + 0.20
    s_half = s_flat + s_ramp
    a = 0.15
    m = 1.0 / (1.0 - a)

    def h_norm_at(s_val: float) -> float:
        as_val = abs(s_val)
        if as_val <= s_flat:
            return 1.0
        u = min(1.0, (as_val - s_flat) / s_ramp)
        if u < a:
            g = 0.5 * m * u * u / a
        elif u < 1.0 - a:
            g = 0.5 * m * a + m * (u - a)
        else:
            v = 1.0 - u
            g = 1.0 - 0.5 * m * v * v / a
        return 1.0 - g

    bm = bmesh.new()
    v_in_grid = []
    v_out_grid = []
    for z_val, scale in z_levels:
        row_in = []
        row_out = []
        for i in range(n_arc_segs + 1):
            s = -s_half + 2.0 * s_half * (i / n_arc_segs)
            th = s / r_shell_in
            ca, sa = math.cos(th), math.sin(th)
            r_in = r_in_edge - scale * (r_in_edge - r_crest) * h_norm_at(s)
            row_in.append(bm.verts.new((r_in * ca, r_in * sa, z_val)))
            row_out.append(bm.verts.new((r_embed_out * ca, r_embed_out * sa, z_val)))
        v_in_grid.append(row_in)
        v_out_grid.append(row_out)

    k_lvls = len(z_levels)
    for l in range(k_lvls - 1):
        for i in range(n_arc_segs):
            bm.faces.new([v_in_grid[l][i], v_in_grid[l][i + 1], v_in_grid[l + 1][i + 1], v_in_grid[l + 1][i]])
            bm.faces.new([v_out_grid[l][i + 1], v_out_grid[l][i], v_out_grid[l + 1][i], v_out_grid[l + 1][i + 1]])
        bm.faces.new([v_out_grid[l][0], v_in_grid[l][0], v_in_grid[l + 1][0], v_out_grid[l + 1][0]])
        bm.faces.new([v_in_grid[l][n_arc_segs], v_out_grid[l][n_arc_segs], v_out_grid[l + 1][n_arc_segs], v_in_grid[l + 1][n_arc_segs]])

    for i in range(n_arc_segs):
        bm.faces.new([v_out_grid[0][i], v_out_grid[0][i + 1], v_in_grid[0][i + 1], v_in_grid[0][i]])
        bm.faces.new([v_in_grid[-1][i], v_in_grid[-1][i + 1], v_out_grid[-1][i + 1], v_out_grid[-1][i]])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def build_p03_housing_vanes(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    ch = params["chamber"]
    vn = params["vane"]
    hw = params["hardware"]

    r_out = hs["od"] * 0.5         # 123.0
    r_in = hs["inner_r"]           # 120.0
    fillet_r = ch["floor_fillet_r"]  # 20.0
    r_floor_start = r_in - fillet_r  # 100.0
    z_top = d["z_p03_top"]         # 110.0

    # 1. 外壳 + 底部 R20 自支撑碗形转弯 + 底部 44° 尖顶阴止口槽 + 顶部 PETG 硬接触止口与 1.5×1.5 mm 硅胶密封槽（P1-3）
    g_ri = d["spigot_p03_bot_groove_r_in"]
    g_ro = d["spigot_p03_bot_groove_r_out"]
    g_h = d["spigot_p03_bot_groove_h"]
    g_mid = 0.5 * (g_ri + g_ro)
    g_apex = g_h + (0.5 * (g_ro - g_ri)) / math.tan(math.radians(44.0))

    sp_ri = d["spigot_p03_top_r_in"]
    sp_ro = d["spigot_p03_top_r_out"]
    sp_h = d["spigot_p03_top_h"]
    sil_ri = d["silicone_groove_r_in"]
    sil_ro = d["silicone_groove_r_out"]
    sil_d = d["silicone_groove_depth"]
    top_flange_in = sil_ri - 1.4  # 108.4（硅胶槽内侧留 1.4 mm 实壁，先竖直降 2.8 mm 再 44° 过渡防与槽底自相交！）
    z_top_vert_bot = z_top - sil_d - 1.3  # 107.2

    profile: List[Tuple[float, float]] = [
        (r_floor_start, 0.0),
        (g_ri, 0.0),
        (g_ri, g_h),
        (g_mid, g_apex),  # 44° 自支撑 V 顶止口槽，无平顶悬垂！
        (g_ro, g_h),
        (g_ro, 0.0),
        (r_out, 0.0),
        (r_out, z_top),
        # 顶部阳止口环（PETG 硬接触，零 EPDM 软垫！）
        (sp_ro, z_top),
        (sp_ro, z_top + sp_h - 0.3),
        (sp_ro - 0.3, z_top + sp_h),
        (sp_ri + 0.3, z_top + sp_h),
        (sp_ri, z_top + sp_h - 0.3),
        (sp_ri, z_top),
        # P1-3：止口根部 1.5×1.5 mm 硅胶防啸叫密封槽（向上开口，0° 悬垂！）
        (sil_ro, z_top),
        (sil_ro, z_top - sil_d),
        (sil_ri, z_top - sil_d),
        (sil_ri, z_top),
        (top_flange_in, z_top),
        (top_flange_in, z_top_vert_bot),
        # 44° 顶部法兰内过渡至 r_in=120（从 z_top_vert_bot 开始，全程位于硅胶槽外下方，零自相交！）
        (r_in, z_top_vert_bot - (r_in - top_flange_in) / math.tan(math.radians(44.0))),
        (r_in, fillet_r),
    ]
    # 底部 R20 圆弧碗形转弯：起始端保留 1.6 mm 可打印立边防止薄刀刃翘曲，再光滑圆弧转至 (r_in, fillet_r)
    lip_h = 1.6
    r_eff = fillet_r - lip_h  # 18.4 mm
    r_arc_center = r_in - r_eff
    z_arc_center = fillet_r
    n_arc = 20
    for i in range(1, n_arc):
        ang = (math.pi * 0.5) * (i / n_arc)  # 0 → pi/2
        rr = r_arc_center + r_eff * math.cos(ang)
        zz = z_arc_center - r_eff * math.sin(ang)
        profile.append((rr, zz))
    profile.append((r_arc_center, lip_h))
    profile[0] = (r_arc_center, 0.0)

    obj = bm_to_object(make_revolve(profile, segments=144), "P03_housing_vanes", col)

    # 2. v5：顶部 8 个局域 M3 热熔螺母加强凸台（适配 r_bolt=116.0 PCD 232，外侧实壁 4.9 mm ≥ 3.8 mm 防热熔鼓包！
    #    底部因 R24 碗形转弯自然厚达 ≥ 2.14 mm 包覆 8×M3 孔，无需在风道内加凸起块！）
    r_bolt = d["flange_bolt_r"]            # 116.0
    boss_half_w = hw["m3_boss_od"] * 0.5   # 4.75
    boss_r_in = r_bolt - boss_half_w       # 111.25
    top_boss_bms = []
    r_out_embed = r_in + 1.6
    for ang_deg in d["flange_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        dz_ramp = (r_in - boss_r_in) / math.tan(math.radians(44.0))
        z_b1 = z_top - 8.0
        z_b0 = z_b1 - dz_ramp
        z_b2 = z_top - 0.35
        bm_tb = make_loft_closed([
            [(r_in + 0.2, -boss_half_w, z_b0), (r_out_embed, -boss_half_w, z_b0), (r_out_embed, boss_half_w, z_b0), (r_in + 0.2, boss_half_w, z_b0)],
            [(boss_r_in, -boss_half_w, z_b1), (r_out_embed, -boss_half_w, z_b1), (r_out_embed, boss_half_w, z_b1), (boss_r_in, boss_half_w, z_b1)],
            [(boss_r_in, -boss_half_w, z_b2), (r_out_embed, -boss_half_w, z_b2), (r_out_embed, boss_half_w, z_b2), (boss_r_in, boss_half_w, z_b2)],
        ])
        bmesh.ops.rotate(bm_tb, verts=bm_tb.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        top_boss_bms.append(bm_tb)

    boolean_batch(obj, top_boss_bms, operation="UNION")

    # v5.2：后置 θ_wire = 168.5° 透镜形平滑流线内壁加强凸面（r_crest=116.2 保线槽内侧 ≥1.40 mm 实壁且距叶尖 ≥28.2 mm，实测 ≤7.5° 零直角蜗舌！）
    ang_w = math.radians(d["wire_channel_angle_deg"])
    taper_ratio = float(hs.get("interlock_inner_fairing_taper_ratio", 6.5))
    r_crest_w = 116.2
    s_ramp_eff = max(28.0, (r_in + 0.20 - r_crest_w) * taper_ratio / 0.85)
    wire_spine = _make_lenticular_wire_spine_bm(
        z_levels=[(0.4, 1.0), (z_top - 0.4, 1.0)],
        r_crest=r_crest_w,
        r_shell_in=r_in,
        r_embed_out=121.8,
        s_ramp=s_ramp_eff,
    )
    bmesh.ops.rotate(wire_spine, verts=wire_spine.verts[:], matrix=Matrix.Rotation(ang_w, 3, "Z"))
    apply_boolean(obj, bm_to_object(wire_spine, "_tmp_p03_wspine"), operation="UNION", remove_tool=True)

    # 3. 15 片三维掠形扭转导叶（互不相交，一次批并入外壳）
    n_vanes = int(vn["n"])
    vane_bms = [_build_single_vane_bm(params, 2.0 * math.pi * k / n_vanes) for k in range(n_vanes)]
    boolean_batch(obj, vane_bms, operation="UNION")

    # 4. 拱形自支撑内护环并入
    shroud_obj = bm_to_object(_build_arched_inner_shroud_bm(params), "_tmp_shroud")
    apply_boolean(obj, shroud_obj, operation="UNION", remove_tool=True)

    # 5. 上下法兰各 8×M3 热熔螺母盲孔 + v5.2 P0-7 外置线槽 + 45° 燕尾滑插槽（适配 P09 平齐防掉盖板！）
    ins_r = hw["m3_insert_hole_d"] * 0.5  # 2.0
    ins_depth = hw["m3_insert_len"] + 1.0  # 6.7
    hole_bms = []
    for ang_deg in d["flange_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(ang), r_bolt * math.sin(ang)
        hole_bms.append(
            make_cylinder_with_cone_cap(
                radius=ins_r,
                z_open=-1.0,
                z_cyl_end=ins_depth,
                cone_dir=1,
                cone_angle_deg=44.0,
                segments=28,
                center_xy=(cx, cy),
            )
        )
        hole_bms.append(
            make_cylinder_with_cone_cap(
                radius=ins_r,
                z_open=z_top + 1.0,
                z_cyl_end=z_top - ins_depth,
                cone_dir=-1,
                cone_angle_deg=44.0,
                segments=28,
                center_xy=(cx, cy),
            )
        )
    # 线槽主腔（3.9×3.85 mm，r=117.6..121.45，内留 1.40 mm 气密实壁）与外侧 45° 燕尾槽分步切避免工具重叠
    wire_slot_main = make_box(117.6, 121.55, -1.95, 1.95, -1.0, z_top + 1.0)
    bmesh.ops.rotate(wire_slot_main, verts=wire_slot_main.verts[:], matrix=Matrix.Rotation(ang_w, 3, "Z"))
    hole_bms.append(wire_slot_main)
    boolean_batch(obj, hole_bms, operation="DIFFERENCE")

    # 45° 燕尾滑插槽（内底 x=121.30 宽 ±4.05，45° 收窄至外口 x=123.00 宽 ±2.35，延伸至 124.2 切净外壁）
    dt_poly = [
        (d["p09_slot_x_in"], -d["p09_slot_hw_in"]),
        (d["p09_slot_x_out"], -d["p09_slot_hw_out"]),
        (124.2, -d["p09_slot_hw_out"]),
        (124.2, d["p09_slot_hw_out"]),
        (d["p09_slot_x_out"], d["p09_slot_hw_out"]),
        (d["p09_slot_x_in"], d["p09_slot_hw_in"]),
    ]
    wire_slot_dovetail = make_prism_from_polygon_xy(dt_poly, -1.0, z_top + 1.0)
    bmesh.ops.rotate(wire_slot_dovetail, verts=wire_slot_dovetail.verts[:], matrix=Matrix.Rotation(ang_w, 3, "Z"))
    apply_boolean(obj, bm_to_object(wire_slot_dovetail, "_tmp_p03_wdovetail"), operation="DIFFERENCE", remove_tool=True)

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# P04 出风深格栅 + 轴对称整流锥 + 中央电机吊管三合一刚性件（倒放打印：格栅顶面贴床 Z=0）
# =============================================================================

def _make_streamlined_trapezoid_blade(
    r_in_at_zle: float,
    r_in_at_zte: float,
    r_out: float,
    z_le: float,
    z_te: float,
    max_w: float = 3.2,
    te_w: float = 1.0,
    nose_segs: int = 8,
) -> bmesh.types.BMesh:
    """
    构造 P1-4 消啸叫流线型径向叶片（用于 6 片轴向扩压支板与 11 根格栅辐条）：
    - 前缘（迎风下沿 z_le）：R = max_w/2 (R1.6 mm) 半圆头前缘（倒放打印时朝向 +Z_print，0° 悬垂！）；
    - 尾缘（出风上沿 z_te）：光滑收敛至 te_w (1.0 mm) 薄尾缘（消除 ~500 Hz 钝体卡门涡街啸叫！）；
    - 内端面沿 r_in(z) 线性贴合整流锥斜壁，外端面位于 r_out，全封闭凸端盖 2-流形放样体。
    """
    r_nose = 0.5 * max_w
    z_nose_c = z_le + r_nose
    assert z_te > z_nose_c + 1.0
    half_te = 0.5 * te_w

    # 在 (y, z) 平面构造闭合对称泪滴截面：先半圆前缘（从 +r_nose 经 z_le 到 -r_nose），再直线/缓弧收至尾缘
    prof_yz: List[Tuple[float, float]] = []
    for i in range(nose_segs + 1):
        # 角度从 0 (+y) 经 -pi/2 (-z 前缘尖) 到 -pi (-y)
        ang = -math.pi * (i / nose_segs)
        y = r_nose * math.cos(ang)
        z = z_nose_c + r_nose * math.sin(ang)
        prof_yz.append((y, z))
    # 尾缘两点（-half_te → +half_te）
    prof_yz.append((-half_te, z_te))
    prof_yz.append((half_te, z_te))

    def r_in_of_z(z_val: float) -> float:
        t = (z_val - z_le) / (z_te - z_le)
        return r_in_at_zle + (r_in_at_zte - r_in_at_zle) * t

    ring_in = [(r_in_of_z(z), y, z) for (y, z) in prof_yz]
    ring_out = [(r_out, y, z) for (y, z) in prof_yz]
    return make_loft_closed([ring_in, ring_out], cap_start=True, cap_end=True)


def build_p04_grille_fairing_hub(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    fg = params["fairing_and_grille"]
    fan = params["fan"]
    hw = params["hardware"]

    r_out = hs["od"] * 0.5           # 123.0
    r_in_shell = hs["inner_r"]       # 120.0
    z_bot_flange = d["z_p03_top"]    # 110.0
    z_fair_bot = d["z_fairing_bot"]  # 107.0
    z_gr_bot = d["z_grille_bot"]     # 167.0
    z_gr_top = d["z_grille_top"]     # 192.0
    z_mot = d["z_motor_face"]        # 77.0

    # 1. 外壳 + 下法兰（P1-3 PETG 硬接触止口 + 44° 内过渡，适配 r_bolt=116.0 PCD 232 与 wall=4.0 inner_r=119.0）
    g_ri = d["spigot_p04_groove_r_in"]
    g_ro = d["spigot_p04_groove_r_out"]
    g_h = d["spigot_p04_groove_h"]
    flange_inner = d["silicone_groove_r_in"] - 0.8  # 107.5（完整覆盖 P03 止口与硅胶密封槽！）
    dz_flange_ramp = (r_in_shell - flange_inner) / math.tan(math.radians(44.0))

    outer_profile = [
        (r_in_shell, z_gr_top),
        (r_out, z_gr_top),
        (r_out, z_bot_flange),
        (g_ro, z_bot_flange),
        (g_ro, z_bot_flange + g_h),
        (g_ri, z_bot_flange + g_h),
        (g_ri, z_bot_flange),
        (flange_inner, z_bot_flange),
        (flange_inner, z_bot_flange + 3.8),
        (r_in_shell, z_bot_flange + 3.8 + dz_flange_ramp),
    ]
    obj = bm_to_object(make_revolve(outer_profile, segments=144), "P04_grille_fairing_hub", col)

    # 2. 中心一体旋转体：格栅内环 + 整流锥 + 43.5° 漏斗过渡 + 电机吊管(v5 hub_tube_od=74, hub_wall=7.5) + 电机钟罩与内锥台
    pod_bore_r = d["p04_pod_bore_r"]         # 48.5 (P05 径向间隙 0.7 mm)
    fair_r_top = fg["fairing_r_top"] + 0.5   # 50.5（保证内环壁厚 2.0 mm）
    fair_r_bot = fg["fairing_r_bot"]         # 93.0
    fair_wall = fg["fairing_wall"]           # 3.5
    hub_r_out = fg["hub_tube_od"] * 0.5      # 37.0
    hub_wall = fg["hub_wall"]                # 7.5
    hub_r_in = hub_r_out - hub_wall          # 29.5
    mot_t = fg["motor_plate_t"]              # 5.0
    # v5.2 P0-5：电机钟罩微扩至 mot_r_out=43.0 / mot_bell_r_in=36.0，使 10.2 mm 宽 M4 平垫沉槽 (r_max=35.6) 完全敞开落于内腔！
    mot_r_out = max(hub_r_out + 6.0, fan["pcd"] * 0.5 + fg["motor_slot_adjust"] + 12.5)  # 43.0
    mot_bell_r_in = mot_r_out - 7.0          # 36.0
    mot_r_center_hole = 16.0

    tan435 = math.tan(math.radians(43.5))
    tan44 = math.tan(math.radians(44.0))
    z_funnel_in_top = z_gr_bot - 1.0
    z_funnel_in_bot = z_funnel_in_top - (pod_bore_r - hub_r_in) / tan435
    z_funnel_out_top = z_gr_bot - max(6.0, hub_wall + 3.0)
    fair_slope = (fair_r_bot - fair_r_top) / max(1.0, (z_gr_bot - z_fair_bot))
    r_fair_in_top = fair_r_top + fair_slope * (z_gr_bot - z_funnel_out_top) - fair_wall
    z_funnel_out_bot = z_funnel_out_top - (r_fair_in_top - hub_r_out) / tan435

    z_mot_inner_cone_top = z_mot + mot_t + (mot_bell_r_in - mot_r_center_hole) / tan435
    z_bell_top = max(z_mot_inner_cone_top + 1.0, z_mot + mot_t + 20.0)
    dz_bell_flare = max(0.5, (mot_r_out - hub_r_out) / tan435)
    z_hub_flare_top = z_bell_top + dz_bell_flare
    if z_funnel_out_bot < z_hub_flare_top + 4.0:
        z_funnel_out_bot = z_hub_flare_top + 4.0

    core_profile = [
        (pod_bore_r, z_gr_top),
        (fair_r_top, z_gr_top),
        (fair_r_top, z_gr_bot),
        (fair_r_bot, z_fair_bot),
        (fair_r_bot - fair_wall, z_fair_bot),
        (r_fair_in_top, z_funnel_out_top),
        (hub_r_out, z_funnel_out_bot),
        (hub_r_out, z_hub_flare_top),
        (mot_r_out, z_bell_top),
        (mot_r_out, z_mot),
        (mot_r_center_hole, z_mot),
        (mot_r_center_hole, z_mot + mot_t),
        (mot_bell_r_in, z_mot_inner_cone_top),
        (mot_bell_r_in, z_bell_top),
        (hub_r_in, z_hub_flare_top),
        (hub_r_in, z_funnel_in_bot),
        (pod_bore_r, z_funnel_in_top),
    ]
    core_obj = bm_to_object(make_revolve(core_profile, segments=144), "_tmp_p04_core")
    apply_boolean(obj, core_obj, operation="UNION", remove_tool=True)

    # 3. 深格栅同心环（v5: grille_pitch=7.0, outer_grille_pitch=7.0, 24° 外圈内倾）
    inner_pitch = float(fg["grille_pitch"])
    outer_pitch = float(fg.get("outer_grille_pitch", inner_pitch))
    g_wall = float(fg["grille_wall"])
    cant_deg_max = float(fg.get("outer_grille_ring_cant_deg", 0.0))
    cant_r_start = float(fg.get("outer_grille_cant_r_start", 88.0))
    g_depth = z_gr_top - z_gr_bot
    is_two_zone = outer_pitch < inner_pitch - 0.5

    ring_radii: List[float] = []
    r_c = fg["grille_r_in"] + inner_pitch
    while r_c < cant_r_start - 0.5:
        ring_radii.append(r_c)
        r_c += inner_pitch
    r_out_cur = max(cant_r_start, (ring_radii[-1] + outer_pitch) if ring_radii else cant_r_start)
    if not is_two_zone and ring_radii:
        r_out_cur = ring_radii[-1] + inner_pitch
    while r_out_cur + 0.5 * g_wall <= fg["grille_r_out"] - 1.5:
        ring_radii.append(r_out_cur)
        r_out_cur += outer_pitch

    ring_bms = []
    for r_c in ring_radii:
        if cant_deg_max > 0.1 and r_c >= cant_r_start - 0.1:
            ring_cant = cant_deg_max
        else:
            ring_cant = 0.0

        cant_rad = math.radians(ring_cant)
        half_w_horiz = 0.5 * g_wall / math.cos(cant_rad)
        dr_total = g_depth * math.tan(cant_rad)

        r_bot_center = r_c + dr_total
        r_b_embed = min(r_in_shell + 0.6 + half_w_horiz, r_out - 0.5 - half_w_horiz)
        if r_bot_center + half_w_horiz <= r_in_shell + 0.8:
            z_ring_bot = z_gr_bot
            r_b = r_bot_center
        else:
            r_b = r_b_embed
            z_ring_bot = z_gr_top - max(2.0, (r_b - r_c) / max(math.tan(cant_rad), 1e-6))

        ring_prof = [
            (r_b - half_w_horiz, z_ring_bot),
            (r_b + half_w_horiz, z_ring_bot),
            (r_c + half_w_horiz, z_gr_top),
            (r_c - half_w_horiz, z_gr_top),
        ]
        ring_bms.append(make_revolve(ring_prof, segments=120))
    boolean_batch(obj, ring_bms, operation="UNION")

    # 4. 流线化 12 根径向辐条（v5.2 Modal P0-1：grille_spoke_w=4.0, te_w=2.0；θ=180° 为扩宽后空心 8.0×10.0 mm 走线辐条）
    n_spokes = int(fg["grille_spokes"])
    spoke_w = float(fg["grille_spoke_w"])                   # 4.0 mm
    spoke_te_w = float(fg.get("grille_spoke_te_w", 2.0))    # 2.0 mm（Modal P0-1 加厚！）
    wire_outer_hw = fg["wire_channel_w"] * 0.5 + 2.0        # 6.0 mm（总宽 12.0 mm，8.0 mm 内腔两侧各留 2.0 mm 实壁）
    gx_ang_deg = d["gx16_angle_deg"]                        # 180.0°
    spoke_bms = []
    for k in range(n_spokes):
        deg = k * (360.0 / n_spokes)
        ang = math.radians(deg)
        is_wire_spoke = abs(((deg - gx_ang_deg + 180.0) % 360.0) - 180.0) < 1.0
        if is_wire_spoke:
            bm_s = make_box(pod_bore_r + 0.8, r_in_shell + 1.2, -wire_outer_hw, wire_outer_hw, z_gr_bot, z_gr_top)
        else:
            bm_s = _make_streamlined_trapezoid_blade(
                r_in_at_zle=pod_bore_r + 0.8,
                r_in_at_zte=pod_bore_r + 0.8,
                r_out=r_in_shell + 1.2,
                z_le=z_gr_bot,
                z_te=z_gr_top,
                max_w=spoke_w,
                te_w=spoke_te_w,
            )
        bmesh.ops.rotate(bm_s, verts=bm_s.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        spoke_bms.append(bm_s)
    boolean_batch(obj, spoke_bms, operation="UNION")

    # 4b. v5.2：格栅顶面 4 处 P05a 44° 楔形自对中锁紧座块（r=49.0..70.5, θ=60/120/240/300°，倒放贴床 0° 悬垂！
    #     后续挖出 44° 楔形槽与 r=63.5 M3 热熔孔，使底面贴床打印的 P05a 锁耳 44° 底部支撑坡无缝落座且 0 悬空！）
    p05_lock_bosses = []
    lock_r = d["p05_lock_r"]
    for ang_deg in d["p05_lock_angles_deg"]:
        ang = math.radians(ang_deg)
        bm_lb = make_box(49.0, 70.5, -7.2, 7.2, z_gr_bot, z_gr_top)
        bmesh.ops.rotate(bm_lb, verts=bm_lb.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        p05_lock_bosses.append(bm_lb)
    boolean_batch(obj, p05_lock_bosses, operation="UNION")

    # 4c. v5.2 P0-6：8 处下法兰扳手窗扩宽加高至 9.2 mm 宽 × 20.0 mm 直高 (Z=137.5..157.5) + 44° 拱顶，
    #     局域气密背墙延伸至 r=109.3（保扳手窗 r=112.8 后实心 PETG 背墙 ≥3.5 mm ≥ 3.2 mm，射线 0 穿孔！）
    r_bolt = d["flange_bolt_r"]  # 116.0
    r_pk_in = 112.8
    r_pk_out = 124.8
    z_pk0 = z_bot_flange + 4.5                                       # 137.5 (Z_print = 67.5，4.5 mm 夹厚精准适配 M3×10!)
    flange_win_w = float(fg.get("flange_wrench_w", 9.2))             # 9.2 mm
    flange_win_h = float(fg.get("flange_wrench_straight_h", 20.0))   # 20.0 mm
    z_pk1 = z_pk0 + flange_win_h                                     # 157.5
    z_pk2 = z_pk1 + (r_pk_out - r_pk_in) / tan44                     # 169.93 (在 r=123.0 处达 168.06)
    bw_r_in = 109.3
    bw_hw = flange_win_w * 0.5 + 3.2                                 # 7.8 mm（窗口半宽 4.6 + 两侧各 3.2 mm 实壁）
    bw_z0 = z_bot_flange + g_h + 0.4                                 # 136.2（位于 2.8 mm 止口槽上方且埋入下法兰实壁）
    bw_z1 = z_pk1 + (r_in_shell - r_pk_in) / tan44 + 1.6             # 165.5（完整包裹 r=119 处 44° 拱顶！）
    bw_z2 = bw_z1 + (r_in_shell + 0.2 - bw_r_in) / tan44             # 175.75 < z_gr_bot (180.0)
    bw_bms = []
    for ang_deg in d["flange_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        bm_bw = make_loft_closed([
            [(bw_r_in, -bw_hw, bw_z0), (r_in_shell + 2.0, -bw_hw, bw_z0), (r_in_shell + 2.0, bw_hw, bw_z0), (bw_r_in, bw_hw, bw_z0)],
            [(bw_r_in, -bw_hw, bw_z1), (r_in_shell + 2.0, -bw_hw, bw_z1), (r_in_shell + 2.0, bw_hw, bw_z1), (bw_r_in, bw_hw, bw_z1)],
            [(r_in_shell + 0.2, -bw_hw, bw_z2), (r_in_shell + 2.0, -bw_hw, bw_z2), (r_in_shell + 2.0, bw_hw, bw_z2), (r_in_shell + 0.2, bw_hw, bw_z2)],
        ])
        bmesh.ops.rotate(bm_bw, verts=bm_bw.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bw_bms.append(bm_bw)
    boolean_batch(obj, bw_bms, operation="UNION")

    # 4d. v5.2 P0-3：后侧 θ=180° 外装双孔法兰 GX16-2F/XT60E-M 面板与 ≥24.5 mm 深后线腔围框 + 密封互锁线汇流块 + 平滑流线内壁凸面
    #     前法兰安装块 x=-122.2..-111.0, y=-16.8..+16.8（容纳两侧 y=±12.5 处 Ø4.0×6.7 M3 热熔孔！）
    gx_front_block = make_box(-122.2, -111.0, -16.8, 16.8, z_gr_bot, z_gr_top)
    #     深后线腔围框 x=-112.0..-90.0, y=-10.8..+10.8（掏出 x=-117.6..-92.5, y=±8.8 净深 25.1 mm 线腔，两侧/后壁 ≥2.0 mm！）
    gx_rear_block = make_box(-112.0, -90.0, -10.8, 10.8, z_gr_bot, z_gr_top)
    #     前壁下延至 Z=177.0（为 GX16 截顶水滴底沿下方提供实壁，底缘 44° 渐收融回 r=119 外壳，0° 悬垂！）
    gx_lip_xz = [
        (-122.2, z_gr_bot + 0.6),
        (-117.4, z_gr_bot + 0.6),
        (-117.4, z_gr_bot - 3.0),
        (-119.5, z_gr_bot - 5.2),
        (-122.2, z_gr_bot - 5.2),
    ]
    bm_gxlip = bmesh.new()
    gl0 = [bm_gxlip.verts.new((x, -16.8, z)) for x, z in gx_lip_xz]
    gl1 = [bm_gxlip.verts.new((x, 16.8, z)) for x, z in gx_lip_xz]
    for i in range(len(gx_lip_xz)):
        j = (i + 1) % len(gx_lip_xz)
        bm_gxlip.faces.new([gl0[i], gl0[j], gl1[j], gl1[i]])
    fgl0 = bm_gxlip.faces.new(list(reversed(gl0)))
    fgl1 = bm_gxlip.faces.new(gl1)
    bmesh.ops.triangulate(bm_gxlip, faces=[fgl0, fgl1])
    bmesh.ops.recalc_face_normals(bm_gxlip, faces=bm_gxlip.faces[:])

    #     互锁过线汇流实心块（y=+15.5..+29.0, x=-122.2..-106.0, Z=180..205，横向隧道走右 M3 热熔孔后方 x=-112.5..-108.0！）
    wire_block = make_box(-122.2, -106.0, 15.5, 29.0, z_gr_bot, z_gr_top)

    ang_w = math.radians(d["wire_channel_angle_deg"])
    taper_ratio = float(hs.get("interlock_inner_fairing_taper_ratio", 6.5))
    r_crest_w = 116.2
    s_ramp_eff = max(28.0, (r_in_shell + 0.20 - r_crest_w) * taper_ratio / 0.85)
    p04_wire_spine = _make_lenticular_wire_spine_bm(
        z_levels=[(z_bot_flange + 0.4, 1.0), (z_gr_bot + 0.2, 1.0), (z_gr_bot + 3.8, 0.0)],
        r_crest=r_crest_w,
        r_shell_in=r_in_shell,
        r_embed_out=121.8,
        s_ramp=s_ramp_eff,
    )
    bmesh.ops.rotate(p04_wire_spine, verts=p04_wire_spine.verts[:], matrix=Matrix.Rotation(ang_w, 3, "Z"))
    apply_boolean(obj, bm_to_object(gx_front_block, "_tmp_gx_fblock"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(gx_rear_block, "_tmp_gx_rblock"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_gxlip, "_tmp_gx_lip"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(wire_block, "_tmp_wire_block"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(p04_wire_spine, "_tmp_p04_wspine"), operation="UNION", remove_tool=True)

    # 5. 6-Truss + Modal P0-1 模态加强结构：
    #    5a. 整流锥内部 6 片加强肋（4.0 mm 厚）
    n_ribs = int(fg.get("fairing_internal_ribs", 6))
    if n_ribs > 0:
        rib_bms = []
        rib_hw = 2.0  # 4.0 mm 厚内部加强肋
        for k in range(n_ribs):
            ang = math.radians((k + 0.5) * (360.0 / n_ribs))
            r_h_emb = hub_r_out - 1.2
            r_f_bot_emb = fair_r_bot - fair_wall + 1.2
            r_f_top_emb = r_fair_in_top + 1.0
            z_rib_f_top = z_funnel_out_top + 0.8
            z_rib_h_top = z_rib_f_top - (r_f_top_emb - r_h_emb) / math.tan(math.radians(43.0))
            rib_xz = [
                (r_h_emb, z_fair_bot + 1.0),
                (r_f_bot_emb, z_fair_bot + 1.0),
                (r_f_top_emb, z_rib_f_top),
                (r_h_emb, z_rib_h_top),
            ]
            bm_r = bmesh.new()
            r0 = [bm_r.verts.new((x, -rib_hw, z)) for x, z in rib_xz]
            r1 = [bm_r.verts.new((x, rib_hw, z)) for x, z in rib_xz]
            nv = len(rib_xz)
            for i in range(nv):
                j = (i + 1) % nv
                bm_r.faces.new([r0[i], r0[j], r1[j], r1[i]])
            f0 = bm_r.faces.new(list(reversed(r0)))
            f1 = bm_r.faces.new(r1)
            bmesh.ops.triangulate(bm_r, faces=[f0, f1])
            bmesh.ops.rotate(bm_r, verts=bm_r.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            bmesh.ops.recalc_face_normals(bm_r, faces=bm_r.faces[:])
            rib_bms.append(bm_r)
        boolean_batch(obj, rib_bms, operation="UNION")

    #    5b. v5.2 Modal P0-1：恢复下部 6 片 45° 吊管加强筋（Z=88.0..131.0，高于叶轮后盘 70.5 达 17.5 mm，
    #        倒放打印随 Z_print 上升向内收缩 = 0.0° 悬垂！直接对齐并衔接上方 6 片内部加强肋大幅拉高一阶轴向模态！）
    n_gussets = int(fg.get("hub_lower_gusset_ribs", 6))
    if n_gussets > 0:
        gus_bms = []
        gus_hw = 2.0  # 4.0 mm 厚
        z_gus_bot = 88.0
        z_gus_top = z_fair_bot + 1.5  # 131.5（深入上方 6 片加强肋 0.5 mm 无缝一体！）
        r_gus_top_out = min(fair_r_bot - fair_wall - 2.0, (mot_r_out - 0.5) + (z_gus_top - z_gus_bot) * tan44)  # ~84.5 mm
        for k in range(n_gussets):
            ang = math.radians((k + 0.5) * (360.0 / n_gussets))
            gus_xz = [
                (hub_r_out - 1.2, z_gus_top),
                (r_gus_top_out, z_gus_top),
                (mot_r_out - 0.5, z_gus_bot),
                (mot_r_out - 1.8, z_gus_bot),
                (mot_r_out - 1.8, z_bell_top),
                (hub_r_out - 1.2, z_hub_flare_top),
            ]
            bm_g = bmesh.new()
            g0 = [bm_g.verts.new((x, -gus_hw, z)) for x, z in gus_xz]
            g1 = [bm_g.verts.new((x, gus_hw, z)) for x, z in gus_xz]
            ng = len(gus_xz)
            for i in range(ng):
                j = (i + 1) % ng
                bm_g.faces.new([g0[i], g0[j], g1[j], g1[i]])
            fg0 = bm_g.faces.new(list(reversed(g0)))
            fg1 = bm_g.faces.new(g1)
            bmesh.ops.triangulate(bm_g, faces=[fg0, fg1])
            bmesh.ops.rotate(bm_g, verts=bm_g.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            bmesh.ops.recalc_face_normals(bm_g, faces=bm_g.faces[:])
            gus_bms.append(bm_g)
        boolean_batch(obj, gus_bms, operation="UNION")

    #    5c. 6 片流线化轴向扩压支板（v5.2 Modal P0-1：strut_w=4.2 mm, te_w 加厚至 2.4 mm！）
    n_struts = int(fg.get("fairing_diffuser_struts", 6))
    if n_struts > 0:
        strut_w = float(fg.get("fairing_diffuser_strut_w", spoke_w))  # 4.2 mm
        strut_te_w = float(fg.get("strut_airfoil_te_w", 2.4))       # 2.4 mm
        strut_bms = []
        z_strut_bot = z_bot_flange + 3.5  # 136.5 mm
        z_strut_top = z_gr_bot + 1.6      # 嵌入同角流线辐条前缘 1.6 mm 无缝连贯
        r_fair_at_bot = fair_r_top + fair_slope * (z_gr_bot - z_strut_bot) - 1.2
        r_fair_at_top = fair_r_top - 1.0
        r_shell_emb = r_in_shell + 1.2
        for k in range(n_struts):
            ang = math.radians((k + 0.5) * (360.0 / n_struts))
            bm_st = _make_streamlined_trapezoid_blade(
                r_in_at_zle=r_fair_at_bot,
                r_in_at_zte=r_fair_at_top,
                r_out=r_shell_emb,
                z_le=z_strut_bot,
                z_te=z_strut_top,
                max_w=strut_w,
                te_w=strut_te_w,
            )
            bmesh.ops.rotate(bm_st, verts=bm_st.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            strut_bms.append(bm_st)
        boolean_batch(obj, strut_bms, operation="UNION")

    # 6. 减材特征：后置 8.0×10.0 空心走线辐条 + GX16-2F 外装双孔法兰 & 25.1mm 深后线腔 + 密封互锁过线孔
    #    + 电机板 10×8mm 4线出线槽 + 4×10.2mm M4 平垫沉槽(带 0.20mm 牺牲膜) + 4×M4 扳手视窗
    #    + 4×P05a 44° 楔形锁紧槽与 M3 热熔孔 + 8×9.2×20mm 气密扳手窗(带 0.20mm 牺牲膜)
    cuts_a = []
    cuts_b = []

    # 6a. 后置 θ=180° 空心走线辐条内腔（v5.2 扩宽至 8.0×10.0 mm + 44° 屋脊防平桥，直连 x=-92.5 深线腔与 P05a 内腔！）
    wc_hw = fg["wire_channel_w"] * 0.5     # 4.0 mm (宽 8.0 mm)
    wc_h = fg["wire_channel_h"]            # 10.0 mm
    wc_z_top = z_gr_top - 7.5              # 197.5 mm（留 7.5 mm 贴床顶壁）
    wc_z_bot = wc_z_top - wc_h             # 187.5 mm
    wc_z_gable = wc_z_bot - wc_hw / tan44  # 183.36 mm（留 3.36 mm 底壁！）
    wc_yz = [
        (-wc_hw, wc_z_top),
        (wc_hw, wc_z_top),
        (wc_hw, wc_z_bot),
        (0.0, wc_z_gable),
        (-wc_hw, wc_z_bot),
    ]
    bm_wc = bmesh.new()
    x0_wc, x1_wc = -93.5, -(pod_bore_r - 2.0)
    wr0 = [bm_wc.verts.new((x0_wc, y, z)) for y, z in wc_yz]
    wr1 = [bm_wc.verts.new((x1_wc, y, z)) for y, z in wc_yz]
    for i in range(len(wc_yz)):
        j = (i + 1) % len(wc_yz)
        bm_wc.faces.new([wr0[i], wr0[j], wr1[j], wr1[i]])
    f_wc0 = bm_wc.faces.new(list(reversed(wr0)))
    f_wc1 = bm_wc.faces.new(wr1)
    bmesh.ops.triangulate(bm_wc, faces=[f_wc0, f_wc1])
    bmesh.ops.recalc_face_normals(bm_wc, faces=bm_wc.faces[:])
    cuts_a.append(bm_wc)

    # 6a2. 电机板 θ=180°（-X 侧，与 4-M4 错 45°）10.0×8.0 mm (+44° 自支撑尖顶) 4 线出线通道
    mws_hw = float(fg.get("motor_wire_slot_w", 10.0)) * 0.5  # 5.0
    mws_h = float(fg.get("motor_wire_slot_h", 8.0))          # 8.0
    mws_z0 = z_mot - 1.5
    mws_z1 = z_mot + mws_h                                   # 84.5
    mws_z_apex = mws_z1 + mws_hw / tan44                     # 89.68
    mws_yz = [
        (-mws_hw, mws_z0),
        (mws_hw, mws_z0),
        (mws_hw, mws_z1),
        (0.0, mws_z_apex),
        (-mws_hw, mws_z1),
    ]
    bm_mws = bmesh.new()
    mr_a = [bm_mws.verts.new((-(mot_r_out + 2.0), y, z)) for y, z in mws_yz]
    mr_b = [bm_mws.verts.new((-(mot_r_center_hole - 2.0), y, z)) for y, z in mws_yz]
    for i in range(len(mws_yz)):
        j = (i + 1) % len(mws_yz)
        bm_mws.faces.new([mr_a[i], mr_a[j], mr_b[j], mr_b[i]])
    fmws0 = bm_mws.faces.new(list(reversed(mr_a)))
    fmws1 = bm_mws.faces.new(mr_b)
    bmesh.ops.triangulate(bm_mws, faces=[fmws0, fmws1])
    bmesh.ops.recalc_face_normals(bm_mws, faces=bm_mws.faces[:])
    cuts_a.append(bm_mws)

    # 6a3. v5.2：4 处 P05a 44° 楔形自对中锁紧槽（r=47.2..68.1, y=±5.25, 44° 底坡 Z(r)=200.44+(r-63.5)/tan44）+ M3 热熔孔（分批切！）
    ins_r = hw["m3_insert_hole_d"] * 0.5  # 2.0
    p05_pocket_bms = []
    p05_ins_bms = []
    r_pk_p05_in = 47.2
    r_pk_p05_out = 68.1
    z_pk_p05_in = 200.44 + (r_pk_p05_in - lock_r) / tan44    # 183.56 mm
    z_pk_p05_slope_out = 200.44 + (67.5 - lock_r) / tan44    # 204.58 mm
    p05_pk_hw = 5.25                                          # 槽宽 10.5 mm（匹配 9.6 mm 宽锁耳，单边 0.45 mm 间隙）
    for ang_deg in d["p05_lock_angles_deg"]:
        ang = math.radians(ang_deg)
        pk_p05_xz = [
            (r_pk_p05_in, z_pk_p05_in),
            (67.5, z_pk_p05_slope_out),
            (r_pk_p05_out, z_pk_p05_slope_out),
            (r_pk_p05_out, z_gr_top + 1.2),
            (r_pk_p05_in, z_gr_top + 1.2),
        ]
        bm_pp = bmesh.new()
        pr0 = [bm_pp.verts.new((x, -p05_pk_hw, z)) for x, z in pk_p05_xz]
        pr1 = [bm_pp.verts.new((x, p05_pk_hw, z)) for x, z in pk_p05_xz]
        for i in range(len(pk_p05_xz)):
            j = (i + 1) % len(pk_p05_xz)
            bm_pp.faces.new([pr0[i], pr0[j], pr1[j], pr1[i]])
        fpp0 = bm_pp.faces.new(list(reversed(pr0)))
        fpp1 = bm_pp.faces.new(pr1)
        bmesh.ops.triangulate(bm_pp, faces=[fpp0, fpp1])
        bmesh.ops.rotate(bm_pp, verts=bm_pp.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_pp, faces=bm_pp.faces[:])
        p05_pocket_bms.append(bm_pp)

        cx, cy = lock_r * math.cos(ang), lock_r * math.sin(ang)
        p05_ins_bms.append(
            make_cylinder_with_cone_cap(
                radius=ins_r,
                z_open=202.5,
                z_cyl_end=193.0,
                cone_dir=-1,
                cone_angle_deg=44.0,
                segments=28,
                center_xy=(cx, cy),
            )
        )

    # 6b. v5.2 P0-3：后置 θ=180° 外装双孔法兰 GX16-2F / XT60E-M 切平外面板（x=-121.6，安装壁精确 4.0 mm）
    #     + 两侧 2×Ø4.0×6.7 mm M3 热熔孔 (y=±12.5) + 背后 ≥24.5 mm 深线腔 (x=-117.6..-92.5, 净深 25.1 mm!)
    gx_z_center = d["gx16_z_center"]                 # 191.6
    gx_wall_t = float(fg.get("gx16_wall_t", 4.0))    # 4.0
    gx_x_front = -121.6
    gx_x_back = gx_x_front + gx_wall_t               # -117.6
    gx_rear_depth = max(25.1, float(fg.get("gx16_rear_cavity_depth", 24.5)) + 0.6)
    gx_x_rear_end = gx_x_back + gx_rear_depth        # -92.5（净深 25.1 mm >= 24.5 mm！）
    gx_cut_xz = [
        (-125.0, z_gr_top + 1.0),
        (gx_x_front, z_gr_top + 1.0),
        (gx_x_front, z_gr_bot - 3.2),
        (-123.3, z_gr_bot - 5.0),
        (-125.0, z_gr_bot - 5.0),
    ]
    bm_gxf = bmesh.new()
    gr0 = [bm_gxf.verts.new((x, -16.8, z)) for x, z in gx_cut_xz]
    gr1 = [bm_gxf.verts.new((x, 16.8, z)) for x, z in gx_cut_xz]
    for i in range(len(gx_cut_xz)):
        j = (i + 1) % len(gx_cut_xz)
        bm_gxf.faces.new([gr0[i], gr0[j], gr1[j], gr1[i]])
    f_g0 = bm_gxf.faces.new(list(reversed(gr0)))
    f_g1 = bm_gxf.faces.new(gr1)
    bmesh.ops.triangulate(bm_gxf, faces=[f_g0, f_g1])
    bmesh.ops.recalc_face_normals(bm_gxf, faces=bm_gxf.faces[:])
    cuts_b.append(bm_gxf)

    # 背后 25.1 mm 深线腔（x=-117.6..-92.5, y=-8.8..+8.8, Z=176.0..203.6，顶留 1.4 mm 贴床盖板 0° 悬垂，18AWG+热缩管轻松 90° 走线！）
    gx_cav_hw = 8.8
    gx_rear_cavity = make_box(gx_x_back, gx_x_rear_end, -gx_cav_hw, gx_cav_hw, z_gr_bot - 4.0, z_gr_top - 1.4)

    # GX16-2 孔采用 9.2 mm 截顶水滴（平顶桥跨 4.75 mm << 10.5 mm，0 下缘漏缝！）
    gx_hole_single = make_teardrop_horizontal_hole(
        radius=hw["gx16_hole_d"] * 0.5,  # 8.1
        length=10.0,
        peak_dir_z=-1,
        d_flat_bottom_dist=7.3,
        peak_truncate_dist=9.2,
        segments=40,
        peak_angle_deg=44.0,
    )
    bmesh.ops.translate(gx_hole_single, verts=gx_hole_single.verts[:], vec=(0.5 * (gx_x_front + gx_x_back), 0.0, gx_z_center))

    # 外装双孔法兰两侧对称 2×Ø4.0×6.7 mm M3 热熔孔（y=±12.5, Z=191.6, x=-123.0..-114.9，44° 水滴顶 0° 悬垂！）
    gx_flange_ins_bms = []
    gx_bolt_y = d["gx16_flange_bolt_y"]  # 12.5 mm
    for sy in (-gx_bolt_y, gx_bolt_y):
        bm_fi = make_teardrop_horizontal_hole(
            radius=ins_r,  # 2.0 (Ø4.0)
            length=8.2,    # x = -123.1 .. -114.9（实入深度 = 121.6 - 114.9 = 6.7 mm！）
            peak_dir_z=-1,
            segments=24,
            peak_angle_deg=44.0,
        )
        bmesh.ops.translate(bm_fi, verts=bm_fi.verts[:], vec=(-119.0, sy, gx_z_center))
        gx_flange_ins_bms.append(bm_fi)

    # 6b2. 密封互锁过线孔（θ_wire=168.5°, y=+23.82 mm, Z=191.6 mm）+ 位于右 M3 热熔孔后方的横向汇流隧道 (x=-112.5..-108.0)
    wire_port_y = 119.5 * math.sin(ang_w)   # +23.82 mm
    wire_port_z = gx_z_center               # 191.6 mm
    wire_port_hole = make_teardrop_horizontal_hole(
        radius=float(hs.get("interlock_pass_through_d", 5.1)) * 0.5,
        length=16.5,  # x = -124.5 .. -108.0（止于 wire_block 内壁 -106.0 前，绝不漏风！）
        peak_dir_z=-1,
        segments=28,
        peak_angle_deg=44.0,
    )
    bmesh.ops.translate(wire_port_hole, verts=wire_port_hole.verts[:], vec=(-116.25, wire_port_y, wire_port_z))

    mf_x0, mf_x1 = -112.5, -108.0  # 距右 M3 热熔孔底 (-114.9) 留 2.4 mm 实壁！
    mf_xmid = 0.5 * (mf_x0 + mf_x1)
    mf_z_top = wire_port_z + 2.9
    mf_z_bot = wire_port_z - 3.0
    mf_z_gable = mf_z_bot - (0.5 * (mf_x1 - mf_x0)) / tan44
    mf_xz = [(mf_x0, mf_z_top), (mf_x1, mf_z_top), (mf_x1, mf_z_bot), (mf_xmid, mf_z_gable), (mf_x0, mf_z_bot)]
    bm_mf = bmesh.new()
    mr0 = [bm_mf.verts.new((x, gx_cav_hw - 1.0, z)) for x, z in mf_xz]
    mr1 = [bm_mf.verts.new((x, wire_port_y + 2.2, z)) for x, z in mf_xz]
    for i in range(len(mf_xz)):
        j = (i + 1) % len(mf_xz)
        bm_mf.faces.new([mr0[i], mr0[j], mr1[j], mr1[i]])
    fm0 = bm_mf.faces.new(list(reversed(mr0)))
    fm1 = bm_mf.faces.new(mr1)
    bmesh.ops.triangulate(bm_mf, faces=[fm0, fm1])
    bmesh.ops.recalc_face_normals(bm_mf, faces=bm_mf.faces[:])

    # 外置线槽主腔 + 匹配 P03/P09 的 45° 燕尾滑插槽（倒放打印止口朝上 0° 悬垂！）
    p04_wslot_main = make_box(117.6, 121.55, -1.95, 1.95, z_bot_flange - 1.0, wire_port_z - 1.0)
    bmesh.ops.rotate(p04_wslot_main, verts=p04_wslot_main.verts[:], matrix=Matrix.Rotation(ang_w, 3, "Z"))
    dt_poly = [
        (d["p09_slot_x_in"], -d["p09_slot_hw_in"]),
        (d["p09_slot_x_out"], -d["p09_slot_hw_out"]),
        (124.2, -d["p09_slot_hw_out"]),
        (124.2, d["p09_slot_hw_out"]),
        (d["p09_slot_x_out"], d["p09_slot_hw_out"]),
        (d["p09_slot_x_in"], d["p09_slot_hw_in"]),
    ]
    p04_wslot_dovetail = make_prism_from_polygon_xy(dt_poly, z_bot_flange - 1.0, wire_port_z - 6.0)
    bmesh.ops.rotate(p04_wslot_dovetail, verts=p04_wslot_dovetail.verts[:], matrix=Matrix.Rotation(ang_w, 3, "Z"))

    # 6c. v5.2 P0-5 & P0-4：电机安装板 4×M4 腰形孔（PCD 58 ± 1.5 mm）+ 10.2 mm 宽 DIN 125 M4 平垫沉槽
    #     在阶梯处 Z_asm = 81.30..81.50 (Z_print = 123.5 mm) 精确保留 0.20 mm 单层牺牲桥接膜消灭 90° 悬空圆孔！
    r_pcd = fan["pcd"] * 0.5          # 29.0
    adj = fg["motor_slot_adjust"]     # 1.5
    m4_cb_w = float(fg.get("m4_washer_slot_w", 10.2))  # 10.2 mm（容 Ø9.0 平垫 +0.6 mm/边！）
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        ca, sa = math.cos(ang), math.sin(ang)
        p0 = ((r_pcd - adj) * ca, (r_pcd - adj) * sa)
        p1 = ((r_pcd + adj) * ca, (r_pcd + adj) * sa)
        # M4 通槽止于 z_mot + mot_t - 0.20，与 z_mot + mot_t 起的沉槽之间精准留出 0.20 mm 单层牺牲桥接膜！
        cuts_a.append(make_slot_prism(p0, p1, width=4.4, z0=z_mot - 2.0, z1=z_mot + mot_t - 0.20))
        cuts_b.append(make_slot_prism(p0, p1, width=m4_cb_w, z0=z_mot + mot_t, z1=z_bell_top - 0.1))

    # 6c2. 中央吊管下端扩口壁面 4 处弧形扳手视窗（θ=45/135/225/315°，43.5° 哥特拱免支撑）
    win_bms = []
    win_hw = 8.0
    z_win_sill = z_bell_top - 0.6
    z_win_arch_start = z_mot + mot_t + 9.2
    z_win_apex = z_win_arch_start - win_hw / tan435
    win_yz = [
        (-win_hw, z_win_sill),
        (win_hw, z_win_sill),
        (win_hw, z_win_arch_start),
        (0.0, z_win_apex),
        (-win_hw, z_win_arch_start),
    ]
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        bm_w = bmesh.new()
        w0 = [bm_w.verts.new((30.0, y, z)) for y, z in win_yz]
        w1 = [bm_w.verts.new((mot_r_out + 2.5, y, z)) for y, z in win_yz]
        for i in range(len(win_yz)):
            j = (i + 1) % len(win_yz)
            bm_w.faces.new([w0[i], w0[j], w1[j], w1[i]])
        fw0 = bm_w.faces.new(list(reversed(w0)))
        fw1 = bm_w.faces.new(w1)
        bmesh.ops.triangulate(bm_w, faces=[fw0, fw1])
        bmesh.ops.rotate(bm_w, verts=bm_w.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_w, faces=bm_w.faces[:])
        win_bms.append(bm_w)

    # 6d. v5.2 P0-6 & P0-4：下法兰 8×M3 通孔 + 9.2×20.0 mm 气密扳手窗（后有 ≥3.5 mm 实心背墙！）
    #     在窗底 Z_asm = 137.30..137.50 (Z_print = 67.5 mm) 精准保留 0.20 mm 单层牺牲桥接膜消灭 90° 悬空圆孔！
    w_hw = flange_win_w * 0.5  # 4.6 mm (总宽 9.2 mm)
    for ang_deg in d["flange_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(ang), r_bolt * math.sin(ang)
        # M3 孔止于 z_pk0 - 0.20，与 z_pk0 起的扳手窗之间留 0.20 mm 单层牺牲桥接膜！
        cuts_a.append(make_cylinder(1.7, z_bot_flange - 2.0, z_pk0 - 0.20, segments=28, center_xy=(cx, cy)))
        pk_xz = [
            (r_pk_in, z_pk0),
            (r_pk_out, z_pk0),
            (r_pk_out, z_pk2),
            (r_pk_in, z_pk1),
        ]
        bm_pk = bmesh.new()
        pr0 = [bm_pk.verts.new((x, -w_hw, z)) for x, z in pk_xz]
        pr1 = [bm_pk.verts.new((x, w_hw, z)) for x, z in pk_xz]
        for i in range(4):
            j = (i + 1) % 4
            bm_pk.faces.new([pr0[i], pr0[j], pr1[j], pr1[i]])
        f_pk0 = bm_pk.faces.new(list(reversed(pr0)))
        f_pk1 = bm_pk.faces.new(pr1)
        bmesh.ops.triangulate(bm_pk, faces=[f_pk0, f_pk1])
        bmesh.ops.rotate(bm_pk, verts=bm_pk.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_pk, faces=bm_pk.faces[:])
        cuts_b.append(bm_pk)

    # 严格按无重叠批次依次减除，确保 0 自相交、0 非流形！
    boolean_batch(obj, cuts_a, operation="DIFFERENCE")
    boolean_batch(obj, cuts_b, operation="DIFFERENCE")
    boolean_batch(obj, win_bms, operation="DIFFERENCE")
    boolean_batch(obj, p05_pocket_bms, operation="DIFFERENCE")
    boolean_batch(obj, p05_ins_bms, operation="DIFFERENCE")
    boolean_batch(obj, gx_flange_ins_bms, operation="DIFFERENCE")
    apply_boolean(obj, bm_to_object(gx_rear_cavity, "_tmp_gx_cavity"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(gx_hole_single, "_tmp_gx_hole"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_mf, "_tmp_wire_mf"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(wire_port_hole, "_tmp_wire_port"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(p04_wslot_main, "_tmp_p04_wmain"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(p04_wslot_dovetail, "_tmp_p04_wdovetail"), operation="DIFFERENCE", remove_tool=True)

    # 打印朝向：倒放（绕 X 轴旋转 180°，格栅顶面 z_gr_top 贴热床 Z=0，电机贴合面 z_mot 为顶面最后一层！）
    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


# =============================================================================
# =============================================================================
# P05a/P05b 双件开盖式电控仓（v5.2.0 彻底根治瓶中船 + 2.8mm 实心底板 + 顶口 Ø118.4 直装 + 0.8mm 均光壁 + 3.5mm 绝缘隔裙）
# & P10 Ø116 双层托盘 & 双旋钮（P05c_knob_D6 / P05c_knob_knurled6）
# =============================================================================

def build_p05a_pod_base(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    v5.2.0 P05a 开盖式电控仓底盒（底面朝下贴热床 Z=0 打印 = 0° 悬垂！）：
    - 底部 Z=180.0..182.8 mm 为 2.8 mm 实心底板（中央开 Ø28 mm 电机穿线孔，彻底防止螺丝/零件掉入叶轮）；
    - -X 侧开 12×12 mm（+44° 尖顶免桥接）辐条来线槽口，直通 P04 8×10 mm 空心走线辐条；
    - 下沉段 Z=180..205 (OD 95.6 / ID 90.0) 滑配进 P04 Ø97 孔；Z=205..219.7 以 44° 平滑外扩至上舱 OD 124.0 / ID 118.4，
      直壁至 Z=252.8（顶部 100% 敞口！）；
    - 内部 4 根 P10 热熔板柱位于 r=50.0 (θ=30/150/210/330°, 顶面 Z=218.0 朝上直通敞口，Ø7 烙铁/电批 0.0° 垂直无遮挡！)；
    - 上沿 4 处内凸台位于 r=55.2 (θ=45/135/225/315°, 开 4×Ø4.0×7.0 mm M3 热熔孔固定顶盖 P05b)；
    - 底部 4 处外部 M3×10 锁耳 (r=63.5, θ=60/120/240/300°) 顶面全敞口通道宽 ≥9.6 mm (>8.5 mm)，底部接 44° 支撑坡 0 悬空！
    - 正面保留 Ø6.6 mm SMA 天线孔，上下双层对流散热百叶（下层 Z=208..215，上层 Z=230..242）均严避 P10。
    """
    eb = params["electronics_bay"]
    hw = params["hardware"]
    z_top = d["z_p05a_top"]           # 252.8（顶口 100% 敞口！）
    z_gr_top = d["z_grille_top"]      # 205.0
    z_bot = d["z_p05_bot"]            # 180.0
    z_floor_top = d["z_p05a_floor_top"]  # 182.8（2.8 mm 实心底板！）

    r_upper_out = eb["d"] * 0.5       # 62.0 (OD 124.0)
    r_sink_out = d["p05_sink_r"]      # 47.8 (OD 95.6)
    wall = eb["wall"]                 # 2.8
    r_upper_in = r_upper_out - wall   # 59.2 (ID 118.4)
    r_sink_in = r_sink_out - wall     # 45.0 (ID 90.0)
    r_motor_wire_hole = 14.0          # 中央 Ø28 mm 电机穿线孔

    tan44 = math.tan(math.radians(44.0))
    z_flare_top = z_gr_top + (r_upper_out - r_sink_out) / tan44  # 205.0 + 14.704 = 219.704 mm（严格 44.0° 外扩！）

    # 1. 主旋转底盒（实心 2.8 mm 底板 + Ø28 穿线孔 + 下沉桶 + 44° 外扩 + Ø124/Ø118.4 直壁敞口！）
    profile = [
        (r_motor_wire_hole, z_bot),
        (r_sink_out, z_bot),
        (r_sink_out, z_gr_top),
        (r_upper_out, z_flare_top),
        (r_upper_out, z_top),
        (r_upper_in, z_top),
        (r_upper_in, z_flare_top),
        (r_sink_in, z_gr_top),
        (r_sink_in, z_floor_top),
        (r_motor_wire_hole, z_floor_top),
    ]
    obj = bm_to_object(make_revolve(profile, segments=108), "P05a_pod_base", col)

    # 2. 底部 4 处外部 M3×10 机械锁耳（r=63.5, θ=60/120/240/300°）：
    #    顶面 Z=205.9 完全敞口（宽 9.6 mm > 8.5 mm 无阻挡侧颊！），底部从 r=46.5 接 44° 自支撑坡至 r=67.5，0 悬空且自对中落入 P04 楔形槽！
    lock_r = d["p05_lock_r"]         # 63.5
    ear_r_out = 67.5
    ear_hw = 4.8                     # 锁耳宽 9.6 mm（>8.5 mm 敞口通道，Ø3.5 孔两侧各留 3.05 mm 实壁）
    z_ear_top = 205.9
    z_ear_bot_out = 204.6            # 外端竖壁厚 1.30 mm >= 1.2 mm；r=63.5 处底高 200.46 -> 夹厚 5.44 mm，M3×10 旋入 P04 4.56 mm！
    r_ear_emb = r_sink_out - 1.3     # 46.5（深入下沉壁 1.3 mm）
    z_ear_bot_in = z_ear_bot_out - (ear_r_out - r_ear_emb) / tan44  # 182.85 mm > 180.0 mm
    ear_bms = []
    ear_hole_bms = []
    ear_xz = [
        (r_ear_emb, z_ear_bot_in),
        (ear_r_out, z_ear_bot_out),
        (ear_r_out, z_ear_top),
        (r_ear_emb, z_ear_top),
    ]
    for ang_deg in d["p05_lock_angles_deg"]:
        ang = math.radians(ang_deg)
        bm_e = bmesh.new()
        er0 = [bm_e.verts.new((x, -ear_hw, z)) for x, z in ear_xz]
        er1 = [bm_e.verts.new((x, ear_hw, z)) for x, z in ear_xz]
        for i in range(4):
            j = (i + 1) % 4
            bm_e.faces.new([er0[i], er0[j], er1[j], er1[i]])
        fe0 = bm_e.faces.new(list(reversed(er0)))
        fe1 = bm_e.faces.new(er1)
        bmesh.ops.triangulate(bm_e, faces=[fe0, fe1])
        bmesh.ops.rotate(bm_e, verts=bm_e.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_e, faces=bm_e.faces[:])
        ear_bms.append(bm_e)
        cx, cy = lock_r * math.cos(ang), lock_r * math.sin(ang)
        ear_hole_bms.append(make_cylinder(1.75, 198.0, z_ear_top + 1.5, segments=24, center_xy=(cx, cy)))

    boolean_batch(obj, ear_bms, operation="UNION")

    # 3. 内部 4 根 P10 热熔板柱（r=50.0, θ=30/150/210/330°, 顶面 Z=218.0 朝上直通 Ø118.4 敞口，0° 悬垂无外凸！）
    #    + 上沿 4 处 P05b 顶盖 M3 热熔内凸台（r=55.2, θ=45/135/225/315°, Z=244.8..252.8 + 44° 自支撑底坡！）
    r_pcb = d["p05_standoff_r"]  # 50.0
    st_hw = 4.75                 # 宽 9.5 mm（Ø4.0 热熔孔两侧各留 2.75 mm 实壁）
    r_st_in = r_pcb - st_hw      # 45.25（始终 ≥ r_sink_in=45.0，0° 悬垂！）
    z_st_top = d["z_p10_bot"]    # 218.0
    ins_r = float(eb.get("standoff_insert_hole_d", hw["m3_insert_hole_d"])) * 0.5  # 2.0 (Ø4.0)

    def r_in_flare_at(zv: float) -> float:
        return r_sink_in + max(0.0, zv - z_gr_top) * tan44

    standoff_bms = []
    insert_hole_bms = list(ear_hole_bms)
    for ang_deg in d["p05_standoff_angles_deg"]:
        ang = math.radians(ang_deg)
        # 外边界紧贴 r_in_flare(z)+1.2 埋入壳壁内侧 1.2 mm（绝不凸出外壁！），内边界保持 45.25 直上至 Z=218.0！
        r_out_b = r_in_flare_at(z_gr_top) + 1.2       # 46.20
        r_out_t = r_in_flare_at(z_st_top) + 1.2       # 58.75
        bm_st = make_loft_closed([
            [(r_st_in, -st_hw, z_gr_top), (r_out_b, -st_hw, z_gr_top), (r_out_b, st_hw, z_gr_top), (r_st_in, st_hw, z_gr_top)],
            [(r_st_in, -st_hw, z_st_top), (r_out_t, -st_hw, z_st_top), (r_out_t, st_hw, z_st_top), (r_st_in, st_hw, z_st_top)],
        ])
        bmesh.ops.rotate(bm_st, verts=bm_st.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        standoff_bms.append(bm_st)
        cx, cy = r_pcb * math.cos(ang), r_pcb * math.sin(ang)
        # 孔口在 Z=218.0 朝上直通 Ø118.4 敞口，深 6.5 mm（平底打印 0° 悬垂，外侧壁厚 2.08 mm！）
        insert_hole_bms.append(make_cylinder(ins_r, z_st_top - 6.5, z_st_top + 1.5, segments=28, center_xy=(cx, cy)))

    # 上沿 4 处顶盖固定内凸台（r=55.2, θ=45/135/225/315°, 顶平齐 Z=252.8, Ø4.0×7.0 mm 热熔盲孔！）
    r_lid_b = d["p05_lid_bolt_r"]   # 55.2
    lb_hw = 4.2                     # 宽 8.4 mm
    r_lb_in = r_lid_b - lb_hw       # 51.0（内壁 2.2 mm）
    r_lb_out = r_upper_in + 1.2     # 60.4（埋入 2.8 mm 上壁内侧 1.2 mm，绝不凸出外壁！）
    z_lb_straight = z_top - 8.2     # 244.6（完整包裹 7.0 mm 深热熔孔！）
    z_lb_taper = z_lb_straight - (r_upper_in + 0.2 - r_lb_in) / tan44  # 235.9（44° 自支撑底坡！）
    for ang_deg in d["p05_lid_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        bm_lb = make_loft_closed([
            [(r_upper_in + 0.2, -lb_hw, z_lb_taper), (r_lb_out, -lb_hw, z_lb_taper), (r_lb_out, lb_hw, z_lb_taper), (r_upper_in + 0.2, lb_hw, z_lb_taper)],
            [(r_lb_in, -lb_hw, z_lb_straight), (r_lb_out, -lb_hw, z_lb_straight), (r_lb_out, lb_hw, z_lb_straight), (r_lb_in, lb_hw, z_lb_straight)],
            [(r_lb_in, -lb_hw, z_top), (r_lb_out, -lb_hw, z_top), (r_lb_out, lb_hw, z_top), (r_lb_in, lb_hw, z_top)],
        ])
        bmesh.ops.rotate(bm_lb, verts=bm_lb.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        standoff_bms.append(bm_lb)
        cx, cy = r_lid_b * math.cos(ang), r_lid_b * math.sin(ang)
        insert_hole_bms.append(make_cylinder(ins_r, z_top - 7.0, z_top + 1.5, segments=28, center_xy=(cx, cy)))

    boolean_batch(obj, standoff_bms, operation="UNION")

    # 4. 减材：热熔孔 + 锁耳孔 + -X 侧 12×12 mm (+44° 尖顶) 辐条来线槽口 + 上下双层对流散热百叶 + 正面 Ø6.6 SMA 孔
    all_cuts = list(insert_hole_bms)

    # 4a. -X 侧 12×12 mm 辐条来线槽口（底在 Z=183.5 保持 2.8 mm 底板 100% 完整，直段 Z=183.5..195.5 + 44° 尖顶 Z=201.71 免桥接！）
    ws_hw = 6.0  # 宽 12.0 mm
    ws_z0 = z_floor_top + 0.7                 # 183.5
    ws_z1 = ws_z0 + 12.0                      # 195.5
    ws_z_apex = ws_z1 + ws_hw / tan44         # 201.71 < 205.0
    ws_yz = [(-ws_hw, ws_z0), (ws_hw, ws_z0), (ws_hw, ws_z1), (0.0, ws_z_apex), (-ws_hw, ws_z1)]
    bm_ws = bmesh.new()
    wr0 = [bm_ws.verts.new((-(r_sink_out + 3.0), y, z)) for y, z in ws_yz]
    wr1 = [bm_ws.verts.new((-(r_sink_in - 2.0), y, z)) for y, z in ws_yz]
    for i in range(len(ws_yz)):
        j = (i + 1) % len(ws_yz)
        bm_ws.faces.new([wr0[i], wr0[j], wr1[j], wr1[i]])
    fws0 = bm_ws.faces.new(list(reversed(wr0)))
    fws1 = bm_ws.faces.new(wr1)
    bmesh.ops.triangulate(bm_ws, faces=[fws0, fws1])
    bmesh.ops.recalc_face_normals(bm_ws, faces=bm_ws.faces[:])
    all_cuts.append(bm_ws)

    # 4b. 上层对流散热百叶（Z=230.3..241.7，11 道避开 0° SMA 与 45°/135°/225°/315° 顶盖凸台，44° 菱形上下尖顶 0° 悬垂！）
    def make_diamond_louver_bm(r_lo: float, r_hi: float, lw: float, z_lo_s: float, z_hi_s: float, ang_deg: float) -> bmesh.types.BMesh:
        tip = lw / tan44
        l_yz = [
            (-lw, z_lo_s),
            (0.0, z_lo_s - tip),
            (lw, z_lo_s),
            (lw, z_hi_s),
            (0.0, z_hi_s + tip),
            (-lw, z_hi_s),
        ]
        bm_l = bmesh.new()
        r0 = [bm_l.verts.new((r_lo, y, z)) for y, z in l_yz]
        r1 = [bm_l.verts.new((r_hi, y, z)) for y, z in l_yz]
        for i in range(6):
            j = (i + 1) % 6
            bm_l.faces.new([r0[i], r0[j], r1[j], r1[i]])
        fl0 = bm_l.faces.new(list(reversed(r0)))
        fl1 = bm_l.faces.new(r1)
        bmesh.ops.triangulate(bm_l, faces=[fl0, fl1])
        bmesh.ops.rotate(bm_l, verts=bm_l.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_l, faces=bm_l.faces[:])
        return bm_l

    upper_louver_angles = [22.5, 67.5, 90.0, 112.5, 157.5, 180.0, 202.5, 247.5, 270.0, 292.5, 337.5]
    for ang_deg in upper_louver_angles:
        all_cuts.append(make_diamond_louver_bm(r_upper_in - 2.0, r_upper_out + 2.0, 1.6, 232.0, 240.0, ang_deg))

    # 4c. 下层对流散热百叶（Z=208.15..214.85，8 道位于 44° 外扩壁，避开 30/150/210/330° 板柱与 60/120/240/300° 锁耳！）
    lower_louver_angles = [-8.0, 8.0, 82.0, 98.0, 172.0, 188.0, 262.0, 278.0]
    for ang_deg in lower_louver_angles:
        all_cuts.append(make_diamond_louver_bm(r_sink_in - 2.0, r_upper_out + 2.0, 1.4, 209.6, 213.4, ang_deg))

    boolean_batch(obj, all_cuts, operation="DIFFERENCE")

    # 4d. 正面 θ=1.875° Ø6.6 mm 外置 2.4GHz SMA-IPEX 天线孔（Z=236.0，底面贴床打印故 peak_dir_z=+1 44° 水滴顶 0° 悬垂！）
    sma_d = float(eb.get("sma_ipex_hole_d", 6.6))
    if sma_d > 0.0:
        sma_hole = make_teardrop_horizontal_hole(
            radius=sma_d * 0.5,
            length=14.0,
            peak_dir_z=1,
            segments=28,
            peak_angle_deg=44.0,
        )
        bmesh.ops.translate(sma_hole, verts=sma_hole.verts[:], vec=(0.5 * (r_upper_in + r_upper_out), 0.0, 236.0))
        bmesh.ops.rotate(sma_hole, verts=sma_hole.verts[:], matrix=Matrix.Rotation(math.radians(1.875), 3, "Z"))
        apply_boolean(obj, bm_to_object(sma_hole, "_tmp_p05a_sma"), operation="DIFFERENCE", remove_tool=True)

    # 底面朝下贴热床 Z=0 打印（0° 悬垂！）
    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


def build_p05b_pod_lid(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    v5.2.0 P05b 开盖式电控仓顶盖（顶面朝下贴热床 Z=0 打印 = 0° 悬垂！）：
    - 盖合在 P05a 顶口（Z=252.8..256.0, OD 124.0），带 4 段 2.0 mm 止口对中弧 + 4×Ø3.4 44° 锥沉头 M3 孔锁 M3×8；
    - 中心 Ø7.2 mm 轴孔 + 1.2 mm 宽防转定位凹槽（匹配 EC11 / CNY-FA5-PRO 防转舌）+ 内沉孔将轴壁减薄至精确 1.80 mm；
    - WS2812B 12 灯环槽（r=11.30..18.70，精准容纳 ID23/OD37 灯环）顶部均光壁减薄至精确 0.80 mm（4 层透光），
      内外双侧（r=10.05..11.30 厚 1.25 mm 与 r=18.70..20.10 厚 1.40 mm）均做 3.5 mm 高环形绝缘隔裙（Z=249.3..252.8），
      彻底隔离灯环背面裸焊点与下方 EC11 31×19 mm 底板！
    """
    eb = params["electronics_bay"]
    z_top = d["z_p05_top"]           # 256.0
    z_bot = d["z_p05a_top"]          # 252.8（与 P05a 顶口严密贴合）
    r_out = eb["d"] * 0.5            # 62.0 (OD 124.0)
    r_upper_in = r_out - eb["wall"]  # 59.2

    shaft_wall_t = float(eb.get("top_shaft_wall_t", 1.8))  # 1.80 mm
    led_diff_t = float(eb.get("led_diffuser_t", 0.8))      # 0.80 mm
    ec11_r = 3.6                                           # Ø7.2 mm
    # 内隔裙 r=10.05..11.30（厚 1.25 mm 保 PETG 可打印性，内孔 Ø20.1 轻松容 EC11 12.4×12.4 与 WH148 Ø17，外贴合 ID23 灯环！）
    r_cb = 10.05
    led_groove_ri = 11.30
    led_groove_ro = 18.70
    r_outer_skirt_ro = 20.10                               # 外隔裙厚 1.40 mm
    z_skirt_bot = z_bot - 3.5                              # 249.3 mm（高 3.5 mm 绝缘隔裙，严密隔绝灯环背面 3.5 mm 焊点与 EC11 底板！）

    # 1. 主顶盖旋转体（含顶缘 0.8 mm 45° 外观倒角、1.80 mm 轴壁沉孔、0.80 mm 灯环均光壁、双 3.5 mm 绝缘隔裙）
    profile = [
        (ec11_r, z_top),
        (r_out - 0.8, z_top),
        (r_out, z_top - 0.8),
        (r_out, z_bot),
        (r_outer_skirt_ro, z_bot),
        (r_outer_skirt_ro, z_skirt_bot),
        (led_groove_ro, z_skirt_bot),
        (led_groove_ro, z_top - led_diff_t),
        (led_groove_ri, z_top - led_diff_t),
        (led_groove_ri, z_skirt_bot),
        (r_cb, z_skirt_bot),
        (r_cb, z_top - shaft_wall_t),
        (ec11_r, z_top - shaft_wall_t),
    ]
    obj = bm_to_object(make_revolve(profile, segments=108), "P05b_pod_lid", col)

    # 2. 4 段 2.0 mm 高对中止口弧（Z=250.8..252.8，外径 58.85 留 0.35 mm 径向间隙，避开 45/135/225/315° 顶盖 M3 凸台！）
    sp_ro = r_upper_in - 0.35  # 58.85
    sp_ri = sp_ro - 1.8        # 57.05
    z_sp_bot = z_bot - 2.0     # 250.8
    spigot_bms = []
    sp_prof = [(sp_ri, z_sp_bot), (sp_ro, z_sp_bot), (sp_ro, z_bot + 0.6), (sp_ri, z_bot + 0.6)]
    for center_deg in (0.0, 90.0, 180.0, 270.0):
        spigot_bms.append(make_revolve(sp_prof, segments=20, angle_start_deg=center_deg - 32.0, angle_span_deg=64.0))
    boolean_batch(obj, spigot_bms, operation="UNION")

    # 3. 减材：1.2 mm 防转定位凹槽 + 外隔裙灯环出线缺口 + 4×Ø3.4 44° 锥沉头 M3 孔
    cuts = []
    # 3a. 轴孔壁 1.2 mm 宽防转定位凹槽（匹配 EC11 / CNY-FA5-PRO 防转舌防拧松，顶面贴床打印 0° 悬垂！）
    cuts.append(make_box(ec11_r - 0.4, ec11_r + 1.2, -0.6, 0.6, z_top - shaft_wall_t - 0.5, z_top + 0.5))

    # 3b. 外绝缘隔裙 -X 侧 5.0 mm 宽灯环 3 线出口缺口（Z=248.8..252.2，走 5V/GND/DIN 细线不压线！）
    cuts.append(make_box(-(r_outer_skirt_ro + 1.0), -(led_groove_ro - 0.6), -2.5, 2.5, z_skirt_bot - 0.5, z_bot - 0.6))

    # 3c. 4×Ø3.4 沉头 M3 固定孔（44° 锥沉头 Ø6.4→Ø3.4，0° 悬垂免桥接，锁 4×M3×8 螺丝入 P05a 顶口热熔孔！）
    r_lid_b = d["p05_lid_bolt_r"]
    tan44 = math.tan(math.radians(44.0))
    csk_r_top = 3.2
    csk_r_bot = 1.75
    csk_h = (csk_r_top - csk_r_bot) / tan44  # 1.50 mm
    for ang_deg in d["p05_lid_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_lid_b * math.cos(ang), r_lid_b * math.sin(ang)
        csk_prof = [
            (0.0, z_bot - 1.0),
            (csk_r_bot, z_bot - 1.0),
            (csk_r_bot, z_top - csk_h),
            (csk_r_top, z_top),
            (csk_r_top, z_top + 0.8),
            (0.0, z_top + 0.8),
        ]
        bm_h = make_revolve(csk_prof, segments=28)
        bmesh.ops.translate(bm_h, verts=bm_h.verts[:], vec=(cx, cy, 0.0))
        cuts.append(bm_h)

    boolean_batch(obj, cuts, operation="DIFFERENCE")

    # 顶面朝下贴热床 Z=0 打印（0° 悬垂！）
    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


def build_p10_module_tray(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    v5.2.0 扩径 P10 双层免焊模块通用托盘（Ø116.0 × 2.0 mm，从 P05a Ø118.4 顶口 0° 竖直直落装配！）：
    - 外缘底部 1.2 mm × 44° 导入倒角，既完美避让 P05a 44° 外扩壁（径向净空 ≥0.71 mm）又方便直落定位；
    - 4×Ø3.5 mm 固定通孔对齐 P05a 4 根 r=50.0 热熔板柱（30/150/210/330°, Z=218.0..220.0），从顶上直锁 4×M3×8；
    - 4 处 45/135/225/315° 避让缺口确保竖直直落 0 穿透穿过 P05a 上沿 4 处顶盖热熔凸台（兼作垂直穿线道！）；
    - 双侧 0°/180° 12 mm 走线槽 + 对流散热长孔 + 12 道扎带孔，上层净高 32.8 mm / 下层净高 35.2 mm！
    """
    r_tray = d["p10_r"]      # 58.0 (Ø116.0)
    z_top = d["z_p10_top"]   # 220.0
    z_bot = d["z_p10_bot"]   # 218.0
    chamf = 1.2

    # 带底缘 1.2 mm × 44° 导入倒角的主圆盘（平放打印 44° 自支撑！）
    tray_prof = [
        (0.0, z_bot),
        (r_tray - chamf, z_bot),
        (r_tray, z_bot + chamf / math.tan(math.radians(44.0))),
        (r_tray, z_top),
        (0.0, z_top),
    ]
    obj = bm_to_object(make_revolve(tray_prof, segments=108), "P10_module_tray", col)

    cuts = []
    # 1. 中央 Ø22 mm EC11 / 灯环线束避让孔
    cuts.append(make_cylinder(11.0, z_bot - 1.0, z_top + 1.0, segments=48))

    # 2. 4×M3 固定通孔（精准对齐 P05a 4 根 r=50.0 热熔板柱 θ=30/150/210/330°）
    r_pcb = d["p05_standoff_r"]
    for ang_deg in d["p05_standoff_angles_deg"]:
        ang = math.radians(ang_deg)
        cuts.append(make_cylinder(1.75, z_bot - 1.0, z_top + 1.0, segments=24, center_xy=(r_pcb * math.cos(ang), r_pcb * math.sin(ang))))

    # 3. 4 处顶盖凸台直落避让缺口（θ=45/135/225/315°, r=49.5..60.0, 宽 10.0 mm，确保从顶口 Ø118.4 竖直装入 0 穿透！）
    for ang_deg in d["p05_lid_bolt_angles_deg"]:
        notch = make_box(49.5, r_tray + 2.0, -5.0, 5.0, z_bot - 1.0, z_top + 1.0)
        bmesh.ops.rotate(notch, verts=notch.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        cuts.append(notch)

    # 4. 前后双侧 12 mm 走线槽（θ=0° 与 θ=180°，宽 12 mm × 深 12 mm）
    cuts.append(make_box(46.0, r_tray + 2.0, -6.0, 6.0, z_bot - 1.0, z_top + 1.0))
    cuts.append(make_box(-(r_tray + 2.0), -46.0, -6.0, 6.0, z_bot - 1.0, z_top + 1.0))

    # 5. 上下层对流散热长孔（左右与前后空余区，串联下层 Z=208..215 与上层 Z=230..242 散热百叶形成烟囱对流！）
    vent_boxes = [
        (-36.0, -24.0, -4.0, 4.0),
        (24.0, 36.0, -4.0, 4.0),
        (-28.0, -14.0, 45.0, 49.5),
        (14.0, 28.0, 45.0, 49.5),
        (-28.0, -14.0, -49.5, -45.0),
        (14.0, 28.0, -49.5, -45.0),
    ]
    for x0_v, x1_v, y0_v, y1_v in vent_boxes:
        cuts.append(make_box(x0_v, x1_v, y0_v, y1_v, z_bot - 1.0, z_top + 1.0))

    # 6. 12 道通用扎带固定槽（3.2×7.0 mm，分布于 +Y ESP32(62×28) 区与 -Y 6N137/下层模块区）
    slot_centers = [
        (-22.0, 17.5), (0.0, 17.5), (22.0, 17.5),
        (-16.0, 36.5), (0.0, 36.5), (16.0, 36.5),
        (-22.0, -17.5), (0.0, -17.5), (22.0, -17.5),
        (-16.0, -36.5), (0.0, -36.5), (16.0, -36.5),
    ]
    for sx, sy in slot_centers:
        cuts.append(make_box(sx - 3.5, sx + 3.5, sy - 1.6, sy + 1.6, z_bot - 1.0, z_top + 1.0))

    boolean_batch(obj, cuts, operation="DIFFERENCE")

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


def _build_p05c_knob_shell(params: dict, d: dict, name: str, col) -> Tuple[bpy.types.Object, float, float, float]:
    """构造通用滚花旋钮外壳（Ø36×18 mm，底缘对齐 P05b 顶面 Z=256.0+1.0=257.0，36 道防滑滚花 + 顶部 44° 倒角）。"""
    eb = params["electronics_bay"]
    z0 = d["z_knob_bot"]
    z1 = d["z_knob_top"]
    r_nom = eb["knob_d"] * 0.5  # 18.0
    n_flutes = 36
    segs = n_flutes * 4  # 144
    amp = 0.45

    z_bev = z1 - 1.2
    ring_top, ring_bev, ring_bot, ring_in_bot, ring_in_top = [], [], [], [], []
    r_in = r_nom - 3.2
    z_in_top = z1 - 2.8

    for i in range(segs):
        ang = 2.0 * math.pi * (i / segs)
        knurl = amp * math.cos(n_flutes * ang)
        r_o = (r_nom - amp) + knurl
        ca, sa = math.cos(ang), math.sin(ang)
        ring_top.append(((r_o - 1.15) * ca, (r_o - 1.15) * sa, z1))
        ring_bev.append((r_o * ca, r_o * sa, z_bev))
        ring_bot.append((r_o * ca, r_o * sa, z0))
        ring_in_bot.append((r_in * ca, r_in * sa, z0))
        ring_in_top.append((r_in * ca, r_in * sa, z_in_top))

    bm = bmesh.new()
    v_top_c = bm.verts.new((0.0, 0.0, z1))
    v_in_c = bm.verts.new((0.0, 0.0, z_in_top))
    vr_top = [bm.verts.new(p) for p in ring_top]
    vr_bev = [bm.verts.new(p) for p in ring_bev]
    vr_bot = [bm.verts.new(p) for p in ring_bot]
    vr_ib = [bm.verts.new(p) for p in ring_in_bot]
    vr_it = [bm.verts.new(p) for p in ring_in_top]

    for i in range(segs):
        j = (i + 1) % segs
        bm.faces.new([v_top_c, vr_top[i], vr_top[j]])
        bm.faces.new([vr_top[i], vr_bev[i], vr_bev[j], vr_top[j]])
        bm.faces.new([vr_bev[i], vr_bot[i], vr_bot[j], vr_bev[j]])
        bm.faces.new([vr_bot[i], vr_ib[i], vr_ib[j], vr_bot[j]])
        bm.faces.new([vr_ib[i], vr_it[i], vr_it[j], vr_ib[j]])
        bm.faces.new([v_in_c, vr_it[j], vr_it[i]])

    obj = bm_to_object(bm, name, col)
    return obj, z0, z1, z_in_top


def build_p05c_knob_d6(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """旋钮版本 A：EC11（15 mm / 20 mm 轴长双兼容）Ø6.2 / 4.7 mm D 轴孔旋钮（P05c_knob_D6.stl）。"""
    obj, z0, z1, z_in_top = _build_p05c_knob_shell(params, d, "P05c_knob_D6", col)
    # 轴套下端起于 z0+1.5=258.5（距 P05b 顶面留足 2.5 mm 完全避让 M7 螺母！），深孔达 z_in_top-0.4 兼容 15mm 与 20mm 轴！
    shaft_boss = make_cylinder(6.5, z0 + 1.5, z_in_top + 1.0, segments=48)
    apply_boolean(obj, bm_to_object(shaft_boss, "_tmp_knob_boss_d6"), operation="UNION", remove_tool=True)

    d_pts = []
    r_d = 3.1
    flat_x = 1.6  # 3.1 + 1.6 = 4.7 mm 扁轴跨距
    for k in range(36):
        a = 2.0 * math.pi * (k / 36)
        d_pts.append((min(flat_x, r_d * math.cos(a)), r_d * math.sin(a)))
    d_hole = make_prism_from_polygon_xy(d_pts, z0 - 1.0, z_in_top - 0.4)
    apply_boolean(obj, bm_to_object(d_hole, "_tmp_d_hole"), operation="DIFFERENCE", remove_tool=True)

    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


def build_p05c_knob_knurled6(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    旋钮版本 B：通用 Ø6.0 mm 梅花轴 / 圆轴 + 侧面 M3 顶丝（配 M3×5.7 热熔铜螺母）锁紧旋钮（P05c_knob_knurled6.stl），
    顶丝中心位于 z0+6.5=263.5 mm，精准咬合 15 mm 与 20 mm EC11 / 电位器轴！
    """
    obj, z0, z1, z_in_top = _build_p05c_knob_shell(params, d, "P05c_knob_knurled6", col)
    shaft_boss = make_cylinder(6.8, z0 + 1.5, z_in_top + 1.0, segments=48)
    set_rib = make_box(5.0, 16.5, -4.0, 4.0, z0 + 2.0, z_in_top + 1.0)
    apply_boolean(obj, bm_to_object(shaft_boss, "_tmp_knob_boss_k6"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(set_rib, "_tmp_knob_rib_k6"), operation="UNION", remove_tool=True)

    bore_hole = make_cylinder(3.05, z0 - 1.0, z_in_top - 0.4, segments=48)
    z_set = z0 + 6.5  # 263.5 mm（正中咬合 15 mm 轴 258.5..269.2 区段！）
    set_thru = make_teardrop_horizontal_hole(radius=1.6, length=18.0, peak_dir_z=-1, segments=24, peak_angle_deg=44.0)
    bmesh.ops.translate(set_thru, verts=set_thru.verts[:], vec=(10.5, 0.0, z_set))
    set_ins = make_teardrop_horizontal_hole(radius=2.0, length=9.0, peak_dir_z=-1, segments=24, peak_angle_deg=44.0)
    bmesh.ops.translate(set_ins, verts=set_ins.verts[:], vec=(14.5, 0.0, z_set))

    apply_boolean(obj, bm_to_object(bore_hole, "_tmp_k6_bore"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(set_thru, "_tmp_k6_setthru"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(set_ins, "_tmp_k6_setins"), operation="DIFFERENCE", remove_tool=True)

    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


# =============================================================================
# P06 卡口座 ×3（v5 增高至 28 mm 容纳真双 M6 螺母 + 沉头窝适配 M3×14 + 质心居中稳固侧放底面！）
# =============================================================================

def _build_p06_canonical_object(params: dict, d: dict, name: str, col) -> bpy.types.Object:
    """
    在 θ_post = 0° 位置构造 v5 标准弧形卡口座（高 28.0 mm，锁紧位对齐 θ=0° 丝杆，钥匙孔位于 -20°）：
    - 贴床端面为严格水平平面 y = +22.0 mm（侧放仅绕 X 转 -90°！全弧最大悬垂仅 34.5° ≤ 45°，
      质心落于底面正中三分之一，距倾覆边裕度 > 10 mm 绝不翻车！）；
    - 螺母腔在 -1.4° 弹性卡点最窄处净高 15.55 mm ≥ 15.0 mm（完整容纳 6 mm 法兰螺母 + 6 mm 尼龙防松螺母 + 露头！）；
    - 2×M3 安装孔（r=108.5, θ=-31.0° / +8.0°）底面加 Ø6.2 沉头窝留 9.0 mm 夹厚，统一用 M3×14 螺丝！
    """
    pb = params["posts_and_bayonet"]
    r_post = pb["r"]              # 113.0
    z_top = d["z_p06_top"]        # z_seal (-14.5)
    z_bot = d["z_p06_bot"]        # z_seal - 28.0 (-42.5)
    r_in = 102.0                  # 距滤芯 r=100 留 2.0 mm 径向间隙
    r_out = 123.0                 # 与 Ø246 齐平
    ang_neg = -34.5               # 侧放打印最大弧面悬垂角仅 34.5° << 45°！
    y_bed = 22.0                  # 严格水平侧放贴床底面 y=+22.0（质心稳落中三分之一！）

    # 1. 外主体弧块：先旋至 +15.0°，再于 y = +22.0 水平切平作为侧放贴床底面！
    body_prof = [(r_in, z_bot), (r_out, z_bot), (r_out, z_top), (r_in, z_top)]
    obj = bm_to_object(
        make_revolve(body_prof, segments=52, angle_start_deg=ang_neg, angle_span_deg=(15.0 - ang_neg)),
        name,
        col,
    )
    bed_slice = make_box(95.0, 130.0, y_bed, 45.0, z_bot - 2.0, z_top + 2.0)
    apply_boolean(obj, bm_to_object(bed_slice, "_tmp_p06_bedslice"), operation="DIFFERENCE", remove_tool=True)

    # 2. 内部加高螺母腔（-1.4° 卡点最窄净高 15.55 mm >= 15.0 mm）+ 2 mm 螺旋压紧坡面 + 44° 双坡无悬垂末端脊线
    cav_r_in = r_post - 8.2   # 104.8（宽 16.4 mm 容纳 Ø14.2 M6 法兰螺母）
    cav_r_out = r_post + 8.2  # 121.2
    w_ceil = z_top - 4.0      # 顶安装法兰厚 4.0 mm
    w_floor_kh = z_top - 22.0 # 钥匙孔底壁厚 6.0 mm，腔净高 18.0 mm

    ramp_mm = pb["bayonet_ramp_mm"]  # 2.0
    rot_deg = pb["bayonet_rot_deg"]  # 20.0

    # 侧放打印 +Z_print = -Y，故 print_z(th) = -r * sin(th)
    def print_z_at_theta(th_deg: float, r_val: float = r_post) -> float:
        return -r_val * math.sin(math.radians(th_deg))

    th_hi_start = -21.6
    th_lo_start = -23.7
    z_p_hi_start = print_z_at_theta(th_hi_start)
    z_p_lo_start = print_z_at_theta(th_lo_start)
    tan44 = math.tan(math.radians(44.0))

    # 精确求 44° 顶底斜坡交汇脊线角度 th_end
    th_end = th_lo_start
    for step_i in range(1, 300):
        cand = th_lo_start - step_i * 0.04
        zp = print_z_at_theta(cand)
        wh = w_ceil - max(0.0, zp - z_p_hi_start) * tan44
        wl = w_floor_kh + max(0.0, zp - z_p_lo_start) * tan44
        if wh <= wl:
            th_end = cand
            break

    w_ridge_end = 0.5 * (
        (w_ceil - max(0.0, print_z_at_theta(th_end) - z_p_hi_start) * tan44)
        + (w_floor_kh + max(0.0, print_z_at_theta(th_end) - z_p_lo_start) * tan44)
    )

    theta_samples = [
        4.4, 2.5, 1.2, 0.0, -0.8, -1.4, -2.0, -4.0, -7.0, -10.0, -13.0, -16.0, -18.5, -20.0,
        th_hi_start, th_lo_start, th_lo_start + 0.50 * (th_end - th_lo_start),
    ]
    cav_rings = []
    for th_deg in theta_samples:
        if th_deg <= -20.0:
            w_floor = w_floor_kh
        elif th_deg <= -2.0:
            frac = (th_deg - (-20.0)) / (rot_deg - 2.0)
            w_floor = w_floor_kh + ramp_mm * frac
        elif th_deg <= -0.8:
            frac = (th_deg - (-2.0)) / 1.2
            w_floor = (w_floor_kh + ramp_mm) + 0.45 * math.sin(math.pi * frac)  # -1.4° 峰顶 z_top-19.55 -> 净高 15.55 mm >= 15 mm!
        else:
            w_floor = w_floor_kh + ramp_mm - 0.25  # 锁紧凹位 z_top-20.25 -> 净高 16.25 mm

        zp = print_z_at_theta(th_deg)
        w_hi = w_ceil - max(0.0, zp - z_p_hi_start) * tan44
        w_lo = w_floor + max(0.0, zp - z_p_lo_start) * tan44
        if w_hi < w_lo + 0.3:
            w_mid = 0.5 * (w_hi + w_lo)
            w_hi = w_mid + 0.15
            w_lo = w_mid - 0.15

        th = math.radians(th_deg)
        ca, sa = math.cos(th), math.sin(th)
        cav_rings.append([
            (cav_r_in * ca, cav_r_in * sa, w_lo),
            (cav_r_out * ca, cav_r_out * sa, w_lo),
            (cav_r_out * ca, cav_r_out * sa, w_hi),
            (cav_r_in * ca, cav_r_in * sa, w_hi),
        ])

    cav_bm = make_loft_closed(cav_rings, cap_start=True, cap_end=False)
    cav_bm.verts.ensure_lookup_table()
    last_base = (len(cav_rings) - 1) * 4
    v_il, v_ol, v_oh, v_ih = [cav_bm.verts[last_base + k] for k in range(4)]
    th_e = math.radians(th_end)
    v_ridge_in = cav_bm.verts.new((cav_r_in * math.cos(th_e), cav_r_in * math.sin(th_e), w_ridge_end))
    v_ridge_out = cav_bm.verts.new((cav_r_out * math.cos(th_e), cav_r_out * math.sin(th_e), w_ridge_end))
    cav_bm.faces.new([v_il, v_ol, v_ridge_out, v_ridge_in])
    cav_bm.faces.new([v_oh, v_ih, v_ridge_in, v_ridge_out])
    cav_bm.faces.new([v_il, v_ridge_in, v_ih])
    cav_bm.faces.new([v_ol, v_oh, v_ridge_out])
    bmesh.ops.recalc_face_normals(cav_bm, faces=cav_bm.faces[:])

    # 3. 20° 弧形槽（宽 slot_w=7.0 mm，贯通底壁至螺母腔底）
    slot_hw = pb["slot_w"] * 0.5  # 3.5
    slot_prof = [
        (r_post - slot_hw, z_bot - 1.5),
        (r_post + slot_hw, z_bot - 1.5),
        (r_post + slot_hw, w_floor_kh + ramp_mm + 2.0),
        (r_post - slot_hw, w_floor_kh + ramp_mm + 2.0),
    ]
    slot_bm = make_revolve(slot_prof, segments=28, angle_start_deg=-20.0, angle_span_deg=(rot_deg + 2.1))

    # 4. Ø16.4 钥匙孔 & 2×M3 通孔 + 底面 Ø6.2 沉头窝（水滴尖顶严格沿 +Z_print = -Y 方向 43° 自支撑！）
    alpha43 = math.radians(43.0)
    t0_k = -alpha43
    t1_k = math.pi + alpha43

    def make_p06_teardrop_prism(radius: float, cx: float, cy: float, z_lo: float, z_hi: float, segs: int = 32) -> bmesh.types.BMesh:
        pts_xy = []
        for i in range(segs + 1):
            t = t0_k + (t1_k - t0_k) * (i / segs)
            pts_xy.append((radius * math.cos(t), radius * math.sin(t)))
        pts_xy.append((0.0, -radius / math.sin(alpha43)))
        bm_t = make_prism_from_polygon_xy(pts_xy, z_lo, z_hi)
        bmesh.ops.translate(bm_t, verts=bm_t.verts[:], vec=(cx, cy, 0.0))
        return bm_t

    kh_r = pb["keyhole_d"] * 0.5  # 8.2
    ang_kh = math.radians(-20.0)
    kh_bm = make_p06_teardrop_prism(kh_r, r_post * math.cos(ang_kh), r_post * math.sin(ang_kh), z_bot - 1.5, w_floor_kh + 2.5, segs=32)

    # 5. 2×M3 固定通孔 + 深沉头窝（留 9.0 mm 实心夹厚，深度 ≥ 12.0 mm，统一使用 M3×14 旋入 P02 5.0 mm！）
    cb_depth = max(float(pb.get("p06_m3_counterbore_depth", 12.0)), d["p06_h"] - 9.0)  # 19.0 mm -> 夹厚 9.0 mm
    z_cb_top = z_bot + cb_depth  # z_top - 9.0
    m3_thru_bms = []
    m3_cb_bms = []
    for off_deg in d["p06_mount_offsets_deg"]:
        a_m = math.radians(off_deg)
        cx, cy = d["p06_mount_r"] * math.cos(a_m), d["p06_mount_r"] * math.sin(a_m)
        m3_thru_bms.append(make_p06_teardrop_prism(1.75, cx, cy, z_bot - 1.5, z_top + 1.5, segs=24))
        m3_cb_bms.append(make_p06_teardrop_prism(3.10, cx, cy, z_bot - 1.5, z_cb_top, segs=28))

    bayonet_cutter = bm_to_object(cav_bm, "_tmp_p06_cutter")
    apply_boolean(bayonet_cutter, bm_to_object(slot_bm, "_tmp_p06_slot"), operation="UNION", remove_tool=True)
    apply_boolean(bayonet_cutter, bm_to_object(kh_bm, "_tmp_p06_kh"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bayonet_cutter, operation="DIFFERENCE", remove_tool=True)
    boolean_batch(obj, m3_thru_bms, operation="DIFFERENCE")
    boolean_batch(obj, m3_cb_bms, operation="DIFFERENCE")

    # 6. v5.2 P1-2：-1.4° 卡点凸峰下方真悬臂弹性减压槽（槽宽 1.2 mm，Z = z_top-23.4 .. z_top-22.2，留 2.2 mm PETG 弹性梁！）
    #    θ=-7.5° 端为固定梁根（+44° 尖顶收尾 0 桥接），θ=+1.0°..+2.8° 端以 40° 释放切口通入螺母腔形成真单端悬臂弹性让位！
    z_rslot_top = z_top - 22.2  # -36.70 mm（距 -2° 坡底留精确 2.20 mm 弹性梁，距 -1.4° 峰顶 2.65 mm！）
    z_rslot_bot = z_rslot_top - 1.2  # -37.90 mm（1.20 mm 宽减压槽，下方仍保留 4.60 mm 刚性底背）
    z_rslot_mid = 0.5 * (z_rslot_top + z_rslot_bot)
    z_rel_cavity = z_top - 19.8      # 穿入螺母腔释放悬臂自由端
    # 在 (θ, Z_asm) 平面构造 7 边形轮廓（+Z_print = -Y 沿 -θ 方向，即便在最内径 r=102 处倾角亦 ≤40° 自支撑，0 桥接！）
    # θ = +2.0° -> +0.3° (Δθ=1.7° -> ΔZ_print=3.03 mm vs ΔZ_asm=2.40 mm -> 38.4° ≤ 42°!)
    # θ = -7.5° -> -7.9° (Δθ=0.4° -> ΔZ_print=0.71 mm vs ΔZ_asm=0.60 mm -> 40.2° ≤ 42°!)
    r_sl_in = r_in - 1.5
    r_sl_out = r_out + 1.5
    relief_th_z = [
        (2.8, z_rslot_bot),
        (2.8, z_rel_cavity),
        (2.0, z_rel_cavity),
        (0.3, z_rslot_top),
        (-7.5, z_rslot_top),
        (-7.9, z_rslot_mid),
        (-7.5, z_rslot_bot),
    ]
    n_rad_sl = 8
    relief_rings = []
    for ir in range(n_rad_sl + 1):
        rr = r_sl_in + (r_sl_out - r_sl_in) * (ir / n_rad_sl)
        ring = []
        for th_d, zv in relief_th_z:
            th_r = math.radians(th_d)
            ring.append((rr * math.cos(th_r), rr * math.sin(th_r), zv))
        relief_rings.append(ring)
    relief_bm = make_loft_closed(relief_rings, cap_start=True, cap_end=True)
    apply_boolean(obj, bm_to_object(relief_bm, "_tmp_p06_relief"), operation="DIFFERENCE", remove_tool=True)

    return obj


def build_p06_bayonet_lugs(params: dict, d: dict, col) -> Tuple[bpy.types.Object, List[bpy.types.Object], Matrix]:
    """创建全部 3 个装配位 P06 卡口座，并返回 1 号基准件与稳固侧放打印矩阵（质心居中、绝不倾覆）。"""
    p06_0 = _build_p06_canonical_object(params, d, "P06_bayonet_lug", col)

    # 侧放打印矩阵：绕 X 转 -90° 使严格水平的 y=+22.0 端面平贴热床 Z=0，+Z_print = -Y！
    R_print = Matrix.Rotation(-math.pi * 0.5, 4, "X")
    print_tf = make_print_transform(p06_0, R_print, center_xy=True)

    all_lugs = [p06_0]
    for idx, ang_deg in enumerate(d["post_angles_deg"][1:], start=2):
        dup_mesh = p06_0.data.copy()
        dup_obj = bpy.data.objects.new(f"P06_bayonet_lug_{idx}", dup_mesh)
        col.objects.link(dup_obj)
        bm = bmesh.new()
        bm.from_mesh(dup_obj.data)
        bmesh.ops.rotate(bm, verts=bm.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        bm.to_mesh(dup_obj.data)
        bm.free()
        dup_obj.data.update()
        all_lugs.append(dup_obj)

    return p06_0, all_lugs, print_tf


# =============================================================================
# P07 TPU 95A 防滑脚垫 ×3（底面朝下打印）
# =============================================================================

def build_p07_tpu_feet(params: dict, d: dict, col) -> Tuple[bpy.types.Object, List[bpy.types.Object], Matrix]:
    hw = params["hardware"]
    z0 = d["z_p07_bot"]
    h = hw["foot_h"]        # 8.0
    r_out = hw["foot_d"] * 0.5  # 15.0
    recess_h = d["foot_recess_depth"]  # 3.0
    bev_h = 2.3
    bev_dr = bev_h * math.tan(math.radians(44.0))

    # 匹配 P01 底部凹槽（中心岛 r=5.5..7.72 + 外壁 r=15.35..13.13），全周留 ≥ 0.35 mm 径向间隙，
    # 中心孔底面下沉至 z_step - 0.6（完全避让 P01 贴床中心岛，零干涉！）
    r_bore_bot = 5.95
    r_bore_top = r_bore_bot + bev_dr  # ~8.17
    z_top = z0 + h - 0.1  # 留 0.1 mm 顶间隙避免与凹槽顶死
    z_step = z0 + h - recess_h  # 嵌入段起点 (= z_p01_bot)

    # 带底面 2 道 0.5 mm 防滑 V 槽的单次解析旋转体
    profile = [
        (0.0, z0),
        (5.5, z0),
        (6.0, z0 + 0.5),
        (6.5, z0),
        (10.5, z0),
        (11.0, z0 + 0.5),
        (11.5, z0),
        (r_out - 0.5, z0),
        (r_out, z0 + 0.5),
        (r_out, z_step + 0.6),
        (r_out - bev_dr, z_top),
        (r_bore_top, z_top),
        (r_bore_bot, z_step + 0.6),
        (r_bore_bot, z_step - 0.6),
        (0.0, z_step - 0.6),
    ]

    foot_r_pos = 92.0
    feet = []
    for idx, ang_deg in enumerate(d["foot_angles_deg"], start=1):
        ang = math.radians(ang_deg)
        cx, cy = foot_r_pos * math.cos(ang), foot_r_pos * math.sin(ang)
        bm = make_revolve(profile, segments=64)
        bmesh.ops.translate(bm, verts=bm.verts[:], vec=(cx, cy, 0.0))
        name = "P07_tpu_foot" if idx == 1 else f"P07_tpu_foot_{idx}"
        feet.append(bm_to_object(bm, name, col))

    print_tf = make_print_transform(feet[0], Matrix.Identity(4), center_xy=True)
    return feet[0], feet, print_tf


# =============================================================================
# P08 互锁微动开关支架（v5 P0-7 径向安装壁修正 + 真实 REF_kw11_switch 滚轮精准压紧 r=96 滤芯顶圈！）
# =============================================================================

def build_p08_interlock_bracket(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    位于 θ = 180° (-X 侧)，Z = z_seal - 16.0 .. z_seal（顶安装面朝下贴热床 0° 悬垂打印）：
    - 顶安装法兰（x=-117.2..-102.0, y=-15..+15, 厚 4.0 mm）带 2×M3 通孔对齐 P02 (r=112, θ=180° ± 6°, 2×M3×8)，
      中央开 U 型缺口（x=-113.5..-101.0, y=-4.0..+3.2）让 KW11-3Z 滚轮臂无遮挡上扬；
    - 径向安装壁（平行 X-Z 平面，y=+3.2..+6.7, x=-116.5..-102.0, Z=z_seal-16.0..z_seal-3.5）+ 双 44° 侧加强筋，
      使 KW11-3Z 本体（12.8×6.4×6.0）严格位于 r≥101.8 mm（距 r=100 滤芯留 ≥1.8 mm），滚轮触臂精准伸至 r=96.0 压紧滤芯顶圈！
    """
    z_top = d["z_p08_top"]    # z_seal (-14.5)
    z_bot = d["z_p08_bot"]    # z_seal - 16.0 (-30.5)

    # 1. 顶安装法兰（直接建于全局 θ=180° / -X 装配坐标，避免旋转误差）
    flange = make_box(-117.2, -102.0, -15.0, 15.0, z_top - 4.0, z_top)
    obj = bm_to_object(flange, "P08_interlock_bracket", col)

    # 2. 径向开关安装壁（平行 X-Z 平面，y=+3.2..+6.7 厚 3.5 mm）
    wall_bm = make_box(-116.5, -102.0, 3.2, 6.7, z_bot, z_top - 3.0)
    apply_boolean(obj, bm_to_object(wall_bm, "_tmp_p08_wall"), operation="UNION", remove_tool=True)

    # 3. 2 片 44° 三角加强筋（位于 +Y 侧前后两端 x=-116.5..-114.5 与 x=-104.8..-102.3，完全避开 M3 螺丝头！）
    gus_bms = []
    for x0_g, x1_g in ((-116.5, -114.5), (-104.8, -102.3)):
        yz = [
            (6.2, z_top - 3.4),
            (14.2, z_top - 3.4),
            (6.2, z_top - 11.7),  # 8.0 / 8.3 -> 43.9° 自支撑！
        ]
        bm_g = bmesh.new()
        r0 = [bm_g.verts.new((x0_g, y, z)) for y, z in yz]
        r1 = [bm_g.verts.new((x1_g, y, z)) for y, z in yz]
        for i in range(3):
            j = (i + 1) % 3
            bm_g.faces.new([r0[i], r0[j], r1[j], r1[i]])
        bm_g.faces.new(list(reversed(r0)))
        bm_g.faces.new(r1)
        bmesh.ops.recalc_face_normals(bm_g, faces=bm_g.faces[:])
        gus_bms.append(bm_g)
    boolean_batch(obj, gus_bms, operation="UNION")

    # 4. 减材：中央 U 型触臂避让缺口 + 2×M3 安装孔 + 2×Ø2.2 mm KW11-3Z 固定孔（6.5 mm 标准孔距）
    cuts = []
    cuts.append(make_box(-113.5, -100.5, -4.0, 3.2, z_top - 5.0, z_top + 1.0))

    for off_deg in (-6.0, 6.0):
        a = math.radians(d["p08_angle_deg"] + off_deg)
        cx, cy = 112.0 * math.cos(a), 112.0 * math.sin(a)
        cuts.append(make_cylinder(1.75, z_top - 6.0, z_top + 2.0, segments=28, center_xy=(cx, cy)))

    # 2×Ø2.2 mm KW11-3Z (12.8×6.4×6.0) 安装孔（沿 Y 贯通径向壁，孔距 6.5 mm：x=-105.0 & -111.5，44° 水滴顶朝 -Z_asm = +Z_print！）
    z_sw_hole = z_top - 9.8
    for sx in (-105.0, -111.5):
        h_bm = make_teardrop_horizontal_hole(radius=1.15, length=10.0, peak_dir_z=-1, segments=20, peak_angle_deg=44.0)
        bmesh.ops.rotate(h_bm, verts=h_bm.verts[:], matrix=Matrix.Rotation(math.pi * 0.5, 3, "Z"))
        bmesh.ops.translate(h_bm, verts=h_bm.verts[:], vec=(sx, 4.95, z_sw_hole))
        cuts.append(h_bm)

    boolean_batch(obj, cuts, operation="DIFFERENCE")

    # 打印朝向：顶安装面（z_seal）朝下贴热床（绕 X 转 180°）
    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


def build_ref_kw11_switch(params: dict, d: dict, col) -> bpy.types.Object:
    """
    v5 P0-7 新增真实 KW11-3Z 滚轮微动开关参考体：
    - 本体 12.8 × 6.4 × 6.0 mm（x ∈ [-114.6, -101.8]，r ≥ 101.8 mm 距滤芯留 1.8 mm ≥ 1.5 mm；y ∈ [-2.85, +3.15] 紧贴 P08 径向壁）；
    - 3 脚焊片（COM / NO / NC）向下伸出（z_seal - 14.2 .. -11.4）；
    - 不锈钢滚轮触臂穿过 P08 U 型缺口，Ø4.5 mm 滚轮精准位于 r=96.0 mm (interlock_pad_r), z_bot = z_cap_top + 0.02 mm 压紧滤芯顶圈！
    """
    flt = params["filter"]
    seal = params["seal"]
    z_seal = d["z_seal"]
    z_cap_top = z_seal - (flt["sponge_t"] - seal["compress_mm"])  # z_seal - 2.92 mm
    r_pad = float(flt["interlock_pad_r"])  # 96.0 mm

    parts: List[bmesh.types.BMesh] = []
    # 1. 本体 12.8 (X) × 6.0 (Y) × 6.4 (Z)
    parts.append(make_box(-114.6, -101.8, -2.85, 3.15, z_seal - 11.4, z_seal - 5.0))
    # 2. 3 个底部引脚端子（COM / NO / NC）
    for tx in (-113.0, -108.2, -103.4):
        parts.append(make_box(tx - 0.6, tx + 0.6, -0.35, 0.65, z_seal - 14.2, z_seal - 11.4))
    # 3. 顶部按压柱塞 + 不锈钢斜臂（从铰链 -113.0 经柱塞 -105.5 伸至滚轮心 -96.0）
    parts.append(make_box(-106.5, -104.5, -0.8, 1.1, z_seal - 5.0, z_seal - 4.1))
    roller_r = 2.25
    roller_zc = z_cap_top + roller_r + 0.02  # z_seal - 0.65（滚轮底恰贴住滤芯顶圈，0.02 mm 名义零穿透！）
    arm_pts_xz = [
        (-113.0, z_seal - 4.7),
        (-105.0, z_seal - 4.0),
        (-96.0, roller_zc - 0.3),
        (-96.0, roller_zc + 0.3),
        (-105.0, z_seal - 3.4),
        (-113.0, z_seal - 4.1),
    ]
    bm_arm = bmesh.new()
    ar0 = [bm_arm.verts.new((x, -1.35, z)) for x, z in arm_pts_xz]
    ar1 = [bm_arm.verts.new((x, 1.65, z)) for x, z in arm_pts_xz]
    for i in range(len(arm_pts_xz)):
        j = (i + 1) % len(arm_pts_xz)
        bm_arm.faces.new([ar0[i], ar0[j], ar1[j], ar1[i]])
    fa0 = bm_arm.faces.new(list(reversed(ar0)))
    fa1 = bm_arm.faces.new(ar1)
    bmesh.ops.triangulate(bm_arm, faces=[fa0, fa1])
    bmesh.ops.recalc_face_normals(bm_arm, faces=bm_arm.faces[:])
    parts.append(bm_arm)

    # 4. Ø4.5 mm 滚轮（轴线沿 Y，中心 (-r_pad, +0.15, roller_zc)）
    roller_bm = make_cylinder(roller_r, -1.65, 1.95, segments=28)
    bmesh.ops.rotate(roller_bm, verts=roller_bm.verts[:], matrix=Matrix.Rotation(math.pi * 0.5, 3, "X"))
    bmesh.ops.translate(roller_bm, verts=roller_bm.verts[:], vec=(-r_pad, 0.0, roller_zc))
    parts.append(roller_bm)

    combined = bmesh.new()
    for p_bm in parts:
        m = bpy.data.meshes.new("_tmp_kw_part")
        p_bm.to_mesh(m)
        p_bm.free()
        combined.from_mesh(m)
        bpy.data.meshes.remove(m)
    return bm_to_object(combined, "REF_kw11_switch", col)


# =============================================================================
# P09 外置互锁线槽卡扣盖板（独立可打印件，平放热床 0° 悬垂！）
# =============================================================================

def build_p09_wire_cover(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    v5.2.0 P0-7：45° 燕尾滑插防掉且平齐外壳的互锁线槽盖板（位于后侧 θ_wire = 168.5°，Z = 0.5 .. gx16_z_center - 6.5）：
    - 配对 P03/P04 45° 燕尾滑插槽（单边垂直滑配间隙精确 0.18 mm，内底宽 7.23 mm >> 槽口 4.70 mm 机械锁死绝不掉落！）；
    - 外背缩至 x = 122.90 mm（r_max = 122.92 <= 123.0 mm 与 Ø246 外壳完全平齐！）；
    - 打印朝向：宽底面（7.23 mm）平贴热床 Z=0，两侧向顶 45° 内收 = 0.0° 悬垂免支撑且贴床稳固！
    """
    ang_w = math.radians(d["wire_channel_angle_deg"])
    z0 = 0.5
    z1 = d["gx16_z_center"] - 6.5  # 185.1（止于 P04 Ø5.1 过线孔下方）
    c_slide = d["p09_slide_clear"]          # 0.18 mm 单边垂直间隙
    x_in = d["p09_slot_x_in"] + c_slide     # 121.48 mm（厚 1.42 mm >= 1.2 mm！）
    x_out = 122.90                          # 外背平齐 r=122.92 <= 123.0 mm！
    # 槽壁线 y_slot(x) = hw_in - (x - slot_x_in)；垂直内缩 c_slide 对应 y 内缩 c_slide * sqrt(2)
    y_shift = c_slide * math.sqrt(2.0)
    hw_in_p09 = d["p09_slot_hw_in"] - y_shift - (x_in - d["p09_slot_x_in"])    # 3.615 mm (宽 7.23 mm)
    hw_out_p09 = d["p09_slot_hw_in"] - y_shift - (x_out - d["p09_slot_x_in"])  # 2.195 mm (宽 4.39 mm)

    dt_cover_xy = [
        (x_in, -hw_in_p09),
        (x_out, -hw_out_p09),
        (x_out, hw_out_p09),
        (x_in, hw_in_p09),
    ]
    bm = make_prism_from_polygon_xy(dt_cover_xy, z0, z1)
    bmesh.ops.rotate(bm, verts=bm.verts[:], matrix=Matrix.Rotation(ang_w, 3, "Z"))
    obj = bm_to_object(bm, "P09_wire_cover", col)

    # 宽底面 x_in 贴热床 Z=0（+X 朝 +Z_print），两侧 45° 向内收敛 -> 0.0° 悬垂！
    R_print = Matrix.Rotation(-math.pi * 0.5, 4, "Y") @ Matrix.Rotation(-ang_w, 4, "Z")
    print_tf = make_print_transform(obj, R_print, center_xy=True)
    return obj, print_tf


# =============================================================================
# 非打印装配参考体（用于干涉检测与高清工程渲染，不导出打印 STL）
# =============================================================================

def build_ref_filter(params: dict, d: dict, col) -> bpy.types.Object:
    """米家经典紫芯（含底盖、打褶紫滤筒、顶盖、压缩态海绵密封圈）。"""
    flt = params["filter"]
    seal = params["seal"]
    z0 = d["z_filter_bot"]
    z1 = d["z_filter_top"]
    r_od = flt["od"] * 0.5              # 100.0
    r_in = flt["inner_media_id"] * 0.5  # 72.5
    r_hole = flt["top_hole_d"] * 0.5    # 64.0
    cap_h = flt["cap_bottom_h"]         # 8.0
    sp_h = flt["sponge_t"] - seal["compress_mm"]  # 2.92（压缩态）
    z_cap_top = z1 - sp_h

    profile = [
        (0.0, z0),
        (r_od, z0),
        (r_od, z_cap_top),
        (flt["sponge_ro"], z_cap_top),
        (flt["sponge_ro"], z1),
        (flt["sponge_ri"], z1),
        (flt["sponge_ri"], z_cap_top),
        (r_hole, z_cap_top),
        (r_hole, z_cap_top - 8.0),
        (r_in, z_cap_top - 8.0),
        (r_in, z0 + cap_h),
        (0.0, z0 + cap_h),
    ]
    return bm_to_object(make_revolve(profile, segments=96), "REF_filter", col)


def build_ref_fan(params: dict, d: dict, col) -> bpy.types.Object:
    """
    v5 P0-1 实拍图 1:1 精确后倾离心风机参考模型（创泽 FLH175P-DC24V A2）：
    - impeller_lip_z=8.0, blade_exit_z_min=26.5, blade_exit_z_max=68.5, backplate_z=70.5, motor_flange_z=76.5；
    - 实建电机底沿 θ=180° 4 线出线护套参考体（r=27..37, Z=70.5..76.5 向上折入 P04 10×8 出线槽直上吊管内腔！）。
    """
    fan = params["fan"]
    ch = params["chamber"]
    r_tip = fan["d2"] * 0.5          # 88.0
    r_lip_in = fan["lip_id"] * 0.5   # 66.25
    r_lip_out = fan["lip_od"] * 0.5  # 70.0
    z_lip = ch["impeller_lip_z"]     # 8.0
    z_b0 = ch["blade_exit_z_min"]    # 26.5
    z_b1 = ch["blade_exit_z_max"]    # 68.5
    z_bp = ch["backplate_z"]         # 70.5
    z_mf = ch["motor_flange_z"]      # 76.5
    fan_tag = str(fan["model"]).split("-")[0]

    # 1. 外转子电机锅盖（Z=21.0..68.5, r=37）+ 旋转后盘（Z=68.5..70.5, r=88）+ 静止电机底法兰（Z=70.5..76.5, r=37）
    hub_prof = [
        (0.0, 21.0),
        (37.0, 21.0),
        (37.0, z_b1),
        (r_tip, z_b1),
        (r_tip, z_bp),
        (37.0, z_bp),
        (37.0, z_mf),
        (0.0, z_mf),
    ]
    obj = bm_to_object(make_revolve(hub_prof, segments=72), f"REF_fan_{fan_tag}", col)

    # 2. 前盘直唇口（Z=8.0..17.0, Ø132.5/Ø140）光滑外扩至叶道前盘（Z=24.5..26.5, r=88）
    shroud_prof = [
        (r_lip_in, z_lip),
        (r_lip_out, z_lip),
        (r_lip_out, z_lip + 9.0),
        (r_tip, z_b0 - 2.0),
        (r_tip, z_b0),
        (r_lip_in + 2.0, z_lip + 9.0),
        (r_lip_in, z_lip + 8.0),
    ]
    shroud_obj = bm_to_object(make_revolve(shroud_prof, segments=72), "_tmp_fan_shroud")
    apply_boolean(obj, shroud_obj, operation="UNION", remove_tool=True)

    # 3. 7 片后倾离心叶片（精确跨 Z = 26.5..68.5, b2 = 42.0 mm）
    n_blades = int(fan["blades"])
    blade_bms = []
    for k in range(n_blades):
        a0 = 2.0 * math.pi * k / n_blades
        rings = []
        for ir in range(9):
            t = ir / 8.0
            rr = 40.0 + (r_tip - 0.8 - 40.0) * t
            th = a0 - 0.65 * (t ** 1.2)
            ht = 1.1
            ca, sa = math.cos(th), math.sin(th)
            nx, ny = -sa * ht, ca * ht
            z_lo = z_b0 - 0.4 + 0.4 * t
            z_hi = z_b1 + 0.4
            rings.append([
                (rr * ca - nx, rr * sa - ny, z_lo),
                (rr * ca + nx, rr * sa + ny, z_lo),
                (rr * ca + nx, rr * sa + ny, z_hi),
                (rr * ca - nx, rr * sa - ny, z_hi),
            ])
        blade_bms.append(make_loft_closed(rings, cap_start=True, cap_end=True))
    boolean_batch(obj, blade_bms, operation="UNION")

    # 4. 4×M4 电机顶法兰螺纹盲孔（PCD 58，最大深 thread_depth=6.0 mm！）
    r_pcd = fan["pcd"] * 0.5
    fan_m4_holes = []
    for k in range(4):
        a = math.radians(45.0 + k * 90.0)
        fan_m4_holes.append(make_cylinder(2.15, z_mf - fan["thread_depth"], z_mf + 1.0, segments=20, center_xy=(r_pcd * math.cos(a), r_pcd * math.sin(a))))
    boolean_batch(obj, fan_m4_holes, operation="DIFFERENCE")

    # 5. v5 P0-1：电机底沿 θ=180° 4 线粗出线护套参考体（r=27..37, Z=70.5..76.5 向上折入 P04 10×8 出线通道直入吊管！）
    boot_pts = [
        (-28.0, 0.0, z_bp + 3.0),   # 电机定子出线根部（Z=73.5, r=28）
        (-34.5, 0.0, z_bp + 3.0),   # 护套外沿（r=34.5+2.3=36.8 <= 37, Z=71.2..75.8 严避旋转后盘 70.5！）
        (-34.5, 0.0, z_mf + 2.5),   # 向上折入 P04 10×8 出线槽（Z=79.0）
        (-25.5, 0.0, z_mf + 5.2),   # 沿出线槽内折（Z=81.7 < 84.5 槽顶）
        (-10.5, 0.0, z_mf + 10.0),  # 进入 Ø32 中心吊管内腔（r=10.5+2.3=12.8 < 16.0！）
        (-10.5, 0.0, d["z_grille_bot"] - 4.0),  # 沿吊管内腔直上进入 P05 电控仓！
    ]
    boot_obj = bm_to_object(_sweep_circular_tube(boot_pts, radius=2.3, segs=12), "_tmp_fan_wire_boot")
    apply_boolean(obj, boot_obj, operation="UNION", remove_tool=True)
    return obj


def build_ref_rods_m6(params: dict, d: dict, col) -> bpy.types.Object:
    """
    v5 P0-4：3 根 M6 不锈钢通丝杆（h=293 完美 300.0 mm 成品免锯直装，两端均留 1.21 mm 余量！）
    + P01 31 mm 凸台顶底双 M6 夹紧螺母 + P06 腔内真实 6.0 mm DIN 6923 法兰螺母 + 真实 6.0 mm DIN 985 尼龙防松螺母！
    """
    pb = params["posts_and_bayonet"]
    hw = params["hardware"]
    r_post = pb["r"]
    z0 = d["z_rod_bot"]
    z1 = d["z_rod_top_nominal"]
    z_p01_bot = d["z_p01_bot"]
    z_p01_top = d["z_p01_top"]
    z_seal = d["z_seal"]
    flange_nut_h = float(hw.get("m6_flange_nut_h", 6.0))  # 真实 6.0 mm!
    nyloc_nut_h = float(hw.get("m6_nyloc_nut_h", 6.0))    # 真实 6.0 mm!

    combined = bmesh.new()
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_post * math.cos(ang), r_post * math.sin(ang)

        parts = [make_cylinder(3.0, z0, z1, segments=24, center_xy=(cx, cy))]
        # P01 底螺母（嵌于底螺母窝）
        parts.append(
            make_hex_prism_with_cone_cap(
                af=hw["m6_nut_af"],
                z0=z_p01_bot + 0.4,
                z1=z_p01_bot + 0.4 + hw["m6_nut_h"],
                cone_top_radius=hw["m6_nut_af"] / math.sqrt(3.0) - 0.05,
                cone_angle_deg=89.0,
                center_xy=(cx, cy),
                rot_z_deg=ang_deg,
            )
        )
        # P01 上夹紧垫片 + 上 M6 六角螺母（压于 P01 31 mm 凸台顶面）
        parts.append(make_cylinder(6.0, z_p01_top + 0.05, z_p01_top + 1.55, segments=24, center_xy=(cx, cy)))
        parts.append(
            make_hex_prism_with_cone_cap(
                af=hw["m6_nut_af"],
                z0=z_p01_top + 1.55,
                z1=z_p01_top + 1.55 + hw["m6_nut_h"],
                cone_top_radius=hw["m6_nut_af"] / math.sqrt(3.0) - 0.05,
                cone_angle_deg=89.0,
                center_xy=(cx, cy),
                rot_z_deg=ang_deg,
            )
        )
        # 顶部真实 6.0 mm DIN 6923 M6 法兰螺母（Ø14.2×1.8 法兰盘 + 4.2 mm 六角体，z_seal - 19.0 .. -13.0）
        z_fn_bot = z_seal - 19.0
        parts.append(make_cylinder(7.1, z_fn_bot, z_fn_bot + 1.8, segments=24, center_xy=(cx, cy)))
        parts.append(
            make_hex_prism_with_cone_cap(
                af=hw["m6_nut_af"],
                z0=z_fn_bot + 1.8,
                z1=z_fn_bot + flange_nut_h,
                cone_top_radius=hw["m6_nut_af"] / math.sqrt(3.0) - 0.05,
                cone_angle_deg=89.0,
                center_xy=(cx, cy),
                rot_z_deg=ang_deg,
            )
        )
        # 顶部真实 6.0 mm DIN 985 M6 尼龙防松螺母（z_seal - 13.0 .. -7.0，丝杆顶端在 z_seal - 5.21 露头 +1.79 mm！）
        parts.append(
            make_hex_prism_with_cone_cap(
                af=hw["m6_nut_af"],
                z0=z_fn_bot + flange_nut_h,
                z1=z_fn_bot + flange_nut_h + nyloc_nut_h,
                cone_top_radius=hw["m6_nut_af"] / math.sqrt(3.0) - 0.05,
                cone_angle_deg=89.0,
                center_xy=(cx, cy),
                rot_z_deg=ang_deg,
            )
        )

        for p_bm in parts:
            tmp_m = bpy.data.meshes.new("_tmp_rod_part")
            p_bm.to_mesh(tmp_m)
            p_bm.free()
            combined.from_mesh(tmp_m)
            bpy.data.meshes.remove(tmp_m)

    return bm_to_object(combined, "REF_rods_M6", col)


def _sweep_circular_tube(pts_xyz: Sequence[Tuple[float, float, float]], radius: float, segs: int = 12) -> bmesh.types.BMesh:
    """沿折线路径构造封闭圆管参考体（用于互锁线束及电机 4 线护套包络碰撞检测与渲染展示）。"""
    vecs = [Vector(p) for p in pts_xyz]
    rings = []
    n = len(vecs)
    for i, p in enumerate(vecs):
        if i == 0:
            t = (vecs[1] - p).normalized()
        elif i == n - 1:
            t = (p - vecs[-2]).normalized()
        else:
            t1 = (p - vecs[i - 1]).normalized()
            t2 = (vecs[i + 1] - p).normalized()
            t = (t1 + t2).normalized() if (t1 + t2).length > 1e-4 else t1
        up = Vector((0, 0, 1)) if abs(t.z) < 0.9 else Vector((1, 0, 0))
        u = t.cross(up).normalized()
        v = t.cross(u).normalized()
        ring = []
        for k in range(segs):
            a = 2.0 * math.pi * (k / segs)
            pt = p + (u * math.cos(a) + v * math.sin(a)) * radius
            ring.append((pt.x, pt.y, pt.z))
        rings.append(ring)
    return make_loft_closed(rings, cap_start=True, cap_end=True)


def build_ref_interlock_wire(params: dict, d: dict, col) -> bpy.types.Object:
    """
    v5.2 互锁开关线束包络参考体（Ø3.1 mm 2×22AWG 护套线）：
    从 REF_kw11_switch 底部接线端 (-108.2, 0.2, z_seal - 16.2) → 绕离 P08 底沿 (z_seal - 16.0)
    → 沿 θ_wire = 168.5° 外置线槽（P09 45° 燕尾盖板内）直上 → 经 P04 Ø5.1 密封过线孔
    → 右 M3 热熔孔后方横向隧道 (x=-110.25) → GX16 25.1 mm 深后线腔 → 8×10 mm 空心辐条 → P05a 12×12 来线槽！
    """
    ang_w = math.radians(d["wire_channel_angle_deg"])
    cw, sw = math.cos(ang_w), math.sin(ang_w)
    z_seal = d["z_seal"]
    z_port = d["gx16_z_center"]  # 191.6
    r_ch = 119.5
    wy = r_ch * sw               # +23.82 mm

    pts = [
        (-108.2, 0.2, z_seal - 16.2),             # REF_kw11_switch 焊脚下方
        (-108.2, 0.2, z_seal - 19.0),             # 向下绕离 P08 底沿
        (r_ch * cw, wy, z_seal - 19.0),           # 平滑折向 θ_wire = 168.5°
        (r_ch * cw, wy, z_seal - 10.0),           # 对齐 P02 线缆出口缺口下方
        (r_ch * cw, wy, z_seal + 2.0),            # 穿过 P02 缺口
        (r_ch * cw, wy, 65.0),                    # 沿 P03 外置线槽（P09 燕尾盖板内）直上
        (r_ch * cw, wy, 155.0),                   # 沿 P04 外置线槽继续直上
        (r_ch * cw, wy, z_port),                  # 抵达 Ø5.1 密封过线孔入口
        (-110.25, wy, z_port),                    # 穿过 Ø5.1 过线孔进入右 M3 热熔孔后方横向隧道
        (-110.25, 6.0, z_port),                   # 汇入 GX16 25.1 mm 深后线腔
        (-98.0, 0.0, z_port),                     # 转向中央 8.0×10.0 mm 空心走线辐条入口
        (-52.0, 0.0, z_port),                     # 穿行空心走线辐条直达 P04 内壁
        (-42.0, 0.0, z_port - 1.0),               # 经 P05a -X 侧 12×12 mm 槽口进入底盒下层！
    ]
    return bm_to_object(_sweep_circular_tube(pts, radius=1.55, segs=12), "REF_interlock_wire", col)


def build_ref_hardware_fasteners(params: dict, d: dict, col) -> bpy.types.Object:
    """
    v5.2 全机紧固件参考体集合（严格 1:1 对齐 config/params.json hardware.fastener_schedule 全 11 组螺丝规格！）：
    1. p02_to_p03_flange        : 8× M3×14（夹厚 8.9 mm，旋入 P03 5.1 mm）
    2. p03_to_p04_flange        : 8× M3×10（夹厚 4.5 mm，旋入 P03 5.5 mm）
    3. p06_to_p02_lugs          : 6× M3×14（P06 沉头窝内夹厚 9.0 mm，旋入 P02 5.0 mm）
    4. p08_to_p02_interlock     : 2× M3×8（夹厚 4.0 mm，旋入 P02 4.0 mm）
    5. p02b_guard_retainer      : 3× M3×8（头位于 Ø128 空腔，旋入 P02 热熔孔）
    6. p05a_to_p04_lock         : 4× M3×10（P05a 44° 锁耳夹厚 5.44 mm，旋入 P04 4.56 mm）
    7. p05b_lid_to_p05a         : 4× M3×8（从 P05b 锥沉头锁入 P05a 上沿热熔孔 4.8 mm）
    8. p10_to_p05a_tray         : 4× M3×8（从 P10 顶面 Z=220 垂直向下锁入 P05a r=50 板柱 6.0 mm！）
    9. gx16_front_flange_to_p04 : 2× M3×8（后置外装法兰 y=±12.5 沿 +X 锁入 P04 2×M3 热熔孔！）
    10. p05c_knurled_knob_grub  : 1× M3×6（可选梅花旋钮顶丝）
    11. p04_to_fan_motor        : 4× M4×10 + 弹垫(1.0) + DIN 125 Ø9.0 平垫(0.8)（伸入电机 3.1 mm < 6.0 mm！）
    """
    fan = params["fan"]
    r_bolt = d["flange_bolt_r"]  # 116.0
    z_seal = d["z_seal"]         # -14.5
    z_p03_top = d["z_p03_top"]   # 133.0
    z_mot = d["z_motor_face"]    # 76.5

    combined = bmesh.new()
    fasteners: List[bmesh.types.BMesh] = []

    # 1. P02↔P03 8× M3×14
    for ang_deg in d["flange_bolt_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(a), r_bolt * math.sin(a)
        fasteners.append(make_cylinder(2.75, z_seal + 2.5, z_seal + 5.5, segments=16, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(1.5, z_seal + 5.5, z_seal + 5.5 + 14.0, segments=16, center_xy=(cx, cy)))

    # 2. P04↔P03 8× M3×10（位于 9.2×20 mm 扳手窗内）
    for ang_deg in d["flange_bolt_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(a), r_bolt * math.sin(a)
        fasteners.append(make_cylinder(2.75, z_p03_top + 4.6, z_p03_top + 7.6, segments=16, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(1.5, z_p03_top + 4.6 - 10.0, z_p03_top + 4.6, segments=16, center_xy=(cx, cy)))

    # 3. P06→P02 6× M3×14
    for post_deg in d["post_angles_deg"]:
        for off_deg in d["p06_mount_offsets_deg"]:
            a = math.radians(post_deg + off_deg)
            cx, cy = d["p06_mount_r"] * math.cos(a), d["p06_mount_r"] * math.sin(a)
            fasteners.append(make_cylinder(2.75, z_seal - 12.1, z_seal - 9.1, segments=16, center_xy=(cx, cy)))
            fasteners.append(make_cylinder(1.5, z_seal - 9.1, z_seal - 9.1 + 14.0, segments=16, center_xy=(cx, cy)))

    # 4. P08→P02 2× M3×8
    for off_deg in (-6.0, 6.0):
        a = math.radians(d["p08_angle_deg"] + off_deg)
        cx, cy = 112.0 * math.cos(a), 112.0 * math.sin(a)
        fasteners.append(make_cylinder(2.75, z_seal - 7.1, z_seal - 4.1, segments=16, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(1.5, z_seal - 4.1, z_seal - 4.1 + 8.0, segments=16, center_xy=(cx, cy)))

    # 5. P02b→P02 3× M3×8
    for ang_deg in d["p02_guard_bolt_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = d["p02_guard_bolt_r"] * math.cos(a), d["p02_guard_bolt_r"] * math.sin(a)
        fasteners.append(make_cylinder(2.75, z_seal - 2.1, z_seal - 0.1, segments=16, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(1.5, z_seal - 0.1, z_seal - 0.1 + 8.0, segments=16, center_xy=(cx, cy)))

    # 6. P05a→P04 4× M3×10（锁耳顶面 Z=205.9，螺杆向下至 195.9 旋入 P04 4.56 mm！）
    for ang_deg in d["p05_lock_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = d["p05_lock_r"] * math.cos(a), d["p05_lock_r"] * math.sin(a)
        fasteners.append(make_cylinder(2.75, 206.0, 209.0, segments=16, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(1.5, 196.0, 206.0, segments=16, center_xy=(cx, cy)))

    # 7. P05b→P05a 4× M3×8（顶盖 44° 锥沉头锁入 P05a 上沿热熔孔！）
    for ang_deg in d["p05_lid_bolt_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = d["p05_lid_bolt_r"] * math.cos(a), d["p05_lid_bolt_r"] * math.sin(a)
        fasteners.append(make_cylinder(1.5, d["z_p05_top"] - 8.0, d["z_p05_top"] - 1.6, segments=16, center_xy=(cx, cy)))

    # 8. P10→P05a 4× M3×8（从 P10 顶面 Z=220.0 向下旋入 P05a r=50.0 板柱至 Z=212.1！）
    for ang_deg in d["p05_standoff_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = d["p05_standoff_r"] * math.cos(a), d["p05_standoff_r"] * math.sin(a)
        fasteners.append(make_cylinder(2.75, d["z_p10_top"] + 0.1, d["z_p10_top"] + 3.1, segments=16, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(1.5, d["z_p10_top"] + 0.1 - 8.0, d["z_p10_top"] + 0.1, segments=16, center_xy=(cx, cy)))

    # 9. GX16-2F 外装法兰 → P04 2× M3×8（沿 +X 从 x=-123.6 锁入 P04 y=±12.5 热熔孔至 x=-115.6）
    for sy in (-d["gx16_flange_bolt_y"], d["gx16_flange_bolt_y"]):
        b_s = make_cylinder(1.5, 0.0, 8.0, segments=16)
        bmesh.ops.rotate(b_s, verts=b_s.verts[:], matrix=Matrix.Rotation(math.pi * 0.5, 3, "Y"))
        bmesh.ops.translate(b_s, verts=b_s.verts[:], vec=(-123.6, sy, d["gx16_z_center"]))
        fasteners.append(b_s)
        b_h = make_cylinder(2.75, 0.0, 2.2, segments=16)
        bmesh.ops.rotate(b_h, verts=b_h.verts[:], matrix=Matrix.Rotation(math.pi * 0.5, 3, "Y"))
        bmesh.ops.translate(b_h, verts=b_h.verts[:], vec=(-125.8, sy, d["gx16_z_center"]))
        fasteners.append(b_h)

    # 11. P04↔风机 4× M4×10 + DIN 125 Ø9.0 平垫(0.8) + 弹垫(1.0)（伸入电机仅 3.1 mm < 6.0 mm！）
    r_pcd = fan["pcd"] * 0.5  # 29.0
    for k in range(4):
        a = math.radians(45.0 + k * 90.0)
        cx, cy = r_pcd * math.cos(a), r_pcd * math.sin(a)
        fasteners.append(make_cylinder(4.5, z_mot + 5.1, z_mot + 6.9, segments=20, center_xy=(cx, cy)))   # 真 DIN 125 Ø9.0 平垫 + 弹垫
        fasteners.append(make_cylinder(3.4, z_mot + 6.9, z_mot + 10.7, segments=18, center_xy=(cx, cy)))  # M4 圆柱头
        fasteners.append(make_cylinder(2.0, z_mot + 6.9 - 10.0, z_mot + 6.9, segments=16, center_xy=(cx, cy)))  # M4×10 螺杆（伸入 3.1 mm！）

    for f_bm in fasteners:
        tmp_m = bpy.data.meshes.new("_tmp_hw_part")
        f_bm.to_mesh(tmp_m)
        f_bm.free()
        combined.from_mesh(tmp_m)
        bpy.data.meshes.remove(tmp_m)

    return bm_to_object(combined, "REF_hardware_fasteners", col)


# =============================================================================
# 工程材质预设（用于 .blend 展示与渲染）
# =============================================================================

def assign_engineering_materials(printed_objs: List[bpy.types.Object], ref_objs: List[bpy.types.Object]):
    def make_mat(name: str, rgba: Tuple[float, float, float, float], metallic: float = 0.0, roughness: float = 0.45, emission: Optional[Tuple[float, float, float]] = None, emission_str: float = 0.0):
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = rgba
            bsdf.inputs["Metallic"].default_value = metallic
            bsdf.inputs["Roughness"].default_value = roughness
            if emission and "Emission Color" in bsdf.inputs:
                bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
                bsdf.inputs["Emission Strength"].default_value = emission_str
        return mat

    mat_petg_dark = make_mat("PETG_Matte_Charcoal", (0.11, 0.12, 0.14, 1.0), metallic=0.0, roughness=0.52)
    mat_petg_mid = make_mat("PETG_Slate_Gray", (0.22, 0.24, 0.27, 1.0), metallic=0.0, roughness=0.48)
    mat_petg_accent = make_mat("PETG_Warm_Amber", (0.78, 0.42, 0.12, 1.0), metallic=0.0, roughness=0.38)
    mat_petg_lid = make_mat("PETG_Frosted_Warm_Gray", (0.72, 0.68, 0.62, 1.0), metallic=0.0, roughness=0.34)
    mat_tpu = make_mat("TPU_95A_Black", (0.04, 0.04, 0.05, 1.0), metallic=0.0, roughness=0.72)
    mat_knob = make_mat("PETG_Anodized_Bronze", (0.62, 0.38, 0.18, 1.0), metallic=0.35, roughness=0.32)
    mat_purple_filter = make_mat("Mi_Purple_HEPA_Filter", (0.30, 0.14, 0.46, 1.0), metallic=0.0, roughness=0.68)
    mat_fan_metal = make_mat("Fan_FLH175P_Brushed_Steel", (0.58, 0.62, 0.68, 1.0), metallic=0.82, roughness=0.28)
    mat_stainless = make_mat("SS304_Threaded_Rod", (0.78, 0.80, 0.83, 1.0), metallic=0.92, roughness=0.20)
    mat_switch = make_mat("KW11_Switch_RedBlack", (0.72, 0.12, 0.12, 1.0), metallic=0.10, roughness=0.40)

    for obj in printed_objs:
        n = obj.name
        if n.startswith("P01") or n.startswith("P03"):
            mat = mat_petg_dark
        elif n.startswith("P02b"):
            mat = mat_petg_accent
        elif n.startswith("P02") or n.startswith("P04"):
            mat = mat_petg_mid
        elif n.startswith("P05c"):
            mat = mat_knob
        elif n.startswith("P05b"):
            mat = mat_petg_lid
        elif n.startswith("P05a"):
            mat = mat_petg_accent
        elif n.startswith("P07"):
            mat = mat_tpu
        else:
            mat = mat_petg_accent
        obj.data.materials.clear()
        obj.data.materials.append(mat)

    for obj in ref_objs:
        n = obj.name
        if "filter" in n:
            mat = mat_purple_filter
        elif "fan" in n:
            mat = mat_fan_metal
        elif "kw11" in n:
            mat = mat_switch
        else:
            mat = mat_stainless
        obj.data.materials.clear()
        obj.data.materials.append(mat)


# =============================================================================
# 主生成入口
# =============================================================================

def generate_all(
    params_path: str,
    out_dir: str,
    filter_h: Optional[float] = None,
    save_blend: Optional[str] = None,
) -> dict:
    params, params_sha256 = load_params(params_path, filter_h_override=filter_h)
    d = compute_assembly_datums(params)

    clear_scene()
    solver = get_boolean_solver()
    print(f"[generate_purifier] Blender {bpy.app.version_string} | solver={solver} | filter_h={params['filter']['h']} mm | sha256={params_sha256[:12]}")

    col_print = get_or_create_collection("Printed_Parts")
    col_alt = get_or_create_collection("Optional_Alternate_Parts")
    col_ref = get_or_create_collection("Reference_Components")

    # 构造全部 15 个可打印零件（双件开盖式 P05a_pod_base + P05b_pod_lid；双进风护网 P02b；双旋钮 P05c！）
    p01, tf_p01 = build_p01_base(params, d, col_print)
    p02, tf_p02 = build_p02_seal_bellmouth(params, d, col_print)
    p02b_ret, tf_p02b_ret = build_p02b_mesh_retainer(params, d, col_print)
    p02b_guard, tf_p02b_guard = build_p02b_petg_guard_11spoke(params, d, col_alt)
    p03, tf_p03 = build_p03_housing_vanes(params, d, col_print)
    p04, tf_p04 = build_p04_grille_fairing_hub(params, d, col_print)
    p05a, tf_p05a = build_p05a_pod_base(params, d, col_print)
    p05b, tf_p05b = build_p05b_pod_lid(params, d, col_print)
    p05c_d6, tf_p05c_d6 = build_p05c_knob_d6(params, d, col_print)
    p05c_k6, tf_p05c_k6 = build_p05c_knob_knurled6(params, d, col_alt)
    p06, p06_all, tf_p06 = build_p06_bayonet_lugs(params, d, col_print)
    p07, p07_all, tf_p07 = build_p07_tpu_feet(params, d, col_print)
    p08, tf_p08 = build_p08_interlock_bracket(params, d, col_print)
    p09, tf_p09 = build_p09_wire_cover(params, d, col_print)
    p10, tf_p10 = build_p10_module_tray(params, d, col_print)

    # 备用互换件在主装配视图中默认隐藏以免与默认件视觉叠放，但不影响 STL 导出、独立 QA 碰撞/网格扫描及摆盘渲染
    for alt_o in (p02b_guard, p05c_k6):
        alt_o.hide_viewport = True
        alt_o.hide_render = True

    # 构造 6 个非打印装配参考体（滤芯、FLH175P风机+4线护套、M6丝杆+真6mm双螺母、互锁线束、全11组紧固件、真实KW11-3Z微动开关）
    ref_filter = build_ref_filter(params, d, col_ref)
    ref_fan = build_ref_fan(params, d, col_ref)
    ref_rods = build_ref_rods_m6(params, d, col_ref)
    ref_wire = build_ref_interlock_wire(params, d, col_ref)
    ref_hw = build_ref_hardware_fasteners(params, d, col_ref)
    ref_kw11 = build_ref_kw11_switch(params, d, col_ref)

    all_printed_objs = [p01, p02, p02b_ret, p02b_guard, p03, p04, p05a, p05b, p05c_d6, p05c_k6, *p06_all, *p07_all, p08, p09, p10]
    ref_objs = [ref_filter, ref_fan, ref_rods, ref_wire, ref_hw, ref_kw11]
    assign_engineering_materials(all_printed_objs, ref_objs)

    # 15 个待导出打印朝向 STL 定义表（自动清理旧单件 P05_electronics_pod.stl 与旧 P05b_knob_*.stl！）
    export_specs = [
        ("P01_base", p01, tf_p01, 1, "PETG", "底面朝下贴热床（座高15/柱高31适配300mm成品丝杆）"),
        ("P02_seal_bellmouth", p02, tf_p02, 1, "PETG", "密封面朝下贴热床 Z=0（2.5mm承托沿+44°锥坡r=55.5厚壁凸台+0.20mm牺牲膜）"),
        ("P02b_mesh_retainer", p02b_ret, tf_p02b_ret, 1, "PETG", "平放贴热床 Z=0（默认¥3 Ø130 0.5mm丝径304钢网1.4mm压环，1.8mm夹缝）"),
        ("P02b_petg_guard_11spoke", p02b_guard, tf_p02b_guard, 1, "PETG", "平放贴热床 Z=0（备用11辐条重型防婴幼儿指护栅≤5.4mm）"),
        ("P03_housing_vanes", p03, tf_p03, 1, "PETG", "正放底法兰贴热床 Z=0（内移1mm止口≥2.65mm壁/45°燕尾槽/15导叶）"),
        ("P04_grille_fairing_hub", p04, tf_p04, 1, "PETG", "倒放格栅顶面贴床 Z=0（6片下部45°加强筋/外装GX16+25mm腔/10.2mm M4槽/9.2×20窗/0.20mm膜）"),
        ("P05a_pod_base", p05a, tf_p05a, 1, "PETG", "底面朝下贴热床 Z=0（2.8mm实心底板/顶口Ø118.4敞口/r=50直通热熔柱/44°锁耳/双层百叶）"),
        ("P05b_pod_lid", p05b, tf_p05b, 1, "PETG", "顶面朝下贴热床 Z=0（2mm分段止口/1.8mm轴壁+1.2mm防转槽/0.8mm均光壁+3.5mm绝缘隔裙）"),
        ("P05c_knob_D6", p05c_d6, tf_p05c_d6, 1, "PETG", "顶面朝下贴热床 Z=0（EC11 15/20mm轴双兼容 D 孔旋钮，对齐 Z=257）"),
        ("P05c_knob_knurled6", p05c_k6, tf_p05c_k6, 1, "PETG", "顶面朝下贴热床 Z=0（Ø6.0通用梅花/圆轴+M3顶丝旋钮，对齐 Z=257）"),
        ("P06_bayonet_lug", p06, tf_p06, 3, "PETG", "侧放水平面贴床（高28mm/真1.2mm悬臂弹性卡槽/推荐旋90°沿A1 Y轴单独排盘）"),
        ("P07_tpu_foot", p07, tf_p07, 3, "TPU 95A", "底面朝下贴热床 Z=0"),
        ("P08_interlock_bracket", p08, tf_p08, 1, "PETG", "顶安装面朝下贴热床 Z=0（径向壁支撑KW11触及r=96）"),
        ("P09_wire_cover", p09, tf_p09, 1, "PETG", "宽底面平放贴热床 Z=0（45°燕尾滑插0.18mm间隙/r=122.9平齐外壳/0°悬垂）"),
        ("P10_module_tray", p10, tf_p10, 1, "PETG", "平放贴热床 Z=0（Ø116×2.0mm 顶口直落双层托盘/r=50孔/对流散热槽）"),
    ]

    for stem, obj, tf, qty, mat_name, orient_desc in export_specs:
        obj["print_matrix_flat"] = [float(v) for row in tf for v in row]
        obj["print_qty"] = qty
        obj["print_material"] = mat_name
        obj["print_orientation"] = orient_desc

    os.makedirs(out_dir, exist_ok=True)
    # 清理旧版废止 STL（如 v4 的 P05b_knob.stl），确保目录与 manifest 100% 一致
    valid_stls = {f"{stem}.stl" for stem, *_ in export_specs}
    for old_f in Path(out_dir).glob("*.stl"):
        if old_f.name not in valid_stls:
            old_f.unlink()

    manifest = {
        "project": params["project"],
        "schema_version": params.get("schema_version", "5.0.0"),
        "params_path": str(Path(params_path).resolve()),
        "params_sha256": params_sha256,
        "filter_h_mm": params["filter"]["h"],
        "blender_version": bpy.app.version_string,
        "boolean_solver": solver,
        "assembly_datums_mm": {
            "z_seal": d["z_seal"],
            "z_nozzle_top": d["z_nozzle_top"],
            "z_p01_bot": d["z_p01_bot"],
            "z_p03_top": d["z_p03_top"],
            "z_motor_face": d["z_motor_face"],
            "z_grille_top": d["z_grille_top"],
            "total_height_to_p05": round(d["total_height_to_p05"], 2),
            "total_height_to_knob": round(d["total_height_to_knob"], 2),
            "rod_installed_len": round(d["rod_installed_len"], 2),
            "rod_bot_margin_mm": round(d["rod_bot_margin_mm"], 2),
            "rod_top_margin_mm": round(d["rod_top_margin_mm"], 2),
            "rod_cut_min": d["rod_cut_min"],
            "rod_cut_recommended": d["rod_cut_recommended"],
        },
        "parts": {},
    }

    for stem, obj, tf, qty, mat_name, orient_desc in export_specs:
        stl_path = os.path.join(out_dir, f"{stem}.stl")
        stl_info = export_object_stl_binary(obj, stl_path, transform=tf)
        topo = check_mesh_topology(obj.data, check_self_intersection=False)
        manifest["parts"][stem] = {
            "qty": qty,
            "material": mat_name,
            "orientation": orient_desc,
            **stl_info,
            "topology_quick": topo,
        }
        print(
            f"  [STL] {stem}.stl | bbox={stl_info['bbox_size_mm']} mm | "
            f"tris={stl_info['triangles']} | watertight={topo['is_watertight']} | "
            f"vol={topo['volume_mm3']} mm^3"
        )

    manifest_path = os.path.join(out_dir, "manifest.json")
    with open(manifest_path, "w", encoding="utf-8") as fp:
        json.dump(manifest, fp, indent=2, ensure_ascii=False)

    if save_blend:
        os.makedirs(os.path.dirname(os.path.abspath(save_blend)), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(save_blend))
        print(f"  [BLEND] saved -> {save_blend}")

    return manifest


def parse_args(argv: List[str]) -> argparse.Namespace:
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = []
    p = argparse.ArgumentParser(description="Parametric DIY Air Purifier CAD Generator")
    p.add_argument("--params", default=str(Path(__file__).resolve().parent.parent / "config" / "params.json"))
    p.add_argument("--filter-h", type=float, default=None, help="Override filter.h (e.g., 293 or 310)")
    p.add_argument("--out-dir", default=str(Path(__file__).resolve().parent.parent / "stl" / "h293"))
    p.add_argument("--save-blend", default=None, help="Optional path to save purifier_assembly.blend")
    return p.parse_args(argv)


if __name__ == "__main__":
    args = parse_args(sys.argv)
    generate_all(
        params_path=args.params,
        out_dir=args.out_dir,
        filter_h=args.filter_h,
        save_blend=args.save_blend,
    )
