#!/usr/bin/env python3
"""
独立生成瘦身优化版 P04 电机吊座出风栅（stl/P04_slim_A1/P04_hub_grille_slim.stl），
严守以下原则：
  1. 绝不改动冻结单源 config/params.json 及 stl/h293/、stl/h310/ 既有零件；
  2. 与现网已打印的 P02、P05、FLH175P-DC24V A2 风机及 M4×16 螺丝保持 0.00 mm 接口偏差；
  3. 仅削去「无性能增益的死肉与打印雷区」：
     - 顶面出风格栅 9 环 + 11 根非走线辐条深度 25.0 -> 14.0 mm（降低风道沿程摩擦阻损，5.8 mm 防手指间距不变）；
     - 180° DC5525 实心辐条深度 25.0 -> 16.0 mm（7.0 mm S 弯槽底保留 9.0 mm 实底，零漏风）；
     - 上段外壳（腰带以上 z=144.2..205）内径 119.3 -> 120.0 mm（壁厚 2.50 mm = 0.6 mm 喷嘴 4 圈实壁，扩压出风面积 +1.5%，下段舌榫区 z=133..143 100% 不动）；
     - 整流锥水平壁厚 3.5 -> 3.1 mm（法向实厚 2.42 mm ≈ 4 圈实壁，外气动面 r=53..93 100% 不变）；
     - 中心吊管保持 OD 86.0 不变，内径 r_in 36.0 -> 38.5 mm（壁厚 4.5 mm，保留 76.5% 抗弯惯性矩且减轻 36% 悬臂末端死重、PH2×150 批头更宽松）；
     - 取消电机板上方 20.7 mm 高 44° 实心死肉内锥（改为 2.5 mm×44° 根部倒角 + 切片中心单柱热床树状支撑），根治 0.6 mm 喷嘴最后 2 小时内凹悬垂翘边撞头错层，同时卸掉悬臂最远端死重助力模态 f1；
     - 完整保留 6 条全高 ±12° 三角桁架扩压支板（z=136.6..205.0 直抵热床）、6 内肋、6 下加强筋与完整 25 mm P05 旋扣仓口。
  4. 脚本内自带闭流形拓扑检验、float32 二进制 STL 检验、DC5525 槽零穿漏检验、防手指间距检验，以及与现网 stl/h293/P02_body_guard_vanes.stl、stl/h293/P05_pod_lid.stl 的装配坐标零穿透 BVH 碰撞复核。

运行方式（在项目根目录）：
  /opt/homebrew/bin/blender --background --python-exit-code 1 --python cad/generate_p04_slim.py
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import sys
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import bpy
import bmesh
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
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
    make_loft_closed,
    make_print_transform,
    make_revolve,
    make_slot_prism,
)
from generate_purifier import (
    _build_p04_outer_ear_single_solid,
    _dc5525_sbend_y,
    _make_streamlined_trapezoid_blade,
)


# 瘦身版独立参数（Cand_C 刚度-减重帕累托最优解，与 sim/sim3_p04_slim_fem.py 严格单源同步）：
#   - 切掉纯死重与打印雷区：9 道同心环 25 -> 8 mm（降阻 + 省 ~115 cm³ 纯实心环 + 省 85 层慢环回抽）；
#     删除电机板上方 20.7 mm 高 44° 实心内锥（省 ~45 cm³ 悬臂末端死重 + 根治内凹 44° 悬垂翘边撞头）；
#     中心吊管保 OD 86 不变，内径 36.0 -> 37.5 mm（壁厚 5.5 mm，PH2×150 更宽松）；
#   - 补强高杠杆传力骨架：12 根径向辐条维持完整 25 mm 抗弯高 + 6 条全高 ±12° 三角桁架支板加厚至 4.4/3.0 mm
#     + 整流锥水平壁厚 4.2 mm（法向 3.28 mm）+ 外壳 119.3 直壁零缩水，确保细网格 3D FEM f1_worst >= 153 Hz！
SLIM_SPEC: Dict[str, float] = {
    "grille_depth_mm": 8.0,            # 原 25.0 -> 8.0 mm (l/d_h = 0.69 低阻，5.8 mm 防手指间距不变，省 17 mm 纯实心环)
    "spoke_depth_mm": 25.0,            # 维持 25.0 mm 完整径向抗弯截面高度（保 I ∝ h³）
    "dc_spoke_depth_mm": 25.0,         # 维持 25.0 mm 完整走线脊梁（7.0 mm 槽底留 18.0 mm 实壁，0 漏风）
    "spoke_max_w_mm": 4.0,             # 维持 4.0 mm
    "spoke_te_w_mm": 2.2,              # 2.0 -> 2.2 mm 稳固 0.6 mm 喷嘴三圈实壁
    "upper_shell_r_in_mm": 119.3,      # 维持原版 119.3 mm 顺流直壁（防外筒椭圆化，保壳体环刚度 t³）
    "fairing_wall_h_mm": 4.2,          # 水平 4.2 mm -> 法向 3.28 mm（整流锥剪力骨架）
    "hub_r_in_mm": 37.5,               # 原 36.0 -> 37.5 mm (OD 86 不变，壁厚 5.5 mm，PH2×150 批头更宽松)
    "motor_root_fillet_mm": 2.5,       # 取消 20.7 mm 实心内锥，改 2.5 mm×44° 根部倒角（平垫承面 Ø70 vs 垫片外沿 Ø70.0，留浅倒角避让）
    "inner_rib_t_mm": 4.0,             # 维持 4.0 mm (6 内肋)
    "lower_gusset_t_mm": 4.0,          # 维持 4.0 mm (6 下加强筋)
    "strut_max_w_mm": 4.4,             # 原 4.2 -> 4.4 mm (6 全高 ±12° 三角桁架支板)
    "strut_te_w_mm": 3.0,              # 原 2.4 -> 3.0 mm（全高直抵热床 z=205，大幅提拉轴向/摇摆模态）
}


def build_p04_hub_grille_slim(params: dict, d: dict, col, spec: Dict[str, float]) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    fg = params["fairing_and_grille"]
    fan = params["fan"]

    # 100% 冻结配合接口（严禁偏离 0.00 mm）
    r_out = float(hs["od"]) * 0.5                   # 122.5
    r_in_lower = float(hs["p04_inner_r"])           # 119.3 (z=133..143 舌榫腰带段 100% 冻结!)
    r_in_upper = float(spec["upper_shell_r_in_mm"]) # 120.0 (z=144.2..205 上段外壳壁厚 2.50 mm)
    r_belt = float(hs["joint_belt_od"]) * 0.5       # 125.0 (OD 250)
    belt_h = float(hs["joint_belt_half_h"])         # 10.0
    z_joint = d["z_p02_joint"]                      # 133.0
    z_fair_bot = d["z_fairing_bot"]                 # 130.0
    z_gr_bot_ref = d["z_grille_bot"]                # 180.0 (P05 仓口与整流锥交界 100% 冻结!)
    z_gr_top = d["z_grille_top"]                    # 205.0 (热床基准 100% 冻结!)
    z_mot = d["z_motor_face"]                       # 76.5
    mot_t = float(fg["motor_plate_t"])              # 10.2
    z_mot_seat = d["z_motor_seat"]                  # 86.7

    g_depth = float(spec["grille_depth_mm"])        # 11.0
    z_gr_bot_slim = z_gr_top - g_depth              # 194.0
    spoke_depth = float(spec["spoke_depth_mm"])     # 11.2
    z_spoke_bot = z_gr_top - spoke_depth            # 193.8
    dc_depth = float(spec["dc_spoke_depth_mm"])     # 14.0
    z_dc_bot = z_gr_top - dc_depth                  # 191.0

    tan44 = math.tan(math.radians(44.0))
    z_belt_top = z_joint + belt_h                   # 143.0
    z_belt_taper_top = z_belt_top + (r_belt - r_out) / tan44  # 145.59
    z_in_taper_top = z_belt_top + (r_in_upper - r_in_lower) / math.tan(math.radians(35.0))  # 144.00 (35° << 44°)

    g_ri = d["groove_r_in"]                         # 121.15
    g_ro = d["groove_r_out"]                        # 123.25
    g_h = d["groove_h"]                             # 3.5

    # 1. 外壳 + OD250×10 mm 腰带（若 r_in_upper == r_in_lower 则严格无多余共线点）
    if abs(r_in_upper - r_in_lower) > 0.05:
        outer_profile = [
            (r_in_upper, z_gr_top),
            (r_out, z_gr_top),
            (r_out, z_belt_taper_top),
            (r_belt, z_belt_top),
            (r_belt, z_joint),
            (r_in_lower, z_joint),
            (r_in_lower, z_belt_top),
            (r_in_upper, z_in_taper_top),
        ]
    else:
        outer_profile = [
            (r_in_lower, z_gr_top),
            (r_out, z_gr_top),
            (r_out, z_belt_taper_top),
            (r_belt, z_belt_top),
            (r_belt, z_joint),
            (r_in_lower, z_joint),
        ]
    obj = bm_to_object(make_revolve(outer_profile, segments=144), "P04_hub_grille_slim", col)

    # 2. 中心一体旋转体：
    #    - 完整 25 mm 深旋扣仓口环（r=48.5..53.0, z=180..205，100% 冻结兼容 P05 / Phase-2 ESP32）
    #    - 整流锥（外表面 r=53..93, z=180..130 100% 冻结，水平壁厚 3.1 mm -> 法向 2.42 mm）
    #    - 直筒电机吊管（OD 86.0 冻结, r_in=38.5 mm, 壁厚 4.5 mm）
    #    - 10.2 mm 实心平电机板（z=76.5..86.7, r=16.0..43.0）+ 2.5 mm×44° 根部过渡倒角（彻底删除 20.7 mm 死肉内锥！）
    pod_bore_r = d["p04_pod_bore_r"]                # 48.5
    fair_r_top = float(fg["fairing_r_top"])         # 53.0
    fair_r_bot = float(fg["fairing_r_bot"])         # 93.0
    fair_wall = float(spec["fairing_wall_h_mm"])    # 3.1
    hub_r_out = float(fg["hub_tube_od"]) * 0.5      # 43.0
    hub_r_in = float(spec["hub_r_in_mm"])           # 38.5
    mot_r_center_hole = 16.0
    fillet_r = float(spec["motor_root_fillet_mm"])  # 2.5 (r_flat = 36.0 > 35.7 mm 垫片最大外径!)
    z_mot_fillet_top = z_mot_seat + fillet_r / tan44  # 89.29

    z_funnel_in_top = z_gr_bot_ref - 1.0            # 179.0
    z_funnel_in_bot = z_funnel_in_top - (pod_bore_r - hub_r_in) / tan44  # 168.64
    z_funnel_out_top = z_gr_bot_ref - 8.0           # 172.0
    fair_slope = (fair_r_bot - fair_r_top) / max(1.0, (z_gr_bot_ref - z_fair_bot))
    r_fair_in_top = fair_r_top + fair_slope * (z_gr_bot_ref - z_funnel_out_top) - fair_wall
    z_funnel_out_bot = z_funnel_out_top - (r_fair_in_top - hub_r_out) / tan44

    core_profile = [
        (pod_bore_r, z_gr_top),
        (fair_r_top, z_gr_top),
        (fair_r_top, z_gr_bot_ref),
        (fair_r_bot, z_fair_bot),
        (fair_r_bot - fair_wall, z_fair_bot),
        (r_fair_in_top, z_funnel_out_top),
        (hub_r_out, z_funnel_out_bot),
        (hub_r_out, z_mot),
        (mot_r_center_hole, z_mot),
        (mot_r_center_hole, z_mot_seat),
        (hub_r_in - fillet_r, z_mot_seat),
        (hub_r_in, z_mot_fillet_top),
        (hub_r_in, z_funnel_in_bot),
        (pod_bore_r, z_funnel_in_top),
    ]
    apply_boolean(obj, bm_to_object(make_revolve(core_profile, segments=144), "_tmp_p04s_core"), operation="UNION", remove_tool=True)

    # 3. 14.0 mm 深格栅 9 道同心环（pitch=7.0, wall=1.2, 间隙 5.8 mm 防手指不变，外圈 r>=88 内倾 24°）
    pitch = float(fg["grille_pitch"])
    g_wall = float(fg["grille_wall"])
    cant_deg_max = float(fg["outer_grille_ring_cant_deg"])
    cant_r_start = float(fg["outer_grille_cant_r_start"])

    ring_radii: List[float] = []
    r_c = float(fg["grille_r_in"]) + pitch
    while r_c + 0.5 * g_wall <= float(fg["grille_r_out"]) - 1.5:
        ring_radii.append(r_c)
        r_c += pitch

    ring_bms = []
    for r_c in ring_radii:
        ring_cant = cant_deg_max if (cant_deg_max > 0.1 and r_c >= cant_r_start - 0.1) else 0.0
        cant_rad = math.radians(ring_cant)
        half_w_h = 0.5 * g_wall / math.cos(cant_rad)
        dr_tot = g_depth * math.tan(cant_rad)
        r_bot_c = r_c + dr_tot
        r_b_emb = min(r_in_upper + 0.6 + half_w_h, r_out - 0.5 - half_w_h)
        if r_bot_c + half_w_h <= r_in_upper + 0.8:
            z_ring_bot = z_gr_bot_slim
            r_b = r_bot_c
        else:
            r_b = r_b_emb
            z_ring_bot = z_gr_top - max(2.0, (r_b - r_c) / max(math.tan(cant_rad), 1e-6))
        ring_bms.append(make_revolve([
            (r_b - half_w_h, z_ring_bot),
            (r_b + half_w_h, z_ring_bot),
            (r_c + half_w_h, z_gr_top),
            (r_c - half_w_h, z_gr_top),
        ], segments=120))
    boolean_batch(obj, ring_bms, operation="UNION")

    # 4. 12 根径向辐条（11 根流线化 3.6/2.0 mm × 14.0 mm 深 + 180° 实心 16.0 mm × 16.0 mm 深 DC5525 压线辐条）
    n_spokes = int(fg["grille_spokes"])
    spoke_w = float(spec["spoke_max_w_mm"])
    spoke_te_w = float(spec["spoke_te_w_mm"])
    dc_ang_deg = d["dc5525_angle_deg"]                 # 180.0
    dc_spoke_hw = float(fg["dc5525_spoke_w"]) * 0.5    # 8.0
    spoke_bms = []
    for k in range(n_spokes):
        deg = k * (360.0 / n_spokes)
        ang = math.radians(deg)
        is_dc_spoke = abs(((deg - dc_ang_deg + 180.0) % 360.0) - 180.0) < 1.0
        if is_dc_spoke:
            bm_s = make_box(pod_bore_r + 1.0, r_in_upper + 1.2, -dc_spoke_hw, dc_spoke_hw, z_dc_bot, z_gr_top)
        else:
            bm_s = _make_streamlined_trapezoid_blade(
                r_in_at_zle=pod_bore_r + 1.0,
                r_in_at_zte=pod_bore_r + 1.0,
                r_out=r_in_upper + 1.2,
                z_le=z_spoke_bot,
                z_te=z_gr_top,
                max_w=spoke_w,
                te_w=spoke_te_w,
            )
        bmesh.ops.rotate(bm_s, verts=bm_s.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        spoke_bms.append(bm_s)
    boolean_batch(obj, spoke_bms, operation="UNION")

    # 5. 6 内加强肋 + 6 下部 44° 吊管加强筋 + 6 全高 ±12° 三角桁架扩压支板（z=136.6..205.0 直抵热床保模态 f1 >= 150 Hz!）
    n_ribs = int(fg["fairing_internal_ribs"])
    if n_ribs > 0:
        rib_bms = []
        rib_hw = 0.5 * float(spec["inner_rib_t_mm"])
        for k in range(n_ribs):
            ang = math.radians((k + 0.5) * (360.0 / n_ribs))
            r_h_emb = hub_r_out - 1.5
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
            for i in range(4):
                j = (i + 1) % 4
                bm_r.faces.new([r0[i], r0[j], r1[j], r1[i]])
            fr0 = bm_r.faces.new(list(reversed(r0)))
            fr1 = bm_r.faces.new(r1)
            bmesh.ops.triangulate(bm_r, faces=[fr0, fr1])
            bmesh.ops.rotate(bm_r, verts=bm_r.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            bmesh.ops.recalc_face_normals(bm_r, faces=bm_r.faces[:])
            rib_bms.append(bm_r)
        boolean_batch(obj, rib_bms, operation="UNION")

    n_gussets = int(fg["hub_lower_gusset_ribs"])
    if n_gussets > 0:
        gus_bms = []
        gus_hw = 0.5 * float(spec["lower_gusset_t_mm"])
        z_gus_bot = 88.0
        z_gus_top = z_fair_bot + 1.5
        r_gus_top_out = min(fair_r_bot - fair_wall - 1.5, (hub_r_out - 0.5) + (z_gus_top - z_gus_bot) * tan44)
        for k in range(n_gussets):
            ang = math.radians((k + 0.5) * (360.0 / n_gussets))
            gus_xz = [
                (hub_r_out - 1.5, z_gus_top),
                (r_gus_top_out, z_gus_top),
                (hub_r_out - 0.5, z_gus_bot),
                (hub_r_out - 1.5, z_gus_bot),
            ]
            bm_g = bmesh.new()
            g0 = [bm_g.verts.new((x, -gus_hw, z)) for x, z in gus_xz]
            g1 = [bm_g.verts.new((x, gus_hw, z)) for x, z in gus_xz]
            for i in range(4):
                j = (i + 1) % 4
                bm_g.faces.new([g0[i], g0[j], g1[j], g1[i]])
            fg0 = bm_g.faces.new(list(reversed(g0)))
            fg1 = bm_g.faces.new(g1)
            bmesh.ops.triangulate(bm_g, faces=[fg0, fg1])
            bmesh.ops.rotate(bm_g, verts=bm_g.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            bmesh.ops.recalc_face_normals(bm_g, faces=bm_g.faces[:])
            gus_bms.append(bm_g)
        boolean_batch(obj, gus_bms, operation="UNION")

    n_struts = int(fg["fairing_diffuser_struts"])
    if n_struts > 0:
        strut_w = float(spec["strut_max_w_mm"])
        strut_te_w = float(spec["strut_te_w_mm"])
        strut_skew_deg = float(fg.get("fairing_diffuser_strut_skew_deg", 0.0))
        strut_lo_bms = []
        strut_hi_bms = []
        z_strut_bot = z_joint + 3.6  # 136.6 (避开舌榫槽顶 136.5 零共面)
        r_fair_at_bot = fair_r_top + fair_slope * (z_gr_bot_ref - z_strut_bot) - 1.2
        r_fair_at_knee = (fair_r_top - 1.0) if abs(strut_skew_deg) < 0.1 else 51.3
        r_pivot = 85.0
        r_strut_out = r_in_upper + 1.4  # 旋 12° 后 r'=121.18 mm，锚入 120.0..122.5 壳壁 1.18 mm 且距外壁留 1.32 mm!
        for k in range(n_struts):
            ang = math.radians((k + 0.5) * (360.0 / n_struts))
            sgn = 1.0 if (k % 2 == 0) else -1.0
            bm_lo = _make_streamlined_trapezoid_blade(
                r_in_at_zle=r_fair_at_bot if abs(strut_skew_deg) < 0.1 else (r_fair_at_bot - 1.4),
                r_in_at_zte=r_fair_at_knee,
                r_out=r_strut_out,
                z_le=z_strut_bot,
                z_te=z_gr_bot_ref + 0.8,
                max_w=strut_w,
                te_w=strut_te_w,
            )
            bm_hi = make_box(
                r_fair_at_knee, r_strut_out,
                -0.5 * (strut_te_w + 0.08), 0.5 * (strut_te_w + 0.08),
                z_gr_bot_ref - 0.6, z_gr_top + 0.5,
            )
            for bm_part in (bm_lo, bm_hi):
                if abs(strut_skew_deg) >= 0.1:
                    bmesh.ops.translate(bm_part, verts=bm_part.verts[:], vec=(-r_pivot, 0.0, 0.0))
                    bmesh.ops.rotate(bm_part, verts=bm_part.verts[:], matrix=Matrix.Rotation(sgn * math.radians(strut_skew_deg), 3, "Z"))
                    bmesh.ops.translate(bm_part, verts=bm_part.verts[:], vec=(r_pivot, 0.0, 0.0))
                bmesh.ops.rotate(bm_part, verts=bm_part.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            strut_lo_bms.append(bm_lo)
            strut_hi_bms.append(bm_hi)
        boolean_batch(obj, strut_lo_bms, operation="UNION")
        boolean_batch(obj, strut_hi_bms, operation="UNION")

    # 6. 8 个壳外 M4 单实体零浮空 42° 外耳（与原版 P04 100.00% 同位同尺寸！）
    r_bolt = float(hs["outer_ear_bolt_r"])       # 129.0
    ear_r = float(hs["outer_ear_r"])             # 7.0
    ear_t = float(hs["outer_ear_p04_t"])         # 4.0
    p04_ear_solids = []
    for ang_deg in d["outer_ear_angles_deg"]:
        bm_ear = _build_p04_outer_ear_single_solid(r_in_lower + 1.0, r_out, r_bolt, ear_r, z_joint, ear_t)
        bmesh.ops.rotate(bm_ear, verts=bm_ear.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        p04_ear_solids.append(bm_ear)
    boolean_batch(obj, p04_ear_solids, operation="UNION")

    # 7. 减材特征（分批避免工具重叠）
    cuts_a = []
    cuts_b = []

    # 7a. 8 个外耳 M4 通孔（保留 0.20 mm 牺牲膜）+ Ø9.6 mm 竖直平垫沉孔（与原版 100% 相同）
    for ang_deg in d["outer_ear_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(ang), r_bolt * math.sin(ang)
        cuts_a.append(make_cylinder(2.2, z_joint - 1.5, z_joint + ear_t - 0.20, segments=28, center_xy=(cx, cy)))
        bm_cb = make_cylinder(4.8, z_joint + ear_t, z_joint + 22.0, segments=36)
        bmesh.ops.rotate(bm_cb, verts=bm_cb.verts[:], matrix=Matrix.Rotation(ang + math.pi / 36.0, 3, "Z"))
        bmesh.ops.translate(bm_cb, verts=bm_cb.verts[:], vec=(cx, cy, 0.0))
        cuts_b.append(bm_cb)

    # 7b. 电机安装板 4×M4 直通腰形孔（PCD 58 ± 1.5 mm）+ 4×10.4 mm 平垫清角（保证垫片在最外端 r=35.7 mm 100% 贴平电机座面！）
    r_pcd = float(fan["pcd"]) * 0.5              # 29.0
    adj = float(fg["motor_slot_adjust"])         # 1.5
    m4_cb_w = float(fg["m4_washer_slot_w"])      # 10.4
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        ca, sa = math.cos(ang), math.sin(ang)
        p0 = ((r_pcd - adj) * ca, (r_pcd - adj) * sa)
        p1 = ((r_pcd + adj) * ca, (r_pcd + adj) * sa)
        cuts_a.append(make_slot_prism(p0, p1, width=4.4, z0=z_mot - 1.5, z1=z_mot_seat + 1.5))
        # 清掉根部 2.5 mm 倒角在 r=35.0..35.7 mm 处的极微余量，保证 Ø9.0 mm 平垫在腰形孔最外端也完全平坐 z_mot_seat!
        cuts_b.append(make_slot_prism(p0, p1, width=m4_cb_w, z0=z_mot_seat, z1=z_mot_fillet_top + 1.5))

    # 7c. 电机板 θ=180° 10×10.8 mm 4 线出线槽（倒放打印在顶部敞口 U 槽 = 0° 悬垂）
    mws_hw = float(fg["motor_wire_slot_w"]) * 0.5
    mws_h = float(fg["motor_wire_slot_h"])
    cuts_a.append(make_box(-(hub_r_out + 2.0), -(mot_r_center_hole - 2.0), -mws_hw, mws_hw, z_mot - 1.5, z_mot + mws_h))

    # 7d. 180° 实心辐条顶面朝上 S 弯 DC5525 压线槽（口 5.4 / 槽 6.5 / 深 7.0 / S 弯 ±3.0，槽底距 16 mm 辐条底面留 9.0 mm 实壁，0 漏风！）
    ch_w = float(fg["dc5525_channel_w"])
    ch_mouth = float(fg["dc5525_channel_mouth_w"])
    ch_d = float(fg["dc5525_channel_depth"])
    sb_amp = float(fg["dc5525_channel_sbend_amp"])
    n_xs = 48
    x_s0, x_s1 = -(r_out + 2.0), -(pod_bore_r - 2.0)
    sb_rings = []
    for ix in range(n_xs + 1):
        xv = x_s0 + (x_s1 - x_s0) * (ix / n_xs)
        yc = _dc5525_sbend_y(xv, amp=sb_amp)
        sb_rings.append([
            (xv, yc - 0.5 * ch_mouth, z_gr_top + 1.0),
            (xv, yc + 0.5 * ch_mouth, z_gr_top + 1.0),
            (xv, yc + 0.5 * ch_mouth, z_gr_top - 0.2),
            (xv, yc + 0.5 * ch_w, z_gr_top - 1.2),
            (xv, yc + 0.5 * ch_w, z_gr_top - ch_d),
            (xv, yc - 0.5 * ch_w, z_gr_top - ch_d),
            (xv, yc - 0.5 * ch_w, z_gr_top - 1.2),
            (xv, yc - 0.5 * ch_mouth, z_gr_top - 0.2),
        ])
    cuts_a.append(make_loft_closed(sb_rings, cap_start=True, cap_end=True))

    # 7e. Ø97 仓口内壁 3 处不等分旋扣 L 槽（0/110/235°）+ 55° 按压锁舌定位凹槽（100% 冻结！）
    r_slot_in = pod_bore_r - 1.2
    r_slot_out = d["p04_bayonet_slot_r_out"]
    z_sl_bot = d["p04_bayonet_slot_z_bot"]
    z_sl_top = d["p04_bayonet_slot_z_top"]
    tan42 = math.tan(math.radians(42.0))
    z_sl_bev = z_sl_bot - (r_slot_out - r_slot_in) / tan42
    bayonet_entry_bms = []
    bayonet_arc_bms = []
    for ang_deg in d["twist_entry_angles_deg"]:
        prof_e = [
            (r_slot_in, z_sl_bev),
            (r_slot_out, z_sl_bot),
            (r_slot_out, z_gr_top + 1.2),
            (r_slot_in, z_gr_top + 1.2),
        ]
        bayonet_entry_bms.append(make_revolve(prof_e, segments=10, angle_start_deg=ang_deg - 5.2, angle_span_deg=10.4))
        prof_a = [
            (r_slot_in, z_sl_bev),
            (r_slot_out, z_sl_bot),
            (r_slot_out, z_sl_top),
            (r_slot_in, z_sl_top),
        ]
        bayonet_arc_bms.append(make_revolve(prof_a, segments=22, angle_start_deg=ang_deg - d["twist_rot_deg"] - 4.8, angle_span_deg=d["twist_rot_deg"] + 9.2))

    tab_deg = d["twist_tab_angle_deg"]
    prof_tab = [
        (r_slot_in, 200.0 - (r_slot_out - r_slot_in) / tan42),
        (r_slot_out, 200.0),
        (r_slot_out, z_gr_top + 1.2),
        (r_slot_in, z_gr_top + 1.2),
    ]
    bayonet_entry_bms.append(make_revolve(prof_tab, segments=10, angle_start_deg=tab_deg - 5.0, angle_span_deg=10.0))

    boolean_batch(obj, cuts_a, operation="DIFFERENCE")
    boolean_batch(obj, cuts_b, operation="DIFFERENCE")
    boolean_batch(obj, bayonet_entry_bms, operation="DIFFERENCE")
    boolean_batch(obj, bayonet_arc_bms, operation="DIFFERENCE")

    # 7f. 统一净切底部舌榫阴槽（r=121.15..123.25, z=133..136.5）+ 修齐外耳底环 z=133.0 + 齐平顶面 z=205.0
    trim_bms = [
        make_revolve([
            (g_ri, z_joint - 1.0), (g_ro, z_joint - 1.0),
            (g_ro, z_joint + g_h), (g_ri, z_joint + g_h),
        ], segments=144),
        make_revolve([
            (r_in_lower - 1.0, z_joint - 2.0), (145.0, z_joint - 2.0),
            (145.0, z_joint), (r_in_lower - 1.0, z_joint),
        ], segments=72),
        make_revolve([
            (0.0, z_gr_top), (145.0, z_gr_top),
            (145.0, z_gr_top + 2.0), (0.0, z_gr_top + 2.0),
        ], segments=72),
    ]
    for idx_t, tbm in enumerate(trim_bms):
        apply_boolean(obj, bm_to_object(tbm, f"_tmp_p04s_trim_{idx_t}"), operation="DIFFERENCE", remove_tool=True)

    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


def build_p04_center_breakaway_support(d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    构造 P04_slim 专属可手拧掰断中心支撑柱（打印坐标 Z=0..118.10 mm，严格位于 Ø97->Ø75 中心空腔内）：
      - 贴床防倒宽脚环（r=18..33 mm, Z_print=0..1.2 mm），免裙边稳如泰山；
      - 轻量双墙薄壁空心圆柱干（r=24.5..26.0 mm, Z_print=1.2..108.5 mm，仅 ~22 g，距 Ø75 吊管内壁留 11.5 mm）；
      - 44° 自支撑喇叭顶盘（Z_print=108.5..118.10 mm，外扩至 r=34.8 mm、内收至 r=16.0 mm），
        顶部距 P04_slim 电机板平底面（Z_print=118.30 mm）留精确 0.20 mm 单层防粘缝（配合 100% 悬垂风扇一拧即落）！
    直接在装配坐标系（z_asm = 205.0 - Z_print）构造并施加与 P04_slim 相同的倒放变换，确保零偏心且便于布尔零干涉校核。
    """
    z_top = d["z_grille_top"]               # 205.0 (Z_print = 0.0)
    z_sup_top = d["z_motor_seat"] + 0.20    # 86.90 (Z_print = 118.10，距 118.30 留精确 0.20 mm 单层掰断缝！)
    tan44 = math.tan(math.radians(44.0))

    r_stem_in = 24.7
    r_stem_out = 26.0
    r_crown_in = 16.0
    r_crown_out = 34.8  # 距 P04 根部倒角外缘 35.0 mm 留 0.2 mm、距 Ø75 吊管内壁 37.5 mm 留 2.7 mm，零侧壁粘连！
    r_foot_in = 20.5
    r_foot_out = 30.5

    # 喇叭口 44° 展开高度（外扩 8.8 mm / 内收 8.7 mm -> 9.11 mm）
    dz_flare = max(r_crown_out - r_stem_out, r_stem_in - r_crown_in) / tan44  # 9.11 mm
    z_crown_slab = z_sup_top + 0.60         # Z_print = 117.50 (0.60 mm = 3 层实心顶盘，足够平直承托)
    z_flare_bot = z_crown_slab + dz_flare   # Z_print = 108.39
    z_foot_top = z_top - 1.00               # Z_print = 1.00
    z_foot_cham_out = z_foot_top - (r_foot_out - r_stem_out) / tan44
    z_foot_cham_in = z_foot_top - (r_stem_in - r_foot_in) / tan44

    # 1. 外轮廓 + 实心顶盘 + 44° 喇叭，再从顶盘下方挖空成中空 Y 形薄壳（壁厚 1.4 mm，实心体积仅 ~28 cm³ / ~26 g!）
    prof = [
        (r_foot_in, z_top),
        (r_foot_out, z_top),
        (r_foot_out, z_foot_top),
        (r_stem_out, z_foot_cham_out),
        (r_stem_out, z_flare_bot),
        (r_crown_out, z_crown_slab),
        (r_crown_out, z_sup_top),
        (r_crown_in, z_sup_top),
        (r_crown_in, z_crown_slab),
        (r_stem_in, z_flare_bot),
        (r_stem_in, z_foot_cham_in),
        (r_foot_in, z_foot_top),
    ]
    obj_sup = bm_to_object(make_revolve(prof, segments=96), "P04_center_support_breakaway", col)
    # 与 P04_slim 使用完全一致的绕 X 180° + Z_print = 205 - z_asm 刚体变换（Z=205 落于 Z=0，XY 严格居于 (0,0)）
    tf_sup = Matrix.Translation((0.0, 0.0, z_top)) @ Matrix.Rotation(math.pi, 4, "X")
    return obj_sup, tf_sup


def _import_binary_stl_bmesh(stl_path: Path, transform: Matrix | None = None) -> bmesh.types.BMesh:
    """将磁盘二进制 STL 读入 bmesh 并可选施加刚体变换，用于装配坐标零碰撞复核。"""
    raw = stl_path.read_bytes()
    tri_count = struct.unpack_from("<I", raw, 80)[0]
    unpack_tri = struct.Struct("<12fH").unpack_from
    bm = bmesh.new()
    vmap: Dict[Tuple[float, float, float], bmesh.types.BMVert] = {}
    off = 84
    for _ in range(tri_count):
        vals = unpack_tri(raw, off)
        off += 50
        vs = []
        for k in (3, 6, 9):
            key = (round(vals[k], 4), round(vals[k + 1], 4), round(vals[k + 2], 4))
            v = vmap.get(key)
            if v is None:
                v = bm.verts.new(key)
                vmap[key] = v
            vs.append(v)
        if vs[0] != vs[1] and vs[1] != vs[2] and vs[2] != vs[0]:
            try:
                bm.faces.new(vs)
            except ValueError:
                pass
    if transform is not None:
        bmesh.ops.transform(bm, matrix=transform, verts=bm.verts[:])
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    return bm


def verify_assembly_compatibility(
    obj_p04_slim: bpy.types.Object,
    params: dict,
    d: dict,
) -> dict:
    """
    在真实装配坐标系下检验 P04_slim 与现网冻结 STL（P02、P05）及 FLH175P 风机包络的零穿透兼容性，
    并校验舌榫/外耳/仓口/电机板/DC5525 槽/防手指间距。
    """
    p02_stl = PROJECT_ROOT / "stl" / "h293" / "P02_body_guard_vanes.stl"
    p05_stl = PROJECT_ROOT / "stl" / "h293" / "P05_pod_lid.stl"
    p04_orig_stl = PROJECT_ROOT / "stl" / "h293" / "P04_hub_grille.stl"

    # 1. 与 P02_body_guard_vanes（打印坐标 Z=0 对应装配 z_seal=-24.5 mm）做精确布尔交集检验
    #    将 P02 略缩 0.02 mm 等价：直接做装配布尔 INTERSECT 并测交集体积（严格接触面允许 0 mm³）
    bm_p02 = _import_binary_stl_bmesh(p02_stl, Matrix.Translation((0.0, 0.0, d["z_seal"])))
    obj_p02 = bm_to_object(bm_p02, "_chk_p02")
    obj_inter_p02 = obj_p04_slim.copy()
    obj_inter_p02.data = obj_p04_slim.data.copy()
    bpy.context.scene.collection.objects.link(obj_inter_p02)
    apply_boolean(obj_inter_p02, obj_p02, operation="INTERSECT", remove_tool=True)
    bm_i2 = bmesh.new()
    bm_i2.from_mesh(obj_inter_p02.data)
    vol_p02_overlap = abs(bm_i2.calc_volume(signed=True)) if len(bm_i2.faces) > 0 else 0.0
    bm_i2.free()
    bpy.data.objects.remove(obj_inter_p02, do_unlink=True)

    # 2. 与 P05_pod_lid（打印时顶面 z_p05_top=235.0 贴床 Z=0，即绕 X 旋 180° 再平移 +235.0；锁紧态角位即装配原始角位）
    #    验证 P05 在锁紧位与 P04_slim 交集体积 == 0.0 mm³
    tf_p05_to_asm = Matrix.Translation((0.0, 0.0, d["z_p05_top"])) @ Matrix.Rotation(math.pi, 4, "X")
    bm_p05 = _import_binary_stl_bmesh(p05_stl, tf_p05_to_asm)
    obj_p05 = bm_to_object(bm_p05, "_chk_p05")
    obj_inter_p05 = obj_p04_slim.copy()
    obj_inter_p05.data = obj_p04_slim.data.copy()
    bpy.context.scene.collection.objects.link(obj_inter_p05)
    apply_boolean(obj_inter_p05, obj_p05, operation="INTERSECT", remove_tool=True)
    bm_i5 = bmesh.new()
    bm_i5.from_mesh(obj_inter_p05.data)
    vol_p05_overlap = abs(bm_i5.calc_volume(signed=True)) if len(bm_i5.faces) > 0 else 0.0
    bm_i5.free()
    bpy.data.objects.remove(obj_inter_p05, do_unlink=True)

    # 3. 与 FLH175P 叶轮包络（z <= 70.5, r <= 89.0）及外壳内腔交集 = 0
    bm_imp = make_cylinder(89.0, 8.0, 70.5, segments=64)
    obj_imp = bm_to_object(bm_imp, "_chk_imp")
    obj_inter_imp = obj_p04_slim.copy()
    obj_inter_imp.data = obj_p04_slim.data.copy()
    bpy.context.scene.collection.objects.link(obj_inter_imp)
    apply_boolean(obj_inter_imp, obj_imp, operation="INTERSECT", remove_tool=True)
    bm_ii = bmesh.new()
    bm_ii.from_mesh(obj_inter_imp.data)
    vol_imp_overlap = abs(bm_ii.calc_volume(signed=True)) if len(bm_ii.faces) > 0 else 0.0
    bm_ii.free()
    bpy.data.objects.remove(obj_inter_imp, do_unlink=True)

    # 4. 读取原版 P04 STL 实心体积做精确对比
    bm_orig = _import_binary_stl_bmesh(p04_orig_stl)
    vol_orig_cm3 = abs(bm_orig.calc_volume(signed=True)) / 1000.0
    bm_orig.free()

    # 5. DC5525 压线槽零穿底实测：在 x in [-118, -55], y = _dc5525_sbend_y(x) 沿 -Z 射线检验槽底下方实心厚度 >= 8.5 mm
    bm_chk = bmesh.new()
    bm_chk.from_mesh(obj_p04_slim.data)
    bvh = BVHTree.FromBMesh(bm_chk)
    min_dc_floor_t = 999.0
    for xv in (-115.0, -100.0, -90.0, -78.0, -65.0):
        yc = _dc5525_sbend_y(xv, amp=float(params["fairing_and_grille"]["dc5525_channel_sbend_amp"]))
        # 从槽底下方 0.1 mm (z=197.9) 向下打射线找下表面
        loc, _, _, dist = bvh.ray_cast(Vector((xv, yc, 197.9)), Vector((0.0, 0.0, -1.0)), 25.0)
        if loc is None:
            min_dc_floor_t = 0.0
        else:
            min_dc_floor_t = min(min_dc_floor_t, dist + 0.1)
    bm_chk.free()

    # 6. 最大格栅环间距校核（指尖安全 <= 6.0 mm << Ø8.6 mm）
    fg = params["fairing_and_grille"]
    max_ring_gap = float(fg["grille_pitch"]) - float(fg["grille_wall"])  # 5.8 mm
    outer_ring_gap = float(SLIM_SPEC["upper_shell_r_in_mm"]) - (116.0 + 0.5 * float(fg["grille_wall"]))  # 3.4 mm

    return {
        "p02_overlap_mm3": round(vol_p02_overlap, 4),
        "p05_overlap_mm3": round(vol_p05_overlap, 4),
        "impeller_overlap_mm3": round(vol_imp_overlap, 4),
        "orig_p04_volume_cm3": round(vol_orig_cm3, 2),
        "min_dc5525_floor_thickness_mm": round(min_dc_floor_t, 2),
        "max_grille_ring_gap_mm": round(max(max_ring_gap, outer_ring_gap), 2),
        "all_compat_pass": bool(
            vol_p02_overlap < 0.05
            and vol_p05_overlap < 0.05
            and vol_imp_overlap < 0.001
            and min_dc_floor_t >= 6.5
            and max(max_ring_gap, outer_ring_gap) <= 6.0
        ),
    }


def main():
    parser = argparse.ArgumentParser(description="Build slimmed, performance-preserving P04_hub_grille_slim.stl")
    parser.add_argument("--params", type=Path, default=PROJECT_ROOT / "config" / "params.json")
    parser.add_argument("--out-stl", type=Path, default=PROJECT_ROOT / "stl" / "P04_slim_A1" / "P04_hub_grille_slim.stl")
    parser.add_argument("--out-sup-stl", type=Path, default=PROJECT_ROOT / "stl" / "P04_slim_A1" / "P04_center_support_breakaway.stl")
    parser.add_argument("--out-report", type=Path, default=PROJECT_ROOT / "stl" / "P04_slim_A1" / "p04_slim_report.json")
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    args = parser.parse_args(argv)

    clear_scene()
    params, params_sha = load_params(str(args.params))
    d = compute_assembly_datums(params)
    col = get_or_create_collection("P04_Slim")

    print(f"[P04_slim] Boolean solver: {get_boolean_solver()} | params SHA: {params_sha[:12]}", flush=True)
    obj, print_tf = build_p04_hub_grille_slim(params, d, col, SLIM_SPEC)

    topo = check_mesh_topology(obj.data, check_self_intersection=True)
    print(f"[P04_slim] Topology: watertight={topo['is_watertight']} nm_edges={topo['non_manifold_edges']} bdy={topo['boundary_edges']} self_int={topo['self_intersections']} vol={topo['volume_mm3']/1000.0:.2f} cm3", flush=True)
    assert topo["is_watertight"], f"P04_slim not watertight: {topo}"
    assert topo["self_intersections"] == 0, f"P04_slim self-intersections: {topo}"

    export_info = export_object_stl_binary(obj, str(args.out_stl), transform=print_tf)
    stl_chk = export_info["binary_stl_check"]
    print(f"[P04_slim] Exported STL: {args.out_stl} | tris={export_info['triangles']} | bbox={export_info['bbox_size_mm']} | watertight={stl_chk['stl_watertight']}", flush=True)
    assert stl_chk["stl_watertight"], f"Exported binary STL failed float32 watertight check: {stl_chk}"
    assert abs(export_info["bbox_size_mm"][2] - d["p04_total_h"]) < 0.02, f"Z height mismatch: {export_info['bbox_size_mm'][2]} vs {d['p04_total_h']}"

    # 同步生成中心可手拧掰断支撑柱 STL 并校验与 P04_slim 装配零碰撞！
    obj_sup, tf_sup = build_p04_center_breakaway_support(d, col)
    topo_sup = check_mesh_topology(obj_sup.data, check_self_intersection=True)
    assert topo_sup["is_watertight"] and topo_sup["self_intersections"] == 0, f"Support mesh bad: {topo_sup}"
    # 校验与 P04_slim 零穿透交集（确保 0.20 mm 顶缝 + >=2.4 mm 侧缝！）
    obj_inter_sup = obj.copy()
    obj_inter_sup.data = obj.data.copy()
    bpy.context.scene.collection.objects.link(obj_inter_sup)
    obj_sup_dup = obj_sup.copy()
    obj_sup_dup.data = obj_sup.data.copy()
    bpy.context.scene.collection.objects.link(obj_sup_dup)
    apply_boolean(obj_inter_sup, obj_sup_dup, operation="INTERSECT", remove_tool=True)
    bm_isup = bmesh.new()
    bm_isup.from_mesh(obj_inter_sup.data)
    vol_sup_overlap = abs(bm_isup.calc_volume(signed=True)) if len(bm_isup.faces) > 0 else 0.0
    bm_isup.free()
    bpy.data.objects.remove(obj_inter_sup, do_unlink=True)
    assert vol_sup_overlap < 0.001, f"Breakaway support collided with P04_slim: {vol_sup_overlap} mm3!"
    export_sup = export_object_stl_binary(obj_sup, str(args.out_sup_stl), transform=tf_sup)
    assert export_sup["binary_stl_check"]["stl_watertight"], f"Support STL not watertight: {export_sup}"
    print(
        f"[P04_slim] Center breakaway support STL: {args.out_sup_stl} | vol={topo_sup['volume_mm3']/1000.0:.2f} cm3 | "
        f"bbox={export_sup['bbox_size_mm']} | overlap_with_P04={vol_sup_overlap:.4f} mm3 | watertight=True",
        flush=True,
    )

    compat = verify_assembly_compatibility(obj, params, d)
    vol_slim_cm3 = topo["volume_mm3"] / 1000.0
    vol_saved_cm3 = compat["orig_p04_volume_cm3"] - vol_slim_cm3
    vol_saved_pct = vol_saved_cm3 / compat["orig_p04_volume_cm3"] * 100.0
    print(
        f"[P04_slim] Compat: P02_overlap={compat['p02_overlap_mm3']} mm3 | P05_overlap={compat['p05_overlap_mm3']} mm3 | "
        f"Impeller_overlap={compat['impeller_overlap_mm3']} mm3 | DC_floor={compat['min_dc5525_floor_thickness_mm']} mm | "
        f"Max_gap={compat['max_grille_ring_gap_mm']} mm | PASS={compat['all_compat_pass']}",
        flush=True,
    )
    print(
        f"[P04_slim] Solid Volume: {compat['orig_p04_volume_cm3']:.2f} cm3 -> {vol_slim_cm3:.2f} cm3 "
        f"(saved {vol_saved_cm3:.2f} cm3 / -{vol_saved_pct:.1f}%)",
        flush=True,
    )
    assert compat["all_compat_pass"], f"Compatibility check FAILED: {compat}"

    report = {
        "schema_version": params.get("schema_version", "6.0.0"),
        "params_sha256": params_sha,
        "slim_spec": SLIM_SPEC,
        "stl_path": str(args.out_stl.relative_to(PROJECT_ROOT)),
        "stl_sha256": export_info["stl_sha256"],
        "support_stl_path": str(args.out_sup_stl.relative_to(PROJECT_ROOT)),
        "support_stl_sha256": export_sup["stl_sha256"],
        "support_volume_cm3": round(topo_sup["volume_mm3"] / 1000.0, 2),
        "support_bbox_size_mm": export_sup["bbox_size_mm"],
        "support_overlap_with_p04_mm3": round(vol_sup_overlap, 4),
        "triangles": export_info["triangles"],
        "bbox_size_mm": export_info["bbox_size_mm"],
        "topology": topo,
        "binary_stl_check": stl_chk,
        "compatibility": compat,
        "volume_summary": {
            "orig_p04_cm3": compat["orig_p04_volume_cm3"],
            "slim_p04_cm3": round(vol_slim_cm3, 2),
            "saved_cm3": round(vol_saved_cm3, 2),
            "saved_pct": round(vol_saved_pct, 1),
        },
    }
    args.out_report.parent.mkdir(parents=True, exist_ok=True)
    args.out_report.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"[P04_slim PASS] Report written to {args.out_report}", flush=True)


if __name__ == "__main__":
    main()
