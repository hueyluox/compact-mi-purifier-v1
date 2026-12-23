"""
参数化紧凑型空气净化器全套 3D 机械建模脚本（v6.0.0 极简模块化分发版，Blender 5.x bpy / bmesh）。

核心架构（6 种 8 件全 PETG 免支撑 + 1 份 15 分钟公差小样 + 1 份两段插接备用柱套，全机 0 热熔铜螺母 / 0 焊锡 / 仅 1 种 M4×16 螺丝）：
  - P01_base                  : Ø246×65 (h293) / Ø246×82 (h310) 底座（50/67 mm 高凸台 + 底部防转 M6 六角深井 + 顶部 Ø16.6×2 柱套定位窝）
  - P02_body_guard_vanes      : 250×250×160.5 合并主体（密封面贴床 + 一体 11 辐条 9 环 0.4×45° 迎风倒角护栅 + 45° 集流口 + R26 转弯
                                + 全程 r=119.0 直壁无内法兰掐喉 + 15 片掠形扭转导叶 + 3 个 44° 顶侧窗 + 8 个外置 M4 尼龙螺母槽外耳 + 舌榫）
  - P04_hub_grille            : 250×250×128.5 倒放三合一吊座出风栅（r=119.3 顺流后退台阶 + 8 外耳 + 直筒 OD86/r_in=36 吊管 + 10.4 mm 电机板
                                + 6 内肋 + 6 下加强筋 + 6 流线扩压支板 + 12 辐条含 180° 朝上 S 弯 DC5525 压线槽 + 4.5 mm 厚 Ø97 旋扣仓口）
  - P05_pod_lid               : Ø110×55 顶面贴床旋扣顶盖（0/110/235° 不等分 20° 旋扣 + 55° 按压防松锁舌 + Ø44 凹盘可掰断 85% 机械限位柱）
  - P06_rod_sleeve (×3)       : Ø16/Ø6.8×243.42 mm 硬限位柱套（一拧到底精确压缩 1.58 mm 并遮盖丝牙，h293/h310 通用）
  - P06_rod_sleeve_split_pair : 两段 44° 阶梯插接柱套备用件（防止 A1 龙门在 243 mm 高度晃动）
  - P07_limit_knob            : Ø36×18 机械限位旋钮（带限位凸耳 + 0 螺丝开槽弹力压配 Ø6 轴孔，兼容滚花/D 轴）
  - P00_fit_test_coupons      : 4 合 1 15 分钟公差试块（外耳 DIN985 螺母槽 / P05 旋扣 / 侧窗 Ø24 手拧螺母 / DC5525 S 弯压线槽）

同步构造 6 个非打印装配参考体（REF_filter, REF_fan_FLH175P, REF_rods_M6, REF_fasteners_M4x16, REF_cny_fa5_pro, REF_dc5525_cable）
用于 0 穿透碰撞检查、工具扫掠验证与 Cycles 渲染。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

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
# 共用几何构造辅助
# =============================================================================

def _make_rounded_ear_polygon_xy(r_inner_embed: float, r_bolt: float, ear_r: float, n_arc: int = 16) -> List[Tuple[float, float]]:
    """构造沿 +X 伸出的半圆头外耳 2D 轮廓（嵌入壳壁 r_inner_embed 至 r_bolt + ear_r）。"""
    pts: List[Tuple[float, float]] = [(r_inner_embed, -ear_r)]
    for i in range(n_arc + 1):
        a = -0.5 * math.pi + math.pi * (i / n_arc)
        pts.append((r_bolt + ear_r * math.cos(a), ear_r * math.sin(a)))
    pts.append((r_inner_embed, ear_r))
    return pts


def _make_star_prism_from_center(pts_xy: Sequence[Tuple[float, float]], z0: float, z1: float) -> bmesh.types.BMesh:
    """以 (0,0) 为星心构造严格无自相交的星形闭合棱柱（适用于 T18 花键孔，彻底避免凹多边形耳切翻面）。"""
    bm = bmesh.new()
    n = len(pts_xy)
    vb_c = bm.verts.new((0.0, 0.0, z0))
    vt_c = bm.verts.new((0.0, 0.0, z1))
    vb = [bm.verts.new((x, y, z0)) for x, y in pts_xy]
    vt = [bm.verts.new((x, y, z1)) for x, y in pts_xy]
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([vb[i], vb[j], vt[j], vt[i]])
        bm.faces.new([vb_c, vb[j], vb[i]])
        bm.faces.new([vt_c, vt[i], vt[j]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def _make_streamlined_trapezoid_blade(
    r_in_at_zle: float,
    r_in_at_zte: float,
    r_out: float,
    z_le: float,
    z_te: float,
    max_w: float = 4.0,
    te_w: float = 2.0,
    nose_segs: int = 8,
) -> bmesh.types.BMesh:
    """流线型消啸叫径向叶片（单段严格平面端盖放样体，0 非平面三角化自相交）。"""
    r_nose = 0.5 * max_w
    z_nose_c = z_le + r_nose
    assert z_te > z_nose_c + 1.0
    half_te = 0.5 * te_w

    prof_yz: List[Tuple[float, float]] = []
    for i in range(nose_segs + 1):
        ang = -math.pi * (i / nose_segs)
        y = r_nose * math.cos(ang)
        z = z_nose_c + r_nose * math.sin(ang)
        prof_yz.append((y, z))
    prof_yz.append((-half_te, z_te))
    prof_yz.append((half_te, z_te))

    def r_in_of_z(z_val: float) -> float:
        t = (z_val - z_le) / (z_te - z_le)
        return r_in_at_zle + (r_in_at_zte - r_in_at_zle) * t

    ring_in = [(r_in_of_z(z), y, z) for (y, z) in prof_yz]
    ring_out = [(r_out, y, z) for (y, z) in prof_yz]
    return make_loft_closed([ring_in, ring_out], cap_start=True, cap_end=True)


def _sweep_circular_tube(pts_xyz: Sequence[Tuple[float, float, float]], radius: float, segs: int = 12) -> bmesh.types.BMesh:
    """沿折线路径构造封闭圆管参考体（用于电机 4 线与 DC5525 电源线参考体）。"""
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


def _dc5525_sbend_y(x: float, amp: float = 3.0) -> float:
    """P04 180° 辐条顶面朝上 S 弯 DC5525 压线槽中心线 y(x)，在 [-115, -65] 形成完整双 3 mm S 弯。"""
    if x <= -115.0 or x >= -65.0:
        return 0.0
    u = (x - (-115.0)) / 50.0
    # C1 平滑窗：两端斜率与偏移均平滑归零
    return amp * math.sin(2.0 * math.pi * u) * (0.5 * (1.0 - math.cos(2.0 * math.pi * u)))


# =============================================================================
# P01 底座（底面贴床打印；h=293 总高 65 mm，h=310 仅凸台 +17 mm 至总高 82 mm，丝杆与 P06 通用！）
# =============================================================================

def build_p01_base(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    flt = params["filter"]
    hs = params["housing"]
    pc = params["posts_and_clamping"]
    hw = params["hardware"]

    z0 = d["z_p01_bot"]
    seat_h = float(pc["base_seat_z"])        # 15.0
    z_seat = d["z_filter_bot"]               # z0 + 15.0
    z_boss_top = d["z_p01_boss_top"]         # z_seat + 50 (h293) / z_seat + 67 (h310)
    r_outer = hs["od"] * 0.5                 # 123.0
    r_loc_in = flt["od"] * 0.5 + 1.5         # 101.5 (ID=203)
    r_loc_out = r_loc_in + 4.0               # 105.5
    loc_top = z_seat + flt["cap_bottom_h"]   # z_seat + 8.0

    # 1. 主底盘 + 滤芯定位环（单次解析旋转体）
    profile = [
        (0.0, z0),
        (r_outer - 1.0, z0),
        (r_outer, z0 + 1.0),
        (r_outer, z_seat),
        (r_loc_out, z_seat),
        (r_loc_out, loc_top),
        (r_loc_in + 1.0, loc_top),
        (r_loc_in, loc_top - 1.0),
        (r_loc_in, z_seat),
        (0.0, z_seat),
    ]
    obj = bm_to_object(make_revolve(profile, segments=96), "P01_base", col)

    # 2. 轻量防翘边三叶蛛形减重：
    #    - 中心 6 扇形全通孔（r=18..79 mm，留 6 道 15 mm 高 × 5.4 mm 宽放射加强筋直连 3 丝杆墩与 3 脚垫，打破 Ø245 整圆收缩翘边！）
    #    - 外沿 3 段 76° 非承力边（r=105.5..124.0 mm，避开 3 丝杆墩 ±22°）通切收口至滤芯定位环外缘，保留完整 r=80.5..105.5 脚垫与滤芯环台！
    rib_pockets = []
    n_ribs = 6
    rib_half_w = 2.7
    r_hub = 18.0
    r_rim = 79.0
    for k in range(n_ribs):
        a0 = math.radians(k * 60.0) + rib_half_w / r_rim
        a1 = math.radians((k + 1) * 60.0) - rib_half_w / r_rim
        pts = []
        n_arc = 10
        for i in range(n_arc + 1):
            ang = a0 + (a1 - a0) * (i / n_arc)
            pts.append((r_rim * math.cos(ang), r_rim * math.sin(ang)))
        ang_in_0 = math.radians(k * 60.0) + rib_half_w / r_hub
        ang_in_1 = math.radians((k + 1) * 60.0) - rib_half_w / r_hub
        for i in range(n_arc, -1, -1):
            ang_in = ang_in_0 + (ang_in_1 - ang_in_0) * (i / n_arc)
            pts.append((r_hub * math.cos(ang_in), r_hub * math.sin(ang_in)))
        rib_pockets.append(make_prism_from_polygon_xy(pts, z0 - 1.0, z_seat + 2.0))

    # 外沿 3 段非承力扇区通切（r=r_loc_out+0.5..125.0 避开共面，[22°,98°] / [142°,218°] / [262°,338°]，0° 悬垂！）
    r_outer_cut_in = r_loc_out + 0.5
    for base_ang in d["post_angles_deg"]:
        sa0 = math.radians(base_ang + 22.0)
        sa1 = math.radians(base_ang + 98.0)
        n_s = 16
        pts_o = []
        for i in range(n_s + 1):
            ang = sa0 + (sa1 - sa0) * (i / n_s)
            pts_o.append((125.0 * math.cos(ang), 125.0 * math.sin(ang)))
        for i in range(n_s, -1, -1):
            ang = sa0 + (sa1 - sa0) * (i / n_s)
            pts_o.append((r_outer_cut_in * math.cos(ang), r_outer_cut_in * math.sin(ang)))
        rib_pockets.append(make_prism_from_polygon_xy(pts_o, z0 - 1.0, z_seat + 2.0))

    boolean_batch(obj, rib_pockets, operation="DIFFERENCE")

    # 3. 3 个加高立柱凸台（OD 20 mm + 外侧平口防悬空护墙，r=113, 0/120/240°, 底面贴床 1×45° 倒角消除悬唇！）+ 径向加强腹板
    post_r = float(pc["r"])                  # 113.0
    boss_r = float(pc["base_boss_od"]) * 0.5 # 10.0 (r=103..123 平齐底座)
    boss_cyls = []
    boss_webs = []
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        # 贴床 1×45° 倒角圆柱（消除 r=122.5..123.0 悬空 0.5 mm 底唇！）
        bm_bc = make_revolve([
            (0.0, z0),
            (boss_r - 1.0, z0),
            (boss_r, z0 + 1.0),
            (boss_r, z_boss_top),
            (0.0, z_boss_top),
        ], segments=40)
        bmesh.ops.translate(bm_bc, verts=bm_bc.verts[:], vec=(cx, cy, 0.0))
        boss_cyls.append(bm_bc)
        # 外侧平口桥接支承护块（r=113..122.5, 宽 16.0 mm, 底面 1×45° 倒角，使 10.35 mm 侧槽顶全幅直桥零悬弧！）
        bm_flat = make_loft_closed([
            [(post_r, -7.0, z0), (121.5, -7.0, z0), (121.5, 7.0, z0), (post_r, 7.0, z0)],
            [(post_r, -8.0, z0 + 1.0), (122.5, -8.0, z0 + 1.0), (122.5, 8.0, z0 + 1.0), (post_r, 8.0, z0 + 1.0)],
            [(post_r, -8.0, z_boss_top), (122.5, -8.0, z_boss_top), (122.5, 8.0, z_boss_top), (post_r, 8.0, z_boss_top)],
        ], cap_start=True, cap_end=True)
        bmesh.ops.rotate(bm_flat, verts=bm_flat.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        boss_webs.append(bm_flat)
        # 径向加强肋连接立柱凸台与定位环（r=102.5..113.0, 宽 6.0 mm, 顶部 44° 斜收至 z_boss_top - 6.0）
        web_xz = [
            (102.5, z0 + 8.0),
            (post_r, z0 + 8.0),
            (post_r, z_boss_top - 6.0),
            (102.5, max(loc_top - 0.5, z_boss_top - 16.5)),
        ]
        bm_w = bmesh.new()
        r0 = [bm_w.verts.new((x, -3.0, z)) for x, z in web_xz]
        r1 = [bm_w.verts.new((x, 3.0, z)) for x, z in web_xz]
        for i in range(4):
            j = (i + 1) % 4
            bm_w.faces.new([r0[i], r0[j], r1[j], r1[i]])
        fw0 = bm_w.faces.new(list(reversed(r0)))
        fw1 = bm_w.faces.new(r1)
        bmesh.ops.triangulate(bm_w, faces=[fw0, fw1])
        bmesh.ops.rotate(bm_w, verts=bm_w.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_w, faces=bm_w.faces[:])
        boss_webs.append(bm_w)
    boolean_batch(obj, boss_cyls, operation="UNION")
    boolean_batch(obj, boss_webs, operation="UNION")

    # 4. 减材：
    #    - 顶部 Ø16.6 × 2.0 mm 柱套定位浅窝（朝上打印 0° 悬垂！）
    #    - 实心底台径向插入式 DIN 985 M6 尼龙防松螺母侧槽（宽 10.35 mm × 高 6.4 mm，100% 承托 10.0 AF 六角面 = 51.34 mm²，
    #      槽底 z_rod_bot 下方为 20.5 mm (h293) / 37.5 mm (h310) 实心底台防掉杆并自动定高；槽顶直桥 10.35 mm <= 10.5 mm！）
    #    - M6 丝杆通孔（起于槽顶 + 0.20 mm 单层牺牲桥接膜，装机用丝杆顶破后直拧至实心底台！）
    #    - 底面 3 处 Ø20.6 × 1.0 mm 自粘硅胶脚垫定位浅槽（中心岛 Ø11 + 环宽 4.8 mm << 10.5 mm 零支撑）
    socket_r = float(pc["sleeve_od"]) * 0.5 + float(pc["sleeve_socket_clear"])  # 8.3 (Ø16.6)
    socket_d = float(pc["sleeve_socket_depth"])                                 # 2.0
    z_slot_bot = d["z_rod_bot"]                                                 # -314.42 (实心底台顶面！)
    z_slot_top = z_slot_bot + 6.4                                               # -308.02 (容纳 6.0 mm 高 DIN 985 M6)
    slot_hw = 10.35 * 0.5                                                       # 5.175 (10.35 mm 宽 <= 10.5 mm 桥接限值!)
    nib_m6 = 0.15                                                               # 口部微凸防掉（喉宽 10.05 > 10.0 AF）

    cuts_g1 = []
    cuts_g2 = []
    cuts_g4 = []
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        # 4a. 顶部 Ø16.6×2.0 mm 柱套定位窝
        cuts_g4.append(make_cylinder(socket_r, z_boss_top - socket_d, z_boss_top + 1.5, segments=40, center_xy=(cx, cy)))
        # 4b. M6 通孔（起于 z_slot_top + 0.20 mm 单层牺牲桥接膜，消除槽顶悬空圆圈！）
        cuts_g2.append(make_cylinder(3.35, z_slot_top + 0.20, z_boss_top - socket_d + 0.3, segments=32, center_xy=(cx, cy)))
        # 4c. 径向插入式 DIN 985 M6 尼龙防松螺母侧槽（带 0.15 mm 防掉微凸，后背留 6.0 mm 容纳 5.77 mm 六角尖端！）
        m6_slot_poly = [
            (post_r - 6.0, -slot_hw),
            (post_r + 6.2, -slot_hw),
            (post_r + 7.2, -(slot_hw - nib_m6)),
            (post_r + 8.2, -(slot_hw - nib_m6)),
            (post_r + 8.8, -slot_hw),
            (post_r + 13.0, -slot_hw),
            (post_r + 13.0, slot_hw),
            (post_r + 8.8, slot_hw),
            (post_r + 8.2, (slot_hw - nib_m6)),
            (post_r + 7.2, (slot_hw - nib_m6)),
            (post_r + 6.2, slot_hw),
            (post_r - 6.0, slot_hw),
        ]
        bm_ms = make_prism_from_polygon_xy(m6_slot_poly, z_slot_bot, z_slot_top)
        bmesh.ops.rotate(bm_ms, verts=bm_ms.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        cuts_g1.append(bm_ms)

    # 3×Ø20.6×1.0 mm 自粘硅胶脚垫浅定位槽（中心岛 Ø11.0 贴床，环宽 4.8 mm << 10.5 mm 零支撑）
    foot_r_pos = 92.0
    foot_r_out = float(hw.get("silicone_foot_d", 20.0)) * 0.5 + 0.3  # 10.3
    foot_r_in = 5.5
    recess_d = d["foot_recess_depth"]  # 1.0
    for ang_deg in d["foot_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = foot_r_pos * math.cos(ang), foot_r_pos * math.sin(ang)
        f_bm = make_revolve([
            (foot_r_in, z0 - 0.5),
            (foot_r_out, z0 - 0.5),
            (foot_r_out, z0 + recess_d),
            (foot_r_in, z0 + recess_d),
        ], segments=48)
        bmesh.ops.translate(f_bm, verts=f_bm.verts[:], vec=(cx, cy, 0.0))
        cuts_g1.append(f_bm)

    boolean_batch(obj, cuts_g1, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g2, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g4, operation="DIFFERENCE")

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# P02 合并主体：密封盘 + 一体 11 辐条 9 环倒角护栅 + 45° 集流口 + R26 转弯 + r=119 直壁 + 15 导叶 + 3 侧窗 + 8 外耳
# =============================================================================

def _compute_bellmouth_inner_curve(params: dict, d: dict) -> List[Tuple[float, float]]:
    """
    计算 v6.0 集流器内壁型线 (r, z)：
    - z_seal (-24.5) .. z_seal + 6.0 (-18.5)：直壁 r = 65.5 mm（与一体 6 mm 高 PETG 护栅无缝融为一体，不碰 r=66..92 密封面）；
    - z = -18.5 .. z_lip (8.0)：光滑单调余弦收缩至 r_exit_id (61.95 mm)，全段斜率 ≤ 44°（实际约 8–16°，极顺滑）；
    - z = 8.0 .. z_nozzle_top (10.5)：直段插入叶轮唇 2.5 mm。
    """
    noz = params["nozzle"]
    ch = params["chamber"]
    z_seal = d["z_seal"]                                    # -24.5
    z_guard_top = z_seal + float(noz["intake_guard_h"])     # -18.5
    z_lip = ch["impeller_lip_z"]                            # 8.0
    z_top = d["z_nozzle_top"]                               # 10.5
    r_in = float(noz["d_in"]) * 0.5                         # 65.5
    r_exit_id = d["nozzle_d_exit_id"] * 0.5                 # 61.95
    max_slope = math.tan(math.radians(min(noz["max_slope_deg"] - 0.5, 43.5)))

    pts: List[Tuple[float, float]] = [
        (r_in, z_seal),
        (r_in, z_guard_top),
    ]
    n_bell = 24
    dz_bell = z_lip - z_guard_top
    raw_pts = []
    for i in range(1, n_bell + 1):
        t = i / n_bell
        s = 0.5 * (1.0 + math.cos(math.pi * t))
        r_val = r_exit_id + (r_in - r_exit_id) * s
        z_val = z_guard_top + dz_bell * t
        raw_pts.append([r_val, z_val])

    prev_r, prev_z = r_in, z_guard_top
    for i in range(len(raw_pts)):
        r_val, z_val = raw_pts[i]
        dz = z_val - prev_z
        max_dr = max_slope * dz
        if prev_r - r_val > max_dr:
            r_val = prev_r - max_dr
        r_val = max(r_exit_id, r_val)
        raw_pts[i][0] = r_val
        prev_r, prev_z = r_val, z_val
    raw_pts[-1][0] = r_exit_id

    for r_val, z_val in raw_pts:
        pts.append((r_val, z_val))
    pts.append((r_exit_id, z_top))
    return pts


def _build_single_vane_bm(params: dict, theta0_rad: float) -> bmesh.types.BMesh:
    """构造单片 3D 掠形扭转翼型导叶（与 v5.2 经 CFD 标定同源，严格 2-流形封闭放样体，前缘 44° 自支撑掠角）。"""
    vn = params["vane"]
    r_in_nom = vn["r_in"]
    r_out_nom = vn["r_out"]
    r_mid = 0.5 * (r_in_nom + r_out_nom)
    r_start = r_in_nom - 1.2
    r_end = r_out_nom + 1.2

    z_te = vn["z_end"]
    z_mid_le = vn["z_start"]
    k_sweep = 1.035

    alpha_le = math.radians(vn["le_angle_deg"])
    alpha_te = math.radians(vn["te_angle_deg"])
    tan_le = math.tan(alpha_le)
    tan_te = math.tan(alpha_te)
    t_max = max(2.4, float(vn["t_max"]))

    n_u = 16
    n_r = 12

    def camber_s(u: float, chord_z: float) -> float:
        iu = (1.0 - (1.0 - u) ** 2.4) / 2.4
        return chord_z * (tan_le * iu + tan_te * (u - iu))

    def camber_tan_alpha(u: float) -> float:
        w = (1.0 - u) ** 1.4
        return tan_le * w + tan_te * (1.0 - w)

    def half_thickness(u: float) -> float:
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

        prof_sz = list(suction_pts) + list(reversed(pressure_pts))
        ring_xyz = []
        for s_val, z_val in prof_sz:
            th = theta0_rad + s_val / r
            ring_xyz.append((r * math.cos(th), r * math.sin(th), z_val))
        rings.append(ring_xyz)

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
    """构造 15 拱形自支撑导叶内护环（r = 93..95, 44.2° 尖顶哥特拱零悬空）。"""
    vn = params["vane"]
    n_vanes = int(vn["n"])
    r_out = vn["r_in"]
    r_in = r_out - vn["inner_ring_wall"]
    r_mid_vane = 0.5 * (vn["r_in"] + vn["r_out"])
    k_sweep = 1.035
    z_le_inner = vn["z_start"] + k_sweep * (r_mid_vane - r_out)
    z_top = vn["z_end"]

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


def _build_p02_outer_ear_solid(r_embed: float, r_bolt: float, ear_r: float, z_bot_bracket: float, z_ear_bot: float, z_top: float) -> bmesh.types.BMesh:
    """构造 P02 单个外耳实体（上部直段 z_ear_bot..z_top + 下方 44° 自支撑三角托座 z_bot_bracket..z_ear_bot）。"""
    poly_top = _make_rounded_ear_polygon_xy(r_embed, r_bolt, ear_r, n_arc=14)
    # 底部在 z_bot_bracket 收缩到壳壁 r_embed + 0.5（44° 自支撑）
    n_pts = len(poly_top)
    ring_bot = []
    for x, y in poly_top:
        # 将外沿线性压回 r_embed + 1.2，保持对应点数一一映射防扭曲
        frac = max(0.0, (x - r_embed) / max(1e-6, (r_bolt + ear_r - r_embed)))
        x_b = r_embed + 1.2 * frac
        y_b = y * 0.82
        ring_bot.append((x_b, y_b, z_bot_bracket))
    ring_mid = [(x, y, z_ear_bot) for x, y in poly_top]
    ring_top = [(x, y, z_top) for x, y in poly_top]
    return make_loft_closed([ring_bot, ring_mid, ring_top], cap_start=True, cap_end=True)


def build_p02_body_guard_vanes(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    noz = params["nozzle"]
    ch = params["chamber"]
    vn = params["vane"]
    pc = params["posts_and_clamping"]

    z_seal = d["z_seal"]                          # -24.5
    z_top = d["z_p02_joint"]                      # 133.0
    z_lip = ch["impeller_lip_z"]                  # 8.0
    z_noz_top = d["z_nozzle_top"]                 # 10.5
    r_in = float(hs["inner_r"])                   # 119.0（全程直壁，彻底消灭 P0-1 法兰掐喉！）
    r_out = float(hs["od"]) * 0.5                 # 123.0
    r_belt = float(hs["joint_belt_od"]) * 0.5     # 125.0 (OD 250)
    belt_h = float(hs["joint_belt_half_h"])       # 10.0
    tan44 = math.tan(math.radians(44.0))
    z_belt_bot = z_top - belt_h                   # 123.0
    z_belt_taper_bot = z_belt_bot - (r_belt - r_out) / tan44  # 120.93

    r_exit_od = d["nozzle_d_exit_od"] * 0.5       # 63.75
    r_exit_id = d["nozzle_d_exit_id"] * 0.5       # 61.95
    fillet_r = float(ch["floor_fillet_r"])        # 26.0 (保证 44° 侧窗顶距风道实壁 >= 2.74 mm >= 2.4 mm!)
    r_arc_c = r_in - fillet_r                     # 93.0

    # 1. 主体旋转轮廓：集流口 + R26 转弯 + 全程 r=119.0 直壁 + 舌榫 + OD250 10mm 腰带 + 44° 收口
    inner_pts = _compute_bellmouth_inner_curve(params, d)
    r_out_noz_base = r_exit_od + 6.0              # 69.75

    outer_noz_pts: List[Tuple[float, float]] = [
        (r_exit_od, z_noz_top),
        (r_exit_od, z_lip),
    ]
    n_out = 10
    for i in range(1, n_out + 1):
        t = i / n_out
        z_v = z_lip * (1.0 - t)
        r_v = r_exit_od + (r_out_noz_base - r_exit_od) * 0.5 * (1.0 - math.cos(math.pi * t))
        outer_noz_pts.append((r_v, z_v))

    # R26 圆弧（圆心 (93, 26)，从 (93, 0) 转至 (119, 26)）
    turn_pts: List[Tuple[float, float]] = [(r_arc_c, 0.0)]
    n_arc = 22
    for i in range(1, n_arc + 1):
        ang = 0.5 * math.pi * (i / n_arc)  # 0 -> pi/2
        rr = r_arc_c + fillet_r * math.sin(ang)
        zz = fillet_r - fillet_r * math.cos(ang)
        turn_pts.append((rr, zz))

    tg_ri = d["tongue_r_in"]    # 121.4
    tg_ro = d["tongue_r_out"]   # 123.0
    tg_h = d["tongue_h"]        # 3.0

    profile: List[Tuple[float, float]] = [
        (inner_pts[0][0], z_seal),
        (params["seal"]["p02_seal_ri"], z_seal),
        (params["seal"]["p02_seal_ro"], z_seal),
        (r_out, z_seal),
        (r_out, z_belt_taper_bot),
        (r_belt, z_belt_bot),
        (r_belt, z_top),
        # 舌榫干配凸环（洁净正压侧无硅胶条）
        (tg_ro, z_top),
        (tg_ro, z_top + tg_h - 0.3),
        (tg_ro - 0.3, z_top + tg_h),
        (tg_ri + 0.3, z_top + tg_h),
        (tg_ri, z_top + tg_h - 0.3),
        (tg_ri, z_top),
        # 全程直壁 r=119.0（ZERO inner flange!）
        (r_in, z_top),
    ]
    for pt in reversed(turn_pts):
        profile.append(pt)
    for pt in reversed(outer_noz_pts):
        profile.append(pt)
    for pt in reversed(inner_pts[1:]):
        profile.append(pt)

    obj = bm_to_object(make_revolve(profile, segments=144), "P02_body_guard_vanes", col)

    # 2. 一体化 11 辐条 9 环 PETG 防手指进风护栅（贴热床 z_seal=-24.5 打印 = 0° 悬垂！
    #    高 6.0 mm，最大净缝 4.65 mm <= 4.80 mm，贴床迎风边全部 0.4×45° 倒角降风阻！）
    z_g0 = z_seal
    z_g1 = z_seal + float(noz["intake_guard_h"])           # -18.5
    chamf = float(noz["intake_guard_windward_chamfer_mm"]) # 0.4
    r_hub = float(noz["intake_guard_hub_r"])               # 4.6
    r_wall_g = float(noz["d_in"]) * 0.5                    # 65.5
    n_rings = int(noz["intake_guard_rings_n"])             # 9
    ring_w = float(noz["intake_guard_ring_w"])             # 1.6
    n_spokes = int(noz["intake_guard_spokes_n"])           # 11
    spoke_w = float(noz["intake_guard_spoke_w"])           # 2.0

    # 等距 10 道净缝 = (65.5 - 4.6 - 9*1.6) / 10 = 4.65 mm <= 4.80 mm!
    gap_g = (r_wall_g - r_hub - n_rings * ring_w) / (n_rings + 1)
    pitch_g = gap_g + ring_w

    # 中心圆毂（底边 0.4×45° 迎风倒角）+ 9 道同心环（内外底边均做 0.4×45° 倒角，贴床宽 0.80 mm = 2 圈完整外壁）
    guard_ring_bms = [
        make_revolve([
            (0.0, z_g0),
            (r_hub - chamf, z_g0),
            (r_hub, z_g0 + chamf),
            (r_hub, z_g1),
            (0.0, z_g1),
        ], segments=36)
    ]
    for k in range(n_rings):
        ri = r_hub + gap_g + k * pitch_g
        ro = ri + ring_w
        r_prof = [
            (ri + chamf, z_g0),
            (ro - chamf, z_g0),
            (ro, z_g0 + chamf),
            (ro, z_g1),
            (ri, z_g1),
            (ri, z_g0 + chamf),
        ]
        guard_ring_bms.append(make_revolve(r_prof, segments=108))
    boolean_batch(obj, guard_ring_bms, operation="UNION")

    # 11 根全高 6.0 mm 径向辐条（含底边 0.4×45° 迎风倒角，r=3.2..67.2 牢牢扎入集流口实壁！）
    hw_s = 0.5 * spoke_w
    spoke_yz = [
        (-(hw_s - chamf), z_g0),
        (hw_s - chamf, z_g0),
        (hw_s, z_g0 + chamf),
        (hw_s, z_g1),
        (-hw_s, z_g1),
        (-hw_s, z_g0 + chamf),
    ]
    guard_spoke_bms = []
    for k in range(n_spokes):
        ang = math.radians(5.0 + k * (360.0 / n_spokes))
        bm_sp = bmesh.new()
        sr0 = [bm_sp.verts.new((3.2, y, z)) for y, z in spoke_yz]
        sr1 = [bm_sp.verts.new((r_wall_g + 1.8, y, z)) for y, z in spoke_yz]
        for i in range(len(spoke_yz)):
            j = (i + 1) % len(spoke_yz)
            bm_sp.faces.new([sr0[i], sr0[j], sr1[j], sr1[i]])
        fs0 = bm_sp.faces.new(list(reversed(sr0)))
        fs1 = bm_sp.faces.new(sr1)
        bmesh.ops.triangulate(bm_sp, faces=[fs0, fs1])
        bmesh.ops.rotate(bm_sp, verts=bm_sp.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_sp, faces=bm_sp.faces[:])
        guard_spoke_bms.append(bm_sp)
    boolean_batch(obj, guard_spoke_bms, operation="UNION")

    # 3. 15 片三维掠形扭转导叶 + 拱形自支撑内护环
    n_vanes = int(vn["n"])
    vane_bms = [_build_single_vane_bm(params, 2.0 * math.pi * k / n_vanes) for k in range(n_vanes)]
    boolean_batch(obj, vane_bms, operation="UNION")
    apply_boolean(obj, bm_to_object(_build_arched_inner_shroud_bm(params), "_tmp_shroud"), operation="UNION", remove_tool=True)

    # 4. 8 个壳外 M4 螺栓耳（r_bolt=129.0, ear_r=7.0, 30/60/120/150/210/240/300/330°；包络 ≤ 250×250 mm！）
    r_bolt = float(hs["outer_ear_bolt_r"])       # 129.0
    ear_r = float(hs["outer_ear_r"])             # 7.0
    roof_t = float(hs["outer_ear_p02_roof_t"])   # 3.6
    slot_w = float(hs["outer_ear_nut_slot_w"])   # 7.3
    slot_h = float(hs["outer_ear_nut_slot_h"])   # 5.4
    nib_mm = float(hs["outer_ear_nut_nib_mm"])   # 0.3

    z_slot_top = z_top - roof_t                  # 129.4
    z_slot_bot = z_slot_top - slot_h             # 124.0
    z_ear_bot = z_slot_bot - 2.6                 # 121.4 (2.6 mm 底托厚)
    dz_ear_br = (r_bolt + ear_r - (r_in + 1.5)) / math.tan(math.radians(42.0))  # 严格 <= 42.0° 自支撑，0 悬垂违规！
    z_br_bot = z_ear_bot - dz_ear_br

    ear_bms = []
    for ang_deg in d["outer_ear_angles_deg"]:
        bm_e = _build_p02_outer_ear_solid(r_in + 2.0, r_bolt, ear_r, z_br_bot, z_ear_bot, z_top)
        bmesh.ops.rotate(bm_e, verts=bm_e.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        ear_bms.append(bm_e)
    boolean_batch(obj, ear_bms, operation="UNION")

    # 5. 减材：
    #    5a. 8 个外耳径向插入式 DIN985 M4 螺母槽（宽 7.3 × 高 5.4 mm，口部 0.3 mm 防掉凸点）
    #        + 竖向 M4 通孔（顶部留 0.20 mm 单层牺牲桥接膜消灭悬空圆圈，底托留 Ø5.0 mm 露头余量孔）
    #    5b. 3 个侧开窗（0/120/240°, 宽 32 mm, 承力板厚 6.0 mm, 44° 自支撑窗顶距 R26 风道 ≥ 2.74 mm！）
    #        + 闭合 Ø6.7 mm M6 通孔（底面配 2.0 mm 44° 引导倒角，零水平桥接，P06 柱套平顶贴床硬限位！）
    cuts_a = []
    cuts_b = []

    hw_slot = 0.5 * slot_w
    for ang_deg in d["outer_ear_angles_deg"]:
        ang = math.radians(ang_deg)
        # 径向螺母槽（带口部两侧 0.3 mm 防掉收缩凸点！内深留 4.3 mm 彻底容纳 DIN985 M4 4.04 mm 六角尖端！）
        nut_poly = [
            (r_bolt - 4.3, -hw_slot),
            (r_bolt + 4.3, -hw_slot),
            (r_bolt + 5.1, -(hw_slot - nib_mm)),
            (r_bolt + 5.9, -(hw_slot - nib_mm)),
            (r_bolt + 6.5, -hw_slot),
            (r_bolt + 9.0, -hw_slot),
            (r_bolt + 9.0, hw_slot),
            (r_bolt + 6.5, hw_slot),
            (r_bolt + 5.9, (hw_slot - nib_mm)),
            (r_bolt + 5.1, (hw_slot - nib_mm)),
            (r_bolt + 4.3, hw_slot),
            (r_bolt - 4.3, hw_slot),
        ]
        bm_ns = make_prism_from_polygon_xy(nut_poly, z_slot_bot, z_slot_top)
        bmesh.ops.rotate(bm_ns, verts=bm_ns.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        cuts_a.append(bm_ns)

        cx, cy = r_bolt * math.cos(ang), r_bolt * math.sin(ang)
        # 上部 M4 通孔起于 z_slot_top + 0.20（保留精确 0.20 mm 单层牺牲桥接膜，7.3 mm 槽顶直桥 0 悬空圆！）
        cuts_b.append(make_cylinder(2.2, z_slot_top + 0.20, z_top + 1.5, segments=28, center_xy=(cx, cy)))
        # 下部露头余量孔（Ø5.0 mm，让 ~1.0 mm 螺丝露头彻底无顶死）
        cuts_b.append(make_cylinder(2.5, z_ear_bot - 1.5, z_slot_bot + 0.5, segments=28, center_xy=(cx, cy)))

    # 3 个侧开窗（0/120/240°）+ 闭合 M6 孔（底面 44° 引导锥）
    win_hw = float(pc["side_window_w"]) * 0.5          # 16.0 (宽 32.0 mm)
    z_win_floor = d["z_load_plate_top"]                # -18.5 (6.0 mm 承力底板)
    r_win_in = float(pc["side_window_r_in"])           # 100.5
    z_roof_in = float(pc["side_window_z_roof_at_r_in"])# -7.6 (距 Ø24×10 滚花螺母最内角 -8.5 留 0.9 mm 间隙)
    r_win_out = r_out + 4.0                            # 127.0 (彻底切透外壁)
    z_roof_out = z_roof_in + (r_win_out - r_win_in) / tan44  # +19.84 mm (严格 44.0° 自支撑窗顶！)

    post_r = float(pc["r"])                            # 113.0
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        # 侧窗切体（在局部 X-Z 平面梯形，沿 Y 拉伸 [-16, +16]）
        win_xz = [
            (r_win_in, z_win_floor),
            (r_win_out, z_win_floor),
            (r_win_out, z_roof_out),
            (r_win_in, z_roof_in),
        ]
        bm_win = bmesh.new()
        w0 = [bm_win.verts.new((x, -win_hw, z)) for x, z in win_xz]
        w1 = [bm_win.verts.new((x, win_hw, z)) for x, z in win_xz]
        for i in range(4):
            j = (i + 1) % 4
            bm_win.faces.new([w0[i], w0[j], w1[j], w1[i]])
        fw0 = bm_win.faces.new(list(reversed(w0)))
        fw1 = bm_win.faces.new(w1)
        bmesh.ops.triangulate(bm_win, faces=[fw0, fw1])
        bmesh.ops.rotate(bm_win, verts=bm_win.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_win, faces=bm_win.faces[:])
        cuts_a.append(bm_win)

        # 闭合 M6 丝杆通孔（Ø6.7 mm）+ 底部 2.0 mm 44° 盲装引导锥（Ø10.5 -> Ø6.7，零水平桥接！）
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        r_m6 = 3.35
        r_lead = r_m6 + 2.0 * tan44  # 5.28 (Ø10.56 mm，仍远小于 Ø16 柱套，保足环面硬限位承托面积！)
        bore_prof = [
            (0.0, z_seal - 1.0),
            (r_lead, z_seal - 1.0),
            (r_lead, z_seal),
            (r_m6, z_seal + 2.0),
            (r_m6, z_win_floor + 1.5),
            (0.0, z_win_floor + 1.5),
        ]
        bm_bore = make_revolve(bore_prof, segments=32)
        bmesh.ops.translate(bm_bore, verts=bm_bore.verts[:], vec=(cx, cy, 0.0))
        cuts_b.append(bm_bore)

    # 5c. 底部 3 段 90° 非承力拱形掏空减重（r=94.0..126.0，避开 3 侧窗承力墩 ±15° 及 r=66..92 密封环！
    #     顶部 44.0° 严格自支撑斜坡 z_roof(r) = -16.0 + (r - 94.0)/tan(44°)，距 R26 风道全域保留 >= 3.88 mm 实壁，
    #     削减 ~406 cm³ 实心死料并打破 Ø245 整圆底盘热收缩翘边！）
    r_arch_in = 94.0
    r_arch_out = r_out + 3.5
    z_arch_in = -16.0
    z_arch_out = z_arch_in + (r_arch_out - r_arch_in) / tan44
    arch_prof = [
        (r_arch_in, z_seal - 1.0),
        (r_arch_out, z_seal - 1.0),
        (r_arch_out, z_arch_out),
        (r_arch_in, z_arch_in),
    ]
    cuts_c = []
    for base_ang in d["post_angles_deg"]:
        cuts_c.append(make_revolve(arch_prof, segments=24, angle_start_deg=base_ang + 15.0, angle_span_deg=90.0))

    boolean_batch(obj, cuts_a, operation="DIFFERENCE")
    boolean_batch(obj, cuts_b, operation="DIFFERENCE")
    boolean_batch(obj, cuts_c, operation="DIFFERENCE")

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# P04 倒放三合一吊座出风栅（格栅顶面 Z=205 贴热床 Z=0 打印；r=119.3 直壁 + 8 外耳 + OD86 直筒吊管 + 10.4 电机板 + S 弯 DC5525 槽 + 旋扣仓口）
# =============================================================================

def _build_p04_outer_ear_single_solid(
    r_in_up: float,
    r_out_shell: float,
    r_bolt: float,
    ear_r: float,
    z_joint: float,
    ear_t: float,
) -> bmesh.types.BMesh:
    """
    构造 P04 单个倒放零浮空单实体一体外耳（无双体共面缝，后续由舌榫阴槽布尔统一净切 r=121.15..123.25！）：
    - 底部从 z_joint - 0.10 直达 z_ear_top = z_joint + ear_t，内边深锚主壳壁 r_in_up = r_in_shell + 1.0 = 120.30 mm；
    - 上方 z_ear_top .. z_lug_top 按 42° 整体收束至 r ∈ [120.30, 121.80] < r_out_shell (122.50) 主壳壁内，0 浮空岛、0 自相交！
    """
    r_top_out = r_out_shell - 0.70                  # 121.80 (顶点 max_r = 121.92 < 122.50!)
    z_ear_top = z_joint + ear_t                     # 137.0
    r_tip = r_bolt + ear_r                          # 136.0
    dz_taper = (r_tip - r_top_out) / math.tan(math.radians(42.0))
    z_lug_top = z_ear_top + dz_taper                # 152.77

    poly_full = _make_rounded_ear_polygon_xy(r_in_up, r_bolt, ear_r, n_arc=14)
    poly_top = []
    for px, py in poly_full:
        t_x = max(0.0, (px - r_in_up) / max(r_tip - r_in_up, 1e-6))
        nx = r_in_up + (r_top_out - r_in_up) * t_x
        ny = py * (5.5 / ear_r)
        poly_top.append((nx, ny))

    ring_0 = [(px, py, z_joint - 0.10) for px, py in poly_full]
    ring_1 = [(px, py, z_ear_top) for px, py in poly_full]
    ring_2 = [(px, py, z_lug_top) for px, py in poly_top]
    bm_ear = make_loft_closed([ring_0, ring_1, ring_2], cap_start=True, cap_end=True)
    # 预先三角化斜面放样体，确保后续与 Ø9.6 沉头孔布尔运算仅产生严格平面、杜绝任何非平面凹多边形重复三角面！
    bmesh.ops.triangulate(bm_ear, faces=bm_ear.faces[:], quad_method="FIXED", ngon_method="EAR_CLIP")
    bmesh.ops.recalc_face_normals(bm_ear, faces=bm_ear.faces[:])
    return bm_ear


def build_p04_hub_grille(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    fg = params["fairing_and_grille"]
    fan = params["fan"]
    eb = params["electronics_bay"]

    r_out = float(hs["od"]) * 0.5                   # 123.0
    r_in_shell = float(hs["p04_inner_r"])           # 119.3（较 P02 r=119.0 顺流后退 0.3 mm，ZERO 内法兰！）
    r_belt = float(hs["joint_belt_od"]) * 0.5       # 125.0 (OD 250)
    belt_h = float(hs["joint_belt_half_h"])         # 10.0
    z_joint = d["z_p02_joint"]                      # 133.0
    z_fair_bot = d["z_fairing_bot"]                 # 130.0
    z_gr_bot = d["z_grille_bot"]                    # 180.0
    z_gr_top = d["z_grille_top"]                    # 205.0
    z_mot = d["z_motor_face"]                       # 76.5
    mot_t = float(fg["motor_plate_t"])              # 10.4
    z_mot_seat = d["z_motor_seat"]                  # 86.9

    tan44 = math.tan(math.radians(44.0))
    z_belt_top = z_joint + belt_h                   # 143.0
    z_belt_taper_top = z_belt_top + (r_belt - r_out) / tan44  # 145.07

    # 1. 外壳 + OD250 10 mm 腰带（舌榫阴槽改到外耳合并后统一布尔净切，彻底避免共面自相交！）
    g_ri = d["groove_r_in"]                         # 121.15
    g_ro = d["groove_r_out"]                        # 123.25
    g_h = d["groove_h"]                             # 3.5

    outer_profile = [
        (r_in_shell, z_gr_top),
        (r_out, z_gr_top),
        (r_out, z_belt_taper_top),
        (r_belt, z_belt_top),
        (r_belt, z_joint),
        (r_in_shell, z_joint),
    ]
    obj = bm_to_object(make_revolve(outer_profile, segments=144), "P04_hub_grille", col)

    # 2. 中心一体旋转体：
    #    - 加厚 4.5 mm 旋扣仓口环（r = 48.5..53.0, Z = 180..205）
    #    - 整流锥（r_top = 53.0 -> r_bot = 93.0, Z = 180..130，半锥角 38.66° < 44°）
    #    - 直筒电机吊管（OD = 86.0 / r_out = 43.0, r_in = 36.0, 壁厚 7.0 mm，取消旧钟罩和 4 个视窗！）
    #    - 10.4 mm 厚电机安装板（Z = 76.5..86.9）+ 44° 自支撑内锥（r=36 -> r=16）
    pod_bore_r = d["p04_pod_bore_r"]                # 48.5 (Ø97.0)
    fair_r_top = float(fg["fairing_r_top"])         # 53.0 (壁厚 4.5 mm!)
    fair_r_bot = float(fg["fairing_r_bot"])         # 93.0
    fair_wall = float(fg["fairing_wall"])           # 3.5
    hub_r_out = float(fg["hub_tube_od"]) * 0.5      # 43.0 (OD 86.0)
    hub_r_in = float(fg["hub_inner_r"])             # 36.0 (直筒让 PH2×100 直通 PCD58!)
    mot_r_center_hole = 16.0

    z_funnel_in_top = z_gr_bot - 1.0                # 179.0
    z_funnel_in_bot = z_funnel_in_top - (pod_bore_r - hub_r_in) / tan44  # 166.06
    z_funnel_out_top = z_gr_bot - 8.0               # 172.0
    fair_slope = (fair_r_bot - fair_r_top) / max(1.0, (z_gr_bot - z_fair_bot))
    r_fair_in_top = fair_r_top + fair_slope * (z_gr_bot - z_funnel_out_top) - fair_wall
    z_funnel_out_bot = z_funnel_out_top - (r_fair_in_top - hub_r_out) / tan44

    z_mot_cone_top = z_mot_seat + (hub_r_in - mot_r_center_hole) / tan44  # 86.9 + 20.71 = 107.61

    core_profile = [
        (pod_bore_r, z_gr_top),
        (fair_r_top, z_gr_top),
        (fair_r_top, z_gr_bot),
        (fair_r_bot, z_fair_bot),
        (fair_r_bot - fair_wall, z_fair_bot),
        (r_fair_in_top, z_funnel_out_top),
        (hub_r_out, z_funnel_out_bot),
        (hub_r_out, z_mot),
        (mot_r_center_hole, z_mot),
        (mot_r_center_hole, z_mot_seat),
        (hub_r_in, z_mot_cone_top),
        (hub_r_in, z_funnel_in_bot),
        (pod_bore_r, z_funnel_in_top),
    ]
    apply_boolean(obj, bm_to_object(make_revolve(core_profile, segments=144), "_tmp_p04_core"), operation="UNION", remove_tool=True)

    # 3. 深格栅同心环（pitch=7.0, wall=1.2, 外圈 r>=88 内倾 24°）
    pitch = float(fg["grille_pitch"])
    g_wall = float(fg["grille_wall"])
    cant_deg_max = float(fg["outer_grille_ring_cant_deg"])
    cant_r_start = float(fg["outer_grille_cant_r_start"])
    g_depth = z_gr_top - z_gr_bot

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
        r_b_emb = min(r_in_shell + 0.6 + half_w_h, r_out - 0.5 - half_w_h)
        if r_bot_c + half_w_h <= r_in_shell + 0.8:
            z_ring_bot = z_gr_bot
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

    # 4. 12 根径向辐条（11 根流线化 4.0/2.0 mm + 180° 实心 16.0 mm 宽 DC5525 压线辐条！）
    n_spokes = int(fg["grille_spokes"])
    spoke_w = float(fg["grille_spoke_w"])
    spoke_te_w = float(fg["grille_spoke_te_w"])
    dc_ang_deg = d["dc5525_angle_deg"]                 # 180.0
    dc_spoke_hw = float(fg["dc5525_spoke_w"]) * 0.5    # 8.0 (总宽 16.0 mm 容双 3 mm S 弯 + 两侧实壁！)
    spoke_bms = []
    for k in range(n_spokes):
        deg = k * (360.0 / n_spokes)
        ang = math.radians(deg)
        is_dc_spoke = abs(((deg - dc_ang_deg + 180.0) % 360.0) - 180.0) < 1.0
        if is_dc_spoke:
            bm_s = make_box(pod_bore_r + 1.0, r_in_shell + 1.5, -dc_spoke_hw, dc_spoke_hw, z_gr_bot, z_gr_top)
        else:
            bm_s = _make_streamlined_trapezoid_blade(
                r_in_at_zle=pod_bore_r + 1.0,
                r_in_at_zte=pod_bore_r + 1.0,
                r_out=r_in_shell + 1.5,
                z_le=z_gr_bot,
                z_te=z_gr_top,
                max_w=spoke_w,
                te_w=spoke_te_w,
            )
        bmesh.ops.rotate(bm_s, verts=bm_s.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        spoke_bms.append(bm_s)
    boolean_batch(obj, spoke_bms, operation="UNION")

    # 5. 6 内加强肋 + 6 下部 44° 吊管加强筋 + 6 流线化扩压支板（确保 8 外耳边界下 f1_worst >= 150 Hz！）
    n_ribs = int(fg["fairing_internal_ribs"])
    if n_ribs > 0:
        rib_bms = []
        rib_hw = 2.0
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
        gus_hw = 2.0
        z_gus_bot = 88.0  # 高于叶轮后盘 70.5 达 17.5 mm!
        z_gus_top = z_fair_bot + 1.5  # 131.5，无缝衔接上方内加强肋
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
        strut_w = float(fg["fairing_diffuser_strut_w"])
        strut_te_w = float(fg["strut_airfoil_te_w"])
        strut_skew_deg = float(fg.get("fairing_diffuser_strut_skew_deg", 0.0))
        strut_lo_bms = []
        strut_hi_bms = []
        z_strut_bot = z_joint + 3.5  # 136.5
        r_fair_at_bot = fair_r_top + fair_slope * (z_gr_bot - z_strut_bot) - 1.2
        r_fair_at_knee = (fair_r_top - 1.0) if abs(strut_skew_deg) < 0.1 else 51.3  # 旋 12° 后 r'=52.49 > 51.0 槽底且融合进 r=53.0 仓环!
        r_pivot = 85.0
        for k in range(n_struts):
            ang = math.radians((k + 0.5) * (360.0 / n_struts))
            sgn = 1.0 if (k % 2 == 0) else -1.0
            # 下段（z=136.5..180.8，严格平面沿整流锥倾斜）与上段（z=179.4..205.5，垂直箱形直抵热床削平，0 桥接、0 非平面自相交！）
            bm_lo = _make_streamlined_trapezoid_blade(
                r_in_at_zle=r_fair_at_bot if abs(strut_skew_deg) < 0.1 else (r_fair_at_bot - 1.4),
                r_in_at_zte=r_fair_at_knee,
                r_out=r_in_shell + 1.5,
                z_le=z_strut_bot,
                z_te=z_gr_bot + 0.8,
                max_w=strut_w,
                te_w=strut_te_w,
            )
            bm_hi = make_box(r_fair_at_knee, r_in_shell + 1.5, -0.5 * (strut_te_w + 0.08), 0.5 * (strut_te_w + 0.08), z_gr_bot - 0.6, z_gr_top + 0.5)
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

    # 6. 8 个壳外 M4 单实体深锚固零浮空 42° 锥形螺栓耳（0 共面自相交，0 浮空岛！）
    r_bolt = float(hs["outer_ear_bolt_r"])       # 129.0
    ear_r = float(hs["outer_ear_r"])             # 7.0
    ear_t = float(hs["outer_ear_p04_t"])         # 4.0
    p04_ear_solids = []
    for ang_deg in d["outer_ear_angles_deg"]:
        bm_ear = _build_p04_outer_ear_single_solid(r_in_shell + 1.0, r_out, r_bolt, ear_r, z_joint, ear_t)
        bmesh.ops.rotate(bm_ear, verts=bm_ear.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        p04_ear_solids.append(bm_ear)
    boolean_batch(obj, p04_ear_solids, operation="UNION")

    # 7. 减材特征（严禁同批工具重叠，分批次执行）：
    cuts_a = []
    cuts_b = []

    # 7a. 8 个外耳 M4 通孔（留 0.20 mm 牺牲膜）+ Ø9.6 mm 竖直平垫/PH2×150 通井（倒放处仅 9.6 mm 圆桥 << 10.5 mm！）
    for ang_deg in d["outer_ear_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(ang), r_bolt * math.sin(ang)
        cuts_a.append(make_cylinder(2.2, z_joint - 1.5, z_joint + ear_t - 0.20, segments=28, center_xy=(cx, cy)))
        # 在 z_joint+ear_t .. z_joint+22 切 Ø9.6 mm (r=4.8) 平垫沉孔；旋转半格避开与 42° 放样斜面顶点掠切，杜绝退化微三角面！
        bm_cb = make_cylinder(4.8, z_joint + ear_t, z_joint + 22.0, segments=36)
        bmesh.ops.rotate(bm_cb, verts=bm_cb.verts[:], matrix=Matrix.Rotation(ang + math.pi / 36.0, 3, "Z"))
        bmesh.ops.translate(bm_cb, verts=bm_cb.verts[:], vec=(cx, cy, 0.0))
        cuts_b.append(bm_cb)

    # 7b. 电机安装板 4×M4 腰形孔（PCD 58 ± 1.5 mm）+ 4×10.4 mm 宽竖直平垫通道（直通 44° 内锥至 z_mot_seat=86.9，留 0.20 mm 牺牲膜！）
    r_pcd = float(fan["pcd"]) * 0.5              # 29.0
    adj = float(fg["motor_slot_adjust"])         # 1.5
    m4_cb_w = float(fg["m4_washer_slot_w"])      # 10.4
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        ca, sa = math.cos(ang), math.sin(ang)
        p0 = ((r_pcd - adj) * ca, (r_pcd - adj) * sa)
        p1 = ((r_pcd + adj) * ca, (r_pcd + adj) * sa)
        cuts_a.append(make_slot_prism(p0, p1, width=4.4, z0=z_mot - 1.5, z1=z_mot_seat - 0.20))
        cuts_b.append(make_slot_prism(p0, p1, width=m4_cb_w, z0=z_mot_seat, z1=z_mot_cone_top + 1.5))

    # 7c. 电机板 θ=180° 10×8 mm 4 线出线槽（在 P04 倒放打印时位于顶部 Z_print=120.5..128.5 敞口 U 槽 = 0° 悬垂！）
    mws_hw = float(fg["motor_wire_slot_w"]) * 0.5
    mws_h = float(fg["motor_wire_slot_h"])
    cuts_a.append(make_box(-(hub_r_out + 2.0), -(mot_r_center_hole - 2.0), -mws_hw, mws_hw, z_mot - 1.5, z_mot + mws_h))

    # 7d. 180° 实心辐条顶面朝上 S 弯 DC5525 压线槽（深 7.0 mm，口部收窄 5.4 mm -> 槽内 6.5 mm，双 3 mm S 弯，不通风道 0 漏风！）
    ch_w = float(fg["dc5525_channel_w"])         # 6.5
    ch_mouth = float(fg["dc5525_channel_mouth_w"])  # 5.4
    ch_d = float(fg["dc5525_channel_depth"])     # 7.0
    sb_amp = float(fg["dc5525_channel_sbend_amp"])  # 3.0
    n_xs = 48
    x_s0, x_s1 = -(r_out + 2.0), -(pod_bore_r - 2.0)
    sb_rings = []
    for ix in range(n_xs + 1):
        xv = x_s0 + (x_s1 - x_s0) * (ix / n_xs)
        yc = _dc5525_sbend_y(xv, amp=sb_amp)
        # 倒放打印时 z_gr_top = Z_print=0（贴床），槽口 5.4 mm -> 1.0 mm 高斜扩至 6.5 mm（29° << 44°），底在 z_gr_top - 7.0（6.5 mm 短桥！）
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

    # 7e. 4.5 mm 厚 Ø97 仓口内壁 3 处不等分旋扣 L 槽（0/110/235° 入口，顺时针 20° 锁紧）+ 55° 按压锁舌定位凹槽
    r_slot_in = pod_bore_r - 1.2                    # 47.3 (彻底切净内壁)
    r_slot_out = d["p04_bayonet_slot_r_out"]        # 51.0 (外壁 53.0 留足 2.0 mm 实壁!)
    z_sl_bot = d["p04_bayonet_slot_z_bot"]          # 193.0
    z_sl_top = d["p04_bayonet_slot_z_top"]          # 199.2
    tan42 = math.tan(math.radians(42.0))
    z_sl_bev = z_sl_bot - (r_slot_out - r_slot_in) / tan42  # 42.0° 严格自支撑斜坡！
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

    # 55° 按压锁舌定位凹槽（Z = 200.0..205.5, 42° 顶坡收至 195.89，宽 10°）
    tab_deg = d["twist_tab_angle_deg"]              # 55.0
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

    # 7f. 统一净切底部舌榫阴槽（r=121.15..123.25, z=133..136.5）+ 仅修齐外耳底环（r=118.5..145, z=133.0，绝不碰中心吊管！）+ 齐平热床顶面（z=205.0）！
    trim_bms = [
        make_revolve([
            (g_ri, z_joint - 1.0), (g_ro, z_joint - 1.0),
            (g_ro, z_joint + g_h), (g_ri, z_joint + g_h),
        ], segments=144),
        make_revolve([
            (r_in_shell - 1.0, z_joint - 2.0), (145.0, z_joint - 2.0),
            (145.0, z_joint), (r_in_shell - 1.0, z_joint),
        ], segments=72),
        make_revolve([
            (0.0, z_gr_top), (145.0, z_gr_top),
            (145.0, z_gr_top + 2.0), (0.0, z_gr_top + 2.0),
        ], segments=72),
    ]
    for idx_t, tbm in enumerate(trim_bms):
        apply_boolean(obj, bm_to_object(tbm, f"_tmp_p04_trim_{idx_t}"), operation="DIFFERENCE", remove_tool=True)

    # 倒放打印（绕 X 转 180°，格栅顶面 z=205 贴床 Z=0，电机贴合面 z=76.5 为最后一层！）
    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


# =============================================================================
# P05 旋扣顶盖（Ø110×55 mm，顶面贴床打印；3 不等分旋扣 + 55° 锁舌 + Ø44 凹盘可掰断 85% 限位柱 + Phase-2 冻结接口）
# =============================================================================

def build_p05_pod_lid(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    eb = params["electronics_bay"]
    z_bot = d["z_p05_bot"]                          # 180.0
    z_gr_top = d["z_grille_top"]                    # 205.0
    z_top = d["z_p05_top"]                          # 235.0
    z_dial = d["z_dial_floor"]                      # 231.8 (环形限位槽底，槽宽仅 5.5 mm << 10.5 mm 零超桥!)

    r_up_out = float(eb["d"]) * 0.5                 # 55.0 (OD 110)
    wall = float(eb["wall"])                        # 2.8
    r_up_in = r_up_out - wall                       # 52.2 (ID 104.4)
    r_sink_out = d["p05_sink_r"]                    # 48.1 (OD 96.2)
    r_sink_in = float(eb["d_sink_id"]) * 0.5        # 45.5 (ID 91.0)
    shaft_t = float(eb["top_shaft_wall_t"])         # 2.0
    r_trk_in = float(eb.get("dial_track_r_in", 17.5))   # 17.5 (中央 Ø35 平台 100% 贴床平整!)
    r_trk_out = float(eb.get("dial_track_r_out", 23.0)) # 23.0 (环形槽宽 5.5 mm << 10.5 mm!)
    r_shaft = 3.6                                   # Ø7.2 M7 电位器/EC11 轴孔

    tan44 = math.tan(math.radians(44.0))
    tan42 = math.tan(math.radians(42.0))
    z_step_out_top = z_gr_top + (r_up_out - r_sink_out) / tan44  # 212.14
    z_step_in_top = z_gr_top + (r_up_in - r_sink_in) / tan44     # 211.94
    z_top_in = z_top - shaft_t                      # 233.0 (中央轴台实厚 2.0 mm!)
    z_track_in_roof = z_dial - 2.0                  # 229.8 (槽底下方留足 2.0 mm 实壁!)

    # 1. 主旋转壳体（中央 Ø35 贴床平整轴台 + 5.5 mm 窄环形限位槽 + 44° 外扩台肩 + Ø96.2×25 下沉桶）
    profile = [
        (r_shaft, z_top),
        (r_trk_in, z_top),
        (r_trk_in, z_dial),
        (r_trk_out, z_dial),
        (r_trk_out, z_top),
        (r_up_out - 0.8, z_top),
        (r_up_out, z_top - 0.8),
        (r_up_out, z_step_out_top),
        (r_sink_out, z_gr_top),
        (r_sink_out, z_bot),
        (r_sink_in, z_bot),
        (r_sink_in, z_gr_top),
        (r_up_in, z_step_in_top),
        (r_up_in, z_track_in_roof),
        (r_trk_out + 1.5, z_track_in_roof),
        (r_trk_in - 1.5, z_track_in_roof),
        (r_trk_in - 4.8, z_top_in),
        (r_shaft, z_top_in),
    ]
    obj = bm_to_object(make_revolve(profile, segments=120), "P05_pod_lid", col)

    # 2. 3 个不等分旋扣卡耳（锁紧角 340°/90°/215°；直段 193.4..195.8 + 42° 支撑坡收至 198.6 < P04 槽顶 199.2，0 碰撞！）
    r_lug_out = d["p04_bayonet_slot_r_out"] - 0.4   # 50.6
    z_lug_bot = d["p04_bayonet_slot_z_bot"] + 0.4   # 193.4
    z_lug_top = z_lug_bot + 2.4                     # 195.8
    z_lug_ramp = z_lug_top + (r_lug_out - r_sink_out) / tan42  # 198.58 < 199.2 留足 0.62 mm 间隙!
    lug_bms = []
    lug_prof = [
        (r_sink_out - 0.8, z_lug_bot),
        (r_lug_out, z_lug_bot),
        (r_lug_out, z_lug_top),
        (r_sink_out, z_lug_ramp),
        (r_sink_out - 0.8, z_lug_ramp),
    ]
    for ang_deg in d["twist_locked_angles_deg"]:
        lug_bms.append(make_revolve(lug_prof, segments=10, angle_start_deg=ang_deg - 4.0, angle_span_deg=8.0))

    # 3. 55° 底部自由悬臂按压防松锁舌（顶部扎根 z=226.0，底部在 z=198.2 彻底自由悬空，双 42.5° 斜面 0° 悬垂！
    #    卡齿 r=50.0 深入 P04 55° 槽 1.5 mm，手指按压外托内缩 1.7 mm 即可顺滑解锁，PETG 应变 ~1.0% << 2.5%！）
    tab_deg = d["twist_tab_angle_deg"]              # 55.0
    r_catch = 50.0                                  # 比 P04 仓壁 48.5 伸入 1.5 mm，比槽底 51.0 留 1.0 mm!
    dz_catch_ramp = (r_catch - r_sink_out) / tan42  # 1.9 / 0.9004 = 2.11 mm (严格 42° 自支撑!)
    tab_prof = [
        (r_sink_out - 0.8, 198.2),
        (r_sink_out, 198.2),
        (r_catch, 198.2 + dz_catch_ramp),           # 下插入引导坡 42° (200.31)
        (r_catch, 202.5),                           # 锁止平段（落于 P04 55° 槽 200.0..205.5 内）
        (r_sink_out, 202.5 + dz_catch_ramp),        # 上倒放自支撑坡 42° (204.61 < 205.0, 0° 悬垂!)
        (r_sink_out - 0.8, 202.5 + dz_catch_ramp),
    ]
    lug_bms.append(make_revolve(tab_prof, segments=10, angle_start_deg=tab_deg - 3.6, angle_span_deg=7.2))
    # 外缘按压指托（位于 P04 顶面 z=205 上方，上下均做 42° 自支撑斜坡）
    pad_prof = [
        (r_up_out - 1.2, 211.0),
        (r_up_out + 2.4, 213.8),
        (r_up_out + 2.4, 218.5),
        (r_up_out - 1.2, 222.5),
    ]
    lug_bms.append(make_revolve(pad_prof, segments=10, angle_start_deg=tab_deg - 3.6, angle_span_deg=7.2))

    # 4. 环形限位槽内可掰断 85% 机械限位柱（跨 r=17.2..23.3，贴床 Z=235.0，净行程精确 229.5° = 85.0% of 270°！）
    if eb.get("knob_breakaway_stop_enabled", True):
        stop_ang = math.radians(90.0 - float(eb.get("knob_stop_angle_deg", 237.1)))
        bm_stop = make_box(r_trk_in - 0.4, r_trk_out + 0.4, -1.0, 1.0, z_dial - 0.4, z_top)
        bmesh.ops.rotate(bm_stop, verts=bm_stop.verts[:], matrix=Matrix.Rotation(stop_ang, 3, "Z"))
        lug_bms.append(bm_stop)

    boolean_batch(obj, lug_bms, operation="UNION")

    # 5. 减材：轴孔防转槽 + 55° 底部自由悬臂释放槽（直通底沿 z=180 零焊死零桥接！）+ 贴床顶面 0%/19-51%/85% 刻度凹槽
    #          + 180° DC5525 过线缺口 + 8 道 44° 散热百叶 + Phase-2 SMA 孔
    cuts = []
    cuts.append(make_box(r_shaft - 0.5, r_shaft + 1.2, -0.6, 0.6, z_top_in - 0.5, z_top + 0.5))

    # 55° 真底部自由悬臂释放切口：两条竖缝直通 z=179..226.0 + 悬臂底端以下 (z=179..198.0) 全切透为开放 U 口（0 焊死、0 桥接！）
    cuts_tab = []
    for off_d in (-5.6, 5.6):
        slit = make_box(r_sink_in - 2.0, r_up_out + 4.0, -1.0, 1.0, z_bot - 1.0, 226.0)
        bmesh.ops.rotate(slit, verts=slit.verts[:], matrix=Matrix.Rotation(math.radians(tab_deg + off_d), 3, "Z"))
        cuts_tab.append(slit)
    # 悬臂自由端下方（z=179..198.0）彻底切空，使锁舌真正成为单端固支自由悬臂！
    bm_tab_under = make_revolve([
        (r_sink_in - 2.0, z_bot - 1.0),
        (r_sink_out + 2.0, z_bot - 1.0),
        (r_sink_out + 2.0, 198.0),
        (r_sink_in - 2.0, 198.0),
    ], segments=10, angle_start_deg=tab_deg - 6.8, angle_span_deg=13.6)

    # 贴床顶面物理刻度凹槽（深 0.60 mm, 宽 1.2~1.4 mm << 10.5 mm 零支撑）：0% (12点) / 85% 限位 / 19%~51% 避让区 7 道警示刻度！
    if eb.get("dial_embossed_marks", True):
        # 0% 长刻度 (+90.0°) 与 85% 限位长刻度 (-139.5°)
        for tick_deg in (90.0, 90.0 - float(eb.get("knob_net_travel_deg", 229.5))):
            bm_tk = make_box(25.5, 33.0, -0.75, 0.75, z_top - 0.60, z_top + 0.50)
            bmesh.ops.rotate(bm_tk, verts=bm_tk.verts[:], matrix=Matrix.Rotation(math.radians(tick_deg), 3, "Z"))
            cuts.append(bm_tk)
        # 19%..51% 共振避让区（270° 电位器：+38.7° 顺时针至 -47.7°）：7 道等距放射刻度 + 弧形连接警示带（宽 1.2 mm！）
        az_lo, az_hi = eb.get("dial_avoid_zone_pct", [19, 51])
        a_start = 90.0 - 2.70 * float(az_lo)
        a_end = 90.0 - 2.70 * float(az_hi)
        for i_tk in range(7):
            td = a_start + (a_end - a_start) * (i_tk / 6.0)
            bm_az = make_box(25.8, 30.2, -0.60, 0.60, z_top - 0.60, z_top + 0.50)
            bmesh.ops.rotate(bm_az, verts=bm_az.verts[:], matrix=Matrix.Rotation(math.radians(td), 3, "Z"))
            cuts.append(bm_az)
        # 6 段与刻度断开的警示短虚弧（位于 r=28.0..29.2, 每段孤岛跨度仅 1.2 mm << 10.5 mm，0 桥接违规！）
        az_arc_segs = []
        for i_seg in range(6):
            seg_a0 = a_start + (a_end - a_start) * ((i_seg + 0.18) / 6.0)
            seg_a1 = a_start + (a_end - a_start) * ((i_seg + 0.82) / 6.0)
            a_lo, a_hi = min(seg_a0, seg_a1), max(seg_a0, seg_a1)
            az_arc_segs.append(make_revolve([
                (28.0, z_top - 0.60),
                (29.2, z_top - 0.60),
                (29.2, z_top + 0.50),
                (28.0, z_top + 0.50),
            ], segments=6, angle_start_deg=a_lo, angle_span_deg=(a_hi - a_lo)))
    else:
        az_arc_segs = []

    nw_hw = 5.5
    cuts.append(make_box(-(r_sink_out + 2.0), -(r_sink_in - 2.0), -nw_hw, nw_hw, z_bot - 1.0, z_gr_top - 0.2))

    for ang_deg in (25.0, 90.0, 130.0, 175.0, 215.0, 255.0, 295.0, 335.0):
        lw = 1.6
        tip = lw / tan44
        z_lo_s, z_hi_s = 216.0, 224.0
        l_yz = [(-lw, z_lo_s), (0.0, z_lo_s - tip), (lw, z_lo_s), (lw, z_hi_s), (0.0, z_hi_s + tip), (-lw, z_hi_s)]
        bm_l = bmesh.new()
        r0 = [bm_l.verts.new((r_up_in - 2.0, y, z)) for y, z in l_yz]
        r1 = [bm_l.verts.new((r_up_out + 2.0, y, z)) for y, z in l_yz]
        for i in range(6):
            j = (i + 1) % 6
            bm_l.faces.new([r0[i], r0[j], r1[j], r1[i]])
        fl0 = bm_l.faces.new(list(reversed(r0)))
        fl1 = bm_l.faces.new(r1)
        bmesh.ops.triangulate(bm_l, faces=[fl0, fl1])
        bmesh.ops.rotate(bm_l, verts=bm_l.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_l, faces=bm_l.faces[:])
        cuts.append(bm_l)

    sma_d = float(eb.get("sma_ipex_knockout_d", 6.6))
    if sma_d > 0.0:
        sma_h = make_teardrop_horizontal_hole(radius=sma_d * 0.5, length=14.0, peak_dir_z=-1, segments=28, peak_angle_deg=44.0)
        bmesh.ops.translate(sma_h, verts=sma_h.verts[:], vec=(0.5 * (r_up_in + r_up_out), 0.0, 220.0))
        cuts.append(sma_h)

    boolean_batch(obj, cuts, operation="DIFFERENCE")
    boolean_batch(obj, cuts_tab, operation="DIFFERENCE")
    apply_boolean(obj, bm_to_object(bm_tab_under, "_tmp_tab_under"), operation="DIFFERENCE", remove_tool=True)
    if az_arc_segs:
        boolean_batch(obj, az_arc_segs, operation="DIFFERENCE")

    # 顶面贴热床 Z=0 打印（绕 X 转 180°）
    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


# =============================================================================
# P06 硬限位柱套 ×3（Ø16/Ø6.8 × 243.42 mm，h293/h310 通用）+ 两段插接备用件
# =============================================================================

def build_p06_rod_sleeves(params: dict, d: dict, col) -> Tuple[bpy.types.Object, List[bpy.types.Object], Matrix]:
    pc = params["posts_and_clamping"]
    r_out = float(pc["sleeve_od"]) * 0.5            # 8.0 (Ø16.0)
    r_in = float(pc["sleeve_id"]) * 0.5             # 3.4 (Ø6.8)
    z0 = d["z_sleeve_bot"]                          # -267.92
    z1 = d["z_sleeve_top"]                          # -24.50 (L = 243.42 mm)
    post_r = float(pc["r"])                         # 113.0

    # 两端做 0.4×45° 外缘倒角方便插装且贴床不易象脚
    prof = [
        (r_in, z0),
        (r_out - 0.4, z0),
        (r_out, z0 + 0.4),
        (r_out, z1 - 0.4),
        (r_out - 0.4, z1),
        (r_in, z1),
    ]
    sleeves = []
    for idx, ang_deg in enumerate(d["post_angles_deg"], start=1):
        ang = math.radians(ang_deg)
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        bm = make_revolve(prof, segments=48)
        bmesh.ops.translate(bm, verts=bm.verts[:], vec=(cx, cy, 0.0))
        name = "P06_rod_sleeve" if idx == 1 else f"P06_rod_sleeve_{idx}"
        sleeves.append(bm_to_object(bm, name, col))

    print_tf = make_print_transform(sleeves[0], Matrix.Identity(4), center_xy=True)
    return sleeves[0], sleeves, print_tf


def build_p06_rod_sleeve_split_pair(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    可选两段插接柱套备用件（供 A1 担心 243 mm 细长竖打晃动时选用，并排单盘打印高仅 126.7 mm）：
    - 下段 121.71 mm（顶带 5.0 mm 高 Ø11.4 阳插口，44° 过渡免支撑）；
    - 上段 121.71 mm（底带 5.4 mm 深 Ø11.8 阴插口，44° 锥顶收至 Ø6.8 零桥接），对接后总长精确 = 243.42 mm！
    """
    pc = params["posts_and_clamping"]
    r_out = float(pc["sleeve_od"]) * 0.5            # 8.0
    r_in = float(pc["sleeve_id"]) * 0.5             # 3.4
    L_tot = d["sleeve_len_mm"]                      # 243.42
    L_half = 0.5 * L_tot                            # 121.71
    sp_h = 5.0
    r_sp_m = 5.7                                    # 阳插口 Ø11.4 (壁厚 2.3 mm)
    r_sp_f = 5.95                                   # 阴插口 Ø11.9 (单边 0.25 mm 间隙，外壁厚 2.05 mm)
    tan44 = math.tan(math.radians(44.0))
    cone_h = (r_sp_f - r_in) / tan44                # 2.64 mm

    # 下段（左 x=-12）
    prof_lo = [
        (r_in, 0.0),
        (r_out - 0.4, 0.0),
        (r_out, 0.4),
        (r_out, L_half),
        (r_sp_m, L_half),
        (r_sp_m, L_half + sp_h - 0.4),
        (r_sp_m - 0.4, L_half + sp_h),
        (r_in, L_half + sp_h),
    ]
    bm_lo = make_revolve(prof_lo, segments=48)
    bmesh.ops.translate(bm_lo, verts=bm_lo.verts[:], vec=(-11.0, 0.0, 0.0))

    # 上段（右 x=+12，插口朝下贴床打印 44° 锥顶零悬垂！）
    prof_hi = [
        (r_sp_f, 0.0),
        (r_out - 0.4, 0.0),
        (r_out, 0.4),
        (r_out, L_half - 0.4),
        (r_out - 0.4, L_half),
        (r_in, L_half),
        (r_in, sp_h + 0.4 + cone_h),
        (r_sp_f, sp_h + 0.4),
    ]
    bm_hi = make_revolve(prof_hi, segments=48)
    bmesh.ops.translate(bm_hi, verts=bm_hi.verts[:], vec=(11.0, 0.0, 0.0))

    # 合并为一个 STL 文件（两段独立并排）
    comb = bmesh.new()
    for part_bm in (bm_lo, bm_hi):
        m = bpy.data.meshes.new("_tmp_p06s")
        part_bm.to_mesh(m)
        part_bm.free()
        comb.from_mesh(m)
        bpy.data.meshes.remove(m)
    obj = bm_to_object(comb, "P06_rod_sleeve_split_pair", col)
    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# P07 机械限位旋钮（Ø36×18 mm，顶面贴床打印；带限位凸耳 + 0 螺丝弹力压配 Ø6 通用轴孔）
# =============================================================================

def build_p07_limit_knob(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    eb = params["electronics_bay"]
    z0 = d["z_knob_bot"]                            # 232.5 (落于 P05 Ø44 凹盘内，底距盘底 1.0 mm)
    z1 = d["z_knob_top"]                            # 250.5
    r_nom = float(eb["knob_d"]) * 0.5               # 18.0
    n_flutes = 36
    segs = n_flutes * 4
    amp = 0.45

    z_bev = z1 - 1.2
    r_in = r_nom - 3.2
    z_in_top = z1 - 2.8

    ring_top, ring_bev, ring_bot, ring_in_bot, ring_in_top = [], [], [], [], []
    for i in range(segs):
        ang = 2.0 * math.pi * (i / segs)
        r_o = (r_nom - amp) + amp * math.cos(n_flutes * ang)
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

    obj = bm_to_object(bm, "P07_limit_knob", col)

    # 1. 中心压配轴套 + 底部径向机械限位销（严格拆成 2 个 100% 凸几何体，杜绝凹多边形三角化穿模与自相交！）
    #    - 凸体 A（悬臂托架）：z = z0+0.6 .. z_ramp_top（严格在 P05 顶面 z=235 上方 ≥ 1.6 mm），42° 自支撑过渡；
    #    - 凸体 B（下探限位销）：x = 18.7..21.8, z = 233.0..238.5，稳落 P05 r=17.5..23.0 环形槽（全周间隙 ≥ 1.1 mm）！
    tan42 = math.tan(math.radians(42.0))
    shaft_boss = make_cylinder(6.6, z0 + 1.5, z_in_top + 1.0, segments=48)
    r_pin_in = 18.7
    r_pin_out = 21.8
    z_pin_bot = d["z_dial_floor"] + 1.2             # 233.0 (距槽底 231.8 留 1.2 mm，与 231.8..235.0 限位柱重叠 2.0 mm!)
    pin_z_ramp_top = z0 + 2.5 + (r_pin_out - (r_nom - 2.2)) / tan42
    arm_xz = [
        (r_nom - 2.2, z0 + 0.6),
        (r_pin_out, z0 + 0.6),
        (r_pin_out, z0 + 2.5),
        (r_nom - 2.2, pin_z_ramp_top),
    ]
    bm_arm = bmesh.new()
    ar0 = [bm_arm.verts.new((x, -1.7, z)) for x, z in arm_xz]
    ar1 = [bm_arm.verts.new((x, 1.7, z)) for x, z in arm_xz]
    for i in range(4):
        j = (i + 1) % 4
        bm_arm.faces.new([ar0[i], ar0[j], ar1[j], ar1[i]])
    fa0 = bm_arm.faces.new(list(reversed(ar0)))
    fa1 = bm_arm.faces.new(ar1)
    bmesh.ops.triangulate(bm_arm, faces=[fa0, fa1])
    bmesh.ops.rotate(bm_arm, verts=bm_arm.verts[:], matrix=Matrix.Rotation(math.pi * 0.5, 3, "Z"))
    bmesh.ops.recalc_face_normals(bm_arm, faces=bm_arm.faces[:])

    bm_pin = make_box(r_pin_in, r_pin_out, -1.7, 1.7, z_pin_bot, z0 + 2.4)
    bmesh.ops.rotate(bm_pin, verts=bm_pin.verts[:], matrix=Matrix.Rotation(math.pi * 0.5, 3, "Z"))

    apply_boolean(obj, bm_to_object(shaft_boss, "_tmp_p07_boss"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_arm, "_tmp_p07_arm"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_pin, "_tmp_p07_pin"), operation="UNION", remove_tool=True)

    # 2. 18 齿 T18 防滑花键过盈孔（r_valley=3.04 / r_tip=2.84，0.20 mm 咬合花键齿，彻底杜绝打滑！）+ 4 瓣弹性夹头释放缝
    n_t18 = 18
    spline_pts = []
    for i_sp in range(n_t18 * 2):
        a_sp = 2.0 * math.pi * (i_sp / (n_t18 * 2))
        r_sp = 3.04 if (i_sp % 2 == 0) else 2.84
        spline_pts.append((r_sp * math.cos(a_sp), r_sp * math.sin(a_sp)))
    bm_spline = _make_star_prism_from_center(spline_pts, z0 - 1.0, z_in_top - 0.4)
    apply_boolean(obj, bm_to_object(bm_spline, "_tmp_p07_bore"), operation="DIFFERENCE", remove_tool=True)
    # 轴套 4 向弹性夹头释放缝（0/90/180/270°，宽 1.24 mm 彻底避开花键齿顶 0.528 mm 擦边，0 自相交！）+ 顶面 12 点指针刻槽
    cuts_slits = [
        make_box(-7.5, -2.4, -0.62, 0.62, z0 + 1.0, z0 + 11.5),
        make_box(2.4, 7.5, -0.62, 0.62, z0 + 1.0, z0 + 11.5),
        make_box(-0.62, 0.62, -7.5, -2.4, z0 + 1.0, z0 + 11.5),
        make_box(-0.62, 0.62, 2.4, 7.5, z0 + 1.0, z0 + 11.5),
        make_box(-0.7, 0.7, 5.0, r_nom - 2.0, z1 - 1.0, z1 + 1.0),
    ]
    boolean_batch(obj, cuts_slits, operation="DIFFERENCE")

    # 顶面朝下贴热床 Z=0 打印
    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


# =============================================================================
# P00 4 合 1 公差试块（15 分钟验证：外耳 M4 DIN985 螺母槽 / P05 旋扣 / 侧窗 Ø24 螺母 / DC5525 S 弯槽）
# =============================================================================

def build_p00_fit_test_coupons(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    4 合 1 实打前公差校准小样（单盘约 15 分钟、~18 g PETG，与主模型共用 params.json 精确公差与同向打印姿态）：
      1. 左下 (x=-28, y=-22): 外耳 DIN985 M4 径向插入螺母槽（7.3×5.4 mm + 0.1 mm 防掉凸点 + 3.2 mm 顶板 + 0.20 mm 牺牲膜）
      2. 右下 (x=+28, y=-22): P04 旋扣 L 槽段 + 独立可插拔 P05 卡耳插销钥匙（真实试插松紧！）
      3. 左上 (x=-28, y=+22): 侧窗精确 6.0 mm 承力板 + Ø6.7 闭合 M6 孔 + 2 mm 44° 导锥
      4. 右上 (x=+28, y=+22): 倒放贴床 DC5525 朝上 S 弯压线槽样段（槽口 5.4 mm 贴热床 Z=0，与 P04 100% 同打印姿态！）
    """
    hs = params["housing"]
    fg = params["fairing_and_grille"]

    # 独立联排底座托架（非共面叠加 + 统一齐平底面 Z=0，0 自相交！）
    obj = bm_to_object(make_box(-46.0, 2.0, -34.0, 34.0, 0.0, 2.0), "P00_fit_test_coupons", col)

    # 试块 1（左下）：外耳 DIN985 M4 螺母槽 (20×18×12.6 mm)
    c1 = make_box(-44.0, -24.0, -32.0, -14.0, 1.4, 13.5)
    # 试块 2（右下）：P04 旋扣槽段 (26×16×14.5 mm)
    c2 = make_box(10.0, 36.0, -32.0, -16.0, -0.3, 14.5)
    # 试块 3（左上）：侧窗精确 6.0 mm 承力板（z=0..6.0 实厚 6.0 mm，与 P02 100% 一致！）
    c3 = make_box(-44.0, -6.0, 10.0, 32.0, 1.4, 6.0)
    # 试块 4（右上）：倒放贴床 DC5525 压线槽样段（z=0..11.0，槽口贴热床 Z=0 与 P04 100% 同姿态！）
    c4 = make_box(6.0, 46.0, 12.0, 32.0, -0.3, 11.0)
    # 细连桥仅连接试块 1/2/3 与试块 4 边缘（z=-0.2..1.7 严格避开 Z=0 与 Z=2.0 共面！）
    bridge_2 = make_box(0.5, 11.5, -26.0, -22.0, -0.2, 1.7)
    bridge_4 = make_box(0.5, 7.5, 13.0, 16.0, -0.2, 1.7)
    boolean_batch(obj, [c1, c2, c3, c4], operation="UNION")
    boolean_batch(obj, [bridge_2, bridge_4], operation="UNION")
    # 底部 Z=0 净切齐平
    apply_boolean(obj, bm_to_object(make_box(-55.0, 55.0, -45.0, 45.0, -2.0, 0.0), "_tmp_p00_z0"), operation="DIFFERENCE", remove_tool=True)

    cuts_1 = []
    cuts_2 = []
    # 试块 1 挖槽：宽 7.3 × 高 5.4 mm 径向槽 + 0.1 mm 凸点 + Ø4.4 M4 孔（3.2 mm 顶板 + 0.20 mm 牺牲膜）
    sw = float(hs["outer_ear_nut_slot_w"])
    sh = float(hs["outer_ear_nut_slot_h"])
    nib = float(hs["outer_ear_nut_nib_mm"])
    z_s0 = 13.5 - float(hs["outer_ear_p02_roof_t"]) - sh
    z_s1 = z_s0 + sh
    np1 = [
        (-38.3, -23.0 - 0.5 * sw), (-28.0, -23.0 - 0.5 * sw),
        (-26.8, -23.0 - (0.5 * sw - nib)), (-25.8, -23.0 - (0.5 * sw - nib)),
        (-25.0, -23.0 - 0.5 * sw), (-22.0, -23.0 - 0.5 * sw),
        (-22.0, -23.0 + 0.5 * sw), (-25.0, -23.0 + 0.5 * sw),
        (-25.8, -23.0 + (0.5 * sw - nib)), (-26.8, -23.0 + (0.5 * sw - nib)),
        (-28.0, -23.0 + 0.5 * sw), (-38.3, -23.0 + 0.5 * sw),
    ]
    cuts_1.append(make_prism_from_polygon_xy(np1, z_s0, z_s1))
    cuts_2.append(make_cylinder(2.2, z_s1 + 0.20, 15.0, segments=28, center_xy=(-34.0, -23.0)))
    cuts_2.append(make_cylinder(2.5, -1.0, z_s0 + 0.3, segments=28, center_xy=(-34.0, -23.0)))

    # 试块 2 挖槽：P04 旋扣 L 槽样段（2.5 mm 径向深 × 6.2 mm 高，42° 自支撑顶坡）
    cuts_1.append(make_box(14.0, 23.0, -33.0, -29.5, 4.5, 16.0))
    tan42 = math.tan(math.radians(42.0))
    l_yz = [(-33.0, 4.5), (-29.5, 4.5), (-29.5, 9.0), (-33.0, 9.0 + 3.5 / tan42)]
    bm_l2 = bmesh.new()
    lr0 = [bm_l2.verts.new((14.0, y, z)) for y, z in l_yz]
    lr1 = [bm_l2.verts.new((34.0, y, z)) for y, z in l_yz]
    for i in range(4):
        j = (i + 1) % 4
        bm_l2.faces.new([lr0[i], lr0[j], lr1[j], lr1[i]])
    bm_l2.faces.new(list(reversed(lr0)))
    bm_l2.faces.new(lr1)
    bmesh.ops.recalc_face_normals(bm_l2, faces=bm_l2.faces[:])
    cuts_2.append(bm_l2)

    # 试块 3 挖孔：闭合 Ø6.7 M6 孔 + 2 mm 44° 导锥（精确 6.0 mm 板厚！）
    bm_c3 = make_revolve([
        (0.0, -1.0), (5.28, -1.0), (5.28, 0.0), (3.35, 2.0), (3.35, 8.0), (0.0, 8.0),
    ], segments=32)
    bmesh.ops.translate(bm_c3, verts=bm_c3.verts[:], vec=(-25.0, 21.0, 0.0))
    cuts_1.append(bm_c3)

    # 试块 4 挖槽：倒放贴床 DC5525 S 弯压线槽样段（Z=0 槽口 5.4 mm -> Z=1.2 扩至 6.5 mm -> Z=7.0 顶桥，与 P04 100% 同方向！）
    ch_w = float(fg["dc5525_channel_w"])
    ch_m = float(fg["dc5525_channel_mouth_w"])
    ch_d = float(fg["dc5525_channel_depth"])
    c4_rings = []
    for ix in range(25):
        xv = 5.0 + 42.0 * (ix / 24.0)
        u = max(0.0, min(1.0, (xv - 8.0) / 36.0))
        yc = 22.0 + 3.0 * math.sin(2.0 * math.pi * u) * (0.5 * (1.0 - math.cos(2.0 * math.pi * u)))
        c4_rings.append([
            (xv, yc - 0.5 * ch_m, -1.0),
            (xv, yc + 0.5 * ch_m, -1.0),
            (xv, yc + 0.5 * ch_m, 0.2),
            (xv, yc + 0.5 * ch_w, 1.2),
            (xv, yc + 0.5 * ch_w, ch_d),
            (xv, yc - 0.5 * ch_w, ch_d),
            (xv, yc - 0.5 * ch_w, 1.2),
            (xv, yc - 0.5 * ch_m, 0.2),
        ])
    cuts_1.append(make_loft_closed(c4_rings, cap_start=True, cap_end=True))

    boolean_batch(obj, cuts_1, operation="DIFFERENCE")
    boolean_batch(obj, cuts_2, operation="DIFFERENCE")

    # 独立可插拔 P05 旋扣卡耳配对测试钥匙（位于 x=40..48, y=-32..-14，卡耳底面贴床 Z=0 零悬垂，直接并入单 STL 同盘打印！）
    key_obj = bm_to_object(make_box(40.0, 48.0, -32.0, -14.0, 0.0, 12.0), "_tmp_p00_key")
    key_lug_xz = [
        (41.2, 0.0),
        (37.5, 0.0),            # 贴床 Z=0（0° 悬垂！），伸出 2.5 mm (r_lug_out - r_sink_out = 50.6 - 48.1)
        (37.5, 2.4),            # 2.4 mm 直段（与 P05 真实卡耳一致）
        (41.2, 2.4 + 3.7 / tan42),  # 42° 自支撑顶坡!
    ]
    bm_kl = bmesh.new()
    kr0 = [bm_kl.verts.new((x, -26.5, z)) for x, z in key_lug_xz]
    kr1 = [bm_kl.verts.new((x, -19.5, z)) for x, z in key_lug_xz]
    for i in range(4):
        j = (i + 1) % 4
        bm_kl.faces.new([kr0[i], kr0[j], kr1[j], kr1[i]])
    bm_kl.faces.new(list(reversed(kr0)))
    bm_kl.faces.new(kr1)
    bmesh.ops.recalc_face_normals(bm_kl, faces=bm_kl.faces[:])
    apply_boolean(key_obj, bm_to_object(bm_kl, "_tmp_p00_kl"), operation="UNION", remove_tool=True)
    # 以无交集独立壳体形式合入 P00 STL（与 P06_rod_sleeve_split_pair 相同，避免布尔合并两个不相交实体！）
    bm_comb = bmesh.new()
    bm_comb.from_mesh(obj.data)
    bm_comb.from_mesh(key_obj.data)
    bm_comb.to_mesh(obj.data)
    bm_comb.free()
    obj.data.update()
    km = key_obj.data
    bpy.data.objects.remove(key_obj, do_unlink=True)
    bpy.data.meshes.remove(km, do_unlink=True)

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# 非打印装配参考体（碰撞检测、工具扫掠验证与渲染）
# =============================================================================

def build_ref_filter(params: dict, d: dict, col) -> bpy.types.Object:
    flt = params["filter"]
    seal = params["seal"]
    z0 = d["z_filter_bot"]
    z1 = d["z_filter_top"]
    r_od = flt["od"] * 0.5
    r_in = flt["inner_media_id"] * 0.5
    r_hole = flt["top_hole_d"] * 0.5
    cap_h = flt["cap_bottom_h"]
    sp_h = flt["sponge_t"] - seal["compress_mm"]
    z_cap_top = z1 - sp_h

    profile = [
        (0.0, z0), (r_od, z0), (r_od, z_cap_top),
        (flt["sponge_ro"], z_cap_top), (flt["sponge_ro"], z1),
        (flt["sponge_ri"], z1), (flt["sponge_ri"], z_cap_top),
        (r_hole, z_cap_top), (r_hole, z_cap_top - 8.0),
        (r_in, z_cap_top - 8.0), (r_in, z0 + cap_h), (0.0, z0 + cap_h),
    ]
    return bm_to_object(make_revolve(profile, segments=96), "REF_filter", col)


def build_ref_fan(params: dict, d: dict, col) -> bpy.types.Object:
    fan = params["fan"]
    ch = params["chamber"]
    r_tip = fan["d2"] * 0.5
    r_lip_in = fan["lip_id"] * 0.5
    r_lip_out = fan["lip_od"] * 0.5
    z_lip = ch["impeller_lip_z"]
    z_b0 = ch["blade_exit_z_min"]
    z_b1 = ch["blade_exit_z_max"]
    z_bp = ch["backplate_z"]
    z_mf = ch["motor_flange_z"]
    fan_tag = str(fan["model"]).split("-")[0]

    hub_prof = [
        (0.0, 21.0), (37.0, 21.0), (37.0, z_b1),
        (r_tip, z_b1), (r_tip, z_bp), (37.0, z_bp),
        (37.0, z_mf), (0.0, z_mf),
    ]
    obj = bm_to_object(make_revolve(hub_prof, segments=72), f"REF_fan_{fan_tag}", col)

    shroud_prof = [
        (r_lip_in, z_lip), (r_lip_out, z_lip), (r_lip_out, z_lip + 9.0),
        (r_tip, z_b0 - 2.0), (r_tip, z_b0),
        (r_lip_in + 2.0, z_lip + 9.0), (r_lip_in, z_lip + 8.0),
    ]
    apply_boolean(obj, bm_to_object(make_revolve(shroud_prof, segments=72), "_tmp_fan_shroud"), operation="UNION", remove_tool=True)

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

    r_pcd = fan["pcd"] * 0.5
    fan_m4_holes = [
        make_cylinder(2.15, z_mf - fan["thread_depth"], z_mf + 1.0, segments=20,
                      center_xy=(r_pcd * math.cos(math.radians(45.0 + k * 90.0)), r_pcd * math.sin(math.radians(45.0 + k * 90.0))))
        for k in range(4)
    ]
    boolean_batch(obj, fan_m4_holes, operation="DIFFERENCE")

    # 电机 4 线出线护套直入 P04 10×8 出线槽并上穿 Ø32 中心吊管
    boot_pts = [
        (-28.0, 0.0, z_bp + 3.0),
        (-34.5, 0.0, z_bp + 3.0),
        (-34.5, 0.0, z_mf + 2.5),
        (-25.5, 0.0, z_mf + 5.2),
        (-10.5, 0.0, z_mf + 10.0),
        (-10.5, 0.0, d["z_grille_top"] - 2.0),
    ]
    apply_boolean(obj, bm_to_object(_sweep_circular_tube(boot_pts, radius=2.2, segs=12), "_tmp_fan_boot"), operation="UNION", remove_tool=True)
    return obj


def build_ref_rods_m6(params: dict, d: dict, col) -> bpy.types.Object:
    """3× M6×300 不锈钢通丝杆 + P01 实心底台侧槽内 DIN 985 M6 尼龙防松螺母 + P02 侧窗内 M6 平垫与 DIN 467 Ø24×6 mm 薄滚花手拧螺母。"""
    pc = params["posts_and_clamping"]
    hw = params["hardware"]
    r_post = float(pc["r"])
    z0 = d["z_rod_bot"]                             # -314.42 (顶死在 P01 实心底台!)
    z1 = d["z_rod_top"]                             # -14.42
    z_lp_top = d["z_load_plate_top"]                # -22.50
    knurl_r = float(pc["knurled_nut_od"]) * 0.5     # 12.0 (Ø24)
    knurl_h = float(pc["knurled_nut_max_h"])        # 6.0 (薄型 DIN 467 / GB/T 807)

    combined = bmesh.new()
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_post * math.cos(ang), r_post * math.sin(ang)
        parts = [make_cylinder(3.0, z0 + 0.05, z1, segments=24, center_xy=(cx, cy))]
        # P01 侧槽内 DIN 985 M6 尼龙防松螺母（10.0 AF × 6.0 mm，对边平行侧槽 ±Y 墙防转！）
        r_hex = hw["m6_nut_af"] / math.sqrt(3.0)
        h_pts = [(r_hex * math.cos(math.radians(ang_deg + k * 60.0)),
                  r_hex * math.sin(math.radians(ang_deg + k * 60.0))) for k in range(6)]
        bm_h = make_prism_from_polygon_xy(h_pts, z0 + 0.15, z0 + 6.15)
        bmesh.ops.translate(bm_h, verts=bm_h.verts[:], vec=(cx, cy, 0.0))
        parts.append(bm_h)
        # 侧窗承力板上 M6 DIN 125 平垫（Ø12×1.6 mm）+ DIN 467 Ø24×6.0 mm 薄型滚花手拧螺母
        parts.append(make_cylinder(6.0, z_lp_top + 0.05, z_lp_top + 1.65, segments=24, center_xy=(cx, cy)))
        parts.append(make_cylinder(knurl_r, z_lp_top + 1.65, z_lp_top + 1.65 + knurl_h, segments=36, center_xy=(cx, cy)))

        for p_bm in parts:
            tmp_m = bpy.data.meshes.new("_tmp_rod_part")
            p_bm.to_mesh(tmp_m)
            p_bm.free()
            combined.from_mesh(tmp_m)
            bpy.data.meshes.remove(tmp_m)

    return bm_to_object(combined, "REF_rods_M6", col)


def build_ref_fasteners_m4x16(params: dict, d: dict, col) -> bpy.types.Object:
    """全机唯一螺丝规格参考体：12× M4×16 十字三组合螺丝（4 颗电机 + 8 颗外耳）+ 8× DIN985 M4 尼龙螺母。"""
    fan = params["fan"]
    hs = params["housing"]
    fg = params["fairing_and_grille"]

    z_mot = d["z_motor_face"]                       # 76.5
    z_mot_seat = d["z_motor_seat"]                  # 86.9
    z_joint = d["z_p02_joint"]                      # 133.0
    ear_t = float(hs["outer_ear_p04_t"])            # 4.5
    r_bolt = float(hs["outer_ear_bolt_r"])          # 129.0
    z_slot_top = z_joint - float(hs["outer_ear_p02_roof_t"])  # 129.4

    fasteners: List[bmesh.types.BMesh] = []
    # 1. 电机 4× M4×16 十字三组合螺丝（垫片叠厚 1.8 mm -> 旋入电机 3.8 mm < 6.0 mm；漏垫片也仅 5.6 < 6.0！）
    r_pcd = float(fan["pcd"]) * 0.5
    for k in range(4):
        a = math.radians(45.0 + k * 90.0)
        cx, cy = r_pcd * math.cos(a), r_pcd * math.sin(a)
        fasteners.append(make_cylinder(4.5, z_mot_seat + 0.05, z_mot_seat + 1.85, segments=20, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(3.5, z_mot_seat + 1.85, z_mot_seat + 4.95, segments=18, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(2.0, z_mot_seat + 1.85 - 16.0, z_mot_seat + 1.85, segments=16, center_xy=(cx, cy)))

    # 2. 外耳 8× M4×16 十字三组合螺丝 + 8× DIN 985 M4 尼龙防松螺母（总叠层 15.0 mm，露头 1.0 mm）
    for ang_deg in d["outer_ear_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(a), r_bolt * math.sin(a)
        z_seat_ear = z_joint + ear_t                # 137.5
        fasteners.append(make_cylinder(4.5, z_seat_ear + 0.05, z_seat_ear + 1.95, segments=20, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(3.5, z_seat_ear + 1.95, z_seat_ear + 5.05, segments=18, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(2.0, z_seat_ear + 1.95 - 16.0, z_seat_ear + 1.95, segments=16, center_xy=(cx, cy)))
        # DIN 985 M4 尼龙螺母（7.0 AF × 5.0 mm，对边平行 ±Y 槽壁，宽 7.0 < 7.3 mm 径向槽！）
        r_hex = 7.0 / math.sqrt(3.0)
        h_pts = [(r_hex * math.cos(math.radians(ang_deg + k * 60.0)),
                  r_hex * math.sin(math.radians(ang_deg + k * 60.0))) for k in range(6)]
        bm_n = make_prism_from_polygon_xy(h_pts, z_slot_top - 5.1, z_slot_top - 0.1)
        bmesh.ops.translate(bm_n, verts=bm_n.verts[:], vec=(cx, cy, 0.0))
        fasteners.append(bm_n)

    comb = bmesh.new()
    for f_bm in fasteners:
        m = bpy.data.meshes.new("_tmp_m4")
        f_bm.to_mesh(m)
        f_bm.free()
        comb.from_mesh(m)
        bpy.data.meshes.remove(m)
    return bm_to_object(comb, "REF_fasteners_M4x16", col)


def build_ref_cny_fa5_pro(params: dict, d: dict, col) -> bpy.types.Object:
    """P05 内 CNY-FA5-PRO PWM 调速模块 + T18 花键电位器轴参考包络（约 60×30×20 mm，轴齿与 P07 18 齿花键孔相配）。"""
    z_top = d["z_p05_top"]                          # 235.0 (中央轴台贴床顶面)
    shaft_t = float(params["electronics_bay"]["top_shaft_wall_t"])
    z_pcb_top = z_top - shaft_t - 0.3               # 232.7
    # T18 电位器滚花轴（18 齿外径 5.96 / 谷径 5.44，与 P07 花键孔相啮合）
    n_t18 = 18
    sh_pts = []
    for i_sp in range(n_t18 * 2):
        a_sp = 2.0 * math.pi * (i_sp / (n_t18 * 2))
        r_sp = 2.96 if (i_sp % 2 == 0) else 2.72
        sh_pts.append((r_sp * math.cos(a_sp), r_sp * math.sin(a_sp)))
    parts = [
        make_cylinder(8.5, z_pcb_top - 9.0, z_pcb_top, segments=28),
        _make_star_prism_from_center(sh_pts, z_pcb_top, d["z_knob_top"] - 4.0),
        make_box(-30.0, 30.0, -15.0, 15.0, z_pcb_top - 22.0, z_pcb_top - 8.5),
    ]
    comb = bmesh.new()
    for p_bm in parts:
        m = bpy.data.meshes.new("_tmp_cny")
        p_bm.to_mesh(m)
        p_bm.free()
        comb.from_mesh(m)
        bpy.data.meshes.remove(m)
    return bm_to_object(comb, "REF_cny_fa5_pro", col)


def build_ref_dc5525_cable(params: dict, d: dict, col) -> bpy.types.Object:
    """180° S 弯 DC5525 0.75 mm² 电源母头线参考体（从机外 12 cm 压入 S 弯槽直入 P05 电控仓）。"""
    fg = params["fairing_and_grille"]
    z_c = d["z_grille_top"] - 3.8                   # 201.2 (稳坐 7 mm 深 S 弯压线槽中)
    sb_amp = float(fg["dc5525_channel_sbend_amp"])
    pts = [(-145.0, 0.0, z_c)]
    for ix in range(25):
        xv = -124.0 + (78.0 * ix / 24.0)            # -124 -> -46
        pts.append((xv, _dc5525_sbend_y(xv, amp=sb_amp), z_c))
    pts.append((-36.0, 0.0, z_c + 2.0))
    return bm_to_object(_sweep_circular_tube(pts, radius=2.5, segs=12), "REF_dc5525_cable", col)


# =============================================================================
# 工程材质预设（用于 .blend 展示与 Cycles 渲染）
# =============================================================================

def assign_engineering_materials(printed_objs: List[bpy.types.Object], ref_objs: List[bpy.types.Object]):
    def make_mat(name: str, rgba: Tuple[float, float, float, float], metallic: float = 0.0, roughness: float = 0.45):
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = rgba
            bsdf.inputs["Metallic"].default_value = metallic
            bsdf.inputs["Roughness"].default_value = roughness
        return mat

    mat_charcoal = make_mat("PETG_Matte_Charcoal", (0.11, 0.12, 0.14, 1.0), 0.0, 0.50)
    mat_slate = make_mat("PETG_Slate_Gray", (0.22, 0.24, 0.27, 1.0), 0.0, 0.46)
    mat_warm = make_mat("PETG_Warm_Gray", (0.72, 0.69, 0.64, 1.0), 0.0, 0.36)
    mat_amber = make_mat("PETG_Braun_Amber", (0.80, 0.42, 0.12, 1.0), 0.0, 0.34)
    mat_sleeve = make_mat("PETG_Graphite_Sleeve", (0.16, 0.17, 0.20, 1.0), 0.0, 0.44)
    mat_purple = make_mat("Mi_Purple_HEPA_Filter", (0.30, 0.14, 0.46, 1.0), 0.0, 0.68)
    mat_fan = make_mat("Fan_FLH175P_Brushed_Steel", (0.58, 0.62, 0.68, 1.0), 0.82, 0.28)
    mat_steel = make_mat("SS304_Hardware", (0.80, 0.82, 0.85, 1.0), 0.92, 0.20)
    mat_pcb = make_mat("CNY_FA5_PRO_PCB", (0.08, 0.36, 0.22, 1.0), 0.10, 0.42)
    mat_cable = make_mat("DC5525_PVC_Black", (0.05, 0.05, 0.06, 1.0), 0.0, 0.60)

    for obj in printed_objs:
        n = obj.name
        if n.startswith("P01") or n.startswith("P02"):
            mat = mat_charcoal
        elif n.startswith("P04"):
            mat = mat_slate
        elif n.startswith("P05"):
            mat = mat_warm
        elif n.startswith("P06"):
            mat = mat_sleeve
        elif n.startswith("P07"):
            mat = mat_amber
        else:
            mat = mat_warm
        obj.data.materials.clear()
        obj.data.materials.append(mat)

    for obj in ref_objs:
        n = obj.name
        if "filter" in n:
            mat = mat_purple
        elif "fan" in n:
            mat = mat_fan
        elif "cny" in n:
            mat = mat_pcb
        elif "cable" in n:
            mat = mat_cable
        else:
            mat = mat_steel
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
    print(
        f"[generate_purifier v6.0] Blender {bpy.app.version_string} | solver={solver} | "
        f"filter_h={params['filter']['h']} mm | sha256={params_sha256[:12]}"
    )

    col_print = get_or_create_collection("Printed_Parts")
    col_alt = get_or_create_collection("Optional_Helper_Parts")
    col_ref = get_or_create_collection("Reference_Components")

    p01, tf_p01 = build_p01_base(params, d, col_print)
    p02, tf_p02 = build_p02_body_guard_vanes(params, d, col_print)
    p04, tf_p04 = build_p04_hub_grille(params, d, col_print)
    p05, tf_p05 = build_p05_pod_lid(params, d, col_print)
    p06, p06_all, tf_p06 = build_p06_rod_sleeves(params, d, col_print)
    p06_split, tf_p06_split = build_p06_rod_sleeve_split_pair(params, d, col_alt)
    p07, tf_p07 = build_p07_limit_knob(params, d, col_print)
    p00, tf_p00 = build_p00_fit_test_coupons(params, d, col_alt)

    for helper_o in (p06_split, p00):
        helper_o.hide_viewport = True
        helper_o.hide_render = True

    ref_filter = build_ref_filter(params, d, col_ref)
    ref_fan = build_ref_fan(params, d, col_ref)
    ref_rods = build_ref_rods_m6(params, d, col_ref)
    ref_m4 = build_ref_fasteners_m4x16(params, d, col_ref)
    ref_cny = build_ref_cny_fa5_pro(params, d, col_ref)
    ref_cable = build_ref_dc5525_cable(params, d, col_ref)

    all_printed_objs = [p01, p02, p04, p05, *p06_all, p06_split, p07, p00]
    ref_objs = [ref_filter, ref_fan, ref_rods, ref_m4, ref_cny, ref_cable]
    assign_engineering_materials(all_printed_objs, ref_objs)

    export_specs = [
        ("P01_base", p01, tf_p01, 1, "PETG", "底面贴床 Z=0（三叶蛛形通孔防翘边 + 50/67mm 丝杆凸台 + 实底侧槽 DIN985 M6 防转，0 支撑）"),
        ("P02_body_guard_vanes", p02, tf_p02, 1, "PETG", "密封面贴床 Z=0（3×90° 底部 44° 拱形减重防翘边 + 一体倒角护栅 + r=119 直壁 + 15 导叶 + 3 侧窗 + 8 外耳，0 支撑）"),
        ("P04_hub_grille", p04, tf_p04, 1, "PETG", "倒放格栅顶面贴床 Z=0（r=119.3 顺流台阶 + 深锚 8 外耳 + 全高 ±12° 支板 + OD86 直筒 + 10.2 电机板 + S 弯压线槽，0 支撑）"),
        ("P05_pod_lid", p05, tf_p05, 1, "PETG", "顶面贴床 Z=0（0/110/235° 旋扣 + 55° 底部自由悬臂锁舌 + 贴床 0%/19-51%/85% 刻度 + 可掰断 85% 限位柱，0 支撑）"),
        ("P06_rod_sleeve", p06, tf_p06, 3, "PETG", "一体细长版（Ø16/Ø6.8×243.42 mm，需 8 mm 外裙边；A1 移动床推荐优先打两段式 P06_split_pair 防倒件）"),
        ("P07_limit_knob", p07, tf_p07, 1, "PETG", "顶面贴床 Z=0（Ø36×18 机械限位旋钮 + 18 齿 T18 防滑花键孔 + 4 瓣弹性夹头）"),
        ("P06_rod_sleeve_split_pair", p06_split, tf_p06_split, 0, "PETG", "A1 移动床默认推荐：两段 44° 阶梯插接柱套（单段 126.7 mm 防细高倒件，丝杆穿芯压紧后刚度无损）"),
        ("P00_fit_test_coupons", p00, tf_p00, 0, "PETG", "打大件前先打：15 分钟 4 合 1 公差试块（同深外耳槽/旋扣+贴床钥匙/6mm 侧窗板/倒放压线槽）"),
    ]

    for stem, obj, tf, qty, mat_name, orient_desc in export_specs:
        obj["print_matrix_flat"] = [float(v) for row in tf for v in row]
        obj["print_qty"] = qty
        obj["print_material"] = mat_name
        obj["print_orientation"] = orient_desc

    os.makedirs(out_dir, exist_ok=True)
    valid_stls = {f"{stem}.stl" for stem, *_ in export_specs}
    for old_f in Path(out_dir).glob("*.stl"):
        if old_f.name not in valid_stls:
            old_f.unlink()

    repo_root = Path(__file__).resolve().parent.parent
    try:
        rel_params_path = str(Path(params_path).resolve().relative_to(repo_root))
    except ValueError:
        rel_params_path = "config/params.json"

    manifest = {
        "project": params["project"],
        "schema_version": params.get("schema_version", "6.0.0"),
        "params_path": rel_params_path,
        "params_sha256": params_sha256,
        "filter_h_mm": params["filter"]["h"],
        "blender_version": bpy.app.version_string,
        "boolean_solver": solver,
        "core_printable_parts_count": 6,
        "core_total_prints_count": 8,
        "assembly_datums_mm": {
            "z_seal": d["z_seal"],
            "z_nozzle_top": d["z_nozzle_top"],
            "z_p01_bot": round(d["z_p01_bot"], 2),
            "z_p01_boss_top": round(d["z_p01_boss_top"], 2),
            "p01_total_h": round(d["p01_total_h"], 2),
            "z_p02_joint": d["z_p02_joint"],
            "p02_total_h": round(d["p02_total_h"], 2),
            "z_motor_face": d["z_motor_face"],
            "z_motor_seat": d["z_motor_seat"],
            "z_grille_top": d["z_grille_top"],
            "p04_total_h": round(d["p04_total_h"], 2),
            "z_p05_top": d["z_p05_top"],
            "z_knob_top": d["z_knob_top"],
            "sleeve_len_mm": round(d["sleeve_len_mm"], 2),
            "rod_len_mm": d["rod_len_mm"],
            "z_rod_bot": round(d["z_rod_bot"], 2),
            "z_rod_top": round(d["z_rod_top"], 2),
            "total_height_to_p05": round(d["total_height_to_p05"], 2),
            "total_height_to_knob": round(d["total_height_to_knob"], 2),
        },
        "parts": {},
    }

    for stem, obj, tf, qty, mat_name, orient_desc in export_specs:
        stl_path = os.path.join(out_dir, f"{stem}.stl")
        stl_info = export_object_stl_binary(obj, stl_path, transform=tf)
        try:
            stl_info["filepath"] = str(Path(stl_path).resolve().relative_to(repo_root))
        except ValueError:
            pass
        topo = check_mesh_topology(obj.data, check_self_intersection=False)
        manifest["parts"][stem] = {
            "qty": qty,
            "optional_helper": qty == 0,
            "material": mat_name,
            "orientation": orient_desc,
            **stl_info,
            "topology_quick": topo,
        }
        print(
            f"  [STL] {stem}.stl | bbox={stl_info['bbox_size_mm']} mm | "
            f"tris={stl_info['triangles']} | watertight={topo['is_watertight']} | "
            f"vol={topo['volume_mm3']/1000.0:.1f} cm^3"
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
    p = argparse.ArgumentParser(description="Parametric DIY Air Purifier v6.0 CAD Generator")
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
