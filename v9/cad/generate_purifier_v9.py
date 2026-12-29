#!/usr/bin/env python3
"""
v9.1 Apex Flawless（终极无瑕版 · Apex-Top Monocoque v9.1.0）全套参数化 3D CAD 建模脚本（Blender 5.3.x bpy / bmesh）。

严格单源驱动：全部几何尺寸、0.6 mm 喷嘴整数倍壁厚（1.24 / 1.86 / 2.48 / 3.72 mm）与 v9.1 9 项精修规范
完全读取自 v9/config/params_v9.json，严格隔离于 v9/，绝不触碰 v6/v7/v8 任何文件。
支持 --only-p05 参数，改 params_v9.json 顶层 XY-KPWM 开孔参数即可秒级重出精确 P05 并无损同步 manifest_v9.json！

输出全套二进制 STL（v9/stl/h293/）：
  1. P01_spider_hub_v9.stl         : 零蜘蛛脚 Ø222 纯净投影开放双环星环底座（中央 Ø137 敞开嵌套 P05 + 3 处 Ø134.2 配重盘定位止挡；外环下方 r_foot=100.0 直接设 6× Ø20.6×1.0 脚垫定位窝，外缘 r=111.0 100% 藏回 Ø222 机身内；3 座 r=107.5 OD13.6 矮柱台留 +0.70 mm 滤芯净隙；180° 贴地出线槽）
  2. P02_drum_v9.stl               : Ø222×105.5 mm 零外耳静音光筒（1.86 mm 精确 3 线主筒 + 43° 瓷碗 + 10 环 8 辐防手指护栅 + z=75.5 处 3.2×0.6 mm 闭孔 EVA/硅胶软垫槽 + 7.0 mm 深迷宫止口 + 6 组 43° 锥面 0.65 mm 软垫压实旋卡 L 槽 + 1× 171.5° 防退 M4）
  3. P04_monocoque_v9.stl          : Ø222×54.5 mm 倒放 0 支撑 0 封膜零悬臂单壳（2.48 mm 4 线刚性外环 + 贴床缸口 0.5×44° 防象脚倒角 + 11 片 0.0° 纯径向 44° 刀口静子 [参数化预留 stator_inlet_bend_deg] + 180° 主梁内置 7.5×6.87 mm 44° 尖拱空心暗线管 [顶面 0 外露黑线！] + Ø106 顶仓 1.4 mm 槽后实壁 2.00 ≥ 1.60 mm + 4 座 44.5° 无膜牛腿 + 180° 同心拱顶护套腔外壁 ≥ 2.65 mm）
  4. P05_pod_lid_kpwm_v9.stl       : Ø106×27.0 mm 齐平一体化参数化 XY-KPWM 旋扣顶盖（方案 A 72.6×39.8 + 14.0×76.0 R0.8 × 1.90 mm 整层 + 153°..187° 豁口 + 29°..58° 贴床悬臂锁舌；同步导出纯旋钮兼容版）
  5. P06_flat_std_v9.stl           : 整根 0 接缝 0.0 m 悬垂卧打立柱（×2，L=265.42 mm，45° 对角导出 ≤ 196 mm）
  6. P06_flat_wire_v9.stl          : 180° 后背整根 0 接缝上下叠放卧打理线柱（×1，底部新增对称 2.6×0.7 mm 抗翘平衡槽，配合 3MF 5 mm brim 防香蕉翘）
  7. P06_filter_shims_v91.stl      : 滤芯高度微调垫圈套组（0.5 mm ×3 + 1.0 mm ×3，套 M6 丝杆，解决副厂滤芯 ±1 mm 高度差防旁漏）
  8. P00_bayonet_ring_p02_v91.stl / P00_bayonet_ring_p04_v91.stl / P00_bayonet_ring_test_v91.stl : 全直径 Ø222 旋卡实测环对（分盘直打 + 合并环对参考）
  9. P00_kpwm_3thick_test_v91.stl  : 三厚度 XY-KPWM 卡扣实测卡板（1.60 / 1.90 / 2.20 mm 三档厚 + 方案 A 精确工字孔）
 10. P00_fit_test_v9.stl           : v9.1 精简公差试块（M4 六角兜 + 卧打水滴 M6 + 朝上 C 槽 + P02/P04 单爪 0.65 mm 旋卡对扣 + P05 1.40 mm 旋扣试块）
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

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
    boolean_batch,
    check_mesh_topology,
    clear_scene,
    compute_assembly_datums_v9,
    compute_sculpted_bowl_curves_v8,
    export_object_stl_binary,
    get_boolean_solver,
    get_or_create_collection,
    load_params_v9,
    make_bayonet_helical_groove_cutout_v9,
    make_box,
    make_c_channel_cutout_along_path,
    make_c_spine_solid_along_path,
    make_concentric_arch_boot_pocket_v9,
    make_cylinder,
    make_inverted_arch_conduit_along_x,
    make_loft_closed,
    make_print_transform,
    make_prism_from_polygon_xy,
    make_revolve,
    make_rounded_rect_prism,
    make_semi_closed_hex_nut_pocket_v7,
    make_truncated_teardrop_bore_along_x,
    make_upward_c_slot_along_x,
)


# =============================================================================
# 共用几何辅助函数
# =============================================================================

def _make_rounded_ear_polygon_xy(r_inner_embed: float, r_bolt: float, ear_r: float, n_arc: int = 16) -> List[Tuple[float, float]]:
    """沿 +X 伸出的流线半圆外耳 2D 轮廓。"""
    pts: List[Tuple[float, float]] = [(r_inner_embed, -ear_r)]
    for i in range(n_arc + 1):
        a = -0.5 * math.pi + math.pi * (i / n_arc)
        pts.append((r_bolt + ear_r * math.cos(a), ear_r * math.sin(a)))
    pts.append((r_inner_embed, ear_r))
    return pts


def _sweep_circular_tube(pts_xyz: Sequence[Tuple[float, float, float]], radius: float, segs: int = 12) -> bmesh.types.BMesh:
    """沿空间折线扫掠封闭圆管（用于创泽硬橡胶护套与 DC5525 隐蔽走线参考体）。"""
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


def _dc5525_sbend_y_v9(x: float, amp: float = 0.0) -> float:
    """v9.1 已废弃顶面敞口 S 弯槽，改用 180° 主梁内置空心直暗线管（y≡0）；保留函数名兼容旧引用。"""
    return 0.0


def _combine_disjoint_bms(bms: Sequence[bmesh.types.BMesh], name: str, col) -> bpy.types.Object:
    """将多个互不重叠的封闭 bmesh 合并为单个对象（无布尔，用于 6 合 1 试块等）。"""
    comb = bmesh.new()
    for part_bm in bms:
        tmp_m = bpy.data.meshes.new("_tmp_comb9")
        bmesh.ops.recalc_face_normals(part_bm, faces=part_bm.faces[:])
        part_bm.to_mesh(tmp_m)
        part_bm.free()
        comb.from_mesh(tmp_m)
        bpy.data.meshes.remove(tmp_m)
    return bm_to_object(comb, name, col)


def _p06_std_outer_yz_profile(w: float, h: float, flat_w: float, bevel_deg: float = 44.0) -> List[Tuple[float, float]]:
    """
    P06_flat_std_v9 卧打外廓截面 (y, z)（z=0 贴床，+z 朝上打印）：
      - 底平宽 flat_w (6.0)，两侧 44° 倒角展宽至 w (10.6)，上方再 44° 收至顶面 z=h (10.3)。
      - 严格保证贴床 0 悬垂，且装配时底平背朝外呈哑光建筑柱面、开口朝内隐于滤芯。
    """
    hw = 0.5 * w
    hf = 0.5 * flat_w
    dv_bot = (hw - hf) / math.tan(math.radians(bevel_deg))
    # 顶面宽度留足口部两侧各 >= 1.5 mm 唇宽（mouth=4.60 -> 顶宽至少 7.6 mm）
    ht = max(0.5 * flat_w + 1.0, hw - 1.5)
    dv_top = (hw - ht) / math.tan(math.radians(bevel_deg))
    return [
        (-hf, 0.0),
        (+hf, 0.0),
        (+hw, dv_bot),
        (+hw, h - dv_top),
        (+ht, h),
        (-ht, h),
        (-hw, h - dv_top),
        (-hw, dv_bot),
    ]


# =============================================================================
# 1. P01_spider_hub_v9（零蜘蛛脚 Ø222 纯净投影开放双环星环底座 + 6× r=100 脚垫窝 + 3× 配重定位止挡）
# =============================================================================

def build_p01_spider_hub_v9(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    base = params["base_p01"]
    pc = params["posts_and_clamping"]
    hs = params["housing"]

    z0 = d["z_p01_bot"]                                     # -324.42
    z_seat = d["z_filter_bot"]                              # -314.42 (seat_h = 10.0)
    z_boss_top = d["z_p01_boss_top"]                        # -286.42 (总高 38.0)

    # 1. 内闭环箱梁 (r=68.5..72.3, 中央 Ø137 敞开嵌套 P05 + 开放配重区!) + 外承托环 (r=97.0..102.8 + 3.5mm 滤芯定位唇)
    r_in0 = float(base["inner_ring_r_in"])                  # 68.5
    r_in1 = float(base["inner_ring_r_out"])                 # 72.3 (3.8 mm 实壁箱梁)
    r_out0 = float(base["outer_ring_r_in"])                 # 97.0
    r_out1 = float(base["outer_ring_r_out"])                # 102.8
    r_loc0 = float(base["loc_ring_r_in"])                   # 100.8
    r_loc1 = float(base["loc_ring_r_out"])                  # 102.66
    loc_top = z_seat + float(base["loc_ring_h"])            # z_seat + 3.5

    inner_prof = [
        (r_in0 + 0.4, z0), (r_in1 - 0.4, z0), (r_in1, z0 + 0.4),
        (r_in1, z_seat), (r_in0, z_seat), (r_in0, z0 + 0.4),
    ]
    outer_prof = [
        (r_out0, z0), (r_out1 - 0.5, z0), (r_out1, z0 + 0.5),
        (r_out1, z_seat), (r_loc1, z_seat), (r_loc1, loc_top),
        (r_loc0 + 0.4, loc_top), (r_loc0, loc_top - 0.4),
        (r_loc0, z_seat), (r_out0, z_seat),
    ]
    obj = bm_to_object(make_revolve(outer_prof, segments=120), "P01_spider_hub_v9", col)
    apply_boolean(obj, bm_to_object(make_revolve(inner_prof, segments=96), "_tmp_p01_in"), operation="UNION", remove_tool=True)

    # 1b. 中央 Ø137 敞开区周边 3 处极简内凸配重定位止挡（限位 Ø134 x <=18 mm 1.0-1.2 kg 铸铁配重盘不晃动，底面不封死省料！）
    cw_r_in = float(base["counterweight_stop_inscribed_d_mm"]) * 0.5  # 67.10 (Ø134.2 mm!)
    cw_arc = float(base.get("counterweight_stop_arc_deg", 16.0))
    cw_angles = [float(a) for a in base.get("counterweight_stop_angles_deg", [60.0, 180.0, 300.0])]
    cw_prof = [
        (cw_r_in + 0.40, z0),
        (r_in1 - 1.2, z0),
        (r_in1 - 1.2, z_seat),
        (cw_r_in + 0.90, z_seat),
        (cw_r_in, z_seat - 0.94),                           # 43.8° 顶部导入倒角，配重盘轻松落入
        (cw_r_in, z0 + 0.42),                               # 43.6° 贴床防象脚倒角
    ]
    cw_bms = [
        make_revolve(cw_prof, segments=10, angle_start_deg=ang_deg - 0.5 * cw_arc, angle_span_deg=cw_arc)
        for ang_deg in cw_angles
    ]
    boolean_batch(obj, cw_bms, operation="UNION")

    # 2. 9 道短力流直筋（6 脚筋 6.8 mm + 3 柱筋 8.6 mm）
    f_hw = float(base["foot_spoke_w"]) * 0.5                # 3.4
    b_hw = float(base["boss_spoke_w"]) * 0.5                # 4.3
    spoke_bms = []
    for ang_deg in d["foot_angles_deg"]:
        bm_s = make_box(r_in1 - 1.2, r_out0 + 1.5, -f_hw, f_hw, z0, z_seat)
        bmesh.ops.rotate(bm_s, verts=bm_s.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        spoke_bms.append(bm_s)
    for ang_deg in d["post_angles_deg"]:
        bm_s = make_box(r_in1 - 1.2, r_out1 - 0.3, -b_hw, b_hw, z0, z_seat)
        bmesh.ops.rotate(bm_s, verts=bm_s.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
        spoke_bms.append(bm_s)
    boolean_batch(obj, spoke_bms, operation="UNION")

    # 3. 6 处齐平 Ø222 纯净投影硅胶脚垫承托圆墩（r_foot=100.0, pad_od=22.0 -> 最外缘 r=111.00 EXACTLY 藏于 Ø222 机身内！）
    r_foot = float(base["feet_r"])                          # 100.0
    pad_boss_r = float(base.get("foot_pad_od", 22.0)) * 0.5 # 11.00 -> r_max = 111.00 mm <= 111.00!
    pad_bms = []
    for ang_deg in d["foot_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_foot * math.cos(ang), r_foot * math.sin(ang)
        pad_bms.append(make_cylinder(pad_boss_r, z0, z_seat, segments=48, center_xy=(cx, cy)))
    boolean_batch(obj, pad_bms, operation="UNION")

    # 4. 3 座立柱矮凸台（60/180/300°, r=107.5, 总高 38.0 mm, 滤芯侧严格退守 r >= 100.70 留 +0.70 mm 净隙！）
    post_r = float(pc["r"])                                 # 107.5
    boss_r_in_lim = float(pc["base_boss_od"]) * 0.5         # 6.80 -> r_min = 100.70 (+0.70 mm 滤芯净隙!)
    wire_ang_deg = float(pc["wire_post_angle_deg"])         # 180.0
    rear_slot_rot = float(base["rear_boss_m6_slot_orient_deg"])  # 90.0
    z_slot_bot = d["z_rod_bot"]                             # -309.60 (z_local = 14.82)
    slot_h = float(pc["m6_nut_slot_h"])                     # 6.35
    z_slot_top = z_slot_bot + slot_h                        # -303.25 (z_local = 21.17)
    step_h = float(pc["m6_two_step_bridge_h"])              # 0.40
    z_flat_top = z_slot_top + 2.0 * step_h + 2.2            # -300.25 (z_local = 24.17)
    gus_h = float(pc["base_boss_gusset_h"])                 # 18.0
    gus_t = float(pc["base_boss_gusset_t"])                 # 3.72

    boss_solids = []
    gusset_bms = []
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        is_rear = abs(((ang_deg - wire_ang_deg + 180.0) % 360.0) - 180.0) < 1.0

        # 主立柱墩（60/300° 采用匹配 P06_flat_std 的圆角柱；180° 采用匹配 P06_flat_wire 的三面马蹄墩，滤芯侧均严格 x_in >= -6.80！）
        if not is_rear:
            # 局部坐标 (+x=径向外, -x=滤芯侧): 内侧 x=-6.80 保证 r>=100.70，外侧+侧壁宽裕包覆 M6 槽与 P06 定位窝
            def _boss_ring_std(x_in: float, x_out: float, hy: float, bev: float, zv: float) -> List[Tuple[float, float, float]]:
                return [
                    (x_in + bev, -hy, zv), (x_out - bev, -hy, zv),
                    (x_out, -(hy - bev), zv), (x_out, +(hy - bev), zv),
                    (x_out - bev, +hy, zv), (x_in + bev, +hy, zv),
                    (x_in, +(hy - bev), zv), (x_in, -(hy - bev), zv),
                ]
            bm_b = make_loft_closed([
                _boss_ring_std(-boss_r_in_lim + 0.5, 7.6, 6.6, 1.5, z0),
                _boss_ring_std(-boss_r_in_lim, 8.0, 6.95, 1.5, z0 + 0.8),
                _boss_ring_std(-boss_r_in_lim, 8.0, 6.95, 1.5, z_flat_top),
                _boss_ring_std(-boss_r_in_lim, 6.65, 6.85, 1.6, z_flat_top + 2.0),
                _boss_ring_std(-boss_r_in_lim, 6.65, 6.85, 1.6, z_boss_top),
            ], cap_start=True, cap_end=True)
            bmesh.ops.rotate(bm_b, verts=bm_b.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            bmesh.ops.translate(bm_b, verts=bm_b.verts[:], vec=(cx, cy, 0.0))
            boss_solids.append(bm_b)
        else:
            # 180° 后立柱：在全局坐标 (-X=朝外, +X=朝滤芯) 下，+X 严格 <= -100.70，±Y 下段包 M6 侧插槽，上段宽 ±7.15 承托 P06_wire
            def _boss_ring_rear(dx_neg: float, dx_pos: float, hy: float, bev: float, zv: float) -> List[Tuple[float, float, float]]:
                return [
                    (cx - dx_neg + bev, -hy, zv), (cx + dx_pos - bev, -hy, zv),
                    (cx + dx_pos, -(hy - bev), zv), (cx + dx_pos, +(hy - bev), zv),
                    (cx + dx_pos - bev, +hy, zv), (cx - dx_neg + bev, +hy, zv),
                    (cx - dx_neg, +(hy - bev), zv), (cx - dx_neg, -(hy - bev), zv),
                ]
            bm_r = make_loft_closed([
                _boss_ring_rear(7.4, boss_r_in_lim - 0.5, 7.0, 1.2, z0),
                _boss_ring_rear(7.6, boss_r_in_lim, 7.35, 1.2, z0 + 0.8),
                _boss_ring_rear(7.6, boss_r_in_lim, 7.35, 1.2, z_flat_top),
                _boss_ring_rear(7.2, boss_r_in_lim, 7.15, 1.2, z_flat_top + 2.0),
                _boss_ring_rear(7.2, boss_r_in_lim, 7.15, 1.2, z_boss_top),
            ], cap_start=True, cap_end=True)
            boss_solids.append(bm_r)

        # 每根凸台左右两侧切向加强三角肋（严守 r >= 101.0，精炼 2.48 mm × ±8.5° × 14 mm 高，0 侵入 Ø200 滤芯且 0° 悬垂！）
        z_gus_top = min(z_boss_top - 4.0, z_seat + 14.0)
        for sgn_g in (-1.0, +1.0):
            a_root = ang_deg + sgn_g * 2.8
            a_tip = ang_deg + sgn_g * 8.8
            r_g0, r_g1 = 101.0, 101.0 + 2.48
            n_g = 5
            g_rings = []
            for ig in range(n_g + 1):
                u = ig / n_g
                ag = math.radians(a_root + (a_tip - a_root) * u)
                ca, sa = math.cos(ag), math.sin(ag)
                zv_top = z_gus_top + (z_seat + 0.5 - z_gus_top) * u
                g_rings.append([
                    (r_g0 * ca, r_g0 * sa, z_seat - 1.5),
                    (r_g1 * ca, r_g1 * sa, z_seat - 1.5),
                    (r_g1 * ca, r_g1 * sa, zv_top),
                    (r_g0 * ca, r_g0 * sa, zv_top),
                ])
            if sgn_g < 0:
                g_rings.reverse()
            gusset_bms.append(make_loft_closed(g_rings, cap_start=True, cap_end=True))

    # 180° 后柱背面竖直暗线脊梁（严格止于 z_boss_top - 2.05 = -288.47，与 P06_flat_wire 无缝对接 0 碰撞）
    c_r_center = float(base["rear_cable_bore_center_r"])    # 117.0
    c_r_out_p01 = float(base["rear_cable_spine_r_out"])     # 120.0
    spine_hw = float(hs["rear_cable_spine_w"]) * 0.5        # 5.60 (宽 11.2)
    z_p01_spine_top = z_boss_top - float(pc["sleeve_socket_depth"]) - 0.05  # -288.47
    bm_p01_spine = make_c_spine_solid_along_path(
        [(-c_r_center, 0.0, z0 + 0.8), (-c_r_center, 0.0, z_p01_spine_top)],
        [(-1.0, 0.0), (-1.0, 0.0)],
        inner_embed_dist=7.0,
        outer_dist=(c_r_out_p01 - c_r_center),
        half_width=spine_hw,
        outer_bevel=0.9,
    )
    bm_p01_spine_foot = make_loft_closed([
        [(-c_r_center + 6.5, -(spine_hw - 0.8), z0), (-(c_r_out_p01 - 0.8), -(spine_hw - 0.8), z0),
         (-(c_r_out_p01 - 0.8), +(spine_hw - 0.8), z0), (-c_r_center + 6.5, +(spine_hw - 0.8), z0)],
        [(-c_r_center + 7.0, -spine_hw, z0 + 0.85), (-c_r_out_p01, -spine_hw, z0 + 0.85),
         (-c_r_out_p01, +spine_hw, z0 + 0.85), (-c_r_center + 7.0, +spine_hw, z0 + 0.85)],
    ], cap_start=True, cap_end=True)

    for idx_b, bbm in enumerate(boss_solids):
        apply_boolean(obj, bm_to_object(bbm, f"_tmp_p01_boss_{idx_b}"), operation="UNION", remove_tool=True)
    boolean_batch(obj, gusset_bms, operation="UNION")
    apply_boolean(obj, bm_to_object(bm_p01_spine, "_tmp_p01_sp"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_p01_spine_foot, "_tmp_p01_spft"), operation="UNION", remove_tool=True)

    # 5. 减材：6× Ø20.6×1.0 环形硅胶脚垫定位窝（中心岛 Ø11.0，径向跨距 4.8 mm 0 桥接风险）+ 3× 立柱定位窝 + 3× M6 两步无膜侧槽 + 180° C 槽与贴地水平出线道
    cuts_g1, cuts_g2, cuts_g3, cuts_g4 = [], [], [], []

    foot_r_out = float(base["foot_recess_d"]) * 0.5         # 10.30 (Ø20.6 -> 外缘 r=110.3 < 111.0!)
    foot_r_in = float(base.get("foot_center_island_d", 11.0)) * 0.5  # 5.50 (Ø11.0 贴床粘贴岛!)
    foot_rec_d = float(base["foot_recess_depth"])           # 1.00
    for ang_deg in d["foot_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_foot * math.cos(ang), r_foot * math.sin(ang)
        bm_fr = make_revolve([
            (foot_r_in, z0 - 0.5),
            (foot_r_out, z0 - 0.5),
            (foot_r_out, z0 + foot_rec_d),
            (foot_r_in, z0 + foot_rec_d),
        ], segments=48)
        bmesh.ops.translate(bm_fr, verts=bm_fr.verts[:], vec=(cx, cy, 0.0))
        cuts_g1.append(bm_fr)

    socket_d = float(pc["sleeve_socket_depth"])             # 2.0
    socket_clr = float(pc["sleeve_socket_clear"])           # 0.25
    slot_hw = float(pc["m6_nut_slot_w"]) * 0.5              # 5.15
    nib_m6 = float(pc["m6_nut_nib_mm"])                     # 0.14
    r_m6_bore = 3.35

    std_w = float(pc["std_sleeve_width_mm"])                # 10.6
    std_h = float(pc["std_sleeve_height_mm"])               # 10.3
    std_flat = float(pc["std_sleeve_bed_flat_w_mm"])        # 6.0
    std_prof = _p06_std_outer_yz_profile(std_w + 2.0 * socket_clr, std_h + 2.0 * socket_clr, std_flat + 2.0 * socket_clr)
    # 转为局部 (+dx=外, dy=切向) 多边形（匹配 P06_flat_std 装配姿态！）
    std_sock_poly = [((0.5 * std_h + socket_clr) - pz, py) for py, pz in std_prof]

    wire_w = float(pc["wire_sleeve_width_mm"])              # 11.0
    wire_m6_z = float(pc["wire_sleeve_m6_center_z_print_mm"])  # 5.3

    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        is_rear = abs(((ang_deg - wire_ang_deg + 180.0) % 360.0) - 180.0) < 1.0
        slot_dir_rad = ang + (math.radians(rear_slot_rot) if is_rear else 0.0)

        if not is_rear:
            # 60/300° 精准仿形防转定位窝（四周 +0.25 mm 间隙，自动锁死卡口朝向滤芯！）
            bm_sk = make_prism_from_polygon_xy(std_sock_poly, z_boss_top - socket_d, z_boss_top + 1.5)
            bmesh.ops.rotate(bm_sk, verts=bm_sk.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
            bmesh.ops.translate(bm_sk, verts=bm_sk.verts[:], vec=(cx, cy, 0.0))
            cuts_g2.append(bm_sk)
        else:
            # 180° 三面马蹄形定位槽（向 -X 敞开容纳 P06_flat_wire 线脊，+X 留 1.30 mm 实壁，±Y 留 +0.25 mm 间隙！）
            x_sk_pos = cx + wire_m6_z + 0.20                # -107.5 + 5.50 = -102.00 (距 -100.70 留 1.30 mm 实壁!)
            hy_sk = 0.5 * wire_w + socket_clr               # 5.75
            cuts_g2.append(make_box(cx - 15.0, x_sk_pos, -hy_sk, +hy_sk, z_boss_top - socket_d, z_boss_top + 1.5))

        # M6 侧插螺母槽 + 防掉微凸 + 两步无膜正交桥 + 通孔
        m6_poly = [
            (-5.85, -slot_hw),
            (+5.85, -slot_hw),
            (+6.7, -(slot_hw - nib_m6)),
            (+7.6, -(slot_hw - nib_m6)),
            (+8.2, -slot_hw),
            (+14.0, -slot_hw),
            (+14.0, +slot_hw),
            (+8.2, +slot_hw),
            (+7.6, +(slot_hw - nib_m6)),
            (+6.7, +(slot_hw - nib_m6)),
            (+5.85, +slot_hw),
            (-5.85, +slot_hw),
        ]
        bm_ms = make_prism_from_polygon_xy(m6_poly, z_slot_bot, z_slot_top)
        bmesh.ops.rotate(bm_ms, verts=bm_ms.verts[:], matrix=Matrix.Rotation(slot_dir_rad, 3, "Z"))
        bmesh.ops.translate(bm_ms, verts=bm_ms.verts[:], vec=(cx, cy, 0.0))
        cuts_g1.append(bm_ms)

        bm_st1 = make_box(-r_m6_bore, r_m6_bore, -slot_hw, slot_hw, z_slot_top - 0.05, z_slot_top + step_h)
        bmesh.ops.rotate(bm_st1, verts=bm_st1.verts[:], matrix=Matrix.Rotation(slot_dir_rad, 3, "Z"))
        bmesh.ops.translate(bm_st1, verts=bm_st1.verts[:], vec=(cx, cy, 0.0))
        cuts_g2.append(bm_st1)

        bm_st2 = make_box(-r_m6_bore, r_m6_bore, -r_m6_bore, r_m6_bore, z_slot_top + step_h - 0.05, z_slot_top + 2.0 * step_h)
        bmesh.ops.rotate(bm_st2, verts=bm_st2.verts[:], matrix=Matrix.Rotation(slot_dir_rad, 3, "Z"))
        bmesh.ops.translate(bm_st2, verts=bm_st2.verts[:], vec=(cx, cy, 0.0))
        cuts_g3.append(bm_st2)

        cuts_g4.append(make_cylinder(r_m6_bore, z_slot_top + 2.0 * step_h - 0.05, z_boss_top - socket_d + 0.5, segments=32, center_xy=(cx, cy)))

    # 180° 后柱竖直 C 形暗槽 + 底面贴地水平出线口（仅切脊背下方 x=-125..-114.2，0 侵入 M6 底台！）
    c_bore_r = float(hs["rear_cable_bore_d"]) * 0.5         # 2.65
    c_mouth = float(hs["rear_cable_mouth_w"])               # 4.45
    c_chamf = float(hs.get("rear_cable_mouth_chamfer_mm", 0.35))
    cuts_g1.append(make_c_channel_cutout_along_path(
        [(-c_r_center, 0.0, z0 - 1.0), (-c_r_center, 0.0, z_boss_top + 1.5)],
        [(-1.0, 0.0), (-1.0, 0.0)],
        bore_r=c_bore_r, mouth_w=c_mouth, entry_chamfer=c_chamf, outer_extend=5.0,
    ))

    tun_w = float(base["rear_cable_tunnel_w"])              # 5.4
    tun_h = float(base["rear_cable_tunnel_h"])              # 5.6
    tun_m = float(base["rear_cable_tunnel_mouth_w"])        # 4.45
    tun_rings = []
    for xv in (-125.0, -114.0):
        tun_rings.append([
            (xv, -0.5 * tun_m, z0 - 1.0),
            (xv, +0.5 * tun_m, z0 - 1.0),
            (xv, +0.5 * tun_m, z0 + 0.3),
            (xv, +0.5 * tun_w, z0 + 1.0),
            (xv, +0.5 * tun_w, z0 + tun_h),
            (xv, -0.5 * tun_w, z0 + tun_h),
            (xv, -0.5 * tun_w, z0 + 1.0),
            (xv, -0.5 * tun_m, z0 + 0.3),
        ])
    cuts_g3.append(make_loft_closed(tun_rings, cap_start=True, cap_end=True))

    boolean_batch(obj, cuts_g1, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g2, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g3, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g4, operation="DIFFERENCE")

    # 清理极微米退化边（< 1e-4 mm），消除布尔极细碎面导致的假自交与 float32 退化三角面 (si=0!)
    bm_clean_p01 = bmesh.new()
    bm_clean_p01.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm_clean_p01, verts=bm_clean_p01.verts[:], dist=1e-4)
    bmesh.ops.dissolve_degenerate(bm_clean_p01, dist=1e-4, edges=bm_clean_p01.edges[:])
    bmesh.ops.recalc_face_normals(bm_clean_p01, faces=bm_clean_p01.faces[:])
    bm_clean_p01.to_mesh(obj.data)
    bm_clean_p01.free()
    obj.data.update()

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# 2. P02_drum_v9（Ø222×105.5 mm 零外耳静音光筒 + 3.2×0.6 软垫槽 + 6 爪 43° 0.65 mm 压实旋卡 + 1× 171.5° 防退 M4）
# =============================================================================

def _compute_bellmouth_curves_v9(params: dict, d: dict) -> Tuple[List[Tuple[float, float]], List[Tuple[float, float]]]:
    noz = params["nozzle"]
    ch = params["chamber"]
    hs = params["housing"]
    z_seal = d["z_seal"]                                    # -23.0
    z_guard_top = d["z_guard_top"]                          # -18.6
    z_lip = float(ch["impeller_lip_z"])                     # 8.0
    z_top = d["z_nozzle_top"]                               # 10.5
    r_in = float(noz["d_in"]) * 0.5                         # 65.5
    r_exit_id = d["nozzle_d_exit_id"] * 0.5                 # 61.89
    r_exit_od = d["nozzle_d_exit_od"] * 0.5                 # 63.75
    wall = float(noz["wall"])                               # 1.86
    z_floor_in = z_seal + float(hs["p02_bowl_floor_plate_t"])  # -20.4
    max_slope = math.tan(math.radians(min(float(noz["max_slope_deg"]) - 0.5, 43.5)))

    inner_pts: List[Tuple[float, float]] = [(r_in, z_seal), (r_in, z_guard_top)]
    n_bell = 20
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
        if prev_r - r_val > max_slope * dz:
            r_val = prev_r - max_slope * dz
        r_val = max(r_exit_id, r_val)
        raw_pts[i][0] = r_val
        prev_r, prev_z = r_val, z_val
    raw_pts[-1][0] = r_exit_id

    for r_val, z_val in raw_pts:
        inner_pts.append((r_val, z_val))
    inner_pts.append((r_exit_id, z_top))

    outer_pts: List[Tuple[float, float]] = [(r_exit_od, z_top), (r_exit_od, z_lip)]
    for r_val, z_val in reversed(raw_pts[:-1]):
        outer_pts.append((r_val + wall, z_val))
    outer_pts.append((r_in + wall, z_guard_top))
    outer_pts.append((r_in + wall, z_floor_in))
    return inner_pts, outer_pts


def _build_p02_side_window_pod_v9(params: dict, d: dict, ang_deg: float) -> bmesh.types.BMesh:
    """构造单座 60/180/300° 侧窗建筑柱墩（R2.0 外竖圆角 + 43° 顶收坡 + >= 3.6 mm 气密背墙）。"""
    pc = params["posts_and_clamping"]
    hs = params["housing"]
    z_seal = d["z_seal"]                                    # -23.0
    r_pod_out = float(pc["side_window_pod_r_out"])          # 114.2
    pod_hw = float(pc["side_window_pod_w"]) * 0.5           # 18.0
    r_win_in = float(pc["side_window_r_in"])                # 95.0
    z_roof_in = float(pc["side_window_z_roof_at_r_in"])     # -2.4
    tan44 = math.tan(math.radians(float(pc["side_window_roof_deg"])))
    taper_top_deg = float(pc.get("side_window_pod_top_taper_deg", 43.0))
    r_drum_out = float(hs["r_out"])                         # 111.0
    r_drum_in = float(hs["inner_r"])                        # 109.14

    z_win_exit_outer = z_roof_in + (r_pod_out - r_win_in) / tan44  # +17.48
    z_pod_shoulder = z_win_exit_outer + 2.0                 # +19.48
    z_pod_top = z_pod_shoulder + (r_pod_out - r_drum_out) / math.tan(math.radians(taper_top_deg))  # +22.91

    r_in_embed = r_drum_in + 0.55                           # 109.69 (深嵌主筒壁中，0 共面微片)
    r_back_in = r_win_in - 4.0                              # 91.0 (+3.0 mm 距 Ø176 叶轮!)
    z_back_knee = z_roof_in + 1.6                           # -0.8 (法向气密背墙 ~3.99 mm >= 3.60 mm!)
    z_back_top = z_back_knee + (r_in_embed - r_back_in) / tan44  # +18.55

    def _pod_ring_xy(x_in: float, x_out: float, hw: float, r_c: float, zv: float, n_arc: int = 5) -> List[Tuple[float, float, float]]:
        rc = min(r_c, 0.45 * hw, 0.45 * max(0.5, x_out - x_in))
        pts: List[Tuple[float, float, float]] = [(x_in, -hw, zv)]
        cx_r, cy_b = x_out - rc, -hw + rc
        for k in range(n_arc + 1):
            a = -0.5 * math.pi + 0.5 * math.pi * (k / n_arc)
            pts.append((cx_r + rc * math.cos(a), cy_b + rc * math.sin(a), zv))
        cy_t = +hw - rc
        for k in range(n_arc + 1):
            a = 0.0 + 0.5 * math.pi * (k / n_arc)
            pts.append((cx_r + rc * math.cos(a), cy_t + rc * math.sin(a), zv))
        pts.append((x_in, +hw, zv))
        return pts

    z_levels = [z_seal, z_back_knee, z_back_top, z_pod_shoulder, z_pod_top]
    rings = []
    for zv in z_levels:
        if zv <= z_back_knee + 1e-6:
            xin = r_back_in
        elif zv <= z_back_top + 1e-6:
            t = (zv - z_back_knee) / max(z_back_top - z_back_knee, 1e-6)
            xin = r_back_in + (r_in_embed - r_back_in) * t
        else:
            xin = r_in_embed

        if zv <= z_pod_shoulder + 1e-6:
            xout = r_pod_out
            hw = pod_hw
            rc = 2.0
        else:
            t = (zv - z_pod_shoulder) / max(z_pod_top - z_pod_shoulder, 1e-6)
            xout = r_pod_out + (r_drum_out - 0.2 - r_pod_out) * t
            hw = pod_hw - 2.0 * t
            rc = max(0.4, 2.0 * (1.0 - 0.7 * t))
        rings.append(_pod_ring_xy(xin, xout, hw, rc, zv))

    bm_pod = make_loft_closed(rings, cap_start=True, cap_end=True)
    bmesh.ops.rotate(bm_pod, verts=bm_pod.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
    bmesh.ops.recalc_face_normals(bm_pod, faces=bm_pod.faces[:])
    return bm_pod


def _sample_p02_rear_cable_path_v9(
    params: dict, z_min: float, z_max: float
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float]], List[float]]:
    """采样 P02_drum_v9 后背暗线路径（180° z=75.5→62.0 → 40.0° 绕行至 165° z=25.5 → 竖直下至水滴口）。"""
    hs = params["housing"]
    r_c = float(hs["rear_cable_bore_center_r"])             # 117.0
    a_hi = float(hs["rear_cable_spine_angle_deg"])          # 180.0
    a_lo = float(hs["rear_cable_window_bypass_angle_deg"])  # 165.0
    z_b0 = float(hs["rear_cable_window_bypass_z_bot"])      # 25.5
    z_b1 = float(hs["rear_cable_window_bypass_z_top"])      # 62.0
    arc_shift = r_c * math.radians(abs(a_hi - a_lo))
    cos_diag = (z_b1 - z_b0) / math.hypot(arc_shift, z_b1 - z_b0)
    v_diag = 1.0 / cos_diag

    z_r0 = z_b0 - 7.0                                       # 18.5
    z_r1 = min(z_max - 1.0, z_b1 + 7.0)                     # 69.0
    zs = [z_min]
    if z_r0 > z_min + 0.5:
        zs.append(z_r0)
    zs.append(z_b0)
    for i in range(1, 16):
        zs.append(z_b0 + (z_b1 - z_b0) * (i / 16))
    zs.extend([z_b1, z_r1, z_max])

    pts: List[Tuple[float, float, float]] = []
    dirs: List[Tuple[float, float]] = []
    v_scales: List[float] = []
    for zv in zs:
        if zv <= z_r0:
            deg, vs = a_lo, 1.0
        elif zv < z_b0:
            deg = a_lo
            vs = 1.0 + (v_diag - 1.0) * ((zv - z_r0) / (z_b0 - z_r0))
        elif zv <= z_b1:
            u = (zv - z_b0) / (z_b1 - z_b0)
            deg = a_lo + (a_hi - a_lo) * u
            vs = v_diag
        elif zv < z_r1:
            deg = a_hi
            vs = v_diag - (v_diag - 1.0) * ((zv - z_b1) / (z_r1 - z_b1))
        else:
            deg, vs = a_hi, 1.0
        rad = math.radians(deg)
        ca, sa = math.cos(rad), math.sin(rad)
        pts.append((r_c * ca, r_c * sa, zv))
        dirs.append((ca, sa))
        v_scales.append(vs)
    return pts, dirs, v_scales


def build_p02_drum_v9(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    seal = params["seal"]
    noz = params["nozzle"]
    pc = params["posts_and_clamping"]

    z_seal = d["z_seal"]                                    # -23.0
    z_top = d["z_p02_joint"]                                # 75.5
    z_rab_top = d["z_p02_rabbet_top"]                       # 81.5
    r_in = float(hs["inner_r"])                             # 109.14 (1.86 mm 3 线静音壁!)
    r_out = float(hs["r_out"])                              # 111.00 (Ø222 零外耳光筒!)
    part_chamf = float(seal["outer_parting_chamfer_mm"])    # 0.4

    rab_ri = float(seal["rabbet_p02_r_in"])                 # 103.28
    rab_ro = float(seal["rabbet_p02_r_out"])                # 106.56
    z_flare_bot = float(seal["rabbet_p02_internal_flare_z_bot"])  # 69.10 (42.5° <= 43°!)
    g_ro = float(seal.get("gasket_groove_r_out", 109.76))   # 109.76 (外唇宽 1.24 = 2 线实壁!)
    g_ri = float(seal.get("gasket_groove_r_in", rab_ro))    # 106.56 (槽宽 3.20 mm!)
    g_dep = float(seal.get("gasket_groove_depth_mm", 0.60)) # 0.60 mm 深闭孔 EVA/硅胶软垫槽!

    # 1. 主旋转体：43° 钳位瓷碗 + 1.86 mm 静音光筒 + z=75.5 处 3.2×0.6 mm 闭孔软垫槽 + 7.0 mm 深迷宫公唇 + 1.86 mm 集流口
    r_bowl_bot = float(hs["p02_bowl_bot_r_out"])            # 95.0
    z_bowl_top = float(hs["p02_bowl_flare_z_top"])          # -4.0
    bowl_wall = float(hs["p02_bowl_wall_t"])                # 1.86
    floor_t = float(hs["p02_bowl_floor_plate_t"])           # 2.6
    bowl_max_deg = min(float(hs["p02_bowl_max_overhang_deg"]) - 0.2, 42.8)

    bowl_out_pts, bowl_in_pts = compute_sculpted_bowl_curves_v8(
        r_bot_out=r_bowl_bot,
        r_top_out=r_out,
        z_bot=z_seal,
        z_top=z_bowl_top,
        wall_t=bowl_wall,
        floor_t=floor_t,
        max_slope_deg=bowl_max_deg,
        n_steps=20,
    )
    noz_in_pts, noz_out_pts = _compute_bellmouth_curves_v9(params, d)

    profile: List[Tuple[float, float]] = [(noz_in_pts[0][0], z_seal)]
    profile.extend(bowl_out_pts)
    profile.extend([
        (r_out, z_top - part_chamf),
        (r_out - part_chamf, z_top),
        (g_ro, z_top),
        (g_ro, z_top - g_dep),
        (g_ri, z_top - g_dep),
        (rab_ro, z_rab_top - 0.35),
        (rab_ro - 0.35, z_rab_top),
        (rab_ri + 0.35, z_rab_top),
        (rab_ri, z_rab_top - 0.35),
        (rab_ri, z_top),
        (r_in, z_flare_bot),
        (r_in, z_bowl_top + 1.5),
    ])
    profile.extend(reversed(bowl_in_pts))
    profile.extend(reversed(noz_out_pts))
    profile.extend(reversed(noz_in_pts[1:]))

    obj = bm_to_object(make_revolve(profile, segments=148), "P02_drum_v9", col)

    # 2. 6 道对称碗内防旋加强筋（[30, 90, 150, 210, 270, 330°], 1.86 × 8.0 mm）
    rib_angles = [float(a) for a in hs["p02_bowl_internal_rib_angles_deg"]]
    rib_hw = float(hs["p02_bowl_internal_rib_t"]) * 0.5     # 0.93
    rib_h = float(hs["p02_bowl_internal_rib_h"])            # 8.0
    z_fl = z_seal + floor_t                                 # -20.4
    z_rib_top = z_fl + rib_h                                # -12.4
    r_rib_in = float(noz["d_in"]) * 0.5 + float(noz["wall"]) - 0.6
    r_rib_out_bot = bowl_in_pts[0][0] + 0.8
    r_rib_out_top = bowl_in_pts[-1][0] + 0.8
    for (rA, zA), (rB, zB) in zip(bowl_in_pts[:-1], bowl_in_pts[1:]):
        if zA <= z_rib_top <= zB:
            t = (z_rib_top - zA) / max(zB - zA, 1e-6)
            r_rib_out_top = rA + t * (rB - rA) + 0.8
            break

    bowl_rib_bms = []
    rib_xz = [
        (r_rib_in, z_fl - 0.5), (r_rib_out_bot, z_fl - 0.5),
        (r_rib_out_top, z_rib_top), (r_rib_in, z_rib_top),
    ]
    for deg in rib_angles:
        bm_r = bmesh.new()
        vr0 = [bm_r.verts.new((x, -rib_hw, z)) for x, z in rib_xz]
        vr1 = [bm_r.verts.new((x, +rib_hw, z)) for x, z in rib_xz]
        for i in range(4):
            j = (i + 1) % 4
            bm_r.faces.new([vr0[i], vr0[j], vr1[j], vr1[i]])
        f0 = bm_r.faces.new(list(reversed(vr0)))
        f1 = bm_r.faces.new(vr1)
        bmesh.ops.triangulate(bm_r, faces=[f0, f1])
        bmesh.ops.rotate(bm_r, verts=bm_r.verts[:], matrix=Matrix.Rotation(math.radians(deg), 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_r, faces=bm_r.faces[:])
        bowl_rib_bms.append(bm_r)
    boolean_batch(obj, bowl_rib_bms, operation="UNION")

    # 3. 一体化 8 辐条 (1.86 mm) 10 环 (1.24 mm) 4.4 mm 高防手指进风护栅（净缝 4.42 ≤ 4.80 mm，距叶轮唇 26.6 ≥ 25 mm）
    z_g0 = z_seal
    z_g1 = d["z_guard_top"]                                 # -18.6
    chamf = float(noz["intake_guard_windward_chamfer_mm"])  # 0.4
    r_hub = float(noz["intake_guard_hub_r"])                # 4.5
    r_wall_g = float(noz["d_in"]) * 0.5                     # 65.5
    n_rings = int(noz["intake_guard_rings_n"])              # 10
    ring_w = float(noz["intake_guard_ring_w"])              # 1.24
    n_spokes = int(noz["intake_guard_spokes_n"])            # 8
    spoke_w = float(noz["intake_guard_spoke_w"])            # 1.86
    gap_g = (r_wall_g - r_hub - n_rings * ring_w) / (n_rings + 1)
    pitch_g = gap_g + ring_w

    guard_ring_bms = [
        make_revolve([
            (0.0, z_g0), (r_hub - chamf, z_g0), (r_hub, z_g0 + chamf), (r_hub, z_g1), (0.0, z_g1),
        ], segments=32)
    ]
    for k in range(n_rings):
        ri = r_hub + gap_g + k * pitch_g
        ro = ri + ring_w
        guard_ring_bms.append(make_revolve([
            (ri + chamf, z_g0), (ro - chamf, z_g0), (ro, z_g0 + chamf),
            (ro, z_g1), (ri, z_g1), (ri, z_g0 + chamf),
        ], segments=96))
    boolean_batch(obj, guard_ring_bms, operation="UNION")

    hw_s = 0.5 * spoke_w
    spoke_yz = [
        (-(hw_s - chamf), z_g0), (hw_s - chamf, z_g0), (hw_s, z_g0 + chamf),
        (hw_s, z_g1), (-hw_s, z_g1), (-hw_s, z_g0 + chamf),
    ]
    guard_spoke_bms = []
    for k in range(n_spokes):
        ang = math.radians(22.5 + k * (360.0 / n_spokes))
        bm_sp = bmesh.new()
        sr0 = [bm_sp.verts.new((3.0, y, z)) for y, z in spoke_yz]
        sr1 = [bm_sp.verts.new((r_wall_g + 1.2, y, z)) for y, z in spoke_yz]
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

    # 4. 3 座侧窗建筑柱墩（60/180/300°, r_out=114.2, R2.0 外竖圆角 + >= 3.6 mm 气密背墙）
    pod_bms = [_build_p02_side_window_pod_v9(params, d, deg) for deg in d["post_angles_deg"]]
    boolean_batch(obj, pod_bms, operation="UNION")

    # 5. 唯一 1 颗背面防退止动 M4 螺母耳（171.5°, r_bolt=117.0, 严格 z <= 75.5 旋卡 0 干涉！）
    m4_ang = float(seal["antirot_m4_angle_deg"])            # 171.5
    m4_r = float(seal["antirot_m4_bolt_r"])                 # 117.0
    m4_ear_r = 6.2
    m4_roof = float(seal["antirot_m4_p02_roof_t"])          # 3.2
    m4_slot_h = float(seal["antirot_m4_nut_slot_h"])        # 5.25
    m4_shelf = float(seal["antirot_m4_p02_shelf_t"])        # 2.6
    m4_taper = float(seal["antirot_m4_p02_taper_deg"])      # 42.0
    z_m4_slot_top = z_top - m4_roof                         # 72.30
    z_m4_slot_bot = z_m4_slot_top - m4_slot_h               # 67.05
    z_m4_ear_bot = z_m4_slot_bot - m4_shelf                 # 64.45
    dz_m4_br = (m4_r + m4_ear_r - (r_in + 0.9)) / math.tan(math.radians(m4_taper))
    z_m4_br_bot = z_m4_ear_bot - dz_m4_br                   # ~49.8

    poly_m4 = _make_rounded_ear_polygon_xy(r_in + 0.45, m4_r, m4_ear_r, n_arc=14)
    ring_m4_bot = []
    for x, y in poly_m4:
        frac = max(0.0, (x - (r_in + 0.45)) / max(1e-6, (m4_r + m4_ear_r - (r_in + 0.45))))
        ring_m4_bot.append((r_in + 0.45 + 0.45 * frac, y * 0.76, z_m4_br_bot))
    bm_m4_ear = make_loft_closed([
        ring_m4_bot,
        [(x, y, z_m4_ear_bot) for x, y in poly_m4],
        [(x, y, z_top) for x, y in poly_m4],
    ], cap_start=True, cap_end=True)
    bmesh.ops.triangulate(bm_m4_ear, faces=bm_m4_ear.faces[:], quad_method="FIXED", ngon_method="EAR_CLIP")
    bmesh.ops.rotate(bm_m4_ear, verts=bm_m4_ear.verts[:], matrix=Matrix.Rotation(math.radians(m4_ang), 3, "Z"))
    bmesh.ops.recalc_face_normals(bm_m4_ear, faces=bm_m4_ear.faces[:])
    apply_boolean(obj, bm_to_object(bm_m4_ear, "_tmp_p02_m4ear"), operation="UNION", remove_tool=True)

    # 6. 后背暗线脊梁（180° z=75.5→62.0 → 40° 绕行至 165° z=25.5 → z=+6.5 42.5° 自支撑水滴停脊）
    c_r_center = float(hs["rear_cable_bore_center_r"])      # 117.0
    c_r_out = float(hs["rear_cable_spine_r_out"])           # 120.0
    spine_hw = float(hs["rear_cable_spine_w"]) * 0.5        # 5.60 (宽 11.2)
    z_exit = float(hs["rear_cable_p02_exit_z_mm"])          # 6.5
    td_deg = float(hs["rear_cable_p02_teardrop_taper_deg"]) # 42.5
    z_td_bot = z_exit - (c_r_out - r_out) / math.tan(math.radians(td_deg))  # -3.32 > -4.0!
    a_lo_rad = math.radians(float(hs["rear_cable_window_bypass_angle_deg"]))  # 165.0°

    sp_pts, sp_dirs, sp_vs = _sample_p02_rear_cable_path_v9(params, z_exit, z_top)
    bm_p02_spine = make_c_spine_solid_along_path(
        sp_pts, sp_dirs,
        inner_embed_dist=(c_r_center - r_in - 0.9),
        outer_dist=(c_r_out - c_r_center),
        half_width=spine_hw,
        outer_bevel=0.9,
        v_scales=sp_vs,
    )
    apply_boolean(obj, bm_to_object(bm_p02_spine, "_tmp_p02_spine"), operation="UNION", remove_tool=True)

    r_emb_sp = r_in + 0.9
    bv = 0.9
    td_bot_6 = [
        (r_emb_sp, -2.0, z_td_bot),
        (r_out - 0.2, -2.0, z_td_bot),
        (r_out, -1.2, z_td_bot),
        (r_out, +1.2, z_td_bot),
        (r_out - 0.2, +2.0, z_td_bot),
        (r_emb_sp, +2.0, z_td_bot),
    ]
    td_top_6 = [
        (r_emb_sp, -spine_hw, z_exit + 0.2),
        (c_r_out - bv, -spine_hw, z_exit + 0.2),
        (c_r_out, -(spine_hw - bv), z_exit + 0.2),
        (c_r_out, +(spine_hw - bv), z_exit + 0.2),
        (c_r_out - bv, +spine_hw, z_exit + 0.2),
        (r_emb_sp, +spine_hw, z_exit + 0.2),
    ]
    bm_td = make_loft_closed([td_bot_6, td_top_6], cap_start=True, cap_end=True)
    bmesh.ops.rotate(bm_td, verts=bm_td.verts[:], matrix=Matrix.Rotation(a_lo_rad, 3, "Z"))
    bmesh.ops.recalc_face_normals(bm_td, faces=bm_td.faces[:])
    apply_boolean(obj, bm_to_object(bm_td, "_tmp_p02_td"), operation="UNION", remove_tool=True)

    # 7. 减材：6 组 43° 锥面燕尾旋卡 L 槽 + 1× 171.5° M4 正六角兜 + 3 侧窗 + M6 孔 + 165° C 形暗槽
    cuts_g1, cuts_g2, cuts_g3, cuts_g4 = [], [], [], []

    # 7a. 6 组 43° 锥面燕尾 L 槽（严格位于 z >= 75.52 绝不切破下方 360° 完整软垫槽！螺旋压实斜坡 0.65 mm 压实 1.2 mm 闭孔软垫 0.6-0.7 mm！）
    r_gr_in = float(seal["bayonet_groove_r_in"])            # 104.76 (背壁留 1.48 mm >= 1.30!)
    entry_half = float(seal["bayonet_entry_slot_arc_deg"]) * 0.5  # 7.0°
    lug_half = float(seal["bayonet_lug_arc_deg"]) * 0.5     # 6.0°
    hook_deg = float(seal["bayonet_groove_hook_taper_deg"]) # 43.0°
    hel_ramp = float(seal["bayonet_groove_helical_ramp_mm"])  # 0.65 mm
    z_gr_bot = float(seal.get("bayonet_groove_z_bot", z_top + 0.02))  # 75.52 (保留 z=74.90..75.50 完整 360° 软垫槽!)
    z_roof_lock = float(seal.get("bayonet_groove_z_roof_lock", 78.60))  # 78.60 (锁死态压实软垫 0.60 mm，留 +0.10 mm 裕量!)

    bay_entry_cuts = []
    bay_groove_cuts = []
    for lock_deg, entry_deg in zip(d["bayonet_lock_angles_deg"], d["bayonet_entry_angles_deg"]):
        # 竖直落入豁口（z = 75.52 .. 83.5，径向止于 rab_ro + 0.50 < g_ro = 109.76，绝不触碰外唇与软垫槽！）
        bay_entry_cuts.append(make_revolve([
            (r_gr_in, z_gr_bot),
            (rab_ro + 0.50, z_gr_bot),
            (rab_ro + 0.50, z_rab_top + 1.5),
            (r_gr_in, z_rab_top + 1.5),
        ], segments=10, angle_start_deg=entry_deg - entry_half, angle_span_deg=2.0 * entry_half))

        # 顺时针锁紧弧槽（43° 锥面顶 + 0.65 mm 压实软垫斜坡）
        bay_groove_cuts.append(make_bayonet_helical_groove_cutout_v9(
            r_in=r_gr_in,
            r_out=rab_ro,
            z_bot=z_gr_bot,
            z_roof_lock=z_roof_lock,
            helical_ramp_mm=hel_ramp,
            hook_taper_deg=hook_deg,
            ang_lock_end_deg=lock_deg - lug_half - 0.4,
            ang_entry_start_deg=entry_deg - entry_half + 1.0,
            n_ang=14,
        ))

    # 7b. 171.5° M4 正六角沉兜 (AF=7.30) + 两步无膜桥
    hex_af = float(seal["antirot_m4_nut_hex_af"])           # 7.30
    hex_nib = float(seal["antirot_m4_nut_nib_mm"])          # 0.12
    step_h = float(seal["antirot_m4_two_step_bridge_h"])    # 0.40
    r_m4 = 2.20
    m4_rad = math.radians(m4_ang)
    cx_m4, cy_m4 = m4_r * math.cos(m4_rad), m4_r * math.sin(m4_rad)

    bm_hex = make_semi_closed_hex_nut_pocket_v7(
        r_bolt=m4_r, r_exit=m4_r + m4_ear_r + 3.0, af=hex_af,
        z0=z_m4_slot_bot, z1=z_m4_slot_top, corner_relief_r=0.60, nib_mm=hex_nib,
    )
    bmesh.ops.rotate(bm_hex, verts=bm_hex.verts[:], matrix=Matrix.Rotation(m4_rad, 3, "Z"))
    cuts_g1.append(bm_hex)

    bm_st1 = make_box(m4_r - r_m4, m4_r + r_m4, -0.5 * hex_af, 0.5 * hex_af, z_m4_slot_top - 0.05, z_m4_slot_top + step_h)
    bmesh.ops.rotate(bm_st1, verts=bm_st1.verts[:], matrix=Matrix.Rotation(m4_rad, 3, "Z"))
    cuts_g2.append(bm_st1)

    bm_st2 = make_box(m4_r - r_m4, m4_r + r_m4, -r_m4, r_m4, z_m4_slot_top + step_h - 0.05, z_m4_slot_top + 2.0 * step_h)
    bmesh.ops.rotate(bm_st2, verts=bm_st2.verts[:], matrix=Matrix.Rotation(m4_rad, 3, "Z"))
    cuts_g3.append(bm_st2)

    cuts_g4.append(make_cylinder(r_m4, z_m4_slot_top + 2.0 * step_h - 0.05, z_top + 1.5, segments=28, center_xy=(cx_m4, cy_m4)))
    # 贯通斜底托座清除孔（100% 透底无残料，零封膜！）
    cuts_g2.append(make_cylinder(2.45, z_m4_ear_bot - 11.5, z_m4_slot_bot + 0.5, segments=28, center_xy=(cx_m4, cy_m4)))

    # 7c. 3 个侧开窗（60/180/300°）+ M6 闭合孔 + 44° 盲装导锥
    win_hw = float(pc["side_window_w"]) * 0.5               # 15.5
    z_win_floor = d["z_load_plate_top"]                     # -18.0
    r_win_in = float(pc["side_window_r_in"])                # 95.0
    z_roof_in = float(pc["side_window_z_roof_at_r_in"])     # -2.4
    tan44 = math.tan(math.radians(float(pc["side_window_roof_deg"])))
    r_win_out = float(pc["side_window_pod_r_out"]) + 5.0    # 119.2
    z_roof_out = z_roof_in + (r_win_out - r_win_in) / tan44
    post_r = float(pc["r"])                                 # 107.5

    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        win_xz = [
            (r_win_in, z_win_floor), (r_win_out, z_win_floor),
            (r_win_out, z_roof_out), (r_win_in, z_roof_in),
        ]
        bm_win = bmesh.new()
        w0 = [bm_win.verts.new((x, -win_hw, z)) for x, z in win_xz]
        w1 = [bm_win.verts.new((x, +win_hw, z)) for x, z in win_xz]
        for i in range(4):
            j = (i + 1) % 4
            bm_win.faces.new([w0[i], w0[j], w1[j], w1[i]])
        fw0 = bm_win.faces.new(list(reversed(w0)))
        fw1 = bm_win.faces.new(w1)
        bmesh.ops.triangulate(bm_win, faces=[fw0, fw1])
        bmesh.ops.rotate(bm_win, verts=bm_win.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        bmesh.ops.recalc_face_normals(bm_win, faces=bm_win.faces[:])
        cuts_g1.append(bm_win)

        cx, cy = post_r * math.cos(ang), post_r * math.sin(ang)
        r_m6 = 3.35
        r_lead = r_m6 + 1.8 * tan44
        bm_bore = make_revolve([
            (0.0, z_seal - 1.0), (r_lead, z_seal - 1.0), (r_lead, z_seal),
            (r_m6, z_seal + 1.8), (r_m6, z_win_floor + 1.5), (0.0, z_win_floor + 1.5),
        ], segments=32)
        bmesh.ops.translate(bm_bore, verts=bm_bore.verts[:], vec=(cx, cy, 0.0))
        cuts_g2.append(bm_bore)

    # 7d. 后背 C 形暗线槽（贯通 42.5° 水滴底坡平滑下出线！）
    c_bore_r = float(hs["rear_cable_bore_d"]) * 0.5         # 2.65
    c_mouth = float(hs["rear_cable_mouth_w"])               # 4.45
    c_chamf = float(hs.get("rear_cable_mouth_chamfer_mm", 0.35))
    cut_pts, cut_dirs, cut_vs = _sample_p02_rear_cable_path_v9(params, z_td_bot + 1.0, z_top + 1.5)
    bm_c_cut = make_c_channel_cutout_along_path(
        cut_pts, cut_dirs, bore_r=c_bore_r, mouth_w=c_mouth, entry_chamfer=c_chamf, outer_extend=5.0, v_scales=cut_vs
    )

    boolean_batch(obj, bay_entry_cuts, operation="DIFFERENCE")
    boolean_batch(obj, bay_groove_cuts, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g1, operation="DIFFERENCE")
    apply_boolean(obj, bm_to_object(bm_c_cut, "_tmp_p02_c_cut"), operation="DIFFERENCE", remove_tool=True)
    boolean_batch(obj, cuts_g2, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g3, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g4, operation="DIFFERENCE")

    # 精修分型面以上外沿（仅切 r >= r_out - 0.10 严格避开软垫槽外唇平顶，确保脊梁与防退耳严格止于 z_top = 75.50！）
    bm_trim_top = make_revolve([
        (r_out - 0.10, z_top), (132.0, z_top),
        (132.0, z_rab_top + 2.0), (r_out - 0.10, z_rab_top + 2.0),
    ], segments=96)
    apply_boolean(obj, bm_to_object(bm_trim_top, "_tmp_p02_trim"), operation="DIFFERENCE", remove_tool=True)

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# 3. P04_monocoque_v9（Ø222×54.5 mm 零悬臂 11 片 0° 刀口静子 + 180° 空心内置暗线管三合一单壳）
# =============================================================================

def _build_motor_corbel_pier_bm_v9(params: dict, d: dict, ang_deg: float) -> bmesh.types.BMesh:
    """
    构造 v9.0 4 座无膜电机牛腿（倒放打印 0 悬垂、0 浮空、100% 承托 Ø9.0 垫片且彻底避让 R33 接线区与 P05！）：
      - 两侧牛腿肋 (y=±5.2..±8.5) 自 pod 筒内壁 (x=49.35, z=111.30 < P05 111.50) 以严格 44.5° 斜下至 (x=25.18, z=86.70)，
        并向外扎入芯筒外壁（z=86.70..111.30 全程与芯筒实壁融合，绝不悬空于内漏斗中！）；
      - 垫片平座延至 x=24.50 (完整托住 Ø9.0 垫片内缘 24.5 mm，距 25.18 仅 0.68 mm <= 0.90 mm)，
        下方自 z=86.70 以 44° 斜伸至 x=22.00 (z=84.10..76.50)，保持 22.0 mm 宽大电机贴合面！
    """
    mp = params["monocoque_p04"]
    z_mot = d["z_motor_face"]                               # 76.5
    z_seat = d["z_motor_seat"]                              # 86.7
    z_cone_bot = d["z_cone_bot"]                            # 94.0
    z_cone_top = d["z_cone_top"]                            # 110.0
    hub_r_out = float(mp["hub_r_out"])                      # 43.5
    pod_outer_r = float(mp["pod_outer_r"])                  # 52.5
    r_pier_in = float(mp["motor_pier_r_in"])                # 22.0
    pier_hw = float(mp["motor_pier_w"]) * 0.5               # 8.5
    ch_hw = float(mp["m4_washer_slot_w"]) * 0.5             # 5.20

    # 顶面止于 z_top_c = 111.30（低于 P05 底面 111.50 留 +0.20 mm），44.5° 内斜缘精确穿出 r=49.6 孔壁
    z_top_c = d["z_p05_bot"] - 0.20                         # 111.30
    x_top_in = 49.35                                        # hypot(49.35, 5.2) = 49.62 > 49.60 (0 残留薄片!)
    corbel_ang = 44.5
    x_seat_corbel = x_top_in - (z_top_c - z_seat) * math.tan(math.radians(corbel_ang))  # 25.18 mm
    x_seat_nose = 24.50                                     # 100% 承托 Ø9.0 垫片 (r=24.5..33.5)!
    z_nose_bot = z_seat - (x_seat_nose - r_pier_in) / math.tan(math.radians(44.0))      # 84.11 mm

    # 1. 电机垫板 + 两侧 44.5° 牛腿加强肋（三块非共面构造：左/右全高牛腿单块到底 + 中桥微嵌两侧，底面延至 z_mot-0.50 避开与芯筒共面，待统一平切 z_mot！）
    x_emb_bot = math.sqrt(max(100.0, (hub_r_out - 2.0) ** 2 - pier_hw ** 2))        # 40.62 -> hypot=41.50 << 43.5
    x_emb_top = math.sqrt(max(100.0, (pod_outer_r - 1.8) ** 2 - pier_hw ** 2))      # 49.98 -> hypot=50.70 << 52.5
    z_bot_ext = z_mot - 0.50                                                        # 76.00 (与芯筒 z_mot-0.25 严格非共面!)

    def _full_side_pier(y0: float, y1: float) -> bmesh.types.BMesh:
        xz = [
            (r_pier_in, z_bot_ext),
            (x_emb_bot, z_bot_ext),
            (x_emb_bot, z_cone_bot - 0.4),
            (x_emb_top, z_cone_top + 0.4),
            (x_emb_top, z_top_c),
            (x_top_in, z_top_c),
            (x_seat_corbel, z_seat),
            (x_seat_nose, z_seat),
            (r_pier_in, z_nose_bot),
        ]
        bm_s = bmesh.new()
        v0 = [bm_s.verts.new((x, y0, z)) for x, z in xz]
        v1 = [bm_s.verts.new((x, y1, z)) for x, z in xz]
        for i in range(len(xz)):
            j = (i + 1) % len(xz)
            bm_s.faces.new([v0[i], v0[j], v1[j], v1[i]])
        f0 = bm_s.faces.new(list(reversed(v0)))
        f1 = bm_s.faces.new(v1)
        bmesh.ops.triangulate(bm_s, faces=[f0, f1])
        bmesh.ops.recalc_face_normals(bm_s, faces=bm_s.faces[:])
        return bm_s

    # 中桥（仅包 y ∈ [-5.35, +5.35]，x 外端内退 0.5 mm、底面延至 z_mot-0.38，与左右牛腿 100% 非共面！）
    bridge_xz = [
        (r_pier_in + 0.05, z_mot - 0.38),
        (x_emb_bot - 0.5, z_mot - 0.38),
        (x_emb_bot - 0.5, z_seat),
        (x_seat_nose, z_seat),
        (r_pier_in + 0.05, z_nose_bot),
    ]
    bm_bridge = bmesh.new()
    b0 = [bm_bridge.verts.new((x, -(ch_hw + 0.15), z)) for x, z in bridge_xz]
    b1 = [bm_bridge.verts.new((x, +(ch_hw + 0.15), z)) for x, z in bridge_xz]
    for i in range(len(bridge_xz)):
        j = (i + 1) % len(bridge_xz)
        bm_bridge.faces.new([b0[i], b0[j], b1[j], b1[i]])
    fb0 = bm_bridge.faces.new(list(reversed(b0)))
    fb1 = bm_bridge.faces.new(b1)
    bmesh.ops.triangulate(bm_bridge, faces=[fb0, fb1])
    bmesh.ops.recalc_face_normals(bm_bridge, faces=bm_bridge.faces[:])

    o_p = bm_to_object(_full_side_pier(-pier_hw, -ch_hw), "_tmp_pier9")
    apply_boolean(o_p, bm_to_object(_full_side_pier(+ch_hw, +pier_hw), "_tmp_pr9"), operation="UNION", remove_tool=True)
    apply_boolean(o_p, bm_to_object(bm_bridge, "_tmp_pb9"), operation="UNION", remove_tool=True)
    bm_out = bmesh.new()
    bm_out.from_mesh(o_p.data)
    pm = o_p.data
    bpy.data.objects.remove(o_p, do_unlink=True)
    bpy.data.meshes.remove(pm, do_unlink=True)
    bmesh.ops.rotate(bm_out, verts=bm_out.verts[:], matrix=Matrix.Rotation(math.radians(ang_deg), 3, "Z"))
    bmesh.ops.recalc_face_normals(bm_out, faces=bm_out.faces[:])
    return bm_out


def _build_stator_vane_bm_v91(
    params: dict,
    d: dict,
    base_angle_deg: float,
    blade_w: float,
    skew_deg: float,
    r_pivot: float,
) -> bmesh.types.BMesh:
    """
    v9.1 参数化解析静子叶片构造器：
      - 默认 skew_deg=0.0°, stator_inlet_bend_deg=0.0°（零风险 0° 纯径向直通），底边迎风前缘削成 44° 对称锐利刀口；
      - 当实测纸巾转向后修改 params_v9.json["monocoque_p04"]["stator_inlet_bend_deg"] = ±42.0° 时，
        下段 16 mm 按等切向位移沿 Z 折成 42° 迎流脱旋翼（全半径严格 <=42° 零悬垂 0 支撑！）；
      - 下端 z=76.5..z_rab_clear 自动内收至 r=102.50 以彻底避让 P02 公唇 r=103.28..106.56！
    """
    mp = params["monocoque_p04"]
    z_mot = d["z_motor_face"]                               # 76.5
    z_rab_clear = float(params["seal"]["rabbet_top_stop_z_mm"])  # 82.8
    z_gr_top = d["z_grille_top"]                            # 130.0
    r_in_shell = float(mp["r_in"])                          # 108.52
    hub_r_out = float(mp["hub_r_out"])                      # 43.5
    pod_outer_r = float(mp["pod_outer_r"])                  # 53.0
    z_cone_bot = d["z_cone_bot"]                            # 94.0
    z_cone_top = d["z_cone_top"]                            # 110.0

    inlet_bend_deg = float(mp.get("stator_inlet_bend_deg", 0.0))
    inlet_bend_h = float(mp.get("stator_inlet_bend_h_mm", 16.0))
    knife_deg = float(mp.get("stator_leading_edge_knife_deg", 44.0))
    tip_w = float(mp.get("stator_leading_edge_tip_w_mm", 0.24))

    ang = math.radians(base_angle_deg)
    skew = math.radians(skew_deg)
    hw_full = 0.5 * blade_w
    hw_tip = max(0.08, 0.5 * tip_w)
    z_knife_end = z_mot + (hw_full - hw_tip) / math.tan(math.radians(knife_deg))  # 76.5 + 0.839 = 77.339
    z_bend_top = z_mot + inlet_bend_h                                             # 92.5

    cs, ss = math.cos(skew), math.sin(skew)
    tan_bend = math.tan(math.radians(inlet_bend_deg))

    def _s_for_radius(r_target: float, v_off: float, take_pos_root: bool) -> float:
        b = 2.0 * r_pivot * cs
        c = r_pivot * r_pivot + v_off * v_off - 2.0 * r_pivot * v_off * ss - r_target * r_target
        disc = max(1e-6, b * b - 4.0 * c)
        sq = math.sqrt(disc)
        return (-b + sq) * 0.5 if take_pos_root else (-b - sq) * 0.5

    def _core_r_embed(zv: float) -> float:
        if zv <= z_cone_bot:
            rc = hub_r_out
        elif zv >= z_cone_top:
            rc = pod_outer_r
        else:
            rc = hub_r_out + (pod_outer_r - hub_r_out) * ((zv - z_cone_bot) / (z_cone_top - z_cone_bot))
        return rc - 1.4

    z_levels = [
        z_mot,
        z_knife_end,
        z_rab_clear,
        z_bend_top,
        z_cone_bot - 0.55,
        z_cone_bot + 0.55,
        z_cone_top - 0.55,
        z_cone_top + 0.55,
        z_gr_top + 0.35,
    ]
    if abs(inlet_bend_deg) > 0.1:
        for k_b in range(1, 5):
            z_levels.append(z_knife_end + (z_bend_top - z_knife_end) * (k_b / 5.0))
    z_levels = sorted(set(round(zv, 4) for zv in z_levels))

    r_out_lim = r_in_shell + 1.0
    ca, sa = math.cos(ang), math.sin(ang)
    rings = []
    for zv in z_levels:
        ri = _core_r_embed(zv)
        if zv <= z_knife_end + 1e-5:
            u_k = max(0.0, min(1.0, (zv - z_mot) / max(z_knife_end - z_mot, 1e-6)))
            hw_z = hw_tip + (hw_full - hw_tip) * u_k
        else:
            hw_z = hw_full
        v_shift = max(0.0, z_bend_top - zv) * tan_bend
        vm = v_shift - hw_z
        vp = v_shift + hw_z
        s_in_m = _s_for_radius(ri, vm, take_pos_root=True)
        s_in_p = _s_for_radius(ri, vp, take_pos_root=True)
        s_out_m = _s_for_radius(r_out_lim, vm, take_pos_root=True)
        s_out_p = _s_for_radius(r_out_lim, vp, take_pos_root=True)
        pts_loc = [
            (r_pivot + s_in_m * cs - vm * ss, s_in_m * ss + vm * cs),
            (r_pivot + s_out_m * cs - vm * ss, s_out_m * ss + vm * cs),
            (r_pivot + s_out_p * cs - vp * ss, s_out_p * ss + vp * cs),
            (r_pivot + s_in_p * cs - vp * ss, s_in_p * ss + vp * cs),
        ]
        rings.append([(px * ca - py * sa, px * sa + py * ca, zv) for px, py in pts_loc])

    bm_full = make_loft_closed(rings, cap_start=True, cap_end=True)
    o_v = bm_to_object(bm_full, "_tmp_vane9")
    r_rab_rel = float(params["seal"]["rabbet_p02_r_in"]) - 0.78  # 102.50 (< 103.28 留 +0.78 mm!)
    bm_rel = make_revolve([
        (r_rab_rel, z_mot - 1.0), (r_in_shell + 3.0, z_mot - 1.0),
        (r_in_shell + 3.0, z_rab_clear), (r_rab_rel, z_rab_clear),
    ], segments=144)
    apply_boolean(o_v, bm_to_object(bm_rel, "_tmp_vane9_rel"), operation="DIFFERENCE", remove_tool=True)
    bm_res = bmesh.new()
    bm_res.from_mesh(o_v.data)
    vm = o_v.data
    bpy.data.objects.remove(o_v, do_unlink=True)
    bpy.data.meshes.remove(vm, do_unlink=True)
    bmesh.ops.recalc_face_normals(bm_res, faces=bm_res.faces[:])
    return bm_res


def build_p04_monocoque_v9(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    hs = params["housing"]
    seal = params["seal"]
    mp = params["monocoque_p04"]

    r_out = float(mp["r_out"])                              # 111.00
    r_in_shell = float(mp["r_in"])                          # 108.52 (2.48 mm 4 线刚性外环!)
    rab_p04_ri = float(seal["rabbet_p04_r_in"])             # 106.80 (4.20 mm 压紧裙边，均匀压实 3.2 mm EVA 软垫!)
    part_chamf = float(seal["outer_parting_chamfer_mm"])    # 0.30
    z_joint = d["z_p02_joint"]                              # 75.5
    z_mot = d["z_motor_face"]                               # 76.5
    z_mot_seat = d["z_motor_seat"]                          # 86.7
    z_cone_bot = d["z_cone_bot"]                            # 94.0
    z_cone_top = d["z_cone_top"]                            # 110.0
    z_gr_top = d["z_grille_top"]                            # 130.0
    z_gr_ring_bot = d["z_grille_ring_bot"]                  # 125.0
    z_rab_stop = float(seal["rabbet_top_stop_z_mm"])        # 82.8 (+0.30 mm 高于 P02 顶唇 82.5!)

    # 1. 零外耳纯净外壳 + z=75.5..82.8 4.20 mm 软垫压实裙边 + z=82.8..88.3 止口内挡肩（倒打 43° 零悬垂！）
    r_stop_in = 104.50
    z_stop_knee = z_rab_stop + 1.2                          # 84.0
    z_stop_taper_top = z_stop_knee + (r_in_shell - r_stop_in) / math.tan(math.radians(43.0))  # 88.31
    outer_profile = [
        (r_in_shell, z_gr_top),
        (r_out, z_gr_top),
        (r_out, z_joint + part_chamf),
        (r_out - part_chamf, z_joint),
        (rab_p04_ri, z_joint),
        (rab_p04_ri, z_rab_stop),
        (r_stop_in, z_rab_stop),
        (r_stop_in, z_stop_knee),
        (r_in_shell, z_stop_taper_top),
    ]
    obj = bm_to_object(make_revolve(outer_profile, segments=148), "P04_monocoque_v9", col)

    # 2. 6 处向内凸出 43° 楔形旋卡爪（[30, 90, 150, 210, 270, 330°], 弧宽 12°, r_in=105.00, 倒打 42° 零悬垂！）
    lug_half = float(seal["bayonet_lug_arc_deg"]) * 0.5     # 6.0°
    lug_ri = float(seal["bayonet_lug_r_in"])                # 105.00
    lug_z0 = float(seal["bayonet_lug_z_bot"])               # 76.0
    lug_z1 = float(seal["bayonet_lug_z_flat_top"])          # 78.5
    lug_z2 = float(seal["bayonet_lug_z_taper_top"])         # 80.5 (41.99° <= 43°!)
    claw_bms = []
    claw_prof = [
        (lug_ri, lug_z0),
        (rab_p04_ri + 0.8, lug_z0),
        (rab_p04_ri + 0.8, lug_z2),
        (rab_p04_ri, lug_z2),
        (lug_ri, lug_z1),
    ]
    for lock_deg in d["bayonet_lock_angles_deg"]:
        claw_bms.append(make_revolve(claw_prof, segments=10, angle_start_deg=lock_deg - lug_half, angle_span_deg=2.0 * lug_half))
    boolean_batch(obj, claw_bms, operation="UNION")

    # 3. 中心单壁流线芯筒（外锥 z=94.0→110.0, 顶仓外径扩至 r=53.0 -> 1.4 mm 槽后实壁 2.00 >= 1.60 mm！）
    hub_r_out = float(mp["hub_r_out"])                      # 43.5
    hub_r_in = float(mp["hub_r_in"])                        # 37.5
    pod_bore_r = d["p04_pod_bore_r"]                        # 49.6
    pod_outer_r = float(mp["pod_outer_r"])                  # 53.0
    z_funnel_in_top = d["z_funnel_in_top"]                  # 110.0
    z_funnel_in_bot = d["z_funnel_in_bot"]                  # 96.561
    r_seal_in = float(mp["motor_stator_seal_flange_r_in"])  # 34.5
    seal_taper_deg = float(mp["motor_stator_seal_flange_taper_deg"])  # 39.0
    z_seal_taper_top = z_mot_seat + (hub_r_in - r_seal_in) / math.tan(math.radians(seal_taper_deg))  # 90.405

    core_profile = [
        (pod_bore_r, z_gr_top + 0.25),
        (pod_outer_r, z_gr_top + 0.25),
        (pod_outer_r, z_cone_top),
        (hub_r_out, z_cone_bot),
        (hub_r_out, z_mot - 0.25),
        (r_seal_in, z_mot - 0.25),
        (r_seal_in, z_mot_seat),
        (hub_r_in, z_seal_taper_top),
        (hub_r_in, z_funnel_in_bot),
        (pod_bore_r, z_funnel_in_top),
    ]
    apply_boolean(obj, bm_to_object(make_revolve(core_profile, segments=140), "_tmp_p04_core"), operation="UNION", remove_tool=True)

    # 4. 4 座 44.5° 无膜电机牛腿（45/135/225/315°）
    pier_bms = [_build_motor_corbel_pier_bm_v9(params, d, deg) for deg in d["motor_pier_angles_deg"]]
    boolean_batch(obj, pier_bms, operation="UNION")

    # 5. 11 片质数 0.0° 纯径向 + 44° 刀口静子叶片（k=0 为 180° 内置空心暗线管主梁；k=1..10 为 0° 刀口静子叶片）
    n_vanes = int(mp["stator_vanes_n"])                     # 11
    base_ang0 = float(mp["stator_vane_base_angle_deg"])     # 180.0
    vane_w = float(mp["stator_vane_w"])                     # 1.86
    skew_deg = float(mp["stator_vane_skew_deg"])            # 0.0
    r_piv = float(mp["stator_vane_pivot_r"])                # 76.0
    dc_spoke_hw = float(mp["dc5525_spoke_w"]) * 0.5         # 6.25 (宽 12.50 -> 两侧壁各 2.50 mm 4 线实壁!)
    dc_lo_hw = float(mp["dc5525_lower_diffuser_web_w"]) * 0.5  # 1.86 (厚 3.72)
    z_cond_hous_bot = float(mp.get("dc5525_conduit_housing_z_bot", 117.50))  # 117.50
    z_fair_bot = z_cond_hous_bot - (dc_spoke_hw - dc_lo_hw) / math.tan(math.radians(44.0))  # 112.95
    r_rab_rel = float(seal["rabbet_p02_r_in"]) - 0.78       # 102.50

    # 5a. k=0 180° 空心暗线管主梁：
    #     下腹板 3.72 mm 带 44° 进风刀口 + 44° 平顺扩宽至 12.50 mm 上空心管壳（z=117.5..130.35，顶面 100% 封闭无黑线！）
    dc_knife_dz = (dc_lo_hw - 0.20) / math.tan(math.radians(44.0))  # 1.72 mm
    dc_lo_rings = [
        [(-r_rab_rel, -0.20, z_mot), (-(hub_r_out - 1.4), -0.20, z_mot),
         (-(hub_r_out - 1.4), +0.20, z_mot), (-r_rab_rel, +0.20, z_mot)],
        [(-r_rab_rel, -dc_lo_hw, z_mot + dc_knife_dz), (-(hub_r_out - 1.4), -dc_lo_hw, z_mot + dc_knife_dz),
         (-(hub_r_out - 1.4), +dc_lo_hw, z_mot + dc_knife_dz), (-r_rab_rel, +dc_lo_hw, z_mot + dc_knife_dz)],
        [(-r_rab_rel, -dc_lo_hw, z_rab_stop + 0.5), (-(hub_r_out - 1.4), -dc_lo_hw, z_rab_stop + 0.5),
         (-(hub_r_out - 1.4), +dc_lo_hw, z_rab_stop + 0.5), (-r_rab_rel, +dc_lo_hw, z_rab_stop + 0.5)],
    ]
    bm_dc_lo_bot = make_loft_closed(dc_lo_rings, cap_start=True, cap_end=True)
    bm_dc_lo_up = make_box(-(r_in_shell + 1.0), -(hub_r_out - 1.4), -dc_lo_hw, dc_lo_hw, z_rab_stop, z_fair_bot + 0.3)
    # 44° 渐扩段 + 上空心管壳（一体放样，0 共面 0 悬垂）
    x_hi_out = -(r_in_shell + 1.0)
    x_hi_in = -(pod_outer_r - 1.5)
    bm_dc_hi = make_loft_closed([
        [(x_hi_out, -dc_lo_hw, z_fair_bot), (x_hi_in, -dc_lo_hw, z_fair_bot),
         (x_hi_in, +dc_lo_hw, z_fair_bot), (x_hi_out, +dc_lo_hw, z_fair_bot)],
        [(x_hi_out, -dc_spoke_hw, z_cond_hous_bot), (x_hi_in, -dc_spoke_hw, z_cond_hous_bot),
         (x_hi_in, +dc_spoke_hw, z_cond_hous_bot), (x_hi_out, +dc_spoke_hw, z_cond_hous_bot)],
        [(x_hi_out, -dc_spoke_hw, z_gr_top + 0.35), (x_hi_in, -dc_spoke_hw, z_gr_top + 0.35),
         (x_hi_in, +dc_spoke_hw, z_gr_top + 0.35), (x_hi_out, +dc_spoke_hw, z_gr_top + 0.35)],
    ], cap_start=True, cap_end=True)
    apply_boolean(obj, bm_to_object(bm_dc_lo_up, "_tmp_dc_lu"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_dc_lo_bot, "_tmp_dc_lb"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_dc_hi, "_tmp_dc_hi"), operation="UNION", remove_tool=True)

    # 5b. k=1..10 0.0° 纯径向 + 44° 锐利进风刀口静子叶片（支持 stator_inlet_bend_deg=±42° 一键脱旋！）
    vane_bms = [
        _build_stator_vane_bm_v91(
            params, d,
            base_angle_deg=base_ang0 + k * (360.0 / n_vanes),
            blade_w=vane_w, skew_deg=skew_deg, r_pivot=r_piv,
        )
        for k in range(1, n_vanes)
    ]
    boolean_batch(obj, vane_bms, operation="UNION")

    # 5c. 顶部出风栅段 z=120..130 mm 10 条 1.24 mm 精确 2 线左右镜像对称 ±34.0° 切向抗扭桁架拉筋
    #     （0° 悬垂直贴热床，距 180° 暗线管 >16 mm，消除 0° 径向静子 Rz 扭转软模态，f1_rigid 71.6 -> 177+ Hz！）
    if mp.get("antitorsion_truss_enabled", True):
        tr_z0 = float(mp.get("antitorsion_truss_z_bot_mm", 120.0))
        tr_z1 = z_gr_top + 0.35
        tr_w = float(mp.get("antitorsion_truss_w_mm", 1.24))
        tr_skew_abs = float(mp.get("antitorsion_truss_skew_deg", 34.0))
        tr_r_piv = float(mp.get("antitorsion_truss_pivot_r_mm", 62.0))
        tr_knife_deg = float(mp.get("antitorsion_truss_knife_deg", 44.0))
        tr_hw = 0.5 * tr_w
        tr_hw_tip = 0.12
        tr_z_knife = tr_z0 + (tr_hw - tr_hw_tip) / math.tan(math.radians(tr_knife_deg))
        tr_ri = pod_outer_r - 1.4                           # 51.60 (> 51.00 卡口槽底留 +0.60 mm!)
        tr_ro = r_in_shell + 0.9                            # 109.42 (深嵌 2.48 外环!)

        truss_bms = []
        for k in range(1, n_vanes):
            ang_deg = base_ang0 + k * (360.0 / n_vanes)
            sgn = (+1 if k % 2 == 1 else -1) if k <= 5 else (-1 if (n_vanes - k) % 2 == 1 else +1)
            skew = math.radians(sgn * tr_skew_abs)
            cs_t, ss_t = math.cos(skew), math.sin(skew)
            ca_t, sa_t = math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))

            def _tr_s_for_r(r_t: float, v_o: float) -> float:
                b = 2.0 * tr_r_piv * cs_t
                c = tr_r_piv * tr_r_piv + v_o * v_o - 2.0 * tr_r_piv * v_o * ss_t - r_t * r_t
                return (-b + math.sqrt(max(1e-6, b * b - 4.0 * c))) * 0.5

            tr_rings = []
            for zv, hw_v in ((tr_z0, tr_hw_tip), (tr_z_knife, tr_hw), (tr_z1, tr_hw)):
                s_im = _tr_s_for_r(tr_ri, -hw_v)
                s_ip = _tr_s_for_r(tr_ri, +hw_v)
                s_om = _tr_s_for_r(tr_ro, -hw_v)
                s_op = _tr_s_for_r(tr_ro, +hw_v)
                pts_l = [
                    (tr_r_piv + s_im * cs_t + hw_v * ss_t, s_im * ss_t - hw_v * cs_t),
                    (tr_r_piv + s_om * cs_t + hw_v * ss_t, s_om * ss_t - hw_v * cs_t),
                    (tr_r_piv + s_op * cs_t - hw_v * ss_t, s_op * ss_t + hw_v * cs_t),
                    (tr_r_piv + s_ip * cs_t - hw_v * ss_t, s_ip * ss_t + hw_v * cs_t),
                ]
                tr_rings.append([(px * ca_t - py * sa_t, px * sa_t + py * ca_t, zv) for px, py in pts_l])
            truss_bms.append(make_loft_closed(tr_rings, cap_start=True, cap_end=True))
        boolean_batch(obj, truss_bms, operation="UNION")

    # 6. 8 道 1.24 mm (精确 2 线!) × 5.0 mm 深防手指同心顶栅环（净缝 5.12 ≤ 5.80 mm，开孔率 ~78%，向上微延 0.35 待统一平切消共面）
    gr_w = float(mp["grille_ring_w"])                       # 1.24
    ring_bms = [
        make_revolve([
            (rc - 0.5 * gr_w, z_gr_ring_bot), (rc + 0.5 * gr_w, z_gr_ring_bot),
            (rc + 0.5 * gr_w, z_gr_top + 0.35), (rc - 0.5 * gr_w, z_gr_top + 0.35),
        ], segments=120)
        for rc in d["grille_ring_radii"]
    ]
    boolean_batch(obj, ring_bms, operation="UNION")

    # 7. 180° 背面紧凑暗线脊（r_out=120.0, w=11.2, 待统一平切 z_joint/z_gr_top）+ 唯一 1 颗 171.5° 防退止动 M4 承耳
    c_r_center = float(hs["rear_cable_bore_center_r"])      # 117.0
    c_r_out = float(hs["rear_cable_spine_r_out"])           # 120.0
    spine_hw = float(hs["rear_cable_spine_w"]) * 0.5        # 5.60
    bm_p04_spine = make_c_spine_solid_along_path(
        [(-c_r_center, 0.0, z_joint - 0.15), (-c_r_center, 0.0, z_gr_top + 0.35)],
        [(-1.0, 0.0), (-1.0, 0.0)],
        inner_embed_dist=(c_r_center - r_in_shell - 1.2),
        outer_dist=(c_r_out - c_r_center),
        half_width=spine_hw,
        outer_bevel=0.9,
    )
    apply_boolean(obj, bm_to_object(bm_p04_spine, "_tmp_p04_sp"), operation="UNION", remove_tool=True)

    m4_ang = float(seal["antirot_m4_angle_deg"])            # 171.5
    m4_r = float(seal["antirot_m4_bolt_r"])                 # 117.0
    m4_ear_r = 6.2
    m4_t = float(seal["antirot_m4_p04_t"])                  # 4.0
    m4_taper = float(seal["antirot_m4_p04_taper_deg"])      # 42.0
    r_tip_m4 = m4_r + m4_ear_r                              # 123.2
    r_top_out_m4 = r_out - 0.55                             # 110.45
    dz_m4_top = (r_tip_m4 - r_top_out_m4) / math.tan(math.radians(m4_taper))
    poly_full_m4 = _make_rounded_ear_polygon_xy(r_in_shell + 0.8, m4_r, m4_ear_r, n_arc=14)
    poly_top_m4 = [
        (r_in_shell + 0.8 + (r_top_out_m4 - (r_in_shell + 0.8)) * max(0.0, (px - (r_in_shell + 0.8)) / (r_tip_m4 - (r_in_shell + 0.8))),
         py * (4.6 / m4_ear_r))
        for px, py in poly_full_m4
    ]
    bm_m4_p04 = make_loft_closed([
        [(px, py, z_joint - 0.15) for px, py in poly_full_m4],
        [(px, py, z_joint + m4_t) for px, py in poly_full_m4],
        [(px, py, z_joint + m4_t + dz_m4_top) for px, py in poly_top_m4],
    ], cap_start=True, cap_end=True)
    bmesh.ops.triangulate(bm_m4_p04, faces=bm_m4_p04.faces[:], quad_method="FIXED", ngon_method="EAR_CLIP")
    bmesh.ops.rotate(bm_m4_p04, verts=bm_m4_p04.verts[:], matrix=Matrix.Rotation(math.radians(m4_ang), 3, "Z"))
    bmesh.ops.recalc_face_normals(bm_m4_p04, faces=bm_m4_p04.faces[:])
    apply_boolean(obj, bm_to_object(bm_m4_p04, "_tmp_p04_m4ear"), operation="UNION", remove_tool=True)

    # 8. 减材（全机 0 牺牲膜！）
    cuts_g1, cuts_g2, cuts_g3, cuts_g4 = [], [], [], []
    tan42 = math.tan(math.radians(42.0))

    # 8a. 171.5° 防退 M4 沉孔 + 两步无膜桥 + 通孔
    cb_r = float(seal["antirot_m4_p04_cb_d"]) * 0.5         # 4.8 (Ø9.6)
    ear_step = float(seal["antirot_m4_two_step_bridge_h"])  # 0.40
    z_ear_top = z_joint + m4_t                              # 79.5
    r_m4 = 2.20
    m4_rad = math.radians(m4_ang)
    cx_m4, cy_m4 = m4_r * math.cos(m4_rad), m4_r * math.sin(m4_rad)

    bm_cb = make_cylinder(cb_r, z_ear_top, z_joint + 25.0, segments=36)
    bmesh.ops.rotate(bm_cb, verts=bm_cb.verts[:], matrix=Matrix.Rotation(m4_rad + math.pi / 36.0, 3, "Z"))
    bmesh.ops.translate(bm_cb, verts=bm_cb.verts[:], vec=(cx_m4, cy_m4, 0.0))
    cuts_g1.append(bm_cb)

    bm_es1 = make_box(m4_r - r_m4, m4_r + r_m4, -4.25, 4.25, z_ear_top - ear_step, z_ear_top + 0.05)
    bmesh.ops.rotate(bm_es1, verts=bm_es1.verts[:], matrix=Matrix.Rotation(m4_rad, 3, "Z"))
    cuts_g2.append(bm_es1)

    bm_es2 = make_box(m4_r - r_m4, m4_r + r_m4, -r_m4, r_m4, z_ear_top - 2.0 * ear_step, z_ear_top - ear_step + 0.05)
    bmesh.ops.rotate(bm_es2, verts=bm_es2.verts[:], matrix=Matrix.Rotation(m4_rad, 3, "Z"))
    cuts_g3.append(bm_es2)

    cuts_g4.append(make_cylinder(r_m4, z_joint - 1.5, z_ear_top - 2.0 * ear_step + 0.05, segments=28, center_xy=(cx_m4, cy_m4)))

    # 8b. 4 座电机牛腿清角通道 + 两步正交无膜桥亮孔（支持可选 Ø6×Ø4.2×10 mm 金属防蠕变限压套管参数化扩孔）
    sleeve_od = float(mp.get("motor_compression_limiter_sleeve_od_mm", 0.0))
    slot_w = max(float(mp["motor_slot_w"]), sleeve_od)      # 默认 4.5 mm（改 6.2 即直装防蠕变套管！）
    slot_hw = 0.5 * slot_w                                  # 2.25
    ch_hw = float(mp["m4_washer_slot_w"]) * 0.5             # 5.20
    mot_step = float(mp["motor_two_step_bridge_h"])         # 0.40
    r_sl_min = float(mp["motor_step1_r_min"])               # 26.3
    r_sl_max = float(mp["motor_step1_r_max"])               # 31.7
    if sleeve_od > 5.4:
        r_sl_mid = 0.5 * (r_sl_min + r_sl_max)
        r_sl_min = r_sl_mid - 0.5 * sleeve_od
        r_sl_max = r_sl_mid + 0.5 * sleeve_od

    for deg in d["motor_pier_angles_deg"]:
        ang = math.radians(deg)
        # 外端止于 hub_r_in + 0.8 (38.3) 与内壁明显交叉绝不掠切 r=37.5 圆柱，内端至 r_seal_in - 1.2 (33.3) 绝不掠切 39° 密封环！
        bm_clr = make_box(r_seal_in - 1.2, hub_r_in + 0.8, -ch_hw, +ch_hw, z_mot_seat, z_seal_taper_top + 2.5)
        bmesh.ops.rotate(bm_clr, verts=bm_clr.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        cuts_g1.append(bm_clr)

        bm_ms1 = make_box(r_sl_min, r_sl_max, -ch_hw, +ch_hw, z_mot_seat - mot_step, z_mot_seat + 0.50)
        bmesh.ops.rotate(bm_ms1, verts=bm_ms1.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        cuts_g2.append(bm_ms1)

        bm_ms2 = make_box(r_sl_min, r_sl_max, -slot_hw, +slot_hw, z_mot_seat - 2.0 * mot_step, z_mot_seat - mot_step + 0.05)
        bmesh.ops.rotate(bm_ms2, verts=bm_ms2.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        cuts_g3.append(bm_ms2)

        bm_ms3 = make_rounded_rect_prism(
            cx=0.5 * (r_sl_min + r_sl_max), cy=0.0,
            wx=(r_sl_max - r_sl_min), wy=slot_w,
            corner_r=0.45,
            z0=z_mot - 1.5, z1=z_mot_seat - 2.0 * mot_step + 0.05,
            arc_segs=5,
        )
        bmesh.ops.rotate(bm_ms3, verts=bm_ms3.verts[:], matrix=Matrix.Rotation(ang, 3, "Z"))
        cuts_g4.append(bm_ms3)

    # 8c. 180° 同心圆弧拱顶硬橡胶护套大腔（外圆弧 r = 40.78 <= 40.85 -> 保证全周含角部气密外壁严格 >= 2.72 > 2.65 mm！）
    boot_hw = float(mp["motor_boot_pocket_w"]) * 0.5        # 8.0
    boot_h = float(mp["motor_boot_pocket_h"])               # 20.5
    boot_r_arc = min(float(mp["motor_boot_pocket_r_out"]), hub_r_out - 2.70)  # 40.80 mm
    boot_arch_deg = float(mp["motor_boot_pocket_arch_deg"]) # 42.0
    cuts_g1.append(make_concentric_arch_boot_pocket_v9(
        r_outer_arc=boot_r_arc,
        x_inner=-(r_seal_in - 3.0),
        half_w=boot_hw,
        z_bot=z_mot - 2.0,
        z_rect_top=z_mot + boot_h,
        arch_deg=boot_arch_deg,
    ))

    # 8d. v9.1 废弃顶面敞口 S 弯槽！改用 180° 主梁内置 7.5×6.87 mm 44° 尖拱空心暗线管（顶面留 2.40 mm 纯净实壁，0 外露黑线！）
    cond_w = float(mp.get("dc5525_conduit_w_mm", 7.50))
    cond_sh = float(mp.get("dc5525_conduit_side_h_mm", 3.50))
    cond_arch = float(mp.get("dc5525_conduit_arch_deg", 44.0))
    cond_crown = float(mp.get("dc5525_conduit_arch_crown_w_mm", 1.00))
    z_cond_top = d["z_conduit_top"]                         # 127.60
    cuts_g1.append(make_inverted_arch_conduit_along_x(
        x0=-c_r_center,
        x1=-(pod_bore_r - 2.5),
        width=cond_w,
        z_top=z_cond_top,
        side_h=cond_sh,
        arch_deg=cond_arch,
        crown_w=cond_crown,
    ))

    # 8e. 180° 后背竖直 C 形暗线槽（严格止于 z_cond_top=127.60，脊顶留 2.40 mm 封顶从顶面 100% 不可见！）+ 44° 内部顺滑转角
    c_bore_r = float(hs["rear_cable_bore_d"]) * 0.5         # 2.65
    c_mouth = float(hs["rear_cable_mouth_w"])               # 4.45
    c_chamf = float(hs.get("rear_cable_mouth_chamfer_mm", 0.35))
    cuts_g2.append(make_c_channel_cutout_along_path(
        [(-c_r_center, 0.0, z_joint - 1.5), (-c_r_center, 0.0, z_cond_top)],
        [(-1.0, 0.0), (-1.0, 0.0)],
        bore_r=c_bore_r, mouth_w=c_mouth, entry_chamfer=c_chamf, outer_extend=5.0,
    ))

    # 44° 内拐角顺滑穿线倒角（倒放打印 44° 向上收缩，0 悬垂！宽 5.5 mm、上延至 z_cond_pk+3.2 确保 Ø5 线缆拐弯 0 碰壁）
    z_cond_pk = d["z_conduit_peak"]                         # 120.735
    turn_dx = 6.0
    turn_dz = turn_dx / math.tan(math.radians(44.0))        # 6.213
    turn_xz = [
        (-c_r_center - 0.5, z_cond_pk + 3.2),
        (-c_r_center + turn_dx, z_cond_pk + 3.2),
        (-c_r_center, z_cond_pk + 3.2 - turn_dz),
        (-c_r_center - 0.5, z_cond_pk + 3.2 - turn_dz),
    ]
    bm_turn = bmesh.new()
    tr0 = [bm_turn.verts.new((x, -(c_bore_r + 0.15), z)) for x, z in turn_xz]
    tr1 = [bm_turn.verts.new((x, +(c_bore_r + 0.15), z)) for x, z in turn_xz]
    for i in range(4):
        j = (i + 1) % 4
        bm_turn.faces.new([tr0[i], tr0[j], tr1[j], tr1[i]])
    ft0 = bm_turn.faces.new(list(reversed(tr0)))
    ft1 = bm_turn.faces.new(tr1)
    bmesh.ops.triangulate(bm_turn, faces=[ft0, ft1])
    bmesh.ops.recalc_face_normals(bm_turn, faces=bm_turn.faces[:])
    cuts_g3.append(bm_turn)

    # 8f. Ø99.2 顶仓内壁 3 处不等分旋扣 L 槽 (0/110/235°) + 55° 锁舌槽
    r_slot_in = pod_bore_r - 1.2
    r_slot_out = d["p04_bayonet_slot_r_out"]                # 51.3
    z_sl_bot = d["p04_bayonet_slot_z_bot"]                  # 119.5
    z_sl_top = d["p04_bayonet_slot_z_top"]                  # 125.0
    z_sl_bev = z_sl_bot - (r_slot_out - r_slot_in) / tan42
    bayonet_entry_bms = []
    bayonet_arc_bms = []
    for ang_deg in d["twist_entry_angles_deg"]:
        bayonet_entry_bms.append(make_revolve([
            (r_slot_in, z_sl_bev), (r_slot_out, z_sl_bot),
            (r_slot_out, z_gr_top + 1.2), (r_slot_in, z_gr_top + 1.2),
        ], segments=10, angle_start_deg=ang_deg - 5.2, angle_span_deg=10.4))
        bayonet_arc_bms.append(make_revolve([
            (r_slot_in, z_sl_bev), (r_slot_out, z_sl_bot),
            (r_slot_out, z_sl_top), (r_slot_in, z_sl_top),
        ], segments=22, angle_start_deg=ang_deg - d["twist_rot_deg"] - 4.8, angle_span_deg=d["twist_rot_deg"] + 9.2))

    tab_deg = d["twist_tab_angle_deg"]                      # 55.0
    z_tab_bot = z_gr_top - 5.0                              # 125.0
    bayonet_entry_bms.append(make_revolve([
        (r_slot_in, z_tab_bot - (r_slot_out - r_slot_in) / tan42),
        (r_slot_out, z_tab_bot),
        (r_slot_out, z_gr_top + 1.2),
        (r_slot_in, z_gr_top + 1.2),
    ], segments=10, angle_start_deg=tab_deg - 5.0, angle_span_deg=10.0))

    boolean_batch(obj, cuts_g1, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g2, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g3, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g4, operation="DIFFERENCE")
    boolean_batch(obj, bayonet_entry_bms, operation="DIFFERENCE")
    boolean_batch(obj, bayonet_arc_bms, operation="DIFFERENCE")

    # 8g. 修齐底面 z=75.50、电机贴合面 z=76.50 (r<=45.0) 与顶面 z=130.00（100% 消共面平切！）
    for idx_t, tbm in enumerate((
        make_revolve([(0.0, z_joint - 2.0), (132.0, z_joint - 2.0), (132.0, z_joint), (0.0, z_joint)], segments=72),
        make_revolve([(0.0, z_joint - 0.5), (hub_r_out + 1.5, z_joint - 0.5), (hub_r_out + 1.5, z_mot), (0.0, z_mot)], segments=72),
        make_revolve([(0.0, z_gr_top), (132.0, z_gr_top), (132.0, z_gr_top + 2.0), (0.0, z_gr_top + 2.0)], segments=72),
    )):
        apply_boolean(obj, bm_to_object(tbm, f"_tmp_p04_tr{idx_t}"), operation="DIFFERENCE", remove_tool=True)

    # 8h. 打印贴床端（z_grille_top 缸口内沿）0.5×44° 防象脚倒角（P05 仓口 360° 全倒角 + 外壳内沿避开 180° 暗线梁平滑倒角！）
    ef_c = float(mp.get("bed_elephant_foot_chamfer_mm", 0.50))
    ef_deg = float(mp.get("bed_elephant_foot_chamfer_deg", 44.0))
    ef_dz = ef_c / math.tan(math.radians(ef_deg))           # 0.518 mm (44° 严格 <= 45°!)
    bm_ef_pod = make_revolve([
        (pod_bore_r - 1.0, z_gr_top + 0.5),
        (pod_bore_r + ef_c, z_gr_top + 0.5),
        (pod_bore_r + ef_c, z_gr_top),
        (pod_bore_r, z_gr_top - ef_dz),
        (pod_bore_r - 1.0, z_gr_top - ef_dz),
    ], segments=140)
    bm_ef_sh = make_revolve([
        (r_in_shell - 0.8, z_gr_top + 0.5),
        (r_in_shell + ef_c, z_gr_top + 0.5),
        (r_in_shell + ef_c, z_gr_top),
        (r_in_shell, z_gr_top - ef_dz),
        (r_in_shell - 0.8, z_gr_top - ef_dz),
    ], segments=140, angle_start_deg=183.4, angle_span_deg=353.2)
    apply_boolean(obj, bm_to_object(bm_ef_pod, "_tmp_p04_ef_pod"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_ef_sh, "_tmp_p04_ef_sh"), operation="DIFFERENCE", remove_tool=True)

    # 清理极微米退化边（< 1e-4 mm），防止 float32 二进制 STL 量化合并产生 0 面积退化三角面
    bm_clean_p04 = bmesh.new()
    bm_clean_p04.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm_clean_p04, verts=bm_clean_p04.verts[:], dist=1e-4)
    bmesh.ops.dissolve_degenerate(bm_clean_p04, dist=1e-4, edges=bm_clean_p04.edges[:])
    bmesh.ops.recalc_face_normals(bm_clean_p04, faces=bm_clean_p04.faces[:])
    bm_clean_p04.to_mesh(obj.data)
    bm_clean_p04.free()
    obj.data.update()

    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


# =============================================================================
# 4. P05_pod_lid_kpwm_v9（Ø105×27.0 mm 齐平一体化 + 方案 A 精确开孔 + 153°..187° 豁口）
# =============================================================================

def build_p05_pod_lid_v9(params: dict, d: dict, col, mode_override: Optional[str] = None) -> Tuple[bpy.types.Object, Matrix]:
    eb = params["electronics_bay"]
    mode = (mode_override or params.get("p05_mode", "kpwm")).lower()
    is_kpwm = (mode == "kpwm")

    z_bot = d["z_p05_bot"]                                  # 111.5
    z_gr_top = d["z_grille_top"]                            # 130.0
    z_top = d["z_p05_top"]                                  # 138.5

    r_up_out = float(eb["d"]) * 0.5                         # 52.5 (OD 105.0 与 P04 齐平!)
    r_up_in = float(eb["d_id"]) * 0.5                       # 50.14 (ID 100.28)
    r_sink_out = d["p05_sink_r"]                            # 49.2 (OD 98.4)
    r_sink_in = float(eb["d_sink_id"]) * 0.5                # 47.34 (ID 94.68, wall 1.86!)
    top_chamf = float(eb.get("top_chamfer_mm", 1.0))

    plate_t = d["kpwm_top_plate_t"] if is_kpwm else float(eb["knob_compat"]["top_shaft_wall_t"])
    z_plate_in = z_top - plate_t                            # 136.60

    tan44 = math.tan(math.radians(44.0))
    tan42 = math.tan(math.radians(42.0))
    z_step_out_top = z_gr_top + (r_up_out - r_sink_out) / tan44  # 133.42 < 137.50 (+4.08 mm!)
    z_step_in_top = z_gr_top + (r_up_in - r_sink_in) / tan44     # 132.90 < 136.60 (+3.70 mm!)
    assert z_step_out_top < z_top - top_chamf - 0.2
    assert z_step_in_top < z_plate_in - 0.2

    top_chamf_r = top_chamf * math.tan(math.radians(43.5))
    r_center_start = 0.0 if is_kpwm else (float(eb["knob_compat"]["shaft_hole_d"]) * 0.5)
    profile = [
        (r_center_start, z_top),
        (r_up_out - top_chamf_r, z_top),
        (r_up_out, z_top - top_chamf),
        (r_up_out, z_step_out_top),
        (r_sink_out, z_gr_top),
        (r_sink_out, z_bot),
        (r_sink_in, z_bot),
        (r_sink_in, z_gr_top),
        (r_up_in, z_step_in_top),
        (r_up_in, z_plate_in),
        (r_center_start, z_plate_in),
    ]
    obj_name = "P05_pod_lid_kpwm_v9" if is_kpwm else "P05_pod_lid_knob_v9"
    obj = bm_to_object(make_revolve(profile, segments=120), obj_name, col)

    # 2. 3 个不等分旋扣卡耳（锁紧角 340/90/215°，r_lug_out=50.65 咬入 1.05 mm 留 +0.35 mm 间隙！）
    r_lug_out = d["p04_bayonet_slot_r_out"] - 0.35          # 50.65 (槽底 r=51.00, 槽后壁 2.00 >= 1.60 mm!)
    z_lug_bot = d["p04_bayonet_slot_z_bot"] + 0.4           # 119.9
    z_lug_top = z_lug_bot + 2.4                             # 122.3
    z_lug_ramp = z_lug_top + (r_lug_out - r_sink_out) / tan42  # 124.19 < 125.0!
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

    # 3. 29°..58° 贴床固支周向弧形悬臂锁舌 + 55° 锁齿 + 外伸 1.6 mm 指托
    tab_deg = d["twist_tab_angle_deg"]                      # 55.0
    tab_root = float(eb.get("twist_lock_tab_root_angle_deg", 29.0))
    tab_free = float(eb.get("twist_lock_tab_free_angle_deg", 58.0))
    r_catch = float(eb.get("twist_lock_tab_catch_r_mm", 50.9))
    pad_out = float(eb.get("twist_lock_finger_pad_out_mm", 1.6))
    dz_catch_ramp = (r_catch - r_sink_out) / tan42
    z_catch_lo = z_gr_top - 4.5                             # 125.5
    z_catch_hi = z_gr_top - 2.3                             # 127.7
    tab_prof = [
        (r_sink_out - 0.8, z_catch_lo - dz_catch_ramp),
        (r_sink_out, z_catch_lo - dz_catch_ramp),
        (r_catch, z_catch_lo),
        (r_catch, z_catch_hi),
        (r_sink_out, z_catch_hi + dz_catch_ramp),
        (r_sink_out - 0.8, z_catch_hi + dz_catch_ramp),
    ]
    lug_bms.append(make_revolve(tab_prof, segments=10, angle_start_deg=tab_deg - 3.2, angle_span_deg=6.2))

    z_pad_bot = z_gr_top + 2.4                              # 132.4
    z_pad_knee = z_pad_bot + pad_out / tan42                # 134.18 < 137.70!
    pad_chamf_h = 0.8
    pad_chamf_r = pad_chamf_h * math.tan(math.radians(43.5))
    pad_prof = [
        (r_up_out - 1.2, z_pad_bot),
        (r_up_out + pad_out, z_pad_knee),
        (r_up_out + pad_out, z_top - pad_chamf_h),
        (r_up_out + pad_out - pad_chamf_r, z_top),
        (r_up_out - 1.2, z_top),
    ]
    lug_bms.append(make_revolve(pad_prof, segments=10, angle_start_deg=tab_deg - 3.2, angle_span_deg=6.2))
    boolean_batch(obj, lug_bms, operation="UNION")

    # 4. 减材：参数化 XY-KPWM 方案 A 防晃工字/凸耳开孔 + 153°..187° 豁口 + 悬臂释放切口
    cuts_a, cuts_b = [], []
    clip_notch_bm = None
    if is_kpwm:
        cuts_a.append(make_rounded_rect_prism(
            cx=0.0, cy=0.0,
            wx=d["kpwm_cutout_wid_eff"], wy=d["kpwm_cutout_len_eff"],
            corner_r=d["kpwm_corner_r"],
            z0=z_plate_in - 2.0, z1=z_top + 2.0, arc_segs=8,
        ))
        cn_w = float(d.get("kpwm_clip_notch_w_eff", 0.0))
        cn_l = float(d.get("kpwm_clip_notch_total_len_eff", 0.0))
        cn_r = float(d.get("kpwm_clip_notch_corner_r", d["kpwm_corner_r"]))
        if cn_w > 1.0 and cn_l > d["kpwm_cutout_len_eff"] + 0.1:
            clip_notch_bm = make_rounded_rect_prism(
                cx=0.0, cy=0.0, wx=cn_w, wy=cn_l, corner_r=cn_r,
                z0=z_plate_in - 2.3, z1=z_top + 2.3, arc_segs=8,
            )
    else:
        r_sh = float(eb["knob_compat"]["shaft_hole_d"]) * 0.5
        cuts_b.append(make_box(r_sh - 0.5, r_sh + 1.2, -0.65, 0.65, z_plate_in - 1.0, z_top + 1.0))

    n_a0 = float(eb.get("dc5525_skirt_notch_angle_start_deg", 153.0))
    n_a1 = float(eb.get("dc5525_skirt_notch_angle_end_deg", 187.0))
    cuts_a.append(make_revolve([
        (r_sink_in - 2.0, z_bot - 1.0), (r_sink_out + 2.0, z_bot - 1.0),
        (r_sink_out + 2.0, z_gr_top - 0.2), (r_sink_in - 2.0, z_gr_top - 0.2),
    ], segments=20, angle_start_deg=n_a0, angle_span_deg=(n_a1 - n_a0)))

    tab_t = float(eb.get("twist_lock_tab_radial_t_mm", 2.48))
    r_arm_in = r_up_out - tab_t                             # 50.02
    cuts_b.append(make_revolve([
        (r_arm_in - 2.4, z_plate_in - 0.5), (r_arm_in, z_plate_in - 0.5),
        (r_arm_in, z_top + 1.5), (r_arm_in - 2.4, z_top + 1.5),
    ], segments=18, angle_start_deg=tab_root, angle_span_deg=(tab_free - tab_root + 2.5)))

    cuts_b.append(make_revolve([
        (r_sink_in - 2.0, z_bot - 1.0), (r_up_out + 3.0, z_bot - 1.0),
        (r_up_out + 3.0, z_top + 1.5), (r_sink_in - 2.0, z_top + 1.5),
    ], segments=6, angle_start_deg=tab_free, angle_span_deg=2.5))

    z_skirt_cut_top = z_catch_lo - dz_catch_ramp - 0.3
    bm_under_skirt = make_revolve([
        (r_sink_in - 2.0, z_bot - 1.0), (r_sink_out + 2.0, z_bot - 1.0),
        (r_sink_out + 2.0, z_skirt_cut_top), (r_sink_in - 2.0, z_skirt_cut_top),
    ], segments=18, angle_start_deg=tab_root + 6.0, angle_span_deg=(tab_free + 2.5 - (tab_root + 6.0)))

    boolean_batch(obj, cuts_a, operation="DIFFERENCE")
    if clip_notch_bm is not None:
        apply_boolean(obj, bm_to_object(clip_notch_bm, "_tmp_p05_cn9"), operation="DIFFERENCE", remove_tool=True)
    for idx_cb, bm_cb in enumerate(cuts_b):
        apply_boolean(obj, bm_to_object(bm_cb, f"_tmp_p05_cb9_{idx_cb}"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(obj, bm_to_object(bm_under_skirt, "_tmp_p05_usk9"), operation="DIFFERENCE", remove_tool=True)

    # 严格耳切三角化消除极少数凹多边形在 BEAUTY 三角化下的跨槽自交，确保 si=0 且 float32 STL 100% 闭流形
    bm_clean_p04 = bmesh.new()
    bm_clean_p04.from_mesh(obj.data)
    bmesh.ops.triangulate(bm_clean_p04, faces=bm_clean_p04.faces[:], quad_method="FIXED", ngon_method="EAR_CLIP")
    bmesh.ops.recalc_face_normals(bm_clean_p04, faces=bm_clean_p04.faces[:])
    bm_clean_p04.to_mesh(obj.data)
    bm_clean_p04.free()
    obj.data.update()

    # 清理极微米退化边（< 1e-4 mm），防止 float32 二进制 STL 量化合并产生 0 面积退化三角面
    bm_clean_p04 = bmesh.new()
    bm_clean_p04.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm_clean_p04, verts=bm_clean_p04.verts[:], dist=1e-4)
    bmesh.ops.dissolve_degenerate(bm_clean_p04, dist=1e-4, edges=bm_clean_p04.edges[:])
    bmesh.ops.recalc_face_normals(bm_clean_p04, faces=bm_clean_p04.faces[:])
    bm_clean_p04.to_mesh(obj.data)
    bm_clean_p04.free()
    obj.data.update()

    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    return obj, print_tf


# =============================================================================
# 5. P06_flat_std_v9 (×2) & P06_flat_wire_v9 (×1) — 0.0 m 悬垂整根 0 接缝卧打立柱
# =============================================================================

def _build_p06_flat_std_bm_v9(params: dict, d: dict) -> bmesh.types.BMesh:
    """
    构造 0.0 m 悬垂整根卧打普通柱套（局部卧打坐标 x∈[0, 265.42], y∈[-5.3, +5.3], z∈[0, 10.3]）：
      - 底平宽 6.0 mm 稳贴热床，两侧 44° 建筑切面；
      - 两端各 10.0 mm 为闭合 ID 6.45 mm 截顶 44° 水滴定心硬限位环；
      - 中段为 ID 6.65 mm + 4.60 mm 朝正上 +Z 开口弹性卡槽（44° 切线过渡 0.00° 超悬垂！）。
    """
    pc = params["posts_and_clamping"]
    L = d["sleeve_len_mm"]                                  # 265.42
    w = float(pc["std_sleeve_width_mm"])                    # 10.6
    h = float(pc["std_sleeve_height_mm"])                   # 10.3
    flat_w = float(pc["std_sleeve_bed_flat_w_mm"])          # 6.0
    collar_l = float(pc["sleeve_end_collar_len_mm"])        # 10.0
    r_guide = float(pc["sleeve_guide_ring_id"]) * 0.5       # 3.225
    r_mid = float(pc["sleeve_mid_id"]) * 0.5                # 3.325
    mouth_w = float(pc["std_sleeve_clip_mouth_w_mm"])       # 4.60
    z_m6 = 0.5 * h                                          # 5.15

    prof_yz = _p06_std_outer_yz_profile(w, h, flat_w, bevel_deg=44.0)
    bm_body = make_loft_closed([
        [(0.0, y, z) for y, z in prof_yz],
        [(L, y, z) for y, z in prof_yz],
    ], cap_start=True, cap_end=True)

    o = bm_to_object(bm_body, "_tmp_p06_std9")
    # 彻底消自交方案：先沿全长切与 P06_flat_wire 同构的 3 段 44° 截顶水滴圆孔（同 32 边，si=0！），
    # 再在中段 x ∈ [collar_l, L - collar_l] 切直上 4.60 mm 梯形卡槽（平滑接 44° 水滴斜壁，0 曲线擦边、0 悬垂、si=0！）
    bm_c0 = make_truncated_teardrop_bore_along_x(r_guide, -1.0, collar_l + 0.1, 0.0, z_m6, peak_angle_deg=44.0, flat_top_w=1.40)
    bm_mm = make_truncated_teardrop_bore_along_x(r_mid, collar_l, L - collar_l, 0.0, z_m6, peak_angle_deg=44.0, flat_top_w=1.40)
    bm_c1 = make_truncated_teardrop_bore_along_x(r_guide, L - collar_l - 0.1, L + 1.0, 0.0, z_m6, peak_angle_deg=44.0, flat_top_w=1.40)

    half_m = 0.5 * mouth_w
    phi_lim = math.radians(44.0)
    y_t = r_mid * math.cos(phi_lim)
    z_t = z_m6 + r_mid * math.sin(phi_lim)
    z_thr = z_t + (y_t - half_m) / math.tan(phi_lim)        # 精确落在 44° 水滴切线上 (z=7.555)!
    c_ch = 0.35
    slot_yz = [
        (-half_m, z_thr - 0.05),
        (+half_m, z_thr - 0.05),
        (+half_m, h - c_ch),
        (+(half_m + c_ch), h),
        (+(half_m + c_ch), h + 2.0),
        (-(half_m + c_ch), h + 2.0),
        (-(half_m + c_ch), h),
        (-half_m, h - c_ch),
    ]
    bm_slot = make_loft_closed([
        [(collar_l, y, z) for y, z in slot_yz],
        [(L - collar_l, y, z) for y, z in slot_yz],
    ], cap_start=True, cap_end=True)

    apply_boolean(o, bm_to_object(bm_c0, "_tmp_p06s_c0"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(o, bm_to_object(bm_mm, "_tmp_p06s_mm"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(o, bm_to_object(bm_c1, "_tmp_p06s_c1"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(o, bm_to_object(bm_slot, "_tmp_p06s_sl"), operation="DIFFERENCE", remove_tool=True)

    bm_out = bmesh.new()
    bm_out.from_mesh(o.data)
    om = o.data
    bpy.data.objects.remove(o, do_unlink=True)
    bpy.data.meshes.remove(om, do_unlink=True)
    bmesh.ops.recalc_face_normals(bm_out, faces=bm_out.faces[:])
    return bm_out


def _build_p06_flat_wire_bm_v9(params: dict, d: dict) -> bmesh.types.BMesh:
    """
    构造 180° 后背 0.0 m 悬垂上下叠放整根卧打理线柱（x∈[0, 265.42], y∈[-5.5, +5.5], z∈[0, 18.2]）：
      - 下段 z=0..10.6：全闭合 M6 柱套（两端 10 mm ID6.45 + 中段 ID6.65，全部 44° 截顶水滴，0 悬垂！）；
      - 上段 z=10.6..18.2：DC5525 暗线 C 槽（中心 z=14.8, Ø5.30, 4.45 mm 弹性卡口朝正上 +Z，0 悬垂！）；
      - 距顶端 35.0 mm 处以 44° 顺滑停脊至 z=10.6（留足 180° 侧窗滚花螺母空间）。
    """
    pc = params["posts_and_clamping"]
    L = d["sleeve_len_mm"]                                  # 265.42
    w = float(pc["wire_sleeve_width_mm"])                   # 11.0
    flat_w = float(pc["wire_sleeve_bed_flat_w_mm"])         # 7.0
    z_m6 = float(pc["wire_sleeve_m6_center_z_print_mm"])    # 5.3
    z_cab = float(pc["wire_sleeve_cable_center_z_print_mm"])  # 14.8
    h_tot = float(pc["wire_sleeve_total_height_print_mm"])  # 18.2
    h_lo = 10.6
    collar_l = float(pc["sleeve_end_collar_len_mm"])        # 10.0
    r_guide = float(pc["sleeve_guide_ring_id"]) * 0.5       # 3.225
    r_mid = float(pc["sleeve_mid_id"]) * 0.5                # 3.325
    r_cab = float(pc["wire_sleeve_cable_bore_d"]) * 0.5     # 2.65
    cab_m = float(pc["wire_sleeve_cable_mouth_w"])          # 4.45
    cab_ch = float(pc["wire_sleeve_cable_mouth_chamfer_mm"])  # 0.35
    stop_below = float(pc["wire_sleeve_top_channel_stop_below_seal_mm"])  # 35.0
    ramp_deg = float(pc["wire_sleeve_top_channel_stop_ramp_deg"])         # 44.0

    hw = 0.5 * w                                            # 5.5
    hf = 0.5 * flat_w                                       # 3.5
    dv_bot = (hw - hf) / math.tan(math.radians(44.0))       # 2.071
    bv_top = 0.85

    def _wire_yz(z_top_v: float) -> List[Tuple[float, float]]:
        return [
            (-hf, 0.0), (+hf, 0.0),
            (+hw, dv_bot), (+hw, z_top_v - bv_top),
            (+(hw - bv_top), z_top_v), (-(hw - bv_top), z_top_v),
            (-hw, z_top_v - bv_top), (-hw, dv_bot),
        ]

    x_stop = L - stop_below                                 # 230.42
    dx_ramp = (h_tot - h_lo) / math.tan(math.radians(ramp_deg))  # 7.87 mm
    x_ramp_end = x_stop + dx_ramp                           # 238.29 < 265.42

    yz_hi = _wire_yz(h_tot)
    yz_lo = _wire_yz(h_lo)
    bm_body = make_loft_closed([
        [(0.0, y, z) for y, z in yz_hi],
        [(x_stop, y, z) for y, z in yz_hi],
        [(x_ramp_end, y, z) for y, z in yz_lo],
        [(L, y, z) for y, z in yz_lo],
    ], cap_start=True, cap_end=True)

    o = bm_to_object(bm_body, "_tmp_p06_wire9")
    # 下层全长闭合 44° 截顶水滴 M6 孔（两端 ID 6.45, 中段 ID 6.65，顶部距线孔实壁 >= 2.65 mm！）
    bm_m0 = make_truncated_teardrop_bore_along_x(r_guide, -1.0, collar_l + 0.1, 0.0, z_m6, peak_angle_deg=44.0, flat_top_w=1.20)
    bm_mm = make_truncated_teardrop_bore_along_x(r_mid, collar_l, L - collar_l, 0.0, z_m6, peak_angle_deg=44.0, flat_top_w=1.20)
    bm_m1 = make_truncated_teardrop_bore_along_x(r_guide, L - collar_l - 0.1, L + 1.0, 0.0, z_m6, peak_angle_deg=44.0, flat_top_w=1.20)
    # 上层朝正上 +Z DC5525 C 形暗槽（贯通至停脊斜坡 x_ramp_end + 1.0，线缆自然顺出！）
    bm_cab = make_upward_c_slot_along_x(
        bore_r=r_cab, mouth_w=cab_m,
        x0=-1.0, x1=x_ramp_end + 1.0,
        cy=0.0, cz=z_cab, z_top_surface=h_tot,
        entry_chamfer=cab_ch, max_overhang_deg=44.0,
    )
    apply_boolean(o, bm_to_object(bm_m0, "_tmp_p06w_m0"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(o, bm_to_object(bm_mm, "_tmp_p06w_mm"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(o, bm_to_object(bm_m1, "_tmp_p06w_m1"), operation="DIFFERENCE", remove_tool=True)
    apply_boolean(o, bm_to_object(bm_cab, "_tmp_p06w_cab"), operation="DIFFERENCE", remove_tool=True)

    # v9.1 底部（非卡槽面）对称浅减重平衡槽，减轻 PETG 不对称冷却香蕉翘曲（4 顶点斜梯形直穿 z=0 彻底消共面边 si=0，43.5° 侧壁 + 1.2 mm 微平顶 0 悬垂，距 M6 孔实壁 >= 1.275 mm！）
    if pc.get("wire_sleeve_bottom_antiwarp_groove_enabled", True):
        gw = float(pc.get("wire_sleeve_bottom_antiwarp_groove_w_mm", 2.60))        # 2.60
        gd = float(pc.get("wire_sleeve_bottom_antiwarp_groove_depth_mm", 0.70))    # 0.70
        grw = float(pc.get("wire_sleeve_bottom_antiwarp_groove_roof_w_mm", 1.20))
        tan435 = math.tan(math.radians(43.5))
        gr_hw = max(0.30, min(0.5 * grw, 0.5 * gw - gd * tan435))
        g_hw = 0.5 * gw
        g_hw_bot = g_hw + 0.5 * tan435
        x_g0, x_g1 = 14.0, L - 14.0
        g_yz = [
            (-g_hw_bot, -0.5),
            (+g_hw_bot, -0.5),
            (+gr_hw, gd),
            (-gr_hw, gd),
        ]
        bm_antiwarp = make_loft_closed([
            [(x_g0, y, z) for y, z in g_yz],
            [(x_g1, y, z) for y, z in g_yz],
        ], cap_start=True, cap_end=True)
        apply_boolean(o, bm_to_object(bm_antiwarp, "_tmp_p06w_aw"), operation="DIFFERENCE", remove_tool=True)

    bm_out = bmesh.new()
    bm_out.from_mesh(o.data)
    # 凹 C 形端面用严格 EAR_CLIP 三角化 + 微米退化清理，彻底消除假自交 (si=0!)
    bmesh.ops.triangulate(bm_out, faces=bm_out.faces[:], quad_method="FIXED", ngon_method="EAR_CLIP")
    bmesh.ops.remove_doubles(bm_out, verts=bm_out.verts[:], dist=1e-4)
    bmesh.ops.dissolve_degenerate(bm_out, dist=1e-4, edges=bm_out.edges[:])
    om = o.data
    bpy.data.objects.remove(o, do_unlink=True)
    bpy.data.meshes.remove(om, do_unlink=True)
    bmesh.ops.recalc_face_normals(bm_out, faces=bm_out.faces[:])
    return bm_out


def build_p06_filter_shims_v91(params: dict, d: dict, col_print) -> Tuple[bpy.types.Object, Matrix]:
    """
    v9.1 滤芯高度微调垫圈套组（0.50 mm ×3 + 1.00 mm ×3，套 M6 丝杆，ID 6.60 / OD 14.00 mm，解决副厂紫滤芯 ±1 mm 高度差防旁漏！）：
      - 整齐 2×3 阵列平贴 Z=0（上排 3 颗 0.50 mm 纯圆垫圈；下排 3 颗 1.00 mm 外缘带极简切平防混标识）；
      - 总包络 48.0 × 31.0 × 1.00 mm，约 0.7–1.2 g，直接并排进 Plate 4 同盘直打！
    """
    shim_cfg = params["posts_and_clamping"].get("filter_shims_v91", {})
    r_in = float(shim_cfg.get("id_mm", 6.60)) * 0.5         # 3.30
    r_out = float(shim_cfg.get("od_mm", 14.00)) * 0.5       # 7.00 (< 107.5 - 100.0 = 7.50, 绝不干涉 Ø200 滤芯!)
    thks = [float(x) for x in shim_cfg.get("thicknesses_mm", [0.50, 1.00])]
    qty_each = int(shim_cfg.get("qty_per_thickness", 3))
    pitch_x = 17.0
    pitch_y = 17.0

    shim_bms: List[bmesh.types.BMesh] = []
    for row_idx, thk in enumerate(thks):
        yc = (0.5 - row_idx) * pitch_y
        for col_idx in range(qty_each):
            xc = (col_idx - 0.5 * (qty_each - 1)) * pitch_x
            bm_w = make_revolve([
                (r_in, 0.0), (r_out, 0.0), (r_out, thk), (r_in, thk),
            ], segments=40)
            # 1.00 mm 垫圈外侧 +Y 处切 0.6 mm 极简辨识平边，手感/肉眼一秒区分 0.5 vs 1.0 mm
            if thk >= 0.85:
                o_w = bm_to_object(bm_w, "_tmp_shim")
                bm_fl = make_box(-r_out - 1.0, r_out + 1.0, r_out - 0.60, r_out + 2.0, -0.5, thk + 0.5)
                apply_boolean(o_w, bm_to_object(bm_fl, "_tmp_shim_fl"), operation="DIFFERENCE", remove_tool=True)
                bm_w = bmesh.new()
                bm_w.from_mesh(o_w.data)
                mw = o_w.data
                bpy.data.objects.remove(o_w, do_unlink=True)
                bpy.data.meshes.remove(mw, do_unlink=True)
            bmesh.ops.translate(bm_w, verts=bm_w.verts[:], vec=(xc, yc, 0.0))
            bmesh.ops.recalc_face_normals(bm_w, faces=bm_w.faces[:])
            shim_bms.append(bm_w)

    obj = _combine_disjoint_bms(shim_bms, "P06_filter_shims_v91", col_print)
    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


def build_p06_flat_sleeves_v9(
    params: dict, d: dict, col_print, col_asm
) -> Tuple[bpy.types.Object, Matrix, bpy.types.Object, Matrix, List[bpy.types.Object]]:
    pc = params["posts_and_clamping"]
    post_r = float(pc["r"])                                 # 107.5
    wire_ang_deg = float(pc["wire_post_angle_deg"])         # 180.0
    z_start = d["z_sleeve_bot"]                             # -288.42
    std_z_m6 = 0.5 * float(pc["std_sleeve_height_mm"])      # 5.15
    wire_z_m6 = float(pc["wire_sleeve_m6_center_z_print_mm"])  # 5.30

    bm_std = _build_p06_flat_std_bm_v9(params, d)
    obj_std = bm_to_object(bm_std, "P06_flat_std_v9", col_print)
    # 45° 对角线平躺导出，单件包围盒 ~195×195×10.3 mm <= 250 mm 直进 A1 热床！
    tf_std = make_print_transform(obj_std, Matrix.Rotation(math.radians(45.0), 4, "Z"), center_xy=True)

    bm_wire = _build_p06_flat_wire_bm_v9(params, d)
    obj_wire = bm_to_object(bm_wire, "P06_flat_wire_v9", col_print)
    tf_wire = make_print_transform(obj_wire, Matrix.Rotation(math.radians(45.0), 4, "Z"), center_xy=True)

    asm_objs: List[bpy.types.Object] = []
    rot_y_m90 = Matrix.Rotation(-0.5 * math.pi, 4, "Y")

    for ang_deg in d["post_angles_deg"]:
        is_wire = abs(((ang_deg - wire_ang_deg + 180.0) % 360.0) - 180.0) < 1.0
        bm_a = bmesh.new()
        bm_a.from_mesh(obj_wire.data if is_wire else obj_std.data)
        if not is_wire:
            # (x_p, y_p, z_p) -> translate(0, 0, -std_z_m6) -> RotY(-90°) -> (+r_post, 0, z_start) -> RotZ(ang)
            M = (
                Matrix.Rotation(math.radians(ang_deg), 4, "Z")
                @ Matrix.Translation((post_r, 0.0, z_start))
                @ rot_y_m90
                @ Matrix.Translation((0.0, 0.0, -std_z_m6))
            )
            tag = "std"
        else:
            # (x_p, y_p, z_p) -> translate(0, 0, -wire_z_m6) -> RotY(-90°) -> (-r_post, 0, z_start)
            M = (
                Matrix.Translation((-post_r, 0.0, z_start))
                @ rot_y_m90
                @ Matrix.Translation((0.0, 0.0, -wire_z_m6))
            )
            tag = "wire"
        bmesh.ops.transform(bm_a, matrix=M, verts=bm_a.verts[:])
        bmesh.ops.recalc_face_normals(bm_a, faces=bm_a.faces[:])
        o_a = bm_to_object(bm_a, f"ASM_P06_flat_{tag}_{int(ang_deg)}deg", col_asm)
        asm_objs.append(o_a)

    return obj_std, tf_std, obj_wire, tf_wire, asm_objs


# =============================================================================
# 6. P00 试打套件（v9.1 精简公差块 + 全直径 Ø222 旋卡实测环对 + 三厚度 XY-KPWM 卡板）
# =============================================================================

def build_p00_fit_test_v9(params: dict, d: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    seal = params["seal"]
    pc = params["posts_and_clamping"]
    eb = params["electronics_bay"]
    cfg = params["p00_fit_test_v9"]

    m4_afs = [float(x) for x in cfg["m4_hex_af_variants_mm"]]       # [7.20, 7.30, 7.40]
    m6_ids = [float(x) for x in cfg["m6_teardrop_id_variants_mm"]]  # [6.35, 6.45, 6.55]
    c_mouths = [float(x) for x in cfg["dc5525_upward_mouth_variants_mm"]]  # [4.30, 4.45, 4.60]

    # 主底板 [-54..+26] × [-36..+36] × 2.0 mm（v9.1 移除已废弃蜘蛛脚插槽，更轻更快！）
    obj = bm_to_object(make_box(-54.0, 26.0, -36.0, 36.0, 0.0, 2.0), "P00_fit_test_v9", col)

    # 1. 左下区：3× M4 正六角兜 (AF 7.20/7.30/7.40) + 两步无膜桥
    blk_m4 = make_box(-54.0, -6.0, -36.0, -18.0, 1.5, 11.45)
    # 2. 左上区：3× 卧打 44° 截顶水滴 M6 导向孔 (ID 6.35/6.45/6.55，横向贯通模拟卧打立柱!)
    blk_m6 = make_box(-54.0, -40.0, -8.0, 36.0, 1.5, 11.5)
    # 3. 中上区：3× 朝上 +Z 开口 DC5525 C 形卡槽 (mouth 4.30/4.45/4.60, bore 5.30)
    blk_c = make_box(-34.0, 2.0, 14.0, 36.0, 1.5, 9.5)
    # 4. 中下区：P05 1.40 mm 旋扣 L 槽试座（同步 v9.1 1.40 mm 槽深与 2.00 mm 后壁！）
    blk_p05 = make_box(0.0, 26.0, -36.0, -18.0, 1.5, 14.0)
    # 5. 中部：P02 单爪 43° 锥面 0.65 mm 软垫压实燕尾旋卡 L 槽试座
    blk_bay_f = make_box(-34.0, -4.0, -10.0, 8.0, 1.5, 11.5)

    boolean_batch(obj, [blk_m4, blk_m6, blk_c, blk_p05, blk_bay_f], operation="UNION")

    cuts_g1, cuts_g2, cuts_g3, cuts_g4 = [], [], [], []
    tan42 = math.tan(math.radians(42.0))
    tan43 = math.tan(math.radians(43.0))

    # 1. M4 切孔
    slot_h = float(seal["antirot_m4_nut_slot_h"])           # 5.25
    roof_t = float(seal["antirot_m4_p02_roof_t"])           # 3.2
    step_h = float(seal["antirot_m4_two_step_bridge_h"])    # 0.40
    z_s1 = 11.45 - roof_t
    z_s0 = z_s1 - slot_h
    for idx, af in enumerate(m4_afs):
        xc = -46.0 + idx * 16.0
        yc = -27.0
        bm_hp = make_semi_closed_hex_nut_pocket_v7(0.0, 11.0, af, z_s0, z_s1, 0.60, 0.12)
        bmesh.ops.rotate(bm_hp, verts=bm_hp.verts[:], matrix=Matrix.Rotation(-0.5 * math.pi, 3, "Z"))
        bmesh.ops.translate(bm_hp, verts=bm_hp.verts[:], vec=(xc, yc, 0.0))
        cuts_g1.append(bm_hp)

        bm_st1 = make_box(-0.5 * af, 0.5 * af, -2.2, 2.2, z_s1 - 0.05, z_s1 + step_h)
        bmesh.ops.translate(bm_st1, verts=bm_st1.verts[:], vec=(xc, yc, 0.0))
        cuts_g2.append(bm_st1)

        bm_st2 = make_box(-2.2, 2.2, -2.2, 2.2, z_s1 + step_h - 0.05, z_s1 + 2.0 * step_h)
        bmesh.ops.translate(bm_st2, verts=bm_st2.verts[:], vec=(xc, yc, 0.0))
        cuts_g3.append(bm_st2)

        cuts_g4.append(make_cylinder(2.2, z_s1 + 2.0 * step_h - 0.05, 13.0, segments=28, center_xy=(xc, yc)))
        cuts_g2.append(make_cylinder(2.45, -1.0, z_s0 + 0.5, segments=28, center_xy=(xc, yc)))

    # 2. 3× 卧打截顶水滴 M6 孔（沿 X 轴贯通 blk_m6）
    for idx, gid in enumerate(m6_ids):
        yc = 0.0 + idx * 14.0
        cuts_g1.append(make_truncated_teardrop_bore_along_x(0.5 * gid, -56.0, -38.0, yc, 5.5, peak_angle_deg=44.0, flat_top_w=1.35))

    # 3. 3× 朝上 +Z 开口 DC5525 C 槽（沿 Y 轴贯通 blk_c）
    c_bore_r = float(pc["wire_sleeve_cable_bore_d"]) * 0.5
    for idx, mw in enumerate(c_mouths):
        xc = -28.0 + idx * 12.0
        bm_cs = make_upward_c_slot_along_x(c_bore_r, mw, -13.0, 13.0, 0.0, 5.8, 9.5, entry_chamfer=0.35, max_overhang_deg=44.0)
        bmesh.ops.rotate(bm_cs, verts=bm_cs.verts[:], matrix=Matrix.Rotation(0.5 * math.pi, 3, "Z"))
        bmesh.ops.translate(bm_cs, verts=bm_cs.verts[:], vec=(xc, 25.0, 0.0))
        cuts_g1.append(bm_cs)

    # 4. P05 1.40 mm 旋扣 L 槽
    bay_d = float(eb["bayonet_slot_radial_depth"]) + 1.0    # 2.40
    cuts_g1.append(make_box(4.0, 13.0, -37.0, -36.0 + bay_d, 4.5, 15.5))
    l_yz = [(-37.0, 4.5), (-36.0 + bay_d, 4.5), (-36.0 + bay_d, 9.2), (-37.0, 9.2 + (bay_d + 1.0) / tan42)]
    bm_l2 = bmesh.new()
    lr0 = [bm_l2.verts.new((4.0, y, z)) for y, z in l_yz]
    lr1 = [bm_l2.verts.new((24.0, y, z)) for y, z in l_yz]
    for i in range(4):
        j = (i + 1) % 4
        bm_l2.faces.new([lr0[i], lr0[j], lr1[j], lr1[i]])
    bm_l2.faces.new(list(reversed(lr0)))
    bm_l2.faces.new(lr1)
    bmesh.ops.recalc_face_normals(bm_l2, faces=bm_l2.faces[:])
    cuts_g2.append(bm_l2)

    # 5. P02 单爪 43° 锥面 0.65 mm 压实 L 槽试座减材
    hel_ramp = float(seal["bayonet_groove_helical_ramp_mm"])  # 0.65
    cuts_g1.append(make_box(-14.0, -3.0, -11.5, -8.2, 4.5, 13.0))
    bm_bay_g = make_loft_closed([
        [(-32.0, -8.2, 4.5), (-32.0, -11.5, 4.5), (-32.0, -11.5, 7.5 + 3.3 / tan43), (-32.0, -8.2, 7.5)],
        [(-13.0, -8.2, 4.5), (-13.0, -11.5, 4.5), (-13.0, -11.5, 7.5 + hel_ramp + 3.3 / tan43), (-13.0, -8.2, 7.5 + hel_ramp)],
    ], cap_start=True, cap_end=True)
    cuts_g2.append(bm_bay_g)

    boolean_batch(obj, cuts_g1, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g2, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g3, operation="DIFFERENCE")
    boolean_batch(obj, cuts_g4, operation="DIFFERENCE")

    # 6. 右侧 2 件分离式公试扣（P05 旋扣公键 + P04 单爪楔形公试扣）
    extra_bms: List[bmesh.types.BMesh] = []

    if cfg.get("include_p05_bayonet_key", True):
        ko = bm_to_object(make_box(34.0, 42.0, -36.0, -18.0, 0.0, 12.0), "_tmp_p00_k9")
        lug_protr = float(eb["bayonet_slot_radial_depth"]) + 0.05  # 1.45 (同步 v9.1 1.4 mm 槽!)
        kl_xz = [(35.2, 0.0), (34.0 - lug_protr, 0.0), (34.0 - lug_protr, 2.4), (35.2, 2.4 + (1.2 + lug_protr) / tan42)]
        bm_kl = bmesh.new()
        kr0 = [bm_kl.verts.new((x, -30.5, z)) for x, z in kl_xz]
        kr1 = [bm_kl.verts.new((x, -23.5, z)) for x, z in kl_xz]
        for i in range(4):
            j = (i + 1) % 4
            bm_kl.faces.new([kr0[i], kr0[j], kr1[j], kr1[i]])
        bm_kl.faces.new(list(reversed(kr0)))
        bm_kl.faces.new(kr1)
        bmesh.ops.recalc_face_normals(bm_kl, faces=bm_kl.faces[:])
        apply_boolean(ko, bm_to_object(bm_kl, "_tmp_p00_kl9"), operation="UNION", remove_tool=True)
        bmk = bmesh.new()
        bmk.from_mesh(ko.data)
        km = ko.data
        bpy.data.objects.remove(ko, do_unlink=True)
        bpy.data.meshes.remove(km, do_unlink=True)
        extra_bms.append(bmk)

    if cfg.get("include_bayonet_1claw_pair", True):
        bo = bm_to_object(make_box(34.0, 46.0, 16.0, 34.0, 0.0, 8.5), "_tmp_p00_b9")
        bl_xz = [(34.8, 3.0), (34.0, 3.0), (32.2, 5.0), (32.2, 7.5), (34.8, 7.5)]
        bm_bl = bmesh.new()
        br0 = [bm_bl.verts.new((x, 20.0, z)) for x, z in bl_xz]
        br1 = [bm_bl.verts.new((x, 30.0, z)) for x, z in bl_xz]
        for i in range(len(bl_xz)):
            j = (i + 1) % len(bl_xz)
            bm_bl.faces.new([br0[i], br0[j], br1[j], br1[i]])
        fb0 = bm_bl.faces.new(list(reversed(br0)))
        fb1 = bm_bl.faces.new(br1)
        bmesh.ops.triangulate(bm_bl, faces=[fb0, fb1])
        bmesh.ops.recalc_face_normals(bm_bl, faces=bm_bl.faces[:])
        apply_boolean(bo, bm_to_object(bm_bl, "_tmp_p00_bl9"), operation="UNION", remove_tool=True)
        bmb = bmesh.new()
        bmb.from_mesh(bo.data)
        bm_m = bo.data
        bpy.data.objects.remove(bo, do_unlink=True)
        bpy.data.meshes.remove(bm_m, do_unlink=True)
        extra_bms.append(bmb)

    if extra_bms:
        bm_comb = bmesh.new()
        bm_comb.from_mesh(obj.data)
        for ebm in extra_bms:
            tmp_m = bpy.data.meshes.new("_tmp_p00_ex9")
            ebm.to_mesh(tmp_m)
            ebm.free()
            bm_comb.from_mesh(tmp_m)
            bpy.data.meshes.remove(tmp_m)
        bm_comb.to_mesh(obj.data)
        bm_comb.free()
        obj.data.update()

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


def build_p00_bayonet_ring_tests_v91(
    params: dict, d: dict, col_print
) -> Tuple[bpy.types.Object, Matrix, bpy.types.Object, Matrix, bpy.types.Object, Matrix]:
    """
    v9.1 全直径 Ø222 旋卡实测验证环对（与 P02_v91 / P04_v91 1:1 严格共享同源截面与 6 爪旋卡参数！）：
      - P00_bayonet_ring_p02_v91 : 截自 P02_v91 z=69.0..82.5（高 13.5 mm，正放 Z=0，含 3.2×0.6 mm 闭孔软垫槽 + 6 组 0.65 mm 螺旋压实 L 槽，bbox 222×222×13.5 <= 250 mm）；
      - P00_bayonet_ring_p04_v91 : 截自 P04_v91 z=75.5..87.5（高 12.0 mm，倒放 Z=0，含 4.2 mm 压垫裙边 + 6 处 43° 楔形旋卡爪，bbox 222×222×12.0 <= 250 mm）；
      - P00_bayonet_ring_test_v91: 上述双环均以真实打印姿态平贴 Z=0 并排导出的完整环对 STL（供 Bambu Studio 拆盘或校验，直打 3MF 自动分排入试件 2 盘中空套打！）。
    """
    hs = params["housing"]
    seal = params["seal"]
    mp = params["monocoque_p04"]
    cfg = params["p00_fit_test_v9"]

    z_p02_lo, z_p02_hi = [float(v) for v in cfg.get("bayonet_ring_p02_z_range_mm", [69.0, 82.5])]
    z_p04_lo, z_p04_hi = [float(v) for v in cfg.get("bayonet_ring_p04_z_range_mm", [75.5, 87.5])]

    r_out = float(hs["r_out"])                              # 111.00
    r_in_p02 = float(hs["inner_r"])                         # 109.14
    z_top = d["z_p02_joint"]                                # 75.50
    z_rab_top = d["z_p02_rabbet_top"]                       # 82.50
    part_chamf = float(seal["outer_parting_chamfer_mm"])    # 0.30
    rab_ri = float(seal["rabbet_p02_r_in"])                 # 103.28
    rab_ro = float(seal["rabbet_p02_r_out"])                # 106.56
    z_flare_bot = float(seal["rabbet_p02_internal_flare_z_bot"])  # 69.10
    g_ro = float(seal["gasket_groove_r_out"])               # 109.76
    g_ri = float(seal["gasket_groove_r_in"])                # 106.56
    g_dep = float(seal["gasket_groove_depth_mm"])           # 0.60

    # 1. P02 全直径旋卡测试环（正放打印 z=69.0..82.5）
    p02_ring_prof = [
        (r_in_p02, z_p02_lo),
        (r_out, z_p02_lo),
        (r_out, z_top - part_chamf),
        (r_out - part_chamf, z_top),
        (g_ro, z_top),
        (g_ro, z_top - g_dep),
        (g_ri, z_top - g_dep),
        (rab_ro, z_rab_top - 0.35),
        (rab_ro - 0.35, z_rab_top),
        (rab_ri + 0.35, z_rab_top),
        (rab_ri, z_rab_top - 0.35),
        (rab_ri, z_top),
        (r_in_p02, max(z_p02_lo + 0.05, z_flare_bot)),
    ]
    obj_p02r = bm_to_object(make_revolve(p02_ring_prof, segments=148), "P00_bayonet_ring_p02_v91", col_print)

    r_gr_in = float(seal["bayonet_groove_r_in"])
    entry_half = float(seal["bayonet_entry_slot_arc_deg"]) * 0.5
    lug_half = float(seal["bayonet_lug_arc_deg"]) * 0.5
    hook_deg = float(seal["bayonet_groove_hook_taper_deg"])
    hel_ramp = float(seal["bayonet_groove_helical_ramp_mm"])
    z_gr_bot = float(seal.get("bayonet_groove_z_bot", z_top + 0.02))
    z_roof_lock = float(seal.get("bayonet_groove_z_roof_lock", 78.60))

    p02_entries, p02_grooves = [], []
    for lock_deg, entry_deg in zip(d["bayonet_lock_angles_deg"], d["bayonet_entry_angles_deg"]):
        p02_entries.append(make_revolve([
            (r_gr_in, z_gr_bot), (rab_ro + 0.50, z_gr_bot),
            (rab_ro + 0.50, z_rab_top + 1.5), (r_gr_in, z_rab_top + 1.5),
        ], segments=10, angle_start_deg=entry_deg - entry_half, angle_span_deg=2.0 * entry_half))
        p02_grooves.append(make_bayonet_helical_groove_cutout_v9(
            r_in=r_gr_in, r_out=rab_ro, z_bot=z_gr_bot,
            z_roof_lock=z_roof_lock, helical_ramp_mm=hel_ramp, hook_taper_deg=hook_deg,
            ang_lock_end_deg=lock_deg - lug_half - 0.4,
            ang_entry_start_deg=entry_deg - entry_half + 1.0,
            n_ang=14,
        ))
    boolean_batch(obj_p02r, p02_entries, operation="DIFFERENCE")
    boolean_batch(obj_p02r, p02_grooves, operation="DIFFERENCE")
    tf_p02r = make_print_transform(obj_p02r, Matrix.Identity(4), center_xy=True)

    # 2. P04 全直径旋卡测试环（倒放打印 z=75.5..87.5，与 P04_monocoque_v9 1:1 同源）
    r_in_shell = float(mp["r_in"])                          # 108.52
    rab_p04_ri = float(seal["rabbet_p04_r_in"])             # 106.80
    z_rab_stop = float(seal["rabbet_top_stop_z_mm"])        # 82.80
    r_stop_in = 104.50
    z_stop_knee = z_rab_stop + 1.2                          # 84.00
    z_stop_taper_top = z_stop_knee + (r_in_shell - r_stop_in) / math.tan(math.radians(43.0))  # 88.31
    if z_p04_hi < z_stop_taper_top:
        r_hi_in = r_stop_in + (z_p04_hi - z_stop_knee) * math.tan(math.radians(43.0))
        p04_ring_prof = [
            (r_hi_in, z_p04_hi),
            (r_out, z_p04_hi),
            (r_out, z_p04_lo + part_chamf),
            (r_out - part_chamf, z_p04_lo),
            (rab_p04_ri, z_p04_lo),
            (rab_p04_ri, z_rab_stop),
            (r_stop_in, z_rab_stop),
            (r_stop_in, z_stop_knee),
        ]
    else:
        p04_ring_prof = [
            (r_in_shell, z_p04_hi),
            (r_out, z_p04_hi),
            (r_out, z_p04_lo + part_chamf),
            (r_out - part_chamf, z_p04_lo),
            (rab_p04_ri, z_p04_lo),
            (rab_p04_ri, z_rab_stop),
            (r_stop_in, z_rab_stop),
            (r_stop_in, z_stop_knee),
            (r_in_shell, z_stop_taper_top),
        ]
    obj_p04r = bm_to_object(make_revolve(p04_ring_prof, segments=148), "P00_bayonet_ring_p04_v91", col_print)

    lug_ri = float(seal["bayonet_lug_r_in"])                # 105.00
    lug_z0 = float(seal["bayonet_lug_z_bot"])               # 76.0
    lug_z1 = float(seal["bayonet_lug_z_flat_top"])          # 78.5
    lug_z2 = float(seal["bayonet_lug_z_taper_top"])         # 80.5
    claw_prof = [
        (lug_ri, lug_z0), (rab_p04_ri + 0.8, lug_z0),
        (rab_p04_ri + 0.8, lug_z2), (rab_p04_ri, lug_z2), (lug_ri, lug_z1),
    ]
    p04_claws = [
        make_revolve(claw_prof, segments=10, angle_start_deg=lock_deg - lug_half, angle_span_deg=2.0 * lug_half)
        for lock_deg in d["bayonet_lock_angles_deg"]
    ]
    boolean_batch(obj_p04r, p04_claws, operation="UNION")
    tf_p04r = make_print_transform(obj_p04r, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)

    # 3. 完整环对 STL（双环均转换至打印姿态平贴 Z=0，X 向错开 230 mm 无交叠，供拆盘或整对校验）
    bm_pair_a = bmesh.new()
    bm_pair_a.from_mesh(obj_p02r.data)
    bmesh.ops.transform(bm_pair_a, matrix=Matrix.Translation((-115.0, 0.0, 0.0)) @ tf_p02r, verts=bm_pair_a.verts[:])
    bm_pair_b = bmesh.new()
    bm_pair_b.from_mesh(obj_p04r.data)
    bmesh.ops.transform(bm_pair_b, matrix=Matrix.Translation((+115.0, 0.0, 0.0)) @ tf_p04r, verts=bm_pair_b.verts[:])
    obj_pair = _combine_disjoint_bms([bm_pair_a, bm_pair_b], "P00_bayonet_ring_test_v91", col_print)
    tf_pair = make_print_transform(obj_pair, Matrix.Identity(4), center_xy=True)

    return obj_p02r, tf_p02r, obj_p04r, tf_p04r, obj_pair, tf_pair


def build_p00_kpwm_3thick_test_v91(params: dict, d: dict, col_print) -> Tuple[bpy.types.Object, Matrix]:
    """
    v9.1 三厚度 XY-KPWM 卡扣实测卡板（1.60 / 1.90 / 2.20 mm 三档厚 + 方案 A 精确工字开孔）：
      - 3 联体阶梯试板（总包络 153.0 × 88.0 × 2.20 mm，~10.5 g / 15 min，可完美嵌套入 P02 全环试件中央 Ø206 孔内同盘直打！）；
      - 孔距 51.0 mm，确保 79×43 mm 面板扣入任一档均与相邻阶梯留足 +4.0 mm 净隙不干涉；
      - 上边 y=+44.0 设 1 / 2 / 3 个极简竖向辨识缺口（1 缺口=1.6 mm，2 缺口=1.9 mm，3 缺口=2.2 mm），0 悬垂 0 支撑。
    """
    cfg = params["p00_fit_test_v9"]
    thks = [float(x) for x in cfg.get("kpwm_3thick_variants_mm", [1.60, 1.90, 2.20])]
    bay_w = 51.0
    bay_h = 88.0
    half_y = 0.5 * bay_h                                    # 44.0

    # 先按精确阶梯厚度联体构造三档底板（共享接缝重叠 0.02 mm 消零厚共面）
    bays = []
    for idx, thk in enumerate(thks):
        xc = (idx - 1) * bay_w                              # -51.0, 0.0, +51.0
        x0 = xc - 0.5 * bay_w - (0.02 if idx > 0 else 0.0)
        x1 = xc + 0.5 * bay_w + (0.02 if idx < len(thks) - 1 else 0.0)
        bays.append(make_box(x0, x1, -half_y, +half_y, 0.0, thk))
    obj = bm_to_object(bays[0], "P00_kpwm_3thick_test_v91", col_print)
    for b_idx, bm_b in enumerate(bays[1:], start=1):
        apply_boolean(obj, bm_to_object(bm_b, f"_tmp_kpwm3_b{b_idx}"), operation="UNION", remove_tool=True)

    # 切出 3 组 100% 与 P05 同源的方案 A 精确防晃工字开孔 + 上缘 1/2/3 档位辨识缺口
    cuts_main, cuts_ear, cuts_mark = [], [], []
    main_w = d["kpwm_cutout_wid_eff"]                       # 39.8
    main_l = d["kpwm_cutout_len_eff"]                       # 72.6
    cr = d["kpwm_corner_r"]                                 # 0.8
    cn_w = float(d.get("kpwm_clip_notch_w_eff", 14.0))      # 14.0
    cn_l = float(d.get("kpwm_clip_notch_total_len_eff", 76.0))  # 76.0
    cn_r = float(d.get("kpwm_clip_notch_corner_r", cr))

    for idx, thk in enumerate(thks):
        xc = (idx - 1) * bay_w
        cuts_main.append(make_rounded_rect_prism(
            cx=xc, cy=0.0, wx=main_w, wy=main_l, corner_r=cr,
            z0=-1.0, z1=thk + 1.5, arc_segs=8,
        ))
        cuts_ear.append(make_rounded_rect_prism(
            cx=xc, cy=0.0, wx=cn_w, wy=cn_l, corner_r=cn_r,
            z0=-1.3, z1=thk + 1.8, arc_segs=8,
        ))
        # 上缘 1 / 2 / 3 个辨识缺口（位于 y=+42.4..+45.0，宽 1.6 mm，间距 3.6 mm）
        n_marks = idx + 1
        for m in range(n_marks):
            xm = xc + (m - 0.5 * (n_marks - 1)) * 3.6
            cuts_mark.append(make_box(xm - 0.8, xm + 0.8, half_y - 1.6, half_y + 1.5, -1.0, thk + 1.5))

    boolean_batch(obj, cuts_main, operation="DIFFERENCE")
    boolean_batch(obj, cuts_ear, operation="DIFFERENCE")
    boolean_batch(obj, cuts_mark, operation="DIFFERENCE")

    bm_c = bmesh.new()
    bm_c.from_mesh(obj.data)
    bmesh.ops.triangulate(bm_c, faces=bm_c.faces[:], quad_method="FIXED", ngon_method="EAR_CLIP")
    bmesh.ops.recalc_face_normals(bm_c, faces=bm_c.faces[:])
    bm_c.to_mesh(obj.data)
    bm_c.free()
    obj.data.update()

    print_tf = make_print_transform(obj, Matrix.Identity(4), center_xy=True)
    return obj, print_tf


# =============================================================================
# 7. 非打印装配参考体（用于 BVH 0 穿透碰撞校验与工业级渲染）
# =============================================================================

def build_ref_filter_v9(params: dict, d: dict, col) -> bpy.types.Object:
    flt = params["filter"]
    seal = params["seal"]
    z0 = d["z_filter_bot"]
    z1 = d["z_filter_top"]
    r_od = float(flt["od"]) * 0.5
    r_in = float(flt["inner_media_id"]) * 0.5
    r_hole = float(flt["top_hole_d"]) * 0.5
    cap_h = float(flt["cap_bottom_h"])
    sp_h = float(flt["sponge_t"]) - float(seal["compress_mm"])
    z_cap_top = z1 - sp_h

    profile = [
        (0.0, z0), (r_od, z0), (r_od, z_cap_top),
        (float(flt["sponge_ro"]), z_cap_top), (float(flt["sponge_ro"]), z1),
        (float(flt["sponge_ri"]), z1), (float(flt["sponge_ri"]), z_cap_top),
        (r_hole, z_cap_top), (r_hole, z_cap_top - 8.0),
        (r_in, z_cap_top - 8.0), (r_in, z0 + cap_h), (0.0, z0 + cap_h),
    ]
    return bm_to_object(make_revolve(profile, segments=96), "REF_filter_v9", col)


def build_ref_fan_and_stiff_boot_v9(params: dict, d: dict, col) -> bpy.types.Object:
    """创泽 FLH175P-DC24V A2 风机 + 真实 Ø10 mm 硬橡胶出线护套包络体（弯入 180° 同心拱顶护套腔再上穿 Ø75 吊管）。"""
    fan = params["fan"]
    ch = params["chamber"]
    r_tip = float(fan["d2"]) * 0.5
    r_lip_in = float(fan["lip_id"]) * 0.5
    r_lip_out = float(fan["lip_od"]) * 0.5
    r_stator = float(fan.get("stator_od", 74.0)) * 0.5
    z_lip = float(ch["impeller_lip_z"])
    z_b0 = float(ch["blade_exit_z_min"])
    z_b1 = float(ch["blade_exit_z_max"])
    z_bp = float(ch["backplate_z"])
    z_mf = float(ch["motor_flange_z"])

    hub_prof = [
        (0.0, 21.0), (r_stator, 21.0), (r_stator, z_b1),
        (r_tip, z_b1), (r_tip, z_bp), (r_stator, z_bp),
        (r_stator, z_mf), (0.0, z_mf),
    ]
    obj = bm_to_object(make_revolve(hub_prof, segments=72), "REF_fan_FLH175P_v9", col)

    shroud_prof = [
        (r_lip_in, z_lip), (r_lip_out, z_lip), (r_lip_out, z_lip + 9.0),
        (r_tip, z_b0 - 2.0), (r_tip, z_b0),
        (r_lip_in + 2.0, z_lip + 9.0), (r_lip_in, z_lip + 8.0),
    ]
    apply_boolean(obj, bm_to_object(make_revolve(shroud_prof, segments=72), "_tmp_fan9_sh"), operation="UNION", remove_tool=True)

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

    r_pcd = float(fan["pcd"]) * 0.5
    fan_holes = [
        make_cylinder(2.15, z_mf - float(fan["thread_depth"]), z_mf + 1.0, segments=20,
                      center_xy=(r_pcd * math.cos(math.radians(45.0 + k * 90.0)), r_pcd * math.sin(math.radians(45.0 + k * 90.0))))
        for k in range(4)
    ]
    boolean_batch(obj, fan_holes, operation="DIFFERENCE")

    # 真实 Ø10 mm 硬橡胶出线护套（弯入 180° 护套腔内 x=-34.5 留 +1.3 mm 余量，上穿 Ø75 吊管至 XY-KPWM 接线区）
    boot_r = float(fan.get("cable_boot_od_mm", 10.0)) * 0.5  # 5.0
    boot_stiff_pts = [
        (-28.0, 0.0, z_bp + 3.0),
        (-34.5, 0.0, z_mf + 4.0),
        (-34.5, 0.0, z_mf + 12.0),
        (-25.0, 0.0, z_mf + 19.5),
    ]
    z_wire_top = d["z_p05_top"] - d["kpwm_body_depth_mm"] - 2.0  # 109.5
    wire_lead_pts = [
        (-25.0, 0.0, z_mf + 18.5),
        (-21.0, 0.0, z_mf + 26.0),
        (-21.0, 0.0, z_wire_top),
    ]
    apply_boolean(obj, bm_to_object(_sweep_circular_tube(boot_stiff_pts, radius=boot_r, segs=14), "_tmp_fan9_bt"), operation="UNION", remove_tool=True)
    apply_boolean(obj, bm_to_object(_sweep_circular_tube(wire_lead_pts, radius=2.3, segs=12), "_tmp_fan9_ld"), operation="UNION", remove_tool=True)
    return obj


def build_ref_rods_m6_v9(params: dict, d: dict, col) -> bpy.types.Object:
    pc = params["posts_and_clamping"]
    hw = params["hardware"]
    base = params["base_p01"]
    r_post = float(pc["r"])                                 # 107.5
    z0 = d["z_rod_bot"]                                     # -309.60
    z1 = d["z_rod_top"]                                     # -9.60
    z_lp_top = d["z_load_plate_top"]                        # -18.00
    knurl_r = float(pc["knurled_nut_od"]) * 0.5             # 12.0
    knurl_h = float(pc["knurled_nut_max_h"])                # 6.0
    wire_ang_deg = float(pc["wire_post_angle_deg"])
    rear_slot_rot = float(base["rear_boss_m6_slot_orient_deg"])

    combined = bmesh.new()
    for ang_deg in d["post_angles_deg"]:
        ang = math.radians(ang_deg)
        cx, cy = r_post * math.cos(ang), r_post * math.sin(ang)
        is_rear = abs(((ang_deg - wire_ang_deg + 180.0) % 360.0) - 180.0) < 1.0
        nut_ang_deg = ang_deg + (rear_slot_rot if is_rear else 0.0)

        parts = [make_cylinder(2.97, z0 + 0.05, z1, segments=24, center_xy=(cx, cy))]
        r_hex = float(hw["m6_nut_af"]) / math.sqrt(3.0)
        h_pts = [(r_hex * math.cos(math.radians(nut_ang_deg + k * 60.0)),
                  r_hex * math.sin(math.radians(nut_ang_deg + k * 60.0))) for k in range(6)]
        bm_h = make_prism_from_polygon_xy(h_pts, z0 + 0.15, z0 + 6.15)
        bmesh.ops.translate(bm_h, verts=bm_h.verts[:], vec=(cx, cy, 0.0))
        parts.append(bm_h)
        parts.append(make_cylinder(6.0, z_lp_top + 0.05, z_lp_top + 1.65, segments=24, center_xy=(cx, cy)))
        parts.append(make_cylinder(knurl_r, z_lp_top + 1.65, z_lp_top + 1.65 + knurl_h, segments=36, center_xy=(cx, cy)))

        for p_bm in parts:
            tmp_m = bpy.data.meshes.new("_tmp_rod9")
            p_bm.to_mesh(tmp_m)
            p_bm.free()
            combined.from_mesh(tmp_m)
            bpy.data.meshes.remove(tmp_m)

    return bm_to_object(combined, "REF_rods_M6_v9", col)


def build_ref_fasteners_m4x16_v9(params: dict, d: dict, col) -> bpy.types.Object:
    """v9.0 极简 M4 五金参考体：仅 4 颗电机 M4×16 + 1 颗 171.5° 防退止动 M4×16 + 1 颗 M4 尼龙螺母（净省 14 件！）"""
    fan = params["fan"]
    seal = params["seal"]
    z_mot_seat = d["z_motor_seat"]
    z_joint = d["z_p02_joint"]
    ear_t = float(seal["antirot_m4_p04_t"])
    r_bolt = float(seal["antirot_m4_bolt_r"])
    m4_ang = float(seal["antirot_m4_angle_deg"])
    z_slot_top = z_joint - float(seal["antirot_m4_p02_roof_t"])

    fasteners: List[bmesh.types.BMesh] = []
    r_pcd = float(fan["pcd"]) * 0.5
    for deg in d["motor_pier_angles_deg"]:
        a = math.radians(deg)
        cx, cy = r_pcd * math.cos(a), r_pcd * math.sin(a)
        fasteners.append(make_cylinder(4.5, z_mot_seat + 0.05, z_mot_seat + 1.85, segments=20, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(3.5, z_mot_seat + 1.85, z_mot_seat + 4.95, segments=18, center_xy=(cx, cy)))
        fasteners.append(make_cylinder(2.0, z_mot_seat + 1.85 - 16.0, z_mot_seat + 1.85, segments=16, center_xy=(cx, cy)))

    a = math.radians(m4_ang)
    cx, cy = r_bolt * math.cos(a), r_bolt * math.sin(a)
    z_seat_ear = z_joint + ear_t
    fasteners.append(make_cylinder(4.5, z_seat_ear + 0.05, z_seat_ear + 1.95, segments=20, center_xy=(cx, cy)))
    fasteners.append(make_cylinder(3.5, z_seat_ear + 1.95, z_seat_ear + 5.05, segments=18, center_xy=(cx, cy)))
    fasteners.append(make_cylinder(2.0, z_seat_ear + 1.95 - 16.0, z_seat_ear + 1.95, segments=16, center_xy=(cx, cy)))
    r_hex = 7.0 / math.sqrt(3.0)
    h_pts = [(r_hex * math.cos(math.radians(m4_ang + k * 60.0)),
              r_hex * math.sin(math.radians(m4_ang + k * 60.0))) for k in range(6)]
    bm_n = make_prism_from_polygon_xy(h_pts, z_slot_top - 5.1, z_slot_top - 0.1)
    bmesh.ops.translate(bm_n, verts=bm_n.verts[:], vec=(cx, cy, 0.0))
    fasteners.append(bm_n)

    comb = bmesh.new()
    for f_bm in fasteners:
        m = bpy.data.meshes.new("_tmp_m4_9")
        f_bm.to_mesh(m)
        f_bm.free()
        comb.from_mesh(m)
        bpy.data.meshes.remove(m)
    return bm_to_object(comb, "REF_fasteners_M4x16_v9", col)


def build_ref_xy_kpwm_v9(params: dict, d: dict, col) -> bpy.types.Object:
    """真实卖家 XY-KPWM 3D 包络参考体（79×43 面板 + 71.5×39.0×27.0 机身 + 两侧 12 mm 弹开至 79 mm 弹性卡扣 + 旋钮）。"""
    eb = params["electronics_bay"]
    z_top = d["z_p05_top"]
    plate_t = d["kpwm_top_plate_t"]
    bz_len = float(eb.get("kpwm_ref_bezel_len_mm", 79.0))
    bz_wid = float(eb.get("kpwm_ref_bezel_wid_mm", 43.0))
    body_len = float(eb.get("kpwm_ref_body_len_mm", 71.5))
    body_wid = float(eb.get("kpwm_ref_body_wid_mm", 39.0))
    body_d = float(params.get("kpwm_body_depth_mm", eb.get("kpwm_ref_body_depth_mm", 27.0)))
    clip_w = float(eb.get("kpwm_ref_clip_w_mm", 12.0))
    clip_exp_len = float(eb.get("kpwm_ref_clip_expanded_span_mm", 79.0))
    knob_h = float(eb.get("kpwm_ref_knob_protrude_mm", 13.0))

    parts = [
        make_rounded_rect_prism(0.0, 0.0, bz_wid, bz_len, 1.8, z_top + 0.05, z_top + 2.25, arc_segs=6),
        make_rounded_rect_prism(0.0, 0.0, body_wid, body_len, 0.6, z_top - body_d, z_top + 0.05, arc_segs=6),
        make_box(-0.5 * clip_w, 0.5 * clip_w, -0.5 * clip_exp_len, 0.5 * clip_exp_len,
                 z_top - 13.4, z_top - plate_t - 0.15),
        make_cylinder(7.5, z_top + 2.25, z_top + knob_h, segments=32, center_xy=(0.0, -18.0)),
    ]
    comb = bmesh.new()
    for p_bm in parts:
        m = bpy.data.meshes.new("_tmp_kpwm9")
        p_bm.to_mesh(m)
        p_bm.free()
        comb.from_mesh(m)
        bpy.data.meshes.remove(m)
    return bm_to_object(comb, "REF_xy_kpwm_v9", col)


def build_ref_dc5525_hidden_cable_v9(params: dict, d: dict, col) -> bpy.types.Object:
    """v9.1 全隐形 180° 内置空心主梁 + 后背贴地隐蔽走线参考体（顶面 0 外露黑线！直穿 P04 180° 主梁空心暗管 z=124.6 → 后背暗槽 → P06_flat_wire → P01 底出）。"""
    hs = params["housing"]
    pc = params["posts_and_clamping"]
    z_cond_c = 0.5 * (d["z_conduit_top"] + d["z_conduit_knee"]) - 1.25  # ~124.60 (距顶壳 +3.00, 距 44° 尖拱 +0.55 mm!)
    r_c = float(hs["rear_cable_bore_center_r"])             # 117.0
    z0_p01 = d["z_p01_bot"]                                 # -324.42
    stop_below = float(pc["wire_sleeve_top_channel_stop_below_seal_mm"])  # 35.0
    z_wire_entry = d["z_seal"] - stop_below                 # -58.0
    z_p02_exit = float(hs["rear_cable_p02_exit_z_mm"])      # 6.5

    pts: List[Tuple[float, float, float]] = [
        (-42.0, 0.0, z_cond_c),
        (-49.6, 0.0, z_cond_c),
        (-114.2, 0.0, z_cond_c),
        (-116.2, 0.0, z_cond_c - 1.5),
        (-r_c, 0.0, z_cond_c - 4.0),
        (-r_c, 0.0, d["z_p02_joint"]),
        (-r_c, 0.0, float(hs["rear_cable_window_bypass_z_top"])),
    ]

    a_hi = float(hs["rear_cable_spine_angle_deg"])          # 180.0
    a_lo = float(hs["rear_cable_window_bypass_angle_deg"])  # 165.0
    z_b1 = float(hs["rear_cable_window_bypass_z_top"])      # 62.0
    z_b0 = float(hs["rear_cable_window_bypass_z_bot"])      # 25.5
    for k in range(1, 9):
        u = k / 8.0
        deg = a_hi + (a_lo - a_hi) * u
        zv = z_b1 + (z_b0 - z_b1) * u
        pts.append((r_c * math.cos(math.radians(deg)), r_c * math.sin(math.radians(deg)), zv))
    pts.append((r_c * math.cos(math.radians(a_lo)), r_c * math.sin(math.radians(a_lo)), z_p02_exit))

    for k in range(1, 13):
        u = k / 12.0
        s = 0.5 * (1.0 - math.cos(math.pi * u))
        deg = a_lo + (180.0 - a_lo) * s
        zv = z_p02_exit + ((z_wire_entry + 2.5) - z_p02_exit) * u
        r_arc = r_c + 2.8 * math.sin(math.pi * u)
        pts.append((r_arc * math.cos(math.radians(deg)), r_arc * math.sin(math.radians(deg)), zv))

    pts.extend([
        (-r_c, 0.0, z_wire_entry - 4.0),
        (-r_c, 0.0, d["z_p01_boss_top"] - 2.5),
        (-r_c, 0.0, z0_p01 + 6.0),
        (-r_c - 2.0, 0.0, z0_p01 + 2.8),
        (-162.0, 0.0, z0_p01 + 2.3),
    ])
    return bm_to_object(_sweep_circular_tube(pts, radius=2.25, segs=12), "REF_dc5525_cable_v9", col)


def build_ref_silicone_feet_v9(params: dict, d: dict, col) -> bpy.types.Object:
    """6 颗 Ø20×5 mm 自粘硅胶脚垫参考体（贴于 P01 外环底面 r=100.0 的 Ø11 贴床中心岛，外缘 r=110.0 < 111.0 100% 藏入 Ø222 机身投影内，0 穿透！）。"""
    base = params["base_p01"]
    r_f = float(base["feet_r"])                             # 100.0
    z_top = d["z_p01_bot"] - 0.05
    z_bot = z_top - float(base["foot_h"])
    comb = bmesh.new()
    for deg in d["foot_angles_deg"]:
        a = math.radians(deg)
        bm_f = make_cylinder(float(base["foot_d"]) * 0.5, z_bot, z_top, segments=32, center_xy=(r_f * math.cos(a), r_f * math.sin(a)))
        m = bpy.data.meshes.new("_tmp_foot9")
        bm_f.to_mesh(m)
        bm_f.free()
        comb.from_mesh(m)
        bpy.data.meshes.remove(m)
    return bm_to_object(comb, "REF_silicone_feet_6x_v9", col)


# =============================================================================
# 工程材质分配（双色深米/深棕高级极简工业美学）
# =============================================================================

def assign_v9_materials(printed_objs: List[bpy.types.Object], ref_objs: List[bpy.types.Object]):
    def make_mat(name: str, rgba: Tuple[float, float, float, float], metallic: float = 0.0, roughness: float = 0.45):
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = rgba
            bsdf.inputs["Metallic"].default_value = metallic
            bsdf.inputs["Roughness"].default_value = roughness
        return mat

    mat_warm_beige = make_mat("PETG_Deep_Beige_v9", (0.76, 0.72, 0.65, 1.0), 0.0, 0.40)
    mat_dark_brown = make_mat("PETG_Dark_Brown_v9", (0.16, 0.12, 0.10, 1.0), 0.0, 0.44)
    mat_purple = make_mat("Mi_Purple_HEPA_v9", (0.30, 0.14, 0.46, 1.0), 0.0, 0.68)
    mat_fan = make_mat("Fan_FLH175P_Metal_v9", (0.58, 0.62, 0.68, 1.0), 0.80, 0.30)
    mat_steel = make_mat("SS304_Hardware_v9", (0.82, 0.84, 0.86, 1.0), 0.92, 0.20)
    mat_kpwm = make_mat("XY_KPWM_Black_v9", (0.07, 0.07, 0.08, 1.0), 0.05, 0.35)
    mat_cable = make_mat("DC5525_Cable_v9", (0.05, 0.05, 0.06, 1.0), 0.0, 0.55)
    mat_rubber = make_mat("Silicone_Foot_v9", (0.10, 0.10, 0.11, 1.0), 0.0, 0.75)

    for obj in printed_objs:
        n = obj.name
        if "P01" in n or "P05" in n or "P06" in n or "P00" in n:
            mat = mat_dark_brown
        else:
            mat = mat_warm_beige
        obj.data.materials.clear()
        obj.data.materials.append(mat)

    for obj in ref_objs:
        n = obj.name
        if "filter" in n:
            mat = mat_purple
        elif "fan" in n:
            mat = mat_fan
        elif "kpwm" in n:
            mat = mat_kpwm
        elif "cable" in n:
            mat = mat_cable
        elif "feet" in n:
            mat = mat_rubber
        else:
            mat = mat_steel
        obj.data.materials.clear()
        obj.data.materials.append(mat)


# =============================================================================
# 主生成入口
# =============================================================================

def generate_all_v9(
    params_path: str | Path,
    out_dir: str | Path,
    filter_h: Optional[float] = None,
    save_blend: Optional[str | Path] = None,
    only_p05: bool = False,
    also_export_knob_lid: bool = True,
) -> dict:
    params, params_sha256 = load_params_v9(params_path, filter_h_override=filter_h)
    d = compute_assembly_datums_v9(params)

    clear_scene()
    solver = get_boolean_solver()
    print(
        f"[generate_purifier_v9] Blender {bpy.app.version_string} | solver={solver} | "
        f"schema={params.get('schema_version')} | filter_h={params['filter']['h']} mm | only_p05={only_p05} | sha256={params_sha256[:12]}",
        flush=True,
    )

    col_print = get_or_create_collection("V9_Printed_Parts")
    col_asm = get_or_create_collection("V9_Assembled_Subparts")
    col_ref = get_or_create_collection("V9_Reference_Components")

    os.makedirs(out_dir, exist_ok=True)
    export_specs = []

    if only_p05:
        p05, tf_p05 = build_p05_pod_lid_v9(params, d, col_print, mode_override="kpwm")
        export_specs.append(("P05_pod_lid_kpwm_v9", p05, tf_p05, 1, "PETG", "顶面贴床 Z=0（Ø106×27.0 mm 齐平一体化参数化 XY-KPWM 方案 A 开孔 + 29°..58° 悬臂锁舌 + 153°..187° 豁口，嵌套入 Plate 1 P01 中央 Ø137 孔，0 支撑）"))
        if also_export_knob_lid:
            p05k, tf_p05k = build_p05_pod_lid_v9(params, d, col_print, mode_override="knob")
            export_specs.append(("P05_pod_lid_knob_v9", p05k, tf_p05k, 0, "PETG", "可选纯旋钮兼容版顶盖（Ø7.2 M7 电位器孔，与 P04_monocoque_v9 旋扣 100% 通用）"))
        assign_v9_materials([s[1] for s in export_specs], [])
    else:
        # 彻底清理旧版 v9.0 已砍掉的蜘蛛外展脚 STL，杜绝残留干扰下游
        stale_foot_stl = Path(out_dir) / "P01_outrigger_foot_v9.stl"
        if stale_foot_stl.exists():
            stale_foot_stl.unlink()

        p01_hub, tf_p01_hub = build_p01_spider_hub_v9(params, d, col_print)
        p02, tf_p02 = build_p02_drum_v9(params, d, col_print)
        p04, tf_p04 = build_p04_monocoque_v9(params, d, col_print)
        p05, tf_p05 = build_p05_pod_lid_v9(params, d, col_print, mode_override="kpwm")
        p06_std, tf_p06_std, p06_wire, tf_p06_wire, p06_asm = build_p06_flat_sleeves_v9(params, d, col_print, col_asm)
        p06_shims, tf_p06_shims = build_p06_filter_shims_v91(params, d, col_print)
        p00, tf_p00 = build_p00_fit_test_v9(params, d, col_print)
        p00_ring_p02, tf_ring_p02, p00_ring_p04, tf_ring_p04, p00_ring_pair, tf_ring_pair = build_p00_bayonet_ring_tests_v91(params, d, col_print)
        p00_kpwm3, tf_kpwm3 = build_p00_kpwm_3thick_test_v91(params, d, col_print)

        for bed_o in (p06_std, p06_wire, p06_shims, p00, p00_ring_p02, p00_ring_p04, p00_ring_pair, p00_kpwm3):
            bed_o.hide_viewport = True
            bed_o.hide_render = True

        export_specs = [
            ("P01_spider_hub_v9", p01_hub, tf_p01_hub, 1, "PETG", "底面贴床 Z=0（Plate 1 深棕：零蜘蛛脚 Ø222 纯净投影！外环底 r_foot=100 直接设 6× Ø20.6×1.0 脚垫定位窝 + 中央 Ø137 敞开嵌套 P05 及 3 处 Ø134.2 配重盘定位止挡；3× r=107.5 矮柱台，0 支撑）"),
            ("P02_drum_v9", p02, tf_p02, 1, "PETG", "密封面贴床 Z=0（Plate 2 深米 3 墙 1.86 mm 零 gap fill：Ø222×105.5 mm 零外耳静音光筒 + 43° 瓷碗 + 10 环 8 辐防手指护栅 + z=75.5 闭孔 EVA 3.2×0.6 mm 软垫槽 + 6 组 0.65 mm 压实旋卡 L 槽 + 1× 171.5° 防退 M4，0 支撑）"),
            ("P04_monocoque_v9", p04, tf_p04, 1, "PETG", "倒放顶面贴床 Z=0（Plate 3 深米 4 墙 2.48 mm + 上下 5 壳：Ø222×54.5 mm 零悬臂单壳 + 贴床缸口 0.5×44° 防象脚 + 11 片 0° 纯径向 44° 刀口静子 + 180° 空心暗线管主梁 0 外露顶线 + Ø106 顶仓槽后壁 2.00 ≥ 1.60 mm + 4 座无膜牛腿，0 支撑）"),
            ("P05_pod_lid_kpwm_v9", p05, tf_p05, 1, "PETG", "顶面贴床 Z=0（Plate 1 嵌套于 P01 中央 Ø137 孔内：Ø106×27.0 mm 齐平一体化参数化 XY-KPWM 方案 A 开孔 + 悬臂锁舌 + 153°..187° 豁口，0 支撑）"),
            ("P06_flat_std_v9", p06_std, tf_p06_std, 2, "PETG", "45° 对角平躺背贴床 Z=0（Plate 4 深棕 + 5 mm brim 防翘：L=265.42 mm 整根 0 接缝，4.60 mm 卡口朝正上 +Z 零悬垂，AABB ≤ 196 mm）"),
            ("P06_flat_wire_v9", p06_wire, tf_p06_wire, 1, "PETG", "45° 对角平躺上下叠放 Z=0（Plate 4 深棕 + 5 mm brim 防翘：底部新增 2.6×0.7 mm 对称抗翘平衡槽，下闭合水滴 M6 + 上朝正上 DC5525 C 槽，AABB ≤ 196 mm）"),
            ("P06_filter_shims_v91", p06_shims, tf_p06_shims, 1, "PETG", "平贴 Z=0（Plate 4 深棕同盘：0.50 mm ×3 + 1.00 mm ×3 M6 丝杆滤芯微调垫圈，解决副厂滤芯 ±1 mm 高度差防旁漏）"),
            ("P00_bayonet_ring_p02_v91", p00_ring_p02, tf_ring_p02, 0, "PETG", "开印前必打试件盘 1（正放 Z=0：全直径 Ø222 P02 旋卡实测环 z=69.0..82.5，含 3.2×0.6 软垫槽与 6 爪 0.65 mm 螺旋 L 槽，中央空 Ø206 嵌套 KPWM 三厚卡板）"),
            ("P00_bayonet_ring_p04_v91", p00_ring_p04, tf_ring_p04, 0, "PETG", "开印前必打试件盘 2（倒放 Z=0：全直径 Ø222 P04 旋卡实测环 z=75.5..87.5，含 4.2 mm 压垫裙边与 6 爪，中央空 Ø209 嵌套 P00 试块）"),
            ("P00_bayonet_ring_test_v91", p00_ring_pair, tf_ring_pair, 0, "PETG", "全直径 Ø222 旋卡验证环对合并参考件（内含正放 P02 环 + 倒放 P04 环，直打 A1 请按独立两环分排入试件 2 盘）"),
            ("P00_kpwm_3thick_test_v91", p00_kpwm3, tf_kpwm3, 0, "PETG", "开印前必打三厚度 XY-KPWM 卡扣实测卡板（1.60 / 1.90 / 2.20 mm 三档阶梯 + 方案 A 精确工字开孔 + 上缘 1/2/3 缺口标记，嵌套入 P02 旋卡环内同盘直打）"),
            ("P00_fit_test_v9", p00, tf_p00, 0, "PETG", "开印前必打 v9.1 精简公差试块（M4 六角兜 + 卧打水滴 M6 + 朝上 C 槽 + P02/P04 单爪 0.65 mm 旋卡对扣 + P05 1.40 mm 旋扣，嵌套入 P04 旋卡环内同盘直打）"),
        ]
        if also_export_knob_lid:
            p05k, tf_p05k = build_p05_pod_lid_v9(params, d, col_print, mode_override="knob")
            p05k.hide_viewport = True
            p05k.hide_render = True
            export_specs.append(("P05_pod_lid_knob_v9", p05k, tf_p05k, 0, "PETG", "可选纯旋钮兼容版顶盖（Ø7.2 M7 电位器孔，与 P04_monocoque_v9 旋扣 100% 通用）"))

        ref_filter = build_ref_filter_v9(params, d, col_ref)
        ref_fan = build_ref_fan_and_stiff_boot_v9(params, d, col_ref)
        ref_rods = build_ref_rods_m6_v9(params, d, col_ref)
        ref_m4 = build_ref_fasteners_m4x16_v9(params, d, col_ref)
        ref_kpwm = build_ref_xy_kpwm_v9(params, d, col_ref)
        ref_cable = build_ref_dc5525_hidden_cable_v9(params, d, col_ref)
        ref_feet = build_ref_silicone_feet_v9(params, d, col_ref)

        all_printed = [s[1] for s in export_specs] + p06_asm
        all_refs = [ref_filter, ref_fan, ref_rods, ref_m4, ref_kpwm, ref_cable, ref_feet]
        assign_v9_materials(all_printed, all_refs)

    for stem, obj, tf, qty, mat_name, orient_desc in export_specs:
        obj["print_matrix_flat"] = [float(v) for row in tf for v in row]
        obj["print_qty"] = qty
        obj["print_material"] = mat_name
        obj["print_orientation"] = orient_desc

    manifest = {
        "project": params["project"],
        "schema_version": params.get("schema_version", "9.0.0"),
        "winning_topology": params.get("winning_topology", "Route_B_Apex_Top_Monocoque_Hardened"),
        "params_path": "v9/config/params_v9.json",
        "params_sha256": params_sha256,
        "filter_h_mm": params["filter"]["h"],
        "blender_version": bpy.app.version_string,
        "boolean_solver": solver,
        "kpwm_cutout_params_mm": {
            "len": params["kpwm_cutout_len_mm"],
            "wid": params["kpwm_cutout_wid_mm"],
            "corner_r": params.get("kpwm_cutout_corner_r_mm", 0.8),
            "clip_notch_w": params.get("kpwm_clip_notch_w_mm", 0.0),
            "clip_notch_total_len": params.get("kpwm_clip_notch_total_len_mm", 0.0),
            "top_plate_t": params["kpwm_top_plate_t_mm"],
            "body_depth": params.get("kpwm_body_depth_mm", 27.0),
            "fit_add": params.get("kpwm_cutout_fit_add_mm", 0.0),
        },
        "assembly_datums_mm": {
            k: (round(v, 3) if isinstance(v, float) else v)
            for k, v in d.items()
            if not isinstance(v, list)
        },
        "parts": {},
    }

    for stem, obj, tf, qty, mat_name, orient_desc in export_specs:
        stl_path = os.path.join(str(out_dir), f"{stem}.stl")
        stl_info = export_object_stl_binary(obj, stl_path, transform=tf)
        try:
            stl_info["filepath"] = str(Path(stl_path).resolve().relative_to(REPO_ROOT))
        except ValueError:
            pass
        topo = check_mesh_topology(obj.data, check_self_intersection=False)
        manifest["parts"][stem] = {
            "qty": qty,
            "optional_helper": qty == 0,
            "material": mat_name,
            "orientation": orient_desc,
            "print_matrix_flat": [round(float(v), 6) for row in tf for v in row],
            **stl_info,
            "topology_quick": topo,
        }
        print(
            f"  [STL] {stem}.stl | qty={qty} | bbox={stl_info['bbox_size_mm']} mm | "
            f"tris={stl_info['triangles']} | watertight={topo['is_watertight']} | "
            f"stl_wt={stl_info['binary_stl_check']['stl_watertight']} | vol={topo['volume_mm3']/1000.0:.2f} cm^3",
            flush=True,
        )

    manifest_path = os.path.join(str(out_dir), "manifest_v9.json")
    if not only_p05:
        with open(manifest_path, "w", encoding="utf-8") as fp:
            json.dump(manifest, fp, indent=2, ensure_ascii=False)
    elif os.path.exists(manifest_path):
        with open(manifest_path, "r", encoding="utf-8") as fp:
            existing = json.load(fp)
        existing["schema_version"] = manifest["schema_version"]
        existing["params_sha256"] = manifest["params_sha256"]
        existing["kpwm_cutout_params_mm"] = manifest["kpwm_cutout_params_mm"]
        existing["assembly_datums_mm"] = manifest["assembly_datums_mm"]
        for k_p, v_p in manifest["parts"].items():
            existing.setdefault("parts", {})[k_p] = v_p
        with open(manifest_path, "w", encoding="utf-8") as fp:
            json.dump(existing, fp, indent=2, ensure_ascii=False)

    if save_blend and not only_p05:
        os.makedirs(os.path.dirname(os.path.abspath(str(save_blend))), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(str(save_blend)))
        print(f"  [BLEND] saved -> {save_blend}", flush=True)

    return manifest


def parse_args(argv: List[str]) -> argparse.Namespace:
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = []
    p = argparse.ArgumentParser(description="Parametric DIY Air Purifier v9.0 Apex CAD Generator")
    p.add_argument("--params", default=str(V9_ROOT / "config" / "params_v9.json"))
    p.add_argument("--filter-h", type=float, default=None)
    p.add_argument("--out-dir", default=str(V9_ROOT / "stl" / "h293"))
    p.add_argument("--save-blend", default=str(V9_CAD_DIR / "purifier_v9_assembly.blend"))
    p.add_argument("--only-p05", action="store_true", help="仅重新生成参数化 P05 顶盖 STL 并无损更新 manifest_v9.json")
    return p.parse_args(argv)


if __name__ == "__main__":
    args = parse_args(sys.argv)
    generate_all_v9(
        params_path=args.params,
        out_dir=args.out_dir,
        filter_h=args.filter_h,
        save_blend=args.save_blend,
        only_p05=args.only_p05,
    )
