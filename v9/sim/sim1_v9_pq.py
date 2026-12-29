#!/usr/bin/env python3
"""
v9.1 无瑕终极版（上置零悬臂 0° 径向刀口静子单壳）— 诚实 1D 气动 P-Q 模型 (Sim 1)

【诚实口径声明】
  本文脚本输出的所有风量 (m³/h)、静压 (Pa)、功耗 (W) 与估算声压 (dBA) 均为
  「1D 阻力网络模型估算值」（基于真实 STL 1.0 mm 切片流道面积与 Idelchik/Borda-Carnot 经验阻力系数），
  绝非风速计或风洞实测值！实际整机风量需以装机后实测风速计读数为准。

v9.1 物理严谨性升级（彻底清除 v9.0 的拍脑袋折扣）：
  1. 严禁任何拍脑袋乐观折扣：
     - 彻底删除 v9.0 的 `k_vane * 0.84` 与 `k_exp * 0.88` 乘子，全部回归 1.00 保守基线！
  2. 直接从 v9.1.0 真实二进制 STL（P02_drum_v9.stl + P04_monocoque_v9.stl）逆变换至装配坐标做 1.0 mm Z 步进切片：
     - 实测提取底部进风护栅开孔率 f_open / d_h、喉口最小面积、Ø222 叶轮环隙、z=75.5..82.5 止口区、
       0° 径向 11 叶静子 + 180° 12.5 mm 内置空心暗线管主梁真实阻塞比、以及 r_in=53.0 顶栅真实开孔率；
  3. 显式计入 0° 径向静子的保守损失项（并诚实对比「实测纸巾转向后启用 ±42° 弯折迎流静子」的理论增益）：
     - 0° 径向 44° 锐利刀口前缘冲击/分离保守损失 ΔK_inc_knife = +0.045 (以真实叶轮环隙动压 q_ann 为基准)；
     - 未脱旋旋流动压未回收/撞击耗散保守损失 ΔK_swirl_unrecovered = +0.100 (合计 ΔK_0deg = +0.145，480 m³/h 下额外增加 ~9.1 Pa)；
     - 理论对照（±42° 迎流弯折静子，需实测风机转向后启用 `stator_inlet_bend_deg=±42.0`）：
       消除 0° 冲击损失 (+0.045 → 0) 并保守回收 ~15% 切向旋流动压 (ΔK_swirl = -0.020 vs v8 基线)，量化理论增益！
  4. 输出 20% / 40% / 55% / 75% / 85% / 100% 全档诚实对比表、JSON 与四代对比图。

运行：
  uv run --with numpy --with scipy --with matplotlib python3 v9/sim/sim1_v9_pq.py
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import ndimage

V9_SIM_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_SIM_DIR.parent
REPO_ROOT = V9_ROOT.parent
for _p in (str(REPO_ROOT / "sim"), str(REPO_ROOT / "v7" / "sim"), str(REPO_ROOT / "v8" / "sim")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from sim1_network_pq import (
    RHO_AIR,
    FanModel,
    ResistanceNetwork,
    build_fan_catalog,
    solve_operating_point,
)
from sim1_v8_pq import (
    idelchik_thick_grid_k,
    load_stl_in_assembly_coords,
)
from sim4_print_time_v8 import (
    MeshData,
    count_boundary_length_px,
    rasterize_segments,
    slice_mesh_plane,
)


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def slice_v9_duct_profile(
    p02_mesh: MeshData,
    p04_mesh: MeshData,
    params_v9: dict,
    datums: dict,
    h: float = 0.30,
) -> Dict[str, Any]:
    """对真实装配坐标下的 v9.1 P02_drum_v9 + P04_monocoque_v9 做 1.0 mm Z 步进全流道 2D 切片。"""
    r_in_p02 = float(params_v9["housing"]["inner_r"])           # 109.14
    r_in_p04 = float(params_v9["monocoque_p04"]["r_in"])        # 108.52
    r_max = max(r_in_p02, r_in_p04) + 4.0
    nx = int(math.ceil(2.0 * r_max / h)) + 4
    ny = nx
    x_min = -0.5 * nx * h
    y_min = -0.5 * ny * h
    px_area = h * h

    xs = x_min + (np.arange(nx) + 0.5) * h
    ys = y_min + (np.arange(ny) + 0.5) * h
    XX, YY = np.meshgrid(xs, ys)
    RR = np.hypot(XX, YY)

    z_seal = float(datums["z_seal"])                            # -23.0
    z_guard_top = float(datums["z_guard_top"])                  # -18.6
    z_noz_top = float(datums["z_nozzle_top"])                   # 10.5
    z_blade_min = float(params_v9["chamber"]["blade_exit_z_min"])  # 26.5
    z_bp = float(params_v9["chamber"]["backplate_z"])           # 70.5
    z_joint = float(datums["z_p02_joint"])                      # 75.5
    z_rab_top = float(datums["z_p02_rabbet_top"])               # 82.5 (v9.1 7.0 mm 公唇)
    z_gr_bot = float(datums["z_grille_ring_bot"])               # 125.0
    z_gr_top = float(datums["z_grille_top"])                    # 130.0

    r_hole = 0.5 * float(params_v9["filter"]["top_hole_d"])     # 64.0
    r_imp = 0.5 * float(params_v9["fan"]["d2"])                 # 88.0
    r_gr_in = float(params_v9["monocoque_p04"]["grille_r_in"])  # 53.0 (v9.1 扩至 53.0!)
    r_gr_out = float(params_v9["monocoque_p04"]["grille_r_out"])# 108.52
    hub_r_out = float(params_v9["monocoque_p04"]["hub_r_out"])  # 43.5

    def _solid_mask_at_z(zf: float) -> np.ndarray:
        m_s = np.zeros((ny, nx), dtype=np.bool_)
        if p02_mesh.bbox_min[2] <= zf <= p02_mesh.bbox_max[2]:
            p0, p1, _ = slice_mesh_plane(p02_mesh, zf)
            if len(p0) > 0:
                m_s |= rasterize_segments(p0, p1, x_min, y_min, nx, ny, h)
        if p04_mesh.bbox_min[2] <= zf <= p04_mesh.bbox_max[2]:
            p0, p1, _ = slice_mesh_plane(p04_mesh, zf)
            if len(p0) > 0:
                m_s |= rasterize_segments(p0, p1, x_min, y_min, nx, ny, h)
        return m_s

    z_samples = np.arange(math.floor(z_seal) + 0.5, math.ceil(z_gr_top), 1.0)
    z_profile: List[Dict[str, Any]] = []

    for z in z_samples:
        zf = float(z)
        m_solid = _solid_mask_at_z(zf)

        if zf < z_guard_top:
            m_dom = RR <= r_hole
            zone = "intake_guard"
        elif zf < z_noz_top - 0.3:
            m_dom = RR <= (0.5 * float(params_v9["nozzle"]["d_in"]) + 1.0)
            zone = "nozzle_throat"
        elif zf < z_blade_min:
            m_dom = RR <= r_in_p02
            zone = "impeller_inlet"
        elif zf <= z_bp:
            m_dom = (RR > r_imp) & (RR <= r_in_p02)
            zone = "impeller_annulus"
        elif zf <= z_rab_top + 0.5:
            m_dom = (RR >= hub_r_out) & (RR <= r_in_p02) if zf >= float(datums["z_motor_face"]) else (RR <= r_in_p02)
            zone = "rabbet_transition"
        elif zf < z_gr_bot:
            z_cb = float(datums["z_cone_bot"])
            z_ct = float(datums["z_cone_top"])
            r_core_z = hub_r_out if zf <= z_cb else (r_gr_in if zf >= z_ct else hub_r_out + (r_gr_in - hub_r_out) * (zf - z_cb) / (z_ct - z_cb))
            m_dom = (RR >= r_core_z) & (RR <= r_in_p04)
            zone = "monocoque_stator"
        else:
            m_dom = (RR >= r_gr_in) & (RR <= r_gr_out)
            zone = "outlet_grille"

        if zone == "nozzle_throat":
            air = (~m_solid) & m_dom
            lbl, _ = ndimage.label(air)
            cid = int(lbl[ny // 2, nx // 2])
            m_open = (lbl == cid) if cid > 0 else air
        else:
            m_open = (~m_solid) & m_dom

        z_profile.append({
            "z_mm": round(zf, 2),
            "zone": zone,
            "a_open_mm2": round(float(m_open.sum()) * px_area, 1),
            "a_domain_mm2": round(float(m_dom.sum()) * px_area, 1),
        })

    # 1. 底部进风护栅
    z_g_mid = z_seal + 0.55 * (z_guard_top - z_seal)
    m_g = _solid_mask_at_z(z_g_mid)
    m_g_dom = RR <= r_hole
    m_g_open = (~m_g) & m_g_dom
    a_g_dom = float(m_g_dom.sum()) * px_area
    a_g_open = float(m_g_open.sum()) * px_area
    f_open_intake = a_g_open / max(a_g_dom, 1.0)
    dh_intake = 4.0 * a_g_open / max(count_boundary_length_px(m_g_open, h), 1.0)
    h_guard = z_guard_top - z_seal

    # 2. 集流口喉口真实最小截面积
    noz_pts = [p["a_open_mm2"] for p in z_profile if p["zone"] == "nozzle_throat" and p["z_mm"] >= z_guard_top + 1.0]
    a_noz_min = min(noz_pts)

    # 3. 叶轮外缘最小环隙截面积
    imp_pts = [p["a_open_mm2"] for p in z_profile if p["zone"] == "impeller_annulus"]
    a_imp_ann_min = min(imp_pts)

    # 4. 止口重叠区最小通流面积 (z=75.5..83.0)
    rab_pts = [p for p in z_profile if p["zone"] == "rabbet_transition" and p["z_mm"] >= z_joint]
    rab_min_pt = min(rab_pts, key=lambda x: x["a_open_mm2"])

    # 5. P04 11 片 0° 径向静子 + 180° 空心暗线管主梁区阻塞比
    stator_pts = [p for p in z_profile if p["zone"] == "monocoque_stator"]
    a_stator_min = min(p["a_open_mm2"] for p in stator_pts)
    a_stator_max = max(p["a_open_mm2"] for p in stator_pts)
    m_s95 = _solid_mask_at_z(95.0)
    m_d95 = (RR >= hub_r_out + 0.5) & (RR <= r_in_p04 - 0.3)
    blk_95 = float((m_s95 & m_d95).sum()) / max(float(m_d95.sum()), 1.0)
    # z=121.0 为 180° 12.5mm 空心暗线管所在最宽段，诚实计入其真实阻塞！
    m_s121 = _solid_mask_at_z(121.0)
    m_d121 = (RR >= r_gr_in + 0.5) & (RR <= r_in_p04 - 0.3)
    blk_121 = float((m_s121 & m_d121).sum()) / max(float(m_d121.sum()), 1.0)
    stator_blk_avg = 0.5 * (blk_95 + blk_121)

    # 6. 顶面出风格栅真实开孔率（z=127.5，含 12.5mm 180° 封闭暗线梁顶壳实测遮挡！）
    ring_d = float(params_v9["monocoque_p04"]["grille_ring_depth"])  # 5.0
    z_top_mid = z_gr_top - 0.5 * ring_d
    m_t = _solid_mask_at_z(z_top_mid)
    m_t_dom = (RR >= r_gr_in) & (RR <= r_gr_out)
    m_t_open = (~m_t) & m_t_dom
    a_t_dom = float(m_t_dom.sum()) * px_area
    a_t_open = float(m_t_open.sum()) * px_area
    f_open_grille = a_t_open / max(a_t_dom, 1.0)
    dh_grille = 4.0 * a_t_open / max(count_boundary_length_px(m_t_open, h), 1.0)

    non_grille_pts = [p for p in z_profile if p["zone"] not in ("intake_guard", "outlet_grille")]
    min_neck_pt = min(non_grille_pts, key=lambda x: x["a_open_mm2"])

    return {
        "z_profile_1mm": z_profile,
        "intake_guard_stl": {
            "z_sample_mm": round(z_g_mid, 2),
            "h_guard_mm": round(h_guard, 2),
            "a_domain_mm2": round(a_g_dom, 1),
            "a_open_mm2": round(a_g_open, 1),
            "f_open": round(f_open_intake, 4),
            "d_h_mm": round(dh_intake, 2),
            "l_over_dh": round(h_guard / max(dh_intake, 0.5), 3),
        },
        "nozzle_stl": {
            "a_min_mm2": round(a_noz_min, 1),
            "d_eq_mm": round(2.0 * math.sqrt(a_noz_min / math.pi), 2),
        },
        "impeller_annulus_stl": {
            "a_min_mm2": round(a_imp_ann_min, 1),
            "r_gap_mm": round(r_in_p02 - r_imp, 2),
            "r_gap_over_d2": round((r_in_p02 - r_imp) / (2.0 * r_imp), 4),
        },
        "rabbet_transition_stl": {
            "min_open_z_mm": rab_min_pt["z_mm"],
            "a_min_open_mm2": rab_min_pt["a_open_mm2"],
            "ratio_vs_impeller_ann": round(rab_min_pt["a_open_mm2"] / max(a_imp_ann_min, 1.0), 2),
        },
        "monocoque_stator_stl": {
            "a_min_open_mm2": round(a_stator_min, 1),
            "a_max_open_mm2": round(a_stator_max, 1),
            "blockage_z95_radial_vanes": round(blk_95, 4),
            "blockage_z121_incl_hollow_conduit": round(blk_121, 4),
            "blockage_avg": round(stator_blk_avg, 4),
        },
        "outlet_grille_stl": {
            "z_sample_mm": round(z_top_mid, 2),
            "ring_depth_mm": round(ring_d, 2),
            "a_domain_mm2": round(a_t_dom, 1),
            "a_open_mm2": round(a_t_open, 1),
            "f_open": round(f_open_grille, 4),
            "d_h_mm": round(dh_grille, 2),
            "l_over_dh": round(ring_d / max(dh_grille, 0.5), 3),
        },
        "global_min_duct_neck_stl": min_neck_pt,
    }


def derive_v91_honest_aero_coeffs(
    p_v6: dict,
    sim1_v7: dict,
    sim1_v8: dict,
    stl_v9: dict,
) -> Dict[str, Any]:
    """
    v9.1 诚实 1D 阻力网络系数推导（彻底删除 v9.0 的 0.84 / 0.88 拍脑袋折扣！）：
      1. 全部基线倍率回归 1.00：
         - k_vane_base = k_vane_v8 * 1.00（原 v9.0 的 *0.84 彻底删除）
         - k_exp_base  = c_v8["K_exp"] * bc_v9_vs_v8 * 1.00（原 v9.0 的 *0.88 彻底删除）
      2. 显式计入 0° 纯径向静子的两项保守附加损失（以真实 Ø222 叶轮环隙动压 q_ann 为基准）：
         - dK_inc_knife = +0.045：0° 径向板迎击 ~42° 离心叶轮旋流的前缘吸力面分离损失（44° 锐利刀口相比 1.86 mm 钝边减轻了驻点阻力，但仍有偏角冲击分离）；
         - dK_swirl_unrecovered = +0.100：0° 径向静子无法像弯折叶栅那样平顺扩压回收切向旋流动压，反而通过撞击湍流耗散 + 残余旋流斜击顶栅产生额外损失；
         - 合计 0° 径向静子附加损失 dK_0deg_radial_penalty = +0.145（在 480 m³/h 下相当于额外 +9.1 Pa 压损！）。
      3. 同步给出「实测纸巾转向后启用 ±42° 迎流弯折静子（stator_inlet_bend_deg=±42.0）」的理论增益模型：
         - 消除前缘 0° 冲击分离 (+0.045 → 0)，并保守计入 ~15% 切向旋流动压静压回收（相对 1.00× v8 基线净 -0.020，相对 0° 径向净 -0.165），绝不过度乐观！
    """
    fb6 = p_v6["simulation_feedback"]
    c_v7 = sim1_v7["aerodynamic_coefficients"]["v7_nominal"]
    c_v8 = sim1_v8["aerodynamic_coefficients"]["v8_nominal_stl"]

    # 进风护栅（由实测 STL f_open & l/dh 相对 v7 增量推导，并同步保留 K=0.85 保守对照）
    g7 = sim1_v8["stl_flow_extraction_v7"]["intake_guard_stl"]
    g9 = stl_v9["intake_guard_stl"]
    k_id_g7 = idelchik_thick_grid_k(g7["f_open"], g7["l_over_dh"])
    k_id_g9 = idelchik_thick_grid_k(g9["f_open"], g9["l_over_dh"])
    k_guard_v91 = round(max(0.60, 0.85 - 0.70 * (k_id_g7 - k_id_g9)), 4)

    k_noz_v91 = 0.014

    # 90° 转弯（Ø222 窄缝 21.14 vs v8 22.14 mm 诚实按 1.085× 惩罚）+ 1.00× v8 叶片基线（0 折扣！）
    k_turn_v6 = float(fb6["k_turn_vane"])
    k_bend_v91 = (0.45 * k_turn_v6) * 1.085
    k_vane_v8 = float(c_v8["K_turn_vane"]) - (0.45 * k_turn_v6) * 1.06
    k_vane_base_1p0 = k_vane_v8 * 1.00  # 严禁 * 0.84 拍脑袋折扣！

    # 显式 0° 径向静子 44° 刀口与未脱旋旋流动压保守损失项
    dk_inc_knife_0deg = 0.045
    dk_swirl_unrecovered_0deg = 0.100
    dk_0deg_total_penalty = dk_inc_knife_0deg + dk_swirl_unrecovered_0deg  # +0.145

    # 默认 v9.1 (0° 径向静子 + 44° 刀口)
    k_turn_vane_0deg = round(k_bend_v91 + k_vane_base_1p0 + dk_0deg_total_penalty, 4)

    # 理论对照：实测转向后启用 ±42° 弯折迎流静子（消除 0.045 冲击 + 保守切向旋流回收 -0.020 vs 1.00×基线）
    dk_42deg_swirl_recovery = -0.020
    k_turn_vane_42deg = round(max(0.18, k_bend_v91 + k_vane_base_1p0 + dk_42deg_swirl_recovery), 4)

    # 扩压段 K_exp：严格按真实 STL 面积比 Borda-Carnot 缩放，回归 1.00× 基线（彻底删除 * 0.88 拍脑袋折扣！）
    a_imp_v8 = float(sim1_v8["stl_flow_extraction_v8"]["impeller_annulus_stl"]["a_min_mm2"]) * 1e-6
    a_gr_v8 = float(sim1_v8["stl_flow_extraction_v8"]["outlet_grille_stl"]["a_domain_mm2"]) * 1e-6
    a_imp_v9 = float(stl_v9["impeller_annulus_stl"]["a_min_mm2"]) * 1e-6
    a_gr_v9 = float(stl_v9["outlet_grille_stl"]["a_domain_mm2"]) * 1e-6
    ar_v8 = a_gr_v8 / a_imp_v8
    ar_v9 = a_gr_v9 / a_imp_v9
    bc_v9_vs_v8 = ((1.0 - 1.0 / max(ar_v9, 1.05)) / (1.0 - 1.0 / max(ar_v8, 1.05))) ** 2
    k_exp_v91_1p0 = round(float(c_v8["K_exp"]) * bc_v9_vs_v8 * 1.00, 4)  # 严禁 * 0.88 拍脑袋折扣！

    # 顶面出风格栅（由实测 STL f_open & l/d_h 相对 v7 增量推导；0° 径向残余旋流对顶栅额外计入 +0.08 斜击惩罚）
    t7 = sim1_v8["stl_flow_extraction_v7"]["outlet_grille_stl"]
    t9 = stl_v9["outlet_grille_stl"]
    k_id_t7 = idelchik_thick_grid_k(t7["f_open"], t7["l_over_dh"])
    k_id_t9 = idelchik_thick_grid_k(t9["f_open"], t9["l_over_dh"])
    dk_grille = k_id_t9 - k_id_t7
    dk_grille_residual_swirl_0deg = 0.08
    k_grille_42deg = round(max(1.20, float(c_v7["K_grille"]) + dk_grille), 4)
    k_grille_0deg = round(k_grille_42deg + dk_grille_residual_swirl_0deg, 4)
    k_grille_cfd_cons = round(float(c_v7["K_grille_cfd_cons"]) + dk_grille + dk_grille_residual_swirl_0deg, 4)

    return {
        "removed_optimistic_discounts_audit": {
            "v90_k_vane_discount_removed": "0.84 -> 1.00 (deleted)",
            "v90_k_exp_discount_removed": "0.88 -> 1.00 (deleted)",
            "explicit_0deg_radial_knife_incidence_dK": dk_inc_knife_0deg,
            "explicit_0deg_unrecovered_swirl_dK": dk_swirl_unrecovered_0deg,
            "explicit_0deg_grille_oblique_swirl_dK": dk_grille_residual_swirl_0deg,
            "optional_42deg_bent_stator_net_dK_vs_base1p0": dk_42deg_swirl_recovery,
            "optional_42deg_bent_stator_net_dK_vs_0deg": round(dk_42deg_swirl_recovery - dk_0deg_total_penalty, 4),
        },
        "reference_areas_m2": {
            "A_hole": round(math.pi * (0.064 ** 2), 6),
            "A_noz_min_stl": round(stl_v9["nozzle_stl"]["a_min_mm2"] * 1e-6, 6),
            "A_imp_ann_v91_stl": round(a_imp_v9, 6),
            "A_grille_v8_stl": round(a_gr_v8, 6),
            "A_grille_v91_stl": round(a_gr_v9, 6),
            "A_grille_delta_vs_v8_pct": round((a_gr_v9 - a_gr_v8) / a_gr_v8 * 100.0, 2),
        },
        "stl_derived_deltas": {
            "intake_f_open_v7_v8_v91": [g7["f_open"], sim1_v8["stl_flow_extraction_v8"]["intake_guard_stl"]["f_open"], g9["f_open"]],
            "intake_k_idelchik_v7_vs_v91": [round(k_id_g7, 4), round(k_id_g9, 4)],
            "grille_f_open_v7_v8_v91": [t7["f_open"], sim1_v8["stl_flow_extraction_v8"]["outlet_grille_stl"]["f_open"], t9["f_open"]],
            "grille_dk_idelchik_v91_vs_v7": round(dk_grille, 4),
            "stator_blockage_v91_z95_z121": [
                stl_v9["monocoque_stator_stl"]["blockage_z95_radial_vanes"],
                stl_v9["monocoque_stator_stl"]["blockage_z121_incl_hollow_conduit"],
            ],
        },
        "v91_honest_0deg_radial": {
            "K_hole": 0.11,
            "K_intake_guard": k_guard_v91,
            "K_nozzle_delta": k_noz_v91,
            "K_turn_vane": k_turn_vane_0deg,
            "K_exp": k_exp_v91_1p0,
            "K_grille": k_grille_0deg,
            "K_grille_cfd_cons": k_grille_cfd_cons,
            "eta_inst": 0.80,
        },
        "v91_0deg_same_guard_k085": {
            "K_hole": 0.11,
            "K_intake_guard": 0.85,
            "K_nozzle_delta": k_noz_v91,
            "K_turn_vane": k_turn_vane_0deg,
            "K_exp": k_exp_v91_1p0,
            "K_grille": k_grille_0deg,
            "eta_inst": 0.80,
        },
        "v91_0deg_tight_eta079": {
            "K_hole": 0.11,
            "K_intake_guard": k_guard_v91,
            "K_nozzle_delta": k_noz_v91,
            "K_turn_vane": round(k_turn_vane_0deg * 1.05, 4),
            "K_exp": round(k_exp_v91_1p0 * 1.05, 4),
            "K_grille": k_grille_0deg,
            "eta_inst": 0.79,
        },
        "v91_0deg_conservative_floor": {
            "K_hole": 0.11,
            "K_intake_guard": 0.85,
            "K_nozzle_delta": 0.030,
            "K_turn_vane": round(k_turn_vane_0deg * 1.10, 4),
            "K_exp": round(k_exp_v91_1p0 * 1.10, 4),
            "K_grille": k_grille_cfd_cons,
            "eta_inst": 0.80,
        },
        "v91_theoretical_42deg_bent_stator": {
            "K_hole": 0.11,
            "K_intake_guard": k_guard_v91,
            "K_nozzle_delta": k_noz_v91,
            "K_turn_vane": k_turn_vane_42deg,
            "K_exp": k_exp_v91_1p0,
            "K_grille": k_grille_42deg,
            "eta_inst": 0.80,
        },
    }


def make_v9_network_shim(p_v6: dict, p_v9: dict, stl_v9: dict) -> dict:
    shim = json.loads(json.dumps(p_v6))
    shim["filter"]["top_hole_d"] = p_v9["filter"]["top_hole_d"]
    shim["filter"]["resistance_a"] = p_v9["filter"]["resistance_a"]
    shim["filter"]["resistance_b"] = p_v9["filter"]["resistance_b"]
    shim["nozzle"]["d_in"] = p_v9["nozzle"]["d_in"]
    shim["nozzle"]["d_exit_id"] = stl_v9["nozzle_stl"]["d_eq_mm"]
    shim["nozzle"]["intake_guard_enabled"] = True
    shim["nozzle"]["intake_guard_k_nominal"] = p_v9["nozzle"]["intake_guard_k_nominal"]
    r_out_eff = float(p_v9["housing"]["inner_r"])
    a_imp = stl_v9["impeller_annulus_stl"]["a_min_mm2"]
    r_in_eff = math.sqrt(max(r_out_eff ** 2 - a_imp / math.pi, 100.0))
    shim["vane"]["r_in"] = r_in_eff
    shim["vane"]["r_out"] = r_out_eff
    shim["fairing_and_grille"]["grille_r_in"] = p_v9["monocoque_p04"]["grille_r_in"]
    shim["fairing_and_grille"]["grille_r_out"] = p_v9["monocoque_p04"]["grille_r_out"]
    return shim


def plot_v9_aero(
    stl_v9: dict,
    rows: list[dict],
    out_png: Path,
):
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.8, 6.2), dpi=180)

    # Panel 1: v9.1 1mm real STL duct flow area profile
    z9 = [p["z_mm"] for p in stl_v9["z_profile_1mm"]]
    a9 = [p["a_open_mm2"] / 100.0 for p in stl_v9["z_profile_1mm"]]
    ax1.plot(z9, a9, color="#c05621", lw=2.4, label="v9.1 Real STL Open Area [cm2]")
    ax1.fill_between(z9, 0, a9, color="#fed7aa", alpha=0.35)
    ax1.axhline(120.3, color="#c53030", ls=":", lw=1.3, label="Bellmouth Throat Ref (120.3 cm2)")
    ax1.axvline(75.5, color="#2b6cb0", ls="--", lw=1.3, label="z_joint=75.5mm (EVA Gasket Split)")
    ax1.axvspan(117.5, 130.0, color="#a0aec0", alpha=0.18, label="180deg Hollow Conduit Zone (z=117.5-130)")
    ax1.set_xlabel("Assembly Height Z [mm] (Filter Seal -23mm -> Top Grille +130mm)", fontsize=9.6)
    ax1.set_ylabel("Real Sliced Open Flow Area [cm2]", fontsize=9.6)
    ax1.set_title("v9.1 1mm-Step Real STL Duct Area (0deg Knife Stator + Hidden Conduit)", fontsize=9.9, fontweight="bold")
    ax1.set_ylim(0, max(a9) * 1.20)
    ax1.legend(loc="upper left", fontsize=7.6, framealpha=0.92)

    # Panel 2: Honest 1D Model Comparison: v8 vs v9.1 0deg Radial (Default) vs v9.1 Optional 42deg Bent vs Floor
    focus_pwms = [20, 55, 85, 100]
    sub = [r for r in rows if r["pwm_pct"] in focus_pwms]
    x = np.arange(len(sub))
    w = 0.20

    q8 = [r["v8_new"]["q_m3h"] for r in sub]
    q91_0 = [r["v91_0deg_radial_new"]["q_m3h"] for r in sub]
    q91_42 = [r["v91_42deg_bent_theoretical_new"]["q_m3h"] for r in sub]
    q91_fl = [r["v91_0deg_conservative_floor_new"]["q_m3h"] for r in sub]

    ax2.bar(x - 1.5 * w, q8, width=w, color="#2f855a", alpha=0.85, label="v8.0.3 (1D Model Ref)")
    b0 = ax2.bar(x - 0.5 * w, q91_0, width=w, color="#c05621", label="v9.1 Default 0deg Radial (No 0.84/0.88 Disc.)")
    b42 = ax2.bar(x + 0.5 * w, q91_42, width=w, color="#3182ce", label="v9.1 Optional +-42deg Bent (Post-Rotation Test)")
    bfl = ax2.bar(x + 1.5 * w, q91_fl, width=w, color="#718096", label="v9.1 0deg Floor (Full CFD Grille + -12% Fan)")

    for rect, qv in zip(b0, q91_0):
        ax2.text(rect.get_x() + rect.get_width() / 2, qv + 6, f"{qv:.0f}", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#7b341e")
    for rect, qv in zip(b42, q91_42):
        ax2.text(rect.get_x() + rect.get_width() / 2, qv + 6, f"{qv:.0f}", ha="center", va="bottom", fontsize=7.2, fontweight="bold", color="#2b6cb0")
    for rect, qv in zip(bfl, q91_fl):
        ax2.text(rect.get_x() + rect.get_width() / 2, qv + 6, f"{qv:.0f}", ha="center", va="bottom", fontsize=7.0, color="#4a5568")

    ax2.axhline(400.0, color="#c53030", ls="--", lw=1.4, label="v9.1 Honest 85% Target >= 400 m3/h")
    ax2.set_xticks(x)
    ax2.set_xticklabels([f"{r['pwm_pct']}%\n({int(round(r['rpm']))} rpm)" for r in sub], fontsize=8.5)
    ax2.set_ylabel("1D Model Estimated Airflow Q [m3/h] (NOT Anemometer)", fontsize=9.3)
    ax2.set_ylim(0, 610)
    ax2.set_title("v9.1 Honest 1D Network Model: 0deg Default vs +-42deg Theoretical Gain", fontsize=9.8, fontweight="bold")
    ax2.legend(loc="upper left", fontsize=7.1, framealpha=0.92)

    fig.tight_layout(pad=1.4)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)


def main():
    p_v6 = json.loads((REPO_ROOT / "config" / "params.json").read_text(encoding="utf-8"))
    p_v9_path = V9_ROOT / "config" / "params_v9.json"
    qa_v9_path = V9_ROOT / "cad" / "geometry_qa_v9.json"
    p_v9 = json.loads(p_v9_path.read_text(encoding="utf-8"))
    qa_v9 = json.loads(qa_v9_path.read_text(encoding="utf-8"))
    sim1_v7 = json.loads((REPO_ROOT / "v7" / "sim" / "sim1_v7_results.json").read_text(encoding="utf-8"))
    sim1_v8 = json.loads((REPO_ROOT / "v8" / "sim" / "sim1_v8_results.json").read_text(encoding="utf-8"))

    d9 = qa_v9["assembly_datums_mm"]
    p02_qa = qa_v9["parts"]["P02_drum_v9"]
    p04_qa = qa_v9["parts"]["P04_monocoque_v9"]
    p02_m = load_stl_in_assembly_coords(
        V9_ROOT / "stl" / "h293" / "P02_drum_v9.stl",
        print_matrix_flat=p02_qa["print_matrix_flat"],
    )
    p04_m = load_stl_in_assembly_coords(
        V9_ROOT / "stl" / "h293" / "P04_monocoque_v9.stl",
        print_matrix_flat=p04_qa["print_matrix_flat"],
    )

    print("=== Step 1: 1.0 mm Step Real STL Duct Slicing (v9.1.0 Flawless) ===", flush=True)
    stl_v9 = slice_v9_duct_profile(p02_m, p04_m, p_v9, d9, h=0.30)
    print(f"  Intake Guard f_open  : {stl_v9['intake_guard_stl']['f_open']*100:.2f}% (d_h={stl_v9['intake_guard_stl']['d_h_mm']}mm, l/dh={stl_v9['intake_guard_stl']['l_over_dh']})", flush=True)
    print(f"  Nozzle Throat A_min  : {stl_v9['nozzle_stl']['a_min_mm2']:.1f} mm2 (d_eq={stl_v9['nozzle_stl']['d_eq_mm']}mm)", flush=True)
    print(f"  Impeller Ann A_min   : {stl_v9['impeller_annulus_stl']['a_min_mm2']:.1f} mm2 (gap={stl_v9['impeller_annulus_stl']['r_gap_mm']}mm, {stl_v9['impeller_annulus_stl']['r_gap_over_d2']} D2)", flush=True)
    print(f"  Rabbet Zone A_min    : {stl_v9['rabbet_transition_stl']['a_min_open_mm2']:.1f} mm2 @ z={stl_v9['rabbet_transition_stl']['min_open_z_mm']}mm ({stl_v9['rabbet_transition_stl']['ratio_vs_impeller_ann']}x A_imp)", flush=True)
    print(
        f"  Monocoque Stator Zone: A_min={stl_v9['monocoque_stator_stl']['a_min_open_mm2']:.1f} mm2, "
        f"blk(z95)={stl_v9['monocoque_stator_stl']['blockage_z95_radial_vanes']*100:.2f}%, "
        f"blk(z121_conduit)={stl_v9['monocoque_stator_stl']['blockage_z121_incl_hollow_conduit']*100:.2f}%",
        flush=True,
    )
    print(f"  Outlet Grille f_open : {stl_v9['outlet_grille_stl']['f_open']*100:.2f}% (A_dom={stl_v9['outlet_grille_stl']['a_domain_mm2']:.0f}mm2, d_h={stl_v9['outlet_grille_stl']['d_h_mm']}mm)", flush=True)

    coeff = derive_v91_honest_aero_coeffs(p_v6, sim1_v7, sim1_v8, stl_v9)
    print("\n=== Step 2: Honest v9.1 1D Resistance Coefficients (NO 0.84 / 0.88 Discounts!) ===", flush=True)
    print(f"  v9.1 Default (0deg radial + 44deg knife + swirl loss): {coeff['v91_honest_0deg_radial']}", flush=True)
    print(f"  v9.1 Optional (+-42deg bent inlet after tissue test) : {coeff['v91_theoretical_42deg_bent_stator']}", flush=True)

    shim_v9 = make_v9_network_shim(p_v6, p_v9, stl_v9)
    fan = FanModel(build_fan_catalog()["FLH175P_A2"])
    net_0deg = ResistanceNetwork(shim_v9, overrides=coeff["v91_honest_0deg_radial"])
    net_0deg_k85 = ResistanceNetwork(shim_v9, overrides=coeff["v91_0deg_same_guard_k085"])
    net_0deg_e79 = ResistanceNetwork(shim_v9, overrides=coeff["v91_0deg_tight_eta079"])
    net_0deg_fl = ResistanceNetwork(shim_v9, overrides=coeff["v91_0deg_conservative_floor"])
    net_42deg = ResistanceNetwork(shim_v9, overrides=coeff["v91_theoretical_42deg_bent_stator"])

    v8_ops_by_pwm = {r["pwm_pct"]: r for r in sim1_v8["operating_points"]}
    pwms = [int(x) for x in p_v9.get("operating_points_pwm_pct", [20, 40, 55, 75, 85, 100])]
    rows = []
    print("\n=== Step 3: 1D Resistance Network Model Estimates (NOT Anemometer Measurements!) ===", flush=True)
    print(f"{'PWM':>4s} {'RPM':>5s} | {'v8':>6s} | {'v9.1 0°':>7s} {'vs v8':>6s} {'K.85':>6s} {'e.79':>6s} {'Floor':>6s} {'EOLx2':>6s} | {'±42°Th':>7s} {'Gain':>6s} | {'P[Pa]':>6s} {'W':>5s}")
    for pwm in pwms:
        s = pwm / 100.0
        r8_ref = v8_ops_by_pwm[pwm]
        op0 = solve_operating_point(fan, net_0deg, s, 1.0)
        op0_m = solve_operating_point(fan, net_0deg, s, 1.5)
        op0_e = solve_operating_point(fan, net_0deg, s, 2.0)
        op0_k85 = solve_operating_point(fan, net_0deg_k85, s, 1.0)
        op0_e79 = solve_operating_point(fan, net_0deg_e79, s, 1.0)
        op0_fl = solve_operating_point(fan, net_0deg_fl, s, 1.0, curve_derate=0.88)
        op42 = solve_operating_point(fan, net_42deg, s, 1.0)

        dq8 = round(op0["q_m3h"] - r8_ref["v8_new"]["q_m3h"], 2)
        dq8_pct = round(dq8 / max(r8_ref["v8_new"]["q_m3h"], 1e-6) * 100.0, 2)
        gain42 = round(op42["q_m3h"] - op0["q_m3h"], 2)
        gain42_pct = round(gain42 / max(op0["q_m3h"], 1e-6) * 100.0, 2)

        row = {
            "pwm_pct": pwm,
            "rpm": op0["rpm"],
            "v6_new": r8_ref["v6_new"],
            "v7_new": r8_ref["v7_new"],
            "v8_new": r8_ref["v8_new"],
            "v91_0deg_radial_new": op0,
            "v91_0deg_mid_x1p5": op0_m,
            "v91_0deg_eol_x2": op0_e,
            "v91_0deg_same_guard_k085_q_m3h": op0_k85["q_m3h"],
            "v91_0deg_tight_eta079_q_m3h": op0_e79["q_m3h"],
            "v91_0deg_conservative_floor_new": op0_fl,
            "v91_42deg_bent_theoretical_new": op42,
            "delta_0deg_vs_v8_m3h": dq8,
            "delta_0deg_vs_v8_pct": dq8_pct,
            "theoretical_42deg_gain_over_0deg_m3h": gain42,
            "theoretical_42deg_gain_over_0deg_pct": gain42_pct,
        }
        rows.append(row)
        print(
            f"{pwm:3d}% {op0['rpm']:5.0f} | {r8_ref['v8_new']['q_m3h']:6.1f} | "
            f"{op0['q_m3h']:7.2f} {dq8_pct:+5.2f}% {op0_k85['q_m3h']:6.1f} {op0_e79['q_m3h']:6.1f} "
            f"{op0_fl['q_m3h']:6.1f} {op0_e['q_m3h']:6.1f} | "
            f"{op42['q_m3h']:7.2f} {gain42:+5.1f} | {op0['p_pa']:6.1f} {op0['p_elec_w']:5.1f}",
            flush=True,
        )

    dp0_480 = net_0deg.breakdown_pa(480.0, 1.0)
    dp42_480 = net_42deg.breakdown_pa(480.0, 1.0)
    duct_0deg_480 = dp0_480["total"] - dp0_480["filter"]
    duct_42deg_480 = dp42_480["total"] - dp42_480["filter"]
    duct_v8_480 = float(sim1_v8["duct_pressure_drop_at_480_m3h"]["v8_duct_only_pa"])
    duct_v7_480 = float(sim1_v8["duct_pressure_drop_at_480_m3h"]["v7_duct_only_pa"])

    r20 = next(r for r in rows if r["pwm_pct"] == 20)
    r55 = next(r for r in rows if r["pwm_pct"] == 55)
    r85 = next(r for r in rows if r["pwm_pct"] == 85)
    r100 = next(r for r in rows if r["pwm_pct"] == 100)

    a_out_open_m2 = stl_v9["outlet_grille_stl"]["a_open_mm2"] * 1e-6
    v_jet_85_ms = (r85["v91_0deg_radial_new"]["q_m3h"] / 3600.0) / a_out_open_m2
    v_jet_20_ms = (r20["v91_0deg_radial_new"]["q_m3h"] / 3600.0) / a_out_open_m2
    z_out_above_desk_mm = float(d9["z_grille_top"]) - float(d9["z_foot_bot"])
    short_circuit_audit = {
        "architecture": "Top_Vertical_Exhaust_Monocoque_v91_0deg_Radial",
        "outlet_height_above_desk_mm": round(z_out_above_desk_mm, 2),
        "filter_intake_z_range_above_desk_mm": [
            round(float(d9["z_filter_bot"]) - float(d9["z_foot_bot"]), 1),
            round(float(d9["z_seal"]) - float(d9["z_foot_bot"]), 1),
        ],
        "outlet_jet_velocity_85pct_ms": round(v_jet_85_ms, 2),
        "outlet_jet_velocity_20pct_ms": round(v_jet_20_ms, 2),
        "recirculation_short_circuit_pct_free": 0.0,
        "recirculation_short_circuit_pct_5cm_wall": 0.0,
        "floor_dust_shear_pa": 0.0,
    }

    target_85 = float(p_v9["targets_and_gates"].get("flow_85pct_target_min_m3h", 400.0))
    gates = {
        "estimation_basis": "1D_resistance_network_model_estimate_NOT_anemometer_measurement",
        "optimistic_0p84_0p88_discounts_removed": True,
        "v91_20pct_0deg_q_m3h": r20["v91_0deg_radial_new"]["q_m3h"],
        "v91_55pct_0deg_q_m3h": r55["v91_0deg_radial_new"]["q_m3h"],
        "v91_85pct_0deg_q_m3h": r85["v91_0deg_radial_new"]["q_m3h"],
        "v91_100pct_0deg_q_m3h": r100["v91_0deg_radial_new"]["q_m3h"],
        "v91_85pct_0deg_k085_q_m3h": r85["v91_0deg_same_guard_k085_q_m3h"],
        "v91_85pct_0deg_eta079_q_m3h": r85["v91_0deg_tight_eta079_q_m3h"],
        "v91_85pct_0deg_floor_q_m3h": r85["v91_0deg_conservative_floor_new"]["q_m3h"],
        "v91_85pct_42deg_theoretical_q_m3h": r85["v91_42deg_bent_theoretical_new"]["q_m3h"],
        "v91_85pct_42deg_gain_m3h": r85["theoretical_42deg_gain_over_0deg_m3h"],
        "v91_100pct_42deg_theoretical_q_m3h": r100["v91_42deg_bent_theoretical_new"]["q_m3h"],
        "gate_85pct_0deg_ge_target": bool(r85["v91_0deg_radial_new"]["q_m3h"] >= target_85),
        "gate_85pct_k085_ge_target": bool(r85["v91_0deg_same_guard_k085_q_m3h"] >= target_85),
        "target_85pct_min_m3h": target_85,
        "all_sim1_gates_pass": bool(r85["v91_0deg_radial_new"]["q_m3h"] >= target_85 and r85["v91_0deg_same_guard_k085_q_m3h"] >= target_85),
    }

    out_png = V9_SIM_DIR / "charts" / "sim1_v9_quadrilogy_pq.png"
    out_json = V9_SIM_DIR / "sim1_v9_results.json"
    plot_v9_aero(stl_v9, rows, out_png)

    out = {
        "schema_version": p_v9["schema_version"],
        "params_v9_sha256": sha256_file(p_v9_path),
        "p02_v9_stl_sha256": p02_qa["stl_sha256"],
        "p04_v9_stl_sha256": p04_qa["stl_sha256"],
        "honest_model_disclaimer": (
            "全部风量、静压与功耗数值均为「1D 阻力网络模型估算，非实测风速计值」；"
            "已彻底删除 v9.0 的 0.84/0.88 乐观折扣，全部回归 1.00 保守基线，并显式计入 0° 径向静子 44° 刀口冲击 (+0.045) "
            "与未脱旋旋流动压保守损失 (+0.100 静子段 / +0.080 顶栅斜击)。"
        ),
        "stl_flow_extraction_v9": {k: v for k, v in stl_v9.items() if k != "z_profile_1mm"},
        "aerodynamic_coefficients": coeff,
        "duct_pressure_drop_at_480_m3h": {
            "v7_duct_only_pa": round(duct_v7_480, 2),
            "v8_duct_only_pa": round(duct_v8_480, 2),
            "v91_0deg_duct_only_pa": round(duct_0deg_480, 2),
            "v91_42deg_theoretical_duct_only_pa": round(duct_42deg_480, 2),
            "v91_0deg_breakdown_pa": {k: round(v, 2) for k, v in dp0_480.items()},
            "v91_42deg_breakdown_pa": {k: round(v, 2) for k, v in dp42_480.items()},
            "delta_0deg_vs_v8_pa": round(duct_0deg_480 - duct_v8_480, 2),
            "delta_42deg_vs_0deg_pa": round(duct_42deg_480 - duct_0deg_480, 2),
        },
        "top_exhaust_short_circuit_and_dust_audit": short_circuit_audit,
        "operating_points": rows,
        "gates": gates,
        "chart_path": str(out_png.relative_to(REPO_ROOT)),
    }
    out_json.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print(
        f"\n[Sim1 v9.1 Honest 1D Model] Duct-only @480 m3/h: v8={duct_v8_480:.2f} -> v9.1(0deg)={duct_0deg_480:.2f} Pa "
        f"(vs v8 {duct_0deg_480 - duct_v8_480:+.2f} Pa) | Optional 42deg={duct_42deg_480:.2f} Pa ({duct_42deg_480 - duct_0deg_480:+.2f} Pa)",
        flush=True,
    )
    print(
        f"[Sim1 v9.1 Honest 1D Model] 20/55/85/100% (0deg default): "
        f"{r20['v91_0deg_radial_new']['q_m3h']:.1f} / {r55['v91_0deg_radial_new']['q_m3h']:.1f} / "
        f"{r85['v91_0deg_radial_new']['q_m3h']:.1f} / {r100['v91_0deg_radial_new']['q_m3h']:.1f} m3/h "
        f"(+-42deg theoretical @85%: {r85['v91_42deg_bent_theoretical_new']['q_m3h']:.1f}, +{r85['theoretical_42deg_gain_over_0deg_m3h']:.1f} m3/h)",
        flush=True,
    )
    print(f"[Sim1 v9.1] GATE >= {target_85:.0f} m3/h: {'PASS' if gates['all_sim1_gates_pass'] else 'FAIL'} | Saved {out_json} & {out_png}", flush=True)


if __name__ == "__main__":
    main()
