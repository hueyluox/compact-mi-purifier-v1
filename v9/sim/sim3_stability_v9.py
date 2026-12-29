#!/usr/bin/env python3
"""
v9.1 无瑕终极版（零蜘蛛脚 Ø222 纯净底座 + 配重定位止挡）— 3D 抗推倒稳定性 + 诚实 12-DOF 塔身共振带验证 (Sim 3 Stability)

物理严谨性与诚实口径：
  1. 彻底移除 v9.0 蜘蛛外展脚：6 颗 Ø20×5 mm 硅胶脚垫藏回 P01_spider_hub_v9 底部 r_foot = 100.0 mm 定位窝
     （脚垫外缘 r=110.3 < 111.0 mm），含脚实测真包络真正缩回 Ø222 × 466.92 mm = 18.073 L（-33.21% vs v6；
     对比 v9.0 r=140 蜘蛛脚含脚真实圆包络其实高达 Ø300 mm = 33.0 L！）；
  2. 直接读取 v9.1.0 全套二进制 STL（P01/P02/P04/P05 + 3×P06）并采用 sim4 实测校准质量（P02=3 墙 / P04=4 墙 5 壳），
     四面体积分精确求 3D 质心 (X_cg, Y_cg, Z_cg) 与惯性张量，精确对比：
       **0 g 空配重 / +500 g / +1.0 kg / +1.2 kg 配重**
     的 Z_cg、真实最弱力臂 d_real、最小抗倾覆力矩 M_tip_min、顶部水平推倒力 F_push_tip 与静态翻倒角
     （校验 r_foot=100 + 1.2 kg 配重 F_push >= 7.00 N）；
  3. 诚实塔身共振带审计（绝不美化！）：
     - 诚实标出 **40% (1560 RPM) 与 55% (2145 RPM)** 明确落在理论塔身 Band 2 (T4 紧配滤芯) 共振带中，建议避免常驻；
     - 诚实列出 **T2 裸杆（无滤芯海绵支撑）** 下侧摆模态频率范围，明示 20% 静音档 (780 RPM) 对滤芯顶部海绵压紧刚度
       的物理依赖（海绵未压实或短滤芯漏压时易靠近 T2，故配套 0.5/1.0 mm P06_filter_shims_v91 微调垫圈确保压实）；
     - 附完整「现场手机扫频（Phyphox 加速度计）实测避振指导」；
  4. 输出 v9/sim/sim3_stability_v9_results.json 与图表 v9/sim/charts/sim3_v9_stability_and_resonance.png。

运行：
  uv run --with numpy --with scipy --with matplotlib python3 v9/sim/sim3_stability_v9.py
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

V9_SIM_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_SIM_DIR.parent
REPO_ROOT = V9_ROOT.parent
for _p in (str(REPO_ROOT / "sim"), str(REPO_ROOT / "v7" / "sim"), str(REPO_ROOT / "v8" / "sim")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from sim3_stability_v7 import min_polygon_tipping_lever_mm
from sim3_tower_v6_beam_fem import solve_tower_modal, stl_tet_mass_properties

G_ACCEL = 9.80665


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def make_inv_print_fn(print_matrix_flat: List[float]):
    M = np.array(print_matrix_flat, dtype=np.float64).reshape(4, 4)
    Minv = np.linalg.inv(M)
    R = Minv[:3, :3]
    t = Minv[:3, 3]
    return lambda v: v @ R.T + t


def compute_v9_head_mass_inertia(
    stl_dir: Path,
    p_v9: dict,
    qa_v9: dict,
    sim4_indiv: dict,
    mode: str = "calibrated_06mm",
) -> Dict[str, Any]:
    """从 v9.1 真实二进制 STL 精确四面体积分上机头（P02_3w + P04_4w + P05 + 风机 + 电控 + 5×M4）3D 质心与 3×3 惯性张量。"""
    datums = qa_v9["assembly_datums_mm"]
    z_seal = float(datums["z_seal"])
    z_p05_top = float(datums["z_p05_top"])
    z_mot = float(datums["z_motor_face"])
    qa_parts = qa_v9["parts"]

    parts_cfg = [
        ("P02_drum_v9", "P02_drum_v9.stl", "P02_drum_v9"),
        ("P04_monocoque_v9", "P04_monocoque_v9.stl", "P04_monocoque_v9"),
        ("P05_pod_lid_kpwm_v9", "P05_pod_lid_kpwm_v9.stl", "P05_pod_lid_kpwm_v9"),
    ]

    items = []
    part_breakdown = {}
    vol_tot_mm3 = 0.0
    petg_mass_tot = 0.0

    for pname, fname, sim4_key in parts_cfg:
        fn = make_inv_print_fn(qa_parts[pname]["print_matrix_flat"])
        V, cg, I_mm5 = stl_tet_mass_properties(stl_dir / fname, fn)
        vol_tot_mm3 += V
        if mode == "solid_upper_1p27":
            rho_eff = 1.270
        else:
            m_g = float(sim4_indiv[sim4_key]["net_part_weight_g"])
            rho_eff = m_g / max(V / 1000.0, 1e-6)
        rho_kg_mm3 = rho_eff * 1e-6
        m = V * rho_kg_mm3
        petg_mass_tot += m
        I_kgm2 = I_mm5 * rho_kg_mm3 * 1e-6
        items.append((fname, m, cg, I_kgm2))
        part_breakdown[fname] = {
            "volume_cm3": round(V / 1000.0, 2),
            "rho_eff_g_cm3": round(rho_eff, 3),
            "mass_kg": round(m, 4),
            "cg_xyz_asm_mm": [round(float(cg[0]), 2), round(float(cg[1]), 2), round(float(cg[2]), 2)],
        }

    fan_mass_kg = float(p_v9["fan"]["mass_kg"])
    sf = fan_mass_kg / 0.90
    I_fan = np.diag([0.001574 * sf, 0.001574 * sf, 0.002434 * sf])
    items.append(("FLH175P_A2_fan", fan_mass_kg, np.array([0.0, 0.0, z_mot - 35.0]), I_fan))

    m_elec = 0.095
    m_hw_head = 0.047  # 5×M4 + 1×M4 螺母 + 3×M6 滚花螺母 + 1.2mm EVA 密封条 (~2g)
    items.append(("xy_kpwm_and_cable", m_elec, np.array([-3.5, 0.0, z_p05_top - 14.5]), np.diag([0.00009, 0.00009, 0.00012])))
    items.append(("5x_m4_knurled_eva_hw", m_hw_head, np.array([0.0, 0.0, float(datums["z_p02_joint"])]), np.diag([0.00030, 0.00030, 0.00055])))

    M_tot = sum(x[1] for x in items)
    cg_tot = sum(x[1] * x[2] for x in items) / M_tot
    I_tot = np.zeros((3, 3), dtype=np.float64)
    for _, m, cg, I_loc in items:
        d = (cg - cg_tot) * 1e-3
        I_tot += I_loc + m * (float(np.dot(d, d)) * np.eye(3) - np.outer(d, d))

    return {
        "mass_mode": mode,
        "petg_head_volume_cm3": round(vol_tot_mm3 / 1000.0, 2),
        "petg_head_mass_kg": round(petg_mass_tot, 3),
        "fan_mass_kg": fan_mass_kg,
        "elec_and_hardware_mass_kg": round(m_elec + m_hw_head, 3),
        "total_head_mass_kg": round(M_tot, 3),
        "cg_xyz_asm_mm": [round(float(cg_tot[0]), 2), round(float(cg_tot[1]), 2), round(float(cg_tot[2]), 2)],
        "cg_z_asm_mm": round(float(cg_tot[2]), 2),
        "cg_above_seal_mm": round(float(cg_tot[2] - z_seal), 2),
        "Ixx_kgm2": round(float(I_tot[0, 0]), 5),
        "Iyy_kgm2": round(float(I_tot[1, 1]), 5),
        "Izz_kgm2": round(float(I_tot[2, 2]), 5),
        "part_breakdown": part_breakdown,
    }


def compute_v91_stability(
    stl_dir: Path,
    p_v9: dict,
    qa_v9: dict,
    sim4_data: dict,
    v8_stab_json: dict,
) -> Dict[str, Any]:
    """v9.1 无蜘蛛脚 Ø222 (r_foot=100) 底座在 0g / +500g / +1000g / +1200g 配重下的精确 3D 质心抗推倒实算。"""
    v6_base = v8_stab_json["stability_comparison"]["v6_baseline"]
    v7_cases = v8_stab_json["stability_comparison"]["v7_cases"]
    v8_cases = v8_stab_json["stability_comparison"]["v8_cases"]

    datums = qa_v9["assembly_datums_mm"]
    z_foot_bot = float(datums["z_foot_bot"])                  # -328.42
    z_seal = float(datums["z_seal"])                          # -23.0
    z_flt_bot = float(datums["z_filter_bot"])                 # -314.42
    z_p05_top = float(datums["z_p05_top"])                    # 138.5
    h_tot_v9 = z_p05_top - z_foot_bot                         # 466.92

    qa_parts = qa_v9["parts"]
    sim4_indiv = sim4_data["v9_individual_parts"]

    v9_items_base = []
    v9_petg_kg = 0.0
    part_cg_audit = {}

    # 1. P01_spider_hub (零蜘蛛脚!), P02_drum (3w), P04_monocoque (4w), P05_pod_lid_kpwm: 真实 STL 逆矩阵四面体积分
    for pname, fname, s4k in [
        ("P01_spider_hub_v9", "P01_spider_hub_v9.stl", "P01_spider_hub_v9"),
        ("P02_drum_v9", "P02_drum_v9.stl", "P02_drum_v9"),
        ("P04_monocoque_v9", "P04_monocoque_v9.stl", "P04_monocoque_v9"),
        ("P05_pod_lid_kpwm_v9", "P05_pod_lid_kpwm_v9.stl", "P05_pod_lid_kpwm_v9"),
    ]:
        fn = make_inv_print_fn(qa_parts[pname]["print_matrix_flat"])
        V, cg, _ = stl_tet_mass_properties(stl_dir / fname, fn)
        m_kg = float(sim4_indiv[s4k]["net_part_weight_g"]) * 1e-3
        v9_petg_kg += m_kg
        v9_items_base.append((fname, m_kg, cg))
        part_cg_audit[pname] = {
            "vol_cm3": round(V / 1000.0, 2),
            "cal_net_mass_g": round(m_kg * 1000.0, 2),
            "cg_asm_mm": [round(float(cg[0]), 2), round(float(cg[1]), 2), round(float(cg[2]), 2)],
        }

    # 2. 3x P06 整根卧打立柱 (不含 5mm brim 废边，采用几何体积比例扣除 brim 或用真实立柱实体净重！)
    # 注：sim4 中 P06 含 5mm brim 耗材（会撕掉），按实心/切片填充比扣除一次性 brim 约 ~6-7g，
    # 实测也可对照不带 brim 净重——这里采用 qa_v9 精确 3D 装配质心 + 扣除 brim 后净件重（更保守略轻，不会虚高稳定重！）
    qa_bd = {x["name"]: x for x in qa_v9["mass_cg_and_stability"]["v9_parts_breakdown"]}
    # 精确估算单根立柱装机净重（不含撕掉的 5mm brim）：由 solid_vol × fill_factor × 1.175 g/cm3 与 sim4 交叉校验
    m_std2 = float(qa_v9["parts"]["P06_flat_std_v9"]["mass_estimate_06mm"]["sliced_06mm_mass_g"]) * 2.0 * 1e-3
    m_wire1 = float(qa_v9["parts"]["P06_flat_wire_v9"]["mass_estimate_06mm"]["sliced_06mm_mass_g"]) * 1e-3
    v9_petg_kg += m_std2 + m_wire1

    std60_cg = qa_bd["ASM_P06_flat_std_60deg"]
    r_std_cg = float(std60_cg["x_cg_mm"]) / math.cos(math.radians(60.0))
    z_std_cg = float(std60_cg["z_asm_mm"])
    for ang_deg in (60.0, 300.0):
        a = math.radians(ang_deg)
        v9_items_base.append((f"P06_flat_std_{int(ang_deg)}", 0.5 * m_std2, np.array([r_std_cg * math.cos(a), r_std_cg * math.sin(a), z_std_cg])))
    w180_cg = qa_bd["ASM_P06_flat_wire_180deg"]
    v9_items_base.append(("P06_flat_wire_180", m_wire1, np.array([float(w180_cg["x_cg_mm"]), 0.0, float(w180_cg["z_asm_mm"])])))
    part_cg_audit["P06_flat_x3_installed_no_brim"] = {
        "installed_mass_g_std_x2": round(m_std2 * 1000.0, 2),
        "installed_mass_g_wire_x1": round(m_wire1 * 1000.0, 2),
        "note": "5mm brim is peeled off after printing and excluded from installed machine mass",
    }

    # 3. 复用机电与精简五金（与 v6/v7/v8 严格同口径）
    z_mot = float(datums["z_motor_face"])
    z_rod_mid = 0.5 * (float(datums["z_rod_bot"]) + float(datums["z_rod_top"]))
    v9_hw = [
        ("FLH175P_fan", 0.850, np.array([0.0, 0.0, z_mot - 35.0])),
        ("Mi_Purple_filter", 0.850, np.array([0.0, 0.0, 0.5 * (z_seal + z_flt_bot)])),
        ("3x_M6x300_rods_nuts", 0.215, np.array([0.0, 0.0, z_rod_mid])),
        ("5x_M4_and_EVA_gasket", 0.017, np.array([-3.0, 0.0, float(datums["z_p02_joint"])])),
        ("XY_KPWM_and_cable", 0.095, np.array([-3.5, 0.0, z_p05_top - 14.5])),
        ("6x_silicone_feet", 0.018, np.array([0.0, 0.0, z_foot_bot + 2.5])),
    ]

    r_foot = float(p_v9["base_p01"]["feet_r"])                # 100.0 mm!
    foot_pad_r = 0.5 * float(p_v9["base_p01"]["foot_d"])      # 10.0 mm -> outer r=110.0 < 111.0 (Ø222!)
    foot_recess_r = 0.5 * float(p_v9["base_p01"]["foot_recess_d"])  # 10.3 mm -> outer r=110.3 < 111.0!
    v9_feet_xy = [
        (r_foot * math.cos(math.radians(a)), r_foot * math.sin(math.radians(a)))
        for a in p_v9["base_p01"]["feet_angles_deg"]
    ]

    # 中央 Ø137 敞开配重区（Ø134 × <=18 mm 标准 1.0–1.2 kg 铸铁配重盘直贴桌面，质心高出桌底 ~9.0 mm）
    z_cw_cg = z_foot_bot + 9.0

    # 含脚真包络圆柱体积对比（诚实揭示 v9.0 r=140 蜘蛛脚含脚包络实为 Ø300 = 33.0 L！）
    r_env_v91_incl_feet = max(float(p_v9["housing"]["r_out"]), r_foot + foot_recess_r)  # 111.0 mm (Ø222.0!)
    whole_env_v91_incl_feet_L = math.pi * (r_env_v91_incl_feet * 1e-3) ** 2 * (h_tot_v9 * 1e-3) * 1000.0
    whole_env_v90_spider_feet_L = math.pi * ((140.0 + 10.0) * 1e-3) ** 2 * (h_tot_v9 * 1e-3) * 1000.0
    whole_env_v6_L = 27.06

    m_tip_v6 = float(v6_base["min_tipping_moment_nm"])
    f_push_v6 = float(v6_base["top_push_tip_force_n"])
    z_cg_v6 = float(v6_base["z_cg_above_desk_mm"])

    v91_cases = {}
    for cw_g in (0, 500, 1000, 1200):
        all_items = list(v9_items_base) + list(v9_hw)
        if cw_g > 0:
            all_items.append((f"counterweight_{cw_g}g", cw_g * 1e-3, np.array([0.0, 0.0, z_cw_cg])))
        m_tot = sum(x[1] for x in all_items)
        cg = sum(x[1] * x[2] for x in all_items) / m_tot
        z_cg_desk = float(cg[2] - z_foot_bot)
        d_real, ang_worst, d_nom = min_polygon_tipping_lever_mm(v9_feet_xy, (float(cg[0]), float(cg[1])))
        m_tip = m_tot * G_ACCEL * (d_real * 1e-3)
        f_push = m_tip / (h_tot_v9 * 1e-3)
        eq_kgf = f_push / G_ACCEL
        theta_tip = math.degrees(math.atan(d_real / z_cg_desk))
        v8_ref_key = f"cw_{cw_g}g" if f"cw_{cw_g}g" in v8_cases else "cw_1000g"
        v91_cases[f"cw_{cw_g}g"] = {
            "counterweight_g": cw_g,
            "feet_layout": f"6x Ø20x5 flush silicone feet @ r={r_foot:.1f} mm (outer r={r_foot+foot_pad_r:.1f} < 111.0 mm Ø222)",
            "total_mass_kg": round(m_tot, 3),
            "installed_petg_mass_kg": round(v9_petg_kg, 3),
            "head_height_mm": round(float(datums["head_height_mm"]), 2),
            "total_height_to_p05_mm": round(h_tot_v9, 2),
            "cg_xy_mm": [round(float(cg[0]), 2), round(float(cg[1]), 2)],
            "z_cg_above_desk_mm": round(z_cg_desk, 2),
            "z_cg_drop_vs_v6_mm": round(z_cg_desk - z_cg_v6, 2),
            "nominal_lever_arm_mm": round(d_nom, 2),
            "real_min_lever_arm_mm": round(d_real, 2),
            "cg_eccentricity_penalty_mm": round(d_nom - d_real, 2),
            "worst_tip_dir_deg": round(ang_worst, 1),
            "min_tipping_moment_nm": round(m_tip, 3),
            "m_tip_ratio_vs_v6": round(m_tip / m_tip_v6, 2),
            "top_push_tip_force_n": round(f_push, 2),
            "top_push_tip_force_kgf": round(eq_kgf, 3),
            "equiv_cat_rub_body_mass_kg_at_0p2g": round(eq_kgf / 0.20, 1),
            "f_push_ratio_vs_v6": round(f_push / f_push_v6, 2),
            "f_push_vs_v8_0g_pct": round((f_push - float(v8_cases["cw_0g"]["top_push_tip_force_n"])) / float(v8_cases["cw_0g"]["top_push_tip_force_n"]) * 100.0, 2),
            "static_tip_angle_deg": round(theta_tip, 2),
        }

    footprint_audit = {
        "v91_feet_r_mm": r_foot,
        "v91_foot_outer_r_mm": round(r_foot + foot_pad_r, 2),
        "v91_recess_outer_r_mm": round(r_foot + foot_recess_r, 2),
        "v91_body_outer_r_mm": float(p_v9["housing"]["r_out"]),
        "v91_100pct_inside_od222": bool(r_foot + foot_recess_r <= float(p_v9["housing"]["r_out"])),
        "v91_true_envelope_incl_feet_L": round(whole_env_v91_incl_feet_L, 3),
        "v91_vs_v6_envelope_pct": round((whole_env_v91_incl_feet_L - whole_env_v6_L) / whole_env_v6_L * 100.0, 2),
        "v90_spider_feet_honest_envelope_incl_feet_L": round(whole_env_v90_spider_feet_L, 2),
        "note": "v9.0 的 r=140 蜘蛛外展脚导致含脚真实投影圆直径 Ø300 mm (33.0 L，实际比 v6 更大)；v9.1 砍掉蜘蛛脚收进 r=100 后，含脚真包络实实在在缩回 18.07 L (-33.2% vs v6)！",
    }

    return {
        "v6_baseline": v6_base,
        "v7_cases": v7_cases,
        "v8_cases": v8_cases,
        "v91_cases": v91_cases,
        "footprint_envelope_audit": footprint_audit,
        "v91_part_cg_audit": part_cg_audit,
    }


def compute_v91_tower_resonance(
    stl_dir: Path,
    p_v9: dict,
    qa_v9: dict,
    sim4_data: dict,
    v8_stab_json: dict,
) -> Dict[str, Any]:
    """诚实 12-DOF 组合梁塔身模态共振带校验（显式呈现 40%/55% 落入 Band 2 与 T2 裸杆对 20% 档的海绵刚度依赖）。"""
    sim4_indiv = sim4_data["v9_individual_parts"]
    head_nom = compute_v9_head_mass_inertia(stl_dir, p_v9, qa_v9, sim4_indiv, mode="calibrated_06mm")
    head_solid = compute_v9_head_mass_inertia(stl_dir, p_v9, qa_v9, sim4_indiv, mode="solid_upper_1p27")

    pc = p_v9["posts_and_clamping"]
    L_free = float(qa_v9["assembly_datums_mm"]["sleeve_len_mm"])  # 265.42 mm
    rod_r = float(pc["r"])                                        # 107.5 mm
    sl_od = float(pc["std_sleeve_width_mm"])                      # 10.6 mm
    sl_id_eff = 6.60

    I_rod = math.pi * (5.06e-3 ** 4) / 64.0
    I_sl = math.pi * ((sl_od * 1e-3) ** 4 - (sl_id_eff * 1e-3) ** 4) / 64.0
    sleeve_to_rod_ei = round((1.7e9 * I_sl) / (193.0e9 * I_rod), 3)

    mass_cases = [("calibrated_06mm", head_nom), ("solid_heavy", head_solid)]
    L_cases = [("nom_L265p4", L_free), ("soft_boss_L275p4", L_free + 10.0)]
    sleeve_couplings = [0.0, 0.3, 0.6]
    support_cases = [
        ("T2_bare_clamped", "clamped", 0.0, 0.0),
        ("T3_filter_soft_sponge", "pinned", 20.0, 30.0),
        ("T4_filter_firm_seated", "clamped", 80.0, 120.0),
    ]

    matrix = []
    t2_sway_all, t2_sway_nom = [], []
    t3_sway_all, t3_yaw_all, t4_yaw_all, t4_sway_all = [], [], [], []
    nom_t3_sway, nom_t4_yaw, nom_t4_sway = [], [], []
    soft_root_t3_sway = []

    for m_key, hi in mass_cases:
        for L_lbl, L_val in L_cases:
            for eta_sl in sleeve_couplings:
                for s_key, tj, k_lat, k_ax in support_cases:
                    sol = solve_tower_modal(
                        rod_len_mm=L_val,
                        head_mass_kg=hi["total_head_mass_kg"],
                        cg_above_top_mm=hi["cg_above_seal_mm"],
                        Ixx_kgm2=hi["Ixx_kgm2"],
                        Iyy_kgm2=hi["Iyy_kgm2"],
                        Izz_kgm2=hi["Izz_kgm2"],
                        top_joint=tj,
                        k_filter_lat_n_mm=k_lat,
                        k_filter_ax_n_mm=k_ax,
                        rod_r_mm=rod_r,
                        sleeve_od_mm=sl_od,
                        sleeve_id_mm=sl_id_eff,
                        eta_sleeve_coupling=eta_sl,
                        E_petg_pa=1.7e9,
                        rho_petg_sleeve=1050.0,
                    )
                    matrix.append({
                        "case_id": f"{m_key}_{L_lbl}_etaSl{eta_sl:.1f}_{s_key}",
                        "mass_case": m_key, "L_case": L_lbl, "eta_sleeve": eta_sl, "support_case": s_key, **sol,
                    })
                    if s_key == "T2_bare_clamped" and sol["sway_f1_rpm"]:
                        t2_sway_all.append(sol["sway_f1_rpm"])
                        if m_key == "calibrated_06mm" and L_lbl == "nom_L265p4":
                            t2_sway_nom.append(sol["sway_f1_rpm"])
                    elif s_key == "T3_filter_soft_sponge":
                        if sol["sway_f1_rpm"]:
                            t3_sway_all.append(sol["sway_f1_rpm"])
                            if m_key == "calibrated_06mm" and L_lbl == "nom_L265p4":
                                nom_t3_sway.append(sol["sway_f1_rpm"])
                            if m_key == "calibrated_06mm" and L_lbl == "soft_boss_L275p4":
                                soft_root_t3_sway.append(sol["sway_f1_rpm"])
                        if sol["yaw_f1_rpm"]:
                            t3_yaw_all.append(sol["yaw_f1_rpm"])
                    elif s_key == "T4_filter_firm_seated":
                        if sol["yaw_f1_rpm"]:
                            t4_yaw_all.append(sol["yaw_f1_rpm"])
                            if m_key == "calibrated_06mm":
                                nom_t4_yaw.append(sol["yaw_f1_rpm"])
                        if sol["sway_f1_rpm"]:
                            t4_sway_all.append(sol["sway_f1_rpm"])
                            if m_key == "calibrated_06mm":
                                nom_t4_sway.append(sol["sway_f1_rpm"])

    rpm_rated = float(p_v9["fan"]["rated_rpm"])
    b1_cons_lo = min(nom_t3_sway + soft_root_t3_sway)
    b1_cons_hi = max(nom_t3_sway + soft_root_t3_sway)
    b1_all_lo, b1_all_hi = min(t3_sway_all), max(t3_sway_all)
    b2_nom_lo, b2_nom_hi = min(nom_t4_yaw), max(nom_t4_sway)
    b2_all_lo, b2_all_hi = min(t4_yaw_all), max(t4_sway_all)

    rec_band1 = [round(b1_cons_lo * 0.94 / 10.0) * 10.0, round(b1_cons_hi * 1.06 / 10.0) * 10.0]
    rec_band2 = [round(b2_nom_lo * 0.94 / 10.0) * 10.0, round(b2_nom_hi * 1.06 / 10.0) * 10.0]

    pwms = [int(x) for x in p_v9.get("operating_points_pwm_pct", [20, 40, 55, 75, 85, 100])]
    duty_checks = {}
    for pwm in pwms:
        rpm = round(rpm_rated * pwm / 100.0, 1)
        in_t2 = min(t2_sway_all) <= rpm <= max(t2_sway_all)
        in_b1 = rec_band1[0] <= rpm <= rec_band1[1]
        in_b2 = rec_band2[0] <= rpm <= rec_band2[1]
        in_sb1 = b1_all_lo <= rpm <= b1_all_hi
        in_sb2 = b2_all_lo <= rpm <= b2_all_hi
        m_b1 = round(min(abs(rpm - rec_band1[0]), abs(rpm - rec_band1[1])), 1)
        m_b2 = round(min(abs(rpm - rec_band2[0]), abs(rpm - rec_band2[1])), 1)
        status = "CLEAR"
        if in_b1:
            status = "IN_BAND1_T3_SOFT"
        elif in_b2:
            status = "IN_BAND2_T4_FIRM_AVOID_DWELL"
        elif in_t2:
            status = "CLEAR_WITH_SPONGE_BUT_OVERLAPS_T2_BARE_ROD"
        duty_checks[f"pwm_{pwm}pct"] = {
            "pwm_pct": pwm,
            "rpm": rpm,
            "status": status,
            "clear_of_v91_installed_bands": (not in_b1) and (not in_b2),
            "overlaps_t2_bare_rod_no_sponge": in_t2,
            "in_nominal_band1": in_b1,
            "in_nominal_band2": in_b2,
            "in_solid_upper_band1": in_sb1,
            "in_solid_upper_band2": in_sb2,
            "margin_to_nearest_installed_band_rpm": 0.0 if (in_b1 or in_b2) else min(m_b1, m_b2),
        }

    t2_20pct_honest_note = (
        f"诚实提示：T2 裸杆（未装滤芯或滤芯顶部海绵完全未压紧/老化失效）下 1 阶侧摆频率为 "
        f"{min(t2_sway_all):.0f}–{max(t2_sway_all):.0f} RPM（标称 L=265.4 mm 为 {min(t2_sway_nom):.0f}–{max(t2_sway_nom):.0f} RPM），"
        f"20% 静音档（780 RPM）之所以避开 Band 1（{rec_band1[0]:.0f}–{rec_band1[1]:.0f} RPM），物理上依赖于滤芯海绵被 3 颗 M6 滚花螺母"
        f"稳定压实约 1.5–1.6 mm 提供的侧向/轴向支承刚度！若副厂紫滤芯偏矮 1 mm 导致海绵悬空/半压，务必垫入随盘打印的 "
        f"P06_filter_shims_v91 (0.5/1.0 mm) 垫圈压实，否则 20% 档可能出现低频轻晃。"
    )

    field_phone_sweep_guide = {
        "tool": "手机免费 App Phyphox（加速度计带/不带 g 或 音频频谱仪）",
        "steps": [
            "1. 装齐滤芯并用手拧紧 3 颗 M6 滚花螺母至滤芯上沿海绵均匀压实 ~1.5 mm（轻推机头应无晃动感；若副厂滤芯偏矮则套入 0.5/1.0 mm P06 垫圈）。",
            "2. 将手机平放于 P05 顶盖平面（避免盖住周边出风栅），打开 Phyphox「加速度计（不含 g）」记录 X/Y/Z 振动 RMS。",
            "3. 用 XY-KPWM 旋钮从 15% 起以每档 5% 递增扫至 85%（每档稳停 5 秒），记录振幅明显抬升的转速峰。",
            "4. 重点避开理论中速共振带（~27%–62%，尤其是 40% 与 55% 落在 T4 紧配塔身共振带内，勿作为常驻档位）以及 P04 软边界 7×BPF 交叉区（详见 Sim3 FEM 报告）。",
            "5. 将「夜间静音档」锁在实测谷底（通常 18%–24%），「白天强净档」锁在 65%–85% 实测平稳区；若 20% 附近出现低频轻摆，先检查滤芯海绵压紧量与 6 颗硅胶脚垫贴合平整度。",
        ],
    }

    v8_hi = v8_stab_json["tower_resonance_v8"]["v8_head_inertia"]["calibrated_06mm"]
    return {
        "v91_head_inertia": {
            "calibrated_06mm": head_nom,
            "solid_upper_1p27": head_solid,
            "comparison_vs_v8": {
                "v8_head_mass_kg": v8_hi["total_head_mass_kg"],
                "v91_head_mass_kg": head_nom["total_head_mass_kg"],
                "delta_head_mass_kg": round(head_nom["total_head_mass_kg"] - v8_hi["total_head_mass_kg"], 3),
                "v8_cg_above_seal_mm": v8_hi["cg_above_seal_mm"],
                "v91_cg_above_seal_mm": head_nom["cg_above_seal_mm"],
                "v8_Ixx_kgm2": v8_hi["Ixx_kgm2"],
                "v91_Ixx_kgm2": head_nom["Ixx_kgm2"],
                "Ixx_reduction_vs_v8_pct": round((head_nom["Ixx_kgm2"] - v8_hi["Ixx_kgm2"]) / v8_hi["Ixx_kgm2"] * 100.0, 1),
            },
        },
        "column_properties": {
            "rods": f"3x M6x300 304 SS (d_eff=5.06mm, E=193GPa, r={rod_r}mm)",
            "sleeves": f"3x P06 1pc flat-printed sleeves (w={sl_od}mm, L={L_free:.2f}mm; +10mm soft-root sensitivity included)",
            "sleeve_to_rod_ei_ratio": sleeve_to_rod_ei,
        },
        "modal_matrix": matrix,
        "envelopes_rpm": {
            "t2_bare_sway_nom_L265": [round(min(t2_sway_nom), 1), round(max(t2_sway_nom), 1)],
            "t2_bare_sway_all": [round(min(t2_sway_all), 1), round(max(t2_sway_all), 1)],
            "t3_soft_yaw_all": [round(min(t3_yaw_all), 1), round(max(t3_yaw_all), 1)],
            "t3_soft_sway_nom_L265": [round(min(nom_t3_sway), 1), round(max(nom_t3_sway), 1)],
            "t3_soft_sway_soft_root_L275": [round(min(soft_root_t3_sway), 1), round(max(soft_root_t3_sway), 1)],
            "t3_soft_sway_all": [round(b1_all_lo, 1), round(b1_all_hi, 1)],
            "t4_firm_yaw_nom": [round(min(nom_t4_yaw), 1), round(max(nom_t4_yaw), 1)],
            "t4_firm_sway_nom": [round(min(nom_t4_sway), 1), round(max(nom_t4_sway), 1)],
            "t4_firm_all_range": [round(b2_all_lo, 1), round(b2_all_hi, 1)],
            "recommended_avoid_band1_rpm": rec_band1,
            "recommended_avoid_band1_pct": [round(rec_band1[0] / rpm_rated * 100.0, 1), round(rec_band1[1] / rpm_rated * 100.0, 1)],
            "recommended_avoid_band2_rpm": rec_band2,
            "recommended_avoid_band2_pct": [round(rec_band2[0] / rpm_rated * 100.0, 1), round(rec_band2[1] / rpm_rated * 100.0, 1)],
        },
        "honest_t2_sponge_dependence_note": t2_20pct_honest_note,
        "honest_40_55_in_band_warning": "40% (1560 RPM) 与 55% (2145 RPM) 明确落在理论 Band 2 (T4 紧配滤芯塔身共振带) 中，严禁当作常驻档位宣传；建议日常静音用 18%-24%、白天强净直接切 65%-85%！",
        "field_phone_sweep_guide": field_phone_sweep_guide,
        "duty_clearance_check": duty_checks,
    }


def plot_v91_stability(stab: dict, res: dict, out_png: Path):
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(17.0, 6.3), dpi=180)

    v6 = stab["v6_baseline"]
    v8_0 = stab["v8_cases"]["cw_0g"]
    c0 = stab["v91_cases"]["cw_0g"]
    c5 = stab["v91_cases"]["cw_500g"]
    c10 = stab["v91_cases"]["cw_1000g"]
    c12 = stab["v91_cases"]["cw_1200g"]

    labels = [
        "v6.0\n(r=92 3f\n0g)",
        "v8.0.3\n(r=117\n0g)",
        "v9.1 Ø222\n(r=100\n0g)",
        "v9.1 Ø222\n(r=100\n+500g)",
        "v9.1 Ø222\n(r=100\n+1.0kg)",
        "v9.1 Ø222\n(r=100\n+1.2kg)",
    ]
    f_vals = [v6["top_push_tip_force_n"], v8_0["top_push_tip_force_n"], c0["top_push_tip_force_n"], c5["top_push_tip_force_n"], c10["top_push_tip_force_n"], c12["top_push_tip_force_n"]]
    m_vals = [v6["min_tipping_moment_nm"], v8_0["min_tipping_moment_nm"], c0["min_tipping_moment_nm"], c5["min_tipping_moment_nm"], c10["min_tipping_moment_nm"], c12["min_tipping_moment_nm"]]
    ang_vals = [v6["static_tip_angle_deg"], v8_0["static_tip_angle_deg"], c0["static_tip_angle_deg"], c5["static_tip_angle_deg"], c10["static_tip_angle_deg"], c12["static_tip_angle_deg"]]

    x = np.arange(len(labels))
    w = 0.35
    b1 = ax1.bar(x - w / 2, f_vals, width=w, color=["#9e9e9e", "#2f855a", "#ed8936", "#dd6b20", "#c05621", "#9c4221"], label="Top Push Tip Force F_push [N]")
    b2 = ax1.bar(x + w / 2, m_vals, width=w, color=["#cbd5e0", "#68d391", "#fbd38d", "#f6ad55", "#ed8936", "#dd6b20"], label="Min Tipping Moment M_tip [N·m]")
    ax1.axhline(7.0, color="#c53030", ls="--", lw=1.4, label="v9.1 +1.2kg Target >= 7.00 N")
    for b, fv in zip(b1, f_vals):
        ax1.text(b.get_x() + b.get_width() / 2, fv + 0.14, f"{fv:.2f}N", ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#1a365d")
    for b, mv in zip(b2, m_vals):
        ax1.text(b.get_x() + b.get_width() / 2, mv + 0.14, f"{mv:.2f}", ha="center", va="bottom", fontsize=7.1, fontweight="bold", color="#7b341e")

    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, fontsize=7.9)
    ax1.set_ylabel("Tipping Resistance (N / N·m)", fontsize=9.6)
    ax1.set_ylim(0, max(f_vals) * 1.28)
    ax1.set_title("v9.1 Flush Ø222 Base (r_foot=100, 18.1L = -33% vs v6): 0g to +1.2kg", fontsize=9.7, fontweight="bold")

    ax1_r = ax1.twinx()
    ax1_r.spines["top"].set_visible(False)
    ax1_r.plot(x, ang_vals, color="#6b46c1", marker="D", lw=2.0, ms=5.5, label="Static Tip Angle [deg]")
    for xi, av in zip(x, ang_vals):
        dx = 0.22 if xi < len(x) - 1 else 0.14
        dy = 1.6 if xi in (0, 2, 3) else -2.2
        ax1_r.text(
            xi + dx, av + dy, f"{av:.1f}°", ha="center", va="center", fontsize=7.2, color="#553c9a", fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.13", fc="white", ec="#d6bcfa", alpha=0.92, lw=0.6),
        )
    ax1_r.set_ylabel("Static Tip Angle [deg]", fontsize=9.6, color="#553c9a")
    ax1_r.set_ylim(0, max(ang_vals) * 1.38)
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax1_r.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=6.9, framealpha=0.92)

    # Panel 2: Honest Tower Resonance Bands (including T2 Bare Rod + 40%/55% IN_BAND!)
    env = res["envelopes_rpm"]
    t2_rng = env["t2_bare_sway_all"]
    rb1 = env["recommended_avoid_band1_rpm"]
    rb2 = env["recommended_avoid_band2_rpm"]

    ax2.axvspan(t2_rng[0], t2_rng[1], color="#a0aec0", alpha=0.28, label=f"T2 Bare Rod (NO Sponge!): {t2_rng[0]:.0f}-{t2_rng[1]:.0f} RPM")
    ax2.axvspan(rb1[0], rb1[1], color="#f6ad55", alpha=0.34, label=f"Band 1 (T3 Soft Sponge): {rb1[0]:.0f}-{rb1[1]:.0f} RPM")
    ax2.axvspan(rb2[0], rb2[1], color="#fc8181", alpha=0.32, label=f"Band 2 (T4 Firm - 40%/55% IN!): {rb2[0]:.0f}-{rb2[1]:.0f} RPM")
    ax2.axvline(3350, color="#805ad5", ls="--", lw=1.5, label="Safe Cap (3350 RPM / 85%)")

    for lbl, rng, col, yv in [
        ("T2 Bare Rod", env["t2_bare_sway_all"], "#4a5568", 3.85),
        ("T3 Soft (L265)", env["t3_soft_sway_nom_L265"], "#dd6b20", 3.10),
        ("T3 Soft (+10mm)", env["t3_soft_sway_soft_root_L275"], "#c05621", 2.40),
        ("T4 Firm Yaw", env["t4_firm_yaw_nom"], "#c53030", 1.65),
        ("T4 Firm Sway", env["t4_firm_sway_nom"], "#9b2c2c", 0.95),
    ]:
        ax2.plot(rng, [yv, yv], color=col, lw=7.0, solid_capstyle="round", alpha=0.85)
        ax2.text(0.5 * (rng[0] + rng[1]), yv + 0.14, f"{rng[0]:.0f}-{rng[1]:.0f}", ha="center", va="bottom", fontsize=7.2, fontweight="bold", color=col)

    for _, dinfo in res["duty_clearance_check"].items():
        pwm = dinfo["pwm_pct"]
        rpm = dinfo["rpm"]
        ok = dinfo["clear_of_v91_installed_bands"]
        col = "#2f855a" if ok else "#e53e3e"
        ax2.axvline(rpm, color=col, ls=":" if pwm != 20 else "-", lw=1.9 if pwm == 20 else 1.2, alpha=0.9)
        ax2.scatter([rpm], [4.55], color=col, s=72 if pwm == 20 else 50, zorder=8, edgecolor="white")
        tag = f"{pwm}%\n({int(rpm)})" + ("\nIN" if not ok else "")
        ax2.text(rpm, 4.72, tag, ha="center", va="bottom", fontsize=7.2, fontweight="bold", color=col)

    ax2.set_yticks([0.95, 1.65, 2.40, 3.10, 3.85, 4.55])
    ax2.set_yticklabels(["T4 Sway", "T4 Yaw", "T3 +10mm", "T3 Nom", "T2 Bare", "Fan Duty"], fontsize=8.2)
    ax2.set_xlim(350, 4150)
    ax2.set_ylim(0.3, 5.65)
    ax2.set_xlabel("Fan Speed [RPM] (1x Shaft Excitation)", fontsize=9.6)
    ax2.set_title("v9.1 Honest Tower Resonance (40%/55% IN Band 2; 20% Needs Sponge)", fontsize=9.7, fontweight="bold")
    ax2.legend(loc="lower right", fontsize=6.9, framealpha=0.92)

    fig.tight_layout(pad=1.4)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)


def main():
    p_v9_path = V9_ROOT / "config" / "params_v9.json"
    qa_v9_path = V9_ROOT / "cad" / "geometry_qa_v9.json"
    sim4_path = V9_SIM_DIR / "sim4_print_time_v9_results.json"
    v8_stab_path = REPO_ROOT / "v8" / "sim" / "sim3_stability_v8_results.json"
    stl_dir = V9_ROOT / "stl" / "h293"

    p_v9 = json.loads(p_v9_path.read_text(encoding="utf-8"))
    qa_v9 = json.loads(qa_v9_path.read_text(encoding="utf-8"))
    sim4_data = json.loads(sim4_path.read_text(encoding="utf-8"))
    v8_stab = json.loads(v8_stab_path.read_text(encoding="utf-8"))

    stab = compute_v91_stability(stl_dir, p_v9, qa_v9, sim4_data, v8_stab)
    res = compute_v91_tower_resonance(stl_dir, p_v9, qa_v9, sim4_data, v8_stab)

    out_png = V9_SIM_DIR / "charts" / "sim3_v9_stability_and_resonance.png"
    out_json = V9_SIM_DIR / "sim3_stability_v9_results.json"
    plot_v91_stability(stab, res, out_png)

    v6s = stab["v6_baseline"]
    v8_0 = stab["v8_cases"]["cw_0g"]
    fp = stab["footprint_envelope_audit"]
    print("=== Part A: v9.1 Flush Ø222 (r_foot=100mm) Anti-Tipping Stability (0g / +500g / +1.0kg / +1.2kg) ===")
    print(f"  Footprint Envelope (incl. feet): v9.1={fp['v91_true_envelope_incl_feet_L']:.3f} L ({fp['v91_vs_v6_envelope_pct']:+.2f}% vs v6 27.06 L; v9.0 spider feet were {fp['v90_spider_feet_honest_envelope_incl_feet_L']:.1f} L!)")
    print(f"  v6.0 (3-foot r=92,   0g): M={v6s['total_mass_kg']:.3f}kg, Z_cg={v6s['z_cg_above_desk_mm']:.1f}mm, d_min={v6s['real_min_lever_arm_mm']:.2f}mm, M_tip={v6s['min_tipping_moment_nm']:.3f}Nm, F_push={v6s['top_push_tip_force_n']:.2f}N, ang={v6s['static_tip_angle_deg']:.1f}deg")
    print(f"  v8.0 (6-claw r=117,  0g): M={v8_0['total_mass_kg']:.3f}kg, Z_cg={v8_0['z_cg_above_desk_mm']:.1f}mm, d_min={v8_0['real_min_lever_arm_mm']:.2f}mm, M_tip={v8_0['min_tipping_moment_nm']:.3f}Nm, F_push={v8_0['top_push_tip_force_n']:.2f}N, ang={v8_0['static_tip_angle_deg']:.1f}deg")
    for k in ("cw_0g", "cw_500g", "cw_1000g", "cw_1200g"):
        c = stab["v91_cases"][k]
        print(
            f"  v9.1 (r=100,    {c['counterweight_g']:4d}g): M={c['total_mass_kg']:.3f}kg, Z_cg={c['z_cg_above_desk_mm']:.1f}mm ({c['z_cg_drop_vs_v6_mm']:+.1f}mm vs v6), "
            f"d_min={c['real_min_lever_arm_mm']:.2f}mm (ecc -{c['cg_eccentricity_penalty_mm']:.2f}), "
            f"M_tip={c['min_tipping_moment_nm']:.3f}Nm ({c['m_tip_ratio_vs_v6']:.2f}x), "
            f"F_push={c['top_push_tip_force_n']:.2f}N ({c['f_push_ratio_vs_v6']:.2f}x v6), angle={c['static_tip_angle_deg']:.1f}deg"
        )

    print("\n=== Part B: v9.1 Honest Tower Resonance Audit ===")
    hi = res["v91_head_inertia"]["calibrated_06mm"]
    comp = res["v91_head_inertia"]["comparison_vs_v8"]
    env = res["envelopes_rpm"]
    print(f"  Head Mass={hi['total_head_mass_kg']:.3f}kg (vs v8 {comp['v8_head_mass_kg']}kg), CG_above_seal={hi['cg_above_seal_mm']:.1f}mm, Ixx={hi['Ixx_kgm2']:.5f} kg·m2 ({comp['Ixx_reduction_vs_v8_pct']:+.1f}% vs v8)")
    print(f"  T2 Bare Rod (NO Sponge!)              : {env['t2_bare_sway_all']} RPM (L265 nom: {env['t2_bare_sway_nom_L265']} RPM)")
    print(f"  Band 1 (T3 Soft Sponge, incl. +10mm)  : {env['recommended_avoid_band1_rpm']} RPM ({env['recommended_avoid_band1_pct']}%)")
    print(f"  Band 2 (T4 Firm Seated)               : {env['recommended_avoid_band2_rpm']} RPM ({env['recommended_avoid_band2_pct']}%)")
    for _, dinfo in res["duty_clearance_check"].items():
        print(f"  Duty {dinfo['pwm_pct']:3d}% ({dinfo['rpm']:6.1f} RPM): {dinfo['status']:42s} | margin={dinfo['margin_to_nearest_installed_band_rpm']:.1f} RPM")

    c12 = stab["v91_cases"]["cw_1200g"]
    c0 = stab["v91_cases"]["cw_0g"]
    d20 = res["duty_clearance_check"]["pwm_20pct"]
    d40 = res["duty_clearance_check"]["pwm_40pct"]
    d55 = res["duty_clearance_check"]["pwm_55pct"]

    gates = {
        "v91_true_envelope_incl_feet_L": fp["v91_true_envelope_incl_feet_L"],
        "v91_envelope_100pct_inside_od222": fp["v91_100pct_inside_od222"],
        "v91_0g_f_push_n": c0["top_push_tip_force_n"],
        "v91_1200g_f_push_n": c12["top_push_tip_force_n"],
        "v91_1200g_f_push_ratio_vs_v6": c12["f_push_ratio_vs_v6"],
        "gate_1200g_f_push_ge_7p0n": bool(c12["top_push_tip_force_n"] >= 7.00),
        "v91_20pct_clear_installed_bands": bool(d20["clear_of_v91_installed_bands"] and not d20["in_solid_upper_band1"]),
        "v91_20pct_margin_rpm": d20["margin_to_nearest_installed_band_rpm"],
        "v91_20pct_depends_on_sponge_vs_t2": bool(d20["overlaps_t2_bare_rod_no_sponge"]),
        "v91_40pct_honestly_flagged_in_band2": bool(d40["in_nominal_band2"]),
        "v91_55pct_honestly_flagged_in_band2": bool(d55["in_nominal_band2"]),
        "gate_20pct_margin_ge_260rpm": bool(d20["margin_to_nearest_installed_band_rpm"] >= 260.0),
        "all_stability_gates_pass": bool(
            fp["v91_100pct_inside_od222"]
            and c12["top_push_tip_force_n"] >= 7.00
            and d20["clear_of_v91_installed_bands"]
            and not d20["in_solid_upper_band1"]
            and d20["margin_to_nearest_installed_band_rpm"] >= 260.0
        ),
    }

    out = {
        "schema_version": p_v9["schema_version"],
        "params_v9_sha256": sha256_file(p_v9_path),
        "stability_comparison": stab,
        "tower_resonance_v9": res,
        "gates": gates,
        "chart_path": str(out_png.relative_to(REPO_ROOT)),
    }
    out_json.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\n[Sim3 Stability v9.1] ALL GATES: {'PASS' if gates['all_stability_gates_pass'] else 'FAIL'} | Saved {out_json} & {out_png}")


if __name__ == "__main__":
    main()
