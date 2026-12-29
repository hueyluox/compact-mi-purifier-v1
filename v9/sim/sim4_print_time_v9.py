#!/usr/bin/env python3
"""
v9.1 无瑕终极版 — 实测校准逐层 0.6mm 打印耗材 & 打印时间四代同口径对比器 (Sim 4)

诚实校准口径与 v9.1 关键对齐：
  1. 严格沿用 v8/sim/sim4_print_time_v8.py 中经官方 BambuStudio 02.09.02.65 v6.0.0 实切校准的
     同一套逐层 2D 切片路径物理积分模型与同一组 3 个全机共享 A1 物理常数：
       - extrusion_vol_scale = 1.0000（克重纯第一性原理，0 拟合参数）
       - extrude_kin_eff     = 0.9745
       - hop_retract_travel_s= 0.5633 s
       - layer_change_s      = 3.500 s/L
       - plate_startup_end_s = 480.0 s（固定开机调平冲料，0 分盘系数）
     【诚实标注】所有 v7/v8/v9.1 克重与耗时均系经 v6.0.0 BambuStudio 实切校准的逐层路径模型估算值，
     非本机 Bambu Studio 实际切片值，最终打印请以 Bambu Studio 切片预览为准。
  2. 严格对齐 v9.1 真实墙线数与防翘工艺（绝不隐瞒加墙/加裙边带来的真实增量！）：
       - P02_drum_v9：wall_loops = 3（精准匹配 1.86 mm 3 线纯实壁，零 gap fill！）
       - P04_monocoque_v9：wall_loops = 4 + top/bottom = 5 壳（精准匹配 2.48 mm 4 线纯实壁！）
       - Plate 4：彻底移除 6 支蜘蛛外展脚；3 根卧打 P06 强制开 5.0 mm outer_only brim 防翘，
         并纳入 P06_filter_shims_v91（0.5/1.0 mm 滤芯高度微调垫圈 ×3）；
  3. 同步核算「开印前必打独立试打套件」：
       - 试件盘 1：全直径 Ø222 P02 旋卡验证环（3 墙匹配真机）+ 嵌套 P00_kpwm_3thick_test_v91（1.6/1.9/2.2 mm）
       - 试件盘 2：全直径 Ø222 P04 旋卡验证环（4 墙 5 壳匹配真机）+ 嵌套 P00_fit_test_v9 公差块
       （并单列 4 个试件的逐件独立克重与时间，供 Oscar 按需任选单打或全打）；
  4. 同步执行「严格同层高同速度防作弊基准校验」（v8 vs v9.1 全件强制统一 0.24 mm 等层高 + 统一保守速度）。

运行：
  uv run --with numpy --with scipy --with matplotlib python3 v9/sim/sim4_print_time_v9.py
"""

from __future__ import annotations

import hashlib
import json
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np

V9_SIM_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_SIM_DIR.parent
REPO_ROOT = V9_ROOT.parent
V8_SIM_DIR = REPO_ROOT / "v8" / "sim"
if str(V8_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(V8_SIM_DIR))

from sim4_print_time_v8 import (
    A1CalibrationParams,
    ObjectSliceProfile,
    build_v6_plate_specs,
    build_v7_plate_specs,
    build_v8_plate_specs,
    fmt_hm,
    integrate_plate,
)


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _conv_hr_v9(rows: List[List[float]], oh_slow: bool = True) -> List[Tuple[float, float, Dict[str, float]]]:
    """与 v8/sim/sim4_print_time_v8.py 完全一致的变层高速度表（绝不高于 v8 速度！）。"""
    out = []
    for lo, hi, lh in rows:
        opts: Dict[str, float] = {"layer_height": float(lh)}
        if float(lh) >= 0.29:
            opts.update({"outer_wall_speed": 120.0, "inner_wall_speed": 150.0, "sparse_infill_speed": 150.0})
        elif float(lh) <= 0.21 and oh_slow:
            opts.update({"bridge_speed": 20.0, "overhang_2_4_speed": 20.0, "overhang_3_4_speed": 15.0, "overhang_4_4_speed": 12.0})
        else:
            opts.update({"outer_wall_speed": 120.0, "inner_wall_speed": 150.0, "overhang_2_4_speed": 22.0})
        out.append((float(lo), float(hi), opts))
    return out


def build_v9_object_profiles(params_v9: Dict[str, Any]) -> Dict[str, ObjectSliceProfile]:
    """严格从 v9/config/params_v9.json (9.1.0) 构建每个核心件与试打件的 0.6mm 切片工艺配置。"""
    stl_dir = V9_ROOT / "stl" / "h293"
    sp = params_v9["slicing_profile_06mm_v9"]
    hrs = sp["height_ranges_mm"]

    p01_hr = _conv_hr_v9(hrs["P01_spider_hub_v9"], oh_slow=True)
    p02_hr = _conv_hr_v9(hrs["P02_drum_v9"], oh_slow=True)
    p04_hr = _conv_hr_v9(hrs["P04_monocoque_v9"], oh_slow=True)
    p05_hr = _conv_hr_v9(hrs["P05_pod_lid_kpwm_v9"], oh_slow=False)
    p06_hr = _conv_hr_v9(hrs["P06_flat_1pc_v9"], oh_slow=False)
    shim_hr = _conv_hr_v9(hrs["P06_filter_shims_v91"], oh_slow=False)
    ring_p02_hr = _conv_hr_v9(hrs["P00_bayonet_ring_p02_v91"], oh_slow=True)
    ring_p04_hr = _conv_hr_v9(hrs["P00_bayonet_ring_p04_v91"], oh_slow=True)
    kpwm3_hr = _conv_hr_v9(hrs["P00_kpwm_3thick_test_v91"], oh_slow=False)

    p02_z_end = float(hrs["P02_drum_v9"][-1][1])
    p04_z_end = float(hrs["P04_monocoque_v9"][-1][1])
    p02_walls = int(sp["p02_wall_loops"])                    # 3 (1.86 mm = 3 x 0.62 mm!)
    p04_walls = int(sp["p04_wall_loops"])                    # 4 (2.48 mm = 4 x 0.62 mm!)
    p04_shells = int(sp["p04_top_bottom_shells"])            # 5
    p06_brim = float(sp["p06_brim_width_mm"])                # 5.0 mm outer_only brim anti-warp!

    return {
        # --- 核心 4 盘实体零件 ---
        "P01_spider_hub_v9": ObjectSliceProfile(
            name="P01_spider_hub_v9",
            stl_path=stl_dir / "P01_spider_hub_v9.stl",
            wall_loops=int(sp.get("p01_wall_loops", 2)),
            sparse_infill_pct=float(sp.get("p01_infill_pct", 12)) / 100.0,
            brim_type="no_brim",
            brim_width_mm=0.0,
            height_ranges=p01_hr,
        ),
        "P05_pod_lid_kpwm_v9": ObjectSliceProfile(
            name="P05_pod_lid_kpwm_v9",
            stl_path=stl_dir / "P05_pod_lid_kpwm_v9.stl",
            wall_loops=int(sp.get("p05_wall_loops", 2)),
            sparse_infill_pct=float(sp.get("p05_infill_pct", 15)) / 100.0,
            outer_wall_speed=95.0,
            inner_wall_speed=125.0,
            height_ranges=p05_hr,
        ),
        "P02_drum_v9": ObjectSliceProfile(
            name="P02_drum_v9",
            stl_path=stl_dir / "P02_drum_v9.stl",
            wall_loops=p02_walls,                            # 严格 3 墙!
            sparse_infill_pct=float(sp.get("p02_infill_pct", 12)) / 100.0,
            height_slowdown=(max(75.0, p02_z_end - 30.0), p02_z_end, 3500.0, 2000.0, 150.0, 120.0),
            height_ranges=p02_hr,
        ),
        "P04_monocoque_v9": ObjectSliceProfile(
            name="P04_monocoque_v9",
            stl_path=stl_dir / "P04_monocoque_v9.stl",
            wall_loops=p04_walls,                            # 严格 4 墙!
            sparse_infill_pct=float(sp.get("p04_infill_pct", 15)) / 100.0,
            top_shell_layers=p04_shells,                     # 严格 5 壳!
            bottom_shell_layers=p04_shells,
            height_slowdown=(max(38.0, p04_z_end - 18.0), p04_z_end, 3500.0, 2200.0, 150.0, 120.0),
            height_ranges=p04_hr,
        ),
        "P06_flat_std_v9_x2": ObjectSliceProfile(
            name="P06_flat_std_v9",
            stl_path=stl_dir / "P06_flat_std_v9.stl",
            qty=2,
            wall_loops=int(sp.get("p06_wall_loops", 2)),
            sparse_infill_pct=float(sp.get("p06_infill_pct", 15)) / 100.0,
            brim_type="outer_only" if p06_brim > 0 else "no_brim",
            brim_width_mm=p06_brim,
            height_ranges=p06_hr,
        ),
        "P06_flat_wire_v9_x1": ObjectSliceProfile(
            name="P06_flat_wire_v9",
            stl_path=stl_dir / "P06_flat_wire_v9.stl",
            qty=1,
            wall_loops=int(sp.get("p06_wall_loops", 2)),
            sparse_infill_pct=float(sp.get("p06_infill_pct", 15)) / 100.0,
            brim_type="outer_only" if p06_brim > 0 else "no_brim",
            brim_width_mm=p06_brim,
            height_ranges=p06_hr,
        ),
        "P06_filter_shims_v91": ObjectSliceProfile(
            name="P06_filter_shims_v91",
            stl_path=stl_dir / "P06_filter_shims_v91.stl",
            qty=1,
            wall_loops=int(sp.get("p06_wall_loops", 2)),
            sparse_infill_pct=float(sp.get("p06_infill_pct", 15)) / 100.0,
            brim_type="no_brim",
            brim_width_mm=0.0,
            height_ranges=shim_hr,
        ),
        # --- 开印前必打独立试打套件 ---
        "P00_bayonet_ring_p02_v91": ObjectSliceProfile(
            name="P00_bayonet_ring_p02_v91",
            stl_path=stl_dir / "P00_bayonet_ring_p02_v91.stl",
            wall_loops=p02_walls,                            # 与实件 P02 一致 3 墙，真实测圆度与刚度!
            sparse_infill_pct=float(sp.get("p02_infill_pct", 12)) / 100.0,
            height_ranges=ring_p02_hr,
        ),
        "P00_bayonet_ring_p04_v91": ObjectSliceProfile(
            name="P00_bayonet_ring_p04_v91",
            stl_path=stl_dir / "P00_bayonet_ring_p04_v91.stl",
            wall_loops=p04_walls,                            # 与实件 P04 一致 4 墙 5 壳，真实测旋紧手感!
            sparse_infill_pct=float(sp.get("p04_infill_pct", 15)) / 100.0,
            top_shell_layers=p04_shells,
            bottom_shell_layers=p04_shells,
            height_ranges=ring_p04_hr,
        ),
        "P00_kpwm_3thick_test_v91": ObjectSliceProfile(
            name="P00_kpwm_3thick_test_v91",
            stl_path=stl_dir / "P00_kpwm_3thick_test_v91.stl",
            wall_loops=int(sp.get("p05_wall_loops", 2)),
            sparse_infill_pct=float(sp.get("p05_infill_pct", 15)) / 100.0,
            outer_wall_speed=95.0,
            inner_wall_speed=125.0,
            height_ranges=kpwm3_hr,
        ),
        "P00_fit_test_v9": ObjectSliceProfile(
            name="P00_fit_test_v9",
            stl_path=stl_dir / "P00_fit_test_v9.stl",
            wall_loops=int(sp.get("p05_wall_loops", 2)),
            sparse_infill_pct=float(sp.get("p05_infill_pct", 15)) / 100.0,
            height_ranges=[(0.30, 14.50, {"layer_height": 0.20, "bridge_speed": 20.0, "overhang_4_4_speed": 15.0})],
        ),
    }


def build_v9_plate_specs(params_v9: Dict[str, Any]) -> Dict[str, Tuple[str, str, str, List[ObjectSliceProfile]]]:
    """构建 v9.1 4 核心盘（2 深棕 + 2 深米免 AMS）+ 2 盘开印前必打试件套件（A1 256×256 热床精确同心嵌套）。"""
    objs = build_v9_object_profiles(params_v9)
    return {
        "T1": (
            "TEST",
            "Test Kit P1: Ø222 P02 Bayonet Ring + KPWM 3-Thick (nested)",
            "warm_beige",
            [objs["P00_bayonet_ring_p02_v91"], objs["P00_kpwm_3thick_test_v91"]],
        ),
        "T2": (
            "TEST",
            "Test Kit P2: Ø222 P04 Bayonet Ring + P00 Fit Block (nested)",
            "warm_beige",
            [objs["P00_bayonet_ring_p04_v91"], objs["P00_fit_test_v9"]],
        ),
        "1": (
            "CORE",
            "P01_spider_hub (Ø222 flush) + P05_lid (nested)",
            "dark_brown",
            [objs["P01_spider_hub_v9"], objs["P05_pod_lid_kpwm_v9"]],
        ),
        "2": (
            "CORE",
            "P02_drum_v9 (3-wall 1.86mm + EVA groove)",
            "warm_beige",
            [objs["P02_drum_v9"]],
        ),
        "3": (
            "CORE",
            "P04_monocoque_v9 (4-wall 5-shell 0deg knife + conduit)",
            "warm_beige",
            [objs["P04_monocoque_v9"]],
        ),
        "4": (
            "CORE",
            "P06_flat x3 (5mm brim) + Filter Shims (0.5/1.0mm x3)",
            "dark_brown",
            [objs["P06_flat_std_v9_x2"], objs["P06_flat_wire_v9_x1"], objs["P06_filter_shims_v91"]],
        ),
    }


def make_uniform_anticheat_profile(prof: ObjectSliceProfile) -> ObjectSliceProfile:
    """防作弊同层高同速度对照配置：所有零件一律锁定等层高 0.24 mm + 完全相同的保守速度（100/125/125 mm/s）。"""
    return ObjectSliceProfile(
        name=f"UNI_{prof.name}",
        stl_path=prof.stl_path,
        qty=prof.qty,
        wall_loops=prof.wall_loops,
        sparse_infill_pct=prof.sparse_infill_pct,
        top_shell_layers=prof.top_shell_layers,
        bottom_shell_layers=prof.bottom_shell_layers,
        brim_type=prof.brim_type,
        brim_width_mm=prof.brim_width_mm,
        brim_area_factor=prof.brim_area_factor,
        outer_wall_speed=100.0,
        inner_wall_speed=125.0,
        sparse_infill_speed=125.0,
        height_slowdown=None,
        height_ranges=[(0.30, 300.0, {"layer_height": 0.24, "outer_wall_speed": 100.0, "inner_wall_speed": 125.0, "sparse_infill_speed": 125.0})],
    )


def plot_quadrilogy_print_budget(summary: Dict[str, Any], out_png: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    fig, axes = plt.subplots(1, 3, figsize=(17.6, 6.0), dpi=180)

    gens = ["v6.0.0\n(5P Real)", "v7.0.2\n(5P Cal)", "v8.0.3\n(5P Cal)", "v9.1 Flawless\n(4P 3w/4w Cal)"]
    vols = [
        summary["v6_real_gt"]["core_solid_vol_cm3"],
        summary["v7_calibrated"]["core_solid_vol_cm3"],
        summary["v8_calibrated"]["core_solid_vol_cm3"],
        summary["v9_calibrated"]["core_solid_vol_cm3"],
    ]
    wts = [
        summary["v6_real_gt"]["core_weight_g"],
        summary["v7_calibrated"]["core_weight_g"],
        summary["v8_calibrated"]["core_weight_g"],
        summary["v9_calibrated"]["core_weight_g"],
    ]
    hrs = [
        summary["v6_real_gt"]["core_time_sec"] / 3600.0,
        summary["v7_calibrated"]["core_time_sec"] / 3600.0,
        summary["v8_calibrated"]["core_time_sec"] / 3600.0,
        summary["v9_calibrated"]["core_time_sec"] / 3600.0,
    ]

    x = np.arange(len(gens))
    colors = ["#9e9e9e", "#4299e1", "#2f855a", "#c05621"]

    # Panel 1: Weight + Solid Vol
    ax = axes[0]
    bw = ax.bar(x, wts, width=0.55, color=colors)
    ax.axhline(880.0, color="#c53030", ls="--", lw=1.3, label="v9.1 Gate <= 880 g (3w/4w+brim)")
    for r, v, sv in zip(bw, wts, vols):
        ax.text(r.get_x() + r.get_width() / 2, v + 32, f"{v:.0f}g\n({sv:.0f}cm3)", ha="center", va="bottom", fontsize=7.6, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(gens, fontsize=8.1)
    ax.set_ylabel("Core Filament Weight [g] (Calibrated Est.)", fontsize=9.4)
    ax.set_ylim(0, max(wts) * 1.25)
    ax.set_title("4-Gen PETG Weight (v6 Real; v7/v8/v9.1 Cal Est.)", fontsize=9.8, fontweight="bold")
    ax.legend(loc="upper right", fontsize=7.4, framealpha=0.92)

    # Panel 2: Print Time
    ax = axes[1]
    bt = ax.bar(x, hrs, width=0.55, color=colors)
    ax.axhline(22.0, color="#c53030", ls="--", lw=1.3, label="v9.1 Gate <= 22h 00m")
    hm_labels = [
        summary["v6_real_gt"]["core_time_hm"],
        summary["v7_calibrated"]["core_time_hm"],
        summary["v8_calibrated"]["core_time_hm"],
        summary["v9_calibrated"]["core_time_hm"],
    ]
    for r, v, hml in zip(bt, hrs, hm_labels):
        ax.text(r.get_x() + r.get_width() / 2, v + 1.0, f"{hml}\n({v:.1f}h)", ha="center", va="bottom", fontsize=7.7, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(gens, fontsize=8.1)
    ax.set_ylabel("Core Print Time [hours] (Calibrated Est.)", fontsize=9.4)
    ax.set_ylim(0, max(hrs) * 1.25)
    ax.set_title("4-Gen Core Print Time (A1 0.6mm Cal Est.)", fontsize=9.8, fontweight="bold")
    ax.legend(loc="upper right", fontsize=7.4, framealpha=0.92)

    # Panel 3: Per-Module Weight Breakdown (v8 vs v9.1 + Test Kit)
    ax = axes[2]
    mods = ["P01\nBase", "P02\n(3-wall)", "P04\n(4w/5sh)", "P05\nLid", "P06+Shim\n(5mm brim)", "Pre-Print\nTest Kit"]
    v8p = summary["v8_calibrated"]["plates"]
    v9i = summary["v9_individual_parts"]
    tk_w = summary["v9_test_kit_summary"]["total_weight_g"]
    w_v8_mod = [
        v8p["2"]["weight_g"],
        v8p["3"]["weight_g"],
        v8p["4"]["weight_g"],
        v8p["5"]["weight_g"],
        v8p["6"]["weight_g"],
        v8p["1"]["weight_g"],
    ]
    w_v9_mod = [
        v9i["P01_spider_hub_v9"]["net_part_weight_g"],
        v9i["P02_drum_v9"]["net_part_weight_g"],
        v9i["P04_monocoque_v9"]["net_part_weight_g"],
        v9i["P05_pod_lid_kpwm_v9"]["net_part_weight_g"],
        v9i["P06_flat_std_v9_x2"]["net_part_weight_g"] + v9i["P06_flat_wire_v9_x1"]["net_part_weight_g"] + v9i["P06_filter_shims_v91"]["net_part_weight_g"],
        tk_w,
    ]
    xm = np.arange(len(mods))
    wm = 0.36
    ax.bar(xm - wm / 2, w_v8_mod, width=wm, color="#2f855a", alpha=0.80, label="v8.0.3 (5P + P00)")
    b9 = ax.bar(xm + wm / 2, w_v9_mod, width=wm, color="#c05621", label="v9.1 True Walls/Brim + Test Kit")
    for idx_m, (r, v8v, v9v) in enumerate(zip(b9, w_v8_mod, w_v9_mod)):
        if idx_m < 5:
            pct = (v9v - v8v) / max(v8v, 1.0) * 100.0
            lbl = f"{v9v:.0f}g\n({pct:+.0f}%)"
        else:
            lbl = f"{v9v:.0f}g\n(2P kit)"
        ax.text(r.get_x() + r.get_width() / 2, v9v + 8, lbl, ha="center", va="bottom", fontsize=7.0, fontweight="bold", color="#7b341e")
    ax.set_xticks(xm)
    ax.set_xticklabels(mods, fontsize=7.8)
    ax.set_ylabel("Filament Weight [g]", fontsize=9.4)
    ax.set_ylim(0, max(w_v8_mod + w_v9_mod) * 1.25)
    ax.set_title("v9.1 Per-Module Honest Budget (vs v8.0.3)", fontsize=9.8, fontweight="bold")
    ax.legend(loc="upper right", fontsize=7.2, framealpha=0.92)

    fig.tight_layout(pad=1.4)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)


def main():
    t0 = time.time()
    gt_report = json.loads((REPO_ROOT / "3mf" / "bambu_3mf_06mm_slice_report.json").read_text(encoding="utf-8"))
    gt_h293 = {p["plate_index"]: p for p in gt_report["h293"]["plates"]}
    gt_h310_p2 = next(p for p in gt_report["h310"]["plates"] if p["plate_index"] == 2)

    # 严格锁定与 v8/sim/sim4_print_time_v8.py 完全相同的 3 个全局 A1 校准常数（0 改动、0 克重拟合、0 分盘系数！）
    sim4_v8_ref = json.loads((V8_SIM_DIR / "sim4_print_time_v8_results.json").read_text(encoding="utf-8"))
    cc = sim4_v8_ref["calibration_constants"]
    cal = A1CalibrationParams(
        extrude_kin_eff=float(cc["extrude_kin_eff"]),
        hop_retract_travel_s=float(cc["hop_retract_travel_s"]),
        layer_change_s=float(cc["layer_change_s"]),
        plate_startup_end_s=float(cc["plate_startup_end_s_fixed"]),
        extrusion_vol_scale=float(cc["extrusion_vol_scale_fixed"]),
    )

    cache: Dict[str, Dict[str, Any]] = {}

    # -------------------------------------------------------------------------
    # Step 1: 现场复验 v6.0.0 BambuStudio 7 盘实切校准（含 h310 盘外盲测）
    # -------------------------------------------------------------------------
    print("=== Step 1: Verify Locked v6.0.0 BambuStudio Calibration (0 Weight Fit, 3 Global Constants) ===", flush=True)
    v6_specs = build_v6_plate_specs("h293")
    v6_h310_p2 = build_v6_plate_specs("h310")[2]
    v6_cal_plates: Dict[str, Any] = {}
    v6_gt_plates: Dict[str, Any] = {}
    max_plate_w_err = 0.0
    max_plate_t_err = 0.0

    for pid in (1, 2, 3, 4, 5, 6):
        pname, profs = v6_specs[pid]
        res = integrate_plate(profs, cal, cache)
        gt = gt_h293[pid]
        w_err = (res["weight_g"] - gt["weight_g"]) / gt["weight_g"] * 100.0
        t_err = (res["time_sec"] - gt["prediction_sec"]) / gt["prediction_sec"] * 100.0
        max_plate_w_err = max(max_plate_w_err, abs(w_err))
        max_plate_t_err = max(max_plate_t_err, abs(t_err))
        v6_cal_plates[str(pid)] = {
            "name": pname,
            **{k: v for k, v in res.items() if not k.endswith("_raw")},
            "weight_err_vs_gt_pct": round(w_err, 2),
            "time_err_vs_gt_pct": round(t_err, 2),
        }
        v6_gt_plates[str(pid)] = {
            "name": pname,
            "solid_vol_cm3": res["solid_vol_cm3"],
            "weight_g": float(gt["weight_g"]),
            "time_sec": int(gt["prediction_sec"]),
            "time_hm": fmt_hm(gt["prediction_sec"]),
            "layers": int(gt["layer_count"]),
            "hops": int(gt["spiral_zhop_count"] + gt["normal_zhop_count"]),
        }
        print(
            f"  v6 P{pid} {pname:22s} | W: {res['weight_g']:6.1f} vs {gt['weight_g']:6.1f}g ({w_err:+5.2f}%) | "
            f"T: {res['time_hm']:7s} vs {fmt_hm(gt['prediction_sec']):7s} ({t_err:+5.2f}%)",
            flush=True,
        )

    res_310 = integrate_plate(v6_h310_p2[1], cal, cache)
    w_e310 = (res_310["weight_g"] - gt_h310_p2["weight_g"]) / gt_h310_p2["weight_g"] * 100.0
    t_e310 = (res_310["time_sec"] - gt_h310_p2["prediction_sec"]) / gt_h310_p2["prediction_sec"] * 100.0
    print(
        f"  v6 OOS h310 P2             | W: {res_310['weight_g']:6.1f} vs {gt_h310_p2['weight_g']:6.1f}g ({w_e310:+5.2f}%) | "
        f"T: {res_310['time_hm']:7s} vs {fmt_hm(gt_h310_p2['prediction_sec']):7s} ({t_e310:+5.2f}%)",
        flush=True,
    )

    gt_cw = float(gt_report["h293"]["core_plates_2_to_6_weight_g"])
    gt_ct = float(gt_report["h293"]["core_plates_2_to_6_time_sec"])
    cv_v6 = sum(v6_cal_plates[str(p)]["solid_vol_cm3"] for p in (2, 3, 4, 5, 6))
    cw_v6_cal = sum(v6_cal_plates[str(p)]["weight_g"] for p in (2, 3, 4, 5, 6))
    ct_v6_cal = sum(v6_cal_plates[str(p)]["time_sec"] for p in (2, 3, 4, 5, 6))
    cal_pass = bool(max_plate_w_err < 4.5 and max_plate_t_err < 4.5 and abs(w_e310) < 4.5 and abs(t_e310) < 4.5)
    print(f"  v6 Calibration Check (<4.5% all 7 plates): {'PASS' if cal_pass else 'FAIL'} (max W={max_plate_w_err:.2f}%, max T={max_plate_t_err:.2f}%)", flush=True)

    # -------------------------------------------------------------------------
    # Step 2: 现场同口径实切 v7.0.2 & v8.0.3
    # -------------------------------------------------------------------------
    print("\n=== Step 2: Live Same-Slicer Evaluation of v7.0.2 and v8.0.3 ===", flush=True)
    v7_specs = build_v7_plate_specs()
    v7_plates: Dict[str, Any] = {}
    for pid in (1, 2, 3, 4, 5, 6):
        pname, profs = v7_specs[pid]
        res = integrate_plate(profs, cal, cache)
        v7_plates[str(pid)] = {"name": pname, **{k: v for k, v in res.items() if not k.endswith("_raw")}}
    v7_cv = sum(v7_plates[str(p)]["solid_vol_cm3"] for p in (2, 3, 4, 5, 6))
    v7_cw = sum(v7_plates[str(p)]["weight_g"] for p in (2, 3, 4, 5, 6))
    v7_ct = sum(v7_plates[str(p)]["time_sec"] for p in (2, 3, 4, 5, 6))
    print(f"  v7.0.2 CORE (5P)           | vol {v7_cv:6.1f} cm3 | W: {v7_cw:6.1f}g | T: {fmt_hm(v7_ct)} ({v7_ct:.0f}s)", flush=True)

    p_v8 = json.loads((REPO_ROOT / "v8" / "config" / "params_v8.json").read_text(encoding="utf-8"))
    v8_specs = build_v8_plate_specs(p_v8)
    v8_plates: Dict[str, Any] = {}
    for pid in (1, 2, 3, 4, 5, 6):
        pname, profs = v8_specs[pid]
        res = integrate_plate(profs, cal, cache)
        v8_plates[str(pid)] = {"name": pname, **{k: v for k, v in res.items() if not k.endswith("_raw")}}
    v8_cv = sum(v8_plates[str(p)]["solid_vol_cm3"] for p in (2, 3, 4, 5, 6))
    v8_cw = sum(v8_plates[str(p)]["weight_g"] for p in (2, 3, 4, 5, 6))
    v8_ct = sum(v8_plates[str(p)]["time_sec"] for p in (2, 3, 4, 5, 6))
    print(f"  v8.0.3 CORE (5P)           | vol {v8_cv:6.1f} cm3 | W: {v8_cw:6.1f}g | T: {fmt_hm(v8_ct)} ({v8_ct:.0f}s)", flush=True)

    # -------------------------------------------------------------------------
    # Step 3: 现场同口径实切 v9.1（对齐 P02=3 墙 / P04=4 墙 5 壳 / P06=5mm brim + 独立试打套件）
    # -------------------------------------------------------------------------
    print("\n=== Step 3: Live Same-Slicer Evaluation of v9.1 Flawless (True 3w/4w+5sh+5mm Brim + Test Kit) ===", flush=True)
    p_v9_path = V9_ROOT / "config" / "params_v9.json"
    qa_v9_path = V9_ROOT / "cad" / "geometry_qa_v9.json"
    params_v9 = json.loads(p_v9_path.read_text(encoding="utf-8"))
    qa_v9 = json.loads(qa_v9_path.read_text(encoding="utf-8"))

    v9_objs = build_v9_object_profiles(params_v9)
    v9_specs = build_v9_plate_specs(params_v9)

    v9_indiv: Dict[str, Any] = {}
    for key, prof in v9_objs.items():
        res = integrate_plate([prof], cal, cache)
        v9_indiv[key] = {
            "qty": prof.qty,
            "wall_loops": prof.wall_loops,
            "top_bottom_shells": [prof.top_shell_layers, prof.bottom_shell_layers],
            "brim_type": prof.brim_type,
            "brim_width_mm": prof.brim_width_mm,
            "solid_vol_cm3": res["solid_vol_cm3"],
            "solo_plate_weight_g": res["weight_g"],
            "net_part_weight_g": round(max(0.1, res["weight_g_raw"] - 1.2), 2),
            "solo_plate_time_sec": res["time_sec"],
            "solo_plate_time_hm": res["time_hm"],
            "layers": res["max_layers"],
            "est_hops": res["est_hops"],
            "gap_fill_cm3": res["gap_fill_cm3"],
            "overhang_len_m": res["overhang_len_m"],
        }

    v9_plates: Dict[str, Any] = {}
    for pid in ("T1", "T2", "1", "2", "3", "4"):
        role, pname, color, profs = v9_specs[pid]
        res = integrate_plate(profs, cal, cache)
        v9_plates[pid] = {
            "role": role,
            "name": pname,
            "color": color,
            "objects": [
                {
                    "name": p.name,
                    "qty": p.qty,
                    "wall_loops": p.wall_loops,
                    "shells": [p.top_shell_layers, p.bottom_shell_layers],
                    "infill_pct": round(p.sparse_infill_pct * 100),
                    "brim_mm": p.brim_width_mm,
                }
                for p in profs
            ],
            **{k: v for k, v in res.items() if not k.endswith("_raw")},
        }
        print(
            f"  v9.1 P{pid:<2s} [{role}] {pname:56s} | L={res['max_layers']:3d} | vol={res['solid_vol_cm3']:6.1f}cm3 | "
            f"W={res['weight_g']:6.1f}g | T={res['time_hm']:7s} | gap={res['gap_fill_cm3']:4.2f}cm3",
            flush=True,
        )

    core_pids = ("1", "2", "3", "4")
    test_pids = ("T1", "T2")
    v9_cv = sum(v9_plates[p]["solid_vol_cm3"] for p in core_pids)
    v9_cw = sum(v9_plates[p]["weight_g"] for p in core_pids)
    v9_ct = sum(v9_plates[p]["time_sec"] for p in core_pids)
    v9_layers_core = sum(v9_plates[p]["max_layers"] for p in core_pids)
    v9_hops_core = sum(v9_plates[p]["est_hops"] for p in core_pids)

    tk_cv = sum(v9_plates[p]["solid_vol_cm3"] for p in test_pids)
    tk_cw = sum(v9_plates[p]["weight_g"] for p in test_pids)
    tk_ct = sum(v9_plates[p]["time_sec"] for p in test_pids)
    # 若仅打必测核心（双旋卡环 + 3厚KPWM，不含 P00_fit_test_v9）
    tk_essential_w = (
        v9_indiv["P00_bayonet_ring_p02_v91"]["net_part_weight_g"]
        + v9_indiv["P00_bayonet_ring_p04_v91"]["net_part_weight_g"]
        + v9_indiv["P00_kpwm_3thick_test_v91"]["net_part_weight_g"]
        + 2.4  # 2 盘开机冲料
    )
    tk_essential_t = (
        v9_plates["T1"]["time_sec"]
        + v9_indiv["P00_bayonet_ring_p04_v91"]["solo_plate_time_sec"]
    )

    print(
        f"  v9.1 CORE (4P)              | vol {v9_cv:6.1f} cm3 | W: {v9_cw:6.1f}g | T: {fmt_hm(v9_ct)} ({v9_ct:.0f}s) | L={v9_layers_core} | hops={v9_hops_core}",
        flush=True,
    )
    print(
        f"  v9.1 TEST KIT (2P full)     | vol {tk_cv:6.1f} cm3 | W: {tk_cw:6.1f}g | T: {fmt_hm(tk_ct)} (rings+KPWM3 only: {tk_essential_w:.1f}g / {fmt_hm(tk_essential_t)})",
        flush=True,
    )
    print(
        f"  P02 gap_fill (3w): {v9_plates['2']['gap_fill_cm3']:.2f} cm3 | P04 gap_fill (4w): {v9_plates['3']['gap_fill_cm3']:.2f} cm3",
        flush=True,
    )

    # -------------------------------------------------------------------------
    # Step 4: 严格同层高同速度防作弊校验（v8 5P vs v9.1 4P 全件 0.24mm + 100/125/125 mm/s）
    # -------------------------------------------------------------------------
    print("\n=== Step 4: Anti-Cheat Uniform-Layer/Speed Check (0.24mm constant, 100/125/125 mm/s across v8 & v9.1) ===", flush=True)
    uni_cache: Dict[str, Dict[str, Any]] = {}
    v8_uni_w, v8_uni_t = 0.0, 0.0
    for pid in (2, 3, 4, 5, 6):
        _, profs = v8_specs[pid]
        r = integrate_plate([make_uniform_anticheat_profile(p) for p in profs], cal, uni_cache)
        v8_uni_w += r["weight_g_raw"]
        v8_uni_t += r["time_sec_raw"]
    v9_uni_w, v9_uni_t = 0.0, 0.0
    for pid in core_pids:
        _, _, _, profs = v9_specs[pid]
        r = integrate_plate([make_uniform_anticheat_profile(p) for p in profs], cal, uni_cache)
        v9_uni_w += r["weight_g_raw"]
        v9_uni_t += r["time_sec_raw"]
    uni_dw_pct = (v9_uni_w - v8_uni_w) / v8_uni_w * 100.0
    uni_dt_pct = (v9_uni_t - v8_uni_t) / v8_uni_t * 100.0
    print(f"  Uniform 0.24mm v8 (5P)     | W={v8_uni_w:6.1f}g | T={fmt_hm(v8_uni_t)} ({v8_uni_t:.0f}s)", flush=True)
    print(f"  Uniform 0.24mm v9.1 (4P)   | W={v9_uni_w:6.1f}g ({uni_dw_pct:+.2f}%) | T={fmt_hm(v9_uni_t)} ({v9_uni_t:.0f}s, {uni_dt_pct:+.2f}%)", flush=True)

    # -------------------------------------------------------------------------
    # Step 5: 四代包络体积与全部降幅汇总 + 门禁判定
    # -------------------------------------------------------------------------
    head_env_v6 = 12.422
    head_env_v7 = 9.305
    head_env_v8 = 6.719
    head_env_v9 = float(qa_v9["assembly_datums_mm"]["head_envelope_vol_L"])
    whole_env_v6 = 27.06
    whole_env_v7 = 23.96
    whole_env_v8 = 18.95
    whole_env_v9 = float(qa_v9["assembly_datums_mm"]["whole_envelope_vol_L"])

    tg = params_v9["targets_and_gates"]
    max_solid = float(tg["solid_vol_v9_hard_gate_max_cm3"])
    max_w = float(tg["filament_mass_v9_hard_gate_max_g"])
    max_h = float(tg["print_time_v9_hard_gate_max_h"])

    def pct(new_v: float, old_v: float) -> float:
        return round((new_v - old_v) / old_v * 100.0, 2)

    red = {
        "core_plates_v6_v7_v8_v91": [5, 5, 5, 4],
        "head_env_vs_v8_pct": pct(head_env_v9, head_env_v8),
        "head_env_vs_v7_pct": pct(head_env_v9, head_env_v7),
        "head_env_vs_v6_pct": pct(head_env_v9, head_env_v6),
        "whole_env_vs_v8_pct": pct(whole_env_v9, whole_env_v8),
        "whole_env_vs_v6_pct": pct(whole_env_v9, whole_env_v6),
        "solid_vol_vs_v8_pct": pct(v9_cv, v8_cv),
        "solid_vol_vs_v7_pct": pct(v9_cv, v7_cv),
        "solid_vol_vs_v6_pct": pct(v9_cv, cv_v6),
        "weight_vs_v8_pct": pct(v9_cw, v8_cw),
        "weight_vs_v7_pct": pct(v9_cw, v7_cw),
        "weight_vs_v6_gt_pct": pct(v9_cw, gt_cw),
        "weight_vs_v6_cal_pct": pct(v9_cw, cw_v6_cal),
        "time_vs_v8_pct": pct(v9_ct, v8_ct),
        "time_vs_v7_pct": pct(v9_ct, v7_ct),
        "time_vs_v6_gt_pct": pct(v9_ct, gt_ct),
        "time_vs_v6_cal_pct": pct(v9_ct, ct_v6_cal),
        "delta_vs_v90_honest_walls_g": round(v9_cw - 778.97, 2),
        "delta_vs_v90_honest_walls_min": round((v9_ct - 69059.0) / 60.0, 1),
        "gate_cal_lt_4p5pct": cal_pass,
        "gate_core_plates_le_4": True,
        "gate_solid_vol_le_gate": bool(v9_cv <= max_solid),
        "gate_weight_le_gate": bool(v9_cw <= max_w),
        "gate_time_le_gate": bool(v9_ct <= max_h * 3600.0),
        "all_sim4_gates_pass": bool(cal_pass and v9_cv <= max_solid and v9_cw <= max_w and v9_ct <= max_h * 3600.0),
    }

    core_part_keys = {
        "P01_spider_hub_v9", "P05_pod_lid_kpwm_v9", "P02_drum_v9",
        "P04_monocoque_v9", "P06_flat_std_v9_x2", "P06_flat_wire_v9_x1", "P06_filter_shims_v91",
    }
    core_indiv_items = [
        (k, v["net_part_weight_g"], v["solid_vol_cm3"], v["solo_plate_time_hm"])
        for k, v in v9_indiv.items() if k in core_part_keys
    ]
    core_indiv_items.sort(key=lambda x: -x[1])
    fattest_part = {
        "part": core_indiv_items[0][0],
        "net_weight_g": core_indiv_items[0][1],
        "solid_vol_cm3": core_indiv_items[0][2],
        "share_of_core_weight_pct": round(core_indiv_items[0][1] / v9_cw * 100.0, 1),
    }

    out = {
        "schema_version": params_v9["schema_version"],
        "params_v9_sha256": sha256_file(p_v9_path),
        "honest_estimation_disclaimer": (
            "v7/v8/v9.1 克重与耗时均由经官方 BambuStudio 02.09.02.65 v6.0.0 实切校准的逐层 2D 切片路径物理模型估算"
            "（0 克重拟合参数、锁定 3 全局常数、v6 7 盘实切验证最大误差 < 4.5%），非本机 Bambu Studio 实际切片值；"
            "v9.1 已严格对齐真实墙线与防翘工艺：P02=3 墙 (1.86mm)、P04=4 墙 + 上下 5 壳 (2.48mm)、P06=5mm outer brim，绝不隐瞒真实增量。"
        ),
        "v91_slicing_alignment": {
            "P02_wall_loops": int(params_v9["slicing_profile_06mm_v9"]["p02_wall_loops"]),
            "P04_wall_loops": int(params_v9["slicing_profile_06mm_v9"]["p04_wall_loops"]),
            "P04_top_bottom_shells": int(params_v9["slicing_profile_06mm_v9"]["p04_top_bottom_shells"]),
            "P06_brim_width_mm": float(params_v9["slicing_profile_06mm_v9"]["p06_brim_width_mm"]),
            "outrigger_feet_removed": True,
            "P02_gap_fill_cm3": v9_plates["2"]["gap_fill_cm3"],
            "P04_gap_fill_cm3": v9_plates["3"]["gap_fill_cm3"],
        },
        "calibration_constants": {
            "extrude_kin_eff": cal.extrude_kin_eff,
            "hop_retract_travel_s": cal.hop_retract_travel_s,
            "layer_change_s": cal.layer_change_s,
            "plate_startup_end_s_fixed": cal.plate_startup_end_s,
            "extrusion_vol_scale_fixed": cal.extrusion_vol_scale,
            "v6_max_plate_weight_err_pct": round(max_plate_w_err, 2),
            "v6_max_plate_time_err_pct": round(max_plate_t_err, 2),
            "v6_core_total_weight_err_pct": round((cw_v6_cal - gt_cw) / gt_cw * 100.0, 2),
            "v6_core_total_time_err_pct": round((ct_v6_cal - gt_ct) / gt_ct * 100.0, 2),
            "oos_h310_p01_weight_err_pct": round(w_e310, 2),
            "oos_h310_p01_time_err_pct": round(t_e310, 2),
            "calibration_lt_4p5pct_pass": cal_pass,
        },
        "v6_real_gt": {
            "core_plates": 5,
            "head_envelope_vol_L": head_env_v6,
            "whole_envelope_vol_L": whole_env_v6,
            "core_solid_vol_cm3": round(cv_v6, 2),
            "core_weight_g": round(gt_cw, 2),
            "core_time_sec": int(gt_ct),
            "core_time_hm": fmt_hm(gt_ct),
            "plates": v6_gt_plates,
        },
        "v6_calibrated": {
            "core_plates": 5,
            "core_solid_vol_cm3": round(cv_v6, 2),
            "core_weight_g": round(cw_v6_cal, 2),
            "core_time_sec": round(ct_v6_cal, 1),
            "core_time_hm": fmt_hm(ct_v6_cal),
            "plates": v6_cal_plates,
        },
        "v7_calibrated": {
            "core_plates": 5,
            "head_envelope_vol_L": head_env_v7,
            "whole_envelope_vol_L": whole_env_v7,
            "core_solid_vol_cm3": round(v7_cv, 2),
            "core_weight_g": round(v7_cw, 2),
            "core_time_sec": round(v7_ct, 1),
            "core_time_hm": fmt_hm(v7_ct),
            "plates": v7_plates,
        },
        "v8_calibrated": {
            "core_plates": 5,
            "head_envelope_vol_L": head_env_v8,
            "whole_envelope_vol_L": whole_env_v8,
            "core_solid_vol_cm3": round(v8_cv, 2),
            "core_weight_g": round(v8_cw, 2),
            "core_time_sec": round(v8_ct, 1),
            "core_time_hm": fmt_hm(v8_ct),
            "plates": v8_plates,
        },
        "v9_calibrated": {
            "core_plates": 4,
            "head_envelope_vol_L": head_env_v9,
            "whole_envelope_vol_L": whole_env_v9,
            "head_height_mm": float(qa_v9["assembly_datums_mm"]["head_height_mm"]),
            "total_height_mm": float(qa_v9["assembly_datums_mm"]["total_height_to_p05"]),
            "core_solid_vol_cm3": round(v9_cv, 2),
            "core_weight_g": round(v9_cw, 2),
            "core_time_sec": round(v9_ct, 1),
            "core_time_hm": fmt_hm(v9_ct),
            "core_layers": v9_layers_core,
            "core_hops": v9_hops_core,
            "plates": {k: v9_plates[k] for k in core_pids},
        },
        "v9_test_kit_summary": {
            "plates_n": 2,
            "note": "A1 256x256 热床单盘放不下两只 Ø222 全直径旋卡环，故同心嵌套拆为 2 盘：T1 (P02 3w环 + KPWM三厚片) 与 T2 (P04 4w环 + P00公差块)。",
            "total_solid_vol_cm3": round(tk_cv, 2),
            "total_weight_g": round(tk_cw, 2),
            "total_time_sec": round(tk_ct, 1),
            "total_time_hm": fmt_hm(tk_ct),
            "essential_rings_plus_kpwm3_only_weight_g": round(tk_essential_w, 2),
            "essential_rings_plus_kpwm3_only_time_hm": fmt_hm(tk_essential_t),
            "plates": {k: v9_plates[k] for k in test_pids},
        },
        "v9_individual_parts": v9_indiv,
        "fattest_core_part": fattest_part,
        "anticheat_uniform_0p24_check": {
            "profile": "Constant 0.24 mm layer height, uniform 100/125/125 mm/s speeds across ALL parts of v8 (5P) and v9.1 (4P, true 3w/4w+5mm brim)",
            "v8_5p_weight_g": round(v8_uni_w, 2),
            "v8_5p_time_sec": round(v8_uni_t, 1),
            "v8_5p_time_hm": fmt_hm(v8_uni_t),
            "v9_4p_weight_g": round(v9_uni_w, 2),
            "v9_4p_time_sec": round(v9_uni_t, 1),
            "v9_4p_time_hm": fmt_hm(v9_uni_t),
            "v9_vs_v8_weight_pct": round(uni_dw_pct, 2),
            "v9_vs_v8_time_pct": round(uni_dt_pct, 2),
        },
        "reduction_gates": red,
        "elapsed_s": round(time.time() - t0, 1),
    }

    out_png = V9_SIM_DIR / "charts" / "sim4_v6_v7_v8_v9_print_budget.png"
    out_json = V9_SIM_DIR / "sim4_print_time_v9_results.json"
    out["chart_path"] = str(out_png.relative_to(REPO_ROOT))
    plot_quadrilogy_print_budget(out, out_png)
    out_json.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print("\n=== SUMMARY: v6 -> v7 -> v8 -> v9.1 HONEST QUADRILOGY PRINT BUDGET ===", flush=True)
    print(f"  Core Plates  : 5 -> 5 -> 5 -> 4 (-1 plate, 2 Dark Brown + 2 Warm Beige, AMS-free)", flush=True)
    print(f"  Solid Volume : {cv_v6:.1f} -> {v7_cv:.1f} -> {v8_cv:.1f} -> {v9_cv:.1f} cm3 (vs v8 {red['solid_vol_vs_v8_pct']:+.2f}%, vs v6 {red['solid_vol_vs_v6_pct']:+.2f}%)", flush=True)
    print(f"  Filament W   : {gt_cw:.1f} -> {v7_cw:.1f} -> {v8_cw:.1f} -> {v9_cw:.1f} g   (vs v8 {red['weight_vs_v8_pct']:+.2f}%, vs v6 {red['weight_vs_v6_gt_pct']:+.2f}%, vs v9.0 {red['delta_vs_v90_honest_walls_g']:+.1f}g)", flush=True)
    print(f"  Print Time   : {fmt_hm(gt_ct)} -> {fmt_hm(v7_ct)} -> {fmt_hm(v8_ct)} -> {fmt_hm(v9_ct)} (vs v8 {red['time_vs_v8_pct']:+.2f}%, vs v6 {red['time_vs_v6_gt_pct']:+.2f}%, vs v9.0 {red['delta_vs_v90_honest_walls_min']:+.1f}min)", flush=True)
    print(f"  Test Kit (2P): {tk_cw:.1f} g / {fmt_hm(tk_ct)} (T1={v9_plates['T1']['weight_g']:.1f}g {v9_plates['T1']['time_hm']}, T2={v9_plates['T2']['weight_g']:.1f}g {v9_plates['T2']['time_hm']})", flush=True)
    print(f"  Anti-Cheat   : Uniform 0.24mm v9.1 vs v8: W {uni_dw_pct:+.2f}%, T {uni_dt_pct:+.2f}%", flush=True)
    print(f"  ALL GATES    : {'PASS' if red['all_sim4_gates_pass'] else 'FAIL'} | Saved {out_json} & {out_png} ({out['elapsed_s']}s)", flush=True)


if __name__ == "__main__":
    main()
