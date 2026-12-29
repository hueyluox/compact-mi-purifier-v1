"""
v9.1 Apex Flawless（终极无瑕版 · Apex-Top Monocoque v9.1.0）参数化 CAD 公共工具库。
严格隔离于 v9/，只读复用根目录 cad/cad_utils.py、v7/cad/cad_utils_v7.py 与 v8/cad/cad_utils_v8.py 的解析原语，
绝不改动 v6/v7/v8 任何既有文件。

职责：
1. 读取并哈希校验 v9/config/params_v9.json（唯一参数单源，支持 filter_h 覆盖）；
2. 推算整机 v9.1 Z 轴装配坐标系（compute_assembly_datums_v9），保证建模、几何全检、物理仿真与渲染打包 0 偏差同步；
3. 提供 v9.1 专属解析式 2-流形构造原语：
   - 同心圆弧拱顶护套腔切削体（保证全周角部径向气密实壁严格 >= 2.65 mm，倒放 0 悬垂）
   - 43° 锥面燕尾螺旋压紧 L 槽切削体（正放 0 悬垂 + 0.65 mm 闭孔软垫压实旋紧斜坡）
   - 180° 主梁内置 7.5×6.87 mm 44° 尖拱空心暗线管切削体（倒放 0 支撑 0 悬垂，顶面 0 外露黑线）
   - 0.0 m 悬垂朝上开口卧打 P06 立柱截面与截顶水滴孔原语
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import bmesh
from mathutils import Vector

V9_CAD_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_CAD_DIR.parent
REPO_ROOT = V9_ROOT.parent
V6_CAD_DIR = REPO_ROOT / "cad"
V7_CAD_DIR = REPO_ROOT / "v7" / "cad"
V8_CAD_DIR = REPO_ROOT / "v8" / "cad"

for _p in (V6_CAD_DIR, V7_CAD_DIR, V8_CAD_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# 只读复用经实战验证的底层 bmesh / 布尔 / STL 导出及 v7/v8 解析原语，绝不改动 v6/v7/v8 文件
from cad_utils import (  # noqa: E402, F401
    apply_boolean,
    bm_to_object,
    boolean_batch,
    check_mesh_topology,
    clear_scene,
    export_object_stl_binary,
    get_boolean_solver,
    get_or_create_collection,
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
    verify_binary_stl_manifold,
)
from cad_utils_v7 import (  # noqa: E402, F401
    make_c_channel_cutout_along_path,
    make_c_spine_solid_along_path,
    make_rounded_rect_prism,
    make_semi_closed_hex_nut_pocket_v7,
)
from cad_utils_v8 import (  # noqa: E402, F401
    compute_sculpted_bowl_curves_v8,
)


def load_params_v9(params_path: str | Path, filter_h_override: Optional[float] = None) -> Tuple[dict, str]:
    """读取 v9/config/params_v9.json 并计算原始 SHA256；可选覆盖 filter.h。"""
    p = Path(params_path)
    raw = p.read_bytes()
    sha256 = hashlib.sha256(raw).hexdigest()
    params = json.loads(raw.decode("utf-8"))
    if filter_h_override is not None:
        params["filter"]["h"] = float(filter_h_override)
    return params, sha256


def compute_assembly_datums_v9(params: dict) -> dict:
    """
    基于唯一单源 v9/config/params_v9.json 推算 v9.0 Apex 整机装配坐标系（Z=0 为风腔参考面）。
    +X (0°) 为机器正前方，-X (180°) 为机器正后方（顶面 S 弯槽 + 180° 护套腔 + 后背脊梁 + 171.5° 防退 M4 + 卧打理线柱 + 底盘出线口一线贯通）。
    """
    flt = params["filter"]
    seal = params["seal"]
    base = params["base_p01"]
    hs = params["housing"]
    pc = params["posts_and_clamping"]
    fan = params["fan"]
    noz = params["nozzle"]
    ch = params["chamber"]
    mp = params["monocoque_p04"]
    eb = params["electronics_bay"]

    # 1. P02_drum_v9：进风集流口、护栅、43° 收腰瓷碗、1.86 mm 静音光筒与 6.0 mm 深迷宫止口 + 6 爪旋卡
    nozzle_d_exit_od = float(fan["lip_id"]) - 2.0 * float(noz["gap_r"])         # 127.5
    nozzle_d_exit_id = nozzle_d_exit_od - 2.0 * float(noz["wall"])              # 123.78
    z_nozzle_top = float(ch["impeller_lip_z"]) + float(noz["overlap_z"])        # 10.5
    z_seal = z_nozzle_top - float(noz["axial_len"])                             # -23.0
    z_guard_top = z_seal + float(noz["intake_guard_h"])                         # -18.6
    z_p02_joint = float(seal["z_joint_mm"])                                     # 75.5
    rabbet_h = float(seal["rabbet_p02_h"])                                      # 6.0
    z_p02_rabbet_top = z_p02_joint + rabbet_h                                   # 81.5
    p02_total_h = z_p02_rabbet_top - z_seal                                     # 104.5

    # 2. 滤芯、开放星环底座 P01_spider_hub + 6× 倒打阶梯榫外展脚、M6×300 通丝杆与 1 件式整根卧打 P06
    filter_h = float(flt["h"])
    filter_compressed_h = filter_h - float(seal["compress_mm"])                 # 291.42 (h293)
    z_filter_top = z_seal                                                       # -23.00
    z_filter_bot = z_filter_top - filter_compressed_h                           # -314.42 (h293)

    base_seat_h = float(base["seat_h"])                                         # 10.0
    boss_h_above_seat = float(pc["base_boss_h_above_seat"]) + (filter_h - 293.0)  # 28.0 (h293)
    z_p01_bot = z_filter_bot - base_seat_h                                      # -324.42
    z_p01_boss_top = z_filter_bot + boss_h_above_seat                           # -286.42
    p01_total_h = z_p01_boss_top - z_p01_bot                                    # 38.0 (h293)

    foot_h = float(base["foot_h"])                                              # 5.0
    foot_recess_d = float(base["foot_recess_depth"])                            # 1.0
    z_foot_bot = z_p01_bot + foot_recess_d - foot_h                             # -328.42

    socket_d = float(pc["sleeve_socket_depth"])                                 # 2.0
    z_sleeve_bot = z_p01_boss_top - socket_d                                    # -288.42
    z_sleeve_top = z_seal                                                       # -23.00
    sleeve_len_mm = z_sleeve_top - z_sleeve_bot                                 # 265.42

    rod_len = float(pc["rod_stock_len"])                                        # 300.0
    z_rod_bot = float(pc["rod_bot_z"])                                          # -309.60
    z_rod_top = float(pc["rod_top_z"])                                          # -9.60
    z_load_plate_top = z_seal + float(pc["side_window_plate_t"])                # -18.00
    washer_t_m6 = 1.6
    z_knurled_nut_top = z_load_plate_top + washer_t_m6 + float(pc["knurled_nut_max_h"])  # -10.40

    # 3. P04_monocoque_v9：零悬臂 11 片 21° 航空涡扇三合一单壳
    z_motor_face = float(mp["z_motor_face"])                                    # 76.5
    z_motor_seat = z_motor_face + float(mp["motor_plate_t"])                    # 86.7
    z_cone_bot = float(mp["hub_outer_cone_z_bot"])                              # 94.0
    z_cone_top = float(mp["hub_outer_cone_z_top"])                              # 110.0
    z_grille_top = float(mp["z_grille_top"])                                    # 130.0
    z_grille_ring_bot = z_grille_top - float(mp["grille_ring_depth"])           # 125.0
    pod_bore_r = float(mp["pod_bore_r"])                                        # 49.6
    hub_r_in = float(mp["hub_r_in"])                                            # 37.5
    z_funnel_in_top = z_grille_top - float(mp["pod_depth"])                     # 110.0
    z_funnel_in_bot = z_funnel_in_top - (pod_bore_r - hub_r_in) / math.tan(
        math.radians(float(mp["hub_funnel_angle_deg"]))
    )                                                                           # 96.561
    p04_total_h = z_grille_top - z_p02_joint                                    # 54.5

    # 4. P05_pod_lid_kpwm_v9（OD 105.0 齐平一体化 + 方案 A 精确开孔）
    z_p05_bot = z_grille_top - float(eb["sink"])                                # 111.5
    z_p05_top = z_grille_top + float(eb["protrude"])                            # 138.5
    p05_total_h = z_p05_top - z_p05_bot                                         # 27.0
    kpwm_fit_add = float(params.get("kpwm_cutout_fit_add_mm", 0.0))
    kpwm_len = float(params["kpwm_cutout_len_mm"]) + kpwm_fit_add
    kpwm_wid = float(params["kpwm_cutout_wid_mm"]) + kpwm_fit_add
    kpwm_plate_t = float(params["kpwm_top_plate_t_mm"])
    kpwm_corner_r = float(params.get("kpwm_cutout_corner_r_mm", 0.8))
    kpwm_clip_notch_w = float(params.get("kpwm_clip_notch_w_mm", 0.0))
    kpwm_clip_notch_w_eff = (kpwm_clip_notch_w + kpwm_fit_add) if kpwm_clip_notch_w > 0.0 else 0.0
    kpwm_clip_notch_len = float(params.get("kpwm_clip_notch_total_len_mm", 0.0))
    kpwm_clip_notch_len_eff = (kpwm_clip_notch_len + kpwm_fit_add) if kpwm_clip_notch_len > 0.0 else 0.0
    kpwm_clip_notch_corner_r = float(params.get("kpwm_clip_notch_corner_r_mm", kpwm_corner_r))
    kpwm_body_depth_mm = float(params.get("kpwm_body_depth_mm", eb.get("kpwm_ref_body_depth_mm", 27.0)))
    z_kpwm_knob_top = z_p05_top + float(eb.get("kpwm_ref_knob_protrude_mm", 13.0))

    # 5. 角度布局单源
    post_angles_deg = [float(a) for a in pc["post_angles_deg"]]                 # [60, 180, 300]
    foot_angles_deg = [float(a) for a in base["feet_angles_deg"]]               # [30, 90, 150, 210, 270, 330]
    bayonet_lock_angles_deg = [float(a) for a in seal["bayonet_lock_angles_deg"]]   # [30, 90, 150, 210, 270, 330]
    bayonet_entry_angles_deg = [float(a) for a in seal["bayonet_entry_angles_deg"]] # [45, 105, 165, 225, 285, 345]
    motor_pier_angles_deg = [float(a) for a in mp["motor_pier_angles_deg"]]     # [45, 135, 225, 315]
    dc5525_angle_deg = float(mp["dc5525_spoke_angle_deg"])                      # 180.0
    antirot_m4_angle_deg = float(seal["antirot_m4_angle_deg"])                  # 171.5
    twist_entry_angles_deg = [float(a) for a in eb["twist_lock_entry_angles_deg"]]  # [0, 110, 235]
    twist_rot_deg = float(eb["twist_lock_rot_deg"])                             # 20.0
    twist_locked_angles_deg = [(a - twist_rot_deg) % 360.0 for a in twist_entry_angles_deg]  # [340, 90, 215]
    twist_tab_angle_deg = float(eb["twist_lock_tab_angle_deg"])                 # 55.0

    # 6. P04 顶仓旋扣槽与 P05 沉筒
    p05_sink_r = float(eb["d_sink_od"]) * 0.5                                   # 49.2
    bayonet_slot_z_bot = z_grille_top - float(eb["bayonet_slot_z_offset_from_top_bot"])  # 119.5
    bayonet_slot_z_top = z_grille_top - float(eb["bayonet_slot_z_offset_from_top_hi"])   # 125.0
    bayonet_slot_r_out = pod_bore_r + float(eb["bayonet_slot_radial_depth"])             # 51.0 (back wall 2.00 >= 1.60!)
    pod_outer_r = float(mp["pod_outer_r"])                                               # 53.0
    p05_slot_back_wall_nominal = pod_outer_r - bayonet_slot_r_out                        # 2.00 mm

    # 6b. P04 180° 主梁内置空心暗线管坐标（倒放打印 44° 尖拱朝 -z_asm = +Z_print！）
    conduit_w = float(mp.get("dc5525_conduit_w_mm", 7.50))
    conduit_side_h = float(mp.get("dc5525_conduit_side_h_mm", 3.50))
    conduit_arch_deg = float(mp.get("dc5525_conduit_arch_deg", 44.0))
    conduit_crown_w = float(mp.get("dc5525_conduit_arch_crown_w_mm", 1.00))
    conduit_top_skin = float(mp.get("dc5525_conduit_top_skin_t_mm", 2.40))
    conduit_arch_h = (0.5 * (conduit_w - conduit_crown_w)) / math.tan(math.radians(conduit_arch_deg))
    z_conduit_top = z_grille_top - conduit_top_skin                                      # 127.60
    z_conduit_knee = z_conduit_top - conduit_side_h                                      # 124.10
    z_conduit_peak = z_conduit_knee - conduit_arch_h                                     # 120.735

    # 7. 8 环顶面出风格栅中心半径精确计算
    gr_r_in = float(mp["grille_r_in"])                                          # 53.0
    gr_r_out = float(mp["grille_r_out"])                                        # 108.52
    gr_n = int(mp["grille_rings_n"])                                            # 8
    gr_w = float(mp["grille_ring_w"])                                           # 1.24
    gr_gap = (gr_r_out - gr_r_in - gr_n * gr_w) / (gr_n + 1)                    # 5.067 mm
    gr_pitch = gr_gap + gr_w                                                    # 6.307 mm
    grille_ring_radii = [gr_r_in + gr_gap + 0.5 * gr_w + k * gr_pitch for k in range(gr_n)]

    # 8. 包络体积计算（含脚 100% 落入 Ø222 投影内！）
    r_housing = float(hs["r_out"])                                              # 111.0
    head_h = z_p05_top - z_seal                                                 # 161.5
    tot_h = z_p05_top - z_foot_bot                                              # 466.92
    head_env_vol_L = math.pi * (r_housing ** 2) * head_h / 1e6                  # 6.251 L
    whole_env_vol_L = math.pi * (r_housing ** 2) * tot_h / 1e6                  # 18.073 L

    return {
        "nozzle_d_exit_od": nozzle_d_exit_od,
        "nozzle_d_exit_id": nozzle_d_exit_id,
        "z_nozzle_top": z_nozzle_top,
        "z_seal": z_seal,
        "z_guard_top": z_guard_top,
        "z_p02_joint": z_p02_joint,
        "z_p02_rabbet_top": z_p02_rabbet_top,
        "p02_total_h": p02_total_h,
        "filter_compressed_h": filter_compressed_h,
        "z_filter_top": z_filter_top,
        "z_filter_bot": z_filter_bot,
        "z_p01_bot": z_p01_bot,
        "z_p01_boss_top": z_p01_boss_top,
        "p01_total_h": p01_total_h,
        "boss_h_above_seat": boss_h_above_seat,
        "foot_recess_depth": foot_recess_d,
        "z_foot_bot": z_foot_bot,
        "z_sleeve_bot": z_sleeve_bot,
        "z_sleeve_top": z_sleeve_top,
        "sleeve_len_mm": sleeve_len_mm,
        "rod_len_mm": rod_len,
        "z_rod_bot": z_rod_bot,
        "z_rod_top": z_rod_top,
        "z_load_plate_top": z_load_plate_top,
        "z_knurled_nut_top": z_knurled_nut_top,
        "rod_bot_clearance_above_p01_bot": z_rod_bot - z_p01_bot,
        "z_motor_face": z_motor_face,
        "z_motor_seat": z_motor_seat,
        "z_cone_bot": z_cone_bot,
        "z_cone_top": z_cone_top,
        "z_funnel_in_bot": z_funnel_in_bot,
        "z_funnel_in_top": z_funnel_in_top,
        "z_grille_ring_bot": z_grille_ring_bot,
        "z_grille_top": z_grille_top,
        "p04_total_h": p04_total_h,
        "z_p05_bot": z_p05_bot,
        "z_p05_top": z_p05_top,
        "p05_total_h": p05_total_h,
        "kpwm_cutout_len_eff": kpwm_len,
        "kpwm_cutout_wid_eff": kpwm_wid,
        "kpwm_top_plate_t": kpwm_plate_t,
        "kpwm_corner_r": kpwm_corner_r,
        "kpwm_clip_notch_w_eff": kpwm_clip_notch_w_eff,
        "kpwm_clip_notch_total_len_eff": kpwm_clip_notch_len_eff,
        "kpwm_clip_notch_corner_r": kpwm_clip_notch_corner_r,
        "kpwm_body_depth_mm": kpwm_body_depth_mm,
        "z_kpwm_knob_top": z_kpwm_knob_top,
        "head_height_mm": head_h,
        "total_height_to_p05": tot_h,
        "total_height_to_kpwm_knob": z_kpwm_knob_top - z_foot_bot,
        "head_envelope_vol_L": head_env_vol_L,
        "whole_envelope_vol_L": whole_env_vol_L,
        "post_angles_deg": post_angles_deg,
        "foot_angles_deg": foot_angles_deg,
        "bayonet_lock_angles_deg": bayonet_lock_angles_deg,
        "bayonet_entry_angles_deg": bayonet_entry_angles_deg,
        "antirot_m4_angle_deg": antirot_m4_angle_deg,
        "antirot_m4_bolt_r": float(seal["antirot_m4_bolt_r"]),
        "motor_pier_angles_deg": motor_pier_angles_deg,
        "dc5525_angle_deg": dc5525_angle_deg,
        "twist_entry_angles_deg": twist_entry_angles_deg,
        "twist_locked_angles_deg": twist_locked_angles_deg,
        "twist_rot_deg": twist_rot_deg,
        "twist_tab_angle_deg": twist_tab_angle_deg,
        "p04_pod_bore_r": pod_bore_r,
        "p04_pod_outer_r": pod_outer_r,
        "p05_sink_r": p05_sink_r,
        "p04_bayonet_slot_z_bot": bayonet_slot_z_bot,
        "p04_bayonet_slot_z_top": bayonet_slot_z_top,
        "p04_bayonet_slot_r_out": bayonet_slot_r_out,
        "p05_slot_back_wall_nominal_mm": p05_slot_back_wall_nominal,
        "z_conduit_top": z_conduit_top,
        "z_conduit_knee": z_conduit_knee,
        "z_conduit_peak": z_conduit_peak,
        "conduit_total_h_mm": z_conduit_top - z_conduit_peak,
        "grille_ring_gap_mm": gr_gap,
        "grille_ring_radii": grille_ring_radii,
        "tipping_lever_arm_mm": float(base["feet_r"]) * math.cos(math.radians(30.0)),
    }


# =============================================================================
# v9.0 专属解析几何原语
# =============================================================================

def make_concentric_arch_boot_pocket_v9(
    r_outer_arc: float,
    x_inner: float,
    half_w: float,
    z_bot: float,
    z_rect_top: float,
    arch_deg: float = 42.0,
    arc_segs: int = 14,
    arch_steps: int = 12,
) -> bmesh.types.BMesh:
    """
    构造 v9.0 180° 同心圆弧拱顶硬橡胶护套大腔切削体（位于 -X 侧）：
      - 外壁严格贴合以原点为圆心、半径 r_outer_arc 的同心圆弧（例如 r_outer_arc = 40.78 mm），
        因此在 OD87 (r=43.5) 吊管内全周（含角部 y=±8.0）径向气密实壁严格恒定 >= 2.72 mm (> 2.65 mm 门禁！)；
      - 顶部自 z_rect_top 起以 <= arch_deg (42°) 尖拱收敛，倒放打印严格 0 悬垂、0 桥接。
    """
    assert x_inner < 0.0 and r_outer_arc > abs(x_inner) and r_outer_arc > half_w + 1.0
    z_peak = z_rect_top + half_w / math.tan(math.radians(arch_deg))

    def _make_xy_ring(y_hw: float, zv: float) -> List[Tuple[float, float, float]]:
        pts: List[Tuple[float, float, float]] = [
            (x_inner, -y_hw, zv),
            (x_inner, +y_hw, zv),
        ]
        # 沿 -X 同心圆弧从 +y_hw 逆时针扫到 -y_hw（angle: pi - a_max -> pi + a_max）
        a_max = math.asin(min(0.98, y_hw / r_outer_arc))
        for k in range(arc_segs + 1):
            ang = (math.pi - a_max) + 2.0 * a_max * (k / arc_segs)
            pts.append((r_outer_arc * math.cos(ang), r_outer_arc * math.sin(ang), zv))
        return pts

    rings: List[List[Tuple[float, float, float]]] = [
        _make_xy_ring(half_w, z_bot),
        _make_xy_ring(half_w, z_rect_top),
    ]
    for s in range(1, arch_steps + 1):
        t = s / arch_steps
        zv = z_rect_top + (z_peak - z_rect_top) * t
        y_hw = max(0.05, half_w * (1.0 - t))
        rings.append(_make_xy_ring(y_hw, zv))

    return make_loft_closed(rings, cap_start=True, cap_end=True)


def make_bayonet_helical_groove_cutout_v9(
    r_in: float,
    r_out: float,
    z_bot: float,
    z_roof_lock: float,
    helical_ramp_mm: float,
    hook_taper_deg: float,
    ang_lock_end_deg: float,
    ang_entry_start_deg: float,
    n_ang: int = 16,
) -> bmesh.types.BMesh:
    """
    构造 P02_drum_v9 顶部公唇外侧的 43° 自支撑锥面螺旋压紧旋卡槽切削体（正放打印 0 悬垂！）：
      - 在径向截面 (r, z) 中：底面位于 z_bot，内竖壁位于 r_in，顶部自 (r_in, z_r(θ))
        以严格 <= hook_taper_deg (43°) 向外上方延伸至 (r_out, z_r(θ) + (r_out-r_in)/tan(43°))；
      - 沿圆周从入槽端 ang_entry_start_deg（z_r = z_roof_lock + helical_ramp_mm）
        顺时针线性收紧至锁死端 ang_lock_end_deg（z_r = z_roof_lock），形成 0.35 mm 旋紧斜坡。
    """
    assert ang_entry_start_deg > ang_lock_end_deg
    tan_t = math.tan(math.radians(hook_taper_deg))
    dz_slope = (r_out - r_in) / tan_t
    r_ext = r_out + 1.2
    dz_ext = (r_ext - r_in) / tan_t

    rings: List[List[Tuple[float, float, float]]] = []
    for k in range(n_ang + 1):
        u = k / n_ang  # 0 = lock end, 1 = entry end
        ang = math.radians(ang_lock_end_deg + (ang_entry_start_deg - ang_lock_end_deg) * u)
        ca, sa = math.cos(ang), math.sin(ang)
        z_r = z_roof_lock + helical_ramp_mm * u
        # 5 点闭合截面（顺/逆一致放样，外端多延 1.2 mm 保证布尔彻底切透外皮）
        rz_pts = [
            (r_in, z_bot),
            (r_ext, z_bot),
            (r_ext, z_r + dz_ext),
            (r_out, z_r + dz_slope),
            (r_in, z_r),
        ]
        rings.append([(rv * ca, rv * sa, zv) for rv, zv in rz_pts])

    return make_loft_closed(rings, cap_start=True, cap_end=True)


def make_truncated_teardrop_bore_along_x(
    radius: float,
    x0: float,
    x1: float,
    cy: float,
    cz: float,
    peak_angle_deg: float = 44.0,
    flat_top_w: float = 1.35,
    arc_segs: int = 32,
) -> bmesh.types.BMesh:
    """
    构造沿 X 轴 [x0, x1] 拉伸的 44° 截顶水滴水平孔刀具（尖顶朝 +Z 打印方向，顶部保留 <=1.4 mm 微平顶
    以避免削薄顶壁，同时严格保持 <=44° 零悬垂与极微桥接）。
    """
    alpha = math.radians(peak_angle_deg)
    t_start = math.pi - alpha
    t_end = 2.0 * math.pi + alpha
    pts_yz: List[Tuple[float, float]] = []
    for k in range(arc_segs + 1):
        t = t_start + (t_end - t_start) * (k / arc_segs)
        pts_yz.append((cy + radius * math.cos(t), cz + radius * math.sin(t)))

    z_peak_rel = radius / math.sin(alpha)
    half_flat = 0.5 * flat_top_w
    z_trunc_rel = z_peak_rel - half_flat / math.tan(alpha)
    z_tan_rel = radius * math.sin(alpha)
    if z_trunc_rel > z_tan_rel + 0.08 and half_flat > 0.05:
        pts_yz.append((cy + half_flat, cz + z_trunc_rel))
        pts_yz.append((cy - half_flat, cz + z_trunc_rel))
    else:
        pts_yz.append((cy, cz + z_peak_rel))

    # 去重极近点
    clean: List[Tuple[float, float]] = []
    for p in pts_yz:
        if not clean or math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-4:
            clean.append(p)
    if len(clean) > 1 and math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) < 1e-4:
        clean.pop()

    ring0 = [(x0, y, z) for y, z in clean]
    ring1 = [(x1, y, z) for y, z in clean]
    return make_loft_closed([ring0, ring1], cap_start=True, cap_end=True)


def make_inverted_arch_conduit_along_x(
    x0: float,
    x1: float,
    width: float,
    z_top: float,
    side_h: float,
    arch_deg: float = 44.0,
    crown_w: float = 1.0,
) -> bmesh.types.BMesh:
    """
    构造沿 X 轴 [x0, x1] 拉伸的倒置 44° 尖拱内置空心暗线管刀具（供 P04 倒放打印 0 支撑直打！）：
      - 装配坐标下，顶面位于 z_top（贴床侧，上方留 2.40 mm 纯净顶壳，顶面 0 外露黑线），
        直侧壁高 side_h (3.50 mm) 至 z_knee = z_top - side_h，随后以 arch_deg (44°) 收敛至 crown_w (1.0 mm) 尖顶
        z_peak（位于倒放打印正上方 +Z_print，0° 超悬垂、1.0 mm 极微顶桥！）
    """
    hw = 0.5 * width
    hc = max(0.2, 0.5 * crown_w)
    z_knee = z_top - side_h
    z_peak = z_knee - (hw - hc) / math.tan(math.radians(arch_deg))
    yz = [
        (-hw, z_top),
        (+hw, z_top),
        (+hw, z_knee),
        (+hc, z_peak),
        (-hc, z_peak),
        (-hw, z_knee),
    ]
    ring0 = [(x0, y, z) for y, z in yz]
    ring1 = [(x1, y, z) for y, z in yz]
    return make_loft_closed([ring0, ring1], cap_start=True, cap_end=True)


def make_upward_c_slot_along_x(
    bore_r: float,
    mouth_w: float,
    x0: float,
    x1: float,
    cy: float,
    cz: float,
    z_top_surface: float,
    entry_chamfer: float = 0.35,
    max_overhang_deg: float = 44.0,
    arc_segs: int = 28,
) -> bmesh.types.BMesh:
    """
    构造沿 X 轴 [x0, x1] 拉伸、开口正朝 +Z（打印正上方）的零悬垂 C 形卡槽刀具：
      - 若圆孔在喉口处的自然悬垂角 acos(half_m / bore_r) > max_overhang_deg，
        自动在圆弧 44° 切点处接 44° 直切线平顺过渡至垂直喉口，严格保证 0.00° 超悬垂！
    """
    half_m = 0.5 * mouth_w
    assert half_m < bore_r - 0.05
    phi_nat = math.acos(half_m / bore_r)  # 距水平赤道的角 = 距竖直悬垂角
    phi_lim = math.radians(max_overhang_deg)

    pts_yz: List[Tuple[float, float]] = []
    if phi_nat <= phi_lim:
        t_start = math.pi - phi_nat
        t_end = 2.0 * math.pi + phi_nat
        for k in range(arc_segs + 1):
            t = t_start + (t_end - t_start) * (k / arc_segs)
            pts_yz.append((cy + bore_r * math.cos(t), cz + bore_r * math.sin(t)))
        z_throat = cz + bore_r * math.sin(phi_nat)
    else:
        # 下圆弧仅扫到 phi_lim (44°)，再沿 44° 切线收缩至 half_m
        t_start = math.pi - phi_lim
        t_end = 2.0 * math.pi + phi_lim
        for k in range(arc_segs + 1):
            t = t_start + (t_end - t_start) * (k / arc_segs)
            pts_yz.append((cy + bore_r * math.cos(t), cz + bore_r * math.sin(t)))
        y_t = bore_r * math.cos(phi_lim)
        z_t = bore_r * math.sin(phi_lim)
        z_throat = cz + z_t + (y_t - half_m) / math.tan(phi_lim)
        pts_yz.append((cy + half_m, z_throat))

    c_ext = max(0.2, float(entry_chamfer))
    z_chamf_start = max(z_throat + 0.05, z_top_surface - c_ext)
    z_above = z_top_surface + 2.5

    pts_yz.append((cy + half_m, z_chamf_start))
    pts_yz.append((cy + half_m + c_ext, z_top_surface))
    pts_yz.append((cy + half_m + c_ext, z_above))
    pts_yz.append((cy - half_m - c_ext, z_above))
    pts_yz.append((cy - half_m - c_ext, z_top_surface))
    pts_yz.append((cy - half_m, z_chamf_start))
    if phi_nat > phi_lim:
        pts_yz.append((cy - half_m, z_throat))

    clean: List[Tuple[float, float]] = []
    for p in pts_yz:
        if not clean or math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-4:
            clean.append(p)
    if len(clean) > 1 and math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) < 1e-4:
        clean.pop()

    ring0 = [(x0, y, z) for y, z in clean]
    ring1 = [(x1, y, z) for y, z in clean]
    return make_loft_closed([ring0, ring1], cap_start=True, cap_end=True)


def make_inverted_arch_conduit_along_x(
    x0: float,
    x1: float,
    width: float,
    z_top: float,
    side_h: float,
    arch_deg: float = 44.0,
    crown_w: float = 1.0,
) -> bmesh.types.BMesh:
    """
    构造沿 X 轴 [x0, x1] 拉伸的倒置 44° 尖拱内置空心暗线管刀具（供 P04 倒放打印 0 支撑直打！）：
      - 装配坐标下，顶面位于 z_top（贴床侧，上方留 2.40 mm 纯净顶壳，顶面 0 外露黑线），
        直侧壁高 side_h (3.50 mm) 至 z_knee = z_top - side_h，随后以 arch_deg (44°) 收敛至 crown_w (1.0 mm) 尖顶
        z_peak（位于倒放打印正上方 +Z_print，0° 超悬垂、1.0 mm 极微顶桥！）
    """
    hw = 0.5 * width
    hc = max(0.2, 0.5 * crown_w)
    z_knee = z_top - side_h
    z_peak = z_knee - (hw - hc) / math.tan(math.radians(arch_deg))
    yz = [
        (-hw, z_top),
        (+hw, z_top),
        (+hw, z_knee),
        (+hc, z_peak),
        (-hc, z_peak),
        (-hw, z_knee),
    ]
    ring0 = [(x0, y, z) for y, z in yz]
    ring1 = [(x1, y, z) for y, z in yz]
    return make_loft_closed([ring0, ring1], cap_start=True, cap_end=True)
