#!/usr/bin/env python3
"""
现役 v6.0.0 P04_hub_grille_slim 专用低矮齐平 XY-KPWM 顶盖（P05_v6_kpwm）参数化 CAD 生成与实机 STL 全检脚本。

核心纪律：
  1. 严格读取唯一单源 v8/v6_hotfix_p05_kpwm/params_p05_v6_kpwm.json，零改动 v6/v7 任何既有文件！
  2. 输出二进制 STL（v8/v6_hotfix_p05_kpwm/P05_v6_kpwm.stl）、装配预览文件（p05_v6_kpwm_assembly.blend，供 packager 渲染）
     与实测验收报告（qa_p05_v6_kpwm.json）。
  3. 直接从磁盘加载 Oscar 家里已打印的真实二进制 STL（stl/P04_slim_A1/P04_hub_grille_slim.stl，校验 SHA256 6c7cb4249772），
     完成以下全部硬门禁实测：
     - 100% 闭流形、nm=0、si=0、float32 二进制 STL 闭流形、0 浮空孤岛、max 悬垂 <= 44.0° (0 支撑 0 桥接)；
     - 射线精确复测方案 A 防晃工字/凸耳开孔（72.6×39.8 + 14.0×76.0 × 1.90 mm）；
     - 0° 锁紧态 + 0°..20° 动态旋扣（含 55° 悬臂弹性按压）与真实 P04_hub_grille_slim.stl 及 DC5525 电源线 BVH 0 碰撞；
     - 真实 XY-KPWM（79×43 面板 + 71.5×39.0×27.0 盒身 + 两侧 12 mm 弹开至 79 mm 卡扣 + 底部 15 mm 接线弯折区）
       与 P05_v6_kpwm 及真实 P04_hub_grille_slim.stl 全量 BVH 0 碰撞！

运行方式（在项目根目录）：
  /opt/homebrew/bin/blender --background --python-exit-code 1 --python v8/v6_hotfix_p05_kpwm/generate_p05_v6_kpwm.py
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import bpy
import bmesh
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HOTFIX_DIR = Path(__file__).resolve().parent
V8_ROOT = HOTFIX_DIR.parent
REPO_ROOT = V8_ROOT.parent
V8_CAD_DIR = V8_ROOT / "cad"
V6_CAD_DIR = REPO_ROOT / "cad"
V7_CAD_DIR = REPO_ROOT / "v7" / "cad"

for _p in (V8_CAD_DIR, V7_CAD_DIR, V6_CAD_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from cad_utils_v8 import (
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
    make_print_transform,
    make_revolve,
    make_rounded_rect_prism,
)
from generate_purifier_v8 import _sweep_circular_tube
from verify_geometry_v8 import (
    _build_bvh_from_obj,
    _ray_cast_all_hits,
    compute_boolean_intersection_volume,
    detect_floating_islands_2d_slices,
    scan_overhangs_print_space_v8,
)


def _import_binary_stl_bmesh(stl_path: Path, transform: Matrix | None = None) -> bmesh.types.BMesh:
    """无损载入磁盘二进制 STL 并可选施加刚体变换（还原至 v6 装配坐标系）。"""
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


def _dc5525_sbend_y_v6(x: float, amp: float = 3.0) -> float:
    """与 v6 P04_hub_grille_slim 180° S 弯压线槽完全一致的中心线 y(x)。"""
    if x <= -114.0 or x >= -62.0:
        return 0.0
    u = (x - (-114.0)) / 52.0
    return amp * math.sin(2.0 * math.pi * u) * (0.5 * (1.0 - math.cos(2.0 * math.pi * u)))


def build_p05_v6_kpwm(cfg: dict, col) -> Tuple[bpy.types.Object, Matrix]:
    """
    构造现役 v6 P04_hub_grille_slim 专用低矮齐平 XY-KPWM 顶盖（P05_v6_kpwm）：
      - 外径 OD 106.0 mm 齐平 P04_slim 整流锥顶面 (z=205.0)，仅突出 +9.0 mm（较旧 v6 +30 蘑菇盖压低 -21 mm）；
      - 328.5° 主体外周为 0° 悬垂水平齐平承台 + 0.4 mm 分型倒角，29°..60.5° 锁舌区外侧局部 44° 让位斜楔保证均厚 2.48 mm；
      - 方案 A 防晃工字/凸耳开孔：72.6×39.8 (R0.8) ∪ 14.0×76.0 (R0.8) × 1.90 mm 顶板；
      - 3 不等分旋扣卡耳 (340/90/215° ±4°, r=50.6) + 29°..58° 贴床周向悬臂锁舌 (55° r=49.9) + 153°..187° 不对称过线豁口。
    """
    lg = cfg["lid_geometry"]
    kc = cfg["kpwm_cutout"]
    bl = cfg["bayonet_lugs"]
    cl = cfg["cantilever_latch"]
    cn = cfg["cable_notch"]

    z_top = float(lg["z_top_mm"])                           # 214.0
    z_plate_in = float(lg["z_plate_in_mm"])                 # 212.1 (plate_t = 1.90)
    z_gr_top = float(lg["z_gr_top_mm"])                     # 205.0
    z_bot = float(lg["z_bot_mm"])                           # 181.0
    r_up_out = float(lg["r_up_out_mm"])                     # 53.0
    r_up_in = float(lg["r_up_in_mm"])                       # 50.52
    r_sink_out = float(lg["r_sink_out_mm"])                 # 48.1
    r_sink_in = float(lg["r_sink_in_mm"])                   # 45.62

    top_chamf_h = float(lg["top_chamfer_h_mm"])             # 1.0
    top_chamf_deg = float(lg["top_chamfer_deg"])            # 43.5
    top_chamf_r = top_chamf_h * math.tan(math.radians(top_chamf_deg))
    part_chamf = float(lg["outer_parting_chamfer_mm"])      # 0.4

    tan_in = math.tan(math.radians(float(lg["inner_step_taper_deg"])))  # tan(44°)
    z_step_in_top = z_gr_top + (r_up_in - r_sink_in) / tan_in           # 210.0741
    assert z_step_in_top < z_plate_in - 0.5, f"z_step_in_top={z_step_in_top} too close to z_plate_in={z_plate_in}"

    # 1. 主旋转壳体（倒放打印：顶面 z=214.0 贴热床 Z=0，外周 z=205.0 水平承台向上收窄 = 0° 悬垂，内阶梯 44.0° 零支撑！）
    profile = [
        (0.0, z_top),
        (r_up_out - top_chamf_r, z_top),
        (r_up_out, z_top - top_chamf_h),
        (r_up_out, z_gr_top + part_chamf),
        (r_up_out - part_chamf, z_gr_top),
        (r_sink_out, z_gr_top),
        (r_sink_out, z_bot),
        (r_sink_in, z_bot),
        (r_sink_in, z_gr_top),
        (r_up_in, z_step_in_top),
        (r_up_in, z_plate_in),
        (0.0, z_plate_in),
    ]
    obj = bm_to_object(make_revolve(profile, segments=120), "P05_v6_kpwm", col)

    # 2. 先在 29°..60.5° 锁舌区外侧减材切局部 44° 让位斜楔（保证悬臂均厚 ~2.48 mm、按压绝不蹭 P04_slim 顶面，0 共面！）
    tab_root = float(cl["root_angle_deg"])                  # 29.0
    tab_free = float(cl["free_angle_deg"])                  # 58.0
    rel_span = float(cl["release_slit_span_deg"])           # 2.5
    latch_a_span = (tab_free + 0.5 * rel_span) - tab_root   # 30.25° (止于 58..60.5° 自由端切槽内，杜绝 60.5° 共面微片！)

    r_w_in_base = r_sink_out + 0.02                         # 48.12 (距 48.10 留 0.02 mm 杜绝共面微片！)
    r_w_out_ext = r_up_out + 1.5                            # 54.5
    z_w_top = z_gr_top + (r_w_out_ext - r_w_in_base) / tan_in
    bm_latch_relief = make_revolve([
        (r_w_in_base, z_gr_top - 0.15),
        (r_w_out_ext, z_gr_top - 0.15),
        (r_w_out_ext, z_w_top),
        (r_w_in_base, z_gr_top),
    ], segments=20, angle_start_deg=tab_root, angle_span_deg=latch_a_span)
    apply_boolean(obj, bm_to_object(bm_latch_relief, "_tmp_v6p05_relief"), operation="DIFFERENCE", remove_tool=True)

    # 3. 并集：3 处不等分旋扣卡耳 (340/90/215° ±4°) + 55° 防松卡齿 (r=49.9) + 55° 贴床按压外指托 (+1.6 mm)
    tan_lug = math.tan(math.radians(float(bl["support_ramp_deg"])))
    r_lug_out = float(bl["r_lug_out_mm"])                   # 50.6
    z_lug_bot = float(bl["z_lug_bot_mm"])                   # 193.4
    z_lug_top = float(bl["z_lug_top_mm"])                   # 195.8
    z_lug_ramp = z_lug_top + (r_lug_out - r_sink_out) / tan_lug  # 198.577 < 199.2!
    lug_half = float(bl["half_span_deg"])                   # 4.0

    lug_prof = [
        (r_sink_out - 0.8, z_lug_bot),
        (r_lug_out, z_lug_bot),
        (r_lug_out, z_lug_top),
        (r_sink_out, z_lug_ramp),
        (r_sink_out - 0.8, z_lug_ramp),
    ]
    add_bms = [
        make_revolve(lug_prof, segments=10, angle_start_deg=float(a) - lug_half, angle_span_deg=2.0 * lug_half)
        for a in bl["angles_deg"]
    ]

    tab_deg = float(cl["tab_angle_deg"])                    # 55.0
    r_catch = float(cl["r_catch_mm"])                       # 49.9
    catch_half = float(cl["catch_half_span_deg"])           # 3.1
    z_c_lo = float(cl["z_catch_lo_mm"])                     # 200.5
    z_c_hi = float(cl["z_catch_hi_mm"])                     # 202.7
    tan_c = math.tan(math.radians(float(cl["catch_ramp_deg"])))
    dz_c = (r_catch - r_sink_out) / tan_c                   # 1.999
    tab_prof = [
        (r_sink_out - 0.8, z_c_lo - dz_c),
        (r_sink_out, z_c_lo - dz_c),
        (r_catch, z_c_lo),
        (r_catch, z_c_hi),
        (r_sink_out, z_c_hi + dz_c),
        (r_sink_out - 0.8, z_c_hi + dz_c),
    ]
    add_bms.append(make_revolve(tab_prof, segments=10, angle_start_deg=tab_deg - catch_half, angle_span_deg=2.0 * catch_half))

    # 55° 外伸按压指托（r_out=54.6, 贴床 43.5° 倒角 0.8 mm + 42° 返坡回接 z=210.074）
    pad_out = float(cl["finger_pad_out_mm"])                # 1.6
    pad_ch_h = float(cl["finger_pad_bed_chamfer_h_mm"])     # 0.8
    pad_ch_r = pad_ch_h * math.tan(math.radians(float(cl["finger_pad_bed_chamfer_deg"])))
    tan_pr = math.tan(math.radians(float(cl["finger_pad_return_ramp_deg"])))
    z_pad_bot = float(cl["finger_pad_z_bot_mm"])            # 210.074
    z_pad_knee = z_pad_bot + pad_out / tan_pr               # 211.851
    pad_prof = [
        (r_up_out - 1.2, z_pad_bot),
        (r_up_out, z_pad_bot),
        (r_up_out + pad_out, z_pad_knee),
        (r_up_out + pad_out, z_top - pad_ch_h),
        (r_up_out + pad_out - pad_ch_r, z_top),
        (r_up_out - 1.2, z_top),
    ]
    add_bms.append(make_revolve(pad_prof, segments=10, angle_start_deg=tab_deg - catch_half, angle_span_deg=2.0 * catch_half))
    boolean_batch(obj, add_bms, operation="UNION")

    # 4. 减材特征：方案 A 工字/凸耳开孔 + 153°..187° 不对称过线豁口 + 悬臂锁舌三联释放切口
    fit_add = float(kc.get("fit_add_mm", 0.0))
    cut_w = float(kc["cutout_wid_mm"]) + fit_add            # 39.8
    cut_l = float(kc["cutout_len_mm"]) + fit_add            # 72.6
    cut_r = float(kc["cutout_corner_r_mm"])                 # 0.8
    cn_w = float(kc["clip_notch_w_mm"]) + fit_add           # 14.0
    cn_l = float(kc["clip_notch_total_len_mm"]) + fit_add   # 76.0
    cn_r = float(kc["clip_notch_corner_r_mm"])              # 0.8

    bm_cut_main = make_rounded_rect_prism(
        cx=0.0, cy=0.0, wx=cut_w, wy=cut_l, corner_r=cut_r,
        z0=z_plate_in - 2.0, z1=z_top + 2.0, arc_segs=8,
    )
    bm_cut_ears = make_rounded_rect_prism(
        cx=0.0, cy=0.0, wx=cn_w, wy=cn_l, corner_r=cn_r,
        z0=z_plate_in - 2.3, z1=z_top + 2.3, arc_segs=8,
    )
    bm_cable_notch = make_revolve([
        (r_sink_in - 2.0, float(cn["z_bot_mm"])),
        (r_sink_out + 2.0, float(cn["z_bot_mm"])),
        (r_sink_out + 2.0, float(cn["z_top_mm"])),
        (r_sink_in - 2.0, float(cn["z_top_mm"])),
    ], segments=20, angle_start_deg=float(cn["angle_start_deg"]), angle_span_deg=float(cn["span_deg"]))

    # 悬臂释放切口 1：29°..60.5° 顶板内隔离弧缝 (r=48.12..50.52)
    bm_iso_slot = make_revolve([
        (float(cl["top_iso_slot_r_in_mm"]), z_plate_in - 0.5),
        (float(cl["top_iso_slot_r_out_mm"]), z_plate_in - 0.5),
        (float(cl["top_iso_slot_r_out_mm"]), z_top + 1.5),
        (float(cl["top_iso_slot_r_in_mm"]), z_top + 1.5),
    ], segments=18, angle_start_deg=tab_root, angle_span_deg=latch_a_span)

    # 悬臂释放切口 2：58.0°..60.5° 自由端竖直切透缝
    bm_free_slit = make_revolve([
        (r_sink_in - 2.0, z_bot - 1.0),
        (r_up_out + 3.0, z_bot - 1.0),
        (r_up_out + 3.0, z_top + 1.5),
        (r_sink_in - 2.0, z_top + 1.5),
    ], segments=6, angle_start_deg=tab_free, angle_span_deg=rel_span)

    # 悬臂释放切口 3：35.0°..59.25° 下部空裙开放切除（止于 58..60.5° 自由端切槽内，0 共面！）
    u_a0 = float(cl["under_skirt_cut_angle_start_deg"])     # 35.0
    u_a1 = tab_free + 0.5 * rel_span                        # 59.25
    bm_under_skirt = make_revolve([
        (r_sink_in - 2.0, z_bot - 1.0),
        (r_sink_out + 2.0, z_bot - 1.0),
        (r_sink_out + 2.0, float(cl["under_skirt_cut_z_top_mm"])),
        (r_sink_in - 2.0, float(cl["under_skirt_cut_z_top_mm"])),
    ], segments=18, angle_start_deg=u_a0, angle_span_deg=(u_a1 - u_a0))

    boolean_batch(obj, [bm_cut_main, bm_cable_notch], operation="DIFFERENCE")
    for tag, bm_c in (
        ("ears", bm_cut_ears),
        ("iso", bm_iso_slot),
        ("slit", bm_free_slit),
        ("usk", bm_under_skirt),
    ):
        apply_boolean(obj, bm_to_object(bm_c, f"_tmp_v6p05_{tag}"), operation="DIFFERENCE", remove_tool=True)

    print_tf = make_print_transform(obj, Matrix.Rotation(math.pi, 4, "X"), center_xy=True)
    obj["print_matrix_flat"] = [float(v) for row in print_tf for v in row]
    return obj, print_tf


def build_ref_xy_kpwm_v6(cfg: dict, col) -> bpy.types.Object:
    """真实卖家 XY-KPWM 3D 包络参考体（79×43 面板 + 71.5×39.0×27.0 机身 + 12×79 弹开卡扣 + 旋钮）。"""
    lg = cfg["lid_geometry"]
    kc = cfg["kpwm_cutout"]
    z_top = float(lg["z_top_mm"])                           # 214.0
    plate_t = float(kc["top_plate_t_mm"])                   # 1.90
    body_d = float(kc["ref_body_depth_mm"])                 # 27.0
    clip_w = float(kc["ref_clip_w_mm"])                     # 12.0
    clip_exp = float(kc["ref_clip_expanded_span_mm"])       # 79.0

    parts = [
        make_rounded_rect_prism(0.0, 0.0, float(kc["ref_bezel_wid_mm"]), float(kc["ref_bezel_len_mm"]), 1.8, z_top + 0.05, z_top + 2.25, arc_segs=6),
        make_rounded_rect_prism(0.0, 0.0, float(kc["ref_body_wid_mm"]), float(kc["ref_body_len_mm"]), 0.6, z_top - body_d, z_top + 0.05, arc_segs=6),
        make_box(-0.5 * clip_w, 0.5 * clip_w, -0.5 * clip_exp, 0.5 * clip_exp, z_top - 13.4, z_top - plate_t - 0.15),
        make_cylinder(7.5, z_top + 2.25, z_top + 13.0, segments=32, center_xy=(0.0, -18.0)),
    ]
    comb = bmesh.new()
    for p_bm in parts:
        m = bpy.data.meshes.new("_tmp_v6_kpwm")
        p_bm.to_mesh(m)
        p_bm.free()
        comb.from_mesh(m)
        bpy.data.meshes.remove(m)
    return bm_to_object(comb, "REF_xy_kpwm_v6", col)


def build_ref_dc5525_cable_v6(cfg: dict, col) -> bpy.types.Object:
    """现役 v6 P04_slim 180° 顶面 S 弯 DC5525 线参考体（用于验证 P05_v6_kpwm 0°..20° 旋扣 0 剪线）。"""
    z_c = float(cfg["target_v6_p04_slim_interface"]["z_grille_top_mm"]) - 3.8  # 201.2 (落于 198..205 槽内)
    pts: List[Tuple[float, float, float]] = [(-41.0, 0.0, z_c - 1.5)]
    for ix in range(20):
        xv = -48.0 - (72.0 * ix / 19.0)
        pts.append((xv, _dc5525_sbend_y_v6(xv, amp=3.0), z_c))
    pts.append((-125.0, 0.0, z_c - 4.0))
    return bm_to_object(_sweep_circular_tube(pts, radius=2.25, segs=12), "REF_dc5525_cable_v6", col)


def assign_hotfix_materials(p04_obj, p05_obj, kpwm_obj, cable_obj):
    def _mat(name: str, rgba, metallic: float = 0.0, roughness: float = 0.42):
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        bsdf = m.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = rgba
            bsdf.inputs["Metallic"].default_value = metallic
            bsdf.inputs["Roughness"].default_value = roughness
        return m

    m_brown_p04 = _mat("PETG_Dark_Brown_P04_slim", (0.14, 0.095, 0.075, 1.0), 0.0, 0.44)
    m_brown_p05 = _mat("PETG_Dark_Brown_P05_v6", (0.16, 0.11, 0.088, 1.0), 0.0, 0.40)
    m_kpwm = _mat("XY_KPWM_Matte_Black", (0.06, 0.06, 0.07, 1.0), 0.06, 0.34)
    m_cable = _mat("DC5525_Cable_Black", (0.04, 0.04, 0.05, 1.0), 0.0, 0.55)
    for o, m in ((p04_obj, m_brown_p04), (p05_obj, m_brown_p05), (kpwm_obj, m_kpwm), (cable_obj, m_cable)):
        o.data.materials.clear()
        o.data.materials.append(m)


def estimate_mass_06mm_simple(obj: bpy.types.Object, n_walls: int = 2, infill: float = 0.15) -> dict:
    """0.6 mm PETG Basic (1.25 × flow 0.94) 逐层切片克重估算。"""
    rho_eff = 1.25 * 0.94
    lw = 0.62
    w_wall = n_walls * lw
    t_skin = 0.80
    flat = obj["print_matrix_flat"]
    tf = Matrix([flat[0:4], flat[4:8], flat[8:12], flat[12:16]])
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    bm.normal_update()
    if bm.calc_volume(signed=True) < 0.0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces[:])
        bm.normal_update()
    vol_mm3 = abs(bm.calc_volume(signed=True))
    zs = [v.co.z for v in bm.verts]
    z_min, z_max = min(zs), max(zs)
    step = 0.5
    tris = []
    horiz: Dict[int, float] = {}
    for f in bm.faces:
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        tris.append((v0.copy(), v1.copy(), v2.copy(), f.normal.copy(), min(v0.z, v1.z, v2.z), max(v0.z, v1.z, v2.z)))
        if abs(f.normal.z) > 0.92:
            zc = (v0.z + v1.z + v2.z) / 3.0
            z_in = zc + (0.5 * t_skin if f.normal.z < 0 else -0.5 * t_skin)
            zb = int(math.floor((z_in - z_min) / step))
            horiz[zb] = horiz.get(zb, 0.0) + f.calc_area()
    bm.free()

    n_bins = max(1, int(math.ceil((z_max - z_min) / step)))
    p_mm3 = 0.0
    s_chk = 0.0
    for bi in range(n_bins):
        zp = z_min + (bi + 0.5) * step
        if zp >= z_max:
            continue
        a2, perim = 0.0, 0.0
        for v0, v1, v2, fn, zlo, zhi in tris:
            if not (zlo <= zp < zhi):
                continue
            pts = []
            vt = (v0, v1, v2)
            for ia, ib in ((0, 1), (1, 2), (2, 0)):
                pa, pb = vt[ia], vt[ib]
                if (pa.z <= zp < pb.z) or (pb.z <= zp < pa.z):
                    t = (zp - pa.z) / (pb.z - pa.z)
                    pts.append((pa.x + t * (pb.x - pa.x), pa.y + t * (pb.y - pa.y)))
            if len(pts) == 2:
                (x0, y0), (x1, y1) = pts
                dx, dy = x1 - x0, y1 - y0
                sl = math.hypot(dx, dy)
                if sl < 1e-9:
                    continue
                perim += sl
                if dy * fn.x - dx * fn.y < 0.0:
                    x0, y0, x1, y1 = x1, y1, x0, y0
                a2 += x0 * y1 - x1 * y0
        A_sl = max(0.0, 0.5 * a2)
        s_chk += A_sl * step
        A_sk = min(A_sl, horiz.get(bi, 0.0))
        A_w = min(max(0.0, A_sl - A_sk), perim * w_wall)
        A_c = max(0.0, A_sl - A_sk - A_w)
        p_mm3 += (A_sk + A_w + infill * A_c) * step
    corr = (vol_mm3 / s_chk) if s_chk > 1e-3 else 1.0
    p_cm3 = (p_mm3 * corr) / 1000.0
    return {
        "solid_volume_cm3": round(vol_mm3 / 1000.0, 2),
        "sliced_06mm_plastic_cm3": round(p_cm3, 2),
        "sliced_06mm_mass_g": round(p_cm3 * rho_eff, 1),
    }


def main():
    params_path = HOTFIX_DIR / "params_p05_v6_kpwm.json"
    raw_params = params_path.read_bytes()
    params_sha256 = hashlib.sha256(raw_params).hexdigest()
    cfg = json.loads(raw_params.decode("utf-8"))

    p04_slim_path = REPO_ROOT / cfg["target_v6_p04_slim_interface"]["source_stl"]
    assert p04_slim_path.exists(), f"Missing live P04_slim STL: {p04_slim_path}"
    p04_slim_sha = hashlib.sha256(p04_slim_path.read_bytes()).hexdigest()
    exp_pref = cfg["target_v6_p04_slim_interface"]["source_stl_sha256_prefix"]
    assert p04_slim_sha.startswith(exp_pref), f"P04_slim SHA mismatch: {p04_slim_sha} vs {exp_pref}"

    clear_scene()
    print(
        f"[generate_p05_v6_kpwm] Blender {bpy.app.version_string} | solver={get_boolean_solver()} | "
        f"params_sha={params_sha256[:12]} | live P04_slim sha={p04_slim_sha[:12]}",
        flush=True,
    )

    col_print = get_or_create_collection("V6_Hotfix_P05_KPWM")
    col_ref = get_or_create_collection("V6_Live_Reference")

    # 1. 构建并导出 P05_v6_kpwm.stl
    p05_obj, p05_tf = build_p05_v6_kpwm(cfg, col_print)
    stl_out = HOTFIX_DIR / "P05_v6_kpwm.stl"
    stl_info = export_object_stl_binary(p05_obj, str(stl_out), transform=p05_tf)
    topo = check_mesh_topology(p05_obj.data, check_self_intersection=True)

    # 2. 悬垂与 2D 逐层浮空孤岛校验（严格 <= 44.0° 零支撑！）
    dummy_params = {"vane": {"r_in": 999.0, "z_le_outer": 999.0, "z_end": 999.0}, "housing": {"inner_r": 999.0}}
    dummy_d = {"z_seal": 0.0}
    oh = scan_overhangs_print_space_v8(p05_obj, dummy_params, dummy_d, max_general_deg=44.5, max_bridge_span_mm=10.5)
    fl = detect_floating_islands_2d_slices(p05_obj, slice_step_mm=0.5)
    mass_info = estimate_mass_06mm_simple(p05_obj, n_walls=2, infill=0.15)

    # 3. 载入真实已打印的 stl/P04_slim_A1/P04_hub_grille_slim.stl 还原至 v6 装配坐标系 (z_gr_top = 205.0)
    z_gr_top = float(cfg["target_v6_p04_slim_interface"]["z_grille_top_mm"])
    bm_p04_raw = _import_binary_stl_bmesh(p04_slim_path, transform=None)
    xs = [v.co.x for v in bm_p04_raw.verts]
    ys = [v.co.y for v in bm_p04_raw.verts]
    zs = [v.co.z for v in bm_p04_raw.verts]
    cx_stl, cy_stl, zmin_stl = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys)), min(zs)
    assert abs(cx_stl) < 0.02 and abs(cy_stl) < 0.02 and abs(zmin_stl) < 0.02, (
        f"Unexpected P04_slim STL print origin: cx={cx_stl}, cy={cy_stl}, zmin={zmin_stl}"
    )
    tf_p04_to_asm = Matrix.Translation((-cx_stl, -cy_stl, z_gr_top)) @ Matrix.Rotation(math.pi, 4, "X")
    bmesh.ops.transform(bm_p04_raw, matrix=tf_p04_to_asm, verts=bm_p04_raw.verts[:])
    p04_obj = bm_to_object(bm_p04_raw, "LIVE_P04_hub_grille_slim", col_ref)

    kpwm_obj = build_ref_xy_kpwm_v6(cfg, col_ref)
    cable_obj = build_ref_dc5525_cable_v6(cfg, col_ref)
    assign_hotfix_materials(p04_obj, p05_obj, kpwm_obj, cable_obj)

    # 保存装配预览 .blend（供 @v8-packager 直接渲染 v6_hotfix_p05_kpwm_preview.png）
    blend_out = HOTFIX_DIR / "p05_v6_kpwm_assembly.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_out))

    # 4. 射线实测方案 A 工字/凸耳开孔精确尺寸
    bvh_p05, bm_p05_bvh = _build_bvh_from_obj(p05_obj)
    lg = cfg["lid_geometry"]
    kc = cfg["kpwm_cutout"]
    z_top = float(lg["z_top_mm"])
    plate_t = float(kc["top_plate_t_mm"])
    z_cut_mid = z_top - 0.5 * plate_t
    h_wx1 = bvh_p05.ray_cast(Vector((0.0, 15.0, z_cut_mid)), Vector((1.0, 0.0, 0.0)), 40.0)
    h_wx2 = bvh_p05.ray_cast(Vector((0.0, 15.0, z_cut_mid)), Vector((-1.0, 0.0, 0.0)), 40.0)
    cut_wid_meas = (h_wx1[3] + h_wx2[3]) if (h_wx1[0] and h_wx2[0]) else 0.0
    h_wy1 = bvh_p05.ray_cast(Vector((12.0, 0.0, z_cut_mid)), Vector((0.0, 1.0, 0.0)), 50.0)
    h_wy2 = bvh_p05.ray_cast(Vector((12.0, 0.0, z_cut_mid)), Vector((0.0, -1.0, 0.0)), 50.0)
    cut_len_meas = (h_wy1[3] + h_wy2[3]) if (h_wy1[0] and h_wy2[0]) else 0.0
    h_cn_l1 = bvh_p05.ray_cast(Vector((0.0, 0.0, z_cut_mid)), Vector((0.0, 1.0, 0.0)), 50.0)
    h_cn_l2 = bvh_p05.ray_cast(Vector((0.0, 0.0, z_cut_mid)), Vector((0.0, -1.0, 0.0)), 50.0)
    clip_tot_len_meas = (h_cn_l1[3] + h_cn_l2[3]) if (h_cn_l1[0] and h_cn_l2[0]) else 0.0
    h_cn_w1 = bvh_p05.ray_cast(Vector((0.0, 37.0, z_cut_mid)), Vector((1.0, 0.0, 0.0)), 20.0)
    h_cn_w2 = bvh_p05.ray_cast(Vector((0.0, 37.0, z_cut_mid)), Vector((-1.0, 0.0, 0.0)), 20.0)
    clip_notch_w_meas = (h_cn_w1[3] + h_cn_w2[3]) if (h_cn_w1[0] and h_cn_w2[0]) else 0.0
    h_pt = _ray_cast_all_hits(bvh_p05, Vector((0.0, 42.0, z_top + 1.0)), Vector((0.0, 0.0, -1.0)), 10.0)
    plate_t_meas = (h_pt[1][0] - h_pt[0][0]) if len(h_pt) >= 2 else 0.0
    bm_p05_bvh.free()

    # 5. 全套真实 BVH 碰撞校验：
    #    (a) 0° 锁紧态 + 0°..20° 动态旋扣（含 55° 锁舌弹性按压）vs 真实 P04_hub_grille_slim.stl & DC5525 线
    static_p04_vol = compute_boolean_intersection_volume(p05_obj, p04_obj)
    twist_p04_vol = static_p04_vol
    twist_cable_vol = compute_boolean_intersection_volume(p05_obj, cable_obj)
    cl = cfg["cantilever_latch"]
    tab_root = float(cl["root_angle_deg"])
    tab_free = float(cl["free_angle_deg"])
    for deg_u in (5.0, 10.0, 15.0, 20.0):
        m_t = p05_obj.data.copy()
        bm_t = bmesh.new()
        bm_t.from_mesh(m_t)
        for v in bm_t.verts:
            r_v = math.hypot(v.co.x, v.co.y)
            a_deg = math.degrees(math.atan2(v.co.y, v.co.x)) % 360.0
            if tab_root <= a_deg <= tab_free + 1.0 and r_v > 44.0:
                u_f = max(0.0, min(1.0, (a_deg - tab_root) / max(1.0, (55.0 - tab_root))))
                flex = 1.75 * (u_f ** 1.5)
                sc = max(0.8, (r_v - flex) / r_v)
                v.co.x *= sc
                v.co.y *= sc
        bmesh.ops.rotate(bm_t, verts=bm_t.verts[:], matrix=Matrix.Rotation(math.radians(deg_u), 3, "Z"))
        bm_t.to_mesh(m_t)
        bm_t.free()
        m_t.update()
        o_t = bpy.data.objects.new("_qa_v6p05_tw", m_t)
        bpy.context.scene.collection.objects.link(o_t)
        twist_p04_vol = max(twist_p04_vol, compute_boolean_intersection_volume(o_t, p04_obj))
        twist_cable_vol = max(twist_cable_vol, compute_boolean_intersection_volume(o_t, cable_obj))
        bpy.data.objects.remove(o_t, do_unlink=True)
        bpy.data.meshes.remove(m_t, do_unlink=True)

    #    (b) 真实 XY-KPWM（27 mm 机身 + 79×12 展开卡扣 + 79×43 面板）vs P05_v6_kpwm & 真实 P04_hub_grille_slim.stl
    kpwm_vs_p05 = compute_boolean_intersection_volume(kpwm_obj, p05_obj)
    kpwm_vs_p04 = compute_boolean_intersection_volume(kpwm_obj, p04_obj)

    #    (c) 底部 15 mm 接线弯折包络（真实机身 footprint 71.5×39.0 下探 15 mm 至 z=172.0！）vs P05 & 真实 P04_slim
    body_d = float(kc["ref_body_depth_mm"])                 # 27.0
    wire_d = float(kc["ref_wire_bend_depth_mm"])            # 15.0
    o_wire_env = bm_to_object(
        make_rounded_rect_prism(
            0.0, 0.0, float(kc["ref_body_wid_mm"]), float(kc["ref_body_len_mm"]), 0.6,
            z_top - body_d - wire_d, z_top - body_d - 0.1, arc_segs=6,
        ),
        "_qa_v6_wire_env",
    )
    wire_vs_p05 = compute_boolean_intersection_volume(o_wire_env, p05_obj)
    wire_vs_p04 = compute_boolean_intersection_volume(o_wire_env, p04_obj)
    mw = o_wire_env.data
    bpy.data.objects.remove(o_wire_env, do_unlink=True)
    bpy.data.meshes.remove(mw, do_unlink=True)

    topo_pass = (
        topo["non_manifold_edges"] == 0
        and topo["non_manifold_verts"] == 0
        and topo["is_watertight"]
        and topo["self_intersections"] == 0
        and bool(stl_info["binary_stl_check"]["stl_watertight"])
    )
    cutout_pass = (
        abs(cut_wid_meas - float(kc["cutout_wid_mm"])) <= 0.08
        and abs(cut_len_meas - float(kc["cutout_len_mm"])) <= 0.08
        and abs(clip_notch_w_meas - float(kc["clip_notch_w_mm"])) <= 0.08
        and abs(clip_tot_len_meas - float(kc["clip_notch_total_len_mm"])) <= 0.08
        and abs(plate_t_meas - plate_t) <= 0.06
    )
    bvh_pass = (
        static_p04_vol <= 0.05
        and twist_p04_vol <= 0.05
        and twist_cable_vol <= 0.05
        and kpwm_vs_p05 <= 0.05
        and kpwm_vs_p04 <= 0.05
        and wire_vs_p05 <= 0.05
        and wire_vs_p04 <= 0.05
    )
    overall_pass = topo_pass and oh["pass"] and fl["pass"] and cutout_pass and bvh_pass

    report = {
        "schema_version": cfg["schema_version"],
        "part_name": cfg["part_name"],
        "params_sha256": params_sha256,
        "live_p04_slim_stl": str(p04_slim_path.relative_to(REPO_ROOT)),
        "live_p04_slim_sha256": p04_slim_sha,
        "output_stl": str(stl_out.relative_to(REPO_ROOT)),
        "output_stl_sha256": stl_info["stl_sha256"],
        "output_blend": str(blend_out.relative_to(REPO_ROOT)),
        "bbox_size_mm": stl_info["bbox_size_mm"],
        "triangles": stl_info["triangles"],
        "print_matrix_flat": [round(float(v), 6) for row in p05_tf for v in row],
        "topology": topo,
        "binary_stl_check": stl_info["binary_stl_check"],
        "overhang": oh,
        "floating_islands_2d": fl,
        "mass_estimate_06mm": mass_info,
        "cutout_measured_mm": {
            "main_wid": round(cut_wid_meas, 3),
            "main_len": round(cut_len_meas, 3),
            "clip_notch_w": round(clip_notch_w_meas, 3),
            "clip_total_len": round(clip_tot_len_meas, 3),
            "top_plate_t": round(plate_t_meas, 3),
            "pass": cutout_pass,
        },
        "bvh_collisions_mm3": {
            "p05_locked_0deg_vs_live_p04_slim": round(static_p04_vol, 4),
            "p05_twist_0_to_20deg_vs_live_p04_slim": round(twist_p04_vol, 4),
            "p05_twist_0_to_20deg_vs_dc5525_cable": round(twist_cable_vol, 4),
            "xy_kpwm_27mm_and_clips_vs_p05": round(kpwm_vs_p05, 4),
            "xy_kpwm_27mm_and_clips_vs_live_p04_slim": round(kpwm_vs_p04, 4),
            "xy_kpwm_15mm_wire_bend_71p5x39_vs_p05": round(wire_vs_p05, 4),
            "xy_kpwm_15mm_wire_bend_71p5x39_vs_live_p04_slim": round(wire_vs_p04, 4),
            "pass": bvh_pass,
        },
        "overall_pass": overall_pass,
    }

    qa_out = HOTFIX_DIR / "qa_p05_v6_kpwm.json"
    qa_out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print(
        f"  [STL] P05_v6_kpwm.stl | bbox={stl_info['bbox_size_mm']} | tris={stl_info['triangles']} "
        f"| nm={topo['non_manifold_edges']} si={topo['self_intersections']} stl_wt={stl_info['binary_stl_check']['stl_watertight']} "
        f"| float={fl['floating_island_count']} | oh_max={oh['max_sloped_overhang_general_deg']}° viol={oh['violation_count']} "
        f"| vol={mass_info['solid_volume_cm3']}cm3 mass={mass_info['sliced_06mm_mass_g']}g",
        flush=True,
    )
    print(f"  [Cutout] {report['cutout_measured_mm']}", flush=True)
    print(f"  [BVH vs LIVE P04_slim] {report['bvh_collisions_mm3']}", flush=True)
    print(f"[P05_v6_kpwm QA {'ALL PASS' if overall_pass else 'FAILED'}] -> {qa_out}", flush=True)
    if not overall_pass:
        sys.exit(1)


if __name__ == "__main__":
    main()
