"""
参数化空气净化器 CAD 基础几何库（Blender bpy / bmesh 解析构造引擎）。

核心设计原则：
1. 所有子体均由解析式封闭 2-流形 bmesh 构造（旋转体、放样体、棱柱、斜齿、翼型扫掠、44° 自支撑锥顶盲孔）。
2. 布尔运算优先使用 Blender 5.x 原生 MANIFOLD 求解器（回退 EXACT），所有运算体刻意保持非共面重叠/贯通，
   每次布尔后立即校验非流形与体积，杜绝脏布尔与自相交。
3. 严守单位 = mm（Blender 场景缩放 0.001 m/unit 或直接 1 Blender unit = 1 mm，STL 导出 scale=1.0）。
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import struct
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import bpy
import bmesh
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree


# =============================================================================
# 参数读取、哈希与整机基准尺寸推算
# =============================================================================

def load_params(params_path: str, filter_h_override: Optional[float] = None) -> Tuple[dict, str]:
    """读取 config/params.json 并计算原始文件 SHA256；可选覆盖 filter.h。"""
    raw = Path(params_path).read_bytes()
    sha256 = hashlib.sha256(raw).hexdigest()
    params = json.loads(raw.decode("utf-8"))
    if filter_h_override is not None:
        params["filter"]["h"] = float(filter_h_override)
    return params, sha256


def compute_assembly_datums(params: dict) -> dict:
    """
    基于唯一单源 params.json 推算整机装配坐标系（Z=0 为 P02 顶面 / 机腔底面）。
    所有零件共用此推算结果，确保尺寸链零误差闭合。
    """
    flt = params["filter"]
    seal = params["seal"]
    hs = params["housing"]
    pb = params["posts_and_bayonet"]
    fan = params["fan"]
    noz = params["nozzle"]
    ch = params["chamber"]
    vn = params["vane"]
    fg = params["fairing_and_grille"]
    eb = params["electronics_bay"]
    hw = params["hardware"]

    # 1. 集流器出口与 P02 底密封面 Z 坐标
    nozzle_d_exit_od = fan["lip_id"] - 2.0 * noz["gap_r"]
    nozzle_d_exit_id = nozzle_d_exit_od - 2.0 * noz["wall"]
    z_nozzle_top = ch["impeller_lip_z"] + noz["overlap_z"]
    min_plate_t = max(noz["p02_plate_t"], hw["m3_insert_len"] + 3.3)
    z_seal = min(-min_plate_t, z_nozzle_top - noz["axial_len"])
    p02_total_h = z_nozzle_top - z_seal

    # 2. 滤芯与底座 P01 / 脚垫 P07 Z 坐标
    filter_compressed_h = flt["h"] - seal["compress_mm"]
    z_filter_top = z_seal
    z_filter_bot = z_filter_top - filter_compressed_h
    z_p01_bot = z_filter_bot - pb["base_seat_z"]
    z_p01_top = z_p01_bot + pb["base_h"]
    foot_recess_depth = 3.0
    z_p07_bot = z_p01_bot + foot_recess_depth - hw["foot_h"]

    # 3. 机壳 P03 与导叶 Z 坐标
    z_p03_bot = 0.0
    z_p03_top = vn["z_end"] + 5.0  # 128 + 5 = 133.0 mm

    # 4. P04（整流锥 + 深格栅 + 电机吊管）Z 坐标
    z_motor_face = ch["motor_flange_z"]  # 76.5 mm
    z_fairing_bot = vn["z_end"] + 2.0    # 130.0 mm（与 P03 导叶内环顶留 2.0 mm 轴向间隙）
    z_grille_bot = z_fairing_bot + fg["fairing_h"]  # 180.0 mm
    z_grille_top = z_grille_bot + fg["grille_depth"]  # 205.0 mm
    p04_total_h = z_grille_top - z_motor_face

    # 5. 电控仓双件开盖式 P05a_pod_base + P05b_pod_lid、托盘 P10 与旋钮 P05c Z 坐标（v5.2.0 彻底根治瓶中船）
    z_p05_top = z_grille_top + eb["protrude"]  # 205 + 51 = 256.0 mm
    z_p05_bot = z_grille_top - eb["sink"]      # 205 - 25 = 180.0 mm（与 P04 内漏斗顶 179.0 留 1.0 mm 轴向间隙）
    p05a_floor_t = float(eb.get("floor_t", 2.8))
    z_p05a_floor_top = z_p05_bot + p05a_floor_t  # 182.8 mm（2.8 mm 实心底板防零件掉落电机！）
    z_p05a_top = z_p05_top - 3.2                 # 252.8 mm（P05a 顶口 100% 敞口分型面）
    z_p10_bot = 218.0                            # P05a 4 根 r=50 热熔板柱顶面（下层净高 218.0 - 182.8 = 35.2 mm！）
    z_p10_top = 220.0                            # P10 厚 2.0 mm（上层净高 252.8 - 220.0 = 32.8 mm！）
    z_knob_bot = z_p05_top + 1.0                 # 257.0 mm
    z_knob_top = z_knob_bot + eb["knob_h"]       # 275.0 mm

    # 6. P06 卡口座（v5 增高至 28.0 mm 容纳真双 M6 螺母）与 P08 互锁支架 Z 坐标
    p06_h = float(pb.get("p06_h", 28.0))
    z_p06_top = z_seal
    z_p06_bot = z_seal - p06_h

    p08_h = 16.0
    z_p08_top = z_seal
    z_p08_bot = z_seal - p08_h

    # 7. M6 通丝杆裁切长度推算（v5 P0-4：h=293 完美适配成品 M6×300 mm 免锯直装，两端均留 ≥1.2 mm 余量！）
    p06_ceil_z = z_seal - 4.0
    rod_max_room = p06_ceil_z - z_p01_bot
    rod_stock_293 = float(pb["rod_stock_len"])
    rod_stock_310 = float(pb.get("rod_stock_len_h310", 400.0))
    if abs(flt["h"] - 293.0) < 1.0 and rod_max_room >= rod_stock_293 + 2.4:
        rod_installed_len = rod_stock_293
        rod_end_margin = 0.5 * (rod_max_room - rod_installed_len)
        z_rod_bot = z_p01_bot + rod_end_margin
        z_rod_top_nominal = z_rod_bot + rod_installed_len
        rod_cut_min = int(math.floor(rod_installed_len - 1.0))
        rod_cut_recommended = int(round(rod_installed_len))
        rod_cut_max_stock = rod_stock_293
    else:
        rod_end_margin = 1.21
        rod_installed_len = round(rod_max_room - 2.0 * rod_end_margin, 2)
        z_rod_bot = z_p01_bot + 0.5 * (rod_max_room - rod_installed_len)
        z_rod_top_nominal = z_rod_bot + rod_installed_len
        rod_cut_min = int(math.floor(rod_installed_len - 1.0))
        rod_cut_recommended = int(round(rod_installed_len))
        rod_cut_max_stock = rod_stock_310
    rod_bot_margin = z_rod_bot - z_p01_bot
    rod_top_margin = p06_ceil_z - z_rod_top_nominal

    # 8. 螺栓、立柱、走线与卡口角度布局（统一单源，避免一切角向碰撞）
    # v5：法兰 8×M3 分布圆从 params.json 读取 PCD 232 (r=116.0)，外壁 ≥ 4.9 mm 防热熔鼓包
    flange_bolt_pcd_eff = float(hs["flange_bolt_pcd"])
    post_angles_deg = [0.0, 120.0, 240.0]
    foot_angles_deg = [60.0, 180.0, 300.0]
    flange_bolt_angles_deg = [22.5 + k * (360.0 / hs["flange_bolts_n"]) for k in range(hs["flange_bolts_n"])]
    gx16_angle_deg = 180.0          # 后置外装双孔法兰式 GX16-2F / XT60E-M 与 8×10 空心走线辐条
    p08_angle_deg = 180.0           # 互锁微动开关同处后置 180°，走线最短直上
    wire_channel_angle_deg = 168.5  # v5.2：避让 GX16 外装法兰右 M3 热熔孔 (y=+12.5) 与平面边界 (y=+18.5)，同时距 157.5° 法兰螺栓 22.3 mm！
    # P06 卡口座锁紧位对齐 θ_post = 0°/120°/240°（钥匙孔在 -20°，安装孔 r=108.5、θ=-31.0° 与 +8.0°，
    # 完整避让加高后的 ≥15 mm 螺母腔、Ø6.2 沉头窝与 r=116 法兰螺栓）
    p06_mount_offsets_deg = (-31.0, 8.0)
    p06_mount_r = 108.5

    return {
        "nozzle_d_exit_od": nozzle_d_exit_od,
        "nozzle_d_exit_id": nozzle_d_exit_id,
        "z_nozzle_top": z_nozzle_top,
        "z_seal": z_seal,
        "p02_total_h": p02_total_h,
        "filter_compressed_h": filter_compressed_h,
        "z_filter_top": z_filter_top,
        "z_filter_bot": z_filter_bot,
        "z_p01_bot": z_p01_bot,
        "z_p01_top": z_p01_top,
        "foot_recess_depth": foot_recess_depth,
        "z_p07_bot": z_p07_bot,
        "z_p03_bot": z_p03_bot,
        "z_p03_top": z_p03_top,
        "z_motor_face": z_motor_face,
        "z_fairing_bot": z_fairing_bot,
        "z_grille_bot": z_grille_bot,
        "z_grille_top": z_grille_top,
        "p04_total_h": p04_total_h,
        "z_p05_top": z_p05_top,
        "z_p05_bot": z_p05_bot,
        "z_p05a_top": z_p05a_top,
        "z_p05a_floor_top": z_p05a_floor_top,
        "p05a_floor_t": p05a_floor_t,
        "z_p10_top": z_p10_top,
        "z_p10_bot": z_p10_bot,
        "z_knob_bot": z_knob_bot,
        "z_knob_top": z_knob_top,
        "p06_h": p06_h,
        "z_p06_top": z_p06_top,
        "z_p06_bot": z_p06_bot,
        "p08_h": p08_h,
        "z_p08_top": z_p08_top,
        "z_p08_bot": z_p08_bot,
        "z_rod_bot": z_rod_bot,
        "z_rod_top_nominal": z_rod_top_nominal,
        "rod_max_room_mm": rod_max_room,
        "rod_bot_margin_mm": rod_bot_margin,
        "rod_top_margin_mm": rod_top_margin,
        "rod_installed_len": rod_installed_len,
        "rod_cut_min": rod_cut_min,
        "rod_cut_recommended": rod_cut_recommended,
        "rod_cut_max_stock": rod_cut_max_stock,
        "total_height_to_p05": z_p05_top - z_p07_bot,
        "total_height_to_knob": z_knob_top - z_p07_bot,
        "flange_bolt_pcd_eff": flange_bolt_pcd_eff,
        "flange_bolt_r": flange_bolt_pcd_eff * 0.5,  # 116.0 mm
        "post_angles_deg": post_angles_deg,
        "foot_angles_deg": foot_angles_deg,
        "flange_bolt_angles_deg": flange_bolt_angles_deg,
        "gx16_angle_deg": gx16_angle_deg,
        "gx16_z_center": z_grille_top - 13.4,  # 191.6 mm（顶部留 1.4 mm 贴床盖板，背后挖深 ≥24.5 mm 线腔！）
        "gx16_flange_bolt_y": 12.5,            # 外装双孔法兰 M3 热熔孔距 25.0 mm（匹配 GX16-2F / XT60E-M）
        "p08_angle_deg": p08_angle_deg,
        "wire_channel_angle_deg": wire_channel_angle_deg,
        "p06_mount_offsets_deg": p06_mount_offsets_deg,
        "p06_mount_r": p06_mount_r,
        # v5.2 P1-1：P02/P03/P04 止口整体向内移 1.05 mm，使 r=116.0 的 16 颗 M3 热熔孔 (r_in=114.0) 距止口壁实厚 ≥ 2.65 mm！
        "spigot_p02_r_in": 109.10,
        "spigot_p02_r_out": 111.00,
        "spigot_p02_h": 1.75,
        "spigot_p03_bot_groove_r_in": 108.75,
        "spigot_p03_bot_groove_r_out": 111.35,
        "spigot_p03_bot_groove_h": 2.4,
        # P1-3：P03/P04 PETG 对 PETG 硬接触止口 + 止口根部 1.5×1.5 mm 硅胶密封槽
        "spigot_p03_top_r_in": 109.25,
        "spigot_p03_top_r_out": 110.95,
        "spigot_p03_top_h": 2.15,
        "spigot_p04_groove_r_in": 108.90,
        "spigot_p04_groove_r_out": 111.30,
        "spigot_p04_groove_h": 2.8,
        "silicone_groove_r_in": 107.25,
        "silicone_groove_r_out": 108.75,
        "silicone_groove_depth": 1.5,
        # P04 格栅内孔与 P05a 下沉桶配合（径向 0.7 mm 间隙）及 4×M3×10 锁紧耳 / P10 板柱 / P05b 顶盖螺孔布局
        "p04_pod_bore_r": 48.5,
        "p05_sink_r": float(eb.get("d_sink_od", 95.6)) * 0.5,  # 47.8
        "p05_lock_r": 63.5,
        "p05_lock_angles_deg": [60.0, 120.0, 240.0, 300.0],
        "p05_standoff_r": float(eb.get("standoff_r", 50.0)),   # 50.0 mm
        "p05_standoff_angles_deg": [30.0, 150.0, 210.0, 330.0],
        "p05_lid_bolt_r": 55.2,
        "p05_lid_bolt_angles_deg": [45.0, 135.0, 225.0, 315.0],
        "p10_r": float(eb.get("p10_tray_od", 116.0)) * 0.5,    # 58.0 mm (Ø116.0)
        # P02 底部本质安全钢网/护栅止口台阶（严格 r <= 65.5，100% 不碰 r=66..92 海绵密封面）
        "p02_guard_recess_r": float(noz.get("intake_guard_recess_d", 131.0)) * 0.5,  # 65.5
        "p02_guard_recess_h": float(noz.get("intake_guard_recess_h", 3.2)),          # 3.2
        "p02_guard_retainer_t": float(noz.get("intake_guard_retainer_t", 1.4)),      # 1.4 (净夹缝 1.80 mm!)
        "p02_guard_bolt_r": 61.0,
        "p02_guard_bolt_angles_deg": [60.0, 180.0, 300.0],
        # P09 45° 燕尾滑插槽单源参数（P03 / P04 / P09 共用，严保 0.18 mm 单边滑配与 r<=123.0 平齐）
        "p09_slot_x_in": 121.30,
        "p09_slot_x_out": 123.00,
        "p09_slot_hw_in": 4.05,
        "p09_slot_hw_out": 2.35,
        "p09_slide_clear": 0.18,
    }


# =============================================================================
# Blender 场景与对象辅助函数
# =============================================================================

def clear_scene():
    """清空 Blender 当前场景数据，防止残留对象占用内存。"""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 0.001  # 1 Blender unit = 1 mm
    scene.unit_settings.length_unit = "MILLIMETERS"


def get_or_create_collection(name: str, parent=None):
    """获取或创建指定名称的集合。"""
    if name in bpy.data.collections:
        return bpy.data.collections[name]
    col = bpy.data.collections.new(name)
    if parent is None:
        bpy.context.scene.collection.children.link(col)
    else:
        parent.children.link(col)
    return col


def bm_to_object(bm: bmesh.types.BMesh, name: str, collection=None) -> bpy.types.Object:
    """将 bmesh 转为网格对象并确保外法线一致、无孤立点边。"""
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    if collection is not None:
        collection.objects.link(obj)
    else:
        bpy.context.scene.collection.objects.link(obj)
    return obj


def _detect_boolean_solver() -> str:
    """自动检测 Blender 5.x 支持的最佳布尔求解器（优先 MANIFOLD，回退 EXACT）。"""
    tmp_mesh = bpy.data.meshes.new("_probe_mesh")
    tmp_obj = bpy.data.objects.new("_probe_obj", tmp_mesh)
    mod = tmp_obj.modifiers.new("_probe_bool", "BOOLEAN")
    solvers = [item.identifier for item in mod.bl_rna.properties["solver"].enum_items]
    bpy.data.objects.remove(tmp_obj, do_unlink=True)
    bpy.data.meshes.remove(tmp_mesh, do_unlink=True)
    if "MANIFOLD" in solvers:
        return "MANIFOLD"
    if "EXACT" in solvers:
        return "EXACT"
    return solvers[0]


_CACHED_SOLVER: Optional[str] = None


def get_boolean_solver() -> str:
    global _CACHED_SOLVER
    if _CACHED_SOLVER is None:
        _CACHED_SOLVER = _detect_boolean_solver()
    return _CACHED_SOLVER


def apply_boolean(
    target_obj: bpy.types.Object,
    tool_obj: bpy.types.Object,
    operation: str = "DIFFERENCE",
    remove_tool: bool = True,
    solver: Optional[str] = None,
) -> bpy.types.Object:
    """
    在 target_obj 上对 tool_obj 执行布尔运算（UNION / DIFFERENCE / INTERSECT），
    通过 depsgraph 评估获取干净网格并写回 target_obj，随后清理 tool_obj 避免内存残留。
    """
    mod = target_obj.modifiers.new(name="BoolOp", type="BOOLEAN")
    mod.operation = operation
    mod.object = tool_obj
    mod.solver = solver or get_boolean_solver()
    if hasattr(mod, "use_self"):
        mod.use_self = False
    if hasattr(mod, "use_hole_tolerant"):
        mod.use_hole_tolerant = True

    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = target_obj.evaluated_get(depsgraph)
    new_mesh = bpy.data.meshes.new_from_object(eval_obj)

    # MANIFOLD 求解器输出已具精确法线与流形拓扑，禁止盲目 recalc_face_normals（会翻转内部空腔壳法线）；
    # 仅在非 MANIFOLD 求解器下做轻度清理
    if mod.solver != "MANIFOLD":
        bm = bmesh.new()
        bm.from_mesh(new_mesh)
        bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-5)
        bmesh.ops.dissolve_degenerate(bm, dist=1e-5, edges=bm.edges[:])
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        bm.to_mesh(new_mesh)
        bm.free()
    new_mesh.update()

    old_mesh = target_obj.data
    target_obj.modifiers.remove(mod)
    target_obj.data = new_mesh
    if old_mesh.users == 0:
        bpy.data.meshes.remove(old_mesh)

    if remove_tool:
        t_mesh = tool_obj.data
        bpy.data.objects.remove(tool_obj, do_unlink=True)
        if t_mesh and t_mesh.users == 0:
            bpy.data.meshes.remove(t_mesh)

    return target_obj


def boolean_batch(
    target_obj: bpy.types.Object,
    tool_bms: Sequence[bmesh.types.BMesh],
    operation: str = "DIFFERENCE",
    solver: Optional[str] = None,
) -> bpy.types.Object:
    """
    将多个互不相交（或同类型）的 tool bmesh 合并为单个工具对象后一次性执行布尔，
    显著提速且减少多次布尔导致的碎片边。
    注意：仅在各 tool_bm 彼此互不重叠时合并；若工具间有重叠则应逐个执行。
    """
    if not tool_bms:
        return target_obj
    combined = bmesh.new()
    for tbm in tool_bms:
        tmp_mesh = bpy.data.meshes.new("_tmp_batch")
        bmesh.ops.recalc_face_normals(tbm, faces=tbm.faces[:])
        tbm.to_mesh(tmp_mesh)
        tbm.free()
        combined.from_mesh(tmp_mesh)
        bpy.data.meshes.remove(tmp_mesh)
    tool_obj = bm_to_object(combined, "_tmp_bool_tool")
    return apply_boolean(target_obj, tool_obj, operation=operation, remove_tool=True, solver=solver)


# =============================================================================
# 解析式封闭 2-流形 BMesh 构造原语（100% 封闭、无自相交）
# =============================================================================

def make_revolve(
    profile: Sequence[Tuple[float, float]],
    segments: int = 96,
    angle_start_deg: float = 0.0,
    angle_span_deg: float = 360.0,
) -> bmesh.types.BMesh:
    """
    由 2D 闭合截面 [(r0, z0), (r1, z1), ...] 绕 Z 轴解析旋转生成严格 2-流形封闭实体。
    - 支持完整 360° 旋转（自动首尾闭环，支持 r == 0 轴心极点合并，无退化零长边）
    - 也支持局部扇形旋转（0 < angle_span_deg < 360，自动封堵起止端盖！）
    """
    pts = [(float(r), float(z)) for r, z in profile]
    # 去除连续重复点
    clean_pts: List[Tuple[float, float]] = []
    for p in pts:
        if not clean_pts or math.hypot(p[0] - clean_pts[-1][0], p[1] - clean_pts[-1][1]) > 1e-6:
            clean_pts.append(p)
    if len(clean_pts) > 1 and math.hypot(clean_pts[0][0] - clean_pts[-1][0], clean_pts[0][1] - clean_pts[-1][1]) < 1e-6:
        clean_pts.pop()
    m = len(clean_pts)
    assert m >= 3, "截面点数必须 ≥ 3"

    # 确保截面在 (r, z) 平面内为逆时针，从而旋转后法线朝外
    area2 = 0.0
    for i in range(m):
        r0, z0 = clean_pts[i]
        r1, z1 = clean_pts[(i + 1) % m]
        area2 += r0 * z1 - r1 * z0
    if area2 < 0:
        clean_pts.reverse()

    bm = bmesh.new()
    full_circle = abs(angle_span_deg - 360.0) < 1e-6
    n_rings = segments if full_circle else segments + 1

    # 预建轴心极点（r <= 1e-6 时全环共享单顶点，彻底避免极点退化四边形与非流形边）
    pole_verts: Dict[int, bmesh.types.BMVert] = {}
    for j, (r, z) in enumerate(clean_pts):
        if r <= 1e-6:
            pole_verts[j] = bm.verts.new((0.0, 0.0, z))

    rings: List[List[bmesh.types.BMVert]] = []
    for i in range(n_rings):
        ang = math.radians(angle_start_deg + angle_span_deg * (i / segments))
        ca, sa = math.cos(ang), math.sin(ang)
        ring: List[bmesh.types.BMVert] = []
        for j, (r, z) in enumerate(clean_pts):
            if j in pole_verts:
                ring.append(pole_verts[j])
            else:
                ring.append(bm.verts.new((r * ca, r * sa, z)))
        rings.append(ring)

    # 连侧面
    n_steps = segments
    for i in range(n_steps):
        rA = rings[i]
        rB = rings[(i + 1) % n_rings]
        for j in range(m):
            jn = (j + 1) % m
            v0, v1, v2, v3 = rA[j], rA[jn], rB[jn], rB[j]
            # 去重极点形成三角形或四边形
            uniq = []
            for v in (v0, v1, v2, v3):
                if v not in uniq:
                    uniq.append(v)
            if len(uniq) >= 3:
                try:
                    bm.faces.new(uniq)
                except ValueError:
                    pass

    # 若非整圆，封堵起止两个端面（注意不能在含极点时出现重复点）
    if not full_circle:
        start_verts = []
        for v in rings[0]:
            if v not in start_verts:
                start_verts.append(v)
        end_verts = []
        for v in rings[-1]:
            if v not in end_verts:
                end_verts.append(v)
        if len(start_verts) >= 3:
            f_start = bm.faces.new(list(reversed(start_verts)))
            bmesh.ops.triangulate(bm, faces=[f_start])
        if len(end_verts) >= 3:
            f_end = bm.faces.new(end_verts)
            bmesh.ops.triangulate(bm, faces=[f_end])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def make_cylinder(
    radius: float,
    z0: float,
    z1: float,
    segments: int = 48,
    center_xy: Tuple[float, float] = (0.0, 0.0),
) -> bmesh.types.BMesh:
    """创建封闭圆柱体（支持任意 XY 偏心）。"""
    assert z1 > z0 and radius > 0
    bm = make_revolve([(0.0, z0), (radius, z0), (radius, z1), (0.0, z1)], segments=segments)
    if center_xy != (0.0, 0.0):
        bmesh.ops.translate(bm, verts=bm.verts[:], vec=(center_xy[0], center_xy[1], 0.0))
    return bm


def make_cylinder_with_cone_cap(
    radius: float,
    z_open: float,
    z_cyl_end: float,
    cone_dir: int = 1,
    cone_angle_deg: float = 44.0,
    segments: int = 36,
    center_xy: Tuple[float, float] = (0.0, 0.0),
) -> bmesh.types.BMesh:
    """
    创建带 44° 自支撑圆锥顶的盲孔刀具实体（用于热熔螺母盲孔、M6 螺母窝等，消除平顶悬垂！）。
    - cone_dir = +1：圆锥朝 +Z 收缩（适合盲孔向上开、底面贴床的零件，如 P02 底面热熔孔）
    - cone_dir = -1：圆锥朝 -Z 收缩（适合盲孔向下开、倒放打印的零件）
    """
    cone_h = radius / math.tan(math.radians(cone_angle_deg))
    if cone_dir > 0:
        assert z_cyl_end > z_open
        profile = [
            (0.0, z_open),
            (radius, z_open),
            (radius, z_cyl_end),
            (0.0, z_cyl_end + cone_h),
        ]
    else:
        assert z_open > z_cyl_end
        profile = [
            (0.0, z_cyl_end - cone_h),
            (radius, z_cyl_end),
            (radius, z_open),
            (0.0, z_open),
        ]
    bm = make_revolve(profile, segments=segments)
    if center_xy != (0.0, 0.0):
        bmesh.ops.translate(bm, verts=bm.verts[:], vec=(center_xy[0], center_xy[1], 0.0))
    return bm


def make_hex_prism_with_cone_cap(
    af: float,
    z0: float,
    z1: float,
    cone_top_radius: float = 0.0,
    cone_angle_deg: float = 44.0,
    center_xy: Tuple[float, float] = (0.0, 0.0),
    rot_z_deg: float = 0.0,
) -> bmesh.types.BMesh:
    """
    创建带 44° 自支撑六棱锥顶的六角螺母窝刀具（对边距离 af，底 z0 到直段顶 z1，再按 44° 收缩到 cone_top_radius）。
    """
    r_circ = af / math.sqrt(3.0)
    cone_h = max(0.0, (r_circ - cone_top_radius) / math.tan(math.radians(cone_angle_deg)))
    bm = bmesh.new()
    v_bot_center = bm.verts.new((0.0, 0.0, z0))
    ring0 = []
    ring1 = []
    ring2 = []
    for k in range(6):
        ang = math.radians(rot_z_deg + k * 60.0)
        ca, sa = math.cos(ang), math.sin(ang)
        ring0.append(bm.verts.new((r_circ * ca, r_circ * sa, z0)))
        ring1.append(bm.verts.new((r_circ * ca, r_circ * sa, z1)))
        if cone_top_radius > 1e-5:
            ring2.append(bm.verts.new((cone_top_radius * ca, cone_top_radius * sa, z1 + cone_h)))
    v_top_center = bm.verts.new((0.0, 0.0, z1 + cone_h))

    for k in range(6):
        kn = (k + 1) % 6
        bm.faces.new([v_bot_center, ring0[kn], ring0[k]])
        bm.faces.new([ring0[k], ring0[kn], ring1[kn], ring1[k]])
        if cone_top_radius > 1e-5:
            bm.faces.new([ring1[k], ring1[kn], ring2[kn], ring2[k]])
            bm.faces.new([v_top_center, ring2[k], ring2[kn]])
        else:
            bm.faces.new([ring1[k], ring1[kn], v_top_center])

    if center_xy != (0.0, 0.0):
        bmesh.ops.translate(bm, verts=bm.verts[:], vec=(center_xy[0], center_xy[1], 0.0))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def make_box(
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
) -> bmesh.types.BMesh:
    """创建轴对齐长方体。"""
    bm = bmesh.new()
    verts = [
        bm.verts.new((x0, y0, z0)),
        bm.verts.new((x1, y0, z0)),
        bm.verts.new((x1, y1, z0)),
        bm.verts.new((x0, y1, z0)),
        bm.verts.new((x0, y0, z1)),
        bm.verts.new((x1, y0, z1)),
        bm.verts.new((x1, y1, z1)),
        bm.verts.new((x0, y1, z1)),
    ]
    faces = [
        (0, 3, 2, 1),
        (4, 5, 6, 7),
        (0, 1, 5, 4),
        (1, 2, 6, 5),
        (2, 3, 7, 6),
        (3, 0, 4, 7),
    ]
    for f in faces:
        bm.faces.new([verts[i] for i in f])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def make_prism_from_polygon_xy(
    poly_xy: Sequence[Tuple[float, float]],
    z0: float,
    z1: float,
) -> bmesh.types.BMesh:
    """将简单 2D 多边形沿 Z 轴拉伸为封闭棱柱（顶底面自动三角化防非凸退化）。"""
    assert z1 > z0 and len(poly_xy) >= 3
    pts = list(poly_xy)
    area2 = sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))
    if area2 < 0:
        pts.reverse()

    bm = bmesh.new()
    bot = [bm.verts.new((x, y, z0)) for x, y in pts]
    top = [bm.verts.new((x, y, z1)) for x, y in pts]
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([bot[i], bot[j], top[j], top[i]])
    f_bot = bm.faces.new(list(reversed(bot)))
    f_top = bm.faces.new(top)
    bmesh.ops.triangulate(bm, faces=[f_bot, f_top])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def make_slot_prism(
    p0_xy: Tuple[float, float],
    p1_xy: Tuple[float, float],
    width: float,
    z0: float,
    z1: float,
    arc_segs: int = 12,
) -> bmesh.types.BMesh:
    """创建腰形（跑道形）拉伸棱柱（用于电机板 4×M4 腰形孔与垫片沉槽）。"""
    r = width * 0.5
    dx = p1_xy[0] - p0_xy[0]
    dy = p1_xy[1] - p0_xy[1]
    base_ang = math.atan2(dy, dx)
    pts: List[Tuple[float, float]] = []
    # p1 半圆
    for k in range(arc_segs + 1):
        a = base_ang - math.pi * 0.5 + math.pi * (k / arc_segs)
        pts.append((p1_xy[0] + r * math.cos(a), p1_xy[1] + r * math.sin(a)))
    # p0 半圆
    for k in range(arc_segs + 1):
        a = base_ang + math.pi * 0.5 + math.pi * (k / arc_segs)
        pts.append((p0_xy[0] + r * math.cos(a), p0_xy[1] + r * math.sin(a)))
    return make_prism_from_polygon_xy(pts, z0, z1)


def make_teardrop_horizontal_hole(
    radius: float,
    length: float,
    peak_dir_z: int = 1,
    d_flat_bottom_dist: Optional[float] = None,
    peak_truncate_dist: Optional[float] = None,
    segments: int = 40,
    peak_angle_deg: float = 44.0,
) -> bmesh.types.BMesh:
    """
    创建沿局部 X 轴贯通 [-length/2, +length/2] 的水平水滴孔刀具（在 YZ 平面截面中，
    朝向打印 +Z 的顶部做 44° 尖顶免支撑；可选在底侧切防转 D-flat，如 GX16-2 航空插座孔！）。
    """
    alpha = math.radians(peak_angle_deg)
    # 圆上切点在 y = ±r*cos(alpha), z_peak_side = r*sin(alpha)，44°切线交点在 z = r / sin(alpha)
    # 注意：与竖直夹角为 alpha 时，切线斜率 |dz/dy| = cot(alpha) = 1/tan(alpha)，
    # 圆上法线与竖直夹角 alpha → 切点位于 y = ±r*cos(alpha), z = r*sin(alpha) 吗？
    # 校验：圆 (y, z) = (r cos t, r sin t) 切线方向 (-sin t, cos t)，与竖直 Z 轴夹角 = |pi/2 - t|?
    # 竖直向量 (0, 1)，点积 = cos t，故切线与竖直夹角 = t！
    # 因此切线与竖直夹角 = alpha 时，t = alpha（靠近顶部 t=pi/2 时角度为 90° 水平！），
    # 从顶部往下看，与竖直夹角 = alpha 的切点在 t = pi/2 - alpha？
    # 再核对：在顶部 (0, r)，t = pi/2，法线 (0, 1)（与竖直 0°），切线 (-1, 0)（水平，与竖直 90°）！
    # 我们要孔顶的悬垂面（面向 -Z）的法线与 -Z 夹角 ≥ 90° - alpha（即表面与竖直夹角 ≤ alpha）！
    # 表面与竖直夹角 = |90° - 法线与水平夹角| = 法线与竖直夹角?
    # 设表面斜线 z = z_peak - |y| / tan(alpha)，斜率 |dz/dy| = 1/tan(alpha) = cot(alpha)，
    # 与竖直轴夹角就是 alpha (44°)！此时该直线的单位法线为 (±cos(alpha), sin(alpha))（朝孔内为 (∓cos(alpha), -sin(alpha))），
    # 与 -Z 轴夹角为 arccos(sin(alpha)) = 90° - alpha = 46°，悬垂角（与竖直夹角）= alpha = 44° <= 45°！
    # 圆上切点满足圆的向外法线与 (±cos(alpha), sin(alpha)) 一致：
    # y_t = ±r * cos(alpha), z_t = r * sin(alpha)！
    # 切线交于 y = 0 处：z_peak = z_t + |y_t| / tan(alpha) = r*sin(alpha) + r*cos^2(alpha)/sin(alpha) = r / sin(alpha)！
    # 校验 alpha = 44°: sin(44°)=0.6947, cos(44°)=0.7193, z_peak = 1.4396*r，直段斜率 |dz/dy| = cot(44°) = 1.0355 -> 与竖直夹角 44.0°！完美！
    pts_yz: List[Tuple[float, float]] = []
    ang_right = alpha  # atan2(sin a, cos a) = a
    ang_left = math.pi - alpha

    # 从 ang_left 逆时针经底部 (-pi/2) 到 ang_right（圆弧部分）
    # 注意：逆时针方向从 ang_left (136°) 到 ang_right + 2*pi (404°)? 不，我们要圆弧从 ang_left 经 180°、270°、360° 到 360° + ang_right！
    t_start = ang_left
    t_end = 2.0 * math.pi + ang_right
    for k in range(segments + 1):
        t = t_start + (t_end - t_start) * (k / segments)
        y = radius * math.cos(t)
        z = radius * math.sin(t)
        if d_flat_bottom_dist is not None and z < -d_flat_bottom_dist:
            z = -d_flat_bottom_dist
        pts_yz.append((y, z))

    z_peak = radius / math.sin(alpha)
    if peak_truncate_dist is not None and peak_truncate_dist < z_peak:
        # 截顶水滴（平顶微桥接，如 GX16 4.75 mm 短桥）：保证 100% 被 Ø20 法兰盖严且零悬垂违规！
        z_t = max(radius * math.sin(alpha) + 0.1, float(peak_truncate_dist))
        y_t = max(0.0, (z_peak - z_t) * math.tan(alpha))
        pts_yz.append((y_t, z_t))
        if y_t > 1e-4:
            pts_yz.append((-y_t, z_t))
    else:
        pts_yz.append((0.0, z_peak))

    if peak_dir_z < 0:
        pts_yz = [(y, -z) for (y, z) in reversed(pts_yz)]

    # 去重极近点
    clean_yz: List[Tuple[float, float]] = []
    for p in pts_yz:
        if not clean_yz or math.hypot(p[0] - clean_yz[-1][0], p[1] - clean_yz[-1][1]) > 1e-4:
            clean_yz.append(p)
    if len(clean_yz) > 1 and math.hypot(clean_yz[0][0] - clean_yz[-1][0], clean_yz[0][1] - clean_yz[-1][1]) < 1e-4:
        clean_yz.pop()

    # 沿 X 轴 [-length/2, +length/2] 拉伸
    bm = bmesh.new()
    x0, x1 = -0.5 * length, 0.5 * length
    ring0 = [bm.verts.new((x0, y, z)) for y, z in clean_yz]
    ring1 = [bm.verts.new((x1, y, z)) for y, z in clean_yz]
    n = len(clean_yz)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([ring0[i], ring0[j], ring1[j], ring1[i]])
    f0 = bm.faces.new(list(reversed(ring0)))
    f1 = bm.faces.new(ring1)
    bmesh.ops.triangulate(bm, faces=[f0, f1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def make_loft_closed(
    rings_xyz: Sequence[Sequence[Tuple[float, float, float]]],
    cap_start: bool = True,
    cap_end: bool = True,
) -> bmesh.types.BMesh:
    """
    由若干等点数闭合环（每环点数相同且绕序一致）放样生成严格 2-流形封闭实体。
    适用于 3D 扭转翼型导叶、弧形卡口坡面、拱形导叶内环等复杂曲面。
    """
    assert len(rings_xyz) >= 2
    n_pts = len(rings_xyz[0])
    assert n_pts >= 3 and all(len(r) == n_pts for r in rings_xyz)

    bm = bmesh.new()
    v_rings = [[bm.verts.new(p) for p in ring] for ring in rings_xyz]
    for i in range(len(v_rings) - 1):
        rA = v_rings[i]
        rB = v_rings[i + 1]
        for j in range(n_pts):
            jn = (j + 1) % n_pts
            bm.faces.new([rA[j], rA[jn], rB[jn], rB[j]])

    if cap_start:
        f0 = bm.faces.new(list(reversed(v_rings[0])))
        bmesh.ops.triangulate(bm, faces=[f0])
    if cap_end:
        f1 = bm.faces.new(v_rings[-1])
        bmesh.ops.triangulate(bm, faces=[f1])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


# =============================================================================
# 拓扑检查与二进制 STL 导出
# =============================================================================

def check_mesh_topology(mesh: bpy.types.Mesh, check_self_intersection: bool = True) -> dict:
    """快速检验单个网格的流形性、封闭性、体积与非邻接面自相交。"""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()

    nm_edges = sum(1 for e in bm.edges if not e.is_manifold)
    nm_verts = sum(1 for v in bm.verts if not v.is_manifold)
    boundary_edges = sum(1 for e in bm.edges if len(e.link_faces) == 1)
    wire_edges = sum(1 for e in bm.edges if len(e.link_faces) == 0)
    volume = bm.calc_volume(signed=True)
    is_watertight = (nm_edges == 0 and nm_verts == 0 and boundary_edges == 0 and wire_edges == 0 and volume > 0)

    self_intersections = 0
    if check_self_intersection:
        bmesh.ops.triangulate(bm, faces=bm.faces[:])
        bm.faces.ensure_lookup_table()
        face_vsets = [frozenset(v.index for v in f.verts) for f in bm.faces]
        bvh = BVHTree.FromBMesh(bm, epsilon=0.0)
        for i, j in bvh.overlap(bvh):
            if i < j and face_vsets[i].isdisjoint(face_vsets[j]):
                self_intersections += 1

    n_verts = len(bm.verts)
    n_faces = len(bm.faces)
    bm.free()

    return {
        "verts": n_verts,
        "faces": n_faces,
        "non_manifold_edges": nm_edges,
        "non_manifold_verts": nm_verts,
        "boundary_edges": boundary_edges,
        "wire_edges": wire_edges,
        "is_watertight": is_watertight,
        "volume_mm3": round(volume, 2),
        "self_intersections": self_intersections,
    }


def export_object_stl_binary(obj: bpy.types.Object, filepath: str, transform: Optional[Matrix] = None) -> dict:
    """
    直接从网格导出标准二进制 STL（不依赖 Blender 版本差异的 STL 插件算子，100% 稳定、保留精确 mm 坐标），
    并返回导出的包围盒与三角面数量统计。
    """
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    if transform is not None:
        bmesh.ops.transform(bm, matrix=transform, verts=bm.verts[:])
    # 仅做三角化用于 STL 写出，保持坐标绝对精确
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()

    xs = [v.co.x for v in bm.verts]
    ys = [v.co.y for v in bm.verts]
    zs = [v.co.z for v in bm.verts]
    bbox_min = [min(xs), min(ys), min(zs)]
    bbox_max = [max(xs), max(ys), max(zs)]
    bbox_size = [bbox_max[i] - bbox_min[i] for i in range(3)]

    tris = []
    for f in bm.faces:
        if len(f.verts) != 3:
            continue
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        n = (v1 - v0).cross(v2 - v0)
        if n.length < 1e-12:
            continue
        n.normalize()
        tris.append((n, v0, v1, v2))

    header = f"DIY Air Purifier Parametric CAD - {obj.name}".encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    with open(filepath, "wb") as fp:
        fp.write(header)
        fp.write(struct.pack("<I", len(tris)))
        pack_tri = struct.Struct("<12fH").pack
        for n, v0, v1, v2 in tris:
            fp.write(pack_tri(
                n.x, n.y, n.z,
                v0.x, v0.y, v0.z,
                v1.x, v1.y, v1.z,
                v2.x, v2.y, v2.z,
                0,
            ))

    bm.free()
    sha = hashlib.sha256(Path(filepath).read_bytes()).hexdigest()
    return {
        "filepath": str(filepath),
        "triangles": len(tris),
        "bbox_min_mm": [round(x, 3) for x in bbox_min],
        "bbox_max_mm": [round(x, 3) for x in bbox_max],
        "bbox_size_mm": [round(x, 3) for x in bbox_size],
        "stl_sha256": sha,
    }


def make_print_transform(
    obj: bpy.types.Object,
    rotation_matrix: Optional[Matrix] = None,
    center_xy: bool = True,
) -> Matrix:
    """
    计算将零件从装配坐标系变换到打印朝向的刚体矩阵：
    1. 先施加旋转 rotation_matrix（如倒放绕 X 轴 180°、侧放等）
    2. 再平移使最小 Z 严格落于热床 Z = 0.0，且可选将包围盒 XY 居中于 (0, 0)。
    """
    R = rotation_matrix.copy() if rotation_matrix is not None else Matrix.Identity(4)
    coords = [R @ v.co for v in obj.data.vertices]
    min_x = min(c.x for c in coords)
    max_x = max(c.x for c in coords)
    min_y = min(c.y for c in coords)
    max_y = max(c.y for c in coords)
    min_z = min(c.z for c in coords)
    tx = -0.5 * (min_x + max_x) if center_xy else 0.0
    ty = -0.5 * (min_y + max_y) if center_xy else 0.0
    tz = -min_z
    T = Matrix.Translation((tx, ty, tz))
    return T @ R
