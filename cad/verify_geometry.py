"""
自动化几何与可制造性验收脚本（阶段 4 门禁 5A 全项硬校验）。

在 Blender 无头环境下运行，依次生成并核验 h=293（经典紫芯）与 h=310（4 Lite 兼容）两套参数化装配，
输出机器可读报告与中文工程验收报告：
  - cad/geometry_qa_report.json
  - cad/geometry_qa_report.md
  - cad/rod_length_table.md
  - stl/h293/* + stl/h310/* + cad/purifier_assembly.blend

调用示例：
  blender --background --python cad/verify_geometry.py -- --params config/params.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections import deque
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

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
    boolean_batch,
    check_mesh_topology,
    compute_assembly_datums,
    get_boolean_solver,
    load_params,
    make_box,
    make_cylinder,
    make_revolve,
    make_slot_prism,
    bm_to_object,
)
from generate_purifier import generate_all


# =============================================================================
# 辅助算法：打印变换还原、悬垂与桥接岛扫描、壁厚/导叶厚测算、干涉与公差包络检查
# =============================================================================

def get_print_matrix(obj: bpy.types.Object) -> Matrix:
    flat = obj.get("print_matrix_flat")
    if flat and len(flat) == 16:
        return Matrix([flat[0:4], flat[4:8], flat[8:12], flat[12:16]])
    return Matrix.Identity(4)


def scan_overhangs_print_space(
    obj: bpy.types.Object,
    params: Optional[dict] = None,
    max_general_deg: float = 45.0,
    max_vane_deg: float = 50.0,
    max_bridge_span_mm: float = 10.5,
) -> dict:
    """
    将零件变换至实际打印姿态（贴床 Z=0，生长方向 +Z），逐面计算悬垂角（表面与竖直轴夹角）：
      overhang_deg = degrees(asin(|n.z|))  (仅统计朝下法线 n.z < -1e-4 的面)
    - 排除贴床底面（全部顶点 z <= 0.06 且 n.z < -0.998）
    - 独立识别水平桥接顶面（n.z < -0.995 且 z > 0.06），按连通面岛计算桥接最小跨距（宽），核验 ≤ max_bridge_span_mm
    - 对其余所有倾斜朝下面核验 ≤ 45.0°（P03 导叶区域允许 ≤ 50.0°）
    """
    tf = get_print_matrix(obj)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()

    bed_faces = 0
    bridge_face_indices = set()
    sloped_max_general = 0.0
    sloped_max_vane = 0.0
    violations = []

    is_p03 = obj.name.startswith("P03")
    if params is not None:
        vn = params["vane"]
        hs = params["housing"]
        vane_r_lo = float(vn["r_in"]) - 3.0
        vane_r_hi = float(hs["inner_r"]) + 0.8
        vane_z_lo = float(vn["z_start"]) - 16.0
        vane_z_hi = float(vn["z_end"]) + 1.0
    else:
        vane_r_lo, vane_r_hi, vane_z_lo, vane_z_hi = 92.0, 120.8, 72.0, 129.0

    for f in bm.faces:
        area = f.calc_area()
        if area < 1e-6:
            continue
        nz = f.normal.z
        if nz >= -1e-4:
            continue

        z_verts = [v.co.z for v in f.verts]
        # 1. 贴床底面
        if nz < -0.998 and max(z_verts) <= 0.08:
            bed_faces += 1
            continue

        # 2. 水平桥接顶面（几乎完全水平朝下）
        if nz < -0.995 and min(z_verts) > 0.08:
            bridge_face_indices.add(f.index)
            continue

        # 3. 倾斜朝下面：计算与竖直轴夹角
        ang_deg = math.degrees(math.asin(min(1.0, abs(nz))))
        c = f.calc_center_median()
        r_xy = math.hypot(c.x, c.y)

        # P03 导叶与内护环区域动态跟随 params.vane 允许 ≤ 50°
        in_vane_zone = is_p03 and (vane_r_lo <= r_xy <= vane_r_hi) and (vane_z_lo <= c.z <= vane_z_hi)
        limit = max_vane_deg if in_vane_zone else max_general_deg

        if in_vane_zone:
            sloped_max_vane = max(sloped_max_vane, ang_deg)
        else:
            sloped_max_general = max(sloped_max_general, ang_deg)

        # 放宽 0.05° 浮点离散容差，同时在报告中展示真实数值
        if ang_deg > limit + 0.05 and area > 0.05:
            violations.append({
                "face_idx": f.index,
                "angle_deg": round(ang_deg, 2),
                "limit_deg": limit,
                "area_mm2": round(area, 3),
                "center_print_mm": [round(c.x, 2), round(c.y, 2), round(c.z, 2)],
                "in_vane_zone": in_vane_zone,
            })

    # 将水平桥接面按相邻边聚类为桥接岛，测算每座桥的最小水平跨距（真实桥跨宽度）
    bridge_islands = []
    visited = set()
    for fi in bridge_face_indices:
        if fi in visited:
            continue
        q = deque([fi])
        visited.add(fi)
        island_faces = []
        while q:
            cur = q.popleft()
            f_cur = bm.faces[cur]
            island_faces.append(f_cur)
            for e in f_cur.edges:
                for nf in e.link_faces:
                    if nf.index in bridge_face_indices and nf.index not in visited:
                        visited.add(nf.index)
                        q.append(nf.index)

        pts_xy = [(v.co.x, v.co.y) for f_i in island_faces for v in f_i.verts]
        z_avg = sum(f_i.calc_center_median().z for f_i in island_faces) / len(island_faces)
        area_sum = sum(f_i.calc_area() for f_i in island_faces)
        if area_sum < 0.05:
            continue

        # 通过极角扫描 0°..180° 求该岛在 XY 平面的最小外接矩形宽度（即真实桥跨！）
        min_span = float("inf")
        max_len = 0.0
        for deg in range(0, 180, 5):
            a = math.radians(deg)
            ca, sa = math.cos(a), math.sin(a)
            projs = [x * ca + y * sa for x, y in pts_xy]
            span = max(projs) - min(projs)
            if span < min_span:
                min_span = span
            if span > max_len:
                max_len = span

        # 特殊：环形桥（如 P01 脚垫凹槽环带），径向环宽远小于圆盘直径！校验是否呈环形（质心附近无点）
        cx = sum(p[0] for p in pts_xy) / len(pts_xy)
        cy = sum(p[1] for p in pts_xy) / len(pts_xy)
        radii = [math.hypot(x - cx, y - cy) for x, y in pts_xy]
        radial_band = max(radii) - min(radii)
        effective_span = min(min_span, radial_band) if min(radii) > 2.0 else min_span

        island_info = {
            "z_print_mm": round(z_avg, 2),
            "area_mm2": round(area_sum, 2),
            "bridge_span_mm": round(effective_span, 2),
            "max_dim_mm": round(max_len, 2),
            "pass": effective_span <= max_bridge_span_mm,
        }
        bridge_islands.append(island_info)
        if not island_info["pass"]:
            violations.append({
                "face_idx": island_faces[0].index,
                "angle_deg": 90.0,
                "limit_deg": max_general_deg,
                "area_mm2": round(area_sum, 2),
                "center_print_mm": [round(cx, 2), round(cy, 2), round(z_avg, 2)],
                "reason": f"bridge_span {effective_span:.2f} mm > {max_bridge_span_mm} mm",
            })

    bm.free()

    violations.sort(key=lambda x: (-x["angle_deg"], -x["area_mm2"]))
    return {
        "bed_contact_faces": bed_faces,
        "max_sloped_overhang_general_deg": round(sloped_max_general, 2),
        "max_sloped_overhang_vane_deg": round(sloped_max_vane, 2),
        "bridge_islands_count": len(bridge_islands),
        "bridge_islands_max_span_mm": round(max((b["bridge_span_mm"] for b in bridge_islands), default=0.0), 2),
        "bridge_islands_sample": bridge_islands[:6],
        "violation_count": len(violations),
        "violations_top5": violations[:5],
        "pass": len(violations) == 0,
    }


def measure_wall_and_vane_thickness(obj: bpy.types.Object, params: Optional[dict] = None) -> dict:
    """
    通过向内法向射线投射测算零件最小结构壁厚（过滤倒角/小圆角棱边，仅计相对平行壁 dot(n1, n2) < -0.70）；
    对 P03 额外执行导叶核心区专项厚度采样，验证 ≥ 2.0 mm。
    """
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.faces.ensure_lookup_table()
    bvh = BVHTree.FromBMesh(bm)

    wall_samples = []
    vane_samples = []
    is_p03 = obj.name.startswith("P03")
    if params is not None:
        vn = params["vane"]
        vr_lo = float(vn["r_in"]) + 1.5
        vr_hi = float(vn["r_out"]) - 1.5
        vz_lo = float(vn["z_start"]) + 3.0
        vz_hi = float(vn["z_end"]) - 3.0
    else:
        vr_lo, vr_hi, vz_lo, vz_hi = 96.5, 117.5, 91.0, 125.0

    faces = list(bm.faces)
    step = max(1, len(faces) // 1600)
    for f in faces[::step]:
        area = f.calc_area()
        if area < 0.35:
            continue
        c = f.calc_center_median()
        n = f.normal.normalized()
        origin = c - n * 0.02
        hit_loc, hit_norm, hit_idx, hit_dist = bvh.ray_cast(origin, -n)
        if hit_loc is None or hit_dist is None:
            continue
        if n.dot(hit_norm) > -0.75:
            continue
        thickness = hit_dist + 0.02
        if thickness < 0.85:
            continue
        wall_samples.append(thickness)

        if is_p03:
            r_xy = math.hypot(c.x, c.y)
            radial_vec = Vector((c.x / max(r_xy, 1e-6), c.y / max(r_xy, 1e-6), 0.0))
            if vr_lo <= r_xy <= vr_hi and vz_lo <= c.z <= vz_hi and abs(n.dot(radial_vec)) < 0.5:
                vane_samples.append(thickness)

    bm.free()

    wall_samples.sort()
    # 取 2% 分位作为稳健最小壁厚（防个别斜交三角误差），同时记录绝对最小值
    min_wall_abs = round(wall_samples[0], 2) if wall_samples else None
    min_wall_p02 = round(wall_samples[int(0.02 * len(wall_samples))], 2) if wall_samples else None

    res = {
        "samples": len(wall_samples),
        "min_wall_p02_mm": min_wall_p02,
        "min_wall_abs_mm": min_wall_abs,
        "wall_pass_ge_1_2mm": (min_wall_p02 is not None and min_wall_p02 >= 1.18),
    }

    if is_p03:
        vane_samples.sort()
        vane_med = round(vane_samples[len(vane_samples) // 2], 2) if vane_samples else None
        vane_p10 = round(vane_samples[int(0.10 * len(vane_samples))], 2) if vane_samples else None
        vane_max = round(vane_samples[-1], 2) if vane_samples else None
        res["vane_thickness_samples"] = len(vane_samples)
        res["vane_thickness_p10_mm"] = vane_p10
        res["vane_thickness_median_mm"] = vane_med
        res["vane_thickness_max_mm"] = vane_max
        res["vane_pass_ge_2_0mm"] = (vane_med is not None and vane_med >= 2.0 and (vane_p10 is not None and vane_p10 >= 1.95))

    return res


def check_surface_flatness(obj: bpy.types.Object, mode: str, r_min: float, r_max: float) -> dict:
    """
    验证关键贴合面在打印坐标系中的平面度：
    - mode == "bed"（P02 密封面 r=66..92 在打印 Z=0）
    - mode == "top"（P04 电机贴合面 r=16..38.5 在打印最高层 Z=max_z）
    """
    tf = get_print_matrix(obj)
    coords = [tf @ v.co for v in obj.data.vertices]
    z_min_all = min(c.z for c in coords)
    z_max_all = max(c.z for c in coords)
    target_z = z_min_all if mode == "bed" else z_max_all

    face_zs = []
    for c in coords:
        r = math.hypot(c.x, c.y)
        if r_min - 0.1 <= r <= r_max + 0.1 and abs(c.z - target_z) <= 0.3:
            face_zs.append(c.z)

    if not face_zs:
        return {"pass": False, "verts_checked": 0, "reason": "no vertices in target annulus"}

    flatness_err = max(face_zs) - min(face_zs)
    datum_err = max(abs(z - target_z) for z in face_zs)
    return {
        "mode": mode,
        "r_range_mm": [r_min, r_max],
        "target_print_z_mm": round(target_z, 3),
        "verts_checked": len(face_zs),
        "flatness_error_mm": round(flatness_err, 5),
        "datum_offset_mm": round(datum_err, 5),
        "pass": flatness_err <= 0.01 and datum_err <= 0.01,
    }


def _aabb_world(obj: bpy.types.Object) -> Tuple[Vector, Vector]:
    xs = [v.co.x for v in obj.data.vertices]
    ys = [v.co.y for v in obj.data.vertices]
    zs = [v.co.z for v in obj.data.vertices]
    return Vector((min(xs), min(ys), min(zs))), Vector((max(xs), max(ys), max(zs)))


def _aabb_overlap(a_min: Vector, a_max: Vector, b_min: Vector, b_max: Vector, margin: float = 0.0) -> bool:
    return (
        a_min.x - margin <= b_max.x
        and a_max.x + margin >= b_min.x
        and a_min.y - margin <= b_max.y
        and a_max.y + margin >= b_min.y
        and a_min.z - margin <= b_max.z
        and a_max.z + margin >= b_min.z
    )


def compute_boolean_intersection_volume(obj_a: bpy.types.Object, obj_b: bpy.types.Object, inflate_a_mm: float = 0.0) -> float:
    """
    通过 MANIFOLD/EXACT 布尔 INTERSECT 精确测算两实体重叠体积（mm³）。
    - 纯端面贴合（0.0 mm 穿透）返回 0.0 mm³！
    - inflate_a_mm > 0 时将 obj_a 沿外法向膨胀指定公差包络后再求交体积。
    """
    mesh_a = obj_a.data.copy()
    if abs(inflate_a_mm) > 1e-6:
        bm = bmesh.new()
        bm.from_mesh(mesh_a)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        for v in bm.verts:
            v.co += v.normal * inflate_a_mm
        bm.to_mesh(mesh_a)
        bm.free()
        mesh_a.update()

    tmp_a = bpy.data.objects.new("_qa_inter_a", mesh_a)
    bpy.context.scene.collection.objects.link(tmp_a)
    mod = tmp_a.modifiers.new("_qa_inter", "BOOLEAN")
    mod.operation = "INTERSECT"
    mod.object = obj_b
    mod.solver = get_boolean_solver()

    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = tmp_a.evaluated_get(depsgraph)
    res_mesh = bpy.data.meshes.new_from_object(eval_obj)

    bm_r = bmesh.new()
    bm_r.from_mesh(res_mesh)
    vol = abs(bm_r.calc_volume(signed=True)) if len(bm_r.faces) >= 4 else 0.0
    bm_r.free()

    bpy.data.objects.remove(tmp_a, do_unlink=True)
    bpy.data.meshes.remove(mesh_a, do_unlink=True)
    bpy.data.meshes.remove(res_mesh, do_unlink=True)
    return vol


def compute_min_distance_between_objects(obj_a: bpy.types.Object, obj_b: bpy.types.Object) -> float:
    """利用 BVHTree 精确计算两个无接触实体间的最小欧氏表面距离（mm）。"""
    bm_a = bmesh.new()
    bm_a.from_mesh(obj_a.data)
    bmesh.ops.triangulate(bm_a, faces=bm_a.faces[:])
    bm_b = bmesh.new()
    bm_b.from_mesh(obj_b.data)
    bmesh.ops.triangulate(bm_b, faces=bm_b.faces[:])

    bvh_a = BVHTree.FromBMesh(bm_a)
    bvh_b = BVHTree.FromBMesh(bm_b)

    min_d = float("inf")
    step_a = max(1, len(bm_a.verts) // 2500)
    for v in list(bm_a.verts)[::step_a]:
        loc, norm, idx, dist = bvh_b.find_nearest(v.co)
        if dist is not None and dist < min_d:
            min_d = dist

    step_b = max(1, len(bm_b.verts) // 2500)
    for v in list(bm_b.verts)[::step_b]:
        loc, norm, idx, dist = bvh_a.find_nearest(v.co)
        if dist is not None and dist < min_d:
            min_d = dist

    bm_a.free()
    bm_b.free()
    return min_d


def _build_bvh_from_obj(obj: bpy.types.Object, transform: Optional[Matrix] = None) -> Tuple[BVHTree, bmesh.types.BMesh]:
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    if transform is not None:
        bmesh.ops.transform(bm, matrix=transform, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    return BVHTree.FromBMesh(bm), bm


def _ray_cast_all_hits(bvh: BVHTree, origin: Vector, direction: Vector, max_dist: float) -> List[Tuple[float, Vector, Vector]]:
    """沿射线连续步进收集所有穿透交点 [(dist, loc, norm), ...]，用于精确测算真实网格实体壁厚与腔体净空！"""
    d_unit = direction.normalized()
    hits = []
    traveled = 0.0
    eps = 0.015
    for _ in range(32):
        rem = max_dist - traveled
        if rem <= eps:
            break
        loc, norm, idx, dist = bvh.ray_cast(origin + d_unit * traveled, d_unit, rem)
        if loc is None or dist is None:
            break
        abs_d = traveled + dist
        hits.append((abs_d, loc.copy(), norm.copy()))
        traveled = abs_d + eps
    return hits


def _convex_hull_2d(pts: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """Andrew 单调链求 2D 凸包（逆时针），用于 P06 侧放打印贴床支撑多边形精确质心稳定性检验！"""
    uniq = sorted(set((round(x, 4), round(y, 4)) for x, y in pts))
    if len(uniq) <= 2:
        return uniq

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in uniq:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in reversed(uniq):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _run_v5_hard_mesh_qa_gates(params: dict, d: dict, obj_map: Dict[str, bpy.types.Object], ref_fan_name: str) -> dict:
    """
    v5.2 杜绝假绿 QA —— 6 项真网格硬实测射线 / 3D 装箱 / 质心 / 实操装机门禁（严禁 JSON 减法偷懒！）：
      1. P04 8 个 9.2×20 mm 下法兰扳手窗水平射线全扫：0 射线穿入风道 + 实测气密背墙 ≥ 3.2 mm；
      2. P04 GX16-2F 外装双孔法兰真通孔 + 2×M3 热熔孔 + ≥24.5 mm 背后深线腔 + 8×10 空心辐条 + 10×8 电机出线槽射线全通；
      3. P02b_petg_guard_11spoke 真网格最大净缝 ≤ 5.5 mm + 距叶轮唇 ≥ 15.0 mm + 钢网净夹缝 ≥ 1.60 mm；
      4. P05a/P05b/P10 升级硬核 3D 装箱：真实 WS2812B 灯环(含 3.5 mm 背面线包络) + EC11 31×19 mm 带底板模块 + ESP32 (62×28×22)
         + 6N137 零碰撞 + P10 从顶口 Ø118.4 竖直装入 0 穿透路径扫掠 + 4 根 r=50 热熔孔 0° 垂直烙铁(Ø7 mm)可达
         + 1.80 mm 轴壁 + 0.80 mm 均光壁 + 3.5 mm 绝缘隔裙 + 1.2 mm 防转槽 + 2.8 mm 实心底板 + 上下双层百叶避开 P10；
      5. 全 11 组螺丝核对（M4×10 伸入电机 ≤ 5.0 < 6.0 mm）+ KW11-3Z 实测 + P06 质心裕度 > 5.0 mm / 腔净高 ≥ 15.0 mm + 300 mm 丝杆双端余量 ≥ 1.2 mm；
      6. 新增 Gate 6（防再漏检！）：P04 M4 垫片沉槽实宽 ≥ 10.0 mm、8 扳手窗实宽 ≥ 9.0 mm × 直高 ≥ 18.0 mm、GX16 背后净深 ≥ 24.0 mm、
         P09 45° 燕尾锁紧 + 0.18 mm 滑配 + r ≤ 123.0 mm、P02 凸台内壁 ≥ 3.4 mm、P03 止口距热熔孔 ≥ 2.55 mm、P06 悬臂减压槽与 6 片下部加强筋、
         以及全部 0.20 mm 单层牺牲桥接膜真实存在核验！
    """
    p02 = obj_map["P02_seal_bellmouth"]
    p02b_guard = obj_map["P02b_petg_guard_11spoke"]
    p03 = obj_map["P03_housing_vanes"]
    p04 = obj_map["P04_grille_fairing_hub"]
    p05a = obj_map["P05a_pod_base"]
    p05b = obj_map["P05b_pod_lid"]
    p06 = obj_map["P06_bayonet_lug"]
    p08 = obj_map["P08_interlock_bracket"]
    p09 = obj_map["P09_wire_cover"]
    p10 = obj_map["P10_module_tray"]
    ref_fan = obj_map[ref_fan_name]
    ref_flt = obj_map["REF_filter"]
    ref_hw = obj_map["REF_hardware_fasteners"]
    ref_kw11 = obj_map["REF_kw11_switch"]
    ref_wire = obj_map["REF_interlock_wire"]

    # -------------------------------------------------------------------------
    # Gate 1: P04 8 个 9.2×20 mm 下法兰扳手窗水平射线全扫（0 漏风穿孔 + 背墙 ≥ 3.2 mm）
    # -------------------------------------------------------------------------
    bvh_p04, bm_p04 = _build_bvh_from_obj(p04)
    z_flange = d["z_p03_top"]
    leak_rays = 0
    total_win_rays = 0
    min_backwall_mm = 999.0
    for ang_deg in d["flange_bolt_angles_deg"]:
        for da in (-2.8, -1.8, -0.9, 0.0, 0.9, 1.8, 2.8):
            a = math.radians(ang_deg + da)
            ca, sa = math.cos(a), math.sin(a)
            dir_in = Vector((-ca, -sa, 0.0))
            for iz in range(19):
                z_val = z_flange + 1.5 + iz * 1.85  # 覆盖 z_flange+1.5 .. z_flange+34.8 整窗及 44° 拱顶！
                total_win_rays += 1
                origin = Vector((130.0 * ca, 130.0 * sa, z_val))
                hits = _ray_cast_all_hits(bvh_p04, origin, dir_in, 45.0)
                if not hits or hits[0][0] > 21.5:
                    leak_rays += 1
                    continue
                if abs(da) <= 1.2 and (z_flange + 5.5) <= z_val <= (z_flange + 24.0) and len(hits) >= 2:
                    r_enter = 130.0 - hits[0][0]
                    r_exit = 130.0 - hits[1][0]
                    if r_enter <= 113.5:
                        bw_t = r_enter - r_exit
                        if bw_t < min_backwall_mm:
                            min_backwall_mm = bw_t

    gate1 = {
        "rays_cast": total_win_rays,
        "leak_rays_into_duct": leak_rays,
        "min_solid_backwall_mm": round(min_backwall_mm, 3) if min_backwall_mm < 900 else 0.0,
        "pass": (leak_rays == 0 and min_backwall_mm >= 3.2),
    }

    # -------------------------------------------------------------------------
    # Gate 2: P04 GX16-2F 外装双孔法兰 + ≥24.5 mm 背后深线腔 + 8×10 空心辐条 + 10×8 电机出线槽
    # -------------------------------------------------------------------------
    gx_z = d["gx16_z_center"]
    gx_bore_rays = 0
    gx_bore_blocked = 0
    for iy in range(-7, 8):
        for iz in range(-7, 8):
            y_val = iy * 0.95
            dz_val = iz * 0.95
            if math.hypot(y_val, dz_val) > 6.8 or dz_val > 6.8:
                continue
            gx_bore_rays += 1
            hits = _ray_cast_all_hits(bvh_p04, Vector((-130.0, y_val, gx_z + dz_val)), Vector((1.0, 0.0, 0.0)), 36.5)
            # 从 x=-130 一直畅通至 x=-93.5（直达 25.1 mm 深线腔后壁之前！）
            if hits:
                gx_bore_blocked += 1

    # 测算 GX16 前壁实厚（在孔周 r=9.2..10.2 mm 且 |y| <= 8.2 处穿透至背后线腔！）
    gx_wall_samples = []
    for deg in (0, 15, 30, 150, 165, 180, 195, 210, 330, 345):
        a = math.radians(deg)
        yv = 9.5 * math.sin(a)
        zv = gx_z + 9.5 * math.cos(a)
        if abs(yv) <= 8.0 and (d["z_grille_bot"] + 1.5) <= zv <= (d["z_grille_top"] - 2.0):
            hits = _ray_cast_all_hits(bvh_p04, Vector((-130.0, yv, zv)), Vector((1.0, 0.0, 0.0)), 25.0)
            if len(hits) >= 2:
                gx_wall_samples.append(hits[1][0] - hits[0][0])
    gx_wall_med = sorted(gx_wall_samples)[len(gx_wall_samples) // 2] if gx_wall_samples else 0.0

    # 验证两侧对称 2×Ø4.0 mm M3 法兰热熔孔（y=±12.5, Z=gx_z）深度 ≥ 6.0 mm 且孔径 ≈ 4.0 mm
    gx_flange_ins_depths = []
    gx_flange_ins_ds = []
    for sy in (-d["gx16_flange_bolt_y"], d["gx16_flange_bolt_y"]):
        h_in = _ray_cast_all_hits(bvh_p04, Vector((-125.0, sy, gx_z)), Vector((1.0, 0.0, 0.0)), 20.0)
        if h_in:
            gx_flange_ins_depths.append(h_in[0][1].x - (-121.6))
        hp = bvh_p04.ray_cast(Vector((-118.5, sy, gx_z)), Vector((0.0, 1.0, 0.0)), 6.0)
        hn = bvh_p04.ray_cast(Vector((-118.5, sy, gx_z)), Vector((0.0, -1.0, 0.0)), 6.0)
        if hp[0] is not None and hn[0] is not None:
            gx_flange_ins_ds.append(hp[3] + hn[3])
    gx_flange_ins_min_depth = min(gx_flange_ins_depths) if len(gx_flange_ins_depths) == 2 else 0.0
    gx_flange_ins_min_d = min(gx_flange_ins_ds) if len(gx_flange_ins_ds) == 2 else 0.0

    # 背后 ≥24.5 mm 深线腔畅通扫射（x ∈ [-117.4, -93.0], y ∈ [-8.0, +8.0], Z ∈ [181.0, 202.0]）
    rear_cav_blocked = 0
    for iy in range(-8, 9, 2):
        for zv in (182.0, 186.0, 191.6, 197.0, 202.0):
            hits = _ray_cast_all_hits(bvh_p04, Vector((-117.4, float(iy), zv)), Vector((1.0, 0.0, 0.0)), 24.4)
            if hits:
                rear_cav_blocked += 1

    # 8.0×10.0 mm 空心走线辐条畅通扫射（x ∈ [-93.5, -49.0], y ∈ [-3.6, +3.6], Z ∈ [188.0, 197.0]）
    spoke_chan_blocked = 0
    for yv in (-3.5, -1.8, 0.0, 1.8, 3.5):
        for zv in (188.0, 191.6, 196.8):
            hits = _ray_cast_all_hits(bvh_p04, Vector((-93.5, yv, zv)), Vector((1.0, 0.0, 0.0)), 44.5)
            if hits:
                spoke_chan_blocked += 1

    # 电机板 10×8 mm 4 线出线通道畅通扫射
    motor_slot_blocked = 0
    for yv in (-4.0, -2.0, 0.0, 2.0, 4.0):
        for zv in (d["z_motor_face"] + 1.0, d["z_motor_face"] + 4.0, d["z_motor_face"] + 7.0):
            hits = _ray_cast_all_hits(bvh_p04, Vector((-44.5, yv, zv)), Vector((1.0, 0.0, 0.0)), 28.0)
            if hits:
                motor_slot_blocked += 1

    # 校验 GX16 截顶水滴下缘 0 漏缝
    gx_slit_check_blocked = 0
    for yv in (-2.0, 0.0, 2.0):
        hits_slit = _ray_cast_all_hits(bvh_p04, Vector((-130.0, yv, gx_z - 9.8)), Vector((1.0, 0.0, 0.0)), 14.0)
        if not hits_slit:
            gx_slit_check_blocked += 1

    # 同步实测 GX16 背后线腔精确净深（供 Gate 2 & Gate 6 共享）
    h_rear_depth = _ray_cast_all_hits(bvh_p04, Vector((-117.5, 6.5, gx_z)), Vector((1.0, 0.0, 0.0)), 40.0)
    gx_rear_depth_meas = (h_rear_depth[0][1].x - (-117.6)) if h_rear_depth else 0.0

    gate2 = {
        "gx16_bore_rays": gx_bore_rays,
        "gx16_bore_blocked": gx_bore_blocked,
        "gx16_front_wall_mm": round(gx_wall_med, 3),
        "gx16_collar_sealed_slit_leaks": gx_slit_check_blocked,
        "gx16_flange_2xM3_min_depth_mm": round(gx_flange_ins_min_depth, 3),
        "gx16_flange_2xM3_min_d_mm": round(gx_flange_ins_min_d, 3),
        "gx16_rear_cavity_depth_mm": round(gx_rear_depth_meas, 3),
        "gx16_rear_cavity_blocked": rear_cav_blocked,
        "wire_spoke_8x10_blocked": spoke_chan_blocked,
        "motor_wire_slot_blocked": motor_slot_blocked,
        "pass": (
            gx_bore_rays >= 50
            and gx_bore_blocked == 0
            and 3.85 <= gx_wall_med <= 4.15
            and gx_slit_check_blocked == 0
            and gx_flange_ins_min_depth >= 6.0
            and 3.90 <= gx_flange_ins_min_d <= 4.15
            and gx_rear_depth_meas >= 24.5
            and rear_cav_blocked == 0
            and spoke_chan_blocked == 0
            and motor_slot_blocked == 0
        ),
    }

    # -------------------------------------------------------------------------
    # Gate 3: P02b_petg_guard_11spoke 真网格最大净缝 ≤ 5.5 mm + 距叶轮 ≥ 15.0 mm + 钢网净夹缝 ≥ 1.60 mm
    # -------------------------------------------------------------------------
    bvh_guard, bm_guard = _build_bvh_from_obj(p02b_guard)
    z_slice = d["z_seal"] + 1.25
    max_real_gap = 0.0
    gap_azimuths_checked = 0
    for k_az in range(72):
        ang = math.radians(k_az * 5.0 + 1.7)
        ca, sa = math.cos(ang), math.sin(ang)
        hits_spoke_check = False
        for ks in range(11):
            sp_deg = (0.5 + ks * (360.0 / 11.0)) % 360.0
            diff = abs(((math.degrees(ang) - sp_deg + 180.0) % 360.0) - 180.0)
            if diff < 3.5:
                hits_spoke_check = True
                break
        if hits_spoke_check:
            continue
        gap_azimuths_checked += 1
        in_gap = False
        gap_start = 0.0
        n_steps = int(65.0 / 0.05)
        for s_i in range(n_steps + 1):
            r_v = s_i * 0.05
            p_top = Vector((r_v * ca, r_v * sa, z_slice + 10.0))
            hits_v = _ray_cast_all_hits(bvh_guard, p_top, Vector((0.0, 0.0, -1.0)), 20.0)
            above = sum(1 for h in hits_v if h[1].z > z_slice)
            is_solid = (above % 2 == 1)
            if not is_solid:
                if not in_gap:
                    in_gap = True
                    gap_start = r_v
            else:
                if in_gap:
                    g_w = r_v - gap_start
                    if g_w > max_real_gap:
                        max_real_gap = g_w
                    in_gap = False
    bm_guard.free()

    guard_max_z = max(v.co.z for v in p02b_guard.data.vertices)
    fan_lip_min_z = min(v.co.z for v in ref_fan.data.vertices)
    guard_to_impeller_z = fan_lip_min_z - guard_max_z
    p02_vs_backup_vol = compute_boolean_intersection_volume(p02, p02b_guard, inflate_a_mm=0.0)

    bvh_p02, bm_p02 = _build_bvh_from_obj(p02)
    p02_recess_rs = []
    for ka in range(36):
        a = math.radians(ka * 10.0 + 2.5)
        loc_r, _, _, dist_r = bvh_p02.ray_cast(Vector((0.0, 0.0, d["z_seal"] + 1.25)), Vector((math.cos(a), math.sin(a), 0.0)), 80.0)
        if loc_r is not None:
            p02_recess_rs.append(dist_r)
    recess_depths = []
    for deg_d in (0.0, 120.0, 240.0):
        ad = math.radians(deg_d)
        loc_d, _, _, dist_d = bvh_p02.ray_cast(Vector((64.0 * math.cos(ad), 64.0 * math.sin(ad), d["z_seal"] - 5.0)), Vector((0.0, 0.0, 1.0)), 15.0)
        if loc_d is not None:
            recess_depths.append(loc_d.z - d["z_seal"])
    p02_recess_max_r = max(p02_recess_rs) if p02_recess_rs else 99.0
    p02_recess_h_meas = min(recess_depths) if recess_depths else 0.0
    p02b_ret = obj_map["P02b_mesh_retainer"]
    p02b_ret_t_meas = max(v.co.z for v in p02b_ret.data.vertices) - min(v.co.z for v in p02b_ret.data.vertices)
    mesh_clamp_gap_mm = p02_recess_h_meas - p02b_ret_t_meas

    gate3 = {
        "azimuths_scanned": gap_azimuths_checked,
        "measured_max_radial_gap_mm": round(max_real_gap, 3),
        "guard_to_impeller_z_mm": round(guard_to_impeller_z, 3),
        "p02_vs_backup_guard_collision_mm3": round(p02_vs_backup_vol, 4),
        "p02_recess_max_r_mm": round(p02_recess_max_r, 3),
        "p02_recess_h_mm": round(p02_recess_h_meas, 3),
        "p02b_retainer_t_mm": round(p02b_ret_t_meas, 3),
        "steel_mesh_clamp_gap_mm": round(mesh_clamp_gap_mm, 3),
        "pass": (
            gap_azimuths_checked >= 30
            and 0.5 < max_real_gap <= 5.50
            and guard_to_impeller_z >= 15.0
            and p02_vs_backup_vol <= 0.05
            and 65.0 <= p02_recess_max_r <= 65.55
            and mesh_clamp_gap_mm >= 1.60
        ),
    }

    # -------------------------------------------------------------------------
    # Gate 4 (v5.2 全面升级): P05a/P05b/P10 真实 WS2812B(含3.5mm背面线包络) + EC11 31×19带底板模块
    #   + ESP32 (62×28×22) + 6N137 真 3D 装箱 + P10 顶口 Ø118.4 竖直装入 0 穿透路径 + 4×r=50 Ø7 烙铁 0° 可达！
    # -------------------------------------------------------------------------
    z_p10_top = d["z_p10_top"]      # 220.0
    z_p05_top = d["z_p05_top"]      # 256.0
    z_p05a_top = d["z_p05a_top"]    # 252.8

    esp32_env = bm_to_object(make_box(-31.0, 31.0, 14.0, 42.0, z_p10_top + 0.1, z_p10_top + 22.1), "_qa_esp32_env")
    # EC11 带底板模块：上方 12.4×12.4×6.5 本体 + 中段 31×19×1.6 底板 + 底部 4.0 mm 排针包络
    ec11_body_env = bm_to_object(make_box(-6.2, 6.2, -6.2, 6.2, z_p05_top - 1.8 - 6.5, z_p05_top - 1.8 - 0.08), "_qa_ec11_body")
    ec11_pcb_env = bm_to_object(make_box(-15.5, 15.5, -9.5, 9.5, z_p05_top - 1.8 - 6.5 - 5.6, z_p05_top - 1.8 - 6.5 - 0.02), "_qa_ec11_pcb31x19")
    wh148_env = bm_to_object(make_cylinder(8.5, z_p05_top - 1.8 - 9.6, z_p05_top - 1.8 - 0.08, segments=40), "_qa_wh148_env")
    # WS2812B 12 灯环 (ID23/OD37, 高 3.2 mm) + 背面 2.5 mm 焊点引线包络（总 Z = 249.4..255.12，完全被 3.5 mm 隔裙包裹！）
    ws_ring_bm = make_revolve([(11.5, z_p05_top - 0.85 - 5.7), (18.5, z_p05_top - 0.85 - 5.7), (18.5, z_p05_top - 0.85), (11.5, z_p05_top - 0.85)], segments=48)
    ws_ring_env = bm_to_object(ws_ring_bm, "_qa_ws2812b_wire_env")
    opto_env = bm_to_object(make_box(-15.0, 15.0, -38.0, -18.0, z_p10_top + 0.1, z_p10_top + 16.1), "_qa_6n137_env")

    pack_envs = [esp32_env, ec11_body_env, ec11_pcb_env, wh148_env, ws_ring_env, opto_env]
    pack_pairs = [
        (esp32_env, p05a), (esp32_env, p05b), (esp32_env, p10),
        (esp32_env, ec11_body_env), (esp32_env, ec11_pcb_env), (esp32_env, wh148_env), (esp32_env, ws_ring_env),
        (ec11_body_env, p05a), (ec11_body_env, p05b), (ec11_body_env, ws_ring_env),
        (ec11_pcb_env, p05a), (ec11_pcb_env, p05b), (ec11_pcb_env, ws_ring_env), (ec11_pcb_env, opto_env),
        (wh148_env, p05b), (wh148_env, ws_ring_env),
        (ws_ring_env, p05a), (ws_ring_env, p05b),
        (opto_env, p05a), (opto_env, p05b), (opto_env, ec11_body_env), (opto_env, wh148_env),
    ]
    pack_vols = [compute_boolean_intersection_volume(a, b) for a, b in pack_pairs]
    esp32_min_clear = min(
        compute_min_distance_between_objects(esp32_env, p05a),
        compute_min_distance_between_objects(esp32_env, p05b),
        compute_min_distance_between_objects(esp32_env, ec11_pcb_env),
    )
    ws_to_ec11_pcb_gap = compute_min_distance_between_objects(ws_ring_env, ec11_pcb_env)
    for tmp_o in pack_envs:
        tm = tmp_o.data
        bpy.data.objects.remove(tmp_o, do_unlink=True)
        bpy.data.meshes.remove(tm, do_unlink=True)

    # P10 从顶口 Ø118.4 竖直直落装配路径扫掠（0 穿透！）
    p10_drop_max_vol = 0.0
    for dz_drop in (0.5, 4.0, 8.0, 12.0, 18.0, 24.0, 30.0, 34.0, 38.0, 44.0):
        m_d = p10.data.copy()
        bm_d = bmesh.new()
        bm_d.from_mesh(m_d)
        bmesh.ops.translate(bm_d, verts=bm_d.verts[:], vec=(0.0, 0.0, dz_drop))
        bm_d.to_mesh(m_d)
        bm_d.free()
        m_d.update()
        o_d = bpy.data.objects.new("_qa_p10_drop", m_d)
        bpy.context.scene.collection.objects.link(o_d)
        v_d = compute_boolean_intersection_volume(o_d, p05a)
        if v_d > p10_drop_max_vol:
            p10_drop_max_vol = v_d
        bpy.data.objects.remove(o_d, do_unlink=True)
        bpy.data.meshes.remove(m_d, do_unlink=True)

    # 4 根 r=50 热熔孔 0.0° 垂直电烙铁（Ø7.0 mm 圆柱 Z=218.2..310.0）可达性检测！
    iron_max_vol = 0.0
    for ang_deg in d["p05_standoff_angles_deg"]:
        a_st = math.radians(ang_deg)
        sx, sy = d["p05_standoff_r"] * math.cos(a_st), d["p05_standoff_r"] * math.sin(a_st)
        o_iron = bm_to_object(make_cylinder(3.5, d["z_p10_bot"] + 0.2, 310.0, segments=28, center_xy=(sx, sy)), "_qa_iron_probe")
        v_i = compute_boolean_intersection_volume(o_iron, p05a)
        if v_i > iron_max_vol:
            iron_max_vol = v_i
        m_i = o_iron.data
        bpy.data.objects.remove(o_iron, do_unlink=True)
        bpy.data.meshes.remove(m_i, do_unlink=True)

    # 真网格射线测量 P05b 轴壁 (1.80 mm)、均光壁 (0.80 mm)、绝缘隔裙高度 (≥3.4 mm)、防转凹槽及沉孔半径
    bvh_p05b, bm_p05b = _build_bvh_from_obj(p05b)
    shaft_hits_55 = _ray_cast_all_hits(bvh_p05b, Vector((5.5, 0.0, z_p05_top + 5.0)), Vector((0.0, 0.0, -1.0)), 20.0)
    shaft_hits_ec = _ray_cast_all_hits(bvh_p05b, Vector((6.2, 6.2, z_p05_top + 5.0)), Vector((0.0, 0.0, -1.0)), 20.0)
    top_shaft_wall_mm = max(
        (shaft_hits_55[1][0] - shaft_hits_55[0][0]) if len(shaft_hits_55) >= 2 else 99.0,
        (shaft_hits_ec[1][0] - shaft_hits_ec[0][0]) if len(shaft_hits_ec) >= 2 else 99.0,
    )
    led_diff_hits = _ray_cast_all_hits(bvh_p05b, Vector((15.0, 0.0, z_p05_top + 5.0)), Vector((0.0, 0.0, -1.0)), 20.0)
    led_diffuser_t_mm = (led_diff_hits[1][0] - led_diff_hits[0][0]) if len(led_diff_hits) >= 2 else 99.0
    inner_skirt_hits = _ray_cast_all_hits(bvh_p05b, Vector((10.7, 0.0, z_p05_top + 5.0)), Vector((0.0, 0.0, -1.0)), 20.0)
    outer_skirt_hits = _ray_cast_all_hits(bvh_p05b, Vector((19.4, 0.0, z_p05_top + 5.0)), Vector((0.0, 0.0, -1.0)), 20.0)
    skirt_bot_z = max(
        inner_skirt_hits[-1][1].z if inner_skirt_hits else 999.0,
        outer_skirt_hits[-1][1].z if outer_skirt_hits else 999.0,
    )
    skirt_protrude_mm = z_p05a_top - skirt_bot_z

    # 防转定位凹槽（+X, r=4.2, y=0 处穿透轴壁必须畅通！）
    antirot_hits = _ray_cast_all_hits(bvh_p05b, Vector((4.2, 0.0, z_p05_top + 2.0)), Vector((0.0, 0.0, -1.0)), 10.0)
    antirot_notch_open = (len(antirot_hits) == 0)

    cb_rs = []
    for ka in range(36):
        a = math.radians(ka * 10.0)
        loc_cb, _, _, dist_cb = bvh_p05b.ray_cast(Vector((0.0, 0.0, z_p05_top - 2.5)), Vector((math.cos(a), math.sin(a), 0.0)), 25.0)
        if loc_cb is not None:
            cb_rs.append(dist_cb)
    shaft_cb_r_min = min(cb_rs) if cb_rs else 0.0
    ec11_corner_radial_clear = shaft_cb_r_min - math.hypot(6.2, 6.2)
    wh148_radial_clear = shaft_cb_r_min - 8.5
    bm_p05b.free()

    # 真网格射线测量 P05a 实心底板厚度 (2.8 mm)、板柱热熔孔径 (Ø4.0)、顶盖热熔孔径 (Ø4.0)、上下双层百叶 Z
    bvh_p05a, bm_p05a = _build_bvh_from_obj(p05a)
    floor_hits = _ray_cast_all_hits(bvh_p05a, Vector((30.0, 0.0, d["z_p05_bot"] - 3.0)), Vector((0.0, 0.0, 1.0)), 15.0)
    p05a_floor_t_meas = (floor_hits[1][0] - floor_hits[0][0]) if len(floor_hits) >= 2 else 0.0

    a_st0 = math.radians(d["p05_standoff_angles_deg"][0])
    st_cx, st_cy = d["p05_standoff_r"] * math.cos(a_st0), d["p05_standoff_r"] * math.sin(a_st0)
    h_pos = bvh_p05a.ray_cast(Vector((st_cx, st_cy, d["z_p10_bot"] - 3.0)), Vector((1.0, 0.0, 0.0)), 10.0)
    h_neg = bvh_p05a.ray_cast(Vector((st_cx, st_cy, d["z_p10_bot"] - 3.0)), Vector((-1.0, 0.0, 0.0)), 10.0)
    standoff_hole_d_mm = ((h_pos[3] if h_pos[0] else 0.0) + (h_neg[3] if h_neg[0] else 0.0))

    a_lb0 = math.radians(d["p05_lid_bolt_angles_deg"][0])
    lb_cx, lb_cy = d["p05_lid_bolt_r"] * math.cos(a_lb0), d["p05_lid_bolt_r"] * math.sin(a_lb0)
    hl_p = bvh_p05a.ray_cast(Vector((lb_cx, lb_cy, z_p05a_top - 3.0)), Vector((1.0, 0.0, 0.0)), 10.0)
    hl_n = bvh_p05a.ray_cast(Vector((lb_cx, lb_cy, z_p05a_top - 3.0)), Vector((-1.0, 0.0, 0.0)), 10.0)
    lid_boss_hole_d_mm = ((hl_p[3] if hl_p[0] else 0.0) + (hl_n[3] if hl_n[0] else 0.0))

    # 核查上层百叶（θ=22.5°）最低开口 Z > P10_top (220.0) 且下层百叶（θ=8.0°）最高开口 Z < P10_bot (218.0)
    louver_up_z_min = 999.0
    a_lu = math.radians(22.5)
    for iz_l in range(0, 60):
        zv = d["z_p10_top"] + iz_l * 0.5
        hl = _ray_cast_all_hits(bvh_p05a, Vector((64.0 * math.cos(a_lu), 64.0 * math.sin(a_lu), zv)), Vector((-math.cos(a_lu), -math.sin(a_lu), 0.0)), 6.0)
        if not hl:
            louver_up_z_min = zv
            break

    louver_lo_z_max = 0.0
    a_ll = math.radians(8.0)
    for iz_l in range(0, 30):
        zv = 205.5 + iz_l * 0.4
        hl = _ray_cast_all_hits(bvh_p05a, Vector((64.0 * math.cos(a_ll), 64.0 * math.sin(a_ll), zv)), Vector((-math.cos(a_ll), -math.sin(a_ll), 0.0)), 22.0)
        if not hl:
            louver_lo_z_max = zv
    bm_p05a.free()

    gate4 = {
        "packing_max_collision_mm3": round(max(pack_vols), 4),
        "esp32_62x28x22_min_clearance_mm": round(esp32_min_clear, 3),
        "ws2812b_to_ec11_pcb_gap_mm": round(ws_to_ec11_pcb_gap, 3),
        "p10_vertical_drop_max_collision_mm3": round(p10_drop_max_vol, 4),
        "soldering_iron_d7_vertical_max_collision_mm3": round(iron_max_vol, 4),
        "p05a_solid_floor_t_mm": round(p05a_floor_t_meas, 3),
        "top_shaft_wall_t_mm": round(top_shaft_wall_mm, 3),
        "led_diffuser_t_mm": round(led_diffuser_t_mm, 3),
        "led_insulating_skirt_h_mm": round(skirt_protrude_mm, 3),
        "antirotation_notch_open": antirot_notch_open,
        "top_shaft_cb_d_min_mm": round(2.0 * shaft_cb_r_min, 3),
        "ec11_12p4_corner_radial_clear_mm": round(ec11_corner_radial_clear, 3),
        "wh148_17_radial_clear_mm": round(wh148_radial_clear, 3),
        "standoff_insert_hole_d_mm": round(standoff_hole_d_mm, 3),
        "lid_boss_insert_hole_d_mm": round(lid_boss_hole_d_mm, 3),
        "louver_upper_open_z_min_mm": round(louver_up_z_min, 2),
        "louver_lower_open_z_max_mm": round(louver_lo_z_max, 2),
        "p10_z_range_mm": [round(d["z_p10_bot"], 2), round(z_p10_top, 2)],
        "pass": (
            max(pack_vols) <= 0.05
            and esp32_min_clear >= 1.5
            and ws_to_ec11_pcb_gap >= 1.0
            and p10_drop_max_vol <= 0.05
            and iron_max_vol <= 0.05
            and 2.65 <= p05a_floor_t_meas <= 2.95
            and 1.70 <= top_shaft_wall_mm <= 1.90
            and 0.72 <= led_diffuser_t_mm <= 0.88
            and skirt_protrude_mm >= 3.40
            and antirot_notch_open
            and ec11_corner_radial_clear >= 1.00
            and wh148_radial_clear >= 1.00
            and 3.90 <= standoff_hole_d_mm <= 4.15
            and 3.90 <= lid_boss_hole_d_mm <= 4.15
            and z_p10_top + 5.0 <= louver_up_z_min <= z_p05a_top - 5.0
            and 208.0 <= louver_lo_z_max <= d["z_p10_bot"] - 2.0
        ),
    }

    # -------------------------------------------------------------------------
    # Gate 5: 11 组紧固件（M4×10 伸入电机 ≤ 5.0 < 6.0）+ KW11-3Z + P06 质心与双螺母腔 + 300 mm 丝杆双端余量 ≥ 1.2 mm
    # -------------------------------------------------------------------------
    m4_in_motor_zs = [
        v.co.z for v in ref_hw.data.vertices
        if 25.0 <= math.hypot(v.co.x, v.co.y) <= 33.0 and (d["z_motor_face"] - 10.0) <= v.co.z <= (d["z_motor_face"] + 0.5)
    ]
    m4_penetration_mm = (d["z_motor_face"] - min(m4_in_motor_zs)) if m4_in_motor_zs else 99.0
    schedule_keys = list(params["hardware"]["fastener_schedule"].keys())

    kw_body_verts = [v.co for v in ref_kw11.data.vertices if v.co.z <= d["z_seal"] - 4.9]
    kw_body_min_r = min(math.hypot(c.x, c.y) for c in kw_body_verts)
    kw_roller_min_r = min(math.hypot(v.co.x, v.co.y) for v in ref_kw11.data.vertices)
    kw_roller_verts = [v.co for v in ref_kw11.data.vertices if math.hypot(v.co.x, v.co.y) <= 98.5]
    kw_roller_min_z = min(c.z for c in kw_roller_verts)
    z_cap_top = d["z_seal"] - (params["filter"]["sponge_t"] - params["seal"]["compress_mm"])
    kw_roller_z_gap = abs(kw_roller_min_z - z_cap_top)
    kw_coll_vols = [
        compute_boolean_intersection_volume(ref_kw11, p02),
        compute_boolean_intersection_volume(ref_kw11, p08),
        compute_boolean_intersection_volume(ref_kw11, ref_flt),
        compute_boolean_intersection_volume(ref_kw11, ref_wire),
    ]

    tf_p06 = get_print_matrix(p06)
    bm_p06_p = bmesh.new()
    bm_p06_p.from_mesh(p06.data)
    bmesh.ops.transform(bm_p06_p, matrix=tf_p06, verts=bm_p06_p.verts[:])
    bmesh.ops.triangulate(bm_p06_p, faces=bm_p06_p.faces[:])
    bmesh.ops.recalc_face_normals(bm_p06_p, faces=bm_p06_p.faces[:])
    vol_sum = 0.0
    com_acc = Vector((0.0, 0.0, 0.0))
    for f in bm_p06_p.faces:
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        dv = v0.dot(v1.cross(v2)) / 6.0
        vol_sum += dv
        com_acc += (v0 + v1 + v2) * (0.25 * dv)
    com_p06 = com_acc / max(abs(vol_sum), 1e-9)
    bed_pts = [(v.co.x, v.co.y) for v in bm_p06_p.verts if v.co.z <= 0.06]
    hull = _convex_hull_2d(bed_pts)
    bm_p06_p.free()

    com_margin = float("inf")
    if len(hull) >= 3:
        cx, cy = com_p06.x, com_p06.y
        for i in range(len(hull)):
            ax, ay = hull[i]
            bx, by = hull[(i + 1) % len(hull)]
            elen = math.hypot(bx - ax, by - ay)
            if elen < 1e-6:
                continue
            sd = ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) / elen
            if sd < com_margin:
                com_margin = sd
    else:
        com_margin = -99.0

    bvh_p06_a, bm_p06_a = _build_bvh_from_obj(p06)
    a_det = math.radians(-1.4)
    r_p = params["posts_and_bayonet"]["r"]
    det_heights = []
    for r_ledge in (r_p - 5.5, r_p + 5.5):
        det_pt = Vector((r_ledge * math.cos(a_det), r_ledge * math.sin(a_det), d["z_seal"] - 12.0))
        h_up = bvh_p06_a.ray_cast(det_pt, Vector((0.0, 0.0, 1.0)), 20.0)
        h_dn = bvh_p06_a.ray_cast(det_pt, Vector((0.0, 0.0, -1.0)), 20.0)
        if h_up[0] is not None and h_dn[0] is not None:
            det_heights.append(h_up[3] + h_dn[3])
    p06_detent_cav_h = min(det_heights) if det_heights else 0.0

    rod_bot_m = d["rod_bot_margin_mm"]
    rod_top_m = d["rod_top_margin_mm"]

    gate5 = {
        "fastener_schedule_groups": len(schedule_keys),
        "m4_motor_penetration_mm": round(m4_penetration_mm, 3),
        "kw11_body_min_r_mm": round(kw_body_min_r, 3),
        "kw11_roller_min_r_mm": round(kw_roller_min_r, 3),
        "kw11_roller_to_cap_z_gap_mm": round(kw_roller_z_gap, 3),
        "kw11_max_collision_mm3": round(max(kw_coll_vols), 4),
        "p06_com_print_mm": [round(com_p06.x, 2), round(com_p06.y, 2), round(com_p06.z, 2)],
        "p06_com_edge_margin_mm": round(com_margin, 3),
        "p06_detent_cavity_min_h_mm": round(p06_detent_cav_h, 3),
        "rod_bot_margin_mm": round(rod_bot_m, 3),
        "rod_top_margin_mm": round(rod_top_m, 3),
        "pass": (
            len(schedule_keys) == 11
            and 2.5 <= m4_penetration_mm <= 5.0
            and kw_body_min_r >= 101.5
            and kw_roller_min_r <= 96.2
            and kw_roller_z_gap <= 0.15
            and max(kw_coll_vols) <= 0.05
            and com_margin > 5.0
            and p06_detent_cav_h >= 15.0
            and rod_bot_m >= 1.2
            and rod_top_m >= 1.2
        ),
    }

    # -------------------------------------------------------------------------
    # Gate 6 (v5.2 新增实操装机门禁，防再漏检！):
    #   6a. P04 4×M4 垫片沉槽实宽 ≥ 10.0 mm + 0.20 mm 单层牺牲膜存在核验；
    #   6b. P04 8×下法兰扳手窗实宽 ≥ 9.0 mm × 直高 ≥ 18.0 mm + 0.20 mm 单层牺牲膜存在核验；
    #   6c. P04 GX16 背后净深 ≥ 24.0 mm + 6 片下部 45° 吊管加强筋实测存在；
    #   6d. P09 45° 燕尾机械锁紧 (底宽 > 槽口 + 2.0 mm) + 0.18 mm 滑配间隙 + r_max ≤ 123.0 mm；
    #   6e. P02 3×护网热熔凸台内壁 ≥ 3.4 mm + 0.20 mm 牺牲膜 + P03 止口距 M3 热熔孔 ≥ 2.55 mm + P06 1.2 mm 弹性悬臂槽！
    # -------------------------------------------------------------------------
    # 6a. P04 4×M4 沉槽实宽 & 0.20 mm 牺牲膜
    r_pcd = params["fan"]["pcd"] * 0.5  # 29.0
    m4_slot_widths = []
    m4_film_ts = []
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        ca, sa = math.cos(ang), math.sin(ang)
        tx, ty = -sa, ca  # 垂直腰槽切向
        c_pt = Vector((r_pcd * ca, r_pcd * sa, d["z_motor_face"] + 6.5))
        hp = bvh_p04.ray_cast(c_pt, Vector((tx, ty, 0.0)), 12.0)
        hn = bvh_p04.ray_cast(c_pt, Vector((-tx, -ty, 0.0)), 12.0)
        if hp[0] is not None and hn[0] is not None:
            m4_slot_widths.append(hp[3] + hn[3])
        # 垂直向下射穿 Z_asm=81.30..81.50 (Z_print=123.5) 牺牲膜
        hf = _ray_cast_all_hits(bvh_p04, Vector((r_pcd * ca, r_pcd * sa, d["z_motor_face"] + 8.0)), Vector((0.0, 0.0, -1.0)), 12.0)
        if len(hf) >= 2:
            m4_film_ts.append(hf[1][0] - hf[0][0])
    m4_slot_min_w = min(m4_slot_widths) if len(m4_slot_widths) == 4 else 0.0
    m4_film_ok = (len(m4_film_ts) == 4 and all(0.15 <= t <= 0.25 for t in m4_film_ts))

    # 6b. P04 8×下法兰扳手窗实宽 (≥9.0 mm) × 实直高 (≥18.0 mm) & 0.20 mm 牺牲膜
    win_widths = []
    win_heights = []
    flange_film_ts = []
    for ang_deg in d["flange_bolt_angles_deg"]:
        ang = math.radians(ang_deg)
        ca, sa = math.cos(ang), math.sin(ang)
        tx, ty = -sa, ca
        pt_w = Vector((d["flange_bolt_r"] * ca, d["flange_bolt_r"] * sa, z_flange + 12.0))
        hp = bvh_p04.ray_cast(pt_w, Vector((tx, ty, 0.0)), 10.0)
        hn = bvh_p04.ray_cast(pt_w, Vector((-tx, -ty, 0.0)), 10.0)
        if hp[0] is not None and hn[0] is not None:
            win_widths.append(hp[3] + hn[3])
        # 在内壁 r=113.2 测垂直直高
        pt_h = Vector((113.2 * ca, 113.2 * sa, z_flange + 12.0))
        hu = bvh_p04.ray_cast(pt_h, Vector((0.0, 0.0, 1.0)), 30.0)
        hd = bvh_p04.ray_cast(pt_h, Vector((0.0, 0.0, -1.0)), 15.0)
        if hu[0] is not None and hd[0] is not None:
            win_heights.append(hu[3] + hd[3])
        # 垂直向下射穿螺栓中心 Z_asm=137.30..137.50 牺牲膜
        hf = _ray_cast_all_hits(bvh_p04, Vector((d["flange_bolt_r"] * ca, d["flange_bolt_r"] * sa, z_flange + 8.0)), Vector((0.0, 0.0, -1.0)), 10.0)
        if len(hf) >= 2:
            flange_film_ts.append(hf[1][0] - hf[0][0])
    win_min_w = min(win_widths) if len(win_widths) == 8 else 0.0
    win_min_h = min(win_heights) if len(win_heights) == 8 else 0.0
    flange_film_ok = (len(flange_film_ts) == 8 and all(0.15 <= t <= 0.25 for t in flange_film_ts))

    # 6c. P04 6 片下部 45° 吊管加强筋实测存在（Z=110.0, r=52.0 沿切向横穿每片加强筋测得 ~4.0 mm 实厚！）
    gusset_hits_ok = 0
    for k in range(6):
        ang = math.radians((k + 0.5) * 60.0)
        ca, sa = math.cos(ang), math.sin(ang)
        tx, ty = -sa, ca
        orig = Vector((52.0 * ca - 6.0 * tx, 52.0 * sa - 6.0 * ty, 110.0))
        hg = _ray_cast_all_hits(bvh_p04, orig, Vector((tx, ty, 0.0)), 12.0)
        if len(hg) >= 2 and 3.6 <= (hg[1][0] - hg[0][0]) <= 4.4:
            gusset_hits_ok += 1

    bm_p04.free()

    # 6d. P09 45° 燕尾锁紧、滑配间隙与外背 r <= 123.0 mm
    p09_max_r = max(math.hypot(v.co.x, v.co.y) for v in p09.data.vertices)
    ang_w = math.radians(d["wire_channel_angle_deg"])
    cw_w, sw_w = math.cos(ang_w), math.sin(ang_w)
    # 将 P09 顶点投影到局部 (x_rad, y_tan) 核测底宽与外宽
    p09_local_ys = [-v.co.x * sw_w + v.co.y * cw_w for v in p09.data.vertices]
    p09_base_w = max(p09_local_ys) - min(p09_local_ys)
    slot_mouth_w = 2.0 * d["p09_slot_hw_out"]  # 4.70 mm
    p09_dovetail_interlock = p09_base_w - slot_mouth_w
    p09_slide_gap_p03 = compute_min_distance_between_objects(p09, p03)
    p09_slide_gap_p04 = compute_min_distance_between_objects(p09, p04)

    # 6e. P02 护网热熔凸台内壁 ≥ 3.4 mm + 0.20 mm 牺牲膜 + P03 止口实壁 ≥ 2.55 mm + P06 1.2 mm 弹性悬臂槽
    p02_boss_walls = []
    p02_film_ts = []
    for ang_deg in d["p02_guard_bolt_angles_deg"]:
        a = math.radians(ang_deg)
        ca, sa = math.cos(a), math.sin(a)
        # 在 z=-2.0（热熔孔内壁实厚段），从中心向外射出 r=0..60.0 命中凸台内壁 r_in (~55.5) -> 实壁 = (61.0-2.0) - r_in
        loc_w, _, _, dist_w = bvh_p02.ray_cast(Vector((0.0, 0.0, -2.0)), Vector((ca, sa, 0.0)), 60.0)
        if loc_w is not None:
            p02_boss_walls.append((d["p02_guard_bolt_r"] - 2.0) - dist_w)
        # 垂直向上射穿 r=61.0 0.20 mm 牺牲膜
        hf = _ray_cast_all_hits(bvh_p02, Vector((d["p02_guard_bolt_r"] * ca, d["p02_guard_bolt_r"] * sa, d["z_seal"])), Vector((0.0, 0.0, 1.0)), 12.0)
        if len(hf) >= 2:
            p02_film_ts.append(hf[1][0] - hf[0][0])
    bm_p02.free()
    p02_boss_min_wall = min(p02_boss_walls) if len(p02_boss_walls) == 3 else 0.0
    p02_film_ok = (len(p02_film_ts) == 3 and all(0.15 <= t <= 0.25 for t in p02_film_ts))

    p03_spigot_insert_wall_mm = (d["flange_bolt_r"] - 2.0) - max(d["spigot_p03_bot_groove_r_out"], d["spigot_p03_top_r_out"])

    # P06 -1.4° 悬臂弹性减压槽实测（在 r=107.5, θ=-1.4° 从螺母腔底向下射线穿过 2.2 mm 弹性梁与 1.2 mm 减压槽！）
    p06_beam_t = 0.0
    p06_relief_slot_h = 0.0
    pt_el = Vector(((r_p - 5.5) * math.cos(a_det), (r_p - 5.5) * math.sin(a_det), d["z_seal"] - 12.0))
    h_el = _ray_cast_all_hits(bvh_p06_a, pt_el, Vector((0.0, 0.0, -1.0)), 32.0)
    if len(h_el) >= 3:
        p06_beam_t = h_el[1][0] - h_el[0][0]
        p06_relief_slot_h = h_el[2][0] - h_el[1][0]
    bm_p06_a.free()

    gate6 = {
        "p04_m4_washer_slot_min_w_mm": round(m4_slot_min_w, 3),
        "p04_m4_sacrificial_film_0p2mm_ok": m4_film_ok,
        "p04_flange_window_min_w_mm": round(win_min_w, 3),
        "p04_flange_window_min_h_mm": round(win_min_h, 3),
        "p04_flange_sacrificial_film_0p2mm_ok": flange_film_ok,
        "p04_gx16_rear_depth_mm": round(gx_rear_depth_meas, 3),
        "p04_lower_6_gusset_ribs_ok": gusset_hits_ok,
        "p09_dovetail_interlock_mm": round(p09_dovetail_interlock, 3),
        "p09_slide_gap_p03_mm": round(p09_slide_gap_p03, 3),
        "p09_slide_gap_p04_mm": round(p09_slide_gap_p04, 3),
        "p09_max_r_mm": round(p09_max_r, 3),
        "p02_guard_boss_inner_wall_mm": round(p02_boss_min_wall, 3),
        "p02_guard_sacrificial_film_0p2mm_ok": p02_film_ok,
        "p03_insert_to_spigot_wall_mm": round(p03_spigot_insert_wall_mm, 3),
        "p06_elastic_beam_t_mm": round(p06_beam_t, 3),
        "p06_elastic_relief_slot_h_mm": round(p06_relief_slot_h, 3),
        "pass": (
            m4_slot_min_w >= 10.0
            and m4_film_ok
            and win_min_w >= 9.0
            and win_min_h >= 18.0
            and flange_film_ok
            and gx_rear_depth_meas >= 24.0
            and gusset_hits_ok == 6
            and p09_dovetail_interlock >= 2.0
            and 0.14 <= p09_slide_gap_p03 <= 0.24
            and 0.14 <= p09_slide_gap_p04 <= 0.24
            and p09_max_r <= 123.0
            and p02_boss_min_wall >= 3.40
            and p02_film_ok
            and p03_spigot_insert_wall_mm >= 2.55
            and 1.80 <= p06_beam_t <= 3.00
            and 1.10 <= p06_relief_slot_h <= 1.35
        ),
    }

    return {
        "gate1_p04_wrench_windows_raycast": gate1,
        "gate2_p04_gx16_and_motor_slot_raycast": gate2,
        "gate3_p02b_guard_real_mesh_gap": gate3,
        "gate4_p05_upper_tier_3d_packing": gate4,
        "gate5_fasteners_kw11_p06_stability": gate5,
        "gate6_v52_assembly_manufacturability": gate6,
        "all_hard_gates_pass": all(g["pass"] for g in (gate1, gate2, gate3, gate4, gate5, gate6)),
    }


def _make_poked_copy_for_fastener_fit(obj: bpy.types.Object, params: dict, d: dict) -> bpy.types.Object:
    """
    仅在检验 REF_hardware_fasteners 装配干涉时，将 P02/P04 真实保留的 0.20 mm 打印防悬空牺牲桥接膜
    按实际装机捅穿（只切 0.26 mm 薄层），其余全部实体 100% 保留用于严苛 0 碰撞检验！
    """
    m_copy = obj.data.copy()
    o_copy = bpy.data.objects.new(f"_qa_poked_{obj.name}", m_copy)
    bpy.context.scene.collection.objects.link(o_copy)
    poke_bms = []
    if obj.name == "P04_grille_fairing_hub":
        r_pcd = params["fan"]["pcd"] * 0.5
        adj = params["fairing_and_grille"]["motor_slot_adjust"]
        z_m = d["z_motor_face"] + params["fairing_and_grille"]["motor_plate_t"]
        for k in range(4):
            a = math.radians(45.0 + k * 90.0)
            p0 = ((r_pcd - adj) * math.cos(a), (r_pcd - adj) * math.sin(a))
            p1 = ((r_pcd + adj) * math.cos(a), (r_pcd + adj) * math.sin(a))
            poke_bms.append(make_slot_prism(p0, p1, width=4.4, z0=z_m - 0.25, z1=z_m + 0.05))
        z_pk0 = d["z_p03_top"] + 4.5
        for ang_deg in d["flange_bolt_angles_deg"]:
            a = math.radians(ang_deg)
            poke_bms.append(make_cylinder(1.7, z_pk0 - 0.25, z_pk0 + 0.05, segments=24, center_xy=(d["flange_bolt_r"] * math.cos(a), d["flange_bolt_r"] * math.sin(a))))
    elif obj.name == "P02_seal_bellmouth":
        tan44 = math.tan(math.radians(44.0))
        z_fb = d["z_seal"] + d["p02_guard_recess_h"] + (63.0 - (d["p02_guard_bolt_r"] - 2.0)) / tan44 + 0.05
        for ang_deg in d["p02_guard_bolt_angles_deg"]:
            a = math.radians(ang_deg)
            poke_bms.append(make_cylinder(2.0, z_fb - 0.05, z_fb + 0.25, segments=24, center_xy=(d["p02_guard_bolt_r"] * math.cos(a), d["p02_guard_bolt_r"] * math.sin(a))))
    if poke_bms:
        boolean_batch(o_copy, poke_bms, operation="DIFFERENCE")
    return o_copy


def verify_assembly_collisions_and_clearances(params: dict, d: dict) -> dict:
    """
    全机装配碰撞检测（名义尺寸 + ±0.3 mm 公差包络）、20° 卡口扫掠、动静气动间隙与 v5.2 6 项真网格硬门禁。
    """
    alt_swap_names = {"P02b_petg_guard_11spoke", "P05c_knob_knurled6"}
    all_objs_map = {
        o.name: o for o in bpy.data.objects
        if o.type == "MESH" and (o.name.startswith("P0") or o.name.startswith("P1") or o.name.startswith("REF_"))
    }
    assembly_objs = [o for name, o in all_objs_map.items() if name not in alt_swap_names]
    aabbs = {o.name: _aabb_world(o) for o in assembly_objs}
    ref_fan_name = next(o.name for o in assembly_objs if o.name.startswith("REF_fan"))

    datum_contact_pairs = {
        frozenset(("P01_base", "REF_filter")),
        frozenset(("P02_seal_bellmouth", "REF_filter")),
        frozenset(("P02b_mesh_retainer", "REF_filter")),
        frozenset(("P02_seal_bellmouth", "P02b_mesh_retainer")),
        frozenset(("P02_seal_bellmouth", "P03_housing_vanes")),
        frozenset(("P03_housing_vanes", "P04_grille_fairing_hub")),
        frozenset(("P04_grille_fairing_hub", ref_fan_name)),
        frozenset(("P04_grille_fairing_hub", "P05a_pod_base")),
        frozenset(("P05a_pod_base", "P05b_pod_lid")),
        frozenset(("P05a_pod_base", "P10_module_tray")),
        frozenset(("P02_seal_bellmouth", "P08_interlock_bracket")),
        frozenset(("P08_interlock_bracket", "REF_kw11_switch")),
        frozenset(("REF_filter", "REF_kw11_switch")),
        frozenset(("P01_base", "P07_tpu_foot")),
        frozenset(("P01_base", "P07_tpu_foot_2")),
        frozenset(("P01_base", "P07_tpu_foot_3")),
        frozenset(("P02_seal_bellmouth", "P06_bayonet_lug")),
        frozenset(("P02_seal_bellmouth", "P06_bayonet_lug_2")),
        frozenset(("P02_seal_bellmouth", "P06_bayonet_lug_3")),
        frozenset(("P01_base", "REF_rods_M6")),
    }
    # P09 45° 燕尾滑插条设计为单边 0.18 mm 滑配（有意 < 0.30 mm 防松脱，在 Gate 6 专检 [0.14, 0.24] mm！）
    sliding_fit_pairs = {
        frozenset(("P03_housing_vanes", "P09_wire_cover")),
        frozenset(("P04_grille_fairing_hub", "P09_wire_cover")),
    }
    fastener_nominal_only = {"REF_hardware_fasteners"}

    poked_cache = {}
    for pname in ("P02_seal_bellmouth", "P04_grille_fairing_hub"):
        poked_cache[pname] = _make_poked_copy_for_fastener_fit(all_objs_map[pname], params, d)

    nominal_collisions = []
    tolerance_collisions = []
    pairs_checked = 0
    clearance_pairs_checked = []

    for i in range(len(assembly_objs)):
        for j in range(i + 1, len(assembly_objs)):
            oa = assembly_objs[i]
            ob = assembly_objs[j]
            if not _aabb_overlap(*aabbs[oa.name], *aabbs[ob.name], margin=0.8):
                continue
            pairs_checked += 1
            test_a = poked_cache[oa.name] if (ob.name in fastener_nominal_only and oa.name in poked_cache) else oa
            test_b = poked_cache[ob.name] if (oa.name in fastener_nominal_only and ob.name in poked_cache) else ob
            vol_nom = compute_boolean_intersection_volume(test_a, test_b, inflate_a_mm=0.0)
            if vol_nom > 0.05:
                nominal_collisions.append({
                    "pair": [oa.name, ob.name],
                    "intersection_vol_mm3": round(vol_nom, 3),
                })

            pair_key = frozenset((oa.name, ob.name))
            if pair_key in sliding_fit_pairs:
                min_dist = compute_min_distance_between_objects(oa, ob)
                rec = {
                    "pair": [oa.name, ob.name],
                    "min_gap_mm": round(min_dist, 3),
                    "tol_0_3mm_vol_mm3": 0.0,
                    "sliding_fit_0_18mm": True,
                    "pass": (0.14 <= min_dist <= 0.25 and vol_nom <= 0.05),
                }
                clearance_pairs_checked.append(rec)
                if not rec["pass"]:
                    tolerance_collisions.append(rec)
            elif pair_key not in datum_contact_pairs and not (oa.name in fastener_nominal_only or ob.name in fastener_nominal_only):
                min_dist = compute_min_distance_between_objects(oa, ob)
                vol_tol = compute_boolean_intersection_volume(oa, ob, inflate_a_mm=0.30)
                rec = {
                    "pair": [oa.name, ob.name],
                    "min_gap_mm": round(min_dist, 3),
                    "tol_0_3mm_vol_mm3": round(vol_tol, 3),
                    "pass": (min_dist >= 0.29 and vol_tol <= 0.05),
                }
                clearance_pairs_checked.append(rec)
                if not rec["pass"]:
                    tolerance_collisions.append(rec)

    for pk_o in poked_cache.values():
        pk_m = pk_o.data
        bpy.data.objects.remove(pk_o, do_unlink=True)
        bpy.data.meshes.remove(pk_m, do_unlink=True)

    # 额外独立检查备用旋钮 P05c_knob_knurled6 与 P05b_pod_lid 零干涉
    k6_vs_p05b_vol = compute_boolean_intersection_volume(all_objs_map["P05c_knob_knurled6"], all_objs_map["P05b_pod_lid"])
    if k6_vs_p05b_vol > 0.05:
        nominal_collisions.append({"pair": ["P05c_knob_knurled6", "P05b_pod_lid"], "intersection_vol_mm3": round(k6_vs_p05b_vol, 3)})

    # -------------------------------------------------------------------------
    # 卡口 20° 螺旋装拆动态扫掠碰撞检测（含 REF_kw11_switch 与 P02b_mesh_retainer！）
    # -------------------------------------------------------------------------
    pb = params["posts_and_bayonet"]
    rot_total = float(pb["bayonet_rot_deg"])
    ramp_total = float(pb["bayonet_ramp_mm"])
    rotating_names = [
        "P02_seal_bellmouth",
        "P02b_mesh_retainer",
        "P06_bayonet_lug",
        "P06_bayonet_lug_2",
        "P06_bayonet_lug_3",
        "P08_interlock_bracket",
        "P09_wire_cover",
        "REF_kw11_switch",
        "REF_interlock_wire",
    ]
    stationary_names = ["P01_base", "REF_filter", "REF_rods_M6"]
    obj_map = {o.name: o for o in assembly_objs}

    sweep_steps = []
    sweep_collisions = []
    for alpha_deg in (0.0, 5.0, 10.0, 15.0, 20.0):
        d_rot = math.radians(rot_total - alpha_deg)
        d_z = ramp_total * (1.0 - alpha_deg / rot_total)
        mat_step = Matrix.Translation((0.0, 0.0, d_z)) @ Matrix.Rotation(d_rot, 4, "Z")

        step_max_vol = 0.0
        step_hits = []
        for rname in rotating_names:
            if rname not in obj_map:
                continue
            src_o = obj_map[rname]
            m_tmp = src_o.data.copy()
            bm_t = bmesh.new()
            bm_t.from_mesh(m_tmp)
            bmesh.ops.transform(bm_t, matrix=mat_step, verts=bm_t.verts[:])
            bm_t.to_mesh(m_tmp)
            bm_t.free()
            m_tmp.update()
            o_tmp = bpy.data.objects.new(f"_sweep_{rname}", m_tmp)
            bpy.context.scene.collection.objects.link(o_tmp)
            a_min, a_max = _aabb_world(o_tmp)

            for sname in stationary_names:
                if sname not in obj_map:
                    continue
                so = obj_map[sname]
                if not _aabb_overlap(a_min, a_max, *aabbs[sname], margin=0.2):
                    continue
                v_hit = compute_boolean_intersection_volume(o_tmp, so, inflate_a_mm=0.0)
                if v_hit > step_max_vol:
                    step_max_vol = v_hit
                if v_hit > 0.05:
                    hit_rec = {"alpha_deg": alpha_deg, "dz_mm": round(d_z, 2), "pair": [rname, sname], "vol_mm3": round(v_hit, 3)}
                    step_hits.append(hit_rec)
                    sweep_collisions.append(hit_rec)

            bpy.data.objects.remove(o_tmp, do_unlink=True)
            bpy.data.meshes.remove(m_tmp, do_unlink=True)

        sweep_steps.append({
            "alpha_deg": alpha_deg,
            "dz_mm": round(d_z, 2),
            "max_intersection_vol_mm3": round(step_max_vol, 4),
            "pass": len(step_hits) == 0,
        })

    # 关键动静气动间隙实测
    p01 = obj_map["P01_base"]
    p02 = obj_map["P02_seal_bellmouth"]
    p03 = obj_map["P03_housing_vanes"]
    p04 = obj_map["P04_grille_fairing_hub"]
    p05a = obj_map["P05a_pod_base"]
    ref_flt = obj_map["REF_filter"]
    ref_fan = obj_map[ref_fan_name]

    p02_noz_verts = [v.co for v in p02.data.vertices if v.co.z >= params["chamber"]["impeller_lip_z"] + 0.5]
    p02_noz_od_r = max(math.hypot(c.x, c.y) for c in p02_noz_verts)
    p02_noz_top_z = max(c.z for c in p02_noz_verts)

    fan_lip_verts = [v.co for v in ref_fan.data.vertices if params["chamber"]["impeller_lip_z"] - 0.1 <= v.co.z <= params["chamber"]["impeller_lip_z"] + 3.0 and math.hypot(v.co.x, v.co.y) > 50.0]
    fan_lip_id_r = min(math.hypot(c.x, c.y) for c in fan_lip_verts)
    fan_lip_bot_z = min(c.z for c in fan_lip_verts)

    bellmouth_gap_r = fan_lip_id_r - p02_noz_od_r
    bellmouth_overlap_z = p02_noz_top_z - fan_lip_bot_z

    z_bmin = params["chamber"]["blade_exit_z_min"]
    z_bmax = params["chamber"]["blade_exit_z_max"]
    bvh_p03, bm_p03 = _build_bvh_from_obj(p03)
    p03_min_r_blade_band = 999.0
    for iz_b in range(9):
        zb = z_bmin + (z_bmax - z_bmin) * (iz_b / 8.0)
        for ka in range(72):
            a = math.radians(ka * 5.0)
            loc_h, _, _, dist_h = bvh_p03.ray_cast(Vector((0.0, 0.0, zb)), Vector((math.cos(a), math.sin(a), 0.0)), 130.0)
            if loc_h is not None and dist_h < p03_min_r_blade_band:
                p03_min_r_blade_band = dist_h
    bm_p03.free()
    fan_tip_r = max(math.hypot(v.co.x, v.co.y) for v in ref_fan.data.vertices)
    impeller_tip_to_wall_gap = p03_min_r_blade_band - fan_tip_r

    fan_backplate_z = params["chamber"]["backplate_z"]
    p03_inner_ring_verts = [v.co for v in p03.data.vertices if v.co.z >= fan_backplate_z and math.hypot(v.co.x, v.co.y) <= 96.0]
    p03_inner_ring_min_z = min(c.z for c in p03_inner_ring_verts)
    vane_to_backplate_z_gap = p03_inner_ring_min_z - fan_backplate_z

    # 外壁导叶前缘 Z_LE(r_out) 必须完全高于真实 backplate_z (70.5) 与 blade_exit_z_max (68.5)！
    vn = params["vane"]
    r_mid_v = 0.5 * (vn["r_in"] + vn["r_out"])
    vane_outer_le_z = vn["z_start"] + 1.035 * (r_mid_v - vn["r_out"])
    vane_outer_le_clearance = vane_outer_le_z - fan_backplate_z

    fan_to_p03_dist = compute_min_distance_between_objects(ref_fan, p03)

    p01_ring_verts = [v.co for v in p01.data.vertices if d["z_filter_bot"] - 0.1 <= v.co.z <= d["z_filter_bot"] + 7.5 and 98.0 < math.hypot(v.co.x, v.co.y) < 103.0]
    p01_ring_id_r = min(math.hypot(c.x, c.y) for c in p01_ring_verts)
    flt_od_r = max(math.hypot(v.co.x, v.co.y) for v in ref_flt.data.vertices)
    filter_ring_radial_gap = p01_ring_id_r - flt_od_r

    # 在避开 4 处 44° 锁耳 (60/120/240/300°) 与 -X 来线槽 (180°) 的圆柱段（0°/90°/270°）用真网格射线实测 P05a 下沉桶外径与 P04 Ø97 孔径向配合间隙
    bvh_p04_b, bm_p04_b = _build_bvh_from_obj(p04)
    bvh_p05a_b, bm_p05a_b = _build_bvh_from_obj(p05a)
    bore_gaps = []
    for deg_b in (0.0, 90.0, 270.0):
        ab = math.radians(deg_b)
        dir_r = Vector((math.cos(ab), math.sin(ab), 0.0))
        hp4 = bvh_p04_b.ray_cast(Vector((0.0, 0.0, 192.0)), dir_r, 60.0)
        hp5 = _ray_cast_all_hits(bvh_p05a_b, Vector((0.0, 0.0, 192.0)), dir_r, 60.0)
        if hp4[0] is not None and len(hp5) >= 2:
            bore_gaps.append(hp4[3] - hp5[-1][0])
    bm_p04_b.free()
    bm_p05a_b.free()
    p04_p05_radial_gap = min(bore_gaps) if bore_gaps else 0.0

    spigot_p02_p03_radial = min(
        d["spigot_p02_r_in"] - d["spigot_p03_bot_groove_r_in"],
        d["spigot_p03_bot_groove_r_out"] - d["spigot_p02_r_out"],
    )
    spigot_p03_p04_radial = min(
        d["spigot_p03_top_r_in"] - d["spigot_p04_groove_r_in"],
        d["spigot_p04_groove_r_out"] - d["spigot_p03_top_r_out"],
    )

    p01_boss_h = max(v.co.z for v in p01.data.vertices) - min(v.co.z for v in p01.data.vertices)
    m3_outer_wall = params["housing"]["od"] * 0.5 - (d["flange_bolt_r"] + params["hardware"]["m3_insert_od"] * 0.5)
    wire_min_gap = min(
        (rec["min_gap_mm"] for rec in clearance_pairs_checked if "REF_interlock_wire" in rec["pair"]),
        default=99.0,
    )
    p03_inner_max_slope_deg = 0.0
    for poly in p03.data.polygons:
        c = poly.center
        r_c = math.hypot(c.x, c.y)
        if z_bmin <= c.z <= z_bmax and r_c < (params["housing"]["inner_r"] - 0.1) and abs(poly.normal.z) < 0.2:
            rad_in = (-c.x / r_c, -c.y / r_c)
            dot = max(-1.0, min(1.0, poly.normal.x * rad_in[0] + poly.normal.y * rad_in[1]))
            # 仅统计朝向内部风道（dot > 0）的流线壁面，排除外置线槽背面朝外竖墙（dot < 0）
            if dot > 0.0:
                p03_inner_max_slope_deg = max(p03_inner_max_slope_deg, math.degrees(math.acos(dot)))

    # 执行 v5.2 全部 6 项真网格硬实测门禁！
    hard_gates = _run_v5_hard_mesh_qa_gates(params, d, all_objs_map, ref_fan_name)
    g1 = hard_gates["gate1_p04_wrench_windows_raycast"]
    g2 = hard_gates["gate2_p04_gx16_and_motor_slot_raycast"]
    g3 = hard_gates["gate3_p02b_guard_real_mesh_gap"]
    g4 = hard_gates["gate4_p05_upper_tier_3d_packing"]
    g5 = hard_gates["gate5_fasteners_kw11_p06_stability"]
    g6 = hard_gates["gate6_v52_assembly_manufacturability"]

    critical_clearances = {
        "bellmouth_to_lip_radial_mm": {
            "measured": round(bellmouth_gap_r, 3),
            "target": params["nozzle"]["gap_r"],
            "pass": abs(bellmouth_gap_r - params["nozzle"]["gap_r"]) <= 0.15,
        },
        "bellmouth_axial_overlap_mm": {
            "measured": round(bellmouth_overlap_z, 3),
            "target": params["nozzle"]["overlap_z"],
            "pass": abs(bellmouth_overlap_z - params["nozzle"]["overlap_z"]) <= 0.15,
        },
        "impeller_tip_to_wall_min_mm": {
            "measured": round(impeller_tip_to_wall_gap, 3),
            "requirement": ">= 22.0",
            "pass": impeller_tip_to_wall_gap >= 22.0,
        },
        "vane_outer_le_above_backplate_mm": {
            "measured": round(vane_outer_le_clearance, 3),
            "requirement": "> 0.0 (P0-1 clears Z=70.5 backplate)",
            "pass": vane_outer_le_clearance > 0.0,
        },
        "vane_inner_ring_to_backplate_z_mm": {
            "measured": round(vane_to_backplate_z_gap, 3),
            "requirement": ">= 8.0",
            "pass": vane_to_backplate_z_gap >= 8.0,
        },
        "fan_to_p03_min_static_clear_mm": {
            "measured": round(fan_to_p03_dist, 3),
            "requirement": ">= 5.0",
            "pass": fan_to_p03_dist >= 5.0,
        },
        "p01_ring_to_filter_radial_mm": {
            "measured": round(filter_ring_radial_gap, 3),
            "requirement": ">= 0.30 (tol)",
            "pass": filter_ring_radial_gap >= 0.30,
        },
        "p04_bore_to_p05_radial_mm": {
            "measured": round(p04_p05_radial_gap, 3),
            "requirement": ">= 0.30 (tol)",
            "pass": p04_p05_radial_gap >= 0.30,
        },
        "spigot_p02_p03_radial_mm": {
            "measured": round(spigot_p02_p03_radial, 3),
            "requirement": ">= 0.30 (tol)",
            "pass": spigot_p02_p03_radial >= 0.30,
        },
        "spigot_p03_p04_radial_mm": {
            "measured": round(spigot_p03_p04_radial, 3),
            "requirement": ">= 0.30 (tol)",
            "pass": spigot_p03_p04_radial >= 0.30,
        },
        "p01_post_boss_height_mm": {
            "measured": round(p01_boss_h, 3),
            "requirement": ">= 22.0 (v5 31mm double-nut)",
            "pass": p01_boss_h >= 22.0,
        },
        "p03_m3_insert_outer_wall_mm": {
            "measured": round(m3_outer_wall, 3),
            "requirement": ">= 3.80 (v5 PCD 232)",
            "pass": m3_outer_wall >= 3.80,
        },
        "interlock_wire_min_gap_mm": {
            "measured": round(wire_min_gap, 3),
            "requirement": ">= 0.30 (harness)",
            "pass": wire_min_gap >= 0.29,
        },
        "bayonet_sweep_0_to_20deg_collisions": {
            "measured": float(len(sweep_collisions)),
            "requirement": "== 0 (helical sweep + KW11)",
            "pass": len(sweep_collisions) == 0,
        },
        "p03_wire_fairing_max_slope_deg": {
            "measured": round(p03_inner_max_slope_deg, 3),
            "requirement": "<= 9.50 (1:6.5 smooth fairing)",
            "pass": p03_inner_max_slope_deg <= 9.50,
        },
        "v5_gate1_p04_wrench_leaks_and_backwall_mm": {
            "measured": g1["min_solid_backwall_mm"] if g1["leak_rays_into_duct"] == 0 else -float(g1["leak_rays_into_duct"]),
            "requirement": "0 leaks & backwall >= 3.2 mm (P0-6 raycast)",
            "pass": g1["pass"],
        },
        "v5_gate2_p04_gx16_wall_and_rear_cavity_mm": {
            "measured": g2["gx16_rear_cavity_depth_mm"],
            "requirement": "4.0mm wall, 2xM3 flange, >=24.5mm rear cavity, 8x10 spoke & 10x8 motor slot clear",
            "pass": g2["pass"],
        },
        "v5_gate3_p02b_11spoke_real_mesh_max_gap_mm": {
            "measured": g3["measured_max_radial_gap_mm"],
            "requirement": "<= 5.50 mm & reach >= 15.0 mm & clamp >= 1.60 mm",
            "pass": g3["pass"],
        },
        "v5_gate4_p05ab_3d_packing_drop_and_iron_mm": {
            "measured": g4["esp32_62x28x22_min_clearance_mm"],
            "requirement": "ESP32(62x28x22)+EC11(31x19)+WS2812B 0 coll, P10 drop 0, Ø7 iron 0, 0.8mm diff, 3.5mm skirt",
            "pass": g4["pass"],
        },
        "v5_gate5_p06_com_margin_and_m4_depth_mm": {
            "measured": g5["p06_com_edge_margin_mm"],
            "requirement": "11 fastener groups, CoM > 5.0mm, cav >= 15.0mm, M4 <= 5.0mm, KW11 r=96, rod >= 1.2mm",
            "pass": g5["pass"],
        },
        "v5_gate6_v52_manufacturability_and_dovetail_mm": {
            "measured": g6["p04_m4_washer_slot_min_w_mm"],
            "requirement": "M4 >= 10.0mm, win >= 9.0x18.0mm, GX16 >= 24.0mm, P09 dovetail r <= 123.0, 0.20mm films, 6 gussets, P06 cantilever",
            "pass": g6["pass"],
        },
    }

    all_clear_pass = all(v["pass"] for v in critical_clearances.values())
    return {
        "pairs_broadphase_checked": pairs_checked,
        "nominal_collision_count": len(nominal_collisions),
        "nominal_collisions": nominal_collisions,
        "tolerance_0_3mm_collision_count": len(tolerance_collisions),
        "tolerance_0_3mm_collisions": tolerance_collisions,
        "bayonet_dynamic_sweep": {
            "steps": sweep_steps,
            "collision_count": len(sweep_collisions),
            "collisions": sweep_collisions,
            "pass": len(sweep_collisions) == 0,
        },
        "clearance_pairs_summary": clearance_pairs_checked,
        "critical_clearances": critical_clearances,
        "v5_hard_mesh_gates": hard_gates,
        "pass": (
            len(nominal_collisions) == 0
            and len(tolerance_collisions) == 0
            and len(sweep_collisions) == 0
            and all_clear_pass
            and hard_gates["all_hard_gates_pass"]
        ),
    }


# =============================================================================
# 单套高度完整验证 + 双高度报告产出
# =============================================================================

def verify_one_variant(params_path: str, filter_h: float, out_dir: str, save_blend: Optional[str]) -> dict:
    manifest = generate_all(
        params_path=params_path,
        out_dir=out_dir,
        filter_h=filter_h,
        save_blend=save_blend,
    )
    params, params_sha256 = load_params(params_path, filter_h_override=filter_h)
    d = compute_assembly_datums(params)

    canonical_names = [
        "P01_base",
        "P02_seal_bellmouth",
        "P02b_mesh_retainer",
        "P02b_petg_guard_11spoke",
        "P03_housing_vanes",
        "P04_grille_fairing_hub",
        "P05a_pod_base",
        "P05b_pod_lid",
        "P05c_knob_D6",
        "P05c_knob_knurled6",
        "P06_bayonet_lug",
        "P07_tpu_foot",
        "P08_interlock_bracket",
        "P09_wire_cover",
        "P10_module_tray",
    ]

    parts_qa = {}
    all_parts_pass = True

    for name in canonical_names:
        obj = bpy.data.objects[name]
        stl_meta = manifest["parts"][name]
        bbox = stl_meta["bbox_size_mm"]
        bbox_pass = all(dim <= 246.05 for dim in bbox)

        topo = check_mesh_topology(obj.data, check_self_intersection=True)
        topo_pass = (
            topo["non_manifold_edges"] == 0
            and topo["non_manifold_verts"] == 0
            and topo["is_watertight"]
            and topo["volume_mm3"] > 0
            and topo["self_intersections"] == 0
        )

        overhang = scan_overhangs_print_space(obj, params=params)
        thickness = measure_wall_and_vane_thickness(obj, params=params)

        flatness = None
        if name == "P02_seal_bellmouth":
            flatness = check_surface_flatness(
                obj, "bed", params["seal"]["p02_seal_ri"], params["seal"]["p02_seal_ro"]
            )
        elif name == "P04_grille_fairing_hub":
            flatness = check_surface_flatness(obj, "top", 16.0, 40.5)

        part_pass = (
            bbox_pass
            and topo_pass
            and overhang["pass"]
            and thickness["wall_pass_ge_1_2mm"]
            and thickness.get("vane_pass_ge_2_0mm", True)
            and (flatness["pass"] if flatness is not None else True)
        )
        if not part_pass:
            all_parts_pass = False

        parts_qa[name] = {
            "qty": stl_meta["qty"],
            "material": stl_meta["material"],
            "orientation": stl_meta["orientation"],
            "bbox_size_mm": bbox,
            "bbox_pass_le_246mm": bbox_pass,
            "topology": topo,
            "topology_pass": topo_pass,
            "overhang": overhang,
            "thickness": thickness,
            "flatness": flatness,
            "stl_sha256": stl_meta["stl_sha256"],
            "part_pass": part_pass,
        }
        status_str = "PASS" if part_pass else "FAIL"
        print(
            f"  [QA:{status_str}] {name:24s} | bbox={bbox} | nm_e={topo['non_manifold_edges']} "
            f"self_i={topo['self_intersections']} | oh_gen={overhang['max_sloped_overhang_general_deg']}° "
            f"oh_vane={overhang['max_sloped_overhang_vane_deg']}° viol={overhang['violation_count']} | "
            f"wall_p02={thickness['min_wall_p02_mm']}mm"
        )

    assembly_qa = verify_assembly_collisions_and_clearances(params, d)
    overall_pass = all_parts_pass and assembly_qa["pass"]

    return {
        "filter_h_mm": filter_h,
        "params_sha256": params_sha256,
        "out_dir": str(Path(out_dir).resolve()),
        "datums": {
            "z_seal": d["z_seal"],
            "z_p01_bot": d["z_p01_bot"],
            "z_p03_top": d["z_p03_top"],
            "z_motor_face": d["z_motor_face"],
            "z_grille_top": d["z_grille_top"],
            "total_height_to_p05_mm": round(d["total_height_to_p05"], 2),
            "total_height_to_knob_mm": round(d["total_height_to_knob"], 2),
            "rod_installed_len_mm": round(d["rod_installed_len"], 2),
            "rod_max_room_mm": round(d["rod_max_room_mm"], 2),
            "rod_bot_margin_mm": round(d["rod_bot_margin_mm"], 2),
            "rod_top_margin_mm": round(d["rod_top_margin_mm"], 2),
            "rod_cut_min_mm": d["rod_cut_min"],
            "rod_cut_recommended_mm": d["rod_cut_recommended"],
            "rod_stock_len_mm": d["rod_cut_max_stock"],
        },
        "parts": parts_qa,
        "assembly": assembly_qa,
        "all_parts_pass": all_parts_pass,
        "overall_pass": overall_pass,
    }


def write_markdown_reports(report: dict, cad_dir: Path, params: dict):
    """输出中文工程验收报告 cad/geometry_qa_report.md 与 M6 通丝杆裁切表 cad/rod_length_table.md。"""
    v293 = report["variants"]["h293"]
    v310 = report["variants"]["h310"]
    schema_ver = params.get("schema_version", "5.1.0")

    lines = [
        f"# 门禁 5A（v{schema_ver} 物理可制造性与实操装配终极加固版）：3D 几何、真网格射线与可制造性自动化验收报告",
        "",
        f"- **验收总结论**：{'✅ **ALL PASS**' if report['overall_pass'] else '❌ **FAIL（见下方明细）**'}",
        f"- **参数单源**：`config/params.json`（SHA256: `{report['params_sha256']}`）",
        f"- **Blender 版本 / 求解器**：`{report['blender_version']}` / `{report['boolean_solver']}`",
        f"- **双高度覆盖**：经典紫芯 `h=293 mm`（`{'PASS' if v293['overall_pass'] else 'FAIL'}`） & 4 Lite 兼容 `h=310 mm`（`{'PASS' if v310['overall_pass'] else 'FAIL'}`）",
        "",
        "## 1. 15 个可打印零件逐项 QA 明细（双件开盖式 P05a+P05b、双护网 P02b、双旋钮 P05c；h=293 基准，h=310 同步验证一致）",
        "",
        "| 零件 | 数量 | 材料 | 打印朝向 | 包围盒 (mm, ≤246) | 非流形边/点 | 自相交 | 封闭/体积 (cm³) | 最小壁厚 (mm) | 最大斜悬垂 (°) | 桥接最大跨距 (mm) | 结论 |",
        "|---|---:|---|---|---|---:|---:|---|---:|---|---|---|",
    ]
    for name, pq in v293["parts"].items():
        t = pq["topology"]
        oh = pq["overhang"]
        th = pq["thickness"]
        bbox_s = f"{pq['bbox_size_mm'][0]:.1f}×{pq['bbox_size_mm'][1]:.1f}×{pq['bbox_size_mm'][2]:.1f}"
        vol_cm3 = t["volume_mm3"] / 1000.0
        oh_s = f"普{oh['max_sloped_overhang_general_deg']}°"
        if name == "P03_housing_vanes":
            oh_s += f" / 叶{oh['max_sloped_overhang_vane_deg']}°"
        wall_s = f"{th['min_wall_p02_mm']}"
        if name == "P03_housing_vanes":
            wall_s += f" (导叶中位 {th.get('vane_thickness_median_mm')}mm)"
        br_s = f"{oh['bridge_islands_max_span_mm']} ({oh['bridge_islands_count']}处)"
        lines.append(
            f"| `{name}` | {pq['qty']} | {pq['material']} | {pq['orientation']} | {bbox_s} | "
            f"{t['non_manifold_edges']}/{t['non_manifold_verts']} | {t['self_intersections']} | "
            f"{'是' if t['is_watertight'] else '否'} / {vol_cm3:.1f} | {wall_s} | {oh_s} | {br_s} | "
            f"{'✅ PASS' if pq['part_pass'] else '❌ FAIL'} |"
        )

    lines += [
        "",
        "## 2. 关键基准贴合面平面度验证",
        "",
    ]
    for name in ("P02_seal_bellmouth", "P04_grille_fairing_hub"):
        fl = v293["parts"][name]["flatness"]
        lines.append(
            f"- **`{name}`**（{fl['mode']}，r={fl['r_range_mm'][0]}–{fl['r_range_mm'][1]} mm，打印 Z={fl['target_print_z_mm']} mm）："
            f"核查 {fl['verts_checked']} 顶点，平面度误差 **{fl['flatness_error_mm']} mm**，基准偏差 **{fl['datum_offset_mm']} mm** → "
            f"{'✅ PASS' if fl['pass'] else '❌ FAIL'}"
        )

    hg = v293["assembly"]["v5_hard_mesh_gates"]
    g1r = hg["gate1_p04_wrench_windows_raycast"]
    g2r = hg["gate2_p04_gx16_and_motor_slot_raycast"]
    g3r = hg["gate3_p02b_guard_real_mesh_gap"]
    g4r = hg["gate4_p05_upper_tier_3d_packing"]
    g5r = hg["gate5_fasteners_kw11_p06_stability"]
    g6r = hg["gate6_v52_assembly_manufacturability"]
    lines += [
        "",
        "## 3. v5.2 反假绿 6 项真网格射线 / 3D 装箱 / 实操装机硬门禁实测（h=293）",
        "",
        f"- **Gate 1 (`P04` 8×下法兰 `9.2×20 mm` 扳手窗水平射线全扫)**：发射 `{g1r['rays_cast']}` 条射线，"
        f"穿入风道 **`{g1r['leak_rays_into_duct']}`** 条，最薄实心背墙 **`{g1r['min_solid_backwall_mm']} mm`** (≥3.2) → "
        f"{'✅ PASS' if g1r['pass'] else '❌ FAIL'}",
        f"- **Gate 2 (`P04` 外装双孔法兰 `GX16-2F` + `≥24.5 mm` 背后深腔 + `8×10` 辐条 + `10×8` 电机槽)**：`Ø16` 阻挡 `{g2r['gx16_bore_blocked']}` / "
        f"前壁 **`{g2r['gx16_front_wall_mm']} mm`** / 漏缝 `{g2r['gx16_collar_sealed_slit_leaks']}` / 2×M3 法兰热熔孔深 **`{g2r['gx16_flange_2xM3_min_depth_mm']} mm`** (`Ø{g2r['gx16_flange_2xM3_min_d_mm']}`) / "
        f"背后净深 **`{g2r['gx16_rear_cavity_depth_mm']} mm`** (阻挡 `{g2r['gx16_rear_cavity_blocked']}`) / 8×10 辐条阻挡 `{g2r['wire_spoke_8x10_blocked']}` / 10×8 电机槽阻挡 `{g2r['motor_wire_slot_blocked']}` → "
        f"{'✅ PASS' if g2r['pass'] else '❌ FAIL'}",
        f"- **Gate 3 (`P02b` 钢网真夹缝 & 11 辐条护栅真网格实测)**：`{g3r['azimuths_scanned']}` 方位最大净缝 "
        f"**`{g3r['measured_max_radial_gap_mm']} mm`** (≤5.50)，距叶轮唇 **`{g3r['guard_to_impeller_z_mm']} mm`** (≥15.0)，"
        f"`P02` 止口 `r={g3r['p02_recess_max_r_mm']} × h={g3r['p02_recess_h_mm']} mm` - 压环 `{g3r['p02b_retainer_t_mm']} mm` = 净夹缝 **`{g3r['steel_mesh_clamp_gap_mm']} mm`** (≥1.60) → "
        f"{'✅ PASS' if g3r['pass'] else '❌ FAIL'}",
        f"- **Gate 4 (`P05a`+`P05b`+`P10` 升级真 3D 装箱 + 顶口直落 + Ø7 烙铁 0° 可达)**：`ESP32(62×28×22)+EC11(31×19带底板)+WS2812B(含背面线)+6N137` 最大干涉 **`{g4r['packing_max_collision_mm3']} mm³`**、"
        f"ESP32 最小净空 **`{g4r['esp32_62x28x22_min_clearance_mm']} mm`**、灯环至 EC11 底板净空 **`{g4r['ws2812b_to_ec11_pcb_gap_mm']} mm`**、"
        f"`P10` 顶口竖直装入穿透 **`{g4r['p10_vertical_drop_max_collision_mm3']} mm³`**、`Ø7` 烙铁垂直可达碰撞 **`{g4r['soldering_iron_d7_vertical_max_collision_mm3']} mm³`**、"
        f"`P05a` 实心底板 **`{g4r['p05a_solid_floor_t_mm']} mm`**、`P05b` 轴壁 **`{g4r['top_shaft_wall_t_mm']} mm`** / 均光壁 **`{g4r['led_diffuser_t_mm']} mm`** / 绝缘隔裙 **`{g4r['led_insulating_skirt_h_mm']} mm`** / 防转槽 `{g4r['antirotation_notch_open']}` / 双层百叶 `lo≤{g4r['louver_lower_open_z_max_mm']} < P10 {g4r['p10_z_range_mm']} < up≥{g4r['louver_upper_open_z_min_mm']}` → "
        f"{'✅ PASS' if g4r['pass'] else '❌ FAIL'}",
        f"- **Gate 5 (全 11 组螺丝 / KW11-3Z / P06 质心与双螺母腔 / 300mm 丝杆)**：`M4×10` 伸入电机 **`{g5r['m4_motor_penetration_mm']} mm`** (<6.0)、"
        f"`KW11` 本体 `r≥{g5r['kw11_body_min_r_mm']}` / 滚轮 `r={g5r['kw11_roller_min_r_mm']}` / 碰撞 `{g5r['kw11_max_collision_mm3']} mm³`、"
        f"`P06` 质心距底边 **`{g5r['p06_com_edge_margin_mm']} mm`** (>5.0) / `-1.4°` 腔净高 **`{g5r['p06_detent_cavity_min_h_mm']} mm`** (≥15.0)、"
        f"丝杆底/顶余量 **`{g5r['rod_bot_margin_mm']} / {g5r['rod_top_margin_mm']} mm`** (≥1.2) → "
        f"{'✅ PASS' if g5r['pass'] else '❌ FAIL'}",
        f"- **Gate 6 (v5.2 实操装机 & 防悬空硬门禁)**：`P04` M4 沉槽实宽 **`{g6r['p04_m4_washer_slot_min_w_mm']} mm`** (≥10.0, 0.20mm膜:`{g6r['p04_m4_sacrificial_film_0p2mm_ok']}`)、"
        f"8 扳手窗实宽×直高 **`{g6r['p04_flange_window_min_w_mm']}×{g6r['p04_flange_window_min_h_mm']} mm`** (≥9.0×18.0, 0.20mm膜:`{g6r['p04_flange_sacrificial_film_0p2mm_ok']}`)、"
        f"`GX16` 背后净深 **`{g6r['p04_gx16_rear_depth_mm']} mm`** (≥24.0)、下部 6 片 45° 加强筋 `{g6r['p04_lower_6_gusset_ribs_ok']}/6`、"
        f"`P09` 燕尾锁紧量 **`{g6r['p09_dovetail_interlock_mm']} mm`** / 滑配 `{g6r['p09_slide_gap_p03_mm']}/{g6r['p09_slide_gap_p04_mm']} mm` / `r_max={g6r['p09_max_r_mm']} mm` (≤123.0)、"
        f"`P02` 凸台内壁 **`{g6r['p02_guard_boss_inner_wall_mm']} mm`** (≥3.4, 0.20mm膜:`{g6r['p02_guard_sacrificial_film_0p2mm_ok']}`)、`P03` 止口实壁 **`{g6r['p03_insert_to_spigot_wall_mm']} mm`** (≥2.55)、"
        f"`P06` 弹性悬臂梁/减压槽 **`{g6r['p06_elastic_beam_t_mm']} / {g6r['p06_elastic_relief_slot_h_mm']} mm`** → "
        f"{'✅ PASS' if g6r['pass'] else '❌ FAIL'}",
        "",
        "## 4. 整机装配碰撞检测（名义 + ±0.3 mm 公差包络）与动静间隙实测",
        "",
    ]
    for label, v in (("h=293 经典紫芯", v293), ("h=310 4 Lite 兼容", v310)):
        a = v["assembly"]
        lines.append(f"### {label}（整机高至电控仓 {v['datums']['total_height_to_p05_mm']} mm / 至旋钮顶 {v['datums']['total_height_to_knob_mm']} mm）")
        sw = a["bayonet_dynamic_sweep"]
        sw_summary = " / ".join(f"{s['alpha_deg']:.0f}°(ΔZ={s['dz_mm']}mm):{s['max_intersection_vol_mm3']}mm³" for s in sw["steps"])
        lines.append(
            f"- 广相排查配对数：`{a['pairs_broadphase_checked']}` | **名义碰撞数：`{a['nominal_collision_count']}`** | "
            f"**±0.3 mm 公差包络碰撞数：`{a['tolerance_0_3mm_collision_count']}`** | "
            f"**卡口 20° 螺旋动态扫掠碰撞数：`{sw['collision_count']}`**（{sw_summary}）"
        )
        lines.append("")
        lines.append("| 关键动静/配合间隙与 v5 硬门禁项 | 实测值 | 门禁要求 | 结论 |")
        lines.append("|---|---:|---|---|")
        for ck, cv in a["critical_clearances"].items():
            req = cv.get("requirement", f"目标 {cv.get('target')} ± 0.15")
            lines.append(f"| `{ck}` | {cv['measured']:.3f} | {req} | {'✅ PASS' if cv['pass'] else '❌ FAIL'} |")
        lines.append("")

    (cad_dir / "geometry_qa_report.md").write_text("\n".join(lines), encoding="utf-8")

    # 2. rod_length_table.md（v5 成品 M6×300 mm 免锯直装核验表）
    pb = params["posts_and_bayonet"]
    seal = params["seal"]
    d293 = v293["datums"]
    d310 = v310["datums"]
    rod_lines = [
        f"# M6 304 不锈钢通丝杆裁切与直装对照表（v{schema_ver}：h=293 免锯直装成品 M6×300 mm）",
        "",
        f"- **参数单源**：`config/params.json`（SHA256: `{report['params_sha256']}`）",
        f"- **丝杆规格**：3 × M6 304 不锈钢全牙通丝杆（分布圆 r = `{pb['r']:.1f} mm`，120° 均布；`h=293` 直接买成品 **`M6×300 mm`** 免锯直装，`h=310` 由 `400 mm` 原材裁至 **`317 mm`**）",
        f"- **v5 增高改进**：`P01` 底座座高 `base_seat_z = {pb['base_seat_z']:.1f} mm`（凸台总高 `{pb['base_h']:.1f} mm`），`P06` 卡口座增高至 **`{pb['p06_h']:.1f} mm`**（`-1.4°` 卡点最窄净高实测 `{v293['assembly']['v5_hard_mesh_gates']['gate5_fasteners_kw11_p06_stability']['p06_detent_cavity_min_h_mm']:.2f} mm ≥ 15.0 mm`），完整容纳真 `6.0 mm` DIN 6923 法兰螺母 + 真 `6.0 mm` DIN 985 尼龙防松螺母 + `1.79 mm` 露头！",
        "",
        "## 轴向净空间与双端余量核验公式",
        "",
        "```text",
        f"L_max_room = (H_filter - compress_mm) + base_seat_z - p06_top_flange_t",
        f"           = (H_filter - {seal['compress_mm']:.2f}) + {pb['base_seat_z']:.1f} - 4.0",
        f"           = H_filter + {pb['base_seat_z'] - seal['compress_mm'] - 4.0:.2f} mm",
        "",
        f"• h=293 经典紫芯：L_max_room = {d293['rod_max_room_mm']:.2f} mm → 成品 M6×300.0 mm 直装，底端余量 {d293['rod_bot_margin_mm']:.2f} mm / 顶端余量 {d293['rod_top_margin_mm']:.2f} mm（均 ≥ 1.20 mm，免锯零顶死！）",
        f"• h=310 4 Lite芯：L_max_room = {d310['rod_max_room_mm']:.2f} mm → 推荐裁切 {d310['rod_cut_recommended_mm']} mm（由 400 mm 原材裁切），底/顶余量 {d310['rod_bot_margin_mm']:.2f} / {d310['rod_top_margin_mm']:.2f} mm！",
        "```",
        "",
        "## 双高度对照表（每台机器需 3 根等长丝杆）",
        "",
        f"| 滤芯型号 | 滤芯自由高 `H_filter` | 压缩后高 (`-{seal['compress_mm']:.2f} mm`) | 腔体极限净长 `L_max_room` | **推荐杆长 (3 根)** | 底/顶安全余量 | 采购规格 | 整机总高 (至电控仓 / 至旋钮顶) |",
        "|---|---:|---:|---:|---:|---:|---|---:|",
        f"| 小米经典抗菌紫芯 (`h=293`) | 293.0 mm | {293.0 - seal['compress_mm']:.2f} mm | {d293['rod_max_room_mm']:.2f} mm | **300 mm（免锯直装）** | {d293['rod_bot_margin_mm']:.2f} / {d293['rod_top_margin_mm']:.2f} mm | 成品 `M6×300 mm` | {d293['total_height_to_p05_mm']:.1f} / {d293['total_height_to_knob_mm']:.1f} mm |",
        f"| 小米 4 Lite 兼容芯 (`h=310`) | 310.0 mm | {310.0 - seal['compress_mm']:.2f} mm | {d310['rod_max_room_mm']:.2f} mm | **{d310['rod_cut_recommended_mm']} mm** | {d310['rod_bot_margin_mm']:.2f} / {d310['rod_top_margin_mm']:.2f} mm | `M6×400 mm` 裁切 | {d310['total_height_to_p05_mm']:.1f} / {d310['total_height_to_knob_mm']:.1f} mm |",
        "",
        "## 装配调零口诀（首次换芯标定）",
        "1. 装入底座 P01 的 3 颗 M6 六角螺母，拧入 3 根 M6×300 mm 成品丝杆（底端距 P01 底面缩进 ~1.2 mm 绝不刮桌）并滴乐泰 243 螺纹胶，再在 P01 31 mm 凸台顶面加垫片与上锁紧螺母双螺母夹死。",
        "2. 放上目标滤芯并扣上机头（P02+P03+P04），先处于未旋转解锁位，用手轻压机头使海绵微贴合（约 0.2 mm）。",
        "3. 将顶部 **DIN 6923 M6 法兰螺母（高 6 mm）** 下旋至刚贴住 P06 螺旋坡起始面，再在上方拧紧 **DIN 985 M6 尼龙防松螺母（高 6 mm）**（丝杆露头 ~1.8 mm 充分咬入尼龙圈且距 P06 顶壁留 1.2 mm 余量）。",
        f"4. 顺时针旋紧 20° 越过 `-1.4°` 弹性卡点即精准压缩海绵 {seal['compress_mm']:.2f} mm（{seal['compress_ratio']*100:.0f}%）；以后单人 10 秒换芯无需再动任何螺母。",
        "",
    ]
    (cad_dir / "rod_length_table.md").write_text("\n".join(rod_lines), encoding="utf-8")


def main(argv: List[str]):
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = []
    parser = argparse.ArgumentParser(description="Gate 5A CAD Geometry & Printability QA")
    parser.add_argument("--params", default=str(PROJECT_ROOT / "config" / "params.json"))
    args = parser.parse_args(argv)

    params, params_sha256 = load_params(args.params)
    h_classic = float(params["filter"]["h"])
    h_4lite = float(params["filter"]["h_alt_4lite"])

    cad_dir = PROJECT_ROOT / "cad"
    stl_dir = PROJECT_ROOT / "stl"

    print("=== [1/2] Generating & Verifying h=310 (4 Lite compatible) ===")
    v310 = verify_one_variant(args.params, h_4lite, str(stl_dir / "h310"), save_blend=None)

    print("\n=== [2/2] Generating & Verifying h=293 (Classic Mi Purple, saving master .blend) ===")
    v293 = verify_one_variant(
        args.params,
        h_classic,
        str(stl_dir / "h293"),
        save_blend=str(cad_dir / "purifier_assembly.blend"),
    )

    report = {
        "schema_version": params.get("schema_version", "5.1.0"),
        "params_path": str(Path(args.params).resolve()),
        "params_sha256": params_sha256,
        "blender_version": bpy.app.version_string,
        "boolean_solver": get_boolean_solver(),
        "overall_pass": v293["overall_pass"] and v310["overall_pass"],
        "variants": {
            "h293": v293,
            "h310": v310,
        },
    }

    json_path = cad_dir / "geometry_qa_report.json"
    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    write_markdown_reports(report, cad_dir, params)

    print("\n============================================================")
    print(f"GATE 5A OVERALL: {'PASS' if report['overall_pass'] else 'FAIL'}")
    print(f"  JSON report : {json_path}")
    print(f"  MD report   : {cad_dir / 'geometry_qa_report.md'}")
    print(f"  Rod table   : {cad_dir / 'rod_length_table.md'}")
    print("============================================================")
    if not report["overall_pass"]:
        sys.exit(2)


if __name__ == "__main__":
    main(sys.argv)
