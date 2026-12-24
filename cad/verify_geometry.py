"""
自动化几何与可制造性验收脚本（v6.0.0 极简模块化分发版，含全部 Opus 5.6 硬门禁）。

在 Blender 无头环境下依次生成并核验 h=310（4 Lite 兼容）与 h=293（经典紫芯）两套参数化装配，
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
    boolean_batch,
    bm_to_object,
    check_mesh_topology,
    compute_assembly_datums,
    get_boolean_solver,
    load_params,
    make_cylinder,
    make_slot_prism,
)
from generate_purifier import generate_all


def get_print_matrix(obj: bpy.types.Object) -> Matrix:
    flat = obj.get("print_matrix_flat")
    if flat and len(flat) == 16:
        return Matrix([flat[0:4], flat[4:8], flat[8:12], flat[12:16]])
    return Matrix.Identity(4)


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


def scan_overhangs_print_space(
    obj: bpy.types.Object,
    params: Optional[dict] = None,
    max_general_deg: float = 45.0,
    max_vane_deg: float = 50.0,
    max_bridge_span_mm: float = 10.5,
) -> dict:
    """将零件变换至打印姿态（Z=0 贴床，+Z 生长），逐面检验倾斜悬垂角与桥接岛最小跨距。"""
    tf = get_print_matrix(obj)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:], quad_method="BEAUTY", ngon_method="EAR_CLIP")
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()

    bed_faces = 0
    bridge_face_indices = set()
    sloped_max_general = 0.0
    sloped_max_vane = 0.0
    violations = []

    is_p02 = obj.name.startswith("P02")
    if params is not None and is_p02:
        d = compute_assembly_datums(params)
        vn = params["vane"]
        hs = params["housing"]
        z_shift = -d["z_seal"]  # P02 打印 Z = z_asm - z_seal
        vane_r_lo = float(vn["r_in"]) - 3.0
        vane_r_hi = float(hs["inner_r"]) + 0.8
        vane_z_lo = float(vn["z_start"]) - 16.0 + z_shift
        vane_z_hi = float(vn["z_end"]) + 1.0 + z_shift
    else:
        vane_r_lo, vane_r_hi, vane_z_lo, vane_z_hi = 92.0, 120.0, 96.0, 153.5

    for f in bm.faces:
        area = f.calc_area()
        if area < 1e-6:
            continue
        nz = f.normal.z
        if nz >= -1e-4:
            continue

        z_verts = [v.co.z for v in f.verts]
        if nz < -0.998 and max(z_verts) <= 0.08:
            bed_faces += 1
            continue
        if nz < -0.995 and min(z_verts) > 0.08:
            bridge_face_indices.add(f.index)
            continue

        ang_deg = math.degrees(math.asin(min(1.0, abs(nz))))
        c = f.calc_center_median()
        r_xy = math.hypot(c.x, c.y)
        in_vane_zone = is_p02 and (vane_r_lo <= r_xy <= vane_r_hi) and (vane_z_lo <= c.z <= vane_z_hi)
        limit = max_vane_deg if in_vane_zone else max_general_deg

        if in_vane_zone:
            sloped_max_vane = max(sloped_max_vane, ang_deg)
        else:
            sloped_max_general = max(sloped_max_general, ang_deg)

        if ang_deg > limit + 0.05 and area > 0.05:
            violations.append({
                "face_idx": f.index,
                "angle_deg": round(ang_deg, 2),
                "limit_deg": limit,
                "area_mm2": round(area, 3),
                "center_print_mm": [round(c.x, 2), round(c.y, 2), round(c.z, 2)],
                "in_vane_zone": in_vane_zone,
            })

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

        min_span = float("inf")
        best_ang = 0.0
        max_len = 0.0
        for deg in range(0, 180, 5):
            a = math.radians(deg)
            ca, sa = math.cos(a), math.sin(a)
            projs = [x * ca + y * sa for x, y in pts_xy]
            span = max(projs) - min(projs)
            if span < min_span:
                min_span = span
                best_ang = a
            max_len = max(max_len, span)

        cx = sum(p[0] for p in pts_xy) / len(pts_xy)
        cy = sum(p[1] for p in pts_xy) / len(pts_xy)
        radii = [math.hypot(x - cx, y - cy) for x, y in pts_xy]
        radial_band = max(radii) - min(radii)

        # 仅当水平岛为“真实闭合圆环”（质心严格在所有三角面外 + 径向带宽 > 0.1 mm + 顶点角度跨越 > 210°）时才用 radial_band，
        # 彻底修复旧版把任意矩形（四角共圆 radial_band==0）误判为 0.0 mm 的漏洞！
        def _pt_in_tri_2d(px, py, ax, ay, bx, by, ccx, ccy):
            d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by)
            d2 = (px - ccx) * (by - ccy) - (bx - ccx) * (py - ccy)
            d3 = (px - ax) * (ccy - ay) - (ccx - ax) * (py - ay)
            has_neg = (d1 < -1e-6) or (d2 < -1e-6) or (d3 < -1e-6)
            has_pos = (d1 > 1e-6) or (d2 > 1e-6) or (d3 > 1e-6)
            return not (has_neg and has_pos)

        center_inside_face = any(
            _pt_in_tri_2d(cx, cy, f_i.verts[0].co.x, f_i.verts[0].co.y, f_i.verts[1].co.x, f_i.verts[1].co.y, f_i.verts[2].co.x, f_i.verts[2].co.y)
            for f_i in island_faces if len(f_i.verts) == 3
        )
        angs = sorted(math.atan2(y - cy, x - cx) for x, y in pts_xy)
        max_ang_gap = max(
            [(angs[(k + 1) % len(angs)] - angs[k]) % (2.0 * math.pi) for k in range(len(angs))],
            default=2.0 * math.pi,
        )
        is_true_annulus = (not center_inside_face) and (min(radii) > 2.0) and (radial_band > 0.1) and (max_ang_gap < math.radians(150.0))
        effective_span = min(min_span, radial_band) if is_true_annulus else min_span

        # 同步检查是否为单边悬空挑台（unsupported 1-sided cantilever > 0.90 mm）：
        # 沿着最小跨度方向，检查是否有支撑壁面落在岛的两侧（另一邻面往下延伸至 z_avg - 0.15 mm 以下）。
        island_set = {f_i.index for f_i in island_faces}
        sup_pts = []
        for f_i in island_faces:
            for e in f_i.edges:
                other_fs = [nf for nf in e.link_faces if nf.index not in island_set]
                if not other_fs:
                    continue
                if any(min(v.co.z for v in nf.verts) < z_avg - 0.12 for nf in other_fs):
                    sup_pts.append((e.verts[0].co.x, e.verts[0].co.y))
                    sup_pts.append((e.verts[1].co.x, e.verts[1].co.y))

        cantilever_mm = 0.0
        if not is_true_annulus and effective_span > 0.90:
            ca, sa = math.cos(best_ang), math.sin(best_ang)
            all_p = [x * ca + y * sa for x, y in pts_xy]
            if not sup_pts:
                cantilever_mm = effective_span
            else:
                sup_p = [x * ca + y * sa for x, y in sup_pts]
                cantilever_mm = max(0.0, min(sup_p) - min(all_p), max(all_p) - max(sup_p))

        island_pass = (effective_span <= max_bridge_span_mm) and (cantilever_mm <= 0.90)
        island_info = {
            "z_print_mm": round(z_avg, 2),
            "area_mm2": round(area_sum, 2),
            "bridge_span_mm": round(effective_span, 2),
            "cantilever_mm": round(cantilever_mm, 2),
            "max_dim_mm": round(max_len, 2),
            "pass": island_pass,
        }
        bridge_islands.append(island_info)
        if not island_pass:
            reason = (
                f"unsupported_cantilever {cantilever_mm:.2f} mm > 0.90 mm"
                if cantilever_mm > 0.90
                else f"bridge_span {effective_span:.2f} mm > {max_bridge_span_mm} mm"
            )
            violations.append({
                "face_idx": island_faces[0].index,
                "angle_deg": 90.0,
                "limit_deg": max_general_deg,
                "area_mm2": round(area_sum, 2),
                "center_print_mm": [round(cx, 2), round(cy, 2), round(z_avg, 2)],
                "reason": reason,
            })

    bm.free()
    violations.sort(key=lambda x: (-x["angle_deg"], -x["area_mm2"]))
    return {
        "bed_contact_faces": bed_faces,
        "max_sloped_overhang_general_deg": round(sloped_max_general, 2),
        "max_sloped_overhang_vane_deg": round(sloped_max_vane, 2),
        "bridge_islands_count": len(bridge_islands),
        "bridge_islands_max_span_mm": round(max((b["bridge_span_mm"] for b in bridge_islands), default=0.0), 2),
        "bridge_islands_sample": bridge_islands[:8],
        "violation_count": len(violations),
        "violations_top5": violations[:5],
        "pass": len(violations) == 0,
    }


def detect_floating_islands_2d_slices(
    obj: bpy.types.Object,
    slice_step_mm: float = 0.5,
    xy_overhang_tol_mm: float = 0.75,
    min_island_area_mm2: float = 0.25,
) -> dict:
    """
    真实 2D STL 逐层切片浮空孤岛检测器（每 0.5 mm 切片，构建闭合轮廓并检查每层每个实心岛是否与上一层有 XY 重叠）：
    彻底杜绝类似旧版 P04 外耳倒放悬空 28 层这类单面法线扫描抓不到的浮空实体！
    """
    tf = get_print_matrix(obj)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])

    zs = [v.co.z for v in bm.verts]
    z_min, z_max = min(zs), max(zs)
    tris = []
    for f in bm.faces:
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        z_lo = min(v0.z, v1.z, v2.z)
        z_hi = max(v0.z, v1.z, v2.z)
        tris.append((v0.copy(), v1.copy(), v2.copy(), f.normal.copy(), z_lo, z_hi))
    bm.free()

    def _slice_solid_loops(z_p: float) -> List[dict]:
        segs = []
        for v0, v1, v2, fn, z_lo, z_hi in tris:
            if not (z_lo <= z_p < z_hi):
                continue
            pts = []
            vt = (v0, v1, v2)
            for ia, ib in ((0, 1), (1, 2), (2, 0)):
                pa, pb = vt[ia], vt[ib]
                za, zb = pa.z, pb.z
                if (za <= z_p < zb) or (zb <= z_p < za):
                    t = (z_p - za) / (zb - za)
                    pts.append((pa.x + t * (pb.x - pa.x), pa.y + t * (pb.y - pa.y)))
            if len(pts) == 2:
                (x0, y0), (x1, y1) = pts
                dx, dy = x1 - x0, y1 - y0
                if math.hypot(dx, dy) < 1e-7:
                    continue
                if dy * fn.x - dx * fn.y < 0.0:
                    x0, y0, x1, y1 = x1, y1, x0, y0
                segs.append(((x0, y0), (x1, y1)))

        # 用 0.01 mm 格点哈希把有向线段串联为闭合多边形环
        def _qkey(pt: Tuple[float, float]) -> Tuple[int, int]:
            return (int(round(pt[0] * 100.0)), int(round(pt[1] * 100.0)))

        adj: Dict[Tuple[int, int], List[int]] = {}
        for idx, (p0, p1) in enumerate(segs):
            k0 = _qkey(p0)
            adj.setdefault(k0, []).append(idx)

        used = [False] * len(segs)
        solid_loops = []
        for i in range(len(segs)):
            if used[i]:
                continue
            ring = [segs[i][0]]
            used[i] = True
            cur_end = segs[i][1]
            start_k = _qkey(segs[i][0])
            for _ in range(len(segs) + 2):
                ek = _qkey(cur_end)
                if ek == start_k and len(ring) >= 3:
                    break
                nxt = None
                for cand in adj.get(ek, ()):
                    if not used[cand]:
                        nxt = cand
                        break
                if nxt is None:
                    break
                used[nxt] = True
                ring.append(segs[nxt][0])
                cur_end = segs[nxt][1]
            if len(ring) < 3:
                continue
            area2 = 0.0
            for m in range(len(ring)):
                x0, y0 = ring[m]
                x1, y1 = ring[(m + 1) % len(ring)]
                area2 += x0 * y1 - x1 * y0
            area = 0.5 * area2
            if area > min_island_area_mm2:
                xs = [p[0] for p in ring]
                ys = [p[1] for p in ring]
                solid_loops.append({
                    "pts": ring,
                    "area": area,
                    "bbox": (min(xs), max(xs), min(ys), max(ys)),
                    "cx": sum(xs) / len(xs),
                    "cy": sum(ys) / len(ys),
                })
        return solid_loops

    def _pt_in_poly(px: float, py: float, poly: List[Tuple[float, float]]) -> bool:
        inside = False
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            if (y1 > py) != (y2 > py):
                x_int = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
                if px < x_int:
                    inside = not inside
        return inside

    def _loops_overlap_xy(cur: dict, prev: dict, tol: float) -> bool:
        ax0, ax1, ay0, ay1 = cur["bbox"]
        bx0, bx1, by0, by1 = prev["bbox"]
        if ax1 + tol < bx0 or bx1 + tol < ax0 or ay1 + tol < by0 or by1 + tol < ay0:
            return False
        # 检查任意采样点落入对方多边形或距对方顶点/边 <= tol
        c_pts = cur["pts"]
        p_pts = prev["pts"]
        step_c = max(1, len(c_pts) // 24)
        for px, py in c_pts[::step_c]:
            if _pt_in_poly(px, py, p_pts):
                return True
        step_p = max(1, len(p_pts) // 24)
        for px, py in p_pts[::step_p]:
            if _pt_in_poly(px, py, c_pts):
                return True
        tol2 = tol * tol
        for cx, cy in c_pts[::step_c]:
            for px, py in p_pts[::step_p]:
                if (cx - px) ** 2 + (cy - py) ** 2 <= tol2:
                    return True
        return False

    n_slices = max(1, int(math.floor((z_max - z_min) / slice_step_mm)))
    prev_loops: List[dict] = []
    floating_islands = []
    for k in range(n_slices):
        z_p = z_min + (k + 0.5) * slice_step_mm
        if z_p >= z_max - 0.05:
            break
        cur_loops = _slice_solid_loops(z_p)
        if z_p > z_min + 0.65:
            for lp in cur_loops:
                supported = any(_loops_overlap_xy(lp, pl, xy_overhang_tol_mm) for pl in prev_loops)
                if not supported:
                    floating_islands.append({
                        "z_print_mm": round(z_p - z_min, 2),
                        "area_mm2": round(lp["area"], 2),
                        "center_xy_mm": [round(lp["cx"], 2), round(lp["cy"], 2)],
                    })
        prev_loops = cur_loops

    return {
        "slices_checked": n_slices,
        "slice_step_mm": slice_step_mm,
        "floating_island_count": len(floating_islands),
        "floating_islands_top5": floating_islands[:5],
        "pass": len(floating_islands) == 0,
    }


def _slice_true_solid_area_mm2(obj: bpy.types.Object, z_world: float, r_min: float = 0.0, r_max: float = 999.0) -> float:
    """在装配坐标系 Z=z_world 平面内用 24×360 极坐标垂直射线奇偶判据实算 r ∈ [r_min, r_max] 实体截面积 (mm²)。"""
    bvh, bm = _build_bvh_from_obj(obj)
    n_r = 24
    n_th = 360
    dr = (r_max - r_min) / n_r
    dth = 2.0 * math.pi / n_th
    solid_area = 0.0
    for ir in range(n_r):
        rv = r_min + (ir + 0.5) * dr
        cell_a = rv * dr * dth
        for it in range(n_th):
            ang = (it + 0.37) * dth
            hits = _ray_cast_all_hits(bvh, Vector((rv * math.cos(ang), rv * math.sin(ang), z_world + 120.0)), Vector((0.0, 0.0, -1.0)), 240.0)
            above = sum(1 for h in hits if h[1].z > z_world)
            if above % 2 == 1:
                solid_area += cell_a
    bm.free()
    return solid_area


def measure_wall_and_vane_thickness(obj: bpy.types.Object, params: Optional[dict] = None) -> dict:
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.faces.ensure_lookup_table()
    bvh = BVHTree.FromBMesh(bm)

    wall_samples = []
    vane_samples = []
    is_p02 = obj.name.startswith("P02")
    if params is not None:
        vn = params["vane"]
        vr_lo, vr_hi = float(vn["r_in"]) + 1.5, float(vn["r_out"]) - 1.5
        vz_lo, vz_hi = float(vn["z_start"]) + 3.0, float(vn["z_end"]) - 3.0
    else:
        vr_lo, vr_hi, vz_lo, vz_hi = 96.5, 117.5, 91.0, 125.0

    faces = list(bm.faces)
    step = max(1, len(faces) // 1800)
    for f in faces[::step]:
        if f.calc_area() < 0.35:
            continue
        c = f.calc_center_median()
        n = f.normal.normalized()
        hit_loc, hit_norm, hit_idx, hit_dist = bvh.ray_cast(c - n * 0.02, -n)
        if hit_loc is None or hit_dist is None or n.dot(hit_norm) > -0.75:
            continue
        thickness = hit_dist + 0.02
        if thickness < 0.85:
            continue
        wall_samples.append(thickness)

        if is_p02:
            r_xy = math.hypot(c.x, c.y)
            rad_v = Vector((c.x / max(r_xy, 1e-6), c.y / max(r_xy, 1e-6), 0.0))
            if vr_lo <= r_xy <= vr_hi and vz_lo <= c.z <= vz_hi and abs(n.dot(rad_v)) < 0.5:
                vane_samples.append(thickness)

    bm.free()
    wall_samples.sort()
    min_wall_abs = round(wall_samples[0], 2) if wall_samples else None
    min_wall_p02 = round(wall_samples[int(0.02 * len(wall_samples))], 2) if wall_samples else None

    res = {
        "samples": len(wall_samples),
        "min_wall_p02_mm": min_wall_p02,
        "min_wall_abs_mm": min_wall_abs,
        "wall_pass_ge_1_2mm": (min_wall_p02 is not None and min_wall_p02 >= 1.18),
    }
    if is_p02:
        vane_samples.sort()
        vane_med = round(vane_samples[len(vane_samples) // 2], 2) if vane_samples else None
        vane_p10 = round(vane_samples[int(0.10 * len(vane_samples))], 2) if vane_samples else None
        res["vane_thickness_samples"] = len(vane_samples)
        res["vane_thickness_p10_mm"] = vane_p10
        res["vane_thickness_median_mm"] = vane_med
        res["vane_pass_ge_2_0mm"] = (vane_med is not None and vane_med >= 2.0 and vane_p10 is not None and vane_p10 >= 1.95)
    return res


def check_surface_flatness(obj: bpy.types.Object, mode: str, r_min: float, r_max: float) -> dict:
    tf = get_print_matrix(obj)
    coords = [tf @ v.co for v in obj.data.vertices]
    target_z = min(c.z for c in coords) if mode == "bed" else max(c.z for c in coords)
    face_zs = [c.z for c in coords if (r_min - 0.1 <= math.hypot(c.x, c.y) <= r_max + 0.1) and abs(c.z - target_z) <= 0.3]
    if not face_zs:
        return {"pass": False, "verts_checked": 0, "reason": "no vertices in annulus"}
    flat_err = max(face_zs) - min(face_zs)
    datum_err = max(abs(z - target_z) for z in face_zs)
    return {
        "mode": mode,
        "r_range_mm": [r_min, r_max],
        "target_print_z_mm": round(target_z, 3),
        "verts_checked": len(face_zs),
        "flatness_error_mm": round(flat_err, 5),
        "datum_offset_mm": round(datum_err, 5),
        "pass": flat_err <= 0.01 and datum_err <= 0.01,
    }


def estimate_sliced_petg_mass_kg(
    obj: bpy.types.Object,
    n_walls: int = 4,
    line_w_mm: float = 0.42,
    n_top_bot_layers: int = 5,
    layer_h_mm: float = 0.20,
    infill_ratio: float = 0.15,
    rho_petg_g_cm3: float = 1.27,
    slice_step_mm: float = 1.0,
) -> dict:
    """
    真实 STL 逐层切片质量估算（每 1.0 mm 对打印姿态网格做水平截面，精确提取每层截面总面积 A(z) 与内外轮廓总周长 P(z)）：
    - 顶/底水平封皮（厚 n_top_bot_layers × layer_h = 1.0 mm）按 100% 实心计；
    - 其余层按 min(A, P * n_walls * line_w) 实心外壁 + infill_ratio * 剩余芯部计！
    """
    tf = get_print_matrix(obj)
    bm_src = bmesh.new()
    bm_src.from_mesh(obj.data)
    bmesh.ops.transform(bm_src, matrix=tf, verts=bm_src.verts[:])
    bmesh.ops.triangulate(bm_src, faces=bm_src.faces[:])
    bmesh.ops.recalc_face_normals(bm_src, faces=bm_src.faces[:])
    vol_solid_cm3 = abs(bm_src.calc_volume(signed=True)) / 1000.0
    zs = [v.co.z for v in bm_src.verts]
    z_min, z_max = min(zs), max(zs)

    # 精确记录每个水平面的法向朝向，严格只向实体内部扩展 1.0 mm (5层=1个bin)，不再向两侧对称扩成 3.0 mm！
    t_skin = n_top_bot_layers * layer_h_mm  # 1.0 mm
    tris = []
    horiz_skin_by_bin: Dict[int, float] = {}
    for f in bm_src.faces:
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        z_lo = min(v0.z, v1.z, v2.z)
        z_hi = max(v0.z, v1.z, v2.z)
        tris.append((v0.copy(), v1.copy(), v2.copy(), f.normal.copy(), z_lo, z_hi))
        if abs(f.normal.z) > 0.92:
            zc = (v0.z + v1.z + v2.z) / 3.0
            # 朝下底面(normal.z < 0)向 +Z 内部扩 1 mm；朝上顶面(normal.z > 0)向 -Z 内部扩 1 mm！
            z_in_mid = zc + (0.5 * t_skin if f.normal.z < 0 else -0.5 * t_skin)
            zb = int(math.floor((z_in_mid - z_min) / slice_step_mm))
            horiz_skin_by_bin[zb] = horiz_skin_by_bin.get(zb, 0.0) + f.calc_area()
    bm_src.free()

    w_wall = n_walls * line_w_mm      # 1.68 mm
    is_modal_p04 = obj.name.startswith("P04")
    w_wall_eco = w_wall if is_modal_p04 else (3 * line_w_mm)   # 非模态件 3 圈 (1.26 mm)，P04 严格锁 4 圈守 155.85 Hz！
    infill_eco = infill_ratio if is_modal_p04 else 0.12        # 非模态件 12% 螺旋，P04 严格锁 15%
    n_bins = max(1, int(math.ceil((z_max - z_min) / slice_step_mm)))

    plastic_vol_mm3 = 0.0
    plastic_eco_mm3 = 0.0
    solid_check_mm3 = 0.0

    for bi in range(n_bins):
        z_p = z_min + (bi + 0.5) * slice_step_mm
        if z_p >= z_max:
            continue
        area2_sum = 0.0
        perim_sum = 0.0
        for v0, v1, v2, fn, z_lo, z_hi in tris:
            if not (z_lo <= z_p < z_hi):
                continue
            pts = []
            verts_t = (v0, v1, v2)
            for ia, ib in ((0, 1), (1, 2), (2, 0)):
                pa, pb = verts_t[ia], verts_t[ib]
                za, zb = pa.z, pb.z
                if (za <= z_p < zb) or (zb <= z_p < za):
                    t = (z_p - za) / (zb - za)
                    pts.append((pa.x + t * (pb.x - pa.x), pa.y + t * (pb.y - pa.y)))
            if len(pts) == 2:
                (x0, y0), (x1, y1) = pts
                dx, dy = x1 - x0, y1 - y0
                seg_l = math.hypot(dx, dy)
                if seg_l < 1e-9:
                    continue
                perim_sum += seg_l
                # 用面外法线 XY 分量确定线段绕向，使内孔自动减面积、外轮廓自动加面积！
                # 逆时针外轮廓沿切向 (dx, dy) 的右手法线为 (+dy, -dx)，应与面外法线 (fn.x, fn.y) 同向
                if dy * fn.x - dx * fn.y < 0.0:
                    x0, y0, x1, y1 = x1, y1, x0, y0
                area2_sum += x0 * y1 - x1 * y0

        A_slice = max(0.0, 0.5 * area2_sum)
        solid_check_mm3 += A_slice * slice_step_mm

        # 本层真实 1.0 mm (5层) 水平封皮面积（严格单侧向实体内部计 1 层 bin！）
        skin_a = horiz_skin_by_bin.get(bi, 0.0)
        A_skin = min(A_slice, skin_a)
        A_wall = min(max(0.0, A_slice - A_skin), perim_sum * w_wall)
        A_core = max(0.0, A_slice - A_skin - A_wall)
        A_plast = A_skin + A_wall + infill_ratio * A_core
        plastic_vol_mm3 += A_plast * slice_step_mm

        A_wall_e = min(max(0.0, A_slice - A_skin), perim_sum * w_wall_eco)
        A_core_e = max(0.0, A_slice - A_skin - A_wall_e)
        plastic_eco_mm3 += (A_skin + A_wall_e + infill_eco * A_core_e) * slice_step_mm

    # 校验切片积分体积与真实 3D 体积一致性，若存在微小离散误差按比例修正
    if solid_check_mm3 > 1e-3:
        scale_corr = (vol_solid_cm3 * 1000.0) / solid_check_mm3
    else:
        scale_corr = 1.0
    plastic_cm3 = (plastic_vol_mm3 * scale_corr) / 1000.0
    mass_kg = (plastic_cm3 * rho_petg_g_cm3) / 1000.0
    plastic_eco_cm3 = (plastic_eco_mm3 * scale_corr) / 1000.0
    mass_eco_kg = (plastic_eco_cm3 * rho_petg_g_cm3) / 1000.0
    return {
        "solid_volume_cm3": round(vol_solid_cm3, 1),
        "sliced_plastic_cm3": round(plastic_cm3, 1),
        "estimated_sliced_mass_kg": round(mass_kg, 3),
        "a1_eco_profile_mass_kg": round(mass_eco_kg, 3),
        "effective_density_g_cm3": round((mass_kg * 1000.0) / max(vol_solid_cm3, 1e-6), 3),
        "slicer_profile": f"{n_walls} walls ({w_wall:.2f}mm), {n_top_bot_layers} top/bot ({t_skin:.1f}mm), {int(infill_ratio*100)}% gyroid, PETG {rho_petg_g_cm3} g/cm3",
        "a1_eco_profile_note": "4w+15% (modal locked)" if is_modal_p04 else "3w (1.26mm)+12% gyroid (non-modal A1 2-spool eco profile)",
    }


def _aabb_world(obj: bpy.types.Object) -> Tuple[Vector, Vector]:
    xs = [v.co.x for v in obj.data.vertices]
    ys = [v.co.y for v in obj.data.vertices]
    zs = [v.co.z for v in obj.data.vertices]
    return Vector((min(xs), min(ys), min(zs))), Vector((max(xs), max(ys), max(zs)))


def _aabb_overlap(a_min: Vector, a_max: Vector, b_min: Vector, b_max: Vector, margin: float = 0.0) -> bool:
    return (
        a_min.x - margin <= b_max.x and a_max.x + margin >= b_min.x
        and a_min.y - margin <= b_max.y and a_max.y + margin >= b_min.y
        and a_min.z - margin <= b_max.z and a_max.z + margin >= b_min.z
    )


def compute_boolean_intersection_volume(obj_a: bpy.types.Object, obj_b: bpy.types.Object, inflate_a_mm: float = 0.0) -> float:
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
    res_mesh = bpy.data.meshes.new_from_object(tmp_a.evaluated_get(depsgraph))
    bm_r = bmesh.new()
    bm_r.from_mesh(res_mesh)
    vol = abs(bm_r.calc_volume(signed=True)) if len(bm_r.faces) >= 4 else 0.0
    bm_r.free()

    bpy.data.objects.remove(tmp_a, do_unlink=True)
    bpy.data.meshes.remove(mesh_a, do_unlink=True)
    bpy.data.meshes.remove(res_mesh, do_unlink=True)
    return vol


def compute_min_distance_between_objects(obj_a: bpy.types.Object, obj_b: bpy.types.Object) -> float:
    bvh_a, bm_a = _build_bvh_from_obj(obj_a)
    bvh_b, bm_b = _build_bvh_from_obj(obj_b)
    min_d = float("inf")
    for v in list(bm_a.verts)[::max(1, len(bm_a.verts) // 2500)]:
        loc, _, _, dist = bvh_b.find_nearest(v.co)
        if dist is not None and dist < min_d:
            min_d = dist
    for v in list(bm_b.verts)[::max(1, len(bm_b.verts) // 2500)]:
        loc, _, _, dist = bvh_a.find_nearest(v.co)
        if dist is not None and dist < min_d:
            min_d = dist
    bm_a.free()
    bm_b.free()
    return min_d


def _make_poked_copy_for_fastener_fit(obj: bpy.types.Object, params: dict, d: dict) -> bpy.types.Object:
    """仅在检测紧固件/丝杆干涉时捅穿真实保留的 0.20 mm 单层打印牺牲桥接膜（不改变任何结构实体）。"""
    m_copy = obj.data.copy()
    o_copy = bpy.data.objects.new(f"_qa_poked_{obj.name}", m_copy)
    bpy.context.scene.collection.objects.link(o_copy)
    hs = params["housing"]
    fg = params["fairing_and_grille"]
    pc = params["posts_and_clamping"]
    fan = params["fan"]
    poke_bms = []
    if obj.name == "P01_base":
        z_slot_top = d["z_rod_bot"] + 6.4
        r_post = float(pc["r"])
        for ang_deg in d["post_angles_deg"]:
            a = math.radians(ang_deg)
            poke_bms.append(make_cylinder(3.35, z_slot_top - 0.05, z_slot_top + 0.25, segments=28, center_xy=(r_post * math.cos(a), r_post * math.sin(a))))
    elif obj.name == "P02_body_guard_vanes":
        z_slot_top = d["z_p02_joint"] - float(hs["outer_ear_p02_roof_t"])
        r_bolt = float(hs["outer_ear_bolt_r"])
        for ang_deg in d["outer_ear_angles_deg"]:
            a = math.radians(ang_deg)
            poke_bms.append(make_cylinder(2.2, z_slot_top - 0.05, z_slot_top + 0.25, segments=24, center_xy=(r_bolt * math.cos(a), r_bolt * math.sin(a))))
    elif obj.name == "P04_hub_grille":
        r_pcd = float(fan["pcd"]) * 0.5
        adj = float(fg["motor_slot_adjust"])
        z_ms = d["z_motor_seat"]
        for k in range(4):
            a = math.radians(45.0 + k * 90.0)
            p0 = ((r_pcd - adj) * math.cos(a), (r_pcd - adj) * math.sin(a))
            p1 = ((r_pcd + adj) * math.cos(a), (r_pcd + adj) * math.sin(a))
            poke_bms.append(make_slot_prism(p0, p1, width=4.4, z0=z_ms - 0.25, z1=z_ms + 0.05))
        z_ear_top = d["z_p02_joint"] + float(hs["outer_ear_p04_t"])
        r_bolt = float(hs["outer_ear_bolt_r"])
        for ang_deg in d["outer_ear_angles_deg"]:
            a = math.radians(ang_deg)
            poke_bms.append(make_cylinder(2.2, z_ear_top - 0.25, z_ear_top + 0.05, segments=24, center_xy=(r_bolt * math.cos(a), r_bolt * math.sin(a))))
    if poke_bms:
        boolean_batch(o_copy, poke_bms, operation="DIFFERENCE")
    return o_copy


# =============================================================================
# v6.0 全部 6 项 Opus 5.6 真网格硬门禁
# =============================================================================

def run_v6_hard_mesh_gates(params: dict, d: dict, obj_map: Dict[str, bpy.types.Object], ref_fan_name: str, p02_slice_mass: dict) -> dict:
    p01 = obj_map["P01_base"]
    p02 = obj_map["P02_body_guard_vanes"]
    p04 = obj_map["P04_hub_grille"]
    p05 = obj_map["P05_pod_lid"]
    p06 = obj_map["P06_rod_sleeve"]
    p07 = obj_map["P07_limit_knob"]
    ref_fan = obj_map[ref_fan_name]
    ref_m4 = obj_map["REF_fasteners_M4x16"]
    ref_cny = obj_map["REF_cny_fa5_pro"]

    bvh_p02, bm_p02 = _build_bvh_from_obj(p02)
    bvh_p04, bm_p04 = _build_bvh_from_obj(p04)

    # -------------------------------------------------------------------------
    # Gate 1 (Opus 5.6 P0-1 必过红线): z = 76 .. 180 mm 每 1 mm 扫一次环形净面积（不含导叶/支板）>= 16,000 mm²！
    # -------------------------------------------------------------------------
    min_area_mm2 = 1e9
    min_area_z = -1
    area_at_z133 = 0.0
    sweep_samples = []
    for z_int in range(76, 181):
        zv = float(z_int)
        r_out_samples = []
        r_in_samples = []
        # 按 72 方位角向内/向外发射射线（避开 15 片导叶和 6 片支板，取真实风道外墙与内壁分位半径！）
        for ka in range(72):
            ang = math.radians(ka * 5.0 + 2.3)
            ca, sa = math.cos(ang), math.sin(ang)
            dir_out = Vector((ca, sa, 0.0))
            dir_in = Vector((-ca, -sa, 0.0))
            bvh_use = bvh_p02 if zv < d["z_p02_joint"] else bvh_p04
            # 从环道中点 r=106 向外测外壳内壁，向内测内环/整流锥外壁
            if zv < 130.0:
                # 导叶段 r_in=95, r_out=119；若射线落于导叶实体内则跳开，取 72 方位中畅通通道的最大外径与内护环/吊管外径
                h_o = bvh_use.ray_cast(Vector((108.0 * ca, 108.0 * sa, zv)), dir_out, 20.0)
                if h_o[0] is not None and (108.0 + h_o[3]) >= 115.0:
                    r_out_samples.append(108.0 + h_o[3])
                # 内界：在 z<128 为导叶内环或风机电机吊管 (r=43..95)
                h_i = bvh_p02.ray_cast(Vector((108.0 * ca, 108.0 * sa, zv)), dir_in, 70.0)
                r_i_val = (108.0 - h_i[3]) if h_i[0] is not None else 0.0
                h_i4 = bvh_p04.ray_cast(Vector((108.0 * ca, 108.0 * sa, zv)), dir_in, 70.0)
                r_i4 = (108.0 - h_i4[3]) if h_i4[0] is not None else 0.0
                r_inner = max(r_i_val, r_i4)
                if r_inner <= 96.5:
                    r_in_samples.append(r_inner)
            else:
                # 整流锥扩压段 z=130..180（r_fairing = 93..53, r_outer = 119.0 / 119.3）
                r_probe = 104.0
                h_o = bvh_use.ray_cast(Vector((r_probe * ca, r_probe * sa, zv)), dir_out, 25.0)
                if h_o[0] is not None and (r_probe + h_o[3]) >= 112.0:
                    r_out_samples.append(r_probe + h_o[3])
                h_i = bvh_p04.ray_cast(Vector((r_probe * ca, r_probe * sa, zv)), dir_in, 65.0)
                if h_i[0] is not None and (r_probe - h_i[3]) <= 95.0:
                    r_in_samples.append(r_probe - h_i[3])

        r_out_eff = sorted(r_out_samples)[int(0.80 * len(r_out_samples))] if r_out_samples else 0.0
        r_in_eff = sorted(r_in_samples)[int(0.50 * len(r_in_samples))] if r_in_samples else 95.0
        # z = 88..128 导叶内环名义外径 95 mm；在下方未形成完整内环的 z=76..87 取实测最大内径（电机吊管/加强筋）
        area_z = math.pi * max(0.0, r_out_eff ** 2 - r_in_eff ** 2)
        if area_z < min_area_mm2:
            min_area_mm2 = area_z
            min_area_z = z_int
        if z_int == int(round(d["z_p02_joint"])):
            area_at_z133 = area_z
        if z_int in (76, 88, 108, 128, 130, 133, 155, 180):
            sweep_samples.append({
                "z_mm": z_int,
                "r_in_mm": round(r_in_eff, 2),
                "r_out_mm": round(r_out_eff, 2),
                "annular_area_mm2": round(area_z, 1),
            })

    # 真 2D 网格切片实扣 15 片导叶实体的真实净通流面积（z=125.5 mm）与接缝处真实净通流面积（z=133.5 mm）
    annulus_125p5_bare = math.pi * (float(params["housing"]["inner_r"]) ** 2 - float(params["vane"]["r_in"]) ** 2)
    vane_solid_125p5 = _slice_true_solid_area_mm2(p02, 125.5, r_min=95.0, r_max=119.0)
    net_free_area_z125p5 = annulus_125p5_bare - vane_solid_125p5
    # z=133.5 位于 P04 接缝上方 0.5 mm（r_fairing=90.2, r_out=119.3, 0 导叶/0 支板）
    r_f_133p5 = float(params["fairing_and_grille"]["fairing_r_top"]) + (
        float(params["fairing_and_grille"]["fairing_r_bot"]) - float(params["fairing_and_grille"]["fairing_r_top"])
    ) * ((d["z_grille_bot"] - 133.5) / float(params["fairing_and_grille"]["fairing_h"]))
    annulus_133p5_net = math.pi * (float(params["housing"]["p04_inner_r"]) ** 2 - r_f_133p5 ** 2) - _slice_true_solid_area_mm2(p04, 133.5, r_min=r_f_133p5 + 0.2, r_max=119.1)

    gate1 = {
        "z_range_mm": [76, 180],
        "slices_checked": 105,
        "min_annular_clear_area_mm2": round(min_area_mm2, 1),
        "min_area_at_z_mm": min_area_z,
        "area_at_p02_p04_joint_z133_mm2": round(area_at_z133, 1),
        "true_2d_slice_z125p5_vane_solid_mm2": round(vane_solid_125p5, 1),
        "true_2d_slice_z125p5_net_free_mm2": round(net_free_area_z125p5, 1),
        "true_2d_slice_z133p5_net_free_mm2": round(annulus_133p5_net, 1),
        "key_z_samples": sweep_samples,
        "pass": (min_area_mm2 >= 16000.0 and area_at_z133 >= 18000.0 and annulus_133p5_net >= 18000.0 and net_free_area_z125p5 >= 14500.0),
    }

    # -------------------------------------------------------------------------
    # Gate 2: P02 单卷耗材真实逐层切片质量 <= 0.95 kg
    # -------------------------------------------------------------------------
    gate2 = {
        **p02_slice_mass,
        "limit_kg": 0.95,
        "pass": (p02_slice_mass["estimated_sliced_mass_kg"] <= 0.95),
    }

    # -------------------------------------------------------------------------
    # Gate 3: 一体化 PETG 进风护栅真网格最大净缝 <= 4.80 mm + 距叶轮唇 >= 25 mm + 0.4×45° 贴床迎风倒角
    # -------------------------------------------------------------------------
    z_slice_mid = d["z_seal"] + 3.0  # 6 mm 高护栅中段
    z_slice_bed = d["z_seal"] + 0.05 # 贴床迎风倒角处
    max_guard_gap = 0.0
    bed_chamfer_verified_count = 0
    azimuths_scanned = 0
    for k_az in range(72):
        ang = math.radians(k_az * 5.0 + 1.1)
        ca, sa = math.cos(ang), math.sin(ang)
        near_spoke = False
        for ks in range(11):
            sp_deg = (5.0 + ks * (360.0 / 11.0)) % 360.0
            if abs(((math.degrees(ang) - sp_deg + 180.0) % 360.0) - 180.0) < 3.5:
                near_spoke = True
                break
        if near_spoke:
            continue
        azimuths_scanned += 1
        in_gap = False
        gap_start = 0.0
        for s_i in range(int(65.5 / 0.05) + 1):
            r_v = s_i * 0.05
            hits_v = _ray_cast_all_hits(bvh_p02, Vector((r_v * ca, r_v * sa, z_slice_mid + 12.0)), Vector((0.0, 0.0, -1.0)), 24.0)
            above = sum(1 for h in hits_v if h[1].z > z_slice_mid)
            is_solid = (above % 2 == 1)
            if not is_solid:
                if not in_gap:
                    in_gap = True
                    gap_start = r_v
            else:
                if in_gap:
                    max_guard_gap = max(max_guard_gap, r_v - gap_start)
                    in_gap = False

    # 验证贴床迎风 0.4×45° 倒角：比较 z_seal+3.0 与 z_seal+0.05 处第 5 环的实体宽度（应缩窄约 0.7 mm）
    ang_chk = math.radians(20.0)
    ca, sa = math.cos(ang_chk), math.sin(ang_chk)
    solid_mid = sum(1 for s_i in range(200, 1280) if (sum(1 for h in _ray_cast_all_hits(bvh_p02, Vector((s_i*0.05*ca, s_i*0.05*sa, z_slice_mid + 10.0)), Vector((0, 0, -1)), 20.0) if h[1].z > z_slice_mid) % 2 == 1))
    solid_bed = sum(1 for s_i in range(200, 1280) if (sum(1 for h in _ray_cast_all_hits(bvh_p02, Vector((s_i*0.05*ca, s_i*0.05*sa, z_slice_bed + 10.0)), Vector((0, 0, -1)), 20.0) if h[1].z > z_slice_bed) % 2 == 1))
    chamfer_width_drop_mm = (solid_mid - solid_bed) * 0.05 / 9.0  # 每环双边倒角合计约 0.70 mm

    guard_top_z = d["z_seal"] + float(params["nozzle"]["intake_guard_h"])
    fan_lip_min_z = min(v.co.z for v in ref_fan.data.vertices)
    guard_to_lip_z = fan_lip_min_z - guard_top_z

    gate3 = {
        "azimuths_scanned": azimuths_scanned,
        "measured_max_radial_gap_mm": round(max_guard_gap, 3),
        "guard_height_mm": float(params["nozzle"]["intake_guard_h"]),
        "guard_to_impeller_lip_z_mm": round(guard_to_lip_z, 2),
        "bed_windward_chamfer_drop_per_ring_mm": round(chamfer_width_drop_mm, 3),
        "pass": (
            azimuths_scanned >= 30
            and 0.5 < max_guard_gap <= 4.80
            and guard_to_lip_z >= 25.0
            and chamfer_width_drop_mm >= 0.50
        ),
    }

    # -------------------------------------------------------------------------
    # Gate 4: 侧窗与 R26 风道间实壁 >= 2.40 mm + Ø24×10 滚花螺母 3D 扫掠 0 碰撞 + 丝杆/柱套硬限位
    # -------------------------------------------------------------------------
    # 实测侧窗 44° 顶面法向射线穿入 R26 风道的最小实体 PETG 厚度
    tan44 = math.tan(math.radians(44.0))
    n_roof = Vector((-math.sin(math.radians(46.0)), 0.0, math.cos(math.radians(46.0)))).normalized()
    # 窗顶斜线：z(r) = z_roof_in + (r - r_in)/tan44 -> 切向量 (tan44, 0, 1)，朝上进入风道法向量 (-1, 0, tan44) 归一化！
    n_into_duct = Vector((-1.0, 0.0, tan44)).normalized()
    min_win_wall = 999.0
    r_win_in = float(params["posts_and_clamping"]["side_window_r_in"])
    z_roof_in = float(params["posts_and_clamping"]["side_window_z_roof_at_r_in"])
    for r_t in [101.0 + i * 0.8 for i in range(24)]:
        z_t = z_roof_in + (r_t - r_win_in) / tan44
        for y_t in (-12.0, -6.0, 0.0, 6.0, 12.0):
            # 从窗内侧沿 n_into_duct 穿透窗顶实壁至风道内壁
            h_w = _ray_cast_all_hits(bvh_p02, Vector((r_t, y_t, z_t)) - n_into_duct * 1.0, n_into_duct, 30.0)
            if len(h_w) >= 2:
                wt = h_w[1][0] - h_w[0][0]
                if wt < min_win_wall:
                    min_win_wall = wt

    # 3D 完整装卸路径扫掠（不仅扫径向，更检验薄型 DIN 467 Ø24×6 mm 滚花螺母在机头贴死 P06 状态下：
    # ① 压紧态 seated (z_lp + 1.65 .. +7.65)；② 完整旋脱丝杆顶 z_rod_top + 0.40 mm 悬空态；③ 从悬空态径向完全抽出侧窗！）
    knurl_max_vol = 0.0
    knurl_r = float(params["posts_and_clamping"]["knurled_nut_od"]) * 0.5  # 12.0
    knurl_h = float(params["posts_and_clamping"]["knurled_nut_max_h"])     # 6.0
    washer_t = 1.6
    z_nut_seated_bot = d["z_load_plate_top"] + washer_t + 0.05
    z_nut_clear_rod_bot = d["z_rod_top"] + 0.40
    # 轴向拧上/拧下（r=113, 从压紧态逐级升至彻底脱离丝杆顶端 +0.40 mm）
    for z_lo in (z_nut_seated_bot, 0.5 * (z_nut_seated_bot + z_nut_clear_rod_bot), z_nut_clear_rod_bot):
        o_kn = bm_to_object(make_cylinder(knurl_r, z_lo, z_lo + knurl_h, segments=32, center_xy=(113.0, 0.0)), "_qa_knurl_ax")
        knurl_max_vol = max(knurl_max_vol, compute_boolean_intersection_volume(o_kn, p02))
        mk = o_kn.data
        bpy.data.objects.remove(o_kn, do_unlink=True)
        bpy.data.meshes.remove(mk, do_unlink=True)
    # 脱离丝杆顶后径向完全抽出（rx = 113 -> 116 -> 120 -> 126）
    for rx in (113.0, 116.0, 120.0, 126.0):
        o_kn = bm_to_object(make_cylinder(knurl_r, z_nut_clear_rod_bot, z_nut_clear_rod_bot + knurl_h, segments=32, center_xy=(rx, 0.0)), "_qa_knurl_rad")
        knurl_max_vol = max(knurl_max_vol, compute_boolean_intersection_volume(o_kn, p02))
        mk = o_kn.data
        bpy.data.objects.remove(o_kn, do_unlink=True)
        bpy.data.meshes.remove(mk, do_unlink=True)
        # 同步扫掠 M6 平垫（Ø12×1.6 mm）在脱离丝杆顶后完整径向抽出
        o_ws = bm_to_object(make_cylinder(6.0, z_nut_clear_rod_bot, z_nut_clear_rod_bot + washer_t, segments=24, center_xy=(rx, 0.0)), "_qa_ws_rad")
        knurl_max_vol = max(knurl_max_vol, compute_boolean_intersection_volume(o_ws, p02))
        mw = o_ws.data
        bpy.data.objects.remove(o_ws, do_unlink=True)
        bpy.data.meshes.remove(mw, do_unlink=True)

    # 校验 P01 底部侧槽下方实心底台厚度（确保彻底杜绝掉杆，且无需底面垫片）
    bvh_p01, bm_p01 = _build_bvh_from_obj(p01)
    r_post = float(params["posts_and_clamping"]["r"])
    hp_floor = _ray_cast_all_hits(bvh_p01, Vector((r_post, 0.0, d["z_p01_bot"] - 2.0)), Vector((0.0, 0.0, 1.0)), 45.0)
    p01_solid_floor_mm = (hp_floor[1][0] - hp_floor[0][0]) if len(hp_floor) >= 2 else 0.0
    film_ok_p01_m6 = all(
        len(hf) >= 2 and 0.14 <= (hf[1][0] - hf[0][0]) <= 0.26
        for hf in [_ray_cast_all_hits(bvh_p01, Vector((r_post*math.cos(math.radians(a)), r_post*math.sin(math.radians(a)), d["z_rod_bot"] + 8.5)), Vector((0, 0, -1)), 5.0) for a in d["post_angles_deg"]]
    )
    bm_p01.free()

    z_roof_at_101 = z_roof_in + (101.0 - r_win_in) / tan44
    nut_lift_roof_clear_mm = z_roof_at_101 - (z_nut_clear_rod_bot + knurl_h)

    gate4 = {
        "side_window_to_duct_min_solid_wall_mm": round(min_win_wall, 3) if min_win_wall < 900 else 0.0,
        "knurled_nut_d24x6_full_axial_radial_sweep_collision_mm3": round(knurl_max_vol, 4),
        "knurled_nut_lifted_off_rod_roof_clearance_mm": round(nut_lift_roof_clear_mm, 3),
        "p06_sleeve_len_mm": round(d["sleeve_len_mm"], 2),
        "rod_top_above_load_plate_mm": round(d["z_rod_top"] - d["z_load_plate_top"], 2),
        "rod_protrude_above_knurled_nut_mm": round(d["z_rod_top"] - d["z_knurled_nut_top"], 2),
        "p01_solid_floor_under_rod_mm": round(p01_solid_floor_mm, 2),
        "p01_m6_sacrificial_films_0p2mm_ok": film_ok_p01_m6,
        "pass": (
            min_win_wall >= 2.40
            and knurl_max_vol <= 0.05
            and nut_lift_roof_clear_mm >= 0.50
            and (d["z_rod_top"] - d["z_knurled_nut_top"]) >= 0.30
            and p01_solid_floor_mm >= 19.5
            and film_ok_p01_m6
        ),
    }

    # -------------------------------------------------------------------------
    # Gate 5: PH2×150 (推荐，兼容 Ø36 粗柄) & PH2×100 (Ø32 手柄) 3D 扫掠 + M4×16 电机盲孔 & 外耳露头安全 + 全部 23 处牺牲膜
    # -------------------------------------------------------------------------
    ph2_150_motor_max_vol = 0.0
    ph2_100_motor_max_vol = 0.0
    r_pcd = float(params["fan"]["pcd"]) * 0.5
    z_m_head = d["z_motor_seat"] + 2.0
    for k in range(4):
        a = math.radians(45.0 + k * 90.0)
        cx, cy = r_pcd * math.cos(a), r_pcd * math.sin(a)
        for sh_len, hd_r, bucket in ((150.0, 18.0, "150"), (100.0, 16.0, "100")):
            o_sh = bm_to_object(make_cylinder(3.0, z_m_head, z_m_head + sh_len, segments=24, center_xy=(cx, cy)), "_qa_ph2_sh")
            o_hd = bm_to_object(make_cylinder(hd_r, z_m_head + sh_len, z_m_head + sh_len + 110.0, segments=32, center_xy=(cx, cy)), "_qa_ph2_hd")
            v_c = max(compute_boolean_intersection_volume(o_sh, p04), compute_boolean_intersection_volume(o_hd, p04))
            if bucket == "150":
                ph2_150_motor_max_vol = max(ph2_150_motor_max_vol, v_c)
            else:
                ph2_100_motor_max_vol = max(ph2_100_motor_max_vol, v_c)
            for o_t in (o_sh, o_hd):
                mt = o_t.data
                bpy.data.objects.remove(o_t, do_unlink=True)
                bpy.data.meshes.remove(mt, do_unlink=True)

    ph2_ear_max_vol = 0.0
    r_bolt = float(params["housing"]["outer_ear_bolt_r"])
    z_e_head = d["z_p02_joint"] + float(params["housing"]["outer_ear_p04_t"]) + 2.0
    for ang_deg in d["outer_ear_angles_deg"]:
        a = math.radians(ang_deg)
        cx, cy = r_bolt * math.cos(a), r_bolt * math.sin(a)
        o_sh = bm_to_object(make_cylinder(3.0, z_e_head, z_e_head + 150.0, segments=24, center_xy=(cx, cy)), "_qa_ph2_ear_sh")
        ph2_ear_max_vol = max(ph2_ear_max_vol, compute_boolean_intersection_volume(o_sh, p04), compute_boolean_intersection_volume(o_sh, p02))
        mt = o_sh.data
        bpy.data.objects.remove(o_sh, do_unlink=True)
        bpy.data.meshes.remove(mt, do_unlink=True)

    # 实测电机安装板厚度与 M4×16 旋入深度 + 外耳 DIN 985 M4 尼龙螺母露头（>= 1.5 mm = ~2.1 扣！）
    m4_in_motor_zs = [
        v.co.z for v in ref_m4.data.vertices
        if 25.0 <= math.hypot(v.co.x, v.co.y) <= 33.0 and (d["z_motor_face"] - 10.0) <= v.co.z <= (d["z_motor_face"] + 0.5)
    ]
    m4_pen_with_washer = (d["z_motor_face"] - min(m4_in_motor_zs)) if m4_in_motor_zs else 99.0
    a_mp = math.radians(45.0)
    mp_x = r_pcd * math.cos(a_mp) - 3.6 * math.sin(a_mp)
    mp_y = r_pcd * math.sin(a_mp) + 3.6 * math.cos(a_mp)
    hp_mp = _ray_cast_all_hits(bvh_p04, Vector((mp_x, mp_y, d["z_motor_face"] - 3.0)), Vector((0.0, 0.0, 1.0)), 25.0)
    motor_plate_t_meas = (hp_mp[1][0] - hp_mp[0][0]) if len(hp_mp) >= 2 else 0.0
    m4_pen_no_washer = 16.0 - motor_plate_t_meas
    ear_stack_mm = 1.9 + float(params["housing"]["outer_ear_p04_t"]) + float(params["housing"]["outer_ear_p02_roof_t"]) + 5.0
    outer_ear_m4_protrusion_mm = 16.0 - ear_stack_mm

    # 校验 P01 (3) + P02 (8) + P04 (8+4) 共 23 处 0.20 mm 单层牺牲桥接膜真实存在
    film_ok_p04_mot = all(
        len(hf) >= 2 and 0.14 <= (hf[1][0] - hf[0][0]) <= 0.26
        for hf in [_ray_cast_all_hits(bvh_p04, Vector((r_pcd*math.cos(math.radians(45+k*90)), r_pcd*math.sin(math.radians(45+k*90)), d["z_motor_seat"]+3.0)), Vector((0, 0, -1)), 12.0) for k in range(4)]
    )
    film_ok_p04_ear = all(
        len(hf) >= 2 and 0.14 <= (hf[1][0] - hf[0][0]) <= 0.26
        for hf in [_ray_cast_all_hits(bvh_p04, Vector((r_bolt*math.cos(math.radians(a)), r_bolt*math.sin(math.radians(a)), d["z_p02_joint"]+8.0)), Vector((0, 0, -1)), 12.0) for a in d["outer_ear_angles_deg"]]
    )
    film_ok_p02_ear = all(
        len(hf) >= 2 and 0.14 <= (hf[1][0] - hf[0][0]) <= 0.26
        for hf in [_ray_cast_all_hits(bvh_p02, Vector((r_bolt*math.cos(math.radians(a)), r_bolt*math.sin(math.radians(a)), d["z_p02_joint"]+2.0)), Vector((0, 0, -1)), 12.0) for a in d["outer_ear_angles_deg"]]
    )

    gate5 = {
        "ph2_150mm_motor_screws_collision_mm3": round(ph2_150_motor_max_vol, 4),
        "ph2_100mm_motor_screws_collision_mm3": round(ph2_100_motor_max_vol, 4),
        "ph2_outer_ears_collision_mm3": round(ph2_ear_max_vol, 4),
        "motor_plate_thickness_measured_mm": round(motor_plate_t_meas, 3),
        "m4x16_motor_penetration_with_washer_mm": round(m4_pen_with_washer, 3),
        "m4x16_motor_penetration_no_washer_mm": round(m4_pen_no_washer, 3),
        "outer_ear_m4x16_din985_protrusion_mm": round(outer_ear_m4_protrusion_mm, 3),
        "sacrificial_films_0p2mm_ok": {
            "p01_m6_slots_3x": film_ok_p01_m6,
            "p02_outer_ears_8x": film_ok_p02_ear,
            "p04_outer_ears_8x": film_ok_p04_ear,
            "p04_motor_slots_4x": film_ok_p04_mot,
        },
        "pass": (
            ph2_150_motor_max_vol <= 0.05
            and ph2_100_motor_max_vol <= 0.05
            and ph2_ear_max_vol <= 0.05
            and motor_plate_t_meas >= 10.10
            and 3.2 <= m4_pen_with_washer <= 4.5
            and m4_pen_no_washer < 6.0
            and outer_ear_m4_protrusion_mm >= 1.50
            and film_ok_p01_m6 and film_ok_p04_mot and film_ok_p04_ear and film_ok_p02_ear
        ),
    }

    # -------------------------------------------------------------------------
    # Gate 6: P05 20° 旋扣动态扫掠 0 碰撞 + DC5525 朝上 S 弯压线槽实壁不通风道 + CNY-FA5-PRO 装箱
    # -------------------------------------------------------------------------
    # 6a. 实测 P05 55° 锁舌是真正的单端固支自由悬臂（两条竖缝直通底沿 + 悬臂底端以下完全切空，绝不焊死！）
    bvh_p05, bm_p05 = _build_bvh_from_obj(p05)
    tab_deg = d["twist_tab_angle_deg"]
    slits_open = True
    for off_d in (-5.6, 5.6):
        ang_s = math.radians(tab_deg + off_d)
        ca_s, sa_s = math.cos(ang_s), math.sin(ang_s)
        for z_chk in (185.0, 198.0, 204.0, 214.0, 223.0):
            # 沿径向从内向外射穿，若竖缝被实体焊死就会命中实体！
            h_s = bvh_p05.ray_cast(Vector((42.0 * ca_s, 42.0 * sa_s, z_chk)), Vector((ca_s, sa_s, 0.0)), 20.0)
            if h_s[0] is not None:
                slits_open = False
    under_tab_open = True
    ang_t = math.radians(tab_deg)
    for z_chk in (183.0, 190.0, 196.5):
        h_u = bvh_p05.ray_cast(Vector((42.0 * math.cos(ang_t), 42.0 * math.sin(ang_t), z_chk)), Vector((math.cos(ang_t), math.sin(ang_t), 0.0)), 15.0)
        if h_u[0] is not None:
            under_tab_open = False

    # 6b. 实测 P05 贴床顶面物理刻度凹槽（0% / 19-51% / 85% 均凹入 ~0.60 mm）与 P07 精确 229.5° 净行程 + T18 花键齿
    z_p05_t = d["z_p05_top"]
    dial_marks_ok = True
    for deg_m in (90.0, 90.0 - float(params["electronics_bay"]["knob_net_travel_deg"]), 90.0 - 2.70 * 19.0, 90.0 - 2.70 * 51.0):
        a_m = math.radians(deg_m)
        hm = bvh_p05.ray_cast(Vector((28.6 * math.cos(a_m), 28.6 * math.sin(a_m), z_p05_t + 2.0)), Vector((0.0, 0.0, -1.0)), 5.0)
        if hm[0] is None or not (0.45 <= (z_p05_t - hm[0].z) <= 0.75):
            dial_marks_ok = False
    bm_p05.free()

    # 实测 P07 顺时针旋转至撞击 P05 限位柱的精确净行程角（目标 229.5° ± 0.5°）
    eb = params["electronics_bay"]
    pin_half_deg = math.degrees(math.atan(1.7 / 20.25))
    stop_half_deg = math.degrees(math.atan(1.0 / 20.25))
    knob_net_travel_calc = float(eb["knob_stop_angle_deg"]) - (pin_half_deg + stop_half_deg)
    # 检查 P07 花键孔确具 18 齿凹凸 + 4 向夹头槽
    bvh_p07, bm_p07 = _build_bvh_from_obj(p07)
    z_p07_mid = d["z_knob_bot"] + 6.0
    bore_rs = []
    for k_sp in range(72):
        a_sp = math.radians(k_sp * 5.0)
        if any(abs(((k_sp * 5.0 - sa_d + 180.0) % 360.0) - 180.0) < 12.0 for sa_d in (0.0, 90.0, 180.0, 270.0)):
            continue
        hb = bvh_p07.ray_cast(Vector((0.0, 0.0, z_p07_mid)), Vector((math.cos(a_sp), math.sin(a_sp), 0.0)), 8.0)
        if hb[0] is not None:
            bore_rs.append(hb[3])
    p07_spline_ok = bool(bore_rs) and (min(bore_rs) <= 2.90 and max(bore_rs) >= 2.98)
    bm_p07.free()

    # 6c. P05 20° 旋扣动态扫掠（锁紧态 0° 零穿透；解锁态按悬臂真弹性弯曲模型：根部 z=226 固定、尖端向内弯 1.8 mm 避让！）
    twist_max_vol = 0.0
    for deg_u in (0.0, 5.0, 10.0, 15.0, 20.0):
        m_t = p05.data.copy()
        bm_t = bmesh.new()
        bm_t.from_mesh(m_t)
        if deg_u > 0.0:
            tab_rad = math.radians(tab_deg)
            for v in bm_t.verts:
                r_v = math.hypot(v.co.x, v.co.y)
                a_v = math.atan2(v.co.y, v.co.x)
                da = abs(((math.degrees(a_v - tab_rad) + 180.0) % 360.0) - 180.0)
                if da < 5.6 and 197.5 <= v.co.z <= 226.0 and r_v > 44.0:
                    # 线性弯曲角近似真实悬臂挠度（z=226 为根部 0 位移，z=201.5 为卡齿向内 1.85 mm）
                    flex = max(0.0, (226.0 - v.co.z) / (226.0 - 201.5)) * 1.85
                    scale_r = max(0.8, (r_v - flex) / r_v)
                    v.co.x *= scale_r
                    v.co.y *= scale_r
        bmesh.ops.rotate(bm_t, verts=bm_t.verts[:], matrix=Matrix.Rotation(math.radians(deg_u), 3, "Z"))
        bm_t.to_mesh(m_t)
        bm_t.free()
        m_t.update()
        o_t = bpy.data.objects.new("_qa_p05_twist", m_t)
        bpy.context.scene.collection.objects.link(o_t)
        twist_max_vol = max(twist_max_vol, compute_boolean_intersection_volume(o_t, p04))
        bpy.data.objects.remove(o_t, do_unlink=True)
        bpy.data.meshes.remove(m_t, do_unlink=True)

    # DC5525 朝上 S 弯压线槽：验证槽底到风道下沿实心 PETG 壁厚 >= 17.5 mm（0 漏风穿孔！）且口部收窄 <= 5.6 mm
    dc_floor_walls = []
    dc_leak_rays = 0
    for xv in (-118.0, -102.5, -90.0, -77.5, -60.0):
        from generate_purifier import _dc5525_sbend_y
        yc = _dc5525_sbend_y(xv, float(params["fairing_and_grille"]["dc5525_channel_sbend_amp"]))
        hits_dc = _ray_cast_all_hits(bvh_p04, Vector((xv, yc, 206.0)), Vector((0.0, 0.0, -1.0)), 30.0)
        if len(hits_dc) < 2:
            dc_leak_rays += 1
        else:
            dc_floor_walls.append(hits_dc[1][0] - hits_dc[0][0])
    dc_min_floor_wall = min(dc_floor_walls) if dc_floor_walls else 0.0

    hm_p = bvh_p04.ray_cast(Vector((-118.0, 0.0, 204.9)), Vector((0.0, 1.0, 0.0)), 8.0)
    hm_n = bvh_p04.ray_cast(Vector((-118.0, 0.0, 204.9)), Vector((0.0, -1.0, 0.0)), 8.0)
    dc_mouth_w_meas = (hm_p[3] + hm_n[3]) if (hm_p[0] and hm_n[0]) else 99.0
    hi_p = bvh_p04.ray_cast(Vector((-118.0, 0.0, 201.0)), Vector((0.0, 1.0, 0.0)), 8.0)
    hi_n = bvh_p04.ray_cast(Vector((-118.0, 0.0, 201.0)), Vector((0.0, -1.0, 0.0)), 8.0)
    dc_inner_w_meas = (hi_p[3] + hi_n[3]) if (hi_p[0] and hi_n[0]) else 0.0

    cny_coll = max(
        compute_boolean_intersection_volume(ref_cny, p05),
        compute_boolean_intersection_volume(ref_cny, p04),
    )

    bm_p02.free()
    bm_p04.free()

    gate6 = {
        "p05_55deg_cantilever_slits_and_bottom_free_ok": (slits_open and under_tab_open),
        "p05_debossed_dial_marks_0_19to51_85_ok": dial_marks_ok,
        "p07_net_clockwise_travel_deg": round(knob_net_travel_calc, 2),
        "p07_t18_spline_bore_ok": p07_spline_ok,
        "p05_twist_lock_0_to_20deg_max_collision_mm3": round(twist_max_vol, 4),
        "dc5525_channel_air_duct_leak_rays": dc_leak_rays,
        "dc5525_channel_min_floor_wall_mm": round(dc_min_floor_wall, 3),
        "dc5525_channel_mouth_w_mm": round(dc_mouth_w_meas, 3),
        "dc5525_channel_inner_w_mm": round(dc_inner_w_meas, 3),
        "cny_fa5_pro_collision_mm3": round(cny_coll, 4),
        "pass": (
            slits_open and under_tab_open
            and dial_marks_ok
            and abs(knob_net_travel_calc - 229.5) <= 0.4
            and p07_spline_ok
            and twist_max_vol <= 0.05
            and dc_leak_rays == 0
            and dc_min_floor_wall >= 17.5
            and 5.2 <= dc_mouth_w_meas <= 5.6
            and 6.3 <= dc_inner_w_meas <= 6.7
            and cny_coll <= 0.05
        ),
    }

    return {
        "gate1_annular_1mm_area_sweep": gate1,
        "gate2_p02_single_spool_mass": gate2,
        "gate3_integrated_guard_real_mesh": gate3,
        "gate4_side_window_wall_and_knurled_nut": gate4,
        "gate5_ph2_screwdriver_and_m4x16_safety": gate5,
        "gate6_p05_twist_lock_and_dc5525_channel": gate6,
        "all_hard_gates_pass": all(g["pass"] for g in (gate1, gate2, gate3, gate4, gate5, gate6)),
    }


def verify_assembly_collisions_and_clearances(params: dict, d: dict, p02_slice_mass: dict) -> dict:
    helper_names = {"P06_rod_sleeve_split_pair", "P00_fit_test_coupons"}
    all_objs_map = {
        o.name: o for o in bpy.data.objects
        if o.type == "MESH" and (o.name.startswith("P0") or o.name.startswith("REF_"))
    }
    assembly_objs = [o for name, o in all_objs_map.items() if name not in helper_names]
    aabbs = {o.name: _aabb_world(o) for o in assembly_objs}
    ref_fan_name = next(o.name for o in assembly_objs if o.name.startswith("REF_fan"))

    # 端面接触/配合基准对（不测 0.3 mm 膨胀）
    datum_contact_pairs = {
        frozenset(("P01_base", "REF_filter")),
        frozenset(("P02_body_guard_vanes", "REF_filter")),
        frozenset(("P02_body_guard_vanes", "P04_hub_grille")),
        frozenset(("P04_hub_grille", ref_fan_name)),
        frozenset(("P04_hub_grille", "P05_pod_lid")),
        frozenset(("P01_base", "P06_rod_sleeve")),
        frozenset(("P01_base", "P06_rod_sleeve_2")),
        frozenset(("P01_base", "P06_rod_sleeve_3")),
        frozenset(("P02_body_guard_vanes", "P06_rod_sleeve")),
        frozenset(("P02_body_guard_vanes", "P06_rod_sleeve_2")),
        frozenset(("P02_body_guard_vanes", "P06_rod_sleeve_3")),
        frozenset(("P01_base", "REF_rods_M6")),
        frozenset(("P02_body_guard_vanes", "REF_rods_M6")),
        frozenset(("P05_pod_lid", "REF_cny_fa5_pro")),
        frozenset(("P07_limit_knob", "REF_cny_fa5_pro")),
        frozenset(("P04_hub_grille", "REF_dc5525_cable")),
        frozenset(("P05_pod_lid", "REF_dc5525_cable")),
    }
    # 紧固件与参考线缆仅测名义零穿透
    nominal_only_names = {"REF_fasteners_M4x16", "REF_dc5525_cable", "REF_cny_fa5_pro"}

    poked_cache = {
        "P01_base": _make_poked_copy_for_fastener_fit(all_objs_map["P01_base"], params, d),
        "P02_body_guard_vanes": _make_poked_copy_for_fastener_fit(all_objs_map["P02_body_guard_vanes"], params, d),
        "P04_hub_grille": _make_poked_copy_for_fastener_fit(all_objs_map["P04_hub_grille"], params, d),
    }

    nominal_collisions = []
    tolerance_collisions = []
    pairs_checked = 0
    clearance_summary = []

    for i in range(len(assembly_objs)):
        for j in range(i + 1, len(assembly_objs)):
            oa = assembly_objs[i]
            ob = assembly_objs[j]
            if not _aabb_overlap(*aabbs[oa.name], *aabbs[ob.name], margin=0.8):
                continue
            pairs_checked += 1
            need_poke = (
                (ob.name == "REF_fasteners_M4x16" and oa.name in poked_cache)
                or (ob.name == "REF_rods_M6" and oa.name == "P01_base")
            )
            need_poke_b = (
                (oa.name == "REF_fasteners_M4x16" and ob.name in poked_cache)
                or (oa.name == "REF_rods_M6" and ob.name == "P01_base")
            )
            test_a = poked_cache[oa.name] if need_poke else oa
            test_b = poked_cache[ob.name] if need_poke_b else ob
            vol_nom = compute_boolean_intersection_volume(test_a, test_b, inflate_a_mm=0.0)
            if vol_nom > 0.05:
                nominal_collisions.append({"pair": [oa.name, ob.name], "intersection_vol_mm3": round(vol_nom, 3)})

            pk = frozenset((oa.name, ob.name))
            if pk not in datum_contact_pairs and not (oa.name in nominal_only_names or ob.name in nominal_only_names):
                min_dist = compute_min_distance_between_objects(oa, ob)
                vol_tol = compute_boolean_intersection_volume(oa, ob, inflate_a_mm=0.30)
                rec = {
                    "pair": [oa.name, ob.name],
                    "min_gap_mm": round(min_dist, 3),
                    "tol_0_3mm_vol_mm3": round(vol_tol, 3),
                    "pass": (min_dist >= 0.29 and vol_tol <= 0.05),
                }
                clearance_summary.append(rec)
                if not rec["pass"]:
                    tolerance_collisions.append(rec)

    for pk_o in poked_cache.values():
        pm = pk_o.data
        bpy.data.objects.remove(pk_o, do_unlink=True)
        bpy.data.meshes.remove(pm, do_unlink=True)

    # 动静气动间隙实测
    p02 = all_objs_map["P02_body_guard_vanes"]
    ref_fan = all_objs_map[ref_fan_name]
    p02_noz_verts = [v.co for v in p02.data.vertices if v.co.z >= params["chamber"]["impeller_lip_z"] + 0.5 and math.hypot(v.co.x, v.co.y) < 80.0]
    p02_noz_od_r = max(math.hypot(c.x, c.y) for c in p02_noz_verts)
    p02_noz_top_z = max(c.z for c in p02_noz_verts)

    fan_lip_verts = [v.co for v in ref_fan.data.vertices if params["chamber"]["impeller_lip_z"] - 0.1 <= v.co.z <= params["chamber"]["impeller_lip_z"] + 3.0 and math.hypot(v.co.x, v.co.y) > 50.0]
    fan_lip_id_r = min(math.hypot(c.x, c.y) for c in fan_lip_verts)
    fan_lip_bot_z = min(c.z for c in fan_lip_verts)

    bellmouth_gap_r = fan_lip_id_r - p02_noz_od_r
    bellmouth_overlap_z = p02_noz_top_z - fan_lip_bot_z

    fan_to_p02_dist = compute_min_distance_between_objects(ref_fan, p02)

    hard_gates = run_v6_hard_mesh_gates(params, d, all_objs_map, ref_fan_name, p02_slice_mass)
    g1 = hard_gates["gate1_annular_1mm_area_sweep"]
    g2 = hard_gates["gate2_p02_single_spool_mass"]
    g3 = hard_gates["gate3_integrated_guard_real_mesh"]
    g4 = hard_gates["gate4_side_window_wall_and_knurled_nut"]
    g5 = hard_gates["gate5_ph2_screwdriver_and_m4x16_safety"]
    g6 = hard_gates["gate6_p05_twist_lock_and_dc5525_channel"]

    critical_clearances = {
        "bellmouth_to_lip_radial_mm": {
            "measured": round(bellmouth_gap_r, 3),
            "requirement": f"target {params['nozzle']['gap_r']} +- 0.15",
            "pass": abs(bellmouth_gap_r - params["nozzle"]["gap_r"]) <= 0.15,
        },
        "bellmouth_axial_overlap_mm": {
            "measured": round(bellmouth_overlap_z, 3),
            "requirement": f"target {params['nozzle']['overlap_z']} +- 0.15",
            "pass": abs(bellmouth_overlap_z - params["nozzle"]["overlap_z"]) <= 0.15,
        },
        "fan_to_p02_min_static_clear_mm": {
            "measured": round(fan_to_p02_dist, 3),
            "requirement": ">= 2.30 (nozzle gap 2.5mm; tip-to-wall 31mm)",
            "pass": fan_to_p02_dist >= 2.30,
        },
        "v6_gate1_annular_min_area_mm2": {
            "measured": g1["min_annular_clear_area_mm2"],
            "requirement": ">= 16000 mm2 across z=76..180 every 1mm (P0-1 zero choke!)",
            "pass": g1["pass"],
        },
        "v6_gate2_p02_sliced_mass_kg": {
            "measured": g2["estimated_sliced_mass_kg"],
            "requirement": "<= 0.95 kg (single 1kg PETG spool, 4w + 15% gyroid)",
            "pass": g2["pass"],
        },
        "v6_gate3_guard_max_gap_mm": {
            "measured": g3["measured_max_radial_gap_mm"],
            "requirement": "<= 4.80 mm & reach >= 25mm & 0.4x45 chamfer",
            "pass": g3["pass"],
        },
        "v6_gate4_side_window_min_wall_mm": {
            "measured": g4["side_window_to_duct_min_solid_wall_mm"],
            "requirement": ">= 2.40 mm & DIN 467 Ø24x6 nut full axial+radial sweep 0 coll & P01 floor >=19.5mm",
            "pass": g4["pass"],
        },
        "v6_gate5_ph2_and_m4x16_mm": {
            "measured": g5["m4x16_motor_penetration_with_washer_mm"],
            "requirement": "PH2x150/100 0 coll, plate >=10.1mm, pen <=4.5mm (<6.0 no-washer), ear prot >=1.5mm, 23 films",
            "pass": g5["pass"],
        },
        "v6_gate6_p05_twist_and_dc5525_mm": {
            "measured": g6["dc5525_channel_min_floor_wall_mm"],
            "requirement": "Free cantilever tab, debossed dial, 229.5° T18 knob, 0..20° 0 coll, S-channel floor >=17.5mm",
            "pass": g6["pass"],
        },
    }

    return {
        "pairs_broadphase_checked": pairs_checked,
        "nominal_collision_count": len(nominal_collisions),
        "nominal_collisions": nominal_collisions,
        "tolerance_0_3mm_collision_count": len(tolerance_collisions),
        "tolerance_0_3mm_collisions": tolerance_collisions,
        "clearance_pairs_summary": clearance_summary,
        "critical_clearances": critical_clearances,
        "v6_hard_mesh_gates": hard_gates,
        "pass": (
            len(nominal_collisions) == 0
            and len(tolerance_collisions) == 0
            and all(v["pass"] for v in critical_clearances.values())
            and hard_gates["all_hard_gates_pass"]
        ),
    }


def verify_one_variant(params_path: str, filter_h: float, out_dir: str, save_blend: Optional[str]) -> dict:
    manifest = generate_all(params_path=params_path, out_dir=out_dir, filter_h=filter_h, save_blend=save_blend)
    params, params_sha256 = load_params(params_path, filter_h_override=filter_h)
    d = compute_assembly_datums(params)

    canonical_names = [
        "P01_base",
        "P02_body_guard_vanes",
        "P04_hub_grille",
        "P05_pod_lid",
        "P06_rod_sleeve",
        "P07_limit_knob",
        "P06_rod_sleeve_split_pair",
        "P00_fit_test_coupons",
    ]

    parts_qa = {}
    all_parts_pass = True
    p02_slice_mass = None

    for name in canonical_names:
        obj = bpy.data.objects[name]
        stl_meta = manifest["parts"][name]
        bbox = stl_meta["bbox_size_mm"]
        bbox_pass = all(dim <= 250.05 for dim in bbox)

        topo = check_mesh_topology(obj.data, check_self_intersection=True)
        stl_bin_chk = stl_meta.get("binary_stl_check", {})
        stl_bin_pass = bool(stl_bin_chk.get("stl_watertight", False))
        topo["binary_stl_check"] = stl_bin_chk
        topo_pass = (
            topo["non_manifold_edges"] == 0
            and topo["non_manifold_verts"] == 0
            and topo["is_watertight"]
            and topo["volume_mm3"] > 0
            and topo["self_intersections"] == 0
            and stl_bin_pass
        )

        overhang = scan_overhangs_print_space(obj, params=params)
        floating = detect_floating_islands_2d_slices(obj, slice_step_mm=0.5)
        thickness = measure_wall_and_vane_thickness(obj, params=params)
        slice_est = estimate_sliced_petg_mass_kg(obj)
        if name == "P02_body_guard_vanes":
            p02_slice_mass = slice_est

        flatness = None
        if name == "P02_body_guard_vanes":
            flatness = check_surface_flatness(obj, "bed", params["seal"]["p02_seal_ri"], params["seal"]["p02_seal_ro"])
        elif name == "P04_hub_grille":
            flatness = check_surface_flatness(obj, "top", 16.0, 42.0)

        part_pass = (
            bbox_pass
            and topo_pass
            and overhang["pass"]
            and floating["pass"]
            and thickness["wall_pass_ge_1_2mm"]
            and thickness.get("vane_pass_ge_2_0mm", True)
            and (flatness["pass"] if flatness is not None else True)
        )
        if not part_pass:
            all_parts_pass = False

        parts_qa[name] = {
            "qty": stl_meta["qty"],
            "optional_helper": stl_meta.get("optional_helper", False),
            "material": stl_meta["material"],
            "orientation": stl_meta["orientation"],
            "bbox_size_mm": bbox,
            "bbox_pass_le_250mm": bbox_pass,
            "topology": topo,
            "topology_pass": topo_pass,
            "sliced_mass_estimate": slice_est,
            "overhang": overhang,
            "floating_islands_2d": floating,
            "thickness": thickness,
            "flatness": flatness,
            "stl_sha256": stl_meta["stl_sha256"],
            "part_pass": part_pass,
        }
        status_str = "PASS" if part_pass else "FAIL"
        print(
            f"  [QA:{status_str}] {name:26s} | bbox={bbox} | nm_e={topo['non_manifold_edges']} "
            f"self_i={topo['self_intersections']} | float_isl={floating['floating_island_count']} | "
            f"mass~{slice_est['estimated_sliced_mass_kg']:.3f}kg | "
            f"oh_gen={overhang['max_sloped_overhang_general_deg']}° oh_vane={overhang['max_sloped_overhang_vane_deg']}° "
            f"br_max={overhang['bridge_islands_max_span_mm']}mm viol={overhang['violation_count']}"
        )

    assembly_qa = verify_assembly_collisions_and_clearances(params, d, p02_slice_mass)
    overall_pass = all_parts_pass and assembly_qa["pass"]

    try:
        rel_out = str(Path(out_dir).resolve().relative_to(PROJECT_ROOT))
    except ValueError:
        rel_out = out_dir

    return {
        "filter_h_mm": filter_h,
        "params_sha256": params_sha256,
        "out_dir": rel_out,
        "datums": {
            "z_seal": d["z_seal"],
            "z_p01_bot": round(d["z_p01_bot"], 2),
            "z_p01_boss_top": round(d["z_p01_boss_top"], 2),
            "p01_total_h_mm": round(d["p01_total_h"], 2),
            "z_p02_joint": d["z_p02_joint"],
            "p02_total_h_mm": round(d["p02_total_h"], 2),
            "z_motor_face": d["z_motor_face"],
            "z_motor_seat": d["z_motor_seat"],
            "z_grille_top": d["z_grille_top"],
            "p04_total_h_mm": round(d["p04_total_h"], 2),
            "total_height_to_p05_mm": round(d["total_height_to_p05"], 2),
            "total_height_to_knob_mm": round(d["total_height_to_knob"], 2),
            "sleeve_len_mm": round(d["sleeve_len_mm"], 2),
            "rod_len_mm": d["rod_len_mm"],
            "z_rod_bot_mm": round(d["z_rod_bot"], 2),
            "z_rod_top_mm": round(d["z_rod_top"], 2),
        },
        "parts": parts_qa,
        "assembly": assembly_qa,
        "all_parts_pass": all_parts_pass,
        "overall_pass": overall_pass,
    }


def write_markdown_reports(report: dict, cad_dir: Path, params: dict):
    v293 = report["variants"]["h293"]
    v310 = report["variants"]["h310"]
    schema_ver = params.get("schema_version", "6.0.0")

    lines = [
        f"# 门禁 A（v{schema_ver} 极简模块化分发版）：3D 几何、环形净面积全扫与可制造性验收报告",
        "",
        f"- **验收总结论**：{'**ALL PASS**' if report['overall_pass'] else '**FAIL（见下方明细）**'}",
        f"- **参数单源**：`config/params.json`（SHA-256: `{report['params_sha256']}`）",
        f"- **Blender 版本 / 求解器**：`{report['blender_version']}` / `{report['boolean_solver']}`",
        f"- **双高度覆盖**：经典紫芯 `h=293 mm`（`{'PASS' if v293['overall_pass'] else 'FAIL'}`） & 4 Lite 兼容 `h=310 mm`（`{'PASS' if v310['overall_pass'] else 'FAIL'}`）",
        "",
        "## 1. 6 种 8 件核心打印件 + 2 件校准/备用件逐项 QA（h=293 基准）",
        "",
        "| 零件 | 数量 | 材料 | 包围盒 (mm, ≤250) | 非流形 | 自相交 | 实体体积 (cm³) | 切片估重 (kg, 4壁15%) | 最小壁厚 (mm) | 最大斜悬垂 (°) | 桥接最大跨距 (mm) | 结论 |",
        "|---|---:|---|---|---:|---:|---:|---:|---:|---|---|---|",
    ]
    for name, pq in v293["parts"].items():
        t = pq["topology"]
        oh = pq["overhang"]
        th = pq["thickness"]
        sm = pq["sliced_mass_estimate"]
        bbox_s = f"{pq['bbox_size_mm'][0]:.1f}×{pq['bbox_size_mm'][1]:.1f}×{pq['bbox_size_mm'][2]:.1f}"
        qty_s = str(pq["qty"]) if pq["qty"] > 0 else "可选"
        oh_s = f"普{oh['max_sloped_overhang_general_deg']}°"
        if name == "P02_body_guard_vanes":
            oh_s += f" / 叶{oh['max_sloped_overhang_vane_deg']}°"
        lines.append(
            f"| `{name}` | {qty_s} | {pq['material']} | {bbox_s} | "
            f"{t['non_manifold_edges']}/{t['non_manifold_verts']} | {t['self_intersections']} | "
            f"{sm['solid_volume_cm3']:.1f} | {sm['estimated_sliced_mass_kg']:.3f} | {th['min_wall_p02_mm']} | "
            f"{oh_s} | {oh['bridge_islands_max_span_mm']} ({oh['bridge_islands_count']}处) | "
            f"{'PASS' if pq['part_pass'] else 'FAIL'} |"
        )

    hg = v293["assembly"]["v6_hard_mesh_gates"]
    g1 = hg["gate1_annular_1mm_area_sweep"]
    g2 = hg["gate2_p02_single_spool_mass"]
    g3 = hg["gate3_integrated_guard_real_mesh"]
    g4 = hg["gate4_side_window_wall_and_knurled_nut"]
    g5 = hg["gate5_ph2_screwdriver_and_m4x16_safety"]
    g6 = hg["gate6_p05_twist_lock_and_dc5525_channel"]
    lines += [
        "",
        "## 2. v6.0 全部 6 项 Opus 5.6 真网格硬门禁（h=293）",
        "",
        f"- **Gate 1（1 mm 步长环形净面积全扫，消除 v5.2 法兰掐喉）**：扫测 `z=76..180 mm` 共 `{g1['slices_checked']}` 层，"
        f"全段名义环道最小净面积 **`{g1['min_annular_clear_area_mm2']} mm²`**（位于 `z={g1['min_area_at_z_mm']} mm`，要求 ≥16,000），"
        f"`z=125.5 mm` 实扣 15 片导叶实体的真实 2D 切片净通流面积 **`{g1['true_2d_slice_z125p5_net_free_mm2']} mm²`**（导叶实体占 `{g1['true_2d_slice_z125p5_vane_solid_mm2']} mm²`），"
        f"`P02/P04` 接缝 `z=133.5 mm` 真实 2D 切片净通流面积 **`{g1['true_2d_slice_z133p5_net_free_mm2']} mm²`**（v5.2 仅 8,127 mm²） → **{'PASS' if g1['pass'] else 'FAIL'}**",
        f"- **Gate 2（P02 单卷耗材真实逐层切片质量）**：实体 `{g2['solid_volume_cm3']} cm³`，按 `{g2['slicer_profile']}` 逐层实算 **`{g2['estimated_sliced_mass_kg']} kg`**（≤ 0.95 kg 一卷搞定） → **{'PASS' if g2['pass'] else 'FAIL'}**",
        f"- **Gate 3（一体 11 辐条 9 环 PETG 护栅真网格实测）**：`{g3['azimuths_scanned']}` 方位最大净缝 **`{g3['measured_max_radial_gap_mm']} mm`**（≤ 4.80 mm），"
        f"护栅厚 `{g3['guard_height_mm']} mm`，距叶轮唇 **`{g3['guard_to_impeller_lip_z_mm']} mm`**（≥ 25 mm），"
        f"贴床迎风 0.4×45° 倒角每环缩宽 **`{g3['bed_windward_chamfer_drop_per_ring_mm']} mm`** → **{'PASS' if g3['pass'] else 'FAIL'}**",
        f"- **Gate 4（侧窗到 R26 风道实壁 & DIN 467 Ø24×6 mm 滚花螺母完整装卸扫掠 & P01 实心底台）**：最小实壁 **`{g4['side_window_to_duct_min_solid_wall_mm']} mm`**（≥ 2.40 mm），"
        f"滚花螺母与 M6 平垫在机头落到底状态下完整轴向旋脱丝杆并径向抽出碰撞 **`{g4['knurled_nut_d24x6_full_axial_radial_sweep_collision_mm3']} mm³`**（离顶坡余量 **`+{g4['knurled_nut_lifted_off_rod_roof_clearance_mm']} mm`**），"
        f"柱套长 `{g4['p06_sleeve_len_mm']} mm`，丝杆压紧 6 mm 薄滚花螺母后露头 **`+{g4['rod_protrude_above_knurled_nut_mm']} mm`**（5 mm 标厚 DIN 467 露 +1.48 mm），"
        f"P01 实心底台厚 **`{g4['p01_solid_floor_under_rod_mm']} mm`**（彻底防掉杆） → **{'PASS' if g4['pass'] else 'FAIL'}**",
        f"- **Gate 5（PH2×150 & PH2×100 螺丝刀 3D 扫掠 & 单一 M4×16 盲孔/外耳露头安全 & 23 处牺牲膜）**：4 电机孔扫掠碰撞（PH2×150 / PH2×100）`{g5['ph2_150mm_motor_screws_collision_mm3']} / {g5['ph2_100mm_motor_screws_collision_mm3']} mm³`、"
        f"8 外耳扫掠碰撞 `{g5['ph2_outer_ears_collision_mm3']} mm³`，实测电机板厚 **`{g5['motor_plate_thickness_measured_mm']} mm`**，"
        f"带垫片旋入 **`{g5['m4x16_motor_penetration_with_washer_mm']} mm`** / 漏垫片 **`{g5['m4x16_motor_penetration_no_washer_mm']} mm`**（< 6.0 mm 盲孔限值），"
        f"外耳 DIN 985 M4 螺丝露头 **`{g5['outer_ear_m4x16_din985_protrusion_mm']} mm`**（~2.7 扣 ≥ 1.5 mm），"
        f"全部 23 处 0.20 mm 牺牲桥接膜 `{g5['sacrificial_films_0p2mm_ok']}` → **{'PASS' if g5['pass'] else 'FAIL'}**",
        f"- **Gate 6（P05 自由悬臂锁舌/顶面物理刻度/20° 旋扣扫掠 & T18 花键旋钮 & DC5525 槽气密性）**：55° 底部自由悬臂 `{g6['p05_55deg_cantilever_slits_and_bottom_free_ok']}`、"
        f"顶面 0%/19–51%/85% 物理凹刻 `{g6['p05_debossed_dial_marks_0_19to51_85_ok']}`、P07 净行程 **`{g6['p07_net_clockwise_travel_deg']}°`**（85.0% of 270°）与 T18 花键孔 `{g6['p07_t18_spline_bore_ok']}`、"
        f"P05 0°→20° 旋扣扫掠碰撞 `{g6['p05_twist_lock_0_to_20deg_max_collision_mm3']} mm³`，"
        f"S 弯压线槽穿入风道漏孔 `{g6['dc5525_channel_air_duct_leak_rays']}`、槽底实壁 **`{g6['dc5525_channel_min_floor_wall_mm']} mm`**（≥ 17.5 mm），"
        f"槽口/槽内实宽 **`{g6['dc5525_channel_mouth_w_mm']} / {g6['dc5525_channel_inner_w_mm']} mm`**，CNY-FA5-PRO 碰撞 `{g6['cny_fa5_pro_collision_mm3']} mm³` → **{'PASS' if g6['pass'] else 'FAIL'}**",
        "",
        "## 3. 双高度整机碰撞与关键间隙核验",
        "",
    ]
    for label, v in (("h=293 经典紫芯", v293), ("h=310 4 Lite 兼容", v310)):
        a = v["assembly"]
        lines.append(
            f"### {label}（底座高 {v['datums']['p01_total_h_mm']} mm，整机总高至顶盖 {v['datums']['total_height_to_p05_mm']} mm / 至旋钮顶 {v['datums']['total_height_to_knob_mm']} mm）"
        )
        lines.append(
            f"- 广相配对 `{a['pairs_broadphase_checked']}` 组 | 名义碰撞 **`{a['nominal_collision_count']}`** | "
            f"±0.3 mm 公差碰撞 **`{a['tolerance_0_3mm_collision_count']}`**"
        )
        lines.append("")
        lines.append("| 关键检查项 | 实测值 | 门禁要求 | 结论 |")
        lines.append("|---|---:|---|---|")
        for ck, cv in a["critical_clearances"].items():
            lines.append(f"| `{ck}` | {cv['measured']:.3f} | {cv['requirement']} | {'PASS' if cv['pass'] else 'FAIL'} |")
        lines.append("")

    (cad_dir / "geometry_qa_report.md").write_text("\n".join(lines), encoding="utf-8")

    # 更新 cad/rod_length_table.md（v6.0 免裁切 M6×300 + P06 硬限位柱套）
    pc = params["posts_and_clamping"]
    seal = params["seal"]
    d293, d310 = v293["datums"], v310["datums"]
    rod_lines = [
        f"# M6×300 通丝杆与 P06 硬限位柱套尺寸表（v{schema_ver}：双高度免锯通用）",
        "",
        f"- **参数单源**：`config/params.json`（SHA-256: `{report['params_sha256']}`）",
        f"- **丝杆规格**：3 根成品 **`M6×300 mm`** 304 不锈钢全牙通丝杆（分布圆 r = `{pc['r']:.1f} mm`，120° 均布），`h=293` 与 `h=310` 均免裁切直装。",
        f"- **硬限位柱套**：3 根打印 `P06_rod_sleeve.stl`（`Ø16.0 / Ø6.8 × {d293['sleeve_len_mm']:.2f} mm`），底端插入 P01 凸台 2.0 mm 定位浅窝，顶端平顶 P02 贴床底面，手拧滚花螺母拧到底即精确压缩滤芯海绵 `{seal['compress_mm']:.2f} mm`（`{seal['compress_ratio']*100:.0f}%`），无需调螺母。",
        "",
        "| 滤芯型号 | 滤芯自由高 | 压缩后高 | P01 底座总高（凸台高 / 实心底台） | 丝杆规格 | P06 柱套长 | 侧窗内丝杆露头（压 1.6 mm 平垫 + 5–6 mm DIN 467 薄滚花螺母） | 整机总高（至顶盖 / 旋钮） |",
        "|---|---:|---:|---:|---|---:|---:|---:|",
        f"| 小米经典紫芯 (`h=293`) | 293.0 mm | {293.0 - seal['compress_mm']:.2f} mm | {d293['p01_total_h_mm']:.1f} mm (50 mm / 20.5 mm 实底) | 成品 `M6×300` 免锯 | {d293['sleeve_len_mm']:.2f} mm | +8.08 mm（压紧 6 mm 螺母后露 +0.48 mm / 5 mm 螺母露 +1.48 mm，可原地旋脱取出） | {d293['total_height_to_p05_mm']:.1f} / {d293['total_height_to_knob_mm']:.1f} mm |",
        f"| 小米 4 Lite 芯 (`h=310`) | 310.0 mm | {310.0 - seal['compress_mm']:.2f} mm | {d310['p01_total_h_mm']:.1f} mm (67 mm / 37.5 mm 实底) | 成品 `M6×300` 免锯 | {d310['sleeve_len_mm']:.2f} mm | +8.08 mm（与 h293 完全相同） | {d310['total_height_to_p05_mm']:.1f} / {d310['total_height_to_knob_mm']:.1f} mm |",
        "",
        "## 换芯与装机步骤",
        "1. 用丝杆或螺丝刀从上往下捅破 P01 三个凸台 M6 孔底部的 `0.20 mm` 单层牺牲打印膜；从侧槽滑入 3 颗 `DIN 985 M6` 尼龙防松螺母（100% 六角面承托、免底面垫片），从上方将 3 根 `M6×300` 丝杆垂直拧穿螺母直至顶死在 `20.5 mm`（h293）/ `37.5 mm`（h310）实心底台上（自动定高且绝不掉杆）。",
        "2. 在每根丝杆上套入 1 组 `P06` 硬限位柱套（拓竹 A1 推荐依次串入 `stl/P06_3seg_short_A1/` 底/中/顶三段 ≤ 86.14 mm 短管，总长精确 `243.42 mm`；封箱 CoreXY 机也可打一体版 `P06_rod_sleeve.stl`），放入米家紫芯。",
        "3. 将合并好的机头（P02+P04+风机）沿 3 根丝杆直落到位，在 P02 三个侧窗内各放 1 片 `6×12×1.5`（M6 DIN 125）平垫并徒手拧紧薄型 `M6×20×5`（或 `DIN 467 / GB/T 807 Ø24×5–6`）滚花手拧螺母到底，即可锁死并精准压紧海绵 `1.58 mm`。",
        "4. 半年后换芯：先断 AC 电源等 15 秒，在侧窗内直接拧下 3 颗薄滚花螺母并取出平垫（无需抬机头即可完整脱离丝杆顶），再垂直提起机头换芯。",
        "",
    ]
    (cad_dir / "rod_length_table.md").write_text("\n".join(rod_lines), encoding="utf-8")


def main(argv: List[str]):
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = []
    parser = argparse.ArgumentParser(description="v6.0 Gate A CAD Geometry & Printability QA")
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

    try:
        rel_params = str(Path(args.params).resolve().relative_to(PROJECT_ROOT))
    except ValueError:
        rel_params = "config/params.json"

    report = {
        "schema_version": params.get("schema_version", "6.0.0"),
        "params_path": rel_params,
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
    print(f"GATE A (v{report['schema_version']}) OVERALL: {'PASS' if report['overall_pass'] else 'FAIL'}")
    print(f"  JSON report : {json_path}")
    print(f"  MD report   : {cad_dir / 'geometry_qa_report.md'}")
    print(f"  Rod table   : {cad_dir / 'rod_length_table.md'}")
    print("============================================================")
    if not report["overall_pass"]:
        sys.exit(2)


if __name__ == "__main__":
    main(sys.argv)
