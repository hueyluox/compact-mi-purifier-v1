#!/usr/bin/env python3
"""
v9.0 Apex（第一性原理物理极限版 · Apex-Top Monocoque）自动化几何全检与四代进化账本验收脚本（Blender 5.3.x）。

硬门禁覆盖：
  1. 9/9 件二进制 STL 100% 闭流形、nm=0、si=0、float32 二进制 STL 闭流形、全件严格 ≤ 250 mm（拓竹 A1 热床内）；
  2. 打印悬垂与 0 支撑校验：全件无 >45° 违规面、0 浮空孤岛（0.5 mm 逐层 2D 切片）、全部桥接有效跨距 ≤ 10.5 mm（悬挑 ≤ 0.90 mm）、0 封孔牺牲膜；
  3. 顶洞 4 颗电机孔 + 171.5° 防退 M4 + P01 3×M6 全 0 遮挡 0 封膜 + PH2×100/150 3D 扫掠 0 碰撞；
  4. 创泽 Ø10 硬橡胶护套同心拱顶腔外壁全周 ≥ 2.65 mm、P04 颈部实壁全段 ≥ 2.90 mm、防手指进风 ≤ 4.80 mm (距叶轮 ≥ 25 mm) / 出风 ≤ 5.80 mm；
  5. 整机装配坐标系 BVH 全零件两两 0 穿透碰撞（含创泽风机+Ø10 护套、紫滤芯、3×M6 丝杆、3×整根卧打 P06、6×倒打外展建筑脚、5×M4+1 螺母、XY-KPWM 27mm 盒身+79×12 展开卡扣+15mm 接线区、DC5525 线、6 硅胶脚垫），
     外加 P02↔P04 6 爪 43° 旋卡「+15° 落入态 + 垂直下落 + 0° 锁定全扫掠」0 碰撞与 P05 0°..20° 旋扣 0 碰撞；
  6. 精准实测四代（v6.0.0 → v7.0.2 → v8.0.3 → v9.0 Apex）实心体积、包络体积、0.6mm 校准克重与 3D 质心 6 脚抗推倒账本，写入 v9/cad/geometry_qa_v9.json。

运行方式（在项目根目录）：
  /opt/homebrew/bin/blender --background --python-exit-code 1 --python v9/cad/verify_geometry_v9.py
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from collections import deque
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import bpy
import bmesh
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

V9_CAD_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_CAD_DIR.parent
REPO_ROOT = V9_ROOT.parent
V6_CAD_DIR = REPO_ROOT / "cad"
V7_CAD_DIR = REPO_ROOT / "v7" / "cad"
V8_CAD_DIR = REPO_ROOT / "v8" / "cad"

for p in (V9_CAD_DIR, V8_CAD_DIR, V7_CAD_DIR, V6_CAD_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from cad_utils_v9 import (
    bm_to_object,
    check_mesh_topology,
    compute_assembly_datums_v9,
    get_boolean_solver,
    load_params_v9,
    make_cylinder,
)
from generate_purifier_v9 import _dc5525_sbend_y_v9, generate_all_v9


# =============================================================================
# 通用网格与 BVH 辅助
# =============================================================================

def get_print_matrix(obj: bpy.types.Object) -> Matrix:
    flat = obj.get("print_matrix_flat")
    if flat and len(flat) == 16:
        return Matrix([flat[0:4], flat[4:8], flat[8:12], flat[12:16]])
    return Matrix.Identity(4)


def _ensure_outward_normals(bm: bmesh.types.BMesh) -> None:
    bm.normal_update()
    if bm.calc_volume(signed=True) < 0.0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces[:])
        bm.normal_update()


def _build_bvh_from_obj(obj: bpy.types.Object, transform: Optional[Matrix] = None) -> Tuple[BVHTree, bmesh.types.BMesh]:
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    if transform is not None:
        bmesh.ops.transform(bm, matrix=transform, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    _ensure_outward_normals(bm)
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


def compute_boolean_intersection_volume(obj_a: bpy.types.Object, obj_b: bpy.types.Object) -> float:
    mesh_a = obj_a.data.copy()
    tmp_a = bpy.data.objects.new("_qa9_inter_a", mesh_a)
    bpy.context.scene.collection.objects.link(tmp_a)
    mod = tmp_a.modifiers.new("_qa9_inter", "BOOLEAN")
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


# =============================================================================
# 悬垂、双侧支撑桥接与 2D 逐层浮空孤岛检测（全机严格 ≤ 45.0°，无导叶放宽特例！）
# =============================================================================

def scan_overhangs_print_space_v9(
    obj: bpy.types.Object,
    max_general_deg: float = 45.0,
    max_bridge_span_mm: float = 10.5,
) -> dict:
    tf = get_print_matrix(obj)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:], quad_method="BEAUTY", ngon_method="EAR_CLIP")
    _ensure_outward_normals(bm)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()

    bed_faces = 0
    bridge_face_indices = set()
    sloped_max_general = 0.0
    violations = []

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
        sloped_max_general = max(sloped_max_general, ang_deg)
        if ang_deg > max_general_deg + 0.05 and area > 0.05:
            violations.append({
                "face_idx": f.index,
                "angle_deg": round(ang_deg, 2),
                "limit_deg": max_general_deg,
                "area_mm2": round(area, 3),
                "center_print_mm": [round(c.x, 2), round(c.y, 2), round(c.z, 2)],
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

        cx = sum(p[0] for p in pts_xy) / len(pts_xy)
        cy = sum(p[1] for p in pts_xy) / len(pts_xy)
        radii = [math.hypot(x - cx, y - cy) for x, y in pts_xy]
        radial_band = max(radii) - min(radii)

        island_set = {f_i.index for f_i in island_faces}
        sup_pts = []
        for f_i in island_faces:
            for e in f_i.edges:
                other_fs = [nf for nf in e.link_faces if nf.index not in island_set]
                if other_fs and any(min(v.co.z for v in nf.verts) < z_avg - 0.12 for nf in other_fs):
                    sup_pts.append((e.verts[0].co.x, e.verts[0].co.y))
                    sup_pts.append((e.verts[1].co.x, e.verts[1].co.y))

        def _pt_in_tri_2d(px, py, ax, ay, bx, by, ccx, ccy):
            d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by)
            d2 = (px - ccx) * (by - ccy) - (bx - ccx) * (py - ccy)
            d3 = (px - ax) * (ccy - ay) - (ccx - ax) * (py - ay)
            return not (((d1 < -1e-6) or (d2 < -1e-6) or (d3 < -1e-6)) and ((d1 > 1e-6) or (d2 > 1e-6) or (d3 > 1e-6)))

        center_inside = any(
            _pt_in_tri_2d(cx, cy, f_i.verts[0].co.x, f_i.verts[0].co.y, f_i.verts[1].co.x, f_i.verts[1].co.y, f_i.verts[2].co.x, f_i.verts[2].co.y)
            for f_i in island_faces if len(f_i.verts) == 3
        )
        angs = sorted(math.atan2(y - cy, x - cx) for x, y in pts_xy)
        max_ang_gap = max([(angs[(k + 1) % len(angs)] - angs[k]) % (2.0 * math.pi) for k in range(len(angs))], default=2.0 * math.pi)
        is_true_annulus = (not center_inside) and (min(radii) > 2.0) and (radial_band > 0.1) and (max_ang_gap < math.radians(150.0))

        best_supported_span = float("inf")
        best_cantilever = float("inf")
        raw_min_span = float("inf")
        max_len = 0.0
        for deg in range(0, 180, 5):
            a = math.radians(deg)
            ca, sa = math.cos(a), math.sin(a)
            all_p = [x * ca + y * sa for x, y in pts_xy]
            span = max(all_p) - min(all_p)
            raw_min_span = min(raw_min_span, span)
            max_len = max(max_len, span)
            if sup_pts:
                sup_p = [x * ca + y * sa for x, y in sup_pts]
                cant = max(0.0, min(sup_p) - min(all_p), max(all_p) - max(sup_p))
            else:
                cant = span
            if cant <= 0.90:
                if span < best_supported_span:
                    best_supported_span = span
                    best_cantilever = cant
            elif cant < best_cantilever and best_supported_span == float("inf"):
                best_cantilever = cant

        if is_true_annulus:
            effective_span = min(raw_min_span, radial_band)
            cantilever_mm = 0.0
        elif best_supported_span < float("inf"):
            effective_span = best_supported_span
            cantilever_mm = best_cantilever
        else:
            effective_span = raw_min_span
            cantilever_mm = best_cantilever if best_cantilever < float("inf") else raw_min_span

        island_pass = (effective_span <= max_bridge_span_mm) and (cantilever_mm <= 0.90 or effective_span <= 0.90)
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
            violations.append({
                "face_idx": island_faces[0].index,
                "angle_deg": 90.0,
                "limit_deg": max_general_deg,
                "area_mm2": round(area_sum, 2),
                "center_print_mm": [round(cx, 2), round(cy, 2), round(z_avg, 2)],
                "reason": f"bridge_span={effective_span:.2f}mm, cantilever={cantilever_mm:.2f}mm",
            })

    bm.free()
    violations.sort(key=lambda x: (-x["angle_deg"], -x["area_mm2"]))
    return {
        "bed_contact_faces": bed_faces,
        "max_sloped_overhang_deg": round(sloped_max_general, 2),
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
    tf = get_print_matrix(obj)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    _ensure_outward_normals(bm)

    zs = [v.co.z for v in bm.verts]
    z_min, z_max = min(zs), max(zs)
    tris = []
    for f in bm.faces:
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        tris.append((v0.copy(), v1.copy(), v2.copy(), f.normal.copy(), min(v0.z, v1.z, v2.z), max(v0.z, v1.z, v2.z)))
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
                if (pa.z <= z_p < pb.z) or (pb.z <= z_p < pa.z):
                    t = (z_p - pa.z) / (pb.z - pa.z)
                    pts.append((pa.x + t * (pb.x - pa.x), pa.y + t * (pb.y - pa.y)))
            if len(pts) == 2:
                (x0, y0), (x1, y1) = pts
                dx, dy = x1 - x0, y1 - y0
                if math.hypot(dx, dy) < 1e-7:
                    continue
                if dy * fn.x - dx * fn.y < 0.0:
                    x0, y0, x1, y1 = x1, y1, x0, y0
                segs.append(((x0, y0), (x1, y1)))

        def _qkey(pt: Tuple[float, float]) -> Tuple[int, int]:
            return (int(round(pt[0] * 100.0)), int(round(pt[1] * 100.0)))

        adj: Dict[Tuple[int, int], List[int]] = {}
        for idx, (p0, p1) in enumerate(segs):
            adj.setdefault(_qkey(p0), []).append(idx)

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
                nxt = next((cand for cand in adj.get(ek, ()) if not used[cand]), None)
                if nxt is None:
                    break
                used[nxt] = True
                ring.append(segs[nxt][0])
                cur_end = segs[nxt][1]
            if len(ring) < 3:
                continue
            area2 = sum(ring[m][0] * ring[(m + 1) % len(ring)][1] - ring[(m + 1) % len(ring)][0] * ring[m][1] for m in range(len(ring)))
            area = 0.5 * area2
            if area > min_island_area_mm2:
                xs = [p[0] for p in ring]
                ys = [p[1] for p in ring]
                solid_loops.append({"pts": ring, "area": area, "bbox": (min(xs), max(xs), min(ys), max(ys)), "cx": sum(xs) / len(xs), "cy": sum(ys) / len(ys)})
        return solid_loops

    def _pt_in_poly(px: float, py: float, poly: List[Tuple[float, float]]) -> bool:
        inside = False
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            if (y1 > py) != (y2 > py):
                if px < x1 + (py - y1) * (x2 - x1) / (y2 - y1):
                    inside = not inside
        return inside

    def _loops_overlap_xy(cur: dict, prev: dict, tol: float) -> bool:
        ax0, ax1, ay0, ay1 = cur["bbox"]
        bx0, bx1, by0, by1 = prev["bbox"]
        if ax1 + tol < bx0 or bx1 + tol < ax0 or ay1 + tol < by0 or by1 + tol < ay0:
            return False
        c_pts, p_pts = cur["pts"], prev["pts"]
        sc, sp = max(1, len(c_pts) // 24), max(1, len(p_pts) // 24)
        for px, py in c_pts[::sc]:
            if _pt_in_poly(px, py, p_pts):
                return True
        for px, py in p_pts[::sp]:
            if _pt_in_poly(px, py, c_pts):
                return True
        tol2 = tol * tol
        for cx, cy in c_pts[::sc]:
            for px, py in p_pts[::sp]:
                if (cx - px) ** 2 + (cy - py) ** 2 <= tol2:
                    return True
        return False

    n_slices = max(1, int(math.floor((z_max - z_min) / slice_step_mm)))
    prev_loops: List[dict] = []
    floating = []
    for k in range(n_slices):
        z_p = z_min + (k + 0.5) * slice_step_mm
        if z_p >= z_max - 0.05:
            break
        cur_loops = _slice_solid_loops(z_p)
        if z_p > z_min + 0.65:
            for lp in cur_loops:
                if not any(_loops_overlap_xy(lp, pl, xy_overhang_tol_mm) for pl in prev_loops):
                    floating.append({"z_print_mm": round(z_p - z_min, 2), "area_mm2": round(lp["area"], 2), "center_xy_mm": [round(lp["cx"], 2), round(lp["cy"], 2)]})
        prev_loops = cur_loops

    return {"slices_checked": n_slices, "floating_island_count": len(floating), "floating_islands_top5": floating[:5], "pass": len(floating) == 0}


# =============================================================================
# 精确四面体质量/重心、0.6mm 切片耗材估算与 v6→v7→v8→v9 四代进化账本
# =============================================================================

def integrate_mesh_volume_and_centroid(bm: bmesh.types.BMesh) -> Tuple[float, Vector]:
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    vol6_sum = 0.0
    cx_sum = cy_sum = cz_sum = 0.0
    for f in bm.faces:
        if len(f.verts) != 3:
            continue
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        v6 = v0.dot(v1.cross(v2))
        vol6_sum += v6
        cx_sum += v6 * (v0.x + v1.x + v2.x)
        cy_sum += v6 * (v0.y + v1.y + v2.y)
        cz_sum += v6 * (v0.z + v1.z + v2.z)
    vol = vol6_sum / 6.0
    if abs(vol) < 1e-9:
        return 0.0, Vector((0.0, 0.0, 0.0))
    return abs(vol), Vector((cx_sum / (4.0 * vol6_sum), cy_sum / (4.0 * vol6_sum), cz_sum / (4.0 * vol6_sum)))


def estimate_sliced_petg_mass_06mm_v9(obj: bpy.types.Object, params: dict, slice_step_mm: float = 1.0) -> dict:
    sp = params["slicing_profile_06mm_v9"]
    pc = params["printer_constraints"]
    rho = float(pc.get("petg_density_g_cm3", 1.25))
    flow = float(pc.get("petg_flow_ratio", 0.94))
    rho_eff = rho * flow
    lw = float(pc.get("line_width_mm", 0.62))

    n = obj.name
    if n.startswith("P04"):
        n_walls, infill = int(sp["p04_wall_loops"]), float(sp["p04_infill_pct"]) / 100.0
    elif n.startswith("P01"):
        n_walls, infill = int(sp["p01_wall_loops"]), float(sp["p01_infill_pct"]) / 100.0
    elif n.startswith("P02"):
        n_walls, infill = int(sp["p02_wall_loops"]), float(sp["p02_infill_pct"]) / 100.0
    elif n.startswith("P05"):
        n_walls, infill = int(sp["p05_wall_loops"]), float(sp["p05_infill_pct"]) / 100.0
    else:
        n_walls, infill = int(sp["p06_wall_loops"]), float(sp["p06_infill_pct"]) / 100.0

    tf = get_print_matrix(obj)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.transform(bm, matrix=tf, verts=bm.verts[:])
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    _ensure_outward_normals(bm)
    vol_solid_mm3 = abs(bm.calc_volume(signed=True))
    vol_solid_cm3 = vol_solid_mm3 / 1000.0
    zs = [v.co.z for v in bm.verts]
    z_min, z_max = min(zs), max(zs)

    w_wall = n_walls * lw
    t_skin = 0.80
    tris = []
    horiz_skin: Dict[int, float] = {}
    for f in bm.faces:
        v0, v1, v2 = f.verts[0].co, f.verts[1].co, f.verts[2].co
        tris.append((v0.copy(), v1.copy(), v2.copy(), f.normal.copy(), min(v0.z, v1.z, v2.z), max(v0.z, v1.z, v2.z)))
        if abs(f.normal.z) > 0.92:
            zc = (v0.z + v1.z + v2.z) / 3.0
            z_in_mid = zc + (0.5 * t_skin if f.normal.z < 0 else -0.5 * t_skin)
            zb = int(math.floor((z_in_mid - z_min) / slice_step_mm))
            horiz_skin[zb] = horiz_skin.get(zb, 0.0) + f.calc_area()
    bm.free()

    n_bins = max(1, int(math.ceil((z_max - z_min) / slice_step_mm)))
    plastic_mm3 = 0.0
    solid_chk = 0.0
    # 按 0.6mm 椭圆形挤出截面有效填充率 (0.955) 与精确 t_skin/slice_step 权重积分，消除粗略 1mm 顶底壳与薄壁双计高估
    skin_frac = min(1.0, t_skin / slice_step_mm)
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
            vt = (v0, v1, v2)
            for ia, ib in ((0, 1), (1, 2), (2, 0)):
                pa, pb = vt[ia], vt[ib]
                if (pa.z <= z_p < pb.z) or (pb.z <= z_p < pa.z):
                    t = (z_p - pa.z) / (pb.z - pa.z)
                    pts.append((pa.x + t * (pb.x - pa.x), pa.y + t * (pb.y - pa.y)))
            if len(pts) == 2:
                (x0, y0), (x1, y1) = pts
                dx, dy = x1 - x0, y1 - y0
                sl = math.hypot(dx, dy)
                if sl < 1e-9:
                    continue
                perim_sum += sl
                if dy * fn.x - dx * fn.y < 0.0:
                    x0, y0, x1, y1 = x1, y1, x0, y0
                area2_sum += x0 * y1 - x1 * y0
        A_sl = max(0.0, 0.5 * area2_sum)
        solid_chk += A_sl * slice_step_mm
        A_skin = min(A_sl, horiz_skin.get(bi, 0.0) * skin_frac)
        A_wall = min(max(0.0, A_sl - A_skin), perim_sum * w_wall * 0.94)
        A_core = max(0.0, A_sl - A_skin - A_wall)
        plastic_mm3 += (A_skin + A_wall + infill * A_core) * slice_step_mm * 0.955

    scale_corr = (vol_solid_mm3 / solid_chk) if solid_chk > 1e-3 else 1.0
    plastic_cm3 = (plastic_mm3 * scale_corr) / 1000.0
    return {
        "solid_volume_cm3": round(vol_solid_cm3, 2),
        "solid_100pct_mass_g": round(vol_solid_cm3 * rho_eff, 1),
        "sliced_06mm_plastic_cm3": round(plastic_cm3, 2),
        "sliced_06mm_mass_g": round(plastic_cm3 * rho_eff, 1),
        "fill_factor": round(plastic_cm3 / max(vol_solid_cm3, 1e-6), 3),
        "profile": f"0.6mm nozzle, {n_walls}w ({w_wall:.2f}mm), {int(infill*100)}% gyroid, PETG {rho}*flow {flow}={rho_eff:.3f} g/cm3",
    }


def _read_stl_volume_cm3(stl_path: Path) -> float:
    raw = stl_path.read_bytes()
    n_tris = struct.unpack_from("<I", raw, 80)[0]
    unpack = struct.Struct("<12fH").unpack_from
    off = 84
    vol6 = 0.0
    for _ in range(n_tris):
        vals = unpack(raw, off)
        off += 50
        v0 = Vector((vals[3], vals[4], vals[5]))
        v1 = Vector((vals[6], vals[7], vals[8]))
        v2 = Vector((vals[9], vals[10], vals[11]))
        vol6 += v0.dot(v1.cross(v2))
    return abs(vol6) / 6000.0


def compute_quadrilogy_ledger_and_stability(params: dict, d: dict, sliced_map: Dict[str, dict]) -> dict:
    """实时直读现网 v6 / v7 / v8 STL 并核算 v9.1 四代实心体积、耗材克重与 Ø222 齐平 6 脚底座抗推倒账本。"""
    g_acc = 9.80665
    z_ground = d["z_foot_bot"]                              # -328.42

    v9_solid_parts = {
        "P01_spider_hub_v9": sliced_map["P01_spider_hub_v9"]["solid_volume_cm3"],
        "P02_drum_v9": sliced_map["P02_drum_v9"]["solid_volume_cm3"],
        "P04_monocoque_v9": sliced_map["P04_monocoque_v9"]["solid_volume_cm3"],
        "P05_pod_lid_kpwm_v9": sliced_map["P05_pod_lid_kpwm_v9"]["solid_volume_cm3"],
        "P06_flat_std_v9_x2": round(2.0 * sliced_map["P06_flat_std_v9"]["solid_volume_cm3"], 2),
        "P06_flat_wire_v9_x1": sliced_map["P06_flat_wire_v9"]["solid_volume_cm3"],
        "P06_filter_shims_v91": sliced_map["P06_filter_shims_v91"]["solid_volume_cm3"],
    }
    v9_solid_total_cm3 = round(sum(v9_solid_parts.values()), 2)

    v9_mass_cal_parts = {
        "P01_spider_hub_v9": sliced_map["P01_spider_hub_v9"]["sliced_06mm_mass_g"],
        "P02_drum_v9": sliced_map["P02_drum_v9"]["sliced_06mm_mass_g"],
        "P04_monocoque_v9": sliced_map["P04_monocoque_v9"]["sliced_06mm_mass_g"],
        "P05_pod_lid_kpwm_v9": sliced_map["P05_pod_lid_kpwm_v9"]["sliced_06mm_mass_g"],
        "P06_flat_std_v9_x2": round(2.0 * sliced_map["P06_flat_std_v9"]["sliced_06mm_mass_g"], 1),
        "P06_flat_wire_v9_x1": sliced_map["P06_flat_wire_v9"]["sliced_06mm_mass_g"],
        "P06_filter_shims_v91": sliced_map["P06_filter_shims_v91"]["sliced_06mm_mass_g"],
    }
    v9_mass_cal_total_g = round(sum(v9_mass_cal_parts.values()), 1)

    def _sum_stl_vols(base_dir: Path, spec: Tuple[Tuple[str, int], ...]) -> float:
        tot = 0.0
        for fn, qty in spec:
            sp = base_dir / fn
            if not sp.exists() and fn == "P04_hub_grille_slim.stl":
                sp = base_dir / "P04_hub_grille.stl"
            if sp.exists():
                tot += _read_stl_volume_cm3(sp) * qty
        return round(tot, 2)

    v6_solid = _sum_stl_vols(REPO_ROOT / "stl" / "h293", (
        ("P01_base.stl", 1), ("P02_body_guard_vanes.stl", 1), ("P04_hub_grille_slim.stl", 1),
        ("P05_pod_lid.stl", 1), ("P06_rod_sleeve.stl", 3), ("P07_limit_knob.stl", 1),
    ))
    v7_solid = _sum_stl_vols(REPO_ROOT / "v7" / "stl" / "h293", (
        ("P01_base_v7.stl", 1), ("P02_body_guard_vanes_v7.stl", 1), ("P04_hub_grille_v7.stl", 1),
        ("P05_pod_lid_kpwm_v7.stl", 1), ("P06_rod_sleeve_std_v7.stl", 2), ("P06_rod_sleeve_wire_v7.stl", 1),
    ))
    v8_solid = _sum_stl_vols(REPO_ROOT / "v8" / "stl" / "h293", (
        ("P01_base_v8.stl", 1), ("P02_body_guard_vanes_v8.stl", 1), ("P04_hub_grille_v8.stl", 1),
        ("P05_pod_lid_kpwm_v8.stl", 1), ("P06_rod_sleeve_std_v8.stl", 2), ("P06_rod_sleeve_wire_v8.stl", 1),
    ))

    tg = params["targets_and_gates"]
    v6_m, v7_m, v8_m = float(tg["v6_baseline"]["weight_g"]), float(tg["v7_baseline"]["weight_g"]), float(tg["v8_baseline"]["weight_g"])
    v6_hL, v7_hL, v8_hL = float(tg["v6_baseline"]["head_L"]), float(tg["v7_baseline"]["head_L"]), float(tg["v8_baseline"]["head_L"])
    v6_wL, v7_wL, v8_wL = float(tg["v6_baseline"]["whole_L"]), float(tg["v7_baseline"]["whole_L"]), float(tg["v8_baseline"]["whole_L"])

    def _pct(new_v: float, old_v: float) -> float:
        return round((old_v - new_v) / max(old_v, 1e-6) * 100.0, 2)

    quadrilogy = {
        "solid_volume_cm3": {
            "v6": v6_solid, "v7": v7_solid, "v8": v8_solid, "v9": v9_solid_total_cm3,
            "v9_vs_v8_pct": _pct(v9_solid_total_cm3, v8_solid),
            "v9_vs_v7_pct": _pct(v9_solid_total_cm3, v7_solid),
            "v9_vs_v6_pct": _pct(v9_solid_total_cm3, v6_solid),
            "gate_le_800_pass": v9_solid_total_cm3 <= float(tg["solid_vol_v9_hard_gate_max_cm3"]),
        },
        "v9_solid_parts_cm3": v9_solid_parts,
        "mass_06mm_est_g": {
            "v6_real": v6_m, "v7_cal": v7_m, "v8_cal": v8_m, "v9_est": v9_mass_cal_total_g,
            "v9_vs_v8_pct": _pct(v9_mass_cal_total_g, v8_m),
            "v9_vs_v7_pct": _pct(v9_mass_cal_total_g, v7_m),
            "v9_vs_v6_pct": _pct(v9_mass_cal_total_g, v6_m),
            "gate_le_800_pass": v9_mass_cal_total_g <= float(tg["filament_mass_v9_hard_gate_max_g"]),
        },
        "v9_mass_est_parts_g": v9_mass_cal_parts,
        "head_envelope_L": {
            "v6": v6_hL, "v7": v7_hL, "v8": v8_hL, "v9": round(d["head_envelope_vol_L"], 3),
            "v9_vs_v8_pct": _pct(d["head_envelope_vol_L"], v8_hL),
            "v9_vs_v6_pct": _pct(d["head_envelope_vol_L"], v6_hL),
        },
        "whole_envelope_L": {
            "v6": v6_wL, "v7": v7_wL, "v8": v8_wL, "v9": round(d["whole_envelope_vol_L"], 3),
            "v9_vs_v8_pct": _pct(d["whole_envelope_vol_L"], v8_wL),
            "v9_vs_v6_pct": _pct(d["whole_envelope_vol_L"], v6_wL),
        },
    }

    # 3D 四面体真实质心与 6 脚抗倾覆力矩积分
    v9_items = []
    for name in ("P01_spider_hub_v9", "P02_drum_v9", "P04_monocoque_v9", "P05_pod_lid_kpwm_v9"):
        obj = bpy.data.objects[name]
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        _, cg = integrate_mesh_volume_and_centroid(bm)
        bm.free()
        m_g = sliced_map[name]["sliced_06mm_mass_g"]
        v9_items.append({"name": name, "mass_g": m_g, "x_cg_mm": round(cg.x, 2), "z_asm_mm": round(cg.z, 2), "z_above_desk_mm": round(cg.z - z_ground, 2)})

    # 3 根整根卧打 P06 真实装配质心
    p06_std_m = sliced_map["P06_flat_std_v9"]["sliced_06mm_mass_g"]
    p06_wire_m = sliced_map["P06_flat_wire_v9"]["sliced_06mm_mass_g"]
    for aname, m_g in (
        ("ASM_P06_flat_std_60deg", p06_std_m),
        ("ASM_P06_flat_std_300deg", p06_std_m),
        ("ASM_P06_flat_wire_180deg", p06_wire_m),
    ):
        bm_p = bmesh.new()
        bm_p.from_mesh(bpy.data.objects[aname].data)
        _, cgp = integrate_mesh_volume_and_centroid(bm_p)
        bm_p.free()
        v9_items.append({"name": aname, "mass_g": m_g, "x_cg_mm": round(cgp.x, 2), "z_asm_mm": round(cgp.z, 2), "z_above_desk_mm": round(cgp.z - z_ground, 2)})

    z_fan_cg = 0.5 * (float(params["chamber"]["blade_exit_z_min"]) + float(params["chamber"]["motor_flange_z"]))
    z_flt_cg = 0.5 * (d["z_filter_bot"] + d["z_filter_top"])
    z_rod_cg = 0.5 * (d["z_rod_bot"] + d["z_rod_top"])
    z_kpwm_cg = d["z_p05_top"] - 10.0
    z_feet_cg = z_ground + 2.5
    # v9 净省 7 颗 M4 螺钉 + 7 颗 M4 螺母（仅 5 螺 + 1 母 -> 约 13 g）
    hw_items = [
        {"name": "FLH175P-DC24V-A2 fan", "mass_g": 850.0, "x_cg_mm": 0.0, "z_asm_mm": round(z_fan_cg, 2), "z_above_desk_mm": round(z_fan_cg - z_ground, 2)},
        {"name": "Mi_Purple_HEPA_filter", "mass_g": 850.0, "x_cg_mm": 0.0, "z_asm_mm": round(z_flt_cg, 2), "z_above_desk_mm": round(z_flt_cg - z_ground, 2)},
        {"name": "3x_M6x300_rods_and_nuts", "mass_g": 215.0, "x_cg_mm": 0.0, "z_asm_mm": round(z_rod_cg, 2), "z_above_desk_mm": round(z_rod_cg - z_ground, 2)},
        {"name": "5x_M4x16_and_1x_M4_nyloc", "mass_g": 13.0, "x_cg_mm": -3.0, "z_asm_mm": round(d["z_p02_joint"], 2), "z_above_desk_mm": round(d["z_p02_joint"] - z_ground, 2)},
        {"name": "XY-KPWM_and_DC5525_cable", "mass_g": 95.0, "x_cg_mm": -12.0, "z_asm_mm": round(z_kpwm_cg, 2), "z_above_desk_mm": round(z_kpwm_cg - z_ground, 2)},
        {"name": "6x_silicone_feet_20x5", "mass_g": 18.0, "x_cg_mm": 0.0, "z_asm_mm": round(z_feet_cg, 2), "z_above_desk_mm": round(z_feet_cg - z_ground, 2)},
    ]

    all_base = v9_items + hw_items
    d_nom_mm = d["tipping_lever_arm_mm"]                    # 100 * cos(30°) = 86.60 mm
    h_top_m = d["total_height_to_p05"] / 1000.0             # 0.46692 m
    z_cw_above_desk = 7.0                                   # 中央开放孔直放 Ø134x12 mm 铸铁配重盘重心 ~6-7 mm

    v9_cases = {}
    for cw_g in (0, 500, 1000, 1200):
        tot_g = sum(x["mass_g"] for x in all_base) + cw_g
        z_cg_mm = (sum(x["mass_g"] * x["z_above_desk_mm"] for x in all_base) + cw_g * z_cw_above_desk) / tot_g
        x_cg_mm = sum(x["mass_g"] * x["x_cg_mm"] for x in all_base) / tot_g
        d_eff_mm = d_nom_mm - abs(x_cg_mm)
        m_tip_nm = (tot_g / 1000.0) * g_acc * (d_eff_mm / 1000.0)
        f_push_n = m_tip_nm / h_top_m
        tip_ang_deg = math.degrees(math.atan2(d_eff_mm, z_cg_mm))
        v9_cases[f"cw_{cw_g}g"] = {
            "total_mass_kg": round(tot_g / 1000.0, 3),
            "petg_mass_kg": round(v9_mass_cal_total_g / 1000.0, 3),
            "x_cg_eccentricity_mm": round(x_cg_mm, 2),
            "z_cg_above_desk_mm": round(z_cg_mm, 1),
            "nominal_tipping_lever_arm_mm": round(d_nom_mm, 2),
            "worst_eff_tipping_lever_arm_mm": round(d_eff_mm, 2),
            "min_tipping_moment_nm": round(m_tip_nm, 3),
            "top_push_tip_force_n": round(f_push_n, 2),
            "static_tip_angle_deg": round(tip_ang_deg, 2),
        }

    return {
        "quadrilogy_ledger": quadrilogy,
        "v9_parts_breakdown": v9_items,
        "v9_hardware_breakdown": hw_items,
        "v9_stability_cases": v9_cases,
        "stability_cw1200g_pass": v9_cases["cw_1200g"]["top_push_tip_force_n"] >= float(tg.get("tipping_push_cw1200g_min_n", 7.00)),
    }


# =============================================================================
# v9.0 Apex 全量硬门禁实测
# =============================================================================

def run_v9_hard_gates(params: dict, d: dict) -> dict:
    p01 = bpy.data.objects["P01_spider_hub_v9"]
    p02 = bpy.data.objects["P02_drum_v9"]
    p04 = bpy.data.objects["P04_monocoque_v9"]
    p05 = bpy.data.objects["P05_pod_lid_kpwm_v9"]
    ref_fan = bpy.data.objects["REF_fan_FLH175P_v9"]
    ref_cable = bpy.data.objects["REF_dc5525_cable_v9"]
    ref_kpwm = bpy.data.objects["REF_xy_kpwm_v9"]

    bvh_p01, bm_p01 = _build_bvh_from_obj(p01)
    bvh_p02, bm_p02 = _build_bvh_from_obj(p02)
    bvh_p04, bm_p04 = _build_bvh_from_obj(p04)
    bvh_p05, bm_p05 = _build_bvh_from_obj(p05)

    # Gate 1: 4 电机孔 + 171.5° 防退 M4 + P01 3×M6 全 0 封膜 + PH2×100/150 3D 扫掠 0.0 mm³
    r_pcd = float(params["fan"]["pcd"]) * 0.5
    motor_rays_clear = True
    motor_ray_hits = {}
    for deg in d["motor_pier_angles_deg"]:
        a = math.radians(deg)
        cx, cy = r_pcd * math.cos(a), r_pcd * math.sin(a)
        hits = _ray_cast_all_hits(bvh_p04, Vector((cx, cy, d["z_grille_top"] + 3.0)), Vector((0.0, 0.0, -1.0)), 65.0)
        motor_ray_hits[f"{int(deg)}deg"] = len(hits)
        if len(hits) != 0:
            motor_rays_clear = False

    m4_ang = d["antirot_m4_angle_deg"]
    m4_r = d["antirot_m4_bolt_r"]
    cx_m4, cy_m4 = m4_r * math.cos(math.radians(m4_ang)), m4_r * math.sin(math.radians(m4_ang))
    p04_m4_clear = len(_ray_cast_all_hits(bvh_p04, Vector((cx_m4, cy_m4, d["z_p02_joint"] + 25.0)), Vector((0, 0, -1)), 30.0)) == 0
    p02_m4_clear = len(_ray_cast_all_hits(bvh_p02, Vector((cx_m4, cy_m4, d["z_p02_joint"] + 2.0)), Vector((0, 0, -1)), 18.0)) == 0

    r_post = float(params["posts_and_clamping"]["r"])
    p01_m6_clear = all(
        len(_ray_cast_all_hits(bvh_p01, Vector((r_post * math.cos(math.radians(a)), r_post * math.sin(math.radians(a)), d["z_p01_boss_top"] + 1.0)), Vector((0, 0, -1)), d["z_p01_boss_top"] - (d["z_rod_bot"] + 3.0))) == 0
        for a in d["post_angles_deg"]
    )

    ph2_100_vol = 0.0
    ph2_150_vol = 0.0
    z_m_head = d["z_motor_seat"] + 2.0
    for deg in d["motor_pier_angles_deg"]:
        a = math.radians(deg)
        cx, cy = r_pcd * math.cos(a), r_pcd * math.sin(a)
        for sh_len, hd_r, tag in ((100.0, 16.0, "100"), (150.0, 18.0, "150")):
            o_sh = bm_to_object(make_cylinder(3.0, z_m_head, z_m_head + sh_len, segments=20, center_xy=(cx, cy)), "_qa9_ph2_s")
            o_hd = bm_to_object(make_cylinder(hd_r, z_m_head + sh_len, z_m_head + sh_len + 100.0, segments=24, center_xy=(cx, cy)), "_qa9_ph2_h")
            vc = max(compute_boolean_intersection_volume(o_sh, p04), compute_boolean_intersection_volume(o_hd, p04))
            if tag == "100":
                ph2_100_vol = max(ph2_100_vol, vc)
            else:
                ph2_150_vol = max(ph2_150_vol, vc)
            for ot in (o_sh, o_hd):
                mt = ot.data
                bpy.data.objects.remove(ot, do_unlink=True)
                bpy.data.meshes.remove(mt, do_unlink=True)

    z_e_head = d["z_p02_joint"] + float(params["seal"]["antirot_m4_p04_t"]) + 2.0
    o_sh_e = bm_to_object(make_cylinder(3.0, z_e_head, z_e_head + 100.0, segments=20, center_xy=(cx_m4, cy_m4)), "_qa9_ph2_e")
    ph2_m4_vol = max(compute_boolean_intersection_volume(o_sh_e, p04), compute_boolean_intersection_volume(o_sh_e, p02))
    me = o_sh_e.data
    bpy.data.objects.remove(o_sh_e, do_unlink=True)
    bpy.data.meshes.remove(me, do_unlink=True)

    gate1_motor_and_filmless = {
        "p04_4_motor_holes_unobstructed_rays": motor_rays_clear,
        "p04_4_motor_ray_hits": motor_ray_hits,
        "p04_171p5_m4_zero_film": p04_m4_clear,
        "p02_171p5_m4_zero_film": p02_m4_clear,
        "p01_3_m6_bores_zero_film": p01_m6_clear,
        "ph2_100mm_motor_collision_mm3": round(ph2_100_vol, 4),
        "ph2_150mm_motor_collision_mm3": round(ph2_150_vol, 4),
        "ph2_171p5_m4_collision_mm3": round(ph2_m4_vol, 4),
        "pass": (
            motor_rays_clear and p04_m4_clear and p02_m4_clear and p01_m6_clear
            and ph2_100_vol <= 0.05 and ph2_150_vol <= 0.05 and ph2_m4_vol <= 0.05
        ),
    }

    # Gate 2: 180° 同心圆弧拱顶护套腔外壁全周 >= 2.65 mm + P04 颈部实壁全段 >= 2.90 mm + 180° 止口气密壁
    hp_y1 = bvh_p04.ray_cast(Vector((-38.0, 0.0, 88.0)), Vector((0.0, 1.0, 0.0)), 15.0)
    hp_y2 = bvh_p04.ray_cast(Vector((-38.0, 0.0, 88.0)), Vector((0.0, -1.0, 0.0)), 15.0)
    boot_w_meas = (hp_y1[3] + hp_y2[3]) if (hp_y1[0] and hp_y2[0]) else 0.0
    min_boot_wall = 999.0
    for deg in [168.0 + 0.5 * k for k in range(49)]:
        rad = math.radians(deg)
        ca, sa = math.cos(rad), math.sin(rad)
        hh = _ray_cast_all_hits(bvh_p04, Vector((32.0 * ca, 32.0 * sa, 88.0)), Vector((ca, sa, 0.0)), 16.0)
        if len(hh) >= 2:
            min_boot_wall = min(min_boot_wall, hh[1][0] - hh[0][0])
    # 在 x=-38.5 检测护套腔轴向净高（若顶部已直通进宽敞内漏斗仓则未命中顶壁 = 全高畅通至 z_grille_top！）
    hp_top = bvh_p04.ray_cast(Vector((-38.5, 0.0, 77.0)), Vector((0.0, 0.0, 1.0)), 40.0)
    boot_h_meas = (hp_top[0].z - d["z_motor_face"]) if hp_top[0] else (d["z_funnel_in_top"] - d["z_motor_face"])

    # P04 颈部外锥/内漏斗过渡段 z=95..110 mm 径向实壁扫描（避开叶片角度 0°/90°/270°）
    min_neck_wall = 999.0
    for zv in [95.0 + 1.0 * k for k in range(16)]:
        for deg in (0.0, 90.0, 270.0):
            rad = math.radians(deg)
            ca, sa = math.cos(rad), math.sin(rad)
            hn = _ray_cast_all_hits(bvh_p04, Vector((30.0 * ca, 30.0 * sa, zv)), Vector((ca, sa, 0.0)), 26.0)
            if len(hn) >= 2:
                min_neck_wall = min(min_neck_wall, hn[1][0] - hn[0][0])

    hr_rab = _ray_cast_all_hits(bvh_p04, Vector((-104.0, 0.0, d["z_p02_joint"] + 2.0)), Vector((-1.0, 0.0, 0.0)), 18.0)
    rabbet_rear_wall = (hr_rab[1][0] - hr_rab[0][0]) if len(hr_rab) >= 2 else 0.0

    # v9.1 新增硬检：P05 3 个卡口槽 (0/110/235° 及锁定端 340/90/215°) 与 55° 锁舌槽后方实壁全部实测 >= 1.60 mm！
    p05_slot_back_walls = {}
    for deg_s in (0.0, 340.0, 110.0, 90.0, 235.0, 215.0):
        rad_s = math.radians(deg_s)
        ca, sa = math.cos(rad_s), math.sin(rad_s)
        hs_w = _ray_cast_all_hits(bvh_p04, Vector((48.0 * ca, 48.0 * sa, 122.0)), Vector((ca, sa, 0.0)), 10.0)
        p05_slot_back_walls[f"bayonet_{int(deg_s)}deg"] = round(hs_w[1][0] - hs_w[0][0], 3) if len(hs_w) >= 2 else 0.0
    rad_tab = math.radians(d["twist_tab_angle_deg"])
    ht_w = _ray_cast_all_hits(bvh_p04, Vector((48.0 * math.cos(rad_tab), 48.0 * math.sin(rad_tab), 127.0)), Vector((math.cos(rad_tab), math.sin(rad_tab), 0.0)), 10.0)
    p05_slot_back_walls[f"tab_{int(d['twist_tab_angle_deg'])}deg"] = round(ht_w[1][0] - ht_w[0][0], 3) if len(ht_w) >= 2 else 0.0
    min_p05_slot_back_wall = min(p05_slot_back_walls.values())

    # v9.1 新增硬检：P04 贴床端（z_grille_top=130.0 缸口内沿）0.5×44° 防象脚倒角验证（避开 0° 卡槽在 30° 测 z=129.95 vs z=128.5 处内径扩口）
    rad_ef = math.radians(30.0)
    cef, sef = math.cos(rad_ef), math.sin(rad_ef)
    h_ef_top = bvh_p04.ray_cast(Vector((45.0 * cef, 45.0 * sef, d["z_grille_top"] - 0.05)), Vector((cef, sef, 0.0)), 10.0)
    h_ef_mid = bvh_p04.ray_cast(Vector((45.0 * cef, 45.0 * sef, d["z_grille_top"] - 1.50)), Vector((cef, sef, 0.0)), 10.0)
    p04_bed_ef_chamfer_meas = round((h_ef_top[3] - h_ef_mid[3]), 3) if (h_ef_top[0] and h_ef_mid[0]) else 0.0

    gate2_boot_and_neck = {
        "boot_pocket_width_mm": round(boot_w_meas, 2),
        "boot_pocket_height_to_peak_mm": round(boot_h_meas, 2),
        "boot_outer_min_airtight_wall_mm": round(min_boot_wall, 3),
        "p04_funnel_neck_min_radial_wall_mm": round(min_neck_wall, 3),
        "p04_180deg_rabbet_airtight_wall_mm": round(rabbet_rear_wall, 2),
        "p05_slot_back_walls_mm": p05_slot_back_walls,
        "p05_slot_back_wall_min_mm": round(min_p05_slot_back_wall, 3),
        "p04_bed_elephant_foot_chamfer_meas_mm": p04_bed_ef_chamfer_meas,
        "pass": (
            boot_w_meas >= 15.8 and boot_h_meas >= 24.0
            and min_boot_wall >= 2.65 and min_neck_wall >= 2.88 and rabbet_rear_wall >= 1.45
            and min_p05_slot_back_wall >= float(params["targets_and_gates"].get("p05_slot_back_wall_min_mm", 1.60))
            and p04_bed_ef_chamfer_meas >= 0.40
        ),
    }

    # Gate 3: 防手指红线（底栅 <= 4.80 mm 距叶轮唇 >= 25.0 mm；顶栅 <= 5.80 mm；流道净面积）
    z_slice_mid = d["z_seal"] + 2.2
    max_intake_gap = 0.0
    n_sp_in = int(params["nozzle"]["intake_guard_spokes_n"])
    for k_az in range(36):
        ang = math.radians(k_az * 10.0 + 1.7)
        ca, sa = math.cos(ang), math.sin(ang)
        if any(abs(((math.degrees(ang) - (22.5 + ks * 360.0 / n_sp_in) + 180.0) % 360.0) - 180.0) < 4.5 for ks in range(n_sp_in)):
            continue
        in_gap = False
        g_start = 0.0
        for s_i in range(int(65.5 / 0.1) + 1):
            rv = s_i * 0.1
            hits = _ray_cast_all_hits(bvh_p02, Vector((rv * ca, rv * sa, z_slice_mid + 10.0)), Vector((0, 0, -1)), 20.0)
            solid = (sum(1 for h in hits if h[1].z > z_slice_mid) % 2 == 1)
            if not solid:
                if not in_gap:
                    in_gap = True
                    g_start = rv
            elif in_gap:
                max_intake_gap = max(max_intake_gap, rv - g_start)
                in_gap = False

    fan_lip_min_z = min(v.co.z for v in ref_fan.data.vertices)
    guard_to_lip = fan_lip_min_z - d["z_guard_top"]

    z_top_mid = d["z_grille_top"] - 2.0
    gr_r_in = float(params["monocoque_p04"]["grille_r_in"])
    gr_r_out = float(params["monocoque_p04"]["grille_r_out"])
    max_top_gap = 0.0
    for deg in (0.0, 60.0, 120.0, 240.0, 300.0):
        a = math.radians(deg)
        ca, sa = math.cos(a), math.sin(a)
        in_gap = False
        g_start = gr_r_in
        for s_i in range(int((gr_r_out - gr_r_in) / 0.1) + 1):
            rv = gr_r_in + s_i * 0.1
            hits = _ray_cast_all_hits(bvh_p04, Vector((rv * ca, rv * sa, z_top_mid + 6.0)), Vector((0, 0, -1)), 12.0)
            solid = (sum(1 for h in hits if h[1].z > z_top_mid) % 2 == 1)
            if not solid:
                if not in_gap:
                    in_gap = True
                    g_start = rv
            elif in_gap:
                max_top_gap = max(max_top_gap, rv - g_start)
                in_gap = False

    min_annular_area = 1e9
    min_area_z = -1
    for z_i in range(77, int(d["z_grille_ring_bot"])):
        zv = float(z_i)
        r_outs, r_ins = [], []
        for ka in range(36):
            a = math.radians(ka * 10.0 + 2.3)
            ca, sa = math.cos(a), math.sin(a)
            r_p = 80.0
            ho = bvh_p04.ray_cast(Vector((r_p * ca, r_p * sa, zv)), Vector((ca, sa, 0)), 34.0)
            if ho[0] and (r_p + ho[3]) >= 103.0:
                r_outs.append(r_p + ho[3])
            hi4 = bvh_p04.ray_cast(Vector((r_p * ca, r_p * sa, zv)), Vector((-ca, -sa, 0)), 50.0)
            ri = (r_p - hi4[3]) if hi4[0] else 0.0
            if 38.0 <= ri <= 56.0:
                r_ins.append(ri)
        ro_e = sorted(r_outs)[int(0.80 * len(r_outs))] if r_outs else 0.0
        ri_e = sorted(r_ins)[int(0.50 * len(r_ins))] if r_ins else 53.0
        area = math.pi * max(0.0, ro_e ** 2 - ri_e ** 2)
        if area < min_annular_area:
            min_annular_area = area
            min_area_z = z_i

    # v9.1 新增硬检：11 片静子 0° 纯径向 + 底边 44° 锐利刀口验证（对第 1 片 k=1 静子在 r=76 处测 z=76.55 刀尖厚 vs z=88.0 全厚，并验证 r=60/90 共线 0° 径向！）
    ang_v1 = math.radians(180.0 + 360.0 / int(params["monocoque_p04"]["stator_vanes_n"]))
    t_v1 = Vector((-math.sin(ang_v1), math.cos(ang_v1), 0.0))
    r_v1 = Vector((math.cos(ang_v1), math.sin(ang_v1), 0.0))
    hv_tip = _ray_cast_all_hits(bvh_p04, r_v1 * 76.0 - t_v1 * 5.0 + Vector((0, 0, d["z_motor_face"] + 0.05)), t_v1, 10.0)
    hv_full = _ray_cast_all_hits(bvh_p04, r_v1 * 76.0 - t_v1 * 5.0 + Vector((0, 0, 88.0)), t_v1, 10.0)
    hv_r60 = _ray_cast_all_hits(bvh_p04, r_v1 * 60.0 - t_v1 * 5.0 + Vector((0, 0, 100.0)), t_v1, 10.0)
    hv_r90 = _ray_cast_all_hits(bvh_p04, r_v1 * 90.0 - t_v1 * 5.0 + Vector((0, 0, 100.0)), t_v1, 10.0)
    vane_tip_w = round(hv_tip[1][0] - hv_tip[0][0], 3) if len(hv_tip) >= 2 else 99.0
    vane_full_w = round(hv_full[1][0] - hv_full[0][0], 3) if len(hv_full) >= 2 else 0.0
    vane_radial_center_err = abs((0.5 * (hv_r60[0][0] + hv_r60[1][0]) - 5.0) - (0.5 * (hv_r90[0][0] + hv_r90[1][0]) - 5.0)) if (len(hv_r60) >= 2 and len(hv_r90) >= 2) else 99.0

    # v9.1 抗扭桁架拉筋实测（在 z=123.0 沿 k=1 偏转 +34° 的法向射线测宽 ~1.24 mm）
    tr_r_piv = float(params["monocoque_p04"].get("antitorsion_truss_pivot_r_mm", 62.0))
    tr_skew = math.radians(float(params["monocoque_p04"].get("antitorsion_truss_skew_deg", 34.0)))
    # 在 r=78 沿 k=1 (+34°) 肋中线上取点并沿肋法向射穿测宽
    s_tr = 16.0
    p_tr_loc = Vector((tr_r_piv + s_tr * math.cos(tr_skew), s_tr * math.sin(tr_skew), 0.0))
    n_tr_loc = Vector((-math.sin(tr_skew), math.cos(tr_skew), 0.0))
    rot_v1 = Matrix.Rotation(ang_v1, 3, "Z")
    p_tr_w = rot_v1 @ p_tr_loc + Vector((0.0, 0.0, 123.0))
    n_tr_w = (rot_v1 @ n_tr_loc).normalized()
    h_tr = _ray_cast_all_hits(bvh_p04, p_tr_w - n_tr_w * 4.0, n_tr_w, 8.0)
    truss_rib_w_meas = round(h_tr[1][0] - h_tr[0][0], 3) if len(h_tr) >= 2 else 0.0

    gate3_safety_and_flow = {
        "intake_guard_max_gap_mm": round(max_intake_gap, 2),
        "intake_guard_to_impeller_lip_mm": round(guard_to_lip, 2),
        "top_grille_max_gap_mm": round(max_top_gap, 2),
        "min_annular_area_mm2": round(min_annular_area, 1),
        "min_annular_area_at_z_mm": min_area_z,
        "stator_vane_tip_w_mm": vane_tip_w,
        "stator_vane_full_w_mm": vane_full_w,
        "stator_vane_0deg_radial_err_mm": round(vane_radial_center_err, 3),
        "antitorsion_truss_rib_w_measured_mm": truss_rib_w_meas,
        "pass": (
            0.5 < max_intake_gap <= 4.80 and guard_to_lip >= 25.0
            and 0.5 < max_top_gap <= 5.80 and min_annular_area >= 18000.0
            and vane_tip_w <= 0.45 and abs(vane_full_w - 1.86) <= 0.12
            and vane_radial_center_err <= 0.08
            and abs(truss_rib_w_meas - 1.24) <= 0.12
        ),
    }

    # Gate 4: 关键公差实测（171.5° M4 六角兜 AF 7.30 / 卧打 P06 导向环 ID 6.45 / C 槽 5.30/4.45 / 侧窗气密背墙 >= 3.60 & 滚花螺母扫掠 / P01 凸台滤芯间隙 >= 0.65）
    a_m4 = math.radians(m4_ang)
    z_m4_mid = d["z_p02_joint"] - float(params["seal"]["antirot_m4_p02_roof_t"]) - 2.5
    p_m4 = Vector((m4_r * math.cos(a_m4), m4_r * math.sin(a_m4), z_m4_mid))
    t_m4 = Vector((-math.sin(a_m4), math.cos(a_m4), 0.0))
    hm1 = bvh_p02.ray_cast(p_m4, t_m4, 8.0)
    hm2 = bvh_p02.ray_cast(p_m4, -t_m4, 8.0)
    m4_hex_af_meas = (hm1[3] + hm2[3]) if (hm1[0] and hm2[0]) else 0.0

    # 卧打 P06_flat_std 导向环 ID（横向 Y 实测，避开顶部水滴尖）与卡口宽
    p06_s = bpy.data.objects["ASM_P06_flat_std_60deg"]
    bvh_ps, bm_ps = _build_bvh_from_obj(p06_s)
    a60 = math.radians(60.0)
    cx60, cy60 = r_post * math.cos(a60), r_post * math.sin(a60)
    t60 = Vector((-math.sin(a60), math.cos(a60), 0.0))
    r60 = Vector((math.cos(a60), math.sin(a60), 0.0))
    z_end_c = d["z_sleeve_bot"] + 5.0
    z_mid_c = d["z_sleeve_bot"] + 130.0
    hg1 = bvh_ps.ray_cast(Vector((cx60, cy60, z_end_c)), t60, 8.0)
    hg2 = bvh_ps.ray_cast(Vector((cx60, cy60, z_end_c)), -t60, 8.0)
    p06_guide_id_meas = (hg1[3] + hg2[3]) if (hg1[0] and hg2[0]) else 0.0
    hm_s1 = bvh_ps.ray_cast(Vector((cx60, cy60, z_mid_c)) - r60 * 3.8, t60, 8.0)
    hm_s2 = bvh_ps.ray_cast(Vector((cx60, cy60, z_mid_c)) - r60 * 3.8, -t60, 8.0)
    p06_std_mouth_meas = (hm_s1[3] + hm_s2[3]) if (hm_s1[0] and hm_s2[0]) else 0.0
    bm_ps.free()

    # 卧打 P06_flat_wire C 槽内径 & 喉口 & 底部对称抗翘平衡槽实测
    p06_w = bpy.data.objects["ASM_P06_flat_wire_180deg"]
    bvh_pw, bm_pw = _build_bvh_from_obj(p06_w)
    xc_wire = -float(params["housing"]["rear_cable_bore_center_r"])
    hw_b1 = bvh_pw.ray_cast(Vector((xc_wire, 0.0, z_mid_c)), Vector((0, 1, 0)), 8.0)
    hw_b2 = bvh_pw.ray_cast(Vector((xc_wire, 0.0, z_mid_c)), Vector((0, -1, 0)), 8.0)
    c_bore_meas = (hw_b1[3] + hw_b2[3]) if (hw_b1[0] and hw_b2[0]) else 0.0
    hw_m1 = bvh_pw.ray_cast(Vector((xc_wire - 2.0, 0.0, z_mid_c)), Vector((0, 1, 0)), 8.0)
    hw_m2 = bvh_pw.ray_cast(Vector((xc_wire - 2.0, 0.0, z_mid_c)), Vector((0, -1, 0)), 8.0)
    c_mouth_meas = (hw_m1[3] + hw_m2[3]) if (hw_m1[0] and hw_m2[0]) else 0.0
    # 底部抗翘平衡槽深度实测（在打印坐标系 z=0 对应装配坐标系 x = -107.5 + 5.3 = -102.2）
    h_aw_c = bvh_pw.ray_cast(Vector((-100.0, 0.0, z_mid_c)), Vector((-1.0, 0.0, 0.0)), 6.0)
    h_aw_s = bvh_pw.ray_cast(Vector((-100.0, 2.2, z_mid_c)), Vector((-1.0, 0.0, 0.0)), 6.0)
    p06_wire_antiwarp_depth_meas = round((h_aw_c[3] - h_aw_s[3]), 3) if (h_aw_c[0] and h_aw_s[0]) else 0.0
    bm_pw.free()

    # P01 3 根凸台距滤芯 Ø200 最小径向净隙 + v9.1 无蜘蛛脚外缘 r <= 111.0 mm + 3 处配重定位止挡实测
    min_boss_r = 999.0
    p01_foot_max_r = 0.0
    for v in p01.data.vertices:
        rv = math.hypot(v.co.x, v.co.y)
        if v.co.z > d["z_filter_bot"] + 5.0:
            min_boss_r = min(min_boss_r, rv)
        # 检查 6 脚方位 ±12° 内的最大半径（应严格 <= 111.00 mm！）
        ang_v = math.degrees(math.atan2(v.co.y, v.co.x)) % 360.0
        if any(abs(((ang_v - fa + 180.0) % 360.0) - 180.0) <= 12.0 for fa in d["foot_angles_deg"]):
            p01_foot_max_r = max(p01_foot_max_r, rv)
    p01_boss_filter_clear = min_boss_r - 100.0

    cw_stop_radii = {}
    z_cw_mid = d["z_p01_bot"] + 5.0
    for ca_deg in params["base_p01"].get("counterweight_stop_angles_deg", [60.0, 180.0, 300.0]):
        crad = math.radians(ca_deg)
        hcw = bvh_p01.ray_cast(Vector((0.0, 0.0, z_cw_mid)), Vector((math.cos(crad), math.sin(crad), 0.0)), 80.0)
        cw_stop_radii[f"{int(ca_deg)}deg"] = round(hcw[3], 3) if hcw[0] else 0.0
    cw_inscribed_d_meas = round(2.0 * min(cw_stop_radii.values()), 2)

    p01_min_v, p01_max_v = _aabb_world(p01)
    p01_xy_max = max(p01_max_v.x - p01_min_v.x, p01_max_v.y - p01_min_v.y)

    # 侧窗 44° 顶壁至内风腔气密背墙实测 >= 3.60 mm + 180° 滚花螺母全轴/径向装卸扫掠
    tan44 = math.tan(math.radians(44.0))
    n_into_duct = Vector((1.0, 0.0, tan44)).normalized()
    r_win_in = float(params["posts_and_clamping"]["side_window_r_in"])
    z_roof_in = float(params["posts_and_clamping"]["side_window_z_roof_at_r_in"])
    min_win_wall = 999.0
    for r_t in [96.0 + i * 0.8 for i in range(18)]:
        z_t = z_roof_in + (r_t - r_win_in) / tan44
        for y_t in (-10.0, 0.0, 10.0):
            hw = _ray_cast_all_hits(bvh_p02, Vector((-r_t, y_t, z_t)) - n_into_duct * 1.0, n_into_duct, 25.0)
            if len(hw) >= 2:
                min_win_wall = min(min_win_wall, hw[1][0] - hw[0][0])

    knurl_vol = 0.0
    knurl_r = float(params["posts_and_clamping"]["knurled_nut_od"]) * 0.5
    knurl_h = float(params["posts_and_clamping"]["knurled_nut_max_h"])
    z_nut_seated = d["z_load_plate_top"] + 1.65
    z_nut_clear = d["z_rod_top"] + 0.40
    for rx, z_lo in ((-r_post, z_nut_seated), (-r_post, z_nut_clear), (-(r_post + 5.0), z_nut_clear), (-(r_post + 12.0), z_nut_clear)):
        o_kn = bm_to_object(make_cylinder(knurl_r, z_lo, z_lo + knurl_h, segments=28, center_xy=(rx, 0.0)), "_qa9_kn")
        knurl_vol = max(knurl_vol, compute_boolean_intersection_volume(o_kn, p02))
        mk = o_kn.data
        bpy.data.objects.remove(o_kn, do_unlink=True)
        bpy.data.meshes.remove(mk, do_unlink=True)

    gate4_tolerances_and_window = {
        "m4_hex_pocket_af_measured_mm": round(m4_hex_af_meas, 3),
        "p06_flat_std_guide_id_measured_mm": round(p06_guide_id_meas, 3),
        "p06_flat_std_mouth_w_measured_mm": round(p06_std_mouth_meas, 3),
        "p06_flat_wire_c_bore_d_measured_mm": round(c_bore_meas, 3),
        "p06_flat_wire_c_mouth_w_measured_mm": round(c_mouth_meas, 3),
        "p06_flat_wire_antiwarp_groove_depth_mm": p06_wire_antiwarp_depth_meas,
        "p01_boss_filter_radial_clearance_mm": round(p01_boss_filter_clear, 3),
        "p01_max_xy_span_mm": round(p01_xy_max, 2),
        "p01_foot_max_outer_r_mm": round(p01_foot_max_r, 3),
        "p01_counterweight_stops_r_mm": cw_stop_radii,
        "p01_counterweight_inscribed_d_mm": cw_inscribed_d_meas,
        "side_window_min_airtight_back_wall_mm": round(min_win_wall, 3),
        "rear_180deg_knurled_nut_full_sweep_collision_mm3": round(knurl_vol, 4),
        "pass": (
            abs(m4_hex_af_meas - float(params["seal"]["antirot_m4_nut_hex_af"])) <= 0.08
            and abs(p06_guide_id_meas - float(params["posts_and_clamping"]["sleeve_guide_ring_id"])) <= 0.08
            and abs(p06_std_mouth_meas - float(params["posts_and_clamping"]["std_sleeve_clip_mouth_w_mm"])) <= 0.12
            and abs(c_bore_meas - float(params["posts_and_clamping"]["wire_sleeve_cable_bore_d"])) <= 0.10
            and abs(c_mouth_meas - float(params["posts_and_clamping"]["wire_sleeve_cable_mouth_w"])) <= 0.12
            and p06_wire_antiwarp_depth_meas >= 0.60
            and p01_boss_filter_clear >= 0.65
            and p01_xy_max <= 224.0
            and p01_foot_max_r <= 111.05
            and 134.0 <= cw_inscribed_d_meas <= 135.0
            and min_win_wall >= float(params["posts_and_clamping"]["side_window_airtight_back_wall_min_mm"]) - 0.05
            and knurl_vol <= 0.05
        ),
    }

    # Gate 5: P02 z=75.5 软垫槽 360° 贯通实测 + 6 爪旋卡含 0.65 mm 软垫压实斜坡动态扫掠 + -15°->0° 线缆干涉审计 + 180° 主梁内置空心暗线管连续贯通 + P05 旋扣与方案 A 开孔
    # 5.0 P02 3.2×0.6 mm 闭孔软垫槽 360° 实测
    g_r_mid = 0.5 * (float(params["seal"]["gasket_groove_r_in"]) + float(params["seal"]["gasket_groove_r_out"]))
    g_depths = []
    for k_g in range(12):
        ag = math.radians(k_g * 30.0 + 7.5)
        hg = bvh_p02.ray_cast(Vector((g_r_mid * math.cos(ag), g_r_mid * math.sin(ag), d["z_p02_joint"] + 2.0)), Vector((0.0, 0.0, -1.0)), 6.0)
        if hg[0]:
            g_depths.append(round(d["z_p02_joint"] - hg[0].z, 3))
    gasket_depth_min = min(g_depths) if g_depths else 0.0
    gasket_depth_max = max(g_depths) if g_depths else 0.0
    hg_in = bvh_p02.ray_cast(Vector((g_r_mid, 0.0, d["z_p02_joint"] - 0.30)), Vector((-1.0, 0.0, 0.0)), 4.0)
    hg_out = bvh_p02.ray_cast(Vector((g_r_mid, 0.0, d["z_p02_joint"] - 0.30)), Vector((1.0, 0.0, 0.0)), 4.0)
    gasket_w_meas = round((hg_in[3] + hg_out[3]), 3) if (hg_in[0] and hg_out[0]) else 0.0

    bayonet_drop_vol = 0.0
    bayonet_twist_vol = 0.0
    bayonet_helical_vol = 0.0
    bayonet_twist_cable_collision = {}
    hel_ramp = float(params["seal"]["bayonet_groove_helical_ramp_mm"])
    # 5a. +15° 落入态垂直下落测试 (dz = +6.0, +3.0, +1.0, +0.65, 0.0 mm)
    for dz_d in (6.0, 3.0, 1.0, hel_ramp, 0.0):
        m_d = p04.data.copy()
        bm_d = bmesh.new()
        bm_d.from_mesh(m_d)
        bmesh.ops.rotate(bm_d, verts=bm_d.verts[:], matrix=Matrix.Rotation(math.radians(15.0), 3, "Z"))
        bmesh.ops.translate(bm_d, verts=bm_d.verts[:], vec=(0.0, 0.0, dz_d))
        bm_d.to_mesh(m_d)
        bm_d.free()
        m_d.update()
        o_d = bpy.data.objects.new("_qa9_p04_drop", m_d)
        bpy.context.scene.collection.objects.link(o_d)
        bayonet_drop_vol = max(bayonet_drop_vol, compute_boolean_intersection_volume(o_d, p02))
        bpy.data.objects.remove(o_d, do_unlink=True)
        bpy.data.meshes.remove(m_d, do_unlink=True)

    # 5b. +15° → 0° 顺时针旋紧扫掠（同时校验平贴 dz=0 与沿 0.65 mm 闭孔软垫压实螺旋下降，并同步记录若预穿 DC5525 线的干涉体积！）
    for ang_t in (15.0, 10.0, 5.0, 0.0):
        for tag_dz, dz_v in (("flat", 0.0), ("helical_eva", hel_ramp * (ang_t / 15.0))):
            m_d = p04.data.copy()
            bm_d = bmesh.new()
            bm_d.from_mesh(m_d)
            bmesh.ops.rotate(bm_d, verts=bm_d.verts[:], matrix=Matrix.Rotation(math.radians(ang_t), 3, "Z"))
            if dz_v > 0.0:
                bmesh.ops.translate(bm_d, verts=bm_d.verts[:], vec=(0.0, 0.0, dz_v))
            bm_d.to_mesh(m_d)
            bm_d.free()
            m_d.update()
            o_d = bpy.data.objects.new("_qa9_p04_tw", m_d)
            bpy.context.scene.collection.objects.link(o_d)
            vc_p02 = compute_boolean_intersection_volume(o_d, p02)
            if tag_dz == "flat":
                bayonet_twist_vol = max(bayonet_twist_vol, vc_p02)
                vc_cab = compute_boolean_intersection_volume(o_d, ref_cable)
                bayonet_twist_cable_collision[f"{int(ang_t)}deg"] = round(vc_cab, 3)
            else:
                bayonet_helical_vol = max(bayonet_helical_vol, vc_p02)
            bpy.data.objects.remove(o_d, do_unlink=True)
            bpy.data.meshes.remove(m_d, do_unlink=True)

    # 5c. P05 0°..20° 旋扣动态扫掠（含 55° 悬臂弹性按压 + 对内置暗线 0 剪线）
    twist_p04_vol = 0.0
    twist_cable_vol = 0.0
    eb = params["electronics_bay"]
    tab_root = float(eb.get("twist_lock_tab_root_angle_deg", 29.0))
    tab_free = float(eb.get("twist_lock_tab_free_angle_deg", 58.0))
    for deg_u in (0.0, 5.0, 10.0, 15.0, 20.0):
        m_t = p05.data.copy()
        bm_t = bmesh.new()
        bm_t.from_mesh(m_t)
        if deg_u > 0.0:
            for v in bm_t.verts:
                r_v = math.hypot(v.co.x, v.co.y)
                a_deg = math.degrees(math.atan2(v.co.y, v.co.x)) % 360.0
                if tab_root <= a_deg <= tab_free + 1.0 and r_v > 45.0:
                    u_f = max(0.0, min(1.0, (a_deg - tab_root) / max(1.0, (55.0 - tab_root))))
                    flex = 1.50 * (u_f ** 1.5)
                    sc = max(0.8, (r_v - flex) / r_v)
                    v.co.x *= sc
                    v.co.y *= sc
        bmesh.ops.rotate(bm_t, verts=bm_t.verts[:], matrix=Matrix.Rotation(math.radians(deg_u), 3, "Z"))
        bm_t.to_mesh(m_t)
        bm_t.free()
        m_t.update()
        o_t = bpy.data.objects.new("_qa9_p05_tw", m_t)
        bpy.context.scene.collection.objects.link(o_t)
        twist_p04_vol = max(twist_p04_vol, compute_boolean_intersection_volume(o_t, p04))
        twist_cable_vol = max(twist_cable_vol, compute_boolean_intersection_volume(o_t, ref_cable))
        bpy.data.objects.remove(o_t, do_unlink=True)
        bpy.data.meshes.remove(m_t, do_unlink=True)

    kpwm_coll = max(
        compute_boolean_intersection_volume(ref_kpwm, p05),
        compute_boolean_intersection_volume(ref_kpwm, p04),
    )

    body_d = float(params.get("kpwm_body_depth_mm", eb.get("kpwm_ref_body_depth_mm", 27.0)))
    wire_d = float(eb.get("kpwm_ref_wire_bend_depth_mm", 15.0))
    z_wire_hi = d["z_p05_top"] - body_d - 0.1
    z_wire_lo = z_wire_hi - wire_d
    o_wire_env = bm_to_object(make_cylinder(33.0, z_wire_lo, z_wire_hi, segments=36, center_xy=(0.0, 0.0)), "_qa9_kpwm_wire_env")
    kpwm_wire_env_coll = max(
        compute_boolean_intersection_volume(o_wire_env, p05),
        compute_boolean_intersection_volume(o_wire_env, p04),
    )
    mw_env = o_wire_env.data
    bpy.data.objects.remove(o_wire_env, do_unlink=True)
    bpy.data.meshes.remove(mw_env, do_unlink=True)

    # 射线精确复测 P05_v9 方案 A 工字/凸耳开孔实测尺寸
    z_cut_mid = d["z_p05_top"] - 0.5 * d["kpwm_top_plate_t"]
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
    h_pt = _ray_cast_all_hits(bvh_p05, Vector((0.0, 42.0, d["z_p05_top"] + 1.0)), Vector((0.0, 0.0, -1.0)), 10.0)
    plate_t_meas = (h_pt[1][0] - h_pt[0][0]) if len(h_pt) >= 2 else 0.0

    # 5d. v9.1 180° 主梁内置空心暗线管连续贯通 + 顶面 0 外露黑线（实壁 >= 2.20 mm）硬检！
    z_cond_ray = 124.60
    conduit_ray_hits = 0
    for dy_r, dz_r in ((0.0, 0.0), (2.5, 0.0), (-2.5, 0.0), (0.0, 2.5), (0.0, -2.5)):
        hh_c = _ray_cast_all_hits(bvh_p04, Vector((-116.5, dy_r, z_cond_ray + dz_r)), Vector((1.0, 0.0, 0.0)), 69.0)
        conduit_ray_hits += len(hh_c)
    # 检查 180° 主梁顶面全封闭实壁厚度（z=130.0 向下命中暗管顶壁 z=127.60 -> 实壁 2.40 mm，顶面 0 敞口线槽！）
    top_skin_ts = []
    conduit_widths = []
    conduit_heights = []
    for xv in (-104.0, -90.0, -76.0, -62.0):
        htop = _ray_cast_all_hits(bvh_p04, Vector((xv, 0.0, d["z_grille_top"] + 1.0)), Vector((0.0, 0.0, -1.0)), 20.0)
        if len(htop) >= 2:
            top_skin_ts.append(round(htop[1][0] - htop[0][0], 3))
        if len(htop) >= 3:
            conduit_heights.append(round(htop[2][0] - htop[1][0], 3))
        hw1 = bvh_p04.ray_cast(Vector((xv, 0.0, 125.5)), Vector((0.0, 1.0, 0.0)), 10.0)
        hw2 = bvh_p04.ray_cast(Vector((xv, 0.0, 125.5)), Vector((0.0, -1.0, 0.0)), 10.0)
        if hw1[0] and hw2[0]:
            conduit_widths.append(round(hw1[3] + hw2[3], 3))
    conduit_top_skin_min = min(top_skin_ts) if top_skin_ts else 0.0
    conduit_w_min = min(conduit_widths) if conduit_widths else 0.0
    conduit_h_min = min(conduit_heights) if conduit_heights else 0.0

    cutout_dims_ok = (
        abs(cut_wid_meas - d["kpwm_cutout_wid_eff"]) <= 0.08
        and abs(cut_len_meas - d["kpwm_cutout_len_eff"]) <= 0.08
        and abs(clip_tot_len_meas - float(d.get("kpwm_clip_notch_total_len_eff", d["kpwm_cutout_len_eff"]))) <= 0.08
        and abs(clip_notch_w_meas - float(d.get("kpwm_clip_notch_w_eff", d["kpwm_cutout_wid_eff"]))) <= 0.08
        and abs(plate_t_meas - d["kpwm_top_plate_t"]) <= 0.06
    )

    gate5_bayonet_kpwm_cable = {
        "p02_eva_gasket_groove_width_mm": gasket_w_meas,
        "p02_eva_gasket_groove_depth_min_max_mm": [gasket_depth_min, gasket_depth_max],
        "p04_vs_p02_bayonet_dropin_15deg_mm3": round(bayonet_drop_vol, 4),
        "p04_vs_p02_bayonet_twist_flat_15_to_0deg_mm3": round(bayonet_twist_vol, 4),
        "p04_vs_p02_bayonet_twist_helical_eva_065_mm3": round(bayonet_helical_vol, 4),
        "p04_twist_vs_prerouted_cable_audit_mm3": bayonet_twist_cable_collision,
        "mandatory_assembly_order_verified": (bayonet_twist_cable_collision.get("0deg", 99.0) <= 0.05),
        "p05_twist_0_to_20deg_vs_p04_mm3": round(twist_p04_vol, 4),
        "p05_twist_0_to_20deg_vs_cable_mm3": round(twist_cable_vol, 4),
        "xy_kpwm_27mm_and_clips_vs_p05_p04_collision_mm3": round(kpwm_coll, 4),
        "xy_kpwm_15mm_wire_bend_env_vs_p05_p04_mm3": round(kpwm_wire_env_coll, 4),
        "kpwm_cutout_measured_mm": {
            "main_wid": round(cut_wid_meas, 3),
            "main_len": round(cut_len_meas, 3),
            "clip_notch_w": round(clip_notch_w_meas, 3),
            "clip_total_len": round(clip_tot_len_meas, 3),
            "top_plate_t": round(plate_t_meas, 3),
        },
        "dc5525_180deg_internal_conduit_5ray_od5mm_hits": conduit_ray_hits,
        "dc5525_180deg_conduit_top_solid_skin_min_mm": conduit_top_skin_min,
        "dc5525_180deg_conduit_clear_w_min_mm": conduit_w_min,
        "dc5525_180deg_conduit_clear_h_min_mm": conduit_h_min,
        "pass": (
            abs(gasket_w_meas - 3.20) <= 0.12
            and 0.55 <= gasket_depth_min <= 0.65 and 0.55 <= gasket_depth_max <= 0.65
            and bayonet_drop_vol <= 0.05
            and bayonet_twist_vol <= 0.05
            and bayonet_helical_vol <= 0.05
            and bayonet_twist_cable_collision.get("0deg", 99.0) <= 0.05
            and twist_p04_vol <= 0.05
            and twist_cable_vol <= 0.05
            and kpwm_coll <= 0.05
            and kpwm_wire_env_coll <= 0.05
            and cutout_dims_ok
            and conduit_ray_hits == 0
            and conduit_top_skin_min >= 2.20
            and conduit_w_min >= 7.35
            and conduit_h_min >= 6.50
        ),
    }

    # Gate 6: v9.1 新增试打件与微调垫圈精确几何硬检（三厚度 KPWM 卡板 + 全直径旋卡环对扣 + 0.5/1.0 垫圈）
    o_k3 = bpy.data.objects["P00_kpwm_3thick_test_v91"]
    bvh_k3, bm_k3 = _build_bvh_from_obj(o_k3, get_print_matrix(o_k3))
    k3_thks_meas = []
    for xc_k in (-51.0, 0.0, 51.0):
        hk = _ray_cast_all_hits(bvh_k3, Vector((xc_k, 40.5, 5.0)), Vector((0.0, 0.0, -1.0)), 10.0)
        k3_thks_meas.append(round(hk[1][0] - hk[0][0], 3) if len(hk) >= 2 else 0.0)
    bm_k3.free()

    o_rp02 = bpy.data.objects["P00_bayonet_ring_p02_v91"]
    o_rp04 = bpy.data.objects["P00_bayonet_ring_p04_v91"]
    ring_mated_0deg_vol = compute_boolean_intersection_volume(o_rp02, o_rp04)

    o_sh = bpy.data.objects["P06_filter_shims_v91"]
    bvh_sh, bm_sh = _build_bvh_from_obj(o_sh, get_print_matrix(o_sh))
    shim_h_meas = []
    for yc_s in (+8.5, -8.5):
        h_s = _ray_cast_all_hits(bvh_sh, Vector((5.0, yc_s, 4.0)), Vector((0.0, 0.0, -1.0)), 8.0)
        shim_h_meas.append(round(h_s[1][0] - h_s[0][0], 3) if len(h_s) >= 2 else 0.0)
    bm_sh.free()

    gate6_v91_test_kits_and_shims = {
        "kpwm_3thick_measured_mm": k3_thks_meas,
        "kpwm_3thick_target_mm": [1.6, 1.9, 2.2],
        "bayonet_rings_mated_0deg_collision_mm3": round(ring_mated_0deg_vol, 4),
        "filter_shims_heights_measured_mm": shim_h_meas,
        "pass": (
            all(abs(a - b) <= 0.02 for a, b in zip(k3_thks_meas, (1.6, 1.9, 2.2)))
            and ring_mated_0deg_vol <= 0.05
            and all(abs(a - b) <= 0.02 for a, b in zip(shim_h_meas, (0.5, 1.0)))
        ),
    }

    for bm_tmp in (bm_p01, bm_p02, bm_p04, bm_p05):
        bm_tmp.free()

    return {
        "gate1_motor_holes_filmless_and_ph2": gate1_motor_and_filmless,
        "gate2_boot_pocket_and_neck_walls": gate2_boot_and_neck,
        "gate3_finger_safety_and_flow_area": gate3_safety_and_flow,
        "gate4_tolerances_and_side_window": gate4_tolerances_and_window,
        "gate5_bayonet_kpwm_and_cable": gate5_bayonet_kpwm_cable,
        "gate6_v91_test_kits_and_shims": gate6_v91_test_kits_and_shims,
        "all_hard_gates_pass": all(g["pass"] for g in (
            gate1_motor_and_filmless, gate2_boot_and_neck, gate3_safety_and_flow,
            gate4_tolerances_and_window, gate5_bayonet_kpwm_cable, gate6_v91_test_kits_and_shims,
        )),
    }


def verify_pairwise_assembly_collisions_v9() -> dict:
    skip_bed_only = {
        "P06_flat_std_v9", "P06_flat_wire_v9", "P06_filter_shims_v91",
        "P00_fit_test_v9", "P00_bayonet_ring_p02_v91", "P00_bayonet_ring_p04_v91",
        "P00_bayonet_ring_test_v91", "P00_kpwm_3thick_test_v91",
        "P05_pod_lid_knob_v9",
    }
    asm_objs = [
        o for o in bpy.data.objects
        if o.type == "MESH" and o.name not in skip_bed_only
        and (o.name.startswith("P0") or o.name.startswith("ASM_") or o.name.startswith("REF_"))
    ]
    aabbs = {o.name: _aabb_world(o) for o in asm_objs}
    collisions = []
    pairs_checked = 0

    for i in range(len(asm_objs)):
        for j in range(i + 1, len(asm_objs)):
            oa, ob = asm_objs[i], asm_objs[j]
            if not _aabb_overlap(*aabbs[oa.name], *aabbs[ob.name], margin=0.2):
                continue
            pairs_checked += 1
            vol = compute_boolean_intersection_volume(oa, ob)
            if vol > 0.05:
                collisions.append({"pair": [oa.name, ob.name], "intersection_vol_mm3": round(vol, 3)})

    return {
        "objects_in_assembly": len(asm_objs),
        "pairs_broadphase_checked": pairs_checked,
        "collision_count": len(collisions),
        "collisions": collisions,
        "pass": len(collisions) == 0,
    }


# =============================================================================
# 主验收入口
# =============================================================================

def main():
    parser = argparse.ArgumentParser(description="Verify v9.0 Apex Parametric Air Purifier CAD & Quadrilogy Ledger")
    parser.add_argument("--params", default=str(V9_ROOT / "config" / "params_v9.json"))
    parser.add_argument("--out-dir", default=str(V9_ROOT / "stl" / "h293"))
    parser.add_argument("--save-blend", default=str(V9_CAD_DIR / "purifier_v9_assembly.blend"))
    parser.add_argument("--out-json", default=str(V9_CAD_DIR / "geometry_qa_v9.json"))
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    args = parser.parse_args(argv)

    manifest = generate_all_v9(
        params_path=args.params,
        out_dir=args.out_dir,
        save_blend=args.save_blend,
        only_p05=False,
        also_export_knob_lid=True,
    )
    params, params_sha256 = load_params_v9(args.params)
    d = compute_assembly_datums_v9(params)

    canonical_parts = [
        "P01_spider_hub_v9",
        "P02_drum_v9",
        "P04_monocoque_v9",
        "P05_pod_lid_kpwm_v9",
        "P06_flat_std_v9",
        "P06_flat_wire_v9",
        "P06_filter_shims_v91",
        "P00_bayonet_ring_p02_v91",
        "P00_bayonet_ring_p04_v91",
        "P00_bayonet_ring_test_v91",
        "P00_kpwm_3thick_test_v91",
        "P00_fit_test_v9",
        "P05_pod_lid_knob_v9",
    ]

    parts_qa = {}
    sliced_map = {}
    all_parts_pass = True

    print("\n=== [v9.1 Apex Flawless Part-by-Part Topology / Overhang / Floating-Island / Mass QA] ===", flush=True)
    for name in canonical_parts:
        obj = bpy.data.objects[name]
        meta = manifest["parts"][name]
        bbox = meta["bbox_size_mm"]
        max_xy_limit = float(params["printer_constraints"]["safe_part_max_xy_mm"])
        if name == "P00_bayonet_ring_test_v91":
            # 合并双环参考文件（单环均已通过 <=250 mm 硬检，3MF 排入试件 2 盘）
            bbox_pass = (bbox[1] <= max_xy_limit + 0.05 and bbox[2] <= 250.05)
        else:
            bbox_pass = (bbox[0] <= max_xy_limit + 0.05 and bbox[1] <= max_xy_limit + 0.05 and bbox[2] <= 250.05)

        topo = check_mesh_topology(obj.data, check_self_intersection=True)
        stl_chk = meta["binary_stl_check"]
        topo_pass = (
            topo["non_manifold_edges"] == 0
            and topo["non_manifold_verts"] == 0
            and topo["is_watertight"]
            and topo["volume_mm3"] > 0
            and topo["self_intersections"] == 0
            and bool(stl_chk.get("stl_watertight", False))
        )

        oh = scan_overhangs_print_space_v9(obj, max_general_deg=45.0, max_bridge_span_mm=10.5)
        fl = detect_floating_islands_2d_slices(obj, slice_step_mm=0.5)
        sm = estimate_sliced_petg_mass_06mm_v9(obj, params)
        sliced_map[name] = sm

        part_pass = bbox_pass and topo_pass and oh["pass"] and fl["pass"]
        if not part_pass:
            all_parts_pass = False

        parts_qa[name] = {
            "qty": meta["qty"],
            "bbox_size_mm": bbox,
            "bbox_pass": bbox_pass,
            "print_matrix_flat": meta["print_matrix_flat"],
            "topology": topo,
            "binary_stl_check": stl_chk,
            "topology_pass": topo_pass,
            "overhang": oh,
            "floating_islands_2d": fl,
            "mass_estimate_06mm": sm,
            "stl_sha256": meta["stl_sha256"],
            "part_pass": part_pass,
        }
        st = "PASS" if part_pass else "FAIL"
        print(
            f"  [QA:{st}] {name:24s} | qty={meta['qty']} | bbox={bbox} | nm={topo['non_manifold_edges']} si={topo['self_intersections']} "
            f"| stl_wt={stl_chk['stl_watertight']} | float={fl['floating_island_count']} "
            f"| oh={oh['max_sloped_overhang_deg']}° br={oh['bridge_islands_max_span_mm']}mm viol={oh['violation_count']} "
            f"| vol={sm['solid_volume_cm3']:.2f}cm3 mass={sm['sliced_06mm_mass_g']:.1f}g",
            flush=True,
        )
        if not oh["pass"]:
            print(f"    OH VIOLATIONS: {oh['violations_top5']}", flush=True)
        if not fl["pass"]:
            print(f"    FLOATING ISLANDS: {fl['floating_islands_top5']}", flush=True)

    print("\n=== [v9.1 Apex Flawless Assembly Pairwise BVH Collision & Hard Feature Gates] ===", flush=True)
    pairwise = verify_pairwise_assembly_collisions_v9()
    print(f"  [Pairwise BVH] objects={pairwise['objects_in_assembly']} checked={pairwise['pairs_broadphase_checked']} collisions={pairwise['collision_count']} PASS={pairwise['pass']}", flush=True)
    if pairwise["collisions"]:
        for c in pairwise["collisions"]:
            print(f"    COLLISION: {c}", flush=True)

    hard_gates = run_v9_hard_gates(params, d)
    for gk, gv in hard_gates.items():
        if isinstance(gv, dict):
            print(f"  [{gk}] PASS={gv['pass']} | {gv}", flush=True)

    print("\n=== [v9.1 Apex Flawless Quadrilogy Ledger (v6→v7→v8→v9.1) & Flush Ø222 Stability] ===", flush=True)
    quad = compute_quadrilogy_ledger_and_stability(params, d, sliced_map)
    ql = quad["quadrilogy_ledger"]
    sv = ql["solid_volume_cm3"]
    mv = ql["mass_06mm_est_g"]
    print(f"  Solid Vol [cm3]: v6={sv['v6']} -> v7={sv['v7']} -> v8={sv['v8']} -> v9.1={sv['v9']} (vs v8 -{sv['v9_vs_v8_pct']}% | vs v6 -{sv['v9_vs_v6_pct']}%) GATE<=800: {sv['gate_le_800_pass']}", flush=True)
    print(f"  0.6mm Est [g]  : v6={mv['v6_real']} -> v7={mv['v7_cal']} -> v8={mv['v8_cal']} -> v9.1={mv['v9_est']} (vs v8 -{mv['v9_vs_v8_pct']}% | vs v6 -{mv['v9_vs_v6_pct']}%) GATE<=880: {mv['gate_le_800_pass']}", flush=True)
    print(f"  Head Env [L]   : {ql['head_envelope_L']} | Whole Env [L]: {ql['whole_envelope_L']}", flush=True)
    for ck, cv in quad["v9_stability_cases"].items():
        print(f"  v9.1 {ck:8s}: {cv['total_mass_kg']} kg (PETG {cv['petg_mass_kg']} kg) | X_cg={cv['x_cg_eccentricity_mm']} mm | Z_cg={cv['z_cg_above_desk_mm']} mm | M_tip={cv['min_tipping_moment_nm']} N·m | F_push={cv['top_push_tip_force_n']} N | ang={cv['static_tip_angle_deg']}°", flush=True)

    overall_pass = (
        all_parts_pass
        and pairwise["pass"]
        and hard_gates["all_hard_gates_pass"]
        and sv["gate_le_800_pass"]
        and mv["gate_le_800_pass"]
        and quad["stability_cw1200g_pass"]
    )
    report = {
        "schema_version": params.get("schema_version", "9.1.0"),
        "winning_topology": params.get("winning_topology", "Route_B_Apex_Top_Monocoque_v91_Flawless"),
        "params_sha256": params_sha256,
        "blender_version": bpy.app.version_string,
        "boolean_solver": get_boolean_solver(),
        "overall_pass": overall_pass,
        "all_parts_pass": all_parts_pass,
        "assembly_datums_mm": manifest["assembly_datums_mm"],
        "parts": parts_qa,
        "assembly_pairwise_bvh": pairwise,
        "v9_hard_gates": hard_gates,
        "mass_cg_and_stability": quad,
    }

    out_path = Path(args.out_json)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\n[v9.1 Apex Flawless QA {'ALL PASS' if overall_pass else 'FAILED'}] Report written -> {out_path}", flush=True)
    if not overall_pass:
        sys.exit(1)


if __name__ == "__main__":
    main()
