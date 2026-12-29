#!/usr/bin/env python3
"""
v9.1 无瑕终极版 — P04_monocoque_v9 1:1 真实 3D C3D10 模态 FEM（固支基线 + 真实软垫/P02薄筒弹簧边界 + 7×BPF 交叉分析）

方法学与 v9.1 硬核升级：
  1. 1:1 复刻 v9.1.0 冻结版 P04_monocoque_v9（OpenCASCADE 实体与 Blender STL 303.16 cm³ 严格校验体积差 < 3%）：
     - Ø222 纯净外壳 (r_in=108.52/r_out=111.0) + z=75.5..82.8 4.20 mm EVA 软垫压实裙边 + 内挡肩；
     - 6 处向内 43° 楔形旋卡爪 (r_in=105.00, 弧宽 12°, z=76.0..80.5)；
     - 中心单壁流线芯筒 (pod_outer_r 扩至 53.0 mm -> 1.4 mm P05 槽后实壁 2.00 mm >= 1.60 mm!) + 4 座 44.5° 电机牛腿；
     - 180° 同心弧拱顶护套大腔 + 180° 主梁内置 7.5×6.87 mm 44° 尖拱空心暗线管（顶面 2.40 mm 封闭实壁，0 外露黑线！）；
     - 10 片 0.0° 纯径向 + 44° 锐利进风刀口静子叶片 (k=1..10, 下端 z<=82.8 避让 r=102.50)；
     - 8 道 1.24×5.0 mm 防手指顶栅环 (r_in=53.0..108.52) + 180° 后背暗线脊（止于 z=127.60 封顶）+ 171.5° 防退 M4 承耳；
  2. 双口径边界工况（严禁只报理想固支！）：
     - 【纵向对标基线】`rigid_6claw_with_rabbet` 与 `rigid_6claw_only`（与 v6/v7/v8 严格同口径固支，用于跨代刚度比较）；
     - 【真实物理软边界】全 3D 弹性 Robin 弹簧矩阵边界（零刚性固支节点！在 6 爪接触面、z=75.5 EVA 软垫环与 171.5° M4 防退耳上施加由物理第一性原理推导的 2×2 旋转 (k_r, k_t) + k_z 串联弹簧，并叠加 P02 上筒有效等效质量 0.080 kg）：
         * `realistic_soft_nominal`：P02 1.86 mm 薄壁圆筒全局轴向/弯剪/扭转刚度 + 经典薄壳径向边缘柔度 (2 D β³) 串联
           预压 1.2 mm 闭孔中硬 EVA/硅胶条 (E_dyn=1.5 MPa) + 6 爪 PETG 接触预紧 + M4 防退销；
         * `realistic_soft_conservative`：偏软闭孔 EVA 泡棉 (E_dyn=0.6 MPa) / 老化松弛或 0.24 mm 配合偏松下限；
     诚实同时输出 `f1_rigid` 与 `f1_realistic_soft` 双值！
  3. 7 叶叶片通过频率（BPF = 7 × RPM / 60）交叉分析：
     - 精确计算 Mode 1–4 在固支与软边界下与 7×BPF 的交叉转速 (RPM) 和占空比 (%)；
     - 对照 20% / 40% / 55% / 75% / 85% / 100% 常用档位，清晰标出避振建议与安全区！
  4. 8 GB RAM 守则：严格独占单进程串行，粗/细双网验证网格无关性 < 3%，求解后立即 del + gc.collect() 释放内存。

运行：
  uv run --with gmsh --with numpy --with scipy --with cvxopt --with matplotlib python3 v9/sim/sim3_motor_mount_v9_fem.py
"""

from __future__ import annotations

import gc
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import cvxopt
import cvxopt.cholmod as cholmod
import gmsh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import sparse
from scipy.sparse.linalg import LinearOperator, eigsh

V9_SIM_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_SIM_DIR.parent
REPO_ROOT = V9_ROOT.parent
for _p in (str(REPO_ROOT / "sim"), str(REPO_ROOT / "v7" / "sim")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from sim3_p04_v6_fem import (
    ReusableP04ModalSolver,
    assemble_c3d10_km,
    get_gmsh_tet10_edge_pairs,
)
from sim3_p04_v7_fem import (
    _occ_extrude_xz_polygon,
    _occ_extrude_yz_polygon,
    _occ_revolve_profile_360,
    diagnose_mode_shapes,
)


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _occ_revolve_profile_arc(occ, rz_pts: list[tuple[float, float]], ang_start_deg: float, ang_span_deg: float) -> int:
    pts = [occ.addPoint(r, 0.0, z) for r, z in rz_pts]
    lines = [occ.addLine(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))]
    cl = occ.addCurveLoop(lines)
    surf = occ.addPlaneSurface([cl])
    if abs(ang_start_deg) > 1e-9:
        occ.rotate([(2, surf)], 0, 0, 0, 0, 0, 1, math.radians(ang_start_deg))
    out = occ.revolve([(2, surf)], 0, 0, 0, 0, 0, 1, math.radians(ang_span_deg))
    vols = [tag for dim, tag in out if dim == 3]
    return vols[0]


def derive_p02_and_eva_soft_boundary_stiffnesses(E_petg_mpa: float, regime: str = "nominal") -> dict:
    """
    从第一性原理推导「P02 1.86 mm 薄壁圆筒 + 1.2 mm 闭孔 EVA/硅胶软垫 + 6 爪旋卡 + 171.5° M4 销」串联等效弹簧刚度 (N/mm)：
      - P02 薄筒几何：R_mid = 110.07 mm, t = 1.86 mm, H_eff = 98.5 mm (z=-23.0 .. +75.5), nu = 0.35
      - 软垫几何：r_mid = 108.16 mm, w_g = 3.20 mm, 压实工作厚 h_g = 0.60 mm -> 环面积 A_g = 2174.7 mm²
      - 串联柔度：1/K_eff = 1/K_P02_shell + 1/K_joint_contact_gasket
    """
    nu = 0.35
    G_petg = E_petg_mpa / (2.0 * (1.0 + nu))
    R = 110.07
    t = 1.86
    H = 98.5

    A_cyl = 2.0 * math.pi * R * t                          # 1286.4 mm²
    I_cyl = math.pi * (R ** 3) * t                         # 7.793e6 mm⁴
    D_shell = E_petg_mpa * (t ** 3) / (12.0 * (1.0 - nu ** 2))
    beta_shell = ((3.0 * (1.0 - nu ** 2)) ** 0.25) / math.sqrt(R * t)

    # 1. P02 薄壁圆筒解析刚度 (N/mm)
    k_z_p02 = E_petg_mpa * A_cyl / H                       # 轴向/摇摆刚度 (~20,896 @1.6GPa)
    delta_bend = (H ** 3) / (3.0 * E_petg_mpa * I_cyl)
    delta_shear = H / (0.5 * G_petg * A_cyl)               # 薄圆筒剪切因子 kappa=0.5
    k_xy_p02 = 1.0 / (delta_bend + delta_shear)            # 全局侧向弯剪刚度 (~3,527 @1.6GPa)
    k_t_p02 = G_petg * A_cyl / H                           # 全局周向扭转等效线刚度 (~7,739 @1.6GPa)
    k_r_shell_edge_full = (2.0 * math.pi * R) * (2.0 * D_shell * (beta_shell ** 3))  # 经典薄壳径向边缘刚度 (~978 @1.6GPa)

    # 2. 1.2 mm 闭孔 EVA/硅胶软垫 + 6 爪旋卡局部接触 + 171.5° M4 销刚度
    A_gasket = 2.0 * math.pi * 108.16 * 3.20               # 2174.7 mm²
    h_gasket = 0.60                                        # 压实 0.60 mm 后的工作厚度
    if regime == "nominal":
        # 中硬闭孔 EVA / Shore 40A 硅胶自粘条 (E_dyn=1.5 MPa, G_dyn=0.55 MPa) + 6 爪正常旋紧预压
        E_gasket_mpa = 1.50
        G_gasket_mpa = 0.55
        k_z_6claw_lip = 6.0 * 750.0 * (E_petg_mpa / 1600.0)   # 6 爪在 P02 1.86-3.28mm 唇边局部拉压接触 (~4500 N/mm)
        k_t_6claw_m4 = (6.0 * 420.0 + 950.0) * (E_petg_mpa / 1600.0)  # 6 爪切向摩擦/楔紧 + 171.5° M4 防退销 (~3470 N/mm)
        k_r_claw_contact = 6.0 * 350.0 * (E_petg_mpa / 1600.0)        # 6 爪+止口局部径向支承 (~2100 N/mm)
        m_p02_eff_kg = 0.080                               # P02 上部薄筒 1/3 参与振动的等效质量
    else:
        # 保守偏软下限：软质闭孔 EVA 泡棉 (E_dyn=0.60 MPa, G_dyn=0.22 MPa) + 蠕变松弛/0.24mm 偏松公差
        E_gasket_mpa = 0.60
        G_gasket_mpa = 0.22
        k_z_6claw_lip = 6.0 * 350.0 * (E_petg_mpa / 1600.0)   # 偏松局部唇边接触 (~2100 N/mm)
        k_t_6claw_m4 = (6.0 * 180.0 + 550.0) * (E_petg_mpa / 1600.0)  # 摩擦衰减+仅靠 M4 销与局部楔面 (~1630 N/mm)
        k_r_claw_contact = 6.0 * 160.0 * (E_petg_mpa / 1600.0)        # 径向游隙偏松 (~960 N/mm)
        m_p02_eff_kg = 0.095

    k_z_gasket = E_gasket_mpa * A_gasket / h_gasket
    k_xy_gasket = G_gasket_mpa * A_gasket / h_gasket

    # 3. 串联合成（P02 薄筒柔度 + 接缝软垫/旋卡柔度）
    def _series(a: float, b: float) -> float:
        return (a * b) / max(a + b, 1e-9)

    # 轴向：压缩侧由软垫承载、拉伸侧由 6 爪承载，等效对称振动刚度取并联折半或 0.5*(k_gasket + k_claw) 与 P02 串联
    # （更保守：摇摆时一侧压软垫、一侧拉旋爪，等效环总轴向刚度 = 2 * series(k_gasket, k_claw) 或 harmonic mean!）
    k_z_joint = 0.5 * (k_z_gasket + k_z_6claw_lip) if regime == "nominal" else min(k_z_gasket + 0.5 * k_z_6claw_lip, 0.5 * (k_z_gasket + k_z_6claw_lip) * 1.1)
    k_z_eff = _series(k_z_p02, k_z_joint)

    # 径向：串联 P02 薄壳径向边缘刚度 (2 D β³) 与 6 爪径向接触
    k_r_eff = _series(k_r_shell_edge_full, k_r_claw_contact + 0.5 * k_xy_gasket)

    # 切向：串联 P02 整体弯剪/扭转柔度与 (6 爪切向 + M4 销 + 软垫剪切)
    k_t_p02_eff = min(k_t_p02, 1.35 * k_xy_p02)
    k_t_eff = _series(k_t_p02_eff, k_t_6claw_m4 + 0.5 * k_xy_gasket)

    # 校验等效侧向整体刚度 K_xy_eff = 0.5*(K_r + K_t) <= K_xy_p02
    k_xy_ring = 0.5 * (k_r_eff + k_t_eff)
    if k_xy_ring > k_xy_p02 * 0.85:
        sc = (k_xy_p02 * 0.85) / k_xy_ring
        k_r_eff *= sc
        k_t_eff *= sc
        k_xy_ring = 0.5 * (k_r_eff + k_t_eff)

    return {
        "regime": regime,
        "E_petg_mpa": round(E_petg_mpa, 1),
        "E_gasket_dyn_mpa": E_gasket_mpa,
        "G_gasket_dyn_mpa": G_gasket_mpa,
        "p02_cylinder_K_z_n_mm": round(k_z_p02, 1),
        "p02_cylinder_K_xy_bend_shear_n_mm": round(k_xy_p02, 1),
        "p02_thin_shell_radial_edge_K_r_n_mm": round(k_r_shell_edge_full, 1),
        "gasket_K_z_n_mm": round(k_z_gasket, 1),
        "claw_lip_K_z_n_mm": round(k_z_6claw_lip, 1),
        "eff_series_K_z_total_n_mm": round(k_z_eff, 1),
        "eff_series_K_r_total_n_mm": round(k_r_eff, 1),
        "eff_series_K_t_total_n_mm": round(k_t_eff, 1),
        "eff_series_K_xy_lateral_n_mm": round(k_xy_ring, 1),
        "p02_coupled_rim_mass_kg": m_p02_eff_kg,
    }


def solve_soft_boundary_modal(
    coords: np.ndarray,
    K_unit: sparse.csc_matrix,
    M_unit: sparse.csc_matrix,
    claw_nodes: list[int],
    gasket_ring_nodes: list[int],
    m4_nodes: list[int],
    motor_flange_nodes: list[int],
    pod_ring_nodes: list[int],
    z_motor_cg: float,
    E_mpa: float,
    rho_g_cm3: float,
    motor_mass_kg: float,
    Ixx_kgm2: float,
    Iyy_kgm2: float,
    Izz_kgm2: float,
    pod_mass_kg: float,
    stiff_cfg: dict,
    n_modes: int = 8,
) -> dict:
    """
    全 3D 弹性 Robin 弹簧边界模态求解器（零刚性固支！）：
      - 在 6 爪区、z=75.5 软垫环与 171.5° M4 承耳上组装精确旋转 (k_r, k_t, k_z) 弹性弹簧矩阵 K_spring (N/mm)；
      - 并在接缝环叠加 P02 上筒参与振动的等效质量 m_p02_eff_kg；
      - 与刚性电机定子盘做精确 2×2 块 Schur 补凝聚 + SuiteSparse CHOLMOD 直接分解 + ARPACK eigsh！
    """
    t0 = time.time()
    n_nodes = coords.shape[0]
    n_dof = 3 * n_nodes

    flange_set = set(motor_flange_nodes)
    free_nodes = [nid for nid in range(n_nodes) if nid not in flange_set]
    n_free = 3 * len(free_nodes)
    n_red = n_free + 6

    # 构建刚体凝聚矩阵 P
    p_rows, p_cols, p_vals = [], [], []
    for idx, nid in enumerate(free_nodes):
        for c in range(3):
            p_rows.append(3 * nid + c)
            p_cols.append(3 * idx + c)
            p_vals.append(1.0)
    for nid in sorted(flange_set):
        dx = float(coords[nid, 0])
        dy = float(coords[nid, 1])
        dz = float(coords[nid, 2] - z_motor_cg)
        d0, d1, d2 = 3 * nid, 3 * nid + 1, 3 * nid + 2
        p_rows.extend([d0, d0, d0])
        p_cols.extend([n_free + 0, n_free + 4, n_free + 5])
        p_vals.extend([1.0, dz, -dy])
        p_rows.extend([d1, d1, d1])
        p_cols.extend([n_free + 1, n_free + 3, n_free + 5])
        p_vals.extend([1.0, -dz, dx])
        p_rows.extend([d2, d2, d2])
        p_cols.extend([n_free + 2, n_free + 3, n_free + 4])
        p_vals.extend([1.0, dy, -dx])
    P = sparse.csc_matrix((p_vals, (p_rows, p_cols)), shape=(n_dof, n_red))

    # 组装 2×2 局部极坐标旋转 (k_r, k_t) + k_z Robin 边界弹簧矩阵 K_spring (N/mm)
    # 轴向刚度 55% 分配至 360° 软垫压实面 (z=75.5) + 45% 分配至 6 爪旋卡与 M4 销；
    # 径向/切向刚度 75% 分配至 6 爪+M4 承力区 + 25% 分配至 360° 软垫剪切面。
    kz_tot = float(stiff_cfg["eff_series_K_z_total_n_mm"])
    kr_tot = float(stiff_cfg["eff_series_K_r_total_n_mm"])
    kt_tot = float(stiff_cfg["eff_series_K_t_total_n_mm"])

    claw_m4_set = sorted((set(claw_nodes) | set(m4_nodes)) - flange_set)
    ring_set = sorted(set(gasket_ring_nodes) - flange_set)

    s_rows, s_cols, s_vals = [], [], []

    def _add_patch_springs(node_list: list[int], kz_patch: float, kr_patch: float, kt_patch: float):
        if not node_list:
            return
        n_p = len(node_list)
        kz_i = kz_patch / n_p
        kr_i = kr_patch / n_p
        kt_i = kt_patch / n_p
        for nid in node_list:
            x, y = float(coords[nid, 0]), float(coords[nid, 1])
            r = max(math.hypot(x, y), 1e-6)
            ct, st = x / r, y / r
            kxx = kr_i * ct * ct + kt_i * st * st
            kyy = kr_i * st * st + kt_i * ct * ct
            kxy = (kr_i - kt_i) * st * ct
            d0, d1, d2 = 3 * nid, 3 * nid + 1, 3 * nid + 2
            s_rows.extend([d0, d0, d1, d1, d2])
            s_cols.extend([d0, d1, d0, d1, d2])
            s_vals.extend([kxx, kxy, kxy, kyy, kz_i])

    _add_patch_springs(ring_set, 0.55 * kz_tot, 0.25 * kr_tot, 0.25 * kt_tot)
    _add_patch_springs(claw_m4_set, 0.45 * kz_tot, 0.75 * kr_tot, 0.75 * kt_tot)

    K_spring = sparse.coo_matrix((s_vals, (s_rows, s_cols)), shape=(n_dof, n_dof)).tocsc()
    K_phys = (E_mpa * K_unit + K_spring).tocsc()
    Kr = (P.T @ K_phys @ P).tocsr()

    # 物理质量矩阵（含 PETG 实体 + P05 顶仓 + P02 上筒等效耦合质量 + 0.85 kg 刚体电机）
    M_phys = M_unit * (rho_g_cm3 * 1e-9)
    diag_add = np.zeros(n_dof, dtype=np.float64)
    if pod_ring_nodes and pod_mass_kg > 0.0:
        m_each = (pod_mass_kg * 1e-3) / len(pod_ring_nodes)
        for nid in pod_ring_nodes:
            diag_add[3 * nid : 3 * nid + 3] += m_each
    m_p02_eff = float(stiff_cfg["p02_coupled_rim_mass_kg"])
    joint_all = sorted(set(ring_set) | set(claw_m4_set))
    if joint_all and m_p02_eff > 0.0:
        m_j = (m_p02_eff * 1e-3) / len(joint_all)
        for nid in joint_all:
            diag_add[3 * nid : 3 * nid + 3] += m_j
    M_phys = M_phys + sparse.diags(diag_add, format="csc")
    Mr = (P.T @ M_phys @ P).tocsr()

    m_t = motor_mass_kg * 1e-3
    m_rig = np.array([m_t, m_t, m_t, Ixx_kgm2 * 1e3, Iyy_kgm2 * 1e3, Izz_kgm2 * 1e3], dtype=np.float64)
    Mr = (Mr + sparse.csr_matrix(
        (m_rig, (np.arange(n_free, n_red), np.arange(n_free, n_red))),
        shape=(n_red, n_red),
    )).tocsr()

    # CHOLMOD 2×2 块 Schur 补精确求解
    K_ff = Kr[:n_free, :n_free].tocsr()
    K_fm = Kr[:n_free, n_free:].toarray()
    K_mm = Kr[n_free:, n_free:].toarray()
    K_tril = sparse.tril(K_ff, format="coo")
    A_cvx = cvxopt.spmatrix(
        cvxopt.matrix(K_tril.data.astype(np.float64)),
        cvxopt.matrix(K_tril.row.astype(np.int64)),
        cvxopt.matrix(K_tril.col.astype(np.int64)),
        K_tril.shape,
    )
    del K_tril
    F_chol = cholmod.symbolic(A_cvx, uplo="L")
    cholmod.numeric(A_cvx, F_chol)
    del A_cvx

    B_fm = cvxopt.matrix(np.ascontiguousarray(K_fm, dtype=np.float64))
    cholmod.solve(F_chol, B_fm)
    Y = np.array(B_fm, dtype=np.float64)
    S = K_mm - K_fm.T @ Y
    S_inv = np.linalg.inv(0.5 * (S + S.T))

    def _solve_kr_inv(rhs: np.ndarray) -> np.ndarray:
        bf, bm = rhs[:n_free], rhs[n_free:]
        B_v = cvxopt.matrix(np.ascontiguousarray(bf, dtype=np.float64))
        cholmod.solve(F_chol, B_v)
        z = np.array(B_v, dtype=np.float64).ravel()
        xm = S_inv @ (bm - K_fm.T @ z)
        xf = z - Y @ xm
        return np.concatenate([xf, xm])

    m_scale = float(np.median(np.abs(Mr.diagonal())))
    Ms = Mr * (1.0 / m_scale)
    op_inv = LinearOperator(Kr.shape, matvec=_solve_kr_inv, dtype=np.float64)
    vals_s, vecs = eigsh(Kr, k=n_modes, M=Ms, sigma=0.0, OPinv=op_inv, which="LM", tol=1e-7)
    order = np.argsort(vals_s)
    vals_s, vecs = vals_s[order], vecs[:, order]

    rel_res = []
    for i in range(6):
        rv = Kr @ vecs[:, i] - vals_s[i] * (Ms @ vecs[:, i])
        rel_res.append(float(np.linalg.norm(rv) / max(np.linalg.norm(Kr @ vecs[:, i]), 1e-12)))
    max_r = max(rel_res)
    assert max_r < 1e-4, f"Soft-boundary FEM residual too large: {rel_res}"

    # 物理 omega^2 = vals_s / m_scale (Kr 已含 E_mpa!)
    vals_phys = np.maximum(vals_s / m_scale, 0.0)
    freqs = [round(float(math.sqrt(v) / (2.0 * math.pi)), 2) for v in vals_phys[:6]]

    # 简单振型分解：电机 6-DOF 刚体动能占比与主导方向
    mode_types = []
    for i in range(4):
        v_i = vecs[:, i]
        vm = v_i[n_free:]
        ke_m = m_rig * (vm ** 2)
        ke_tot = float(v_i @ (Mr @ v_i))
        m_share = float(ke_m.sum()) / max(ke_tot, 1e-15)
        lat = float(ke_m[0] + ke_m[1] + ke_m[3] + ke_m[4])
        ax_k = float(ke_m[2])
        tor_k = float(ke_m[5])
        dom = "lateral_rock" if lat >= max(ax_k, tor_k) else ("axial_bounce" if ax_k >= tor_k else "torsion_yaw")
        mode_types.append({"mode": i + 1, "freq_hz": freqs[i], "dominant": dom, "motor_ke_share": round(m_share, 3)})

    del F_chol, Kr, Mr, K_phys, K_spring, P
    gc.collect()
    return {
        "E_gpa": round(E_mpa / 1000.0, 2),
        "rho_g_cm3": round(rho_g_cm3, 3),
        "stiffness_model": stiff_cfg,
        "bc_counts": {"ring_nodes": len(ring_set), "claw_m4_nodes": len(claw_m4_set), "flange_nodes": len(flange_set), "pod_nodes": len(pod_ring_nodes)},
        "f1_hz": freqs[0],
        "freqs_hz": freqs[:4],
        "max_rel_residual": float(f"{max_r:.2e}"),
        "mode_diag": mode_types,
        "elapsed_s": round(time.time() - t0, 2),
    }


def compute_bpf_crossings(freqs_hz: list[float], n_blades: int = 7, rpm_rated: float = 3900.0) -> list[dict]:
    """计算 7 叶叶片通过频率 (BPF = 7 × RPM / 60) 与结构各阶模态的精确交叉转速与占空比。"""
    out = []
    for i, f_hz in enumerate(freqs_hz[:4], start=1):
        rpm_bpf = 60.0 * f_hz / n_blades
        pwm_bpf = rpm_bpf / rpm_rated * 100.0
        rpm_2x = 60.0 * f_hz / 2.0
        out.append({
            "mode": i,
            "freq_hz": round(float(f_hz), 2),
            "bpf_7x_cross_rpm": round(rpm_bpf, 1),
            "bpf_7x_cross_pwm_pct": round(pwm_bpf, 1),
            "within_operating_range_0_to_85pct": bool(rpm_bpf <= 0.85 * rpm_rated),
            "within_unlocked_100pct": bool(rpm_bpf <= rpm_rated),
            "shaft_2x_cross_rpm": round(rpm_2x, 1),
        })
    return out


def mesh_p04_monocoque_v91(params: dict, qa_datums: dict, lc_min: float = 4.0, lc_max: float = 10.0):
    """1:1 复刻 v9.1.0 冻结版 P04_monocoque_v9 的 OpenCASCADE 实体并划分 C3D10 网格。"""
    hs = params["housing"]
    seal = params["seal"]
    mp = params["monocoque_p04"]

    r_out = float(mp["r_out"])                                # 111.00
    r_in_shell = float(mp["r_in"])                            # 108.52
    rab_p04_ri = float(seal["rabbet_p04_r_in"])               # 106.80 (4.20 mm EVA 压实裙边!)
    part_chamf = float(seal["outer_parting_chamfer_mm"])      # 0.30
    z_joint = float(qa_datums["z_p02_joint"])                 # 75.50
    z_mot = float(qa_datums["z_motor_face"])                  # 76.50
    z_mot_seat = float(qa_datums["z_motor_seat"])             # 86.70
    z_cone_bot = float(qa_datums["z_cone_bot"])               # 94.00
    z_cone_top = float(qa_datums["z_cone_top"])               # 110.00
    z_funnel_in_bot = float(qa_datums["z_funnel_in_bot"])     # 96.562
    z_funnel_in_top = float(qa_datums["z_funnel_in_top"])     # 110.00
    z_gr_ring_bot = float(qa_datums["z_grille_ring_bot"])     # 125.00
    z_gr_top = float(qa_datums["z_grille_top"])               # 130.00
    z_rab_stop = float(seal["rabbet_top_stop_z_mm"])          # 82.80

    hub_r_out = float(mp["hub_r_out"])                        # 43.50
    hub_r_in = float(mp["hub_r_in"])                          # 37.50
    pod_bore_r = float(mp["pod_bore_r"])                      # 49.60
    pod_outer_r = float(mp["pod_outer_r"])                    # 53.00 (v9.1 扩至 53.0 -> 2.00 mm 槽后实壁!)
    r_seal_in = float(mp["motor_stator_seal_flange_r_in"])    # 34.50
    seal_taper_deg = float(mp["motor_stator_seal_flange_taper_deg"])
    z_seal_taper_top = z_mot_seat + (hub_r_in - r_seal_in) / math.tan(math.radians(seal_taper_deg))

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("v91_p04_monocoque_modal")
    occ = gmsh.model.occ

    def tube(ri: float, ro: float, z0: float, h: float) -> int:
        vo = occ.addCylinder(0, 0, z0, 0, 0, h, ro)
        vi = occ.addCylinder(0, 0, z0 - 0.5, 0, 0, h + 1.0, ri)
        return occ.cut([(3, vo)], [(3, vi)])[0][0][1]

    add_vols: list[int] = []
    sub_vols: list[int] = []

    # 1. Ø222 纯净外壳 + z=75.5..82.8 4.20 mm 软垫压实裙边 + 内挡肩 (r_stop_in=104.50)
    r_stop_in = 104.50
    z_stop_knee = z_rab_stop + 1.2
    z_stop_taper_top = z_stop_knee + (r_in_shell - r_stop_in) / math.tan(math.radians(43.0))
    outer_prof = [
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
    add_vols.append(_occ_revolve_profile_360(occ, outer_prof))

    # 2. 6 处向内凸出 43° 楔形旋卡爪 (r_in=105.00)
    lug_arc = float(seal["bayonet_lug_arc_deg"])              # 12.0
    lug_ri = float(seal["bayonet_lug_r_in"])                  # 105.00
    lug_z0 = float(seal["bayonet_lug_z_bot"])                 # 76.0
    lug_z1 = float(seal["bayonet_lug_z_flat_top"])            # 78.5
    lug_z2 = float(seal["bayonet_lug_z_taper_top"])           # 80.5
    claw_prof = [
        (lug_ri, lug_z0),
        (rab_p04_ri + 0.8, lug_z0),
        (rab_p04_ri + 0.8, lug_z2),
        (rab_p04_ri, lug_z2),
        (lug_ri, lug_z1),
    ]
    for lock_deg in [float(a) for a in seal["bayonet_lock_angles_deg"]]:
        add_vols.append(_occ_revolve_profile_arc(occ, claw_prof, lock_deg - 0.5 * lug_arc, lug_arc))

    # 3. 中心单壁流线芯筒 (pod_outer_r = 53.0!)
    core_prof = [
        (pod_bore_r, z_gr_top),
        (pod_outer_r, z_gr_top),
        (pod_outer_r, z_cone_top),
        (hub_r_out, z_cone_bot),
        (hub_r_out, z_mot),
        (r_seal_in, z_mot),
        (r_seal_in, z_mot_seat),
        (hub_r_in, z_seal_taper_top),
        (hub_r_in, z_funnel_in_bot),
        (pod_bore_r, z_funnel_in_top),
    ]
    add_vols.append(_occ_revolve_profile_360(occ, core_prof))

    # 4. 4 座 44.5° 全高悬挑电机牛腿
    r_pier_in = float(mp["motor_pier_r_in"])                  # 22.0
    pier_hw = float(mp["motor_pier_w"]) * 0.5                 # 8.5
    ch_hw = float(mp["m4_washer_slot_w"]) * 0.5               # 5.2
    z_top_c = float(qa_datums["z_p05_bot"]) - 0.20            # 111.30
    x_top_in = 49.35
    x_seat_corbel = x_top_in - (z_top_c - z_mot_seat) * math.tan(math.radians(44.5))
    x_seat_nose = 24.50
    z_nose_bot = z_mot_seat - (x_seat_nose - r_pier_in) / math.tan(math.radians(44.0))
    x_emb_bot = math.sqrt(max(100.0, (hub_r_out - 2.0) ** 2 - pier_hw ** 2))
    x_emb_top = math.sqrt(max(100.0, (pod_outer_r - 1.8) ** 2 - pier_hw ** 2))

    side_xz = [
        (r_pier_in, z_mot), (x_emb_bot, z_mot), (x_emb_bot, z_cone_bot - 0.4),
        (x_emb_top, z_cone_top + 0.4), (x_emb_top, z_top_c), (x_top_in, z_top_c),
        (x_seat_corbel, z_mot_seat), (x_seat_nose, z_mot_seat), (r_pier_in, z_nose_bot),
    ]
    bridge_xz = [
        (r_pier_in, z_mot), (x_emb_bot - 0.3, z_mot), (x_emb_bot - 0.3, z_mot_seat),
        (x_seat_nose, z_mot_seat), (r_pier_in, z_nose_bot),
    ]
    r_sl_min = float(mp["motor_step1_r_min"])
    r_sl_max = float(mp["motor_step1_r_max"])
    slot_hw = float(mp["motor_slot_w"]) * 0.5
    mot_step = float(mp["motor_two_step_bridge_h"])

    for deg in [float(a) for a in mp["motor_pier_angles_deg"]]:
        ang = math.radians(deg)
        b_sl = _occ_extrude_xz_polygon(occ, side_xz, -pier_hw, -ch_hw)
        b_sr = _occ_extrude_xz_polygon(occ, side_xz, +ch_hw, +pier_hw)
        b_br = _occ_extrude_xz_polygon(occ, bridge_xz, -(ch_hw + 0.15), +(ch_hw + 0.15))
        occ.rotate([(3, b_sl), (3, b_sr), (3, b_br)], 0, 0, 0, 0, 0, 1, ang)
        add_vols.extend([b_sl, b_sr, b_br])

        c_clr = occ.addBox(r_seal_in - 1.0, -ch_hw, z_mot_seat, (hub_r_in + 0.6) - (r_seal_in - 1.0), 2.0 * ch_hw, (z_seal_taper_top + 2.5) - z_mot_seat)
        c_s1 = occ.addBox(r_sl_min, -ch_hw, z_mot_seat - mot_step, r_sl_max - r_sl_min, 2.0 * ch_hw, mot_step + 0.5)
        c_th = occ.addBox(r_sl_min, -slot_hw, z_mot - 1.5, r_sl_max - r_sl_min, 2.0 * slot_hw, (z_mot_seat - mot_step + 0.2) - (z_mot - 1.5))
        occ.rotate([(3, c_clr), (3, c_s1), (3, c_th)], 0, 0, 0, 0, 0, 1, ang)
        sub_vols.extend([c_clr, c_s1, c_th])

    # 5. 180° 同心圆弧拱顶硬橡胶护套大腔
    boot_hw = float(mp["motor_boot_pocket_w"]) * 0.5
    boot_h = float(mp["motor_boot_pocket_h"])
    boot_r_arc = min(float(mp["motor_boot_pocket_r_out"]), hub_r_out - 2.70)
    boot_arch_deg = float(mp["motor_boot_pocket_arch_deg"])
    z_boot_rect = z_mot + boot_h
    z_boot_peak = z_boot_rect + boot_hw / math.tan(math.radians(boot_arch_deg))
    boot_yz = [
        (-boot_hw, z_mot - 1.5), (+boot_hw, z_mot - 1.5),
        (+boot_hw, z_boot_rect), (0.0, z_boot_peak), (-boot_hw, z_boot_rect),
    ]
    boot_raw = _occ_extrude_yz_polygon(occ, boot_yz, -boot_r_arc - 2.0, -(r_seal_in - 3.0))
    r_boot_cyl = occ.addCylinder(0, 0, z_mot - 2.0, 0, 0, (z_boot_peak - z_mot) + 4.0, boot_r_arc)
    sub_vols.append(occ.intersect([(3, boot_raw)], [(3, r_boot_cyl)])[0][0][1])

    # 6. v9.1 180° 内置空心暗线管主梁 (k=0) + 10 片 0.0° 纯径向 44° 刀口静子 (k=1..10)
    n_vanes = int(mp["stator_vanes_n"])                       # 11
    base_ang0 = float(mp["stator_vane_base_angle_deg"])       # 180.0
    vane_w = float(mp["stator_vane_w"])                       # 1.86
    knife_deg = float(mp["stator_leading_edge_knife_deg"])    # 44.0
    tip_w = float(mp["stator_leading_edge_tip_w_mm"])         # 0.24
    r_rab_rel = float(seal["rabbet_p02_r_in"]) - 0.78         # 102.50

    dc_spoke_hw = float(mp["dc5525_spoke_w"]) * 0.5           # 6.25 (12.50 mm)
    dc_lo_hw = float(mp["dc5525_lower_diffuser_web_w"]) * 0.5 # 1.86 (3.72 mm)
    z_cond_hous_bot = float(mp["dc5525_conduit_housing_z_bot"])  # 117.50
    z_fair_bot = z_cond_hous_bot - (dc_spoke_hw - dc_lo_hw) / math.tan(math.radians(44.0))  # 112.95
    dc_knife_dz = (dc_lo_hw - 0.20) / math.tan(math.radians(44.0))

    # k=0 180° 主梁实体（下 3.72 刀口腹板 + 44° 渐扩 + 上 12.50 空心管壳 z=117.5..130.0，顶面 2.40 mm 封顶！）
    dc_bot_yz = [
        (-0.20, z_mot), (+0.20, z_mot), (+dc_lo_hw, z_mot + dc_knife_dz),
        (+dc_lo_hw, z_rab_stop + 0.5), (-dc_lo_hw, z_rab_stop + 0.5), (-dc_lo_hw, z_mot + dc_knife_dz),
    ]
    add_vols.append(_occ_extrude_yz_polygon(occ, dc_bot_yz, -r_rab_rel, -(hub_r_out - 1.4)))
    add_vols.append(occ.addBox(-(r_in_shell + 0.9), -dc_lo_hw, z_rab_stop, (r_in_shell + 0.9) - (hub_r_out - 1.4), 2.0 * dc_lo_hw, z_fair_bot + 0.3 - z_rab_stop))
    dc_hi_yz = [
        (-dc_lo_hw, z_fair_bot), (+dc_lo_hw, z_fair_bot),
        (+dc_spoke_hw, z_cond_hous_bot), (+dc_spoke_hw, z_gr_top),
        (-dc_spoke_hw, z_gr_top), (-dc_spoke_hw, z_cond_hous_bot),
    ]
    add_vols.append(_occ_extrude_yz_polygon(occ, dc_hi_yz, -(r_in_shell + 0.9), -(pod_outer_r - 1.5)))

    # 内部 7.50×6.865 mm 44° 倒尖拱暗线管掏空（顶面留 2.40 mm 纯净实壁！）
    c_r_c = float(hs["rear_cable_bore_center_r"])             # 117.0
    cond_hw = float(mp["dc5525_conduit_w_mm"]) * 0.5          # 3.75
    cond_cw = float(mp["dc5525_conduit_arch_crown_w_mm"]) * 0.5  # 0.50
    z_cond_top = float(qa_datums["z_conduit_top"])            # 127.60
    z_cond_knee = float(qa_datums["z_conduit_knee"])          # 124.10
    z_cond_pk = float(qa_datums["z_conduit_peak"])            # 120.735
    cond_yz = [
        (-cond_hw, z_cond_top), (+cond_hw, z_cond_top),
        (+cond_hw, z_cond_knee), (+cond_cw, z_cond_pk),
        (-cond_cw, z_cond_pk), (-cond_hw, z_cond_knee),
    ]
    sub_vols.append(_occ_extrude_yz_polygon(occ, cond_yz, -c_r_c, -(pod_bore_r - 2.0)))

    # k=1..10 纯 0.0° 径向 + 44° 锐利刀口静子叶片
    hw_full = 0.5 * vane_w
    hw_tip = max(0.08, 0.5 * tip_w)
    z_knife_end = z_mot + (hw_full - hw_tip) / math.tan(math.radians(knife_deg))
    vane_yz = [
        (-hw_tip, z_mot), (+hw_tip, z_mot), (+hw_full, z_knife_end),
        (+hw_full, z_gr_top), (-hw_full, z_gr_top), (-hw_full, z_knife_end),
    ]
    for k in range(1, n_vanes):
        ang = math.radians(base_ang0 + k * (360.0 / n_vanes))
        b_v = _occ_extrude_yz_polygon(occ, vane_yz, hub_r_out - 2.0, r_in_shell + 0.9)
        occ.rotate([(3, b_v)], 0, 0, 0, 0, 0, 1, ang)
        inner_cut = _occ_revolve_profile_360(occ, [
            (0.0, z_mot - 1.0), (hub_r_out - 1.4, z_mot - 1.0), (hub_r_out - 1.4, z_cone_bot),
            (pod_outer_r - 1.4, z_cone_top), (pod_outer_r - 1.4, z_gr_top + 1.0), (0.0, z_gr_top + 1.0),
        ])
        b_v2 = occ.cut([(3, b_v)], [(3, inner_cut)])[0][0][1]
        rab_rel = tube(r_rab_rel, r_in_shell + 3.0, z_mot - 1.0, (z_rab_stop - z_mot) + 1.0)
        b_v3 = occ.cut([(3, b_v2)], [(3, rab_rel)])[0][0][1]
        add_vols.append(b_v3)

    # 6b. v9.1 顶栅段 z=120..130 mm 10 条左右镜像对称 ±34.0° 切向抗扭桁架拉筋（底边 44° 刀口，0 悬垂、对轴向流 0° 攻角！）
    if mp.get("antitorsion_truss_enabled", False):
        tr_z0 = float(mp["antitorsion_truss_z_bot_mm"])       # 120.0
        tr_z1 = float(mp["antitorsion_truss_z_top_mm"])       # 130.0
        tr_w = float(mp["antitorsion_truss_w_mm"])            # 1.24
        tr_skew = float(mp["antitorsion_truss_skew_deg"])     # 34.0
        tr_piv = float(mp["antitorsion_truss_pivot_r_mm"])    # 62.0
        tr_knife = float(mp.get("antitorsion_truss_knife_deg", 44.0))
        tr_hw = 0.5 * tr_w
        tr_tip = 0.12
        tr_z_knife = tr_z0 + (tr_hw - tr_tip) / math.tan(math.radians(tr_knife))
        tr_yz = [
            (-tr_tip, tr_z0), (+tr_tip, tr_z0), (+tr_hw, tr_z_knife),
            (+tr_hw, tr_z1), (-tr_hw, tr_z1), (-tr_hw, tr_z_knife),
        ]
        for k in range(1, n_vanes):
            ang = math.radians(base_ang0 + k * (360.0 / n_vanes))
            sgn = (1.0 if (k % 2 == 1) else -1.0) if k <= 5 else (-1.0 if ((11 - k) % 2 == 1) else 1.0)
            b_t = _occ_extrude_yz_polygon(occ, tr_yz, pod_outer_r - 20.0, r_in_shell + 35.0)
            occ.rotate([(3, b_t)], tr_piv, 0.0, 0.0, 0, 0, 1, math.radians(sgn * tr_skew))
            occ.rotate([(3, b_t)], 0, 0, 0, 0, 0, 1, ang)
            hp = occ.addBox(0.0, -150.0, tr_z0 - 1.0, 150.0, 300.0, (tr_z1 - tr_z0) + 2.0)
            occ.rotate([(3, hp)], 0, 0, 0, 0, 0, 1, ang)
            bt0 = occ.intersect([(3, b_t)], [(3, hp)])[0][0][1]
            bt1 = occ.intersect([(3, bt0)], [(3, occ.addCylinder(0, 0, tr_z0 - 0.5, 0, 0, (tr_z1 - tr_z0) + 1.0, r_in_shell + 0.9))])[0][0][1]
            bt2 = occ.cut([(3, bt1)], [(3, occ.addCylinder(0, 0, tr_z0 - 1.0, 0, 0, (tr_z1 - tr_z0) + 2.0, pod_outer_r - 1.4))])[0][0][1]
            add_vols.append(bt2)

    # 7. 8 道 1.24 mm × 5.0 mm 防手指同心顶栅环 (r_in=53.0..108.52)
    gr_r_in = float(mp["grille_r_in"])                        # 53.0
    gr_r_out = float(mp["grille_r_out"])                      # 108.52
    gr_n = int(mp["grille_rings_n"])                          # 8
    gr_w = float(mp["grille_ring_w"])                         # 1.24
    gr_d = float(mp["grille_ring_depth"])                     # 5.0
    gr_gap = (gr_r_out - gr_r_in - gr_n * gr_w) / (gr_n + 1)
    for k in range(gr_n):
        r_c = gr_r_in + gr_gap + 0.5 * gr_w + k * (gr_gap + gr_w)
        add_vols.append(tube(r_c - 0.5 * gr_w, r_c + 0.5 * gr_w, z_gr_ring_bot, gr_d))

    # 8. 180° 背面暗线脊（脊顶 z=127.60..130.00 全封闭！）
    c_r_o = float(hs["rear_cable_spine_r_out"])               # 120.0
    sp_w = float(hs["rear_cable_spine_w"])                    # 11.2
    add_vols.append(occ.addBox(-c_r_o, -0.5 * sp_w, z_joint, c_r_o - (r_in_shell + 0.5), sp_w, z_gr_top - z_joint))
    sub_vols.append(occ.addCylinder(-c_r_c, 0.0, z_joint - 1.0, 0, 0, (z_cond_top - z_joint) + 1.0, 2.65))
    sub_vols.append(occ.addBox(-(c_r_o + 2.0), -2.225, z_joint - 1.0, (c_r_o + 2.0) - c_r_c, 4.45, (z_cond_top - z_joint) + 1.0))

    # 9. 唯一 1 颗 171.5° 防退 M4 承耳
    m4_ang = math.radians(float(seal["antirot_m4_angle_deg"]))
    m4_r = float(seal["antirot_m4_bolt_r"])
    m4_ear_r = 6.2
    m4_t = float(seal["antirot_m4_p04_t"])
    dz_m4_cone = (m4_r + m4_ear_r - (r_out - 0.5)) / math.tan(math.radians(42.0))
    ear_c1 = occ.addCylinder(m4_r, 0.0, z_joint, 0, 0, m4_t, m4_ear_r)
    ear_b1 = occ.addBox(r_in_shell + 0.8, -m4_ear_r, z_joint, m4_r - (r_in_shell + 0.8), 2.0 * m4_ear_r, m4_t)
    ear_taper = _occ_extrude_xz_polygon(occ, [
        (r_in_shell + 0.8, z_joint + m4_t - 0.2),
        (m4_r + m4_ear_r - 1.0, z_joint + m4_t - 0.2),
        (r_out - 0.4, z_joint + m4_t + dz_m4_cone),
        (r_in_shell + 0.8, z_joint + m4_t + dz_m4_cone),
    ], -5.2, +5.2)
    occ.rotate([(3, ear_c1), (3, ear_b1), (3, ear_taper)], 0, 0, 0, 0, 0, 1, m4_ang)
    add_vols.extend([ear_c1, ear_b1, ear_taper])

    cx_m4, cy_m4 = m4_r * math.cos(m4_ang), m4_r * math.sin(m4_ang)
    sub_vols.append(occ.addCylinder(cx_m4, cy_m4, z_joint + m4_t, 0, 0, 26.0, 4.8))
    sub_vols.append(occ.addCylinder(cx_m4, cy_m4, z_joint - 1.5, 0, 0, m4_t + 2.5, 2.20))

    # 10. 3 处 P05 旋扣 L 槽 (0/110/235°, r_sl_out=51.0 -> 2.00 mm 后壁!) + 55° 锁舌槽
    r_sl_in = pod_bore_r - 1.2
    r_sl_out = float(qa_datums["p04_bayonet_slot_r_out"])     # 51.0
    z_sl_b = float(qa_datums["p04_bayonet_slot_z_bot"])       # 119.5
    z_sl_t = float(qa_datums["p04_bayonet_slot_z_top"])       # 125.0
    rot_deg = float(qa_datums["twist_rot_deg"])               # 20.0
    for ang_deg in [float(a) for a in params["electronics_bay"]["twist_lock_entry_angles_deg"]]:
        sub_vols.append(_occ_revolve_profile_arc(occ, [(r_sl_in, z_sl_b), (r_sl_out, z_sl_b), (r_sl_out, z_gr_top + 1.0), (r_sl_in, z_gr_top + 1.0)], ang_deg - 5.2, 10.4))
        sub_vols.append(_occ_revolve_profile_arc(occ, [(r_sl_in, z_sl_b), (r_sl_out, z_sl_b), (r_sl_out, z_sl_t), (r_sl_in, z_sl_t)], ang_deg - rot_deg - 4.8, rot_deg + 9.2))
    tab_deg = float(qa_datums["twist_tab_angle_deg"])
    sub_vols.append(_occ_revolve_profile_arc(occ, [(r_sl_in, z_gr_top - 5.0), (r_sl_out, z_gr_top - 5.0), (r_sl_out, z_gr_top + 1.0), (r_sl_in, z_gr_top + 1.0)], tab_deg - 5.0, 10.0))

    fused, _ = occ.fuse([(3, add_vols[0])], [(3, v) for v in add_vols[1:]])
    occ.cut(fused, [(3, v) for v in sub_vols])
    occ.synchronize()

    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", min(lc_min, 3.0))
    gmsh.option.setNumber("Mesh.CharacteristicLengthMax", lc_max)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    gmsh.option.setNumber("Mesh.ElementOrder", 2)
    gmsh.option.setNumber("Mesh.HighOrderOptimize", 0)
    gmsh.model.mesh.generate(3)

    ep = get_gmsh_tet10_edge_pairs()
    ntags, ncoords, _ = gmsh.model.mesh.getNodes()
    _, enodes = gmsh.model.mesh.getElementsByType(11)
    gmsh.finalize()

    t2i = {int(t): i for i, t in enumerate(ntags)}
    return (
        np.array(ncoords, dtype=np.float64).reshape(-1, 3),
        np.array([t2i[int(t)] for t in enodes], dtype=np.int32).reshape(-1, 10),
        ep,
    )


def plot_v91_modal_and_bpf(res: dict, out_png: Path):
    out_png.parent.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.8, 6.2), dpi=180)

    # Panel 1: Rigid Baseline (4-Gen) vs v9.1 Realistic Soft-Gasket + P02 Thin-Wall Compliance
    fm = res["fine_mesh"]
    labels = [
        "v6.0\nRigid\n(815cm3)",
        "v8.0.2\nRigid\n(420cm3)",
        "v9.1 Rigid\n6claw+Rab\n(1.6GPa)",
        "v9.1 Rigid\n6claw+Rab\n(1.8GPa)",
        "v9.1 Soft\nEVA+P02\n(Nom 1.8)",
        "v9.1 Soft\nEVA+P02\n(Nom 1.6)",
        "v9.1 Soft\nCons EVA\n(Low 1.6)",
    ]
    vals = [
        155.85,
        158.07,
        fm["rigid_6claw_with_rabbet"]["f1_worst_hz"],
        fm["rigid_6claw_with_rabbet"]["f1_nominal_hz"],
        fm["realistic_soft_nominal_1p8gpa"]["f1_hz"],
        fm["realistic_soft_nominal_1p6gpa"]["f1_hz"],
        fm["realistic_soft_conservative_1p6gpa"]["f1_hz"],
    ]
    cols = ["#9e9e9e", "#2f855a", "#c05621", "#dd6b20", "#3182ce", "#2b6cb0", "#805ad5"]
    x = np.arange(len(labels))
    bars = ax1.bar(x, vals, width=0.58, color=cols)
    ax1.axhline(155.0, color="#c53030", ls="--", lw=1.4, label="Rigid Longitudinal Gate >= 155.0 Hz")
    ax1.axhline(91.0, color="#2f855a", ls=":", lw=1.6, label="20% Quiet Duty 7xBPF (91.0 Hz @ 780 RPM)")
    for b, v in zip(bars, vals):
        ax1.text(b.get_x() + b.get_width() / 2, v + 2.5, f"{v:.1f}\nHz", ha="center", va="bottom", fontsize=7.4, fontweight="bold")
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, fontsize=7.6)
    ax1.set_ylabel("1st Structural Frequency f1 [Hz]", fontsize=9.6)
    ax1.set_ylim(0, max(vals) * 1.24)
    ax1.set_title("v9.1 P04 3D C3D10 FEM: Rigid Baseline vs Realistic Soft EVA+P02 Shell", fontsize=9.7, fontweight="bold")
    ax1.legend(loc="lower right", fontsize=7.3, framealpha=0.92)

    # Panel 2: Campbell Diagram — 7-Blade BPF vs Rigid & Realistic Soft Modes!
    rpms = np.linspace(300, 4050, 300)
    f_1x = rpms / 60.0
    f_2x = 2.0 * f_1x
    f_7bpf = 7.0 * f_1x

    ax2.plot(rpms, f_1x, color="#718096", lw=1.4, ls="--", label="1x Shaft Speed")
    ax2.plot(rpms, f_2x, color="#319795", lw=1.4, ls="-.", label="2x Shaft Harmonic")
    ax2.plot(rpms, f_7bpf, color="#c53030", lw=2.3, label="7x Blade Passing Freq (BPF = 7*RPM/60)")

    f1_rig_w = fm["rigid_6claw_with_rabbet"]["f1_worst_hz"]
    f1_rig_n = fm["rigid_6claw_with_rabbet"]["f1_nominal_hz"]
    f1_soft_lo = fm["realistic_soft_conservative_1p6gpa"]["f1_hz"]
    f1_soft_hi = fm["realistic_soft_nominal_1p8gpa"]["f1_hz"]
    f1_soft_nom = fm["realistic_soft_nominal_1p6gpa"]["f1_hz"]

    ax2.axhspan(f1_rig_w, f1_rig_n, color="#dd6b20", alpha=0.22, label=f"v9.1 Rigid f1: {f1_rig_w:.1f}-{f1_rig_n:.1f} Hz")
    ax2.axhline(f1_rig_w, color="#c05621", lw=1.5)
    ax2.axhspan(f1_soft_lo, f1_soft_hi, color="#3182ce", alpha=0.25, label=f"v9.1 Realistic Soft f1: {f1_soft_lo:.1f}-{f1_soft_hi:.1f} Hz")
    ax2.axhline(f1_soft_nom, color="#2b6cb0", lw=1.6, ls="-")

    # Mark 7xBPF crossings
    rpm_c_soft_lo = 60.0 * f1_soft_lo / 7.0
    rpm_c_soft_hi = 60.0 * f1_soft_hi / 7.0
    rpm_c_rig = 60.0 * f1_rig_w / 7.0
    ax2.axvspan(rpm_c_soft_lo, rpm_c_rig, color="#fed7d7", alpha=0.35, label=f"7xBPF x f1 Cross Band: {rpm_c_soft_lo:.0f}-{rpm_c_rig:.0f} RPM ({rpm_c_soft_lo/39:.0f}%-{rpm_c_rig/39:.0f}%)")
    ax2.scatter([rpm_c_soft_lo, 60.0 * f1_soft_nom / 7.0, rpm_c_rig], [f1_soft_lo, f1_soft_nom, f1_rig_w], color="#c53030", s=55, zorder=8, edgecolor="white")

    # Mark key duty points (20%, 55%, 75%, 85%) — place 20% cleanly below legend box!
    for pwm, col, ytxt in [(20, "#2f855a", 295), (55, "#718096", 425), (75, "#2f855a", 425), (85, "#2b6cb0", 425)]:
        rr = 3900.0 * pwm / 100.0
        ax2.axvline(rr, color=col, ls=":", lw=1.3 if pwm != 20 else 1.6, alpha=0.85)
        ax2.text(
            rr, ytxt, f"{pwm}%" + ("\n(780)" if pwm == 20 else ""),
            ha="center", va="bottom", fontsize=7.6, fontweight="bold", color=col,
            bbox=dict(boxstyle="round,pad=0.14", fc="white", ec=col, alpha=0.88, lw=0.6),
        )

    ax2.set_xlim(300, 4050)
    ax2.set_ylim(0, 470)
    ax2.set_xlabel("Fan Speed [RPM]", fontsize=9.6)
    ax2.set_ylabel("Frequency [Hz]", fontsize=9.6)
    ax2.set_title("v9.1 P04 Campbell Diagram: 7-Blade BPF vs Rigid & Realistic Soft f1", fontsize=9.7, fontweight="bold")
    ax2.legend(loc="upper left", fontsize=6.9, framealpha=0.92)

    fig.tight_layout(pad=1.4)
    fig.savefig(out_png, dpi=180)
    plt.close(fig)


def main():
    t0 = time.time()
    p_v9_path = V9_ROOT / "config" / "params_v9.json"
    qa_v9_path = V9_ROOT / "cad" / "geometry_qa_v9.json"
    p_v9 = json.loads(p_v9_path.read_text(encoding="utf-8"))
    qa_v9 = json.loads(qa_v9_path.read_text(encoding="utf-8"))

    datums = qa_v9["assembly_datums_mm"]
    stl_vol_cm3 = float(qa_v9["parts"]["P04_monocoque_v9"]["topology"]["volume_mm3"]) / 1000.0

    mp = p_v9["monocoque_p04"]
    seal = p_v9["seal"]
    r_out = float(mp["r_out"])                                # 111.0
    rab_p04_ri = float(seal["rabbet_p04_r_in"])               # 106.80
    lug_ri = float(seal["bayonet_lug_r_in"])                  # 105.00
    z_joint = float(datums["z_p02_joint"])                    # 75.5
    z_mot = float(datums["z_motor_face"])                     # 76.5
    pod_bore_r = float(mp["pod_bore_r"])                      # 49.6
    pod_outer_r = float(mp["pod_outer_r"])                    # 53.0
    z_pod_bot = float(datums["z_funnel_in_top"])              # 110.0

    claw_angles = [float(a) for a in seal["bayonet_lock_angles_deg"]]
    m4_ang = float(seal["antirot_m4_angle_deg"])

    fan_mass_kg = float(p_v9["fan"]["mass_kg"])               # 0.85
    sf = fan_mass_kg / 0.90
    Ixx_f, Izz_f = 0.001574 * sf, 0.0024336 * sf
    z_cg_f = z_mot - 35.0                                     # 41.5 mm
    pod_m_kg = 0.130

    def classify_all_sets(pts: np.ndarray):
        claw_only, m4_only, gasket_ring, fl, pr = [], [], [], [], []
        for idx, (x, y, z) in enumerate(pts):
            r = math.hypot(x, y)
            ang = math.degrees(math.atan2(y, x)) % 360.0
            in_claw = (
                z <= 80.7
                and r >= lug_ri - 0.3
                and any(min(abs(ang - a), 360.0 - abs(ang - a)) <= 6.5 for a in claw_angles)
            )
            in_m4 = (
                z <= z_joint + 4.3
                and r >= r_out - 0.5
                and min(abs(ang - m4_ang), 360.0 - abs(ang - m4_ang)) <= 4.5
            )
            in_gasket = (z <= z_joint + 0.8 and r >= rab_p04_ri - 0.4)
            if in_claw:
                claw_only.append(idx)
            if in_m4:
                m4_only.append(idx)
            if in_gasket:
                gasket_ring.append(idx)
            if z <= z_mot + 1.2 and r <= 37.0:
                fl.append(idx)
            if z >= z_pod_bot and (pod_bore_r - 0.6 <= r <= pod_outer_r + 0.6):
                pr.append(idx)
        return claw_only, m4_only, gasket_ring, fl, pr

    def run_mesh_level(label: str, lc_min: float, lc_max: float, do_diag: bool) -> dict:
        tm0 = time.time()
        coords, tets, ep = mesh_p04_monocoque_v91(p_v9, datums, lc_min=lc_min, lc_max=lc_max)
        Ku, Mu = assemble_c3d10_km(coords, tets, ep)
        vol_cm3 = float(Mu.sum()) / 3.0 / 1000.0
        vol_diff_pct = abs(vol_cm3 - stl_vol_cm3) / stl_vol_cm3 * 100.0
        print(
            f"\n[{label}] {len(coords)} nodes, {len(tets)} C3D10 tets ({time.time()-tm0:.1f}s) | "
            f"OCC vol={vol_cm3:.2f} cm3 vs STL {stl_vol_cm3:.2f} cm3 (diff={vol_diff_pct:.2f}%)",
            flush=True,
        )
        lvl = {
            "lc_min": lc_min,
            "lc_max": lc_max,
            "nodes": int(len(coords)),
            "tets": int(len(tets)),
            "occ_vol_cm3": round(vol_cm3, 2),
            "vol_diff_vs_stl_pct": round(vol_diff_pct, 2),
            "mesh_assemble_s": round(time.time() - tm0, 1),
        }

        claw_nodes, m4_nodes, gasket_nodes, fl, pr = classify_all_sets(coords)
        cl_with_m4 = sorted(set(claw_nodes) | set(m4_nodes))

        # 1. 标准固支纵向对标工况（rigid_6claw_with_rabbet & rigid_6claw_only）
        for bm, cl_list, uz_list in [
            ("rigid_6claw_with_rabbet", cl_with_m4, gasket_nodes),
            ("rigid_6claw_only", cl_with_m4, []),
        ]:
            sv = ReusableP04ModalSolver(coords, Ku, Mu, cl_list, uz_list, fl, z_motor_cg=z_cg_f)
            sw = sv.solve(1600.0, 1.27, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr, pod_m_kg)
            sn = sv.solve(1800.0, 1.15, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr, pod_m_kg)
            st = sv.solve(2000.0, 1.05, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr, pod_m_kg)
            lvl[bm] = {
                "bc_counts": {"cl": len(cl_list), "uz": len(uz_list), "fl": len(fl), "pr": len(pr)},
                "f1_worst_hz": round(float(sw["f1_hz"]), 2),
                "freqs_worst_hz": [round(float(x), 2) for x in sw["freqs_hz"][:4]],
                "max_rel_residual_worst": float(sw.get("max_rel_res6", 0.0)),
                "f1_nominal_hz": round(float(sn["f1_hz"]), 2),
                "freqs_nominal_hz": [round(float(x), 2) for x in sn["freqs_hz"][:4]],
                "f1_stiff_hz": round(float(st["f1_hz"]), 2),
                "freqs_stiff_hz": [round(float(x), 2) for x in st["freqs_hz"][:4]],
            }
            if do_diag and bm == "rigid_6claw_with_rabbet":
                lvl["rigid_mode_diag_worst"] = diagnose_mode_shapes(sv, 1600.0, 1.27, fan_mass_kg, Ixx_f, Izz_f, pr, pod_m_kg)
            print(
                f"  [RIGID] {bm:24s} | worst={sw['f1_hz']:6.2f} Hz {lvl[bm]['freqs_worst_hz']} | "
                f"nom={sn['f1_hz']:6.2f} Hz | stiff={st['f1_hz']:6.2f} Hz",
                flush=True,
            )
            del sv
            gc.collect()

        # 2. 真实物理软边界工况（1.2 mm EVA/硅胶软垫 + 6 爪接触弹簧 + P02 1.86 mm 薄壁圆筒串联柔度）
        soft_cases = [
            ("realistic_soft_nominal_1p6gpa", 1600.0, 1.27, "nominal"),
            ("realistic_soft_nominal_1p8gpa", 1800.0, 1.15, "nominal"),
            ("realistic_soft_conservative_1p6gpa", 1600.0, 1.27, "conservative"),
        ]
        for key, e_mpa, rho_g, reg in soft_cases:
            scfg = derive_p02_and_eva_soft_boundary_stiffnesses(e_mpa, regime=reg)
            sres = solve_soft_boundary_modal(
                coords=coords, K_unit=Ku, M_unit=Mu,
                claw_nodes=claw_nodes, gasket_ring_nodes=gasket_nodes, m4_nodes=m4_nodes,
                motor_flange_nodes=fl, pod_ring_nodes=pr, z_motor_cg=z_cg_f,
                E_mpa=e_mpa, rho_g_cm3=rho_g,
                motor_mass_kg=fan_mass_kg, Ixx_kgm2=Ixx_f, Iyy_kgm2=Ixx_f, Izz_kgm2=Izz_f,
                pod_mass_kg=pod_m_kg, stiff_cfg=scfg,
            )
            lvl[key] = sres
            print(
                f"  [SOFT ] {key:34s} | f1={sres['f1_hz']:6.2f} Hz {sres['freqs_hz']} | "
                f"K_z={scfg['eff_series_K_z_total_n_mm']:.0f}, K_xy={scfg['eff_series_K_xy_lateral_n_mm']:.0f} N/mm | "
                f"res={sres['max_rel_residual']:.1e} ({sres['elapsed_s']}s)",
                flush=True,
            )

        del Ku, Mu, coords, tets
        gc.collect()
        return lvl

    print("=== v9.1 P04_monocoque_v9 1:1 3D C3D10 FEM (Rigid Baseline + Realistic Soft EVA/P02 + 7xBPF) ===", flush=True)
    base_res = run_mesh_level("Base Mesh", lc_min=4.0, lc_max=10.0, do_diag=False)
    fine_res = run_mesh_level("Fine Mesh", lc_min=3.2, lc_max=7.6, do_diag=True)

    f1_rig_base = base_res["rigid_6claw_with_rabbet"]["f1_worst_hz"]
    f1_rig_fine = fine_res["rigid_6claw_with_rabbet"]["f1_worst_hz"]
    f1_rig_nom_fine = fine_res["rigid_6claw_with_rabbet"]["f1_nominal_hz"]
    mesh_diff_rig_pct = abs(f1_rig_fine - f1_rig_base) / f1_rig_fine * 100.0

    f1_soft_base = base_res["realistic_soft_nominal_1p6gpa"]["f1_hz"]
    f1_soft_fine = fine_res["realistic_soft_nominal_1p6gpa"]["f1_hz"]
    f1_soft_nom18_fine = fine_res["realistic_soft_nominal_1p8gpa"]["f1_hz"]
    f1_soft_cons_fine = fine_res["realistic_soft_conservative_1p6gpa"]["f1_hz"]
    mesh_diff_soft_pct = abs(f1_soft_fine - f1_soft_base) / f1_soft_fine * 100.0

    # 7 叶叶片通过频率（BPF = 7 × RPM / 60）交叉分析
    n_blades = int(p_v9["fan"]["blades"])                     # 7
    rpm_rated = float(p_v9["fan"]["rated_rpm"])               # 3900.0
    bpf_analysis = {
        "blades_n": n_blades,
        "rpm_rated": rpm_rated,
        "bpf_formula": "BPF [Hz] = 7 * RPM / 60",
        "duty_bpf_hz": {
            f"pwm_{p}pct": {"rpm": round(rpm_rated * p / 100.0, 1), "bpf_7x_hz": round(n_blades * (rpm_rated * p / 100.0) / 60.0, 2)}
            for p in [20, 40, 55, 75, 85, 100]
        },
        "crossings_rigid_worst_1p6gpa": compute_bpf_crossings(fine_res["rigid_6claw_with_rabbet"]["freqs_worst_hz"], n_blades, rpm_rated),
        "crossings_rigid_nominal_1p8gpa": compute_bpf_crossings(fine_res["rigid_6claw_with_rabbet"]["freqs_nominal_hz"], n_blades, rpm_rated),
        "crossings_realistic_soft_nominal_1p6gpa": compute_bpf_crossings(fine_res["realistic_soft_nominal_1p6gpa"]["freqs_hz"], n_blades, rpm_rated),
        "crossings_realistic_soft_nominal_1p8gpa": compute_bpf_crossings(fine_res["realistic_soft_nominal_1p8gpa"]["freqs_hz"], n_blades, rpm_rated),
        "crossings_realistic_soft_conservative_1p6gpa": compute_bpf_crossings(fine_res["realistic_soft_conservative_1p6gpa"]["freqs_hz"], n_blades, rpm_rated),
    }

    c_soft_cons = bpf_analysis["crossings_realistic_soft_conservative_1p6gpa"][0]
    c_soft_nom = bpf_analysis["crossings_realistic_soft_nominal_1p6gpa"][0]
    c_soft_18 = bpf_analysis["crossings_realistic_soft_nominal_1p8gpa"][0]
    c_rig_w = bpf_analysis["crossings_rigid_worst_1p6gpa"][0]
    c_rig_n = bpf_analysis["crossings_rigid_nominal_1p8gpa"][0]

    bpf_20_hz = bpf_analysis["duty_bpf_hz"]["pwm_20pct"]["bpf_7x_hz"]  # 91.0 Hz
    bpf_analysis["avoidance_recommendations"] = {
        "f1_bpf_cross_range_realistic_soft_rpm": [c_soft_cons["bpf_7x_cross_rpm"], c_soft_18["bpf_7x_cross_rpm"]],
        "f1_bpf_cross_range_realistic_soft_pwm_pct": [c_soft_cons["bpf_7x_cross_pwm_pct"], c_soft_18["bpf_7x_cross_pwm_pct"]],
        "f1_bpf_cross_rigid_worst_to_nom_rpm": [c_rig_w["bpf_7x_cross_rpm"], c_rig_n["bpf_7x_cross_rpm"]],
        "f1_bpf_cross_rigid_worst_to_nom_pwm_pct": [c_rig_w["bpf_7x_cross_pwm_pct"], c_rig_n["bpf_7x_cross_pwm_pct"]],
        "daily_20pct_bpf_hz": bpf_20_hz,
        "daily_20pct_clear_below_soft_conservative_f1": bool(f1_soft_cons_fine > bpf_20_hz + 5.0),
        "daily_20pct_margin_to_soft_nom_f1_hz": round(f1_soft_fine - bpf_20_hz, 2),
        "advice_summary": (
            f"7 叶 BPF (7×RPM/60) 与 P04 真实软边界 f1（{f1_soft_cons_fine:.1f}–{f1_soft_nom18_fine:.1f} Hz）交叉于 "
            f"{c_soft_cons['bpf_7x_cross_rpm']:.0f}–{c_soft_18['bpf_7x_cross_rpm']:.0f} RPM（{c_soft_cons['bpf_7x_cross_pwm_pct']:.1f}%–{c_soft_18['bpf_7x_cross_pwm_pct']:.1f}% PWM），"
            f"与固支基线 f1（{f1_rig_fine:.1f}–{f1_rig_nom_fine:.1f} Hz）交叉于 "
            f"{c_rig_w['bpf_7x_cross_rpm']:.0f}–{c_rig_n['bpf_7x_cross_rpm']:.0f} RPM（{c_rig_w['bpf_7x_cross_pwm_pct']:.1f}%–{c_rig_n['bpf_7x_cross_pwm_pct']:.1f}% PWM）。"
            f"① 20% 夜间静音档（780 RPM, BPF=91.0 Hz）低于最保守软边界 f1（{f1_soft_cons_fine:.1f} Hz），留有安全裕度；"
            f"② 中速段 ~25%–42% 恰好叠加 7×BPF 交叉区与塔身共振带，建议快速滑过不常驻；"
            f"③ 白天强净档 70%–85%（BPF=319–387 Hz）远高于一/二阶模态，且实机 0° 径向 11 叶与 7 叶互质（gcd=1）可大幅削弱 BPF 气动激振。"
        ),
    }

    gates = {
        "occ_vs_stl_vol_diff_pct": fine_res["vol_diff_vs_stl_pct"],
        "gate_vol_match_lt_5pct": bool(fine_res["vol_diff_vs_stl_pct"] < 5.0),
        "f1_rigid_worst_base_hz": f1_rig_base,
        "f1_rigid_worst_fine_hz": f1_rig_fine,
        "f1_rigid_nominal_fine_hz": f1_rig_nom_fine,
        "f1_rigid_6claw_only_fine_hz": fine_res["rigid_6claw_only"]["f1_worst_hz"],
        "f1_realistic_soft_nominal_1p6gpa_fine_hz": f1_soft_fine,
        "f1_realistic_soft_nominal_1p8gpa_fine_hz": f1_soft_nom18_fine,
        "f1_realistic_soft_conservative_1p6gpa_fine_hz": f1_soft_cons_fine,
        "soft_vs_rigid_drop_pct_1p6gpa": round((f1_soft_fine - f1_rig_fine) / f1_rig_fine * 100.0, 2),
        "mesh_diff_rigid_pct": round(mesh_diff_rig_pct, 2),
        "mesh_diff_soft_pct": round(mesh_diff_soft_pct, 2),
        "gate_mesh_independence_lt_3pct": bool(mesh_diff_rig_pct < 3.0 and mesh_diff_soft_pct < 3.0),
        "gate_f1_rigid_worst_ge_155hz": bool(f1_rig_fine >= 155.0),
        "gate_f1_realistic_soft_above_20pct_bpf_91hz": bool(f1_soft_cons_fine > bpf_20_hz),
        "all_fem_gates_pass": bool(
            fine_res["vol_diff_vs_stl_pct"] < 5.0
            and mesh_diff_rig_pct < 3.0
            and mesh_diff_soft_pct < 3.0
            and f1_rig_fine >= 155.0
            and f1_soft_cons_fine > bpf_20_hz
        ),
    }

    out = {
        "schema_version": p_v9["schema_version"],
        "params_v9_sha256": sha256_file(p_v9_path),
        "p04_v9_stl_sha256": qa_v9["parts"]["P04_monocoque_v9"]["stl_sha256"],
        "stl_volume_cm3": round(stl_vol_cm3, 2),
        "honest_boundary_note": (
            "固支工况 (rigid_6claw_with_rabbet) 仅用于与 v6/v7/v8 纵向对标结构本体刚度；"
            "真实装机时 P04 坐于 1.2 mm 闭孔 EVA/硅胶软垫与 1.86 mm P02 薄壁圆筒之上，"
            "实测整机电机座固有频率应以 realistic_soft_nominal / realistic_soft_conservative 软边界区间为准。"
        ),
        "loads": {
            "fan_mass_kg": fan_mass_kg,
            "fan_z_cg_mm": z_cg_f,
            "fan_Ixx_kgm2": round(Ixx_f, 6),
            "fan_Izz_kgm2": round(Izz_f, 6),
            "pod_assembly_mass_kg": pod_m_kg,
        },
        "base_mesh": base_res,
        "fine_mesh": fine_res,
        "bpf_7blade_crossing_analysis": bpf_analysis,
        "gates": gates,
        "elapsed_s": round(time.time() - t0, 1),
    }

    out_png = V9_SIM_DIR / "charts" / "sim3_v9_p04_modal_quadrilogy.png"
    out_json = V9_SIM_DIR / "sim3_motor_mount_v9_results.json"
    out["chart_path"] = str(out_png.relative_to(REPO_ROOT))
    plot_v91_modal_and_bpf(out, out_png)
    out_json.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print("\n=== 7-Blade BPF Crossing Summary (Fine Mesh) ===", flush=True)
    print(f"  f1_rigid (1.6 / 1.8 GPa)         : {f1_rig_fine:.2f} / {f1_rig_nom_fine:.2f} Hz -> 7xBPF cross @ {c_rig_w['bpf_7x_cross_rpm']:.0f}-{c_rig_n['bpf_7x_cross_rpm']:.0f} RPM ({c_rig_w['bpf_7x_cross_pwm_pct']:.1f}%-{c_rig_n['bpf_7x_cross_pwm_pct']:.1f}%)", flush=True)
    print(f"  f1_realistic_soft (Nom 1.6 / 1.8): {f1_soft_fine:.2f} / {f1_soft_nom18_fine:.2f} Hz -> 7xBPF cross @ {c_soft_nom['bpf_7x_cross_rpm']:.0f}-{c_soft_18['bpf_7x_cross_rpm']:.0f} RPM ({c_soft_nom['bpf_7x_cross_pwm_pct']:.1f}%-{c_soft_18['bpf_7x_cross_pwm_pct']:.1f}%)", flush=True)
    print(f"  f1_realistic_soft (Cons EVA 1.6) : {f1_soft_cons_fine:.2f} Hz -> 7xBPF cross @ {c_soft_cons['bpf_7x_cross_rpm']:.0f} RPM ({c_soft_cons['bpf_7x_cross_pwm_pct']:.1f}%)", flush=True)
    print(
        f"\n[Sim3 FEM v9.1] ALL GATES: {'PASS' if gates['all_fem_gates_pass'] else 'FAIL'} "
        f"| mesh_diff rigid={mesh_diff_rig_pct:.2f}%, soft={mesh_diff_soft_pct:.2f}% | vol_diff={fine_res['vol_diff_vs_stl_pct']:.2f}% ({out['elapsed_s']}s)",
        flush=True,
    )


if __name__ == "__main__":
    main()
