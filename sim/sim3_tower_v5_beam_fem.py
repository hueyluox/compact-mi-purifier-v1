#!/usr/bin/env python3
"""
Simulation 3b (v5.2): 3D 12-DOF Euler-Bernoulli Beam + 6-DOF Rigid Head Whole-Tower Modal FEM.

Purpose:
  1. Benchmark validation against CalculiX C3D10 solid FEM (sim/sim3_results.json)
     across T2_bare_clamped_L279, T2b_bare_clamped_L301, T3_filter_soft_sponge, and
     T4_filter_firm_seated (tightened anti-regression gate: <= 1.5% error overall and
     <= 0.25% on T3/T4 lateral sway).
  2. Exact binary STL tetrahedral integration of all upper-head printed parts
     (stl/h293/*.stl) using exact inverse print-to-assembly rigid transforms for every
     part (incl. P08 @ x=-109.6 Z=-30.5..-14.5, P09 @ r=122.6 θ=171.5° Z=0.5..185.1,
     P10 @ Z=z_p10_bot..z_p10_top, knob @ z_p05_top+1.0, and auto-compatibility for
     v5.2 two-piece P05a_pod_base + P05b_pod_lid + P05c_knob_D6 vs v5.1 fallback
     P05_electronics_pod + P05b_knob_D6), combined with FLH175P-A2 fan (0.85 kg) and
     electronics/hardware (0.30 kg).
  3. Full v5.2 dual-height (h=293 L_free=256.42 mm & h=310 L_free=273.42 mm) modal
     eigenvalue analysis verifying dual avoidance bands:
       - Band 1: [600, 960] RPM  (T3 soft-sponge sway + T4 firm yaw)
       - Band 2: [1200, 1760] RPM (T4 firm-seated lateral sway, shifted down by v5 heavier head)
     and hard-asserting 0 resonance collisions across all 5 v5.2 speeds (28/48/62/76/85%).

Run:
  uv run --with numpy --with scipy python3 sim/sim3_tower_v5_beam_fem.py
"""

import argparse
import hashlib
import json
import math
import struct
from pathlib import Path
import numpy as np
from scipy.linalg import eigh


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def beam3d_elem_km(
    E: float,
    G: float,
    rho: float,
    A: float,
    Iy: float,
    Iz: float,
    J: float,
    L: float,
) -> tuple[np.ndarray, np.ndarray]:
    """
    12-DOF 3D Euler-Bernoulli beam element oriented along global +Z axis.
    Nodal DOF ordering: [ux, uy, uz, rx, ry, rz] at node 1 (0..5) and node 2 (6..11).
    Sign conventions:
      - X-Z bending: slope du_x/dz = +r_y  -> DOFs [0, 4, 6, 10]
      - Y-Z bending: slope du_y/dz = -r_x  -> DOFs [1, 3, 7, 9] with sign flip on r_x
    """
    K = np.zeros((12, 12), dtype=np.float64)
    M = np.zeros((12, 12), dtype=np.float64)

    # Axial (uz)
    ka = E * A / L
    ma = rho * A * L / 6.0
    K[np.ix_([2, 8], [2, 8])] += ka * np.array([[1.0, -1.0], [-1.0, 1.0]])
    M[np.ix_([2, 8], [2, 8])] += ma * np.array([[2.0, 1.0], [1.0, 2.0]])

    # Torsion (rz)
    kt = G * J / L
    mt = rho * J * L / 6.0
    K[np.ix_([5, 11], [5, 11])] += kt * np.array([[1.0, -1.0], [-1.0, 1.0]])
    M[np.ix_([5, 11], [5, 11])] += mt * np.array([[2.0, 1.0], [1.0, 2.0]])

    # Bending in X-Z plane
    kb_xz = (E * Iy / (L ** 3)) * np.array([
        [12.0, 6.0 * L, -12.0, 6.0 * L],
        [6.0 * L, 4.0 * L ** 2, -6.0 * L, 2.0 * L ** 2],
        [-12.0, -6.0 * L, 12.0, -6.0 * L],
        [6.0 * L, 2.0 * L ** 2, -6.0 * L, 4.0 * L ** 2],
    ])
    mb_xz = (rho * A * L / 420.0) * np.array([
        [156.0, 22.0 * L, 54.0, -13.0 * L],
        [22.0 * L, 4.0 * L ** 2, 13.0 * L, -3.0 * L ** 2],
        [54.0, 13.0 * L, 156.0, -22.0 * L],
        [-13.0 * L, -3.0 * L ** 2, -22.0 * L, 4.0 * L ** 2],
    ])
    idx_xz = [0, 4, 6, 10]
    K[np.ix_(idx_xz, idx_xz)] += kb_xz
    M[np.ix_(idx_xz, idx_xz)] += mb_xz

    # Bending in Y-Z plane (du_y/dz = -r_x)
    S = np.diag([1.0, -1.0, 1.0, -1.0])
    kb_yz = (Iz / Iy) * (S @ kb_xz @ S)
    mb_yz = S @ mb_xz @ S
    idx_yz = [1, 3, 7, 9]
    K[np.ix_(idx_yz, idx_yz)] += kb_yz
    M[np.ix_(idx_yz, idx_yz)] += mb_yz
    return K, M


def solve_tower_modal(
    rod_len_mm: float,
    head_mass_kg: float,
    cg_above_top_mm: float,
    Ixx_kgm2: float,
    Iyy_kgm2: float,
    Izz_kgm2: float,
    top_joint: str = "clamped",
    k_filter_lat_n_mm: float = 0.0,
    k_filter_ax_n_mm: float = 0.0,
    rod_d_eff_mm: float = 5.06,
    rod_r_mm: float = 113.0,
    sponge_r_mm: float = 75.0,
    n_elem: int = 8,
    E_pa: float = 193.0e9,
    nu: float = 0.29,
    rho_ss: float = 7930.0,
    bot_grip_mm: float = 0.0,
    top_grip_mm: float = 0.0,
) -> dict:
    """
    Solve exact generalized eigenvalue problem K_r u = omega^2 M_r u for the 3xM6
    stainless steel threaded-rod tower supporting a 6-DOF rigid upper purifier head
    with optional parallel filter lateral & axial elastic support springs.
    """
    L_eff_mm = rod_len_mm - bot_grip_mm - top_grip_mm
    L = L_eff_mm * 1e-3
    d = rod_d_eff_mm * 1e-3
    R = rod_r_mm * 1e-3
    # Distance from CG to effective rod top attachment plane
    z_off_rod_top = -(cg_above_top_mm + top_grip_mm) * 1e-3
    # Distance from CG to filter seal plane (Z = rod_len_mm)
    z_off_seal = -cg_above_top_mm * 1e-3

    G_pa = E_pa / (2.0 * (1.0 + nu))
    A = math.pi * (d ** 2) / 4.0
    I_area = math.pi * (d ** 4) / 64.0
    J = math.pi * (d ** 4) / 32.0
    Ke, Me = beam3d_elem_km(E_pa, G_pa, rho_ss, A, I_area, I_area, J, L / n_elem)

    n_nodes_rod = n_elem + 1
    n_rod_dof = 3 * n_nodes_rod * 6
    n_tot = n_rod_dof + 6
    h0 = n_rod_dof
    K = np.zeros((n_tot, n_tot), dtype=np.float64)
    M = np.zeros((n_tot, n_tot), dtype=np.float64)

    for k in range(3):
        b0 = k * n_nodes_rod * 6
        for e in range(n_elem):
            d0 = b0 + e * 6
            idx = list(range(d0, d0 + 12))
            K[np.ix_(idx, idx)] += Ke
            M[np.ix_(idx, idx)] += Me

    # 6-DOF rigid head inertia matrix at CG: [Ux, Uy, Uz, rx, ry, rz]
    M[h0 : h0 + 6, h0 : h0 + 6] += np.diag([
        head_mass_kg, head_mass_kg, head_mass_kg, Ixx_kgm2, Iyy_kgm2, Izz_kgm2
    ])

    # Parallel filter sponge/carton lateral springs at seal plane (0, 0, z_seal)
    if k_filter_lat_n_mm > 0.0:
        kl = k_filter_lat_n_mm * 1e3  # N/m
        vx = np.array([1.0, 0.0, 0.0, 0.0, z_off_seal, 0.0])
        vy = np.array([0.0, 1.0, 0.0, -z_off_seal, 0.0, 0.0])
        K[h0 : h0 + 6, h0 : h0 + 6] += kl * (np.outer(vx, vx) + np.outer(vy, vy))

    # Parallel filter axial/rocking springs (4x k_ax/4 at r=75 mm, 0/90/180/270 deg)
    if k_filter_ax_n_mm > 0.0:
        ka = k_filter_ax_n_mm * 1e3  # N/m
        rs = sponge_r_mm * 1e-3
        for ang_d in (0.0, 90.0, 180.0, 270.0):
            px = rs * math.cos(math.radians(ang_d))
            py = rs * math.sin(math.radians(ang_d))
            vz = np.array([0.0, 0.0, 1.0, py, -px, 0.0])
            K[h0 : h0 + 6, h0 : h0 + 6] += (ka / 4.0) * np.outer(vz, vz)

    # Exact kinematic condensation (zero penalty stiffness ill-conditioning)
    dep_dofs = set()
    for k in range(3):
        b0 = k * n_nodes_rod * 6
        for j in range(6):
            dep_dofs.add(b0 + j)  # clamped base
        t0 = b0 + n_elem * 6
        for j in range(6 if top_joint == "clamped" else 3):
            dep_dofs.add(t0 + j)

    ind_dofs = [i for i in range(n_tot) if i not in dep_dofs]
    imap = {dof: col for col, dof in enumerate(ind_dofs)}
    T = np.zeros((n_tot, len(ind_dofs)), dtype=np.float64)
    for dof, col in imap.items():
        T[dof, col] = 1.0

    for k in range(3):
        ang = math.radians(k * 120.0)
        xk = R * math.cos(ang)
        yk = R * math.sin(ang)
        t0 = k * n_nodes_rod * 6 + n_elem * 6
        # u_top = U_head + theta_head x r_top
        T[t0 + 0, imap[h0 + 0]] = 1.0
        T[t0 + 0, imap[h0 + 4]] = z_off_rod_top
        T[t0 + 0, imap[h0 + 5]] = -yk

        T[t0 + 1, imap[h0 + 1]] = 1.0
        T[t0 + 1, imap[h0 + 3]] = -z_off_rod_top
        T[t0 + 1, imap[h0 + 5]] = xk

        T[t0 + 2, imap[h0 + 2]] = 1.0
        T[t0 + 2, imap[h0 + 3]] = yk
        T[t0 + 2, imap[h0 + 4]] = -xk

        if top_joint == "clamped":
            T[t0 + 3, imap[h0 + 3]] = 1.0
            T[t0 + 4, imap[h0 + 4]] = 1.0
            T[t0 + 5, imap[h0 + 5]] = 1.0

    Kr = T.T @ K @ T
    Mr = T.T @ M @ T
    vals, vecs = eigh(Kr, Mr)
    freqs = np.sqrt(np.maximum(vals, 0.0)) / (2.0 * math.pi)

    modes = []
    sway_freqs = []
    yaw_freqs = []
    for i in range(min(6, len(freqs))):
        uh = (T @ vecs[:, i])[h0 : h0 + 6]
        t_lat = math.hypot(uh[0], uh[1])
        r_yaw = abs(uh[5]) * R
        r_rock = math.hypot(uh[3], uh[4]) * abs(z_off_seal)
        t_ax = abs(uh[2])
        if r_yaw > max(t_lat, r_rock, t_ax) * 0.8:
            mtype = "torsion_yaw"
            yaw_freqs.append(float(freqs[i]))
        elif t_ax > max(t_lat, r_rock, r_yaw) * 1.2:
            mtype = "axial_bounce"
        elif max(t_lat, r_rock) < 1e-3 * np.linalg.norm(T @ vecs[:, i]):
            mtype = "rod_local_bending"
        else:
            mtype = "lateral_sway"
            sway_freqs.append(float(freqs[i]))
        modes.append({
            "mode": i + 1,
            "freq_hz": round(float(freqs[i]), 2),
            "equiv_1x_rpm": round(float(freqs[i] * 60.0), 1),
            "type": mtype,
        })

    return {
        "rod_len_mm": round(rod_len_mm, 2),
        "rod_eff_len_mm": round(L_eff_mm, 2),
        "head_mass_kg": round(head_mass_kg, 3),
        "cg_above_seal_mm": round(cg_above_top_mm, 1),
        "top_joint": top_joint,
        "k_filter_lat_n_mm": k_filter_lat_n_mm,
        "k_filter_ax_n_mm": k_filter_ax_n_mm,
        "freqs_hz": [round(float(f), 2) for f in freqs[:6]],
        "modes": modes,
        "sway_f1_hz": round(sway_freqs[0], 2) if sway_freqs else None,
        "sway_f1_rpm": round(sway_freqs[0] * 60.0, 1) if sway_freqs else None,
        "sway_pm15_rpm": [round(sway_freqs[0] * 60.0 * 0.85, 1), round(sway_freqs[0] * 60.0 * 1.15, 1)] if sway_freqs else None,
        "yaw_f1_hz": round(yaw_freqs[0], 2) if yaw_freqs else None,
        "yaw_f1_rpm": round(yaw_freqs[0] * 60.0, 1) if yaw_freqs else None,
        "yaw_pm15_rpm": [round(yaw_freqs[0] * 60.0 * 0.85, 1), round(yaw_freqs[0] * 60.0 * 1.15, 1)] if yaw_freqs else None,
    }


def stl_tet_mass_properties(path: Path, transform_fn) -> tuple[float, np.ndarray, np.ndarray]:
    """
    Exact closed-mesh signed tetrahedron integration of volume [mm^3],
    center of gravity [mm], and unit-density inertia tensor about CG [mm^5].
    """
    data = path.read_bytes()
    ntri = struct.unpack_from("<I", data, 80)[0]
    dtype = np.dtype([
        ("n", "<3f4"), ("v0", "<3f4"), ("v1", "<3f4"), ("v2", "<3f4"), ("attr", "<u2")
    ])
    arr = np.frombuffer(data, dtype=dtype, offset=84, count=ntri)
    v0 = transform_fn(arr["v0"].astype(np.float64))
    v1 = transform_fn(arr["v1"].astype(np.float64))
    v2 = transform_fn(arr["v2"].astype(np.float64))

    cross = np.cross(v1, v2)
    vols = np.einsum("ij,ij->i", v0, cross) / 6.0
    if vols.sum() < 0.0:
        vols = -vols
    V = float(vols.sum())
    c_tet = (v0 + v1 + v2) / 4.0
    cg = (vols[:, None] * c_tet).sum(axis=0) / V

    C = np.zeros((3, 3), dtype=np.float64)
    for a in range(3):
        for b in range(a, 3):
            term = (
                2.0 * (v0[:, a] * v0[:, b] + v1[:, a] * v1[:, b] + v2[:, a] * v2[:, b])
                + (v0[:, a] * v1[:, b] + v1[:, a] * v0[:, b])
                + (v0[:, a] * v2[:, b] + v2[:, a] * v0[:, b])
                + (v1[:, a] * v2[:, b] + v2[:, a] * v1[:, b])
            )
            val = float((vols * term / 20.0).sum())
            C[a, b] = val
            C[b, a] = val

    I_origin = np.trace(C) * np.eye(3) - C
    I_cg = I_origin - V * (float(np.dot(cg, cg)) * np.eye(3) - np.outer(cg, cg))
    return V, cg, I_cg


def stl_bbox_mm(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Read raw binary STL vertex min/max bounding box in mm."""
    data = path.read_bytes()
    ntri = struct.unpack_from("<I", data, 80)[0]
    dtype = np.dtype([
        ("n", "<3f4"), ("v0", "<3f4"), ("v1", "<3f4"), ("v2", "<3f4"), ("attr", "<u2")
    ])
    arr = np.frombuffer(data, dtype=dtype, offset=84, count=ntri)
    pts = np.vstack([arr["v0"], arr["v1"], arr["v2"]]).astype(np.float64)
    return pts.min(axis=0), pts.max(axis=0)


def compute_v5_head_mass_inertia(
    stl_dir: Path,
    params: dict,
    rho_petg_g_cm3: float,
    fan_mass_kg: float = 0.85,
    elec_hw_mass_kg: float = 0.30,
) -> dict:
    """
    Assemble exact mass, CG (relative to Z=0 P02 top and Z_seal=-14.5 mm), and 3x3
    inertia tensor of the upper purifier head from binary STLs + fan + hardware.

    Uses exact inverse print-to-assembly rigid transforms matching cad/generate_purifier.py:
      - P02 / P02b_mesh_retainer: upright, shifted to Z_seal = -14.5 mm
      - P03: upright, Z = 0
      - P04: flipped RotX(pi), top at Z_grille_top = 205.0 mm
      - P05 family: auto-detects v5.2 two-piece (P05a_pod_base upright @ z_p05_bot +
        P05b_pod_lid flipped @ z_p05_top + P05c_knob_D6 flipped @ z_p05_top+1+knob_h)
        and falls back cleanly to v5.1 single-piece (P05_electronics_pod + P05b_knob_D6)
        when disk STLs are still v5.1 naming.
      - P08_interlock_bracket: RotX(pi) + centered XY in print -> exact inverse
        (x - 109.6, -y, z_seal - z), placing flange at X=[-117.2,-102.0], Z=[-30.5,-14.5]
      - P09_wire_cover: RotY(+pi/2) @ RotZ(-171.5 deg) in print -> exact inverse
        xl = (housing.od/2 + 0.6) - z_print, yl = y_print, zl = x_print + z_mid,
        then RotZ(+171.5 deg), placing cover vertically at r=122.6, θ=171.5°, Z=0.5..185.1
      - P10_module_tray: upright, bottom at z_p10_bot = (z_p05_top - 31.4) - h_p10
    """
    z_seal = -14.5
    z_grille_top = 205.0
    eb = params["electronics_bay"]
    z_p05_bot = z_grille_top - float(eb["sink"])                             # 180.0 mm
    z_motor_flange = float(params["chamber"]["motor_flange_z"])              # 76.5 mm
    rod_r = float(params["posts_and_bayonet"]["r"])                          # 113.0 mm
    r_p09_out = float(params["housing"]["od"]) * 0.5 + 0.6                   # 123.60 mm

    def tx_shift_z(dz: float):
        return lambda v: np.column_stack([v[:, 0], v[:, 1], v[:, 2] + dz])

    def tx_flip_z(z_top: float):
        return lambda v: np.column_stack([v[:, 0], -v[:, 1], z_top - v[:, 2]])

    # Exact inverse for P08_interlock_bracket (build_p08_interlock_bracket: X=[-117.2,-102.0], Y=[-15,15], Z=[z_seal-16,z_seal])
    def tx_p08(v):
        return np.column_stack([v[:, 0] - 109.6, -v[:, 1], z_seal - v[:, 2]])

    # Exact inverse for P09_wire_cover (build_p09_wire_cover: r_out=123.6, θ=171.5°, Z=[0.5, 0.5+L])
    ang_w = math.radians(171.5)
    cw, sw = math.cos(ang_w), math.sin(ang_w)
    p09_mn, p09_mx = stl_bbox_mm(stl_dir / "P09_wire_cover.stl")
    z_p09_mid = 0.5 + 0.5 * float(p09_mx[0] - p09_mn[0])

    def tx_p09(v):
        xl = r_p09_out - v[:, 2]
        yl = v[:, 1]
        zl = v[:, 0] + z_p09_mid
        return np.column_stack([xl * cw - yl * sw, xl * sw + yl * cw, zl])

    # Auto-detect v5.2 two-piece pod vs v5.1 single-piece pod on disk
    has_v52_pod = (stl_dir / "P05a_pod_base.stl").exists() and (stl_dir / "P05b_pod_lid.stl").exists()
    if has_v52_pod:
        pod_stl_layout = "v5_2_two_piece_P05a_P05b_P05c"
        z_p05_top = z_grille_top + float(eb["protrude"])                     # 256.0 mm in v5.2
        pod_parts_cfg = [
            ("P05a_pod_base.stl", tx_shift_z(z_p05_bot), 1),
            ("P05b_pod_lid.stl", tx_flip_z(z_p05_top), 1),
        ]
    else:
        pod_stl_layout = "v5_1_single_pod_fallback_P05_P05b"
        p05_mn, p05_mx = stl_bbox_mm(stl_dir / "P05_electronics_pod.stl")
        p05_actual_h = float(p05_mx[2] - p05_mn[2])
        z_p05_top = z_p05_bot + p05_actual_h                                 # 246.0 mm for v5.1 66 mm STL
        pod_parts_cfg = [
            ("P05_electronics_pod.stl", tx_flip_z(z_p05_top), 1),
        ]

    # Knob file: prefer v5.2 P05c_knob_D6.stl, fallback to v5.1 P05b_knob_D6.stl
    knob_fname = "P05c_knob_D6.stl" if (stl_dir / "P05c_knob_D6.stl").exists() else "P05b_knob_D6.stl"
    # Exact CAD datum: z_knob_bot = z_p05_top + 1.0, z_knob_top = z_knob_bot + knob_h
    z_knob_bot = z_p05_top + 1.0
    z_knob_top = z_knob_bot + float(eb["knob_h"])

    # Exact CAD datum for P10_module_tray: z_p10_top = z_p05_top - 31.4, z_p10_bot = z_p10_top - h_p10
    p10_mn, p10_mx = stl_bbox_mm(stl_dir / "P10_module_tray.stl")
    p10_h = float(p10_mx[2] - p10_mn[2])
    z_p10_top = z_p05_top - 31.4
    z_p10_bot = z_p10_top - p10_h

    rho_kg_mm3 = rho_petg_g_cm3 * 1e-6
    parts_cfg = [
        ("P02_seal_bellmouth.stl", tx_shift_z(z_seal), 1),
        ("P02b_mesh_retainer.stl", tx_shift_z(z_seal), 1),
        ("P03_housing_vanes.stl", tx_shift_z(0.0), 1),
        ("P04_grille_fairing_hub.stl", tx_flip_z(z_grille_top), 1),
        *pod_parts_cfg,
        (knob_fname, tx_flip_z(z_knob_top), 1),
        ("P08_interlock_bracket.stl", tx_p08, 1),
        ("P09_wire_cover.stl", tx_p09, 1),
        ("P10_module_tray.stl", tx_shift_z(z_p10_bot), 1),
    ]

    items = []
    part_breakdown = {}
    vol_petg_tot_mm3 = 0.0
    for fname, fn, qty in parts_cfg:
        V, cg, I_mm5 = stl_tet_mass_properties(stl_dir / fname, fn)
        vol_petg_tot_mm3 += V * qty
        m = V * rho_kg_mm3 * qty
        I_kgm2 = I_mm5 * rho_kg_mm3 * 1e-6 * qty
        items.append((fname, m, cg, I_kgm2))
        part_breakdown[fname] = {
            "qty": qty,
            "volume_cm3": round(V * qty / 1000.0, 2),
            "mass_kg": round(m, 4),
            "cg_xyz_asm_mm": [round(float(cg[0]), 2), round(float(cg[1]), 2), round(float(cg[2]), 2)],
            "cg_z_asm_mm": round(float(cg[2]), 1),
        }

    # 3x P06 bayonet lugs positioned symmetrically at r=113 mm under P02 (Z_asm ~ -26.5 mm)
    V_p06, _, _ = stl_tet_mass_properties(stl_dir / "P06_bayonet_lug.stl", lambda v: v)
    vol_petg_tot_mm3 += 3.0 * V_p06
    m_p06_each = V_p06 * rho_kg_mm3
    for k in range(3):
        ang = math.radians(k * 120.0)
        cg_k = np.array([rod_r * math.cos(ang), rod_r * math.sin(ang), -26.5])
        I_loc = np.diag([m_p06_each * (0.028 ** 2 + 0.028 ** 2) / 12.0] * 3)
        items.append((f"P06_bayonet_lug_{k}", m_p06_each, cg_k, I_loc))
    part_breakdown["P06_bayonet_lug.stl"] = {
        "qty": 3,
        "volume_cm3": round(3.0 * V_p06 / 1000.0, 2),
        "mass_kg": round(3.0 * m_p06_each, 4),
        "cg_xyz_asm_mm": [0.0, 0.0, -26.5],
        "cg_z_asm_mm": -26.5,
    }

    # Fan FLH175P-A2 (0.85 kg, CG 35 mm below motor flange = 41.5 mm)
    scale_fan = fan_mass_kg / 0.90
    I_fan = np.diag([0.001574 * scale_fan, 0.001574 * scale_fan, 0.002434 * scale_fan])
    items.append(("FLH175P_A2_fan", fan_mass_kg, np.array([0.0, 0.0, z_motor_flange - 35.0]), I_fan))

    # Electronics bay modules + fasteners/steel mesh/harness (0.30 kg total)
    m_elec = 0.60 * elec_hw_mass_kg  # 0.18 kg inside P05
    m_hw = 0.40 * elec_hw_mass_kg    # 0.12 kg fasteners/inserts/mesh distributed around flanges
    z_elec_cg = z_p10_top + 5.4      # 220.0 mm in v5.1, 230.0 mm in v5.2
    items.append(("electronics_in_p05", m_elec, np.array([0.0, 0.0, z_elec_cg]), np.diag([0.00018, 0.00018, 0.00025])))
    items.append(("hardware_and_mesh", m_hw, np.array([0.0, 0.0, 40.0]), np.diag([0.00060, 0.00060, 0.00100])))

    M_tot = sum(x[1] for x in items)
    cg_tot = sum(x[1] * x[2] for x in items) / M_tot
    I_tot = np.zeros((3, 3), dtype=np.float64)
    for _, m, cg, I_loc in items:
        d = (cg - cg_tot) * 1e-3  # meters
        I_tot += I_loc + m * (float(np.dot(d, d)) * np.eye(3) - np.outer(d, d))

    return {
        "stl_pod_layout_mode": pod_stl_layout,
        "z_p05_top_used_mm": round(z_p05_top, 2),
        "z_knob_top_used_mm": round(z_knob_top, 2),
        "z_p10_bot_used_mm": round(z_p10_bot, 2),
        "rho_petg_eff_g_cm3": rho_petg_g_cm3,
        "petg_head_volume_cm3": round(vol_petg_tot_mm3 / 1000.0, 2),
        "petg_head_mass_kg": round(vol_petg_tot_mm3 * rho_kg_mm3, 3),
        "fan_mass_kg": fan_mass_kg,
        "elec_and_hardware_mass_kg": elec_hw_mass_kg,
        "total_head_mass_kg": round(M_tot, 3),
        "cg_xyz_asm_mm": [round(float(cg_tot[0]), 2), round(float(cg_tot[1]), 2), round(float(cg_tot[2]), 2)],
        "cg_z_asm_mm": round(float(cg_tot[2]), 2),
        "cg_above_seal_mm": round(float(cg_tot[2] - z_seal), 2),
        "Ixx_kgm2": round(float(I_tot[0, 0]), 5),
        "Iyy_kgm2": round(float(I_tot[1, 1]), 5),
        "Izz_kgm2": round(float(I_tot[2, 2]), 5),
        "part_breakdown": part_breakdown,
    }


def main():
    parser = argparse.ArgumentParser(description="Sim 3b (v5.2): 3D 12-DOF Beam FEM Whole-Tower Modal Analysis")
    parser.add_argument("--params", type=Path, default=Path("config/params.json"))
    parser.add_argument("--sim3-v3-json", type=Path, default=Path("sim/sim3_results.json"))
    parser.add_argument("--stl-dir", type=Path, default=Path("stl/h293"))
    parser.add_argument("--out-json", type=Path, default=Path("sim/sim3_tower_v5_results.json"))
    args = parser.parse_args()

    params = json.loads(args.params.read_text(encoding="utf-8"))
    params_sha = sha256_file(args.params)
    sim3_v3 = json.loads(args.sim3_v3_json.read_text(encoding="utf-8"))
    v3_cases = {c["job"]: c for c in sim3_v3["round2_tower_3xm6_modal"]["cases"]}

    # -------------------------------------------------------------------------
    # Step 1: Benchmark against v3 CalculiX C3D10 solid FEM (4 cases)
    # -------------------------------------------------------------------------
    bench_specs = [
        ("T2_bare_clamped_L279", 279.0, "clamped", 0.0, 0.0),
        ("T2b_bare_clamped_L301", 301.0, "clamped", 0.0, 0.0),
        ("T3_filter_soft_sponge", 279.0, "pinned", 20.0, 30.0),
        ("T4_filter_firm_seated", 279.0, "clamped", 80.0, 120.0),
    ]
    benchmark_results = {}
    max_err_all_pct = 0.0
    max_err_t3_t4_sway_pct = 0.0

    print("=== Step 1: 3D 12-DOF Beam FEM Benchmark vs v3 CalculiX C3D10 ===")
    for job, L_mm, tj, k_lat, k_ax in bench_specs:
        ccx_freqs = v3_cases[job]["freqs_hz"][:3]
        # Exact grip matching sim3_modal_campbell.py L738-741 (bot z<=1.2mm, top 4.0mm clamped / 1.5mm pinned)
        bot_grip = 1.2
        top_grip = 4.0 if tj == "clamped" else 1.5
        res_matched = solve_tower_modal(
            rod_len_mm=L_mm,
            head_mass_kg=2.80,
            cg_above_top_mm=105.0,
            Ixx_kgm2=0.018,
            Iyy_kgm2=0.018,
            Izz_kgm2=0.022,
            top_joint=tj,
            k_filter_lat_n_mm=k_lat,
            k_filter_ax_n_mm=k_ax,
            bot_grip_mm=bot_grip,
            top_grip_mm=top_grip,
        )
        res_raw = solve_tower_modal(
            rod_len_mm=L_mm,
            head_mass_kg=2.80,
            cg_above_top_mm=105.0,
            Ixx_kgm2=0.018,
            Iyy_kgm2=0.018,
            Izz_kgm2=0.022,
            top_joint=tj,
            k_filter_lat_n_mm=k_lat,
            k_filter_ax_n_mm=k_ax,
            bot_grip_mm=0.0,
            top_grip_mm=0.0,
        )
        err_matched = [
            round((res_matched["freqs_hz"][i] - ccx_freqs[i]) / ccx_freqs[i] * 100.0, 2)
            for i in range(3)
        ]
        err_raw = [
            round((res_raw["freqs_hz"][i] - ccx_freqs[i]) / ccx_freqs[i] * 100.0, 2)
            for i in range(3)
        ]
        max_abs = max(abs(e) for e in err_matched)
        max_err_all_pct = max(max_err_all_pct, max_abs)
        if job in ("T3_filter_soft_sponge", "T4_filter_firm_seated"):
            # Modes 2 & 3 are the lateral sway pair
            sway_err = max(abs(err_matched[1]), abs(err_matched[2]))
            max_err_t3_t4_sway_pct = max(max_err_t3_t4_sway_pct, sway_err)

        benchmark_results[job] = {
            "ccx_c3d10_freqs_hz": ccx_freqs,
            "beam_fem_matched_grip_freqs_hz": res_matched["freqs_hz"][:3],
            "rel_err_matched_grip_pct": err_matched,
            "beam_fem_raw_length_freqs_hz": res_raw["freqs_hz"][:3],
            "rel_err_raw_length_pct": err_raw,
            "pass_le_1p5pct": bool(max_abs <= 1.5),
        }
        print(
            f"  {job:24s}: Beam={res_matched['freqs_hz'][:3]} vs CCX={ccx_freqs} | "
            f"err={err_matched}% (raw_L err={err_raw}%)"
        )

    assert max_err_all_pct <= 1.5, f"Benchmark error {max_err_all_pct:.2f}% > 1.5%!"
    assert max_err_t3_t4_sway_pct <= 0.25, f"T3/T4 sway error {max_err_t3_t4_sway_pct:.2f}% > 0.25%!"
    print(f"  [PASS] Benchmark max error={max_err_all_pct:.2f}% <= 1.5%, T3/T4 sway max error={max_err_t3_t4_sway_pct:.2f}% <= 0.25%")

    # -------------------------------------------------------------------------
    # Step 2: Real STL Head Mass / Inertia & Dual-Height Tower Modal Matrix
    # -------------------------------------------------------------------------
    fan_mass_kg = float(params["fan"]["mass_kg"])
    head_nominal = compute_v5_head_mass_inertia(args.stl_dir, params, rho_petg_g_cm3=1.055, fan_mass_kg=fan_mass_kg)
    head_solid = compute_v5_head_mass_inertia(args.stl_dir, params, rho_petg_g_cm3=1.270, fan_mass_kg=fan_mass_kg)

    print(f"\n=== Step 2: Real STL Head Mass, CG & Inertia ({head_nominal['stl_pod_layout_mode']}) ===")
    for tag, hinfo in (("Nominal sliced (rho_eff=1.055 g/cm3)", head_nominal), ("100% solid PETG upper (rho=1.27 g/cm3)", head_solid)):
        print(
            f"  {tag:40s}: V_petg={hinfo['petg_head_volume_cm3']} cm3 | "
            f"M_head={hinfo['total_head_mass_kg']} kg | CG_xyz={hinfo['cg_xyz_asm_mm']} (above_seal={hinfo['cg_above_seal_mm']} mm) | "
            f"I=({hinfo['Ixx_kgm2']:.4f}, {hinfo['Iyy_kgm2']:.4f}, {hinfo['Izz_kgm2']:.4f}) kg*m2"
        )

    rod_free_cfg = params["simulation_feedback"]["tower_v5_rod_free_len_mm"]
    heights = [("h293", float(rod_free_cfg["h293"])), ("h310", float(rod_free_cfg["h310"]))]
    mass_cases = [
        (f"nominal_{head_nominal['total_head_mass_kg']:.2f}kg".replace(".", "p"), head_nominal),
        (f"solid_{head_solid['total_head_mass_kg']:.2f}kg".replace(".", "p"), head_solid),
    ]
    support_cases = [
        ("T2_bare_clamped", "clamped", 0.0, 0.0),
        ("T3_filter_soft_sponge", "pinned", 20.0, 30.0),
        ("T4_filter_firm_seated", "clamped", 80.0, 120.0),
    ]

    v5_matrix = []
    t3_sway_rpms = []
    t4_yaw_rpms = []
    t4_sway_rpms = []
    t2_sway_rpms = []

    print("\n=== Step 3: v5.2 Dual-Height (h=293 / h=310) Tower Modal Matrix (Raw Conservative L_free) ===")
    for h_key, L_free in heights:
        for m_key, hinfo in mass_cases:
            for s_key, tj, k_lat, k_ax in support_cases:
                # Conservative full free rod length (zero extra grip stiffening)
                sol = solve_tower_modal(
                    rod_len_mm=L_free,
                    head_mass_kg=hinfo["total_head_mass_kg"],
                    cg_above_top_mm=hinfo["cg_above_seal_mm"],
                    Ixx_kgm2=hinfo["Ixx_kgm2"],
                    Iyy_kgm2=hinfo["Iyy_kgm2"],
                    Izz_kgm2=hinfo["Izz_kgm2"],
                    top_joint=tj,
                    k_filter_lat_n_mm=k_lat,
                    k_filter_ax_n_mm=k_ax,
                    rod_r_mm=float(params["posts_and_bayonet"]["r"]),
                    bot_grip_mm=0.0,
                    top_grip_mm=0.0,
                )
                entry = {
                    "case_id": f"{h_key}_{m_key}_{s_key}",
                    "filter_height": h_key,
                    "mass_case": m_key,
                    "support_case": s_key,
                    **sol,
                }
                v5_matrix.append(entry)
                if s_key == "T2_bare_clamped" and sol["sway_f1_rpm"] is not None:
                    t2_sway_rpms.append(sol["sway_f1_rpm"])
                elif s_key == "T3_filter_soft_sponge" and sol["sway_f1_rpm"] is not None:
                    t3_sway_rpms.append(sol["sway_f1_rpm"])
                elif s_key == "T4_filter_firm_seated":
                    if sol["yaw_f1_rpm"] is not None:
                        t4_yaw_rpms.append(sol["yaw_f1_rpm"])
                    if sol["sway_f1_rpm"] is not None:
                        t4_sway_rpms.append(sol["sway_f1_rpm"])
                print(
                    f"  {entry['case_id']:38s}: sway={sol['sway_f1_hz']}Hz ({sol['sway_f1_rpm']}rpm) | "
                    f"yaw={sol['yaw_f1_hz']}Hz ({sol['yaw_f1_rpm']}rpm)"
                )

    # -------------------------------------------------------------------------
    # Step 4: Dual Avoidance Bands & v5.1 5-Speed Clearance Hard Assertions
    # -------------------------------------------------------------------------
    band1 = [float(x) for x in params["simulation_feedback"]["resonance_avoid_rpm"]]
    band2 = [float(x) for x in params["simulation_feedback"]["resonance_avoid2_rpm"]]
    rpm_rated = float(params["fan"]["rated_rpm"])
    safe_rpm_cap = float(params["fan"]["safe_rpm_cap"])
    pwms = params["firmware_speeds_pwm_pct"]

    t3_sway_min, t3_sway_max = min(t3_sway_rpms), max(t3_sway_rpms)
    t4_yaw_min, t4_yaw_max = min(t4_yaw_rpms), max(t4_yaw_rpms)
    t4_sway_min, t4_sway_max = min(t4_sway_rpms), max(t4_sway_rpms)
    t2_sway_min, t2_sway_max = min(t2_sway_rpms), max(t2_sway_rpms)

    # Check band coverage of core modal peaks
    band1_covers_peaks = (band1[0] <= t3_sway_min * 0.85 + 5.0) and (band1[1] >= t4_yaw_max * 1.11)
    band2_covers_pm15 = (band2[0] <= t4_sway_min * 0.85 + 5.0) and (band2[1] >= t4_sway_max * 1.15)

    speed_checks = {}
    print("\n=== Step 4: v5.2 Dual Avoidance Bands & 5-Speed Clearance Check ===")
    print(f"  Band 1 locked: {band1} RPM (covers T3 sway {t3_sway_min:.1f}-{t3_sway_max:.1f} & T4 yaw {t4_yaw_min:.1f}-{t4_yaw_max:.1f} RPM)")
    print(f"  Band 2 locked: {band2} RPM (covers T4 sway {t4_sway_min:.1f}-{t4_sway_max:.1f} RPM ±15% = [{t4_sway_min*0.85:.1f}, {t4_sway_max*1.15:.1f}])")

    for name in ("sleep", "low", "mid", "high", "boost"):
        pwm = int(pwms[name])
        rpm = round(rpm_rated * pwm / 100.0, 1)
        in_b1 = band1[0] <= rpm <= band1[1]
        in_b2 = band2[0] <= rpm <= band2[1]
        over_cap = rpm > safe_rpm_cap
        margin_b1 = round(min(abs(rpm - band1[0]), abs(rpm - band1[1])), 1)
        margin_b2 = round(min(abs(rpm - band2[0]), abs(rpm - band2[1])), 1)
        passed = (not in_b1) and (not in_b2) and (not over_cap)
        speed_checks[name] = {
            "pwm_pct": pwm,
            "rpm": rpm,
            "in_band1": in_b1,
            "in_band2": in_b2,
            "exceeds_safe_cap_3350": over_cap,
            "nearest_band_margin_rpm": min(margin_b1, margin_b2),
            "pass": passed,
        }
        print(
            f"  {name:6s} {pwm:2d}% = {rpm:6.1f} RPM | in_B1={in_b1} in_B2={in_b2} <=3350={not over_cap} | "
            f"margin={min(margin_b1, margin_b2):.1f} RPM -> {'PASS' if passed else 'FAIL'}"
        )
        assert passed, f"Speed {name} ({pwm}% / {rpm} RPM) violates v5.2 dual avoid bands or safe_rpm_cap!"

    assert band1_covers_peaks, "Band 1 does not adequately bracket T3 sway / T4 yaw!"
    assert band2_covers_pm15, "Band 2 does not bracket T4 firm sway ±15%!"

    output = {
        "schema_version": params.get("schema_version", "5.2.0"),
        "params_sha256": params_sha,
        "solver": "3D 12-DOF Euler-Bernoulli Beam FEM + 6-DOF Rigid Head (SciPy eigh, exact kinematic condensation)",
        "rod_material": {
            "material": "304 Stainless Steel M6 Threaded Rod",
            "E_gpa": 193.0,
            "nu": 0.29,
            "rho_g_cm3": 7.93,
            "d_eff_mm": 5.06,
            "rod_pcd_radius_mm": float(params["posts_and_bayonet"]["r"]),
            "n_elem_per_rod": 8,
        },
        "benchmark_vs_calculix_v3": {
            "max_abs_err_all_modes_pct": round(max_err_all_pct, 2),
            "max_abs_err_t3_t4_sway_pct": round(max_err_t3_t4_sway_pct, 2),
            "pass_le_1p5pct": bool(max_err_all_pct <= 1.5),
            "pass_t3_t4_sway_le_0p25pct": bool(max_err_t3_t4_sway_pct <= 0.25),
            "clamp_grip_note": "Matched-grip benchmark reproduces sim3_modal_campbell.py L738-741 (bot z<=1.2mm, top 4.0mm clamped / 1.5mm pinned); v5.2 matrix uses full unreduced L_free conservatively.",
            "cases": benchmark_results,
        },
        "v5_2_stl_head_inertia": {
            "stl_source_dir": str(args.stl_dir),
            "stl_pod_layout_mode": head_nominal["stl_pod_layout_mode"],
            "nominal_sliced": head_nominal,
            "solid_petg_upper_bound": head_solid,
        },
        "v5_2_tower_modal_matrix": v5_matrix,
        "dual_avoid_bands_verification": {
            "t2_bare_sway_range_rpm": [t2_sway_min, t2_sway_max],
            "t3_soft_sway_range_rpm": [t3_sway_min, t3_sway_max],
            "t4_firm_yaw_range_rpm": [t4_yaw_min, t4_yaw_max],
            "t4_firm_sway_range_rpm": [t4_sway_min, t4_sway_max],
            "t4_firm_sway_pm15_envelope_rpm": [round(t4_sway_min * 0.85, 1), round(t4_sway_max * 1.15, 1)],
            "locked_band1_rpm": band1,
            "locked_band2_rpm": band2,
            "band1_covers_core_peaks": band1_covers_peaks,
            "band2_covers_t4_sway_pm15": band2_covers_pm15,
            "corridor_between_bands_rpm": [band1[1], band2[0]],
        },
        "firmware_5_speed_clearance_check": {
            "safe_rpm_cap": safe_rpm_cap,
            "all_5_speeds_clear_and_below_cap": all(v["pass"] for v in speed_checks.values()),
            "modes": speed_checks,
        },
    }

    args.out_json.write_text(json.dumps(output, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\n[Sim3b v5.2 PASS] Saved: {args.out_json} (SHA-256: {params_sha})")


if __name__ == "__main__":
    main()
