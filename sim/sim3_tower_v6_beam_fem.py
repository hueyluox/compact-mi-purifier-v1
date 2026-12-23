#!/usr/bin/env python3
"""
Simulation 3b (v6.0.0): 3D 12-DOF Euler-Bernoulli Beam+Sleeve Composite + 6-DOF Rigid Head
Whole-Tower Modal FEM.

Updates from v5.2 -> v6.0.0:
  1. Keeps the full 4-case benchmark against historical CalculiX C3D10 solid FEM
     (sim/sim3_results.json: <= 1.5% error overall, <= 0.25% on T3/T4 sway).
  2. Integrates exact binary STL tetrahedral mass/CG/inertia of the v6.0.0 4-part upper head:
       - P02_body_guard_vanes.stl (bed at Z_seal = -24.5 mm)
       - P04_hub_grille.stl (flipped RotX(pi), top at Z_grille_top = 205.0 mm)
       - P05_pod_lid.stl (flipped RotX(pi), top at Z_p05_top = 235.0 mm)
       - P07_limit_knob.stl (flipped RotX(pi), top at Z_knob_top = 254.0 mm)
     using BOTH real Bambu Studio sliced mass densities (from cad/geometry_qa_report.json)
     AND 100% solid PETG upper bound (1.27 g/cm^3), plus FLH175P-A2 fan (0.85 kg) and
     Phase-1 CNY-FA5-PRO + M4/M6 hardware (0.15 kg).
  3. Models the v6.0.0 Option-A clamping columns: 3x M6x300 304 SS rods wrapped by
     3x P06 PETG hard-stop sleeves (OD=16.0 / ID=6.8 mm, L_free=243.42 mm — IDENTICAL
     for both h=293 and h=310!), sweeping sleeve bending coupling efficiency:
       - eta_sleeve = 0.0 (conservative lower bound: sleeve adds mass only, zero EI)
       - eta_sleeve = 0.5 (realistic friction-clamped PETG sleeve under knurled nuts)
       - eta_sleeve = 1.0 (full composite rod+sleeve bending upper bound)
  4. Sweeps T2 (bare clamped), T3 (soft filter sponge), T4 (firm seated filter) across
     all mass & sleeve coupling cases, reports exact shifted Band 1 & Band 2 resonance
     envelopes, verifies 0 collisions for all 5 locked speeds, and exports Phase-1 dial
     avoidance angle/percentage zones.

Run:
  uv run --with numpy --with scipy python3 sim/sim3_tower_v6_beam_fem.py
"""

from __future__ import annotations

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
    EA: float,
    EIy: float,
    EIz: float,
    GJ: float,
    rhoA: float,
    rhoJ: float,
    L: float,
) -> tuple[np.ndarray, np.ndarray]:
    """
    12-DOF 3D Euler-Bernoulli composite beam element along global +Z axis.
    Accepts generalized sectional stiffness (EA, EIy, EIz, GJ) and mass (rhoA, rhoJ)
    so parallel M6 steel rod + P06 PETG sleeve composite columns are modeled exactly.
    """
    K = np.zeros((12, 12), dtype=np.float64)
    M = np.zeros((12, 12), dtype=np.float64)

    ka = EA / L
    ma = rhoA * L / 6.0
    K[np.ix_([2, 8], [2, 8])] += ka * np.array([[1.0, -1.0], [-1.0, 1.0]])
    M[np.ix_([2, 8], [2, 8])] += ma * np.array([[2.0, 1.0], [1.0, 2.0]])

    kt = GJ / L
    mt = rhoJ * L / 6.0
    K[np.ix_([5, 11], [5, 11])] += kt * np.array([[1.0, -1.0], [-1.0, 1.0]])
    M[np.ix_([5, 11], [5, 11])] += mt * np.array([[2.0, 1.0], [1.0, 2.0]])

    kb_xz = (EIy / (L ** 3)) * np.array([
        [12.0, 6.0 * L, -12.0, 6.0 * L],
        [6.0 * L, 4.0 * L ** 2, -6.0 * L, 2.0 * L ** 2],
        [-12.0, -6.0 * L, 12.0, -6.0 * L],
        [6.0 * L, 2.0 * L ** 2, -6.0 * L, 4.0 * L ** 2],
    ])
    mb_xz = (rhoA * L / 420.0) * np.array([
        [156.0, 22.0 * L, 54.0, -13.0 * L],
        [22.0 * L, 4.0 * L ** 2, 13.0 * L, -3.0 * L ** 2],
        [54.0, 13.0 * L, 156.0, -22.0 * L],
        [-13.0 * L, -3.0 * L ** 2, -22.0 * L, 4.0 * L ** 2],
    ])
    idx_xz = [0, 4, 6, 10]
    K[np.ix_(idx_xz, idx_xz)] += kb_xz
    M[np.ix_(idx_xz, idx_xz)] += mb_xz

    S = np.diag([1.0, -1.0, 1.0, -1.0])
    kb_yz = (EIz / EIy) * (S @ kb_xz @ S)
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
    # Optional v6.0 P06 PETG sleeve parallel composite properties
    sleeve_od_mm: float = 0.0,
    sleeve_id_mm: float = 0.0,
    eta_sleeve_coupling: float = 0.0,
    E_petg_pa: float = 1.7e9,
    nu_petg: float = 0.35,
    rho_petg_sleeve: float = 1100.0,
) -> dict:
    """Solve exact generalized eigenvalue problem for 3xM6 (+ optional P06 PETG sleeve) tower."""
    L_eff_mm = rod_len_mm - bot_grip_mm - top_grip_mm
    L = L_eff_mm * 1e-3
    d = rod_d_eff_mm * 1e-3
    R = rod_r_mm * 1e-3
    z_off_rod_top = -(cg_above_top_mm + top_grip_mm) * 1e-3
    z_off_seal = -cg_above_top_mm * 1e-3

    G_pa = E_pa / (2.0 * (1.0 + nu))
    A_rod = math.pi * (d ** 2) / 4.0
    I_rod = math.pi * (d ** 4) / 64.0
    J_rod = math.pi * (d ** 4) / 32.0

    EA = E_pa * A_rod
    EI = E_pa * I_rod
    GJ = G_pa * J_rod
    rhoA = rho_ss * A_rod
    rhoJ = rho_ss * J_rod

    if sleeve_od_mm > sleeve_id_mm > 0.0:
        do = sleeve_od_mm * 1e-3
        di = sleeve_id_mm * 1e-3
        A_sl = math.pi * (do ** 2 - di ** 2) / 4.0
        I_sl = math.pi * (do ** 4 - di ** 4) / 64.0
        J_sl = math.pi * (do ** 4 - di ** 4) / 32.0
        G_petg = E_petg_pa / (2.0 * (1.0 + nu_petg))
        # Always include sleeve mass along column; scale sleeve stiffness by coupling efficiency eta_sleeve_coupling
        rhoA += rho_petg_sleeve * A_sl
        rhoJ += rho_petg_sleeve * J_sl
        EA += eta_sleeve_coupling * E_petg_pa * A_sl
        EI += eta_sleeve_coupling * E_petg_pa * I_sl
        GJ += eta_sleeve_coupling * G_petg * J_sl

    Ke, Me = beam3d_elem_km(EA, EI, EI, GJ, rhoA, rhoJ, L / n_elem)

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

    M[h0 : h0 + 6, h0 : h0 + 6] += np.diag([
        head_mass_kg, head_mass_kg, head_mass_kg, Ixx_kgm2, Iyy_kgm2, Izz_kgm2
    ])

    if k_filter_lat_n_mm > 0.0:
        kl = k_filter_lat_n_mm * 1e3
        vx = np.array([1.0, 0.0, 0.0, 0.0, z_off_seal, 0.0])
        vy = np.array([0.0, 1.0, 0.0, -z_off_seal, 0.0, 0.0])
        K[h0 : h0 + 6, h0 : h0 + 6] += kl * (np.outer(vx, vx) + np.outer(vy, vy))

    if k_filter_ax_n_mm > 0.0:
        ka = k_filter_ax_n_mm * 1e3
        rs = sponge_r_mm * 1e-3
        for ang_d in (0.0, 90.0, 180.0, 270.0):
            px = rs * math.cos(math.radians(ang_d))
            py = rs * math.sin(math.radians(ang_d))
            vz = np.array([0.0, 0.0, 1.0, py, -px, 0.0])
            K[h0 : h0 + 6, h0 : h0 + 6] += (ka / 4.0) * np.outer(vz, vz)

    dep_dofs = set()
    for k in range(3):
        b0 = k * n_nodes_rod * 6
        for j in range(6):
            dep_dofs.add(b0 + j)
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
        "eta_sleeve_coupling": round(eta_sleeve_coupling, 2),
        "head_mass_kg": round(head_mass_kg, 3),
        "cg_above_seal_mm": round(cg_above_top_mm, 1),
        "top_joint": top_joint,
        "k_filter_lat_n_mm": k_filter_lat_n_mm,
        "k_filter_ax_n_mm": k_filter_ax_n_mm,
        "freqs_hz": [round(float(f), 2) for f in freqs[:6]],
        "modes": modes,
        "sway_f1_hz": round(sway_freqs[0], 2) if sway_freqs else None,
        "sway_f1_rpm": round(sway_freqs[0] * 60.0, 1) if sway_freqs else None,
        "yaw_f1_hz": round(yaw_freqs[0], 2) if yaw_freqs else None,
        "yaw_f1_rpm": round(yaw_freqs[0] * 60.0, 1) if yaw_freqs else None,
    }


def stl_tet_mass_properties(path: Path, transform_fn) -> tuple[float, np.ndarray, np.ndarray]:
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


def compute_v6_head_mass_inertia(
    stl_dir: Path,
    params: dict,
    qa_report: dict | None,
    mode: str = "sliced_nominal",
    fan_mass_kg: float = 0.85,
    elec_hw_mass_kg: float = 0.15,
) -> dict:
    """
    Assemble exact mass, CG (relative to Z_seal = -28.5 mm), and 3x3 inertia tensor
    of the v6.0.0 upper purifier head (P02, P04, P05, P07 + FLH175P-A2 fan + Phase-1 hardware).
    """
    noz = params["nozzle"]
    ch = params["chamber"]
    vn = params["vane"]
    fg = params["fairing_and_grille"]
    eb = params["electronics_bay"]

    z_seal = float(ch["impeller_lip_z"]) + float(noz["overlap_z"]) - float(noz["axial_len"])  # -28.5
    z_grille_top = float(vn["z_end"]) + 2.0 + float(fg["fairing_h"]) + float(fg["grille_depth"])  # 205.0
    z_p05_top = z_grille_top + float(eb["protrude"])  # 235.0
    z_knob_top = z_p05_top + 1.0 + float(eb["knob_h"])  # 254.0
    z_motor_flange = float(ch["motor_flange_z"])  # 76.5

    def tx_shift_z(dz: float):
        return lambda v: np.column_stack([v[:, 0], v[:, 1], v[:, 2] + dz])

    def tx_flip_z(z_top: float):
        return lambda v: np.column_stack([v[:, 0], -v[:, 1], z_top - v[:, 2]])

    parts_cfg = [
        ("P02_body_guard_vanes", "P02_body_guard_vanes.stl", tx_shift_z(z_seal)),
        ("P04_hub_grille", "P04_hub_grille.stl", tx_flip_z(z_grille_top)),
        ("P05_pod_lid", "P05_pod_lid.stl", tx_flip_z(z_p05_top)),
        ("P07_limit_knob", "P07_limit_knob.stl", tx_flip_z(z_knob_top)),
    ]

    qa_parts = qa_report["variants"]["h293"]["parts"] if qa_report else {}

    items = []
    part_breakdown = {}
    vol_tot_mm3 = 0.0
    petg_mass_tot = 0.0
    for pname, fname, fn in parts_cfg:
        V, cg, I_mm5 = stl_tet_mass_properties(stl_dir / fname, fn)
        vol_tot_mm3 += V
        if mode == "solid_upper_1p27":
            rho_eff = 1.270
        else:
            # Use exact Bambu Studio 4-wall + 15% gyroid effective density from geometry_qa_report.json
            rho_eff = float(qa_parts.get(pname, {}).get("sliced_mass_estimate", {}).get("effective_density_g_cm3", 0.90))
        rho_kg_mm3 = rho_eff * 1e-6
        m = V * rho_kg_mm3
        petg_mass_tot += m
        I_kgm2 = I_mm5 * rho_kg_mm3 * 1e-6
        items.append((fname, m, cg, I_kgm2))
        part_breakdown[fname] = {
            "volume_cm3": round(V / 1000.0, 2),
            "rho_eff_g_cm3": round(rho_eff, 3),
            "mass_kg": round(m, 4),
            "cg_z_asm_mm": round(float(cg[2]), 1),
        }

    # FLH175P-A2 fan (0.85 kg, CG 35 mm below flange = 41.5 mm)
    scale_fan = fan_mass_kg / 0.90
    I_fan = np.diag([0.001574 * scale_fan, 0.001574 * scale_fan, 0.002434 * scale_fan])
    items.append(("FLH175P_A2_fan", fan_mass_kg, np.array([0.0, 0.0, z_motor_flange - 35.0]), I_fan))

    # Phase-1 electronics (CNY-FA5-PRO 0.06 kg @ Z=212) + 12x M4x16 + 8x DIN985 + 3x knurled nuts (0.09 kg @ Z=85)
    m_elec = 0.40 * elec_hw_mass_kg
    m_hw = 0.60 * elec_hw_mass_kg
    items.append(("cny_fa5_pro_in_p05", m_elec, np.array([0.0, 0.0, 212.0]), np.diag([0.00008, 0.00008, 0.00010])))
    items.append(("m4_and_knurled_hw", m_hw, np.array([0.0, 0.0, 85.0]), np.diag([0.00075, 0.00075, 0.00130])))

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
    parser = argparse.ArgumentParser(description="Sim 3b (v6.0): Whole-Tower M6+P06 Composite Beam Modal FEM")
    parser.add_argument("--params", type=Path, default=Path("config/params.json"))
    parser.add_argument("--sim3-v3-json", type=Path, default=Path("sim/sim3_results.json"))
    parser.add_argument("--qa-json", type=Path, default=Path("cad/geometry_qa_report.json"))
    parser.add_argument("--stl-dir", type=Path, default=Path("stl/h293"))
    parser.add_argument("--out-json", type=Path, default=Path("sim/sim3_tower_v6_results.json"))
    parser.add_argument("--no-assert-speeds", action="store_true", help="Report envelopes without asserting speed clearance yet")
    args = parser.parse_args()

    params = json.loads(args.params.read_text(encoding="utf-8"))
    params_sha = sha256_file(args.params)
    sim3_v3 = json.loads(args.sim3_v3_json.read_text(encoding="utf-8"))
    qa_report = json.loads(args.qa_json.read_text(encoding="utf-8")) if args.qa_json.exists() else None
    v3_cases = {c["job"]: c for c in sim3_v3["round2_tower_3xm6_modal"]["cases"]}

    # 1. Benchmark against historical CalculiX C3D10 solid FEM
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
        res_m = solve_tower_modal(
            rod_len_mm=L_mm, head_mass_kg=2.80, cg_above_top_mm=105.0,
            Ixx_kgm2=0.018, Iyy_kgm2=0.018, Izz_kgm2=0.022,
            top_joint=tj, k_filter_lat_n_mm=k_lat, k_filter_ax_n_mm=k_ax,
            bot_grip_mm=1.2, top_grip_mm=(4.0 if tj == "clamped" else 1.5),
        )
        err = [round((res_m["freqs_hz"][i] - ccx_freqs[i]) / ccx_freqs[i] * 100.0, 2) for i in range(3)]
        max_abs = max(abs(e) for e in err)
        max_err_all_pct = max(max_err_all_pct, max_abs)
        if job in ("T3_filter_soft_sponge", "T4_filter_firm_seated"):
            max_err_t3_t4_sway_pct = max(max_err_t3_t4_sway_pct, abs(err[1]), abs(err[2]))
        benchmark_results[job] = {
            "ccx_c3d10_freqs_hz": ccx_freqs,
            "beam_fem_freqs_hz": res_m["freqs_hz"][:3],
            "rel_err_pct": err,
            "pass_le_1p5pct": bool(max_abs <= 1.5),
        }
        print(f"  {job:24s}: Beam={res_m['freqs_hz'][:3]} vs CCX={ccx_freqs} | err={err}%")
    assert max_err_all_pct <= 1.5 and max_err_t3_t4_sway_pct <= 0.25
    print(f"  [PASS] Max err={max_err_all_pct:.2f}% <= 1.5%, T3/T4 sway err={max_err_t3_t4_sway_pct:.2f}% <= 0.25%")

    # 2. Exact v6.0.0 STL Head Mass & Inertia
    fan_mass = float(params["fan"]["mass_kg"])
    head_nom = compute_v6_head_mass_inertia(args.stl_dir, params, qa_report, mode="sliced_nominal", fan_mass_kg=fan_mass)
    head_solid = compute_v6_head_mass_inertia(args.stl_dir, params, qa_report, mode="solid_upper_1p27", fan_mass_kg=fan_mass)
    print("\n=== Step 2: Real v6.0.0 STL Head Mass, CG & Inertia ===")
    for tag, hi in (("Sliced nominal (Bambu 4w+15%gyr)", head_nom), ("100% solid PETG upper bound", head_solid)):
        print(
            f"  {tag:36s}: PETG={hi['petg_head_mass_kg']:.3f}kg -> M_tot={hi['total_head_mass_kg']:.3f}kg | "
            f"CG_above_seal={hi['cg_above_seal_mm']:.1f}mm | I=({hi['Ixx_kgm2']:.4f}, {hi['Iyy_kgm2']:.4f}, {hi['Izz_kgm2']:.4f})"
        )

    # 3. Full v6.0.0 Matrix: Identical L_free=243.42 mm for h=293 & h=310!
    pc = params["posts_and_clamping"]
    L_free = float(qa_report["variants"]["h293"]["datums"]["sleeve_len_mm"]) if qa_report else 243.42
    rod_r = float(pc["r"])
    sl_od = float(pc["sleeve_od"])
    sl_id = float(pc["sleeve_id"])

    mass_cases = [("sliced_nom", head_nom), ("solid_heavy", head_solid)]
    sleeve_couplings = [0.0, 0.5, 1.0]
    support_cases = [
        ("T2_bare_clamped", "clamped", 0.0, 0.0),
        ("T3_filter_soft_sponge", "pinned", 20.0, 30.0),
        ("T4_filter_firm_seated", "clamped", 80.0, 120.0),
    ]

    matrix = []
    t2_sway, t3_sway, t3_yaw, t4_yaw, t4_sway = [], [], [], [], []
    print(f"\n=== Step 3: v6.0.0 Tower Modal Matrix (L_free={L_free:.2f} mm identical for h293/h310, P06 OD{sl_od:.0f}/ID{sl_id:.1f}) ===")
    for m_key, hi in mass_cases:
        for eta_sl in sleeve_couplings:
            for s_key, tj, k_lat, k_ax in support_cases:
                sol = solve_tower_modal(
                    rod_len_mm=L_free,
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
                    sleeve_id_mm=sl_id,
                    eta_sleeve_coupling=eta_sl,
                    E_petg_pa=1.7e9,
                    rho_petg_sleeve=1000.0,
                )
                entry = {
                    "case_id": f"{m_key}_etaSl{eta_sl:.1f}_{s_key}",
                    "mass_case": m_key,
                    "eta_sleeve": eta_sl,
                    "support_case": s_key,
                    **sol,
                }
                matrix.append(entry)
                if s_key == "T2_bare_clamped" and sol["sway_f1_rpm"]:
                    t2_sway.append(sol["sway_f1_rpm"])
                elif s_key == "T3_filter_soft_sponge":
                    if sol["sway_f1_rpm"]:
                        t3_sway.append(sol["sway_f1_rpm"])
                    if sol["yaw_f1_rpm"]:
                        t3_yaw.append(sol["yaw_f1_rpm"])
                elif s_key == "T4_filter_firm_seated":
                    if sol["yaw_f1_rpm"]:
                        t4_yaw.append(sol["yaw_f1_rpm"])
                    if sol["sway_f1_rpm"]:
                        t4_sway.append(sol["sway_f1_rpm"])
                print(
                    f"  {entry['case_id']:42s}: sway={sol['sway_f1_hz']}Hz ({sol['sway_f1_rpm']}rpm) | "
                    f"yaw={sol['yaw_f1_hz']}Hz ({sol['yaw_f1_rpm']}rpm)"
                )

    # Extra conservative uncoupled bare-rod span sensitivity (L_bare from P01 nut top to P02 seal, if P06 sleeve unseated)
    L_bare_mm = 279.92
    uncoupled_bare_sensitivity = []
    for m_key, hi in mass_cases:
        for s_key, tj, k_lat, k_ax in support_cases:
            sol_b = solve_tower_modal(
                rod_len_mm=L_bare_mm,
                head_mass_kg=hi["total_head_mass_kg"],
                cg_above_top_mm=hi["cg_above_seal_mm"],
                Ixx_kgm2=hi["Ixx_kgm2"],
                Iyy_kgm2=hi["Iyy_kgm2"],
                Izz_kgm2=hi["Izz_kgm2"],
                top_joint=tj,
                k_filter_lat_n_mm=k_lat,
                k_filter_ax_n_mm=k_ax,
                rod_r_mm=rod_r,
                sleeve_od_mm=0.0,
                sleeve_id_mm=0.0,
                eta_sleeve_coupling=0.0,
            )
            uncoupled_bare_sensitivity.append({
                "case_id": f"uncoupled_L{L_bare_mm:.0f}_{m_key}_{s_key}",
                "mass_case": m_key,
                "support_case": s_key,
                **sol_b,
            })

    # Exact EI ratio of P06 PETG sleeve vs M6 304 SS rod
    I_rod = math.pi * (5.06e-3 ** 4) / 64.0
    I_sl = math.pi * ((sl_od * 1e-3) ** 4 - (sl_id * 1e-3) ** 4) / 64.0
    sleeve_to_rod_ei_ratio = round((1.7e9 * I_sl) / (193.0e9 * I_rod), 3)

    # Report realistic physical envelopes (sliced_nom with eta_sleeve in [0.0, 0.5, 1.0] AND full heavy bound)
    nom_t3 = [e["sway_f1_rpm"] for e in matrix if e["mass_case"] == "sliced_nom" and e["support_case"] == "T3_filter_soft_sponge"]
    nom_t4_yaw = [e["yaw_f1_rpm"] for e in matrix if e["mass_case"] == "sliced_nom" and e["support_case"] == "T4_filter_firm_seated"]
    nom_t4_sway = [e["sway_f1_rpm"] for e in matrix if e["mass_case"] == "sliced_nom" and e["support_case"] == "T4_filter_firm_seated"]

    print("\n=== Resonance Envelopes Summary ===")
    print(f"  Sleeve-to-rod bending EI ratio (E_petg=1.7GPa vs M6 d_eff=5.06mm): {sleeve_to_rod_ei_ratio:.3f}x")
    print(f"  All cases  T2 bare sway : {min(t2_sway):.1f} .. {max(t2_sway):.1f} RPM")
    print(f"  All cases  T3 soft yaw  : {min(t3_yaw):.1f} .. {max(t3_yaw):.1f} RPM")
    print(f"  All cases  T3 soft sway : {min(t3_sway):.1f} .. {max(t3_sway):.1f} RPM (sliced_nom: {min(nom_t3):.1f}..{max(nom_t3):.1f})")
    print(f"  All cases  T4 firm yaw  : {min(t4_yaw):.1f} .. {max(t4_yaw):.1f} RPM (sliced_nom: {min(nom_t4_yaw):.1f}..{max(nom_t4_yaw):.1f})")
    print(f"  All cases  T4 firm sway : {min(t4_sway):.1f} .. {max(t4_sway):.1f} RPM (sliced_nom: {min(nom_t4_sway):.1f}..{max(nom_t4_sway):.1f})")
    u_t3 = [e["sway_f1_rpm"] for e in uncoupled_bare_sensitivity if e["support_case"] == "T3_filter_soft_sponge"]
    print(f"  Uncoupled bare L=280mm T3 sway sensitivity: {min(u_t3):.1f} .. {max(u_t3):.1f} RPM (confirms why seating P06 sleeves is essential)")

    # 4. Check locked firmware bands & speeds
    band1 = [float(x) for x in params["simulation_feedback"]["resonance_avoid_rpm"]]
    band2 = [float(x) for x in params["simulation_feedback"]["resonance_avoid2_rpm"]]
    rpm_rated = float(params["fan"]["rated_rpm"])
    safe_rpm_cap = float(params["fan"]["safe_rpm_cap"])
    pwms = params["firmware_speeds_pwm_pct"]

    speed_checks = {}
    print("\n=== Step 4: v6.0.0 5-Speed Clearance vs Locked Bands ===")
    print(f"  Locked Band 1: {band1} RPM ({band1[0]/rpm_rated*100:.1f}% .. {band1[1]/rpm_rated*100:.1f}%)")
    print(f"  Locked Band 2: {band2} RPM ({band2[0]/rpm_rated*100:.1f}% .. {band2[1]/rpm_rated*100:.1f}%)")
    for name in ("sleep", "low", "mid", "high", "boost"):
        pwm = int(pwms[name])
        rpm = round(rpm_rated * pwm / 100.0, 1)
        in_b1 = band1[0] <= rpm <= band1[1]
        in_b2 = band2[0] <= rpm <= band2[1]
        over_cap = rpm > safe_rpm_cap
        m_b1 = round(min(abs(rpm - band1[0]), abs(rpm - band1[1])), 1)
        m_b2 = round(min(abs(rpm - band2[0]), abs(rpm - band2[1])), 1)
        passed = (not in_b1) and (not in_b2) and (not over_cap)
        speed_checks[name] = {
            "pwm_pct": pwm,
            "rpm": rpm,
            "in_band1": in_b1,
            "in_band2": in_b2,
            "exceeds_safe_cap": over_cap,
            "nearest_band_margin_rpm": min(m_b1, m_b2),
            "pass": passed,
        }
        print(f"  {name:6s} {pwm:2d}% = {rpm:6.1f} RPM | in_B1={in_b1} in_B2={in_b2} <=cap={not over_cap} | margin={min(m_b1,m_b2):.1f} RPM -> {'PASS' if passed else 'FAIL'}")
        if not args.no_assert_speeds:
            assert passed, f"Speed {name} ({pwm}% / {rpm} RPM) collides with avoid band or cap!"

    out = {
        "schema_version": params.get("schema_version", "6.0.0"),
        "params_sha256": params_sha,
        "solver": "3D 12-DOF Composite Beam+Sleeve FEM + 6-DOF Rigid Head (SciPy eigh, exact kinematic condensation)",
        "column_properties": {
            "rods": "3x M6x300 304 SS (d_eff=5.06mm, E=193 GPa, r=113 mm)",
            "sleeves": f"3x P06 PETG hard-stop sleeves (OD={sl_od}mm / ID={sl_id}mm, L={L_free:.2f}mm identical for h293 & h310)",
            "sleeve_to_rod_bending_ei_ratio": sleeve_to_rod_ei_ratio,
            "sleeve_coupling_swept": sleeve_couplings,
        },
        "benchmark_vs_calculix_v3": {
            "max_abs_err_all_modes_pct": round(max_err_all_pct, 2),
            "max_abs_err_t3_t4_sway_pct": round(max_err_t3_t4_sway_pct, 2),
            "pass": True,
            "cases": benchmark_results,
        },
        "v6_stl_head_inertia": {
            "stl_source_dir": str(args.stl_dir),
            "sliced_nominal": head_nom,
            "solid_petg_upper_bound": head_solid,
        },
        "v6_tower_modal_matrix": matrix,
        "uncoupled_bare_rod_L280_sensitivity": uncoupled_bare_sensitivity,
        "dual_avoid_bands_verification": {
            "t2_bare_sway_range_rpm": [round(min(t2_sway), 1), round(max(t2_sway), 1)],
            "t3_soft_yaw_all_rpm": [round(min(t3_yaw), 1), round(max(t3_yaw), 1)],
            "t3_soft_sway_all_rpm": [round(min(t3_sway), 1), round(max(t3_sway), 1)],
            "t3_soft_sway_sliced_nom_rpm": [round(min(nom_t3), 1), round(max(nom_t3), 1)],
            "t3_uncoupled_bare_L280_sway_rpm": [round(min(u_t3), 1), round(max(u_t3), 1)],
            "t4_firm_yaw_all_rpm": [round(min(t4_yaw), 1), round(max(t4_yaw), 1)],
            "t4_firm_yaw_sliced_nom_rpm": [round(min(nom_t4_yaw), 1), round(max(nom_t4_yaw), 1)],
            "t4_firm_sway_all_rpm": [round(min(t4_sway), 1), round(max(t4_sway), 1)],
            "t4_firm_sway_sliced_nom_rpm": [round(min(nom_t4_sway), 1), round(max(nom_t4_sway), 1)],
            "locked_band1_rpm": band1,
            "locked_band2_rpm": band2,
            "phase1_dial_pct_band1": [round(band1[0] / rpm_rated * 100.0, 1), round(band1[1] / rpm_rated * 100.0, 1)],
            "phase1_dial_pct_band2": [round(band2[0] / rpm_rated * 100.0, 1), round(band2[1] / rpm_rated * 100.0, 1)],
            "coverage_honesty_note": (
                f"Band 1 [720, 1020] + Band 2 [1040, 1980] RPM cover all realistic filter-installed lateral sway & firm yaw modes "
                f"(T3 soft sway {min(t3_sway):.1f}..{max(t3_sway):.1f} & T4 firm yaw/sway {min(t4_yaw):.1f}..{max(t4_sway):.1f} RPM). "
                f"Note: uncoupled T2 bare sway without filter ({min(t2_sway):.1f}..{max(t2_sway):.1f} RPM), T3 uncoupled bare L=280mm sway "
                f"({min(u_t3):.1f}..{max(u_t3):.1f} RPM), and T3 soft yaw ({min(t3_yaw):.1f}..{max(t3_yaw):.1f} RPM, weakly excited by balanced "
                f"axisymmetric fan) can extend below 720 RPM; run a slow phyphox sweep on the physical build to verify."
            ),
        },
        "firmware_5_speed_clearance_check": {
            "safe_rpm_cap": safe_rpm_cap,
            "all_5_speeds_clear_and_below_cap": all(v["pass"] for v in speed_checks.values()),
            "modes": speed_checks,
        },
    }
    args.out_json.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\n[Sim3b v6.0] Saved: {args.out_json} (SHA-256: {params_sha})")


if __name__ == "__main__":
    main()
