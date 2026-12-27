#!/usr/bin/env python3
"""
1:1 3D Quadratic Tetrahedral (C3D10) Modal FEM + Aerodynamic Delta Verification
for P04_hub_grille_slim (stl/P04_slim_A1/P04_hub_grille_slim.stl).

Reuses the exact verified Gmsh 5.0 OpenCASCADE + 14-pt positive quadrature +
SuiteSparse CHOLMOD Schur-complement solver from sim/sim3_p04_v6_fem.py and
evaluates:
  1. Base + refined C3D10 meshes (mesh independence < 3%);
  2. Primary BC (8 outer-ear bolts + real contacting lip Uz=0) AND ultra-conservative
     8-ears-only BC (zero Uz contact ring), carrying 0.85 kg FLH175P fan + 0.15 kg P05 pod;
  3. Hard stiffness gate: f1_worst (1.6 GPa / 1.27) >= 150.0 Hz (same Opus 5.6 v6.0 gate);
  4. Aerodynamic impact via sim1_network_pq (exit area +2.1% & grille l/d_h 2.16 -> 0.95).

Run:
  uv run --with gmsh --with numpy --with scipy --with cvxopt --with matplotlib python3 sim/sim3_p04_slim_fem.py
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import gmsh
import numpy as np

SIM_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SIM_DIR.parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from sim3_p04_v6_fem import (
    ReusableP04ModalSolver,
    assemble_c3d10_km,
    get_gmsh_tet10_edge_pairs,
    sha256_file,
)
from sim1_network_pq import (
    FanModel,
    ResistanceNetwork,
    build_fan_catalog,
    solve_operating_point,
)


def mesh_p04_slim(params: dict, spec: dict, lc_min: float = 4.8, lc_max: float = 11.5):
    """1:1 faithful OpenCASCADE solid geometry of P04_hub_grille_slim matching cad/generate_p04_slim.py."""
    hs = params["housing"]
    fg = params["fairing_and_grille"]
    ch = params["chamber"]
    vn = params["vane"]
    seal = params["seal"]
    fan = params["fan"]
    eb = params["electronics_bay"]

    r_out = float(hs["od"]) * 0.5
    r_in_lower = float(hs["p04_inner_r"])
    r_in_upper = float(spec["upper_shell_r_in_mm"])
    r_belt = float(hs["joint_belt_od"]) * 0.5
    belt_h = float(hs["joint_belt_half_h"])
    r_bolt = float(hs["outer_ear_bolt_r"])
    ear_r = float(hs["outer_ear_r"])
    ear_t = float(hs["outer_ear_p04_t"])
    ear_angles = [float(a) for a in hs["outer_ear_angles_deg"]]

    g_ri = float(seal["tongue_r_in"]) - float(seal["groove_side_clear"])
    g_ro = float(seal["tongue_r_out"]) + float(seal["groove_side_clear"])
    g_h = float(seal["tongue_h"]) + float(seal["groove_top_clear"])

    z_joint = float(vn["z_end"]) + 5.0
    z_fair_bot = float(vn["z_end"]) + 2.0
    fair_h = float(fg["fairing_h"])
    z_gr_bot_ref = z_fair_bot + fair_h
    z_gr_top = z_gr_bot_ref + float(fg["grille_depth"])
    z_mot = float(ch["motor_flange_z"])
    mot_t = float(fg["motor_plate_t"])
    z_mot_seat = z_mot + mot_t

    gr_depth_slim = float(spec["grille_depth_mm"])
    z_gr_bot_slim = z_gr_top - gr_depth_slim
    spoke_depth = float(spec["spoke_depth_mm"])
    z_spoke_bot = z_gr_top - spoke_depth
    dc_depth = float(spec["dc_spoke_depth_mm"])
    z_dc_bot = z_gr_top - dc_depth

    pod_bore_r = float(fg["pod_bore_d"]) * 0.5
    fair_r_top = float(fg["fairing_r_top"])
    fair_r_bot = float(fg["fairing_r_bot"])
    fair_wall_h = float(spec["fairing_wall_h_mm"])
    hub_r_out = float(fg["hub_tube_od"]) * 0.5
    hub_r_in = float(spec["hub_r_in_mm"])
    fillet_r = float(spec["motor_root_fillet_mm"])

    spoke_w = 0.5 * (float(spec["spoke_max_w_mm"]) + float(spec["spoke_te_w_mm"]))
    dc_spoke_w = float(fg["dc5525_spoke_w"])
    strut_w = 0.5 * (float(spec["strut_max_w_mm"]) + float(spec["strut_te_w_mm"]))
    strut_te_w = float(spec["strut_te_w_mm"])
    rib_t = float(spec["inner_rib_t_mm"])
    gus_t = float(spec["lower_gusset_t_mm"])

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("v6_p04_slim")
    occ = gmsh.model.occ

    def tube(ri, ro, z0, h):
        vo = occ.addCylinder(0, 0, z0, 0, 0, h, ro)
        vi = occ.addCylinder(0, 0, z0 - 0.5, 0, 0, h + 1.0, ri)
        return occ.cut([(3, vo)], [(3, vi)])[0][0][1]

    add_vols, sub_vols = [], []

    # Lower shell + OD250 belt (z=133..143) + taper (143..145.6) + slim upper shell (r_in=120.2, z=144.3..205)
    # Use a full-height inner cutout cylinder + taper cone so NO solid diaphragm can ever remain!
    z_belt_top = z_joint + belt_h
    taper_h = (r_belt - r_out) / math.tan(math.radians(44.0))
    if abs(r_in_upper - r_in_lower) > 0.05:
        z_in_taper_top = z_belt_top + (r_in_upper - r_in_lower) / math.tan(math.radians(35.0))
        add_vols.append(tube(r_in_lower, r_belt, z_joint, belt_h))
        co_b = occ.addCone(0, 0, z_belt_top - 0.2, 0, 0, taper_h + 0.4, r_belt, r_out)
        ci_b1 = occ.addCone(0, 0, z_belt_top - 0.5, 0, 0, (z_in_taper_top - z_belt_top) + 0.6, r_in_lower, r_in_upper)
        ci_b2 = occ.addCylinder(0, 0, z_in_taper_top - 0.1, 0, 0, taper_h + 2.0, r_in_upper)
        add_vols.append(occ.cut([(3, co_b)], [(3, ci_b1), (3, ci_b2)])[0][0][1])
        add_vols.append(tube(r_in_upper, r_out, z_in_taper_top - 0.2, z_gr_top - (z_in_taper_top - 0.2)))
    else:
        add_vols.append(tube(r_in_lower, r_out, z_joint, z_gr_top - z_joint))
        add_vols.append(tube(r_in_lower, r_belt, z_joint, belt_h))
        co_b = occ.addCone(0, 0, z_belt_top - 0.2, 0, 0, taper_h + 0.4, r_belt, r_out)
        ci_b = occ.addCylinder(0, 0, z_belt_top - 0.5, 0, 0, taper_h + 1.0, r_in_lower)
        add_vols.append(occ.cut([(3, co_b)], [(3, ci_b)])[0][0][1])

    # Real 3.5 mm deep tongue groove cut (100% frozen!)
    sub_vols.append(tube(g_ri, g_ro, z_joint - 0.5, g_h + 0.5))

    # 8 external M4 ears (100% frozen!)
    r_in_up = r_in_lower + 1.0
    r_top_out = r_out - 0.70
    r_tip = r_bolt + ear_r
    z_ear_top = z_joint + ear_t
    dz_taper = (r_tip - r_top_out) / math.tan(math.radians(42.0))
    for ang_deg in ear_angles:
        ang = math.radians(ang_deg)
        bx = occ.addBox(r_in_up, -ear_r, z_joint, r_bolt - r_in_up, 2.0 * ear_r, ear_t)
        cy = occ.addCylinder(r_bolt, 0.0, z_joint, 0, 0, ear_t, ear_r)
        ug_raw = occ.addBox(r_in_up, -ear_r * 0.88, z_ear_top - 0.2, r_tip - r_in_up, 1.76 * ear_r, dz_taper + 0.2)
        cutter = occ.addBox(r_tip, -ear_r - 2.0, z_ear_top, 30.0, 2.0 * ear_r + 4.0, 35.0)
        occ.rotate([(3, cutter)], r_tip, 0.0, z_ear_top, 0.0, 1.0, 0.0, -math.radians(42.0))
        ug_cut = occ.cut([(3, ug_raw)], [(3, cutter)])[0]
        ef, _ = occ.fuse([(3, bx)], [(3, cy)] + ug_cut)
        occ.rotate(ef, 0, 0, 0, 0, 0, 1, ang)
        add_vols.extend([tag for _, tag in ef])
        cx, cyp = r_bolt * math.cos(ang), r_bolt * math.sin(ang)
        sub_vols.append(occ.addCylinder(cx, cyp, z_joint - 1.0, 0, 0, ear_t + 2.0, 2.2))
        sub_vols.append(occ.addCylinder(cx, cyp, z_ear_top, 0, 0, dz_taper + 3.0, 4.8))

    # Full 25 mm P05 bayonet bore ring (100% frozen!) + inner funnel (48.5 -> 38.5 at 44 deg)
    add_vols.append(tube(pod_bore_r, fair_r_top, z_gr_bot_ref, z_gr_top - z_gr_bot_ref))
    z_fun_in_bot = z_gr_bot_ref - 1.0 - (pod_bore_r - hub_r_in) / math.tan(math.radians(44.0))
    f_out = occ.addCone(0, 0, z_fun_in_bot - 2.0, 0, 0, (z_gr_bot_ref - z_fun_in_bot) + 3.0, hub_r_out, fair_r_top)
    f_in = occ.addCone(0, 0, z_fun_in_bot - 2.5, 0, 0, (z_gr_bot_ref - z_fun_in_bot) + 4.0, hub_r_in, pod_bore_r)
    add_vols.append(occ.cut([(3, f_out)], [(3, f_in)])[0][0][1])

    # Fairing cone (outer r=53..93 frozen, horizontal wall dr=3.1 mm matching CAD 1:1!)
    fc_out = occ.addCone(0, 0, z_fair_bot, 0, 0, fair_h + 2.0, fair_r_bot, fair_r_top)
    fc_in = occ.addCone(0, 0, z_fair_bot - 0.5, 0, 0, fair_h + 3.0, fair_r_bot - fair_wall_h, fair_r_top - fair_wall_h)
    add_vols.append(occ.cut([(3, fc_out)], [(3, fc_in)])[0][0][1])

    # Hub tube (OD 86 frozen, r_in=38.5 mm, wall=4.5 mm) + flat 10.2 mm motor plate + 2.5 mm root fillet (NO dead 20.7 mm inner cone!)
    add_vols.append(tube(hub_r_in, hub_r_out, z_mot, (z_fun_in_bot + 1.0) - z_mot))
    add_vols.append(tube(16.0, hub_r_out, z_mot, mot_t))
    fillet_h = fillet_r / math.tan(math.radians(44.0))
    mf_out = occ.addCylinder(0, 0, z_mot_seat - 0.2, 0, 0, fillet_h + 0.4, hub_r_out)
    mf_in = occ.addCone(0, 0, z_mot_seat - 0.3, 0, 0, fillet_h + 0.6, hub_r_in - fillet_r, hub_r_in)
    add_vols.append(occ.cut([(3, mf_out)], [(3, mf_in)])[0][0][1])
    sub_vols.append(occ.addBox(-(hub_r_out + 2.0), -5.0, z_mot - 1.0, hub_r_out - 14.0, 10.0, float(fg["motor_wire_slot_h"]) + 1.0))

    # 4x M4 straight-through kidney slots in motor plate + shallow washer clearance through 2.5 mm root fillet
    r_pcd = float(fan["pcd"]) * 0.5
    adj = float(fg["motor_slot_adjust"])
    m4_cb_w = float(fg["m4_washer_slot_w"])
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        b_m4 = occ.addBox(r_pcd - adj - 2.2, -2.2, z_mot - 1.0, 2.0 * adj + 4.4, 4.4, mot_t + 2.5)
        b_cb = occ.addBox(r_pcd - adj - 0.5 * m4_cb_w, -0.5 * m4_cb_w, z_mot_seat, 2.0 * adj + m4_cb_w, m4_cb_w, fillet_h + 1.5)
        occ.rotate([(3, b_m4), (3, b_cb)], 0, 0, 0, 0, 0, 1, ang)
        sub_vols.extend([b_m4, b_cb])

    # 3x bayonet L-slots + 55 deg tab recess (100% frozen!)
    for ang_deg in [float(a) for a in eb["twist_lock_entry_angles_deg"]]:
        ang_l = math.radians(ang_deg - 10.0)
        slot_b = occ.addBox(pod_bore_r - 1.5, -10.5, z_gr_top - 12.0, 4.0, 21.0, 13.0)
        occ.rotate([(3, slot_b)], 0, 0, 0, 0, 0, 1, ang_l)
        sub_vols.append(slot_b)
    tab_b = occ.addBox(pod_bore_r - 1.5, -4.5, 200.0, 4.0, 9.0, 6.0)
    occ.rotate([(3, tab_b)], 0, 0, 0, 0, 0, 1, math.radians(float(eb["twist_lock_tab_angle_deg"])))
    sub_vols.append(tab_b)

    # 9 concentric grille rings x 1.2 mm wall x 11.0 mm slim depth
    pitch = float(fg["grille_pitch"])
    g_wall = float(fg["grille_wall"])
    r_c = float(fg["grille_r_in"]) + pitch
    while r_c + 0.5 * g_wall <= float(fg["grille_r_out"]) - 1.5:
        add_vols.append(tube(r_c - 0.5 * g_wall, r_c + 0.5 * g_wall, z_gr_bot_slim, gr_depth_slim))
        r_c += pitch

    # 12 radial spokes: 11x 11.2 mm slim + 180 deg 14.0 mm DC5525 spoke w/ 6.5x7.0 top groove
    for k in range(12):
        deg = k * 30.0
        ang = math.radians(deg)
        is_dc = abs(((deg - 180.0 + 180.0) % 360.0) - 180.0) < 1.0
        w = dc_spoke_w if is_dc else spoke_w
        zb = z_dc_bot if is_dc else z_spoke_bot
        zh = dc_depth if is_dc else spoke_depth
        b = occ.addBox(pod_bore_r + 0.5, -w / 2.0, zb, (r_in_upper + 1.2) - (pod_bore_r + 0.5), w, zh)
        occ.rotate([(3, b)], 0, 0, 0, 0, 0, 1, ang)
        add_vols.append(b)
        if is_dc:
            sub_vols.append(occ.addBox(-(r_out + 2.0), -3.25, z_gr_top - 7.0, (r_out - pod_bore_r) + 4.0, 6.5, 8.0))

    # 6 inner ribs + 6 lower gussets + 6 FULL-HEIGHT +/-12 deg diffuser struts (z=136.6..205.0)
    strut_skew_deg = float(fg.get("fairing_diffuser_strut_skew_deg", 0.0))
    for k in range(6):
        ang = math.radians((k + 0.5) * 60.0)
        rb = occ.addBox(hub_r_out - 2.0, -rib_t / 2.0, z_fair_bot + 1.0, fair_r_bot - hub_r_out + 1.0, rib_t, fair_h)
        occ.rotate([(3, rb)], 0, 0, 0, 0, 0, 1, ang)
        env_c = occ.addCone(0, 0, z_fair_bot, 0, 0, fair_h + 1.0, fair_r_bot - 0.5, fair_r_top - 0.5)
        add_vols.append(occ.intersect([(3, rb)], [(3, env_c)])[0][0][1])

        z_g0, z_g1 = 88.0, z_fair_bot + 1.5
        gb = occ.addBox(hub_r_out - 2.0, -gus_t / 2.0, z_g0, 45.0, gus_t, z_g1 - z_g0)
        occ.rotate([(3, gb)], 0, 0, 0, 0, 0, 1, ang)
        env_g = occ.addCone(
            0, 0, z_g0, 0, 0, (z_g1 - z_g0) + 1.0,
            hub_r_out - 0.5,
            min(fair_r_bot - fair_wall_h - 1.0, hub_r_out + (z_g1 - z_g0) * math.tan(math.radians(44.0))),
        )
        add_vols.append(occ.intersect([(3, gb)], [(3, env_g)])[0][0][1])

        z_st0, z_st1 = z_joint + 3.6, z_gr_bot_ref + 0.5
        sgn = 1.0 if (k % 2 == 0) else -1.0
        sb_lo = occ.addBox(45.0, -strut_w / 2.0, z_st0, 95.0, strut_w, z_st1 - z_st0)
        sb_hi = occ.addBox(51.3, -strut_te_w / 2.0, z_gr_bot_ref - 0.5, (r_in_upper + 1.4) - 51.3, strut_te_w, (z_gr_top - z_gr_bot_ref) + 0.5)
        for s_tag in (sb_lo, sb_hi):
            occ.rotate([(3, s_tag)], 85.0, 0.0, 0.0, 0, 0, 1, sgn * math.radians(strut_skew_deg))
            occ.rotate([(3, s_tag)], 0, 0, 0, 0, 0, 1, ang)
        oc_lo = occ.addCylinder(0, 0, z_st0 - 0.5, 0, 0, (z_st1 - z_st0) + 1.0, r_in_upper + 1.3)
        sb_lo_in = occ.intersect([(3, sb_lo)], [(3, oc_lo)])[0][0][1]
        cav_c = occ.addCone(0, 0, z_fair_bot - 0.5, 0, 0, fair_h + 3.0, fair_r_bot - fair_wall_h, fair_r_top - fair_wall_h)
        add_vols.append(occ.cut([(3, sb_lo_in)], [(3, cav_c)])[0][0][1])
        oc_hi = occ.addCylinder(0, 0, z_gr_bot_ref - 1.0, 0, 0, (z_gr_top - z_gr_bot_ref) + 2.0, r_in_upper + 1.3)
        sb_hi_in = occ.intersect([(3, sb_hi)], [(3, oc_hi)])[0][0][1]
        bore_c = occ.addCylinder(0, 0, z_gr_bot_ref - 1.0, 0, 0, (z_gr_top - z_gr_bot_ref) + 2.0, fair_r_top - 1.0)
        add_vols.append(occ.cut([(3, sb_hi_in)], [(3, bore_c)])[0][0][1])

    fused, _ = occ.fuse([(3, add_vols[0])], [(3, v) for v in add_vols[1:]])
    occ.cut(fused, [(3, v) for v in sub_vols])
    occ.synchronize()

    gmsh.option.setNumber("Mesh.CharacteristicLengthMin", min(lc_min, 3.6))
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


def compute_aero_comparison(params: dict, spec: dict) -> dict:
    """Compare aerodynamic operating points of original P04 vs P04_slim using sim1_network_pq."""
    fg = params["fairing_and_grille"]
    r_in = float(fg["grille_r_in"])
    r_out_orig = float(fg["grille_r_out"])
    r_out_slim = float(spec["upper_shell_r_in_mm"])

    A_orig_mm2 = math.pi * (r_out_orig ** 2 - r_in ** 2)
    A_slim_mm2 = math.pi * (r_out_slim ** 2 - r_in ** 2)
    area_gain_pct = (A_slim_mm2 - A_orig_mm2) / A_orig_mm2 * 100.0

    # Hydraulic diameter of concentric ring slot (pitch 7.0 - wall 1.2 = 5.8 mm -> d_h = 11.6 mm)
    slot_gap = float(fg["grille_pitch"]) - float(fg["grille_wall"])
    d_h = 2.0 * slot_gap
    l_orig = float(fg["grille_depth"])
    l_slim = float(spec["grille_depth_mm"])
    l_over_dh_orig = l_orig / d_h
    l_over_dh_slim = l_slim / d_h

    # Friction-loss delta in thick parallel grid (Idelchik Diagram 8-6):
    # K_friction = lambda_f * (l / d_h) / f_open^2, with lambda_f ~ 0.032 (3D printed PETG) and f_open ~ 0.72
    f_open = 0.72
    lambda_f = 0.032
    dk_friction = lambda_f * (l_over_dh_orig - l_over_dh_slim) / (f_open ** 2)  # positive reduction!

    fan_specs = build_fan_catalog()
    fan = FanModel(fan_specs["FLH175P_A2"])

    # Baseline v6.0.0 network
    net_orig = ResistanceNetwork(params)

    # Slim network (conservative: only count exit area gain; realistic: exit area + wetted friction reduction)
    params_slim = json.loads(json.dumps(params))
    params_slim["fairing_and_grille"]["grille_r_out"] = r_out_slim
    net_slim_cons = ResistanceNetwork(params_slim)
    k_grille_orig = float(params["simulation_feedback"]["k_grille"])
    net_slim_real = ResistanceNetwork(params_slim, overrides={"K_grille": max(1.0, k_grille_orig - dk_friction)})

    modes = {"sleep_17pct": 0.17, "high_76pct": 0.76, "boost_85pct": 0.85, "unlocked_100pct": 1.00}
    comp = {}
    for label, s in modes.items():
        o = solve_operating_point(fan, net_orig, s, f_mult=1.0)
        sc = solve_operating_point(fan, net_slim_cons, s, f_mult=1.0)
        sr = solve_operating_point(fan, net_slim_real, s, f_mult=1.0)
        comp[label] = {
            "orig_q_m3h": o["q_m3h"],
            "slim_conservative_q_m3h": sc["q_m3h"],
            "slim_realistic_q_m3h": sr["q_m3h"],
            "delta_q_realistic_m3h": round(sr["q_m3h"] - o["q_m3h"], 2),
            "orig_dp_grille_pa": o["breakdown_pa"]["grille"],
            "slim_dp_grille_pa": sr["breakdown_pa"]["grille"],
            "noise_dba": o["noise_dba"],
        }

    return {
        "exit_annular_area_orig_mm2": round(A_orig_mm2, 1),
        "exit_annular_area_slim_mm2": round(A_slim_mm2, 1),
        "exit_area_gain_pct": round(area_gain_pct, 2),
        "grille_depth_orig_mm": l_orig,
        "grille_depth_slim_mm": l_slim,
        "grille_l_over_dh_orig": round(l_over_dh_orig, 3),
        "grille_l_over_dh_slim": round(l_over_dh_slim, 3),
        "k_grille_friction_reduction_est": round(dk_friction, 3),
        "operating_points": comp,
    }


def main():
    params_path = PROJECT_ROOT / "config" / "params.json"
    slim_report_path = PROJECT_ROOT / "stl" / "P04_slim_A1" / "p04_slim_report.json"
    orig_fem_path = SIM_DIR / "sim3_p04_v6_results.json"
    out_json = SIM_DIR / "sim3_p04_slim_results.json"

    params = json.loads(params_path.read_text(encoding="utf-8"))
    params_sha = sha256_file(params_path)
    slim_report = json.loads(slim_report_path.read_text(encoding="utf-8"))
    spec = slim_report["slim_spec"]
    orig_fem = json.loads(orig_fem_path.read_text(encoding="utf-8"))

    hs, fan, vn, ch, seal = params["housing"], params["fan"], params["vane"], params["chamber"], params["seal"]
    z_joint = float(vn["z_end"]) + 5.0
    z_mot = float(ch["motor_flange_z"])
    r_bolt = float(hs["outer_ear_bolt_r"])
    ear_centers = [(r_bolt * math.cos(math.radians(float(a))), r_bolt * math.sin(math.radians(float(a)))) for a in hs["outer_ear_angles_deg"]]
    g_ri = float(seal["tongue_r_in"]) - float(seal["groove_side_clear"])
    g_ro = float(seal["tongue_r_out"]) + float(seal["groove_side_clear"])

    fan_mass_kg = float(fan["mass_kg"])
    sf = fan_mass_kg / 0.90
    Ixx_f, Izz_f, z_cg_f, pod_m = 0.001574 * sf, 0.0024336 * sf, z_mot - 35.0, 0.15

    def classify_slim(pts):
        cl, uz, fl, pr = [], [], [], []
        for idx, (x, y, z) in enumerate(pts):
            r = math.hypot(x, y)
            if z <= z_joint + 2.2 and r >= 119.0:
                if any(math.hypot(x - bx, y - by) <= 5.0 for bx, by in ear_centers):
                    cl.append(idx)
                elif z <= z_joint + 0.8 and ((119.2 <= r <= g_ri + 0.05) or (g_ro - 0.05 <= r <= 125.2)):
                    uz.append(idx)
            if z <= z_mot + 1.2 and r <= 37.2:
                fl.append(idx)
            if z >= 180.0 and 48.0 <= r <= 53.5:
                pr.append(idx)
        return cl, uz, fl, pr

    print("=== Step 1: P04_slim 3D C3D10 Modal FEM (Base Mesh) ===", flush=True)
    t0 = time.time()
    c_base, t_base, ep_base = mesh_p04_slim(params, spec, lc_min=4.8, lc_max=11.5)
    n_nodes_b, n_tets_b = len(c_base), len(t_base)
    # Compute exact FEM solid volume from unit-density mass matrix trace / 3 (catches any OCC boolean plug!)
    Ku_b, Mu_b = assemble_c3d10_km(c_base, t_base, ep_base)
    fem_vol_cm3 = float(Mu_b.sum()) / 3.0 / 1000.0
    stl_vol_cm3 = float(slim_report["volume_summary"]["slim_p04_cm3"])
    vol_err_pct = abs(fem_vol_cm3 - stl_vol_cm3) / stl_vol_cm3 * 100.0
    print(f"  P04_slim base mesh: {n_nodes_b} nodes, {n_tets_b} C3D10 tets ({time.time()-t0:.1f}s) | FEM_vol={fem_vol_cm3:.2f} vs STL_vol={stl_vol_cm3:.2f} cm3 (diff={vol_err_pct:.2f}%)", flush=True)
    assert vol_err_pct < 5.0, f"FEM solid volume mismatch vs STL: {fem_vol_cm3:.2f} vs {stl_vol_cm3:.2f} cm3 ({vol_err_pct:.2f}%)!"
    cl_b, uz_b, fl_b, pr_b = classify_slim(c_base)
    print(f"  BC nodes: 8-ears={len(cl_b)}, uz_ring={len(uz_b)}, motor_flange={len(fl_b)}, pod_ring={len(pr_b)}", flush=True)

    solver_hc = ReusableP04ModalSolver(c_base, Ku_b, Mu_b, cl_b, uz_b, fl_b, z_motor_cg=z_cg_f)
    b_w = solver_hc.solve(1600.0, 1.27, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr_b, pod_m)
    b_n = solver_hc.solve(1800.0, 1.15, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr_b, pod_m)
    b_s = solver_hc.solve(2000.0, 1.05, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr_b, pod_m)
    del solver_hc

    solver_ears = ReusableP04ModalSolver(c_base, Ku_b, Mu_b, cl_b, [], fl_b, z_motor_cg=z_cg_f)
    b_ears = solver_ears.solve(1600.0, 1.27, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr_b, pod_m)
    del solver_ears, Ku_b, Mu_b, c_base, t_base

    print("\n=== Step 2: P04_slim Mesh Independence Check (Fine Mesh) ===", flush=True)
    t0 = time.time()
    c_fine, t_fine, ep_fine = mesh_p04_slim(params, spec, lc_min=3.8, lc_max=9.0)
    n_nodes_f, n_tets_f = len(c_fine), len(t_fine)
    Ku_f, Mu_f = assemble_c3d10_km(c_fine, t_fine, ep_fine)
    fem_vol_f_cm3 = float(Mu_f.sum()) / 3.0 / 1000.0
    vol_err_f_pct = abs(fem_vol_f_cm3 - stl_vol_cm3) / stl_vol_cm3 * 100.0
    print(f"  P04_slim fine mesh: {n_nodes_f} nodes, {n_tets_f} C3D10 tets ({time.time()-t0:.1f}s) | FEM_vol={fem_vol_f_cm3:.2f} vs STL_vol={stl_vol_cm3:.2f} cm3 (diff={vol_err_f_pct:.2f}%)", flush=True)
    assert vol_err_f_pct < 5.0, f"Fine FEM solid volume mismatch vs STL: {fem_vol_f_cm3:.2f} vs {stl_vol_cm3:.2f} cm3 ({vol_err_f_pct:.2f}%)!"
    cl_f, uz_f, fl_f, pr_f = classify_slim(c_fine)

    solver_f = ReusableP04ModalSolver(c_fine, Ku_f, Mu_f, cl_f, uz_f, fl_f, z_motor_cg=z_cg_f)
    f_w = solver_f.solve(1600.0, 1.27, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr_f, pod_m)
    f_n = solver_f.solve(1800.0, 1.15, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr_f, pod_m)
    del solver_f

    solver_fe = ReusableP04ModalSolver(c_fine, Ku_f, Mu_f, cl_f, [], fl_f, z_motor_cg=z_cg_f)
    f_ears = solver_fe.solve(1600.0, 1.27, fan_mass_kg, Ixx_f, Ixx_f, Izz_f, pr_f, pod_m)
    del solver_fe, Ku_f, Mu_f, c_fine, t_fine

    diff_w = round(abs(f_w["f1_hz"] - b_w["f1_hz"]) / f_w["f1_hz"] * 100.0, 2)
    diff_n = round(abs(f_n["f1_hz"] - b_n["f1_hz"]) / f_n["f1_hz"] * 100.0, 2)
    diff_e = round(abs(f_ears["f1_hz"] - b_ears["f1_hz"]) / f_ears["f1_hz"] * 100.0, 2)

    f1_w_cons = min(b_w["f1_hz"], f_w["f1_hz"])
    f1_n_cons = min(b_n["f1_hz"], f_n["f1_hz"])
    f1_e_cons = min(b_ears["f1_hz"], f_ears["f1_hz"])

    orig_w = float(orig_fem["criteria"]["f1_worst_petg_conservative_hz"])
    orig_n = float(orig_fem["criteria"]["f1_nominal_petg_conservative_hz"])
    orig_e = float(orig_fem["criteria"]["f1_worst_8ears_only_hz"])

    aero = compute_aero_comparison(params, spec)

    out = {
        "schema_version": params.get("schema_version", "6.0.0"),
        "params_sha256": params_sha,
        "p04_slim_stl_sha256": slim_report["stl_sha256"],
        "slim_spec": spec,
        "volume_summary": slim_report["volume_summary"],
        "base_mesh": {
            "n_nodes": n_nodes_b,
            "n_tets": n_tets_b,
            "fem_vol_cm3": round(fem_vol_cm3, 2),
            "fem_vs_stl_vol_diff_pct": round(vol_err_pct, 2),
            "petg_worst_with_pod": b_w,
            "petg_nominal_with_pod": b_n,
            "petg_stiff_with_pod": b_s,
            "petg_worst_8ears_only": b_ears,
        },
        "fine_mesh": {
            "n_nodes": n_nodes_f,
            "n_tets": n_tets_f,
            "fem_vol_cm3": round(fem_vol_f_cm3, 2),
            "fem_vs_stl_vol_diff_pct": round(vol_err_f_pct, 2),
            "petg_worst_with_pod": f_w,
            "petg_nominal_with_pod": f_n,
            "petg_worst_8ears_only": f_ears,
            "mesh_diff_worst_pct": diff_w,
            "mesh_diff_nominal_pct": diff_n,
            "mesh_diff_8ears_only_pct": diff_e,
            "mesh_independence_pass_lt_3pct": bool(max(diff_w, diff_n, diff_e) < 3.0),
        },
        "comparison_vs_orig_p04": {
            "orig_f1_worst_hz": orig_w,
            "slim_f1_worst_hz": f1_w_cons,
            "delta_f1_worst_hz": round(f1_w_cons - orig_w, 2),
            "orig_f1_nominal_hz": orig_n,
            "slim_f1_nominal_hz": f1_n_cons,
            "delta_f1_nominal_hz": round(f1_n_cons - orig_n, 2),
            "orig_f1_8ears_only_hz": orig_e,
            "slim_f1_8ears_only_hz": f1_e_cons,
            "delta_f1_8ears_only_hz": round(f1_e_cons - orig_e, 2),
        },
        "aerodynamics_comparison": aero,
        "criteria": {
            "f1_worst_petg_conservative_hz": f1_w_cons,
            "f1_nominal_petg_conservative_hz": f1_n_cons,
            "f1_worst_8ears_only_hz": f1_e_cons,
            "opus_v6_gate_f1_ge_150hz": bool(f1_w_cons >= 150.0),
            "pass_safe_cap_3350rpm_2p5x_139p6hz": bool(f1_w_cons >= 139.6),
            "aero_equal_or_better": bool(aero["exit_area_gain_pct"] >= 0.0 and aero["k_grille_friction_reduction_est"] > 0.0),
            "all_performance_gates_pass": bool(
                f1_w_cons >= 150.0
                and max(diff_w, diff_n, diff_e) < 3.0
                and aero["exit_area_gain_pct"] >= 0.0
                and aero["k_grille_friction_reduction_est"] > 0.0
            ),
        },
    }
    out_json.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("\n=== SUMMARY: P04_slim vs Original P04 ===", flush=True)
    print(f"  Solid vol:   {slim_report['volume_summary']['orig_p04_cm3']} -> {slim_report['volume_summary']['slim_p04_cm3']} cm3 (-{slim_report['volume_summary']['saved_pct']}%)", flush=True)
    print(f"  f1_worst:    {orig_w:.2f} Hz -> {f1_w_cons:.2f} Hz (delta {f1_w_cons - orig_w:+.2f} Hz) | gate >= 150 Hz: {f1_w_cons >= 150.0}", flush=True)
    print(f"  f1_nominal:  {orig_n:.2f} Hz -> {f1_n_cons:.2f} Hz (delta {f1_n_cons - orig_n:+.2f} Hz)", flush=True)
    print(f"  f1_8ears:    {orig_e:.2f} Hz -> {f1_e_cons:.2f} Hz (delta {f1_e_cons - orig_e:+.2f} Hz)", flush=True)
    print(f"  mesh_diff:   max={max(diff_w, diff_n, diff_e):.2f}% (< 3.0%: {max(diff_w, diff_n, diff_e) < 3.0})", flush=True)
    print(f"  Aero exit:   +{aero['exit_area_gain_pct']:.2f}% area | l/d_h {aero['grille_l_over_dh_orig']} -> {aero['grille_l_over_dh_slim']} | 85% Q: {aero['operating_points']['boost_85pct']['orig_q_m3h']} -> {aero['operating_points']['boost_85pct']['slim_realistic_q_m3h']} m3/h", flush=True)
    print(f"  Saved:       {out_json}", flush=True)


if __name__ == "__main__":
    main()
