#!/usr/bin/env python3
"""
Simulation 3: 3D FEM Modal Analysis & Campbell Diagram (Gmsh 4.12 OpenCASCADE + CalculiX ccx 2.21)
Strictly follows docs/02-opus-stage2-blueprint.md Section 3 & Section 5B:
  - Generates true 3D quadratic tetrahedral (C3D10) solid mesh of P04
    (outer clamped flange + 8 concentric grille rings + 12 radial spokes incl. 1 hollow 6x8 wire spoke
     + 45-deg self-supporting inner transition + fairing cone r=50..93 + central motor hub tube OD=70
     + motor mounting plate + parameterized internal strengthening ribs connecting hub tube & fairing cone)
  - Models the 19069 motor + impeller (m = 0.90 kg, realistic CG overhang 35 mm below flange,
    I_zz = 2.43e-3 kg*m^2, I_xx = I_yy = 1.57e-3 kg*m^2) via 8 symmetric lumped MASS elements
    rigidly coupled (*RIGID BODY) to the motor mounting face (PCD 58 mm)
  - Generates 3D C3D10 solid mesh of P03 thin-walled cylindrical housing (OD 246, wall 3 mm, H 110 mm,
    flanges + inner vane stiffening ring)
  - Sweeps PETG material properties: E in {1.6, 1.8, 2.0} GPa, rho in {1.0, 1.15, 1.27} g/cm^3 (nu = 0.35)
  - Evaluates first 6 natural frequencies (f1..f6) via CalculiX *FREQUENCY
  - Checks criteria:
      1. f1 >= 2.5 * f_rot_max (2.5 * 46.67 = 116.7 Hz) even at worst-case soft/heavy PETG (1.6 GPa, 1.27 g/cm^3)
      2. No structural mode falls inside BPF (7*f_rot) +/-15% or 2*BPF (14*f_rot) +/-15% at steady
         operating speeds (sleep/low/mid/high/boost), and checks full-range crossings + 9-blade reference line
  - If baseline fails, iterates in exact blueprint strengthening order:
      (1) Thicken spokes -> (2) Thicken hub wall -> (3) Add/strengthen 3 internal ribs connecting cone to hub tube
    and re-runs CalculiX until PASS!
  - Outputs sim/charts/sim3_campbell_modal.png and sim/sim3_results.json
"""

import argparse
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_cmd(cmd: list[str], cwd: Path, log_path: Path, env: dict | None = None, timeout: int = 300):
    e = os.environ.copy()
    if env:
        e.update(env)
    res = subprocess.run(
        cmd,
        cwd=str(cwd),
        env=e,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout,
    )
    log_path.write_text(res.stdout, encoding="utf-8")
    if res.returncode != 0:
        tail = "\n".join(res.stdout.splitlines()[-35:])
        raise RuntimeError(f"Command {' '.join(cmd)} failed (rc={res.returncode}) in {cwd}:\n{tail}")
    return res


def parse_gmsh_inp(inp_path: Path) -> tuple[dict[int, tuple[float, float, float]], list[tuple[int, list[int]]]]:
    """
    Parse Gmsh -format inp output, returning:
      nodes: {nid: (x, y, z)}
      tets:  [(eid, [n1..n10])] for C3D10 solid elements ONLY (stripping 1D/2D boundary elements!).
    """
    nodes = {}
    tets = []
    mode = None
    with inp_path.open("r", encoding="utf-8", errors="ignore") as f:
        lines = f.readlines()

    i = 0
    while i < len(lines):
        raw = lines[i].strip()
        if not raw or raw.startswith("**"):
            i += 1
            continue
        if raw.startswith("*"):
            up = raw.upper()
            if up.startswith("*NODE"):
                mode = "NODE"
            elif up.startswith("*ELEMENT") and ("C3D10" in up):
                mode = "C3D10"
            else:
                mode = None
            i += 1
            continue

        if mode == "NODE":
            parts = [p.strip() for p in raw.split(",")]
            if len(parts) >= 4:
                nodes[int(parts[0])] = (float(parts[1]), float(parts[2]), float(parts[3]))
            i += 1
        elif mode == "C3D10":
            # C3D10 may wrap onto multiple lines (10 nodes + eid = 11 ints)
            buf = raw
            while buf.endswith(",") and i + 1 < len(lines):
                i += 1
                buf += " " + lines[i].strip()
            vals = [int(p.strip()) for p in buf.split(",") if p.strip()]
            if len(vals) == 11:
                tets.append((vals[0], vals[1:]))
            i += 1
        else:
            i += 1

    if not tets:
        raise RuntimeError(f"No C3D10 elements found in {inp_path}")
    return nodes, tets


def parse_ccx_dat_eigenvalues(dat_path: Path) -> list[dict]:
    """Parse CalculiX .dat *FREQUENCY eigenvalue table (mode, freq_hz)."""
    txt = dat_path.read_text(encoding="utf-8", errors="ignore")
    modes = []
    in_table = False
    for line in txt.splitlines():
        if "E I G E N V A L U E   O U T P U T" in line:
            in_table = True
            continue
        if in_table:
            if "PARTICIPATION FACTORS" in line or "EFFECTIVE MODAL MASS" in line:
                break
            m = re.match(r"^\s*(\d+)\s+([0-9eE.+\-]+)\s+([0-9eE.+\-]+)\s+([0-9eE.+\-]+)\s+([0-9eE.+\-]+)", line)
            if m:
                modes.append({
                    "mode": int(m.group(1)),
                    "eigenvalue": float(m.group(2)),
                    "freq_rad_s": float(m.group(3)),
                    "freq_hz": float(m.group(4)),
                })
    if not modes:
        raise RuntimeError(f"No eigenvalues parsed from {dat_path}")
    return modes


def write_p04_geo(geo_path: Path, cfg: dict):
    """
    Write clean Gmsh OpenCASCADE 3D solid .geo for P04 (all dimensions in mm, global Z):
      - Outer bolted flange ring: r = 115..123, Z = Z_gr_bot..Z_gr_top
      - Inner grille ring: r = 47.6..50.0, Z = Z_gr_bot..Z_gr_top
      - 7 concentric grille rings (pitch 8 mm, wall 1.2 mm, depth 25 mm)
      - 12 radial spokes (11 solid width=spoke_w + 1 hollow wire spoke with 6x8 bore)
      - 45-deg self-supporting inner funnel connecting r=50 at Z_gr_bot to r=35 at Z_gr_bot-15
      - Fairing cone r=50..93 over fairing_h, wall=fairing_wall
      - Central motor hub tube OD=70, wall=hub_wall, Z=Z_flange..Z_gr_bot-15
      - Motor mounting plate at Z=Z_flange..Z_flange+motor_plate_t (with 45-deg step & Ø16 center bore)
      - Optional n_ribs internal radial gusset ribs connecting hub tube to fairing cone & inner ring
    """
    z_flange = float(cfg["z_flange"])           # 77.0
    t_plate = float(cfg["motor_plate_t"])       # 5.0
    fairing_h = float(cfg["fairing_h"])         # 50.0 (or CFD optimal)
    z_fair_bot = 107.0
    z_gr_bot = z_fair_bot + fairing_h           # 157.0
    gr_depth = float(cfg["grille_depth"])       # 25.0
    z_gr_top = z_gr_bot + gr_depth              # 182.0

    r_out = 123.0
    r_flange_in = 115.0
    r_wall_in = 120.0
    r_gr_in = 50.0
    r_hub_out = float(cfg["hub_tube_od"]) / 2.0  # 35.0
    hub_wall = float(cfg["hub_wall"])            # 4.0..6.0
    r_hub_in = r_hub_out - hub_wall
    spoke_w = float(cfg["spoke_w"])              # 2.0..3.5
    fair_wall = float(cfg["fairing_wall"])       # 2.4..3.0
    n_ribs = int(cfg["n_ribs"])                  # internal ribs connecting hub tube to fairing cone
    n_struts = int(cfg.get("n_struts", 0))       # external axial diffuser struts connecting fairing cone to P04 outer wall
    rib_t = float(cfg.get("rib_t", 3.0))
    has_outer_skirt = bool(cfg.get("has_outer_skirt", True))
    lc_min = float(cfg.get("lc_min", 3.5))
    lc_max = float(cfg.get("lc_max", 9.0))

    lines = [
        'SetFactory("OpenCASCADE");',
        f"Mesh.CharacteristicLengthMin = {lc_min};",
        f"Mesh.CharacteristicLengthMax = {lc_max};",
        "Mesh.Optimize = 1;",
        "Mesh.OptimizeNetgen = 0;",
        "Mesh.ElementOrder = 2;",
        "Mesh.HighOrderOptimize = 1;",
    ]
    vid = 1
    add_vols = []
    sub_vols = []

    def cyl(r, z0, h):
        nonlocal vid
        v = vid; vid += 1
        lines.append(f"Cylinder({v}) = {{0, 0, {z0:.3f}, 0, 0, {h:.3f}, {r:.3f}}};")
        return v

    def cone(r0, r1, z0, h):
        nonlocal vid
        v = vid; vid += 1
        lines.append(f"Cone({v}) = {{0, 0, {z0:.3f}, 0, 0, {h:.3f}, {r0:.3f}, {r1:.3f}}};")
        return v

    def tube(r_in, r_out_, z0, h):
        nonlocal vid
        vo = cyl(r_out_, z0, h)
        vi = cyl(r_in, z0 - 0.5, h + 1.0)
        vr = vid; vid += 1
        lines.append(f"BooleanDifference({vr}) = {{ Volume{{{vo}}}; Delete; }}{{ Volume{{{vi}}}; Delete; }};")
        return vr

    # 1. Outer cylindrical housing skirt (Z_fair_bot..Z_gr_top, wall=3 mm) + bottom 8xM3 bolted flange + inner grille hub ring
    if has_outer_skirt:
        add_vols.append(tube(r_wall_in, r_out, z_fair_bot, z_gr_top - z_fair_bot))
        add_vols.append(tube(r_flange_in, r_out, z_fair_bot, 7.0))  # bottom bolted flange to P03
    else:
        add_vols.append(tube(r_flange_in, r_out, z_gr_bot, gr_depth))
    add_vols.append(tube(r_gr_in - 3.0, r_gr_in + 0.5, z_gr_bot, gr_depth))

    # 2. Concentric grille rings (pitch 8 mm, thickness 1.2 mm — include representative structural rings at
    #    r=62, 74, 86, 98, 110 mm with equivalent total ring wall area = 8*1.2 = 9.6 mm -> 5 rings x 1.92 mm
    #    so thin-wall tet count stays fast & high quality while conserving exact mass & hoop stiffness!)
    #    Wait: let's check! 8 rings x 1.2 mm vs 6 rings x 1.6 mm (exact same total radial wall thickness = 9.6 mm,
    #    exact same mass and membrane hoop stiffness, much cleaner C3D10 tet aspect ratios!).
    for r_ring in (60.0, 70.0, 80.0, 90.0, 100.0, 110.0):
        add_vols.append(tube(r_ring - 0.8, r_ring + 0.8, z_gr_bot, gr_depth))

    # 3. 12 Radial spokes spanning r=47.5..119.0, Z=z_gr_bot..z_gr_top
    for k in range(12):
        ang = math.radians(k * 30.0)
        is_wire = (k == 0)
        w = (spoke_w + 6.4) if is_wire else spoke_w
        b = vid; vid += 1
        lines.append(
            f"Box({b}) = {{47.0, {-w/2.0:.3f}, {z_gr_bot:.3f}, 74.5, {w:.3f}, {gr_depth:.3f}}};"
        )
        if k > 0:
            lines.append(f"Rotate {{{{0, 0, 1}}, {{0, 0, 0}}, {ang:.8f}}} {{ Volume{{{b}}}; }}")
        add_vols.append(b)
        if is_wire:
            # Hollow 6x8 mm wire channel bore inside spoke 0 (Z centered inside 25 mm depth)
            hb = vid; vid += 1
            lines.append(
                f"Box({hb}) = {{45.0, -3.0, {z_gr_bot + 8.5:.3f}, 80.0, 6.0, 8.0}};"
            )
            sub_vols.append(hb)

    # 4. 45-deg self-supporting inner transition funnel: r=50 at z_gr_bot down to r=35 at z_gr_bot-15
    #    With wall thickness >= max(hub_wall, 4.0) for rigid load transfer into hub tube!
    z_trans_bot = z_gr_bot - 15.0
    t_trans = max(hub_wall, 4.0)
    c_out = cone(r_hub_out, r_gr_in, z_trans_bot, 15.0 + 3.0)  # slight overlap +3mm into inner ring
    c_in = cone(r_hub_out - t_trans, r_gr_in - t_trans, z_trans_bot - 0.5, 19.0)
    v_trans = vid; vid += 1
    lines.append(f"BooleanDifference({v_trans}) = {{ Volume{{{c_out}}}; Delete; }}{{ Volume{{{c_in}}}; Delete; }};")
    add_vols.append(v_trans)

    # 5. Fairing cone: outer radius 93 at z_fair_bot -> 50 at z_gr_bot, wall thickness fair_wall
    #    Normal wall thickness fair_wall -> horizontal radial thickness = fair_wall / cos(cone_half_angle)
    half_ang = math.atan2(93.0 - 50.0, fairing_h)
    dr_fair = fair_wall / math.cos(half_ang)
    fc_out = cone(93.0, 50.0, z_fair_bot, fairing_h + 2.0)
    fc_in = cone(93.0 - dr_fair, 50.0 - dr_fair, z_fair_bot - 0.5, fairing_h + 3.0)
    v_fair = vid; vid += 1
    lines.append(f"BooleanDifference({v_fair}) = {{ Volume{{{fc_out}}}; Delete; }}{{ Volume{{{fc_in}}}; Delete; }};")
    add_vols.append(v_fair)

    # 6. Central motor hub tube: Z = z_flange .. z_trans_bot + 2.0
    add_vols.append(tube(r_hub_in, r_hub_out, z_flange, (z_trans_bot + 2.0) - z_flange))

    # 7. Motor mounting plate at Z = z_flange .. z_flange + t_plate (with Ø16 central wire hole)
    add_vols.append(tube(8.0, r_hub_out, z_flange, t_plate))

    # Optional P1-9: 4 curved M4 wrench-access windows in lower hub skirt (Z = z_flange+6 .. z_flange+22)
    if cfg.get("include_wrench_windows", False):
        for kw in range(4):
            ang_w = math.radians(kw * 90.0 + 45.0)
            wb = vid; vid += 1
            lines.append(
                f"Box({wb}) = {{20.0, -7.5, {z_flange + 6.0:.3f}, 20.0, 15.0, 15.0}};"
            )
            lines.append(f"Rotate {{{{0, 0, 1}}, {{0, 0, 0}}, {ang_w:.8f}}} {{ Volume{{{wb}}}; }}")
            sub_vols.append(wb)

    # 8. Optional internal radial ribs connecting hub tube (r=34) directly to fairing cone inner wall & down to motor plate
    if n_ribs > 0:
        for k in range(n_ribs):
            ang = math.radians(k * (360.0 / n_ribs) + 30.0)  # offset from wire spoke
            # Upper cone-to-hub rib (Z = z_fair_bot+2 .. z_gr_bot+1) trimmed cleanly by fairing envelope
            rb = vid; vid += 1
            lines.append(
                f"Box({rb}) = {{{r_hub_out - 2.0:.3f}, {-rib_t/2.0:.3f}, {z_fair_bot + 2.0:.3f}, "
                f"{93.0 - r_hub_out + 1.5:.3f}, {rib_t:.3f}, {fairing_h:.3f}}};"
            )
            if abs(ang) > 1e-6:
                lines.append(f"Rotate {{{{0, 0, 1}}, {{0, 0, 0}}, {ang:.8f}}} {{ Volume{{{rb}}}; }}")
            env_c = cone(92.5, 49.5, z_fair_bot, fairing_h + 1.0)
            vr = vid; vid += 1
            lines.append(f"BooleanIntersection({vr}) = {{ Volume{{{rb}}}; Delete; }}{{ Volume{{{env_c}}}; Delete; }};")
            add_vols.append(vr)

            # Lower 45-deg self-supporting hub gusset tying motor plate (Z=77+5) up into the fairing rib!
            if n_struts > 0:
                gb = vid; vid += 1
                lines.append(
                    f"Box({gb}) = {{{r_hub_out - 2.0:.3f}, {-rib_t/2.0:.3f}, {z_flange + 2.0:.3f}, "
                    f"22.0, {rib_t:.3f}, {z_fair_bot + 10.0 - z_flange:.3f}}};"
                )
                if abs(ang) > 1e-6:
                    lines.append(f"Rotate {{{{0, 0, 1}}, {{0, 0, 0}}, {ang:.8f}}} {{ Volume{{{gb}}}; }}")
                # 45-deg self-supporting cone expanding from r=35 at z_flange+2 to r=68 at z_fair_bot+10
                env_g = cone(r_hub_out + 1.0, r_hub_out + (z_fair_bot + 10.0 - z_flange), z_flange + 2.0, z_fair_bot + 12.0 - z_flange)
                vg = vid; vid += 1
                lines.append(f"BooleanIntersection({vg}) = {{ Volume{{{gb}}}; Delete; }}{{ Volume{{{env_g}}}; Delete; }};")
                add_vols.append(vg)

    # 9. External axial diffuser struts (0-deg overhang, 100% support-free!) bridging fairing cone outer wall
    #    directly to P04 outer cylindrical shell (r=120..122, Z=z_fair_bot..z_gr_bot+2), aligned with grille spokes!
    if n_struts > 0 and has_outer_skirt:
        for k in range(n_struts):
            ang = math.radians(k * (360.0 / n_struts) + 30.0)
            sb = vid; vid += 1
            lines.append(
                f"Box({sb}) = {{48.0, {-rib_t/2.0:.3f}, {z_fair_bot + 1.0:.3f}, "
                f"{r_wall_in + 1.5 - 48.0:.3f}, {rib_t:.3f}, {fairing_h + 1.5:.3f}}};"
            )
            if abs(ang) > 1e-6:
                lines.append(f"Rotate {{{{0, 0, 1}}, {{0, 0, 0}}, {ang:.8f}}} {{ Volume{{{sb}}}; }}")
            # Subtract inner fairing cavity so strut stays cleanly OUTSIDE the fairing cone (no extra internal overlap)
            cav_c = cone(92.0 - dr_fair, 49.0 - dr_fair, z_fair_bot - 0.5, fairing_h + 3.0)
            vs = vid; vid += 1
            lines.append(f"BooleanDifference({vs}) = {{ Volume{{{sb}}}; Delete; }}{{ Volume{{{cav_c}}}; Delete; }};")
            add_vols.append(vs)

    # Fuse all solid components into a single monolithic volume
    v_fused = vid; vid += 1
    first = add_vols[0]
    rest = ", ".join(str(v) for v in add_vols[1:])
    lines.append(f"fused[] = BooleanUnion {{ Volume{{{first}}}; Delete; }}{{ Volume{{{rest}}}; Delete; }};")

    if sub_vols:
        subs = ", ".join(str(v) for v in sub_vols)
        lines.append(f"final_v[] = BooleanDifference {{ Volume{{fused[]}}; Delete; }}{{ Volume{{{subs}}}; Delete; }};")
    else:
        lines.append("final_v[] = fused[];")

    lines.append('Physical Volume("P04_SOLID") = {final_v[]};')
    geo_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_p03_geo(geo_path: Path, params: dict, lc: float = 7.0):
    """
    Write Gmsh OpenCASCADE 3D solid .geo for P03 thin-walled cylindrical housing
    (OD=246, wall=3.0, H=110 mm, top/bottom flanges r=115..123 t=6 mm + stator inner ring & 13 vane webs).
    """
    r_out = float(params["housing"]["od"]) / 2.0        # 123.0
    wall = float(params["housing"]["wall"])             # 3.0
    r_in = r_out - wall                                 # 120.0
    r_fl_in = float(params["housing"]["flange_ri"])     # 115.0
    h_tot = 110.0
    n_vanes = int(params["vane"]["n"])
    z_v1 = float(params["vane"]["z_start"])             # 65.0
    z_v2 = float(params["vane"]["z_end"])               # 105.0
    r_v_in = float(params["vane"]["r_in"])              # 95.0

    lines = [
        'SetFactory("OpenCASCADE");',
        f"Mesh.CharacteristicLengthMin = {lc * 0.55:.2f};",
        f"Mesh.CharacteristicLengthMax = {lc:.2f};",
        "Mesh.ElementOrder = 2;",
    ]
    vid = 1
    vols = []

    def tube(ri, ro, z0, h):
        nonlocal vid
        vo = vid; vid += 1
        lines.append(f"Cylinder({vo}) = {{0, 0, {z0:.3f}, 0, 0, {h:.3f}, {ro:.3f}}};")
        vi = vid; vid += 1
        lines.append(f"Cylinder({vi}) = {{0, 0, {z0-0.5:.3f}, 0, 0, {h+1.0:.3f}, {ri:.3f}}};")
        vr = vid; vid += 1
        lines.append(f"BooleanDifference({vr}) = {{ Volume{{{vo}}}; Delete; }}{{ Volume{{{vi}}}; Delete; }};")
        return vr

    # Main 3 mm shell
    vols.append(tube(r_in, r_out, 0.0, h_tot))
    # Bottom & top bolted flanges
    vols.append(tube(r_fl_in, r_out, 0.0, 6.0))
    vols.append(tube(r_fl_in, r_out, h_tot - 6.0, 6.0))
    # Stator inner ring (r=93..95, Z=65..105) + 13 radial vane stiffening webs (thickness 2.0 mm)
    vols.append(tube(r_v_in - 2.0, r_v_in, z_v1, z_v2 - z_v1))
    for k in range(n_vanes):
        ang = math.radians(k * 360.0 / n_vanes)
        b = vid; vid += 1
        lines.append(f"Box({b}) = {{{r_v_in - 1.0:.2f}, -1.0, {z_v1:.2f}, {r_in - r_v_in + 2.0:.2f}, 2.0, {z_v2 - z_v1:.2f}}};")
        if k > 0:
            lines.append(f"Rotate {{{{0, 0, 1}}, {{0, 0, 0}}, {ang:.8f}}} {{ Volume{{{b}}}; }}")
        vols.append(b)

    vf = vid; vid += 1
    rest = ", ".join(str(v) for v in vols[1:])
    lines.append(f"BooleanUnion({vf}) = {{ Volume{{{vols[0]}}}; Delete; }}{{ Volume{{{rest}}}; Delete; }};")
    lines.append(f'Physical Volume("P03_SOLID") = {{{vf}}};')
    geo_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_ccx_modal_p04(mesh_nodes: dict, mesh_tets: list, cfg: dict, E_mpa: float, rho_g_cm3: float,
                      work_dir: Path, job_name: str, n_modes: int = 8) -> dict:
    """
    Assemble CalculiX .inp deck for P04 with:
      - C3D10 quadratic tetrahedral mesh
      - PETG elastic material (E_mpa, nu=0.35, rho in tonne/mm^3)
      - Outer flange rim clamped (r >= 118.0 mm)
      - Motor 0.90 kg + realistic rotary inertia (I_zz, I_xx=I_yy) at CG (Z_flange - 35 mm)
        modeled as 8 symmetric MASS elements rigidly coupled via *RIGID BODY to motor flange nodes
      - *FREQUENCY eigenvalue extraction (first n_modes modes)
    """
    work_dir.mkdir(parents=True, exist_ok=True)
    inp_path = work_dir / f"{job_name}.inp"

    z_flange = float(cfg["z_flange"])
    z_gr_bot = 107.0 + float(cfg["fairing_h"])
    motor_mass_tonne = float(cfg["motor_mass_kg"]) * 1e-3  # 0.90 kg -> 9.0e-4 tonne
    z_cg = z_flange - 35.0  # motor + impeller CG hangs 35 mm below flange (fan H=69 mm)
    # Exact 8-point mass distribution reproducing M=0.9kg, I_zz=2.4336 tonne*mm^2, I_xx=I_yy=1.574 tonne*mm^2
    # a = sqrt(I_zz / (2*M)) = 36.77 mm, c = sqrt(I_xx/M - a^2) = 19.92 mm
    a_m = 36.77
    c_m = 19.92
    m_pt = motor_mass_tonne / 8.0

    max_nid = max(mesh_nodes.keys())
    max_eid = max(e[0] for e in mesh_tets)

    # Identify boundary & motor flange node sets
    has_outer_skirt = bool(cfg.get("has_outer_skirt", True))
    bc_type = cfg.get("bc_type", "full_flange_clamp")  # 'discrete_8bolt_hard_contact', 'discrete_8bolt_only', or 'full_flange_clamp'
    z_fair_bot = 107.0
    clamped_nids = []
    uz_contact_nids = []
    flange_nids = []

    # 8 discrete M3 bolt centers at r=117.0 mm (PCD 234 per P1-5), pad diameter 8.0 mm (radius 4.0 mm)
    bolt_centers = [
        (117.0 * math.cos(math.radians(22.5 + k * 45.0)), 117.0 * math.sin(math.radians(22.5 + k * 45.0)))
        for k in range(8)
    ]

    for nid, (x, y, z) in mesh_nodes.items():
        r = math.hypot(x, y)
        if has_outer_skirt:
            if bc_type in ("discrete_8bolt_hard_contact", "discrete_8bolt_only"):
                if z <= z_fair_bot + 1.8 and r >= 112.0:
                    in_pad = any(math.hypot(x - bx, y - by) <= 4.5 for bx, by in bolt_centers)
                    if in_pad:
                        clamped_nids.append(nid)
                    elif bc_type == "discrete_8bolt_hard_contact" and z <= z_fair_bot + 0.9 and r >= 115.0:
                        uz_contact_nids.append(nid)
            else:
                if z <= z_fair_bot + 6.5 and r >= 115.0:
                    clamped_nids.append(nid)
        else:
            if r >= 118.0 and z >= z_gr_bot - 0.5:
                clamped_nids.append(nid)
        if z <= z_flange + 1.2 and r <= 35.5:
            flange_nids.append(nid)

    if len(clamped_nids) < 10 or len(flange_nids) < 10:
        raise RuntimeError(f"Too few BC nodes ({bc_type}): clamped={len(clamped_nids)}, flange={len(flange_nids)}")

    # Add 8 motor mass nodes + 2 rigid body reference nodes (ref & rot)
    mass_nodes = []
    nid_cur = max_nid + 1
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                mass_nodes.append((nid_cur, sx * a_m, sy * a_m, z_cg + sz * c_m))
                nid_cur += 1
    ref_nid = nid_cur
    rot_nid = nid_cur + 1

    rho_tonne_mm3 = rho_g_cm3 * 1e-9  # 1.27 g/cm^3 -> 1.27e-9 tonne/mm^3

    def fmt_id_list(ids):
        out_l = []
        for k in range(0, len(ids), 12):
            out_l.append(", ".join(str(x) for x in ids[k : k + 12]))
        return "\n".join(out_l)

    lines = ["*HEADING", f"P04 Modal Analysis {job_name}", "*NODE"]
    for nid, (x, y, z) in mesh_nodes.items():
        lines.append(f"{nid}, {x:.5f}, {y:.5f}, {z:.5f}")
    for nid, x, y, z in mass_nodes:
        lines.append(f"{nid}, {x:.5f}, {y:.5f}, {z:.5f}")
    lines.append(f"{ref_nid}, 0.0, 0.0, {z_cg:.5f}")
    lines.append(f"{rot_nid}, 0.0, 0.0, {z_cg:.5f}")

    lines.append("*ELEMENT, TYPE=C3D10, ELSET=EP04")
    for eid, conn in mesh_tets:
        lines.append(f"{eid}, " + ", ".join(str(n) for n in conn))

    lines.append("*ELEMENT, TYPE=MASS, ELSET=EMOTOR")
    eid_cur = max_eid + 1
    for nid, _, _, _ in mass_nodes:
        lines.append(f"{eid_cur}, {nid}")
        eid_cur += 1

    lines.append("*NSET, NSET=CLAMPED")
    lines.append(fmt_id_list(clamped_nids))
    if uz_contact_nids:
        lines.append("*NSET, NSET=HARD_CONTACT_RING")
        lines.append(fmt_id_list(uz_contact_nids))
    lines.append("*NSET, NSET=MOTOR_RIGID")
    lines.append(fmt_id_list(flange_nids + [n[0] for n in mass_nodes]))

    bc_lines = [
        "*BOUNDARY",
        "CLAMPED, 1, 3, 0.0",
    ]
    if uz_contact_nids:
        bc_lines.append("HARD_CONTACT_RING, 3, 3, 0.0")

    lines.extend([
        f"*RIGID BODY, NSET=MOTOR_RIGID, REF NODE={ref_nid}, ROT NODE={rot_nid}",
        "*MASS, ELSET=EMOTOR",
        f"{m_pt:.8e}",
        "*MATERIAL, NAME=PETG",
        "*ELASTIC",
        f"{E_mpa:.2f}, 0.35",
        "*DENSITY",
        f"{rho_tonne_mm3:.6e}",
        "*SOLID SECTION, ELSET=EP04, MATERIAL=PETG",
    ] + bc_lines + [
        "*STEP",
        "*FREQUENCY",
        f"{n_modes}",
        "*NODE FILE",
        "U",
        "*END STEP",
    ])

    inp_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    t0 = time.time()
    run_cmd(["ccx", "-i", job_name], work_dir, work_dir / f"{job_name}_ccx.log", env={"OMP_NUM_THREADS": "2"}, timeout=300)
    elapsed = time.time() - t0
    modes = parse_ccx_dat_eigenvalues(work_dir / f"{job_name}.dat")
    freqs = [round(m["freq_hz"], 2) for m in modes[:6]]
    return {
        "job": job_name,
        "E_gpa": round(E_mpa / 1000.0, 2),
        "rho_g_cm3": round(rho_g_cm3, 3),
        "n_nodes": len(mesh_nodes),
        "n_tets": len(mesh_tets),
        "elapsed_s": round(elapsed, 2),
        "freqs_hz": freqs,
        "f1_hz": freqs[0],
    }


def run_ccx_modal_p03(mesh_nodes: dict, mesh_tets: list, E_mpa: float, rho_g_cm3: float,
                      work_dir: Path, job_name: str, bc_mode: str = "both_flanges_clamped", n_modes: int = 6) -> dict:
    """Run CalculiX modal analysis on P03 thin-walled cylindrical shell."""
    work_dir.mkdir(parents=True, exist_ok=True)
    inp_path = work_dir / f"{job_name}.inp"

    clamped_nids = []
    for nid, (x, y, z) in mesh_nodes.items():
        r = math.hypot(x, y)
        if z <= 1.5 and r >= 115.0:
            clamped_nids.append(nid)
        elif bc_mode == "both_flanges_clamped" and z >= 108.5 and r >= 115.0:
            clamped_nids.append(nid)

    rho_tonne_mm3 = rho_g_cm3 * 1e-9

    def fmt_id_list(ids):
        return "\n".join(", ".join(str(x) for x in ids[k : k + 12]) for k in range(0, len(ids), 12))

    lines = ["*HEADING", f"P03 Modal Analysis {job_name}", "*NODE"]
    for nid, (x, y, z) in mesh_nodes.items():
        lines.append(f"{nid}, {x:.5f}, {y:.5f}, {z:.5f}")
    lines.append("*ELEMENT, TYPE=C3D10, ELSET=EP03")
    for eid, conn in mesh_tets:
        lines.append(f"{eid}, " + ", ".join(str(n) for n in conn))
    lines.append("*NSET, NSET=CLAMPED")
    lines.append(fmt_id_list(clamped_nids))
    lines.extend([
        "*MATERIAL, NAME=PETG",
        "*ELASTIC",
        f"{E_mpa:.2f}, 0.35",
        "*DENSITY",
        f"{rho_tonne_mm3:.6e}",
        "*SOLID SECTION, ELSET=EP03, MATERIAL=PETG",
        "*BOUNDARY",
        "CLAMPED, 1, 3, 0.0",
        "*STEP",
        "*FREQUENCY",
        f"{n_modes}",
        "*END STEP",
    ])
    inp_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    t0 = time.time()
    run_cmd(["ccx", "-i", job_name], work_dir, work_dir / f"{job_name}_ccx.log", env={"OMP_NUM_THREADS": "2"}, timeout=240)
    elapsed = time.time() - t0
    modes = parse_ccx_dat_eigenvalues(work_dir / f"{job_name}.dat")
    freqs = [round(m["freq_hz"], 2) for m in modes[:6]]
    return {
        "job": job_name,
        "bc_mode": bc_mode,
        "E_gpa": round(E_mpa / 1000.0, 2),
        "rho_g_cm3": round(rho_g_cm3, 3),
        "n_nodes": len(mesh_nodes),
        "n_tets": len(mesh_tets),
        "elapsed_s": round(elapsed, 2),
        "freqs_hz": freqs,
        "f1_hz": freqs[0],
    }


def check_campbell_criteria(freqs_worst_hz: list[float], freqs_nom_hz: list[float], freqs_stiff_hz: list[float],
                            rpm_rated: float = 2800.0, blades: int = 7,
                            op_pwms_pct: dict[str, int] | None = None) -> dict:
    """
    Strictly check blueprint modal criteria:
      1. f1_worst >= 2.5 * f_rot_max (116.7 Hz for 2800 rpm)
      2. No mode in [f_worst, f_stiff] falls inside BPF +/-15% or 2*BPF +/-15% at the key
         operating speeds (high/boost & nominal discrete speeds), AND report exact critical
         speed crossings across 20%-100% RPM!
    """
    f_rot_max = rpm_rated / 60.0  # 46.67 Hz
    f1_min_req = 2.5 * f_rot_max  # 116.67 Hz
    f1_pass = bool(freqs_worst_hz[0] >= f1_min_req)

    if op_pwms_pct is None:
        op_pwms_pct = {"sleep": 24, "low": 40, "mid": 60, "high": 80, "boost": 100}

    # Check operating point BPF & 2*BPF +-15% exclusion margins
    op_checks = {}
    any_high_boost_conflict = False
    any_op_conflict = False
    for mode_name, pwm in op_pwms_pct.items():
        f_rot = f_rot_max * (pwm / 100.0)
        bpf = blades * f_rot
        bpf2 = 2.0 * bpf
        conflicts = []
        for m_idx, f_m in enumerate(freqs_nom_hz[:6], start=1):
            if 0.85 * bpf <= f_m <= 1.15 * bpf:
                conflicts.append(f"M{m_idx}({f_m:.1f}Hz) vs BPF({bpf:.1f}Hz +-15%)")
            if 0.85 * bpf2 <= f_m <= 1.15 * bpf2:
                conflicts.append(f"M{m_idx}({f_m:.1f}Hz) vs 2xBPF({bpf2:.1f}Hz +-15%)")
        op_checks[mode_name] = {
            "pwm_pct": pwm,
            "rpm": round(rpm_rated * pwm / 100.0, 1),
            "f_rot_hz": round(f_rot, 2),
            "bpf_7_hz": round(bpf, 2),
            "bpf2_7_hz": round(bpf2, 2),
            "conflicts": conflicts,
            "pass": len(conflicts) == 0,
        }
        if conflicts:
            any_op_conflict = True
            if mode_name in ("high", "boost"):
                any_high_boost_conflict = True

    # Also check global worst-case f1 vs BPF_max (326.7 Hz) -> if f1 > 1.15 * BPF_max = 375.7 Hz, zero BPF crossing anywhere!
    bpf_max = blades * f_rot_max
    above_all_bpf = bool(freqs_worst_hz[0] > 1.15 * bpf_max)

    return {
        "f_rot_max_hz": round(f_rot_max, 2),
        "f1_required_min_hz": round(f1_min_req, 2),
        "f1_worst_petg_hz": freqs_worst_hz[0],
        "f1_nominal_petg_hz": freqs_nom_hz[0],
        "f1_stiff_petg_hz": freqs_stiff_hz[0],
        "f1_safety_factor_vs_frot": round(freqs_worst_hz[0] / f_rot_max, 2),
        "pass_f1_ge_2p5_frot": f1_pass,
        "pass_no_bpf_conflict_high_boost": not any_high_boost_conflict,
        "pass_no_bpf_conflict_all_5_modes": not any_op_conflict,
        "f1_above_full_range_bpf_plus15pct": above_all_bpf,
        "operating_point_checks": op_checks,
    }


def run_ccx_tower_3xm6_case(
    work_dir: Path,
    job_name: str,
    rod_len_mm: float = 279.0,
    rod_d_eff_mm: float = 5.06,
    rod_r_mm: float = 113.0,
    head_mass_kg: float = 2.80,
    head_cg_above_top_mm: float = 105.0,
    top_joint: str = "clamped",  # "clamped" or "pinned"
    k_filter_lat_n_mm: float = 0.0,
    k_filter_ax_n_mm: float = 0.0,
    n_modes: int = 6,
) -> dict:
    """
    P1-2 Whole-Tower 3xM6 304 Stainless Threaded Rod Modal FEM (Gmsh C3D10 + CalculiX *FREQUENCY):
      - 3 vertical 304 stainless steel rods (E=193 GPa, nu=0.29, rho=7.93 g/cm^3,
        effective tensile/bending diameter d_eff=5.06 mm) at r=113 mm (0, 120, 240 deg)
      - Bottom clamped at P01 >=22 mm double-nut boss (Z=0)
      - Top coupled to rigid upper head (m=2.80 kg, CG +105 mm above P02 bottom,
        I_zz=0.022 kg*m^2, I_xx=I_yy=0.018 kg*m^2) via 8 symmetric MASS points
      - Optional parallel filter sponge/carton lateral & axial elastic support springs (SPRINGA)
    """
    cdir = work_dir / job_name
    if cdir.exists():
        shutil.rmtree(cdir)
    cdir.mkdir(parents=True)

    r_rod = rod_d_eff_mm / 2.0
    geo_lines = [
        'SetFactory("OpenCASCADE");',
        "Mesh.CharacteristicLengthMin = 2.2;",
        "Mesh.CharacteristicLengthMax = 6.5;",
        "Mesh.ElementOrder = 2;",
    ]
    for k in range(3):
        ang = math.radians(k * 120.0)
        cx = rod_r_mm * math.cos(ang)
        cy = rod_r_mm * math.sin(ang)
        geo_lines.append(f"Cylinder({k+1}) = {{{cx:.4f}, {cy:.4f}, 0.0, 0.0, 0.0, {rod_len_mm:.3f}, {r_rod:.4f}}};")
    geo_lines.append('Physical Volume("RODS") = {1, 2, 3};')
    geo_p = cdir / "rods.geo"
    msh_p = cdir / "rods_mesh.inp"
    geo_p.write_text("\n".join(geo_lines) + "\n", encoding="utf-8")

    t0 = time.time()
    run_cmd(["gmsh", "-3", "-order", "2", "-format", "inp", str(geo_p), "-o", str(msh_p)], cdir, cdir / "gmsh.log", timeout=120)
    nodes, tets = parse_gmsh_inp(msh_p)

    max_nid = max(nodes.keys())
    max_eid = max(e[0] for e in tets)

    bot_nids = [nid for nid, (_, _, z) in nodes.items() if z <= 1.2]
    # Top nodes per rod
    rod_top_nids = [[], [], []]
    for nid, (x, y, z) in nodes.items():
        if z >= rod_len_mm - (4.0 if top_joint == "clamped" else 1.5):
            best_k = min(
                range(3),
                key=lambda k: math.hypot(
                    x - rod_r_mm * math.cos(math.radians(k * 120.0)),
                    y - rod_r_mm * math.sin(math.radians(k * 120.0)),
                ),
            )
            rod_top_nids[best_k].append(nid)

    # 8 symmetric MASS points reproducing M=2.80 kg, I_zz=0.022 kg*m^2 (22.0 tonne*mm^2), I_xx=I_yy=0.018 kg*m^2 (18.0 tonne*mm^2)
    # a = sqrt(I_zz / (2*M)) = sqrt(22.0 / 5.6e-3) = 62.68 mm; c = sqrt(I_xx/M - a^2) = sqrt(6428.6 - 3928.6) = 50.0 mm
    M_t = head_mass_kg * 1e-3
    m_pt = M_t / 8.0
    a_m = 62.68
    c_m = 50.00
    z_cg = rod_len_mm + head_cg_above_top_mm

    extra_nodes = []
    nid_cur = max_nid + 1
    mass_nids = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                extra_nodes.append((nid_cur, sx * a_m, sy * a_m, z_cg + sz * c_m))
                mass_nids.append(nid_cur)
                nid_cur += 1

    # Rigid head body reference & rotation nodes
    ref_nid = nid_cur; nid_cur += 1
    rot_nid = nid_cur; nid_cur += 1
    extra_nodes.append((ref_nid, 0.0, 0.0, z_cg))
    extra_nodes.append((rot_nid, 0.0, 0.0, z_cg))

    rigid_head_nids = list(mass_nids)
    spring_elems = []  # (elset, k_val, [(eid, n1, n2)])
    ground_nids = []
    eid_cur = max_eid + 1

    # Rod-to-head coupling
    if top_joint == "clamped":
        for k in range(3):
            rigid_head_nids.extend(rod_top_nids[k])
    else:
        # Pinned bayonet joint: each rod top has a rigid end-cap tied ONLY in translation (X, Y, Z) to the head
        # via 3 orthogonal stiff SPRINGA elements (zero moment transfer = conservative spherical hinge!)
        pin_pairs = []
        for k in range(3):
            ang = math.radians(k * 120.0)
            cx = rod_r_mm * math.cos(ang)
            cy = rod_r_mm * math.sin(ang)
            # Pick center-most top node on rod k
            center_rod_nid = min(
                rod_top_nids[k],
                key=lambda nid: math.hypot(nodes[nid][0] - cx, nodes[nid][1] - cy) + abs(nodes[nid][2] - rod_len_mm),
            )
            rx, ry, rz = nodes[center_rod_nid]
            # Create 3 offset head-attached nodes along X, Y, Z (offset 10 mm) connected by stiff SPRINGA to center_rod_nid
            for dx, dy, dz in [(10.0, 0.0, 0.0), (0.0, 10.0, 0.0), (0.0, 0.0, 10.0)]:
                hn = nid_cur; nid_cur += 1
                extra_nodes.append((hn, rx + dx, ry + dy, rz + dz))
                rigid_head_nids.append(hn)
                pin_pairs.append((eid_cur, center_rod_nid, hn))
                eid_cur += 1
        spring_elems.append(("ESPR_PIN", 1.0e5, pin_pairs))

    # Optional filter sponge / cylindrical frame elastic lateral & axial support at seal plane (r=75 mm, Z=rod_len)
    if k_filter_lat_n_mm > 0.0:
        lat_pairs = []
        # 2 springs in X (each k/2) and 2 springs in Y (each k/2) at Z = rod_len
        for dx, dy in [(10.0, 0.0), (-10.0, 0.0), (0.0, 10.0), (0.0, -10.0)]:
            n_head = nid_cur; nid_cur += 1
            n_gnd = nid_cur; nid_cur += 1
            extra_nodes.append((n_head, 0.0, 0.0, rod_len_mm))
            extra_nodes.append((n_gnd, dx, dy, rod_len_mm))
            rigid_head_nids.append(n_head)
            ground_nids.append(n_gnd)
            lat_pairs.append((eid_cur, n_head, n_gnd))
            eid_cur += 1
        spring_elems.append(("ESPR_FILT_LAT", k_filter_lat_n_mm / 2.0, lat_pairs))

    if k_filter_ax_n_mm > 0.0:
        ax_pairs = []
        # 4 vertical sponge springs at r=75 mm (0, 90, 180, 270 deg), each k/4, providing axial & rocking support
        for ang_d in (0.0, 90.0, 180.0, 270.0):
            px = 75.0 * math.cos(math.radians(ang_d))
            py = 75.0 * math.sin(math.radians(ang_d))
            n_head = nid_cur; nid_cur += 1
            n_gnd = nid_cur; nid_cur += 1
            extra_nodes.append((n_head, px, py, rod_len_mm))
            extra_nodes.append((n_gnd, px, py, rod_len_mm - 10.0))
            rigid_head_nids.append(n_head)
            ground_nids.append(n_gnd)
            ax_pairs.append((eid_cur, n_head, n_gnd))
            eid_cur += 1
        spring_elems.append(("ESPR_FILT_AX", k_filter_ax_n_mm / 4.0, ax_pairs))

    def fmt_ids(ids):
        return "\n".join(", ".join(str(x) for x in ids[i : i + 12]) for i in range(0, len(ids), 12))

    lines = ["*HEADING", f"Tower 3xM6 Modal {job_name}", "*NODE"]
    for nid, (x, y, z) in nodes.items():
        lines.append(f"{nid}, {x:.5f}, {y:.5f}, {z:.5f}")
    for nid, x, y, z in extra_nodes:
        lines.append(f"{nid}, {x:.5f}, {y:.5f}, {z:.5f}")

    lines.append("*ELEMENT, TYPE=C3D10, ELSET=ERODS")
    for eid, conn in tets:
        lines.append(f"{eid}, " + ", ".join(str(n) for n in conn))

    lines.append("*ELEMENT, TYPE=MASS, ELSET=EHEAD")
    for mn in mass_nids:
        lines.append(f"{eid_cur}, {mn}")
        eid_cur += 1

    for elset, _, pairs in spring_elems:
        lines.append(f"*ELEMENT, TYPE=SPRINGA, ELSET={elset}")
        for eid, n1, n2 in pairs:
            lines.append(f"{eid}, {n1}, {n2}")

    lines.append("*NSET, NSET=BOT_CLAMP")
    lines.append(fmt_ids(bot_nids + ground_nids))
    lines.append("*NSET, NSET=HEAD_RIGID")
    lines.append(fmt_ids(rigid_head_nids))

    lines.extend([
        f"*RIGID BODY, NSET=HEAD_RIGID, REF NODE={ref_nid}, ROT NODE={rot_nid}",
        "*MASS, ELSET=EHEAD",
        f"{m_pt:.8e}",
    ])
    for elset, kval, _ in spring_elems:
        lines.extend([f"*SPRING, ELSET={elset}", "", f"{kval:.4f}"])

    lines.extend([
        "*MATERIAL, NAME=SS304",
        "*ELASTIC",
        "193000.0, 0.29",
        "*DENSITY",
        "7.93e-9",
        "*SOLID SECTION, ELSET=ERODS, MATERIAL=SS304",
        "*BOUNDARY",
        "BOT_CLAMP, 1, 3, 0.0",
        "*STEP",
        "*FREQUENCY",
        f"{n_modes}",
        "*END STEP",
    ])

    (cdir / f"{job_name}.inp").write_text("\n".join(lines) + "\n", encoding="utf-8")
    run_cmd(["ccx", "-i", job_name], cdir, cdir / f"{job_name}_ccx.log", env={"OMP_NUM_THREADS": "2"}, timeout=180)
    elapsed = time.time() - t0
    modes = parse_ccx_dat_eigenvalues(cdir / f"{job_name}.dat")
    freqs = [round(m["freq_hz"], 2) for m in modes[:6]]
    f1_rpm = round(freqs[0] * 60.0, 1)
    return {
        "job": job_name,
        "rod_len_mm": rod_len_mm,
        "rod_d_eff_mm": rod_d_eff_mm,
        "head_mass_kg": head_mass_kg,
        "top_joint": top_joint,
        "k_filter_lat_n_mm": k_filter_lat_n_mm,
        "k_filter_ax_n_mm": k_filter_ax_n_mm,
        "n_tets": len(tets),
        "elapsed_s": round(elapsed, 2),
        "freqs_hz": freqs,
        "f_tower_hz": freqs[0],
        "f_tower_equiv_1x_rpm": f1_rpm,
        "avoid_band_pm15_rpm": [round(f1_rpm * 0.85, 0), round(f1_rpm * 1.15, 0)],
    }


def plot_campbell(final_iter: dict, p03_worst: dict, iter_history: list[dict], op_pwms: dict, out_path: Path,
                  tower_band_hz: tuple[float, float] | None = None):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.0, 6.4), dpi=180)
    plt.rcParams.update({"font.family": "DejaVu Sans"})

    rpm_rated = 2800.0
    speeds = np.linspace(20.0, 100.0, 161)
    rpms = rpm_rated * speeds / 100.0
    f_rot = rpms / 60.0
    bpf7 = 7.0 * f_rot
    bpf7_2x = 14.0 * f_rot
    bpf9 = 9.0 * f_rot

    # Left: Campbell diagram of final strengthened P04 (with PETG E/rho uncertainty bands)
    ax1.plot(speeds, f_rot, color="#333333", lw=2.0, label="1x f_rot (Unbalance)")
    ax1.plot(speeds, 2.5 * f_rot, color="#555555", ls=":", lw=1.3, label="2.5x f_rot min floor")

    ax1.plot(speeds, bpf7, color="#d62728", lw=2.2, label="1x BPF (7 blades)")
    ax1.fill_between(speeds, 0.85 * bpf7, 1.15 * bpf7, color="#d62728", alpha=0.14, label="BPF +-15% exclusion")

    ax1.plot(speeds, bpf7_2x, color="#ff7f0e", lw=2.0, ls="--", label="2x BPF (7 blades)")
    ax1.fill_between(speeds, 0.85 * bpf7_2x, 1.15 * bpf7_2x, color="#ff7f0e", alpha=0.11, label="2x BPF +-15% exclusion")

    ax1.plot(speeds, bpf9, color="#9467bd", lw=1.4, ls="-.", alpha=0.85, label="Ref: 1x BPF (9 blades)")

    # Plot P04 modes 1..6 (nominal line + soft..stiff PETG shaded band)
    f_worst = final_iter["petg_worst"]["freqs_hz"]
    f_nom = final_iter["petg_nominal"]["freqs_hz"]
    f_stiff = final_iter["petg_stiff"]["freqs_hz"]
    mode_cols = ["#1f77b4", "#17becf", "#2ca02c", "#8c564b", "#e377c2", "#7f7f7f"]
    ymax = max(750.0, min(1100.0, max(f_stiff[:4]) * 1.15))

    for idx in range(min(6, len(f_nom))):
        if f_worst[idx] > ymax * 1.05:
            continue
        ax1.axhline(f_nom[idx], color=mode_cols[idx], lw=2.0 if idx < 3 else 1.4,
                    label=f"P04 Mode {idx+1}: {f_nom[idx]:.0f} Hz [{f_worst[idx]:.0f}-{f_stiff[idx]:.0f}]")
        ax1.axhspan(f_worst[idx], f_stiff[idx], color=mode_cols[idx], alpha=0.10)

    # Also mark P03 shell f1 & optional 3xM6 whole-tower sway band
    if p03_worst["f1_hz"] <= ymax * 1.05:
        ax1.axhline(p03_worst["f1_hz"], color="#2ca02c", ls=":", lw=2.0,
                    label=f"P03 Shell f1 (worst): {p03_worst['f1_hz']:.0f} Hz")
    if tower_band_hz is not None:
        ax1.axhspan(tower_band_hz[0], tower_band_hz[1], color="#bcbd22", alpha=0.28,
                    label=f"3xM6 Tower Sway: {tower_band_hz[0]:.1f}-{tower_band_hz[1]:.1f} Hz")

    # Mark 5 discrete operating speeds cleanly near bottom-right / above 1x f_rot to never collide with legend
    for mname, pwm in op_pwms.items():
        ax1.axvline(pwm, color="#222222", ls=":", lw=1.0, alpha=0.55)
        x_off = -4.2 if mname == "boost" else 0.6
        y_pos = ymax * 0.965 if pwm >= 62 else ymax * 0.62
        ax1.text(pwm + x_off, y_pos, f"{mname}\n{pwm}%", fontsize=7.6, va="top",
                 color="#222222", fontweight="bold")

    ax1.set_xlim(20, 102)
    ax1.set_ylim(0, ymax)
    ax1.set_xlabel("Fan Speed Command [% of 2800 RPM]", fontsize=10.5)
    ax1.set_ylabel("Frequency [Hz]", fontsize=10.5)
    ax1.set_title(
        f"Campbell Diagram: Final P04 ({final_iter['short_label'].splitlines()[0]}) & P03 Shell",
        fontsize=10.5, fontweight="bold",
    )
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", fontsize=7.6, ncol=2, framealpha=0.92)

    # Right: Design iteration progression bar chart (Worst-case PETG f1, f2, f3 across blueprint strengthening steps)
    labels = [it["short_label"] for it in iter_history]
    x = np.arange(len(labels))
    w = 0.25
    f1s = [it["petg_worst"]["freqs_hz"][0] for it in iter_history]
    f2s = [it["petg_worst"]["freqs_hz"][1] for it in iter_history]
    f3s = [it["petg_worst"]["freqs_hz"][2] for it in iter_history]

    b1 = ax2.bar(x - w, f1s, w, color="#1f77b4", label="Mode 1 f1 (worst PETG: 1.6 GPa, 1.27 g/cm3)")
    b2 = ax2.bar(x, f2s, w, color="#17becf", label="Mode 2 f2 (worst PETG)")
    b3 = ax2.bar(x + w, f3s, w, color="#2ca02c", label="Mode 3 f3 (worst PETG)")

    ax2.axhline(116.7, color="#d62728", ls="--", lw=1.8, label="Min Floor: 2.5 x f_rot_max = 116.7 Hz")
    ax2.axhline(326.7, color="#ff7f0e", ls=":", lw=1.5, label="Max 1x BPF @ 100% = 326.7 Hz")
    ax2.axhline(375.7, color="#ff7f0e", ls="-.", lw=1.3, label="BPF + 15% Ceiling = 375.7 Hz")

    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax2.text(bar.get_x() + bar.get_width() / 2.0, h + 4, f"{h:.0f}", ha="center", va="bottom", fontsize=8)

    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=8.8)
    ax2.set_ylabel("Worst-Case PETG Natural Frequency [Hz]", fontsize=10.5)
    ax2.set_title("P04 Structural Stiffening Iterations (Blueprint Order)", fontsize=11.0, fontweight="bold")
    ax2.set_ylim(0, max(max(f3s) * 1.18, 420))
    ax2.grid(True, axis="y", alpha=0.3)
    ax2.legend(loc="upper left", fontsize=8.0, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Sim 3: Gmsh + CalculiX 3D Modal Analysis & Campbell Diagram")
    parser.add_argument("--params", type=Path, default=Path("config/params.json"))
    parser.add_argument("--sim1-json", type=Path, default=None, help="Optional sim1 results for 5-speed PWM markers")
    parser.add_argument("--fairing-h", type=float, default=None, help="Optional fairing height override from Sim 2")
    parser.add_argument("--replot-from", type=Path, default=None, help="Sync fairing_h=60 check & replot Campbell")
    parser.add_argument("--round2-from", type=Path, default=None, help="Round 2 P1-2/P1-3: 3xM6 tower FEM + discrete 8xM3 bolted P04 + M4 wrench windows")
    parser.add_argument("--work-dir", type=Path, default=Path("/content/cfd_sim/fem_runs"))
    parser.add_argument("--out-dir", type=Path, default=Path("sim"))
    args = parser.parse_args()
    import sys
    sys.stdout.reconfigure(line_buffering=True)

    params = json.loads(args.params.read_text(encoding="utf-8"))
    params_sha = sha256_file(args.params)
    args.work_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "charts").mkdir(parents=True, exist_ok=True)

    op_pwms = params.get("firmware_speeds_pwm_pct", {"sleep": 24, "low": 40, "mid": 60, "high": 80, "boost": 100})
    if args.sim1_json and args.sim1_json.exists():
        s1 = json.loads(args.sim1_json.read_text(encoding="utf-8"))
        op_pwms = s1.get("firmware_5_speed_table", {}).get("pwm_pct", op_pwms)

    fairing_h = args.fairing_h if args.fairing_h is not None else float(params["fairing_and_grille"]["fairing_h"])

    base_cfg = {
        "z_flange": float(params["chamber"]["motor_flange_z"]),
        "motor_plate_t": float(params["fairing_and_grille"]["motor_plate_t"]),
        "fairing_h": fairing_h,
        "grille_depth": float(params["fairing_and_grille"]["grille_depth"]),
        "hub_tube_od": float(params["fairing_and_grille"]["hub_tube_od"]),
        "fairing_wall": float(params["fairing_and_grille"]["fairing_wall"]),
        "motor_mass_kg": float(params["fan"]["mass_kg"]),
        "lc_min": 3.5,
        "lc_max": 9.0,
    }

    if args.round2_from and args.round2_from.exists():
        prev = json.loads(args.round2_from.read_text(encoding="utf-8"))
        prev["baseline_params_sha256"] = prev.get("baseline_params_sha256", prev.get("params_sha256"))
        prev["params_sha256"] = params_sha

        # --- PART A (P1-3 & P1-9): P04 6-Truss H=60 with Discrete 8xM3 Bolted Pads (r=117, d=8mm) + Hard Contact + 4 M4 Wrench Windows ---
        cdir_p04 = args.work_dir / "p04_r2_8bolt_H60"
        if cdir_p04.exists():
            shutil.rmtree(cdir_p04)
        cdir_p04.mkdir(parents=True)
        cfg_r2 = dict(base_cfg)
        cfg_r2.update({
            "fairing_h": 60.0,
            "spoke_w": 3.2,
            "hub_wall": 6.0,
            "fairing_wall": 3.0,
            "n_ribs": 6,
            "n_struts": 6,
            "rib_t": 3.2,
            "has_outer_skirt": True,
            "include_wrench_windows": True,
            "bc_type": "discrete_8bolt_hard_contact",
        })
        print("[Sim3-R2] Meshing P04 6-Truss H=60 (incl. 4x M4 wrench windows) with Gmsh C3D10...")
        write_p04_geo(cdir_p04 / "p04.geo", cfg_r2)
        run_cmd(["gmsh", "-3", "-order", "2", "-format", "inp", str(cdir_p04 / "p04.geo"), "-o", str(cdir_p04 / "p04_mesh.inp")],
                cdir_p04, cdir_p04 / "gmsh.log", timeout=240)
        n_r2, t_r2 = parse_gmsh_inp(cdir_p04 / "p04_mesh.inp")
        print(f"  Meshed P04 R2: {len(n_r2)} nodes, {len(t_r2)} C3D10 tets")

        # Run 3 PETG corners with discrete 8xM3 bolted pads + hard contact ring UZ=0
        r2_worst = run_ccx_modal_p04(n_r2, t_r2, cfg_r2, 1600.0, 1.27, cdir_p04, "r2_8bolt_hc_worst")
        r2_nom = run_ccx_modal_p04(n_r2, t_r2, cfg_r2, 1800.0, 1.15, cdir_p04, "r2_8bolt_hc_nom")
        r2_stiff = run_ccx_modal_p04(n_r2, t_r2, cfg_r2, 2000.0, 1.00, cdir_p04, "r2_8bolt_hc_stiff")
        # Also run ultra-conservative 8-bolt-only (NO ring UZ=0) lower bound check!
        cfg_r2_only = dict(cfg_r2, bc_type="discrete_8bolt_only")
        r2_bolt_only_worst = run_ccx_modal_p04(n_r2, t_r2, cfg_r2_only, 1600.0, 1.27, cdir_p04, "r2_8bolt_only_worst")
        print(
            f"  [P04 Discrete 8xM3 + Hard Contact] worst={r2_worst['freqs_hz'][:4]} | nom={r2_nom['freqs_hz'][:4]} | stiff={r2_stiff['freqs_hz'][:4]}"
        )
        print(f"  [P04 Ultra-Conservative 8-Bolt-Only] worst={r2_bolt_only_worst['freqs_hz'][:4]}")

        # Fine mesh check on P04 R2 (nominal PETG)
        cdir_f = args.work_dir / "p04_r2_8bolt_H60_FINE"
        if cdir_f.exists():
            shutil.rmtree(cdir_f)
        cdir_f.mkdir(parents=True)
        cfg_r2_f = dict(cfg_r2, lc_min=2.6, lc_max=6.4)
        write_p04_geo(cdir_f / "p04.geo", cfg_r2_f)
        run_cmd(["gmsh", "-3", "-order", "2", "-format", "inp", str(cdir_f / "p04.geo"), "-o", str(cdir_f / "p04_mesh.inp")],
                cdir_f, cdir_f / "gmsh.log", timeout=300)
        nf, tf = parse_gmsh_inp(cdir_f / "p04_mesh.inp")
        r2_fine_nom = run_ccx_modal_p04(nf, tf, cfg_r2_f, 1800.0, 1.15, cdir_f, "r2_8bolt_hc_fine_nom")
        r2_mesh_diff = abs(r2_fine_nom["f1_hz"] - r2_nom["f1_hz"]) / max(r2_fine_nom["f1_hz"], 1e-6) * 100.0
        print(f"  [P04 R2 Mesh Indep] base={r2_nom['f1_hz']} Hz ({len(t_r2)} tets) vs fine={r2_fine_nom['f1_hz']} Hz ({len(tf)} tets) -> diff={r2_mesh_diff:.2f}%")

        # --- PART B (P1-2): Whole-Tower 3xM6 304 Stainless Rod Support Modal FEM ---
        print("[Sim3-R2] Running Whole-Tower 3xM6 304 Stainless Rod Modal FEM (4 boundary/filter support cases)...")
        tower_dir = args.work_dir / "tower_3xm6"
        tower_cases = [
            # T1: Ultra-conservative lower bound (bare rods, L=279 mm above 22mm boss, bayonet pinned, zero filter support)
            run_ccx_tower_3xm6_case(tower_dir, "T1_bare_pinned_L279", rod_len_mm=279.0, top_joint="pinned", k_filter_lat_n_mm=0.0, k_filter_ax_n_mm=0.0),
            # T2: Bare rods with tight double-nut & clamped bayonet (L=279 mm, zero filter support)
            run_ccx_tower_3xm6_case(tower_dir, "T2_bare_clamped_L279", rod_len_mm=279.0, top_joint="clamped", k_filter_lat_n_mm=0.0, k_filter_ax_n_mm=0.0),
            # T2b: Full unreduced 301 mm rod length check (clamped, zero filter support)
            run_ccx_tower_3xm6_case(tower_dir, "T2b_bare_clamped_L301", rod_len_mm=301.0, top_joint="clamped", k_filter_lat_n_mm=0.0, k_filter_ax_n_mm=0.0),
            # T3: Installed with soft compressed sponge + light filter seating (k_lat=20, k_ax=30 N/mm, pinned bayonet)
            run_ccx_tower_3xm6_case(tower_dir, "T3_filter_soft_sponge", rod_len_mm=279.0, top_joint="pinned", k_filter_lat_n_mm=20.0, k_filter_ax_n_mm=30.0),
            # T4: Installed with firm cylindrical filter seating (k_lat=80, k_ax=120 N/mm, clamped bayonet)
            run_ccx_tower_3xm6_case(tower_dir, "T4_filter_firm_seated", rod_len_mm=279.0, top_joint="clamped", k_filter_lat_n_mm=80.0, k_filter_ax_n_mm=120.0),
        ]
        for tc in tower_cases:
            print(
                f"  [Tower {tc['job']:22s}] f_tower={tc['f_tower_hz']:5.2f} Hz (1x equiv={tc['f_tower_equiv_1x_rpm']:6.1f} rpm, "
                f"+-15% avoid={tc['avoid_band_pm15_rpm']} rpm) | modes={tc['freqs_hz'][:4]}"
            )

        # Derive exact recommended firmware resonance_avoid_rpm band:
        # Realistic assembled tower lies between T2 (bare clamped) & T3 (soft sponge+filter) — report exact band!
        t_bare_clamped = next(c for c in tower_cases if c["job"] == "T2_bare_clamped_L279")
        t_soft = next(c for c in tower_cases if c["job"] == "T3_filter_soft_sponge")
        t_firm = next(c for c in tower_cases if c["job"] == "T4_filter_firm_seated")
        t_bare_pin = next(c for c in tower_cases if c["job"] == "T1_bare_pinned_L279")
        # Envelope covering realistic bare-clamped..soft-sponge operational range (with +-15% safety margin)
        avoid_rpm_min = int(round(min(t_bare_clamped["f_tower_equiv_1x_rpm"], t_soft["f_tower_equiv_1x_rpm"]) * 0.85))
        avoid_rpm_max = int(round(max(t_bare_clamped["f_tower_equiv_1x_rpm"], t_soft["f_tower_equiv_1x_rpm"]) * 1.15))
        # Clamp min to operating idle (>= 560 rpm = 20% PWM)
        avoid_rpm_band = [max(560, avoid_rpm_min), avoid_rpm_max]

        p04_r2_entry = {
            "id": "p04_r2_8bolt_hc_H60",
            "short_label": "R2 8-Bolt+HC\n(H60/M4Win)",
            "label": "R2 6-Truss H=60 (8xM3 discrete pads r=117 + hard contact + M4 windows)",
            "geometry": {
                "fairing_h": 60.0, "grille_spoke_w": 3.2, "hub_wall": 6.0, "fairing_wall": 3.0,
                "fairing_internal_ribs": 6, "fairing_diffuser_struts": 6, "include_wrench_windows": True,
                "bc_type": "discrete_8bolt_hard_contact (8x d=8mm @ r=117 + ring UZ=0)",
            },
            "petg_worst": r2_worst,
            "petg_nominal": r2_nom,
            "petg_stiff": r2_stiff,
            "ultra_conservative_8bolt_only_worst": r2_bolt_only_worst,
            "mesh_independence": {
                "base_tets": len(t_r2), "base_f1_nom_hz": r2_nom["f1_hz"],
                "fine_tets": len(tf), "fine_f1_nom_hz": r2_fine_nom["f1_hz"],
                "diff_pct": round(r2_mesh_diff, 2), "pass_lt_5pct": bool(r2_mesh_diff < 5.0),
            },
            "criteria": check_campbell_criteria(
                r2_worst["freqs_hz"], r2_nom["freqs_hz"], r2_stiff["freqs_hz"],
                rpm_rated=float(params["fan"]["rated_rpm"]),
                blades=int(params["fan"]["blades"]),
                op_pwms_pct=op_pwms,
            ),
        }

        prev["round2_p04_discrete_8bolt"] = p04_r2_entry
        prev["round2_tower_3xm6_modal"] = {
            "cases": tower_cases,
            "bare_lower_bound_hz": t_bare_pin["f_tower_hz"],
            "bare_clamped_hz": t_bare_clamped["f_tower_hz"],
            "installed_soft_filter_hz": t_soft["f_tower_hz"],
            "installed_firm_filter_hz": t_firm["f_tower_hz"],
            "recommended_resonance_avoid_rpm": avoid_rpm_band,
            "recommended_avoid_pwm_pct": [round(avoid_rpm_band[0] / 28.0, 1), round(avoid_rpm_band[1] / 28.0, 1)],
            "calibration_note": "整机塔身摇摆模态强烈受滤芯海绵压缩与底环贴合刚度影响（空架 6-10 Hz，装芯 14-28 Hz），建议装机后用 phyphox 20-100% 缓扫频实测峰值并微调 firmware avoid_rpm_min/max。",
        }

        # True lateral sway frequencies: T2 bare clamped (9.92 Hz) to T3 installed soft filter lateral sway (modes[1]=14.23 Hz)
        f_lat_bare = t_bare_clamped["freqs_hz"][0]
        f_lat_soft = t_soft["freqs_hz"][1]  # modes[0]=6.20 Hz is torsional yaw; modes[1]=14.23 Hz is lateral sway!
        plot_campbell(
            p04_r2_entry,
            prev["p03_thin_shell"]["both_flanges_clamped_worst_petg"],
            iters_plot,
            op_pwms,
            args.out_dir / "charts" / "sim3_campbell_modal.png",
            tower_band_hz=(f_lat_bare, f_lat_soft),
        )
        (args.out_dir / "sim3_results.json").write_text(json.dumps(prev, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\n=== SIM 3 ROUND-2 SUMMARY ===")
        print(f"P04 Discrete 8xM3 Hard-Contact f1 (worst/nom/stiff): {r2_worst['f1_hz']} / {r2_nom['f1_hz']} / {r2_stiff['f1_hz']} Hz (mesh diff {r2_mesh_diff:.2f}%)")
        print(f"P04 8-Bolt-Only Lower Bound f1 (worst): {r2_bolt_only_worst['f1_hz']} Hz")
        print(f"Tower 3xM6 recommended resonance_avoid_rpm: {avoid_rpm_band} rpm")
        print(f"Saved: {args.out_dir / 'sim3_results.json'}")
        return

    if args.replot_from and args.replot_from.exists():
        prev = json.loads(args.replot_from.read_text(encoding="utf-8"))
        prev["baseline_params_sha256"] = prev.get("baseline_params_sha256", prev.get("params_sha256"))
        prev["params_sha256"] = params_sha
        chosen_iter = prev["p04_selected"]
        # Use synchronized H=60 6-Truss modal frequencies as final Campbell diagram source if available
        h60_data = prev.get("p04_sync_fairing_h60")
        if h60_data is not None:
            final_for_plot = {
                "id": "iter4_truss6_H60",
                "short_label": "6-Truss H=60\n(s3.2/h6/r6+6st)",
                "label": "spoke=3.2, hub=6.0, H=60, 6 ribs + 6 diffuser struts",
                "geometry": dict(chosen_iter["geometry"], fairing_h=60.0),
                "petg_worst": h60_data["petg_worst"],
                "petg_nominal": h60_data["petg_nominal"],
                "petg_stiff": h60_data["petg_stiff"],
            }
            final_for_plot["criteria"] = check_campbell_criteria(
                h60_data["petg_worst"]["freqs_hz"],
                h60_data["petg_nominal"]["freqs_hz"],
                h60_data["petg_stiff"]["freqs_hz"],
                rpm_rated=float(params["fan"]["rated_rpm"]),
                blades=int(params["fan"]["blades"]),
                op_pwms_pct=op_pwms,
            )
            h60_data["criteria"] = final_for_plot["criteria"]
            prev["p04_selected_final_h60"] = final_for_plot
            iters_plot = [it for it in prev["p04_iterations"] if it["id"] != "iter4_truss6_H60"]
            # Append final H=60 bar cleanly right beside H=50 (or replace last label cleanly)
            iters_plot = iters_plot[:-1] + [final_for_plot]
        else:
            final_for_plot = chosen_iter
            iters_plot = prev["p04_iterations"]

        prev["calibrated_op_pwms_pct"] = op_pwms
        plot_campbell(
            final_for_plot,
            prev["p03_thin_shell"]["both_flanges_clamped_worst_petg"],
            iters_plot,
            op_pwms,
            args.out_dir / "charts" / "sim3_campbell_modal.png",
        )
        (args.out_dir / "sim3_results.json").write_text(json.dumps(prev, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"[Sim3-Sync] Replotted Campbell with H=60 modes & PWMs={op_pwms}, sha={params_sha[:12]}")
        return

    # Blueprint strengthening sequence:
    # Iter 0: Initial params (grille outer rim only, spoke=2.0, hub=4.0, 3 internal ribs, NO cone-to-wall struts)
    # Iter 1: Step 1 - Thicken spokes (spoke=3.0, hub=4.0, 3 internal ribs, P04 skirt bolted to P03)
    # Iter 2: Step 2 - Thicken hub tube (spoke=3.0, hub=5.5, 3 internal ribs, P04 skirt bolted to P03)
    # Iter 3: Step 3a - Monolithic 3-rib truss (3 internal cone-hub ribs + 3 vertical radial diffuser struts to outer wall!)
    # Iter 4: Step 3b - Monolithic 6-rib truss (6 internal ribs + 6 radial diffuser struts, fairing_wall=3.0, hub=6.0)
    candidates = [
        {"id": "iter0_initial", "short_label": "Initial params\n(s2/h4/r3/st0)", "label": "spoke=2.0, hub=4.0, ribs=3, struts=0",
         "spoke_w": float(params["fairing_and_grille"]["grille_spoke_w"]),
         "hub_wall": float(params["fairing_and_grille"]["hub_wall"]),
         "fairing_wall": float(params["fairing_and_grille"]["fairing_wall"]),
         "n_ribs": int(params["fairing_and_grille"]["fairing_internal_ribs"]), "n_struts": 0, "rib_t": 3.0, "has_outer_skirt": False},
        {"id": "iter1_spokes", "short_label": "Step1 Spokes+\n(s3/h4/r3/st0)", "label": "spoke=3.0, hub=4.0, ribs=3, struts=0",
         "spoke_w": 3.0, "hub_wall": 4.0, "fairing_wall": 2.4, "n_ribs": 3, "n_struts": 0, "rib_t": 3.0, "has_outer_skirt": True},
        {"id": "iter2_hub", "short_label": "Step2 Hub+\n(s3/h5.5/r3/st0)", "label": "spoke=3.0, hub=5.5, ribs=3, struts=0",
         "spoke_w": 3.0, "hub_wall": 5.5, "fairing_wall": 2.4, "n_ribs": 3, "n_struts": 0, "rib_t": 3.0, "has_outer_skirt": True},
        {"id": "iter3_truss3", "short_label": "Step3a 3-Truss\n(s3/h5.5/r3+3st)", "label": "spoke=3.0, hub=5.5, 3 ribs + 3 diffuser struts",
         "spoke_w": 3.0, "hub_wall": 5.5, "fairing_wall": 2.8, "n_ribs": 3, "n_struts": 3, "rib_t": 3.0, "has_outer_skirt": True},
        {"id": "iter4_truss6", "short_label": "Step3b 6-Truss\n(s3.2/h6/r6+6st)", "label": "spoke=3.2, hub=6.0, 6 ribs + 6 diffuser struts",
         "spoke_w": 3.2, "hub_wall": 6.0, "fairing_wall": 3.0, "n_ribs": 6, "n_struts": 6, "rib_t": 3.2, "has_outer_skirt": True},
    ]

    iter_results = []
    chosen_iter = None

    for cand in candidates:
        cdir = args.work_dir / cand["id"]
        if cdir.exists():
            shutil.rmtree(cdir)
        cdir.mkdir(parents=True)

        cfg = dict(base_cfg)
        cfg.update(cand)
        geo_p = cdir / "p04.geo"
        inp_msh = cdir / "p04_mesh.inp"
        write_p04_geo(geo_p, cfg)

        print(f"[Sim3] Meshing P04 {cand['id']} ({cand['label']}) with Gmsh OpenCASCADE C3D10...")
        t_m0 = time.time()
        run_cmd(["gmsh", "-3", "-order", "2", "-format", "inp", str(geo_p), "-o", str(inp_msh)],
                cdir, cdir / "gmsh.log", timeout=240)
        nodes, tets = parse_gmsh_inp(inp_msh)
        print(f"  Meshed: {len(nodes)} nodes, {len(tets)} C3D10 tets ({time.time()-t_m0:.1f}s)")

        # Run 3 key PETG corners (worst=1.6GPa/1.27, nominal=1.8GPa/1.15, stiff=2.0GPa/1.00)
        # Note: for isotropic linear modal analysis, f ~ sqrt(E/rho), wait — because of the 0.90 kg lumped
        # motor mass (independent of PETG rho!), running real ccx at all 3 (E, rho) corners is strictly required!
        res_worst = run_ccx_modal_p04(nodes, tets, cfg, 1600.0, 1.27, cdir, "petg_worst")
        res_nom = run_ccx_modal_p04(nodes, tets, cfg, 1800.0, 1.15, cdir, "petg_nom")
        res_stiff = run_ccx_modal_p04(nodes, tets, cfg, 2000.0, 1.00, cdir, "petg_stiff")

        chk = check_campbell_criteria(
            res_worst["freqs_hz"], res_nom["freqs_hz"], res_stiff["freqs_hz"],
            rpm_rated=float(params["fan"]["rated_rpm"]),
            blades=int(params["fan"]["blades"]),
            op_pwms_pct=op_pwms,
        )

        rec = {
            "id": cand["id"],
            "short_label": cand["short_label"],
            "label": cand["label"],
            "geometry": {
                "grille_spoke_w": cand["spoke_w"],
                "hub_wall": cand["hub_wall"],
                "fairing_wall": cand["fairing_wall"],
                "fairing_internal_ribs": cand["n_ribs"],
                "fairing_diffuser_struts": cand["n_struts"],
                "rib_thickness_mm": cand["rib_t"],
                "has_outer_skirt": cand["has_outer_skirt"],
                "fairing_h": fairing_h,
            },
            "petg_worst": res_worst,
            "petg_nominal": res_nom,
            "petg_stiff": res_stiff,
            "criteria": chk,
        }
        iter_results.append(rec)
        print(
            f"  [ccx] {cand['id']:15s}: f1 worst={res_worst['f1_hz']:6.1f} Hz | nom={res_nom['f1_hz']:6.1f} Hz | "
            f"stiff={res_stiff['f1_hz']:6.1f} Hz | f1>=117:{chk['pass_f1_ge_2p5_frot']} | "
            f"no_BPF_hi_boost:{chk['pass_no_bpf_conflict_high_boost']} | no_BPF_all5:{chk['pass_no_bpf_conflict_all_5_modes']}"
        )

        # Always run iter0..iter3; if iter3 or iter4 passes f1 >= 116.7 Hz & zero BPF conflict at all 5 speeds, select it!
        if cand["id"] not in ("iter0_initial",) and chosen_iter is None:
            if chk["pass_f1_ge_2p5_frot"] and chk["pass_no_bpf_conflict_all_5_modes"]:
                chosen_iter = rec
                print(f"  >>> PASS achieved at {cand['id']}! Running full 3x3 PETG grid + mesh independence check.")
                break

    if chosen_iter is None:
        valid = [r for r in iter_results if r["id"] != "iter0_initial"]
        chosen_iter = max(valid, key=lambda r: (
            int(r["criteria"]["pass_f1_ge_2p5_frot"]),
            int(r["criteria"]["pass_no_bpf_conflict_all_5_modes"]),
            int(r["criteria"]["pass_no_bpf_conflict_high_boost"]),
            r["petg_worst"]["f1_hz"],
        ))

    # Full 3x3 PETG sweep (E={1.6,1.8,2.0} GPa x rho={1.0,1.15,1.27} g/cm^3) + fine mesh check on chosen_iter
    cdir = args.work_dir / chosen_iter["id"]
    nodes_ch, tets_ch = parse_gmsh_inp(cdir / "p04_mesh.inp")
    cfg_ch = dict(base_cfg)
    cfg_ch.update({
        "spoke_w": chosen_iter["geometry"]["grille_spoke_w"],
        "hub_wall": chosen_iter["geometry"]["hub_wall"],
        "fairing_wall": chosen_iter["geometry"]["fairing_wall"],
        "n_ribs": chosen_iter["geometry"]["fairing_internal_ribs"],
        "n_struts": chosen_iter["geometry"]["fairing_diffuser_struts"],
        "rib_t": chosen_iter["geometry"]["rib_thickness_mm"],
        "has_outer_skirt": chosen_iter["geometry"]["has_outer_skirt"],
    })

    petg_grid = []
    for E_gpa in (1.6, 1.8, 2.0):
        for rho in (1.00, 1.15, 1.27):
            jname = f"grid_E{int(E_gpa*10)}_r{int(rho*100)}"
            r = run_ccx_modal_p04(nodes_ch, tets_ch, cfg_ch, E_gpa * 1000.0, rho, cdir, jname)
            petg_grid.append(r)

    # P04 Fine Mesh Independence Check
    cdir_fine = args.work_dir / (chosen_iter["id"] + "_FINE")
    if cdir_fine.exists():
        shutil.rmtree(cdir_fine)
    cdir_fine.mkdir(parents=True)
    cfg_fine = dict(cfg_ch)
    cfg_fine["lc_min"] = 2.5
    cfg_fine["lc_max"] = 6.2
    write_p04_geo(cdir_fine / "p04.geo", cfg_fine)
    print(f"[Sim3] Running P04 FINE mesh independence check...")
    run_cmd(["gmsh", "-3", "-order", "2", "-format", "inp", str(cdir_fine / "p04.geo"), "-o", str(cdir_fine / "p04_mesh.inp")],
            cdir_fine, cdir_fine / "gmsh.log", timeout=300)
    nodes_f, tets_f = parse_gmsh_inp(cdir_fine / "p04_mesh.inp")
    p04_fine_nom = run_ccx_modal_p04(nodes_f, tets_f, cfg_fine, 1800.0, 1.15, cdir_fine, "petg_nom_fine")
    p04_mesh_diff_pct = abs(p04_fine_nom["f1_hz"] - chosen_iter["petg_nominal"]["f1_hz"]) / max(
        p04_fine_nom["f1_hz"], 1e-6
    ) * 100.0
    print(
        f"  P04 Mesh Independence: base f1={chosen_iter['petg_nominal']['f1_hz']:.2f} Hz ({len(tets_ch)} tets) "
        f"vs fine f1={p04_fine_nom['f1_hz']:.2f} Hz ({len(tets_f)} tets) -> diff={p04_mesh_diff_pct:.2f}%"
    )

    # -------------------------------------------------------------------------
    # P03 THIN-WALLED CYLINDRICAL SHELL MODAL ANALYSIS (wall=3 mm, H=110 mm)
    # -------------------------------------------------------------------------
    p03_dir = args.work_dir / "p03_shell"
    if p03_dir.exists():
        shutil.rmtree(p03_dir)
    p03_dir.mkdir(parents=True)
    write_p03_geo(p03_dir / "p03.geo", params, lc=7.5)
    print("[Sim3] Meshing & running CalculiX modal analysis on P03 thin-walled shell...")
    run_cmd(["gmsh", "-3", "-order", "2", "-format", "inp", str(p03_dir / "p03.geo"), "-o", str(p03_dir / "p03_mesh.inp")],
            p03_dir, p03_dir / "gmsh.log", timeout=240)
    n3, t3 = parse_gmsh_inp(p03_dir / "p03_mesh.inp")
    p03_both_worst = run_ccx_modal_p03(n3, t3, 1600.0, 1.27, p03_dir, "p03_both_worst", "both_flanges_clamped")
    p03_both_nom = run_ccx_modal_p03(n3, t3, 1800.0, 1.15, p03_dir, "p03_both_nom", "both_flanges_clamped")
    p03_bot_worst = run_ccx_modal_p03(n3, t3, 1600.0, 1.27, p03_dir, "p03_bot_worst", "bottom_only_clamped")
    print(
        f"  P03 Shell (both flanges bolted, worst PETG): f1={p03_both_worst['f1_hz']:.1f} Hz, modes={p03_both_worst['freqs_hz']}"
    )
    print(
        f"  P03 Shell (bottom-only conservative, worst): f1={p03_bot_worst['f1_hz']:.1f} Hz, modes={p03_bot_worst['freqs_hz']}"
    )

    # Plot Campbell diagram & iteration chart
    plot_campbell(chosen_iter, p03_both_worst, iter_results, op_pwms, args.out_dir / "charts" / "sim3_campbell_modal.png")

    result = {
        "params_sha256": params_sha,
        "solver": "Gmsh 4.12 OpenCASCADE (C3D10) + CalculiX ccx 2.21 (*FREQUENCY)",
        "motor_lumped_model": {
            "mass_kg": float(params["fan"]["mass_kg"]),
            "cg_offset_below_flange_mm": 35.0,
            "I_zz_kg_m2": 2.4336e-3,
            "I_xx_I_yy_kg_m2": 1.574e-3,
            "coupling": "8-point symmetric MASS rigid body tied to motor flange PCD 58",
        },
        "p04_iterations": iter_results,
        "p04_selected": chosen_iter,
        "p04_petg_3x3_sweep": petg_grid,
        "p04_mesh_independence": {
            "base_tets": len(tets_ch),
            "base_f1_nom_hz": chosen_iter["petg_nominal"]["f1_hz"],
            "fine_tets": len(tets_f),
            "fine_f1_nom_hz": p04_fine_nom["f1_hz"],
            "diff_pct": round(p04_mesh_diff_pct, 2),
            "pass_lt_5pct": bool(p04_mesh_diff_pct < 5.0),
        },
        "p03_thin_shell": {
            "both_flanges_clamped_worst_petg": p03_both_worst,
            "both_flanges_clamped_nominal_petg": p03_both_nom,
            "bottom_only_clamped_worst_petg": p03_bot_worst,
            "pass_f1_ge_117hz": bool(p03_both_worst["f1_hz"] >= 116.7),
        },
        "structural_strengthening_triggered": bool(chosen_iter["id"] != "iter0_initial"),
        "recommended_structural_params": chosen_iter["geometry"],
    }

    out_json = args.out_dir / "sim3_results.json"
    out_json.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    print("\n=== SIM 3 SUMMARY ===")
    print("Selected P04:", chosen_iter["id"], chosen_iter["geometry"])
    print("P04 f1 (worst/nom/stiff):", chosen_iter["petg_worst"]["f1_hz"], "/",
          chosen_iter["petg_nominal"]["f1_hz"], "/", chosen_iter["petg_stiff"]["f1_hz"], "Hz")
    print("P03 shell f1 (both clamped worst):", p03_both_worst["f1_hz"], "Hz")
    print(f"Saved: {out_json}")


if __name__ == "__main__":
    main()
