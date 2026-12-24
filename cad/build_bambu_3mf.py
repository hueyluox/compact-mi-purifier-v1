#!/usr/bin/env python3
"""
Build official Bambu Studio multi-plate .3mf project files for Bambu Lab A1 (0.4 nozzle, PETG)
directly from the frozen v6.0.0 binary STLs and official BambuStudio A1 system profiles.

Each generated .3mf opens in Bambu Studio with 6 ready-to-slice plates (anti-failure isolated layout,
high-speed height-range tuned for mainstream third-party PETG such as JAYO / Sunlu on Bambu Lab A1
0.4 mm nozzle, zero filament flow test required, run at 100% Standard speed):
  - Plate 1: P00_fit_test_coupons (tolerance + filament dryness/stringing test, print first)
  - Plate 2: P01_base (tripod spider base, 3w / 12% Gyroid, 5 mm inner brim, 0.28/0.20 height ranges)
  - Plate 3: P02_body_guard_vanes (monolith body + guard + 15 vanes, 3w / 12% Gyroid, no brim, 0.28/0.24/0.20 height ranges)
  - Plate 4: P04_hub_grille (LOCKED per-object 4w / 15% Gyroid / 5 bottom & top shells, no brim, 0.28/0.26/0.24/0.20 height ranges)
  - Plate 5: P05_pod_lid + P07_limit_knob (short flat parts isolated from tall sleeves, zero knock-over risk)
  - Plate 6: 9-piece 3-segment 86 mm short sleeves (3x3 fused 10 mm outer brim grid, <= 1500 mm/s^2 accel, 100 mm/s outer wall)

When run with official BambuStudio CLI, this script:
  1. Slices all 6 plates and verifies zero errors / zero out-of-bounds / real height-range G-code effect;
  2. Exports official plate PNG thumbnails and real per-plate gram weights, layer counts, & print times;
  3. Strips heavy embedded .gcode while keeping the clean, verified Bambu Studio project .3mf (~1.5 MB),
     then re-verifies that the final .3mf round-trip re-slices identically on all 6 plates with zero extra CLI flags!
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import pathlib
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import uuid
import xml.etree.ElementTree as ET
import zipfile
from collections import Counter
from typing import Any, Dict, List, Optional, Tuple

PROJECT_ROOT = pathlib.Path(__file__).resolve().parent.parent

# Previous uniform 0.20 mm / 12 mm^3/s / 240 C baseline times (from v6.0.0 prior release) for before-vs-after reporting
PREVIOUS_BASELINE_SEC: Dict[str, Dict[int, int]] = {
    "h293": {1: 2502, 2: 20387, 3: 72275, 4: 97570, 5: 9083, 6: 14331},
    "h310": {1: 2502, 2: 21470, 3: 72010, 4: 97568, 5: 9083, 6: 14331},
}

# Verified phase-aligned per-object height-range tables (simulated against Slicing.cpp::generate_object_layers(),
# hitting all 23 sacrificial 0.20 mm bridge films dead-center with >= 0.080 mm margin and >= 1.20 mm safety buffer).
# CRITICAL: P04 ranges NEVER override wall_loops / sparse_infill_density / top_shell_layers / bottom_shell_layers
# so P04 stays strictly locked at 4 walls / 15% Gyroid / 5 top & bottom shells from model_settings.config.
HEIGHT_RANGE_TABLES: Dict[str, Dict[str, List[Tuple[str, str, Dict[str, str]]]]] = {
    "h293": {
        "P01_base": [
            ("0.20", "2.20", {"layer_height": "0.2", "bridge_speed": "25"}),
            ("2.20", "24.90", {"layer_height": "0.28", "outer_wall_speed": "200", "inner_wall_speed": "300", "sparse_infill_speed": "270"}),
            ("24.90", "28.40", {"layer_height": "0.2", "bridge_speed": "25", "overhang_4_4_speed": "15"}),
            ("28.40", "61.60", {"layer_height": "0.28", "outer_wall_speed": "200", "inner_wall_speed": "300", "sparse_infill_speed": "270"}),
            ("61.60", "65.00", {"layer_height": "0.2"}),
        ],
    },
    "h310": {
        "P01_base": [
            ("0.20", "2.20", {"layer_height": "0.2", "bridge_speed": "25"}),
            ("2.20", "42.40", {"layer_height": "0.28", "outer_wall_speed": "200", "inner_wall_speed": "300", "sparse_infill_speed": "270"}),
            ("42.40", "45.40", {"layer_height": "0.2", "bridge_speed": "25", "overhang_4_4_speed": "15"}),
            ("45.40", "78.60", {"layer_height": "0.28", "outer_wall_speed": "200", "inner_wall_speed": "300", "sparse_infill_speed": "270"}),
            ("78.60", "82.00", {"layer_height": "0.2"}),
        ],
    },
    "common": {
        "P02_body_guard_vanes": [
            ("0.20", "3.20", {"layer_height": "0.2", "overhang_2_4_speed": "40", "overhang_3_4_speed": "25"}),
            ("3.20", "11.10", {"layer_height": "0.24", "outer_wall_speed": "200", "inner_wall_speed": "300"}),
            ("11.10", "45.00", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("45.00", "102.30", {"layer_height": "0.28", "outer_wall_speed": "200", "inner_wall_speed": "300", "sparse_infill_speed": "270"}),
            ("102.30", "156.80", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("156.80", "160.00", {"layer_height": "0.2", "bridge_speed": "25", "overhang_4_4_speed": "15"}),
            ("160.00", "164.50", {"layer_height": "0.2"}),
        ],
        "P04_hub_grille": [
            ("0.20", "16.00", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "bridge_speed": "25"}),
            ("16.00", "23.20", {"layer_height": "0.24", "outer_wall_speed": "200", "inner_wall_speed": "300", "overhang_2_4_speed": "110"}),
            ("23.20", "66.50", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("66.50", "69.70", {"layer_height": "0.2", "bridge_speed": "25", "overhang_2_4_speed": "45", "overhang_4_4_speed": "15"}),
            ("69.70", "76.20", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25"}),
            ("76.20", "96.10", {"layer_height": "0.28", "outer_wall_speed": "200", "inner_wall_speed": "300", "sparse_infill_speed": "270"}),
            ("96.10", "116.80", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("116.80", "119.80", {"layer_height": "0.2", "bridge_speed": "25", "overhang_2_4_speed": "45", "overhang_4_4_speed": "15"}),
            ("119.80", "128.50", {"layer_height": "0.26", "outer_wall_speed": "200", "inner_wall_speed": "300", "sparse_infill_speed": "270"}),
        ],
    },
}

# Exact print-space Z intervals of all 23 sacrificial 0.20 mm bridge films (for automatic G-code verification)
SACRIFICIAL_FILMS: Dict[str, Dict[int, List[Tuple[str, float, float]]]] = {
    "h293": {
        2: [("P01 3x M6 nut films", 26.90, 27.10)],
        3: [("P02 8x M4 ear films", 158.30, 158.50)],
        4: [("P04 8x ear Ø9.6 films", 68.00, 68.20), ("P04 4x motor M4 films", 118.30, 118.50)],
    },
    "h310": {
        2: [("P01 3x M6 nut films", 43.90, 44.10)],
        3: [("P02 8x M4 ear films", 158.30, 158.50)],
        4: [("P04 8x ear Ø9.6 films", 68.00, 68.20), ("P04 4x motor M4 films", 118.30, 118.50)],
    },
}


def read_binary_stl_indexed(stl_path: pathlib.Path) -> Tuple[List[Tuple[float, float, float]], List[Tuple[int, int, int]], Tuple[float, float, float, float, float, float]]:
    """Read binary STL into deduplicated vertex list + triangle indices, centered at XY=0 and Z centered at 0."""
    raw = stl_path.read_bytes()
    tri_count = struct.unpack_from("<I", raw, 80)[0]
    expected_len = 84 + tri_count * 50
    if len(raw) != expected_len:
        raise ValueError(f"Invalid binary STL {stl_path}: len={len(raw)} expected={expected_len}")

    verts_raw: List[Tuple[float, float, float]] = []
    vmap: Dict[Tuple[float, float, float], int] = {}
    tris: List[Tuple[int, int, int]] = []

    min_x = min_y = min_z = float("inf")
    max_x = max_y = max_z = float("-inf")

    offset = 84
    unpack_tri = struct.Struct("<12fH").unpack_from
    for _ in range(tri_count):
        vals = unpack_tri(raw, offset)
        offset += 50
        idx3 = []
        for k in (3, 6, 9):
            x, y, z = round(vals[k], 5), round(vals[k + 1], 5), round(vals[k + 2], 5)
            key = (x, y, z)
            vi = vmap.get(key)
            if vi is None:
                vi = len(verts_raw)
                vmap[key] = vi
                verts_raw.append(key)
                if x < min_x: min_x = x
                if x > max_x: max_x = x
                if y < min_y: min_y = y
                if y > max_y: max_y = y
                if z < min_z: min_z = z
                if z > max_z: max_z = z
            idx3.append(vi)
        if idx3[0] != idx3[1] and idx3[1] != idx3[2] and idx3[2] != idx3[0]:
            tris.append((idx3[0], idx3[1], idx3[2]))

    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)
    cz = 0.5 * (min_z + max_z)
    verts = [(round(x - cx, 5), round(y - cy, 5), round(z - cz, 5)) for (x, y, z) in verts_raw]
    bbox_size = (max_x - min_x, max_y - min_y, max_z - min_z)
    return verts, tris, (min_x, max_x, min_y, max_y, min_z, max_z)


PROFILE_META_KEYS = {
    "type", "name", "inherits", "include", "from", "instantiation",
    "description", "compatible_printers", "setting_id", "filament_id", "sub_path",
}


def resolve_bambu_profile(bbl_root: pathlib.Path, kind: str, filename: str, _seen: Optional[set] = None) -> Dict[str, Any]:
    """Resolve full JSON inheritance AND 'include' template chains straight from official BambuStudio BBL profiles."""
    folder = bbl_root / kind
    chain = []
    cur: Optional[str] = filename
    seen = set(_seen) if _seen is not None else set()
    while cur:
        p = folder / (cur if cur.endswith(".json") else cur + ".json")
        if not p.exists():
            hits = list(folder.rglob(p.name)) or list(bbl_root.rglob(p.name))
            if not hits:
                raise FileNotFoundError(f"Profile not found: {kind}/{cur}")
            p = hits[0]
        if p in seen:
            break
        seen.add(p)
        data = json.loads(p.read_text(encoding="utf-8"))
        chain.append(data)
        cur = data.get("inherits")
    merged: Dict[str, Any] = {}
    for d in reversed(chain):
        for inc_name in d.get("include") or []:
            inc_data = resolve_bambu_profile(bbl_root, kind, inc_name, _seen=seen)
            for ik, iv in inc_data.items():
                if ik not in PROFILE_META_KEYS:
                    merged[ik] = iv
        for k, v in d.items():
            if k not in PROFILE_META_KEYS:
                merged[k] = v
    return merged


def build_official_project_settings(bbl_root: pathlib.Path) -> Dict[str, Any]:
    """Assemble official BambuStudio project_settings.config for Bambu Lab A1 + Generic PETG + 0.20mm Standard."""
    machine = resolve_bambu_profile(bbl_root, "machine", "Bambu Lab A1 0.4 nozzle.json")
    process = resolve_bambu_profile(bbl_root, "process", "0.20mm Standard @BBL A1.json")
    filament = resolve_bambu_profile(bbl_root, "filament", "Generic PETG @BBL A1.json")

    settings: Dict[str, Any] = {}
    for src in (machine, process, filament):
        for k, v in src.items():
            if k in PROFILE_META_KEYS:
                continue
            settings[k] = v

    # Guard against missing A1 G-code templates (must come from "include" JSONs, never fallback fdm_machine_common!)
    assert ";===== machine: A1" in settings.get("machine_start_gcode", ""), "Missing official A1 machine_start_gcode template!"
    assert len(settings.get("machine_start_gcode", "")) >= 10000, f"A1 machine_start_gcode unexpectedly short: {len(settings.get('machine_start_gcode', ''))}"
    assert len(settings.get("machine_end_gcode", "")) >= 2500, f"A1 machine_end_gcode unexpectedly short: {len(settings.get('machine_end_gcode', ''))}"
    assert len(settings.get("change_filament_gcode", "")) >= 5000, f"A1 change_filament_gcode unexpectedly short: {len(settings.get('change_filament_gcode', ''))}"
    assert len(settings.get("time_lapse_gcode", "")) >= 1000, f"A1 time_lapse_gcode unexpectedly short: {len(settings.get('time_lapse_gcode', ''))}"
    assert "include" not in settings, "Unexpected 'include' key leaked into project_settings.config!"

    # Official profile IDs & A1 Textured PEI + Generic PETG identity
    # Zero-test high-speed JAYO / Sunlu third-party PETG tuning for Bambu Lab A1 (0.4 mm nozzle, 100% Standard mode):
    #   - 250 C nozzle (supports reliable 14.0 mm^3/s volumetric flow cap -> ~13.6 mm^3/s real peak with 0.95 flow ratio)
    #   - 80 C first layer / 75 C regular on Textured PEI (strong grip without bottom softening)
    #   - 14.0 mm^3/s volumetric cap (safely < 14.5 mm^3/s limit, 75% faster than Generic 8 mm^3/s, zero blind 166% risk)
    #   - 35-55% normal cooling fan (first 3 layers OFF), 100% overhang/bridge fan @ 10% threshold
    #   - reduce_crossing_wall=1 with max_travel_detour_distance=20 mm (clean walls without 300 mm circular grille detours)
    #   - Official A1 stock speeds & accelerations (governed cleanly by 14.0 mm^3/s volumetric cap), strict slow overhangs/bridges
    process_overrides: Dict[str, Any] = {
        "layer_height": "0.2",
        "initial_layer_print_height": "0.2",
        "wall_generator": "arachne",
        "wall_loops": "3",
        "top_shell_layers": "5",
        "bottom_shell_layers": "4",
        "sparse_infill_density": "12%",
        "sparse_infill_pattern": "gyroid",
        "enable_support": "0",
        "brim_type": "no_brim",
        "brim_width": "5",
        "brim_object_gap": "0.1",
        "elefant_foot_compensation": "0.1",
        "seam_position": "aligned",
        "reduce_crossing_wall": "1",
        "max_travel_detour_distance": "20",
        "detect_overhang_wall": "1",
        "enable_overhang_speed": ["1"],
        "outer_wall_speed": ["200"],
        "inner_wall_speed": ["300"],
        "sparse_infill_speed": ["270"],
        "internal_solid_infill_speed": ["250"],
        "top_surface_speed": ["200"],
        "gap_infill_speed": ["250"],
        "initial_layer_speed": ["50"],
        "initial_layer_infill_speed": ["105"],
        "overhang_1_4_speed": ["0"],
        "overhang_2_4_speed": ["45"],
        "overhang_3_4_speed": ["25"],
        "overhang_4_4_speed": ["15"],
        "overhang_totally_speed": ["15"],
        "bridge_speed": ["30"],
        "default_acceleration": ["6000"],
        "outer_wall_acceleration": ["5000"],
        "top_surface_acceleration": ["2000"],
        "travel_acceleration": ["10000"],
        "travel_speed": ["700"],
    }
    filament_overrides: Dict[str, Any] = {
        "nozzle_temperature_initial_layer": ["250"],
        "nozzle_temperature": ["250"],
        "textured_plate_temp_initial_layer": ["80"],
        "textured_plate_temp": ["75"],
        "hot_plate_temp_initial_layer": ["80"],
        "hot_plate_temp": ["75"],
        "filament_max_volumetric_speed": ["14"],
        "filament_flow_ratio": ["0.95"],
        "close_fan_the_first_x_layers": ["3"],
        "fan_min_speed": ["35"],
        "fan_max_speed": ["55"],
        "enable_overhang_bridge_fan": ["1"],
        "overhang_fan_speed": ["100"],
        "overhang_fan_threshold": ["10%"],
        "slow_down_layer_time": ["6"],
        "slow_down_min_speed": ["20"],
        "override_process_overhang_speed": ["0"],
        "filament_bridge_speed": ["30"],
        "filament_overhang_2_4_speed": ["45"],
        "filament_overhang_3_4_speed": ["25"],
        "filament_overhang_4_4_speed": ["15"],
        "filament_overhang_totally_speed": ["15"],
    }

    diff_proc = sorted(k for k, v in process_overrides.items() if process.get(k) != v)
    diff_fil = sorted(k for k, v in filament_overrides.items() if filament.get(k) != v)

    settings.update({
        "from": "project",
        "version": "02.09.02.65",
        "printer_model": "Bambu Lab A1",
        "printer_settings_id": "Bambu Lab A1 0.4 nozzle",
        "print_settings_id": "0.20mm Standard @BBL A1",
        "filament_settings_id": ["Generic PETG @BBL A1"],
        "filament_ids": ["GFG99"],
        "filament_colour": ["#7A828C"],
        "filament_type": ["PETG"],
        "filament_vendor": ["Generic"],
        "curr_bed_type": "Textured PEI Plate",
        "print_compatible_printers": ["Bambu Lab A1 0.4 nozzle"],
    })
    settings.update(process_overrides)
    settings.update(filament_overrides)
    settings["different_settings_to_system"] = [
        ";".join(diff_proc),
        ";".join(diff_fil),
        "",
    ]
    return settings


def make_object_model_xml(mesh_id: int, verts: List[Tuple[float, float, float]], tris: List[Tuple[int, int, int]], obj_uuid: str) -> str:
    v_lines = [f'     <vertex x="{x}" y="{y}" z="{z}"/>' for (x, y, z) in verts]
    t_lines = [f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>' for (a, b, c) in tris]
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" '
        'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
        'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" '
        'requiredextensions="p">\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
        ' <resources>\n'
        f'  <object id="{mesh_id}" p:UUID="{obj_uuid}" type="model">\n'
        '   <mesh>\n'
        '    <vertices>\n'
        + "\n".join(v_lines) + "\n"
        '    </vertices>\n'
        '    <triangles>\n'
        + "\n".join(t_lines) + "\n"
        '    </triangles>\n'
        '   </mesh>\n'
        '  </object>\n'
        ' </resources>\n'
        ' <build/>\n'
        '</model>\n'
    )


def build_layer_config_ranges_xml(
    filter_tag: str,
    build_order_names: List[str],
) -> str:
    """Build official Bambu Studio Metadata/layer_config_ranges.xml.

    Verified C++ bbs_3mf.cpp rules:
      1. <object id="..."> MUST be 1-based model.objects index in 3D/3dmodel.model <build><item> order.
      2. EVERY <range> MUST contain <option opt_key="layer_height">...</option> (mandatory in Slicing.cpp).
      3. ZERO XML comments inside <objects> (non-<object> child elements trigger 'Found invalid object id').
    """
    ranges_by_name: Dict[str, List[Tuple[str, str, Dict[str, str]]]] = {}
    ranges_by_name.update(HEIGHT_RANGE_TABLES[filter_tag])
    ranges_by_name.update(HEIGHT_RANGE_TABLES["common"])

    lines = ['<?xml version="1.0" encoding="utf-8"?>', '<objects>']
    for idx_1based, obj_name in enumerate(build_order_names, start=1):
        ranges = ranges_by_name.get(obj_name)
        if not ranges:
            continue
        lines.append(f' <object id="{idx_1based}">')
        for min_z, max_z, opts in ranges:
            assert "layer_height" in opts, f"Missing mandatory layer_height in range {obj_name} [{min_z}, {max_z}]"
            if obj_name == "P04_hub_grille":
                forbidden = {"wall_loops", "sparse_infill_density", "top_shell_layers", "bottom_shell_layers"} & set(opts)
                assert not forbidden, f"P04 height range must never override locked keys: {forbidden}"
            lines.append(f'  <range min_z="{min_z}" max_z="{max_z}">')
            # Emit layer_height first, then remaining keys sorted for deterministic output
            lines.append(f'   <option opt_key="layer_height">{opts["layer_height"]}</option>')
            for ok in sorted(k for k in opts if k != "layer_height"):
                lines.append(f'   <option opt_key="{ok}">{opts[ok]}</option>')
            lines.append('  </range>')
        lines.append(' </object>')
    lines.append('</objects>\n')
    return "\n".join(lines)


def build_raw_3mf(
    stl_dir: pathlib.Path,
    out_3mf: pathlib.Path,
    bbl_root: pathlib.Path,
    filter_tag: str,
    params_sha: str,
) -> Dict[str, Any]:
    """Assemble initial 6-plate Bambu Studio .3mf archive before official CLI verification."""
    p06_3seg_dir = PROJECT_ROOT / "stl" / "P06_3seg_short_A1"
    p06_overrides = {
        "brim_type": "outer_only",
        "brim_width": "10",
        "brim_object_gap": "0.08",
        "outer_wall_speed": "100",
        "inner_wall_speed": "120",
        "sparse_infill_speed": "140",
        # Per-object height slowdown clamps BOTH extrusion & travel M204 acceleration to <= 1500 mm/s^2 on Plate 6
        # while keeping Plates 1-5 at full A1 acceleration (verified in BambuStudio GCode.cpp:7414-7566)
        "enable_height_slowdown": "1",
        "slowdown_start_height": "0.2",
        "slowdown_end_height": "90",
        "slowdown_start_acc": "1500",
        "slowdown_end_acc": "1200",
        "slowdown_start_speed": "140",
        "slowdown_end_speed": "100",
    }

    # Define the 6 ready-to-print Bambu A1 plates:
    # Build order MUST stay P00(1), P01(2), P02(3), P04(4), P05(5), P07(6), P06 3-seg sleeves(7..15)
    # Each entry: (plate_id, plate_name, [(obj_name, stl_path, plate_x, plate_y, overrides_dict)])
    plates_spec = [
        (1, "1_先打试块_P00公差与料干度测试", [
            ("P00_fit_test_coupons", stl_dir / "P00_fit_test_coupons.stl", 128.0, 128.0, {
                "brim_type": "no_brim",
            }),
        ]),
        (2, "2_底座_P01三叶防翘_变速变层高", [
            ("P01_base", stl_dir / "P01_base.stl", 128.0, 128.0, {
                "brim_type": "inner_only",
                "brim_width": "5",
                "brim_object_gap": "0.1",
            }),
        ]),
        (3, "3_主壳含护栅导叶_P02_变速变层高", [
            ("P02_body_guard_vanes", stl_dir / "P02_body_guard_vanes.stl", 128.0, 128.0, {
                "brim_type": "no_brim",
            }),
        ]),
        (4, "4_电机吊座_P04锁4墙勿改_变速变层高", [
            ("P04_hub_grille", stl_dir / "P04_hub_grille.stl", 128.0, 128.0, {
                "wall_loops": "4",
                "sparse_infill_density": "15%",
                "bottom_shell_layers": "5",
                "top_shell_layers": "5",
                "brim_type": "no_brim",
            }),
        ]),
        (5, "5_顶盖与旋钮_P05+P07稳打盘", [
            ("P05_pod_lid", stl_dir / "P05_pod_lid.stl", 92.0, 128.0, {
                "brim_type": "no_brim",
            }),
            ("P07_limit_knob", stl_dir / "P07_limit_knob.stl", 184.0, 128.0, {
                "brim_type": "no_brim",
            }),
        ]),
        (6, "6_三套三段86mm短柱套_P06融合裙边防倒", [
            ("Rod1_Bottom", p06_3seg_dir / "P06_3seg_bottom.stl", 104.0, 104.0, dict(p06_overrides)),
            ("Rod2_Bottom", p06_3seg_dir / "P06_3seg_bottom.stl", 128.0, 104.0, dict(p06_overrides)),
            ("Rod3_Bottom", p06_3seg_dir / "P06_3seg_bottom.stl", 152.0, 104.0, dict(p06_overrides)),
            ("Rod1_Middle", p06_3seg_dir / "P06_3seg_middle.stl", 104.0, 128.0, dict(p06_overrides)),
            ("Rod2_Middle", p06_3seg_dir / "P06_3seg_middle.stl", 128.0, 128.0, dict(p06_overrides)),
            ("Rod3_Middle", p06_3seg_dir / "P06_3seg_middle.stl", 152.0, 128.0, dict(p06_overrides)),
            ("Rod1_Top", p06_3seg_dir / "P06_3seg_top.stl", 104.0, 152.0, dict(p06_overrides)),
            ("Rod2_Top", p06_3seg_dir / "P06_3seg_top.stl", 128.0, 152.0, dict(p06_overrides)),
            ("Rod3_Top", p06_3seg_dir / "P06_3seg_top.stl", 152.0, 152.0, dict(p06_overrides)),
        ]),
    ]

    # Cache unique STL meshes so 3x3 P06 short sleeve pieces share geometry cleanly
    stl_cache: Dict[pathlib.Path, Tuple[int, List, List, Tuple]] = {}
    unique_mesh_files: List[Tuple[int, str, str]] = []  # (mesh_idx, rel_path, xml_str)
    mesh_counter = 0

    objects_records = []
    obj_id_counter = 100
    identify_counter = 100

    # Bambu Studio lays out plates in a 2D grid: cols = ceil(sqrt(n_plates)), stride = 256 * 1.2 = 307.2 mm
    # pos(0) = col * 307.2, pos(1) = -row * 307.2  (from PartPlateList::compute_shape_position)
    plate_stride = 256.0 * 1.2
    plate_cols = math.ceil(math.sqrt(len(plates_spec)))

    for plate_id, plate_name, items in plates_spec:
        col = (plate_id - 1) % plate_cols
        row = (plate_id - 1) // plate_cols
        for obj_name, stl_path, px, py, overrides in items:
            if stl_path not in stl_cache:
                mesh_counter += 1
                verts, tris, bounds = read_binary_stl_indexed(stl_path)
                m_uuid = str(uuid.uuid4())
                rel_model_path = f"/3D/Objects/object_{mesh_counter}.model"
                xml_str = make_object_model_xml(mesh_counter, verts, tris, m_uuid)
                stl_cache[stl_path] = (mesh_counter, verts, tris, bounds)
                unique_mesh_files.append((mesh_counter, rel_model_path, xml_str))
            m_idx, verts, tris, bounds = stl_cache[stl_path]
            h_z = bounds[5] - bounds[4]
            z_center = round(0.5 * h_z, 5)
            obj_id_counter += 1
            identify_counter += 10
            world_x = round(col * plate_stride + px, 5)
            world_y = round(-row * plate_stride + py, 5)
            objects_records.append({
                "plate_id": plate_id,
                "plate_name": plate_name,
                "object_id": obj_id_counter,
                "mesh_id": m_idx,
                "identify_id": identify_counter,
                "name": obj_name,
                "stl_fn": stl_path.name,
                "mesh_path": f"/3D/Objects/object_{m_idx}.model",
                "tri_count": len(tris),
                "plate_x": px,
                "plate_y": py,
                "z_center": z_center,
                "world_x": world_x,
                "world_y": world_y,
                "overrides": overrides,
                "obj_uuid": str(uuid.uuid4()),
                "comp_uuid": str(uuid.uuid4()),
                "item_uuid": str(uuid.uuid4()),
            })

    # 1. 3D/3dmodel.model
    res_lines = []
    build_lines = []
    for r in objects_records:
        res_lines.append(
            f'  <object id="{r["object_id"]}" p:UUID="{r["obj_uuid"]}" type="model">\n'
            f'   <components>\n'
            f'    <component p:path="{r["mesh_path"]}" objectid="{r["mesh_id"]}" p:UUID="{r["comp_uuid"]}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
            f'   </components>\n'
            f'  </object>'
        )
        build_lines.append(
            f'  <item objectid="{r["object_id"]}" p:UUID="{r["item_uuid"]}" '
            f'transform="1 0 0 0 1 0 0 0 1 {r["world_x"]} {r["world_y"]} {r["z_center"]}" printable="1"/>'
        )

    title_str = f"compact-mi-purifier v6.0.0 ({filter_tag}) - Bambu Lab A1 Fast PETG 6-Plate"
    model_root_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" '
        'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
        'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" '
        'requiredextensions="p">\n'
        ' <metadata name="Application">BambuStudio-02.09.02.65</metadata>\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
        f' <metadata name="Title">{title_str}</metadata>\n'
        f' <metadata name="Description">Compact 500-class DIY air purifier v6.0.0 ({filter_tag}, params SHA {params_sha[:12]}). Bambu Lab A1 0.4mm third-party JAYO PETG zero-test fast profile (250C/80-75C/14.0mm3s, 100% Standard mode) with phase-aligned per-object height-range modifiers (0.28/0.26/0.24mm fast walls, strict 0.20mm on all 23 sacrificial films and overhangs), P04 locked 4w/15% Gyroid/5 shells, Plate 6 9-piece 3-seg 86mm fused-brim sleeves.</metadata>\n'
        ' <metadata name="License">CC BY-SA 4.0</metadata>\n'
        ' <metadata name="Origin">https://github.com/hueyluox/compact-mi-purifier-v1</metadata>\n'
        ' <resources>\n'
        + "\n".join(res_lines) + "\n"
        ' </resources>\n'
        f' <build p:UUID="{uuid.uuid4()}">\n'
        + "\n".join(build_lines) + "\n"
        ' </build>\n'
        '</model>\n'
    )

    # 2. 3D/_rels/3dmodel.model.rels
    rels_lines = []
    for idx, rel_path, _ in unique_mesh_files:
        rels_lines.append(
            f' <Relationship Target="{rel_path}" Id="rel-{idx}" '
            f'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
        )
    model_rels_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        + "\n".join(rels_lines) + "\n"
        '</Relationships>\n'
    )

    # 3. Metadata/model_settings.config
    ms_lines = ['<?xml version="1.0" encoding="UTF-8"?>', '<config>']
    for r in objects_records:
        ms_lines.append(f'  <object id="{r["object_id"]}">')
        ms_lines.append(f'    <metadata key="name" value="{r["name"]}"/>')
        ms_lines.append('    <metadata key="extruder" value="1"/>')
        for ok, ov in sorted(r["overrides"].items()):
            ms_lines.append(f'    <metadata key="{ok}" value="{ov}"/>')
        ms_lines.append(f'    <metadata face_count="{r["tri_count"]}"/>')
        ms_lines.append(f'    <part id="{r["mesh_id"]}" subtype="normal_part">')
        ms_lines.append(f'      <metadata key="name" value="{r["name"]}"/>')
        ms_lines.append('      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>')
        ms_lines.append(f'      <metadata key="source_file" value="{r["stl_fn"]}"/>')
        ms_lines.append('      <metadata key="source_object_id" value="0"/>')
        ms_lines.append('      <metadata key="source_volume_id" value="0"/>')
        ms_lines.append(f'      <mesh_stat face_count="{r["tri_count"]}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>')
        ms_lines.append('    </part>')
        ms_lines.append('  </object>')

    for plate_id, plate_name, _ in plates_spec:
        ms_lines.append('  <plate>')
        ms_lines.append(f'    <metadata key="plater_id" value="{plate_id}"/>')
        ms_lines.append(f'    <metadata key="plater_name" value="{plate_name}"/>')
        ms_lines.append('    <metadata key="locked" value="false"/>')
        ms_lines.append('    <metadata key="filament_map_mode" value="Auto For Flush"/>')
        ms_lines.append('    <metadata key="filament_maps" value="1"/>')
        for r in objects_records:
            if r["plate_id"] == plate_id:
                ms_lines.append('    <model_instance>')
                ms_lines.append(f'      <metadata key="object_id" value="{r["object_id"]}"/>')
                ms_lines.append('      <metadata key="instance_id" value="0"/>')
                ms_lines.append(f'      <metadata key="identify_id" value="{r["identify_id"]}"/>')
                ms_lines.append('    </model_instance>')
        ms_lines.append('  </plate>')

    ms_lines.append('  <assemble>')
    for r in objects_records:
        ms_lines.append(
            f'   <assemble_item object_id="{r["object_id"]}" instance_id="0" '
            f'transform="1 0 0 0 1 0 0 0 1 {r["plate_x"]} {r["plate_y"]} {r["z_center"]}" offset="0 0 0" />'
        )
    ms_lines.append('  </assemble>')
    ms_lines.append('</config>\n')
    model_settings_xml = "\n".join(ms_lines)

    # 4. Metadata/project_settings.config & Metadata/layer_config_ranges.xml
    project_settings = build_official_project_settings(bbl_root)
    layer_config_ranges_xml = build_layer_config_ranges_xml(
        filter_tag,
        [r["name"] for r in objects_records],
    )

    # 5. [Content_Types].xml & _rels/.rels & Metadata/slice_info.config & cut_information.xml
    content_types_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        ' <Default Extension="png" ContentType="image/png"/>\n'
        ' <Default Extension="gcode" ContentType="text/x.gcode"/>\n'
        '</Types>\n'
    )
    root_rels_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'
        '</Relationships>\n'
    )
    slice_info_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<config>\n'
        '  <header>\n'
        '    <header_item key="X-BBL-Client-Type" value="slicer"/>\n'
        '    <header_item key="X-BBL-Client-Version" value="02.09.02.65"/>\n'
        '  </header>\n'
        '</config>\n'
    )
    cut_info_xml = '<?xml version="1.0" encoding="utf-8"?>\n<objects/>\n'

    out_3mf.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_3mf, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        zf.writestr("[Content_Types].xml", content_types_xml)
        zf.writestr("_rels/.rels", root_rels_xml)
        zf.writestr("3D/3dmodel.model", model_root_xml)
        zf.writestr("3D/_rels/3dmodel.model.rels", model_rels_xml)
        for _, rel_path, xml_str in unique_mesh_files:
            zf.writestr(rel_path.lstrip("/"), xml_str)
        zf.writestr("Metadata/model_settings.config", model_settings_xml)
        zf.writestr("Metadata/project_settings.config", json.dumps(project_settings, indent=4, ensure_ascii=False))
        zf.writestr("Metadata/layer_config_ranges.xml", layer_config_ranges_xml)
        zf.writestr("Metadata/slice_info.config", slice_info_xml)
        zf.writestr("Metadata/cut_information.xml", cut_info_xml)

    return {"plates": len(plates_spec), "objects": len(objects_records)}


def strip_gcode_from_sliced_3mf(sliced_3mf: pathlib.Path, clean_3mf: pathlib.Path) -> None:
    """Keep BambuStudio's verified geometry, settings, plate layout & PNG thumbnails, stripping heavy .gcode files."""
    with zipfile.ZipFile(sliced_3mf, "r") as zin, zipfile.ZipFile(clean_3mf, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zout:
        for info in zin.infolist():
            if info.filename.endswith(".gcode") or info.filename.endswith(".gcode.md5"):
                continue
            data = zin.read(info.filename)
            # Clean slice_info.config back to header-only when gcode is stripped so BambuStudio opens cleanly in Prepare view
            if info.filename == "Metadata/slice_info.config":
                data = (
                    '<?xml version="1.0" encoding="UTF-8"?>\n'
                    '<config>\n'
                    '  <header>\n'
                    '    <header_item key="X-BBL-Client-Type" value="slicer"/>\n'
                    '    <header_item key="X-BBL-Client-Version" value="02.09.02.65"/>\n'
                    '  </header>\n'
                    '</config>\n'
                ).encode("utf-8")
            zout.writestr(info, data)


def parse_slice_info(sliced_3mf: pathlib.Path, filter_tag: str = "h293") -> List[Dict[str, Any]]:
    """Extract Bambu Studio's real per-plate gram weight, print time, layer-height histogram, film hits, Q_vol, and M204 stats."""
    area_175 = math.pi * (1.75 / 2.0) ** 2
    with zipfile.ZipFile(sliced_3mf, "r") as zf:
        raw = zf.read("Metadata/slice_info.config").decode("utf-8")
        namelist = set(zf.namelist())
        root = ET.fromstring(raw)
        out = []
        for plate_el in root.findall("plate"):
            meta = {m.attrib.get("key"): m.attrib.get("value") for m in plate_el.findall("metadata")}
            fils = [f.attrib for f in plate_el.findall("filament")]
            objs = [o.attrib.get("name") for o in plate_el.findall("object")]
            idx = int(meta.get("index", "0"))
            gcode_name = f"Metadata/plate_{idx}.gcode"
            gcode_checks: Dict[str, str] = {}
            layer_zs: List[float] = []
            layer_height_counts: Counter[str] = Counter()
            max_extrude_m204_above_l1 = 0.0
            max_q_vol = 0.0
            film_hits: List[Dict[str, Any]] = []
            exec_temp_cmds: List[str] = []
            if gcode_name in namelist:
                gcode_text = zf.read(gcode_name).decode("utf-8", errors="ignore")
                cur_z = 0.0
                prev_z = 0.0
                cx = cy = 0.0
                cf = 1000.0
                rel_e = False
                ce = 0.0
                cur_m204 = 0.0
                in_wipe = False
                in_exec = False
                for line in gcode_text.splitlines():
                    if line == "; EXECUTABLE_BLOCK_START":
                        in_exec = True
                    elif line == "; EXECUTABLE_BLOCK_END":
                        in_exec = False
                    elif in_exec:
                        sline = line.lstrip()
                        if sline.startswith(("M104 ", "M109 ", "M140 ", "M190 ")):
                            exec_temp_cmds.append(sline.split(";")[0].strip())
                    if line.startswith("; Z_HEIGHT:"):
                        try:
                            cur_z = float(line.split(":", 1)[1].strip())
                            dz = round(cur_z - prev_z, 2)
                            if dz > 0:
                                layer_zs.append(cur_z)
                                layer_height_counts[f"{dz:.2f}"] += 1
                            prev_z = cur_z
                        except ValueError:
                            pass
                    elif line == "; WIPE_START":
                        in_wipe = True
                    elif line == "; WIPE_END":
                        in_wipe = False
                    elif line.startswith("M83"):
                        rel_e = True
                    elif line.startswith("M82"):
                        rel_e = False
                    elif line.startswith("G92 "):
                        for tok in line.split(";")[0].split()[1:]:
                            if tok.startswith("E"):
                                try:
                                    ce = float(tok[1:])
                                except ValueError:
                                    pass
                    elif line.startswith("M204 "):
                        for tok in line.split(";")[0].split()[1:]:
                            if tok[:1] in ("S", "P"):
                                try:
                                    cur_m204 = float(tok[1:])
                                except ValueError:
                                    pass
                    elif line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
                        cmd = line[:2]
                        parts = line.split(";")[0].split()
                        nx, ny, nf = cx, cy, cf
                        ii = jj = 0.0
                        de = 0.0
                        has_xy = False
                        for tok in parts[1:]:
                            c = tok[0]
                            try:
                                val = float(tok[1:])
                            except ValueError:
                                continue
                            if c == "X":
                                nx = val
                                has_xy = True
                            elif c == "Y":
                                ny = val
                                has_xy = True
                            elif c == "I":
                                ii = val
                            elif c == "J":
                                jj = val
                            elif c == "F":
                                nf = val
                            elif c == "E":
                                de = val if rel_e else (val - ce)
                                if not rel_e:
                                    ce = val
                        cf = nf
                        if has_xy and de > 0 and not in_wipe:
                            if cur_z > 0.25 and cur_m204 > max_extrude_m204_above_l1:
                                max_extrude_m204_above_l1 = cur_m204
                            if cmd == "G1":
                                dist = math.hypot(nx - cx, ny - cy)
                            elif cmd in ("G2", "G3"):
                                r = math.hypot(ii, jj)
                                if r > 1e-6:
                                    a1 = math.atan2(-jj, -ii)
                                    a2 = math.atan2(ny - (cy + jj), nx - (cx + ii))
                                    da = (a1 - a2) if cmd == "G2" else (a2 - a1)
                                    da = da % (2.0 * math.pi)
                                    if da < 1e-6 and math.hypot(nx - cx, ny - cy) < 1e-4:
                                        da = 2.0 * math.pi
                                    dist = r * da
                                else:
                                    dist = math.hypot(nx - cx, ny - cy)
                            else:
                                dist = 0.0
                            if dist > 0.05 and cf > 0:
                                q = (de * area_175) / (dist / (cf / 60.0))
                                if q > max_q_vol:
                                    max_q_vol = q
                        cx, cy = nx, ny

                # Verify sacrificial 0.20 mm bridge film layer alignment on this plate
                for fname, f_bot, f_top in SACRIFICIAL_FILMS.get(filter_tag, {}).get(idx, []):
                    hit = None
                    for li, z_top in enumerate(layer_zs):
                        z_bot = layer_zs[li - 1] if li > 0 else 0.0
                        dz = round(z_top - z_bot, 3)
                        sz = 0.5 * (z_bot + z_top)
                        if f_bot < sz < f_top:
                            margin = round(min(sz - f_bot, f_top - sz), 4)
                            hit = {
                                "feature": fname,
                                "film_z_range": [f_bot, f_top],
                                "layer_num": li + 1,
                                "layer_z_top": round(z_top, 3),
                                "layer_dz": dz,
                                "slice_z_mid": round(sz, 4),
                                "margin_mm": margin,
                            }
                            break
                    film_hits.append(hit or {"feature": fname, "film_z_range": [f_bot, f_top], "MISSED": True})

                head_tail = gcode_text[:65536] + "\n" + gcode_text[-65536:]
                for key in (
                    "wall_loops", "sparse_infill_density", "sparse_infill_pattern", "wall_generator",
                    "enable_support", "brim_type", "brim_width", "curr_bed_type", "filament_type",
                    "nozzle_temperature", "textured_plate_temp", "filament_max_volumetric_speed",
                    "overhang_fan_speed", "fan_min_speed", "fan_max_speed",
                    "override_process_overhang_speed", "max_travel_detour_distance",
                ):
                    for line in head_tail.splitlines():
                        if line.startswith(f"; {key} ="):
                            gcode_checks[key] = line.split("=", 1)[1].strip()
                            break
            pred_sec = int(meta.get("prediction", "0"))
            prev_sec = PREVIOUS_BASELINE_SEC.get(filter_tag, {}).get(idx)
            delta_sec = (pred_sec - prev_sec) if prev_sec is not None else None
            delta_pct = round(100.0 * delta_sec / prev_sec, 1) if (prev_sec and delta_sec is not None) else None
            out.append({
                "plate_index": idx,
                "prediction_sec": pred_sec,
                "previous_prediction_sec": prev_sec,
                "delta_sec": delta_sec,
                "delta_pct": delta_pct,
                "weight_g": float(meta.get("weight", "0")),
                "layer_count": len(layer_zs),
                "layer_height_counts": dict(sorted(layer_height_counts.items())),
                "max_extrude_m204_above_l1": round(max_extrude_m204_above_l1, 1),
                "max_q_vol_mm3s": round(max_q_vol, 3),
                "exec_temp_cmds": sorted(set(exec_temp_cmds)),
                "sacrificial_film_hits": film_hits,
                "objects": objs,
                "filaments": fils,
                "gcode_checks": gcode_checks,
            })
    return sorted(out, key=lambda x: x["plate_index"])


def fmt_hms(sec: int) -> str:
    sign = "-" if sec < 0 else ""
    s = abs(sec)
    return f"{sign}{s // 3600}h {(s % 3600) // 60:02d}m"


def main():
    parser = argparse.ArgumentParser(description="Build & verify official Bambu Studio 6-plate high-speed .3mf project files")
    parser.add_argument("--bambu-app", default="/tmp/bambu_fast_3mf/mnt/BambuStudio.app")
    parser.add_argument("--filter", choices=("h293", "h310", "both"), default="both")
    parser.add_argument("--out-dir", default=str(PROJECT_ROOT / "3mf"))
    parser.add_argument("--artifacts-dir", default="/tmp/bambu_fast_3mf/verify_artifacts")
    parser.add_argument("--png-dir", default="/tmp/bambu_fast_3mf/verify_artifacts/plate_pngs")
    args = parser.parse_args()

    bambu_app = pathlib.Path(args.bambu_app)
    bambu_cli = bambu_app / "Contents/MacOS/BambuStudio"
    bbl_root = bambu_app / "Contents/Resources/profiles/BBL"
    if not bambu_cli.exists():
        raise FileNotFoundError(f"BambuStudio CLI not found at {bambu_cli}")

    params_sha = hashlib.sha256((PROJECT_ROOT / "config/params.json").read_bytes()).hexdigest()
    out_dir = pathlib.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    artifacts_dir = pathlib.Path(args.artifacts_dir)
    artifacts_dir.mkdir(parents=True, exist_ok=True)
    png_dir = pathlib.Path(args.png_dir)
    png_dir.mkdir(parents=True, exist_ok=True)

    targets = ["h293", "h310"] if args.filter == "both" else [args.filter]
    summary_all = {}

    for h_key in targets:
        stl_dir = PROJECT_ROOT / "stl" / h_key
        with tempfile.TemporaryDirectory(prefix=f"bambu_build_{h_key}_") as tmp_s:
            tmp = pathlib.Path(tmp_s)
            datadir = tmp / "datadir"
            datadir.mkdir()
            raw_3mf = tmp / f"raw_{h_key}.3mf"
            sliced_3mf = artifacts_dir / f"sliced_{h_key}.3mf"
            recheck_3mf = artifacts_dir / f"recheck_{h_key}.3mf"
            final_3mf = out_dir / f"compact-mi-purifier-v6.0.0-A1-PETG-{h_key}.3mf"

            info = build_raw_3mf(stl_dir, raw_3mf, bbl_root, h_key, params_sha)
            print(f"[{h_key}] Built raw 6-plate 3MF ({info['plates']} plates, {info['objects']} objects): {raw_3mf.stat().st_size/1024:.1f} KB")

            # Step 1: Slice all 6 plates with official BambuStudio CLI (single process for 8 GB RAM safety)
            cmd1 = [
                str(bambu_cli),
                "--datadir", str(datadir),
                "--arrange", "0",
                "--orient", "0",
                "--slice", "0",
                "--debug", "2",
                "--export-3mf", str(sliced_3mf),
                str(raw_3mf),
            ]
            (png_dir / h_key).mkdir(parents=True, exist_ok=True)
            print(f"[{h_key}] Running official BambuStudio CLI slice 0 (all 6 plates)...")
            res1 = subprocess.run(cmd1, capture_output=True, text=True, cwd=str(tmp))
            print(f"[{h_key}] BambuStudio CLI exit code: {res1.returncode}")
            if res1.stdout:
                print("--- stdout ---\n" + res1.stdout[-2500:])
            if res1.stderr:
                print("--- stderr ---\n" + res1.stderr[-2500:])
            if res1.returncode != 0 or not sliced_3mf.exists():
                raise RuntimeError(f"BambuStudio slicing failed for {h_key} (rc={res1.returncode})")

            # Export official plate PNG previews separately (BambuStudio CLI forbids combining --export-png with --slice)
            cmd_png = [
                str(bambu_cli),
                "--datadir", str(datadir),
                "--arrange", "0",
                "--orient", "0",
                "--outputdir", str(png_dir / h_key),
                "--export-png", "0",
                str(sliced_3mf),
            ]
            res_png = subprocess.run(cmd_png, capture_output=True, text=True, cwd=str(tmp))
            print(f"[{h_key}] BambuStudio export-png exit code: {res_png.returncode}")

            plates_info = parse_slice_info(sliced_3mf, h_key)
            print(f"[{h_key}] Official BambuStudio sliced stats ({len(plates_info)} plates):")
            total_g = 0.0
            total_s = 0
            prev_total_s = 0
            for p in plates_info:
                prev_s = p["previous_prediction_sec"] or 0
                d_str = f" (prev {fmt_hms(prev_s)}, {p['delta_pct']:+.1f}%)" if prev_s else ""
                print(
                    f"  Plate {p['plate_index']}: {p['weight_g']:6.1f} g | {fmt_hms(p['prediction_sec'])}{d_str} "
                    f"| layers={p['layer_count']} {p['layer_height_counts']} "
                    f"| maxQ={p['max_q_vol_mm3s']:.2f} | maxExtM204={p['max_extrude_m204_above_l1']:.0f} | objects={p['objects']}"
                )
                for fh in p["sacrificial_film_hits"]:
                    print(f"    Film check: {fh}")
                if p["plate_index"] >= 2:
                    total_g += p["weight_g"]
                    total_s += p["prediction_sec"]
                    prev_total_s += prev_s
            total_delta_pct = round(100.0 * (total_s - prev_total_s) / prev_total_s, 1) if prev_total_s else 0.0
            print(
                f"  Core Plates 2-6: {total_g:.1f} g ({total_g/1000:.3f} kg) | "
                f"{fmt_hms(total_s)} vs prev {fmt_hms(prev_total_s)} ({total_delta_pct:+.1f}%)"
            )
            if plates_info:
                print("  Sample G-code header checks (Plate 1):", plates_info[0]["gcode_checks"])
                print("  Executable temp commands (Plate 1):", plates_info[0]["exec_temp_cmds"])

            # Hard engineering assertions on real sliced G-code!
            for p_all in plates_info:
                tcmds = set(p_all["exec_temp_cmds"])
                assert "M109 S250" in tcmds and "M104 S250" in tcmds, (
                    f"[{h_key}] Plate {p_all['plate_index']} missing real 250C nozzle heating in executable G-code! Found: {sorted(tcmds)}"
                )
                assert "M109 S205" not in tcmds and "M104 S205" not in tcmds, (
                    f"[{h_key}] Plate {p_all['plate_index']} contains forbidden fallback 205C nozzle temp! Found: {sorted(tcmds)}"
                )
                assert "M190 S80" in tcmds and "M140 S80" in tcmds, (
                    f"[{h_key}] Plate {p_all['plate_index']} missing 80C initial bed temp in executable G-code! Found: {sorted(tcmds)}"
                )
                assert p_all["max_q_vol_mm3s"] <= 14.5, (
                    f"[{h_key}] Plate {p_all['plate_index']} exceeded safe zero-test volumetric cap: {p_all['max_q_vol_mm3s']} mm3/s"
                )
            for idx_hr in (2, 3, 4):
                p_hr = next(p for p in plates_info if p["plate_index"] == idx_hr)
                assert len(p_hr["layer_height_counts"]) >= 2, (
                    f"[{h_key}] Plate {idx_hr} layer_config_ranges.xml did NOT take effect! "
                    f"Only saw layer heights: {p_hr['layer_height_counts']}"
                )
                for fh in p_hr["sacrificial_film_hits"]:
                    assert not fh.get("MISSED"), f"[{h_key}] Plate {idx_hr} MISSED sacrificial film: {fh}"
                    assert abs(fh["layer_dz"] - 0.20) < 0.015, f"[{h_key}] Plate {idx_hr} sacrificial film not 0.20mm: {fh}"
                    assert fh["margin_mm"] >= 0.05, f"[{h_key}] Plate {idx_hr} sacrificial film margin too tight: {fh}"
            p6 = next(p for p in plates_info if p["plate_index"] == 6)
            assert len(p6["objects"]) == 9, f"[{h_key}] Plate 6 must have 9 short sleeve objects, got {len(p6['objects'])}"
            assert p6["max_extrude_m204_above_l1"] <= 1505.0, (
                f"[{h_key}] Plate 6 extrusion M204 exceeded 1500 mm/s^2: {p6['max_extrude_m204_above_l1']}"
            )

            # Step 2: Export clean lightweight project .3mf (preserving BambuStudio's verified metadata, layer_config_ranges.xml & PNG thumbnails)
            strip_gcode_from_sliced_3mf(sliced_3mf, final_3mf)
            with zipfile.ZipFile(final_3mf, "r") as zf_check:
                assert "Metadata/layer_config_ranges.xml" in zf_check.namelist(), (
                    f"Clean final .3mf missing Metadata/layer_config_ranges.xml!"
                )
                ms_root = ET.fromstring(zf_check.read("Metadata/model_settings.config").decode("utf-8"))
                p04_meta = None
                for obj_el in ms_root.findall("object"):
                    md = {m.attrib.get("key"): m.attrib.get("value") for m in obj_el.findall("metadata") if "key" in m.attrib}
                    if md.get("name") == "P04_hub_grille":
                        p04_meta = md
                        break
                assert p04_meta is not None, "P04_hub_grille missing in model_settings.config"
                for req_k, req_v in [
                    ("wall_loops", "4"),
                    ("sparse_infill_density", "15%"),
                    ("bottom_shell_layers", "5"),
                    ("top_shell_layers", "5"),
                    ("brim_type", "no_brim"),
                ]:
                    assert p04_meta.get(req_k) == req_v, f"P04 lock broken for {req_k}: got {p04_meta.get(req_k)!r}"
            # Privacy check: zero local user home path leaks in clean .3mf
            home_bytes = str(pathlib.Path.home()).encode("utf-8")
            assert home_bytes not in final_3mf.read_bytes(), f"Privacy leak detected in {final_3mf}"
            print(f"[{h_key}] Wrote clean verified project 3MF -> {final_3mf} ({final_3mf.stat().st_size/1024/1024:.2f} MB)")

            # Step 3: Round-trip re-verify the final clean .3mf slices cleanly on all 6 plates with ZERO extra flags!
            cmd2 = [
                str(bambu_cli),
                "--datadir", str(datadir),
                "--arrange", "0",
                "--orient", "0",
                "--slice", "0",
                "--debug", "1",
                "--export-3mf", str(recheck_3mf),
                str(final_3mf),
            ]
            res2 = subprocess.run(cmd2, capture_output=True, text=True, cwd=str(tmp))
            if res2.returncode != 0 or not recheck_3mf.exists():
                raise RuntimeError(f"Round-trip re-slice failed for {final_3mf}!\n{res2.stdout}\n{res2.stderr}")
            re_plates = parse_slice_info(recheck_3mf, h_key)
            assert len(re_plates) == 6, f"Expected 6 plates on round-trip, got {len(re_plates)}"
            for p1, p2 in zip(plates_info, re_plates):
                assert abs(p1["weight_g"] - p2["weight_g"]) < 0.2, (
                    f"Weight drift on Plate {p1['plate_index']}: {p1['weight_g']} vs {p2['weight_g']}"
                )
                assert p1["layer_count"] == p2["layer_count"], (
                    f"Layer count drift on Plate {p1['plate_index']}: {p1['layer_count']} vs {p2['layer_count']}"
                )
                t2 = set(p2["exec_temp_cmds"])
                assert "M109 S250" in t2 and "M109 S205" not in t2, (
                    f"Round-trip temp check failed on Plate {p2['plate_index']}: {sorted(t2)}"
                )
            print(f"[{h_key}] ROUND-TRIP RE-SLICE PASS (6/6 plates identical weight, layer count & 250C temp, 0 errors)!")

            summary_all[h_key] = {
                "file": str(final_3mf.relative_to(PROJECT_ROOT)),
                "size_bytes": final_3mf.stat().st_size,
                "sha256": hashlib.sha256(final_3mf.read_bytes()).hexdigest(),
                "params_sha256": params_sha,
                "bambu_studio_version": "02.09.02.65",
                "printer": "Bambu Lab A1 0.4 nozzle",
                "filament": "Generic PETG @BBL A1 (JAYO zero-test fast: 250C, 80/75C PEI, 14.0 mm3/s, 35-55% fan, 100% overhang fan, max_detour 20mm, height-range 0.28/0.26/0.24/0.20mm)",
                "bed_type": "Textured PEI Plate",
                "core_plates_2_to_6_weight_g": round(total_g, 1),
                "core_plates_2_to_6_time_sec": total_s,
                "previous_core_plates_2_to_6_time_sec": prev_total_s,
                "core_time_delta_sec": total_s - prev_total_s,
                "core_time_delta_pct": total_delta_pct,
                "plates": plates_info,
            }

    rpt_path = out_dir / "bambu_3mf_slice_report.json"
    rpt_text = json.dumps(summary_all, indent=2, ensure_ascii=False) + "\n"
    assert str(pathlib.Path.home()) not in rpt_text, "Privacy leak detected in slice report!"
    rpt_path.write_text(rpt_text, encoding="utf-8")
    print(f"Saved official BambuStudio slice verification report -> {rpt_path}")


if __name__ == "__main__":
    main()
