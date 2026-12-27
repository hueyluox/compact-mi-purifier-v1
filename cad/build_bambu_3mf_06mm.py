#!/usr/bin/env python3
"""
Build official Bambu Studio 6-plate .3mf project files for Bambu Lab A1
(0.6 mm Hardened Steel nozzle + official Bambu PETG Basic, 2-color single-spool-per-plate,
anti-layer-shift + anti-stringing tuned, zero AMS required) directly from the frozen v6.0.0 STLs
and official BambuStudio BBL system profiles.

Two-color single-spool-per-plate layout (zero mid-plate swaps, NO AMS required):
  - Filament 1 (extruder=1): Bambu PETG Basic — Dark Beige (#C9B99B)
  - Filament 2 (extruder=2): Bambu PETG Basic — Dark Brown (#4E3629)

Plates:
  - Plate 1 (1_深米色_P00公差试块_可选):         P00_fit_test_coupons (extruder=1, no_brim, 0.20 mm)
  - Plate 2 (2_深棕色_P01底座_变速防错层):       P01_base (extruder=2, 5 mm inner brim, 0.30/0.20 mm)
  - Plate 3 (3_深米色_P02主壳护栅导叶_变速防错层): P02_body_guard_vanes (extruder=1, no_brim, 0.30/0.24/0.20 mm)
  - Plate 4 (4_深米色_P04电机吊座_锁3墙勿改):     P04_hub_grille (extruder=1, no_brim, LOCKED 3w/15% Gyroid/5 shells, 0.30/0.24/0.20 mm)
  - Plate 5 (5_深米色_P05旋扣顶盖):              P05_pod_lid (extruder=1, no_brim, 0.30/0.20 mm)
  - Plate 6 (6_深棕色_P06三段短柱x9+P07旋钮_防倒盘): 9x P06_3seg (3x3 fused 10 mm outer brim, <=1500->1200 mm/s^2)
                                                  + P07_limit_knob (extruder=2, no_brim, >=30 mm clear of 3x3 brim, 0.20 mm)

When run with official BambuStudio CLI (strictly 1 process at a time for 8 GB RAM safety), this script:
  1. Slices all 6 plates and verifies zero errors / zero out-of-bounds / 1-color-per-plate / Spiral Z-hop /
     M204 anti-shift limits / real Q_vol / all 23 (+3 h310 + 1 P00) sacrificial 0.20 mm films / P07 T18 spline XY paths;
  2. Exports official plate PNG thumbnails and full verification artifacts under /tmp/bambu_06_3mf/verify_artifacts/;
  3. Strips heavy embedded .gcode to produce clean ~1.5 MB project .3mf files, checks zero local path leaks,
     and round-trip re-slices all 6 plates identically with zero extra CLI flags.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import pathlib
import struct
import subprocess
import tempfile
import uuid
import xml.etree.ElementTree as ET
import zipfile
from collections import Counter
from typing import Any, Dict, List, Optional, Tuple

PROJECT_ROOT = pathlib.Path(__file__).resolve().parent.parent

# Reference 0.4 mm fast PETG baseline times (from 3mf/bambu_3mf_slice_report.json) for comparison
BASELINE_04MM_SEC: Dict[str, Dict[int, int]] = {
    "h293": {1: 3066, 2: 18506, 3: 66560, 4: 90039, 5: 9825, 6: 22732},
    "h310": {1: 3066, 2: 20137, 3: 66560, 4: 90039, 5: 9825, 6: 22732},
}

# Phase-aligned per-object height-range tables for 0.6 mm nozzle (initial_layer_print_height = 0.30 mm):
#   - 0.30 mm on pure vertical straight walls (smooth giftable finish + large time savings)
#   - 0.24 mm on gentle transitions (<= 24 deg)
#   - strict 0.20 mm on ALL 42-45 deg overhang zones & ALL 23 sacrificial 0.20 mm bridge films (+ 1 P00 film)
# CRITICAL: P04 ranges NEVER override wall_loops / sparse_infill_density / top_shell_layers / bottom_shell_layers
# so P04 stays strictly locked at 3 walls (~1.86 mm >= 1.68 mm) / 15% Gyroid / 5 bottom & top shells.
HEIGHT_RANGE_TABLES_06: Dict[str, Dict[str, List[Tuple[str, str, Dict[str, str]]]]] = {
    "h293": {
        "P01_base": [
            ("0.30", "2.10", {"layer_height": "0.2", "bridge_speed": "25"}),
            ("2.10", "24.90", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
            ("24.90", "28.50", {"layer_height": "0.2", "bridge_speed": "25", "overhang_4_4_speed": "15"}),
            ("28.50", "61.50", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
            ("61.50", "65.00", {"layer_height": "0.2"}),
        ],
    },
    "h310": {
        "P01_base": [
            ("0.30", "2.10", {"layer_height": "0.2", "bridge_speed": "25"}),
            ("2.10", "42.30", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
            ("42.30", "45.50", {"layer_height": "0.2", "bridge_speed": "25", "overhang_4_4_speed": "15"}),
            ("45.50", "78.50", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
            ("78.50", "82.00", {"layer_height": "0.2"}),
        ],
    },
    "common": {
        "P00_fit_test_coupons": [
            ("0.30", "14.50", {"layer_height": "0.2", "bridge_speed": "25", "overhang_4_4_speed": "15"}),
        ],
        "P02_body_guard_vanes": [
            ("0.30", "3.10", {"layer_height": "0.2", "overhang_2_4_speed": "25", "overhang_3_4_speed": "18"}),
            ("3.10", "10.30", {"layer_height": "0.24", "outer_wall_speed": "120", "inner_wall_speed": "150"}),
            ("10.30", "45.10", {"layer_height": "0.2", "overhang_2_4_speed": "20", "overhang_3_4_speed": "15", "overhang_4_4_speed": "12"}),
            ("45.10", "102.10", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
            ("102.10", "156.70", {"layer_height": "0.2", "overhang_2_4_speed": "20", "overhang_3_4_speed": "15", "overhang_4_4_speed": "12"}),
            ("156.70", "160.10", {"layer_height": "0.2", "bridge_speed": "20", "overhang_2_4_speed": "20", "overhang_4_4_speed": "12"}),
            ("160.10", "164.50", {"layer_height": "0.2", "overhang_2_4_speed": "20"}),
        ],
        "P04_hub_grille_slim": [
            # Exact synchronized Z grid:
            #   L1=0.30 + 25*0.24 (6.30) + 48*0.20 (15.90) + 31*0.30 (25.20) + 57*0.20 (36.60) + 65*0.24 (52.20)
            #   + 85*0.20 (69.20, hits 68.00..68.20 8x ear films dead-center!) + 129*0.30 (107.90)
            #   + 55*0.20 (118.90, hits 118.10 support top + 118.30 breakaway air gap + 118.50 motor ceiling!)
            #   + 32*0.30 (128.50) -> 527 clean synchronized layers!
            ("0.30", "6.30", {"layer_height": "0.24", "outer_wall_speed": "120", "inner_wall_speed": "150", "overhang_2_4_speed": "25"}),
            ("6.30", "15.90", {"layer_height": "0.2", "bridge_speed": "20", "overhang_2_4_speed": "20", "overhang_3_4_speed": "15", "overhang_4_4_speed": "12"}),
            ("15.90", "25.20", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
            ("25.20", "36.60", {"layer_height": "0.2", "overhang_2_4_speed": "20", "overhang_3_4_speed": "15", "overhang_4_4_speed": "12"}),
            ("36.60", "52.20", {"layer_height": "0.24", "outer_wall_speed": "120", "inner_wall_speed": "150", "overhang_2_4_speed": "20", "overhang_3_4_speed": "15"}),
            ("52.20", "69.20", {"layer_height": "0.2", "bridge_speed": "20", "overhang_2_4_speed": "20", "overhang_3_4_speed": "15", "overhang_4_4_speed": "12"}),
            ("69.20", "107.90", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
            ("107.90", "118.90", {"layer_height": "0.2", "bridge_speed": "20", "overhang_2_4_speed": "20", "overhang_3_4_speed": "15", "overhang_4_4_speed": "12"}),
            ("118.90", "128.50", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
        ],
        "P05_pod_lid": [
            ("0.30", "0.60", {"layer_height": "0.3", "bridge_speed": "25"}),
            ("0.60", "40.80", {"layer_height": "0.2", "bridge_speed": "25", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("40.80", "55.00", {"layer_height": "0.3", "outer_wall_speed": "120", "inner_wall_speed": "150", "sparse_infill_speed": "150"}),
        ],
        "P07_limit_knob": [
            ("0.30", "21.00", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
        ],
        "Rod1_Bottom": [("0.30", "21.10", {"layer_height": "0.2"}), ("21.10", "86.14", {"layer_height": "0.3"})],
        "Rod2_Bottom": [("0.30", "21.10", {"layer_height": "0.2"}), ("21.10", "86.14", {"layer_height": "0.3"})],
        "Rod3_Bottom": [("0.30", "21.10", {"layer_height": "0.2"}), ("21.10", "86.14", {"layer_height": "0.3"})],
        "Rod1_Middle": [
            ("0.30", "21.10", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("21.10", "86.14", {"layer_height": "0.3"}),
        ],
        "Rod2_Middle": [
            ("0.30", "21.10", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("21.10", "86.14", {"layer_height": "0.3"}),
        ],
        "Rod3_Middle": [
            ("0.30", "21.10", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("21.10", "86.14", {"layer_height": "0.3"}),
        ],
        "Rod1_Top": [
            ("0.30", "21.10", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("21.10", "81.14", {"layer_height": "0.3"}),
        ],
        "Rod2_Top": [
            ("0.30", "21.10", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("21.10", "81.14", {"layer_height": "0.3"}),
        ],
        "Rod3_Top": [
            ("0.30", "21.10", {"layer_height": "0.2", "overhang_2_4_speed": "45", "overhang_3_4_speed": "25", "overhang_4_4_speed": "15"}),
            ("21.10", "81.14", {"layer_height": "0.3"}),
        ],
    },
}

# Exact print-space Z intervals of all sacrificial 0.20 mm bridge films (P04_slim uses central tree support under motor plate, so only 8x outer ear films remain on Plate 4!)
SACRIFICIAL_FILMS: Dict[str, Dict[int, List[Tuple[str, float, float]]]] = {
    "h293": {
        1: [("P00 1x M4 coupon film", 10.30, 10.50)],
        2: [("P01 3x M6 nut films", 26.90, 27.10)],
        3: [("P02 8x M4 ear films", 158.30, 158.50)],
        4: [("P04_slim 8x ear Ø9.6 films", 68.00, 68.20)],
    },
    "h310": {
        1: [("P00 1x M4 coupon film", 10.30, 10.50)],
        2: [("P01 3x M6 nut films", 43.90, 44.10)],
        3: [("P02 8x M4 ear films", 158.30, 158.50)],
        4: [("P04_slim 8x ear Ø9.6 films", 68.00, 68.20)],
    },
}

# Expected single-filament assignment per plate (1 = Dark Beige #C9B99B, 2 = Dark Brown #4E3629)
PLATE_EXPECTED_FILAMENT: Dict[int, Tuple[int, str, str]] = {
    1: (1, "Dark Beige", "#C9B99B"),
    2: (2, "Dark Brown", "#4E3629"),
    3: (1, "Dark Beige", "#C9B99B"),
    4: (1, "Dark Beige", "#C9B99B"),
    5: (1, "Dark Beige", "#C9B99B"),
    6: (2, "Dark Brown", "#4E3629"),
}

# Plate 6 P07 placement (mm on 256x256 bed) — used both for layout and T18 spline G-code analysis
P06_GRID_XS = (80.0, 104.0, 128.0)
P06_GRID_YS = (104.0, 128.0, 152.0)
P07_PLATE6_XY = (205.0, 128.0)
P07_SPLINE_LOCAL_OFFSET_Y = 1.90  # Verified from P07_limit_knob.stl geometry


def read_binary_stl_indexed(
    stl_path: pathlib.Path,
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[int, int, int]], Tuple[float, float, float, float, float, float]]:
    """Read binary STL into deduplicated vertex list + triangle indices, centered at XY=0 and Z=0."""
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
    return verts, tris, (min_x, max_x, min_y, max_y, min_z, max_z)


PROFILE_META_KEYS = {
    "type", "name", "inherits", "include", "from", "instantiation",
    "description", "compatible_printers", "setting_id", "filament_id", "sub_path",
}


def resolve_bambu_profile(
    bbl_root: pathlib.Path,
    kind: str,
    filename: str,
    _seen: Optional[set] = None,
) -> Dict[str, Any]:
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


def build_official_project_settings_06mm(bbl_root: pathlib.Path) -> Dict[str, Any]:
    """Assemble official BambuStudio project_settings.config for Bambu Lab A1 0.6 mm + 2x Bambu PETG Basic."""
    machine = resolve_bambu_profile(bbl_root, "machine", "Bambu Lab A1 0.6 nozzle.json")
    process = resolve_bambu_profile(bbl_root, "process", "0.24mm Optimal @BBL A1 0.6 nozzle.json")
    # Official Bambu PETG Basic profile listing "Bambu Lab A1 0.6 nozzle" in compatible_printers:
    fil_raw = json.loads((bbl_root / "filament" / "Bambu PETG Basic @BBL A1 0.8 nozzle.json").read_text(encoding="utf-8"))
    assert "Bambu Lab A1 0.6 nozzle" in fil_raw.get("compatible_printers", []), (
        "Expected 'Bambu Lab A1 0.6 nozzle' in Bambu PETG Basic @BBL A1 0.8 nozzle compatible_printers!"
    )
    filament = resolve_bambu_profile(bbl_root, "filament", "Bambu PETG Basic @BBL A1 0.8 nozzle.json")

    settings: Dict[str, Any] = {}
    for src in (machine, process):
        for k, v in src.items():
            if k in PROFILE_META_KEYS:
                continue
            settings[k] = v

    # Guard against missing official A1 G-code templates (all 5 "include" JSONs inherited via A1 0.4 -> A1 0.6)
    assert ";===== machine: A1" in settings.get("machine_start_gcode", ""), "Missing official A1 machine_start_gcode!"
    assert len(settings.get("machine_start_gcode", "")) >= 10000, f"A1 start G-code too short: {len(settings.get('machine_start_gcode', ''))}"
    assert len(settings.get("machine_end_gcode", "")) >= 2500, f"A1 end G-code too short: {len(settings.get('machine_end_gcode', ''))}"
    assert len(settings.get("change_filament_gcode", "")) >= 5000, f"A1 change_filament_gcode too short: {len(settings.get('change_filament_gcode', ''))}"
    assert len(settings.get("time_lapse_gcode", "")) >= 1000, f"A1 time_lapse_gcode too short: {len(settings.get('time_lapse_gcode', ''))}"
    assert len(settings.get("layer_change_gcode", "")) >= 50, f"A1 layer_change_gcode too short: {len(settings.get('layer_change_gcode', ''))}"
    assert "include" not in settings, "Unexpected 'include' key leaked into project_settings.config!"

    # Populate all filament-indexed keys with exact length 2 (Filament 1 = Dark Beige, Filament 2 = Dark Brown)
    for k, v in filament.items():
        if k in PROFILE_META_KEYS:
            continue
        if isinstance(v, list) and len(v) == 1:
            settings[k] = [v[0], v[0]]
        elif k == "filament_idle_travel_cooling_enabled":
            settings[k] = [str(v), str(v)]
        else:
            # Fixed-length lookup tables (e.g. filament_dev_ams_drying_*) or global filament safety flags
            settings[k] = v

    # Ensure extra BambuStudio project-level filament-indexed arrays also have exact length 2
    extra_len2_defaults: Dict[str, List[str]] = {
        "default_filament_colour": ["", ""],
        "filament_self_index": ["1", "2"],
        "filament_map": ["1", "1"],
        "filament_map_2": ["1", "1"],
        "filament_nozzle_map": ["1", "1"],
        "filament_volume_map": ["0", "0"],
        "filament_is_mixed": ["0", "0"],
        "filament_mixed_components": ["", ""],
        "filament_mixed_gradient": ["0", "0"],
        "filament_mixed_gradient_curve": ["", ""],
        "filament_mixed_gradient_per_part": ["0", "0"],
        "filament_mixed_gradient_range": ["", ""],
        "filament_mixed_sublayer_ratios": ["", ""],
        "filament_retract_length_toolchange": ["nil", "nil"],
        "filament_retract_restart_extra_toolchange": ["nil", "nil"],
        "enable_pressure_advance": ["0", "0"],
        "pressure_advance": ["0.02", "0.02"],
        "overhang_threshold_participating_cooling": ["10%", "10%"],
        "first_x_layer_part_fan_speed": ["0", "0"],
        "first_x_layer_optional_fan_speed": ["0", "0"],
        "optional_cooling_fan_speed": ["0", "0"],
        "optional_fan_full_speed_layer": ["0", "0"],
        "close_optional_fan_first_x_layers": ["3", "3"],
        "ironing_fan_speed": ["-1", "-1"],
        "min_temperature_when_ec": ["-1", "-1"],
    }
    settings.update(extra_len2_defaults)

    # Anti-layer-shift & anti-stringing process settings for 0.6 mm Hardened Steel @ 100% Standard mode:
    #   - 2 walls global (~1.24 mm, matching 3 walls on 0.4 mm); P04 locked per-object at 3 walls (~1.86 mm >= 1.68 mm)
    #   - default_acceleration=3500, outer_wall=2500, inner_wall=3500, top_surface=2000, travel=4500 (-55% Y-bed jolt!)
    #   - Arachne walls, 12% Gyroid infill (P04 locked 15% Gyroid), 0 support, reduce_crossing_wall=1 (detour<=20 mm)
    #   - Strict slow overhangs (45/25/15/15) & bridges (30, 25 on film bands)
    process_overrides: Dict[str, Any] = {
        "layer_height": "0.24",
        "initial_layer_print_height": "0.3",
        "wall_generator": "arachne",
        "wall_loops": "2",
        "top_shell_layers": "4",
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
        "outer_wall_speed": ["120"],
        "inner_wall_speed": ["150"],
        "sparse_infill_speed": ["150"],
        "internal_solid_infill_speed": ["150"],
        "top_surface_speed": ["120"],
        "gap_infill_speed": ["100"],
        "initial_layer_speed": ["35"],
        "initial_layer_infill_speed": ["55"],
        "overhang_1_4_speed": ["0"],
        "overhang_2_4_speed": ["25"],
        "overhang_3_4_speed": ["18"],
        "overhang_4_4_speed": ["12"],
        "overhang_totally_speed": ["12"],
        "bridge_speed": ["25"],
        "default_acceleration": ["3500"],
        "outer_wall_acceleration": ["2500"],
        "inner_wall_acceleration": ["3500"],
        "top_surface_acceleration": ["2000"],
        "travel_acceleration": ["5000"],
        "initial_layer_travel_acceleration": ["3500"],
        "travel_speed": ["500"],
    }

    # Official Bambu PETG Basic @BBL A1 0.8 nozzle (compatible with A1 0.6 nozzle):
    #   - 245 C official PETG Basic temp (eliminates 0.6 mm orifice stringing/ooze blobs while holding full weld @ <=16 mm3/s)
    #   - 80 C L1 -> 75 C regular on Textured PEI Plate
    #   - 16 mm^3/s volumetric cap (smooth glossy surface, zero cold extrusion)
    #   - 0.6 mm Spiral Lift Z-hop (+50% over old 0.4 mm, clears curl cleanly without multi-hour travel tax!) + 0.6 mm retract + 2 mm wipe
    #   - 35-60% regular fan (first 3 layers OFF), 100% overhang/bridge fan @ 10% threshold (BOTH overhang_fan_threshold &
    #     overhang_threshold_participating_cooling = 10% so 44 deg @ 0.62 mm = 31% overhang actually fires M106 S255!)
    filament_overrides_scalar: Dict[str, str] = {
        "nozzle_temperature_initial_layer": "245",
        "nozzle_temperature": "245",
        "textured_plate_temp_initial_layer": "80",
        "textured_plate_temp": "75",
        "hot_plate_temp_initial_layer": "80",
        "hot_plate_temp": "75",
        "filament_max_volumetric_speed": "16",
        "filament_flow_ratio": "0.94",
        "filament_retraction_length": "0.6",
        "filament_wipe": "1",
        "filament_wipe_distance": "2",
        "filament_z_hop": "0.6",
        "filament_z_hop_types": "Spiral Lift",
        "close_fan_the_first_x_layers": "3",
        "fan_min_speed": "35",
        "fan_max_speed": "60",
        "enable_overhang_bridge_fan": "1",
        "overhang_fan_speed": "100",
        "overhang_fan_threshold": "10%",
        "slow_down_layer_time": "8",
        "slow_down_min_speed": "15",
        "override_process_overhang_speed": "0",
        "filament_bridge_speed": "25",
        "filament_overhang_2_4_speed": "25",
        "filament_overhang_3_4_speed": "18",
        "filament_overhang_4_4_speed": "12",
        "filament_overhang_totally_speed": "12",
    }
    filament_overrides: Dict[str, List[str]] = {k: [v, v] for k, v in filament_overrides_scalar.items()}

    machine_overrides: Dict[str, Any] = {
        "z_hop": ["0.6", "0.6"],
        "z_hop_types": ["Spiral Lift", "Spiral Lift"],
    }

    diff_proc = sorted(k for k, v in process_overrides.items() if process.get(k) != v)
    diff_fil = sorted(k for k, v in filament_overrides_scalar.items() if filament.get(k) != [v])
    diff_mach = sorted(k for k, v in machine_overrides.items() if machine.get(k) != v)

    settings.update({
        "from": "project",
        "version": "02.09.02.65",
        "printer_model": "Bambu Lab A1",
        "printer_settings_id": "Bambu Lab A1 0.6 nozzle",
        "print_settings_id": "0.24mm Optimal @BBL A1 0.6 nozzle",
        "filament_settings_id": [
            "Bambu PETG Basic @BBL A1 0.8 nozzle",
            "Bambu PETG Basic @BBL A1 0.8 nozzle",
        ],
        "filament_ids": ["GFG00", "GFG00"],
        "filament_colour": ["#C9B99B", "#4E3629"],
        "filament_type": ["PETG", "PETG"],
        "filament_vendor": ["Bambu Lab", "Bambu Lab"],
        "curr_bed_type": "Textured PEI Plate",
        "print_compatible_printers": ["Bambu Lab A1 0.6 nozzle"],
    })
    settings.update(process_overrides)
    settings.update(filament_overrides)
    settings.update(machine_overrides)
    # 2 filaments -> 4 entries: [process, filament_1, filament_2, machine]
    settings["different_settings_to_system"] = [
        ";".join(diff_proc),
        ";".join(diff_fil),
        ";".join(diff_fil),
        ";".join(diff_mach),
    ]
    return settings


def make_object_model_xml(
    mesh_id: int,
    verts: List[Tuple[float, float, float]],
    tris: List[Tuple[int, int, int]],
    obj_uuid: str,
) -> str:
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
      2. EVERY <range> MUST contain <option opt_key="layer_height">...</option>.
      3. ZERO XML comments inside <objects>.
    """
    ranges_by_name: Dict[str, List[Tuple[str, str, Dict[str, str]]]] = {}
    ranges_by_name.update(HEIGHT_RANGE_TABLES_06[filter_tag])
    ranges_by_name.update(HEIGHT_RANGE_TABLES_06["common"])

    lines = ['<?xml version="1.0" encoding="utf-8"?>', '<objects>']
    for idx_1based, obj_name in enumerate(build_order_names, start=1):
        ranges = ranges_by_name.get(obj_name)
        if not ranges:
            continue
        lines.append(f' <object id="{idx_1based}">')
        for min_z, max_z, opts in ranges:
            assert "layer_height" in opts, f"Missing mandatory layer_height in range {obj_name} [{min_z}, {max_z}]"
            if obj_name in ("P04_hub_grille", "P04_hub_grille_slim"):
                forbidden = {"wall_loops", "sparse_infill_density", "top_shell_layers", "bottom_shell_layers"} & set(opts)
                assert not forbidden, f"P04 height range must never override locked keys: {forbidden}"
            lines.append(f'  <range min_z="{min_z}" max_z="{max_z}">')
            lines.append(f'   <option opt_key="layer_height">{opts["layer_height"]}</option>')
            for ok in sorted(k for k in opts if k != "layer_height"):
                lines.append(f'   <option opt_key="{ok}">{opts[ok]}</option>')
            lines.append('  </range>')
        lines.append(' </object>')
    lines.append('</objects>\n')
    return "\n".join(lines)


def build_raw_3mf_06mm(
    stl_dir: pathlib.Path,
    out_3mf: pathlib.Path,
    bbl_root: pathlib.Path,
    filter_tag: str,
    params_sha: str,
    p02_walls: int = 2,
    p04_only: bool = False,
) -> Dict[str, Any]:
    """Assemble Bambu Studio 0.6 mm two-color 6-plate (or standalone 1-plate P04_slim) .3mf archive before official CLI slicing."""
    p06_3seg_dir = PROJECT_ROOT / "stl" / "P06_3seg_short_A1"
    p06_overrides = {
        "wall_loops": "3",
        "brim_type": "outer_only",
        "brim_width": "10",
        "brim_object_gap": "0.08",
        "outer_wall_speed": "85",
        "inner_wall_speed": "105",
        "sparse_infill_speed": "120",
        "enable_height_slowdown": "1",
        "slowdown_start_height": "0.3",
        "slowdown_end_height": "90",
        "slowdown_start_acc": "1500",
        "slowdown_end_acc": "1200",
        "slowdown_start_speed": "120",
        "slowdown_end_speed": "85",
    }
    # Give P07 on Plate 6 the same gentle <=1500 mm/s^2 acceleration cap so Plate 6 NEVER jolts the 9 sleeves!
    p07_overrides = {
        "wall_loops": "3",
        "brim_type": "no_brim",
        "outer_wall_speed": "70",
        "inner_wall_speed": "90",
        "sparse_infill_speed": "100",
        "enable_height_slowdown": "1",
        "slowdown_start_height": "0.3",
        "slowdown_end_height": "90",
        "slowdown_start_acc": "1500",
        "slowdown_end_acc": "1200",
        "slowdown_start_speed": "100",
        "slowdown_end_speed": "70",
    }

    # Verify Plate 6 clearance mathematically before building:
    # 3x3 fused 10 mm outer brim right edge = max(P06_GRID_XS) + 8.0 (sleeve R) + 0.08 (gap) + 10.0 (brim) = 146.08 mm
    # P07 left edge = P07_PLATE6_XY[0] - 18.0 (knob R) = 187.00 mm -> clearance = 40.92 mm >= 30 mm!
    p06_brim_right = max(P06_GRID_XS) + 8.0 + 0.08 + 10.0
    p07_left = P07_PLATE6_XY[0] - 18.0
    p06_p07_clearance = round(p07_left - p06_brim_right, 2)
    assert p06_p07_clearance >= 30.0, (
        f"Plate 6 P07 clearance from 3x3 brim ({p06_p07_clearance} mm) must be >= 30.0 mm!"
    )

    p04_slim_stl = PROJECT_ROOT / "stl" / "P04_slim_A1" / "P04_hub_grille_slim.stl"
    p04_sup_stl = PROJECT_ROOT / "stl" / "P04_slim_A1" / "P04_center_support_breakaway.stl"
    assert p04_slim_stl.exists(), f"Missing slim P04 STL: {p04_slim_stl}"
    assert p04_sup_stl.exists(), f"Missing breakaway center support STL: {p04_sup_stl}"
    p04_slim_overrides = {
        "wall_loops": "3",
        "sparse_infill_density": "15%",
        "bottom_shell_layers": "5",
        "top_shell_layers": "5",
        "brim_type": "no_brim",
        "enable_support": "0",
        # Progressive height slowdown in top cantilever zone cuts Y-bed jolt in half (3000 -> 1500 mm/s^2) without stalling walls!
        "enable_height_slowdown": "1",
        "slowdown_start_height": "72",
        "slowdown_end_height": "128.5",
        "slowdown_start_acc": "3500",
        "slowdown_end_acc": "1500",
        "slowdown_start_speed": "150",
        "slowdown_end_speed": "115",
    }
    p04_sup_part_overrides = {
        "wall_loops": "2",
        "sparse_infill_density": "5%",
        "bottom_shell_layers": "3",
        "top_shell_layers": "3",
    }
    p02_overrides = {
        "wall_loops": str(p02_walls),
        "brim_type": "no_brim",
        "enable_height_slowdown": "1",
        "slowdown_start_height": "95",
        "slowdown_end_height": "164.5",
        "slowdown_start_acc": "3500",
        "slowdown_end_acc": "1500",
        "slowdown_start_speed": "150",
        "slowdown_end_speed": "115",
    }

    # Each entry: (plate_id, plate_name, [(obj_name, stl_path, extruder, plate_x, plate_y, overrides_dict)])
    plates_spec = [
        (1, "1_深米色_P00公差试块_可选", [
            ("P00_fit_test_coupons", stl_dir / "P00_fit_test_coupons.stl", 1, 128.0, 128.0, {
                "wall_loops": str(p02_walls),
                "brim_type": "no_brim",
            }),
        ]),
        (2, "2_深棕色_P01底座_变速防错层", [
            ("P01_base", stl_dir / "P01_base.stl", 2, 128.0, 128.0, {
                "wall_loops": "3",
                "brim_type": "inner_only",
                "brim_width": "5",
                "brim_object_gap": "0.1",
            }),
        ]),
        (3, "3_深米色_P02主壳护栅导叶_防翘边防错层", [
            ("P02_body_guard_vanes", stl_dir / "P02_body_guard_vanes.stl", 1, 128.0, 128.0, dict(p02_overrides)),
        ]),
        (4, "4_深米色_P04瘦身吊座_锁3墙内嵌可拧支撑", [
            ("P04_hub_grille_slim", p04_slim_stl, 1, 128.0, 128.0, dict(p04_slim_overrides)),
        ]),
        (5, "5_深米色_P05旋扣顶盖", [
            ("P05_pod_lid", stl_dir / "P05_pod_lid.stl", 1, 128.0, 128.0, {
                "wall_loops": "2",
                "brim_type": "no_brim",
            }),
        ]),
        (6, "6_深棕色_P06三段短柱x9+P07旋钮_防倒盘", [
            ("Rod1_Bottom", p06_3seg_dir / "P06_3seg_bottom.stl", 2, P06_GRID_XS[0], P06_GRID_YS[0], dict(p06_overrides)),
            ("Rod2_Bottom", p06_3seg_dir / "P06_3seg_bottom.stl", 2, P06_GRID_XS[1], P06_GRID_YS[0], dict(p06_overrides)),
            ("Rod3_Bottom", p06_3seg_dir / "P06_3seg_bottom.stl", 2, P06_GRID_XS[2], P06_GRID_YS[0], dict(p06_overrides)),
            ("Rod1_Middle", p06_3seg_dir / "P06_3seg_middle.stl", 2, P06_GRID_XS[0], P06_GRID_YS[1], dict(p06_overrides)),
            ("Rod2_Middle", p06_3seg_dir / "P06_3seg_middle.stl", 2, P06_GRID_XS[1], P06_GRID_YS[1], dict(p06_overrides)),
            ("Rod3_Middle", p06_3seg_dir / "P06_3seg_middle.stl", 2, P06_GRID_XS[2], P06_GRID_YS[1], dict(p06_overrides)),
            ("Rod1_Top", p06_3seg_dir / "P06_3seg_top.stl", 2, P06_GRID_XS[0], P06_GRID_YS[2], dict(p06_overrides)),
            ("Rod2_Top", p06_3seg_dir / "P06_3seg_top.stl", 2, P06_GRID_XS[1], P06_GRID_YS[2], dict(p06_overrides)),
            ("Rod3_Top", p06_3seg_dir / "P06_3seg_top.stl", 2, P06_GRID_XS[2], P06_GRID_YS[2], dict(p06_overrides)),
            ("P07_limit_knob", stl_dir / "P07_limit_knob.stl", 2, P07_PLATE6_XY[0], P07_PLATE6_XY[1], dict(p07_overrides)),
        ]),
    ]

    if p04_only:
        plates_spec = [
            (1, "1_深米色_P04瘦身吊座_锁3墙内嵌可拧支撑", [
                ("P04_hub_grille_slim", p04_slim_stl, 1, 128.0, 128.0, dict(p04_slim_overrides)),
            ]),
        ]

    # Cache unique STL meshes so 3x3 P06 short sleeve pieces share geometry cleanly
    stl_cache: Dict[pathlib.Path, Tuple[int, List, List, Tuple]] = {}
    unique_mesh_files: List[Tuple[int, str, str]] = []
    mesh_counter = 0

    def _register_mesh(stl_p: pathlib.Path) -> Tuple[int, List, List, Tuple]:
        nonlocal mesh_counter
        if stl_p not in stl_cache:
            mesh_counter += 1
            verts, tris, bounds = read_binary_stl_indexed(stl_p)
            m_uuid = str(uuid.uuid4())
            rel_model_path = f"/3D/Objects/object_{mesh_counter}.model"
            xml_str = make_object_model_xml(mesh_counter, verts, tris, m_uuid)
            stl_cache[stl_p] = (mesh_counter, verts, tris, bounds)
            unique_mesh_files.append((mesh_counter, rel_model_path, xml_str))
        return stl_cache[stl_p]

    objects_records = []
    obj_id_counter = 100
    identify_counter = 100

    # Bambu Studio 2D plate grid: cols = ceil(sqrt(n_plates)), stride = 256 * 1.2 = 307.2 mm
    plate_stride = 256.0 * 1.2
    plate_cols = math.ceil(math.sqrt(len(plates_spec)))

    for plate_id, plate_name, items in plates_spec:
        col = (plate_id - 1) % plate_cols
        row = (plate_id - 1) // plate_cols
        expected_ext = 1 if p04_only else PLATE_EXPECTED_FILAMENT[plate_id][0]
        for obj_name, stl_path, ext_id, px, py, overrides in items:
            assert ext_id == expected_ext, f"Plate {plate_id} object {obj_name} extruder={ext_id} != {expected_ext}"
            m_idx, verts, tris, bounds = _register_mesh(stl_path)
            h_z = bounds[5] - bounds[4]
            z_center = round(0.5 * h_z, 5)
            parts_list = [{
                "part_name": obj_name,
                "mesh_id": m_idx,
                "mesh_path": f"/3D/Objects/object_{m_idx}.model",
                "stl_fn": stl_path.name,
                "tri_count": len(tris),
                "dz": 0.0,
                "comp_uuid": str(uuid.uuid4()),
                "part_overrides": {},
            }]
            total_tris = len(tris)
            # Attach concentric breakaway center support as locked 2nd sub-part inside P04_hub_grille_slim assembly!
            if obj_name == "P04_hub_grille_slim":
                sm_idx, _, s_tris, s_bounds = _register_mesh(p04_sup_stl)
                s_hz = s_bounds[5] - s_bounds[4]
                s_dz = round(0.5 * s_hz - z_center, 5)  # puts support bottom strictly at Z=0.00, top at Z=118.10!
                parts_list.append({
                    "part_name": "P04_center_support_breakaway",
                    "mesh_id": sm_idx,
                    "mesh_path": f"/3D/Objects/object_{sm_idx}.model",
                    "stl_fn": p04_sup_stl.name,
                    "tri_count": len(s_tris),
                    "dz": s_dz,
                    "comp_uuid": str(uuid.uuid4()),
                    "part_overrides": dict(p04_sup_part_overrides),
                })
                total_tris += len(s_tris)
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
                "extruder": ext_id,
                "stl_fn": stl_path.name,
                "mesh_path": f"/3D/Objects/object_{m_idx}.model",
                "tri_count": total_tris,
                "parts": parts_list,
                "plate_x": px,
                "plate_y": py,
                "z_center": z_center,
                "world_x": world_x,
                "world_y": world_y,
                "overrides": overrides,
                "obj_uuid": str(uuid.uuid4()),
                "item_uuid": str(uuid.uuid4()),
            })

    # 1. 3D/3dmodel.model
    res_lines = []
    build_lines = []
    for r in objects_records:
        comp_lines = [
            f'    <component p:path="{pt["mesh_path"]}" objectid="{pt["mesh_id"]}" p:UUID="{pt["comp_uuid"]}" transform="1 0 0 0 1 0 0 0 1 0 0 {pt["dz"]}"/>'
            for pt in r["parts"]
        ]
        res_lines.append(
            f'  <object id="{r["object_id"]}" p:UUID="{r["obj_uuid"]}" type="model">\n'
            f'   <components>\n'
            + "\n".join(comp_lines) + "\n"
            f'   </components>\n'
            f'  </object>'
        )
        build_lines.append(
            f'  <item objectid="{r["object_id"]}" p:UUID="{r["item_uuid"]}" '
            f'transform="1 0 0 0 1 0 0 0 1 {r["world_x"]} {r["world_y"]} {r["z_center"]}" printable="1"/>'
        )

    title_str = (
        "compact-mi-purifier v6.0.0 P04_slim Standalone - Bambu Lab A1 0.6mm Hardened Steel PETG Basic"
        if p04_only
        else f"compact-mi-purifier v6.0.0 ({filter_tag}) - Bambu Lab A1 0.6mm Hardened Steel PETG Basic 2-Color 6-Plate"
    )
    desc_scope = "universal h293/h310" if p04_only else filter_tag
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
        f' <metadata name="Description">Compact 500-class DIY air purifier v6.0.0 ({desc_scope}, params SHA {params_sha[:12]}). Bambu Lab A1 0.6 mm Hardened Steel nozzle + official Bambu PETG Basic (Dark Beige #C9B99B / Dark Brown #4E3629, zero AMS required). Anti-curl/anti-shift tuned (10% overhang cooling threshold -> 100% fan, 0.6 mm Spiral Lift Z-hop, 245C/80-75C PEI/16 mm3/s, 3500->1500 mm/s^2 height slowdown), slimmed P04 with 8 mm low-drag rings (3D FEM f1_worst=153.1 Hz) and concentric 0.20 mm-gap hand-twist breakaway center support.</metadata>\n'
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
        ms_lines.append(f'    <metadata key="extruder" value="{r["extruder"]}"/>')
        for ok, ov in sorted(r["overrides"].items()):
            ms_lines.append(f'    <metadata key="{ok}" value="{ov}"/>')
        ms_lines.append(f'    <metadata face_count="{r["tri_count"]}"/>')
        for pt in r["parts"]:
            ms_lines.append(f'    <part id="{pt["mesh_id"]}" subtype="normal_part">')
            ms_lines.append(f'      <metadata key="name" value="{pt["part_name"]}"/>')
            ms_lines.append('      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>')
            ms_lines.append(f'      <metadata key="source_file" value="{pt["stl_fn"]}"/>')
            ms_lines.append('      <metadata key="source_object_id" value="0"/>')
            ms_lines.append('      <metadata key="source_volume_id" value="0"/>')
            for pok, pov in sorted(pt["part_overrides"].items()):
                ms_lines.append(f'      <metadata key="{pok}" value="{pov}"/>')
            ms_lines.append(f'      <mesh_stat face_count="{pt["tri_count"]}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>')
            ms_lines.append('    </part>')
        ms_lines.append('  </object>')

    for plate_id, plate_name, _ in plates_spec:
        ms_lines.append('  <plate>')
        ms_lines.append(f'    <metadata key="plater_id" value="{plate_id}"/>')
        ms_lines.append(f'    <metadata key="plater_name" value="{plate_name}"/>')
        ms_lines.append('    <metadata key="locked" value="false"/>')
        ms_lines.append('    <metadata key="filament_map_mode" value="Auto For Flush"/>')
        ms_lines.append('    <metadata key="filament_maps" value="1 1"/>')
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
    project_settings = build_official_project_settings_06mm(bbl_root)
    layer_config_ranges_xml = build_layer_config_ranges_xml(
        filter_tag,
        [r["name"] for r in objects_records],
    )

    # 5. Package metadata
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

    return {
        "plates": len(plates_spec),
        "objects": len(objects_records),
        "p06_p07_clearance_mm": p06_p07_clearance,
    }


def strip_gcode_from_sliced_3mf(sliced_3mf: pathlib.Path, clean_3mf: pathlib.Path) -> None:
    """Preserve BambuStudio's verified geometry, settings, plate layout & PNG thumbnails while stripping .gcode."""
    with zipfile.ZipFile(sliced_3mf, "r") as zin, zipfile.ZipFile(clean_3mf, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zout:
        for info in zin.infolist():
            if info.filename.endswith(".gcode") or info.filename.endswith(".gcode.md5"):
                continue
            data = zin.read(info.filename)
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


def analyze_p07_t18_spline(gcode_text: str) -> Dict[str, Any]:
    """Measure real sliced XY Outer-wall paths of P07_limit_knob's 18-tooth T18 spline bore on Plate 6."""
    scx = P07_PLATE6_XY[0]
    scy = P07_PLATE6_XY[1] + P07_SPLINE_LOCAL_OFFSET_Y
    cur_z = 0.0
    cur_feat = ""
    cx = cy = 0.0
    rel_e = False
    ce = 0.0
    # Sample a clean mid-collet layer around Z=10.1 mm (inside the 4-slot flex collet)
    target_z = None
    pts: List[Tuple[float, float, float, float]] = []  # (ang_deg, r_center, r_inner, width)
    for line in gcode_text.splitlines():
        if line.startswith("; Z_HEIGHT:"):
            cur_z = round(float(line.split(":", 1)[1].strip()), 2)
            if target_z is None and abs(cur_z - 10.1) <= 0.15:
                target_z = cur_z
        elif line.startswith("; FEATURE:"):
            cur_feat = line.split(":", 1)[1].strip()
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
        elif line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
            parts = line.split(";")[0].split()
            nx, ny = cx, cy
            de = 0.0
            for tok in parts[1:]:
                c = tok[0]
                try:
                    val = float(tok[1:])
                except ValueError:
                    continue
                if c == "X":
                    nx = val
                elif c == "Y":
                    ny = val
                elif c == "E":
                    de = val if rel_e else (val - ce)
                    if not rel_e:
                        ce = val
            if target_z is not None and cur_z == target_z and de > 0 and cur_feat == "Outer wall":
                r1 = math.hypot(nx - scx, ny - scy)
                if 2.2 < r1 < 4.2:
                    dist = math.hypot(nx - cx, ny - cy)
                    w_est = (de * math.pi * 0.875 ** 2) / (dist * 0.20) if dist > 0.02 else 0.54
                    ang = math.degrees(math.atan2(ny - scy, nx - scx)) % 360.0
                    pts.append((ang, r1, r1 - 0.5 * w_est, w_est))
            cx, cy = nx, ny

    pts.sort()
    # Count distinct inward tooth tips (local minima of r_center < 3.22 mm) across the 4 collet quadrants
    # (the 4x 1.24 mm flex collet slits sit at 0/90/180/270 deg, leaving 4 quadrants x 3 full teeth + slit-edge flanks)
    tooth_angles = []
    for i in range(len(pts)):
        prev_r = pts[i - 1][1]
        cur_r = pts[i][1]
        next_r = pts[(i + 1) % len(pts)][1]
        if cur_r <= prev_r and cur_r <= next_r and cur_r < 3.22:
            if not tooth_angles or abs(pts[i][0] - tooth_angles[-1]) > 8.0:
                tooth_angles.append(round(pts[i][0], 2))

    # Measure inside clean non-slit arcs (15..75, 105..165, 195..255, 285..345 deg)
    clean_pts = [
        p for p in pts
        if any(lo <= p[0] <= hi for lo, hi in ((15, 75), (105, 165), (195, 255), (285, 345)))
    ]
    if not clean_pts:
        return {"sample_z_mm": target_z, "resolved": False, "segment_count": len(pts)}

    r_inners = [p[2] for p in clean_pts]
    r_centers = [p[1] for p in clean_pts]
    widths = [p[3] for p in clean_pts]
    swing_mm = round(max(r_inners) - min(r_inners), 3)
    return {
        "sample_z_mm": target_z,
        "shaft_center_xy_mm": [round(scx, 2), round(scy, 2)],
        "outer_wall_segment_count": len(pts),
        "clean_quadrant_teeth_detected": len(tooth_angles),
        "detected_tooth_tip_angles_deg": tooth_angles,
        "arachne_line_width_mm_range": [round(min(widths), 3), round(max(widths), 3)],
        "r_center_mm_range": [round(min(r_centers), 3), round(max(r_centers), 3)],
        "r_inner_surface_mm_range": [round(min(r_inners), 3), round(max(r_inners), 3)],
        "measured_tooth_depth_mm": swing_mm,
        "cad_nominal_tooth_depth_mm": 0.200,
        "cad_nominal_r_tip_valley_mm": [2.840, 3.040],
        "pot_shaft_r_tip_valley_mm": [2.980, 2.720],
        "resolved": bool(len(tooth_angles) >= 12 and swing_mm >= 0.14),
    }


def parse_slice_info_06mm(sliced_3mf: pathlib.Path, filter_tag: str = "h293") -> List[Dict[str, Any]]:
    """Extract Bambu Studio's real per-plate stats, single-color proof, Spiral Z-hop proof, Q_vol, M204, film hits & P07 spline."""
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
            max_travel_m204_above_l1 = 0.0
            max_q_vol = 0.0
            spiral_zhop_count = 0
            spiral_zhop_deltas: List[float] = []
            normal_zhop_count = 0
            mid_print_toolchanges = 0
            film_hits: List[Dict[str, Any]] = []
            exec_temp_cmds: List[str] = []
            p07_spline_info: Optional[Dict[str, Any]] = None
            overhang_wall_segs = 0
            overhang_fan_ge240_segs = 0
            overhang_fan_max_s = 0
            overhang_max_speed_mms = 0.0
            support_segs = 0
            support_max_r_mm = 0.0
            support_r_gt_46_segs = 0

            if gcode_name in namelist:
                gcode_text = zf.read(gcode_name).decode("utf-8", errors="ignore")
                cur_z = 0.0
                prev_z = 0.0
                cx = cy = 0.0
                cz = 0.0
                cf = 1000.0
                rel_e = False
                ce = 0.0
                cur_m204_p = 0.0
                cur_m204_t = 0.0
                cur_fan_s = 0
                cur_feat = ""
                in_wipe = False
                in_exec = False
                in_layers = False
                for line in gcode_text.splitlines():
                    if line == "; EXECUTABLE_BLOCK_START":
                        in_exec = True
                    elif line == "; EXECUTABLE_BLOCK_END":
                        in_exec = False
                    elif in_exec:
                        sline = line.lstrip()
                        if sline.startswith(("M104 ", "M109 ", "M140 ", "M190 ")):
                            exec_temp_cmds.append(sline.split(";")[0].strip())
                    if line.startswith("; FEATURE:"):
                        cur_feat = line.split(":", 1)[1].strip()
                    elif line.startswith("M106 "):
                        toks = line.split(";")[0].split()[1:]
                        p_idx = 1
                        s_val = None
                        for tok in toks:
                            if tok.startswith("P"):
                                try:
                                    p_idx = int(tok[1:])
                                except ValueError:
                                    pass
                            elif tok.startswith("S"):
                                try:
                                    s_val = int(float(tok[1:]))
                                except ValueError:
                                    pass
                        if p_idx == 1 and s_val is not None:
                            cur_fan_s = s_val
                    elif line.startswith("M107"):
                        cur_fan_s = 0
                    elif line.startswith("; Z_HEIGHT:"):
                        in_layers = True
                        try:
                            cur_z = float(line.split(":", 1)[1].strip())
                            dz = round(cur_z - prev_z, 2)
                            if dz > 0:
                                layer_zs.append(cur_z)
                                layer_height_counts[f"{dz:.2f}"] += 1
                            prev_z = cur_z
                        except ValueError:
                            pass
                    elif in_layers and line.startswith(("T0", "T1")) and (len(line) == 2 or line[2] in " ;"):
                        mid_print_toolchanges += 1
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
                            try:
                                v = float(tok[1:])
                            except ValueError:
                                continue
                            if tok.startswith(("S", "P")):
                                cur_m204_p = v
                                if tok.startswith("S"):
                                    cur_m204_t = v
                            elif tok.startswith("T"):
                                cur_m204_t = v
                    elif line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
                        cmd = line[:2]
                        parts = line.split(";")[0].split()
                        nx, ny, nz, nf = cx, cy, cz, cf
                        ii = jj = 0.0
                        de = 0.0
                        has_xy = False
                        has_z = False
                        has_ij = False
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
                            elif c == "Z":
                                nz = val
                                has_z = True
                            elif c == "I":
                                ii = val
                                has_ij = True
                            elif c == "J":
                                jj = val
                                has_ij = True
                            elif c == "F":
                                nf = val
                            elif c == "E":
                                de = val if rel_e else (val - ce)
                                if not rel_e:
                                    ce = val
                        cf = nf
                        # Detect Spiral Z-hop moves (G2/G3 with Z lift > 0.1 mm and I/J arc, no extrusion)
                        if in_layers and has_z and de <= 0:
                            z_lift = nz - cur_z
                            if cmd in ("G2", "G3") and has_ij and 0.15 <= z_lift <= 1.0:
                                spiral_zhop_count += 1
                                if len(spiral_zhop_deltas) < 1000:
                                    spiral_zhop_deltas.append(round(z_lift, 3))
                            elif cmd in ("G0", "G1") and not has_xy and 0.15 <= z_lift <= 1.0:
                                normal_zhop_count += 1
                        if in_layers and has_xy and cur_z > 0.35:
                            if de > 0 and not in_wipe:
                                if cur_m204_p > max_extrude_m204_above_l1:
                                    max_extrude_m204_above_l1 = cur_m204_p
                            elif de <= 0 and not in_wipe:
                                if cur_m204_t > max_travel_m204_above_l1:
                                    max_travel_m204_above_l1 = cur_m204_t
                        if has_xy and de > 0 and not in_wipe:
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
                                if in_layers and cur_z > 1.0:
                                    if cur_feat == "Overhang wall":
                                        overhang_wall_segs += 1
                                        if cur_fan_s >= 240:
                                            overhang_fan_ge240_segs += 1
                                        if cur_fan_s > overhang_fan_max_s:
                                            overhang_fan_max_s = cur_fan_s
                                        spd_mms = cf / 60.0
                                        if spd_mms > overhang_max_speed_mms:
                                            overhang_max_speed_mms = spd_mms
                                    elif cur_feat in ("Support", "Support interface"):
                                        support_segs += 1
                                        r_sup = math.hypot(nx - 128.0, ny - 128.0)
                                        if r_sup > support_max_r_mm:
                                            support_max_r_mm = r_sup
                                        if r_sup > 46.0:
                                            support_r_gt_46_segs += 1
                        cx, cy, cz = nx, ny, nz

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

                if idx == 6:
                    p07_spline_info = analyze_p07_t18_spline(gcode_text)

                head_tail = gcode_text[:65536] + "\n" + gcode_text[-65536:]
                for key in (
                    "nozzle_diameter", "wall_loops", "sparse_infill_density", "sparse_infill_pattern",
                    "wall_generator", "enable_support", "brim_type", "brim_width", "curr_bed_type",
                    "filament_type", "filament_colour", "nozzle_temperature", "textured_plate_temp",
                    "filament_max_volumetric_speed", "overhang_fan_speed", "fan_min_speed", "fan_max_speed",
                    "override_process_overhang_speed", "max_travel_detour_distance",
                    "default_acceleration", "outer_wall_acceleration", "inner_wall_acceleration",
                    "top_surface_acceleration", "travel_acceleration",
                    "z_hop", "z_hop_types", "filament_z_hop", "filament_z_hop_types",
                ):
                    for line in head_tail.splitlines():
                        if line.startswith(f"; {key} ="):
                            gcode_checks[key] = line.split("=", 1)[1].strip()
                            break

            pred_sec = int(meta.get("prediction", "0"))
            base_sec = BASELINE_04MM_SEC.get(filter_tag, {}).get(idx)
            delta_sec = (pred_sec - base_sec) if base_sec is not None else None
            delta_pct = round(100.0 * delta_sec / base_sec, 1) if (base_sec and delta_sec is not None) else None
            exp_fid, exp_cname, exp_hex = PLATE_EXPECTED_FILAMENT[idx]
            plate_rec: Dict[str, Any] = {
                "plate_index": idx,
                "color_name": exp_cname,
                "color_hex": exp_hex,
                "expected_filament_id": exp_fid,
                "prediction_sec": pred_sec,
                "baseline_04mm_sec": base_sec,
                "delta_vs_04mm_sec": delta_sec,
                "delta_vs_04mm_pct": delta_pct,
                "weight_g": float(meta.get("weight", "0")),
                "layer_count": len(layer_zs),
                "layer_height_counts": dict(sorted(layer_height_counts.items())),
                "max_extrude_m204_above_l1": round(max_extrude_m204_above_l1, 1),
                "max_travel_m204_above_l1": round(max_travel_m204_above_l1, 1),
                "max_q_vol_mm3s": round(max_q_vol, 3),
                "spiral_zhop_count": spiral_zhop_count,
                "spiral_zhop_median_mm": round(sorted(spiral_zhop_deltas)[len(spiral_zhop_deltas) // 2], 3) if spiral_zhop_deltas else 0.0,
                "normal_zhop_count": normal_zhop_count,
                "overhang_wall_segs": overhang_wall_segs,
                "overhang_fan_ge240_segs": overhang_fan_ge240_segs,
                "overhang_fan_max_s": overhang_fan_max_s,
                "overhang_max_speed_mms": round(overhang_max_speed_mms, 1),
                "support_segs": support_segs,
                "support_max_r_mm": round(support_max_r_mm, 2),
                "support_r_gt_46_segs": support_r_gt_46_segs,
                "mid_print_toolchanges": mid_print_toolchanges,
                "exec_temp_cmds": sorted(set(exec_temp_cmds)),
                "sacrificial_film_hits": film_hits,
                "objects": objs,
                "filaments": fils,
                "gcode_checks": gcode_checks,
            }
            if p07_spline_info is not None:
                plate_rec["p07_t18_spline_check"] = p07_spline_info
            out.append(plate_rec)
    return sorted(out, key=lambda x: x["plate_index"])


def fmt_hms(sec: int) -> str:
    sign = "-" if sec < 0 else ""
    s = abs(sec)
    return f"{sign}{s // 3600}h {(s % 3600) // 60:02d}m"


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Build & verify official Bambu Studio 0.6 mm Hardened Steel + Bambu PETG Basic 2-color 6-plate .3mf project files"
    )
    parser.add_argument("--bambu-app", default="/tmp/bambu_06_3mf/mnt/BambuStudio.app")
    parser.add_argument("--filter", choices=("h293", "h310", "both"), default="both")
    parser.add_argument("--p02-walls", type=int, default=2, choices=(2, 3))
    parser.add_argument("--out-dir", default=str(PROJECT_ROOT / "3mf"))
    parser.add_argument("--artifacts-dir", default="/tmp/bambu_06_3mf/verify_artifacts")
    parser.add_argument("--png-dir", default="/tmp/bambu_06_3mf/verify_artifacts/plate_pngs")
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
    summary_all: Dict[str, Any] = {}

    for h_key in targets:
        stl_dir = PROJECT_ROOT / "stl" / h_key
        with tempfile.TemporaryDirectory(prefix=f"bambu_06_build_{h_key}_") as tmp_s:
            tmp = pathlib.Path(tmp_s)
            datadir = tmp / "datadir"
            datadir.mkdir()
            raw_3mf = tmp / f"raw_{h_key}.3mf"
            sliced_3mf = artifacts_dir / f"sliced_{h_key}.3mf"
            recheck_3mf = artifacts_dir / f"recheck_{h_key}.3mf"
            final_3mf = out_dir / f"compact-mi-purifier-v6.0.0-A1-06mm-PETG-Basic-{h_key}.3mf"

            info = build_raw_3mf_06mm(stl_dir, raw_3mf, bbl_root, h_key, params_sha, p02_walls=args.p02_walls)
            print(
                f"[{h_key}] Built raw 0.6mm 6-plate 3MF ({info['plates']} plates, {info['objects']} objects, "
                f"P06-P07 gap={info['p06_p07_clearance_mm']} mm): {raw_3mf.stat().st_size/1024:.1f} KB"
            )

            # Step 1: Slice all 6 plates with official BambuStudio CLI (strictly 1 process at a time!)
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

            # Export official plate PNG previews separately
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

            plates_info = parse_slice_info_06mm(sliced_3mf, h_key)
            print(f"[{h_key}] Official BambuStudio 0.6mm sliced stats ({len(plates_info)} plates):")

            total_core_g = 0.0
            total_core_s = 0
            base_core_s = 0
            beige_core_g = 0.0
            beige_with_p00_g = 0.0
            brown_core_g = 0.0

            for p in plates_info:
                bs = p["baseline_04mm_sec"] or 0
                d_str = f" (vs 0.4mm {fmt_hms(bs)}, {p['delta_vs_04mm_pct']:+.1f}%)" if bs else ""
                print(
                    f"  Plate {p['plate_index']} [{p['color_name']:10s}]: {p['weight_g']:6.1f} g | "
                    f"{fmt_hms(p['prediction_sec'])}{d_str} | layers={p['layer_count']} {p['layer_height_counts']} "
                    f"| maxQ={p['max_q_vol_mm3s']:.2f} | extM204={p['max_extrude_m204_above_l1']:.0f} "
                    f"| trvM204={p['max_travel_m204_above_l1']:.0f} | spiralZ={p['spiral_zhop_count']}({p['spiral_zhop_median_mm']}mm) "
                    f"| ohFan={p['overhang_fan_ge240_segs']}/{p['overhang_wall_segs']}(maxS={p['overhang_fan_max_s']},maxV={p['overhang_max_speed_mms']}) "
                    f"| sup={p['support_segs']}(maxR={p['support_max_r_mm']}mm,out46={p['support_r_gt_46_segs']}) "
                    f"| objects={p['objects']}"
                )
                for fh in p["sacrificial_film_hits"]:
                    print(f"    Film check: {fh}")
                if "p07_t18_spline_check" in p:
                    print(f"    P07 T18 spline check: {p['p07_t18_spline_check']}")
                if p["expected_filament_id"] == 1:
                    beige_with_p00_g += p["weight_g"]
                if p["plate_index"] >= 2:
                    total_core_g += p["weight_g"]
                    total_core_s += p["prediction_sec"]
                    base_core_s += bs
                    if p["expected_filament_id"] == 1:
                        beige_core_g += p["weight_g"]
                    else:
                        brown_core_g += p["weight_g"]

            core_delta_pct = round(100.0 * (total_core_s - base_core_s) / base_core_s, 1) if base_core_s else 0.0
            print(
                f"  Core Plates 2-6: {total_core_g:.1f} g ({total_core_g/1000:.3f} kg) | "
                f"Dark Beige (P02+P04+P05)={beige_core_g:.1f} g (with P00={beige_with_p00_g:.1f} g) | "
                f"Dark Brown (P01+P06+P07)={brown_core_g:.1f} g"
            )
            print(
                f"  Core Print Time: {fmt_hms(total_core_s)} vs 0.4mm {fmt_hms(base_core_s)} ({core_delta_pct:+.1f}%)"
            )

            # Hard engineering assertions on real sliced G-code!
            assert len(plates_info) == 6, f"Expected 6 plates, got {len(plates_info)}"
            assert beige_core_g <= 1920.0, (
                f"[{h_key}] Dark Beige core weight (P02+P04+P05) = {beige_core_g:.1f} g exceeds 1920 g (2x 1 kg spools)!"
            )
            assert brown_core_g <= 960.0, (
                f"[{h_key}] Dark Brown core weight (P01+P06+P07) = {brown_core_g:.1f} g exceeds 960 g (1x 1 kg spool)!"
            )

            for p_all in plates_info:
                pi = p_all["plate_index"]
                # Single-color-per-plate check (no AMS required, zero mid-plate swaps!)
                assert len(p_all["filaments"]) == 1, (
                    f"[{h_key}] Plate {pi} uses {len(p_all['filaments'])} filaments (must be strictly 1!): {p_all['filaments']}"
                )
                used_fid = int(p_all["filaments"][0]["id"])
                used_color = p_all["filaments"][0]["color"]
                assert used_fid == p_all["expected_filament_id"], (
                    f"[{h_key}] Plate {pi} filament id={used_fid}, expected {p_all['expected_filament_id']}"
                )
                assert used_color.upper() == p_all["color_hex"].upper(), (
                    f"[{h_key}] Plate {pi} filament color={used_color}, expected {p_all['color_hex']}"
                )
                assert p_all["mid_print_toolchanges"] == 0, (
                    f"[{h_key}] Plate {pi} has {p_all['mid_print_toolchanges']} mid-print toolchanges!"
                )
                assert p_all["filaments"][0].get("nozzle_diameter") == "0.60", (
                    f"[{h_key}] Plate {pi} nozzle_diameter != 0.60: {p_all['filaments'][0]}"
                )
                # Real executable temperatures (245 C official Bambu PETG Basic anti-stringing!)
                tcmds = set(p_all["exec_temp_cmds"])
                assert "M109 S245" in tcmds and "M104 S245" in tcmds, (
                    f"[{h_key}] Plate {pi} missing 245C nozzle temp in executable G-code! Found: {sorted(tcmds)}"
                )
                assert "M109 S205" not in tcmds and "M104 S205" not in tcmds, (
                    f"[{h_key}] Plate {pi} contains forbidden fallback 205C nozzle temp! Found: {sorted(tcmds)}"
                )
                assert "M190 S80" in tcmds and "M140 S80" in tcmds and "M140 S75" in tcmds, (
                    f"[{h_key}] Plate {pi} missing 80C->75C PEI bed temp in executable G-code! Found: {sorted(tcmds)}"
                )
                # Real volumetric speed ceiling (16 mm3/s official cap -> real peak <= 16.5 mm3/s)
                assert p_all["max_q_vol_mm3s"] <= 16.5, (
                    f"[{h_key}] Plate {pi} exceeded 16.5 mm3/s safe PETG Basic 0.6mm cap: {p_all['max_q_vol_mm3s']}"
                )
                # Anti-shift acceleration limits (3500/5000 lower bed-anchored half -> 1500 top cantilever via height slowdown; Plate 6 <=1500)
                assert p_all["max_travel_m204_above_l1"] <= 5005.0, (
                    f"[{h_key}] Plate {pi} travel M204 exceeded 5000: {p_all['max_travel_m204_above_l1']}"
                )
                if pi <= 5:
                    assert p_all["max_extrude_m204_above_l1"] <= 3505.0, (
                        f"[{h_key}] Plate {pi} extrusion M204 exceeded 3500: {p_all['max_extrude_m204_above_l1']}"
                    )
                else:
                    assert p_all["max_extrude_m204_above_l1"] <= 1505.0, (
                        f"[{h_key}] Plate 6 extrusion M204 exceeded 1500: {p_all['max_extrude_m204_above_l1']}"
                    )
                    assert all(float(k) >= 0.18 for k in p_all["layer_height_counts"]), (
                        f"[{h_key}] Plate 6 has unsynchronized micro-layers (<0.18mm): {p_all['layer_height_counts']}"
                    )
                # Real Spiral Z-hop 0.6 mm proof
                assert p_all["spiral_zhop_count"] >= 50, (
                    f"[{h_key}] Plate {pi} missing real Spiral Lift Z-hop G2/G3 moves! count={p_all['spiral_zhop_count']}"
                )
                assert 0.55 <= p_all["spiral_zhop_median_mm"] <= 0.65, (
                    f"[{h_key}] Plate {pi} Spiral Z-hop median != ~0.60 mm: {p_all['spiral_zhop_median_mm']}"
                )
                # Real overhang 100% fan firing proof on steep-overhang plates (fixes the 95% cooling bug!)
                if pi in (3, 4):
                    assert p_all["overhang_fan_max_s"] >= 245 and p_all["overhang_fan_ge240_segs"] > 0, (
                        f"[{h_key}] Plate {pi} overhang fan did NOT fire 100% (S>=245) during Overhang wall! "
                        f"ohFan={p_all['overhang_fan_ge240_segs']}/{p_all['overhang_wall_segs']} maxS={p_all['overhang_fan_max_s']}"
                    )
                # Support isolation proof: ALL 6 plates have ZERO slicer auto-support (Plate 4 uses concentric CAD breakaway cylinder!)
                assert p_all["support_segs"] == 0, (
                    f"[{h_key}] Plate {pi} has unexpected slicer auto-support segments: {p_all['support_segs']}"
                )
                if pi == 4:
                    assert all(float(k) >= 0.18 for k in p_all["layer_height_counts"]), (
                        f"[{h_key}] Plate 4 has unsynchronized micro-layers (<0.18mm): {p_all['layer_height_counts']}"
                    )

            # Height-range & sacrificial film assertions (all 23 core + 1 P00 = 24 film groups)
            for idx_hr in (1, 2, 3, 4):
                p_hr = next(p for p in plates_info if p["plate_index"] == idx_hr)
                if idx_hr in (2, 3, 4):
                    assert len(p_hr["layer_height_counts"]) >= 2, (
                        f"[{h_key}] Plate {idx_hr} layer_config_ranges.xml did NOT take effect! {p_hr['layer_height_counts']}"
                    )
                for fh in p_hr["sacrificial_film_hits"]:
                    assert not fh.get("MISSED"), f"[{h_key}] Plate {idx_hr} MISSED sacrificial film: {fh}"
                    assert abs(fh["layer_dz"] - 0.20) < 0.015, f"[{h_key}] Plate {idx_hr} film not 0.20 mm: {fh}"
                    assert fh["margin_mm"] >= 0.08, f"[{h_key}] Plate {idx_hr} film margin < 0.08 mm: {fh}"

            p6 = next(p for p in plates_info if p["plate_index"] == 6)
            assert len(p6["objects"]) == 10, f"[{h_key}] Plate 6 must have 10 objects (9x P06 + P07), got {len(p6['objects'])}"
            assert "P07_limit_knob" in p6["objects"], f"[{h_key}] Plate 6 missing P07_limit_knob!"

            # Step 2: Export clean lightweight project .3mf & verify locks + 2-filament schema + zero privacy leaks
            strip_gcode_from_sliced_3mf(sliced_3mf, final_3mf)
            with zipfile.ZipFile(final_3mf, "r") as zf_check:
                assert "Metadata/layer_config_ranges.xml" in zf_check.namelist(), (
                    "Clean final .3mf missing Metadata/layer_config_ranges.xml!"
                )
                ps_clean = json.loads(zf_check.read("Metadata/project_settings.config").decode("utf-8"))
                assert ps_clean.get("nozzle_diameter") == ["0.6"], f"nozzle_diameter != ['0.6']: {ps_clean.get('nozzle_diameter')}"
                assert ps_clean.get("filament_colour") == ["#C9B99B", "#4E3629"], f"Unexpected colours: {ps_clean.get('filament_colour')}"
                assert ps_clean.get("filament_settings_id") == [
                    "Bambu PETG Basic @BBL A1 0.8 nozzle",
                    "Bambu PETG Basic @BBL A1 0.8 nozzle",
                ], f"Unexpected filament_settings_id: {ps_clean.get('filament_settings_id')}"
                assert ps_clean.get("z_hop") == ["0.6", "0.6"], f"Unexpected z_hop: {ps_clean.get('z_hop')}"
                assert ps_clean.get("z_hop_types") == ["Spiral Lift", "Spiral Lift"], f"Unexpected z_hop_types: {ps_clean.get('z_hop_types')}"
                assert ps_clean.get("filament_z_hop") == ["0.6", "0.6"], f"Unexpected filament_z_hop: {ps_clean.get('filament_z_hop')}"
                assert ps_clean.get("filament_z_hop_types") == ["Spiral Lift", "Spiral Lift"], (
                    f"Unexpected filament_z_hop_types: {ps_clean.get('filament_z_hop_types')}"
                )
                assert ps_clean.get("overhang_threshold_participating_cooling") == ["10%", "10%"], (
                    f"Cooling threshold bug still present: {ps_clean.get('overhang_threshold_participating_cooling')}"
                )
                # Verify P04_slim lock in model_settings.config
                ms_root = ET.fromstring(zf_check.read("Metadata/model_settings.config").decode("utf-8"))
                p04_meta = None
                for obj_el in ms_root.findall("object"):
                    md = {m.attrib.get("key"): m.attrib.get("value") for m in obj_el.findall("metadata") if "key" in m.attrib}
                    if md.get("name") == "P04_hub_grille_slim":
                        p04_meta = md
                        break
                assert p04_meta is not None, "P04_hub_grille_slim missing in model_settings.config"
                for req_k, req_v in [
                    ("extruder", "1"),
                    ("wall_loops", "3"),
                    ("sparse_infill_density", "15%"),
                    ("bottom_shell_layers", "5"),
                    ("top_shell_layers", "5"),
                    ("brim_type", "no_brim"),
                    ("enable_support", "0"),
                ]:
                    assert p04_meta.get(req_k) == req_v, f"P04_slim lock broken for {req_k}: got {p04_meta.get(req_k)!r}"

            home_bytes = str(pathlib.Path.home()).encode("utf-8")
            assert home_bytes not in final_3mf.read_bytes(), f"Privacy leak detected in {final_3mf}"
            print(f"[{h_key}] Wrote clean verified 0.6mm project 3MF -> {final_3mf} ({final_3mf.stat().st_size/1024/1024:.2f} MB)")

            # Step 3: Round-trip re-verify the final clean .3mf slices identically on all 6 plates with ZERO extra flags!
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
            re_plates = parse_slice_info_06mm(recheck_3mf, h_key)
            assert len(re_plates) == 6, f"Expected 6 plates on round-trip, got {len(re_plates)}"
            for p1, p2 in zip(plates_info, re_plates):
                assert abs(p1["weight_g"] - p2["weight_g"]) < 0.2, (
                    f"Weight drift on Plate {p1['plate_index']}: {p1['weight_g']} vs {p2['weight_g']}"
                )
                assert p1["layer_count"] == p2["layer_count"], (
                    f"Layer count drift on Plate {p1['plate_index']}: {p1['layer_count']} vs {p2['layer_count']}"
                )
                assert abs(p1["spiral_zhop_count"] - p2["spiral_zhop_count"]) <= max(5, int(0.001 * p1["spiral_zhop_count"])), (
                    f"Spiral Z-hop count drift on Plate {p1['plate_index']}: {p1['spiral_zhop_count']} vs {p2['spiral_zhop_count']}"
                )
                t2 = set(p2["exec_temp_cmds"])
                assert "M109 S245" in t2 and "M109 S205" not in t2, (
                    f"Round-trip temp check failed on Plate {p2['plate_index']}: {sorted(t2)}"
                )
            print(f"[{h_key}] ROUND-TRIP RE-SLICE PASS (6/6 plates identical weight, layers, Spiral Z-hop & 245C temp, 0 errors)!")

            summary_all[h_key] = {
                "file": str(final_3mf.relative_to(PROJECT_ROOT)),
                "size_bytes": final_3mf.stat().st_size,
                "sha256": hashlib.sha256(final_3mf.read_bytes()).hexdigest(),
                "params_sha256": params_sha,
                "bambu_studio_version": "02.09.02.65",
                "printer": "Bambu Lab A1 0.6 nozzle (Hardened Steel)",
                "process_base": "0.24mm Optimal @BBL A1 0.6 nozzle",
                "filament_base": "Bambu PETG Basic @BBL A1 0.8 nozzle (official BBL profile with A1 0.6 nozzle compatibility)",
                "filaments": [
                    {"id": 1, "name": "Dark Beige (深米色)", "hex": "#C9B99B", "plates": [1, 3, 4, 5]},
                    {"id": 2, "name": "Dark Brown (深棕色)", "hex": "#4E3629", "plates": [2, 6]},
                ],
                "tuning_summary": (
                    f"245C nozzle, 80/75C Textured PEI, 16 mm3/s volumetric cap, 0.94 flow ratio, "
                    f"0.6 mm Spiral Lift Z-hop, 0.6 mm retract + 2 mm wipe, 35-60% fan (3 layers off) + 100% overhang fan @ 10% threshold (BOTH keys fixed!), "
                    f"anti-shift accel 3500/2500/3500/2000/5000 mm/s^2 (P02/P04 top height slowdown ->1500, Plate 6 <=1500->1200 mm/s^2), "
                    f"P02 {args.p02_walls}w/12% Gyroid, P04_slim locked 3w/15% Gyroid/5 shells + concentric 0.20 mm-gap hand-twist breakaway center support, "
                    f"phase-aligned 0.30/0.24/0.20 mm height ranges"
                ),
                "bed_type": "Textured PEI Plate",
                "p06_p07_clearance_mm": info["p06_p07_clearance_mm"],
                "core_plates_2_to_6_weight_g": round(total_core_g, 1),
                "dark_beige_core_weight_g": round(beige_core_g, 1),
                "dark_beige_with_p00_weight_g": round(beige_with_p00_g, 1),
                "dark_brown_core_weight_g": round(brown_core_g, 1),
                "core_plates_2_to_6_time_sec": total_core_s,
                "baseline_04mm_core_time_sec": base_core_s,
                "core_time_delta_vs_04mm_sec": total_core_s - base_core_s,
                "core_time_delta_vs_04mm_pct": core_delta_pct,
                "plates": plates_info,
            }

    # Also build & round-trip verify standalone 1-plate P04_slim .3mf (universal for h293 & h310!)
    with tempfile.TemporaryDirectory(prefix="bambu_06_p04slim_") as tmp_s:
        tmp = pathlib.Path(tmp_s)
        datadir = tmp / "datadir"
        datadir.mkdir()
        raw_p04 = tmp / "raw_p04_slim.3mf"
        sliced_p04 = artifacts_dir / "sliced_p04_slim_single.3mf"
        recheck_p04 = artifacts_dir / "recheck_p04_slim_single.3mf"
        final_p04 = out_dir / "compact-mi-purifier-v6.0.0-P04-slim-A1-06mm-PETG-Basic.3mf"

        build_raw_3mf_06mm(PROJECT_ROOT / "stl" / "h293", raw_p04, bbl_root, "h293", params_sha, p02_walls=args.p02_walls, p04_only=True)
        cmd_p1 = [
            str(bambu_cli), "--datadir", str(datadir), "--arrange", "0", "--orient", "0",
            "--slice", "0", "--debug", "2", "--export-3mf", str(sliced_p04), str(raw_p04),
        ]
        res_p1 = subprocess.run(cmd_p1, capture_output=True, text=True, cwd=str(tmp))
        if res_p1.returncode != 0 or not sliced_p04.exists():
            raise RuntimeError(f"Standalone P04_slim slicing failed (rc={res_p1.returncode}):\n{res_p1.stdout[-2000:]}\n{res_p1.stderr[-2000:]}")
        (png_dir / "p04_slim_single").mkdir(parents=True, exist_ok=True)
        subprocess.run([
            str(bambu_cli), "--datadir", str(datadir), "--arrange", "0", "--orient", "0",
            "--outputdir", str(png_dir / "p04_slim_single"), "--export-png", "0", str(sliced_p04),
        ], capture_output=True, text=True, cwd=str(tmp))

        p04_plates = parse_slice_info_06mm(sliced_p04, "h293")
        assert len(p04_plates) == 1
        pp = p04_plates[0]
        assert pp["support_segs"] == 0, f"Standalone P04_slim unexpected auto-support: {pp['support_segs']}"
        assert pp["overhang_fan_max_s"] >= 245 and pp["overhang_fan_ge240_segs"] > 0
        assert all(float(k) >= 0.18 for k in pp["layer_height_counts"]), f"Standalone P04 micro-layers: {pp['layer_height_counts']}"
        assert 0.55 <= pp["spiral_zhop_median_mm"] <= 0.65
        assert "M109 S245" in set(pp["exec_temp_cmds"]) and "M109 S205" not in set(pp["exec_temp_cmds"])

        strip_gcode_from_sliced_3mf(sliced_p04, final_p04)
        assert str(pathlib.Path.home()).encode("utf-8") not in final_p04.read_bytes()

        cmd_p2 = [
            str(bambu_cli), "--datadir", str(datadir), "--arrange", "0", "--orient", "0",
            "--slice", "0", "--debug", "1", "--export-3mf", str(recheck_p04), str(final_p04),
        ]
        res_p2 = subprocess.run(cmd_p2, capture_output=True, text=True, cwd=str(tmp))
        if res_p2.returncode != 0 or not recheck_p04.exists():
            raise RuntimeError(f"Standalone P04_slim round-trip failed!\n{res_p2.stdout}\n{res_p2.stderr}")
        re_pp = parse_slice_info_06mm(recheck_p04, "h293")[0]
        assert abs(pp["weight_g"] - re_pp["weight_g"]) < 0.2 and pp["layer_count"] == re_pp["layer_count"]
        print(
            f"[P04_slim Standalone] PASS: {pp['weight_g']:.1f} g | {fmt_hms(pp['prediction_sec'])} | "
            f"layers={pp['layer_count']} {pp['layer_height_counts']} | ohFan={pp['overhang_fan_ge240_segs']}/{pp['overhang_wall_segs']}(maxS={pp['overhang_fan_max_s']}) "
            f"-> {final_p04} ({final_p04.stat().st_size/1024:.1f} KB)"
        )
        summary_all["p04_slim_standalone"] = {
            "file": str(final_p04.relative_to(PROJECT_ROOT)),
            "size_bytes": final_p04.stat().st_size,
            "sha256": hashlib.sha256(final_p04.read_bytes()).hexdigest(),
            "params_sha256": params_sha,
            "weight_g": pp["weight_g"],
            "prediction_sec": pp["prediction_sec"],
            "layer_count": pp["layer_count"],
            "layer_height_counts": pp["layer_height_counts"],
            "max_q_vol_mm3s": pp["max_q_vol_mm3s"],
            "overhang_fan_ge240_segs": pp["overhang_fan_ge240_segs"],
            "overhang_wall_segs": pp["overhang_wall_segs"],
            "overhang_fan_max_s": pp["overhang_fan_max_s"],
            "spiral_zhop_count": pp["spiral_zhop_count"],
            "spiral_zhop_median_mm": pp["spiral_zhop_median_mm"],
        }

    rpt_path = out_dir / "bambu_3mf_06mm_slice_report.json"
    rpt_text = json.dumps(summary_all, indent=2, ensure_ascii=False) + "\n"
    assert str(pathlib.Path.home()) not in rpt_text, "Privacy leak detected in slice report!"
    rpt_path.write_text(rpt_text, encoding="utf-8")
    print(f"Saved official BambuStudio 0.6mm slice verification report -> {rpt_path}")


if __name__ == "__main__":
    main()
