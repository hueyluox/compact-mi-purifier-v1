#!/usr/bin/env python3
"""
v9.1 无瑕终极版（Apex-Top Monocoque · Flawless Edition）— 拓竹 A1
(0.6 mm 硬化钢喷嘴 + 拓竹 PETG Basic 双色免 AMS) 官方规范 .3mf 工程打包脚本。

特性：
  1. 直接复用经 Bambu Studio 02.09.02.65 实切验收通过的 A1 0.6 mm + Bambu PETG Basic 完整工程配置
     (Metadata/project_settings.config：636 项参数，含 A1 官方 G-code 模板、245°C/80→75°C PEI、
      16 mm³/s、0.6 mm Spiral Lift Z-hop、10% 悬垂 100% 满风、防错层降加速度)；
  2. 1:1 严格对齐 v9/config/params_v9.json["slicing_profile_06mm_v9"] 与 v9/sim/sim4_print_time_v9.py：
     - Filament 1 (extruder=1): Bambu PETG Basic — 深米色 Dark Beige (#C9B99B)
     - Filament 2 (extruder=2): Bambu PETG Basic — 深棕色 Dark Brown (#4E3629)
     - P02_drum_v9 严格锁 wall_loops = 3（匹配 1.86 mm 3 线纯实壁，零冗余 gap fill）；
     - P04_monocoque_v9 严格锁 wall_loops = 4 + top/bottom_shell_layers = 5（匹配 2.48 mm 4 线纯实壁）；
     - Plate 4 卧打 3 根整根 P06 强制开 5 mm outer_only brim 防翘加固（间距 dv=28 mm，含 brim 净距 > 7 mm），
       并同盘排入 P06_filter_shims_v91（0.5 / 1.0 mm 滤芯微调垫圈 ×3）；
     - 独立输出 3 份直打 .3mf（双存 v9/3mf/ 与 diy-air-purifier-final-print/v9.1无瑕终极版/）：
       (1) v9.1_无瑕终极版_A1_06mm_双色4核心盘_h293.3mf（Plate 1–4 核心 4 盘）；
       (2) v9.1_开印前必打试件盘_旋卡全环+KPWM三厚+P00.3mf（2 盘同心嵌套：T1 P02 3墙环+KPWM三厚 / T2 P04 4墙5壳环+P00）；
       (3) v9.1_P05_XY-KPWM_顶盖单盘_A1_06mm.3mf（支持 --only-p05 秒级微调重出）。
  3. 诚实口径：.3mf 内嵌官方实切验收的 A1 0.6mm + PETG Basic 全部参数；清单中各盘克重与耗时
     来自经 v6.0.0 BambuStudio 实切校准（7 盘全 < 4.5%）的逐层路径模型估算，实际以 Bambu Studio 切片为准。

用法：
  python3 v9/cad/build_bambu_3mf_v9_06mm.py
  python3 v9/cad/build_bambu_3mf_v9_06mm.py --only-p05   # 仅秒级重出 P05 调速顶盖单盘 .3mf
"""

from __future__ import annotations

import argparse
import collections
import hashlib
import json
import math
import pathlib
import shutil
import struct
import subprocess
import tempfile
import uuid
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape as xml_escape
import zipfile
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

V9_CAD_DIR = pathlib.Path(__file__).resolve().parent
V9_ROOT = V9_CAD_DIR.parent
REPO_ROOT = V9_ROOT.parent

VERIFIED_V6_3MF = (
    REPO_ROOT / "3mf" / "compact-mi-purifier-v6.0.0-A1-06mm-PETG-Basic-h293.3mf"
)
# 严禁改动 v9.0物理极限版 旧目录！v9.1 独立交付目录：
FINAL_PRINT_V91_DIR = REPO_ROOT.parent / "diy-air-purifier-final-print" / "v9.1无瑕终极版"


def read_binary_stl_indexed(
    stl_path: pathlib.Path,
) -> Tuple[
    List[Tuple[float, float, float]],
    List[Tuple[int, int, int]],
    Tuple[float, float, float, float, float, float],
    float,
    np.ndarray,
]:
    """读取二进制 STL 为去重顶点 + 三角面索引，XY/Z 居中归零，并返回原始包围盒、封闭体积(mm³)与采样 2D 轮廓点。"""
    raw = stl_path.read_bytes()
    tri_count = struct.unpack_from("<I", raw, 80)[0]
    expected_len = 84 + tri_count * 50
    if len(raw) != expected_len:
        raise ValueError(f"Invalid binary STL {stl_path}: len={len(raw)} expected={expected_len}")

    verts_raw: List[Tuple[float, float, float]] = []
    vmap: Dict[Tuple[float, float, float], int] = {}
    tris: List[Tuple[int, int, int]] = []
    tri_xy = np.empty((tri_count, 3, 2), dtype=np.float64)

    min_x = min_y = min_z = float("inf")
    max_x = max_y = max_z = float("-inf")
    vol6 = 0.0

    offset = 84
    unpack_tri = struct.Struct("<12fH").unpack_from
    for ti in range(tri_count):
        vals = unpack_tri(raw, offset)
        offset += 50
        p0 = (vals[3], vals[4], vals[5])
        p1 = (vals[6], vals[7], vals[8])
        p2 = (vals[9], vals[10], vals[11])
        tri_xy[ti, 0] = (p0[0], p0[1])
        tri_xy[ti, 1] = (p1[0], p1[1])
        tri_xy[ti, 2] = (p2[0], p2[1])
        vol6 += (
            p0[0] * (p1[1] * p2[2] - p1[2] * p2[1])
            - p0[1] * (p1[0] * p2[2] - p1[2] * p2[0])
            + p0[2] * (p1[0] * p2[1] - p1[1] * p2[0])
        )
        idx3 = []
        for x, y, z in (p0, p1, p2):
            key = (round(x, 5), round(y, 5), round(z, 5))
            vi = vmap.get(key)
            if vi is None:
                vi = len(verts_raw)
                vmap[key] = vi
                verts_raw.append(key)
                if key[0] < min_x: min_x = key[0]
                if key[0] > max_x: max_x = key[0]
                if key[1] < min_y: min_y = key[1]
                if key[1] > max_y: max_y = key[1]
                if key[2] < min_z: min_z = key[2]
                if key[2] > max_z: max_z = key[2]
            idx3.append(vi)
        if idx3[0] != idx3[1] and idx3[1] != idx3[2] and idx3[2] != idx3[0]:
            tris.append((idx3[0], idx3[1], idx3[2]))

    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)
    cz = 0.5 * (min_z + max_z)
    verts = [(round(x - cx, 5), round(y - cy, 5), round(z - cz, 5)) for (x, y, z) in verts_raw]
    volume_mm3 = abs(vol6) / 6.0

    # 生成沿长边每 3 mm 采样的 2D 投影点集，用于真实 2D 最小净距硬检（适配同心嵌套与 45° 对角排版）
    tri_xy[:, :, 0] -= cx
    tri_xy[:, :, 1] -= cy
    pts_list = [tri_xy.reshape(-1, 2)]
    step = 3.0
    for a, b in ((0, 1), (1, 2), (2, 0)):
        pa, pb = tri_xy[:, a, :], tri_xy[:, b, :]
        lens = np.linalg.norm(pb - pa, axis=1)
        mask = lens > step
        if np.any(mask):
            for p0i, p1i, li in zip(pa[mask], pb[mask], lens[mask]):
                k = int(math.ceil(li / step))
                ts = np.linspace(0.0, 1.0, k + 1)[:, None]
                pts_list.append(p0i[None, :] * (1.0 - ts) + p1i[None, :] * ts)
    sampled_xy = np.unique(np.round(np.vstack(pts_list), 1), axis=0)
    return verts, tris, (min_x, max_x, min_y, max_y, min_z, max_z), volume_mm3, sampled_xy


def min_2d_distance(pts_a: np.ndarray, pts_b: np.ndarray) -> float:
    """分块计算两个 2D 点集的真实欧氏最小距离（低内存占用）。"""
    best = float("inf")
    for k in range(0, len(pts_a), 256):
        chunk = pts_a[k:k + 256]
        d2 = ((chunk[:, None, :] - pts_b[None, :, :]) ** 2).sum(axis=2)
        m = float(np.sqrt(d2.min()))
        if m < best:
            best = m
    return best


def load_verified_project_settings(v6_3mf: pathlib.Path) -> Dict[str, Any]:
    """从已实切验收的 v6 0.6mm .3mf 提取官方 project_settings.config 并确认零本机路径泄露。"""
    if not v6_3mf.exists():
        raise FileNotFoundError(f"Missing verified v6 3MF reference: {v6_3mf}")
    with zipfile.ZipFile(v6_3mf, "r") as zf:
        raw = zf.read("Metadata/project_settings.config").decode("utf-8")
    if "/Users/" in raw or "/private/" in raw:
        raise RuntimeError("Detected local path leak in reference project_settings.config!")
    settings = json.loads(raw)
    assert settings.get("printer_model") == "Bambu Lab A1"
    assert settings.get("printer_settings_id") == "Bambu Lab A1 0.6 nozzle"
    assert settings.get("filament_colour") == ["#C9B99B", "#4E3629"]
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


def _format_lh(lh: float) -> str:
    return f"{lh:.2f}".rstrip("0").rstrip(".")


def get_v9_height_ranges(
    obj_name: str, height_z: float, params: Dict[str, Any]
) -> List[Tuple[str, str, Dict[str, str]]]:
    """
    严格按 params_v9.json["slicing_profile_06mm_v9"]["height_ranges_mm"] 与 sim4_print_time_v9.py
    生成 1:1 一致的分段层高配置，零注释且每段必含 layer_height；严禁覆盖 wall_loops / shell_layers。
    """
    hz = f"{height_z:.2f}"
    hrs = params["slicing_profile_06mm_v9"]["height_ranges_mm"]

    def _from_rows(rows: List[List[float]], oh_slow: bool) -> List[Tuple[str, str, Dict[str, str]]]:
        out: List[Tuple[str, str, Dict[str, str]]] = []
        for idx, (lo, hi, lh) in enumerate(rows):
            lo_s = f"{float(lo):.2f}"
            hi_s = hz if idx == len(rows) - 1 else f"{float(hi):.2f}"
            opts: Dict[str, str] = {"layer_height": _format_lh(float(lh))}
            if float(lh) >= 0.29:
                opts.update({
                    "outer_wall_speed": "120",
                    "inner_wall_speed": "150",
                    "sparse_infill_speed": "150",
                })
            elif float(lh) <= 0.21 and oh_slow:
                opts.update({
                    "bridge_speed": "20",
                    "overhang_2_4_speed": "20",
                    "overhang_3_4_speed": "15",
                    "overhang_4_4_speed": "12",
                })
            else:
                opts.update({
                    "outer_wall_speed": "120",
                    "inner_wall_speed": "150",
                    "overhang_2_4_speed": "22",
                })
            out.append((lo_s, hi_s, opts))
        return out

    if obj_name == "P00_fit_test_v9":
        return [
            ("0.30", hz, {"layer_height": "0.2", "bridge_speed": "20", "overhang_4_4_speed": "15"}),
        ]
    if obj_name == "P00_bayonet_ring_p02_v91":
        return _from_rows(hrs["P00_bayonet_ring_p02_v91"], oh_slow=True)
    if obj_name == "P00_bayonet_ring_p04_v91":
        return _from_rows(hrs["P00_bayonet_ring_p04_v91"], oh_slow=True)
    if obj_name == "P00_kpwm_3thick_test_v91":
        return _from_rows(hrs["P00_kpwm_3thick_test_v91"], oh_slow=False)
    if obj_name == "P01_spider_hub_v9":
        return _from_rows(hrs["P01_spider_hub_v9"], oh_slow=True)
    if obj_name == "P02_drum_v9":
        return _from_rows(hrs["P02_drum_v9"], oh_slow=True)
    if obj_name == "P04_monocoque_v9":
        # CRITICAL: 绝不覆盖 wall_loops / sparse_infill_density / top_shell_layers / bottom_shell_layers！
        return _from_rows(hrs["P04_monocoque_v9"], oh_slow=True)
    if obj_name in ("P05_pod_lid_kpwm_v9", "P05_pod_lid_knob_v9"):
        out_p05: List[Tuple[str, str, Dict[str, str]]] = []
        for idx, (lo, hi, lh) in enumerate(hrs["P05_pod_lid_kpwm_v9"]):
            lo_s = f"{float(lo):.2f}"
            hi_s = hz if idx == len(hrs["P05_pod_lid_kpwm_v9"]) - 1 else f"{float(hi):.2f}"
            opts = {
                "layer_height": _format_lh(float(lh)),
                "bridge_speed": "20",
                "overhang_2_4_speed": "35",
                "overhang_3_4_speed": "20",
                "overhang_4_4_speed": "15",
            }
            out_p05.append((lo_s, hi_s, opts))
        return out_p05
    if obj_name.startswith("P06_flat_"):
        return _from_rows(hrs["P06_flat_1pc_v9"], oh_slow=False)
    if obj_name == "P06_filter_shims_v91":
        return _from_rows(hrs["P06_filter_shims_v91"], oh_slow=False)
    return []


def build_layer_config_ranges_xml(records: List[Dict[str, Any]], params: Dict[str, Any]) -> str:
    """按 Bambu Studio bbs_3mf.cpp 规范生成 Metadata/layer_config_ranges.xml（1-based 顺序索引，无注释）。"""
    lines = ['<?xml version="1.0" encoding="utf-8"?>', '<objects>']
    protected = {"P02_drum_v9", "P04_monocoque_v9", "P00_bayonet_ring_p02_v91", "P00_bayonet_ring_p04_v91"}
    forbidden_keys = {"wall_loops", "sparse_infill_density", "top_shell_layers", "bottom_shell_layers"}
    for idx_1based, r in enumerate(records, start=1):
        ranges = get_v9_height_ranges(r["name"], r["height_z"], params)
        if not ranges:
            continue
        lines.append(f' <object id="{idx_1based}">')
        for min_z, max_z, opts in ranges:
            assert "layer_height" in opts
            if r["name"] in protected:
                bad = forbidden_keys & set(opts)
                assert not bad, f"{r['name']} height range must not override {bad}"
            lines.append(f'  <range min_z="{min_z}" max_z="{max_z}">')
            lines.append(f'   <option opt_key="layer_height">{opts["layer_height"]}</option>')
            for ok in sorted(k for k in opts if k != "layer_height"):
                lines.append(f'   <option opt_key="{ok}">{opts[ok]}</option>')
            lines.append('  </range>')
        lines.append(' </object>')
    lines.append('</objects>\n')
    return "\n".join(lines)


def get_plate4_placements() -> List[Tuple[str, str, float, float]]:
    """
    v9.1 Plate 4 唯一单源排盘坐标（3MF 与 Blender 排盘预览 1:1 共享）：
    已彻底移除 6 支蜘蛛外展脚；3 根 265.42 mm 45° 对角整根卧打 P06 沿垂直对角轴偏置 dv = 0 / ±28 mm
    （实体最小净距 17.18 mm，加 5 mm outer brim 后相邻 brim 间仍有 7.18 mm 净距、全盘含 brim 落于 [5.6, 250.4] mm），
    外加左上角空三角放 P06_filter_shims_v91（0.5 / 1.0 mm 滤芯微调垫圈 ×3，净距 > 61 mm）。
    """
    s28 = 28.0 / math.sqrt(2.0)  # 19.7990 mm
    return [
        ("P06_flat_wire_180deg", "P06_flat_wire_v9.stl", 128.0, 128.0),
        ("P06_flat_std_60deg", "P06_flat_std_v9.stl", round(128.0 + s28, 2), round(128.0 - s28, 2)),
        ("P06_flat_std_300deg", "P06_flat_std_v9.stl", round(128.0 - s28, 2), round(128.0 + s28, 2)),
        ("P06_filter_shims_v91", "P06_filter_shims_v91.stl", 44.0, 214.0),
    ]


def get_test_kit_placements() -> List[Tuple[int, str, List[Tuple[str, str, float, float]]]]:
    """
    v9.1 开印前必打试件盘（2 盘同心嵌套，适配 A1 256×256 热床）单源坐标：
      - Plate 1 (T1): P00_bayonet_ring_p02_v91 (3 墙) + 同心嵌套 P00_kpwm_3thick_test_v91（净距 15.09 mm）
      - Plate 2 (T2): P00_bayonet_ring_p04_v91 (4 墙 5 壳) + 同心嵌套 P00_fit_test_v9（净距 42.86 mm）
    """
    return [
        (1, "1_深米色_P02全直径旋卡环3墙+KPWM三厚试片", [
            ("P00_bayonet_ring_p02_v91", "P00_bayonet_ring_p02_v91.stl", 128.0, 128.0),
            ("P00_kpwm_3thick_test_v91", "P00_kpwm_3thick_test_v91.stl", 128.0, 128.0),
        ]),
        (2, "2_深米色_P04全直径旋卡环4墙5壳+P00公差块", [
            ("P00_bayonet_ring_p04_v91", "P00_bayonet_ring_p04_v91.stl", 128.0, 128.0),
            ("P00_fit_test_v9", "P00_fit_test_v9.stl", 128.0, 128.0),
        ]),
    ]


def strip_gcode_from_sliced_3mf(sliced_3mf: pathlib.Path, clean_3mf: pathlib.Path) -> None:
    """保留官方 BambuStudio 生成的完整结构、盘缩略图与参数，剥离 .gcode 以保持 .3mf 轻量。"""
    with zipfile.ZipFile(sliced_3mf, "r") as zin, zipfile.ZipFile(
        clean_3mf, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6
    ) as zout:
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


def parse_bambu_slice_info(sliced_3mf: pathlib.Path) -> List[Dict[str, Any]]:
    """解析官方 Bambu Studio 02.09.02.65 实切各盘真实克重、时间、层数、温度、悬垂满风与零支撑。"""
    with zipfile.ZipFile(sliced_3mf, "r") as zf:
        root = ET.fromstring(zf.read("Metadata/slice_info.config").decode("utf-8"))
        namelist = set(zf.namelist())
        out: List[Dict[str, Any]] = []
        for pel in root.findall("plate"):
            meta = {m.attrib.get("key"): m.attrib.get("value") for m in pel.findall("metadata")}
            fils = [f.attrib for f in pel.findall("filament")]
            objs = [o.attrib.get("name") for o in pel.findall("object")]
            idx = int(meta.get("index", "0"))
            gname = f"Metadata/plate_{idx}.gcode"
            lhc: collections.Counter[str] = collections.Counter()
            layer_zs: List[float] = []
            exec_temps: set[str] = set()
            support_segs = 0
            mid_toolchanges = 0
            spiral_zhop = 0
            oh_fan_max = 0
            cur_fan = 0
            cur_feat = ""
            if gname in namelist:
                gtxt = zf.read(gname).decode("utf-8", errors="ignore")
                prev_z = 0.0
                in_exec = False
                in_layers = False
                for line in gtxt.splitlines():
                    if line == "; EXECUTABLE_BLOCK_START":
                        in_exec = True
                    elif line == "; EXECUTABLE_BLOCK_END":
                        in_exec = False
                    elif in_exec:
                        sl = line.lstrip()
                        if sl.startswith(("M104 ", "M109 ", "M140 ", "M190 ")):
                            exec_temps.add(sl.split(";")[0].strip())
                    if line.startswith("; FEATURE:"):
                        cur_feat = line.split(":", 1)[1].strip()
                    elif line.startswith("M106 "):
                        for tok in line.split(";")[0].split()[1:]:
                            if tok.startswith("S"):
                                try:
                                    cur_fan = int(float(tok[1:]))
                                except ValueError:
                                    pass
                    elif line.startswith("; Z_HEIGHT:"):
                        in_layers = True
                        cur_z = float(line.split(":", 1)[1].strip())
                        dz = round(cur_z - prev_z, 2)
                        if dz > 0:
                            layer_zs.append(round(cur_z, 3))
                            lhc[f"{dz:.2f}"] += 1
                        prev_z = cur_z
                    elif in_layers and line.startswith(("T0", "T1")) and (len(line) == 2 or line[2] in " ;"):
                        mid_toolchanges += 1
                    elif line.startswith(("G1 ", "G2 ", "G3 ")) and " E" in line:
                        if "Support" in cur_feat:
                            support_segs += 1
                        if cur_feat == "Overhang wall" and cur_fan > oh_fan_max:
                            oh_fan_max = cur_fan
                    elif line.startswith(("G2 ", "G3 ")) and " Z" in line and " E" not in line:
                        spiral_zhop += 1
            pred_sec = int(meta.get("prediction", "0"))
            weight_g = round(float(meta.get("weight", "0")), 2)
            out.append({
                "plate_index": idx,
                "weight_g": weight_g,
                "prediction_sec": pred_sec,
                "prediction_hm": f"{pred_sec // 3600}h {(pred_sec % 3600) // 60:02d}m",
                "layer_count": len(layer_zs),
                "layer_height_counts": dict(sorted(lhc.items())),
                "spiral_zhop_count": spiral_zhop,
                "overhang_fan_max_s": oh_fan_max,
                "support_segs": support_segs,
                "mid_print_toolchanges": mid_toolchanges,
                "exec_temp_cmds": sorted(exec_temps),
                "filaments": fils,
                "objects": objs,
            })
    return sorted(out, key=lambda x: x["plate_index"])


def build_v9_3mf(
    stl_dir: pathlib.Path,
    out_3mf: pathlib.Path,
    params: Dict[str, Any],
    params_sha: str,
    qa_data: Dict[str, Any],
    sim4_data: Dict[str, Any],
    mode: str = "core4",
    knob_lid: bool = False,
    bambu_app: Optional[pathlib.Path] = None,
) -> Dict[str, Any]:
    """
    打包 v9.1 无瑕终极版拓竹 A1 0.6 mm .3mf：
      mode = "core4"    -> 4 核心盘（Plate 1 P01+P05 / Plate 2 P02 3墙 / Plate 3 P04 4墙5壳 / Plate 4 3×P06 5mm brim+滤芯垫圈）
      mode = "test_kit" -> 开印前必打试件盘（Plate 1 P02 3墙环+KPWM三厚 / Plate 2 P04 4墙5壳环+P00公差块）
      mode = "only_p05" -> P05 独立单盘（支持秒级微调重出）
    """
    assert mode in ("core4", "test_kit", "only_p05")
    sp = params["slicing_profile_06mm_v9"]
    hrs = sp["height_ranges_mm"]

    p01_walls = int(sp["p01_wall_loops"])
    p01_infill = int(sp["p01_infill_pct"])
    p02_walls = int(sp["p02_wall_loops"])
    p02_infill = int(sp["p02_infill_pct"])
    p04_walls = int(sp["p04_wall_loops"])
    p04_infill = int(sp["p04_infill_pct"])
    p04_shells = int(sp["p04_top_bottom_shells"])
    p05_walls = int(sp["p05_wall_loops"])
    p05_infill = int(sp["p05_infill_pct"])
    p06_walls = int(sp["p06_wall_loops"])
    p06_infill = int(sp["p06_infill_pct"])
    p06_brim_w = float(sp["p06_brim_width_mm"])

    # 硬门禁锁定：P02 = 3 墙，P04 = 4 墙 + 上下 5 壳，P06 brim = 5 mm
    assert p02_walls == 3, f"v9.1 P02 wall_loops must be 3, got {p02_walls}"
    assert p04_walls == 4, f"v9.1 P04 wall_loops must be 4, got {p04_walls}"
    assert p04_shells == 5, f"v9.1 P04 top/bottom shells must be 5, got {p04_shells}"
    assert abs(p06_brim_w - 5.0) < 1e-6, f"v9.1 P06 brim_width must be 5.0, got {p06_brim_w}"

    p02_z_end = float(hrs["P02_drum_v9"][-1][1])
    p04_z_end = float(hrs["P04_monocoque_v9"][-1][1])

    p00_overrides = {
        "wall_loops": str(p05_walls),
        "sparse_infill_density": f"{p05_infill}%",
        "brim_type": "no_brim",
        "enable_support": "0",
    }
    p00_kpwm3_overrides = {
        "wall_loops": str(p05_walls),
        "sparse_infill_density": f"{p05_infill}%",
        "brim_type": "no_brim",
        "enable_support": "0",
        "outer_wall_speed": "95",
        "inner_wall_speed": "125",
    }
    p00_ring_p02_overrides = {
        "wall_loops": str(p02_walls),
        "sparse_infill_density": f"{p02_infill}%",
        "brim_type": "no_brim",
        "enable_support": "0",
    }
    p00_ring_p04_overrides = {
        "wall_loops": str(p04_walls),
        "sparse_infill_density": f"{p04_infill}%",
        "bottom_shell_layers": str(p04_shells),
        "top_shell_layers": str(p04_shells),
        "brim_type": "no_brim",
        "enable_support": "0",
    }
    p01_overrides = {
        "wall_loops": str(p01_walls),
        "sparse_infill_density": f"{p01_infill}%",
        "brim_type": "no_brim",
        "enable_support": "0",
    }
    p02_overrides = {
        "wall_loops": str(p02_walls),
        "sparse_infill_density": f"{p02_infill}%",
        "brim_type": "no_brim",
        "enable_support": "0",
        "enable_height_slowdown": "1",
        "slowdown_start_height": f"{max(75.0, p02_z_end - 30.0):.1f}",
        "slowdown_end_height": f"{p02_z_end:.1f}",
        "slowdown_start_acc": "3500",
        "slowdown_end_acc": "2000",
        "slowdown_start_speed": "150",
        "slowdown_end_speed": "120",
    }
    p04_overrides = {
        "wall_loops": str(p04_walls),
        "sparse_infill_density": f"{p04_infill}%",
        "bottom_shell_layers": str(p04_shells),
        "top_shell_layers": str(p04_shells),
        "brim_type": "no_brim",
        "enable_support": "0",
        "enable_height_slowdown": "1",
        "slowdown_start_height": f"{max(38.0, p04_z_end - 18.0):.1f}",
        "slowdown_end_height": f"{p04_z_end:.1f}",
        "slowdown_start_acc": "3500",
        "slowdown_end_acc": "2200",
        "slowdown_start_speed": "150",
        "slowdown_end_speed": "120",
    }
    p05_overrides = {
        "wall_loops": str(p05_walls),
        "sparse_infill_density": f"{p05_infill}%",
        "brim_type": "no_brim",
        "enable_support": "0",
        "outer_wall_speed": "95",
        "inner_wall_speed": "125",
    }
    # Plate 4 卧打 P06 强制 5 mm outer_only brim 防翘加固（零赌博翻车）
    p06_overrides = {
        "wall_loops": str(p06_walls),
        "sparse_infill_density": f"{p06_infill}%",
        "brim_type": "outer_only",
        "brim_width": str(int(round(p06_brim_w))),
        "brim_object_gap": "0.1",
        "enable_support": "0",
    }
    shims_overrides = {
        "wall_loops": str(p06_walls),
        "sparse_infill_density": f"{p06_infill}%",
        "brim_type": "no_brim",
        "enable_support": "0",
    }

    p05_name = "P05_pod_lid_knob_v9" if knob_lid else "P05_pod_lid_kpwm_v9"
    p05_stl = stl_dir / f"{p05_name}.stl"

    if mode == "only_p05":
        lbl = "1_深棕色_P05旋钮兼容顶盖_单盘" if knob_lid else "1_深棕色_P05齐平XY-KPWM方案A顶盖_单盘"
        plates_spec = [
            (1, lbl, 2, "P05_solo", [
                (p05_name, p05_stl, 2, 128.0, 128.0, dict(p05_overrides)),
            ]),
        ]
    elif mode == "test_kit":
        tk_ov = {
            "P00_bayonet_ring_p02_v91": p00_ring_p02_overrides,
            "P00_kpwm_3thick_test_v91": p00_kpwm3_overrides,
            "P00_bayonet_ring_p04_v91": p00_ring_p04_overrides,
            "P00_fit_test_v9": p00_overrides,
        }
        plates_spec = []
        for pid, pname, entries in get_test_kit_placements():
            sim_key = f"T{pid}"
            p_items = [
                (oname, stl_dir / sfn, 1, px, py, dict(tk_ov[oname]))
                for oname, sfn, px, py in entries
            ]
            plates_spec.append((pid, pname, 1, sim_key, p_items))
    else:
        # 核心 4 盘（2 深棕 + 2 深米，免 AMS，严格对齐 params_v9 / sim4_print_time_v9_results.json）
        plate4_items = []
        for obj_n, stl_fn, px, py in get_plate4_placements():
            ov = dict(shims_overrides) if obj_n == "P06_filter_shims_v91" else dict(p06_overrides)
            plate4_items.append((obj_n, stl_dir / stl_fn, 2, px, py, ov))

        plates_spec = [
            (1, "1_深棕色_P01纯净Ø222底座+P05同心嵌套顶盖", 2, "1", [
                ("P01_spider_hub_v9", stl_dir / "P01_spider_hub_v9.stl", 2, 128.0, 128.0, dict(p01_overrides)),
                # P01 中央 Ø137 空腔因 180° 走线脊偏心，局部系中心在 (+8.60, 0.00)，P05 放 (136.60, 128.00) 严格同心
                (p05_name, p05_stl, 2, 136.6, 128.0, dict(p05_overrides)),
            ]),
            (2, f"2_深米色_P02静音光筒_锁{p02_walls}墙+软垫槽", 1, "2", [
                ("P02_drum_v9", stl_dir / "P02_drum_v9.stl", 1, 128.0, 128.0, dict(p02_overrides)),
            ]),
            (3, f"3_深米色_P04涡扇单壳_锁{p04_walls}墙{p04_shells}壳+暗线管", 1, "3", [
                ("P04_monocoque_v9", stl_dir / "P04_monocoque_v9.stl", 1, 128.0, 128.0, dict(p04_overrides)),
            ]),
            (4, "4_深棕色_P06整根卧打x3_5mm裙边+滤芯垫圈", 2, "4", plate4_items),
        ]

    stl_cache: Dict[pathlib.Path, Tuple[int, List, List, Tuple, float, np.ndarray]] = {}
    unique_mesh_files: List[Tuple[int, str, str]] = []
    mesh_counter = 0

    def _register_mesh(stl_p: pathlib.Path):
        nonlocal mesh_counter
        if not stl_p.exists():
            raise FileNotFoundError(f"Missing v9.1 STL: {stl_p}")
        if stl_p not in stl_cache:
            mesh_counter += 1
            verts, tris, bounds, vol_mm3, sampled_xy = read_binary_stl_indexed(stl_p)
            m_uuid = str(uuid.uuid4())
            rel_path = f"/3D/Objects/object_{mesh_counter}.model"
            xml_str = make_object_model_xml(mesh_counter, verts, tris, m_uuid)
            stl_cache[stl_p] = (mesh_counter, verts, tris, bounds, vol_mm3, sampled_xy)
            unique_mesh_files.append((mesh_counter, rel_path, xml_str))
        return stl_cache[stl_p]

    sim4_v9_plates = sim4_data.get("v9_calibrated", {}).get("plates", {})
    sim4_tk_plates = sim4_data.get("v9_test_kit_summary", {}).get("plates", {})
    sim4_v9_indiv = sim4_data.get("v9_individual_parts", {})

    objects_records = []
    plate_summaries = []
    obj_id_counter = 100
    identify_counter = 100

    plate_stride = 256.0 * 1.2
    plate_cols = math.ceil(math.sqrt(len(plates_spec)))
    filament_seq: Dict[str, Any] = {}

    for plate_id, plate_name, expected_ext, sim4_pid, items in plates_spec:
        col = (plate_id - 1) % plate_cols
        row = (plate_id - 1) // plate_cols
        plate_solid_cm3 = 0.0
        plate_items_info = []
        plate_xy_clouds: List[Tuple[str, np.ndarray, float]] = []

        for obj_name, stl_path, ext_id, px, py, overrides in items:
            assert ext_id == expected_ext, f"Plate {plate_id} single-color check failed: {obj_name}"
            m_idx, verts, tris, bounds, vol_mm3, sampled_xy = _register_mesh(stl_path)
            sx = round(bounds[1] - bounds[0], 3)
            sy = round(bounds[3] - bounds[2], 3)
            sz = round(bounds[5] - bounds[4], 3)

            brim_pad = float(overrides.get("brim_width", "0")) if overrides.get("brim_type") != "no_brim" else 0.0
            bed_pts = sampled_xy + np.array([px, py], dtype=np.float64)
            x_min_bed, x_max_bed = float(bed_pts[:, 0].min()), float(bed_pts[:, 0].max())
            y_min_bed, y_max_bed = float(bed_pts[:, 1].min()), float(bed_pts[:, 1].max())
            assert x_min_bed - brim_pad >= 3.0 and x_max_bed + brim_pad <= 253.0, (
                f"Plate {plate_id} {obj_name} X (with brim={brim_pad}) out of A1 256 bed: "
                f"[{x_min_bed - brim_pad:.2f}, {x_max_bed + brim_pad:.2f}]"
            )
            assert y_min_bed - brim_pad >= 3.0 and y_max_bed + brim_pad <= 253.0, (
                f"Plate {plate_id} {obj_name} Y (with brim={brim_pad}) out of A1 256 bed: "
                f"[{y_min_bed - brim_pad:.2f}, {y_max_bed + brim_pad:.2f}]"
            )
            assert sz <= 254.0, f"Plate {plate_id} {obj_name} Z exceeds A1 256: {sz}"
            plate_xy_clouds.append((obj_name, bed_pts, brim_pad))

            z_center = round(0.5 * sz, 5)
            obj_id_counter += 1
            identify_counter += 10
            world_x = round(col * plate_stride + px, 5)
            world_y = round(-row * plate_stride + py, 5)

            solid_cm3 = vol_mm3 / 1000.0
            plate_solid_cm3 += solid_cm3
            plate_items_info.append({
                "name": obj_name,
                "stl": stl_path.name,
                "bbox_mm": [sx, sy, sz],
                "bed_xy_mm": [px, py],
                "bed_bounds_xy_mm": [round(x_min_bed, 2), round(x_max_bed, 2), round(y_min_bed, 2), round(y_max_bed, 2)],
                "wall_loops": int(overrides["wall_loops"]),
                "brim_type": overrides["brim_type"],
                "brim_width_mm": brim_pad,
                "solid_cm3": round(solid_cm3, 2),
            })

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
                "tri_count": len(tris),
                "height_z": sz,
                "plate_x": px,
                "plate_y": py,
                "z_center": z_center,
                "world_x": world_x,
                "world_y": world_y,
                "overrides": overrides,
                "obj_uuid": str(uuid.uuid4()),
                "item_uuid": str(uuid.uuid4()),
                "comp_uuid": str(uuid.uuid4()),
            })

        # 真实 2D 轮廓最小净距硬检（同时校验扣除 brim 后无粘连！）
        min_pair_clear = None
        min_pair_clear_after_brim = None
        for i in range(len(plate_xy_clouds)):
            for j in range(i + 1, len(plate_xy_clouds)):
                na, pa, ba = plate_xy_clouds[i]
                nb, pb, bb = plate_xy_clouds[j]
                md = min_2d_distance(pa, pb)
                md_eff = md - ba - bb
                if min_pair_clear is None or md < min_pair_clear:
                    min_pair_clear = md
                if min_pair_clear_after_brim is None or md_eff < min_pair_clear_after_brim:
                    min_pair_clear_after_brim = md_eff
                assert md >= 12.0, f"Plate {plate_id} items too close: {na} vs {nb} = {md:.2f} mm < 12.0 mm"
                assert md_eff >= 5.0, (
                    f"Plate {plate_id} items brim overlap/too close: {na} vs {nb} eff={md_eff:.2f} mm < 5.0 mm"
                )

        if sim4_pid == "P05_solo":
            s_p05 = sim4_v9_indiv.get("P05_pod_lid_kpwm_v9", {})
            cal_weight_g = round(float(s_p05.get("solo_plate_weight_g", 28.57)), 2) if s_p05 else None
            cal_time_sec = round(float(s_p05.get("solo_plate_time_sec", 3198.8)), 1) if s_p05 else None
            cal_time_hm = s_p05.get("solo_plate_time_hm", "0h 53m") if s_p05 else None
            cal_layers = s_p05.get("layers", 125) if s_p05 else None
        elif sim4_pid.startswith("T"):
            s4 = sim4_tk_plates.get(sim4_pid, {})
            cal_weight_g = round(float(s4.get("weight_g", 0.0)), 2) if s4 else None
            cal_time_sec = round(float(s4.get("time_sec", 0.0)), 1) if s4 else None
            cal_time_hm = s4.get("time_hm") if s4 else None
            cal_layers = s4.get("max_layers") if s4 else None
        else:
            s4 = sim4_v9_plates.get(str(sim4_pid), {})
            cal_weight_g = round(float(s4.get("weight_g", 0.0)), 2) if s4 else None
            cal_time_sec = round(float(s4.get("time_sec", 0.0)), 1) if s4 else None
            cal_time_hm = s4.get("time_hm") if s4 else None
            cal_layers = s4.get("max_layers") if s4 else None

        filament_seq[f"plate_{plate_id}"] = {
            "nozzle_sequence": [0],
            "optimal_assignment": [0, 0],
            "sequence": [expected_ext],
        }
        plate_summaries.append({
            "plate_id": plate_id,
            "plate_name": plate_name,
            "extruder": expected_ext,
            "color_name": "深米色 (#C9B99B)" if expected_ext == 1 else "深棕色 (#4E3629)",
            "solid_cm3": round(plate_solid_cm3, 2),
            "min_2d_part_clearance_mm": round(min_pair_clear, 2) if min_pair_clear is not None else None,
            "min_2d_clearance_after_brim_mm": round(min_pair_clear_after_brim, 2) if min_pair_clear_after_brim is not None else None,
            "calibrated_weight_g": cal_weight_g,
            "calibrated_time_sec": cal_time_sec,
            "calibrated_time_hm": cal_time_hm,
            "calibrated_layers": cal_layers,
            "items": plate_items_info,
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

    kpwm_len = params["kpwm_cutout_len_mm"]
    kpwm_wid = params["kpwm_cutout_wid_mm"]
    kpwm_t = params["kpwm_top_plate_t_mm"]
    clip_w = params.get("kpwm_clip_notch_w_mm", 14.0)
    clip_len = params.get("kpwm_clip_notch_total_len_mm", 76.0)
    ver_tag = f"v{params.get('schema_version', '9.1.0')}"

    if mode == "only_p05":
        title_str = (
            f"compact-mi-purifier {ver_tag} P05 ({'Knob' if knob_lid else f'XY-KPWM Option A {kpwm_len}x{kpwm_wid}+{clip_w}x{clip_len}x{kpwm_t}'}) Standalone - Bambu A1 0.6mm PETG Basic"
        )
        desc_str = (
            f"DIY Air Purifier {ver_tag} Standalone P05 Top Lid (OD106 flush, params SHA {params_sha[:12]}). "
            f"Bambu Lab A1 0.6 mm Hardened Steel + Bambu PETG Basic. "
            f"Calibrated model estimate (not local Bambu Studio slice): ~28.6 g / ~0h 53m. Zero support."
        )
    elif mode == "test_kit":
        title_str = (
            f"compact-mi-purifier {ver_tag} Pre-Print Fit & Bayonet Ring Test Kit (2 Plates) - Bambu A1 0.6mm PETG Basic"
        )
        desc_str = (
            f"DIY Air Purifier {ver_tag} Pre-Print Validation Kit (params SHA {params_sha[:12]}). "
            f"Plate 1 (T1): Full-diameter OD222 P02 bayonet ring (3 walls) + nested 3-thickness XY-KPWM clip board (1.6/1.9/2.2 mm), cal est ~45.6 g / 1h 22m. "
            f"Plate 2 (T2): Full-diameter OD222 P04 bayonet ring (4 walls, 5 shells) + nested P00 fit coupon, cal est ~72.0 g / 2h 03m. "
            f"Verify real OD217 roundness, 1.2 mm EVA/silicone gasket compression and KPWM clip fit before printing large plates. "
            f"Weights/times are v6-calibrated model estimates; actual values subject to Bambu Studio slicing."
        )
    else:
        title_str = (
            f"compact-mi-purifier {ver_tag} Flawless Monocoque (h293) - Bambu A1 0.6mm PETG Basic 2-Color 4 Core Plates"
        )
        desc_str = (
            f"DIY Air Purifier {ver_tag} Flawless Monocoque (params SHA {params_sha[:12]}). "
            f"Bambu Lab A1 0.6 mm Hardened Steel + Bambu PETG Basic 2-color single-spool-per-plate (Dark Beige #C9B99B / Dark Brown #4E3629, zero AMS). "
            f"4 core plates aligned to true solid walls: P02 locked 3 walls (1.86 mm), P04 locked 4 walls + 5 top/bottom shells (2.48 mm), "
            f"Plate 4 flat P06 x3 forced 5 mm outer brim + P06 filter height shims (0.5/1.0 mm x3). Zero support. "
            f"Flush OD222 footprint (no spider outrigger feet, no 8 outer ears; retains 3 filter-swap side windows, 180-deg hidden conduit spine, and 1x anti-rotation M4). "
            f"Honest model estimates (v6-calibrated, actual subject to Bambu Studio and anemometer): ~810.1 g PETG, ~19h 47m, 85% 1D est 408.7 m3/h (0-deg radial knife-edge + top10 +/-34-deg truss), "
            f"P04 FEM f1_rigid 173.5 Hz / realistic soft EVA+P02 114.5-121.9 Hz, anti-tip 0g 5.07 N -> +1.2 kg counterweight 7.26 N."
        )

    model_root_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" '
        'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
        'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" '
        'requiredextensions="p">\n'
        ' <metadata name="Application">BambuStudio-02.09.02.65</metadata>\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
        f' <metadata name="Title">{xml_escape(title_str)}</metadata>\n'
        f' <metadata name="Description">{xml_escape(desc_str)}</metadata>\n'
        ' <metadata name="License">CC BY-SA 4.0</metadata>\n'
        ' <resources>\n'
        + "\n".join(res_lines) + "\n"
        ' </resources>\n'
        f' <build p:UUID="{uuid.uuid4()}">\n'
        + "\n".join(build_lines) + "\n"
        ' </build>\n'
        '</model>\n'
    )

    # 2. 3D/_rels/3dmodel.model.rels
    rels_lines = [
        f' <Relationship Target="{rel_path}" Id="rel-{idx}" '
        f'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
        for idx, rel_path, _ in unique_mesh_files
    ]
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
        ms_lines.append(f'    <part id="{r["mesh_id"]}" subtype="normal_part">')
        ms_lines.append(f'      <metadata key="name" value="{r["name"]}"/>')
        ms_lines.append('      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>')
        ms_lines.append(f'      <metadata key="source_file" value="{r["stl_fn"]}"/>')
        ms_lines.append('      <metadata key="source_object_id" value="0"/>')
        ms_lines.append('      <metadata key="source_volume_id" value="0"/>')
        ms_lines.append(
            f'      <mesh_stat face_count="{r["tri_count"]}" edges_fixed="0" degenerate_facets="0" '
            f'facets_removed="0" facets_reversed="0" backwards_edges="0"/>'
        )
        ms_lines.append('    </part>')
        ms_lines.append('  </object>')

    for plate_id, plate_name, _, _, _ in plates_spec:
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

    # 4. Official verified project_settings.config & layer_config_ranges.xml
    project_settings = load_verified_project_settings(VERIFIED_V6_3MF)
    layer_config_ranges_xml = build_layer_config_ranges_xml(objects_records, params)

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
    official_slice_plates: Optional[List[Dict[str, Any]]] = None

    with tempfile.TemporaryDirectory(prefix=f"bambu_v9_{mode}_") as tmp_s:
        tmp = pathlib.Path(tmp_s)
        raw_target = (tmp / f"raw_{mode}.3mf") if bambu_app else out_3mf
        with zipfile.ZipFile(raw_target, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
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

        if bambu_app is not None:
            bambu_cli = bambu_app / "Contents/MacOS/BambuStudio"
            if not bambu_cli.exists():
                raise FileNotFoundError(f"BambuStudio CLI not found at {bambu_cli}")
            datadir = tmp / "datadir"
            datadir.mkdir()
            sliced_3mf = tmp / f"sliced_{mode}.3mf"
            recheck_3mf = tmp / f"recheck_{mode}.3mf"
            res1 = subprocess.run(
                [
                    str(bambu_cli), "--datadir", str(datadir),
                    "--arrange", "0", "--orient", "0", "--slice", "0", "--debug", "2",
                    "--export-3mf", str(sliced_3mf), str(raw_target),
                ],
                capture_output=True, text=True, cwd=str(tmp),
            )
            if res1.returncode != 0 or not sliced_3mf.exists():
                raise RuntimeError(
                    f"BambuStudio slice failed for {mode} (rc={res1.returncode}):\n"
                    f"{res1.stdout[-2000:]}\n{res1.stderr[-1000:]}"
                )
            s_plates = parse_bambu_slice_info(sliced_3mf)
            assert len(s_plates) == len(plate_summaries), (
                f"{mode}: expected {len(plate_summaries)} plates, got {len(s_plates)}"
            )
            for p_sum, p_sl in zip(plate_summaries, s_plates):
                exp_ext = p_sum["extruder"]
                exp_hex = "#C9B99B" if exp_ext == 1 else "#4E3629"
                assert len(p_sl["filaments"]) == 1, f"{mode} plate {p_sl['plate_index']} uses multiple filaments!"
                assert int(p_sl["filaments"][0]["id"]) == exp_ext
                assert p_sl["filaments"][0]["color"].upper() == exp_hex
                assert p_sl["filaments"][0].get("nozzle_diameter") == "0.60"
                assert p_sl["mid_print_toolchanges"] == 0, f"{mode} plate {p_sl['plate_index']} has toolchanges!"
                assert p_sl["support_segs"] == 0, f"{mode} plate {p_sl['plate_index']} generated auto-support!"
                assert "M109 S245" in p_sl["exec_temp_cmds"] and "M109 S205" not in p_sl["exec_temp_cmds"]
                assert "M190 S80" in p_sl["exec_temp_cmds"] and "M140 S75" in p_sl["exec_temp_cmds"]
                p_sum["official_sliced_weight_g"] = p_sl["weight_g"]
                p_sum["official_sliced_time_sec"] = p_sl["prediction_sec"]
                p_sum["official_sliced_time_hm"] = p_sl["prediction_hm"]
                p_sum["official_sliced_layers"] = p_sl["layer_count"]
                p_sum["official_layer_height_counts"] = p_sl["layer_height_counts"]

            strip_gcode_from_sliced_3mf(sliced_3mf, out_3mf)

            # 二次回读重切验收：确保发给 Windows 的最终 .3mf 原样可加载、可复切、克重与层数严格一致！
            res2 = subprocess.run(
                [
                    str(bambu_cli), "--datadir", str(datadir),
                    "--arrange", "0", "--orient", "0", "--slice", "0", "--debug", "1",
                    "--export-3mf", str(recheck_3mf), str(out_3mf),
                ],
                capture_output=True, text=True, cwd=str(tmp),
            )
            if res2.returncode != 0 or not recheck_3mf.exists():
                raise RuntimeError(
                    f"Round-trip re-slice failed for {out_3mf.name} (rc={res2.returncode}):\n"
                    f"{res2.stdout[-2000:]}\n{res2.stderr[-1000:]}"
                )
            r_plates = parse_bambu_slice_info(recheck_3mf)
            assert len(r_plates) == len(s_plates)
            for p1, p2 in zip(s_plates, r_plates):
                assert abs(p1["weight_g"] - p2["weight_g"]) < 0.2, (
                    f"Round-trip weight drift plate {p1['plate_index']}: {p1['weight_g']} vs {p2['weight_g']}"
                )
                assert p1["layer_count"] == p2["layer_count"], (
                    f"Round-trip layer drift plate {p1['plate_index']}: {p1['layer_count']} vs {p2['layer_count']}"
                )
            official_slice_plates = s_plates

    # 打包后硬自检：microsoft 3dmodel 命名空间回归防呆 + XML 合法性 + 零本机路径泄露 + 逐件墙数/壳层/brim/支撑断言
    with zipfile.ZipFile(out_3mf, "r") as zf:
        for rel_fn in ("_rels/.rels", "3D/_rels/3dmodel.model.rels"):
            rel_txt = zf.read(rel_fn).decode("utf-8")
            assert "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" in rel_txt, (
                f"Bad 3dmodel rel namespace in {rel_fn}"
            )
            assert "schemas.openxmlformats.org/3dmanufacturing" not in rel_txt, (
                f"Legacy broken openxmlformats 3dmodel namespace in {rel_fn}"
            )
        for fn in zf.namelist():
            data = zf.read(fn)
            if fn.endswith((".xml", ".model", ".config", ".rels", ".json")):
                text = data.decode("utf-8")
                assert "/Users/" not in text and "/private/" not in text and "/tmp/" not in text, (
                    f"Local path leak in {fn}"
                )
                if fn.endswith((".xml", ".model", ".rels")) or fn in ("Metadata/model_settings.config", "Metadata/slice_info.config"):
                    ET.fromstring(text)
        ms_root = ET.fromstring(zf.read("Metadata/model_settings.config").decode("utf-8"))
        for obj_el in ms_root.findall("object"):
            meta = {m.attrib["key"]: m.attrib["value"] for m in obj_el.findall("metadata") if "key" in m.attrib}
            nm = meta["name"]
            assert meta.get("enable_support") == "0", f"{nm}: enable_support != 0"
            if nm in ("P02_drum_v9", "P00_bayonet_ring_p02_v91"):
                assert meta.get("wall_loops") == "3", f"{nm}: wall_loops != 3"
            if nm in ("P04_monocoque_v9", "P00_bayonet_ring_p04_v91"):
                assert meta.get("wall_loops") == "4", f"{nm}: wall_loops != 4"
                assert meta.get("top_shell_layers") == "5", f"{nm}: top_shell_layers != 5"
                assert meta.get("bottom_shell_layers") == "5", f"{nm}: bottom_shell_layers != 5"
            if nm.startswith("P06_flat_"):
                assert meta.get("brim_type") == "outer_only", f"{nm}: brim_type != outer_only"
                assert meta.get("brim_width") == "5", f"{nm}: brim_width != 5"

    total_w = round(sum(float(p["calibrated_weight_g"] or 0.0) for p in plate_summaries), 2)
    total_t = round(sum(float(p["calibrated_time_sec"] or 0.0) for p in plate_summaries), 1)
    real_w = round(sum(p["weight_g"] for p in official_slice_plates), 2) if official_slice_plates else None
    real_t = sum(p["prediction_sec"] for p in official_slice_plates) if official_slice_plates else None

    def _fmt_hm(sec: float) -> str:
        s = int(round(sec))
        return f"{s // 3600}h {(s % 3600) // 60:02d}m"

    return {
        "file": out_3mf.name,
        "mode": mode,
        "size_bytes": out_3mf.stat().st_size,
        "sha256": hashlib.sha256(out_3mf.read_bytes()).hexdigest(),
        "knob_lid": knob_lid,
        "p02_wall_loops": p02_walls,
        "p04_wall_loops": p04_walls,
        "p04_top_bottom_shells": p04_shells,
        "p06_brim_width_mm": p06_brim_w,
        "kpwm_cutout_mm": [kpwm_len, kpwm_wid, kpwm_t],
        "kpwm_clip_notch_mm": [clip_w, clip_len],
        "plates_count": len(plate_summaries),
        "objects_count": len(objects_records),
        "solid_vol_cm3": round(sum(p["solid_cm3"] for p in plate_summaries), 2),
        "calibrated_weight_g_est": total_w,
        "calibrated_time_sec_est": total_t,
        "calibrated_time_hm_est": _fmt_hm(total_t),
        "bambu_studio_verified": bool(official_slice_plates),
        "bambu_studio_version": "02.09.02.65" if official_slice_plates else None,
        "official_sliced_weight_g": real_w,
        "official_sliced_time_sec": real_t,
        "official_sliced_time_hm": _fmt_hm(real_t) if real_t is not None else None,
        "estimation_methodology_disclosure": (
            "本 .3mf 已经官方 Bambu Studio 02.09.02.65 CLI 真切导出并完成二次回读重切验收（rc=0，零报错、零自动支撑、零盘内换料），"
            "official_sliced_* 字段均为 Bambu Studio 真实切片克重与耗时。"
            if official_slice_plates
            else "未运行 --bambu-app 官方切片验收（仅生成原始 .3mf）。"
        ),
        "plates": plate_summaries,
    }


def main():
    ap = argparse.ArgumentParser(description="Build Bambu Studio A1 0.6mm 2-color .3mf packages for v9.1 Flawless")
    ap.add_argument("--params", default=str(V9_ROOT / "config" / "params_v9.json"))
    ap.add_argument("--stl-dir", default=str(V9_ROOT / "stl" / "h293"))
    ap.add_argument("--qa-json", default=str(V9_CAD_DIR / "geometry_qa_v9.json"))
    ap.add_argument("--sim4-json", default=str(V9_ROOT / "sim" / "sim4_print_time_v9_results.json"))
    ap.add_argument("--out-dir", default=str(V9_ROOT / "3mf"))
    ap.add_argument("--only-p05", action="store_true", help="仅秒级重新生成 P05 顶盖单盘 .3mf")
    ap.add_argument("--knob-lid", action="store_true", help="将 P05 切换为纯旋钮兼容版顶盖")
    ap.add_argument("--no-copy-final", action="store_true", help="不复制到 diy-air-purifier-final-print/v9.1无瑕终极版/")
    ap.add_argument("--bambu-app", default="", help="官方 BambuStudio.app 路径，启用真切导出与二次回读重切验收")
    args = ap.parse_args()
    bambu_app = pathlib.Path(args.bambu_app) if args.bambu_app else None

    params_path = pathlib.Path(args.params)
    params_raw = params_path.read_bytes()
    params_sha = hashlib.sha256(params_raw).hexdigest()
    params = json.loads(params_raw.decode("utf-8"))
    qa_data = json.loads(pathlib.Path(args.qa_json).read_text(encoding="utf-8")) if pathlib.Path(args.qa_json).exists() else {}
    sim4_data = json.loads(pathlib.Path(args.sim4_json).read_text(encoding="utf-8")) if pathlib.Path(args.sim4_json).exists() else {}

    stl_dir = pathlib.Path(args.stl_dir)
    out_dir = pathlib.Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    report: Dict[str, Any] = {
        "schema_version": params.get("schema_version"),
        "winning_topology": params.get("winning_topology"),
        "params_sha256": params_sha,
        "outputs": {},
    }

    # 1. P05 独立单盘 .3mf（始终支持 --only-p05 秒级重出）
    p05_fn = "v9.1_P05_旋钮兼容_顶盖单盘_A1_06mm.3mf" if args.knob_lid else "v9.1_P05_XY-KPWM_顶盖单盘_A1_06mm.3mf"
    p05_3mf = out_dir / p05_fn
    info_p05 = build_v9_3mf(
        stl_dir, p05_3mf, params, params_sha, qa_data, sim4_data,
        mode="only_p05", knob_lid=args.knob_lid, bambu_app=bambu_app,
    )
    report["outputs"]["p05_standalone"] = info_p05
    print(
        f"[3MF P05] {p05_3mf.name} | {info_p05['size_bytes']/1024:.1f} KB | "
        f"real={info_p05['official_sliced_weight_g']}g/{info_p05['official_sliced_time_hm']} "
        f"(est={info_p05['calibrated_weight_g_est']}g/{info_p05['calibrated_time_hm_est']}) | "
        f"bambu_verified={info_p05['bambu_studio_verified']} | sha={info_p05['sha256'][:12]}"
    )

    core4_3mf = out_dir / "v9.1_无瑕终极版_A1_06mm_双色4核心盘_h293.3mf"
    test_kit_3mf = out_dir / "v9.1_开印前必打试件盘_旋卡全环+KPWM三厚+P00.3mf"

    if not args.only_p05:
        # 2. 4 核心盘 .3mf
        info_core4 = build_v9_3mf(
            stl_dir, core4_3mf, params, params_sha, qa_data, sim4_data,
            mode="core4", knob_lid=args.knob_lid, bambu_app=bambu_app,
        )
        report["outputs"]["core_4_plates"] = info_core4
        print(
            f"[3MF CORE4] {core4_3mf.name} | {info_core4['size_bytes']/1024:.1f} KB | "
            f"{info_core4['plates_count']} plates | real={info_core4['official_sliced_weight_g']}g/{info_core4['official_sliced_time_hm']} "
            f"(est={info_core4['calibrated_weight_g_est']}g/{info_core4['calibrated_time_hm_est']}) | "
            f"bambu_verified={info_core4['bambu_studio_verified']} | sha={info_core4['sha256'][:12]}"
        )
        for p in info_core4["plates"]:
            clr = (
                f" | min_clear={p['min_2d_part_clearance_mm']}mm (after_brim={p['min_2d_clearance_after_brim_mm']}mm)"
                if p["min_2d_part_clearance_mm"] is not None
                else ""
            )
            print(
                f"   Plate {p['plate_id']}: {p['plate_name']} | {p['color_name']} | "
                f"real={p.get('official_sliced_weight_g')}g/{p.get('official_sliced_time_hm')}{clr}"
            )

        # 3. 开印前必打试件盘 .3mf
        info_tk = build_v9_3mf(
            stl_dir, test_kit_3mf, params, params_sha, qa_data, sim4_data,
            mode="test_kit", knob_lid=args.knob_lid, bambu_app=bambu_app,
        )
        report["outputs"]["pre_print_test_kit"] = info_tk
        print(
            f"[3MF TESTKIT] {test_kit_3mf.name} | {info_tk['size_bytes']/1024:.1f} KB | "
            f"{info_tk['plates_count']} plates | real={info_tk['official_sliced_weight_g']}g/{info_tk['official_sliced_time_hm']} "
            f"(est={info_tk['calibrated_weight_g_est']}g/{info_tk['calibrated_time_hm_est']}) | "
            f"bambu_verified={info_tk['bambu_studio_verified']} | sha={info_tk['sha256'][:12]}"
        )
        for p in info_tk["plates"]:
            clr = f" | min_clear={p['min_2d_part_clearance_mm']}mm" if p["min_2d_part_clearance_mm"] is not None else ""
            print(
                f"   Plate {p['plate_id']}: {p['plate_name']} | {p['color_name']} | "
                f"real={p.get('official_sliced_weight_g')}g/{p.get('official_sliced_time_hm')}{clr}"
            )

    manifest_out = out_dir / "bambu_3mf_v9_manifest.json"
    if args.only_p05 and manifest_out.exists():
        try:
            prev = json.loads(manifest_out.read_text(encoding="utf-8"))
            for keep_k in ("core_4_plates", "pre_print_test_kit"):
                if keep_k in prev.get("outputs", {}):
                    report["outputs"][keep_k] = prev["outputs"][keep_k]
        except Exception:
            pass
    manifest_out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    if not args.no_copy_final:
        FINAL_PRINT_V91_DIR.mkdir(parents=True, exist_ok=True)
        shutil.copy2(p05_3mf, FINAL_PRINT_V91_DIR / p05_3mf.name)
        shutil.copy2(manifest_out, FINAL_PRINT_V91_DIR / manifest_out.name)
        assert hashlib.sha256((FINAL_PRINT_V91_DIR / p05_3mf.name).read_bytes()).hexdigest() == info_p05["sha256"]
        if not args.only_p05:
            shutil.copy2(core4_3mf, FINAL_PRINT_V91_DIR / core4_3mf.name)
            shutil.copy2(test_kit_3mf, FINAL_PRINT_V91_DIR / test_kit_3mf.name)
            assert hashlib.sha256((FINAL_PRINT_V91_DIR / core4_3mf.name).read_bytes()).hexdigest() == info_core4["sha256"]
            assert hashlib.sha256((FINAL_PRINT_V91_DIR / test_kit_3mf.name).read_bytes()).hexdigest() == info_tk["sha256"]
            stl_dst = FINAL_PRINT_V91_DIR / "stl_h293"
            stl_dst.mkdir(parents=True, exist_ok=True)
            # 清理旧 STL 残留后再复制全部最新 v9.1 STL
            for old_f in stl_dst.glob("*.stl"):
                old_f.unlink()
            for stl_f in sorted(stl_dir.glob("*.stl")):
                shutil.copy2(stl_f, stl_dst / stl_f.name)
        print(f"[COPY+SHA256 VERIFIED] synced cleanly to {FINAL_PRINT_V91_DIR}")


if __name__ == "__main__":
    main()
