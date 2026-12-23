#!/usr/bin/env python3
"""
v6.0.0 Aerodynamic Cutaway & P-Q / Modal Sweep High-Resolution GIF Generator.
German DIN / Braun / ebm-papst precision engineering aesthetic.

Strictly read-only on:
  - config/params.json
  - sim/sim1_results_calibrated.json
  - sim/sim2_results.json
  - sim/sim3_tower_v6_results.json
  - renders/cutaway_airflow.png

Outputs:
  - renders/anim_airflow_cutaway.gif  (1120 x 680 px, 48 frames @ 15 fps)
  - renders/anim_pq_modal_sweep.gif   (1120 x 560 px, 64 frames @ 14 fps)

Temporary frames are written under /tmp/sim_anim_frames/ and cleaned up
automatically unless --keep-frames is passed.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import FancyBboxPatch
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import binary_dilation, binary_fill_holes, distance_transform_edt, gaussian_filter, label

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = PROJECT_ROOT / "sim"
RENDERS_DIR = PROJECT_ROOT / "renders"
CONFIG_PATH = PROJECT_ROOT / "config" / "params.json"
SIM1_PATH = SIM_DIR / "sim1_results_calibrated.json"
SIM2_PATH = SIM_DIR / "sim2_results.json"
SIM3_PATH = SIM_DIR / "sim3_tower_v6_results.json"
CUTAWAY_PATH = RENDERS_DIR / "cutaway_airflow.png"

TMP_ROOT = Path("/tmp/sim_anim_frames")
OUT_GIF_1 = RENDERS_DIR / "anim_airflow_cutaway.gif"
OUT_GIF_2 = RENDERS_DIR / "anim_pq_modal_sweep.gif"

# 导入 sim1 物理求解模型（完全只读，零公式重复）
sys.path.insert(0, str(SIM_DIR))
import sim1_network_pq as s1mod  # noqa: E402


# ---------------------------------------------------------------------------
# 字体加载工具（严格防止方块缺字：DIN 仅用于纯 ASCII，DejaVu 负责数字/希腊/数学符号，STHeiti 负责中文）
# ---------------------------------------------------------------------------
def _locate_fonts() -> dict[str, str]:
    dv_dir = Path(matplotlib.__file__).resolve().parent / "mpl-data" / "fonts" / "ttf"
    paths = {
        "din_bold": "/System/Library/Fonts/Supplemental/DIN Alternate Bold.ttf",
        "dejavu": str(dv_dir / "DejaVuSans.ttf"),
        "dejavu_bold": str(dv_dir / "DejaVuSans-Bold.ttf"),
        "mono": str(dv_dir / "DejaVuSansMono.ttf"),
        "mono_bold": str(dv_dir / "DejaVuSansMono-Bold.ttf"),
        "cjk_med": "/System/Library/Fonts/STHeiti Medium.ttc",
        "cjk_light": "/System/Library/Fonts/STHeiti Light.ttc",
    }
    for k, p in paths.items():
        if not os.path.exists(p):
            raise FileNotFoundError(f"Required font missing ({k}): {p}")
    return paths


FONTS = _locate_fonts()


def pil_font(key: str, size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONTS[key], size=size)


def _load_all_data() -> dict:
    params = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    sim1 = json.loads(SIM1_PATH.read_text(encoding="utf-8"))
    sim2 = json.loads(SIM2_PATH.read_text(encoding="utf-8"))
    sim3 = json.loads(SIM3_PATH.read_text(encoding="utf-8"))

    # 构造并强校验物理模型与 sim1_results_calibrated.json 100% 一致
    catalog = s1mod.build_fan_catalog()
    net_cal = s1mod.ResistanceNetwork(
        params,
        overrides={"K_nozzle_delta": sim1["network_coefficients"]["K_nozzle_delta"]},
    )
    fan_flh = s1mod.FanModel(catalog["FLH175P_A2"])
    fan_120 = s1mod.FanModel(catalog["120_case"])
    fan_14038 = s1mod.FanModel(catalog["14038"])

    # 硬断言校验全部 6 个核心工况点与 JSON 零偏差
    modes_ref = sim1["firmware_5_speed_table"]["modes"]
    for m_key in ("sleep", "low", "mid", "high", "boost"):
        pwm = modes_ref[m_key]["pwm_pct"]
        op = s1mod.solve_operating_point(fan_flh, net_cal, pwm / 100.0, f_mult=1.0)
        q_ref = modes_ref[m_key]["new_filter"]["q_m3h"]
        assert abs(op["q_m3h"] - q_ref) < 0.05, f"Mismatch at {m_key}: {op['q_m3h']} vs {q_ref}"
    op_100 = s1mod.solve_operating_point(fan_flh, net_cal, 1.0, f_mult=1.0)
    q_100_ref = sim1["firmware_5_speed_table"]["unlocked_100_mode"]["new_filter"]["q_m3h"]
    assert abs(op_100["q_m3h"] - q_100_ref) < 0.05, f"Mismatch at 100%: {op_100['q_m3h']} vs {q_100_ref}"

    op_120 = s1mod.solve_operating_point(fan_120, net_cal, 1.0, f_mult=1.0)
    assert abs(op_120["q_m3h"] - sim1["fan_evaluations"]["120_case"]["op_100_new"]["q_m3h"]) < 0.05
    op_14038 = s1mod.solve_operating_point(fan_14038, net_cal, 1.0, f_mult=1.0)
    assert abs(op_14038["q_m3h"] - sim1["fan_evaluations"]["14038"]["op_100_new"]["q_m3h"]) < 0.05

    return {
        "params": params,
        "sim1": sim1,
        "sim2": sim2,
        "sim3": sim3,
        "net": net_cal,
        "fan_flh": fan_flh,
        "fan_120": fan_120,
        "fan_14038": fan_14038,
    }


# ---------------------------------------------------------------------------
# FFmpeg 两遍调色板高清 GIF 编码器
# ---------------------------------------------------------------------------
def encode_gif_ffmpeg(frame_dir: Path, out_gif: Path, fps: int, max_colors: int = 192) -> int:
    palette_png = frame_dir / "_palette.png"
    pattern = str(frame_dir / "frame_%04d.png")

    cmd1 = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-framerate", str(fps),
        "-i", pattern,
        "-vf", f"palettegen=max_colors={max_colors}:stats_mode=diff",
        str(palette_png),
    ]
    cmd2 = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-framerate", str(fps),
        "-i", pattern,
        "-i", str(palette_png),
        "-lavfi", "paletteuse=dither=bayer:bayer_scale=3",
        "-loop", "0",
        str(out_gif),
    ]
    subprocess.run(cmd1, check=True)
    subprocess.run(cmd2, check=True)
    size_bytes = out_gif.stat().st_size
    if size_bytes > int(3.8 * 1024 * 1024) and max_colors > 128:
        # 自动收紧色板避免超 3.8 MB 红线
        return encode_gif_ffmpeg(frame_dir, out_gif, fps, max_colors=max_colors - 32)
    return size_bytes


# ===========================================================================
# 动图 1：renders/anim_airflow_cutaway.gif (1120 x 680 px, 48 帧 @ 15 fps)
# ===========================================================================
def prepare_cutaway_studio_layer(left_w: int, full_h: int, ss: int = 2) -> tuple[Image.Image, callable]:
    """
    从 renders/cutaway_airflow.png 内存级净化静态烘焙箭头、剥离浅灰地板投影，
    精密切割并合成至德味深灰蓝工程视口底图（按 ss 倍超采样返回）。
    返回: (studio_bg_rgb_ss, orig_to_ss_xy)
    """
    im = Image.open(CUTAWAY_PATH).convert("RGB")
    arr = np.array(im, dtype=np.float32)
    H, W, _ = arr.shape

    # 估算平滑棚拍灰底
    bg_left = arr[:, 50:250, :].mean(axis=1)
    bg_right = arr[:, 1350:1550, :].mean(axis=1)
    tx = np.linspace(0.0, 1.0, W)[None, :, None]
    bg = bg_left[:, None, :] * (1.0 - tx) + bg_right[:, None, :] * tx

    # 1) 精准定位并内存级擦除原图中 13 块烘焙静态浅青折线箭头（绝不修改原图文件）
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    yy, xx = np.mgrid[0:H, 0:W]
    cyan_cand = (
        (b > 202) & (g > 202) & ((b - r) > 8)
        & (xx > 570) & (xx < 1030) & (yy > 70) & (yy < 880)
    )
    lbl, n_comp = label(cyan_cand)
    arrow_mask = np.zeros((H, W), dtype=bool)
    for i in range(1, n_comp + 1):
        comp = (lbl == i)
        if comp.sum() >= 25:
            arrow_mask |= comp

    # 补清滤芯左右外壁处残留的微小白青短桩（x~628,y~834 与 x~968..1004,y~844..860）
    stub_l = (xx >= 624) & (xx <= 637) & (yy >= 826) & (yy <= 843) & (b > 175) & (g > 175)
    stub_r = (xx >= 962) & (xx <= 1006) & (yy >= 840) & (yy <= 862) & (b > 175) & (g > 175)
    arrow_mask |= stub_l | stub_r

    arrow_mask_d = binary_dilation(arrow_mask, iterations=2)
    filled = arr.copy()
    _, indices = distance_transform_edt(arrow_mask_d, return_indices=True)
    filled[arrow_mask_d] = arr[indices[0][arrow_mask_d], indices[1][arrow_mask_d]]
    for _ in range(36):
        sm = (
            np.roll(filled, 1, axis=0) + np.roll(filled, -1, axis=0)
            + np.roll(filled, 1, axis=1) + np.roll(filled, -1, axis=1)
        ) * 0.25
        filled[arrow_mask_d] = sm[arrow_mask_d]

    # 2) 高精抠图（彻底剥离地板浅灰投影与右螺杆夹缝浅灰）
    dist = np.linalg.norm(filled - bg, axis=2)
    lum = 0.299 * filled[:, :, 0] + 0.587 * filled[:, :, 1] + 0.114 * filled[:, :, 2]
    chroma = filled.max(axis=2) - filled.min(axis=2)

    # 地板阴影区特征：y > 1010 且中性浅灰 (lum > 132, chroma < 14)，非黑色底座与紫色滤芯
    floor_shadow = (yy > 1010) & (lum > 130) & (chroma < 15) & (dist < 42)
    # 右侧 M6 丝杆与紫色滤芯之间的狭窄背景缝隙 (x in 970..985, y in 615..1040)
    rod_gap = (xx >= 971) & (xx <= 984) & (yy >= 615) & (yy <= 1040) & (lum > 165) & (chroma < 15)

    bg_seed = (dist < 10.5) | floor_shadow | rod_gap
    lbl_bg, _ = label(bg_seed)
    outer_bg = (lbl_bg == lbl_bg[0, 0]) | floor_shadow | rod_gap

    alpha = np.clip((dist - 5.5) / 14.0, 0.0, 1.0)
    alpha[outer_bg] = 0.0
    # 保证机身内部不透底
    solid_core = binary_fill_holes(~outer_bg) & (~outer_bg)
    alpha[solid_core & (~binary_dilation(outer_bg, iterations=2))] = 1.0
    alpha = gaussian_filter(alpha, sigma=0.75)

    # 边缘色彩去污（消除浅灰边晕）
    a3 = alpha[:, :, None]
    fg_decont = np.clip((filled - (1.0 - a3) * bg) / np.maximum(a3, 0.38), 0.0, 255.0)
    fg_clean = np.where(a3 > 0.85, filled, fg_decont)

    # 3) 构建 ss 倍超采样深灰蓝精准工程视口
    LW, LH = left_w * ss, full_h * ss
    yy_c, xx_c = np.mgrid[0:LH, 0:LW]
    # 柔和冷灰蓝径向棚拍灯光，让炭灰壳体与高饱和流线同时通透
    rad = np.sqrt(((xx_c - LW * 0.51) / (LW * 0.52)) ** 2 + ((yy_c - LH * 0.48) / (LH * 0.54)) ** 2)
    bg_studio = np.zeros((LH, LW, 3), dtype=np.float32)
    bg_studio[:, :, 0] = np.clip(34.0 - 14.0 * rad, 16.0, 38.0)
    bg_studio[:, :, 1] = np.clip(42.0 - 16.0 * rad, 21.0, 46.0)
    bg_studio[:, :, 2] = np.clip(54.0 - 20.0 * rad, 28.0, 58.0)

    # 精准仿射映射：orig (797, 96..1115) -> canvas (310, 76..618)
    scale_1x = (618.0 - 76.0) / (1115.0 - 96.0)  # ~0.53189
    cx_orig, ytop_orig = 797.0, 96.0
    cx_1x, ytop_1x = 310.0, 76.0
    scale_ss = scale_1x * ss

    def orig_to_ss(ox: float, oy: float) -> tuple[float, float]:
        return (
            (cx_1x + (ox - cx_orig) * scale_1x) * ss,
            (ytop_1x + (oy - ytop_orig) * scale_1x) * ss,
        )

    # 将抠图后的 RGBA 缩放粘贴到深色视口
    rgba_orig = np.dstack([fg_clean, alpha * 255.0]).astype(np.uint8)
    # 裁剪有效包围盒减少缩放耗时
    ox0, oy0, ox1, oy1 = 560, 70, 1040, 1135
    cut_im = Image.fromarray(rgba_orig[oy0:oy1, ox0:ox1], mode="RGBA")
    new_w = int(round((ox1 - ox0) * scale_ss))
    new_h = int(round((oy1 - oy0) * scale_ss))
    cut_scaled = cut_im.resize((new_w, new_h), Image.Resampling.LANCZOS)

    px0, py0 = orig_to_ss(ox0, oy0)

    # 底座下方添加克制真实接触阴影
    base_cx, base_cy = orig_to_ss(798.0, 1106.0)
    sh_rx, sh_ry = 116.0 * ss, 11.0 * ss
    sh_d = np.sqrt(((xx_c - base_cx) / sh_rx) ** 2 + ((yy_c - base_cy) / sh_ry) ** 2)
    sh_mask = np.clip(1.0 - sh_d, 0.0, 1.0) ** 1.8 * 0.55
    bg_studio *= (1.0 - sh_mask[:, :, None])

    studio_im = Image.fromarray(bg_studio.astype(np.uint8), mode="RGB").convert("RGBA")

    # 绘制极细工程参考网格线 + 毫米标高尺（在剖面底图之下，绝不干扰实体）
    grid_ov = Image.new("RGBA", (LW, LH), (0, 0, 0, 0))
    gd = ImageDraw.Draw(grid_ov)
    for gx in range(56 * ss, LW, 48 * ss):
        gd.line([(gx, 44 * ss), (gx, LH - 44 * ss)], fill=(140, 165, 195, 13), width=1)
    for gy in range(60 * ss, LH - 44 * ss, 48 * ss):
        gd.line([(50 * ss, gy), (LW - 12 * ss, gy)], fill=(140, 165, 195, 13), width=1)
    # 中心轴虚线（CAD 点划线感）
    ax_x, _ = orig_to_ss(797.0, 96.0)
    for gy in range(48 * ss, LH - 48 * ss, 14 * ss):
        gd.line([(ax_x, gy), (ax_x, min(gy + 7 * ss, LH - 48 * ss))], fill=(148, 178, 210, 26), width=1)

    studio_im = Image.alpha_composite(studio_im, grid_ov)
    studio_im.alpha_composite(cut_scaled, dest=(int(round(px0)), int(round(py0))))

    # 绘制左侧真实 CAD 标高尺 (Z 轴，以 P02 密封顶面为 Z=0)
    ruler_ov = Image.new("RGBA", (LW, LH), (0, 0, 0, 0))
    rd = ImageDraw.Draw(ruler_ov)
    rx = 46 * ss
    z_ticks = [
        (212.0, "+205"),
        (332.0, "+128"),
        (456.0, "+68"),
        (565.0, "Z=0"),
        (1060.0, "-293"),
    ]
    y_top_r = orig_to_ss(797.0, 212.0)[1]
    y_bot_r = orig_to_ss(797.0, 1060.0)[1]
    rd.line([(rx, y_top_r), (rx, y_bot_r)], fill=(130, 150, 175, 95), width=max(1, ss // 2))
    f_tick = pil_font("mono", 9 * ss)
    for oy, lbl_txt in z_ticks:
        ty = orig_to_ss(797.0, oy)[1]
        is_zero = lbl_txt == "Z=0"
        col = (240, 145, 70, 220) if is_zero else (140, 160, 185, 175)
        rd.line([(rx - 5 * ss, ty), (rx + 4 * ss, ty)], fill=col, width=max(1, ss))
        bb = rd.textbbox((0, 0), lbl_txt, font=f_tick)
        tw, th = bb[2] - bb[0], bb[3] - bb[1]
        rd.text((rx - 8 * ss - tw, ty - th / 2 - 1 * ss), lbl_txt, font=f_tick, fill=col)
    f_mm = pil_font("mono", 8 * ss)
    rd.text((12 * ss, y_bot_r + 8 * ss), "Z [mm]", font=f_mm, fill=(120, 140, 165, 150))

    studio_im = Image.alpha_composite(studio_im, ruler_ov)
    return studio_im.convert("RGB"), orig_to_ss


def _interp_color(stops: list[tuple[float, tuple[int, int, int]]], s: float) -> tuple[int, int, int]:
    s = float(np.clip(s, 0.0, 1.0))
    for i in range(len(stops) - 1):
        s0, c0 = stops[i]
        s1, c1 = stops[i + 1]
        if s0 <= s <= s1:
            t = (s - s0) / max(s1 - s0, 1e-9)
            return (
                int(round(c0[0] + (c1[0] - c0[0]) * t)),
                int(round(c0[1] + (c1[1] - c0[1]) * t)),
                int(round(c0[2] + (c1[2] - c0[2]) * t)),
            )
    return stops[-1][1]


# 6 段真实物理速度/流态色阶（冷青灰 -> 湖蓝 -> 亮电蓝 -> 琥珀橙 -> 翡翠绿 -> 纯净天蓝）
FLOW_COLOR_STOPS = [
    (0.00, (142, 172, 198)),  # S1 360° 脏空气慢速进风（冷青灰）
    (0.14, (124, 164, 198)),
    (0.26, (36, 162, 224)),   # 滤芯内腔加速（湖蓝）
    (0.41, (0, 214, 255)),    # S2 钢网 → S3 喇叭口喉部峰值（亮电蓝）
    (0.50, (255, 152, 42)),   # S4 后倾离心叶轮甩流（高能琥珀橙）
    (0.60, (255, 102, 26)),   # 叶轮出口 + R24 弯道旋流 28.3°
    (0.71, (22, 218, 142)),   # S5 15 片 Wiesner 导叶消旋至 +0.47°（翡翠绿）
    (0.84, (32, 216, 176)),   # 扩压段平稳降速
    (0.91, (86, 214, 255)),   # S6 24° 内倾格栅洁净出风（纯净天蓝）
    (1.00, (132, 232, 255)),
]


def _build_streamlines(orig_to_ss: callable) -> list[dict]:
    """
    基于 calib_grid.png 逐像素校准的 10 条连续物理流线（左 5 道 + 右 5 道），
    精准贴合 3D 剖面几何边界（零穿墙、零遮挡顶置电控仓）。
    每条流线重采样为均匀时间步 tau in [0, 1]，实现加速/减速物理感与 100% 无缝循环。
    """
    intake_ys = [665.0, 735.0, 805.0, 875.0, 945.0]
    lanes = []

    for side in ("L", "R"):
        for idx, y_in in enumerate(intake_ys):
            # u=0 最贴外腔壁，u=1 最靠近内轴芯
            u = idx / (len(intake_ys) - 1)
            if side == "L":
                pts_orig = [
                    (496.0, y_in),                      # 0.00 环境脏空气 360° 进风
                    (575.0, y_in),                      # 逼近滤芯外壁
                    (632.0, y_in),                      # 进入紫芯外壁
                    (668.0, y_in - 6.0),                # 穿过 HEPA 褶皱层
                    (695.0 + 48.0 * u, y_in - 26.0),    # 折转向上进入内腔
                    (696.0 + 54.0 * u, min(y_in - 70.0, 665.0)),
                    (702.0 + 58.0 * u, 592.0),          # 逼近 Ø128 滤芯顶口
                    (706.0 + 58.0 * u, 564.0),          # S2: 穿过 Ø130 304 钢网
                    (710.0 + 54.0 * u, 534.0),          # S3: 45° 喇叭口喉部峰值
                    (712.0 + 46.0 * u, 506.0),          # 进入 FLH175P 叶轮进口眼
                    (672.0 + 18.0 * u, 492.0 - 8.0 * u),# S4: 后倾叶片径向甩出
                    (634.0 + 10.0 * u, 490.0 - 12.0 * u),# 叶轮外缘甩流
                    (612.0 + 16.0 * u, 474.0 - 10.0 * u),# R24 底角顺滑 90° 转弯
                    (609.0 + 21.0 * u, 434.0),          # 进入导叶前缘
                    (609.0 + 25.0 * u, 384.0),          # S5: 15 片导叶消旋中段
                    (611.0 + 29.0 * u, 336.0),          # 导叶尾缘出流
                    (614.0 + 48.0 * u, 286.0),          # 整流锥扩压段内扩
                    (615.0 + 62.0 * u, 240.0),          # 进入格栅底面
                    (628.0 + 44.0 * u, 204.0),          # S6: 24° 内倾格栅偏转（严格避开 x>=685 电控仓！）
                    (632.0 + 38.0 * u, 146.0),          # 洁净垂直射流中段
                    (634.0 + 36.0 * u, 72.0),           # 洁净出风羽流顶部
                ]
            else:
                # 严格匹配 3D 透视右侧实测像素坐标（右外壁 985，右整流锥 938->875，电控仓右缘 895）
                pts_orig = [
                    (1100.0, y_in),
                    (1024.0, y_in),
                    (970.0, y_in),
                    (934.0, y_in - 6.0),
                    (904.0 - 48.0 * u, y_in - 26.0),
                    (902.0 - 52.0 * u, min(y_in - 70.0, 665.0)),
                    (892.0 - 56.0 * u, 592.0),
                    (886.0 - 56.0 * u, 564.0),
                    (878.0 - 52.0 * u, 534.0),
                    (872.0 - 44.0 * u, 506.0),
                    (912.0 - 18.0 * u, 492.0 - 8.0 * u),
                    (948.0 - 10.0 * u, 490.0 - 12.0 * u),
                    (974.0 - 16.0 * u, 474.0 - 10.0 * u),
                    (978.0 - 21.0 * u, 434.0),
                    (977.0 - 25.0 * u, 384.0),
                    (975.0 - 29.0 * u, 336.0),
                    (972.0 - 48.0 * u, 286.0),
                    (970.0 - 62.0 * u, 240.0),
                    (958.0 - 38.0 * u, 204.0),          # 严格避开 x<=895 电控仓！
                    (954.0 - 34.0 * u, 146.0),
                    (952.0 - 32.0 * u, 72.0),
                ]

            pts_ss = np.array([orig_to_ss(px, py) for px, py in pts_orig], dtype=np.float64)
            # 按弧长参数化，用 PCHIP 平滑插值避免龙格过冲穿墙
            seg = np.hypot(np.diff(pts_ss[:, 0]), np.diff(pts_ss[:, 1]))
            s_knots = np.concatenate([[0.0], np.cumsum(seg)])
            s_knots /= s_knots[-1]
            # 清理重复节距
            keep = np.concatenate([[True], np.diff(s_knots) > 1e-6])
            s_knots = s_knots[keep]
            pts_ss = pts_ss[keep]

            fx = PchipInterpolator(s_knots, pts_ss[:, 0])
            fy = PchipInterpolator(s_knots, pts_ss[:, 1])

            # 细采样 400 点并构建物理流速分布（喉部/叶轮最快，进风/出风较缓）
            s_dense = np.linspace(0.0, 1.0, 400)
            xd = fx(s_dense)
            yd = fy(s_dense)

            # 按 y_orig 位置映射到物理相对速度与物理段标签 (0..1)，保证不同进风高度在 S2/S3/S4/S5/S6 同步着色！
            # 计算各采样点对应原始 y_orig 以赋予真实物理区段颜色与速度
            # 反推 orig_y: y_ss = (76 + (oy - 96)*scale_1x)*ss -> 只需同时插值原始坐标
            oy_knots = np.array([p[1] for p in pts_orig])[keep]
            ox_knots = np.array([p[0] for p in pts_orig])[keep]
            f_oy = PchipInterpolator(s_knots, oy_knots)
            f_ox = PchipInterpolator(s_knots, ox_knots)
            oyd = f_oy(s_dense)
            oxd = f_ox(s_dense)

            # 为每个弧长点精确定义物理区段进度 stage in [0, 1]（严格绑定真实结构高度而非弧长比例！）
            # s_stage:
            #   0.00-0.14: 滤芯外进风 (ox 在滤芯外或穿壁)
            #   0.14-0.36: 滤芯内腔上升 (oy: 940 -> 580)
            #   0.36-0.48: 钢网 + 喇叭口 (oy: 580 -> 510)
            #   0.48-0.66: 叶轮径向甩流 + R24 弯道 (oy: 510 -> 445)
            #   0.66-0.86: 15 片导叶 + 整流扩压 (oy: 445 -> 240)
            #   0.86-1.00: 24° 格栅 + 顶出风羽流 (oy: 240 -> 82)
            # 用关键节点序号直接映射物理段（21 个关键点严格对应结构位置！）
            node_stages = np.array([
                0.00, 0.06, 0.12, 0.16, 0.21, 0.28, 0.35,  # 0..6: 进风→内腔→顶口
                0.39, 0.44, 0.49,                          # 7..9: 钢网→喇叭口→叶轮眼
                0.54, 0.59, 0.64,                          # 10..12: 叶轮甩流→R24 转弯
                0.69, 0.75, 0.80, 0.84, 0.88,              # 13..17: 导叶→扩压→格栅底
                0.92, 0.96, 1.00,                          # 18..20: 格栅出流→顶部羽流
            ])[keep]
            f_stage = PchipInterpolator(s_knots, node_stages)
            staged = np.clip(f_stage(s_dense), 0.0, 1.0)

            # 在叶轮出口→导叶前缘段叠加细微 28.3° 切向旋流波动提示（进入导叶后衰减至 +0.47°）
            swirl_env = np.exp(-((staged - 0.62) / 0.075) ** 2)
            sign = 1.0 if side == "L" else -1.0
            xd = xd + sign * swirl_env * np.sin((staged - 0.50) * 44.0 + idx * 1.1) * 3.8

            # 物理视觉速度剖面：进风慢(0.55) -> 内腔中(1.05) -> 喉部/叶轮快(1.65) -> 导叶中(1.15) -> 出风稳(0.95)
            v_prof = np.interp(
                staged,
                [0.00, 0.14, 0.30, 0.44, 0.58, 0.74, 0.88, 1.00],
                [0.52, 0.72, 1.15, 1.65, 1.55, 1.15, 0.96, 0.88],
            )
            ds = np.diff(s_dense)
            dt = ds / (0.5 * (v_prof[:-1] + v_prof[1:]))
            tau = np.concatenate([[0.0], np.cumsum(dt)])
            tau /= tau[-1]

            lanes.append({
                "side": side,
                "idx": idx,
                "tau": tau,
                "x": xd,
                "y": yd,
                "stage": staged,
                "phase_offset": (idx * 0.19 + (0.09 if side == "R" else 0.0)) % 1.0,
            })
    return lanes


def _draw_station_panel_right(
    canvas_ss: Image.Image,
    left_w: int,
    full_h: int,
    ss: int,
    data: dict,
    active_station: int,
    station_blend: float,
) -> None:
    """
    绘制右侧 46% 德味 DIN 流体力学截面遥测面板（数据 100% 源自 JSON）。
    active_station in [0..5]，station_blend in [0..1] 表示平滑激活强度。
    """
    sim1 = data["sim1"]
    sim2 = data["sim2"]
    params = data["params"]
    areas = sim1["network_coefficients"]["areas_m2"]

    op85 = sim1["fan_evaluations"]["FLH175P_A2"]["op_safe_cap_new"]
    op85_eol = sim1["fan_evaluations"]["FLH175P_A2"]["op_safe_cap_eol_x2"]
    op100 = sim1["fan_evaluations"]["FLH175P_A2"]["op_100_new"]
    bd = op85["breakdown_pa"]
    bd_eol = op85_eol["breakdown_pa"]

    q85_m3s = op85["q_m3h"] / 3600.0
    q100_m3s = op100["q_m3h"] / 3600.0
    a_filt_out = math.pi * (params["filter"]["od"] * 1e-3) * (
        (params["filter"]["h"] - 2.0 * params["filter"]["cap_bottom_h"]) * 1e-3
    )
    a_cav = math.pi * (params["filter"]["inner_media_id"] * 1e-3 / 2.0) ** 2
    v_face = q85_m3s / a_filt_out
    v_cav = q85_m3s / a_cav
    v_noz_85 = q85_m3s / areas["A_noz"]
    v_noz_100 = q100_m3s / areas["A_noz"]
    v_exit_net = q85_m3s / (areas["A_grille"] * 0.77)

    f_mesh = (5.0 / 5.5) ** 2
    k_mesh = sim1["network_coefficients"]["K_intake_guard"]
    k_noz = sim1["network_coefficients"]["K_nozzle_delta"]
    k_tv = sim1["network_coefficients"]["K_turn_vane"]
    k_gr = sim1["network_coefficients"]["K_grille"]
    eta_inst = sim1["network_coefficients"]["eta_inst"]
    sigma_w = sim2["wiesner_slip"]["sigma_nominal_7blade_32deg"]
    alpha_in = sim2["wiesner_slip"]["pre_vane_swirl_alpha_in_deg"]
    alpha_out = sim2["exhaust_2b"]["best_exhaust_fine"]["swirl_exit_deg"]
    p_bare_gate = sim1["p0_4_procurement_gate_verification"]["FLH175P_A2_real_at_gate_flow_pa"]
    gate_flow = int(round(sim1["p0_4_procurement_gate_verification"]["target_flow_m3h"]))
    gate_pa = int(round(sim1["p0_4_procurement_gate_verification"]["procurement_gate_pa"]))
    filt_pct = int(round(bd["filter"] / max(bd["total"], 1e-6) * 100.0))

    stations = [
        {
            "id": "S1",
            "title": "360° HEPA Intake",
            "cn": "滤芯进风",
            "metric": f"ΔP = {bd['filter']:.1f}–{bd_eol['filter']:.1f} Pa",
            "spec": f"v_face = {v_face:.2f} m/s · v_cav = {v_cav:.1f} m/s · Darcy-Forchheimer",
            "bar_frac": min(1.0, bd["filter"] / 155.0),
            "bar_frac2": min(1.0, bd_eol["filter"] / 155.0),
            "bar_tag": f"{filt_pct}% of ΣΔP (New)",
            "color": (58, 134, 196),
        },
        {
            "id": "S2",
            "title": "PETG Intake Guard",
            "cn": "一体防手指护栅",
            "metric": f"ΔP = {bd['intake_guard']:.1f} Pa",
            "spec": f"11-Spoke 9-Ring · K = {k_mesh:.2f} (0.4×45° Chamf) · +{bd['top_hole']:.1f} Pa",
            "bar_frac": min(1.0, (bd["intake_guard"] + bd["top_hole"]) / 65.0),
            "bar_frac2": None,
            "bar_tag": f"Guard+Hole = {bd['intake_guard']+bd['top_hole']:.1f} Pa",
            "color": (16, 152, 212),
        },
        {
            "id": "S3",
            "title": f"{int(params['nozzle']['max_slope_deg'])}° Bellmouth",
            "cn": "收敛集流器",
            "metric": f"v = {v_noz_85:.1f} m/s",
            "spec": f"Ø{int(params['filter']['top_hole_d'])}→Ø{round(params['nozzle']['d_exit_id'])} · K_noz = {k_noz:.2f} (cal) · {v_noz_100:.1f} m/s @100%",
            "bar_frac": min(1.0, v_noz_85 / 13.0),
            "bar_frac2": None,
            "bar_tag": "Peak Throat Vel.",
            "color": (0, 158, 224),
        },
        {
            "id": "S4",
            "title": "FLH175P Impeller",
            "cn": "后倾叶轮",
            "metric": f"+{p_bare_gate:.1f} Pa @{gate_flow}",
            "spec": f"{params['fan']['blades']} Blades BC · σ = {sigma_w:.3f} (Wiesner) · Swirl {alpha_in:.1f}°",
            "bar_frac": min(1.0, p_bare_gate / 360.0),
            "bar_frac2": None,
            "bar_tag": f"v6 Gate ≥{gate_pa} Pa @{gate_flow}",
            "color": (224, 98, 24),
        },
        {
            "id": "S5",
            "title": f"{params['vane']['n']} Guide Vanes",
            "cn": "消旋导叶",
            "metric": f"α_out = +{alpha_out:.2f}°",
            "spec": f"LE {int(params['vane']['le_angle_deg'])}° / TE {int(params['vane']['te_angle_deg'])}° · K_tv = {k_tv:.3f} · ΔP {bd['turn_vane']:.1f}+{bd['expansion']:.1f} Pa",
            "bar_frac": min(1.0, (bd["turn_vane"] + bd["expansion"]) / 60.0),
            "bar_frac2": None,
            "bar_tag": f"Turn+Diff = {bd['turn_vane']+bd['expansion']:.1f} Pa",
            "color": (16, 156, 104),
        },
        {
            "id": "S6",
            "title": f"{int(params['fairing_and_grille']['outer_grille_ring_cant_deg'])}° Canted Grille",
            "cn": "内倾格栅",
            "metric": f"v_exit = {v_exit_net:.1f} m/s",
            "spec": f"Pitch {params['fairing_and_grille']['grille_pitch']:.1f} mm · K_gr = {k_gr:.2f} · ΔP = {bd['grille']:.1f} Pa",
            "bar_frac": min(1.0, v_exit_net / 13.0),
            "bar_frac2": None,
            "bar_tag": "Net Axial Exit",
            "color": (34, 150, 206),
        },
    ]

    draw = ImageDraw.Draw(canvas_ss)
    rx0 = left_w * ss
    rw = (1120 - left_w) * ss
    rh = full_h * ss

    # 德味暖宣白纸底盘
    draw.rectangle([rx0, 0, rx0 + rw, rh], fill=(247, 246, 242))
    # 左侧 2px 精密建筑分割线
    draw.rectangle([rx0, 0, rx0 + 2 * ss, rh], fill=(198, 195, 186))
    # 顶部 Braun 经典 4px 工程橙识别条
    draw.rectangle([rx0 + 2 * ss, 0, rx0 + rw, 4 * ss], fill=(224, 92, 24))

    # 顶部 DIN 标题区
    px = rx0 + 20 * ss
    f_din_h = pil_font("din_bold", 19 * ss)
    f_cn_tag = pil_font("cjk_med", 11 * ss)
    f_q_big = pil_font("dejavu_bold", 17 * ss)
    f_q_sub = pil_font("dejavu", 11 * ss)
    f_mono_s = pil_font("mono", 10 * ss)

    draw.text((px, 14 * ss), "AERODYNAMIC PATHWAY  /  v6.0", font=f_din_h, fill=(24, 27, 32))
    cn_hdr = "全流道气动截面遥测"
    bb_cn = draw.textbbox((0, 0), cn_hdr, font=f_cn_tag)
    draw.text((rx0 + rw - 20 * ss - (bb_cn[2] - bb_cn[0]), 18 * ss), cn_hdr, font=f_cn_tag, fill=(102, 108, 118))

    # 主指标行：Q = 450.0 m³/h @ 85% Cap (537.6 m³/h @ 100%)
    q_main = f"Q = {op85['q_m3h']:.1f} m³/h"
    draw.text((px, 42 * ss), q_main, font=f_q_big, fill=(22, 92, 178))
    bb_qm = draw.textbbox((0, 0), q_main, font=f_q_big)
    x_after = px + (bb_qm[2] - bb_qm[0]) + 8 * ss
    draw.text((x_after, 47 * ss), "@ 85% Cap", font=pil_font("dejavu_bold", 11 * ss), fill=(36, 40, 48))

    # 右侧 100% 解锁提示胶囊
    pill_txt = f"{op100['q_m3h']:.1f} m³/h @ 100%"
    bb_p = draw.textbbox((0, 0), pill_txt, font=f_mono_s)
    pw = (bb_p[2] - bb_p[0]) + 14 * ss
    ph = 20 * ss
    px_pill = rx0 + rw - 20 * ss - pw
    draw.rounded_rectangle(
        [px_pill, 43 * ss, px_pill + pw, 43 * ss + ph],
        radius=3 * ss,
        fill=(235, 232, 224),
        outline=(206, 202, 192),
        width=max(1, ss // 2),
    )
    draw.text((px_pill + 7 * ss, 47 * ss), pill_txt, font=f_mono_s, fill=(68, 74, 84))

    sub_line = (
        f"FLH175P-A2 · {int(op85['rpm'])} RPM · ΣΔP = {op85['p_pa']:.1f} Pa (New) / "
        f"{op85_eol['p_pa']:.1f} Pa (EOL ×2)"
    )
    draw.text((px, 72 * ss), sub_line, font=f_mono_s, fill=(88, 95, 106))
    draw.line([(px, 95 * ss), (rx0 + rw - 20 * ss, 95 * ss)], fill=(214, 210, 200), width=ss)

    # 6 站卡片（均匀排布，绝不拥挤或重叠）
    card_x0 = px
    card_x1 = rx0 + rw - 20 * ss
    card_w = card_x1 - card_x0
    card_h = 76 * ss
    card_gap = 7 * ss
    y_start = 104 * ss

    f_badge = pil_font("din_bold", 11 * ss)
    f_title = pil_font("dejavu_bold", 12 * ss)
    f_cn_sm = pil_font("cjk_light", 10 * ss)
    f_metric = pil_font("mono_bold", 11 * ss)
    f_spec = pil_font("dejavu", 10 * ss)
    f_btag = pil_font("mono", 9 * ss)

    for i, st in enumerate(stations):
        cy0 = y_start + i * (card_h + card_gap)
        cy1 = cy0 + card_h
        is_act = (i == active_station)
        w_act = station_blend if is_act else 0.0
        col = st["color"]

        # 卡片背景与边框（激活站柔和提亮 + 左侧彩色状态条加粗）
        bg_c = (
            int(round(255 - w_act * (255 - (244 + col[0] * 0.04)))),
            int(round(255 - w_act * (255 - (246 + col[1] * 0.03)))),
            int(round(254 - w_act * (254 - (248 + col[2] * 0.03)))),
        )
        bd_c = tuple(int(round(224 + (col[k] - 224) * (0.78 * w_act))) for k in range(3))
        draw.rounded_rectangle(
            [card_x0, cy0, card_x1, cy1],
            radius=4 * ss,
            fill=bg_c,
            outline=bd_c,
            width=max(1, int(round((1.0 + 0.8 * w_act) * ss))),
        )
        # 左侧状态竖条
        bar_w = int(round((3.5 + 2.0 * w_act) * ss))
        bar_c = tuple(int(round(195 + (col[k] - 195) * (0.45 + 0.55 * w_act))) for k in range(3))
        draw.rectangle([card_x0, cy0 + 2 * ss, card_x0 + bar_w, cy1 - 2 * ss], fill=bar_c)

        # Row 1: S# 徽章 + 英文站名 + 中文副标 + 右对齐主读数
        bx0 = card_x0 + 13 * ss
        by0 = cy0 + 9 * ss
        bw, bh = 28 * ss, 18 * ss
        pill_c = tuple(int(round(col[k] * (0.68 + 0.32 * w_act) + (1 - (0.68 + 0.32 * w_act)) * 85)) for k in range(3))
        draw.rounded_rectangle([bx0, by0, bx0 + bw, by0 + bh], radius=3 * ss, fill=pill_c)
        bb_id = draw.textbbox((0, 0), st["id"], font=f_badge)
        draw.text(
            (bx0 + (bw - (bb_id[2] - bb_id[0])) / 2, by0 + (bh - (bb_id[3] - bb_id[1])) / 2 - 2 * ss),
            st["id"], font=f_badge, fill=(255, 255, 255),
        )

        tx_title = bx0 + bw + 8 * ss
        draw.text((tx_title, cy0 + 10 * ss), st["title"], font=f_title, fill=(24, 28, 34))
        bb_t = draw.textbbox((0, 0), st["title"], font=f_title)
        draw.text((tx_title + (bb_t[2] - bb_t[0]) + 7 * ss, cy0 + 12 * ss), st["cn"], font=f_cn_sm, fill=(112, 118, 128))

        bb_m = draw.textbbox((0, 0), st["metric"], font=f_metric)
        m_col = col if w_act > 0.35 else (28, 32, 38)
        draw.text((card_x1 - 12 * ss - (bb_m[2] - bb_m[0]), cy0 + 11 * ss), st["metric"], font=f_metric, fill=m_col)

        # Row 2: 精确参数行
        draw.text((bx0, cy0 + 34 * ss), st["spec"], font=f_spec, fill=(72, 78, 88))

        # Row 3: DIN 水平量表条 + 右侧微注
        gx0 = bx0
        gy0 = cy0 + 55 * ss
        gh = 7 * ss
        bb_bt = draw.textbbox((0, 0), st["bar_tag"], font=f_btag)
        tag_w = bb_bt[2] - bb_bt[0]
        gx1 = card_x1 - 16 * ss - tag_w - 6 * ss
        gw = max(40 * ss, gx1 - gx0)

        draw.rounded_rectangle([gx0, gy0, gx1, gy0 + gh], radius=3 * ss, fill=(232, 229, 221))
        if st["bar_frac2"] is not None:
            # 末期 EOL ×2 浅色延伸条
            w2 = int(round(gw * st["bar_frac2"]))
            eol_c = tuple(int(round(col[k] * 0.42 + 232 * 0.58)) for k in range(3))
            draw.rounded_rectangle([gx0, gy0, gx0 + w2, gy0 + gh], radius=3 * ss, fill=eol_c)
        w1 = max(6 * ss, int(round(gw * st["bar_frac"])))
        bar_fill = tuple(int(round(col[k] * (0.78 + 0.22 * w_act) + (1 - (0.78 + 0.22 * w_act)) * 90)) for k in range(3))
        draw.rounded_rectangle([gx0, gy0, gx0 + w1, gy0 + gh], radius=3 * ss, fill=bar_fill)
        # 激活站量表端头微光点
        if w_act > 0.25:
            cx_tip = gx0 + w1
            cy_tip = gy0 + gh / 2
            r_tip = 4.2 * ss * w_act
            draw.ellipse([cx_tip - r_tip, cy_tip - r_tip, cx_tip + r_tip, cy_tip + r_tip], fill=col, outline=(255, 255, 255), width=ss)

        draw.text((gx1 + 8 * ss, cy0 + 53 * ss), st["bar_tag"], font=f_btag, fill=(102, 108, 118))

    # 底部色带图例与诚实工程边界声明
    fy_div = 602 * ss
    draw.line([(px, fy_div), (card_x1, fy_div)], fill=(214, 210, 200), width=ss)

    # 连续流速光谱条
    bar_x0 = px
    bar_y0 = 613 * ss
    bar_w_tot = card_w
    bar_h_tot = 9 * ss
    n_seg = 96
    for k in range(n_seg):
        sf = k / (n_seg - 1)
        c_seg = _interp_color(FLOW_COLOR_STOPS, sf)
        sx0 = bar_x0 + int(round(bar_w_tot * k / n_seg))
        sx1 = bar_x0 + int(round(bar_w_tot * (k + 1) / n_seg)) + 1
        draw.rectangle([sx0, bar_y0, sx1, bar_y0 + bar_h_tot], fill=c_seg)
    draw.rectangle([bar_x0, bar_y0, bar_x0 + bar_w_tot, bar_y0 + bar_h_tot], outline=(182, 178, 168), width=max(1, ss // 2))

    # 光谱刻度标注
    f_leg = pil_font("mono", 9 * ss)
    leg_pts = [
        (0.00, f"{v_face:.1f} m/s", "l"),
        (0.26, f"{v_cav:.1f}", "c"),
        (0.42, f"{v_noz_85:.1f} Peak", "c"),
        (0.58, f"Swirl {alpha_in:.1f}°", "c"),
        (0.76, f"Deswirl +{alpha_out:.2f}°", "c"),
        (1.00, f"{v_exit_net:.1f} Exit", "r"),
    ]
    for frac, txt, align in leg_pts:
        bb = draw.textbbox((0, 0), txt, font=f_leg)
        tw = bb[2] - bb[0]
        tx = bar_x0 + bar_w_tot * frac
        if align == "c":
            tx -= tw / 2
        elif align == "r":
            tx -= tw
        draw.text((tx, 626 * ss), txt, font=f_leg, fill=(76, 82, 92))

    honest_note = f"η_inst = {eta_inst:.2f} (assumed, not 3D CFD) · OpenFOAM v1912 + 1D Network · @85% Cap"
    draw.text((px, 648 * ss), honest_note, font=pil_font("dejavu", 9 * ss), fill=(108, 114, 124))


def render_anim1_cutaway(data: dict, keep_frames: bool = False) -> tuple[Path, int]:
    print("[Anim 1] Preparing 3D cutaway studio layer & calibrated streamlines...")
    W, H = 1120, 680
    LEFT_W = 604
    SS = 2
    N_FRAMES = 48
    FPS = 15

    frame_dir = TMP_ROOT / "anim1"
    if frame_dir.exists():
        shutil.rmtree(frame_dir)
    frame_dir.mkdir(parents=True, exist_ok=True)

    studio_left_ss, orig_to_ss = prepare_cutaway_studio_layer(LEFT_W, H, ss=SS)
    lanes = _build_streamlines(orig_to_ss)

    # 6 个剖面站点标识位置（严格校验零遮挡硬件、零碰 Z 标尺、零碰进出风流线）
    station_pins = [
        # (id, short_tag, pin_canvas_xy_1x, target_orig_xy, stage_center, color)
        ("S1", "HEPA",   (96, 562),  (636, 955),  0.10, (124, 174, 214)),
        ("S2", "GUARD",  (524, 344), (888, 565),  0.39, (38, 194, 240)),
        ("S3", "NOZZLE", (96, 310),  (712, 535),  0.45, (0, 218, 255)),
        ("S4", "ROTOR",  (524, 282), (938, 488),  0.58, (255, 134, 38)),
        ("S5", "VANES",  (96, 228),  (616, 384),  0.76, (28, 222, 148)),
        ("S6", "GRILLE", (96, 136),  (626, 212),  0.93, (96, 220, 255)),
    ]

    # 预渲染每个站点的右侧静态面板？不，右侧面板渲染极快 (<15ms)，直接每帧联动脉冲重绘！
    # 叶轮旋转光效几何边界（在 orig 坐标系下）
    imp_cx, imp_cy = orig_to_ss(785.0, 488.0)
    imp_rx = 132.0 * ((618.0 - 76.0) / (1115.0 - 96.0)) * SS
    imp_h_top = orig_to_ss(785.0, 459.0)[1]
    imp_h_bot = orig_to_ss(785.0, 520.0)[1]

    f_vp_hdr = pil_font("din_bold", 13 * SS)
    f_vp_sub = pil_font("mono", 10 * SS)
    f_pin_id = pil_font("din_bold", 10 * SS)
    f_pin_lbl = pil_font("mono_bold", 8 * SS)

    # 静态微弱流道底轨（只画极淡的半透明流线导轨，引导视线）
    guide_ov = Image.new("RGBA", (LEFT_W * SS, H * SS), (0, 0, 0, 0))
    gd = ImageDraw.Draw(guide_ov)
    for ln in lanes:
        xs, ys, stg = ln["x"], ln["y"], ln["stage"]
        for k in range(0, len(xs) - 4, 4):
            c = _interp_color(FLOW_COLOR_STOPS, stg[k])
            edge_fade = min(1.0, stg[k] / 0.08, (1.0 - stg[k]) / 0.08)
            gd.line(
                [(xs[k], ys[k]), (xs[k + 4], ys[k + 4])],
                fill=(c[0], c[1], c[2], int(26 * edge_fade)),
                width=max(1, int(1.5 * SS)),
            )

    studio_with_guides = Image.alpha_composite(studio_left_ss.convert("RGBA"), guide_ov)

    for fi in range(N_FRAMES):
        phase = fi / N_FRAMES  # [0, 1) 完美周期闭环

        # 站点脉冲波沿 S1 -> S2 -> S3 -> S4 -> S5 -> S6 平滑上行（每站 8 帧）
        pos_st = (phase * 6.0) % 6.0
        active_idx = int(pos_st)
        frac_in_st = pos_st - active_idx
        # 余弦包络让站间高亮切换顺滑自然
        st_blend = 0.55 + 0.45 * math.sin(frac_in_st * math.pi)

        # 建立全画布超采样图像
        canvas_ss = Image.new("RGB", (W * SS, H * SS), (247, 246, 242))
        left_frame = studio_with_guides.copy()

        # 1) 物理粒子层（核心亮条 + 柔和辉光层叠加）
        glow_ov = Image.new("RGBA", (LEFT_W * SS, H * SS), (0, 0, 0, 0))
        core_ov = Image.new("RGBA", (LEFT_W * SS, H * SS), (0, 0, 0, 0))
        gdraw = ImageDraw.Draw(glow_ov)
        cdraw = ImageDraw.Draw(core_ov)

        # 叶轮 7 叶片旋转高光扫掠（周期内精确旋转 2 个叶距 = 完美无缝循环）
        n_blades = 7
        rot_angle = phase * (2.0 * math.pi / n_blades) * 2.0
        for b_i in range(n_blades):
            ang = rot_angle + b_i * (2.0 * math.pi / n_blades)
            ca = math.cos(ang)
            if ca > 0.05:  # 仅前方可见半圆弧
                sa = math.sin(ang)
                bx = imp_cx + imp_rx * sa
                al_g = int(42 * (ca ** 1.3))
                al_c = int(75 * (ca ** 1.6))
                gdraw.line([(bx, imp_h_top), (bx, imp_h_bot)], fill=(255, 178, 86, al_g), width=5 * SS)
                cdraw.line([(bx, imp_h_top + 2 * SS), (bx, imp_h_bot - 2 * SS)], fill=(255, 228, 180, al_c), width=max(1, int(1.4 * SS)))

        # 当前激活站点的轻柔水平高光带（与右侧卡片脉冲精准联动）
        _, _, _, (_, act_ty_orig), _, act_col = station_pins[active_idx]
        act_y_ss = orig_to_ss(797.0, act_ty_orig)[1]
        band_rx = 112 * SS
        band_ry = 14 * SS
        gdraw.ellipse(
            [orig_to_ss(797.0, act_ty_orig)[0] - band_rx, act_y_ss - band_ry,
             orig_to_ss(797.0, act_ty_orig)[0] + band_rx, act_y_ss + band_ry],
            fill=(act_col[0], act_col[1], act_col[2], int(34 * st_blend)),
        )

        # 绘制 10 条流线上的无缝循环物理粒子（每条流线 5 颗粒子，带渐变彗尾）
        particles_per_lane = 5
        tail_steps = 12
        tail_dtau = 0.0088

        for ln in lanes:
            tau_arr = ln["tau"]
            xs_arr = ln["x"]
            ys_arr = ln["y"]
            st_arr = ln["stage"]
            off = ln["phase_offset"]

            for pi in range(particles_per_lane):
                t_head = (phase + off + pi / particles_per_lane) % 1.0
                # 在进出边界做平滑淡入淡出避免硬截断闪烁
                fade_end = min(1.0, t_head / 0.06, (1.0 - t_head) / 0.07)
                if fade_end <= 0.02:
                    continue

                # 采样彗尾坐标
                pts_tail = []
                stg_tail = []
                for k in range(tail_steps):
                    tk = t_head - k * tail_dtau
                    if tk < 0.0:
                        break
                    px = float(np.interp(tk, tau_arr, xs_arr))
                    py = float(np.interp(tk, tau_arr, ys_arr))
                    ps = float(np.interp(tk, tau_arr, st_arr))
                    pts_tail.append((px, py))
                    stg_tail.append(ps)

                if len(pts_tail) < 2:
                    continue

                # 若粒子正好经过当前激活站点，或处于叶轮/导叶高能区，给予微幅脉动增亮
                s_head = stg_tail[0]
                act_s_center = station_pins[active_idx][4]
                energy_boost = 1.15 if (0.48 <= s_head <= 0.84) else 1.0
                pulse_boost = energy_boost * (1.0 + 0.35 * st_blend * math.exp(-((s_head - act_s_center) / 0.11) ** 2))

                for k in range(len(pts_tail) - 1):
                    frac = 1.0 - k / len(pts_tail)
                    c = _interp_color(FLOW_COLOR_STOPS, stg_tail[k])
                    a_glow = int(min(255, 85 * (frac ** 1.5) * fade_end * pulse_boost))
                    a_core = int(min(255, 228 * (frac ** 1.25) * fade_end * pulse_boost))
                    w_glow = max(2, int(round((2.6 + 3.0 * frac) * SS)))
                    w_core = max(1, int(round((1.0 + 1.45 * frac) * SS)))
                    gdraw.line([pts_tail[k], pts_tail[k + 1]], fill=(c[0], c[1], c[2], a_glow), width=w_glow)
                    cdraw.line([pts_tail[k], pts_tail[k + 1]], fill=(c[0], c[1], c[2], a_core), width=w_core)

                # 头部亮核粒子圆点
                hx, hy = pts_tail[0]
                hc = _interp_color(FLOW_COLOR_STOPS, s_head)
                hr = (2.1 * SS) * (0.95 + 0.25 * (pulse_boost - 1.0))
                bright = tuple(min(255, int(hc[m] * 0.45 + 150)) for m in range(3))
                cdraw.ellipse(
                    [hx - hr, hy - hr, hx + hr, hy + hr],
                    fill=(bright[0], bright[1], bright[2], int(245 * fade_end)),
                )

        # 轻微高斯模糊辉光层获得真实 CFD 发光通透感
        glow_blur = glow_ov.filter(ImageFilter.GaussianBlur(radius=2.2 * SS))
        left_frame = Image.alpha_composite(left_frame, glow_blur)
        left_frame = Image.alpha_composite(left_frame, core_ov)

        # 2) 视口 DIN HUD 标题与 6 站联动标注引脚
        hud_ov = Image.new("RGBA", (LEFT_W * SS, H * SS), (0, 0, 0, 0))
        hd = ImageDraw.Draw(hud_ov)

        # 顶部深灰蓝微横条
        hd.rectangle([0, 0, LEFT_W * SS, 38 * SS], fill=(16, 21, 29, 210))
        hd.line([(0, 38 * SS), (LEFT_W * SS, 38 * SS)], fill=(58, 72, 92, 160), width=ss if (ss := SS) else 1)
        hd.text((16 * SS, 11 * SS), "3D CUTAWAY  /  PHYSICAL FLOWFIELD", font=f_vp_hdr, fill=(224, 232, 242, 240))

        # 右上角实时脉冲站指示灯
        act_id, act_tag, _, _, _, act_c = station_pins[active_idx]
        p_txt = f"ACTIVE · {act_id} {act_tag}"
        bb_pt = hd.textbbox((0, 0), p_txt, font=f_vp_sub)
        ptw = bb_pt[2] - bb_pt[0] + 20 * SS
        ptx = LEFT_W * SS - 14 * SS - ptw
        hd.rounded_rectangle(
            [ptx, 9 * SS, ptx + ptw, 29 * SS],
            radius=3 * SS,
            fill=(act_c[0], act_c[1], act_c[2], 42),
            outline=(act_c[0], act_c[1], act_c[2], 210),
            width=max(1, SS // 2),
        )
        hd.ellipse([ptx + 6 * SS, 16 * SS, ptx + 12 * SS, 22 * SS], fill=(act_c[0], act_c[1], act_c[2], 255))
        hd.text((ptx + 16 * SS, 13 * SS), p_txt, font=f_vp_sub, fill=(235, 242, 250, 245))

        # 6 个剖面站点 DIN 引脚
        for idx_p, (sid, stag, (px1, py1), (txo, tyo), _, scol) in enumerate(station_pins):
            is_a = (idx_p == active_idx)
            wa = st_blend if is_a else 0.0
            pxs, pys = px1 * SS, py1 * SS
            txs, tys = orig_to_ss(txo, tyo)
            is_left = px1 < 300

            bw_pin = 78 * SS
            bh_pin = 21 * SS
            x0p = pxs - bw_pin / 2
            y0p = pys - bh_pin / 2

            # 引线（先水平再折向目标点，干净德味工程图样式）
            edge_x = (x0p + bw_pin) if is_left else x0p
            mid_x = edge_x + (18 * SS if is_left else -18 * SS)
            l_alpha = int(115 + 135 * wa)
            l_col = (scol[0], scol[1], scol[2], l_alpha) if is_a else (155, 172, 194, l_alpha)
            hd.line([(edge_x, pys), (mid_x, pys), (txs, tys)], fill=l_col, width=max(1, int((1.0 + 0.6 * wa) * SS)))
            # 目标端锚点圆
            r_dot = (2.8 + 1.4 * wa) * SS
            hd.ellipse([txs - r_dot, tys - r_dot, txs + r_dot, tys + r_dot], fill=(scol[0], scol[1], scol[2], int(185 + 70 * wa)))

            # 徽章外框
            fill_p = (scol[0], scol[1], scol[2], int(34 + 52 * wa)) if is_a else (24, 31, 42, 210)
            out_p = (scol[0], scol[1], scol[2], int(145 + 110 * wa)) if is_a else (98, 114, 136, 170)
            hd.rounded_rectangle(
                [x0p, y0p, x0p + bw_pin, y0p + bh_pin],
                radius=3 * SS,
                fill=fill_p,
                outline=out_p,
                width=max(1, int((1.0 + 0.7 * wa) * SS)),
            )
            # 左侧小色块放 S#
            hd.rounded_rectangle(
                [x0p + 2 * SS, y0p + 2 * SS, x0p + 24 * SS, y0p + bh_pin - 2 * SS],
                radius=2 * SS,
                fill=(scol[0], scol[1], scol[2], int(185 + 70 * wa)),
            )
            bb_sid = hd.textbbox((0, 0), sid, font=f_pin_id)
            hd.text(
                (x0p + 2 * SS + (22 * SS - (bb_sid[2] - bb_sid[0])) / 2, y0p + (bh_pin - (bb_sid[3] - bb_sid[1])) / 2 - 1.5 * SS),
                sid, font=f_pin_id, fill=(14, 18, 24, 255) if is_a else (245, 250, 255, 255),
            )
            bb_sl = hd.textbbox((0, 0), stag, font=f_pin_lbl)
            hd.text(
                (x0p + 29 * SS, y0p + (bh_pin - (bb_sl[3] - bb_sl[1])) / 2 - 1 * SS),
                stag, font=f_pin_lbl, fill=(240, 246, 252, 255) if is_a else (188, 200, 216, 230),
            )

        # 底部微弱标注（空气流向摘要）
        hd.rectangle([0, H * SS - 30 * SS, LEFT_W * SS, H * SS], fill=(16, 21, 29, 200))
        hd.text(
            (16 * SS, H * SS - 22 * SS),
            "360° Intake  →  PETG Guard  →  Ø124 Bellmouth  →  BC Rotor + R26  →  15 Vanes  →  24° Exit",
            font=pil_font("mono", 9 * SS),
            fill=(162, 182, 205, 225),
        )

        left_final = Image.alpha_composite(left_frame, hud_ov).convert("RGB")
        canvas_ss.paste(left_final, (0, 0))

        # 3) 右侧 DIN 流体力学仪表盘（实时脉冲联动）
        _draw_station_panel_right(canvas_ss, LEFT_W, H, SS, data, active_idx, st_blend)

        # 整体细外框（GitHub 明/暗双模式皆干净利落）
        cd_all = ImageDraw.Draw(canvas_ss)
        cd_all.rectangle([0, 0, W * SS - 1, H * SS - 1], outline=(180, 178, 170), width=SS)

        # LANCZOS 超采样缩至精确 1120 x 680
        out_im = canvas_ss.resize((W, H), Image.Resampling.LANCZOS)
        out_im.save(frame_dir / f"frame_{fi:04d}.png", optimize=False)

    print(f"[Anim 1] Rendered {N_FRAMES} frames, encoding GIF with ffmpeg 2-pass palette...")
    sz = encode_gif_ffmpeg(frame_dir, OUT_GIF_1, fps=FPS, max_colors=192)
    print(f"[Anim 1] Wrote {OUT_GIF_1} ({sz / (1024*1024):.2f} MB)")
    if not keep_frames:
        shutil.rmtree(frame_dir, ignore_errors=True)
    return OUT_GIF_1, sz


# ===========================================================================
# 动图 2：renders/anim_pq_modal_sweep.gif (1120 x 560 px, 64 帧 @ 14 fps)
# ===========================================================================
def _build_sweep_schedule(n_frames: int = 64) -> list[dict]:
    """
    构建 64 帧无缝循环扫频轨迹（v6.0.0 动态读取 params.json）：
      - 经 Band 1 [720–1020 RPM] 与 Band 2 [1040–1980 RPM] 时高速穿带（FAST-PASS 30%/s）
      - 在 5 个锁定稳态档位 (17 / 53 / 64 / 76 / 85%) 清晰驻停展示遥测读数
      - 虚线短时探访 100% 解锁态 (512.8 m³/h, 标注需 phyphox f1 ≥ 162.5 Hz)
      - 末尾平滑回扫至 17%，保证首尾 100% 无缝衔接
    """
    schedule: list[tuple[float, str]] = []

    def add_ramp(p0: float, p1: float, n: int, tag: str) -> None:
        for k in range(1, n + 1):
            t = k / n
            # 轻度平滑缓动
            te = 0.5 - 0.5 * math.cos(math.pi * t)
            schedule.append((p0 + (p1 - p0) * te, tag))

    def add_dwell(p: float, n: int, tag: str) -> None:
        for _ in range(n):
            schedule.append((p, tag))

    # 精确凑齐 64 帧 (v6.0.0: 17 / 53 / 64 / 76 / 85% + 100% 解锁, 跳过 19-51% 合并避振区)
    add_ramp(15.0, 17.0, 2, "RAMP")          # 2: 15% -> 17%
    add_dwell(17.0, 6, "SLEEP")              # 6: 驻停 SLEEP 17%
    add_ramp(17.0, 53.0, 8, "RAMP_B12")      # 8: 快穿 Band 1 [720-1020] & Band 2 [1040-1980]
    add_dwell(53.0, 6, "LOW")                # 6: 驻停 LOW 53%
    add_ramp(53.0, 64.0, 3, "RAMP")          # 3
    add_dwell(64.0, 6, "MID")                # 6: 驻停 MID 64%
    add_ramp(64.0, 76.0, 3, "RAMP")          # 3
    add_dwell(76.0, 6, "HIGH")               # 6: 驻停 HIGH 76%
    add_ramp(76.0, 85.0, 3, "RAMP")          # 3
    add_dwell(85.0, 8, "BOOST")              # 8: 驻停 BOOST 85% CAP
    add_ramp(85.0, 100.0, 3, "UNLOCK_RAMP")  # 3: 虚线探访 100%
    add_dwell(100.0, 6, "UNLOCK")            # 6: 驻停 UNLOCK 100%
    add_ramp(100.0, 15.0, 4, "RETURN")       # 4: 平滑回扫闭合循环

    assert len(schedule) == n_frames, f"Expected {n_frames}, got {len(schedule)}"
    return [{"pwm": p, "phase_tag": tag} for p, tag in schedule]


def _draw_top_telemetry_bar(
    canvas_ss: Image.Image,
    W: int,
    bar_h: int,
    ss: int,
    op: dict,
    pwm: float,
    phase_tag: str,
    b1_rpm: tuple[float, float],
    b2_rpm: tuple[float, float],
    safe_cap_rpm: float,
    eta_inst: float,
    k_gr: float,
    k_mesh: float,
    fi: int,
) -> None:
    """绘制顶部德味 Braun 7 格实时遥测仪表条（与双联曲线图 100% 同步）"""
    draw = ImageDraw.Draw(canvas_ss)
    W_ss = W * ss

    # 顶部 4px Braun 经典工程橙条
    draw.rectangle([0, 0, W_ss, 4 * ss], fill=(230, 81, 0))

    # 主标题行 (y = 10..38)
    f_hdr = pil_font("din_bold", 17 * ss)
    f_cn = pil_font("cjk_med", 11 * ss)
    f_meta = pil_font("mono", 10 * ss)

    title_ascii = "P-Q HEAD MATCHING & DUAL-BAND MODAL SWEEP  /  v6.0"
    draw.text((18 * ss, 11 * ss), title_ascii, font=f_hdr, fill=(24, 27, 32))
    cn_s = "压头匹配与双共振带快穿扫频"
    bb_h = draw.textbbox((0, 0), title_ascii, font=f_hdr)
    draw.text((18 * ss + (bb_h[2] - bb_h[0]) + 12 * ss, 14 * ss), cn_s, font=f_cn, fill=(108, 114, 124))

    meta_s = f"FLH175P-A2 · η_inst = {eta_inst:.2f} (assumed) · K_gr = {k_gr:.2f} · PETG Guard K = {k_mesh:.2f}"
    bb_m = draw.textbbox((0, 0), meta_s, font=f_meta)
    draw.text((W_ss - 18 * ss - (bb_m[2] - bb_m[0]), 15 * ss), meta_s, font=f_meta, fill=(92, 98, 108))

    # 7 格 DIN 遥测条 (y = 40..94)
    y0, y1 = 40 * ss, 94 * ss
    x0, x1 = 18 * ss, W_ss - 18 * ss
    draw.rounded_rectangle(
        [x0, y0, x1, y1],
        radius=4 * ss,
        fill=(255, 255, 255),
        outline=(212, 209, 201),
        width=ss,
    )

    rpm = op["rpm"]
    in_b1 = b1_rpm[0] <= rpm <= b1_rpm[1]
    in_b2 = b2_rpm[0] <= rpm <= b2_rpm[1]
    over_cap = rpm > safe_cap_rpm
    is_fast = (in_b1 or in_b2) and (phase_tag != "RETURN")

    if phase_tag == "SLEEP":
        mode_txt = "SLEEP (17%)"
    elif phase_tag == "LOW":
        mode_txt = "LOW (53%)"
    elif phase_tag == "MID":
        mode_txt = "MID (64%)"
    elif phase_tag == "HIGH":
        mode_txt = "HIGH (76%)"
    elif phase_tag == "BOOST":
        mode_txt = "BOOST CAP"
    elif phase_tag == "UNLOCK":
        mode_txt = "UNLOCK 100%"
    elif in_b1:
        mode_txt = "TRANSIT B1"
    elif in_b2:
        mode_txt = "TRANSIT B2"
    elif over_cap:
        mode_txt = "PREVIEW >CAP"
    elif phase_tag == "RETURN":
        mode_txt = "RESET SWEEP"
    else:
        mode_txt = "RAMPING"

    if is_fast:
        status_txt = ">> FAST-PASS RAMP 30%/s (NO DWELL)"
        st_bg = (230, 81, 0) if (fi % 2 == 0) else (208, 70, 0)
        st_fg = (255, 255, 255)
        st_bd = (180, 56, 0)
    elif over_cap:
        status_txt = "LOCKED · Requires phyphox f1 ≥ 162.5 Hz"
        st_bg = (253, 238, 238)
        st_fg = (184, 28, 28)
        st_bd = (214, 72, 72)
    elif phase_tag == "BOOST":
        status_txt = "MODAL SAFE CAP  (3315 ≤ 3350 RPM)"
        st_bg = (234, 243, 252)
        st_fg = (20, 82, 162)
        st_bd = (130, 174, 224)
    elif phase_tag in ("SLEEP", "LOW", "MID", "HIGH"):
        status_txt = "CLEAR · STEADY  (Zero Band Conflict)"
        st_bg = (234, 248, 240)
        st_fg = (18, 118, 72)
        st_bd = (128, 202, 162)
    elif phase_tag == "RETURN":
        status_txt = "LOOP RESET  (Fast Return Sweep)"
        st_bg = (242, 241, 237)
        st_fg = (96, 102, 112)
        st_bd = (196, 193, 185)
    else:
        status_txt = "CLEAN CORRIDOR  (Smooth Ramp)"
        st_bg = (240, 246, 252)
        st_fg = (42, 92, 148)
        st_bd = (176, 198, 224)

    cols = [
        ("MODE",        mode_txt,              146, (230, 81, 0) if is_fast else ((184, 28, 28) if over_cap else (24, 27, 32))),
        ("PWM",         f"{pwm:5.1f} %",        96, (24, 27, 32)),
        ("RPM",         f"{rpm:4.0f} rpm",     116, (230, 81, 0) if is_fast else (24, 27, 32)),
        ("AIRFLOW Q",   f"{op['q_m3h']:5.1f} m³/h", 142, (24, 92, 176)),
        ("POWER",       f"{op['p_elec_w']:4.1f} W", 104, (24, 27, 32)),
        ("EST. NOISE",  f"{op['noise_dba']:4.1f} dBA", 118, (88, 82, 74)),
        ("STATUS",      status_txt,            362, st_fg),
    ]

    f_lbl = pil_font("din_bold", 9 * ss)
    f_val = pil_font("mono_bold", 14 * ss)
    f_val_mode = pil_font("din_bold", 15 * ss)
    f_st = pil_font("dejavu_bold", 11 * ss)

    cx = x0
    for idx_c, (lbl, val, w1x, vcol) in enumerate(cols):
        cw = w1x * ss
        if idx_c > 0:
            draw.line([(cx, y0 + 7 * ss), (cx, y1 - 7 * ss)], fill=(224, 221, 214), width=ss)
        # 标签
        draw.text((cx + 12 * ss, y0 + 7 * ss), lbl, font=f_lbl, fill=(124, 129, 138))

        if lbl == "STATUS":
            # 状态色块胶囊
            px0 = cx + 10 * ss
            py0 = y0 + 23 * ss
            px1 = min(x1 - 10 * ss, cx + cw - 10 * ss)
            py1 = y1 - 7 * ss
            draw.rounded_rectangle([px0, py0, px1, py1], radius=3 * ss, fill=st_bg, outline=st_bd, width=ss)
            bb_s = draw.textbbox((0, 0), val, font=f_st)
            draw.text(
                (px0 + (px1 - px0 - (bb_s[2] - bb_s[0])) / 2, py0 + (py1 - py0 - (bb_s[3] - bb_s[1])) / 2 - 1 * ss),
                val, font=f_st, fill=st_fg,
            )
        elif lbl == "MODE":
            draw.text((cx + 12 * ss, y0 + 25 * ss), val, font=f_val_mode, fill=vcol)
        else:
            draw.text((cx + 12 * ss, y0 + 26 * ss), val, font=f_val, fill=vcol)
        cx += cw


def render_anim2_pq_modal(data: dict, keep_frames: bool = False) -> tuple[Path, int]:
    print("[Anim 2] Preparing P-Q Matching & Dual-Band Modal Sweep charts...")
    W, H = 1120, 560
    TOP_H = 100
    PLOT_H = H - TOP_H  # 460 px
    SS = 2
    N_FRAMES = 64
    FPS = 14

    frame_dir = TMP_ROOT / "anim2"
    if frame_dir.exists():
        shutil.rmtree(frame_dir)
    frame_dir.mkdir(parents=True, exist_ok=True)

    params = data["params"]
    sim1 = data["sim1"]
    sim3 = data["sim3"]
    net = data["net"]
    fan_flh = data["fan_flh"]
    fan_120 = data["fan_120"]
    fan_14038 = data["fan_14038"]

    eta_inst = sim1["network_coefficients"]["eta_inst"]
    k_gr = sim1["network_coefficients"]["K_grille"]
    k_mesh = sim1["network_coefficients"]["K_intake_guard"]
    rpm_rated = fan_flh.spec["rpm_rated"]
    safe_cap_rpm = float(params["fan"]["safe_rpm_cap"])  # 3350.0
    b1_rpm = tuple(params["simulation_feedback"]["resonance_avoid_rpm"])  # (720, 1020)
    b2_rpm = tuple(params["simulation_feedback"]["resonance_avoid2_rpm"])  # (1040, 1980)
    head_m_range = params["simulation_feedback"]["tower_v6_head_mass_range_kg"]

    # 预先精确求解 15..100% 扫频曲线（与 JSON 100% 同源）
    pwm_grid = np.linspace(15.0, 100.0, 171)
    q_grid = np.empty_like(pwm_grid)
    w_grid = np.empty_like(pwm_grid)
    db_grid = np.empty_like(pwm_grid)
    for i, pv in enumerate(pwm_grid):
        op = s1mod.solve_operating_point(fan_flh, net, pv / 100.0, f_mult=1.0)
        q_grid[i] = op["q_m3h"]
        w_grid[i] = op["p_elec_w"]
        db_grid[i] = op["noise_dba"]

    # 6 个核心工作点 (v6.0.0)
    mode_specs = [
        ("SLEEP",  17, "17%"),
        ("LOW",    53, "53%"),
        ("MID",    64, "64%"),
        ("HIGH",   76, "76%"),
        ("BOOST",  85, "85%"),
        ("UNLOCK", 100, "100%"),
    ]
    mode_ops = {m: s1mod.solve_operating_point(fan_flh, net, p / 100.0, f_mult=1.0) for m, p, _ in mode_specs}

    op_120 = s1mod.solve_operating_point(fan_120, net, 1.0, f_mult=1.0)
    op_14038 = s1mod.solve_operating_point(fan_14038, net, 1.0, f_mult=1.0)

    # 系统阻力曲线
    q_sys = np.linspace(0.0, 720.0, 260)
    p_sys_new = np.array([net.total_pa(q, f_mult=1.0) for q in q_sys])
    p_sys_eol = np.array([net.total_pa(q, f_mult=2.0) for q in q_sys])

    # 对比风机 100% 曲线
    q_120 = np.linspace(0.0, fan_120.spec["q_max_m3h"], 100)
    p_120 = np.array([fan_120.pressure_pa(q, 1.0, eta_inst=eta_inst) for q in q_120])
    q_140 = np.linspace(0.0, fan_14038.spec["q_max_m3h"], 140)
    p_140 = np.array([fan_14038.pressure_pa(q, 1.0, eta_inst=eta_inst) for q in q_140])

    # 配置德味 Braun Matplotlib 样式（超采样 DPI = 200 -> 2240 x 920 -> LANCZOS -> 1120 x 460）
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["DejaVu Sans"],
        "axes.edgecolor": "#8A9099",
        "axes.linewidth": 0.9,
        "xtick.color": "#383D46",
        "ytick.color": "#383D46",
        "text.color": "#1A1D21",
        "axes.facecolor": "#FAF9F7",
        "figure.facecolor": "#FAF9F7",
    })
    fp_title = FontProperties(fname=FONTS["din_bold"], size=11.5)
    fp_lbl = FontProperties(fname=FONTS["dejavu"], size=9.2)
    fp_lbl_b = FontProperties(fname=FONTS["dejavu_bold"], size=8.6)
    fp_mono = FontProperties(fname=FONTS["mono"], size=8.0)
    fp_mono_b = FontProperties(fname=FONTS["mono_bold"], size=8.2)
    fp_small = FontProperties(fname=FONTS["dejavu"], size=7.8)

    fig = plt.figure(figsize=(W / 100.0, PLOT_H / 100.0), dpi=100 * SS, facecolor="#FAF9F7")
    ax1 = fig.add_axes([0.064, 0.175, 0.395, 0.725])
    ax2 = fig.add_axes([0.542, 0.175, 0.390, 0.675])
    ax2_r = ax2.twinx()

    # ---------------------- 左图：P-Q Reality Check ----------------------
    ax1.set_xlim(0, 720)
    ax1.set_ylim(0, 540)
    ax1.grid(True, color="#E4E2DD", linewidth=0.75, zorder=0)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)
    ax1.set_title("PRESSURE–FLOW (P–Q) REALITY CHECK", fontproperties=fp_title, loc="left", pad=10, color="#1A1D21")
    ax1.set_xlabel("Airflow Q [m³/h]", fontproperties=fp_lbl, labelpad=4)
    ax1.set_ylabel("Installed Static Pressure [Pa]", fontproperties=fp_lbl, labelpad=4)
    ax1.tick_params(labelsize=8.2, length=3.5, width=0.8)

    # 静态背景参考曲线簇（5 档微淡蓝 + 100% 虚线）
    for m, pv, _ in mode_specs:
        sf = pv / 100.0
        qq = np.linspace(0.0, fan_flh.spec["q_max_m3h"] * sf, 120)
        pp = np.array([fan_flh.pressure_pa(q, sf, eta_inst=eta_inst) for q in qq])
        if pv == 100:
            ax1.plot(qq, pp, color="#8D9DB2", lw=1.25, ls="--", alpha=0.85, zorder=2)
        else:
            ax1.plot(qq, pp, color="#C3D5EA", lw=0.95, alpha=0.85, zorder=1)

    # 系统阻力曲线（新芯炭黑实线、末期灰虚线）
    ax1.plot(q_sys, p_sys_new, color="#1F242B", lw=2.1, zorder=4, label="System New ×1.0")
    ax1.plot(q_sys, p_sys_eol, color="#838994", lw=1.35, ls="--", zorder=3, label="System EOL ×2.0")

    # 120mm PC 机箱扇反例（红叉锁死在 77.5 m³/h，标牌置 y=268 净空区，全 64 帧零碰撞）
    ax1.plot(q_120, p_120, color="#C62828", lw=1.35, alpha=0.85, zorder=4)
    ax1.scatter([op_120["q_m3h"]], [op_120["p_pa"]], marker="X", s=62, color="#C62828", edgecolor="#FFFFFF", lw=0.6, zorder=8)
    ax1.annotate(
        f"120mm PC Fan: {op_120['q_m3h']:.1f} m³/h\nWhy PC Fans Fail",
        xy=(op_120["q_m3h"], op_120["p_pa"]),
        xytext=(16, 268),
        fontproperties=fp_small,
        fontsize=7.4,
        color="#B71C1C",
        weight="bold",
        bbox=dict(boxstyle="round,pad=0.25", fc="#FFF5F5", ec="#D97373", lw=0.85),
        arrowprops=dict(arrowstyle="->", color="#C62828", lw=1.0, connectionstyle="arc3,rad=0.10"),
        zorder=9,
    )

    # 14038 暴力服务器扇对比（309 m³/h, 65+ dBA）
    ax1.plot(q_140, p_140, color="#A85555", lw=1.25, ls="-.", alpha=0.85, zorder=3)
    ax1.scatter([op_14038["q_m3h"]], [op_14038["p_pa"]], marker="s", s=26, color="#A85555", edgecolor="#FFFFFF", lw=0.5, zorder=7)
    ax1.annotate(
        f"14038 Server: {op_14038['q_m3h']:.0f} m³/h\n(65+ dBA)",
        xy=(op_14038["q_m3h"], op_14038["p_pa"]),
        xytext=(442, 34),
        fontproperties=fp_small,
        color="#7C2D2D",
        bbox=dict(boxstyle="round,pad=0.26", fc="#FAF5F4", ec="#CCA0A0", lw=0.8),
        arrowprops=dict(arrowstyle="->", color="#A85555", lw=0.95, connectionstyle="arc3,rad=-0.10"),
        zorder=8,
    )

    # 5 个稳态档位微标点 + 100% 解锁虚线菱形标注
    for m, pv, _ in mode_specs:
        op_m = mode_ops[m]
        if m == "UNLOCK":
            ax1.scatter([op_m["q_m3h"]], [op_m["p_pa"]], marker="D", s=40, fc="#FAF9F7", ec="#C62828", lw=1.3, zorder=7)
        else:
            ax1.scatter([op_m["q_m3h"]], [op_m["p_pa"]], marker="o", s=22, fc="#FAF9F7", ec="#1A5FB4", lw=1.2, zorder=6)

    # 100% 解锁静态说明（放右上空白区，绝不碰系统曲线）
    op_u = mode_ops["UNLOCK"]
    ax1.annotate(
        f"UNLOCK 100%: {op_u['q_m3h']:.1f} m³/h\nRequires phyphox f1 ≥ 162.5 Hz",
        xy=(op_u["q_m3h"], op_u["p_pa"]),
        xytext=(360, 445),
        fontproperties=fp_small,
        color="#8F1D1D",
        bbox=dict(boxstyle="round,pad=0.30", fc="#FFF8F6", ec="#D9988E", lw=0.8, ls="--"),
        arrowprops=dict(arrowstyle="->", color="#B71C1C", lw=0.9, ls="--", connectionstyle="arc3,rad=-0.18"),
        zorder=8,
    )

    # 左图曲线直接标签（替代拥挤图例框）
    ax1.text(650, 294, "New ×1.0", fontproperties=fp_mono_b, color="#1F242B", ha="right", rotation=27)
    ax1.text(608, 366, "EOL ×2.0", fontproperties=fp_mono, color="#737984", ha="right", rotation=36)

    # 左图动态对象
    dyn_fan_line, = ax1.plot([], [], color="#1A5FB4", lw=2.5, zorder=5)
    dyn_cross_v, = ax1.plot([], [], color="#E65100", lw=0.95, ls=":", alpha=0.85, zorder=5)
    dyn_cross_h, = ax1.plot([], [], color="#E65100", lw=0.95, ls=":", alpha=0.85, zorder=5)
    dyn_dot_halo = ax1.scatter([], [], s=155, fc="#E65100", alpha=0.22, edgecolors="none", zorder=9)
    dyn_dot_core = ax1.scatter([], [], s=56, fc="#E65100", edgecolors="#FFFFFF", lw=1.4, zorder=10)
    dyn_callout = ax1.text(
        0, 0, "", fontproperties=fp_mono_b, color="#1A1D21",
        bbox=dict(boxstyle="round,pad=0.30", fc="#FFFFFF", ec="#E65100", lw=1.1),
        zorder=11,
    )

    # ---------------------- 右图：Dual-Band Modal Avoidance ----------------------
    ax2.set_xlim(15, 100)
    ax2.set_ylim(0, 665)
    ax2_r.set_ylim(0, 96)
    ax2.grid(True, color="#E4E2DD", linewidth=0.75, zorder=0)
    ax2.spines["top"].set_color("#B8B4AC")
    ax2_r.spines["top"].set_visible(False)
    ax2.set_xlabel("PWM Command [%]", fontproperties=fp_lbl, labelpad=4)
    ax2.set_ylabel("Airflow Q [m³/h]", fontproperties=fp_lbl, color="#1A5FB4", labelpad=4)
    ax2_r.set_ylabel("Power [W]  /  Est. Noise [dBA]", fontproperties=fp_lbl, color="#363B44", labelpad=6)
    ax2.tick_params(axis="y", colors="#1A5FB4", labelsize=8.2, length=3.5, width=0.8)
    ax2.tick_params(axis="x", labelsize=8.2, length=3.5, width=0.8)
    ax2_r.tick_params(axis="y", colors="#363B44", labelsize=8.2, length=3.5, width=0.8)

    # 顶部同步 RPM 副轴（单位标于标题右侧，彻底消除 3900 与 RPM 重叠）
    ax2_top = ax2.twiny()
    ax2_top.set_xlim(15, 100)
    rpm_ticks = [600, 1200, 1800, 2400, 3000, 3350, 3900]
    ax2_top.set_xticks([r / (rpm_rated / 100.0) for r in rpm_ticks])
    ax2_top.set_xticklabels([f"{r}" for r in rpm_ticks], fontproperties=fp_mono, fontsize=7.5, color="#525864")
    ax2_top.spines["bottom"].set_visible(False)
    ax2_top.spines["left"].set_visible(False)
    ax2_top.spines["right"].set_visible(False)
    ax2_top.spines["top"].set_color("#B8B4AC")
    ax2_top.tick_params(length=3.0, width=0.7, pad=2)
    ax2.set_title("DUAL-BAND MODAL AVOIDANCE", fontproperties=fp_title, loc="left", pad=24, color="#1A1D21")
    ax2.text(1.0, 1.115, "Top Axis: Speed [RPM]", transform=ax2.transAxes, fontproperties=fp_mono, fontsize=7.5, color="#525864", ha="right")

    # 双共振带阴影 + 安全上限区（100% 源自 sim3_tower_v6_results.json）
    b1_p0, b1_p1 = b1_rpm[0] / (rpm_rated / 100.0), b1_rpm[1] / (rpm_rated / 100.0)
    b2_p0, b2_p1 = b2_rpm[0] / (rpm_rated / 100.0), b2_rpm[1] / (rpm_rated / 100.0)
    cap_p = safe_cap_rpm / (rpm_rated / 100.0)

    ax2.axvspan(b1_p0, b1_p1, color="#F59E0B", alpha=0.17, zorder=1)
    ax2.axvspan(b2_p0, b2_p1, color="#DC2626", alpha=0.12, zorder=1)
    ax2.axvspan(cap_p, 100.0, color="#64748B", alpha=0.13, zorder=1)
    ax2.axvline(cap_p, color="#B71C1C", lw=1.2, ls="--", alpha=0.85, zorder=3)

    # 清晰标注三块结构禁区（严格约束在各自带内，上方 y>565 留给动态快穿/锁定徽章专用净空跑道！）
    ax2.text(
        0.5 * (b1_p0 + b1_p1), 542,
        f"Band 1\n{int(b1_rpm[0])}–{int(b1_rpm[1])}\nSoft/Yaw",
        fontproperties=fp_small, fontsize=6.9, color="#9A5B00", ha="center", va="top", weight="bold", zorder=4,
    )
    ax2.text(
        0.5 * (b2_p0 + b2_p1), 542,
        f"Band 2\n{int(b2_rpm[0])}–{int(b2_rpm[1])}\nT4 ±15%\n({head_m_range[0]:.2f}–{head_m_range[1]:.1f}kg)",
        fontproperties=fp_small, fontsize=6.8, color="#A82020", ha="center", va="top", weight="bold", zorder=4,
    )
    # Cap 说明放在右下空白大三角区（y=50..210 完全空旷！）
    ax2.text(
        92.9, 138,
        "Modal Cap\n>3350 RPM\nLocked",
        fontproperties=fp_small, fontsize=7.2, color="#475569", ha="center", va="center", weight="bold",
        bbox=dict(boxstyle="round,pad=0.25", fc="#F1F3F6", ec="#94A3B8", lw=0.7),
        zorder=4,
    )

    # 三条真实物理曲线
    ax2.plot(pwm_grid, q_grid, color="#1A5FB4", lw=2.3, zorder=5)
    ax2_r.plot(pwm_grid, w_grid, color="#1F242B", lw=1.7, ls="--", zorder=4)
    ax2_r.plot(pwm_grid, db_grid, color="#827A70", lw=1.6, ls="-.", zorder=4)

    # 5 个锁定档位圆点 + 100% 菱形
    for m, pv, _ in mode_specs:
        op_m = mode_ops[m]
        if m == "UNLOCK":
            ax2.scatter([pv], [op_m["q_m3h"]], marker="D", s=34, fc="#FAF9F7", ec="#C62828", lw=1.2, zorder=7)
        else:
            ax2.scatter([pv], [op_m["q_m3h"]], marker="o", s=24, fc="#FAF9F7", ec="#1A5FB4", lw=1.3, zorder=6)

    # 底部整行极简德味图例（置于画布最底边，彻底解放绘图区）
    leg_y = 0.032
    fig.lines.extend([
        plt.Line2D([0.064, 0.090], [leg_y, leg_y], transform=fig.transFigure, color="#1A5FB4", lw=2.3),
        plt.Line2D([0.215, 0.241], [leg_y, leg_y], transform=fig.transFigure, color="#1F242B", lw=2.0),
        plt.Line2D([0.352, 0.378], [leg_y, leg_y], transform=fig.transFigure, color="#838994", lw=1.4, ls="--"),
        plt.Line2D([0.542, 0.568], [leg_y, leg_y], transform=fig.transFigure, color="#1A5FB4", lw=2.3),
        plt.Line2D([0.656, 0.682], [leg_y, leg_y], transform=fig.transFigure, color="#1F242B", lw=1.7, ls="--"),
        plt.Line2D([0.768, 0.794], [leg_y, leg_y], transform=fig.transFigure, color="#827A70", lw=1.6, ls="-."),
    ])
    fig.text(0.095, leg_y, "FLH175P-A2 (η=0.80)", fontproperties=fp_small, va="center", color="#1A5FB4")
    fig.text(0.246, leg_y, "System New ×1.0", fontproperties=fp_small, va="center", color="#1F242B")
    fig.text(0.383, leg_y, "EOL ×2.0", fontproperties=fp_small, va="center", color="#68707C")
    fig.text(0.573, leg_y, "Q [m³/h]", fontproperties=fp_small, va="center", color="#1A5FB4")
    fig.text(0.687, leg_y, "Power [W]", fontproperties=fp_small, va="center", color="#1F242B")
    fig.text(0.799, leg_y, "Est. Noise [dBA]", fontproperties=fp_small, va="center", color="#6E665D")

    # 右图动态对象
    scan_line = ax2.axvline(28.0, color="#E65100", lw=1.8, zorder=8)
    scan_q_dot = ax2.scatter([], [], s=52, fc="#1A5FB4", ec="#FFFFFF", lw=1.3, zorder=10)
    scan_w_dot = ax2_r.scatter([], [], s=38, fc="#1F242B", ec="#FFFFFF", lw=1.1, zorder=10)
    scan_db_dot = ax2_r.scatter([], [], s=38, fc="#827A70", ec="#FFFFFF", lw=1.1, zorder=10)

    # 快穿共振带弹出徽章（仅穿带时亮起！）
    fast_badge = ax2.text(
        0.5, 0.91, ">> FAST-PASS RAMP 30%/s",
        transform=ax2.transAxes,
        fontproperties=fp_lbl_b, fontsize=8.8, color="#FFFFFF", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.34", fc="#E65100", ec="#B33C00", lw=1.1),
        zorder=12, visible=False,
    )
    # 扫描线底部模式小标签
    scan_tag = ax2.text(
        28.0, 22.0, "",
        fontproperties=fp_mono_b, fontsize=7.6, color="#FFFFFF", ha="center", va="bottom",
        bbox=dict(boxstyle="round,pad=0.22", fc="#E65100", ec="none"),
        zorder=11,
    )

    schedule = _build_sweep_schedule(N_FRAMES)

    for fi, item in enumerate(schedule):
        pwm = item["pwm"]
        ptag = item["phase_tag"]
        sf = pwm / 100.0
        op = s1mod.solve_operating_point(fan_flh, net, sf, f_mult=1.0)
        q_star, p_star = op["q_m3h"], op["p_pa"]
        rpm = op["rpm"]

        in_b1 = b1_rpm[0] <= rpm <= b1_rpm[1]
        in_b2 = b2_rpm[0] <= rpm <= b2_rpm[1]
        over_cap = rpm > safe_cap_rpm
        is_fast = (in_b1 or in_b2) and (ptag != "RETURN")

        # 更新左图实时风机曲线 & 工作点光标
        qq = np.linspace(0.0, fan_flh.spec["q_max_m3h"] * sf, 120)
        pp = np.array([fan_flh.pressure_pa(q, sf, eta_inst=eta_inst) for q in qq])
        dyn_fan_line.set_data(qq, pp)
        dyn_fan_line.set_linestyle("--" if over_cap else "-")
        dyn_fan_line.set_color("#C62828" if over_cap else "#1A5FB4")

        cur_col = "#C62828" if over_cap else ("#E65100" if is_fast or ptag in ("SLEEP", "LOW", "MID", "HIGH", "BOOST") else "#1A5FB4")
        dyn_cross_v.set_data([q_star, q_star], [0.0, p_star])
        dyn_cross_h.set_data([0.0, q_star], [p_star, p_star])
        dyn_cross_v.set_color(cur_col)
        dyn_cross_h.set_color(cur_col)
        dyn_dot_halo.set_offsets([[q_star, p_star]])
        dyn_dot_halo.set_facecolor(cur_col)
        dyn_dot_core.set_offsets([[q_star, p_star]])
        dyn_dot_core.set_facecolor(cur_col)

        # 智能定位左图动态读数框（100% 避开 120mm (16,268)、14038 (442,34) 与 100% 解锁框 (360,445)！）
        if q_star < 275:
            tx_c, ty_c, ha_c = q_star + 22, p_star + 48, "left"
        elif q_star < 470:
            tx_c, ty_c, ha_c = q_star - 10, p_star + 46, "right"
        else:
            tx_c, ty_c, ha_c = q_star - 16, p_star + 48, "right"
        ty_c = min(ty_c, 350.0)
        lbl_m = ptag if ptag in ("SLEEP", "LOW", "MID", "HIGH", "BOOST", "UNLOCK") else f"{pwm:.0f}%"
        if ptag == "BOOST":
            lbl_m = "BOOST 85% CAP"
        elif ptag == "UNLOCK":
            lbl_m = "UNLOCK 100%"
        dyn_callout.set_position((tx_c, ty_c))
        dyn_callout.set_ha(ha_c)
        dyn_callout.set_text(f"{lbl_m}\n{q_star:.1f} m³/h · {p_star:.0f} Pa")
        dyn_callout.get_bbox_patch().set_edgecolor(cur_col)

        # 更新右图同步垂直扫描线 & 三曲线高亮圆点
        scan_line.set_xdata([pwm, pwm])
        scan_line.set_color("#C62828" if over_cap else "#E65100")
        scan_line.set_linewidth(2.4 if is_fast else 1.7)
        scan_line.set_linestyle("--" if over_cap else "-")

        scan_q_dot.set_offsets([[pwm, q_star]])
        scan_w_dot.set_offsets([[pwm, op["p_elec_w"]]])
        scan_db_dot.set_offsets([[pwm, op["noise_dba"]]])

        # 顶部专用净空跑道 (y_axes = 0.925 -> y_data ~ 615，彻底位于 Band 1/2 文字上方，零重叠！)
        if is_fast:
            fast_badge.set_visible(True)
            bx_norm = (pwm - 15.0) / 85.0
            fast_badge.set_position((float(np.clip(bx_norm, 0.28, 0.72)), 0.925))
            fast_badge.set_text(">> FAST-PASS RAMP 30%/s")
            fast_badge.get_bbox_patch().set_facecolor("#E65100" if (fi % 2 == 0) else "#C64100")
            fast_badge.get_bbox_patch().set_edgecolor("#A03000")
        elif over_cap and ptag == "UNLOCK":
            fast_badge.set_visible(True)
            fast_badge.set_position((0.56, 0.925))
            fast_badge.set_text("LOCKED >3350 RPM · phyphox f1 ≥ 162.5 Hz")
            fast_badge.get_bbox_patch().set_facecolor("#B71C1C")
            fast_badge.get_bbox_patch().set_edgecolor("#7F1D1D")
        else:
            fast_badge.set_visible(False)

        # 动态模式标签：低速 (<46%) 放在 Q 与 Noise 之间的宽阔中空区避免压住底部 Power 圆点；中高速放在底部 Power 下方
        tx_sc = float(np.clip(pwm, 24.0, 92.5))
        ty_sc = (q_star + 44.0) if (pwm < 46.0) else 18.0
        scan_tag.set_position((tx_sc, ty_sc))
        if is_fast:
            scan_tag.set_text("FAST-PASS")
            scan_tag.get_bbox_patch().set_facecolor("#E65100")
        elif ptag in ("SLEEP", "LOW", "MID", "HIGH", "BOOST", "UNLOCK"):
            scan_tag.set_text(f"{ptag} {int(round(pwm))}%")
            scan_tag.get_bbox_patch().set_facecolor("#B71C1C" if ptag == "UNLOCK" else "#1A5FB4")
        else:
            scan_tag.set_text(f"{pwm:.0f}%")
            scan_tag.get_bbox_patch().set_facecolor("#5A6270")

        # 将 matplotlib 绘图区光栅化为 2x RGBA，与 PIL 顶部 7 格 DIN 遥测条无损合成
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())
        plot_im_ss = Image.fromarray(buf[:, :, :3], mode="RGB")

        canvas_ss = Image.new("RGB", (W * SS, H * SS), (250, 249, 247))
        canvas_ss.paste(plot_im_ss, (0, TOP_H * SS))
        _draw_top_telemetry_bar(
            canvas_ss, W, TOP_H, SS, op, pwm, ptag,
            b1_rpm, b2_rpm, safe_cap_rpm, eta_inst, k_gr, k_mesh, fi,
        )

        # 精致外边框
        d_all = ImageDraw.Draw(canvas_ss)
        d_all.rectangle([0, 0, W * SS - 1, H * SS - 1], outline=(196, 193, 185), width=SS)

        out_im = canvas_ss.resize((W, H), Image.Resampling.LANCZOS)
        out_im.save(frame_dir / f"frame_{fi:04d}.png", optimize=False)

    plt.close(fig)
    print(f"[Anim 2] Rendered {N_FRAMES} frames, encoding GIF with ffmpeg 2-pass palette...")
    sz = encode_gif_ffmpeg(frame_dir, OUT_GIF_2, fps=FPS, max_colors=192)
    print(f"[Anim 2] Wrote {OUT_GIF_2} ({sz / (1024*1024):.2f} MB)")
    if not keep_frames:
        shutil.rmtree(frame_dir, ignore_errors=True)
    return OUT_GIF_2, sz


def main() -> None:
    parser = argparse.ArgumentParser(description="Render v6.0.0 aerodynamic & modal engineering GIFs.")
    parser.add_argument("--only", type=int, choices=[1, 2], default=None, help="Render only animation 1 or 2")
    parser.add_argument("--keep-frames", action="store_true", help="Keep intermediate PNG frames in /tmp/sim_anim_frames/")
    args = parser.parse_args()

    data = _load_all_data()
    TMP_ROOT.mkdir(parents=True, exist_ok=True)

    results = []
    if args.only in (None, 1):
        results.append(render_anim1_cutaway(data, keep_frames=args.keep_frames))
    if args.only in (None, 2):
        results.append(render_anim2_pq_modal(data, keep_frames=args.keep_frames))

    if not args.keep_frames and TMP_ROOT.exists():
        shutil.rmtree(TMP_ROOT, ignore_errors=True)

    for path, sz in results:
        mb = sz / (1024 * 1024)
        status = "PASS <= 3.8 MB" if mb <= 3.8 else "EXCEEDS 3.8 MB!"
        print(f"FINAL: {path} -> {mb:.2f} MB ({status})")
        assert mb <= 3.8, f"GIF too large: {path} ({mb:.2f} MB > 3.8 MB)"


if __name__ == "__main__":
    main()
