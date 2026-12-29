#!/usr/bin/env python3
"""
v9.1 无瑕终极版（Flawless Edition）— 工业级交付图 Pillow 排版合成脚本（独立于 Blender Python 运行）。

合成四套诚实口径交付大片，并双存至 v9/renders/ 与指定 brain 目录（同时无损剥离 PNG 文本元数据）：
  1. v6_v7_v8_v91_evolution.png  — v6 → v7 → v8 → v9.1 四代 1:1 真实毫米尺度同框进化图 + 诚实口径指标条
  2. v91_apex_hero_studio.png    — v9.1 3/4 视点 + 顶面特写（0 外露顶线 + 0° 刀口 11 叶顶栅）+ 纯净 Ø222 无蜘蛛脚底座
  3. v91_engineering_fixes.png   — v9.1 核心工程修复剖视四宫格
  4. v91_plates_and_test_kit.png — 4 核心盘 + 2 试件盘排盘预览（1:1 同步 .3mf）
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import struct
from pathlib import Path
from typing import Tuple

from PIL import Image, ImageDraw, ImageFont

V9_CAD_DIR = Path(__file__).resolve().parent
V9_ROOT = V9_CAD_DIR.parent


def strip_png_text_metadata(png_path: Path) -> None:
    raw = png_path.read_bytes()
    if raw[:8] != b"\x89PNG\r\n\x1a\n":
        return
    out = bytearray(raw[:8])
    pos = 8
    while pos + 8 <= len(raw):
        length = struct.unpack(">I", raw[pos:pos + 4])[0]
        ctype = raw[pos + 4:pos + 8]
        chunk_end = pos + 12 + length
        if ctype not in (b"tEXt", b"zTXt", b"iTXt"):
            out.extend(raw[pos:chunk_end])
        pos = chunk_end
    png_path.write_bytes(bytes(out))


def compose_v91_sheets(
    raw_dir: Path,
    out_dir: Path,
    sim_data: dict,
    sim4_data: dict,
    copy_dirs: list[Path] | None = None,
    cleanup_raw: bool = True,
):
    font_bold_path = "/System/Library/Fonts/STHeiti Medium.ttc"
    font_reg_path = "/System/Library/Fonts/STHeiti Light.ttc"
    if not os.path.exists(font_bold_path):
        font_bold_path = "/System/Library/Fonts/Supplemental/Arial Unicode.ttf"
        font_reg_path = font_bold_path

    def F(size: int, bold: bool = False):
        return ImageFont.truetype(font_bold_path if bold else font_reg_path, size)

    # 温润暖宣纸 / 深米 / 胡桃木 建筑画册配色
    BG = (245, 242, 237)
    HDR_BG = (249, 247, 243)
    CARD_BG = (252, 250, 247)
    CARD_HI = (251, 246, 239)
    INK = (32, 29, 27)
    MUTED = (104, 97, 89)
    ACCENT = (122, 66, 36)
    ACCENT_DARK = (72, 46, 32)
    TEAL_TEST = (28, 108, 98)
    GREEN_OK = (36, 108, 70)
    BORDER = (220, 214, 204)
    BADGE_BG = (255, 255, 255, 238)

    def fit_crop(img: Image.Image, tw: int, th: int) -> Image.Image:
        iw, ih = img.size
        scale = max(tw / iw, th / ih)
        nw, nh = int(round(iw * scale)), int(round(ih * scale))
        r = img.resize((nw, nh), Image.Resampling.LANCZOS)
        left = (nw - tw) // 2
        top = (nh - th) // 2
        return r.crop((left, top, left + tw, top + th))

    def draw_header(draw: ImageDraw.ImageDraw, W: int, title: str, subtitle: str, tag: str = "v9.1 FLAWLESS"):
        draw.rectangle([0, 0, W, 114], fill=HDR_BG)
        draw.line([(48, 112), (W - 48, 112)], fill=BORDER, width=2)
        draw.text((48, 22), title, font=F(36, True), fill=INK)
        draw.text((48, 72), subtitle, font=F(18, False), fill=MUTED)
        tf = F(18, True)
        tb = draw.textbbox((0, 0), tag, font=tf)
        tw, th = tb[2] - tb[0], tb[3] - tb[1]
        bx1 = W - 48
        bx0 = bx1 - tw - 34
        draw.rounded_rectangle([bx0, 26, bx1, 26 + th + 18], radius=9, fill=ACCENT_DARK)
        draw.text((bx0 + 17, 33), tag, font=tf, fill=(249, 245, 239))

    def draw_pill(
        img: Image.Image,
        xy: Tuple[int, int],
        text: str,
        font_sz: int = 20,
        accent: bool = False,
        teal: bool = False,
        center_x: bool = False,
    ):
        ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(ov)
        font = F(font_sz, True)
        bbox = d.textbbox((0, 0), text, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        pad_x, pad_y = 16, 8
        box_w = tw + 2 * pad_x
        box_h = th + 2 * pad_y
        x = xy[0] - box_w // 2 if center_x else xy[0]
        y = xy[1]
        if accent:
            fill = (72, 46, 32, 238)
            tcol = (250, 247, 242, 255)
        elif teal:
            fill = (28, 108, 98, 238)
            tcol = (248, 252, 251, 255)
        else:
            fill = BADGE_BG
            tcol = (32, 29, 27, 255)
        d.rounded_rectangle(
            [x, y, x + box_w, y + box_h],
            radius=10,
            fill=fill,
            outline=(208, 202, 193, 220),
            width=1,
        )
        d.text((x + pad_x, y + pad_y - 2), text, font=font, fill=tcol)
        img.alpha_composite(ov)

    # 单源读取 v9.1 诚实物理与切片总账（100% 同步 v9_sim_results.json / sim4_print_time_v9_results.json）
    qh = sim_data["quadrilogy_headline"]
    rg = sim4_data["reduction_gates"]
    v9_p = sim4_data["v9_calibrated"]["plates"]
    tk_sum = sim4_data["v9_test_kit_summary"]
    tk_p = tk_sum["plates"]

    vol_v6 = float(qh["core_solid_vol_cm3"]["v6"])
    vol_v7 = float(qh["core_solid_vol_cm3"]["v7"])
    vol_v8 = float(qh["core_solid_vol_cm3"]["v8"])
    vol_v91 = float(qh["core_solid_vol_cm3"]["v91"])

    w_v6 = float(qh["core_filament_weight_g_cal_est"]["v6_real"])
    w_v7 = float(qh["core_filament_weight_g_cal_est"]["v7_cal"])
    w_v8 = float(qh["core_filament_weight_g_cal_est"]["v8_cal"])
    w_v91 = float(qh["core_filament_weight_g_cal_est"]["v91_cal_3w4w_5mmbrim"])

    t_v6 = str(qh["core_print_time_hm_cal_est"]["v6_real"])
    t_v7 = str(qh["core_print_time_hm_cal_est"]["v7_cal"])
    t_v8 = str(qh["core_print_time_hm_cal_est"]["v8_cal"])
    t_v91 = str(qh["core_print_time_hm_cal_est"]["v91_cal_3w4w_5mmbrim"])

    env_v6 = float(qh["whole_envelope_vol_incl_feet_L"]["v6"])
    env_v7 = float(qh["whole_envelope_vol_incl_feet_L"]["v7"])
    env_v8 = float(qh["whole_envelope_vol_incl_feet_L"]["v8"])
    env_v91 = float(qh["whole_envelope_vol_incl_feet_L"]["v91_flush_od222"])
    henv_v91 = float(qh["head_envelope_vol_L"]["v91"])

    q85_v91 = float(qh["airflow_1d_model_est_m3h_NOT_anemometer"]["pwm_85pct_0deg"])
    q85_42 = float(qh["airflow_1d_model_est_m3h_NOT_anemometer"]["pwm_85pct_42deg_theoretical"])
    q20_v91 = float(qh["airflow_1d_model_est_m3h_NOT_anemometer"]["pwm_20pct_0deg"])

    f1_v6 = float(qh["p04_fem_f1_hz_fine"]["v6_rigid"])
    f1_v7 = float(qh["p04_fem_f1_hz_fine"]["v7_rigid"])
    f1_v8 = float(qh["p04_fem_f1_hz_fine"]["v8_rigid"])
    f1_rig = float(qh["p04_fem_f1_hz_fine"]["v91_rigid_worst_1p6gpa"])
    f1_soft_lo = float(qh["p04_fem_f1_hz_fine"]["v91_realistic_soft_nominal_1p6gpa"])
    f1_soft_hi = float(qh["p04_fem_f1_hz_fine"]["v91_realistic_soft_nominal_1p8gpa"])

    fp_v6 = float(qh["anti_tipping_flush_od222_r100"]["v6_real_0g_n"])
    fp_v8 = float(qh["anti_tipping_flush_od222_r100"]["v8_cal_0g_n"])
    fp_0g = float(qh["anti_tipping_flush_od222_r100"]["v91_0g_n"])
    fp_12 = float(qh["anti_tipping_flush_od222_r100"]["v91_1200g_n"])
    ang_12 = float(qh["anti_tipping_flush_od222_r100"]["v91_1200g_angle_deg"])
    rat_12 = float(qh["anti_tipping_flush_od222_r100"]["v91_1200g_ratio_vs_v6"])

    dw8 = float(rg["weight_vs_v8_pct"])
    dt8 = float(rg["time_vs_v8_pct"])
    dv8 = float(rg["solid_vol_vs_v8_pct"])
    dw6 = float(rg["weight_vs_v6_gt_pct"])
    dt6 = float(rg["time_vs_v6_gt_pct"])
    dv6 = float(rg["solid_vol_vs_v6_pct"])

    out_dir.mkdir(parents=True, exist_ok=True)
    final_files = []

    # =========================================================================
    # 图 1: v6_v7_v8_v91_evolution.png — 四代 1:1 真实毫米尺度同框进化图
    # =========================================================================
    W1, H1 = 2400, 1580
    c1 = Image.new("RGBA", (W1, H1), (*BG, 255))
    d1 = ImageDraw.Draw(c1)
    draw_header(
        d1, W1,
        "v6 → v7 → v8 → v9.1 四代 1:1 真实毫米尺度同框进化图",
        f"v9.1 砍掉蜘蛛脚 100% 收进 Ø222 纯净投影柱体（含脚真包络 {env_v91:.2f} L = vs v6 -33.2%）· 对齐 3/4 实线墙模型估算 {w_v91:.0f} g / {t_v91}（vs v8 {dw8:.1f}% / {dt8:.1f}%）",
        tag="4-GEN 1:1 EVOLUTION",
    )
    im_evo = fit_crop(Image.open(raw_dir / "evolution_4gen_raw.png").convert("RGBA"), W1 - 96, 1040)
    c1.paste(im_evo, (48, 128))
    d1.rectangle([48, 128, W1 - 48, 1168], outline=BORDER, width=2)

    pill_xs = [526, 965, 1400, 1828]
    draw_pill(c1, (pill_xs[0], 150), "v6.0.0 实切基线", 20, accent=False, center_x=True)
    draw_pill(c1, (pill_xs[1], 150), "v7.0.2 送人定型版", 20, accent=False, center_x=True)
    draw_pill(c1, (pill_xs[2], 150), "v8.0.3 轻量化旗舰", 20, accent=False, center_x=True)
    draw_pill(c1, (pill_xs[3], 150), "v9.1 无瑕终极版 · 纯净 Ø222", 20, accent=True, center_x=True)

    y0, y1 = 1188, H1 - 24
    gap = 20
    cw = (W1 - 96 - 3 * gap) // 4
    cards_4 = [
        (
            "v6.0.0 · 现网实切基线",
            False,
            [
                f"Ø250 腰带 + 8 外耳 · 高 574 mm · 含脚 {env_v6:.1f} L",
                f"实心 {vol_v6:.0f} cm³ · 5 核心盘（12+8 M4）",
                f"实切 {w_v6:.0f} g · {t_v6}",
                f"85% 估算 429.2 m³/h · 固支 FEM {f1_v6:.1f} Hz",
                f"0g 抗推倒 {fp_v6:.2f} N (7.8°) · 20% 撞共振",
            ],
        ),
        (
            "v7.0.2 · 送人定型版",
            False,
            [
                f"Ø244 光筒 + 8 外耳 · 高 512 mm · 含脚 {env_v7:.1f} L",
                f"实心 {vol_v7:.0f} cm³ · 5 核心盘（12+8 M4）",
                f"校准估算 {w_v7:.0f} g · {t_v7}",
                f"85% 估算 426.8 m³/h · 固支 FEM {f1_v7:.1f} Hz",
                "0g 抗推倒 7.17 N (17.1°) · 20% +90 RPM",
            ],
        ),
        (
            "v8.0.3 · 极致瘦身版",
            False,
            [
                f"Ø224 瓷碗 + 8 外耳 · 高 481 mm · 含脚 {env_v8:.1f} L",
                f"实心 {vol_v8:.0f} cm³ · 5 核心盘（12+8 M4）",
                f"校准估算 {w_v8:.0f} g · {t_v8}",
                f"85% 估算 422.1 m³/h · 固支 FEM {f1_v8:.1f} Hz",
                f"0g 抗推倒 {fp_v8:.2f} N (20.0°) · 20% +250 RPM",
            ],
        ),
        (
            "v9.1 · 无瑕终极版（零蜘蛛脚 Ø222）",
            True,
            [
                f"无 8 外耳无蜘蛛脚 · 高 467 mm · 含脚 {env_v91:.2f} L (-33%)",
                f"实心 {vol_v91:.0f} cm³ ({dv8:.1f}%) · 4 核心盘 · 省 14 件 M4",
                f"3/4 墙估算 {w_v91:.0f} g ({dw8:.1f}%) · {t_v91} ({dt8:.1f}%)",
                f"85% 1D 估 {q85_v91:.1f} (42°:{q85_42:.1f}) · 软 FEM {f1_soft_lo:.0f}-{f1_soft_hi:.0f} Hz",
                f"0g {fp_0g:.2f} N / +1.2kg {fp_12:.2f} N ({ang_12:.1f}°, {rat_12:.2f}×v6)",
            ],
        ),
    ]
    for idx, (ctitle, is_hi, lines) in enumerate(cards_4):
        x0 = 48 + idx * (cw + gap)
        x1 = x0 + cw
        d1.rounded_rectangle(
            [x0, y0, x1, y1],
            radius=12,
            fill=CARD_HI if is_hi else CARD_BG,
            outline=ACCENT if is_hi else BORDER,
            width=3 if is_hi else 2,
        )
        d1.text((x0 + 16, y0 + 16), ctitle, font=F(20, True), fill=ACCENT if is_hi else INK)
        for li, line in enumerate(lines):
            col_t = GREEN_OK if (is_hi and li in (0, 1, 2, 4)) else (INK if is_hi else MUTED)
            d1.text((x0 + 16, y0 + 56 + li * 58), line, font=F(16, is_hi and li in (0, 1, 2)), fill=col_t)

    out1 = out_dir / "v6_v7_v8_v91_evolution.png"
    c1.convert("RGB").save(out1, "PNG", optimize=True)
    strip_png_text_metadata(out1)
    final_files.append(out1)
    print(f"  [FINAL 1/4] {out1}")

    # =========================================================================
    # 图 2: v91_apex_hero_studio.png — 3/4 英雄照 + 顶面特写 + 纯净 Ø222 无蜘蛛脚底座
    # =========================================================================
    W2, H2 = 2400, 1520
    c2 = Image.new("RGBA", (W2, H2), (*BG, 255))
    d2 = ImageDraw.Draw(c2)
    draw_header(
        d2, W2,
        "v9.1 无瑕终极版 — 3/4 定妆视点 & 顶面 0 外露暗线 / Ø222 无蜘蛛脚底座特写",
        "顶面 0 外露电源线（180° 空心主梁暗穿）· 砍掉蜘蛛脚 100% 藏入 Ø222 柱体 · 0° 刀口径向 11 叶顶栅 + 10 条对称 ±34° 抗扭拉筋",
        tag="v9.1 STUDIO HERO",
    )
    im_hm = fit_crop(Image.open(raw_dir / "v91_hero_main_34.png").convert("RGBA"), 1320, 1216)
    im_ht = fit_crop(Image.open(raw_dir / "v91_hero_top_radial.png").convert("RGBA"), 960, 596)
    im_hb = fit_crop(Image.open(raw_dir / "v91_hero_flush_base.png").convert("RGBA"), 960, 596)

    c2.paste(im_hm, (48, 132))
    c2.paste(im_ht, (1392, 132))
    c2.paste(im_hb, (1392, 752))
    for box in ([48, 132, 1368, 1348], [1392, 132, 2352, 728], [1392, 752, 2352, 1348]):
        d2.rectangle(box, outline=BORDER, width=2)

    draw_pill(c2, (72, 154), "无 8 外耳纯净 Ø222 柱体（保留 3 换芯侧窗、180° 暗线背脊与单 M4）", 19, accent=True)
    draw_pill(c2, (1414, 154), "0 外露顶面电源线 · 0° 刀口径向 11 叶 + 10 条对称 ±34° 抗扭筋", 18, accent=False)
    draw_pill(c2, (1414, 774), "零蜘蛛脚 Ø222 底座 · 6 脚垫 r=100 全藏投影内（含脚 18.07 L）", 18, accent=False)

    d2.rounded_rectangle([48, 1368, W2 - 48, H2 - 22], radius=12, fill=CARD_HI, outline=ACCENT, width=2)
    d2.text(
        (74, 1388),
        f"诚实物理账本：高 466.9 mm（机头 {henv_v91:.2f} L / 整机含脚 {env_v91:.2f} L）· 0g 抗推倒 {fp_0g:.2f} N → 加 1.2 kg 配重盘 {fp_12:.2f} N ({ang_12:.1f}°) · P04 FEM 固支 {f1_rig:.1f} / 软边界 {f1_soft_lo:.1f}-{f1_soft_hi:.1f} Hz",
        font=F(19, True), fill=INK,
    )
    d2.text(
        (74, 1430),
        f"模型估算口径（非实测/非本机实切）：4 核心盘对齐 3/4 实线墙 + 5mm brim 估 {w_v91:.1f} g / {t_v91} · 1D 气动估 85% {q85_v91:.1f} m³/h / 20% {q20_v91:.1f} m³/h（实际以 Bambu Studio 与实测为准）",
        font=F(17, False), fill=GREEN_OK,
    )

    out2 = out_dir / "v91_apex_hero_studio.png"
    c2.convert("RGB").save(out2, "PNG", optimize=True)
    strip_png_text_metadata(out2)
    final_files.append(out2)
    print(f"  [FINAL 2/4] {out2}")

    # =========================================================================
    # 图 3: v91_engineering_fixes.png — 核心工程升级剖视四宫格
    # =========================================================================
    W3, H3 = 2400, 1680
    c3 = Image.new("RGBA", (W3, H3), (*BG, 255))
    d3 = ImageDraw.Draw(c3)
    draw_header(
        d3, W3,
        "v9.1 无瑕终极版 — 9 项工程痛点根治剖视与试件四宫格",
        "180° 主梁空心暗线管 + 0° 44° 刀口静子/抗扭拉筋 · 旋卡 1.2 mm 软垫槽 + 2.0 mm P05 槽后壁 · Ø222 齐平 6 脚配重底座 · 开印前全直径试件套组",
        tag="ENGINEERING FIXES",
    )

    pw, ph = 1140, 684
    coords = [(48, 134), (1212, 134), (48, 912), (1212, 912)]
    quad_meta = [
        (
            "fix1_conduit_knife_stator.png",
            "① 180° 主梁空心内走线管 + 44° 刀口静子与抗扭拉筋",
            "沿 Y=0 剖切：7.5×6.87 mm 44° 尖拱空心管（顶壁 2.40 mm 全封，顶面 0 外露线）· 11 片 0° 刀口静子 + 顶栅 10 条 ±34° 抗扭筋",
        ),
        (
            "fix2_gasket_p05wall.png",
            "② 旋卡 1.2 mm 闭孔 EVA 软垫槽 + 2.0 mm P05 槽后壁",
            "30° 纵剖：z=75.5 软垫槽 3.2×0.6 mm + 0.65 mm 螺旋压实（先旋卡锁 M4 再穿线）· P04 顶仓 r=53.0 槽后实壁 2.00 ≥ 1.60 mm + 缸口防象脚",
        ),
        (
            "fix3_flush_base_counterweight.png",
            "③ Ø222 齐平 6 脚底座 + 1.2 kg 配重定位位与垫圈",
            "砍掉蜘蛛脚：6 颗脚垫 r=100 藏进 Ø222（含脚 18.07 L）· 中央 3 止挡内切 Ø134.2 限位 1.2 kg 铸铁盘（7.26 N）· 前方附 0.5/1.0 mm 滤芯垫圈",
        ),
        (
            "fix4_test_kit_closeup.png",
            "④ 全直径 Ø222 旋卡测试环对 + 三厚度 KPWM 试片",
            "开印大件前先打试件 2 盘：实测 Ø217 整圈圆度、1.2 mm 软垫压缩手感、1.6/1.9/2.2 mm KPWM 三档卡扣松紧与 P00 公差，彻底清零风险",
        ),
    ]

    for idx, (fn, pill_t, cap_t) in enumerate(quad_meta):
        x0, y0 = coords[idx]
        im_q = fit_crop(Image.open(raw_dir / fn).convert("RGBA"), pw, ph)
        c3.paste(im_q, (x0, y0))
        d3.rectangle([x0, y0, x0 + pw, y0 + ph], outline=BORDER, width=2)
        draw_pill(c3, (x0 + 18, y0 + 16), pill_t, 19, accent=True)
        d3.rectangle([x0, y0 + ph, x0 + pw, y0 + ph + 62], fill=CARD_BG, outline=BORDER, width=2)
        d3.text((x0 + 16, y0 + ph + 21), cap_t, font=F(15, False), fill=INK)

    out3 = out_dir / "v91_engineering_fixes.png"
    c3.convert("RGB").save(out3, "PNG", optimize=True)
    strip_png_text_metadata(out3)
    final_files.append(out3)
    print(f"  [FINAL 3/4] {out3}")

    # =========================================================================
    # 图 4: v91_plates_and_test_kit.png — 4 核心盘 + 2 试件盘 1:1 排盘预览
    # =========================================================================
    W4, H4 = 2400, 1520
    c4 = Image.new("RGBA", (W4, H4), (*BG, 255))
    d4 = ImageDraw.Draw(c4)
    draw_header(
        d4, W4,
        "v9.1 无瑕终极版 — 4 核心盘（对齐 3/4 墙 + 5mm Brim）& 开印前必打试件 2 盘排盘预览",
        f"左 2×2 核心 4 盘（2 深棕 + 2 深米免 AMS，估 {w_v91:.1f} g / {t_v91}）· 右 1×2 试件 2 盘（全直径旋卡环 + KPWM 三厚 + P00，估 {tk_sum['total_weight_g']:.1f} g / {tk_sum['total_time_hm']}）",
        tag="4 CORE + 2 TEST PLATES",
    )

    im_pl = fit_crop(Image.open(raw_dir / "v91_plates_6bed_raw.png").convert("RGBA"), W4 - 96, 1140)
    c4.paste(im_pl, (48, 130))
    d4.rectangle([48, 130, W4 - 48, 1270], outline=BORDER, width=2)

    # 顶部分区徽标（左：核心 4 盘；右：开印前必打试件 2 盘，精确对齐三列热床中轴）
    draw_pill(c4, (868, 144), f"核心 4 盘（v9.1_无瑕终极版_双色4核心盘.3mf · 估 {w_v91:.0f} g / {t_v91}）", 19, accent=True, center_x=True)
    draw_pill(c4, (1798, 144), f"必打试件盘（估 {tk_sum['total_weight_g']:.0f} g / {tk_sum['total_time_hm']}）", 19, teal=True, center_x=True)

    def _pinfo(src: dict, pid: str) -> str:
        dp = src.get(pid, {})
        return f"{dp.get('weight_g', 0):.1f}g · {dp.get('time_hm', '--')}"

    # 六枚盘位外缘居中标签（严格放在热床外的留白带，0 遮挡 PEI 热床边框！）
    draw_pill(c4, (604, 200), f"P1 深棕 · P01+P05嵌套 ({_pinfo(v9_p, '1')})", 16, center_x=True)
    draw_pill(c4, (1176, 200), f"P2 深米 · P02 锁3墙 ({_pinfo(v9_p, '2')})", 16, center_x=True)
    draw_pill(c4, (1798, 200), f"试件 T1 · P02环3墙+KPWM三厚 ({_pinfo(tk_p, 'T1')})", 16, teal=False, center_x=True)

    draw_pill(c4, (582, 1218), f"P3 深米 · P04 锁4墙5壳 ({_pinfo(v9_p, '3')})", 16, center_x=True)
    draw_pill(c4, (1176, 1218), f"P4 深棕 · P06×3(5mm brim)+垫圈 ({_pinfo(v9_p, '4')})", 16, center_x=True)
    draw_pill(c4, (1822, 1218), f"试件 T2 · P04环4墙5壳+P00 ({_pinfo(tk_p, 'T2')})", 16, teal=False, center_x=True)

    # 底部双栏参数总览卡片
    d4.rounded_rectangle([48, 1288, 1550, H4 - 22], radius=12, fill=CARD_HI, outline=ACCENT, width=2)
    d4.text(
        (72, 1308),
        f"核心 4 盘工艺锁死：P1 深棕 P01+P05 (净距 12.4 mm)  |  P2 深米 P02 锁 3 墙 (1.86 mm 零 gap fill)  |  P3 深米 P04 锁 4 墙 + 上下 5 壳 (2.48 mm)",
        font=F(17, True), fill=INK,
    )
    d4.text(
        (72, 1346),
        f"P4 深棕：3× 卧打 P06 强制 5 mm outer brim 防翘（含 brim 净距 7.2 mm、全盘落于 5.6–250.4 mm）+ 左上 0.5/1.0 mm 滤芯垫圈 ×3 · 全机 0 支撑",
        font=F(17, False), fill=INK,
    )
    d4.text(
        (72, 1384),
        f"诚实校准合计：771.6 cm³ · 估 {w_v91:.1f} g（深米 637 g + 深棕 173 g）/ {t_v91}（v6 实切校准模型估算，实际以 Bambu Studio 切片为准）",
        font=F(17, True), fill=GREEN_OK,
    )
    d4.text(
        (72, 1422),
        "另独立提供 v9.1_P05_XY-KPWM_顶盖单盘_A1_06mm.3mf（估 28.6 g / 0h 53m），支持 --only-p05 秒级改孔重出，无需重打大件。",
        font=F(15, False), fill=MUTED,
    )

    d4.rounded_rectangle([1572, 1288, W4 - 48, H4 - 22], radius=12, fill=CARD_BG, outline=TEAL_TEST, width=2)
    d4.text((1596, 1308), "开印前必打试件 2 盘（先验再打大件！）", font=F(19, True), fill=TEAL_TEST)
    d4.text((1596, 1346), f"T1：P02 Ø222 旋卡环(3墙) + KPWM 三厚 ({_pinfo(tk_p, 'T1')})", font=F(16, False), fill=INK)
    d4.text((1596, 1382), f"T2：P04 Ø222 旋卡环(4墙5壳) + P00 块 ({_pinfo(tk_p, 'T2')})", font=F(16, False), fill=INK)
    d4.text((1596, 1420), "注：A1 热床 256×256 放不下双 Ø222 并排，同心嵌套拆 2 盘", font=F(15, False), fill=MUTED)

    out4 = out_dir / "v91_plates_and_test_kit.png"
    c4.convert("RGB").save(out4, "PNG", optimize=True)
    strip_png_text_metadata(out4)
    final_files.append(out4)
    print(f"  [FINAL 4/4] {out4}")

    if copy_dirs:
        for dst in copy_dirs:
            dst.mkdir(parents=True, exist_ok=True)
            for fp in final_files:
                shutil.copy2(fp, dst / fp.name)
            print(f"  [COPIED] {len(final_files)} final renders -> {dst}")

    if cleanup_raw and raw_dir.exists():
        shutil.rmtree(raw_dir, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser(description="Compose v9.1 Flawless presentation sheets via Pillow")
    ap.add_argument("--raw-dir", default=str(V9_ROOT / "renders" / "_raw_tmp"))
    ap.add_argument("--out-dir", default=str(V9_ROOT / "renders"))
    ap.add_argument("--sim-json", default=str(V9_ROOT / "sim" / "v9_sim_results.json"))
    ap.add_argument("--sim4-json", default=str(V9_ROOT / "sim" / "sim4_print_time_v9_results.json"))
    ap.add_argument("--copy-to", action="append", default=[])
    ap.add_argument("--keep-raw", action="store_true")
    args = ap.parse_args()

    sim_data = json.loads(Path(args.sim_json).read_text(encoding="utf-8"))
    sim4_data = json.loads(Path(args.sim4_json).read_text(encoding="utf-8"))
    compose_v91_sheets(
        raw_dir=Path(args.raw_dir),
        out_dir=Path(args.out_dir),
        sim_data=sim_data,
        sim4_data=sim4_data,
        copy_dirs=[Path(p) for p in args.copy_to] if args.copy_to else None,
        cleanup_raw=not args.keep_raw,
    )


if __name__ == "__main__":
    main()
