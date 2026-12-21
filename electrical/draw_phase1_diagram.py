#!/usr/bin/env python3
"""
Generate a crisp, high-resolution, zero-overlap color-coded wiring diagram for Phase 1 v5.2
(Zero-ESP32 manual 4-wire PWM knob + IEC 60127-2 T4A slow-blow fuse + 18AWG over-molded 5A DC5525 +
external 10A main rocker switch box / Mi smart plug + P04 front-flange GX16-2F or grommet +
two-piece P05a+P05b 70.4mm deep pod vertically fitting CNY-FA5-PRO + >=295 Pa procurement gate).

Saves: electrical/phase1_wiring_diagram.png
"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

OUT_PATH = Path(__file__).resolve().parent / "phase1_wiring_diagram.png"


def pick_cjk_font() -> str:
    from matplotlib import font_manager
    preferred = [
        "PingFang SC", "Hiragino Sans GB", "Heiti SC", "STHeiti",
        "Arial Unicode MS", "Songti SC", "Noto Sans CJK SC", "DejaVu Sans",
    ]
    avail = {f.name for f in font_manager.fontManager.ttflist}
    for name in preferred:
        if name in avail:
            return name
    return "DejaVu Sans"


def draw_box(ax, x, y, w, h, title, lines, facecolor, edgecolor,
             lw=1.8, title_fs=9.3, body_fs=7.6):
    box = FancyBboxPatch(
        (x, y), w, h,
        boxstyle="round,pad=0.007,rounding_size=0.013",
        facecolor=facecolor, edgecolor=edgecolor, linewidth=lw, zorder=3
    )
    ax.add_patch(box)
    hh = min(0.039, h * 0.24)
    hdr = FancyBboxPatch(
        (x, y + h - hh), w, hh,
        boxstyle="round,pad=0.007,rounding_size=0.013",
        facecolor=edgecolor, edgecolor=edgecolor, linewidth=0.5, zorder=4
    )
    ax.add_patch(hdr)
    ax.text(x + w / 2, y + h - hh / 2, title, ha="center", va="center",
            fontsize=title_fs, fontweight="bold", color="white", zorder=5)

    usable_h = h - hh - 0.018
    step = usable_h / max(len(lines), 1)
    top_y = y + h - hh - 0.012
    for idx, line in enumerate(lines):
        col = "#1A202C"
        weight = "normal"
        if line.startswith("[!]") or "严禁" in line or "绝不" in line or "禁UL" in line or "勿垫" in line or "关机等" in line:
            col = "#9B2C2C"
            weight = "bold"
        elif line.startswith("★"):
            col = "#1A365D"
            weight = "bold"
        ax.text(
            x + 0.009, top_y - idx * step, line,
            ha="left", va="top", fontsize=body_fs, fontweight=weight, color=col, zorder=5
        )


def draw_wire(ax, pts, color, lw=2.6, ls="-", label=None, label_pos=None,
              label_bg="white", label_fs=7.4, arrow=True):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls,
            solid_capstyle="round", solid_joinstyle="round", zorder=2)
    if arrow and len(pts) >= 2:
        ax.annotate(
            "", xy=pts[-1], xytext=pts[-2],
            arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, mutation_scale=12),
            zorder=2
        )
    if label and label_pos:
        ax.text(
            label_pos[0], label_pos[1], label,
            fontsize=label_fs, fontweight="bold", color=color,
            ha="center", va="center", zorder=6,
            bbox=dict(boxstyle="round,pad=0.20", facecolor=label_bg, edgecolor=color, lw=0.9, alpha=0.98)
        )


def main():
    font_name = pick_cjk_font()
    plt.rcParams["font.sans-serif"] = [font_name, "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, ax = plt.subplots(figsize=(19.5, 11.4), dpi=180)
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.0, 1.0)
    ax.axis("off")
    fig.patch.set_facecolor("#F7F9FC")

    # Title Banner
    ax.text(
        0.50, 0.969,
        "紧凑型米家紫芯净化器 v5.2 — 一期极简「纯旋钮零代码版」安全接线总图",
        ha="center", va="center", fontsize=16.5, fontweight="bold", color="#1A202C"
    )
    ax.text(
        0.50, 0.938,
        "0 焊接 · 0 刷机 · 强制 IEC 60127-2 T4A 慢断保险 + 18AWG一体5A DC5525 + 机外10A总开关盒 + 双件P05a/P05b(内深70.4mm)",
        ha="center", va="center", fontsize=9.8, color="#2D3748"
    )

    # Top Red Warning Strip
    ax.text(
        0.50, 0.899,
        "[!] 核心红线：① 严禁买 ¥3 拧螺丝 DC5525 & 禁买 UL 4A 保险（高温降额误熔），必用 18AWG一体5A母线 + IEC 60127-2 T4A！"
        "  ② 严禁靠旋钮只断调速板不断风机（PWM 悬空 3900RPM 暴走），开关机一律用机外 10A 总开关盒或米家插座！",
        ha="center", va="center", fontsize=8.3, fontweight="bold", color="#9B2C2C",
        bbox=dict(boxstyle="round,pad=0.31", facecolor="#FFF5F5", edgecolor="#E53E3E", lw=1.3),
        zorder=6
    )

    # Power zone frame
    power_zone = FancyBboxPatch(
        (0.015, 0.562), 0.970, 0.308,
        boxstyle="round,pad=0.007,rounding_size=0.015",
        facecolor="#FFFDF7", edgecolor="#DD6B20", linewidth=1.3, linestyle="--", zorder=1
    )
    ax.add_patch(power_zone)
    ax.text(
        0.025, 0.855,
        "主电源保护与总断链（220V AC → 航嘉24V5A → IEC T4A慢断 → 外置10A总开关盒 → P04外装GX16-2F/护圈 → WAGO → 风机+调速板同步通断）",
        fontsize=8.6, fontweight="bold", color="#C05621", zorder=2
    )

    # --- Upper Row Boxes (y = 0.588 .. 0.830) ---
    draw_box(
        ax, 0.024, 0.592, 0.132, 0.236,
        "① 220V + 智能插座",
        [
            "220V 墙插输入",
            "★推荐：米家智能插座",
            "  AC 侧彻底断总电",
            "  小爱一键睡前 15 分钟",
            "  倒计时自动关机 (0dBA)",
        ],
        "#EDF2F7", "#4A5568", body_fs=7.5
    )

    draw_box(
        ax, 0.198, 0.592, 0.156, 0.236,
        "② 航嘉 24V 5A 3C",
        [
            "桌面电源适配器 (~¥125)",
            "出线：DC5525 公头",
            "★必配：18AWG 一体注塑",
            "  全铜 5A DC5525 母头线",
            "  (现密斯 ¥3.33) 或 XT60",
            "[!] 严禁用 ¥3 拧螺丝头！",
        ],
        "#FFFBEB", "#B7791F", body_fs=7.4
    )

    draw_box(
        ax, 0.396, 0.592, 0.174, 0.236,
        "③ 外置保险+开关 & P04入口",
        [
            "1) IEC 60127-2 T4A 慢断",
            "   [!] 禁UL 4A(高温误熔)!",
            "2) 10A 船型总开关(外置线盒)",
            "   不在P04筒壁开方孔保气密!",
            "3) P04 外装法兰 GX16-2F",
            "   (2×M3×8) 或 Ø16 过线护圈",
        ],
        "#FFF5F5", "#C53030", lw=2.1, body_fs=7.3
    )

    draw_box(
        ax, 0.610, 0.592, 0.132, 0.236,
        "④ WAGO 221-413 ×2",
        [
            "进 P05a 下腔免焊分电：",
            "WAGO-1 (+24V 红 3孔)",
            "  进线→风机红 + 调速板+",
            "WAGO-2 (GND 黑 3孔)",
            "  进线→风机黑 + 调速板-",
            "主干全用 18AWG 硅胶线",
        ],
        "#FED7D7", "#9B2C2C", body_fs=7.3
    )

    draw_box(
        ax, 0.790, 0.584, 0.184, 0.250,
        "⑤ 创泽 FLH175P-DC24V A2",
        [
            "24V / 3.0A / 72W / 3900RPM",
            "红线 (+24V) ← WAGO-1",
            "黑/蓝 (GND) ← WAGO-2",
            "黄线 (PWM) ← 调速板输出",
            "白线 (FG) → 热缩管包死绝缘!",
            "  (一期不用，留待二期接34)",
            "[!] 4×M4×10+DIN125 Ø9平垫!",
            "  (备≥150mm 3mm球头扳手)",
        ],
        "#E9D8FD", "#6B46C1", body_fs=7.2
    )

    # --- Lower-Left Box: 5 Pre-Order Questions & v5.2 Fasteners ---
    draw_box(
        ax, 0.018, 0.098, 0.432, 0.436,
        "下单创泽风机必问 5 项硬参数 & v5.2 精确五金清单（截图留档！）",
        [
            "1. 【防错发+门禁】确认发 24V/3.0A/72W/3900RPM 四线版（非4.5A 108W!）",
            "   核实实测 P-Q 曲线过 v5.2 硬门槛：@500m³/h ≥ 295 Pa 且 ≤ 80 W！",
            "2. 【PWM 电平与上拉】支持 5V 还是 10V？黄线内部上拉几伏？",
            "   若为 0-10V/PWM，接 5V PWM 满占空比能否达到 100% 满速？",
            "3. 【PWM 频率】支持 1–25 kHz 还是仅支持 1–5 kHz？",
            "4. 【0% 与断线】PWM=0% (0V) 停转还是怠速？悬空是否 100% 满转？",
            "5. 【FG、重量与叶片】发 4 线颜色图；FG 电压与每转脉冲(2/3)？实重？7/9叶？",
            "★ v5.2 全机螺丝(42粒M3热熔)：4×M4×10+DIN125 Ø9平垫 · M3×14(14)",
            "   M3×10(12) · M3×8(15:一期用7-9) · M3×6(1:梅花旋钮顶丝)",
            "★ M6丝杆(M6×300×3)：Ø18大垫片仅装P01底座！P06顶部禁大垫片，",
            "   只用光滑无齿 DIN 6923 M6法兰螺母 + M6尼龙防松螺母！",
        ],
        "#FEFCBF", "#B7791F", lw=1.8, body_fs=7.3
    )

    # --- Lower-Middle Box: Speed Controller + P05a/P05b/P05c Fitment ---
    draw_box(
        ax, 0.466, 0.165, 0.258, 0.328,
        "⑥ 四线专用 PWM 调速旋钮（装双件 P05a+P05b）",
        [
            "• 首选：创泽原厂配套 24V 调速旋钮（电平频率直配）",
            "• 自配：CNY-FA5-PRO (¥9.7, 22kHz/5V) 或 10V 工业盒",
            "★ 一期不装 P10 时，CNY-FA5-PRO 竖挂在 v5.2 P05a",
            "  （净内深 70.4 mm）完全放得下且绝不撞底！",
            "★ 配 P05c_knob_knurled6（1×M3×6 顶丝+1 热熔螺母）",
            "[!] M7 短牙拧 P05b 1.8mm 轴壁勿垫厚垫片防吃牙不足!",
            "• 接线：DC+←WAGO-1 | DC-←WAGO-2 | PWM→风机黄线",
            "[!] 严禁买2进2出有刷调速器！关机必按③总开关或①插座!",
        ],
        "#EBF8FF", "#2B6CB0", lw=2.0, body_fs=7.2
    )

    # --- Lower-Right Box: Mechanical & Modal Safety ---
    draw_box(
        ax, 0.788, 0.098, 0.194, 0.436,
        "v5.2 本质安全与模态上限",
        [
            "• 底部防手指钢网 (必装!)",
            "  ¥3 Ø130mm 5mm孔Ø0.5丝304网",
            "  压入 P02 Ø131×3.2 止口",
            "  1.4mm压环+3×M3×8 (净缝1.8mm)",
            "  (备用: P02b 11辐条PETG护栅)",
            "• 双件电控仓 P05a + P05b",
            "  Ø124×76 (净内深 70.4 mm)",
            "★ P05b 顶盖推荐白色/本色",
            "  半透明 PETG (0.8mm均光壁)",
            "  4×M3×8 锁盖 + 4×M3×10 锁P04",
            "[!] 敲击实测 f1≥162.5Hz 前",
            "  勿超 85%(≤3315RPM)，避开",
            "  [590,980]/[1180,1760]共振",
            "[!] 关机等 15 秒再拧开机头!",
        ],
        "#F0FFF4", "#2F855A", lw=1.8, body_fs=7.1
    )

    # --- Clean Non-Overlapping Wires ---
    # 1 -> 2 (220V AC)
    draw_wire(ax, [(0.156, 0.710), (0.198, 0.710)], "#4A5568", lw=2.8,
              label="220V\nAC", label_pos=(0.177, 0.758), label_fs=7.0)

    # 2 -> 3 (+24V red & GND black)
    draw_wire(ax, [(0.354, 0.745), (0.396, 0.745)], "#C53030", lw=3.0,
              label="+24V\n(红)", label_pos=(0.375, 0.790), label_fs=6.9)
    draw_wire(ax, [(0.354, 0.655), (0.396, 0.655)], "#1A202C", lw=2.4, ls="--",
              label="GND\n(黑)", label_pos=(0.375, 0.610), label_fs=6.9)

    # 3 -> 4 (fused + switched +24V & GND)
    draw_wire(ax, [(0.570, 0.745), (0.610, 0.745)], "#C53030", lw=3.0,
              label="受控\n+24V", label_pos=(0.590, 0.790), label_fs=6.9)
    draw_wire(ax, [(0.570, 0.655), (0.610, 0.655)], "#1A202C", lw=2.4, ls="--",
              label="GND", label_pos=(0.590, 0.618), label_fs=6.9)

    # 4 -> 5 (Fan +24V & GND)
    draw_wire(ax, [(0.742, 0.748), (0.790, 0.748)], "#E53E3E", lw=3.0,
              label="风机\n红线", label_pos=(0.766, 0.792), label_fs=6.9)
    draw_wire(ax, [(0.742, 0.678), (0.790, 0.678)], "#1A202C", lw=2.4, ls="--",
              label="黑/蓝线", label_pos=(0.766, 0.714), label_fs=6.8)

    # 4 -> 6 (WAGO down to Speed Controller DC+ / DC-, staggered Y so both sit centered on own wires!)
    draw_wire(ax, [(0.642, 0.592), (0.642, 0.493)], "#E53E3E", lw=2.5,
              label="同步+24V", label_pos=(0.642, 0.548), label_fs=7.1)
    draw_wire(ax, [(0.698, 0.592), (0.698, 0.493)], "#1A202C", lw=2.2, ls="--",
              label="同步GND", label_pos=(0.698, 0.517), label_fs=7.0)

    # 6 -> 5 (Speed Controller PWM -> Fan Yellow, wide open corridor x=0.724..0.788!)
    draw_wire(ax, [(0.724, 0.350), (0.758, 0.350), (0.758, 0.618), (0.790, 0.618)],
              "#2B6CB0", lw=2.8,
              label="PWM 信号\n→ 风机黄线", label_pos=(0.756, 0.448), label_bg="#EBF8FF", label_fs=7.1)

    # Footer banner
    ax.text(
        0.50, 0.036,
        "首次通电 4 步验收：① 万用表核对 DC5525 极性与 0 短路  →  ② 外置总开关 OFF 插电全无电，开总开关平稳起转  →  "
        "③ 关总开关瞬间全机断电零暴走  →  ④ 核实 4×M4×10+Ø9平垫、P06顶部无大垫片 & Ø130 钢网锁紧后再开吹",
        ha="center", va="center", fontsize=8.4, fontweight="bold", color="#1A365D",
        bbox=dict(boxstyle="round,pad=0.31", facecolor="#EBF8FF", edgecolor="#63B3ED", lw=1.1),
        zorder=6
    )

    fig.tight_layout(pad=0.25)
    fig.savefig(OUT_PATH, dpi=180)
    plt.close(fig)
    print(f"Saved Phase 1 v5.2 wiring diagram -> {OUT_PATH}")


if __name__ == "__main__":
    main()
