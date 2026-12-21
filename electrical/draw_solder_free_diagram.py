#!/usr/bin/env python3
"""
Generate a crisp, zero-overlap color-coded wiring diagram for Phase 2 v5.2
(4 Taobao solder-free modules + ESP32-WROVER-IE + Huntkey 24V 5A 3C + 18AWG DC5525 +
P04 front-flange GX16-2F + IEC 60127-2 T4A slow-blow fuse + SMBJ28A TVS + 470uF/50V main bus cap +
SB360/SR360/SS36 60V/3A Schottky (ZERO 40V 1N5822!) + >=1.5A 60V buck (LM2596HVS-5.0 fixed 5V / TPS54260) +
5V + 2N7002 low-side interlock PRIMARY scheme (ZERO 1N5819!) + Zhisheng INA226 R010 Blue INPUT+ -> Green OUT+
with Blue INPUT- & Green OUT- FLOATING (ONLY 5-pin GND to WAGO-D!) + Fan SB360/SS36 freewheeling +
2N7002 open-drain PWM / 6N137 5.00V VCC_OUT + WAGO-D1/D2 exact 7 ports + WS2812B 1N4007 + 1k bleeder <=4.35V +
EC11 15mm shaft + two-piece P05a+P05b translucent white lid + >=295 Pa gate).

Saves: electrical/solder_free_wiring_diagram.png
"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

OUT_PATH = Path(__file__).resolve().parent / "solder_free_wiring_diagram.png"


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
             lw=1.8, title_fs=8.6, body_fs=7.0):
    box = FancyBboxPatch(
        (x, y), w, h,
        boxstyle="round,pad=0.005,rounding_size=0.011",
        facecolor=facecolor, edgecolor=edgecolor, linewidth=lw, zorder=3
    )
    ax.add_patch(box)
    hh = min(0.031, h * 0.24)
    hdr = FancyBboxPatch(
        (x, y + h - hh), w, hh,
        boxstyle="round,pad=0.005,rounding_size=0.011",
        facecolor=edgecolor, edgecolor=edgecolor, linewidth=0.5, zorder=4
    )
    ax.add_patch(hdr)
    ax.text(x + w / 2, y + h - hh / 2, title, ha="center", va="center",
            fontsize=title_fs, fontweight="bold", color="white", zorder=5)

    usable_h = h - hh - 0.014
    step = usable_h / max(len(lines), 1)
    top_y = y + h - hh - 0.009
    for idx, line in enumerate(lines):
        col = "#1A202C"
        weight = "normal"
        if line.startswith("[!]") or "严禁" in line or "禁接" in line or "∞Ω" in line or "禁把" in line or "彻底悬空" in line or "禁UL" in line:
            col = "#9B2C2C"
            weight = "bold"
        elif line.startswith("★"):
            col = "#1A365D"
            weight = "bold"
        ax.text(
            x + 0.007, top_y - idx * step, line,
            ha="left", va="top", fontsize=body_fs, fontweight=weight, color=col, zorder=5
        )


def draw_wire(ax, pts, color, lw=2.3, ls="-", label=None, label_pos=None,
              label_bg="white", label_fs=6.8, arrow=True):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls,
            solid_capstyle="round", solid_joinstyle="round", zorder=2)
    if arrow and len(pts) >= 2:
        ax.annotate(
            "", xy=pts[-1], xytext=pts[-2],
            arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, mutation_scale=10.5),
            zorder=2
        )
    if label and label_pos:
        ax.text(
            label_pos[0], label_pos[1], label,
            fontsize=label_fs, fontweight="bold", color=color,
            ha="center", va="center", zorder=6,
            bbox=dict(boxstyle="round,pad=0.16", facecolor=label_bg, edgecolor=color, lw=0.85, alpha=0.98)
        )


def main():
    font_name = pick_cjk_font()
    plt.rcParams["font.sans-serif"] = [font_name, "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, ax = plt.subplots(figsize=(22.0, 13.5), dpi=180)
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.0, 1.0)
    ax.axis("off")
    fig.patch.set_facecolor("#F7F9FC")

    # Title Banner
    ax.text(
        0.50, 0.977,
        "紧凑型米家紫芯净化器 v5.2 — 路径 2 免焊 4 模块实操接线总图（全60V安全链 + 5V+2N7002低侧互锁主方案）",
        ha="center", va="center", fontsize=15.8, fontweight="bold", color="#1A202C"
    )
    ax.text(
        0.50, 0.951,
        "航嘉24V5A + IEC T4A慢断 + 470µF/50V+TVS + SB360/SS36(60V) + ≥1.5A 60V降压 + 创泽FLH175P-A2(≥295Pa/≤3350RPM) + 双件P05a/P05b",
        ha="center", va="center", fontsize=9.4, color="#4A5568"
    )

    # Two Side-by-Side Critical Red Warning Strips (y = 0.918)
    ax.text(
        0.258, 0.918,
        "[!] INA226红板铁律：蓝INPUT+进、绿OUT+出！蓝INPUT-与绿OUT-彻底悬空不接线，只接5针排针GND→WAGO-D(防烧0805 0Ω电阻)！",
        ha="center", va="center", fontsize=7.6, fontweight="bold", color="#9B2C2C",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FFF5F5", edgecolor="#E53E3E", lw=1.2), zorder=6
    )
    ax.text(
        0.752, 0.918,
        "[!] 全线60V & USB铁律：① 彻底清零40V 1N5822，全换60V SB360/SS36！② 插USB烧录前必先拔24V或断WAGO-C(+5V)防倒灌！",
        ha="center", va="center", fontsize=7.6, fontweight="bold", color="#9B2C2C",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FFF5F5", edgecolor="#E53E3E", lw=1.2), zorder=6
    )

    # --- Zone Frames (wide corridor y=0.436..0.480 between Zone 1 and Zone 2!) ---
    lower_zone = FancyBboxPatch(
        (0.172, 0.484), 0.816, 0.406,
        boxstyle="round,pad=0.005,rounding_size=0.014",
        facecolor="#FFF8F8", edgecolor="#E53E3E", linewidth=1.3, linestyle="--", zorder=1
    )
    ax.add_patch(lower_zone)
    ax.text(
        0.182, 0.878,
        "P05a 下层：24V 强电与全 60V 瞬态保护区（P10 托盘下方，全用 18AWG + SMBJ28A + 470µF/50V + SB360/SS36）",
        fontsize=8.6, fontweight="bold", color="#C53030", zorder=2
    )

    upper_zone = FancyBboxPatch(
        (0.172, 0.062), 0.816, 0.372,
        boxstyle="round,pad=0.005,rounding_size=0.014",
        facecolor="#F0F8FF", edgecolor="#2B6CB0", linewidth=1.3, linestyle="--", zorder=1
    )
    ax.add_patch(upper_zone)
    ax.text(
        0.182, 0.422,
        "P05a+P05b 上层：3.3V / 5V 弱电控制区（双件分体 Ø124×76mm 开放直落 P10 Ø116mm；P05b 顶盖推荐白色/本色半透明 PETG）",
        fontsize=8.5, fontweight="bold", color="#2B6CB0", zorder=2
    )

    # === Left Column: External PSU, GX16-2F, Interlock Switch ===
    draw_box(
        ax, 0.012, 0.724, 0.136, 0.156,
        "航嘉 24V 5A 3C",
        [
            "桌面电源适配器 (~¥125)",
            "18AWG 一体注塑 5A DC5525",
            "  母头线 (现密斯 ¥3.33)",
            "带电线端必用 GX16-2 母头!",
            "[!] 严禁带电热插拔!",
        ],
        "#FFFBEB", "#B7791F", body_fs=6.9
    )

    draw_box(
        ax, 0.012, 0.506, 0.136, 0.172,
        "P04外装GX16-2F+T4A",
        [
            "外装双孔法兰 GX16-2F",
            "  (2×M3×8 + 24.5mm后腔)",
            "Pin1(+24V) → IEC 60127-2",
            "  T4A 慢断 [!] 禁UL 4A!",
            "Pin2(GND) → 18AWG 黑线",
            "经后侧空心辐条入P05a下层",
        ],
        "#EDF2F7", "#4A5568", body_fs=6.8
    )

    draw_box(
        ax, 0.012, 0.076, 0.136, 0.318,
        "KW11-3Z + 2N7002 互锁",
        [
            "★v5.2 唯一主方案(弃1N5819!)",
            "KW11-3Z 装 P08 (压滤芯r=96)",
            "COM 接 WAGO-D 逻辑总地",
            "NO 节点 (NODE_SW) 接：",
            " • 互锁 2N7002 Source (S)!",
            "   [D←TRIG- | G←220Ω←GPIO23]",
            " • 4.7kΩ 上拉至 ESP32 3.3V",
            " • 4.7kΩ 串阻 → GPIO35",
            "   (GPIO35 对地并 10nF)",
            "★ 5V满额驱动, 零高温漏电!",
            "★ 抬机头 = 硬件秒断 24V!",
        ],
        "#FEFCBF", "#B7791F", lw=2.0, body_fs=6.8
    )

    # === Zone 1 Upper Row (y = 0.680 .. 0.855) ===
    draw_box(
        ax, 0.184, 0.680, 0.150, 0.175,
        "WAGO-A/B + TVS + 470µF",
        [
            "WAGO-A (+24V 红 5孔)",
            "  → 降压前级 & P-MOS DC+",
            "WAGO-B (GND_MAIN 黑 5孔)",
            "  → 共地 / 风机黑线直回!",
            "★ 跨接 SMBJ28A TVS (<45.4V)",
            "★ 补并 470µF/50V 主母线电容",
            "  双级吸峰死护 40V INA226!",
        ],
        "#FED7D7", "#C53030", body_fs=6.8
    )

    draw_box(
        ax, 0.372, 0.680, 0.168, 0.175,
        "② 进兴 10A 隔离高边 P-MOS",
        [
            "[!] 验收第1条：断电表测",
            "  TRIG- 对 DC- 必为 ∞Ω开路!",
            "DC+ / DC- 接 WAGO-A / B",
            "VOUT+ → INA226 蓝 INPUT+",
            "★ TRIG+ ← 5.00V (WAGO-C)!",
            "★ TRIG- → 互锁 2N7002 D",
            "  (S→KW11 NO; 5V饱和驱动!)",
        ],
        "#FEEBC8", "#C05621", lw=2.0, body_fs=6.8
    )

    draw_box(
        ax, 0.578, 0.680, 0.178, 0.175,
        "③ 智胜 INA226 (R010红板)",
        [
            "★ R010 跨接 蓝INPUT+ 与 绿OUT+!",
            " • 蓝 INPUT+ ← P-MOS VOUT+",
            " • 绿 OUT+ → 风机红线 (+24V)",
            "[!] 蓝INPUT-与绿OUT-彻底悬空!",
            "  (防3A电流烧断0805 0Ω电阻!)",
            "5针排针: VCC(3.3V)/SDA/SCL",
            "★ 只接 5针排针 GND → WAGO-D!",
        ],
        "#FED7E2", "#B83280", lw=2.1, body_fs=6.8
    )
    # Mini color-coded terminal badges right above INA226 box
    ax.add_patch(FancyBboxPatch((0.584, 0.862), 0.074, 0.015, boxstyle="round,pad=0.002,rounding_size=0.004",
                                facecolor="#3182CE", edgecolor="#1A365D", lw=0.7, zorder=7))
    ax.text(0.621, 0.8695, "蓝 INPUT+ (进)", ha="center", va="center", fontsize=6.3, fontweight="bold", color="white", zorder=8)
    ax.add_patch(FancyBboxPatch((0.674, 0.862), 0.076, 0.015, boxstyle="round,pad=0.002,rounding_size=0.004",
                                facecolor="#38A169", edgecolor="#22543D", lw=0.7, zorder=7))
    ax.text(0.712, 0.8695, "绿 OUT+ (出)", ha="center", va="center", fontsize=6.3, fontweight="bold", color="white", zorder=8)

    draw_box(
        ax, 0.796, 0.660, 0.180, 0.200,
        "创泽 FLH175P-DC24V A2",
        [
            "24V/3.0A/72W (≥295Pa@500)",
            "红线 (+24V) ← 绿 OUT+",
            "黑/蓝 (GND) ← 直回 WAGO-B",
            "★ 反并 SB360/SR360/SS36 续流",
            "  (60V/3A! 彻底弃40V 1N5822!)",
            "黄线 (PWM) ← 2N7002 D / 6N137",
            "白线 (FG) → 上拉串阻进 34",
            "[!] 4×M4×10+DIN125 Ø9平垫!",
        ],
        "#E9D8FD", "#6B46C1", lw=1.9, body_fs=6.8
    )

    # === Zone 1 Lower Row (y = 0.498 .. 0.626), WIDE gap x=0.376..0.460 for TRIG- & TRIG+/GPIO23! ===
    draw_box(
        ax, 0.184, 0.498, 0.192, 0.128,
        "① ≥1.5A 60V 降压 (前加60V防跌落)",
        [
            "★ WAGO-A→SB360/SS36(60V)→VIN+",
            "★ VIN+/VIN- 并 220µF/50V 储能",
            "★ 首选 LM2596HVS-5.0(固定5V/3A)",
            "  或 TPS54260(2A) [XL7015仅0.8A",
            "  无PMS可用/胶封,加PMS必换≥1.5A!]",
        ],
        "#C6F6D5", "#2F855A", lw=1.9, body_fs=6.6
    )

    draw_box(
        ax, 0.462, 0.498, 0.194, 0.128,
        "WAGO-C (+5V) & D1+D2 (7孔净地)",
        [
            "WAGO-C (+5.00V)：ESP32 5V +",
            "  P-MOS TRIG+ + 1N4007→灯环",
            "★ D1+D2 级联 = 精确 7 个净地孔!",
            "  (含 INA226 唯一排针 GND; 加",
            "  PMS时滤波地与ESP32共孔或+413)",
        ],
        "#E6FFFA", "#2C7A7B", lw=1.8, body_fs=6.6
    )

    # === Zone 2 Boxes (y = 0.075 .. 0.402), leaving x=0.938..0.985 dedicated right highway for FG! ===
    draw_box(
        ax, 0.184, 0.280, 0.160, 0.122,
        "2.4GHz SMA 外置天线",
        [
            "WROVER-IE 无板载天线!",
            "★ 首选：IPEX→SMA 棒状天线",
            "  装 P05a 正面 Ø6.6mm 孔",
            "  (远离灯环/电机防失谐!)",
            "备选：FPC 贴侧壁距金属≥15mm",
        ],
        "#FAF089", "#B7791F", body_fs=6.8
    )

    draw_box(
        ax, 0.184, 0.075, 0.160, 0.148,
        "EC11(15mm轴) + WS2812B",
        [
            "★ EC11 必买 15mm 轴(禁20mm!)",
            "  GPIO32/33/27 全开内部pullup!",
            "WS2812B 12灯环 (OD37 装P05b):",
            "★ 5V 串 1N4007 + 并 1kΩ 泄放!",
            "  (全态 V_DD≤4.35V 稳过3.3V)",
            "  GPIO26 → 330Ω → DIN (≤20%亮)",
        ],
        "#E6FFFA", "#319795", body_fs=6.7
    )

    draw_box(
        ax, 0.394, 0.076, 0.256, 0.326,
        "ESP32-WROVER-IE (v5.2 12路信号 0冲突)",
        [
            "5V/VIN ← WAGO-C (+5.00V) | GND ← WAGO-D",
            "[!] 插 USB 烧录前必须先拔 24V / 断 WAGO-C!",
            "GPIO23(+10k↓) → 220Ω → 互锁 2N7002 G (D←TRIG-,S→KW11)",
            "GPIO35 ← 4.7kΩ(+10nF) ← KW11 NO(+4.7k上拉3.3V)",
            "GPIO25 → PWM 2N7002(推荐) 或 6N137(5V VCC_OUT)",
            "GPIO34 ← 4.7kΩ ← [白线FG + 10kΩ上拉3.3V节点]",
            "GPIO21 / 22 <-> INA226 SDA / SCL (0x40, 1s轮询)",
            "GPIO32 / 33 / 27 ← EC11 (全开 pullup: true)",
            "GPIO26 → 330Ω → WS2812B DIN (1N4007+1kΩ≤4.35V)",
            "GPIO18 / 19 <-> 可选 PMS5003 (严禁动 16/17 PSRAM!)",
            "★ 穿带30%/s · >3500瞬回-6%/200ms · 第2晚预设清零",
        ],
        "#BEE3F8", "#2B6CB0", lw=2.1, body_fs=6.7
    )

    draw_box(
        ax, 0.700, 0.238, 0.236, 0.164,
        "④ 25kHz PWM 驱动（先测黄线 V_open!）",
        [
            "★ 方案 B (推荐,零倒灌)：单管 2N7002 开漏",
            "  通吃 3.3/5/10V! GPIO25(+10k)→220Ω→G",
            "  S→GND，D→风机黄线 (无上拉补 4.7kΩ)",
            "  (与低侧互锁管同型号，全机共买 2 颗 2N7002)",
            "• 方案 A (仅 V_open≤5.5V)：厚德 6N137 光耦",
            "[!] 输出 VCC_OUT 必接 5.00V(WAGO-C)+GND_OUT!",
        ],
        "#EBF4FF", "#3182CE", lw=1.9, body_fs=6.7
    )

    draw_box(
        ax, 0.700, 0.076, 0.236, 0.132,
        "FG 测速保护 + 可选 PMS5003",
        [
            "★ 顺序：白线FG → [10k上拉3.3V] → 4.7kΩ → GPIO34",
            "[!] 禁把 10kΩ 接在 GPIO34 侧（分压 1.25V 丢脉冲!）",
            "[!] 上24V 手转叶轮 1 整圈测峰值 ≤3.3V（>3.3V分压）",
            "可选 PMS5003：GPIO18/19 (加装必配 ≥1.5A 60V降压!)",
        ],
        "#EDF2F7", "#4A5568", body_fs=6.7
    )

    # === ALL WIRES IN DEDICATED NON-OVERLAPPING CORRIDORS ===
    # 1. PSU -> GX16-2F -> WAGO-A/B
    draw_wire(ax, [(0.080, 0.724), (0.080, 0.678)], "#C53030", lw=2.8,
              label="24V 5A", label_pos=(0.080, 0.701), label_fs=6.9)
    draw_wire(ax, [(0.148, 0.592), (0.160, 0.592), (0.160, 0.768), (0.184, 0.768)], "#C53030", lw=2.8,
              label="IEC T4A\n18AWG", label_pos=(0.155, 0.692), label_fs=5.8)

    # 2. High-current +24V chain: WAGO-A -> P-MOS -> INA226 (Blue INPUT+) -> Fan (Green OUT+)
    draw_wire(ax, [(0.334, 0.780), (0.372, 0.780)], "#E53E3E", lw=3.0,
              label="+24V", label_pos=(0.353, 0.818), label_fs=6.7)
    draw_wire(ax, [(0.540, 0.780), (0.578, 0.780)], "#DD6B20", lw=3.0,
              label="VOUT+", label_pos=(0.559, 0.818), label_fs=6.5)
    draw_wire(ax, [(0.756, 0.780), (0.796, 0.780)], "#C53030", lw=3.0,
              label="绿OUT+\n红线", label_pos=(0.776, 0.822), label_fs=6.1)

    # 3. 24V GND_MAIN bus (y=0.654 corridor cleanly between Upper & Lower rows of Zone 1!)
    draw_wire(ax, [(0.334, 0.696), (0.353, 0.696), (0.353, 0.654), (0.778, 0.654), (0.778, 0.716), (0.796, 0.716)],
              "#1A202C", lw=2.1, ls="--",
              label="18AWG GND_MAIN 直回风机黑线(绕开INA226 INPUT-/OUT-!)",
              label_pos=(0.642, 0.654), label_fs=6.5)

    # 4. WAGO-A -> Buck (SB360/SS36 + 220uF)
    draw_wire(ax, [(0.260, 0.680), (0.260, 0.626)], "#C53030", lw=2.4,
              label="SB360+220µF", label_pos=(0.260, 0.654), label_fs=6.6)

    # 5. Buck -> WAGO-C/D (+5.00V)
    draw_wire(ax, [(0.376, 0.562), (0.462, 0.562)], "#2F855A", lw=2.6,
              label="5.00V\n≥1.5A", label_pos=(0.419, 0.594), label_bg="#F0FFF4", label_fs=6.5)

    # 6. P-MOS TRIG- -> 2N7002 (D->S) -> KW11-3Z NO (hugged at x=0.390 & y=0.458 corridor!)
    draw_wire(ax, [(0.390, 0.680), (0.390, 0.458), (0.160, 0.458), (0.160, 0.315), (0.148, 0.315)],
              "#B7791F", lw=2.3, ls="-.",
              label="TRIG- → 互锁2N7002(D→S) → KW11 NO (5V低侧互锁,弃1N5819!)",
              label_pos=(0.270, 0.458), label_bg="#FFFFF0", label_fs=6.5)

    # 7. KW11-3Z NO -> ESP32 GPIO35 & GPIO23 -> 2N7002 G (routed cleanly through y=0.252 corridor!)
    draw_wire(ax, [(0.148, 0.252), (0.394, 0.252)], "#B7791F", lw=2.2,
              label="GPIO35←4.7k+10nF\nGPIO23(+10k↓)→220Ω→2N7002 G",
              label_pos=(0.271, 0.252), label_bg="#FFFFF0", label_fs=6.0)

    # 8. WAGO-C (+5.00V) -> P-MOS TRIG+ (vertical UP from WAGO-C top x=0.478 to P-MOS bottom!)
    draw_wire(ax, [(0.478, 0.626), (0.478, 0.680)], "#2F855A", lw=2.4,
              label="5V→TRIG+", label_pos=(0.456, 0.654), label_bg="#F0FFF4", label_fs=6.4)

    # 9. WAGO-C (+5V) & D1+D2 -> ESP32 5V / GND (vertical at x=0.540)
    draw_wire(ax, [(0.540, 0.498), (0.540, 0.402)], "#2F855A", lw=2.5,
              label="+5.00V & GND(7孔)", label_pos=(0.540, 0.458), label_bg="#F0FFF4", label_fs=6.7)

    # 10. INA226 I2C & ONLY 5-pin GND -> ESP32 GPIO21/22 + WAGO-D (routed cleanly at x=0.706 -> y=0.458 -> x=0.625!)
    draw_wire(ax, [(0.706, 0.680), (0.706, 0.458), (0.625, 0.458), (0.625, 0.402)], "#B83280", lw=2.1,
              label="I2C(21/22)\n+唯一排针GND", label_pos=(0.706, 0.588), label_bg="#FFF5F7", label_fs=6.4)

    # 11. WAGO-C (+5.00V) -> 6N137 VCC_OUT (optional Scheme A, clean L-path at y=0.520 -> x=0.790 -> Box 4!)
    draw_wire(ax, [(0.656, 0.520), (0.790, 0.520), (0.790, 0.402)], "#2F855A", lw=2.0, ls="-.",
              label="方案A 6N137 接5V VCC_OUT", label_pos=(0.790, 0.458), label_bg="#F0FFF4", label_fs=6.5)

    # 12. ESP32 GPIO25 -> PWM Driver -> Fan Yellow Wire
    draw_wire(ax, [(0.650, 0.320), (0.700, 0.320)], "#3182CE", lw=2.3,
              label="GPIO25", label_pos=(0.675, 0.352), label_bg="#EBF8FF", label_fs=6.7)
    draw_wire(ax, [(0.875, 0.402), (0.875, 0.660)], "#3182CE", lw=2.6,
              label="25kHz PWM\n(接风机黄线)", label_pos=(0.875, 0.545), label_bg="#EBF8FF", label_fs=6.8)

    # 13. Fan White Wire (FG) -> dedicated right highway x=0.962 -> FG Protect -> ESP32 GPIO34
    draw_wire(ax, [(0.962, 0.660), (0.962, 0.142), (0.936, 0.142)], "#4A5568", lw=2.1, ls="--",
              label="FG 白线", label_pos=(0.962, 0.458), label_bg="#EDF2F7", label_fs=6.6)
    draw_wire(ax, [(0.700, 0.142), (0.650, 0.142)], "#4A5568", lw=2.1,
              label="GPIO34", label_pos=(0.675, 0.174), label_bg="#EDF2F7", label_fs=6.7)

    # 14. Antenna & EC11/WS2812B -> ESP32
    draw_wire(ax, [(0.344, 0.338), (0.394, 0.338)], "#B7791F", lw=2.2,
              label="IPEX", label_pos=(0.369, 0.368), label_bg="#FFFFF0", label_fs=6.7)
    draw_wire(ax, [(0.344, 0.152), (0.394, 0.152)], "#319795", lw=2.1,
              label="32/33/27\n26(330Ω)", label_pos=(0.369, 0.112), label_bg="#E6FFFA", label_fs=6.4)

    # Footer Verification Banner
    ax.text(
        0.50, 0.025,
        "上电前 5 步铁律：① 表测 P-MOS TRIG-对DC-=∞Ω & INA226 蓝INPUT+与绿OUT+≈0.01Ω(悬空INPUT-/OUT-)  →  ② 空载验降压=5.00V & 灯环≤4.35V  →  "
        "③ 拔24V再插USB烧录  →  ④ 手慢转叶轮1圈测FG≤3.3V  →  ⑤ 验5V+2N7002抬盖秒断 & 3350RPM限速",
        ha="center", va="center", fontsize=8.2, fontweight="bold", color="#9B2C2C",
        bbox=dict(boxstyle="round,pad=0.29", facecolor="#FFF5F5", edgecolor="#FEB2B2", lw=1.1), zorder=6
    )

    fig.tight_layout(pad=0.22)
    fig.savefig(OUT_PATH, dpi=180)
    plt.close(fig)
    print(f"Saved solder-free v5.2 wiring diagram -> {OUT_PATH}")


if __name__ == "__main__":
    main()
