#!/usr/bin/env python3
"""
Generate a crisp, high-resolution, zero-overlap color-coded wiring diagram for Phase 1 v6.0.0
(5-parcel minimalist distributable build: AC smart plug/switched 3C strip -> Huntkey 24V 5A 3C ->
0.75 mm^2 over-molded 5A DC5525 pigtail pressed into P04 upward S-bend spoke channel ->
5-wire screw-terminal hookup on CNY-FA5-PRO or Chuangze OEM knob -> FLH175P-DC24V A2,
with 85% mechanical breakaway stop, 19-51% dial avoid zone, and >=320 Pa @ 480 m3/h gate).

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
    hh = min(0.040, h * 0.24)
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
        if line.startswith("[!]") or "不要" in line or "禁止" in line or "等待 15 秒" in line:
            col = "#9B2C2C"
            weight = "bold"
        elif line.startswith("*"):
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

    fig, ax = plt.subplots(figsize=(19.5, 11.2), dpi=180)
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.0, 1.0)
    ax.axis("off")
    fig.patch.set_facecolor("#F7F9FC")

    # Title Banner
    ax.text(
        0.50, 0.968,
        "紧凑型米家紫芯净化器 v6.0.0 — 一期极简「5 线直连免焊版」接线总图",
        ha="center", va="center", fontsize=16.5, fontweight="bold", color="#1A202C"
    )
    ax.text(
        0.50, 0.937,
        "5 个包裹 · 0 焊接 · 0 热熔螺母 · 1 种 M4x16 螺丝 · 1 把 PH2x150 螺丝刀 · P04 顶面 S 弯压线槽直入 P05 旋扣顶盖",
        ha="center", va="center", fontsize=9.8, color="#2D3748"
    )

    # Top Warning Strip
    ax.text(
        0.50, 0.898,
        "[!] 安全核验要点: (1) 先测 DC5525 红+24V/黑0V 极性, 再单给调速板通电拧到 20%, 万用表确认 MOTOR+/- 为恒定 24V (若为斩波禁止接风机)  "
        "(2) 开关机统一用 AC 侧插座/插排, 勿靠旋钮咔哒关机防 PWM 悬空满转  (3) 线径 >=0.75mm² 且电源需 3C 认证",
        ha="center", va="center", fontsize=8.3, fontweight="bold", color="#9B2C2C",
        bbox=dict(boxstyle="round,pad=0.31", facecolor="#FFF5F5", edgecolor="#E53E3E", lw=1.3),
        zorder=6
    )

    # Power & signal main corridor frame
    power_zone = FancyBboxPatch(
        (0.015, 0.562), 0.970, 0.308,
        boxstyle="round,pad=0.007,rounding_size=0.015",
        facecolor="#FFFDF7", edgecolor="#DD6B20", linewidth=1.3, linestyle="--", zorder=1
    )
    ax.add_patch(power_zone)
    ax.text(
        0.025, 0.854,
        "主电源与 5 线直连路径 (220V AC 总断 -> 航嘉 24V 5A 3C -> 0.75mm² DC5525 线按入 P04 顶面 S 弯槽 -> 调速板螺丝端子 -> 创泽风机)",
        fontsize=8.6, fontweight="bold", color="#C05621", zorder=2
    )

    # --- Upper Row Boxes (5 clean blocks) ---
    draw_box(
        ax, 0.024, 0.590, 0.145, 0.240,
        "1. AC 侧安全总断",
        [
            "220V 墙插输入",
            "* 推荐: 米家智能插座",
            "  或带开关的 3C 插排",
            "同步切断整机交流总电",
            "支持睡前 15 分钟定时关机",
            "[!] 开关机一律走 AC 侧",
        ],
        "#EDF2F7", "#4A5568", body_fs=7.5
    )

    draw_box(
        ax, 0.212, 0.590, 0.158, 0.240,
        "2. 航嘉 24V 5A 3C",
        [
            "桌面电源适配器 (~¥125)",
            "确认含国标品字 AC 线",
            "3C 认证 + 短路打嗝保护",
            "(可选 24V 4A 96W 更低",
            " 故障功率; 取消无效直流",
            " T4A 管保险减虚接发热)",
        ],
        "#FFFBEB", "#B7791F", body_fs=7.4
    )

    draw_box(
        ax, 0.412, 0.590, 0.158, 0.240,
        "3. P04 S 弯压线槽",
        [
            "现密斯 0.75mm² (18AWG)",
            "一体注塑全铜 10A DC5525",
            "母头留机外 12-15 cm",
            "(拉扯时插头先脱开)",
            "线身从上方按入 P04 180°",
            "辐条 S 弯槽 (不穿孔0漏风)",
            "[!] 不要买3元拧螺丝头",
        ],
        "#FFF5F5", "#C53030", lw=2.0, body_fs=7.2
    )

    draw_box(
        ax, 0.614, 0.584, 0.162, 0.252,
        "4. 调速板 (装在 P05)",
        [
            "* 首选: 创泽原厂 24V 旋钮",
            "  或 CNY-FA5-PRO (¥9.7)",
            "螺丝端子 5 线直连 (0焊):",
            "  DC+ / DC- <- DC5525 红黑",
            "  MOTOR+ / - -> 风机红黑",
            "  PWM -> 风机黄线",
            "[!] 走螺丝端子,不走4针座",
            "[!] 20%先测 MOTOR=恒定24V",
        ],
        "#EBF8FF", "#2B6CB0", lw=2.1, body_fs=7.1
    )

    draw_box(
        ax, 0.816, 0.584, 0.160, 0.252,
        "5. 创泽 FLH175P A2",
        [
            "24V / 3.0A / 72W / 3900RPM",
            "红线 (+24V) <- MOTOR+",
            "黑/蓝 (GND) <- MOTOR-",
            "黄线 (PWM) <- PWM 信号",
            "白线 (FG) -> 绝缘包死留用",
            "* 吊装: 4x M4x16 三组合",
            "  板厚10.2mm, 旋入4.0mm",
            "  (漏垫也仅5.8<6.0mm)",
        ],
        "#E9D8FD", "#6B46C1", body_fs=7.1
    )

    # --- Lower-Left Box: 7 Mandatory Pre-Order Seller Questions ---
    draw_box(
        ax, 0.018, 0.104, 0.440, 0.432,
        "下单创泽风机前必问客服 7 项 (门禁 >=320 Pa @ 480 m³/h 且 <=80 W)",
        [
            "1. 确认发 24V / 3.0A / 72W / 3900RPM 4 线版 (4.5A 108W 版型号名完全相同)",
            "2. 黄线 PWM 高电平阈值是多少? 接 5V 能否满速? 原厂旋钮裸板尺寸/M7轴/270°?",
            "3. 单独上 24V 时, 黄线悬空对地电压是多少伏?",
            "4. 是否支持 22-25 kHz PWM 频率 (兼容 CNY-FA5-PRO)?",
            "5. PWM 给 0% (接地) 和悬空不接时, 分别是彻底停转还是满转?",
            "6. 出线线径(如20/22AWG)与压针形端子情况? 请发 4 线颜色定义图",
            "7. 提供 3900RPM 在 480 与 500 m³/h 处的实测静压, 以及净重与叶片数(7/9叶)",
            "* 到货可先打盘1 P00试块(51m/20g), 核对风机与滤芯尺寸后再打 P02/P04",
        ],
        "#FEFCBF", "#B7791F", lw=1.8, body_fs=7.4
    )

    # --- Lower-Middle Box: Mechanical Assembly & Option-A Clamping ---
    draw_box(
        ax, 0.474, 0.104, 0.256, 0.432,
        "v6.0.0 极简机械与防猫撞装配",
        [
            "* 全机 6 种 8 件免支撑 PETG (6盘防倒 .3mf)",
            "  P01底座 / P02主体含护栅导叶 / P04吊座",
            "  P05+P07独立盘 / P06三段<=86.14mm短柱x9",
            "* 全机仅 1 种螺丝, 0 热熔螺母:",
            "  12x M4x16x8 三组合 + 8x DIN985 M4光面",
            "  1 把 PH2x150 十字螺丝刀拧完全机",
            "* 防猫撞硬限位拉杆 (293/310 免锯):",
            "  3x M6x300 + 3x DIN985 M6 + 6x12x1.5垫",
            "  3x P06柱套 + 薄型 M6x20x5 滚花螺母",
            "  (勿买10mm加高款或33mm蝶形螺母)",
            "* 装前捅破 23 处 0.20mm 牺牲打印膜",
            "* 预留二期 Ø97x25 旋扣接口(0/110/235°)",
        ],
        "#F0FFF4", "#2F855A", lw=1.8, body_fs=7.1
    )

    # --- Lower-Right Box: Safety & Modal Guardrails ---
    draw_box(
        ax, 0.746, 0.104, 0.236, 0.432,
        "防手指、限速与共振避让",
        [
            "* P02 贴床一体 PETG 防手指护栅",
            "  11辐条9环 + 0.4x45° 迎风倒角",
            "  最大净缝 4.65mm (10N探头不进)",
            "* P04 1:1 真实 3D FEM 模态过门禁",
            "  全高 ±12° 支板 -> f1_worst",
            "  155.9 Hz / 标称 167.5 Hz",
            "* 85% 机械限位 + T18 防滑花键旋钮",
            "  0%对齐顶面凹刻, 净行程 229.5°",
            "  phyphox f1>=162.5Hz 前勿掰限位柱",
            "* 顶面物理凹刻 19%-51% 避振虚弧",
            "  覆盖 720-1980 RPM 塔身共振带",
            "  日常风速放在 53%-85% 区间",
            "[!] 断电后等待 15 秒再抬机头换芯",
        ],
        "#EDF2F7", "#2C5282", lw=1.8, body_fs=7.1
    )

    # --- Clean Non-Overlapping Wires ---
    draw_wire(ax, [(0.169, 0.710), (0.212, 0.710)], "#4A5568", lw=2.8,
              label="220V\nAC", label_pos=(0.190, 0.758), label_fs=7.0)

    draw_wire(ax, [(0.370, 0.746), (0.412, 0.746)], "#C53030", lw=3.0,
              label="DC5525\n+24V", label_pos=(0.391, 0.794), label_fs=6.8)
    draw_wire(ax, [(0.370, 0.654), (0.412, 0.654)], "#1A202C", lw=2.4, ls="--",
              label="GND", label_pos=(0.391, 0.612), label_fs=6.8)

    draw_wire(ax, [(0.570, 0.746), (0.614, 0.746)], "#C53030", lw=3.0,
              label="红->DC+", label_pos=(0.592, 0.782), label_fs=6.7)
    draw_wire(ax, [(0.570, 0.654), (0.614, 0.654)], "#1A202C", lw=2.4, ls="--",
              label="黑->DC-", label_pos=(0.592, 0.618), label_fs=6.7)

    draw_wire(ax, [(0.776, 0.768), (0.816, 0.768)], "#E53E3E", lw=3.0,
              label="MOTOR+\n红", label_pos=(0.796, 0.808), label_fs=6.5)
    draw_wire(ax, [(0.776, 0.706), (0.816, 0.706)], "#1A202C", lw=2.4, ls="--",
              label="MOTOR-", label_pos=(0.796, 0.734), label_fs=6.4)
    draw_wire(ax, [(0.776, 0.640), (0.816, 0.640)], "#2B6CB0", lw=2.8,
              label="PWM\n黄", label_pos=(0.796, 0.600), label_bg="#EBF8FF", label_fs=6.6)

    # Footer banner
    ax.text(
        0.50, 0.038,
        "首次通电 4 步核验: (1) 不接风机先测旋钮 20% 时 MOTOR+/- = 恒定 24V  ->  (2) 接风机后 AC 插座 OFF 确认全无电, 旋钮放 55% 再开电起转  ->  "
        "(3) 关 AC 插座瞬间整机断电无暴走  ->  (4) 85% 跑 30 分钟摸 DC 接头不烫, phyphox 测 f1>=162.5Hz 前保留 85% 限位柱",
        ha="center", va="center", fontsize=8.3, fontweight="bold", color="#1A365D",
        bbox=dict(boxstyle="round,pad=0.31", facecolor="#EBF8FF", edgecolor="#63B3ED", lw=1.1),
        zorder=6
    )

    fig.tight_layout(pad=0.25)
    fig.savefig(OUT_PATH, dpi=180)
    plt.close(fig)
    print(f"Saved Phase 1 v6.0.0 wiring diagram -> {OUT_PATH}")


if __name__ == "__main__":
    main()
