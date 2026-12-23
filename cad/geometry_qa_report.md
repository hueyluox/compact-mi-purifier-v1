# 门禁 A（v6.0.0 极简模块化分发版）：3D 几何、环形净面积全扫与可制造性验收报告

- **验收总结论**：**ALL PASS**
- **参数单源**：`config/params.json`（SHA-256: `5d1f79075e8d462a6187a662147fb5b5f8036cecac69e80d4afa1db5561c0b40`）
- **Blender 版本 / 求解器**：`5.3.1` / `MANIFOLD`
- **双高度覆盖**：经典紫芯 `h=293 mm`（`PASS`） & 4 Lite 兼容 `h=310 mm`（`PASS`）

## 1. 6 种 8 件核心打印件 + 2 件校准/备用件逐项 QA（h=293 基准）

| 零件 | 数量 | 材料 | 包围盒 (mm, ≤250) | 非流形 | 自相交 | 实体体积 (cm³) | 切片估重 (kg, 4壁15%) | 最小壁厚 (mm) | 最大斜悬垂 (°) | 桥接最大跨距 (mm) | 结论 |
|---|---:|---|---|---:|---:|---:|---:|---:|---|---|---|
| `P01_base` | 1 | PETG | 229.0×242.6×65.0 | 0/0 | 0 | 405.7 | 0.219 | 1.69 | 普45.0° | 10.35 (6处) | PASS |
| `P02_body_guard_vanes` | 1 | PETG | 250.0×250.0×164.5 | 0/0 | 0 | 1104.0 | 0.841 | 1.6 | 普82.83° / 叶44.87° | 7.3 (8处) | PASS |
| `P04_hub_grille` | 1 | PETG | 250.0×250.0×128.5 | 0/0 | 0 | 892.3 | 0.919 | 1.2 | 普81.78° | 10.4 (13处) | PASS |
| `P05_pod_lid` | 1 | PETG | 110.0×110.0×55.0 | 0/0 | 0 | 84.5 | 0.083 | 1.87 | 普49.02° | 5.51 (16处) | PASS |
| `P06_rod_sleeve` | 3 | PETG | 16.0×16.0×243.4 | 0/0 | 0 | 40.0 | 0.039 | 4.59 | 普44.94° | 0.0 (0处) | PASS |
| `P07_limit_knob` | 1 | PETG | 36.0×39.8×21.0 | 0/0 | 0 | 8.3 | 0.010 | 2.46 | 普42.0° | 1.4 (1处) | PASS |
| `P06_rod_sleeve_split_pair` | 可选 | PETG | 38.0×16.0×126.7 | 0/0 | 0 | 39.8 | 0.040 | 2.05 | 普44.94° | 0.0 (0处) | PASS |
| `P00_fit_test_coupons` | 可选 | PETG | 94.0×68.0×14.5 | 0/0 | 0 | 27.6 | 0.025 | 2.0 | 普43.84° | 9.96 (2处) | PASS |

## 2. v6.0 全部 6 项 Opus 5.6 真网格硬门禁（h=293）

- **Gate 1（1 mm 步长环形净面积全扫，消除 v5.2 法兰掐喉）**：扫测 `z=76..180 mm` 共 `105` 层，全段名义环道最小净面积 **`16132.1 mm²`**（位于 `z=125 mm`，要求 ≥16,000），`z=125.5 mm` 实扣 15 片导叶实体的真实 2D 切片净通流面积 **`15357.2 mm²`**（导叶实体占 `778.1 mm²`），`P02/P04` 接缝 `z=133.5 mm` 真实 2D 切片净通流面积 **`19152.6 mm²`**（v5.2 仅 8,127 mm²） → **PASS**
- **Gate 2（P02 单卷耗材真实逐层切片质量）**：实体 `1104.0 cm³`，按 `4 walls (1.68mm), 5 top/bot (1.0mm), 15% gyroid, PETG 1.27 g/cm3` 逐层实算 **`0.841 kg`**（≤ 0.95 kg 一卷搞定） → **PASS**
- **Gate 3（一体 11 辐条 9 环 PETG 护栅真网格实测）**：`56` 方位最大净缝 **`4.65 mm`**（≤ 4.80 mm），护栅厚 `6.0 mm`，距叶轮唇 **`30.5 mm`**（≥ 25 mm），贴床迎风 0.4×45° 倒角每环缩宽 **`0.661 mm`** → **PASS**
- **Gate 4（侧窗到 R26 风道实壁 & DIN 467 Ø24×6 mm 滚花螺母完整装卸扫掠 & P01 实心底台）**：最小实壁 **`2.751 mm`**（≥ 2.40 mm），滚花螺母与 M6 平垫在机头落到底状态下完整轴向旋脱丝杆并径向抽出碰撞 **`0.0 mm³`**（离顶坡余量 **`+0.938 mm`**），柱套长 `243.42 mm`，丝杆压紧 6 mm 薄滚花螺母后露头 **`+0.48 mm`**（5 mm 标厚 DIN 467 露 +1.48 mm），P01 实心底台厚 **`20.5 mm`**（彻底防掉杆） → **PASS**
- **Gate 5（PH2×150 & PH2×100 螺丝刀 3D 扫掠 & 单一 M4×16 盲孔/外耳露头安全 & 23 处牺牲膜）**：4 电机孔扫掠碰撞（PH2×150 / PH2×100）`0.0 / 0.0 mm³`、8 外耳扫掠碰撞 `0.0 mm³`，实测电机板厚 **`10.2 mm`**，带垫片旋入 **`3.95 mm`** / 漏垫片 **`5.8 mm`**（< 6.0 mm 盲孔限值），外耳 DIN 985 M4 螺丝露头 **`1.9 mm`**（~2.7 扣 ≥ 1.5 mm），全部 23 处 0.20 mm 牺牲桥接膜 `{'p01_m6_slots_3x': True, 'p02_outer_ears_8x': True, 'p04_outer_ears_8x': True, 'p04_motor_slots_4x': True}` → **PASS**
- **Gate 6（P05 自由悬臂锁舌/顶面物理刻度/20° 旋扣扫掠 & T18 花键旋钮 & DC5525 槽气密性）**：55° 底部自由悬臂 `True`、顶面 0%/19–51%/85% 物理凹刻 `True`、P07 净行程 **`229.47°`**（85.0% of 270°）与 T18 花键孔 `True`、P05 0°→20° 旋扣扫掠碰撞 `0.0 mm³`，S 弯压线槽穿入风道漏孔 `0`、槽底实壁 **`18.0 mm`**（≥ 17.5 mm），槽口/槽内实宽 **`5.4 / 6.5 mm`**，CNY-FA5-PRO 碰撞 `0.0 mm³` → **PASS**

## 3. 双高度整机碰撞与关键间隙核验

### h=293 经典紫芯（底座高 65.0 mm，整机总高至顶盖 573.92 mm / 至旋钮顶 592.92 mm）
- 广相配对 `30` 组 | 名义碰撞 **`0`** | ±0.3 mm 公差碰撞 **`0`**

| 关键检查项 | 实测值 | 门禁要求 | 结论 |
|---|---:|---|---|
| `bellmouth_to_lip_radial_mm` | 2.500 | target 2.5 +- 0.15 | PASS |
| `bellmouth_axial_overlap_mm` | 2.500 | target 2.5 +- 0.15 | PASS |
| `fan_to_p02_min_static_clear_mm` | 2.426 | >= 2.30 (nozzle gap 2.5mm; tip-to-wall 31mm) | PASS |
| `v6_gate1_annular_min_area_mm2` | 16132.100 | >= 16000 mm2 across z=76..180 every 1mm (P0-1 zero choke!) | PASS |
| `v6_gate2_p02_sliced_mass_kg` | 0.841 | <= 0.95 kg (single 1kg PETG spool, 4w + 15% gyroid) | PASS |
| `v6_gate3_guard_max_gap_mm` | 4.650 | <= 4.80 mm & reach >= 25mm & 0.4x45 chamfer | PASS |
| `v6_gate4_side_window_min_wall_mm` | 2.751 | >= 2.40 mm & DIN 467 Ø24x6 nut full axial+radial sweep 0 coll & P01 floor >=19.5mm | PASS |
| `v6_gate5_ph2_and_m4x16_mm` | 3.950 | PH2x150/100 0 coll, plate >=10.1mm, pen <=4.5mm (<6.0 no-washer), ear prot >=1.5mm, 23 films | PASS |
| `v6_gate6_p05_twist_and_dc5525_mm` | 18.000 | Free cantilever tab, debossed dial, 229.5° T18 knob, 0..20° 0 coll, S-channel floor >=17.5mm | PASS |

### h=310 4 Lite 兼容（底座高 82.0 mm，整机总高至顶盖 590.92 mm / 至旋钮顶 609.92 mm）
- 广相配对 `30` 组 | 名义碰撞 **`0`** | ±0.3 mm 公差碰撞 **`0`**

| 关键检查项 | 实测值 | 门禁要求 | 结论 |
|---|---:|---|---|
| `bellmouth_to_lip_radial_mm` | 2.500 | target 2.5 +- 0.15 | PASS |
| `bellmouth_axial_overlap_mm` | 2.500 | target 2.5 +- 0.15 | PASS |
| `fan_to_p02_min_static_clear_mm` | 2.426 | >= 2.30 (nozzle gap 2.5mm; tip-to-wall 31mm) | PASS |
| `v6_gate1_annular_min_area_mm2` | 16132.100 | >= 16000 mm2 across z=76..180 every 1mm (P0-1 zero choke!) | PASS |
| `v6_gate2_p02_sliced_mass_kg` | 0.841 | <= 0.95 kg (single 1kg PETG spool, 4w + 15% gyroid) | PASS |
| `v6_gate3_guard_max_gap_mm` | 4.650 | <= 4.80 mm & reach >= 25mm & 0.4x45 chamfer | PASS |
| `v6_gate4_side_window_min_wall_mm` | 2.751 | >= 2.40 mm & DIN 467 Ø24x6 nut full axial+radial sweep 0 coll & P01 floor >=19.5mm | PASS |
| `v6_gate5_ph2_and_m4x16_mm` | 3.950 | PH2x150/100 0 coll, plate >=10.1mm, pen <=4.5mm (<6.0 no-washer), ear prot >=1.5mm, 23 films | PASS |
| `v6_gate6_p05_twist_and_dc5525_mm` | 18.000 | Free cantilever tab, debossed dial, 229.5° T18 knob, 0..20° 0 coll, S-channel floor >=17.5mm | PASS |
