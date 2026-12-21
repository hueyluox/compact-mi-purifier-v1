# 门禁 5A（v5.2.0 物理可制造性与实操装配终极加固版）：3D 几何、真网格射线与可制造性自动化验收报告

- **验收总结论**：✅ **ALL PASS**
- **参数单源**：`config/params.json`（SHA256: `f57a7e8ac2902cfd07704c52fd808796846727c27481f0d6bf55e9ccf235a4ce`）
- **Blender 版本 / 求解器**：`5.3.1` / `MANIFOLD`
- **双高度覆盖**：经典紫芯 `h=293 mm`（`PASS`） & 4 Lite 兼容 `h=310 mm`（`PASS`）

## 1. 15 个可打印零件逐项 QA 明细（双件开盖式 P05a+P05b、双护网 P02b、双旋钮 P05c；h=293 基准，h=310 同步验证一致）

| 零件 | 数量 | 材料 | 打印朝向 | 包围盒 (mm, ≤246) | 非流形边/点 | 自相交 | 封闭/体积 (cm³) | 最小壁厚 (mm) | 最大斜悬垂 (°) | 桥接最大跨距 (mm) | 结论 |
|---|---:|---|---|---|---:|---:|---|---:|---|---|---|
| `P01_base` | 1 | PETG | 底面朝下贴热床（座高15/柱高31适配300mm成品丝杆） | 246.0×246.0×31.0 | 0/0 | 0 | 是 / 578.5 | 4.0 | 普44.98° | 5.41 (3处) | ✅ PASS |
| `P02_seal_bellmouth` | 1 | PETG | 密封面朝下贴热床 Z=0（2.5mm承托沿+44°锥坡r=55.5厚壁凸台+0.20mm牺牲膜） | 246.0×246.0×25.0 | 0/0 | 0 | 是 / 525.0 | 1.8 | 普44.0° | 3.97 (7处) | ✅ PASS |
| `P02b_mesh_retainer` | 1 | PETG | 平放贴热床 Z=0（默认¥3 Ø130 0.5mm丝径304钢网1.4mm压环，1.8mm夹缝） | 130.4×130.4×1.4 | 0/0 | 0 | 是 / 1.9 | 1.4 | 普0.0° | 0.0 (0处) | ✅ PASS |
| `P02b_petg_guard_11spoke` | 1 | PETG | 平放贴热床 Z=0（备用11辐条重型防婴幼儿指护栅≤5.4mm） | 130.4×130.4×6.0 | 0/0 | 0 | 是 / 26.9 | 1.6 | 普0.0° | 0.0 (0处) | ✅ PASS |
| `P03_housing_vanes` | 1 | PETG | 正放底法兰贴热床 Z=0（内移1mm止口≥2.65mm壁/45°燕尾槽/15导叶） | 246.0×246.0×135.2 | 0/0 | 0 | 是 / 645.9 | 1.4 (导叶中位 2.35mm) | 普43.99° / 叶44.02° | 0.0 (0处) | ✅ PASS |
| `P04_grille_fairing_hub` | 1 | PETG | 倒放格栅顶面贴床 Z=0（6片下部45°加强筋/外装GX16+25mm腔/10.2mm M4槽/9.2×20窗/0.20mm膜） | 246.0×246.0×128.5 | 0/0 | 0 | 是 / 968.9 | 1.2 | 普44.0° | 3.5 (18处) | ✅ PASS |
| `P05a_pod_base` | 1 | PETG | 底面朝下贴热床 Z=0（2.8mm实心底板/顶口Ø118.4敞口/r=50直通热熔柱/44°锁耳/双层百叶） | 124.0×124.0×72.8 | 0/0 | 0 | 是 / 97.9 | 2.01 | 普44.0° | 0.0 (0处) | ✅ PASS |
| `P05b_pod_lid` | 1 | PETG | 顶面朝下贴热床 Z=0（2mm分段止口/1.8mm轴壁+1.2mm防转槽/0.8mm均光壁+3.5mm绝缘隔裙） | 124.0×124.0×6.7 | 0/0 | 0 | 是 / 37.9 | 1.25 | 普44.99° | 0.0 (0处) | ✅ PASS |
| `P05c_knob_D6` | 1 | PETG | 顶面朝下贴热床 Z=0（EC11 15/20mm轴双兼容 D 孔旋钮，对齐 Z=257） | 36.0×36.0×18.0 | 0/0 | 0 | 是 / 8.4 | 2.46 | 普39.41° | 0.0 (0处) | ✅ PASS |
| `P05c_knob_knurled6` | 1 | PETG | 顶面朝下贴热床 Z=0（Ø6.0通用梅花/圆轴+M3顶丝旋钮，对齐 Z=257） | 36.0×36.0×18.0 | 0/0 | 0 | 是 / 9.2 | 2.46 | 普44.0° | 0.0 (0处) | ✅ PASS |
| `P06_bayonet_lug` | 3 | PETG | 侧放水平面贴床（高28mm/真1.2mm悬臂弹性卡槽/推荐旋90°沿A1 Y轴单独排盘） | 38.9×28.0×91.7 | 0/0 | 0 | 是 / 31.5 | 1.8 | 普43.0° | 0.0 (0处) | ✅ PASS |
| `P07_tpu_foot` | 3 | TPU 95A | 底面朝下贴热床 Z=0 | 30.0×30.0×7.9 | 0/0 | 0 | 是 / 4.8 | 4.4 | 普44.97° | 0.0 (0处) | ✅ PASS |
| `P08_interlock_bracket` | 1 | PETG | 顶安装面朝下贴热床 Z=0（径向壁支撑KW11触及r=96） | 15.2×30.0×16.0 | 0/0 | 0 | 是 / 2.1 | 1.58 | 普44.0° | 0.0 (0处) | ✅ PASS |
| `P09_wire_cover` | 1 | PETG | 宽底面平放贴热床 Z=0（45°燕尾滑插0.18mm间隙/r=122.9平齐外壳/0°悬垂） | 184.6×7.2×1.4 | 0/0 | 0 | 是 / 1.5 | 1.42 | 普0.0° | 0.0 (0处) | ✅ PASS |
| `P10_module_tray` | 1 | PETG | 平放贴热床 Z=0（Ø116×2.0mm 顶口直落双层托盘/r=50孔/对流散热槽） | 115.3×116.0×2.0 | 0/0 | 0 | 是 / 17.4 | 2.0 | 普43.99° | 0.0 (0处) | ✅ PASS |

## 2. 关键基准贴合面平面度验证

- **`P02_seal_bellmouth`**（bed，r=66.0–92.0 mm，打印 Z=0.0 mm）：核查 288 顶点，平面度误差 **0.0 mm**，基准偏差 **0.0 mm** → ✅ PASS
- **`P04_grille_fairing_hub`**（top，r=16.0–40.5 mm，打印 Z=128.5 mm）：核查 261 顶点，平面度误差 **0.0 mm**，基准偏差 **0.0 mm** → ✅ PASS

## 3. v5.2 反假绿 6 项真网格射线 / 3D 装箱 / 实操装机硬门禁实测（h=293）

- **Gate 1 (`P04` 8×下法兰 `9.2×20 mm` 扳手窗水平射线全扫)**：发射 `1064` 条射线，穿入风道 **`0`** 条，最薄实心背墙 **`3.5 mm`** (≥3.2) → ✅ PASS
- **Gate 2 (`P04` 外装双孔法兰 `GX16-2F` + `≥24.5 mm` 背后深腔 + `8×10` 辐条 + `10×8` 电机槽)**：`Ø16` 阻挡 `0` / 前壁 **`4.0 mm`** / 漏缝 `0` / 2×M3 法兰热熔孔深 **`6.7 mm`** (`Ø3.996`) / 背后净深 **`25.1 mm`** (阻挡 `0`) / 8×10 辐条阻挡 `0` / 10×8 电机槽阻挡 `0` → ✅ PASS
- **Gate 3 (`P02b` 钢网真夹缝 & 11 辐条护栅真网格实测)**：`56` 方位最大净缝 **`5.2 mm`** (≤5.50)，距叶轮唇 **`16.5 mm`** (≥15.0)，`P02` 止口 `r=65.5 × h=3.2 mm` - 压环 `1.4 mm` = 净夹缝 **`1.8 mm`** (≥1.60) → ✅ PASS
- **Gate 4 (`P05a`+`P05b`+`P10` 升级真 3D 装箱 + 顶口直落 + Ø7 烙铁 0° 可达)**：`ESP32(62×28×22)+EC11(31×19带底板)+WS2812B(含背面线)+6N137` 最大干涉 **`0.0 mm³`**、ESP32 最小净空 **`3.26 mm`**、灯环至 EC11 底板净空 **`1.77 mm`**、`P10` 顶口竖直装入穿透 **`0.0 mm³`**、`Ø7` 烙铁垂直可达碰撞 **`0.0 mm³`**、`P05a` 实心底板 **`2.8 mm`**、`P05b` 轴壁 **`1.8 mm`** / 均光壁 **`0.8 mm`** / 绝缘隔裙 **`3.5 mm`** / 防转槽 `True` / 双层百叶 `lo≤214.7 < P10 [218.0, 220.0] < up≥230.5` → ✅ PASS
- **Gate 5 (全 11 组螺丝 / KW11-3Z / P06 质心与双螺母腔 / 300mm 丝杆)**：`M4×10` 伸入电机 **`3.1 mm`** (<6.0)、`KW11` 本体 `r≥101.84` / 滚轮 `r=93.765` / 碰撞 `0.0 mm³`、`P06` 质心距底边 **`6.74 mm`** (>5.0) / `-1.4°` 腔净高 **`15.55 mm`** (≥15.0)、丝杆底/顶余量 **`1.21 / 1.21 mm`** (≥1.2) → ✅ PASS
- **Gate 6 (v5.2 实操装机 & 防悬空硬门禁)**：`P04` M4 沉槽实宽 **`10.2 mm`** (≥10.0, 0.20mm膜:`True`)、8 扳手窗实宽×直高 **`9.2×20.414 mm`** (≥9.0×18.0, 0.20mm膜:`True`)、`GX16` 背后净深 **`25.1 mm`** (≥24.0)、下部 6 片 45° 加强筋 `6/6`、`P09` 燕尾锁紧量 **`2.531 mm`** / 滑配 `0.18/0.18 mm` / `r_max=122.92 mm` (≤123.0)、`P02` 凸台内壁 **`3.5 mm`** (≥3.4, 0.20mm膜:`True`)、`P03` 止口实壁 **`2.65 mm`** (≥2.55)、`P06` 弹性悬臂梁/减压槽 **`2.65 / 1.2 mm`** → ✅ PASS

## 4. 整机装配碰撞检测（名义 + ±0.3 mm 公差包络）与动静间隙实测

### h=293 经典紫芯（整机高至电控仓 581.92 mm / 至旋钮顶 600.92 mm）
- 广相排查配对数：`64` | **名义碰撞数：`0`** | **±0.3 mm 公差包络碰撞数：`0`** | **卡口 20° 螺旋动态扫掠碰撞数：`0`**（0°(ΔZ=2.0mm):0.0mm³ / 5°(ΔZ=1.5mm):0.0mm³ / 10°(ΔZ=1.0mm):0.0mm³ / 15°(ΔZ=0.5mm):0.0mm³ / 20°(ΔZ=0.0mm):0.0mm³）

| 关键动静/配合间隙与 v5 硬门禁项 | 实测值 | 门禁要求 | 结论 |
|---|---:|---|---|
| `bellmouth_to_lip_radial_mm` | 2.500 | 目标 2.5 ± 0.15 | ✅ PASS |
| `bellmouth_axial_overlap_mm` | 2.500 | 目标 2.5 ± 0.15 | ✅ PASS |
| `impeller_tip_to_wall_min_mm` | 28.211 | >= 22.0 | ✅ PASS |
| `vane_outer_le_above_backplate_mm` | 5.080 | > 0.0 (P0-1 clears Z=70.5 backplate) | ✅ PASS |
| `vane_inner_ring_to_backplate_z_mm` | 28.885 | >= 8.0 | ✅ PASS |
| `fan_to_p03_min_static_clear_mm` | 24.446 | >= 5.0 | ✅ PASS |
| `p01_ring_to_filter_radial_mm` | 1.500 | >= 0.30 (tol) | ✅ PASS |
| `p04_bore_to_p05_radial_mm` | 0.700 | >= 0.30 (tol) | ✅ PASS |
| `spigot_p02_p03_radial_mm` | 0.350 | >= 0.30 (tol) | ✅ PASS |
| `spigot_p03_p04_radial_mm` | 0.350 | >= 0.30 (tol) | ✅ PASS |
| `p01_post_boss_height_mm` | 31.000 | >= 22.0 (v5 31mm double-nut) | ✅ PASS |
| `p03_m3_insert_outer_wall_mm` | 4.900 | >= 3.80 (v5 PCD 232) | ✅ PASS |
| `interlock_wire_min_gap_mm` | 0.381 | >= 0.30 (harness) | ✅ PASS |
| `bayonet_sweep_0_to_20deg_collisions` | 0.000 | == 0 (helical sweep + KW11) | ✅ PASS |
| `p03_wire_fairing_max_slope_deg` | 7.385 | <= 9.50 (1:6.5 smooth fairing) | ✅ PASS |
| `v5_gate1_p04_wrench_leaks_and_backwall_mm` | 3.500 | 0 leaks & backwall >= 3.2 mm (P0-6 raycast) | ✅ PASS |
| `v5_gate2_p04_gx16_wall_and_rear_cavity_mm` | 25.100 | 4.0mm wall, 2xM3 flange, >=24.5mm rear cavity, 8x10 spoke & 10x8 motor slot clear | ✅ PASS |
| `v5_gate3_p02b_11spoke_real_mesh_max_gap_mm` | 5.200 | <= 5.50 mm & reach >= 15.0 mm & clamp >= 1.60 mm | ✅ PASS |
| `v5_gate4_p05ab_3d_packing_drop_and_iron_mm` | 3.260 | ESP32(62x28x22)+EC11(31x19)+WS2812B 0 coll, P10 drop 0, Ø7 iron 0, 0.8mm diff, 3.5mm skirt | ✅ PASS |
| `v5_gate5_p06_com_margin_and_m4_depth_mm` | 6.740 | 11 fastener groups, CoM > 5.0mm, cav >= 15.0mm, M4 <= 5.0mm, KW11 r=96, rod >= 1.2mm | ✅ PASS |
| `v5_gate6_v52_manufacturability_and_dovetail_mm` | 10.200 | M4 >= 10.0mm, win >= 9.0x18.0mm, GX16 >= 24.0mm, P09 dovetail r <= 123.0, 0.20mm films, 6 gussets, P06 cantilever | ✅ PASS |

### h=310 4 Lite 兼容（整机高至电控仓 598.92 mm / 至旋钮顶 617.92 mm）
- 广相排查配对数：`64` | **名义碰撞数：`0`** | **±0.3 mm 公差包络碰撞数：`0`** | **卡口 20° 螺旋动态扫掠碰撞数：`0`**（0°(ΔZ=2.0mm):0.0mm³ / 5°(ΔZ=1.5mm):0.0mm³ / 10°(ΔZ=1.0mm):0.0mm³ / 15°(ΔZ=0.5mm):0.0mm³ / 20°(ΔZ=0.0mm):0.0mm³）

| 关键动静/配合间隙与 v5 硬门禁项 | 实测值 | 门禁要求 | 结论 |
|---|---:|---|---|
| `bellmouth_to_lip_radial_mm` | 2.500 | 目标 2.5 ± 0.15 | ✅ PASS |
| `bellmouth_axial_overlap_mm` | 2.500 | 目标 2.5 ± 0.15 | ✅ PASS |
| `impeller_tip_to_wall_min_mm` | 28.211 | >= 22.0 | ✅ PASS |
| `vane_outer_le_above_backplate_mm` | 5.080 | > 0.0 (P0-1 clears Z=70.5 backplate) | ✅ PASS |
| `vane_inner_ring_to_backplate_z_mm` | 28.885 | >= 8.0 | ✅ PASS |
| `fan_to_p03_min_static_clear_mm` | 24.446 | >= 5.0 | ✅ PASS |
| `p01_ring_to_filter_radial_mm` | 1.500 | >= 0.30 (tol) | ✅ PASS |
| `p04_bore_to_p05_radial_mm` | 0.700 | >= 0.30 (tol) | ✅ PASS |
| `spigot_p02_p03_radial_mm` | 0.350 | >= 0.30 (tol) | ✅ PASS |
| `spigot_p03_p04_radial_mm` | 0.350 | >= 0.30 (tol) | ✅ PASS |
| `p01_post_boss_height_mm` | 31.000 | >= 22.0 (v5 31mm double-nut) | ✅ PASS |
| `p03_m3_insert_outer_wall_mm` | 4.900 | >= 3.80 (v5 PCD 232) | ✅ PASS |
| `interlock_wire_min_gap_mm` | 0.381 | >= 0.30 (harness) | ✅ PASS |
| `bayonet_sweep_0_to_20deg_collisions` | 0.000 | == 0 (helical sweep + KW11) | ✅ PASS |
| `p03_wire_fairing_max_slope_deg` | 7.385 | <= 9.50 (1:6.5 smooth fairing) | ✅ PASS |
| `v5_gate1_p04_wrench_leaks_and_backwall_mm` | 3.500 | 0 leaks & backwall >= 3.2 mm (P0-6 raycast) | ✅ PASS |
| `v5_gate2_p04_gx16_wall_and_rear_cavity_mm` | 25.100 | 4.0mm wall, 2xM3 flange, >=24.5mm rear cavity, 8x10 spoke & 10x8 motor slot clear | ✅ PASS |
| `v5_gate3_p02b_11spoke_real_mesh_max_gap_mm` | 5.200 | <= 5.50 mm & reach >= 15.0 mm & clamp >= 1.60 mm | ✅ PASS |
| `v5_gate4_p05ab_3d_packing_drop_and_iron_mm` | 3.260 | ESP32(62x28x22)+EC11(31x19)+WS2812B 0 coll, P10 drop 0, Ø7 iron 0, 0.8mm diff, 3.5mm skirt | ✅ PASS |
| `v5_gate5_p06_com_margin_and_m4_depth_mm` | 6.740 | 11 fastener groups, CoM > 5.0mm, cav >= 15.0mm, M4 <= 5.0mm, KW11 r=96, rod >= 1.2mm | ✅ PASS |
| `v5_gate6_v52_manufacturability_and_dovetail_mm` | 10.200 | M4 >= 10.0mm, win >= 9.0x18.0mm, GX16 >= 24.0mm, P09 dovetail r <= 123.0, 0.20mm films, 6 gussets, P06 cantilever | ✅ PASS |
