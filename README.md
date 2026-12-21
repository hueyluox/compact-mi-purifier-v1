# compact-mi-purifier-v1

围绕一颗米家紫色抗菌滤芯（`MCR-FLG`，Ø200 × 293 mm）重新设计的紧凑型 DIY 空气净化器。全机 15 个打印件均可放进拓竹 A1（256 × 256 × 256 mm）无支撑打印，风量按 500 CADR 级设计，占地约为米家 4 Pro 的一半。

![桌面实景参考](renders/preview_lifestyle.jpg)

| 项目 | v5.2.0 基线参数 |
|---|---|
| 尺寸 | Ø246 × 601 mm（至电控仓顶 581.9 mm，至旋钮顶 600.9 mm；兼容 4 Lite 310 mm 滤芯） |
| 标称风量 | 450.0 m³/h @ 85%（3315 RPM / 44.3 W，默认上限）；537.6 m³/h @ 100%（3900 RPM / 70.3 W，需实测解锁） |
| 主风机 | 创泽 FLH175P-DC24V A2（24V / 3.0A / 72W / 3900 RPM，4 线 PWM+FG 后倾离心） |
| 3D 打印件 | 15 件无支撑 PETG / TPU 95A，单件包络 ≤ 246 mm，预计消耗 3.0–3.4 kg PETG（备 4 卷） |
| 电气路线 | 一期：纯旋钮免焊接免刷机（硬件约 ¥439）；二期：免焊 4 模块 ESP32-WROVER-IE + Home Assistant（约 ¥497） |
| 参数源与校验 | [`config/params.json`](config/params.json)（SHA-256 `f57a7e8a…a4ce`）· 37/37 状态机单测通过 · CAD 6 项几何检查通过 |

---

## 起因

手头有一台拓竹 A1，之前在 MakerWorld 下过几套米家滤芯外壳，淘宝也买过 12025 机箱扇和 Nidec 拆机无刷电机。实际装完有两个绕不开的问题：

1. **风压不够**。12025 机箱扇的堵转静压只有 35 Pa 左右，扣在 HEPA 滤芯上工作点会掉到 77 m³/h，声音很轻但基本不怎么换气。
2. **接线和可靠性麻烦**。拆机三线裸电机要配电调，高频啸叫明显；4 线工业风机如果接线只断调速板、不断风机 24V，关机时 PWM 线悬空反而会直接 3900 RPM 满转。

这版索性推倒重来：换回 24V 内置驱动的后倾离心风机，把风道压损、结构模态、五金配合和电气安全从头算一遍。既保留接上就能吹的纯旋钮方案，也把顶部电控仓、走线通道和外部静区留出来，方便后面接 ESP32，或者给愿意折腾的人接着二创。

---

## 结构与换芯

| 15 件模块化爆炸图 | 20° 螺旋卡口换芯与硬件互锁 |
| :---: | :---: |
| ![15 件爆炸装配](renders/anim_exploded_assembly.gif) | ![10 秒 20° 卡口换芯](renders/anim_bayonet_swap.gif) |

整机重量由 3 根 M6 不锈钢通丝杆承担，滤芯不承重；换滤芯时双手逆时针拧转机头 20° 即可整头提起，底部钢网和机头刚性锁在一起，抬起时不会露出叶轮。

| 零件（`stl/h293/` & `stl/h310/`） | 数量 / 材料 | 设计要点 |
|---|---|---|
| `P01_base` | 1 / PETG | 底座兼 3 根 M6 丝杆固定座（座高 15 mm / 立柱 31 mm），双螺母夹紧，丝杆底端缩进 1.21 mm 不刮桌面。Ø18 大垫片只装在这件上下两面。 |
| `P02_seal_bellmouth` | 1 / PETG | 密封面贴热床打印（实测 288 点平面度 0.0 mm），压缩滤芯海绵 1.58 mm（35%）防旁通；45° 自支撑集流口与叶轮唇口径向间隙 2.50 mm、轴向搭接 2.50 mm。 |
| `P02b_mesh_retainer`<br>*(备用 `P02b_petg_guard_11spoke`)* | 1 / PETG | `P02` 底部留 Ø131 × 3.2 mm 止口，用 1.4 mm 压环压住一片 ¥3 的 Ø130 mm（5 mm 孔 / Ø0.5 mm 丝）304 钢网，夹缝 1.8 mm 平齐不凸出。相比全打印细栅更耐压且省 38.4 Pa 压损；钢网未到时可先打 11 辐条备用护栅（最大净缝 5.2 mm）。 |
| `P03_housing_vanes` | 1 / PETG | 筒壁 4.0 mm，内嵌 15 片与 7 叶叶轮互质的静导叶；前缘抬高至 Z = 88..128 mm，与实测叶轮背板（Z = 70.5 mm）留出 +5.08 mm 轴向净空。外壁带 45° 燕尾走线槽。 |
| `P04_grille_fairing_hub` | 1 / PETG | 倒放贴热床打印（电机安装面 261 点平面度 0.0 mm）。吊管下方保留 6 片 45° 加强筋，吊管/锥壁/支板/辐条尾缘分别厚 7.5 / 3.5 / 4.2 / 2.0 mm；8 处 9.2 × 20 mm 法兰扳手窗经 1064 条射线检查 0 穿孔（背墙最薄 3.5 mm）；电源口配外装双孔法兰 GX16-2F 与 25.1 mm 背后走线腔。 |
| `P05a_pod_base` + `P05b_pod_lid` | 各 1 / PETG *(顶盖建议白/半透明)* | 拆成上下两件避免装模块像“造瓶中船”：底筒内径 Ø118.4 mm、净深 70.4 mm，4 颗 M3 锁在 `P04` 上，烙铁 0° 垂直压入全部热熔螺母；可拆顶盖留 0.8 mm 均光薄壁柔化灯环、1.8 mm 轴壁适配 M7 短牙。 |
| `P05c_knob_{D6,knurled6}` | 选 1 / PETG | 二期 EC11 半轴用 `D6`，一期梅花/圆轴调速盒用 `knurled6`（侧面配 1 颗 M3×6 顶丝）。 |
| `P06_bayonet_lug` | 3 / PETG | 侧放打印让螺旋坡受力沿层纹方向；坡下开 1.2 mm 悬臂弹性槽提供锁紧手感，螺母腔净高 15.55 mm。顶部只用光滑无齿 DIN 6923 M6 法兰螺母（OD 14.2 mm）+ 尼龙防松螺母，不要装 Ø18 大垫片。 |
| `P07_tpu_foot` | 3 / TPU 95A | Ø30 × 8 mm 脚垫，也可以直接贴 3 颗 ¥3 成品硅胶脚垫。 |
| `P08_interlock_bracket` | 1 / PETG | 固定 KW11-3Z 滚轮微动开关，压在滤芯顶圈 r = 96 mm 处，20° 旋转扫掠 0 干涉。 |
| `P09_wire_cover` | 1 / PETG | 45° 燕尾滑插进 `P03` 线槽（单边间隙 0.18 mm），外缘 r = 122.92 mm 与外壁齐平，平放 0° 悬垂打印。 |
| `P10_module_tray` | 1 / PETG | Ø116 × 2.0 mm 分层托盘，从 `P05a` 顶口垂直放入，隔开下层 24V 强电与上层 3.3V/5V 弱电；一期竖挂调速板时不装。 |

---

## 气动、模态与电气

全部数值由仓库内的脚本与 JSON 结果直接导出（[`sim/report.md`](sim/report.md) · [`sim/sim1_results_calibrated.json`](sim/sim1_results_calibrated.json) · [`sim/sim3_tower_v5_results.json`](sim/sim3_tower_v5_results.json)）。

| 3D 剖视流场与 6 站压损 | P-Q 工作点与双共振带扫描 |
| :---: | :---: |
| ![3D 剖视流场粒子动画](renders/anim_airflow_cutaway.gif) | ![P-Q 与双共振带扫描动画](renders/anim_pq_modal_sweep.gif) |

### 1. 风机选型：为什么机箱风扇带不动 HEPA

米家圆柱滤芯的压降采用 Darcy-Forchheimer 多孔介质模型（粘性项 + 惯性二次项）：

$$\Delta P_{\text{filter}}(Q) = aQ + bQ^2, \qquad a = 0.15\;\text{Pa}/(\text{m}^3/\text{h}),\quad b = 8 \times 10^{-5}\;\text{Pa}/(\text{m}^3/\text{h})^2$$

在 500 m³/h 下，新滤芯本身压损约 95.0 Pa，中期积灰（×1.5）升至 142.5 Pa；加上顶孔、进风钢网、导叶转向、扩压段和出风格栅，整机系统阻力约 226.1 Pa。按保守安装折减系数 $\eta_{\text{inst}} = 0.80$ 反推，裸机风机在 500 m³/h 至少需要提供 282.7 Pa 静压。常见 DIY 方案代入同一套 v5.2 阻力网络的结果如下：

| 候选风机 | 类型 / 额定转速 | 裸机 @500 m³/h [Pa / W] | ≥295 Pa 筛选 | 85% 新芯 [m³/h] | 100% 新芯 [m³/h] | 100% 末期 ×2 [m³/h] | 100% 标称声压 [dBA] | 说明 |
|---|---|---:|:---:|---:|---:|---:|---:|---|
| `120_case`（12025 机箱扇） | 轴流 / 2000 RPM | 0.0 / 3.2 W | 未通过 | 61.6 | 77.5 | 52.2 | 30.3 | 堵转静压仅 35 Pa，无法克服滤芯阻力 |
| `14038`（服务器暴力扇） | 高静压轴流 / 6000 RPM | 0.0 / 36.4 W | 未通过 | 258.1 | 309.0 | 275.3 | 65.0 | 工作点靠近轴流失速区，高频噪音高 |
| `17569`（低转速离心，$\eta=0.84$） | 后倾离心 / 2800 RPM | 26.7 / 43.1 W | 未通过 | 334.3 | 400.7 | 354.7 | 60.0 | 高阻段压头余量不足 |
| `19069`（2800 RPM 典型） | 后倾离心 / 2800 RPM | 274.0 / 74.7 W | 未通过 | 442.1 | 530.4 | 463.5 | 64.0 | 较 295 Pa 门槛低 21 Pa |
| **FLH175P-DC24V A2**（像素标定） | 后倾离心 / 3900 RPM | **299.1 / 72.0 W** | **通过** | **450.0** | **537.6** | **479.4** | 74.0 | 200 元档过筛选线，实算达 500 级 |

### 2. 局部阻力、叶栅消旋与 295 Pa 筛选线

- **进风钢网（Idelchik 图 8-6）**：Ø130 mm、5 mm 孔、Ø0.5 mm 丝 304 钢网的节距 $p = 5.5\text{ mm}$，开孔率：

  $$f = \left(\frac{5.0}{5.5}\right)^2 = 0.8264 \implies K_{\text{screen}} = 1.3(1 - f) + \left(\frac{1}{f} - 1\right)^2 = 0.2697 \xrightarrow{\text{Re 与压环折算至 }\varnothing 128} K = 0.30$$

  相比全打印 11 辐条 PETG 护栅（`K = 0.85`），在 500 m³/h × 1.5 下可减少 38.4 Pa 压损（226.14 vs 264.58 Pa），满速新芯风量多 24.4 m³/h。
- **Wiesner 滑移与 15 片静导叶（OpenFOAM v1912 `simpleFoam` / `kOmegaSST`）**：按 7 叶后倾叶轮的 Wiesner 滑移公式 $\sigma = 1 - \sqrt{\sin\beta_2}/Z^{0.7} = 0.8136$（v3 基准 $\beta_2 = 32^\circ$）估算入口预旋角 28.27°，选用与 7 叶互质（$\gcd(7,15)=1$，避开 Tyler-Sofrin $m=1$ 低阶单音）的 15 片导叶（`LE 25° / TE -5°`）。v3 细网算例出口残余旋流为 +0.47°（≤ 10°），叶身附着率 98.57%，总压网格无关性误差 1.57%（< 5%）。
- **出风格栅与筛选线**：v5.2 出风格栅节距加密至 7.0 mm（外圈 24° 内倾），12 根辐条尾缘加厚至 2.0 mm，Idelchik 并联折算 `K_grille = 1.72`。取 1.03 安全系数：
  - 标定口径（`K_nozzle_delta = 0.00`）：$282.7 \times 1.03 = 291.2\text{ Pa} \le 295\text{ Pa}$；
  - 先验口径（`K_nozzle_delta = 0.03`）：$285.7 \times 1.03 = 294.2\text{ Pa} \le 295\text{ Pa}$；
  - 对应采购筛选线定为 **≥ 295 Pa @ 500 m³/h 且 ≤ 80 W**（FLH175P-A2 像素标定 299.1 Pa 通过）。

### 3. 结构模态与双共振避让（CalculiX C3D10 + 12-DOF 梁 FEM）

1. **`P04` 电机吊座一阶模态**：v3 CalculiX 实体 FEM 算得最差 PETG 基频 `f1_worst = 140.17 Hz`（标称 150.54 Hz）。按 $f_1 \ge 2.5 \times f_{\text{rot}}$ 留出余量，固件默认将最高转速限在 **85%（3315 RPM）/ FG 实测限速 ≤ 3350 RPM**（$2.5 \times 55.8 = 139.6\text{ Hz} \le 140.17\text{ Hz}$；实测超过 3500 RPM 时即时以 -6%/200ms 回调）。v5.2 补回 6 片下部 45° 加强筋并加厚辐条与支板尾缘以对冲顶置 `P05a/b` 负载，但 100%（3900 RPM）仍默认锁闭，需装齐电控仓后用 `phyphox` 敲击确认 `f1 ≥ 162.5 Hz` 再手动解锁。
2. **`P03` 外筒与导叶内环**：按 Donnell-Mushtari 薄壳理论，4 mm 外圆柱壳最低呼吸/椭圆模态在 670–1555 Hz，远离 100% 的 `1×BPF = 455.0 Hz`（85% 为 386.8 Hz）。导叶内护环的周向扭转模态在 v3 实体 FEM 中位于 405–451 Hz，需风机到货后重跑 v5.2 `sim3` 并实机扫频核对。
3. **3×M6 塔身 12-DOF 梁 FEM（[`sim3_tower_v5_beam_fem.py`](sim/sim3_tower_v5_beam_fem.py)）**：求解器先与 v3 CalculiX C3D10 对标，最大误差 ≤ 1.02%（T3/T4 侧摆 ≤ 0.11%）；随后直接读取 v5.2 全部机头 STL 做四面体积分，得到真实机头质量 **3.684–4.200 kg**（`V_PETG = 2401.86 cm³`），跨 `h=293/310` 锁定两个摇摆共振带：
   - **Band 1：`[590, 980]` RPM**（覆盖软海绵侧摆 699.7–756.4 RPM 与紧卡口扭转 724.5–850.4 RPM）；
   - **Band 2：`[1180, 1760]` RPM**（覆盖紧配滤芯侧摆 1393.8–1506.6 RPM 的 ±15% 区间 `[1184.7, 1732.6]`）；
   - 5 个预设档位均落在共振带外，升/降速经过这两个区间时，固件斜坡自动由 15%/s 提速至 30%/s（6.0%/200ms），将 Band 2 穿越时间压到约 0.48 s。

### 4. 六档工况参数表

> 基准条件：假设 $\eta_{\text{inst}} = 0.80$、FLH175P-A2 像素标定曲线、`K_grille = 1.72`、默认 304 钢网 `K = 0.30`。保守下限同时叠加 OpenFOAM 格栅 24° 偏转全压损（31.57 Pa）与风机曲线 -12% 折减。

| 档位 | PWM | 标称转速 [RPM] | 钢网新芯 [m³/h] | 钢网中期 ×1.5 [m³/h] | 钢网末期 ×2 [m³/h] | 电功率 [W] | 预估声压 [dBA] | 备用 PETG 新/末 [m³/h] | 保守下限 新/末 [m³/h] | 避振与限速状态 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Sleep | 28% | 1092 | 118.5 | 99.3 | 84.4 | 3.5 | 46.4 | 113.9 / 82.4 | 109.0 / 76.4 | 位于 Band 1/2 中间走廊（980..1180） |
| Low | 48% | 1872 | 233.9 | 209.6 | 188.2 | 9.7 | 58.1 | 223.6 / 181.6 | 218.0 / 172.4 | 高于 Band 2 上沿 +112 RPM |
| Mid | 62% | 2418 | 315.7 | 289.2 | 265.4 | 18.6 | 63.6 | 301.3 / 255.2 | 295.6 / 244.8 | 白天常用档 |
| High | 76% | 2964 | 397.4 | 369.6 | 343.7 | 32.4 | 68.0 | 379.3 / 329.8 | 373.5 / 318.8 | 高风量档 |
| Boost | 85% | 3315 | 450.0 | 421.5 | 394.4 | 44.3 | 70.5 | 429.5 / 378.1 | 423.8 / 366.7 | 默认上限（≤ 3350 RPM） |
| Unlock | 100% | 3900 | 537.6 | 508.1 | 479.4 | 70.3 | 74.0 | 513.2 / 459.0 | 507.5 / 447.1 *(中期 476.1)* | 默认锁闭，需敲击实测 `f1 ≥ 162.5 Hz` 解锁 |

关于夜间超低速：也单独算过 13–15% PWM（507–585 RPM，低于 Band 1）的可行性——新芯风量只有 38.0–47.7 m³/h（末期 23.0–29.6 m³/h），理论声压仍有 31.0–33.5 dBA，且容易落入工业 BLDC 15–25% 的换相死区，叠加双滚珠轴承底噪听感并不理想。因此固件里做了 `Bedtime 15m`：睡前 15 分钟以 450 m³/h 快速净化，到点自动关机，入睡后保持 0 dBA（一期配米家智能插座定时断电同理）。

### 5. 电气与安全设计（几处容易踩坑的细节）

| 常见坑点 | v5.2 处理方式 | 原因 |
|---|---|---|
| 40V `1N5822` 肖特基 | 改用 60V/3A `SB360` / `SR360` / `SS36`，主母线并 470 µF / 50 V 电解电容 | `SMBJ28A` 浪涌钳位峰值达 45.4 V，40V 器件耐压不足；母线电容同步保护 40V 耐压的 INA226。 |
| 3.3V 直驱 + `1N5819` 互锁 | 统一改为 5V + `2N7002` 低侧互锁（全机用 2 颗 `2N7002`） | 避免 3.3V 欠驱导致 P-MOS 半导通发热，也避开 `1N5819` 在 60°C 仓内的反向漏电误判；抬盖硬件直接断 24V。 |
| 智胜 INA226 红板负极接法 | 蓝 `INPUT+` 进、绿 `OUT+` 出；悬空蓝 `INPUT-` 与绿 `OUT-`，只接 5 针排针 `GND` 到 `WAGO-D` | 实拍确认分流电阻跨接在 `INPUT+` 与 `OUT+` 之间，接绿 `OUT-` 会 24V 短地；经负极端子走地电流可能烧断板上 `0805 0Ω` 电阻。 |
| `M4×12` 吊装风机 | 改用 4× `M4×10` + 弹垫 + DIN 125 Ø9 mm 标准平垫（配 ≥ 150 mm 长 3 mm 球头内六角扳手） | 风机图纸标注盲孔限深 6.0 mm，`M4×12` 伸入 6.2 mm 会顶到定子绕组；加大平垫放不进 10.2 mm 调整槽。 |
| UL 4A 保险丝 / 拧螺丝 DC 头 / 旋钮关机满转 | 改用 IEC 60127-2 `T4A` 欧标慢断保险 + 18AWG 一体注塑 5A DC5525 + 机外 10A 总开关统断 | UL 4A 高温降额后易误熔；拧螺丝 DC 头跑 3A 易发热融壳；机外总开关同时切断风机与调速板电源，避免 PWM 悬空满转。 |

**物料参考成本**（按 [`bom/bom.csv`](bom/bom.csv) 常规价核算，不含家中已有紫芯、ESP32 与工具；4 卷 PETG 按 ¥111.20 计）：
- **一期（纯旋钮免焊接）**：硬件 ¥438.83（加米家智能插座 ¥467.83；含 4 卷 PETG + 副厂紫芯 ¥591.93 / 原厂紫芯 ¥689.53）→ [一期速查手册](electrical/phase1_no_esp32_quickstart.md)
- **二期（免焊 4 模块 ESP32，无 PM2.5）**：硬件 ¥497.13（含耗材 + 副厂芯 ¥650.23 / 原厂芯 ¥747.83）→ [二期免焊接线手册](electrical/solder_free_wiring_guide.md)
- **二期满配（加攀藤 PMS5003）**：硬件 ¥557.13（含耗材 + 副厂芯 ¥710.23 / 原厂芯 ¥807.83，降压需 ≥ 1.5A / 60V，如 LM2596HVS-5.0 或 TPS54260）

<details>
<summary>展开查看：一期（纯旋钮）与二期（免焊 4 模块 ESP32）完整接线图</summary>

#### 一期：纯旋钮版（[`electrical/phase1_wiring_diagram.png`](electrical/phase1_wiring_diagram.png)）
![一期纯旋钮接线图](electrical/phase1_wiring_diagram.png)

#### 二期：免焊 4 模块 ESP32-WROVER-IE 版（[`electrical/solder_free_wiring_diagram.png`](electrical/solder_free_wiring_diagram.png)）
![二期免焊 4 模块接线图](electrical/solder_free_wiring_diagram.png)

</details>

---

## 当前限制与待实测项

1. **大件 CFD 与实体模态待风机复尺后重跑**：3×M6 塔身模态已按 v5.2 真实 STL 重算完成，但 OpenFOAM 出风 CFD（`sim2`）以及计入 `P05a/b` 负载的 `P04`/`P03` 3D 实体模态（`sim3a`）仍沿用 v3 基准，需等风机实物到货卡尺复测叶片数、出口角 `β2` 和实重后再复算。
2. **创泽规格书存在 -12.6% 相似律偏差**：同一详情页上 3900 RPM（645 Pa）与 4480 RPM（744 Pa）按转速平方换算偏差 -12.6%（3900 档静压偏乐观 +14.4%，BEP 静压效率 62.3%）。下单前建议先按 [`bom/bom.md §5.1`](bom/bom.md) 里的 5 个问题向客服索要实测曲线，并确认发 3.0A / 72W 版而非 4.5A / 108W 版。
3. **声学与堵芯监测边界**：表中 dBA 为基于 74 dBA 标称与转速五次方律的估算值，非消声室实测；装齐整机并用 `phyphox` 敲击确认 `P04` 一阶频率 `≥ 162.5 Hz` 之前，保持默认 85% / 3350 RPM 限速即可。另外后倾叶轮在 50–90% 区间滤芯变脏时电功率仅波动 -1.67% ~ +1.65%，滤芯寿命以累计加权小时数为主，INA226 主要负责过流和堵转保护。

---

## 打印与装配（拓竹 A1 256³ mm）

![拓竹 A1 排盘参考](renders/a1_print_plates.png)

### 建议分三批打印

| 批次 | 零件 | 说明 |
|---|---|---|
| 第一批（可直接开打） | `P01_base` · `P05a_pod_base` · `P05b_pod_lid`（白/半透明 PETG）· `P05c_knob` · `P06_bayonet_lug ×3` · `P07_tpu_foot ×3` *(或买 ¥3 硅胶垫)* · `P09_wire_cover` · `P10_module_tray` | 不依赖风机和滤芯实测尺寸，可先打完。 |
| 第二批（量滤芯后打） | `P08_interlock_bracket` | 量一下滤芯顶圈硬边半径（基准 96.0 mm），有偏差改 `params.json` 重导这个 2.1 cm³ 小件。 |
| 第三批（风机复尺后打） | `P02_seal_bellmouth` *(含 `P02b`)* · `P03_housing_vanes` · `P04_grille_fairing_hub` | 风机到货卡尺核对 `d2 / h / lip_id / PCD / thread_depth` 与叶片数（若为 9 叶将 `vane.n` 改 13），台架测完 PWM 开路电压与 FG 峰值后再打三大件。 |

### 拓竹 A1 切片建议

- 墙体生成器选 **Arachne**，保证 `P04` 1.2 mm 格栅环、导叶尾缘与 `P05b` 0.8 mm 均光壁不断层。
- `P01 / P02 / P03 / P04` 外径为 246 mm，距 A1 床边只有 5 mm，不要开普通外 Brim；改用**内 Brim + 四角局部鼠耳**，热床 75–80°C、避开直吹，防止边缘翘曲。
- `3× P06_bayonet_lug` 单独一盘，侧放且让 38.9 mm 较长边沿 Y 轴（热床前后运动方向）摆放，减少高窄件倾倒风险。
- `P05b_pod_lid` 建议用白色或本色半透明 PETG，配合 0.8 mm 顶壁透光最均匀（深色料基本不透光）。

---

## 扩展与二创

整套文件按参数化模块化方式组织，欢迎按自己的需求改件或提交实测数据：

- **单一参数源**：更换不同尺寸风机、其他高度滤芯（293 / 310 / 第三方）或不同叶片数，改 [`config/params.json`](config/params.json) 后按 [`CONTRIBUTING.md`](CONTRIBUTING.md) 跑一遍脚本，即可重导 15 件 STL、几何 QA、1D/FEM 仿真并同步进 ESPHome 固件。
- **开放式顶部电控仓**：`P05a/P05b` 提供 Ø118.4 × 70.4 mm 敞口空间与 `P10` 分层托盘，一期纯旋钮免焊上手，二期不重打主壳即可换装 `ESP32-WROVER-IE` / `ESP32-C6`（Matter/Thread）/ `ESP32-S3`（圆形屏），并预留了 I2C / UART 通道挂接 `PMS5003`、`SGP41`（VOC）或 `SCD41`（CO₂）。
- **外部静区与 PCB 基线**：外壳留有 `r = 118..123 mm` 外罩静区，方便二创布艺或金属冲孔静音外罩，也可扩展为双滤芯中腰塔机；[`electrical/purifier_ctrl.kicad_sch`](electrical/purifier_ctrl.kicad_sch) 保留了 ERC 0 错 0 警的 KiCad 原理图基线，方便继续迭代单板 SMT。

复现命令、外接口尺寸约定与实测回传模板见 [`CONTRIBUTING.md`](CONTRIBUTING.md)；代码与脚本采用 MIT 协议，3D 模型、电路图与文档采用 CC BY-SA 4.0 协议，详见 [`LICENSE`](LICENSE)。

---

## 目录索引

| 路径 | 内容 |
|---|---|
| [`config/params.json`](config/params.json) | 唯一参数源（`v5.2.0`，SHA-256 `f57a7e8ac2902cfd07704c52fd808796846727c27481f0d6bf55e9ccf235a4ce`） |
| [`stl/h293/`](stl/h293/) · [`stl/h310/`](stl/h310/) | 15 件无支撑 STL（分别对应 293 mm 经典紫芯与 310 mm 4 Lite，含 `manifest.json`） |
| [`cad/generate_purifier.py`](cad/generate_purifier.py) · [`cad/verify_geometry.py`](cad/verify_geometry.py) | Blender 5.3 参数化建模脚本与几何/射线/装箱检查脚本 |
| [`cad/geometry_qa_report.md`](cad/geometry_qa_report.md) · [`cad/rod_length_table.md`](cad/rod_length_table.md) | 几何检查报告与 M6 通丝杆长度对照表 |
| [`sim/report.md`](sim/report.md) · [`sim/sim1_network_pq.py`](sim/sim1_network_pq.py) · [`sim/sim3_tower_v5_beam_fem.py`](sim/sim3_tower_v5_beam_fem.py) | 气动与结构仿真报告、1D 阻力网络求解器、3×M6 塔身 12-DOF 梁 FEM 与 [`sim/charts/`](sim/charts/) |
| [`electrical/phase1_no_esp32_quickstart.md`](electrical/phase1_no_esp32_quickstart.md) · [`electrical/phase1_wiring_diagram.png`](electrical/phase1_wiring_diagram.png) | 一期纯旋钮版装机手册与接线图 |
| [`electrical/solder_free_wiring_guide.md`](electrical/solder_free_wiring_guide.md) · [`electrical/solder_free_wiring_diagram.png`](electrical/solder_free_wiring_diagram.png) | 二期免焊 4 模块 ESP32 手册与接线图 |
| [`electrical/electrical_design.md`](electrical/electrical_design.md) · [`electrical/purifier_ctrl.pdf`](electrical/purifier_ctrl.pdf) · [`electrical/purifier_ctrl.kicad_sch`](electrical/purifier_ctrl.kicad_sch) | 进阶定制 PCB 参考（v3 KiCad 基线，升级说明见文档顶部） |
| [`firmware/purifier.yaml`](firmware/purifier.yaml) · [`firmware/state_machine.md`](firmware/state_machine.md) · [`firmware/test_state_machine.py`](firmware/test_state_machine.py) | ESPHome 固件、状态机说明、参数同步脚本 [`sync_params.py`](firmware/sync_params.py) 与 37 项单测 |
| [`bom/bom.md`](bom/bom.md) · [`bom/bom.csv`](bom/bom.csv) · [`bom/taobao_live_verified.md`](bom/taobao_live_verified.md) · [`bom/lcsc_live_verified.md`](bom/lcsc_live_verified.md) | 物料清单（含风机询价 5 问）、机读 CSV 及实查核价记录 |
| [`renders/`](renders/) | 实景图、A1 排盘图、静态工程图与 4 张动态 GIF |
| [`docs/`](docs/) | 早期阶段蓝图与对抗审查修改记录 |
| [`CONTRIBUTING.md`](CONTRIBUTING.md) · [`LICENSE`](LICENSE) | 参数化复现与二创指南、MIT + CC BY-SA 4.0 双开源协议 |
