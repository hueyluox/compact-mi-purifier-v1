# `compact-mi-purifier-v1` — 紧凑高风压米家紫芯 500 级 DIY 空气净化器

**`v5.2.0` · Physical Assembly & Electrical Safety Hardened · Single-Source Parametric Engineering Build**

![compact-mi-purifier-v1 桌面实景效果图](renders/preview_lifestyle.jpg)

| 工程铭牌项 | 冻结基线实测 / 实算规格（`v5.2.0`） |
|---|---|
| **唯一参数单源** | [`config/params.json`](config/params.json) · `SHA-256` `f57a7e8a…a4ce`（完整校验码见文末） |
| **整机包络尺寸** | **`Ø246 × 601 mm`**（至电控仓 `581.9 mm` / 至旋钮顶 `600.9 mm`，占地约米家 4 Pro 一半；同步兼容 4 Lite `h=310 mm`） |
| **核心风量性能** | **`450.0 m³/h`** `@ 85%` 默认模态安全上限（`3315 RPM / 44.3 W`） · **`537.6 m³/h`** `@ 100%` 解锁满速（`3900 RPM / 70.3 W`） |
| **增材制造规格** | **15 件 100% 免支撑** PETG / TPU 95A（全部 `≤ 246 mm`，适配拓竹 A1 `256³ mm`；门禁 5A 0 碰撞 / 0 非流形 / 0 漏缝） |
| **电控升级路线** | **一期**：纯旋钮 0 焊接 0 刷机（硬件不含耗材/滤芯 `¥438.83`） → **二期**：免焊 4 模块 `ESP32-WROVER-IE` + Home Assistant（`¥497.13`） |
| **工程质量门禁** | **双模型对抗审计闭环** · CAD 6 项射线/装箱硬门禁 **ALL PASS** · ESPHome 7 状态机 **`37/37` 单元测试 PASS** |

---

## 为什么要按工业风机的方法重做一台 DIY 净化器？

之前用拓竹 A1 打过 MakerWorld 上好几个“米家紫芯顶上扣个 `12025` 机箱扇”的壳子，也折腾过淘宝 Nidec 拆机无刷电机。实际用下来只有两种结局：

1. **风软得像玩具**：电脑机箱扇天生为低阻机箱通风设计（最大静压约 `35 Pa`），扣到真实 HEPA 滤芯上压力瞬间崩盘，风量塌缩到 **`77.5 m³/h`**——听着很安静，其实基本没在换气；
2. **折腾到怀疑人生还埋安全雷**：拆机无刷电机的 3 根相线配航模电调高频啸叫、接线一团乱麻，甚至普通 4 线工业风机如果只拧旋钮断掉调速板电源、没断风机 24V，PWM 悬空瞬间就会以 `3900 RPM` 满速暴走。

痛定思痛，干脆放下“凑合能转”的思路，按正经工业风机、流体力学与结构模态的办法重做一台：
- **占地只有米家 4 Pro 一半**（`Ø246 × 601 mm` 外露滤芯紧凑塔式结构）；
- **拓竹 A1 全免支撑打印**（15 件全部 `≤ 246 mm`，所有悬垂严格控制在 `≤ 45°`）；
- **真刀真枪摸到 500 CADR 级**（`FLH175P-DC24V A2` 后倾离心风机，像素标定 `@500 m³/h = 299.1 Pa`）；
- **一期纯旋钮 15 分钟安全开吹，二期免焊直插 `ESP32` 接入 Home Assistant**，且顶部双件开放式电控仓与外壳外罩静区为社区二创留足了全部空间。

---

## 一、动态结构拆解与 10 秒换芯机制

| 15 件全免支撑爆炸装配 | 10 秒 20° 螺旋卡口换芯 & 硬件安全互锁 |
| :---: | :---: |
| ![15 件爆炸装配动图](renders/anim_exploded_assembly.gif) | ![10 秒 20° 卡口换芯与安全互锁动图](renders/anim_bayonet_swap.gif) |

### 为什么每个零件长成现在这样？（15 件设计意图一览）

| 零件代号（`stl/h293/` & `stl/h310/`） | 数量 / 耗材 | 为什么这么设计（不是拍脑袋画壳） |
|---|---|---|
| **`P01_base`** | 1 / PETG | 底座兼 3×M6 丝杆锚固基座（座高 `15 mm` / 立柱凸台 `31 mm`），双螺母夹死丝杆且底端缩进 `1.21 mm` 不刮桌面；`DIN 9021 Ø18` 大垫片**只允许装在这件上下两面**。 |
| **`P02_seal_bellmouth`** | 1 / PETG | 密封面朝下贴热床打印（实测 `288` 顶点平面度误差 **`0.0 mm`**），压紧滤芯海绵 `1.58 mm`（35% 压缩率）杜绝旁通漏风；45° 自支撑集流喇叭口平滑贴合叶轮唇口（径向间隙 `2.50 mm` / 轴向搭接 `2.50 mm`）。 |
| **`P02b_mesh_retainer`**<br>*(备用 `P02b_petg_guard_11spoke`)* | 1 / PETG | **为什么底部装 ¥3 304 钢网而不是纯打印细栅？** 1.25 mm 纯打印细环一掰就断且压损高；`P02` 底面做 `Ø131 × 3.2 mm` 内止口，用 `1.4 mm` 压环平齐压入 `Ø130 mm` 5 mm 孔 `Ø0.5 mm` 丝 304 钢网（净夹缝 `1.8 mm` 零凸出），防手指同时净省 **`38.4 Pa`**（钢网未到时可先打备用 11 辐条护栅，最大净缝 `5.2 mm`）。 |
| **`P03_housing_vanes`** | 1 / PETG | 筒壁加厚至 **`4.0 mm`**，内嵌 **15 片**与 7 叶叶轮互质的静导叶，前缘抬升至 `Z = 88..128 mm` 彻底避开真实叶轮背板（`Z = 70.5 mm`，实测留出 `+5.08 mm` 轴向净空）；外壁开 45° 燕尾走线槽。 |
| **`P04_grille_fairing_hub`** | 1 / PETG | 倒放顶面贴热床打印（电机贴合面 `261` 顶点平面度 `0.0 mm`）；**恢复 6 片下部 45° 吊管加强筋**并全面加厚吊管/整流锥/扩压支板/辐条尾缘（`7.5 / 3.5 / 4.2 / 2.0 mm`）对抗顶部电控仓负载；8 处 `9.2×20 mm` 法兰扳手窗经 `1064` 条射线扫描确认 **`0` 处穿入风道**（最薄实心背墙 `3.5 mm`）；电源口改外装双孔法兰 `GX16-2F` + `25.1 mm` 背后深腔。 |
| **`P05a_pod_base` + `P05b_pod_lid`** | 各 1 / PETG *(顶盖推荐白/半透明)* | **为什么 `P05` 拆成上下两件而不是一体倒扣？** 一体盲壳等于“造瓶中船”，杜邦线、模块和烙铁根本伸不进去。v5.2 拆成敞口底筒（内径 `Ø118.4 mm`、净内深 `70.4 mm`、4×M3 锁死在 `P04`）+ 可拆顶盖（`0.8 mm` 均光薄壁柔化灯环 + `1.8 mm` 轴壁吃满 M7 短牙），维护开盖即达，`Ø7 mm` 烙铁 0° 垂直压入全部热熔螺母零干涉。 |
| **`P05c_knob_{D6,knurled6}`** | 选 1 / PETG | 双旋钮直配：二期 `EC11` 半轴用 `D6`，一期 `CNY-FA5-PRO` 梅花/圆轴用 `knurled6`（含 1 颗 `M3×6` 顶丝）。 |
| **`P06_bayonet_lug`** | 3 / PETG | **侧放打印**让 20° 螺旋坡受力沿层纹连续；内藏真 **`1.2 mm` 悬臂弹性卡槽**（越过 `-1.4°` 卡点手感明确锁死）与 `15.55 mm` 双螺母深腔；**顶部严禁装 Ø18 大垫片**，只用光滑无齿 `DIN 6923` M6 法兰螺母（`OD 14.2 mm`）+ 尼龙防松螺母，换芯 10 秒拧转不啃 PETG，且全重由 3 根 M6 丝杆承担、**滤芯零承重**。 |
| **`P07_tpu_foot`** | 3 / TPU 95A | `Ø30 × 8 mm` 减振脚垫（不想换 TPU 料盘可直接贴 3 颗 ¥3 成品 `Ø30 mm` 硅胶脚垫）。 |
| **`P08_interlock_bracket`** | 1 / PETG | 固定 `KW11-3Z` 滚轮微动开关，精准压触滤芯顶沿 `r = 96 mm`；实测 0°→20° 螺旋扫掠 0 碰撞，抬盖硬件秒断 24V。 |
| **`P09_wire_cover`** | 1 / PETG | `0°` 悬垂平放打印，45° 燕尾滑插进 `P03` 外壁走线槽（`0.18 mm` 滑配，外缘 `r = 122.92 mm` 完全平齐壳体）。 |
| **`P10_module_tray`** | 1 / PETG | `Ø116 × 2.0 mm` 双层隔离托盘，从 `P05a` 顶口垂直直落安装（0 干涉），实现下层 24V 强电与上层 3.3V/5V 弱电物理分层；一期竖挂调速盒时不装。 |

---

## 二、流体力学、结构模态与安全电控（五大物理第一性原理）

> 下方所有数字均来自本仓库可一键复现的数值脚本与 JSON 总账（[`sim/report.md`](sim/report.md) · [`sim/sim1_results_calibrated.json`](sim/sim1_results_calibrated.json) · [`sim/sim3_tower_v5_results.json`](sim/sim3_tower_v5_results.json)），绝不夸大、绝不隐藏底线。

| 3D 剖视流场粒子轨迹 | 气动 P-Q 工作点匹配 & 双共振带快穿扫描 |
| :---: | :---: |
| ![3D 剖视流场粒子动画](renders/anim_airflow_cutaway.gif) | ![P-Q 匹配与双共振带快穿动画](renders/anim_pq_modal_sweep.gif) |

### 原理 1：为什么电脑风扇装 HEPA 必死？（压力失配定量证明）

米家圆柱筒芯的压阻遵循典型的 **Darcy-Forchheimer 多孔介质模型**（粘性阻力 + 惯性二次项）：

$$\Delta P_{\text{filter}}(Q) = aQ + bQ^2, \qquad a = 0.15\;\text{Pa}/(\text{m}^3/\text{h}),\quad b = 8 \times 10^{-5}\;\text{Pa}/(\text{m}^3/\text{h})^2$$

这意味着流量推到 `500 m³/h` 时，单单新滤芯本身就需要 `95.0 Pa`，积灰中期（`×1.5`）飙到 `142.5 Pa`，叠加顶孔、护网、导叶转向、扩压与出风格栅后系统总压损达 **`226.1 Pa`**（按保守安装系数 $\eta_{\text{inst}} = 0.80$ 折算，风机裸机静压至少要顶住 **`282.7 Pa`**）。把常见 DIY 候选风机放进同一套 v5.2 阻力网络联立求解，高下立判：

| 候选风机 | 类型 / 额定转速 | 裸机 `@500 m³/h` [Pa / W] | `≥295 Pa` 采购门禁 | `85%` 新芯 [m³/h] | **`100%` 新芯 [m³/h]** | `100%` 末期 `×2` [m³/h] | `100%` 标称声压 [dBA] | 物理诊断 |
|---|---|---:|:---:|---:|---:|---:|---:|---|
| `120_case`（12025 机箱扇） | 轴流 / 2000 RPM | `0.0` / 3.2 W | ❌ FAIL | 61.6 | **77.5** | 52.2 | 30.3 | 堵转静压仅 `35 Pa`，碰 HEPA 彻底塌缩 |
| `14038`（服务器暴力扇） | 高静压轴流 / 6000 RPM | `0.0` / 36.4 W | ❌ FAIL | 258.1 | **309.0** | 275.3 | **65.0** | 贴着轴流马鞍形失速区工作，高频尖啸 |
| `17569`（低转速离心，$\eta=0.84$） | 后倾离心 / 2800 RPM | `26.7` / 43.1 W | ❌ FAIL | 334.3 | 400.7 | 354.7 | 60.0 | 风压裕度严重不足 |
| `19069`（2800 RPM 典型） | 后倾离心 / 2800 RPM | `274.0` / 74.7 W | ❌ FAIL | 442.1 | 530.4 | 463.5 | 64.0 | 距 v5.2 `295 Pa` 硬门禁差 `-21 Pa` |
| **`FLH175P-DC24V A2`（像素标定）** | **后倾离心 / 3900 RPM** | **`299.1` / `72.0 W`** | **✅ PASS** | **`450.0`** | **`537.6`** | **`479.4`** | **74.0** | **唯一 200 元档过门禁，实算摸齐 500 级** |

### 原理 2：Idelchik 局部阻力、Wiesner 滑移叶栅（OpenFOAM v1912）与 `295 Pa` 防回归门禁

- **进风钢网（Idelchik 图 8-6 闭合推导）**：默认选用 `Ø130 mm` 5 mm 孔 `Ø0.5 mm` 丝 304 钢网，节距 $p = 5.5\text{ mm}$，开孔率：

  $$f = \left(\frac{5.0}{5.5}\right)^2 = 0.8264 \implies K_{\text{screen}} = 1.3(1 - f) + \left(\frac{1}{f} - 1\right)^2 = 0.2697 \xrightarrow{\text{Re 与压环折算 } \varnothing 128} \mathbf{K = 0.30}$$

  相比全打印 11 辐条 PETG 护栅（`K = 0.85`），在 `500 m³/h ×1.5` 工况净省 **`38.4 Pa`**（`226.14` vs `264.58 Pa`），100% 新芯白赚 **`+24.4 m³/h`** 风量。
- **Wiesner 滑移与 15 片互质导叶（OpenFOAM v1912 `simpleFoam` / `kOmegaSST`）**：对 7 叶后倾离心叶轮用 Wiesner 滑移公式 $\sigma = 1 - \sqrt{\sin\beta_2} / Z^{0.7} = \mathbf{0.8136}$（v3 基准 $\beta_2 = 32^\circ$）校核叶轮出口预旋角（`28.27°`），选定与 7 叶互质（$\gcd(7, 15) = 1$，避开 Tyler-Sofrin $m = 1$ 强单音）的 **15 片静导叶**（`LE 25° / TE -5°`）；v3 OpenFOAM 细网复算将格栅出口残余旋流压至 **`+0.47°`**（`≤ 10°`）、叶身附着率 **`98.57%`**、总压网格无关性差 **`1.57%`**（`< 5%`）。
- **加密 7 mm 格栅与 `≥ 295 Pa` 采购硬门禁**：v5.2 将出风格栅节距收紧至 **`7.0 mm`**（外圈 `24°` 内倾偏转）、12 根辐条尾缘加厚至 `2.0 mm`，Idelchik 并联折算 `K_grille = 1.72`。由此锁定双口径防回归采购门禁 **`≥ 295 Pa @ 500 m³/h 且 ≤ 80 W`**：
  - 标定版（`K_nozzle_delta = 0.00`）：$P_{\text{req}} = 282.7\text{ Pa} \Rightarrow \times 1.03 = \mathbf{291.2\text{ Pa}} \le 295\text{ Pa}$；
  - 先验版（`K_nozzle_delta = 0.03`）：$P_{\text{req}} = 285.7\text{ Pa} \Rightarrow \times 1.03 = \mathbf{294.2\text{ Pa}} \le 295\text{ Pa}$；
  - `FLH175P-DC24V A2` 实测曲线 `@500 = 299.1 Pa`，保留 `+4.1 Pa` 裕度通过（CLI 传入 `290 Pa` 立即抛 `AssertionError` 阻断回归）。

### 原理 3：三层结构模态与 Campbell 双避振体系（CalculiX C3D10 + 12-DOF 梁 FEM）

高转速塑料机身最怕的是“机械共振把噪音和疲劳放大十倍”。本机按 3 层结构分别设防：

1. **`P04` 电机吊座一阶模态（`2.5 × f_rot` 安全红线）**：v3 CalculiX 实体 FEM 测得最差 PETG 一阶基频 `f1_worst = 140.17 Hz`（标称 `150.54 Hz`）。按 $f_1 \ge 2.5 \times f_{\text{rot}}$ 判据，固件默认硬锁 **`85% (3315 RPM)` / 闭环 `≤ 3350 RPM`**（`2.5 × 55.8 Hz = 139.6 Hz ≤ 140.17 Hz`；实测 `> 3500 RPM` 时 `0 ms` 瞬时以 `-6%/200ms` 回调）。v5.2 已恢复 6 片下部 45° 加强筋并加厚吊管/支板/辐条以对冲顶部 `P05a/b` 负载，但 **3900 RPM（`100%`）默认锁闭，仅在装齐 `P05a/b` 与全部模块后用 `phyphox` 敲击实测 `f1 ≥ 162.5 Hz` 方可手动解锁**。
2. **`P03` 4 mm 外筒壳体（Donnell-Mushtari 薄壳）**：外圆柱壳最低呼吸/椭圆模态落在 **`670–1555 Hz`**，彻底避开 100% `1×BPF = 455.0 Hz`（85% 为 `386.8 Hz`）；同时坦诚提示导叶内护环周向扭转模态在 v3 中位于 `405–451 Hz`，需风机到货后重跑 v5.2 `sim3` 并台架扫频听诊。
3. **3×M6 整机塔身 12-DOF 梁 FEM（[`sim3_tower_v5_beam_fem.py`](sim/sim3_tower_v5_beam_fem.py)）**：求解器先对标 v3 CalculiX C3D10 实体网格，全模态最大误差 **`≤ 1.02%`**（`T3/T4` 侧摆 **`≤ 0.11%`**）；再直接对盘面 v5.2 双件 STL 做有符号四面体精确积分，得到真实机头质量 **`3.684–4.200 kg`**（`V_PETG = 2401.86 cm³`），跨 `h=293/310` 双高度锁定双共振避振带：
   - **Band 1：`[590, 980]` RPM**（包络 `T3` 软海绵侧摆 `699.7–756.4 RPM` 与 `T4` 紧卡口扭转 `724.5–850.4 RPM`）；
   - **Band 2：`[1180, 1760]` RPM**（包络 `T4` 紧配滤芯侧摆 `1393.8–1506.6 RPM` 的 `±15%` 完整区间 `[1184.7, 1732.6]`）；
   - 固件预设 5 档全部零碰撞，并在跨带瞬间自动将斜坡由 `15%/s` 提速至 **`30%/s`（`6.0%/200 ms`）**，将 Band 2 穿越耗时砍半至 `~0.48 s`。

### 原理 4：全 6 档精确量表（功耗、噪音与最坏底线全透明）

> 主基准：假设 $\eta_{\text{inst}} = 0.80$、`FLH175P-A2` 像素标定曲线、v5.2 `K_grille = 1.72`、默认 304 钢网 `K = 0.30`。**保守下限**同时叠加了 OpenFOAM 格栅 24° 偏转全压损（`31.57 Pa`）与厂家曲线 `-12%` 虚标余量。

| 档位 | PWM | 标称转速 [RPM] | 钢网新芯 [m³/h] | 钢网中期 `×1.5` [m³/h] | 钢网末期 `×2` [m³/h] | 电功率 [W] | 预估声压 [dBA] | 备用 PETG 新/末 [m³/h] | **保守下限 新/末 [m³/h]** *(31.6 Pa 格栅 + -12% 曲线)* | 避振与模态定位 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **Sleep** | **28%** | 1092 | **118.5** | 99.3 | 84.4 | **3.5** | **46.4** | 113.9 / 82.4 | **109.0 / 76.4** | 稳落 Band 1/2 洁净走廊（`980..1180`） |
| **Low** | **48%** | 1872 | **233.9** | 209.6 | 188.2 | **9.7** | **58.1** | 223.6 / 181.6 | **218.0 / 172.4** | 越过 Band 2 上沿 `+112 RPM` |
| **Mid** | **62%** | 2418 | **315.7** | 289.2 | 265.4 | **18.6** | **63.6** | 301.3 / 255.2 | **295.6 / 244.8** | 白天主力档 |
| **High** | **76%** | 2964 | **397.4** | 369.6 | 343.7 | **32.4** | **68.0** | 379.3 / 329.8 | **373.5 / 318.8** | 高风量快净档 |
| **Boost（默认上限）** | **85%** | 3315 | **450.0** | **421.5** | **394.4** | **44.3** | **70.5** | 429.5 / 378.1 | **423.8 / 366.7** | **默认安全封顶（`≤ 3350 RPM`）** |
| **Unlock（需敲击解锁）** | **100%** | 3900 | **537.6** | **508.1** | **479.4** | **70.3** | **74.0** | 513.2 / 459.0 | **507.5 / 447.1** *(中期 `476.1`)* | **默认锁闭！仅 `phyphox` 实测 `f1 ≥ 162.5 Hz` 可开** |

> **关于卧室静音的坦诚结论**：我们专门算过 `< 600 RPM`（`13–15%` PWM，`507–585 RPM`）超低速档——新芯风量仅 **`38.0–47.7 m³/h`**（末期 `23.0–29.6 m³/h`，换气 `< 1 ACH`），理论声压仍要 `31.0–33.5 dBA`，同时撞进工业 BLDC **`15–25%` 换相停转死区** + 双滚珠轴承机械底噪 + Band 1 下沿。因此固件内置了一键 **`Bedtime 15m`**：**睡前 15 分钟 `450 m³/h` 强净，时间到自动彻底关机，睡觉享受真正的 `0 dBA`**（一期同样可用米家智能插座定时断电）。

### 原理 5：全 60V 安全链与本质防呆电控（踩过的 5 个真坑）

| 常见 DIY 致命坑 | v5.2 本质防呆解法 | 为什么必须这么改 |
|---|---|---|
| 40V `1N5822` 肖特基 | 全线换 **60V/3A `SB360 / SR360 / SS36`** + **`470 µF / 50 V`** 主母线电容 | `SMBJ28A` 浪涌钳位峰值达 `45.4 V`，40V 管子会被击穿；母线大电容同步保护耐压 40V 的 `INA226`。 |
| 3.3V 直驱 + `1N5819` 互锁 | 统一升为 **`5V + 2N7002` 低侧互锁主方案**（全机 2 颗 `2N7002`） | 消除 3.3V 欠驱导致 P-MOS 半导通烧管，消除 `1N5819` 60°C 高温反向漏电误判；抬盖硬件 `< 40 ms` 秒断 24V。 |
| 智胜 `INA226` 红板照搬接负极 | 蓝 `INPUT+` 进、绿 `OUT+` 出；**彻底悬空蓝 `INPUT-` 与绿 `OUT-`**，只接 5 针排针 `GND` 到 `WAGO-D` | 实物丝印核验分流电阻在 `INPUT+` 与 `OUT+` 之间，接绿 `OUT-` 会直接 24V 短地炸板，借道负极端子会烧断板上 `0805 0Ω` 地电阻。 |
| `M4×12` + 加大平垫吊装风机 | 强制 **`4× M4×10`** + 弹垫 + **`DIN 125 Ø9 mm`** 标准平垫（配 `≥ 150 mm` 长 `3 mm` 球头内六角扳手） | 电机实拍图标注盲孔限深 `6.0 mm`，`M4×12` 伸入 `6.2 mm` 有顶穿定子绕组风险；加大平垫会卡死 `10.2 mm` 调整槽。 |
| `UL 4A` 保险丝 + 拧螺丝 DC 头 + 旋钮断电暴走 | 强制 **`IEC 60127-2 T4A` 欧标慢断** + **`18AWG` 一体注塑 5A DC5525** + **机外 10A 总开关统断** | `UL 4A` 在温升机壳内降额至 `3.0 A` 易满载误熔；¥3 拧螺丝 DC 头跑 3A 易融壳；机外总开关同步切断风机与调速板彻底杜绝悬空满转暴走。 |

**三条落地路线参考预算**（基于 [`bom/bom.csv`](bom/bom.csv) 真实常规价对账，不含家中已有紫芯/ESP32/工具；4 卷 PETG 按 `¥111.20` 计）：
- **一期纯旋钮零代码版**：新增动力/五金/电控 **`¥438.83`**（+米家插座 `¥467.83`；含 4 卷 PETG + 副厂紫芯 **`¥591.93`** / 原厂紫芯 **`¥689.53`**） → [速查手册](electrical/phase1_no_esp32_quickstart.md)
- **二期免焊 4 模块智能版（无 PM2.5）**：新增 **`¥497.13`**（含耗材 + 副厂芯 **`¥650.23`** / 原厂芯 **`¥747.83`**） → [免焊接线手册](electrical/solder_free_wiring_guide.md)
- **二期免焊满配版（+ 攀藤 `PMS5003`）**：新增 **`¥557.13`**（含耗材 + 副厂芯 **`¥710.23`** / 原厂芯 **`¥807.83`**，强制配 `≥ 1.5A` 60V 降压如 `LM2596HVS-5.0` / `TPS54260`）

<details>
<summary><strong>点击展开：一期（纯旋钮）& 二期（免焊 4 模块 ESP32）高清全彩接线图</strong></summary>

#### 一期：纯旋钮零代码安全版（[`electrical/phase1_wiring_diagram.png`](electrical/phase1_wiring_diagram.png)）
![一期纯旋钮高清接线彩图](electrical/phase1_wiring_diagram.png)

#### 二期：免焊 4 模块 `ESP32-WROVER-IE` 智能版（[`electrical/solder_free_wiring_diagram.png`](electrical/solder_free_wiring_diagram.png)）
![二期免焊 4 模块高清接线彩图](electrical/solder_free_wiring_diagram.png)

</details>

---

## 三、诚实边界与未标定项（Known Limits）

工程文档的价值不只在于写了什么，更在于明确标出**哪些东西还没经过实物台架确认**：

1. **`sim2` CFD 与 `sim3a` 大件实体 FEM 仍沿用 v3 基准，待风机到货复尺重跑**：整机 3×M6 塔身模态已由 [`sim3_tower_v5_beam_fem.py`](sim/sim3_tower_v5_beam_fem.py) 按真实 v5.2 STL 重算闭合，但 OpenFOAM 出风 CFD（`sim2`）与含 `P05a/b` 顶载的 `P04` / `P03` 内护环 3D 实体模态（`sim3a`）仍在等待实物到货实测真实叶片出口角 `β2`、叶片数（7 或 9）与实重后重跑。
2. **创泽 `FLH175P-DC24V A2` 规格书存在 `-12.6%` 相似律疑点**：同一张详情页里 `3900 RPM / 645 Pa` 与 `4480 RPM / 744 Pa` 按转速平方相似律推算存在 `-12.6%` 偏差（即 3900 档表称静压可能偏乐观 `+14.4%`，且 BEP 裸静压效率高达 `62.3%`）。**下单前请务必复制 [`bom/bom.md §5.1`](bom/bom.md) 的 5 句话向客服索要实测报告并防错发 4.5A 108W 版**；即便曲线真虚标 `-12%`，上表「保守下限」也已把最坏底线摊在明面上。
3. **真机声学与 `phyphox` 敲击为必经台架门禁**：本机所有 dBA 为基于 74 dBA 标称与转速五次方律的工程估算，非消声室实测；**在完整装齐 `P05a/b` + 内部模块 + 风机并用 `phyphox` 敲击确认 `P04` `f1 ≥ 162.5 Hz` 前，切勿解除 `85% / 3350 RPM` 限速**。此外 `FLH175P-A2` 在 50–90% 常用区堵芯功率变化仅 `-1.67% ~ +1.65%`，因此滤芯寿命监测以累计加权小时数 + PM2.5 衰减速度为主，INA226 主司过流/堵转硬保护。

---

## 四、分批打印与装机路线图（拓竹 A1 `256³ mm`）

![拓竹 A1 256×256mm 推荐排盘图](renders/a1_print_plates.png)

### 严守 3 批次打印顺序（避免风机/滤芯公差导致大件返工）

| 批次 | 零件清单 | 打印前置条件 |
|---|---|---|
| **Batch 1 — 首批可立即开打** | `P01_base` · `P05a_pod_base` · **`P05b_pod_lid`（白/半透明 PETG）** · `P05c_knob_{D6,knurled6}` · **`P06_bayonet_lug ×3`** · `P07_tpu_foot ×3` *(或省去买 ¥3 硅胶垫)* · `P09_wire_cover` · `P10_module_tray` | 零依赖，与风机和滤芯细微公差解耦，买好耗材当天就能先打完。 |
| **Batch 2 — 量完滤芯再打** | `P08_interlock_bracket` | 卡尺核对滤芯顶部硬边 `interlock_pad_r`（基准 `96.0 mm`），若有偏差改 `params.json` 重导这个 2.1 cm³ 小件。 |
| **Batch 3 — 风机到货复尺后再打** | `P02_seal_bellmouth` *(连同 `P02b_mesh_retainer` / `P02b_petg_guard_11spoke`)* · `P03_housing_vanes` · `P04_grille_fairing_hub` | 卡尺复核风机 `d2=176` / `h=68.5` / `lip_id=132.5` / `PCD=58` / `thread_depth=6.0` 与叶片数（若实测 9 叶把 `vane.n` 改 `13`），并完成台架通电验 `V_open` 与手转一圈测 `FG` 峰值后再打三大件。 |

### 拓竹 A1 切片 4 条铁律
1. **墙生成器必开 `Arachne`**：保证 `P04` 1.2 mm 格栅环、`P03` 导叶薄尾缘与 `P05b` 0.8 mm 均光灯壁连续挤出、零断层空洞。
2. **`Ø246 mm` 大底盘用「内 Brim / 四角鼠耳」**：`P01/P02/P03/P04` 紧贴 A1 `256 mm` 边距，开普通外 Brim 易越界报错；改用**仅内 Brim + 法兰外沿局部鼠耳**、热床 75–80°C、避直吹，稳压 PETG 零翘边。
3. **`3× P06_bayonet_lug` 侧放沿 Y 轴单盘排布**：让较长贴床面顺着龙门热床前后加速方向（Y 轴）摆放，彻底消除高窄件甩床翻倒风险。
4. **`P05b_pod_lid` 选白色或本色半透明 PETG**：配合 `0.8 mm` 均光薄壁，把 12 颗 `WS2812B`（限 ≤20% 亮度）柔化为均匀光环（深色耗材基本不透光）。

---

## 五、高度模块化与欢迎二创（Remix & Extensibility）

这台机器从第一行代码就按“**模块化开源平台**”而不是一次性雕塑来设计，欢迎硬核同好基于本仓自由二创：

1. **单源参数化 `config/params.json` 一键重算全仓**：更换风机直径、滤芯高度（`293` / `310` / 任意第三方芯）或叶片数，只需改 `config/params.json` 一个文件，即可顺次重导全部 15 件 STL、跑完 6 项射线/碰撞 QA、重算 1D 气动与 12-DOF 塔身模态，并用 `sync_params.py --apply` 一键同步进 ESPHome 固件。
2. **宽敞双件开盖电控仓 `P05a/P05b`（`Ø118.4 × 70.4 mm` 敞口）**：一期 0 焊接纯旋钮入门，二期免重打主壳体无损升级 `ESP32-WROVER-IE` + ESPHome + Home Assistant；仓内 `P10` 托盘与 I2C/UART 通道天然适配 **Matter / Thread (`ESP32-C6`)、Zigbee、激光 PM2.5 (`PMS5003`)、Sensirion `SGP41` VOC、`SCD41` CO₂ 或圆形 OLED 状态屏**。
3. **壳体外罩静区与双芯/定制 PCB 基线**：外壳保留了 `r = 118..123 mm` 干净外罩静区，可直接夹装**布艺/金属冲孔静音外罩**或上置消声风帽；核心风道支持扩展为**双滤芯中腰 750+ CADR 塔机**；仓库 [`electrical/purifier_ctrl.kicad_sch`](electrical/purifier_ctrl.kicad_sch) 已提供 ERC 0 错误 0 警告的 KiCad 原理图基线，可直接迭代为 `TI TPS54260` 单板 SMT 主板。

详细复现命令、外接口冻结契约与实测台架 PR 模板见 **[`CONTRIBUTING.md`](CONTRIBUTING.md)**；代码采用 **MIT**、硬件 CAD/电路/文档采用 **CC BY-SA 4.0** 双开源协议，详见 **[`LICENSE`](LICENSE)**。

---

## 六、仓库目录导航

| 目录 / 文件 | 用途与内容说明 |
|---|---|
| [`config/params.json`](config/params.json) | 唯一参数单源（`v5.2.0`，`SHA-256: f57a7e8ac2902cfd07704c52fd808796846727c27481f0d6bf55e9ccf235a4ce`） |
| [`stl/h293/`](stl/h293/) · [`stl/h310/`](stl/h310/) | 15 件全免支撑 STL（分别对应米家经典紫芯 `293 mm` 与 4 Lite `310 mm`，含 `manifest.json`） |
| [`cad/generate_purifier.py`](cad/generate_purifier.py) · [`cad/verify_geometry.py`](cad/verify_geometry.py) | Blender 5.3 参数化建模脚本 & 门禁 5A 几何/射线/装箱 QA 脚本 |
| [`cad/geometry_qa_report.md`](cad/geometry_qa_report.md) · [`cad/rod_length_table.md`](cad/rod_length_table.md) | 全 15 件几何验收报告（ALL PASS）& M6 通丝杆免锯直装/裁切对照表 |
| [`sim/report.md`](sim/report.md) · [`sim/sim1_network_pq.py`](sim/sim1_network_pq.py) · [`sim/sim3_tower_v5_beam_fem.py`](sim/sim3_tower_v5_beam_fem.py) | v5.2 气动与结构数值仿真终局报告、1D P-Q 阻力网络求解器、3×M6 塔身 12-DOF 模态 FEM 求解器及全部 JSON 总账与 [`sim/charts/`](sim/charts/) |
| [`electrical/phase1_no_esp32_quickstart.md`](electrical/phase1_no_esp32_quickstart.md) · [`electrical/phase1_wiring_diagram.png`](electrical/phase1_wiring_diagram.png) | **一期**纯旋钮零代码安全装机速查手册与高清接线彩图 |
| [`electrical/solder_free_wiring_guide.md`](electrical/solder_free_wiring_guide.md) · [`electrical/solder_free_wiring_diagram.png`](electrical/solder_free_wiring_diagram.png) | **二期**免焊 4 模块 `ESP32-WROVER-IE` 全 60V 安全链实操手册与高清接线彩图 |
| [`electrical/electrical_design.md`](electrical/electrical_design.md) · [`electrical/purifier_ctrl.pdf`](electrical/purifier_ctrl.pdf) · [`electrical/purifier_ctrl.kicad_sch`](electrical/purifier_ctrl.kicad_sch) | 进阶定制 PCB（v3 KiCad 原理图基线，ERC 0 错 0 警，升级事项见顶部说明） |
| [`firmware/purifier.yaml`](firmware/purifier.yaml) · [`firmware/state_machine.md`](firmware/state_machine.md) · [`firmware/test_state_machine.py`](firmware/test_state_machine.py) | ESPHome 2026.12 生产固件、7 状态机流转手册、参数同步脚本 [`sync_params.py`](firmware/sync_params.py) 与 `37/37` 自动化测试 |
| [`bom/bom.md`](bom/bom.md) · [`bom/bom.csv`](bom/bom.csv) · [`bom/taobao_live_verified.md`](bom/taobao_live_verified.md) · [`bom/lcsc_live_verified.md`](bom/lcsc_live_verified.md) | 完整采购清单（含 42 颗 M3 精确算账、风机必问 5 句客服话术）、机读 CSV 及淘宝/立创实拍核价档案（[`bom/taobao_shots/`](bom/taobao_shots/)） |
| [`renders/`](renders/) | 实景图、A1 排盘图、静态工程图（[`assembly_iso.png`](renders/assembly_iso.png) / [`exploded_view.png`](renders/exploded_view.png) / [`cutaway_airflow.png`](renders/cutaway_airflow.png)）与 4 张动态演示 GIF |
| [`docs/v4_1_adversarial_audit_findings.md`](docs/v4_1_adversarial_audit_findings.md) · [`docs/02-opus-stage2-blueprint.md`](docs/02-opus-stage2-blueprint.md) | 四路对抗式审计排雷档案（记录 v5.2 如何逐条清零全部 P0/P1）与早期阶段 2 架构蓝图归档 |
| [`CONTRIBUTING.md`](CONTRIBUTING.md) · [`LICENSE`](LICENSE) | 单源参数化复现与二创指南、MIT + CC BY-SA 4.0 双开源协议与安全免责声明 |
