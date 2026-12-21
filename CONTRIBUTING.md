# Contributing & Remix Guide — `compact-mi-purifier-v1`

欢迎给这台紧凑型 500 级空气净化器做二次创作、机型适配、结构优化或补齐实物台架实测数据。

本仓库不是“一堆静态 STL + 拍脑袋文字”，而是一套由 **`config/params.json` 单一参数源** 驱动的全链路工程流水线：改一个参数，3D 几何、射线/碰撞 QA、1D 气动网络、3×M6 塔身模态 FEM 与 ESPHome 固件参数都可以确定性重算并自动校验一致。

---

## 一、单源参数化复现流水线（改 1 个数，全链路联动）

> **核心原则**：绝不要手动去 `purifier.yaml` 或 Blender 里硬改尺寸数字。所有尺寸、公差、阻力系数与固件档位统一在 [`config/params.json`](config/params.json) 维护，由脚本向下游同步并记录 SHA-256 指纹。

### 环境前提
- **Blender `5.x`**（本项目冻结验证版本：`5.3.1`，使用 `MANIFOLD` 布尔求解器）
- **Python `3.10+`** 与 **[`uv`](https://docs.astral.sh/uv/)**（零全局污染，按需拉起 `numpy / scipy / matplotlib`）
- *(可选，仅改固件时)* **ESPHome `2026.12+`**

### 完整 5 步重导与自检命令（仓库根目录执行）

```bash
# 1. 修改 config/params.json 后，重导双高度全免支撑 15 件 STL（h=293 经典紫芯 & h=310 4 Lite）
blender --background --python cad/generate_purifier.py -- \
  --params config/params.json --filter-h 293 --out-dir stl/h293 --save-blend cad/purifier_assembly.blend
blender --background --python cad/generate_purifier.py -- \
  --params config/params.json --filter-h 310 --out-dir stl/h310

# 2. 运行门禁 5A：全 15 件流形/自相交/壁厚/悬垂 + 6 项反假绿射线/3D 装箱 + ±0.3 mm 公差与 20° 扫掠碰撞 QA
blender --background --python cad/verify_geometry.py -- --params config/params.json

# 3. 重算气动阻力网络（先标定版更新主图，再先验版交叉校核 295 Pa 门禁）与 3×M6 塔身 12-DOF 模态 FEM
uv run --with numpy --with scipy --with matplotlib python3 sim/sim1_network_pq.py \
  --params config/params.json --cfd-json sim/sim2_results.json --use-params-pwms --out-dir sim
uv run --with numpy --with scipy --with matplotlib python3 sim/sim1_network_pq.py \
  --params config/params.json --use-params-pwms --out-dir sim
uv run --with numpy --with scipy python3 sim/sim3_tower_v5_beam_fem.py \
  --params config/params.json --stl-dir stl/h293

# 4. 将新 params.json SHA-256 与风速/脉冲/避振带同步回 ESPHome 固件，并跑齐 37 项状态机单元测试
python3 firmware/sync_params.py --apply
python3 firmware/sync_params.py --check
python3 firmware/test_state_machine.py

# 5. *(可选)* 验证 ESPHome 配置与 C++ 代码生成（无需真机）
esphome config firmware/purifier.yaml
```

> **提示**：如果你只改了某一个子系统的非几何内容（例如纯文档或纯固件逻辑），仍建议运行 `firmware/sync_params.py --check` 与 `firmware/test_state_machine.py` 确认零漂移。

---

## 二、外接口冻结契约（`Opus 5.5` 签字边界 — 二创免踩雷）

为了让不同玩家的改件（电控仓、旋钮、外罩、静音风帽、不同品牌传感器或底座）能像标准 DIN 模块一样互相直装，请尽量遵守以下已冻结的机械与电气外接口契约：

| 接口边界 | 冻结几何 / 紧固契约（单源对齐 `config/params.json` v5.2.0） | 为什么不能随便破 |
|---|---|---|
| **`P05a → P04`（电控仓对机头）** | 下沉段外径 `Ø95.6 mm`、下沉深 `25.0 mm`（对 `P04` 中心孔径向间隙 `0.70 mm`）；仓体外径 `Ø124.0 mm`、内径 `Ø118.4 mm`、总高 `76.0 mm`（净内深 `70.4 mm`）；底部 **4× `M3×10` 锁耳** 锁紧在 `P04`；内柱分布圆 `r = 50.0 mm` 配 `Ø4.0 mm` 热熔孔供 `P10`（`Ø116 mm`）顶口直落 | 保证一期纯旋钮与二期 ESP32 仓体、以及社区自制 Matter / 屏幕顶盖能 **零重打 `P04` 主大件** 直接互换 |
| **`P09 → P03`（互锁走线压盖对筒体）** | 45° 燕尾滑插槽（两侧滑配间隙 `0.18 mm`，锁紧量 `2.53 mm`），盖板外缘 `r_max = 122.92 ≤ 123.0 mm` 与 `P03` 外壁平齐，平放 `0°` 悬垂 | 保持 `r = 123.0 mm` 外圆轮廓绝对干净，绝不干涉后续外置装饰罩或吸音罩滑入 |
| **`P06 → M6`（卡口座对三通丝杆）** | 3 根 M6 通丝杆均布于 **`r = 113.0 mm`**（120°）；`P06` 钥匙孔 **`Ø16.4 mm`**、弧槽宽 `7.0 mm`、旋转 **`20°`** / 螺旋坡 `2.0 mm` + `-1.4°` 弹性悬臂卡点；顶部螺母腔净高 `≥ 15.0 mm`（实测 `15.55 mm`）；**顶部仅允许使用光滑无齿 `DIN 6923` M6 法兰螺母（`OD 14.2 mm`）+ `DIN 985` 尼龙防松螺母** | `Ø18 DIN 9021` 大垫片放顶部会直接卡死 `Ø16.4` 钥匙孔；保持 `r = 113 mm` 可兼容 `h=293`（成品 `300 mm` 杆）与 `h=310`（`317 mm` 杆）双高度滤芯 |
| **`P07 → P01`（脚垫对底座）** | `P01` 底座外径 `Ø246.0 mm`，座高 `base_seat_z = 15.0 mm`、立柱凸台高 `31.0 mm`（`DIN 9021 Ø18` 大垫片仅装在 `P01` 上下两面）；3× 脚垫槽 **`Ø30.0 × 8.0 mm`** | 保证底座丝杆底端缩进 `1.21 mm` 不刮桌面，同时可用打印 TPU 95A 或 ¥3 成品 `Ø30 mm` 硅胶脚垫直替 |
| **外罩静区 & 法兰止口** | 外筒外径 `Ø246.0 mm`（`r = 123.0 mm`），保留 **`r = 118..123 mm` 外罩静区**；`P02↔P03↔P04` 统一采用 8×M3 法兰 **`PCD 232.0 mm`** + `3.0 mm` 高止口（`0.35 mm` 径向间隙）+ `Ø1.5 mm` 实心硅胶条槽 | 方便社区直接夹装金属冲孔/布艺静音外罩，或把 `P04` 替换成自定义静音扩压风帽 |

---

## 三、社区二创方向清单（特别欢迎这些 PR / Remix！）

1. **不同风机与静音曲线适配**
   - **`taiju SW220HD2-2700` 静音版**：24V / 72W / 2700 RPM / `69 dBA` / `~280 Pa @ 500 m³/h`，4-M4 孔距同为 `Ø58 mm`，只需在 `params.json` 将外径适度扩径（或做 256 mm 极限薄法兰版）即可用低转速换取大幅降噪。
   - **德国 `ebm-papst RER190` 拆机版** 或 **`SW190HD2-4050` 160W 极限版**：提供对应 P-Q 曲线 JSON 与叶轮实测参数；若选用 **9 叶叶轮**，务必将 `vane.n` 改为互质 **`13`**（`gcd(9, 13) = 1`）。
2. **滤芯生态与双芯高塔变体**
   - **米家 4 Lite（`h = 310 mm`）实装验证**：当前已内置 `stl/h310/` 与 `317 mm` 丝杆表，欢迎提交实物卡尺复尺数据。
   - **双滤芯中腰 750+ CADR 塔机**：复用本机 `P03/P04/P05` 气动核心，上下对吸两颗滤芯，大幅压低滤芯压损与噪音。
   - **桌面小钢炮（Ø140 / Ø175 迷你滤芯）**：按同等 Darcy-Forchheimer + Idelchik 方法缩放参数表。
3. **声学与工业设计外设**
   - **外置静音外罩 / 上置亥姆霍兹消声风帽**：利用 `r = 118..123 mm` 外罩静区或 `P04` 上法兰做吸音导流罩，降低 `FLH175P` 3000+ RPM 时的中高频气动噪音。
   - **磁吸或快拆初效预过滤网套**：延长 HEPA 滤芯寿命并降低后期阻力爬升。
4. **电控与智能家居生态扩展（`P05a/P05b` 开放式电控仓）**
   - **Matter / Thread / HomeKit / 涂鸦 / 米家接入**：`P05a` 拥有 `Ø118.4 × 70.4 mm` 敞口空间与 `P10` 双层托盘，可无痛替换为 `ESP32-C6`、`ESP32-S3`（带圆形 LCD 屏替换旋钮）或 Zigbee 模组。
   - **多传感器环境站**：在 `P10` 预留的 I2C / UART 通道挂接 `PMS5003`（激光 PM2.5）+ Sensirion **`SGP41`**（VOC/NOx）+ **`SCD41`**（真 CO₂），并做侧置采样风道。
   - **v5.2 定制双层 PCB（基于 `electrical/purifier_ctrl.kicad_sch`）**：将 v3 KiCad 基线升级为 `IEC T4A` + `TI TPS54260`（`C51800` 避开 `K78U05` 断货高价）+ `5V + 2N7002` 低侧互锁 + `BAT54S C19726` + `C5 1210` + 匹配 `P10` 孔位的单板方案。

---

## 四、实测台架数据 PR 模板（欢迎帮社区补齐 `todo_measure_fields`！）

本仓库在 `config/params.json` 的 `todo_measure_fields` 中坦诚标明了 18 项待实物台架标定的参数。如果你已经买到风机/滤芯并完成了实测，欢迎开 Issue 或 PR 贴入以下实测表：

```markdown
### 台架实测回传数据（Bench Verification Report）

- **风机实际型号 / 店铺 / 批次**：例如 `创泽 FLH175P-DC24V A2`（24V / 3.0A / 72W）
- **滤芯型号**：例如 `小米经典紫芯 MCR-FLG`（原厂 / 副厂）

#### 1. 卡尺与电子秤复尺
- 风机实称净重：`____ kg` | 叶轮叶片数：`__ 片` | `d2 / h / lip_id / PCD`：`___ / ___ / ___ / ___ mm`
- 电机 M4 盲孔实测深度：`___ mm` | `M4×10` 装配后剩余安全余量：`___ mm`
- 滤芯实测：`OD ___ mm` / `H ___ mm` / `顶孔 Ø___ mm` / 海绵 `ri~ro ___~___ mm`, 自由厚 `___ mm`

#### 2. 电气与信号实测
- 单独上 24V 测黄线（PWM）开路电压 `V_open`：`___ V`；`0% PWM` 行为：停转 / 怠速 `___ RPM`；悬空行为：满转 / 停转
- 上 24V 手慢转叶轮 360° 测白线（FG）峰值电压：`___ V`；实测 `pulses_per_rev`：`2 / 3`
- 实测最低可冷启动/稳转 PWM：`___ %`（对应 `___ RPM`）

#### 3. 整机敲击模态（`phyphox` Audio Spectrum，含 `P05a/P05b` + 模块全装齐）
- 敲击 `P04` 实测一阶主峰 `f1`：`___ Hz`（`≥ 162.5 Hz` 方可安全解锁 3900 RPM）
- 扫频听诊共振带实测：Band 1 `___–___ RPM` | Band 2 `___–___ RPM` | 2900–3900 RPM 有无纯音峰：有/无（`___ Hz`）

#### 4. 整机风速与 1 米噪音实测（可选，附测试仪型号）
| 档位 (PWM) | 实测 RPM | 实测电功率 (W) | 出口风速均值 / 推算风量 (m³/h) | 1m 处 A 计权噪音 (dBA, 注明本底) |
|---|---:|---:|---:|---:|
| Sleep (28%) | | | | |
| Low (48%) | | | | |
| Mid (62%) | | | | |
| High (76%) | | | | |
| Boost (85%) | | | | |
| *(如已解锁)* 100% | | | | |
```

---

## 五、提交 PR 前 5 项硬自检

1. **零绝对路径与个人隐私**：确保新增或修改的 `.md` / 代码中不含 `/Users/...`、`C:\...` 或个人 Wi-Fi 密码（`firmware/secrets.yaml` 切勿提交，仅保留 `secrets.yaml.example`）。
2. **所有相对链接有效**：在 GitHub 页面点击所有文档、图片、JSON 与 STL 相对链接均无 404。
3. **参数与 SHA-256 闭环**：若改动 `config/params.json`，已同步运行 `verify_geometry.py`、`sim1/sim3` 与 `firmware/sync_params.py --apply` + `test_state_machine.py`（全部 PASS）。
4. **保留机械与电气安全边界**：任何改造不得删减或弱化 `IEC T4A` 保险丝、60V 耐压链、硬件互锁、底部防手指护网或 `phyphox` 敲击解锁前置条件。
5. **遵守双开源协议**：代码按 MIT 贡献，硬件 CAD / 电路图 / 文档按 CC BY-SA 4.0 共享（详见 [`LICENSE`](LICENSE)）。
