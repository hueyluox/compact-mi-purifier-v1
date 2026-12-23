# Contributing & Remix Guide — `compact-mi-purifier-v1` (v6.0.0)

欢迎对这个项目做二次开发、机型适配、结构改进或补充台架实测数据。

整套模型、仿真与固件由 [`config/params.json`](config/params.json) 统一驱动（v6.0.0 SHA-256：`5d1f79075e8d462a6187a662147fb5b5f8036cecac69e80d4afa1db5561c0b40`）：修改参数后，可通过脚本重新生成全部 STL、运行 6 项几何门禁、重算气动与 3D 模态仿真，并将参数同步进二期 ESPHome 固件。

---

## 一、参数化复现步骤

所有尺寸、公差、阻力系数与固件档位统一在 [`config/params.json`](config/params.json) 中维护，由脚本向下游同步并记录 SHA-256，不建议在 Blender 或 `purifier.yaml` 中单独改数字。

### 环境前提
- **Blender `5.x`**（本项目冻结验证版本：`5.3.1`，使用 `MANIFOLD` 布尔求解器）
- **Python `3.10+`** 与 **[`uv`](https://docs.astral.sh/uv/)**（无需全局安装包，按需拉起 `numpy / scipy / matplotlib / gmsh / cvxopt`）
- *(可选，仅改二期固件时)* **ESPHome `2026.12+`**

### 完整 5 步重导与自检命令（仓库根目录执行）

```bash
# 1. 重导双高度免支撑 8 件 STL（6 种主件 + 2 件辅助件，h=293 经典紫芯 & h=310 4 Lite）并运行 6 项几何门禁
blender --background --python cad/verify_geometry.py -- --params config/params.json

# 2. 重算 1D 气动阻力网络（标定版更新主图 + 先验版校核 >=320 Pa @ 480 m3/h 门禁）
uv run --with numpy --with scipy --with matplotlib python3 sim/sim1_network_pq.py \
  --params config/params.json --cfd-json sim/sim2_results.json --use-params-pwms --out-dir sim
uv run --with numpy --with scipy --with matplotlib python3 sim/sim1_network_pq.py \
  --params config/params.json --use-params-pwms --out-dir sim

# 3. 重算整机 3×M6 丝杆 + 3×P06 柱套 12-DOF 复合梁模态 FEM
uv run --with numpy --with scipy python3 sim/sim3_tower_v6_beam_fem.py

# 4. 重算 P04 真实 3D C3D10 二次四面体模态 FEM（含 v3 CalculiX 对标与细网无关性检验）
uv run --with gmsh --with numpy --with scipy --with cvxopt --with matplotlib python3 sim/sim3_p04_v6_fem.py

# 5. 将最新 params.json SHA-256 与风速/避振带同步回二期 ESPHome 固件，并跑齐 37 项单测
python3 firmware/sync_params.py --apply
python3 firmware/sync_params.py --check
python3 firmware/test_state_machine.py
```

---

## 二、对外冻结接口尺寸（方便社区改件通用）

以下外接口尺寸在 v6.0.0 冻结，改件（二期智能顶盖、自定义外罩、其他电机板）只要遵守这些尺寸，就能免重打主壳体直接互换：

| 接口边界 | v6.0.0 冻结尺寸 | 用途 |
|---|---|---|
| **`P05 → P04`（顶盖旋扣接口）** | 仓口内径 **`Ø97.0 mm`**、深 **`25.0 mm`**、仓壁厚 `4.5 mm`；3 个不等分旋扣卡耳角度 **`0° / 110° / 235°`**、顺时针旋转 **`20°`** 锁紧 + `55°` 按压锁舌；仓内预留 `≥ 120 mm` 电源与风机线长 | 一期纯旋钮顶盖与二期 ESP32 / ESP32-C6 (Matter) / 圆形屏顶盖直接互换，不重打 `P04` |
| **`P04 ↔ P02`（壳体外耳与舌榫）** | 内壁直通 `r = 119.0 mm` (`P02`) → `119.3 mm` (`P04`)；舌榫 `r = 121.4..123.0 mm`、高 `3.0 mm`；8 个壳外 M4 螺栓耳分布于 `r = 129.0 mm`、角度 `30/60/120/150/210/240/300/330°`，单耳 `M4×16` + `DIN 985 M4` 径向槽 | 彻底消除内法兰掐喉，方便单独替换顶部静音风帽或扩压出风栅 |
| **`P01 / P06 / P02`（三丝杆与硬限位柱套）** | 3 根成品 `M6×300` 丝杆均布于 **`r = 113.0 mm`**（`0/120/240°`）；`P06` 柱套 `OD 16 / ID 6.8 × L 243.42 mm`（`h=293` 与 `h=310` 滤芯共用，换 `h=310` 仅重打凸台加高 17 mm 的 `P01` 底座） | 换芯自动控压 1.58 mm（35%），整机抗猫撞，不用裁切丝杆 |
| **`P04` 180° S 弯压线槽** | 槽宽 `6.5 mm`、深 `7.0 mm`、口部收口 `5.4 mm`、双 `3.0 mm` S 弯，底部距风道实壁 `18.0 mm` | `0.75 mm² (18AWG)` DC5525 线直接从上方按入，不穿孔不漏风 |
| **外罩静区** | 保留 `r = 118..123 mm` 周边无凸起区间（外耳避开正交四象限） | 方便社区夹装布艺或冲孔金属静音外罩 |

---

## 三、欢迎二创的方向

1. **二期智能顶盖（免重打主壳）**：复用 `Ø97 × 25 mm` 旋扣仓口，适配 `ESP32-WROVER-IE`（见 `firmware/purifier.yaml`）、`ESP32-C6`（Matter/Thread）或 `ESP32-S3`（带圆屏旋钮），可选挂接 `PMS5003`、`SGP41` 或 `SCD41`。
2. **其他风机或静音版适配**：如低转速大叶轮（`taiju SW220HD2-2700`）或 9 叶风机（修改 `params.json` 将 `vane.n` 改为与 9 互质的 `13` 并重跑 `verify_geometry.py`）。
3. **声学外设与双芯高塔**：在 `P04` 外耳或静区增加亥姆霍兹消声风帽、快拆初效滤网套，或改为上下双滤芯中腰塔机。

---

## 四、台架实测数据回传模板

`config/params.json` 中的 `todo_measure_fields` 列出了 18 项待实物核对的参数。欢迎提交 Issue 或 PR 补充实测记录：

```markdown
### 台架实测回传（v6.0.0）

- **风机型号与批次**：如 `创泽 FLH175P-DC24V A2`（24V / 3.0A / 72W）
- **滤芯型号**：如 `小米经典紫芯 MCR-FLG`（原厂 / 副厂）

#### 1. 复尺与试块
- `P00_fit_test_coupons` 试装反馈（外耳槽 / 旋扣 / 侧窗 / 压线槽）：
- 风机实称净重：`____ kg` | 叶片数：`__` | `d2 / h / lip_id / PCD / thread_depth`：`___ / ___ / ___ / ___ / ___ mm`
- 滤芯实测：`OD ___ mm` / `H ___ mm` / 顶口 `Ø___ mm` / 海绵自由厚 `___ mm`

#### 2. 电气与安全核验
- 调速板 20% 空载 `MOTOR±` 电压：`___ V`（恒定直流 / 斩波）
- 风机黄线开路电压 `V_open`：`___ V`；0% 占空比与悬空行为：
- 护栅 10 N 探头（Ø8.6 mm）测试与 3C 电源铭牌/DC5525 极性核对：通过 / 未通过

#### 3. 模态与风量实测（含完整装机态 `phyphox`）
- 敲击 `P04` 一阶主峰 `f1`：`___ Hz`（`≥ 162.5 Hz` 方可掰断 85% 限位柱）
- 实测明显共振转速区间：`___–___ RPM`
- 85%（3315 RPM）实测功耗：`___ W` | 1m 处噪音：`___ dBA`（注明本底）
```

---

## 五、提交 PR 前检查项

1. 不含本机绝对路径（如 `/Users/...`、`C:\...`）及真实密码（不提交 `firmware/secrets.yaml`）。
2. 相对路径与图片链接在 GitHub 页面均可正常加载。
3. 修改 `config/params.json` 后同步运行几何门禁、仿真脚本、`sync_params.py --apply` 与 `test_state_machine.py`。
4. 代码按 MIT 协议贡献，CAD 模型、电路图与文档按 CC BY-SA 4.0 共享（详见 [`LICENSE`](LICENSE)）。
