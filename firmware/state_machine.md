# ESPHome 控制器 7 状态机与实机 72h 验证手册（v5.2 物理与电控加固终稿）

> 固件文件：[purifier.yaml](purifier.yaml)  
> 自动化验证脚本：[test_state_machine.py](test_state_machine.py)（**37/37 PASS**，严格 1:1 同步无漂移，含真实 ESPHome 2026.12.2 `TemplateFan` 第二晚重选仿真）  
> ESPHome 校验报告：[compile_report.txt](compile_report.txt)（ESPHome 2026.12.2 `config` RC=0 + `--only-generate` C++ codegen RC=0）  
> 参数单源 SHA-256：`f57a7e8ac2902cfd07704c52fd808796846727c27481f0d6bf55e9ccf235a4ce`（**v5.2.0**；`FLH175P-DC24V-A2` 3900 RPM / 72W / 3.0A；5 档 PWM：**`Sleep=28% / Low=48% / Mid=62% / High=76% / Boost=85%`**；过流保护 **`3.6A`**；默认模态安全限速 **`≤85% / ≤3350 RPM`**；双共振避让带：**Band 1 `590–980 RPM`** + **Band 2 `1180–1760 RPM`**）

> **⚠️ 机械安全铁律（P1-8 惯性滑行提示 + Opus 5.5 P0-1 & Verifier P1-2 模态上限）**：  
> 1. 关机后请务必等待 **15 秒**（电控仓琥珀色慢呼吸灯完全熄灭、`COASTING_DOWN` 结束进入 `OFF`）再拧开机头换芯；  
> 2. 固件默认锁定 **`≤85% (3315 RPM)` 前级钳位 + `≤3350 RPM` 闭环限速 + 校准第 4 点 `≤84%`**（全路径零绕过、零瞬态冲峰，满足 `P04` 最差一阶模态 `140.17 Hz / 2.5 = 56.1 Hz = 3364 RPM` 安全判据）；**仅在装机后用手机 `phyphox` 敲击实测确认 `f1 ≥ 162.5 Hz` 后，才可打开网页 `Unlock 3900 RPM` 开关解锁 100% 满速！**

---

## 1. 七状态机流转图（Mermaid `stateDiagram-v2`）

```mermaid
stateDiagram-v2
    [*] --> BOOT_800 : 上电/停电恢复/复位/OTA
    BOOT_800 --> BOOT_M100 : GPIO25=0% & GPIO23=OFF (优先级 800 零冲风; 3350 RPM 限速默认锁定)
    BOOT_M100 --> INTERLOCK_OPEN : 互锁开路 (GPIO35=HIGH, 优先于自动恢复)
    BOOT_M100 --> STARTING : P1-6 停电前运行中(g_saved_on=true, 下限17%, 避双共振带) & 互锁闭合 [软启动 <=15%/s]
    BOOT_M100 --> OFF : 停电前关机(g_saved_on=false) & 互锁闭合

    INTERLOCK_OPEN --> OFF : 机头落位闭合 (需手动下发启动, 不意外自启)
    OFF --> INTERLOCK_OPEN : 机头抬起/滤芯移除

    OFF --> STARTING : 启动指令 (EC11短按/双击Auto立转48%/旋转/HA/Web; 锁态前级钳位<=85%)
    STARTING --> INTERLOCK_OPEN : 互锁开路 [立即断电+PWM归零+清g_saved_on/bedtime]
    STARTING --> COASTING_DOWN : 收到关机指令 (已通电运转) [立即断电+15s琥珀慢呼吸]
    STARTING --> OFF : 收到关机指令 (未起转)
    STARTING --> RUNNING : 12s 启机宽限期满 & RPM >= 250 (期间 3350 RPM 闭环限速与 3.6A 过流全程有效)
    STARTING --> STALL_RETRY : 12s满仍 RPM < 250 或 过流 >3.6A 持续 2s (10min内<3次)
    STARTING --> LOCKOUT : 10min 内累计故障 >= 3次

    RUNNING --> INTERLOCK_OPEN : 互锁开路 [立即断电+PWM归零+清g_saved_on/bedtime]
    RUNNING --> COASTING_DOWN : 收到关机指令或 Bedtime 15m 计时到 [立即断电+15s琥珀慢呼吸]
    RUNNING --> STALL_RETRY : RPM < 250/FG断线持续 5s 或 过流 >3.6A 持续 2s (10min内<3次)
    RUNNING --> LOCKOUT : 10min 内累计故障 >= 3次

    COASTING_DOWN --> OFF : 15s 滑行倒计时结束 [琥珀灯熄灭, 可安全换芯]
    COASTING_DOWN --> STARTING : 15s 内收到重新开机指令 (下限 17%)
    COASTING_DOWN --> INTERLOCK_OPEN : 滑行期间提前抬起机头

    STALL_RETRY --> INTERLOCK_OPEN : 互锁开路
    STALL_RETRY --> OFF : 用户关机
    STALL_RETRY --> STARTING : 断电冷却 5s 结束自动重试

    LOCKOUT --> OFF : EC11 长按 3s 或 HA/Web 解锁 (清故障窗与 bedtime 计时)
    LOCKOUT --> INTERLOCK_OPEN : 解锁时互锁仍开路
```

---

## 2. v5.2 核心定时、斜坡、双避振带与安全限速参数一览

| 功能模块 | v5.2 设定阈值 | 对应硬件/固件机制 |
|---|---|---|
| **三重模态限速 + 快速收敛（FW-P1-3 / P1-5）** | 锁态前级钳位 **`≤85%`** + 闭环 **`≤3350 RPM`**（**`1000ms`** 防抖；实测 **`>3500 RPM` 立即 `0ms` 回调且 `-6.0%/200ms`**）+ 校准第 4 点 **`84%`** | 全入口锁态绝不冲超 `85% / 3350 RPM`；`Boost=85% (3315 RPM)` 零误触发告警；校准期仅在第 4 点（`step==3`）允许回调 `cal_top_pwm`，若步 0–2 超速或 `≤76%` 仍超 `3350 RPM` 立即安全中止校准并告警（绝无死循环）；`sw_unlock_rpm_cap`（`ALWAYS_OFF`）待 `phyphox` 实测 `f1 ≥ 162.5 Hz` 后手动解锁 3900 RPM |
| **双共振带避让 + 穿带加速（FW-P1-4）** | **Band 1 `[590, 980]` RPM** + **Band 2 `[1180, 1760]` RPM**；穿带 **`6.0%/200ms (30%/s)`**，带外 **`3.0%/200ms (15%/s)`** | 5 档（`28/48/62/76/85%` → `1092/1872/2418/2964/3315 RPM`）全避双带；`200ms` 步进仅在当前转速落入 Band 1/2 且目标在带外另一侧时临时提速至 `6.0%/200ms`（Band 2 穿越从 `0.96s` 砍至 `~0.48s`），带外一律维持 `15%/s` 软启防涌流 |
| **第二晚预设重选闭环（FW-P0-1）** | 关机即清 `preset_mode_` + `last_preset`；`on_turn_on` 非空预设兜底分派 | `sync_fan_entity` 在 `!should_be_on` 时通过带 `speed` 无 `preset` 的受控 `FanCall` 清空 `preset_mode_` 与 `on_preset_set` 内部 `last_preset`（`on_turn_off` 另加 20ms 非重入延迟清零），`on_turn_on` 对非空预设兜底调用 `apply_preset_mode`，彻底根治第二晚重选 `"Bedtime 15m"` / `"Auto"` 被静默吞掉 |
| **EC11 防悬空 + 恢复钳位与 Boost 定时（FW-P1-1 / P1-2）** | `GPIO27 / 32 / 33` 全开 `pullup: true`；`cmd_toggle_power` & `on_turn_on` 双补全 | 即使裸编码器或无 R1 底板也不随机误触发开关机或解锁 `LOCKOUT`；关机重开恢复 `g_last_manual_pwm` 必做 `max_pwm` 钳位，恢复 `≥85%` 同步置位 `g_boost_start_ms = now` 确保 30 分钟自动降回 High |
| 启动零冲风 | 硬件 + `on_boot` 800 双重保障 | 硬件：`GPIO23 10kΩ` 下拉关断低侧 `2N7002`（`P-MOS TRIG+` 接 `5.00V` 满额驱动，抬盖硬件秒断 24V）；软件：优先级 800 强制 `0.0` + `OFF` |
| **停电与 HA 重开恢复** | 统一 **`${pwm_sleep_min}` (17%)** 下限 + `on_turn_on` 恢复 `g_sleep_mode` | `on_boot` -100、`on_turn_on`、`PMS timeout`、`COASTING_DOWN` 全部统一以 `17%` 为下限；HA `on_turn_on` 恢复 `17–28%` 时同步置位 `g_sleep_mode=true`（灭蓝灯 + 保持 17% 下探底限） |
| **睡前 15 分钟极速净后自动关机** | `bedtime_purge_ms = 900000` (15 min) | Boost（85% / 3315 RPM）满吹 15 分钟后自动进 `COASTING_DOWN → OFF`（0 dBA，不持久化开机，且立即清空实体 `preset_mode_`）；故障/锁定/解锁/基线学习/开机全部清零 `g_bedtime_purge_start_ms` |
| **关机双击进 Auto 立转** | `cmd_toggle_auto` 自动设 `pwm_low (48%)` | 即使未装 `PMS5003`，关机态双击 EC11 也能立即以 48% 起转，60s 后静默退回手动 |
| **高频传感与 12s 启机宽限** | `fan_rpm` **`1s`** + `median(3)`；`ina226` **`1s`**；`STARTING` **`12000 ms`** | 解决 `2s+median(3)` 叠加 EC 软启击穿 8s 宽限的问题，并将 3.6A 过流真实响应压缩至 ~2–3s |
| 过流、堵转与 49.7 天回卷防护 | 过流 **`> 3.6A`** 持续 **2.0 s**；堵转 `RPM < 250` 持续 **5.0 s**；1s 清理过期 `g_fault_ts` | 10 分钟滑窗累计 3 次进 `LOCKOUT` 锁存断电，仅 EC11 长按 3s 或 HA 按钮可解锁；1s 循环自动清零 `>600000 ms` 故障时间戳防 49.7 天 `uint32_t` 回卷误触发 |
| **双变量健康诊断防误报** | 严格限定 **`30.0% ≤ applied_pwm ≤ g_base_top_pwm`**（锁态 `84%` / 解锁 `90%`） | 根治全新滤芯运行 `Sleep (28%)` 误报堵芯，且插值上端点精准匹配实测第 4 校准点 `g_base_top_pwm`（`FLH175P-A2` 功率峰较平，`×1→×2` 积灰功率仅变 **`-1.7% ~ +1.8%`**，需结合 PM2.5 衰减速率与加权滤芯寿命综合判断） |
| **HA/Web 档位双向同步** | `sync_fan_entity` 同步 `state / speed / preset_mode`（关机必清 preset） | 物理旋钮、定时退档、睡前关机或 Auto 切换后，Home Assistant 与本地 Web v3（Digest 认证）下拉档位实时同步且第二晚重选零吞单 |
| 加权滤芯寿命 & 低 Flash 磨损 | RAM 每秒累加，**每小时（3600s）仅刷写 1 次 Flash** | 仅 8 个持久化全局变量（3 用户态 + 4 手动基线 + 1 每小时滤芯计数）+ `preferences: 5min`，无人值守年写 Flash ≤ 8,760 次 |
| LED 灯环保护 | 最大亮度 **≤ 20%**；`Sleep` 熄灭（0%） | `WS2812B` 强制串 `1N4007` + 输出端并 **`1kΩ` 泄放电阻**（全工况 `V_DD ≤ 4.35V`）+ `330Ω` 限流稳过 3.3V 逻辑高电平；`P05b_pod_lid` 顶盖推荐白色/本色半透明 PETG（0.8mm 均光壁） |

---

## 3. EC11 离线全功能操控表（不依赖 Wi-Fi / Home Assistant）

| 操作 | 触发条件 | 行为 |
|---|---|---|
| 顺时针旋转 1 格 | 非 `LOCKOUT` 且互锁闭合 | 退出 Auto，手动风速 **+5%**（自动跨过 `[590,980]` 与 `[1180,1760]` 双共振带；锁态上限 `85%`） |
| 逆时针旋转 1 格 | 非 `LOCKOUT` 且互锁闭合 | 退出 Auto，手动风速 **-5%**（自动跨过双共振带，下限 **`17%`**） |
| 短按 1 次 | 按下 ≤0.4s，松开 ≥0.4s | 开关机切换（关机先进入 15s `COASTING_DOWN` 琥珀慢呼吸提示） |
| 双击 | 两次短按间隔 ≤0.35s | `Auto (PM2.5) ↔ Manual` 切换（关机双击立即以 `Low 48%` 起转） |
| 长按 ≥ 3 秒 | 持续按下 ≥3.0s | 锁定态下**解除 `LOCKOUT`**；正常态下**开启/取消睡前 15 分钟极速净后自动彻底关机** |

---

## 4. 实机台架验收与 72 小时拷机清单

1. **互锁 4 态 & `5V + 2N7002` 低侧互锁验收**：抬盖待机（态 3）实测 `2N7002` 深截止、`GPIO35 ≥ 3.1V` 稳报 `INTERLOCK_OPEN`；运行中强拉机头（态 4）24V 在 `<40ms` 内归零且 `SB360/SS36`（60V/3A）钳位反峰 `> -1.0V`。
2. **三重 `3350 RPM` 限速 + 第二晚 `"Bedtime 15m"` + `phyphox` 敲击复核**：默认锁态下达 100% 立即钳位 `85%`（零瞬态冲峰），`Boost 85%` 零误告警；验证 `"Bedtime 15m"` 自动关机后再次选择 `"Bedtime 15m"` 正常启动；跑 `Learn Baseline` 确认第 4 点停在 `84%`；用手机 `phyphox` 敲击 `P04` 确认 `f1 ≥ 162.5 Hz` 后方可按需解锁 3900 RPM。
3. **72 小时稳态 & 断网断电拷机**：断网 1 小时 **0 次重启**；`Sleep (28%)` / `20%` 断电重启与 HA 重开均保持睡眠灭灯且连续运行 >15 分钟 **0 误报堵芯**；72 小时 `ESP32 Free Heap` 无单调下滑、NVS 写次数 ≈ 72 次。
