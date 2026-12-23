#!/usr/bin/env python3
"""
Gate C Automated Verification Suite for firmware/purifier.yaml (v5.2 Physical & Electrical Hardened).

Covers:
1. Static YAML & Hardware-Safety Audit (parses real firmware/purifier.yaml):
   - Zero forbidden ESP32 GPIOs (0/1/2/3/5/6-11/12/14/15/16/17).
   - params.json v5.2 SHA-256 sync check (runs sync_params.py --check).
   - 7x24 no-reboot audit: wifi/api reboot_timeout 0s, web_server v3 local + digest auth,
     captive_portal, ota, safe_mode, logger WARN baud 0, preferences 5min, debug heap.
   - v5.2 hardened safety & runtime checks:
     * [FW-P0-1] sync_fan_entity clears preset_mode_ via speed-without-preset FanCall when OFF &
       on_turn_on dispatches non-empty preset_mode fallback via apply_preset_mode
     * [FW-P1-1] EC11 GPIO27 / GPIO32 / GPIO33 all enable internal pullup: true
     * [FW-P1-2] cmd_toggle_power & on_turn_on enforce max_pwm clamp & restore 30m Boost timer
     * [FW-P1-3] Calibration 1c overspeed only trims cal_top_pwm at step 3 (>76%), aborts safely otherwise
     * [FW-P1-4] 200ms loop accelerates to 6.0%/200ms (30%/s) ONLY when crossing Band 1/2 to far side
     * [FW-P1-5] 3350 RPM closed-loop debounce tightened to 1000ms; >3500 RPM 0ms + -6.0%/200ms pullback
     * 49.7-day uint32_t millis() wraparound guard pruning expired g_fault_ts (>600000UL) in 1s loop
     * Updated -1.7%..+1.8% clog comments & zero stale 1N5822 / 1N5819 / 100% Boost comments
   - Flash wear arithmetic proof (strictly 8 persistent globals: 3 user-save + 4 manual-cal + 1 hourly filter).
2. Deterministic 7-State Machine Behavioral Simulation (strict 1:1 mirror of YAML C++ lambdas):
   - TC1..TC27: All v5.1 safety, interlock, FG stall/lockout, overcurrent, EC11 offline, PMS watchdog,
     Boost 30m, Sleep LED OFF, dual-var health, hourly Flash flush, P1-6 restore, dual resonance bands,
     P1-8 15s coast-down, Bedtime 15m, P2-1/P2-2 escape, Sleep 28% zero false clog, 3350 RPM cap,
     17-27% restore, Bedtime cleanup, Auto double-click, median(3) startup, HA on_turn_on Sleep restore.
   - TC28 [FW-P0-1]: Second-night "Bedtime 15m" & "Auto" re-selection (simulating real ESPHome 2026.12.2
     TemplateFan preset_mode_ + last_preset change detector across OFF transitions & instant re-select).
   - TC29 [FW-P1-2]: cmd_toggle_power max_pwm clamp + Boost 30m timer restored on toggle_power & on_turn_on.
   - TC30 [FW-P1-3]: Calibration overspeed at step 0-2 or <=76% floor safely aborts (zero infinite loop).
   - TC31 [FW-P1-4]: Band 1/2 traversal accelerates to 6.0%/200ms (~0.48s across Band 2), stays 15%/s outside.
   - TC32 [FW-P1-5 + Rollover]: 1000ms debounce (3350..3500), 0ms + -6.0%/200ms (>3500), expired g_fault_ts pruned.
"""

from __future__ import annotations

import json
import math
import re
import statistics
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
YAML_PATH = ROOT / "firmware" / "purifier.yaml"
PARAMS_PATH = ROOT / "config" / "params.json"
SYNC_SCRIPT = ROOT / "firmware" / "sync_params.py"


class PurifierFSMModel:
    """Strict 1:1 tick-for-tick Python mirror of the C++ lambdas in firmware/purifier.yaml (v5.2)."""

    OFF = 0
    INTERLOCK_OPEN = 1
    STARTING = 2
    RUNNING = 3
    STALL_RETRY = 4
    LOCKOUT = 5
    COASTING_DOWN = 6

    def __init__(
        self,
        params: dict,
        avoid_rpm_min: float = 0.0,
        avoid_rpm_max: float = 0.0,
        avoid2_rpm_min: float = 0.0,
        avoid2_rpm_max: float = 0.0,
    ):
        sp = params["firmware_speeds_pwm_pct"]
        fan = params["fan"]
        self.pwm_sleep_min = 15.0
        self.pwm_sleep = float(sp["sleep"])
        self.pwm_low = float(sp["low"])
        self.pwm_mid = float(sp["mid"])
        self.pwm_high = float(sp["high"])
        self.pwm_boost = float(sp["boost"])
        self.rated_rpm = float(fan["rated_rpm"])
        self.max_safe_rpm = float(fan.get("safe_rpm_cap", self.rated_rpm))
        self.overcurrent_a = float(fan.get("overcurrent_a", round(max(3.6, (float(fan["rated_power_w"]) / 24.0) * 1.20), 2)))
        self.avoid_rpm_min = float(avoid_rpm_min)
        self.avoid_rpm_max = float(avoid_rpm_max)
        self.avoid2_rpm_min = float(avoid2_rpm_min)
        self.avoid2_rpm_max = float(avoid2_rpm_max)
        self.coast_down_ms = 15_000
        self.bedtime_purge_ms = 900_000
        self.starting_grace_ms = 12_000

        self.now_ms = 0
        self.state = self.OFF
        self.state_enter_ms = 0
        self.boot_ms = 0
        self.target_pwm = 0.0
        self.applied_pwm = 0.0
        self.last_manual_pwm = self.pwm_mid
        self.auto_mode = False
        self.sleep_mode = False
        self.sleep_shifted_up = False
        self.rpm_cap_unlocked = False
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        self.boost_start_ms = 0
        self.bedtime_purge_start_ms = 0
        self.want_run = False
        self.auto_tier = 1
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        self.coast_phase = False
        self.last_step_dir = 1
        self.res_dwell_since_ms = 0

        # P1-6 persistent state (survives reboot)
        self.saved_on = False
        self.saved_speed = self.pwm_mid
        self.saved_mode = 0  # 0=MANUAL, 1=AUTO, 2=SLEEP

        # Hardware outputs & synced HA entity mirror (mirrors ESPHome 2026.12.2 TemplateFan + change triggers)
        self.motor_power_sw = False
        self.ledc_level = 0.0
        self.led_brightness = 0.0
        self.entity_on = False
        self.entity_speed = 0
        self.entity_preset = ""
        self.entity_last_on = False
        self.entity_last_off = False
        self.entity_last_speed = 0
        self.entity_last_preset = ""
        self.syncing_fan = False
        self.deferred_sync_pending = False

        # Hardware inputs
        self.interlock_closed = True
        self.rpm = float("nan")
        self.current_a = 0.0
        self.power_w = 0.0
        self.pm25 = float("nan")

        # Faults
        self.stall_since_ms = 0
        self.overcurrent_since_ms = 0
        self.fault_ts = [0, 0, 0]
        self.fault_count_10m = 0
        self.entity_on = False
        self.entity_speed = 0
        self.entity_preset = ""
        self.entity_last_on = False
        self.entity_last_off = False
        self.entity_last_speed = 0
        self.entity_last_preset = ""
        self.deferred_sync_pending = False
        self.last_fault_reason = 0

        # PMS watchdog
        self.last_pms_ms = 0
        self.pms_ever_seen = False
        self.pms_offline_flag = False

        # Calibration & health
        self.cal_active = False
        self.cal_top_pwm = 84.0
        self.cal_step = 0
        self.cal_step_start_ms = 0
        self.cal_sum_p = 0.0
        self.cal_sum_rpm = 0.0
        self.cal_samples = 0
        self.base_valid = False
        self.base_power = [0.0, 0.0, 0.0, 0.0]
        self.base_rpm = [0.0, 0.0, 0.0, 0.0]
        self.base_top_pwm = 84.0
        self.steady_since_ms = 0
        self.clog_since_ms = 0
        self.bearing_since_ms = 0
        self.filter_clog_alarm = False
        self.bearing_fault_alarm = False

        # Filter life & Flash write tracking
        self.filter_weighted_sec_ram = 0.0
        self.filter_last_flush_ms = 0
        self.filter_weighted_hours = 0.0
        self.flash_writes = 0
        self.max_observed_ramp_pct_per_s = 0.0
        self.max_outside_band_ramp_pct_per_s = 0.0
        self.max_down_step_pct = 0.0

    def _max_allowed_pwm(self) -> float:
        return 100.0 if self.rpm_cap_unlocked else self.pwm_boost

    def _pred_rpm(self, duty: float) -> float:
        if self.base_valid and self.base_rpm[0] > 50.0 and self.base_rpm[3] > self.base_rpm[0]:
            top_p = self.base_top_pwm if 79.0 <= self.base_top_pwm <= 95.0 else 84.0
            pts = (53.0, 64.0, 76.0, top_p)
            seg = 0 if duty <= 64.0 else (1 if duty <= 76.0 else 2)
            t = (duty - pts[seg]) / (pts[seg + 1] - pts[seg])
            return max(0.0, self.base_rpm[seg] + t * (self.base_rpm[seg + 1] - self.base_rpm[seg]))
        return (duty / 100.0) * self.rated_rpm

    def _in_avoid_band(self, rpm: float, margin: float = 0.0) -> bool:
        in1 = (self.avoid_rpm_max > self.avoid_rpm_min > 0.0 and
               (self.avoid_rpm_min - margin) <= rpm <= (self.avoid_rpm_max + margin))
        in2 = (self.avoid2_rpm_max > self.avoid2_rpm_min > 0.0 and
               (self.avoid2_rpm_min - margin) <= rpm <= (self.avoid2_rpm_max + margin))
        return in1 or in2

    def _avoid_resonance(
        self,
        pct: float,
        direction: int = 0,
        floor_pwm: float | None = None,
        ceil_pwm: float | None = None,
    ) -> tuple[float, bool]:
        """Return (adjusted_pct, shifted_up_for_sleep) avoiding BOTH Band 1 and Band 2."""
        flr = self.pwm_sleep_min if floor_pwm is None else floor_pwm
        hi = self._max_allowed_pwm() if ceil_pwm is None else ceil_pwm
        if self._in_avoid_band(self._pred_rpm(pct), 0.0):
            dn = -1.0
            up = -1.0
            for d in range(int(math.floor(pct)), int(flr) - 1, -1):
                if not self._in_avoid_band(self._pred_rpm(float(d)), 0.5):
                    dn = float(d)
                    break
            for d in range(int(math.ceil(pct)), int(hi) + 1):
                if not self._in_avoid_band(self._pred_rpm(float(d)), 0.5):
                    up = float(d)
                    break
            if direction > 0:
                return (up if up > 0.0 else (dn if dn > 0.0 else hi)), False
            if direction < 0:
                if dn > 0.0:
                    return dn, False
                if up > 0.0:
                    return up, True
                return flr, False
            if dn > 0.0 and up > 0.0:
                return (dn if (pct - dn) <= (up - pct) else up), False
            if up > 0.0:
                return up, False
            if dn > 0.0:
                return dn, False
        return pct, False

    def _save_user_state(self):
        if self.bedtime_purge_start_ms != 0:
            self.saved_on = False
            return
        self.saved_on = self.want_run
        if self.want_run:
            sp = self.target_pwm if self.target_pwm >= self.pwm_sleep_min else self.pwm_mid
            self.saved_speed = sp
            self.saved_mode = 1 if self.auto_mode else (2 if self.sleep_mode else 0)

    def _is_crossing_band(self, cur_d: float, tgt_d: float, up: bool) -> bool:
        r_est = self._pred_rpm(cur_d)
        r_tgt = self._pred_rpm(tgt_d)

        def check_r(r_c: float) -> bool:
            b1 = (self.avoid_rpm_max > self.avoid_rpm_min > 0.0
                  and self.avoid_rpm_min <= r_c <= self.avoid_rpm_max
                  and ((r_tgt > self.avoid_rpm_max) if up else (r_tgt < self.avoid_rpm_min)))
            b2 = (self.avoid2_rpm_max > self.avoid2_rpm_min > 0.0
                  and self.avoid2_rpm_min <= r_c <= self.avoid2_rpm_max
                  and ((r_tgt > self.avoid2_rpm_max) if up else (r_tgt < self.avoid2_rpm_min)))
            return b1 or b2

        return check_r(r_est) or (not math.isnan(self.rpm) and self.rpm > 100.0 and check_r(self.rpm))

    def _template_fan_control(self, state: bool | None = None, speed: int | None = None, preset: str | None = None):
        """Faithful 1:1 mirror of ESPHome 2026.12.2 TemplateFan::control + Fan::apply_preset_mode_ + change triggers."""
        # FanCall::validate_()
        if speed is not None:
            speed = max(1, min(100, int(speed)))
            preset = None  # Manually setting speed disables preset in FanCall::validate_()
        if (not self.entity_on and state is True and preset is None and not self.entity_preset
                and self.entity_speed == 0 and speed is None):
            speed = 100

        if state is not None:
            self.entity_on = state
        if speed is not None:
            self.entity_speed = speed
        # Fan::apply_preset_mode_()
        if preset is not None and preset != "":
            self.entity_preset = preset
        elif speed is not None:
            self.entity_preset = ""  # clear_preset_mode_()

        # Fan::publish_state() -> esphome__purifier_fan__change_fn() trigger order:
        # 1. on_turn_on, 2. on_turn_off, 3. on_speed_set, 4. on_preset_set
        on_changed = (self.entity_on != self.entity_last_on)
        self.entity_last_on = self.entity_on
        if on_changed and self.entity_on:
            self._on_fan_turn_on()

        off_changed = (self.entity_on != self.entity_last_off)
        self.entity_last_off = self.entity_on
        if off_changed and not self.entity_on:
            self._on_fan_turn_off()

        spd_changed = (self.entity_speed != self.entity_last_speed)
        self.entity_last_speed = self.entity_speed
        if spd_changed:
            self._on_fan_speed_set(self.entity_speed)

        pm_changed = (self.entity_preset != self.entity_last_preset)
        self.entity_last_preset = self.entity_preset
        if pm_changed:
            self._on_fan_preset_set()

    def ha_call(self, state: bool | None = None, speed: int | None = None, preset: str | None = None):
        """Simulate an external Home Assistant / Web UI FanCall hitting TemplateFan."""
        self._template_fan_control(state=state, speed=speed, preset=preset)

    def _apply_preset_mode(self):
        preset = self.entity_preset
        if not preset:
            return
        now = self.now_ms or 1
        self.cal_active = False
        self.want_run = True
        self.auto_mode = False
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        self.sleep_mode = False
        self.sleep_shifted_up = False
        self.boost_start_ms = 0
        self.bedtime_purge_start_ms = 0
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        pct = self.pwm_mid
        dir_pref = 0
        if preset == "Sleep":
            pct = self.pwm_sleep
            self.sleep_mode = True
            self.last_step_dir = -1
            dir_pref = -1
        elif preset == "Low":
            pct = self.pwm_low
        elif preset == "Mid":
            pct = self.pwm_mid
        elif preset == "High":
            pct = self.pwm_high
        elif preset == "Boost":
            pct = self.pwm_boost
            self.boost_start_ms = now
        elif preset == "Bedtime 15m":
            pct = self.pwm_boost
            self.bedtime_purge_start_ms = now
        elif preset == "Auto":
            self.auto_mode = True
            pct = self.pwm_low
        max_pwm = self._max_allowed_pwm()
        if pct > max_pwm:
            pct = max_pwm
        pct, shifted_up = self._avoid_resonance(pct, dir_pref, floor_pwm=self.pwm_sleep_min, ceil_pwm=max_pwm)
        if shifted_up and self.sleep_mode:
            self.sleep_shifted_up = True
        self.target_pwm = pct
        if not self.auto_mode and self.bedtime_purge_start_ms == 0:
            self.last_manual_pwm = self.target_pwm

    def _on_fan_turn_on(self):
        if self.syncing_fan:
            return
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        if self.entity_preset:
            self._apply_preset_mode()
            self._save_user_state()
            self._update_led()
            return
        now = self.now_ms or 1
        self.bedtime_purge_start_ms = 0
        self.sleep_shifted_up = False
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        self.want_run = True
        if self.target_pwm < self.pwm_sleep_min:
            self.target_pwm = self.last_manual_pwm if self.last_manual_pwm >= self.pwm_sleep_min else self.pwm_mid
        max_pwm = self._max_allowed_pwm()
        if self.target_pwm > max_pwm:
            self.target_pwm = max_pwm
        self.sleep_mode = (not self.auto_mode) and (self.target_pwm <= self.pwm_sleep)
        if self.sleep_mode:
            self.last_step_dir = -1
        self.boost_start_ms = now if (not self.auto_mode and self.target_pwm >= self.pwm_boost) else 0
        self._save_user_state()
        self._update_led()

    def _on_fan_turn_off(self):
        if self.syncing_fan:
            return
        self.want_run = False
        self.cal_active = False
        self.auto_mode = False
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        self.sleep_mode = False
        self.sleep_shifted_up = False
        self.boost_start_ms = 0
        self.bedtime_purge_start_ms = 0
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        self.target_pwm = 0.0
        self.deferred_sync_pending = True
        self._save_user_state()
        self._update_led()

    def _on_fan_speed_set(self, x: int):
        if self.syncing_fan:
            return
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        self.cal_active = False
        self.auto_mode = False
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        self.bedtime_purge_start_ms = 0
        self.sleep_shifted_up = False
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        if x <= 0:
            self.want_run = False
            self.target_pwm = 0.0
            self.sleep_mode = False
            self.boost_start_ms = 0
        else:
            max_pwm = self._max_allowed_pwm()
            val = float(x)
            if val < self.pwm_sleep_min:
                val = self.pwm_sleep_min
            if val > max_pwm:
                val = max_pwm
                if not self.rpm_cap_unlocked:
                    self.rpm_cap_active_alarm = True
            ref_pwm = self.target_pwm if self.state in (self.STARTING, self.RUNNING, self.STALL_RETRY) else 0.0
            self.last_step_dir = 1 if val >= ref_pwm else -1
            val, _ = self._avoid_resonance(val, 0, floor_pwm=self.pwm_sleep_min, ceil_pwm=max_pwm)
            self.want_run = True
            self.target_pwm = val
            self.last_manual_pwm = val
            self.sleep_mode = val <= self.pwm_sleep
            self.boost_start_ms = (self.now_ms or 1) if val >= self.pwm_boost else 0
        self._save_user_state()
        self._update_led()

    def _on_fan_preset_set(self):
        if self.syncing_fan:
            return
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        self._apply_preset_mode()
        self._save_user_state()
        self._update_led()

    def _sync_fan_entity(self):
        should_be_on = self.want_run and self.state in (self.STARTING, self.RUNNING, self.STALL_RETRY)
        spd = max(1, min(100, int(round(self.target_pwm))))
        desired_preset = ""
        if should_be_on:
            if self.bedtime_purge_start_ms != 0:
                desired_preset = "Bedtime 15m"
            elif self.auto_mode:
                desired_preset = "Auto"
            elif self.sleep_mode:
                desired_preset = "Sleep"
            elif spd == int(self.pwm_low):
                desired_preset = "Low"
            elif spd == int(self.pwm_mid):
                desired_preset = "Mid"
            elif spd == int(self.pwm_high):
                desired_preset = "High"
            elif spd == int(self.pwm_boost) and not self.rpm_cap_active_alarm:
                desired_preset = "Boost"
        if not should_be_on:
            preset_diff = bool(self.entity_preset)
        elif desired_preset == "":
            preset_diff = bool(self.entity_preset)
        else:
            preset_diff = (self.entity_preset != desired_preset)
        if self.entity_on != should_be_on or (should_be_on and self.entity_speed != spd) or preset_diff:
            self.syncing_fan = True
            if not should_be_on:
                keep_spd = self.entity_speed if 1 <= self.entity_speed <= 100 else int(
                    round(self.last_manual_pwm if self.last_manual_pwm >= self.pwm_sleep_min else self.pwm_mid)
                )
                keep_spd = max(1, min(100, keep_spd))
                self._template_fan_control(state=False, speed=keep_spd, preset=None)
            elif desired_preset != "":
                self.entity_on = True
                self.entity_speed = spd
                self._template_fan_control(state=True, speed=None, preset=desired_preset)
            else:
                self._template_fan_control(state=True, speed=spd, preset=None)
            self.syncing_fan = False

    def cmd_set_unlock_rpm_cap(self, unlocked: bool):
        self.rpm_cap_unlocked = bool(unlocked)
        self.overspeed_since_ms = 0
        if unlocked:
            self.rpm_cap_active_alarm = False
        else:
            if self.target_pwm > self.pwm_boost:
                self.target_pwm = self.pwm_boost
            if self.last_manual_pwm > self.pwm_boost:
                self.last_manual_pwm = self.pwm_boost
            if self.cal_active and self.cal_top_pwm > 84.0:
                self.cal_top_pwm = 84.0

    def cmd_bedtime_purge_15m(self):
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        if self.bedtime_purge_start_ms != 0:
            self.bedtime_purge_start_ms = 0
            self.want_run = False
            self.target_pwm = 0.0
        else:
            self.cal_active = False
            self.auto_mode = False
            self.auto_last_tier = -1
            self.auto_fg_nudge_pct = 0.0
            self.sleep_mode = False
            self.sleep_shifted_up = False
            self.boost_start_ms = 0
            self.want_run = True
            self.target_pwm = self.pwm_boost
            self.bedtime_purge_start_ms = self.now_ms or 1
        self._save_user_state()
        self._sync_fan_entity()
        self._update_led()

    def boot(self, interlock_closed: bool):
        """Simulate power cycle / reset (RAM cleared; persistent saved_* / base_* / filter_hours kept)."""
        self.interlock_closed = interlock_closed
        # Priority 800: immediate zero-surge hardware cutoff
        self.ledc_level = 0.0
        self.motor_power_sw = False
        self.applied_pwm = 0.0
        self.target_pwm = 0.0
        self.want_run = False
        self.auto_mode = False
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        self.sleep_mode = False
        self.sleep_shifted_up = False
        self.rpm_cap_unlocked = False  # ALWAYS_OFF on boot
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        self.boost_start_ms = 0
        self.bedtime_purge_start_ms = 0
        self.cal_active = False
        self.cal_top_pwm = 84.0
        self.state = self.OFF
        self.stall_since_ms = 0
        self.overcurrent_since_ms = 0
        self.fault_ts = [0, 0, 0]
        self.fault_count_10m = 0
        self.entity_on = False
        self.entity_speed = 0
        self.entity_preset = ""
        self.entity_last_on = False
        self.entity_last_off = False
        self.entity_last_speed = 0
        self.entity_last_preset = ""
        self.deferred_sync_pending = False

        # Priority -100 (P1-6 + P1-1): soft-start restore using pwm_sleep_min floor & dual bands
        now = self.now_ms or 1
        self.boot_ms = now
        self.last_pms_ms = 0
        if not interlock_closed:
            self.state = self.INTERLOCK_OPEN
            self.state_enter_ms = now
            self._sync_fan_entity()
            self._update_led()
            return
        if self.saved_on:
            sp = self.saved_speed
            if sp < self.pwm_sleep_min:
                sp = self.pwm_mid
            if sp > self.pwm_high:
                sp = self.pwm_high
            sp, _ = self._avoid_resonance(sp, 0, floor_pwm=self.pwm_sleep_min, ceil_pwm=self.pwm_boost)
            self.auto_mode = (self.saved_mode == 1)
            self.sleep_mode = (self.saved_mode == 2)
            self.target_pwm = sp
            self.last_manual_pwm = sp
            self.want_run = True
            self.applied_pwm = 0.0
            self.motor_power_sw = True
            self.state = self.STARTING
            self.state_enter_ms = now
        else:
            self.state = self.OFF
            self.state_enter_ms = now
        self._sync_fan_entity()
        self._update_led()

    def set_interlock(self, closed: bool):
        prev = self.interlock_closed
        self.interlock_closed = closed
        now = self.now_ms or 1
        if prev and not closed:
            self.ledc_level = 0.0
            self.motor_power_sw = False
            self.applied_pwm = 0.0
            self.cal_active = False
            self.bedtime_purge_start_ms = 0
            self.sleep_shifted_up = False
            self.overspeed_since_ms = 0
            self.rpm_cap_active_alarm = False
            self.want_run = False
            self.saved_on = False
            if self.state != self.LOCKOUT:
                self.state = self.INTERLOCK_OPEN
                self.state_enter_ms = now
            self._sync_fan_entity()
            self._update_led()
        elif not prev and closed:
            if self.state == self.INTERLOCK_OPEN:
                self.state = self.OFF
                self.state_enter_ms = now
            self._update_led()

    def feed_pms(self, pm25: float):
        self.pm25 = pm25
        self.last_pms_ms = self.now_ms or 1
        self.pms_ever_seen = True
        self.pms_offline_flag = False

    def cmd_turn_on(self):
        """Mirror purifier_fan.on_turn_on via TemplateFan control (keeps entity_speed valid if already set)."""
        if self.entity_speed == 0:
            self.entity_speed = max(1, min(100, int(round(self.last_manual_pwm if self.last_manual_pwm >= self.pwm_sleep_min else self.pwm_mid))))
            self.entity_last_speed = self.entity_speed
        self._template_fan_control(state=True)

    def cmd_turn_off(self):
        """Mirror purifier_fan.on_turn_off via TemplateFan control."""
        self._template_fan_control(state=False)

    def cmd_toggle_power(self):
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        if self.want_run:
            self.want_run = False
            self.cal_active = False
            self.auto_mode = False
            self.auto_last_tier = -1
            self.auto_fg_nudge_pct = 0.0
            self.sleep_mode = False
            self.sleep_shifted_up = False
            self.boost_start_ms = 0
            self.bedtime_purge_start_ms = 0
            self.target_pwm = 0.0
        else:
            now = self.now_ms or 1
            self.want_run = True
            self.bedtime_purge_start_ms = 0
            self.sleep_shifted_up = False
            self.target_pwm = self.last_manual_pwm if self.last_manual_pwm >= self.pwm_sleep_min else self.pwm_mid
            max_pwm = self._max_allowed_pwm()
            if self.target_pwm > max_pwm:
                self.target_pwm = max_pwm
            self.sleep_mode = self.target_pwm <= self.pwm_sleep
            if self.sleep_mode:
                self.last_step_dir = -1
            self.boost_start_ms = now if self.target_pwm >= self.pwm_boost else 0
        self._save_user_state()
        self._sync_fan_entity()
        self._update_led()

    def cmd_toggle_auto(self):
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        self.cal_active = False
        self.sleep_mode = False
        self.sleep_shifted_up = False
        self.boost_start_ms = 0
        self.bedtime_purge_start_ms = 0
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        if self.auto_mode:
            self.auto_mode = False
            self.last_manual_pwm = self.target_pwm if self.target_pwm >= self.pwm_sleep_min else self.pwm_mid
        else:
            self.want_run = True
            self.auto_mode = True
            if self.target_pwm < self.pwm_sleep_min:
                self.target_pwm = self.pwm_low
        self._save_user_state()
        self._sync_fan_entity()
        self._update_led()

    def cmd_unlock_lockout(self):
        if self.state == self.LOCKOUT:
            self.fault_ts = [0, 0, 0]
            self.fault_count_10m = 0
            self.last_fault_reason = 0
            self.cal_active = False
            self.bedtime_purge_start_ms = 0
            self.sleep_shifted_up = False
            self.overspeed_since_ms = 0
            self.rpm_cap_active_alarm = False
            self.want_run = False
            self.saved_on = False
            self.target_pwm = 0.0
            self.state = self.OFF if self.interlock_closed else self.INTERLOCK_OPEN
            self.state_enter_ms = self.now_ms or 1
        self._sync_fan_entity()
        self._update_led()

    def cmd_step_speed(self, delta_pct: int):
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        self.cal_active = False
        self.auto_mode = False
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        self.bedtime_purge_start_ms = 0
        self.sleep_shifted_up = False
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        max_pwm = self._max_allowed_pwm()
        base = self.target_pwm if self.want_run else self.pwm_sleep
        raw_next = base + float(delta_pct)
        next_pct = max(self.pwm_sleep_min, min(max_pwm, raw_next))
        if not self.rpm_cap_unlocked and raw_next > max_pwm:
            self.rpm_cap_active_alarm = True
        self.last_step_dir = 1 if delta_pct >= 0 else -1
        next_pct, _ = self._avoid_resonance(next_pct, self.last_step_dir, floor_pwm=self.pwm_sleep_min, ceil_pwm=max_pwm)
        self.want_run = True
        self.target_pwm = next_pct
        self.last_manual_pwm = next_pct
        self.sleep_mode = next_pct <= self.pwm_sleep
        self.boost_start_ms = (self.now_ms or 1) if next_pct >= self.pwm_boost else 0
        self._save_user_state()
        self._sync_fan_entity()
        self._update_led()

    def cmd_set_speed(self, pct: int):
        if pct <= 0:
            self._on_fan_speed_set(0)
            self._sync_fan_entity()
        else:
            self._template_fan_control(state=True, speed=pct)
            self._sync_fan_entity()

    def cmd_set_preset(self, preset: str):
        self._template_fan_control(state=True, preset=preset)
        self._sync_fan_entity()

    def cmd_learn_baseline(self):
        if self.state == self.LOCKOUT or not self.interlock_closed:
            return
        self.auto_mode = False
        self.auto_last_tier = -1
        self.auto_fg_nudge_pct = 0.0
        self.sleep_mode = False
        self.sleep_shifted_up = False
        self.boost_start_ms = 0
        self.bedtime_purge_start_ms = 0
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        self.want_run = True
        self.cal_active = True
        self.cal_top_pwm = 90.0 if self.rpm_cap_unlocked else 84.0
        self.cal_step = 0
        self.cal_step_start_ms = 0
        self.cal_sum_p = 0.0
        self.cal_sum_rpm = 0.0
        self.cal_samples = 0
        self.target_pwm = 53.0
        self.filter_clog_alarm = False
        self.bearing_fault_alarm = False

    def _update_led(self):
        if self.state == self.RUNNING and self.sleep_mode:
            self.led_brightness = 0.04 if self.sleep_shifted_up else 0.0
            return
        if self.state == self.COASTING_DOWN:
            self.led_brightness = 0.18 if self.coast_phase else 0.05
            return
        if self.state == self.RUNNING and self.bedtime_purge_start_ms != 0:
            self.led_brightness = 0.12
            return
        mapping = {
            self.OFF: 0.0,
            self.INTERLOCK_OPEN: 0.15,
            self.STARTING: 0.14,
            self.RUNNING: 0.16,
            self.STALL_RETRY: 0.18,
            self.LOCKOUT: 0.20,
        }
        self.led_brightness = mapping[self.state]

    def _record_fault(self, reason: int):
        self.ledc_level = 0.0
        self.motor_power_sw = False
        self.applied_pwm = 0.0
        self.cal_active = False
        self.bedtime_purge_start_ms = 0
        self.sleep_shifted_up = False
        self.overspeed_since_ms = 0
        self.rpm_cap_active_alarm = False
        self.stall_since_ms = 0
        self.overcurrent_since_ms = 0
        self.last_fault_reason = reason
        now = self.now_ms or 1
        self.fault_ts = [self.fault_ts[1], self.fault_ts[2], now]
        cnt = sum(1 for ts in self.fault_ts if ts != 0 and (now - ts) <= 600_000)
        self.fault_count_10m = cnt
        if cnt >= 3:
            self.state = self.LOCKOUT
            self.want_run = False
            self.saved_on = False
            self.target_pwm = 0.0
        else:
            self.state = self.STALL_RETRY
        self.state_enter_ms = now
        self._update_led()

    def tick_200ms(self):
        self.now_ms += 200
        if self.deferred_sync_pending:
            self.deferred_sync_pending = False
            self._sync_fan_entity()
        prev_applied = self.applied_pwm
        was_crossing_up = False
        now = self.now_ms or 1
        ramp_step = 3.0

        if not self.interlock_closed:
            self.ledc_level = 0.0
            self.motor_power_sw = False
            self.applied_pwm = 0.0
            self.cal_active = False
            self.bedtime_purge_start_ms = 0
            self.sleep_shifted_up = False
            self.overspeed_since_ms = 0
            self.rpm_cap_active_alarm = False
            self.want_run = False
            self.stall_since_ms = 0
            self.overcurrent_since_ms = 0
            if self.state not in (self.LOCKOUT, self.INTERLOCK_OPEN):
                self.state = self.INTERLOCK_OPEN
                self.state_enter_ms = now
            self._update_led()
            return

        if self.bedtime_purge_start_ms != 0 and self.state in (self.STARTING, self.RUNNING) and (now - self.bedtime_purge_start_ms) >= self.bedtime_purge_ms:
            self.bedtime_purge_start_ms = 0
            self.cal_active = False
            self.overspeed_since_ms = 0
            self.rpm_cap_active_alarm = False
            self.want_run = False
            self.saved_on = False
            self.target_pwm = 0.0

        if self.state == self.RUNNING and self.boost_start_ms != 0 and (now - self.boost_start_ms) >= 1_800_000:
            self.boost_start_ms = 0
            self.target_pwm = self.pwm_high
            self.last_manual_pwm = self.pwm_high
            self.saved_speed = self.pwm_high

        if self.state == self.OFF:
            self.ledc_level = 0.0
            self.motor_power_sw = False
            self.applied_pwm = 0.0
            if self.want_run and self.target_pwm >= self.pwm_sleep_min:
                self.motor_power_sw = True
                self.state = self.STARTING
                self.state_enter_ms = now
                self.stall_since_ms = 0
                self.overcurrent_since_ms = 0
        elif self.state == self.INTERLOCK_OPEN:
            self.ledc_level = 0.0
            self.motor_power_sw = False
            self.applied_pwm = 0.0
            self.state = self.OFF
            self.state_enter_ms = now
        elif self.state == self.STARTING:
            if not self.want_run or self.target_pwm <= 0.0:
                self.ledc_level = 0.0
                self.motor_power_sw = False
                was_spinning = self.applied_pwm >= 10.0
                self.applied_pwm = 0.0
                self.state = self.COASTING_DOWN if was_spinning else self.OFF
                self.state_enter_ms = now
            else:
                self.motor_power_sw = True
                if self.applied_pwm < self.target_pwm:
                    was_crossing_up = self._is_crossing_band(self.applied_pwm, self.target_pwm, True)
                    step_up = 6.0 if was_crossing_up else ramp_step
                    self.applied_pwm = min(self.target_pwm, self.applied_pwm + step_up)
                elif self.applied_pwm > self.target_pwm:
                    fast_overspeed = (not self.rpm_cap_unlocked and not math.isnan(self.rpm) and self.rpm > 3500.0)
                    step_dn = 6.0 if (fast_overspeed or self._is_crossing_band(self.applied_pwm, self.target_pwm, False)) else ramp_step
                    self.applied_pwm = max(self.target_pwm, self.applied_pwm - step_dn)
                self.ledc_level = self.applied_pwm / 100.0
                if self.current_a > self.overcurrent_a:
                    if self.overcurrent_since_ms == 0:
                        self.overcurrent_since_ms = now
                    if (now - self.overcurrent_since_ms) >= 2000:
                        self._record_fault(2)
                        return
                else:
                    self.overcurrent_since_ms = 0
                if (now - self.state_enter_ms) >= self.starting_grace_ms:
                    if not math.isnan(self.rpm) and self.rpm >= 250.0:
                        self.state = self.RUNNING
                        self.state_enter_ms = now
                        self.stall_since_ms = 0
                        self.steady_since_ms = 0
                    else:
                        self._record_fault(1)
                        return
        elif self.state == self.RUNNING:
            if not self.want_run or self.target_pwm <= 0.0:
                self.ledc_level = 0.0
                self.motor_power_sw = False
                self.applied_pwm = 0.0
                self.state = self.COASTING_DOWN
                self.state_enter_ms = now
            else:
                self.motor_power_sw = True
                if self.applied_pwm < self.target_pwm:
                    was_crossing_up = self._is_crossing_band(self.applied_pwm, self.target_pwm, True)
                    step_up = 6.0 if was_crossing_up else ramp_step
                    self.applied_pwm = min(self.target_pwm, self.applied_pwm + step_up)
                elif self.applied_pwm > self.target_pwm:
                    fast_overspeed = (not self.rpm_cap_unlocked and not math.isnan(self.rpm) and self.rpm > 3500.0)
                    step_dn = 6.0 if (fast_overspeed or self._is_crossing_band(self.applied_pwm, self.target_pwm, False)) else ramp_step
                    self.applied_pwm = max(self.target_pwm, self.applied_pwm - step_dn)
                self.ledc_level = self.applied_pwm / 100.0
                if self.current_a > self.overcurrent_a:
                    if self.overcurrent_since_ms == 0:
                        self.overcurrent_since_ms = now
                    if (now - self.overcurrent_since_ms) >= 2000:
                        self._record_fault(2)
                        return
                else:
                    self.overcurrent_since_ms = 0
                if self.applied_pwm >= 15.0 and (math.isnan(self.rpm) or self.rpm < 250.0):
                    if self.stall_since_ms == 0:
                        self.stall_since_ms = now
                    if (now - self.stall_since_ms) >= 5000:
                        self._record_fault(1)
                        return
                else:
                    self.stall_since_ms = 0
        elif self.state == self.STALL_RETRY:
            self.ledc_level = 0.0
            self.motor_power_sw = False
            self.applied_pwm = 0.0
            if not self.want_run:
                self.state = self.OFF
                self.state_enter_ms = now
            elif (now - self.state_enter_ms) >= 5000:
                self.motor_power_sw = True
                self.state = self.STARTING
                self.state_enter_ms = now
        elif self.state == self.LOCKOUT:
            self.ledc_level = 0.0
            self.motor_power_sw = False
            self.applied_pwm = 0.0
            self.want_run = False
        elif self.state == self.COASTING_DOWN:
            self.ledc_level = 0.0
            self.motor_power_sw = False
            self.applied_pwm = 0.0
            if self.want_run and self.target_pwm >= self.pwm_sleep_min:
                self.motor_power_sw = True
                self.state = self.STARTING
                self.state_enter_ms = now
            elif (now - self.state_enter_ms) >= self.coast_down_ms:
                self.state = self.OFF
                self.state_enter_ms = now

        if self.applied_pwm > prev_applied:
            rate = (self.applied_pwm - prev_applied) / 0.2
            self.max_observed_ramp_pct_per_s = max(self.max_observed_ramp_pct_per_s, rate)
            if not was_crossing_up:
                self.max_outside_band_ramp_pct_per_s = max(self.max_outside_band_ramp_pct_per_s, rate)
        elif self.applied_pwm < prev_applied:
            self.max_down_step_pct = max(self.max_down_step_pct, prev_applied - self.applied_pwm)
        self._update_led()

    def tick_1s(self):
        now = self.now_ms or 1
        max_pwm = self._max_allowed_pwm()
        self.coast_phase = (not self.coast_phase) if self.state == self.COASTING_DOWN else False

        # Prune expired (>10 min) fault timestamps to prevent 49.7-day uint32_t millis() wraparound
        active_faults = 0
        for i in range(3):
            if self.fault_ts[i] != 0:
                if (now - self.fault_ts[i]) > 600_000:
                    self.fault_ts[i] = 0
                else:
                    active_faults += 1
        if self.state != self.LOCKOUT:
            self.fault_count_10m = active_faults

        pms_timed_out = ((now - self.last_pms_ms) > 60_000) if self.pms_ever_seen else ((now - self.boot_ms) > 60_000)
        if pms_timed_out:
            self.pms_offline_flag = True
            if self.auto_mode:
                self.auto_mode = False
                if self.target_pwm < self.pwm_sleep_min:
                    self.target_pwm = self.pwm_low
                self.last_manual_pwm = self.target_pwm
                self.saved_mode = 0
                self.saved_speed = self.target_pwm
        elif self.auto_mode and not math.isnan(self.pm25) and not self.cal_active:
            pm = self.pm25
            tier = self.auto_tier
            if tier == 0 and pm > 15.0:
                tier = 1
            elif tier == 1:
                if pm < 9.0:
                    tier = 0
                elif pm > 38.0:
                    tier = 2
            elif tier == 2:
                if pm < 32.0:
                    tier = 1
                elif pm > 78.0:
                    tier = 3
            elif tier == 3 and pm < 72.0:
                tier = 2
            self.auto_tier = tier
            if tier != self.auto_last_tier:
                self.auto_last_tier = tier
                self.auto_fg_nudge_pct = 0.0
            auto_pct = [self.pwm_sleep, self.pwm_low, self.pwm_mid, self.pwm_high][tier]
            auto_pct, _ = self._avoid_resonance(auto_pct, 0, floor_pwm=self.pwm_sleep_min, ceil_pwm=max_pwm)
            self.target_pwm = max(self.pwm_sleep_min, min(max_pwm, auto_pct + self.auto_fg_nudge_pct))
            self.sleep_mode = False

        # 1b. v5.2 Dual-Band Real-time FG RPM closed-loop resonance escape
        if not self.cal_active and self.state == self.RUNNING and not math.isnan(self.rpm):
            if (self.sleep_mode and not self.sleep_shifted_up and self.applied_pwm < self.pwm_sleep
                    and 100.0 <= self.rpm < 350.0):
                self.last_step_dir = 1
                self.sleep_shifted_up = True
                safe_up = min(max_pwm, self.pwm_sleep + 3.0)
                self.target_pwm = safe_up
                self.last_manual_pwm = safe_up
                self.res_dwell_since_ms = 0
            elif abs(self.applied_pwm - self.target_pwm) <= 1.0 and self._in_avoid_band(self.rpm, 0.0):
                if self.res_dwell_since_ms == 0:
                    self.res_dwell_since_ms = now
                if (now - self.res_dwell_since_ms) >= 3000:
                    floor_pwm = self.pwm_sleep_min if self.sleep_mode else self.pwm_sleep
                    step = 3.0 if self.last_step_dir >= 0 else -3.0
                    if self.sleep_mode and not self.sleep_shifted_up:
                        step = -3.0
                    nudged = self.target_pwm + step
                    if step < 0.0 and nudged < floor_pwm:
                        if self.target_pwm > floor_pwm + 0.5:
                            nudged = floor_pwm
                        else:
                            self.last_step_dir = 1
                            if self.sleep_mode:
                                nudged = min(max_pwm, max(self.target_pwm, self.pwm_sleep) + 3.0)
                                self.sleep_shifted_up = True
                            else:
                                nudged = min(max_pwm, self.target_pwm + 3.0)
                    elif step > 0.0 and nudged > max_pwm:
                        if self.target_pwm < max_pwm - 0.5:
                            nudged = max_pwm
                        else:
                            self.last_step_dir = -1
                            nudged = max(floor_pwm, self.target_pwm - 3.0)
                    delta = nudged - self.target_pwm
                    self.target_pwm = nudged
                    if self.auto_mode:
                        self.auto_fg_nudge_pct += delta
                    else:
                        self.last_manual_pwm = nudged
                    self.res_dwell_since_ms = 0
            else:
                self.res_dwell_since_ms = 0
        else:
            self.res_dwell_since_ms = 0

        # 1c. v5.2 Closed-loop modal safety RPM cap (<= 3350 RPM, FW-P1-3 cal anti-loop + FW-P1-5 fast convergence)
        if not self.rpm_cap_unlocked and self.state in (self.STARTING, self.RUNNING) and not math.isnan(self.rpm):
            if self.rpm > self.max_safe_rpm:
                if self.overspeed_since_ms == 0:
                    self.overspeed_since_ms = now
                overspeed_debounce_ms = 0 if self.rpm > 3500.0 else 1000
                if (now - self.overspeed_since_ms) >= overspeed_debounce_ms:
                    excess_pct = math.ceil((self.rpm - self.max_safe_rpm) / (self.rated_rpm / 100.0))
                    step_dn = max(2.0, min(10.0, excess_pct + 1.0))
                    base_cap = min(self.target_pwm, self.applied_pwm)
                    capped = max(self.pwm_sleep_min, base_cap - step_dn)
                    if self.cal_active:
                        if self.cal_step == 3 and self.cal_top_pwm > 79.0:
                            self.cal_top_pwm = max(79.0, min(self.cal_top_pwm - 1.0, capped))
                            self.target_pwm = self.cal_top_pwm
                            self.cal_step_start_ms = 0
                        elif self.cal_step == 3 and self.applied_pwm > 79.5:
                            self.target_pwm = 79.0
                            self.cal_step_start_ms = 0
                        else:
                            self.cal_active = False
                            self.cal_step_start_ms = 0
                            self.target_pwm = min(self.pwm_mid, capped)
                            self.last_manual_pwm = self.target_pwm
                    else:
                        delta = capped - self.target_pwm
                        self.target_pwm = capped
                        if self.auto_mode:
                            self.auto_fg_nudge_pct += delta
                        elif self.bedtime_purge_start_ms == 0:
                            self.last_manual_pwm = capped
                    self.rpm_cap_active_alarm = True
                    self.overspeed_since_ms = 0
            else:
                self.overspeed_since_ms = 0
        else:
            self.overspeed_since_ms = 0

        if self.state == self.RUNNING and self.applied_pwm > 0.0:
            self.filter_weighted_sec_ram += self.applied_pwm / 100.0
        if self.filter_last_flush_ms == 0:
            self.filter_last_flush_ms = now
        if (now - self.filter_last_flush_ms) >= 3_600_000:
            self.filter_last_flush_ms = now
            if self.filter_weighted_sec_ram > 0.0:
                self.filter_weighted_hours += self.filter_weighted_sec_ram / 3600.0
                self.filter_weighted_sec_ram = 0.0
                self.flash_writes += 1

        cal_pts = [53.0, 64.0, 76.0, self.cal_top_pwm]
        if self.cal_active and self.state == self.RUNNING:
            target = cal_pts[self.cal_step]
            self.target_pwm = target
            if abs(self.applied_pwm - target) <= 0.5:
                if self.cal_step_start_ms == 0:
                    self.cal_step_start_ms = now
                    self.cal_sum_p = 0.0
                    self.cal_sum_rpm = 0.0
                    self.cal_samples = 0
                elapsed = now - self.cal_step_start_ms
                if elapsed >= 10_000:
                    self.cal_sum_p += self.power_w
                    self.cal_sum_rpm += self.rpm
                    self.cal_samples += 1
                if elapsed >= 20_000 and self.cal_samples > 0:
                    self.base_power[self.cal_step] = self.cal_sum_p / self.cal_samples
                    self.base_rpm[self.cal_step] = self.cal_sum_rpm / self.cal_samples
                    self.cal_step += 1
                    self.cal_step_start_ms = 0
                    if self.cal_step >= 4:
                        self.base_top_pwm = self.cal_top_pwm
                        self.base_valid = True
                        self.cal_active = False
                        self.target_pwm = self.pwm_mid
                        self.flash_writes += 1

        # 4. Dual-variable health monitor strictly gated inside [52.0%, hm_top] (resonance-free v6.0 nodes {53,64,76,hm_top})
        hm_top = self.base_top_pwm if 79.0 <= self.base_top_pwm <= 95.0 else 84.0
        hm_pts = [53.0, 64.0, 76.0, hm_top]
        if (not self.cal_active and self.base_valid and self.state == self.RUNNING and
                abs(self.applied_pwm - self.target_pwm) <= 1.0 and
                52.0 <= self.applied_pwm <= hm_top):
            if self.steady_since_ms == 0:
                self.steady_since_ms = now
            if (now - self.steady_since_ms) >= 30_000:
                d = self.applied_pwm
                seg = 0 if d < 64.0 else (1 if d < 76.0 else 2)
                t = max(0.0, min(1.0, (d - hm_pts[seg]) / (hm_pts[seg + 1] - hm_pts[seg])))
                p0_c = max(0.0, self.base_power[seg]) ** (1.0 / 3.0)
                p1_c = max(0.0, self.base_power[seg + 1]) ** (1.0 / 3.0)
                p_exp = (p0_c + t * (p1_c - p0_c)) ** 3
                r_exp = self.base_rpm[seg] + t * (self.base_rpm[seg + 1] - self.base_rpm[seg])
                if p_exp > 1.0 and r_exp > 100.0:
                    if self.power_w < p_exp * 0.90:
                        if self.clog_since_ms == 0:
                            self.clog_since_ms = now
                        if (now - self.clog_since_ms) >= 600_000:
                            self.filter_clog_alarm = True
                    else:
                        self.clog_since_ms = 0
                        self.filter_clog_alarm = False

                    if self.power_w > p_exp * 1.10 and self.rpm < r_exp * 0.95:
                        if self.bearing_since_ms == 0:
                            self.bearing_since_ms = now
                        if (now - self.bearing_since_ms) >= 600_000:
                            self.bearing_fault_alarm = True
                    else:
                        self.bearing_since_ms = 0
                        self.bearing_fault_alarm = False
        else:
            self.steady_since_ms = 0
            self.clog_since_ms = 0
            self.bearing_since_ms = 0

        self._sync_fan_entity()
        self._update_led()

    def advance_seconds(self, seconds: int, plant_hook=None):
        for _ in range(seconds):
            for _ in range(5):
                if plant_hook:
                    plant_hook(self)
                self.tick_200ms()
            self.tick_1s()


class TestGateCStaticAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.yaml_text = YAML_PATH.read_text(encoding="utf-8")
        cls.params = json.loads(PARAMS_PATH.read_text(encoding="utf-8"))

    def test_params_sha256_in_sync(self):
        res = subprocess.run([sys.executable, str(SYNC_SCRIPT), "--check"], capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, msg=res.stdout + res.stderr)

    def test_zero_forbidden_esp32_gpios(self):
        code_only = "\n".join(line.split("#")[0] for line in self.yaml_text.splitlines())
        used_pins = {int(m) for m in re.findall(r"\bGPIO(\d+)\b", code_only)}
        forbidden = {0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 16, 17}
        expected = {18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35}
        self.assertEqual(used_pins & forbidden, set(), f"Forbidden GPIOs detected: {used_pins & forbidden}")
        self.assertEqual(used_pins, expected, f"GPIO set mismatch: {used_pins} vs {expected}")

    def test_offline_no_reboot_and_reliability_config(self):
        t = self.yaml_text
        self.assertIn("type: esp-idf", t)
        self.assertGreaterEqual(t.count("reboot_timeout: 0s"), 2)
        self.assertRegex(t, r"web_server:\s*\n(?:[ \t]+.*\n)*?[ \t]+version:\s*3")
        self.assertRegex(t, r"web_server:\s*\n(?:[ \t]+.*\n)*?[ \t]+local:\s*true")
        self.assertIn("type: digest", t)
        self.assertIn("captive_portal:", t)
        self.assertIn("ota:", t)
        self.assertIn("safe_mode:", t)
        self.assertRegex(t, r"logger:\s*\n[ \t]+level:\s*WARN\s*\n[ \t]+baud_rate:\s*0")
        self.assertRegex(t, r"preferences:\s*\n[ \t]+flash_write_interval:\s*5min")
        self.assertIn("platform: debug", t)

    def test_v5_1_hardened_safety_and_anti_regression_gates(self):
        t = self.yaml_text
        self.assertIn("priority: 800", t)
        self.assertIn("priority: -100", t)
        self.assertIn("restore_mode: ALWAYS_OFF", t)
        self.assertIn("zero_means_zero: true", t)
        self.assertRegex(t, r"pin:\s*\n[ \t]+number:\s*GPIO25\s*\n[ \t]+inverted:\s*true")
        # v6.0 speeds, shifted dual resonance bands (P06 sleeves), 3350 RPM cap & 3.6A overcurrent
        self.assertIn('pwm_sleep_min: "15"', t)
        self.assertIn('pwm_sleep: "17"', t)
        self.assertIn('pwm_low: "53"', t)
        self.assertIn('pwm_mid: "64"', t)
        self.assertIn('pwm_high: "76"', t)
        self.assertIn('pwm_boost: "85"', t)
        self.assertIn('fan_max_safe_rpm: "3350"', t)
        self.assertIn('fan_overcurrent_a: "3.6"', t)
        self.assertIn('avoid_rpm_min: "720"', t)
        self.assertIn('avoid_rpm_max: "1020"', t)
        self.assertIn('avoid2_rpm_min: "1040"', t)
        self.assertIn('avoid2_rpm_max: "1980"', t)
        self.assertIn("sw_unlock_rpm_cap", t)
        self.assertIn("alarm_rpm_cap_active", t)
        self.assertIn("g_rpm_cap_unlocked", t)
        self.assertIn("g_cal_top_pwm", t)
        self.assertIn("g_base_top_pwm", t)
        # v6.0 Resonance-free calibration {53, 64, 76, hm_top} & health monitor strictly inside [52.0f, hm_top]
        self.assertIn("const float cal_pts[4] = {53.0f, 64.0f, 76.0f, id(g_cal_top_pwm)};", t)
        self.assertIn("id(g_applied_pwm) >= 52.0f && id(g_applied_pwm) <= hm_top", t)
        self.assertNotIn("{30.0f, 50.0f, 70.0f", t)
        self.assertNotIn("id(g_applied_pwm) >= 28.0f", t)
        # P1-1: No stale `< ${pwm_sleep}.0f` lower-bound clipping
        self.assertNotIn("sp < ${pwm_sleep}.0f", t)
        self.assertNotIn("id(g_target_pwm) < ${pwm_sleep}.0f", t)
        self.assertNotIn(">= ${pwm_sleep}.0f ?", t)
        self.assertNotIn(">= ${pwm_sleep}; d--", t)
        # P1-4: 1s polling on fan_rpm and ina226 + 12s (12000UL) STARTING grace
        self.assertRegex(t, r"id:\s*fan_rpm[\s\S]*?update_interval:\s*1s")
        self.assertRegex(t, r"platform:\s*ina226[\s\S]*?update_interval:\s*1s")
        self.assertIn("12000UL", t)
        # P1-5 & P2-3 & P2-4 & v5.2 FW-P0-1 / FW-P1-1..P1-5
        self.assertIn("id(g_sleep_mode) = (!id(g_auto_mode) && id(g_target_pwm) <= ${pwm_sleep}.0f);", t)
        self.assertIn("call.set_preset_mode(desired_preset)", t)
        # FW-P0-1: sync_fan_entity clears preset_mode_ when OFF + on_turn_on fallback via apply_preset_mode
        self.assertIn("id(apply_preset_mode).execute();", t)
        self.assertIn("call.set_state(false);", t)
        self.assertIn("call.set_speed(keep_spd);", t)
        self.assertIn("id(deferred_sync_fan).execute();", t)
        # FW-P1-1: EC11 GPIO27 / GPIO32 / GPIO33 all have pullup: true
        self.assertRegex(t, r"number:\s*GPIO27[\s\S]{0,80}pullup:\s*true")
        self.assertRegex(t, r"number:\s*GPIO32[\s\S]{0,80}pullup:\s*true")
        self.assertRegex(t, r"number:\s*GPIO33[\s\S]{0,80}pullup:\s*true")
        # FW-P1-2: Boost 30m timer restored on turn_on & cmd_toggle_power
        self.assertIn("id(g_boost_start_ms) = (!id(g_auto_mode) && id(g_target_pwm) >= ${pwm_boost}.0f) ? now : 0;", t)
        self.assertIn("id(g_boost_start_ms) = (id(g_target_pwm) >= ${pwm_boost}.0f) ? now : 0;", t)
        # FW-P1-3 / FW-P1-4 / FW-P1-5 / 49.7-day rollover
        self.assertIn("id(g_cal_step) == 3 && id(g_cal_top_pwm) > 79.0f", t)
        self.assertIn("is_crossing_band", t)
        self.assertIn("? 6.0f : ramp_step", t)
        self.assertIn("(r_meas > 3500.0f) ? 0UL : 1000UL", t)
        self.assertIn("if ((now - id(g_fault_ts)[i]) > 600000UL)", t)
        # Clean v5.2 comments (zero stale 1N5822, 1N5819, old clog ranges, 100% Boost)
        self.assertIn("-1.7%..+1.8%", t)
        self.assertNotIn("-1.4%..+2.3%", t)
        self.assertNotIn("-1.6%..+2.2%", t)
        self.assertNotIn("15-min 100% Boost", t)
        self.assertNotIn("1N5822", t)
        self.assertNotIn("1N5819", t)
        self.assertNotIn("74AHCT1G125", t)
        self.assertNotIn("AOD409", t)
        self.assertNotIn("GPIO23 100k PD", t)

    def test_flash_wear_arithmetic_proof(self):
        in_globals = False
        cur_id = None
        persistent = set()
        for line in self.yaml_text.splitlines():
            if line.startswith("globals:"):
                in_globals = True
                continue
            if in_globals and line and not line[0].isspace() and not line.startswith("#"):
                in_globals = False
            if not in_globals:
                continue
            m_id = re.match(r"^\s*-\s+id:\s+(\w+)", line)
            if m_id:
                cur_id = m_id.group(1)
            m_rv = re.match(r"^\s*restore_value:\s*(true|false)", line)
            if m_rv and cur_id and m_rv.group(1) == "true":
                persistent.add(cur_id)
        expected_persistent = {
            "g_saved_on", "g_saved_speed", "g_saved_mode",
            "g_base_valid", "g_base_power", "g_base_rpm", "g_base_top_pwm",
            "g_filter_weighted_hours",
        }
        self.assertEqual(persistent, expected_persistent, f"Unexpected persistent globals: {persistent}")
        self.assertIn("3600000UL", self.yaml_text)
        self.assertIn("flash_write_interval: 5min", self.yaml_text)


class TestGateCStateMachine(unittest.TestCase):
    def setUp(self):
        self.params = json.loads(PARAMS_PATH.read_text(encoding="utf-8"))
        self.fsm = PurifierFSMModel(self.params)

    def _healthy_plant(self, m: PurifierFSMModel):
        if m.motor_power_sw and m.applied_pwm >= 15.0:
            m.rpm = m.rated_rpm * (m.applied_pwm / 100.0)
            m.power_w = 72.0 * (m.applied_pwm / 100.0) ** 3
            m.current_a = m.power_w / 24.0
        else:
            m.rpm = 0.0
            m.power_w = 0.0
            m.current_a = 0.0

    def test_tc1_tc2_interlock_open_boot_and_safe_close(self):
        self.fsm.boot(interlock_closed=False)
        self.assertEqual(self.fsm.state, PurifierFSMModel.INTERLOCK_OPEN)
        self.assertFalse(self.fsm.motor_power_sw)
        self.assertEqual(self.fsm.ledc_level, 0.0)

        self.fsm.cmd_toggle_power()
        self.fsm.cmd_set_preset("High")
        self.fsm.advance_seconds(3)
        self.assertEqual(self.fsm.state, PurifierFSMModel.INTERLOCK_OPEN)
        self.assertFalse(self.fsm.motor_power_sw)

        self.fsm.set_interlock(True)
        self.fsm.advance_seconds(2)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.assertFalse(self.fsm.motor_power_sw)

    def test_tc3_normal_start_ramp_limit_and_interlock_cut(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_preset("High")
        self.fsm.advance_seconds(1, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STARTING)
        self.assertTrue(self.fsm.motor_power_sw)

        self.fsm.advance_seconds(12, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertAlmostEqual(self.fsm.applied_pwm, self.fsm.pwm_high, places=1)
        self.assertLessEqual(self.fsm.max_observed_ramp_pct_per_s, 15.01)

        self.fsm.set_interlock(False)
        self.assertEqual(self.fsm.state, PurifierFSMModel.INTERLOCK_OPEN)
        self.assertFalse(self.fsm.motor_power_sw)
        self.assertEqual(self.fsm.ledc_level, 0.0)

    def test_tc4_fg_disconnect_3_retries_to_lockout_and_ec11_unlock(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_preset("Mid")
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)

        def fg_unplugged(m: PurifierFSMModel):
            self._healthy_plant(m)
            m.rpm = 0.0

        self.fsm.advance_seconds(6, fg_unplugged)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STALL_RETRY)
        self.assertEqual(self.fsm.fault_count_10m, 1)

        self.fsm.advance_seconds(18, fg_unplugged)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STALL_RETRY)
        self.assertEqual(self.fsm.fault_count_10m, 2)

        self.fsm.advance_seconds(18, fg_unplugged)
        self.assertEqual(self.fsm.state, PurifierFSMModel.LOCKOUT)
        self.assertEqual(self.fsm.fault_count_10m, 3)
        self.assertFalse(self.fsm.motor_power_sw)
        self.assertFalse(self.fsm.saved_on)

        self.fsm.cmd_toggle_power()
        self.fsm.set_interlock(False)
        self.fsm.set_interlock(True)
        self.fsm.advance_seconds(2, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.LOCKOUT)

        self.fsm.cmd_unlock_lockout()
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.assertEqual(self.fsm.fault_count_10m, 0)

    def test_tc5_overcurrent_2s_fault(self):
        self.assertAlmostEqual(self.fsm.overcurrent_a, 3.6, places=2)
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_preset("High")
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)

        def overcurrent_plant(m: PurifierFSMModel):
            self._healthy_plant(m)
            m.current_a = m.overcurrent_a + 0.4

        self.fsm.advance_seconds(3, overcurrent_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STALL_RETRY)
        self.assertEqual(self.fsm.last_fault_reason, 2)

    def test_tc6_ec11_offline_controls_and_preset_sync(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_toggle_power()
        self.assertTrue(self.fsm.want_run)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_mid)
        self.fsm.advance_seconds(1, self._healthy_plant)
        self.assertEqual(self.fsm.entity_preset, "Mid")

        self.fsm.cmd_step_speed(5)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_mid + 5)
        self.assertEqual(self.fsm.entity_preset, "")

        self.fsm.cmd_step_speed(-5)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_mid)
        self.assertEqual(self.fsm.entity_preset, "Mid")

        self.fsm.cmd_toggle_auto()
        self.assertTrue(self.fsm.auto_mode)
        self.assertEqual(self.fsm.entity_preset, "Auto")

        self.fsm.cmd_toggle_auto()
        self.assertFalse(self.fsm.auto_mode)

        self.fsm.cmd_toggle_power()
        self.fsm.advance_seconds(1, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.COASTING_DOWN)
        self.fsm.advance_seconds(16, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)

    def test_tc7_pms5003_60s_timeout_fallback_to_manual(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.feed_pms(55.0)
        self.fsm.cmd_set_preset("Auto")
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertTrue(self.fsm.auto_mode)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_mid)

        self.fsm.advance_seconds(65, self._healthy_plant)
        self.assertFalse(self.fsm.auto_mode)
        self.assertTrue(self.fsm.pms_offline_flag)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)

    def test_tc8_tc9_boost_30m_stepdown_and_sleep_led_off(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_preset("Boost")
        self.fsm.advance_seconds(15, self._healthy_plant)
        self.assertEqual(self.fsm.target_pwm, 85.0)
        self.assertEqual(self.fsm.entity_preset, "Boost")
        self.assertFalse(self.fsm.rpm_cap_active_alarm)
        self.assertLessEqual(self.fsm.rpm, 3350.0)
        self.assertLessEqual(self.fsm.led_brightness, 0.20)

        self.fsm.advance_seconds(1800, self._healthy_plant)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_high)
        self.assertEqual(self.fsm.entity_preset, "High")

        self.fsm.cmd_set_preset("Sleep")
        self.fsm.advance_seconds(10, self._healthy_plant)
        self.assertEqual(self.fsm.led_brightness, 0.0)

    def test_tc10_dual_variable_health_monitor(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_learn_baseline()
        self.fsm.advance_seconds(130, self._healthy_plant)
        self.assertTrue(self.fsm.base_valid)
        self.assertEqual(self.fsm.base_top_pwm, 84.0)
        self.assertFalse(self.fsm.cal_active)

        self.fsm.cmd_set_preset("High")
        self.fsm.advance_seconds(5, self._healthy_plant)

        def clogged_plant(m: PurifierFSMModel):
            self._healthy_plant(m)
            m.power_w *= 0.85

        self.fsm.advance_seconds(650, clogged_plant)
        self.assertTrue(self.fsm.filter_clog_alarm)
        self.assertFalse(self.fsm.bearing_fault_alarm)

        def bearing_plant(m: PurifierFSMModel):
            self._healthy_plant(m)
            m.power_w *= 1.15
            m.rpm *= 0.92

        self.fsm.advance_seconds(650, bearing_plant)
        self.assertFalse(self.fsm.filter_clog_alarm)
        self.assertTrue(self.fsm.bearing_fault_alarm)

    def test_tc11_weighted_filter_life_hourly_flash_flush(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_preset("Mid")
        self.fsm.advance_seconds(13, self._healthy_plant)
        writes_before = self.fsm.flash_writes
        for _ in range(86400):
            self.fsm.now_ms += 1000
            self.fsm.tick_1s()
        writes_24h = self.fsm.flash_writes - writes_before
        self.assertLessEqual(writes_24h, 24)
        self.assertGreaterEqual(writes_24h, 23)
        expected_h = 24.0 * (self.fsm.pwm_mid / 100.0)
        self.assertAlmostEqual(self.fsm.filter_weighted_hours, expected_h, delta=0.5)

    def test_tc12_p1_6_power_loss_soft_start_auto_restore(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_preset("Mid")
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertTrue(self.fsm.saved_on)
        self.assertEqual(self.fsm.saved_speed, self.fsm.pwm_mid)

        self.fsm.max_observed_ramp_pct_per_s = 0.0
        self.fsm.boot(interlock_closed=True)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STARTING)
        self.assertEqual(self.fsm.applied_pwm, 0.0)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_mid)
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertAlmostEqual(self.fsm.applied_pwm, self.fsm.pwm_mid, places=1)
        self.assertLessEqual(self.fsm.max_observed_ramp_pct_per_s, 15.01)

        self.fsm.cmd_set_preset("Boost")
        self.fsm.boot(interlock_closed=True)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STARTING)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_high)

        self.fsm.boot(interlock_closed=False)
        self.assertEqual(self.fsm.state, PurifierFSMModel.INTERLOCK_OPEN)
        self.assertFalse(self.fsm.motor_power_sw)

        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_toggle_power()
        self.assertFalse(self.fsm.saved_on)
        self.fsm.boot(interlock_closed=True)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.assertFalse(self.fsm.motor_power_sw)

    def test_tc13_p1_2b_structural_resonance_avoidance_band(self):
        r_rated = float(self.params["fan"]["rated_rpm"])
        m = PurifierFSMModel(self.params, avoid_rpm_min=0.45 * r_rated, avoid_rpm_max=0.55 * r_rated)
        m.boot(interlock_closed=True)
        m.cmd_set_speed(42)
        self.assertEqual(m.target_pwm, 42.0)

        m.cmd_step_speed(5)
        self.assertEqual(m.target_pwm, 56.0)

        m.cmd_step_speed(-5)
        self.assertEqual(m.target_pwm, 44.0)

        m.cmd_set_speed(47)
        self.assertEqual(m.target_pwm, 44.0)
        m.cmd_set_speed(53)
        self.assertEqual(m.target_pwm, 56.0)

    def test_tc13b_r2_p1_3_calibrated_nonzero_intercept_ec_curve(self):
        m = PurifierFSMModel(self.params, avoid_rpm_min=680.0, avoid_rpm_max=1030.0)
        m.pwm_sleep = 28.0
        m.base_valid = True
        m.base_top_pwm = 90.0
        # Linear EC curve: rpm(d) = 200 + 26*d at v6.0 nodes {53, 64, 76, 90} -> {1578, 1864, 2176, 2540}
        m.base_rpm = [1578.0, 1864.0, 2176.0, 2540.0]
        m.base_power = [18.0, 30.0, 46.0, 62.0]
        m.boot(interlock_closed=True)

        m.cmd_set_speed(35)
        self.assertEqual(m.target_pwm, 35.0)

        m.cmd_step_speed(-5)
        self.assertEqual(m.target_pwm, 18.0)
        self.assertLess(m._pred_rpm(m.target_pwm), 680.0)

        m2 = PurifierFSMModel(self.params, avoid_rpm_min=850.0, avoid_rpm_max=1150.0)
        m2.pwm_sleep = 20.0
        m2.base_valid = True
        m2.base_top_pwm = 90.0
        # Linear EC curve: rpm(d) = 250 + 25*d at v6.0 nodes {53, 64, 76, 90} -> {1575, 1850, 2150, 2500}
        m2.base_rpm = [1575.0, 1850.0, 2150.0, 2500.0]
        m2.boot(interlock_closed=True)
        m2.cmd_set_speed(22)
        m2.cmd_step_speed(5)
        self.assertEqual(m2.target_pwm, 37.0)
        m2.cmd_step_speed(-5)
        self.assertEqual(m2.target_pwm, 23.0)

    def test_tc13c_r2_p1_3_uncalibrated_realtime_fg_escape(self):
        m = PurifierFSMModel(self.params, avoid_rpm_min=600.0, avoid_rpm_max=960.0)
        m.boot(interlock_closed=True)
        self.assertFalse(m.base_valid)

        def offset_ec_plant(model: PurifierFSMModel):
            if model.motor_power_sw and model.applied_pwm >= 15.0:
                model.rpm = 120.0 + 20.0 * model.applied_pwm
                model.power_w = 15.0
                model.current_a = 0.65
            else:
                model.rpm = 0.0
                model.power_w = 0.0
                model.current_a = 0.0

        m.cmd_set_speed(38)
        self.assertEqual(m.target_pwm, 38.0)
        m.advance_seconds(13, offset_ec_plant)
        self.assertEqual(m.state, PurifierFSMModel.RUNNING)

        m.advance_seconds(15, offset_ec_plant)
        self.assertGreater(m.rpm, 960.0)
        self.assertGreaterEqual(m.target_pwm, 44.0)
        self.assertEqual(m.res_dwell_since_ms, 0)

    def test_tc14_p1_8_coasting_down_15s_safety_state(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_preset("High")
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)

        self.fsm.cmd_toggle_power()
        self.fsm.advance_seconds(1, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.COASTING_DOWN)
        self.assertFalse(self.fsm.motor_power_sw)
        self.assertEqual(self.fsm.ledc_level, 0.0)
        self.assertGreater(self.fsm.led_brightness, 0.0)
        self.assertLessEqual(self.fsm.led_brightness, 0.20)

        self.fsm.advance_seconds(12, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.COASTING_DOWN)
        self.fsm.advance_seconds(3, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.assertEqual(self.fsm.led_brightness, 0.0)

        self.fsm.cmd_set_preset("Mid")
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.fsm.cmd_toggle_power()
        self.fsm.advance_seconds(2, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.COASTING_DOWN)
        self.fsm.cmd_toggle_power()
        self.fsm.advance_seconds(1, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STARTING)

    def test_tc15_v5_bedtime_purge_15m_auto_complete_off(self):
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_bedtime_purge_15m()
        self.assertTrue(self.fsm.want_run)
        self.assertFalse(self.fsm.saved_on)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_boost)
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertEqual(self.fsm.entity_preset, "Bedtime 15m")
        self.assertLessEqual(self.fsm.led_brightness, 0.20)
        self.assertLessEqual(self.fsm.rpm, 3350.0)

        self.fsm.advance_seconds(870, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertTrue(self.fsm.want_run)

        self.fsm.advance_seconds(22, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.COASTING_DOWN)
        self.assertFalse(self.fsm.motor_power_sw)
        self.fsm.advance_seconds(16, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.assertEqual(self.fsm.led_brightness, 0.0)
        self.assertFalse(self.fsm.saved_on)

    def test_tc16_p2_1_sleep_downward_escape_then_shift_up_alert(self):
        m = PurifierFSMModel(self.params, avoid_rpm_min=720.0, avoid_rpm_max=1020.0)
        m.boot(interlock_closed=True)
        m.cmd_set_preset("Sleep")

        def slightly_fast_sleep_fan(mod):
            if mod.motor_power_sw and mod.applied_pwm >= 14.0:
                mod.rpm = 45.0 * mod.applied_pwm  # 17%->765 (in Band 1), 15%->675 (SAFE < 720)
                mod.power_w = 3.0
                mod.current_a = 0.15
            else:
                mod.rpm = 0.0

        m.advance_seconds(13, slightly_fast_sleep_fan)
        self.assertEqual(m.state, PurifierFSMModel.RUNNING)
        m.advance_seconds(20, slightly_fast_sleep_fan)
        self.assertLess(m.rpm, 720.0)
        self.assertLess(m.target_pwm, m.pwm_sleep)
        self.assertFalse(m.sleep_shifted_up)
        self.assertEqual(m.led_brightness, 0.0)

        m2 = PurifierFSMModel(self.params, avoid_rpm_min=720.0, avoid_rpm_max=1020.0)
        m2.boot(interlock_closed=True)
        m2.cmd_set_preset("Sleep")
        visited_pwms = set()

        def high_floor_fan(mod):
            visited_pwms.add(round(mod.target_pwm))
            if mod.motor_power_sw and mod.applied_pwm >= 14.0:
                mod.rpm = 460.0 + 20.0 * mod.applied_pwm  # 15%->760 (in band), 29%->1040 (safe > 1020)
                mod.power_w = 5.0
                mod.current_a = 0.25
            else:
                mod.rpm = 0.0

        m2.advance_seconds(13, high_floor_fan)
        m2.advance_seconds(40, high_floor_fan)
        self.assertIn(15, visited_pwms)
        self.assertGreater(m2.rpm, 1020.0)
        self.assertTrue(m2.sleep_shifted_up)
        self.assertAlmostEqual(m2.led_brightness, 0.04, places=2)

    def test_tc17_p2_2_auto_mode_no_tug_of_war_with_fg_escape(self):
        m = PurifierFSMModel(self.params, avoid_rpm_min=600.0, avoid_rpm_max=960.0,
                             avoid2_rpm_min=1200.0, avoid2_rpm_max=1760.0)
        m.boot(interlock_closed=True)
        m.feed_pms(25.0)  # Tier 1 = Low (48%)
        m.cmd_set_preset("Auto")

        def offset_auto_plant(mod):
            mod.feed_pms(25.0)
            if mod.motor_power_sw and mod.applied_pwm >= 15.0:
                mod.rpm = 120.0 + 30.0 * mod.applied_pwm  # 48%->1560 (in Band 2), 57%->1830 (safe > 1760)
                mod.power_w = 12.0
                mod.current_a = 0.5
            else:
                mod.rpm = 0.0

        m.advance_seconds(13, offset_auto_plant)
        self.assertEqual(m.state, PurifierFSMModel.RUNNING)
        m.advance_seconds(25, offset_auto_plant)
        self.assertGreater(m.rpm, 1760.0)
        self.assertGreater(m.auto_fg_nudge_pct, 0.0)
        settled_pwm = m.target_pwm
        m.advance_seconds(10, offset_auto_plant)
        self.assertEqual(m.target_pwm, settled_pwm)

    def test_tc18_p0_7_sleep_28_pct_15min_never_false_clog_alarm(self):
        """[P0-7 Regression] Fresh filter running Sleep (17%) for 15+ min MUST NOT trigger clog alarm."""
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_learn_baseline()
        self.fsm.advance_seconds(130, self._healthy_plant)
        self.assertTrue(self.fsm.base_valid)

        self.fsm.cmd_set_preset("Sleep")
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_sleep)
        self.fsm.advance_seconds(950, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertAlmostEqual(self.fsm.applied_pwm, self.fsm.pwm_sleep, places=1)
        self.assertFalse(self.fsm.filter_clog_alarm)
        self.assertFalse(self.fsm.bearing_fault_alarm)

        # Also verify > hm_top (e.g. unlocked 100%) never triggers false alarm
        self.fsm.cmd_set_unlock_rpm_cap(True)
        self.fsm.cmd_set_speed(100)
        self.fsm.advance_seconds(950, self._healthy_plant)
        self.assertFalse(self.fsm.filter_clog_alarm)
        self.assertFalse(self.fsm.bearing_fault_alarm)

    def test_tc19_v5_3350_rpm_closed_loop_cap_and_unlock(self):
        """[Opus 5.5 P0-1] Closed-loop 3350 RPM cap handles overspeeding fan even at <=85%, unlocks after phyphox."""
        self.fsm.boot(interlock_closed=True)
        self.assertFalse(self.fsm.rpm_cap_unlocked)
        self.assertEqual(self.fsm.max_safe_rpm, 3350.0)

        # Even if real fan spins +8% faster than nominal (85% -> 3580 RPM > 3350!), closed-loop cap throttles it!
        def fast_fan_plant(m: PurifierFSMModel):
            if m.motor_power_sw and m.applied_pwm >= 15.0:
                m.rpm = 4212.0 * (m.applied_pwm / 100.0)
                m.power_w = 72.0 * (m.applied_pwm / 100.0) ** 3
                m.current_a = m.power_w / 24.0
            else:
                m.rpm = 0.0
                m.power_w = 0.0
                m.current_a = 0.0

        self.fsm.cmd_set_preset("Boost")  # 85%
        self.fsm.advance_seconds(18, fast_fan_plant)
        self.assertLessEqual(self.fsm.rpm, 3350.0)
        self.assertLess(self.fsm.target_pwm, 85.0)
        self.assertTrue(self.fsm.rpm_cap_active_alarm)

        # Unlock after bench phyphox tap test confirms f1 >= 162.5 Hz -> 100% (3900 RPM) permitted
        self.fsm.cmd_set_unlock_rpm_cap(True)
        self.fsm.cmd_set_speed(100)
        self.fsm.advance_seconds(12, self._healthy_plant)
        self.assertAlmostEqual(self.fsm.applied_pwm, 100.0, places=1)
        self.assertAlmostEqual(self.fsm.rpm, 3900.0, delta=5.0)
        self.assertFalse(self.fsm.rpm_cap_active_alarm)

        # Re-lock while running at 3900 RPM -> immediately front-end clamps to 85% (3315 RPM <= 3350)!
        self.fsm.cmd_set_unlock_rpm_cap(False)
        self.assertLessEqual(self.fsm.target_pwm, 85.0)
        self.fsm.advance_seconds(5, self._healthy_plant)
        self.assertLessEqual(self.fsm.rpm, 3350.0)

    def test_tc20_p1_1_sleep_17_to_27_survives_power_loss_without_jumping_to_mid(self):
        """[P1-1 Regression] Sleep speeds in 15-17% MUST NOT jump to Mid on reboot or turn_on."""
        for test_pwm in (15, 16, 17):
            m = PurifierFSMModel(self.params)
            m.boot(interlock_closed=True)
            m.cmd_set_speed(test_pwm)
            self.assertEqual(m.target_pwm, float(test_pwm))
            self.assertTrue(m.sleep_mode)
            self.assertEqual(m.saved_speed, float(test_pwm))
            self.assertEqual(m.saved_mode, 2)

            m.boot(interlock_closed=True)
            self.assertEqual(m.state, PurifierFSMModel.STARTING)
            self.assertEqual(m.target_pwm, float(test_pwm))
            self.assertTrue(m.sleep_mode)

            m.cmd_turn_off()
            m.tick_200ms()  # Allow 20ms deferred_sync_fan to clear preset_mode_
            m.cmd_turn_on()
            self.assertEqual(m.target_pwm, float(test_pwm))
            self.assertTrue(m.sleep_mode)

    def test_tc21_p1_2_bedtime_cleared_on_fault_lockout_unlock_and_learn(self):
        """[P1-2 Regression] Bedtime 15m timer cleared on fault/unlock/learn_baseline/turn_on."""
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_bedtime_purge_15m()
        self.assertNotEqual(self.fsm.bedtime_purge_start_ms, 0)

        def stall_plant(m: PurifierFSMModel):
            m.rpm = 0.0
            m.current_a = 0.2

        self.fsm.advance_seconds(50, stall_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.LOCKOUT)
        self.assertEqual(self.fsm.bedtime_purge_start_ms, 0)

        self.fsm.advance_seconds(960, self._healthy_plant)
        self.fsm.cmd_unlock_lockout()
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.fsm.cmd_turn_on()
        self.fsm.advance_seconds(14, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertTrue(self.fsm.want_run)

        m2 = PurifierFSMModel(self.params)
        m2.boot(interlock_closed=True)
        m2.cmd_bedtime_purge_15m()
        m2.advance_seconds(850, self._healthy_plant)
        m2.cmd_learn_baseline()
        self.assertEqual(m2.bedtime_purge_start_ms, 0)
        m2.advance_seconds(130, self._healthy_plant)
        self.assertTrue(m2.base_valid)
        self.assertFalse(m2.cal_active)
        self.assertEqual(m2.state, PurifierFSMModel.RUNNING)

    def test_tc22_p1_3_double_click_auto_from_off_starts_immediately(self):
        """[P1-3 Regression] Double-clicking Auto from OFF with no PMS5003 immediately spins up at pwm_low."""
        self.fsm.boot(interlock_closed=True)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.assertEqual(self.fsm.target_pwm, 0.0)

        self.fsm.cmd_toggle_auto()
        self.assertTrue(self.fsm.want_run)
        self.assertTrue(self.fsm.auto_mode)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_low)  # 48%

        self.fsm.advance_seconds(1, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.STARTING)
        self.assertTrue(self.fsm.motor_power_sw)
        self.fsm.advance_seconds(12, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertAlmostEqual(self.fsm.applied_pwm, self.fsm.pwm_low, places=1)

    def test_tc23_p1_4_median3_startup_and_p1_5_true_17_pct_probe(self):
        """[P1-4 & P1-5 Regression] 1s median(3) + 2.5s EC soft-start passes 12s STARTING; Sleep tests 17%."""
        m = PurifierFSMModel(self.params)
        m.boot(interlock_closed=True)
        m.cmd_set_preset("Sleep")
        raw_buf = [0.0, 0.0, 0.0]
        last_sec = [-1]

        def delayed_median3_plant(mod: PurifierFSMModel):
            sec = mod.now_ms // 1000
            if sec != last_sec[0]:
                last_sec[0] = sec
                raw = (mod.rated_rpm * (mod.applied_pwm / 100.0)) if (mod.motor_power_sw and mod.now_ms >= 3000) else 0.0
                raw_buf.pop(0)
                raw_buf.append(raw)
                mod.rpm = statistics.median(raw_buf)
            mod.power_w = 5.0 if mod.motor_power_sw else 0.0
            mod.current_a = mod.power_w / 24.0

        m.advance_seconds(13, delayed_median3_plant)
        self.assertEqual(m.state, PurifierFSMModel.RUNNING)
        self.assertEqual(m.fault_count_10m, 0)

        # Fan where 17%..16% stay inside Band 1 [720,1020], ONLY 15% drops < 720 (705 RPM)!
        m2 = PurifierFSMModel(self.params, avoid_rpm_min=720.0, avoid_rpm_max=1020.0)
        m2.boot(interlock_closed=True)
        m2.cmd_set_preset("Sleep")

        def exact_15_escape_fan(mod: PurifierFSMModel):
            if mod.motor_power_sw and mod.applied_pwm >= 14.0:
                mod.rpm = 330.0 + 25.0 * mod.applied_pwm  # 17%->755, 16%->730 (in band), 15%->705 (<720 SAFE!)
                mod.power_w = 3.0
                mod.current_a = 0.15
            else:
                mod.rpm = 0.0

        m2.advance_seconds(13, exact_15_escape_fan)
        m2.advance_seconds(35, exact_15_escape_fan)
        self.assertEqual(m2.target_pwm, 15.0)
        self.assertLess(m2.rpm, 720.0)
        self.assertFalse(m2.sleep_shifted_up)
        self.assertEqual(m2.led_brightness, 0.0)

        # Calibrated on_preset_set("Sleep") immediately jumps via pred_rpm (rpm(d) = 280 + 28*d at {53,64,76,84})
        m3 = PurifierFSMModel(self.params, avoid_rpm_min=720.0, avoid_rpm_max=1020.0)
        m3.base_valid = True
        m3.base_top_pwm = 84.0
        m3.base_rpm = [1764.0, 2072.0, 2408.0, 2632.0]  # 280+28*d: 17%->756, 16%->728 (in band), 15%->700 (<720 SAFE)
        m3.boot(interlock_closed=True)
        m3.cmd_set_preset("Sleep")
        self.assertEqual(m3.target_pwm, 15.0)
        self.assertFalse(m3.sleep_shifted_up)

    def test_tc24_v5_1_dual_resonance_bands_avoidance(self):
        """[v6.0] Shifted Band 1 [720,1020] & Band 2 [1040,1980] avoided cleanly by 17/53/64/76/85%."""
        m = PurifierFSMModel(
            self.params,
            avoid_rpm_min=720.0, avoid_rpm_max=1020.0,
            avoid2_rpm_min=1040.0, avoid2_rpm_max=1980.0,
        )
        m.boot(interlock_closed=True)

        # All 5 v6.0 presets sit cleanly OUTSIDE both shifted bands!
        for preset, expected in [("Sleep", 17.0), ("Low", 53.0), ("Mid", 64.0), ("High", 76.0), ("Boost", 85.0)]:
            m.cmd_set_preset(preset)
            self.assertEqual(m.target_pwm, expected)
            self.assertFalse(m._in_avoid_band(m._pred_rpm(m.target_pwm), 0.0))

        # Manual slider landing inside Band 1 (21% -> 819 RPM) snaps DOWN to 18% (702 RPM < 720)
        m.cmd_set_speed(21)
        self.assertEqual(m.target_pwm, 18.0)
        self.assertFalse(m._in_avoid_band(m._pred_rpm(m.target_pwm), 0.0))

        # Manual slider landing near top of Band 2 (46% -> 1794 RPM) snaps UP to 51% (1989 RPM > 1980)
        m.cmd_set_speed(46)
        self.assertEqual(m.target_pwm, 51.0)
        self.assertFalse(m._in_avoid_band(m._pred_rpm(m.target_pwm), 0.0))

        # Real-time FG: Sleep (17%) running slightly fast into Band 1 (755 RPM) pulls DOWN to 15% (666 < 720)!
        m2 = PurifierFSMModel(
            self.params,
            avoid_rpm_min=720.0, avoid_rpm_max=1020.0,
            avoid2_rpm_min=1040.0, avoid2_rpm_max=1980.0,
        )
        m2.boot(interlock_closed=True)
        m2.cmd_set_preset("Sleep")

        def fast_sleep_plant(mod: PurifierFSMModel):
            if mod.motor_power_sw and mod.applied_pwm >= 14.0:
                mod.rpm = 44.4 * mod.applied_pwm  # 17%->755 (Band 1!), 15%->666 (<720 SAFE!)
                mod.power_w = 3.0
                mod.current_a = 0.15
            else:
                mod.rpm = 0.0

        m2.advance_seconds(13, fast_sleep_plant)
        m2.advance_seconds(15, fast_sleep_plant)
        self.assertEqual(m2.target_pwm, 15.0)
        self.assertLess(m2.rpm, 720.0)
        self.assertFalse(m2.sleep_shifted_up)

    def test_tc25_v5_1_frontend_clamp_prevents_3900_spike_and_boost_85_clean(self):
        """[Verifier P1-2a/b] Locked mode front-end clamps 100% -> 85% immediately; Boost 85% zero false alarm."""
        self.fsm.boot(interlock_closed=True)
        max_rpm_seen = [0.0]

        def tracked_plant(m: PurifierFSMModel):
            self._healthy_plant(m)
            max_rpm_seen[0] = max(max_rpm_seen[0], m.rpm)

        # Command 100% while locked -> IMMEDIATELY clamped to 85% before motor ever ramps past 85%!
        self.fsm.cmd_set_speed(100)
        self.assertEqual(self.fsm.target_pwm, 85.0)
        self.assertTrue(self.fsm.rpm_cap_active_alarm)
        self.fsm.advance_seconds(20, tracked_plant)
        self.assertLessEqual(max_rpm_seen[0], 3350.0)  # Zero transient spike to 3900 RPM!

        # EC11 +5% from 85% stays capped at 85%
        self.fsm.cmd_step_speed(5)
        self.assertEqual(self.fsm.target_pwm, 85.0)

        # Normal Boost preset (85% -> 3315 RPM <= 3350): ZERO false alarm and retains "Boost" preset!
        self.fsm.cmd_set_preset("Boost")
        self.fsm.advance_seconds(20, tracked_plant)
        self.assertEqual(self.fsm.target_pwm, 85.0)
        self.assertEqual(self.fsm.entity_preset, "Boost")
        self.assertFalse(self.fsm.rpm_cap_active_alarm)

    def test_tc26_v5_1_calibration_respects_3350_cap_and_top_pwm(self):
        """[Verifier P1-2c] Learn Baseline 4th point uses 84% when locked (90% unlocked) & never exceeds 3350 RPM."""
        # Part A: Locked calibration on nominal 3900 RPM fan -> 4th point 84% (3276 RPM <= 3350)
        self.fsm.boot(interlock_closed=True)
        max_rpm_seen = [0.0]

        def tracked_plant(m: PurifierFSMModel):
            self._healthy_plant(m)
            max_rpm_seen[0] = max(max_rpm_seen[0], m.rpm)

        self.fsm.cmd_learn_baseline()
        self.assertEqual(self.fsm.cal_top_pwm, 84.0)
        self.fsm.advance_seconds(130, tracked_plant)
        self.assertTrue(self.fsm.base_valid)
        self.assertEqual(self.fsm.base_top_pwm, 84.0)
        self.assertLessEqual(max_rpm_seen[0], 3350.0)

        # Part B: Locked calibration on an unusually fast fan (84% -> 3528 RPM > 3350) -> 1c trims cal_top_pwm!
        m2 = PurifierFSMModel(self.params)
        m2.boot(interlock_closed=True)

        def fast_fan(m: PurifierFSMModel):
            if m.motor_power_sw and m.applied_pwm >= 15.0:
                m.rpm = 4200.0 * (m.applied_pwm / 100.0)
                m.power_w = 72.0 * (m.applied_pwm / 100.0) ** 3
                m.current_a = m.power_w / 24.0
            else:
                m.rpm = 0.0
                m.power_w = 0.0
                m.current_a = 0.0

        m2.cmd_learn_baseline()
        m2.advance_seconds(180, fast_fan)
        self.assertTrue(m2.base_valid)
        self.assertLess(m2.base_top_pwm, 84.0)  # Trimmed safely below 3350 RPM!
        self.assertLessEqual(m2.base_rpm[3], 3350.0)

        # Part C: Unlocked calibration uses 90%
        m3 = PurifierFSMModel(self.params)
        m3.boot(interlock_closed=True)
        m3.cmd_set_unlock_rpm_cap(True)
        m3.cmd_learn_baseline()
        self.assertEqual(m3.cal_top_pwm, 90.0)
        m3.advance_seconds(130, self._healthy_plant)
        self.assertTrue(m3.base_valid)
        self.assertEqual(m3.base_top_pwm, 90.0)

    def test_tc27_verifier_p1_5_ha_on_turn_on_restores_sleep_mode(self):
        """[Verifier P1-5 Regression] HA on_turn_on restoring 15-17% MUST restore sleep_mode (LED OFF & 15% floor)."""
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_speed(16)  # Sleep range (15..17%)
        self.assertTrue(self.fsm.sleep_mode)
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.led_brightness, 0.0)

        # Turn OFF then turn ON via HA fan.turn_on
        self.fsm.cmd_turn_off()
        self.assertFalse(self.fsm.sleep_mode)
        self.fsm.advance_seconds(16, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)

        self.fsm.cmd_turn_on()
        self.assertEqual(self.fsm.target_pwm, 16.0)
        self.assertTrue(self.fsm.sleep_mode)
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertEqual(self.fsm.led_brightness, 0.0)  # Sleep LED stays OFF!
        self.assertEqual(self.fsm.entity_preset, "Sleep")

    def test_tc28_fw_p0_1_second_night_bedtime_15m_and_auto_reselection(self):
        """[FW-P0-1] Second-night re-selection of 'Bedtime 15m' & 'Auto' works on real ESPHome TemplateFan."""
        # Night 1: Select "Bedtime 15m" via HA -> runs 15 min -> auto shuts down to COASTING_DOWN -> OFF
        self.fsm.boot(interlock_closed=True)
        self.fsm.ha_call(state=True, preset="Bedtime 15m")
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertEqual(self.fsm.entity_preset, "Bedtime 15m")
        self.assertEqual(self.fsm.entity_last_preset, "Bedtime 15m")

        # Complete 15 min (900s) + 16s coast-down
        self.fsm.advance_seconds(916, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        # Critical proof: sync_fan_entity cleared BOTH entity_preset AND ESPHome's last_preset!
        self.assertFalse(self.fsm.entity_on)
        self.assertEqual(self.fsm.entity_preset, "")
        self.assertEqual(self.fsm.entity_last_preset, "")

        # Night 2 (Case A — preset-only HA call without state=True): MUST fire on_preset_set & start!
        self.fsm.ha_call(preset="Bedtime 15m")
        self.assertTrue(self.fsm.want_run)
        self.assertNotEqual(self.fsm.bedtime_purge_start_ms, 0)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_boost)
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.assertEqual(self.fsm.entity_preset, "Bedtime 15m")

        # Case B — User turns OFF from "Auto" via HA, then IMMEDIATELY turns back ON with "Auto" BEFORE deferred sync!
        self.fsm.feed_pms(45.0)
        self.fsm.ha_call(state=True, preset="Auto")
        self.fsm.advance_seconds(2, self._healthy_plant)
        self.assertTrue(self.fsm.auto_mode)
        self.assertEqual(self.fsm.entity_preset, "Auto")

        self.fsm.ha_call(state=False)  # Preset is STILL "Auto" until deferred_sync_fan runs 20ms later!
        self.assertEqual(self.fsm.entity_preset, "Auto")
        self.assertEqual(self.fsm.entity_last_preset, "Auto")
        self.assertFalse(self.fsm.auto_mode)
        # Immediate re-select (state=True, preset="Auto"): on_preset_set won't fire, on_turn_on fallback MUST catch it!
        self.fsm.ha_call(state=True, preset="Auto")
        self.assertTrue(self.fsm.want_run)
        self.assertTrue(self.fsm.auto_mode)

        # Case C — User turns OFF from "Auto" via HA and waits 1s -> deferred/1s sync clears preset_mode_
        self.fsm.ha_call(state=False)
        self.fsm.advance_seconds(1, self._healthy_plant)
        self.assertEqual(self.fsm.entity_preset, "")
        self.assertEqual(self.fsm.entity_last_preset, "")
        # Next evening selecting preset-only "Auto" succeeds cleanly
        self.fsm.ha_call(preset="Auto")
        self.assertTrue(self.fsm.want_run)
        self.assertTrue(self.fsm.auto_mode)

    def test_tc29_fw_p1_2_boost_30m_timer_on_power_restore_and_clamp(self):
        """[FW-P1-2] cmd_toggle_power enforces max_pwm clamp & both toggle_power/on_turn_on restore Boost 30m timer."""
        # Part A: Unlock -> 100% -> OFF -> re-lock -> EC11 cmd_toggle_power clamps to 85% AND starts 30m timer!
        self.fsm.boot(interlock_closed=True)
        self.fsm.cmd_set_unlock_rpm_cap(True)
        self.fsm.cmd_set_speed(100)
        self.assertEqual(self.fsm.last_manual_pwm, 100.0)
        self.fsm.cmd_toggle_power()  # OFF
        self.fsm.advance_seconds(16, self._healthy_plant)
        self.fsm.rpm_cap_unlocked = False  # Simulate locked state while last_manual_pwm > 85 (bypassing switch handler)
        self.fsm.last_manual_pwm = 100.0
        self.fsm.cmd_toggle_power()  # ON via EC11
        self.assertEqual(self.fsm.target_pwm, 85.0)
        self.assertNotEqual(self.fsm.boost_start_ms, 0)
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.RUNNING)
        self.fsm.advance_seconds(1800, self._healthy_plant)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_high)  # Boost stepped down to High after 30 min!

        # Part B: Boost 85% -> HA turn_off -> HA turn_on -> restores 85% AND starts 30m Boost timer!
        self.fsm.cmd_set_preset("Boost")
        self.fsm.advance_seconds(5, self._healthy_plant)
        self.fsm.cmd_turn_off()
        self.fsm.advance_seconds(16, self._healthy_plant)
        self.assertEqual(self.fsm.state, PurifierFSMModel.OFF)
        self.assertEqual(self.fsm.entity_preset, "")  # Cleared when OFF
        self.fsm.cmd_turn_on()
        self.assertEqual(self.fsm.target_pwm, 85.0)
        self.assertNotEqual(self.fsm.boost_start_ms, 0)
        self.fsm.advance_seconds(13, self._healthy_plant)
        self.fsm.advance_seconds(1800, self._healthy_plant)
        self.assertEqual(self.fsm.target_pwm, self.fsm.pwm_high)

    def test_tc30_fw_p1_3_calibration_overspeed_never_loops_forever(self):
        """[FW-P1-3] Calibration overspeed at step 0-2 or <=76% floor aborts safely instead of infinite loop."""
        # Case A: Overspeed at cal step 2 (76% -> 3876 RPM > 3500!) -> MUST abort calibration immediately!
        m1 = PurifierFSMModel(self.params)
        m1.boot(interlock_closed=True)

        def extreme_fan_5100(m: PurifierFSMModel):
            if m.motor_power_sw and m.applied_pwm >= 15.0:
                m.rpm = 5100.0 * (m.applied_pwm / 100.0)  # 53%=2703, 64%=3264, 76%=3876 > 3500!
                m.power_w = 72.0 * (m.applied_pwm / 100.0) ** 3
                m.current_a = m.power_w / 24.0
            else:
                m.rpm = 0.0
                m.power_w = 0.0
                m.current_a = 0.0

        m1.cmd_learn_baseline()
        m1.advance_seconds(95, extreme_fan_5100)
        self.assertFalse(m1.cal_active)  # Aborted safely!
        self.assertFalse(m1.base_valid)  # Did NOT save corrupted baseline
        self.assertTrue(m1.rpm_cap_active_alarm)
        self.assertLessEqual(m1.target_pwm, m1.pwm_mid)

        # Case B: Overspeed at cal step 3 EVEN AT 79% floor (4350 RPM rated -> 76%=3306 <= 3350 OK, 79%=3436 > 3350!)
        m2 = PurifierFSMModel(self.params)
        m2.boot(interlock_closed=True)

        def fast_fan_4350(m: PurifierFSMModel):
            if m.motor_power_sw and m.applied_pwm >= 15.0:
                m.rpm = 4350.0 * (m.applied_pwm / 100.0)  # 76%=3306 <= 3350; 79%=3436 > 3350!
                m.power_w = 72.0 * (m.applied_pwm / 100.0) ** 3
                m.current_a = m.power_w / 24.0
            else:
                m.rpm = 0.0
                m.power_w = 0.0
                m.current_a = 0.0

        m2.cmd_learn_baseline()
        m2.advance_seconds(120, fast_fan_4350)
        self.assertFalse(m2.cal_active)  # Trimmed to 79%, still > 3350 -> aborted cleanly (no infinite loop!)
        self.assertFalse(m2.base_valid)
        self.assertTrue(m2.rpm_cap_active_alarm)
        self.assertLessEqual(m2.rpm, 3350.0)

    def test_tc31_fw_p1_4_dual_band_fast_cross_and_soft_outside(self):
        """[FW-P1-4] Crossing Band 1/2 uses 6.0%/200ms (~0.48s across Band 2); outside bands stays <=15%/s."""
        m = PurifierFSMModel(
            self.params,
            avoid_rpm_min=600.0, avoid_rpm_max=960.0,
            avoid2_rpm_min=1200.0, avoid2_rpm_max=1760.0,
        )
        m.boot(interlock_closed=True)
        m.cmd_set_preset("Mid")  # 62% (2418 RPM)

        band2_ticks = 0
        for _ in range(40):  # 8 seconds of 200ms ticks
            self._healthy_plant(m)
            m.tick_200ms()
            r = m._pred_rpm(m.applied_pwm)
            if 1200.0 <= r <= 1760.0:
                band2_ticks += 1

        # Band 2 width is 14.36% PWM: at 6.0%/200ms takes <=3 ticks (<=0.60s) vs 5 ticks (~1.0s) at 3.0%
        self.assertLessEqual(band2_ticks, 3)
        self.assertGreaterEqual(band2_ticks, 1)
        # Outside bands strictly <= 15.0%/s (3.0%/200ms), inside band reached 30.0%/s (6.0%/200ms)
        self.assertLessEqual(m.max_outside_band_ramp_pct_per_s, 15.01)
        self.assertAlmostEqual(m.max_observed_ramp_pct_per_s, 30.0, places=1)

        # Downward crossing from Low (48%) -> Sleep (28%) also accelerates at 6.0%/200ms through Band 2
        m.advance_seconds(12, self._healthy_plant)
        m.cmd_set_preset("Low")
        m.advance_seconds(4, self._healthy_plant)
        m.max_down_step_pct = 0.0
        m.cmd_set_preset("Sleep")
        down_b2_ticks = 0
        for _ in range(20):
            self._healthy_plant(m)
            m.tick_200ms()
            r = m._pred_rpm(m.applied_pwm)
            if 1200.0 <= r <= 1760.0:
                down_b2_ticks += 1
        self.assertLessEqual(down_b2_ticks, 3)
        self.assertAlmostEqual(m.max_down_step_pct, 6.0, places=1)

    def test_tc32_fw_p1_5_fast_overspeed_convergence_and_rollover_pruning(self):
        """[FW-P1-5 + Rollover] 1000ms debounce (3350..3500), 0ms + -6%/200ms (>3500), expired g_fault_ts pruned."""
        # Part A: Mild overspeed (3420 RPM, <= 3500) -> triggers after 1000ms (2nd 1s sample, not 3rd!)
        m1 = PurifierFSMModel(self.params)
        m1.boot(interlock_closed=True)
        m1.cmd_set_preset("Boost")  # 85%
        m1.advance_seconds(13, self._healthy_plant)
        self.assertEqual(m1.state, PurifierFSMModel.RUNNING)

        def mild_fast(m: PurifierFSMModel):
            m.rpm = 3420.0
            m.power_w = 45.0
            m.current_a = 1.9

        m1.advance_seconds(1, mild_fast)
        self.assertEqual(m1.target_pwm, 85.0)  # Sample 1: armed timer
        m1.advance_seconds(1, mild_fast)
        self.assertLess(m1.target_pwm, 85.0)  # Sample 2 (1000ms elapsed): throttled!
        self.assertTrue(m1.rpm_cap_active_alarm)

        # Part B: Severe overspeed (3600 RPM > 3500) -> immediate 0ms pullback + -6.0%/200ms downward step!
        m2 = PurifierFSMModel(self.params)
        m2.boot(interlock_closed=True)
        m2.cmd_set_preset("Boost")  # 85%
        m2.advance_seconds(13, self._healthy_plant)
        m2.max_down_step_pct = 0.0

        def severe_fast(m: PurifierFSMModel):
            m.rpm = 3600.0 if m.applied_pwm > 78.0 else 3250.0
            m.power_w = 50.0
            m.current_a = 2.1

        m2.advance_seconds(1, severe_fast)  # Very FIRST 1s sample triggers 0ms pullback!
        self.assertLess(m2.target_pwm, 85.0)
        self.assertTrue(m2.rpm_cap_active_alarm)
        m2.advance_seconds(1, severe_fast)  # Next 200ms ticks step down by -6.0%/200ms!
        self.assertAlmostEqual(m2.max_down_step_pct, 6.0, places=1)
        self.assertLessEqual(m2.rpm, 3350.0)

        # Part C: 49.7-day wraparound guard prunes expired g_fault_ts (>600000ms) in 1s loop
        m3 = PurifierFSMModel(self.params)
        m3.boot(interlock_closed=True)
        m3.fault_ts = [0, 1000, 2000]
        m3.fault_count_10m = 2
        m3.now_ms = 605_000
        m3.tick_1s()
        self.assertEqual(m3.fault_ts, [0, 0, 0])
        self.assertEqual(m3.fault_count_10m, 0)


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    raise SystemExit(0 if result.wasSuccessful() else 1)
