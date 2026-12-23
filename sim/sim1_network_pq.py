#!/usr/bin/env python3
"""
Simulation 1 (v6.0.0): 1D Aerodynamic Resistance Network & Multi-Fan P-Q Operating Point Analysis.
Reads single-source config/params.json (read-only), models candidate fans
(FLH175P_A2 pixel-calibrated, 19069, 17569, 14038, 120mm case fan) using multi-point
curves + fan affinity laws (13%-100% speed), and solves exact operating points against
the 7-component series resistance network:
  1. Filter media: f_mult * (a * Q + b * Q^2)
  2. Filter top hole (d=128 mm): K_hole = 0.11
  3. Intake finger guard (ref d=128 mm exit jet):
       - v6.0.0 Default: Integrated 11-spoke 9-ring 0.4x45 deg bed-chamfered PETG guard
         built monolithically into P02_body_guard_vanes (max radial gap 4.65 mm <= 4.80 mm):
           * Nominal K = 0.85 (swept across K in {0.85, 1.00, 1.20} to expose exact sensitivity)
       - Historical reference: separate Ø130 mm 304 SS mesh (K = 0.30, dropped in v6.0 to
         eliminate 1 parcel + 3 screws + 3 brass inserts at ~19 m^3/h airflow trade-off)
  4. Printable bellmouth delta: K_nozzle_delta (0.00 CFD-calibrated vs 0.03 prior)
  5. 90 deg turn + 15 stator vanes: K_turn_vane (ref annular r=95..119 mm, ZERO flange choke!)
  6. Fairing annular diffuser expansion: K_exp (ref annular r=95..119 mm)
  7. Deep outlet grille: K_grille (1.72 for 7.0 mm pitch + 2.0 mm spoke TE, ref r=53..119.3 mm)

Also computes an honest conservative stress test combining:
  - Full CFD grille total pressure loss (34.27 Pa @480 m3/h incl. 24 deg cant deflection/mixing)
  - -12% manufacturer curve over-rating derating factor (0.88x bare static pressure)
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


RHO_AIR = 1.20  # kg/m^3 at 20 C, 101.325 kPa


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_fan_catalog() -> dict:
    bc_q = np.array([0.00, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00])
    bc_p = np.array([0.98, 1.00, 0.99, 0.95, 0.89, 0.80, 0.68, 0.53, 0.37, 0.19, 0.00])
    bc_w = np.array([0.52, 0.60, 0.70, 0.80, 0.89, 0.96, 1.00, 0.99, 0.94, 0.87, 0.79])

    ax140_q = np.array([0.00, 0.10, 0.20, 0.30, 0.38, 0.48, 0.60, 0.72, 0.85, 1.00])
    ax140_p = np.array([1.00, 0.86, 0.70, 0.53, 0.46, 0.52, 0.49, 0.38, 0.22, 0.00])
    ax140_w = np.array([1.00, 0.98, 0.95, 0.91, 0.88, 0.86, 0.84, 0.81, 0.78, 0.75])

    ax120_q = np.array([0.00, 0.10, 0.20, 0.32, 0.42, 0.55, 0.70, 0.85, 1.00])
    ax120_p = np.array([1.00, 0.88, 0.74, 0.58, 0.61, 0.54, 0.40, 0.21, 0.00])
    ax120_w = np.array([1.00, 0.97, 0.94, 0.91, 0.90, 0.88, 0.85, 0.82, 0.78])

    # Chuangze FLH175P-DC24V A2 (24V / 3.0A / 72W / 3900 RPM / 74 dBA)
    # Pixel-calibrated from photographed manufacturer datasheet P-Q curve:
    #   Q [m3/h]:   0,   100,   200,   300,   400,   500,   550,   600,   689
    #   P [Pa]: 639.0, 576.5, 516.3, 461.0, 395.5, 299.1, 232.8, 152.1,   0.0
    flh175_q = np.array([0.0, 100.0, 200.0, 300.0, 400.0, 500.0, 550.0, 600.0, 689.0]) / 689.0
    flh175_p = np.array([639.0, 576.5, 516.3, 461.0, 395.5, 299.1, 232.8, 152.1, 0.0]) / 639.0
    flh175_w = np.array([0.52, 0.64, 0.78, 0.90, 0.98, 1.00, 0.965, 0.92, 0.80])

    return {
        "FLH175P_A2": {
            "label": "FLH175P-DC24V A2 (Chuangze 176x68.5 3900RPM Pixel-Calibrated)",
            "type": "backward_curved_centrifugal",
            "curve_source": "pixel_calibrated_bom/taobao_shots/fan_chuangze_flh175_a2_spec.png",
            "q_max_m3h": 689.0,
            "p_max_pa": 639.0,
            "p_elec_rated_w": 72.0,
            "p_idle_w": 2.0,
            "rpm_rated": 3900.0,
            "noise_rated_dba": 74.0,
            "noise_floor_dba": 25.0,
            "blades": 7,
            "q_norm": flh175_q,
            "p_norm": flh175_p,
            "w_norm": flh175_w,
            "q_peak_norm": 0.10,
            "color": "#7b3294",
        },
        "19069": {
            "label": "19069 (DC24V 190x69 BC Centrifugal)",
            "type": "backward_curved_centrifugal",
            "curve_source": "industrial_typical_spec_pending_bench_verification",
            "q_max_m3h": 760.0,
            "p_max_pa": 460.0,
            "p_elec_rated_w": 75.0,
            "p_idle_w": 2.0,
            "rpm_rated": 2800.0,
            "noise_rated_dba": 64.0,
            "noise_floor_dba": 23.0,
            "blades": 7,
            "q_norm": bc_q,
            "p_norm": bc_p,
            "w_norm": bc_w,
            "q_peak_norm": 0.10,
            "color": "#1f77b4",
        },
        "17569": {
            "label": "17569 (DC24V 175x69 BC Centrifugal)",
            "type": "backward_curved_centrifugal",
            "curve_source": "industrial_typical_spec_pending_bench_verification",
            "q_max_m3h": 520.0,
            "p_max_pa": 360.0,
            "p_elec_rated_w": 52.0,
            "p_idle_w": 1.8,
            "rpm_rated": 2800.0,
            "noise_rated_dba": 60.0,
            "noise_floor_dba": 22.0,
            "blades": 7,
            "q_norm": bc_q,
            "p_norm": bc_p,
            "w_norm": bc_w,
            "q_peak_norm": 0.10,
            "color": "#ff7f0e",
        },
        "14038": {
            "label": "14038 (DC24V High-Static Axial Server)",
            "type": "axial_high_static",
            "curve_source": "industrial_typical_spec_pending_bench_verification",
            "q_max_m3h": 380.0,
            "p_max_pa": 400.0,
            "p_elec_rated_w": 48.0,
            "p_idle_w": 1.5,
            "rpm_rated": 6000.0,
            "noise_rated_dba": 65.0,
            "noise_floor_dba": 25.0,
            "blades": 7,
            "q_norm": ax140_q,
            "p_norm": ax140_p,
            "w_norm": ax140_w,
            "q_peak_norm": 0.48,
            "color": "#d62728",
        },
        "120_case": {
            "label": "120mm PC Case Fan (120x25 Axial)",
            "type": "axial_case",
            "curve_source": "industrial_typical_spec_pending_bench_verification",
            "q_max_m3h": 130.0,
            "p_max_pa": 35.0,
            "p_elec_rated_w": 4.0,
            "p_idle_w": 0.3,
            "rpm_rated": 2000.0,
            "noise_rated_dba": 30.0,
            "noise_floor_dba": 18.0,
            "blades": 9,
            "q_norm": ax120_q,
            "p_norm": ax120_p,
            "w_norm": ax120_w,
            "q_peak_norm": 0.42,
            "color": "#2ca02c",
        },
    }


class FanModel:
    def __init__(self, spec: dict):
        self.spec = spec
        self._p_interp = PchipInterpolator(spec["q_norm"], spec["p_norm"])
        self._dp_interp = self._p_interp.derivative()
        self._w_interp = PchipInterpolator(spec["q_norm"], spec["w_norm"])

    def pressure_pa(
        self,
        q_m3h: float,
        speed_frac: float,
        eta_inst: float = 1.0,
        curve_derate: float = 1.0,
    ) -> float:
        q_max_s = self.spec["q_max_m3h"] * speed_frac
        if q_max_s <= 0.0:
            return 0.0
        qn = q_m3h / q_max_s
        if qn < 0.0:
            qn = 0.0
        if qn > 1.0:
            return 0.0
        return float(eta_inst * curve_derate * self.spec["p_max_pa"] * (speed_frac ** 2) * self._p_interp(qn))

    def dpdq_pa_per_m3h(
        self,
        q_m3h: float,
        speed_frac: float,
        eta_inst: float = 1.0,
        curve_derate: float = 1.0,
    ) -> float:
        q_max_s = self.spec["q_max_m3h"] * speed_frac
        qn = np.clip(q_m3h / q_max_s, 0.0, 1.0)
        return float(eta_inst * curve_derate * self.spec["p_max_pa"] * speed_frac / self.spec["q_max_m3h"] * self._dp_interp(qn))

    def power_w(self, q_m3h: float, speed_frac: float) -> float:
        q_max_s = self.spec["q_max_m3h"] * speed_frac
        qn = np.clip(q_m3h / max(q_max_s, 1e-9), 0.0, 1.0)
        w_aero_rated = self.spec["p_elec_rated_w"] - self.spec["p_idle_w"]
        return float(self.spec["p_idle_w"] + w_aero_rated * float(self._w_interp(qn)) * (speed_frac ** 3))

    def noise_dba(self, speed_frac: float) -> float:
        l_aero = self.spec["noise_rated_dba"] + 50.0 * math.log10(max(speed_frac, 0.05))
        l_floor = self.spec["noise_floor_dba"]
        return float(10.0 * math.log10(10.0 ** (l_aero / 10.0) + 10.0 ** (l_floor / 10.0)))

    def q_peak_m3h(self, speed_frac: float) -> float:
        return float(self.spec["q_peak_norm"] * self.spec["q_max_m3h"] * speed_frac)


class ResistanceNetwork:
    """7-stage series aerodynamic resistance model (v6.0.0 integrated PETG guard K=0.85 nominal)."""

    def __init__(self, params: dict, overrides: dict | None = None):
        self.a = float(params["filter"]["resistance_a"])
        self.b = float(params["filter"]["resistance_b"])

        d_hole = float(params["filter"]["top_hole_d"]) * 1e-3
        d_in_noz = float(params["nozzle"]["d_in"]) * 1e-3
        d_noz_exit = float(params["nozzle"]["d_exit_id"]) * 1e-3
        r_vane_in = float(params["vane"]["r_in"]) * 1e-3
        r_vane_out = float(params["vane"]["r_out"]) * 1e-3
        r_gr_in = float(params["fairing_and_grille"]["grille_r_in"]) * 1e-3
        r_gr_out = float(params["fairing_and_grille"]["grille_r_out"]) * 1e-3

        self.d_hole_mm = float(params["filter"]["top_hole_d"])
        self.A_hole = math.pi * (d_hole / 2.0) ** 2
        self.A_nozzle_in = math.pi * (d_in_noz / 2.0) ** 2
        # Always reference guard K to Ø128 mm filter top exit jet (conservative, zero dilution)
        self.A_guard = self.A_hole
        self.A_noz = math.pi * (d_noz_exit / 2.0) ** 2
        self.A_ann = math.pi * (r_vane_out ** 2 - r_vane_in ** 2)
        self.A_grille = math.pi * (r_gr_out ** 2 - r_gr_in ** 2)

        fb = params["simulation_feedback"]
        noz = params["nozzle"]
        self.K_hole = 0.11
        if noz.get("intake_guard_enabled", False):
            self.K_intake_guard = float(
                noz.get("intake_guard_k_nominal", noz.get("intake_guard_k_steel_mesh", 0.85))
            )
        else:
            self.K_intake_guard = 0.0
        self.K_nozzle_delta = 0.03
        self.K_turn_vane = float(fb["k_turn_vane"])
        self.K_exp = float(fb["k_exp"])
        self.K_grille = float(fb["k_grille"])
        self.eta_inst = float(fb["eta_inst"])

        if overrides:
            for k in ("K_hole", "K_intake_guard", "K_nozzle_delta", "K_turn_vane", "K_exp", "K_grille", "eta_inst"):
                if k in overrides and overrides[k] is not None:
                    setattr(self, k, float(overrides[k]))

    def breakdown_pa(self, q_m3h: float, f_mult: float = 1.0) -> dict:
        q_m3s = q_m3h / 3600.0
        dp_filter = f_mult * (self.a * q_m3h + self.b * (q_m3h ** 2))
        q_dyn_hole = 0.5 * RHO_AIR * (q_m3s / self.A_hole) ** 2
        q_dyn_guard = 0.5 * RHO_AIR * (q_m3s / self.A_guard) ** 2
        q_dyn_noz = 0.5 * RHO_AIR * (q_m3s / self.A_noz) ** 2
        q_dyn_ann = 0.5 * RHO_AIR * (q_m3s / self.A_ann) ** 2
        q_dyn_grille = 0.5 * RHO_AIR * (q_m3s / self.A_grille) ** 2

        dp_hole = self.K_hole * q_dyn_hole
        dp_guard = self.K_intake_guard * q_dyn_guard
        dp_noz = self.K_nozzle_delta * q_dyn_noz
        dp_turn_vane = self.K_turn_vane * q_dyn_ann
        dp_exp = self.K_exp * q_dyn_ann
        dp_grille = self.K_grille * q_dyn_grille
        total = dp_filter + dp_hole + dp_guard + dp_noz + dp_turn_vane + dp_exp + dp_grille
        return {
            "filter": dp_filter,
            "top_hole": dp_hole,
            "intake_guard": dp_guard,
            "nozzle_delta": dp_noz,
            "turn_vane": dp_turn_vane,
            "expansion": dp_exp,
            "grille": dp_grille,
            "total": total,
        }

    def total_pa(self, q_m3h: float, f_mult: float = 1.0) -> float:
        return self.breakdown_pa(q_m3h, f_mult)["total"]


def solve_operating_point(
    fan: FanModel,
    net: ResistanceNetwork,
    speed_frac: float,
    f_mult: float = 1.0,
    eta_inst: float | None = None,
    curve_derate: float = 1.0,
) -> dict:
    eta = net.eta_inst if eta_inst is None else eta_inst
    q_hi = fan.spec["q_max_m3h"] * speed_frac

    def residual(q):
        return fan.pressure_pa(q, speed_frac, eta, curve_derate) - net.total_pa(q, f_mult)

    q_star = brentq(residual, 0.0, q_hi, xtol=1e-6)
    p_star = net.total_pa(q_star, f_mult)
    dpdq = fan.dpdq_pa_per_m3h(q_star, speed_frac, eta, curve_derate)
    q_peak = fan.q_peak_m3h(speed_frac)
    p_elec = fan.power_w(q_star, speed_frac)
    noise = fan.noise_dba(speed_frac)
    air_power_w = (q_star / 3600.0) * p_star
    eta_sys = air_power_w / max(p_elec, 1e-6)
    stable = bool((q_star >= 1.3 * q_peak) and (dpdq < 0.0))

    return {
        "speed_frac": round(speed_frac, 4),
        "rpm": round(fan.spec["rpm_rated"] * speed_frac, 1),
        "q_m3h": round(q_star, 2),
        "p_pa": round(p_star, 2),
        "p_elec_w": round(p_elec, 2),
        "air_power_w": round(air_power_w, 2),
        "eta_static_sys": round(eta_sys, 4),
        "noise_dba": round(noise, 1),
        "dpdq_pa_per_m3h": round(dpdq, 4),
        "q_peak_m3h": round(q_peak, 2),
        "q_over_qpeak": round(q_star / max(q_peak, 1e-6), 2),
        "stable_region": stable,
        "breakdown_pa": {k: round(v, 2) for k, v in net.breakdown_pa(q_star, f_mult).items()},
    }


def solve_speed_for_target_flow(
    fan: FanModel,
    net: ResistanceNetwork,
    target_q: float,
    f_mult: float = 1.0,
    eta_inst: float | None = None,
    curve_derate: float = 1.0,
) -> float | None:
    eta = net.eta_inst if eta_inst is None else eta_inst
    op_100 = solve_operating_point(fan, net, 1.0, f_mult, eta, curve_derate)
    if op_100["q_m3h"] < target_q:
        return None
    return float(
        brentq(
            lambda s: solve_operating_point(fan, net, s, f_mult, eta, curve_derate)["q_m3h"] - target_q,
            0.05,
            1.0,
            xtol=1e-5,
        )
    )


def evaluate_fan_criteria(
    fan_key: str,
    fan: FanModel,
    net: ResistanceNetwork,
    eta_override: float | None = None,
    gate_flow_m3h: float = 480.0,
    procurement_gate_pa: float = 320.0,
    safe_cap_pwm_pct: int = 85,
) -> dict:
    eta = net.eta_inst if eta_override is None else float(eta_override)
    s_cap = safe_cap_pwm_pct / 100.0
    op_75_new = solve_operating_point(fan, net, 0.75, f_mult=1.0, eta_inst=eta)
    op_80_new = solve_operating_point(fan, net, 0.80, f_mult=1.0, eta_inst=eta)
    op_cap_new = solve_operating_point(fan, net, s_cap, f_mult=1.0, eta_inst=eta)
    op_cap_eol = solve_operating_point(fan, net, s_cap, f_mult=2.0, eta_inst=eta)
    op_100_new = solve_operating_point(fan, net, 1.00, f_mult=1.0, eta_inst=eta)
    op_100_mid15 = solve_operating_point(fan, net, 1.00, f_mult=1.5, eta_inst=eta)
    op_100_eol = solve_operating_point(fan, net, 1.00, f_mult=2.0, eta_inst=eta)
    s_480 = solve_speed_for_target_flow(fan, net, 480.0, f_mult=1.0, eta_inst=eta)
    op_480 = solve_operating_point(fan, net, s_480, f_mult=1.0, eta_inst=eta) if s_480 is not None else None
    s_120 = solve_speed_for_target_flow(fan, net, 120.0, f_mult=1.0, eta_inst=eta)
    op_120 = solve_operating_point(fan, net, s_120, f_mult=1.0, eta_inst=eta) if s_120 is not None else None

    p_bare_gate = fan.pressure_pa(gate_flow_m3h, 1.0, eta_inst=1.0)
    w_bare_gate = fan.power_w(gate_flow_m3h, 1.0)
    pass_p0_4_gate = bool((p_bare_gate >= procurement_gate_pa) and (w_bare_gate <= 80.0))

    c_cap_ge_420 = op_cap_new["q_m3h"] >= 420.0
    c_100_ge_500 = op_100_new["q_m3h"] >= 500.0
    c_eol_ge_380 = op_100_eol["q_m3h"] >= 380.0
    c_stable = op_cap_new["stable_region"] and op_100_new["stable_region"] and op_100_eol["stable_region"]
    c_power_480 = (op_480 is not None) and (op_480["p_elec_w"] <= 80.0)
    c_sleep_120 = (s_120 is not None) and (0.15 <= s_120 <= 0.45)

    return {
        "fan_key": fan_key,
        "label": fan.spec["label"],
        "eta_inst_used": round(eta, 3),
        "safe_cap_pwm_pct": safe_cap_pwm_pct,
        "op_75_new": op_75_new,
        "op_80_new": op_80_new,
        "op_safe_cap_new": op_cap_new,
        "op_safe_cap_eol_x2": op_cap_eol,
        "op_100_new": op_100_new,
        "op_100_mid_x1p5": op_100_mid15,
        "op_100_eol_x2": op_100_eol,
        "speed_for_480_pct": round(s_480 * 100.0, 1) if s_480 is not None else None,
        "op_at_480": op_480,
        "speed_for_120_pct": round(s_120 * 100.0, 1) if s_120 is not None else None,
        "op_at_120_sleep": op_120,
        "p0_4_procurement_gate": {
            "gate_flow_m3h": round(gate_flow_m3h, 1),
            "gate_pa": round(procurement_gate_pa, 1),
            "spec": f"Bare fan rated curve >= {procurement_gate_pa:.0f} Pa @ {gate_flow_m3h:.0f} m3/h and <= 80 W",
            "bare_p_at_gate_flow_pa": round(p_bare_gate, 2),
            "bare_w_at_gate_flow_w": round(w_bare_gate, 2),
            "bare_p_at_500_pa": round(fan.pressure_pa(500.0, 1.0, eta_inst=1.0), 2),
            "pass": pass_p0_4_gate,
        },
        "criteria": {
            "new_cap85_Q_ge_420": c_cap_ge_420,
            "new_100pct_Q_ge_500": c_100_ge_500,
            "eol_x2_100pct_Q_ge_380": c_eol_ge_380,
            "stable_Q_ge_1.3Qpeak_and_dPdQ_lt_0": c_stable,
            "power_at_480_le_80W": c_power_480,
            "sleep_120_achievable": c_sleep_120,
            "p0_4_procurement_gate_pass": pass_p0_4_gate,
            "all_pass": bool(
                c_cap_ge_420 and c_100_ge_500 and c_eol_ge_380 and c_stable and c_power_480 and c_sleep_120 and pass_p0_4_gate
            ),
        },
    }


def build_5_speed_table(
    fan: FanModel,
    net: ResistanceNetwork,
    fixed_pwms: dict[str, int] | None = None,
    safe_rpm_cap: float = 3350.0,
    p04_f1_worst_hz: float = 150.0,
) -> dict:
    if fixed_pwms is not None:
        modes = {k: int(fixed_pwms[k]) for k in ("sleep", "low", "mid", "high", "boost")}
    else:
        modes = {"sleep": 17, "low": 53, "mid": 64, "high": 76, "boost": 85}

    details = {}
    for name, pwm in modes.items():
        s = pwm / 100.0
        details[name] = {
            "pwm_pct": pwm,
            "new_filter": solve_operating_point(fan, net, s, f_mult=1.0),
            "mid_x1p5_filter": solve_operating_point(fan, net, s, f_mult=1.5),
            "eol_x2_filter": solve_operating_point(fan, net, s, f_mult=2.0),
        }

    boost_rpm = fan.spec["rpm_rated"] * modes["boost"] / 100.0
    unlocked_100 = {
        "pwm_pct": 100,
        "unlock_condition": (
            f"Mechanically stopped at 85% ({boost_rpm:.0f} RPM) by breakaway stop post on P05 (and <= {safe_rpm_cap:.0f} RPM in Phase-2 firmware); "
            f"v6.0 P04 3D C3D10 FEM f1_worst={p04_f1_worst_hz:.1f} Hz. Break stop post / unlock 100% (3900 RPM) ONLY after bench phyphox tap check >= 162.5 Hz."
        ),
        "new_filter": solve_operating_point(fan, net, 1.0, f_mult=1.0),
        "mid_x1p5_filter": solve_operating_point(fan, net, 1.0, f_mult=1.5),
        "eol_x2_filter": solve_operating_point(fan, net, 1.0, f_mult=2.0),
    }

    return {
        "pwm_pct": modes,
        "safe_rpm_cap": safe_rpm_cap,
        "modes": details,
        "unlocked_100_mode": unlocked_100,
    }


def build_guard_sensitivity_and_conservative_floor(
    fan: FanModel,
    params: dict,
    overrides: dict,
    k_sweep: list[float],
    speed_table: dict,
    eta_inst: float,
    curve_derate: float,
    k_grille_total_cfd: float,
    dp_pt_grille_cfd_pa: float,
    gate_flow_m3h: float,
) -> tuple[dict, dict]:
    mode_list = [(name, speed_table["pwm_pct"][name]) for name in ("sleep", "low", "mid", "high", "boost")]
    mode_list.append(("unlocked_100", 100))

    nets_by_k = {
        k_val: ResistanceNetwork(params, overrides={**overrides, "K_intake_guard": k_val})
        for k_val in sorted(set([0.30] + list(k_sweep)))
    }
    net_nom = nets_by_k[k_sweep[0]]
    net_k12 = nets_by_k[max(k_sweep)]
    net_steel_ref = nets_by_k[0.30]
    net_cons_nom = ResistanceNetwork(
        params, overrides={**overrides, "K_intake_guard": k_sweep[0], "K_grille": k_grille_total_cfd}
    )
    net_cons_k12 = ResistanceNetwork(
        params, overrides={**overrides, "K_intake_guard": max(k_sweep), "K_grille": k_grille_total_cfd}
    )

    sweep_by_mode = {}
    cons_by_mode = {}
    for name, pwm in mode_list:
        s = pwm / 100.0
        row = {"pwm_pct": pwm, "rpm": round(fan.spec["rpm_rated"] * s, 1), "noise_dba": round(fan.noise_dba(s), 1)}
        for kv in k_sweep:
            op_n = solve_operating_point(fan, nets_by_k[kv], s, 1.0, eta_inst, 1.0)
            op_m = solve_operating_point(fan, nets_by_k[kv], s, 1.5, eta_inst, 1.0)
            op_e = solve_operating_point(fan, nets_by_k[kv], s, 2.0, eta_inst, 1.0)
            row[f"petg_k{kv:.2f}".replace(".", "p")] = {
                "k_guard": kv,
                "q_new_m3h": op_n["q_m3h"],
                "q_mid_x1p5_m3h": op_m["q_m3h"],
                "q_eol_x2_m3h": op_e["q_m3h"],
                "dp_guard_new_pa": op_n["breakdown_pa"]["intake_guard"],
                "p_elec_new_w": op_n["p_elec_w"],
            }
        op_st = solve_operating_point(fan, net_steel_ref, s, 1.0, eta_inst, 1.0)
        op_nom = solve_operating_point(fan, net_nom, s, 1.0, eta_inst, 1.0)
        op_hi = solve_operating_point(fan, net_k12, s, 1.0, eta_inst, 1.0)
        dk_span = max(k_sweep) - min(k_sweep)
        row["steel_mesh_k0p30_historical_ref"] = {
            "q_new_m3h": op_st["q_m3h"],
            "dq_petg0p85_minus_steel_m3h": round(op_nom["q_m3h"] - op_st["q_m3h"], 2),
        }
        row["slope_dq_per_plus0p1_k_m3h"] = round((op_hi["q_m3h"] - op_nom["q_m3h"]) / max(dk_span / 0.1, 1e-6), 2)
        sweep_by_mode[name] = row

        c_nom_n = solve_operating_point(fan, net_cons_nom, s, 1.0, eta_inst, curve_derate)
        c_nom_m = solve_operating_point(fan, net_cons_nom, s, 1.5, eta_inst, curve_derate)
        c_nom_e = solve_operating_point(fan, net_cons_nom, s, 2.0, eta_inst, curve_derate)
        c_hi_n = solve_operating_point(fan, net_cons_k12, s, 1.0, eta_inst, curve_derate)
        cons_by_mode[name] = {
            "pwm_pct": pwm,
            "rpm": c_nom_n["rpm"],
            "noise_dba": c_nom_n["noise_dba"],
            "petg_k0p85_conservative_floor": {
                "q_new_m3h": c_nom_n["q_m3h"],
                "q_mid_x1p5_m3h": c_nom_m["q_m3h"],
                "q_eol_x2_m3h": c_nom_e["q_m3h"],
                "p_new_pa": c_nom_n["p_pa"],
                "dp_grille_new_pa": c_nom_n["breakdown_pa"]["grille"],
                "p_elec_new_w": c_nom_n["p_elec_w"],
                "dq_vs_nominal_m3h": round(c_nom_n["q_m3h"] - op_nom["q_m3h"], 2),
            },
            "petg_k1p20_conservative_floor": {
                "q_new_m3h": c_hi_n["q_m3h"],
                "dq_vs_nominal_m3h": round(c_hi_n["q_m3h"] - op_nom["q_m3h"], 2),
            },
        }

    guard_summary = {
        "reference_jet_diameter_mm": net_nom.d_hole_mm,
        "v6_integrated_guard_geometry": "11 spokes (2.0mm) + 9 rings (1.6mm), height 6.0mm, 0.4x45 deg bed chamfer, max radial gap 4.65mm <= 4.80mm",
        "k_nominal": k_sweep[0],
        "k_sweep": k_sweep,
        "dp_at_gate_flow_x1p5_by_k_pa": {
            f"k{kv:.2f}".replace(".", "p"): round(nets_by_k[kv].total_pa(gate_flow_m3h, 1.5), 2) for kv in k_sweep
        },
        "p_req_bare_at_gate_flow_by_k_pa": {
            f"k{kv:.2f}".replace(".", "p"): round(nets_by_k[kv].total_pa(gate_flow_m3h, 1.5) / eta_inst, 2) for kv in k_sweep
        },
        "by_mode": sweep_by_mode,
    }

    conservative_summary = {
        "description": (
            f"Honest lower-bound stress test combining full CFD grille total pressure loss "
            f"(dp_pt_grille={dp_pt_grille_cfd_pa:.2f} Pa @480 m3/h -> K_grille={k_grille_total_cfd:.4f} incl. 24 deg cant/mixing) "
            f"AND {int(round((1.0 - curve_derate) * 100))}% vendor P-Q over-rating margin (curve_derate={curve_derate:.2f}) "
            f"on top of eta_inst={eta_inst:.2f} (effective pressure multiplier={eta_inst * curve_derate:.3f}) with integrated PETG guard K={k_sweep[0]:.2f}..{max(k_sweep):.2f}."
        ),
        "k_grille_total_cfd": round(k_grille_total_cfd, 4),
        "dp_pt_grille_cfd_pa": round(dp_pt_grille_cfd_pa, 2),
        "vendor_curve_derate": curve_derate,
        "eta_inst_assumed": eta_inst,
        "effective_static_pressure_multiplier": round(eta_inst * curve_derate, 4),
        "by_mode": cons_by_mode,
    }
    return guard_summary, conservative_summary


def plot_charts(
    fans: dict[str, FanModel],
    net: ResistanceNetwork,
    net_k12: ResistanceNetwork,
    net_steel_ref: ResistanceNetwork,
    net_cons: ResistanceNetwork,
    evals: dict,
    speed_table: dict,
    out_dir: Path,
    primary_fan_key: str = "FLH175P_A2",
    avoid_band1: tuple[float, float] = (720.0, 1020.0),
    avoid_band2: tuple[float, float] = (1040.0, 1980.0),
    gate_flow_m3h: float = 480.0,
    procurement_gate_pa: float = 320.0,
    safe_rpm_cap: float = 3350.0,
    curve_derate: float = 0.88,
    dp_pt_grille_cfd_pa: float = 31.57,
    chart_suffix: str = "",
):
    out_dir.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "axes.grid": True,
        "grid.alpha": 0.28,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    f_prim = fans[primary_fan_key]
    eta_prim = evals[primary_fan_key]["eta_inst_used"]
    boost_pwm = speed_table["pwm_pct"]["boost"]
    boost_s = boost_pwm / 100.0
    k_nom = net.K_intake_guard

    # --- Chart 1: Multi-Fan P-Q Curves + Integrated PETG Guard K Sweep ---
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.0, 6.8), dpi=180)
    q_grid = np.linspace(0, 760, 400)

    f_styles = [
        (net, 1.0, "-", "#111111", 2.3, f"v6.0 PETG Guard K={k_nom:.2f} (New x1.0)"),
        (net, 1.5, "--", "#555555", 1.5, f"v6.0 PETG Guard K={k_nom:.2f} (Mid x1.5)"),
        (net, 2.0, "-.", "#8c564b", 1.6, f"v6.0 PETG Guard K={k_nom:.2f} (EOL x2.0)"),
        (net_k12, 1.0, ":", "#e31a1c", 1.9, f"PETG Guard Worst K={net_k12.K_intake_guard:.2f} (New x1.0)"),
        (net_steel_ref, 1.0, ":", "#2ca02c", 1.5, "Ref: v5.2 Steel Mesh K=0.30 (New x1.0)"),
    ]
    for n_obj, fm, ls, col, lw, lbl in f_styles:
        ax1.plot(q_grid, [n_obj.total_pa(q, fm) for q in q_grid], linestyle=ls, color=col, lw=lw, label=lbl)

    plot_keys = ("FLH175P_A2", "19069", "17569", "14038", "120_case")
    offset_map = {
        "FLH175P_A2": (24, 28),
        "19069": (40, -28),
        "17569": (18, -32),
        "14038": (-78, 22),
        "120_case": (14, 28),
    }
    for key in plot_keys:
        f = fans[key]
        eta_k = evals[key]["eta_inst_used"]
        qs = np.linspace(0, f.spec["q_max_m3h"], 200)
        ps = [f.pressure_pa(q, 1.0, eta_k) for q in qs]
        lw = 2.8 if key == primary_fan_key else 1.7
        ax1.plot(qs, ps, color=f.spec["color"], lw=lw, label=f"{key} @100% (eta={eta_k:.2f})")
        op = evals[key]["op_100_new"]
        ax1.scatter(
            [op["q_m3h"]], [op["p_pa"]],
            color=f.spec["color"], s=68 if key == primary_fan_key else 46,
            zorder=6, edgecolor="white", linewidth=0.9,
        )
        ax1.annotate(
            f"{key}\n{op['q_m3h']:.0f} m3/h",
            xy=(op["q_m3h"], op["p_pa"]),
            xytext=offset_map.get(key, (12, 12)),
            textcoords="offset points",
            fontsize=8.0,
            fontweight="bold",
            color=f.spec["color"],
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=f.spec["color"], alpha=0.88, lw=0.7),
            arrowprops=dict(arrowstyle="->", color=f.spec["color"], lw=0.9),
            zorder=8,
        )

    q_cap = np.linspace(0, f_prim.spec["q_max_m3h"] * boost_s, 150)
    cap_rpm = int(round(f_prim.spec["rpm_rated"] * boost_s))
    ax1.plot(
        q_cap, [f_prim.pressure_pa(q, boost_s, eta_prim) for q in q_cap],
        color=f_prim.spec["color"], ls="--", lw=1.9,
        label=f"{primary_fan_key} @{boost_pwm}% Cap ({cap_rpm} rpm)",
    )
    op_cap = evals[primary_fan_key]["op_safe_cap_new"]
    ax1.scatter([op_cap["q_m3h"]], [op_cap["p_pa"]], color=f_prim.spec["color"], marker="D", s=54, zorder=7, edgecolor="white")
    ax1.annotate(
        f"Cap {boost_pwm}%\n{op_cap['q_m3h']:.0f} m3/h",
        xy=(op_cap["q_m3h"], op_cap["p_pa"]),
        xytext=(-86, 26),
        textcoords="offset points",
        fontsize=7.8,
        fontweight="bold",
        color=f_prim.spec["color"],
        bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=f_prim.spec["color"], alpha=0.88, lw=0.7),
        arrowprops=dict(arrowstyle="->", color=f_prim.spec["color"], lw=0.9),
        zorder=8,
    )

    ax1.scatter(
        [gate_flow_m3h], [procurement_gate_pa * net.eta_inst],
        marker="*", s=185, color="#e377c2", edgecolor="black", zorder=9,
        label=f"v6.0 Gate: {procurement_gate_pa:.0f} Pa bare ({procurement_gate_pa * net.eta_inst:.0f} Pa inst) @{gate_flow_m3h:.0f}",
    )

    ax1.axvline(480, color="#2ca02c", ls=":", lw=1.3, alpha=0.85)
    ax1.text(476, 16, "480", color="#2ca02c", fontsize=8.0, fontweight="bold", ha="right")
    ax1.axvline(380, color="#8c564b", ls=":", lw=1.1, alpha=0.75)
    ax1.text(384, 16, "380", color="#8c564b", fontsize=8.0, fontweight="bold", ha="left")

    ax1.set_xlim(0, 760)
    ax1.set_ylim(0, 560)
    ax1.set_xlabel("Airflow Q [m3/h]", fontsize=10.2)
    ax1.set_ylabel("Installed Static Pressure [Pa]", fontsize=10.2)
    ax1.set_title(
        f"v6.0.0 Multi-Fan P-Q Operating Points (Integrated PETG Guard K={k_nom:.2f}, K_gr={net.K_grille:.2f})",
        fontsize=10.2, fontweight="bold", pad=8,
    )
    ax1.legend(loc="upper right", fontsize=7.1, ncol=1, framealpha=0.93)

    # Right subplot: Stress-Test Sensitivity across eta_inst in [0.75, 0.90]
    etas = np.linspace(0.75, 0.90, 16)
    q100_new = [solve_operating_point(f_prim, net, 1.00, 1.0, e)["q_m3h"] for e in etas]
    q100_mid = [solve_operating_point(f_prim, net, 1.00, 1.5, e)["q_m3h"] for e in etas]
    q100_eol = [solve_operating_point(f_prim, net, 1.00, 2.0, e)["q_m3h"] for e in etas]
    q100_k12 = [solve_operating_point(f_prim, net_k12, 1.00, 1.0, e)["q_m3h"] for e in etas]
    q100_cons = [solve_operating_point(f_prim, net_cons, 1.00, 1.0, e, curve_derate)["q_m3h"] for e in etas]
    qcap_new = [solve_operating_point(f_prim, net, boost_s, 1.0, e)["q_m3h"] for e in etas]
    qcap_cons = [solve_operating_point(f_prim, net_cons, boost_s, 1.0, e, curve_derate)["q_m3h"] for e in etas]

    ax2.plot(etas, q100_new, color="#7b3294", ls="-", lw=2.3, label=f"100% Unlocked, PETG K={k_nom:.2f} x1.0")
    ax2.plot(etas, q100_k12, color="#e31a1c", ls=":", lw=2.0, label=f"100% Unlocked, PETG K={net_k12.K_intake_guard:.2f} x1.0")
    ax2.plot(etas, q100_mid, color="#ff7f0e", ls="--", lw=1.9, label=f"100% Unlocked, PETG K={k_nom:.2f} x1.5")
    ax2.plot(etas, q100_eol, color="#8c564b", ls="-.", lw=1.9, label=f"100% Unlocked, PETG K={k_nom:.2f} x2.0 EOL")
    ax2.plot(etas, q100_cons, color="#c51b7d", ls=":", lw=2.2, label=f"100% Cons. Floor ({dp_pt_grille_cfd_pa:.1f}Pa + -12%)")
    ax2.plot(etas, qcap_new, color="#1f77b4", ls="-", lw=2.1, label=f"{boost_pwm}% Safe Cap, PETG K={k_nom:.2f} x1.0")
    ax2.plot(etas, qcap_cons, color="#17becf", ls="--", lw=1.8, label=f"{boost_pwm}% Cons. Floor ({dp_pt_grille_cfd_pa:.1f}Pa + -12%)")

    ax2.axvspan(0.75, 0.85, color="#bcbd22", alpha=0.11, label="Assumed eta_inst [0.75-0.85]")
    ax2.axvline(eta_prim, color="#333333", ls="-.", lw=1.4, label=f"Primary eta_inst={eta_prim:.2f}")
    ax2.axhline(480, color="#2ca02c", ls="--", lw=0.9, alpha=0.65)
    ax2.text(0.898, 483, "480", fontsize=7.6, color="#2ca02c", ha="right")
    ax2.axhline(430, color="#1f77b4", ls="--", lw=0.9, alpha=0.65)
    ax2.text(0.898, 433, "430 Cap Target", fontsize=7.6, color="#1f77b4", ha="right")
    ax2.axhline(380, color="#d62728", ls="--", lw=0.9, alpha=0.65)
    ax2.text(0.898, 383, "380 EOL", fontsize=7.6, color="#d62728", ha="right")

    ax2.set_xlim(0.75, 0.90)
    ax2.set_ylim(310, 580)
    ax2.set_xlabel("Assumed Installation Factor eta_inst [-] (NOT 3D CFD)", fontsize=10.0)
    ax2.set_ylabel(f"{primary_fan_key} Operating Airflow Q* [m3/h]", fontsize=10.2)
    ax2.set_title(f"{primary_fan_key} v6.0 Stress Test: PETG Guard K Sweep & Floor", fontsize=10.5, fontweight="bold", pad=8)
    ax2.legend(loc="upper left", fontsize=7.1, ncol=2, framealpha=0.93)

    fig.tight_layout(pad=1.6)
    fig.savefig(out_dir / f"sim1_pq_operating_points{chart_suffix}.png", dpi=180)
    plt.close(fig)

    # --- Chart 2: Speed Family + v6.0 5 Modes + Shifted Sleeve+Rod Avoid Bands ---
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.0, 6.8), dpi=180)
    p_modes = speed_table["pwm_pct"]
    speeds = [p_modes["sleep"] / 100.0, p_modes["low"] / 100.0, p_modes["mid"] / 100.0, p_modes["high"] / 100.0, boost_s, 1.00]
    cmap = plt.cm.viridis(np.linspace(0.15, 0.92, len(speeds)))

    for s, col in zip(speeds, cmap):
        qs = np.linspace(0, f_prim.spec["q_max_m3h"] * s, 150)
        ps = [f_prim.pressure_pa(q, s, eta_prim) for q in qs]
        tag = " (Cap)" if abs(s - boost_s) < 1e-4 else (" (Unlock)" if s == 1.0 else "")
        ax1.plot(qs, ps, color=col, lw=2.0 if abs(s - boost_s) < 1e-4 else 1.5,
                 label=f"{int(round(s*100))}% ({int(round(f_prim.spec['rpm_rated']*s))} rpm){tag}")

    ax1.plot(q_grid, [net.total_pa(q, 1.0) for q in q_grid], color="#111111", lw=2.4, label=f"v6.0 PETG Guard K={k_nom:.2f} (New)")
    ax1.plot(q_grid, [net.total_pa(q, 2.0) for q in q_grid], color="#8c564b", lw=1.7, ls="-.", label=f"v6.0 PETG Guard K={k_nom:.2f} (EOL x2)")
    ax1.plot(q_grid, [net_k12.total_pa(q, 1.0) for q in q_grid], color="#e31a1c", lw=1.6, ls=":", label=f"PETG Guard Worst K={net_k12.K_intake_guard:.2f} (New)")

    mode_offsets = {
        "sleep": (-4, 52),
        "low": (38, -22),
        "mid": (44, -24),
        "high": (50, -26),
        "boost": (-96, 44),
    }
    for mode_name, mdata in speed_table["modes"].items():
        op = mdata["new_filter"]
        ax1.scatter([op["q_m3h"]], [op["p_pa"]], s=72, color="#d62728", edgecolor="white", linewidth=0.9, zorder=8)
        ax1.annotate(
            f"{mode_name.upper()} {mdata['pwm_pct']}%\n{op['q_m3h']:.1f} m3/h",
            xy=(op["q_m3h"], op["p_pa"]),
            xytext=mode_offsets.get(mode_name, (20, -24)),
            textcoords="offset points",
            fontsize=7.7,
            fontweight="bold",
            color="#b2182b",
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#b2182b", alpha=0.9, lw=0.7),
            arrowprops=dict(arrowstyle="->", color="#b2182b", lw=0.9),
            zorder=9,
        )

    op_u100 = speed_table["unlocked_100_mode"]["new_filter"]
    ax1.scatter([op_u100["q_m3h"]], [op_u100["p_pa"]], s=95, marker="D", color="#ff7f0e", edgecolor="black", linewidth=0.8, zorder=9)
    ax1.annotate(
        f"UNLOCKED 100%\n{op_u100['q_m3h']:.1f} m3/h (3900rpm)",
        xy=(op_u100["q_m3h"], op_u100["p_pa"]),
        xytext=(12, -52),
        textcoords="offset points",
        fontsize=7.7,
        fontweight="bold",
        color="#c65102",
        bbox=dict(boxstyle="round,pad=0.2", fc="#fff8eb", ec="#c65102", alpha=0.92, lw=0.8),
        arrowprops=dict(arrowstyle="->", color="#c65102", lw=0.9),
        zorder=9,
    )

    ax1.set_xlim(0, 720)
    ax1.set_ylim(0, 560)
    ax1.set_xlabel("Airflow Q [m3/h]", fontsize=10.2)
    ax1.set_ylabel("Installed Static Pressure [Pa]", fontsize=10.2)
    ax1.set_title(f"{primary_fan_key} v6.0 Speed Family & 5 Modes (PETG K={k_nom:.2f}, Cap {boost_pwm}%)", fontsize=10.3, fontweight="bold", pad=8)
    ax1.legend(loc="upper right", fontsize=7.2, ncol=2, framealpha=0.93)

    pwms = np.linspace(14, 100, 87)
    q_nom_new = [solve_operating_point(f_prim, net, p / 100.0, 1.0, eta_prim)["q_m3h"] for p in pwms]
    q_nom_eol = [solve_operating_point(f_prim, net, p / 100.0, 2.0, eta_prim)["q_m3h"] for p in pwms]
    q_k12_new = [solve_operating_point(f_prim, net_k12, p / 100.0, 1.0, eta_prim)["q_m3h"] for p in pwms]
    q_cons_new = [solve_operating_point(f_prim, net_cons, p / 100.0, 1.0, eta_prim, curve_derate)["q_m3h"] for p in pwms]
    w_new = [solve_operating_point(f_prim, net, p / 100.0, 1.0, eta_prim)["p_elec_w"] for p in pwms]
    dba = [f_prim.noise_dba(p / 100.0) for p in pwms]

    rpm_r = f_prim.spec["rpm_rated"]
    b1_lo, b1_hi = avoid_band1[0] / rpm_r * 100.0, avoid_band1[1] / rpm_r * 100.0
    b2_lo, b2_hi = avoid_band2[0] / rpm_r * 100.0, avoid_band2[1] / rpm_r * 100.0
    cap_pct = safe_rpm_cap / rpm_r * 100.0

    ax2.axvspan(b1_lo, b1_hi, color="#e6ab02", alpha=0.22,
                label=f"Band 1 Avoid [{int(avoid_band1[0])}-{int(avoid_band1[1])} rpm]")
    ax2.axvspan(b2_lo, b2_hi, color="#fb9a99", alpha=0.24,
                label=f"Band 2 Avoid [{int(avoid_band2[0])}-{int(avoid_band2[1])} rpm]")
    ax2.axvspan(cap_pct, 100.0, color="#cccccc", alpha=0.26,
                label=f"Mech Stop >{int(safe_rpm_cap)} rpm")
    ax2.axvline(cap_pct, color="#444444", ls="--", lw=1.2)

    ax2.plot(pwms, q_nom_new, color="#1f77b4", lw=2.3, label=f"Q PETG K={k_nom:.2f} (New)")
    ax2.plot(pwms, q_nom_eol, color="#1f77b4", lw=1.6, ls="--", label=f"Q PETG K={k_nom:.2f} (EOL x2)")
    ax2.plot(pwms, q_k12_new, color="#ff7f0e", lw=1.7, ls=":", label=f"Q PETG K={net_k12.K_intake_guard:.2f} (New)")
    ax2.plot(pwms, q_cons_new, color="#c51b7d", lw=1.6, ls="-.", label="Q Cons. Floor (New)")

    for mname, mpwm in speed_table["pwm_pct"].items():
        mq = speed_table["modes"][mname]["new_filter"]["q_m3h"]
        ax2.scatter([mpwm], [mq], color="#1f77b4", s=44, zorder=8, edgecolor="white", linewidth=0.9)

    ax2.set_xlabel("PWM Speed / Dial Command [%]", fontsize=10.2)
    ax2.set_ylabel("Airflow Q [m3/h]", color="#1f77b4", fontsize=10.2)
    ax2.tick_params(axis="y", labelcolor="#1f77b4")
    ax2.set_xlim(14, 101)
    ax2.set_ylim(0, 620)

    ax2b = ax2.twinx()
    ax2b.spines["top"].set_visible(False)
    ax2b.plot(pwms, w_new, color="#d62728", lw=2.1, label="Elec Power [W]")
    ax2b.plot(pwms, dba, color="#2ca02c", lw=2.1, ls="-.", label="Est. Acoustic Noise [dBA]")
    ax2b.axhline(80.0, color="#d62728", ls=":", lw=0.9, alpha=0.6)
    ax2b.set_ylabel("Electrical Power [W] / Noise [dBA]", color="#d62728", fontsize=10.2)
    ax2b.set_ylim(0, 102)

    h1, lb1 = ax2.get_legend_handles_labels()
    h2, lb2 = ax2b.get_legend_handles_labels()
    ax2.legend(h1 + h2, lb1 + lb2, loc="upper left", fontsize=6.8, ncol=2, framealpha=0.93)
    ax2.set_title(f"{primary_fan_key} v6.0 Flow, Power & Noise vs PWM (Shifted Bands)", fontsize=10.5, fontweight="bold", pad=8)

    fig.tight_layout(pad=1.6)
    fig.savefig(out_dir / f"sim1_speed_curves{chart_suffix}.png", dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Sim 1 (v6.0.0): 1D Resistance Network & Multi-Fan P-Q Analysis")
    parser.add_argument("--params", type=Path, default=Path("config/params.json"))
    parser.add_argument("--cfd-json", type=Path, default=None, help="Optional sim2_results.json for CFD calibration")
    parser.add_argument("--primary-fan", type=str, default=None)
    parser.add_argument("--eta-inst", type=float, default=0.80)
    parser.add_argument("--eta-17569", type=float, default=0.84)
    parser.add_argument("--use-params-pwms", action="store_true")
    parser.add_argument("--pwms", type=str, default=None)
    parser.add_argument("--gate-flow-m3h", type=float, default=480.0)
    parser.add_argument("--procurement-gate-pa", type=float, default=320.0)
    parser.add_argument("--gate-margin", type=float, default=1.02)
    parser.add_argument("--curve-derate", type=float, default=0.88)
    parser.add_argument("--no-charts", action="store_true")
    parser.add_argument("--write-prior-charts", action="store_true")
    parser.add_argument("--out-dir", type=Path, default=Path("sim"))
    args = parser.parse_args()

    params = json.loads(args.params.read_text(encoding="utf-8"))
    params_sha = sha256_file(args.params)
    schema_ver = str(params.get("schema_version", "6.0.0"))
    safe_rpm_cap = float(params.get("fan", {}).get("safe_rpm_cap", 3350.0))
    noz = params["nozzle"]
    k_nom = float(noz.get("intake_guard_k_nominal", 0.85))
    k_sweep = [float(x) for x in noz.get("intake_guard_k_sweep", [0.85, 1.0, 1.2])]
    k_grille_params = float(params["simulation_feedback"]["k_grille"])
    p04_f1_worst_hz = float(params["simulation_feedback"].get("modal_f1_hz", 150.0))
    boost_pwm_cfg = int(params.get("firmware_speeds_pwm_pct", {}).get("boost", 85))

    is_calibrated = bool(args.cfd_json and args.cfd_json.exists())
    active_mode = "calibrated" if is_calibrated else "prior"

    k_grille_v3_axial = 1.4915
    q_grille_v3_pa = 7.63
    dp_pt_grille_v3_pa = 29.83
    k_grille_total_cfd_v3 = dp_pt_grille_v3_pa / q_grille_v3_pa
    overrides = {"eta_inst": args.eta_inst, "K_intake_guard": k_nom}
    if is_calibrated:
        cfd = json.loads(args.cfd_json.read_text(encoding="utf-8"))
        fb_cfd = cfd.get("feedback_for_sim1", {})
        ex_fine = cfd.get("exhaust_2b", {}).get("best_exhaust_fine", {})
        if ex_fine.get("dp_pt_grille_pa") and ex_fine.get("q_grille_pa"):
            dp_pt_grille_v3_pa = float(ex_fine["dp_pt_grille_pa"])
            q_grille_v3_pa = float(ex_fine["q_grille_pa"])
            k_grille_total_cfd_v3 = dp_pt_grille_v3_pa / q_grille_v3_pa
        if fb_cfd.get("K_grille") is not None:
            k_grille_v3_axial = float(fb_cfd["K_grille"])
        overrides = {
            "K_hole": fb_cfd.get("K_hole", 0.11),
            "K_nozzle_delta": fb_cfd.get("K_nozzle_delta", 0.0),
            "K_intake_guard": k_nom,
            "eta_inst": args.eta_inst,
        }
        mode_tag = f"v6.0.0 Calibrated (K_noz=0.00, PETG Guard K={k_nom:.2f}, K_gr={k_grille_params:.2f}, eta={args.eta_inst:.2f})"
    else:
        mode_tag = f"v6.0.0 Prior (K_noz=0.03, PETG Guard K={k_nom:.2f}, K_gr={k_grille_params:.2f}, eta={args.eta_inst:.2f})"

    dk_grille = max(0.0, k_grille_params - k_grille_v3_axial)
    k_grille_total_cfd = k_grille_total_cfd_v3 + dk_grille
    net = ResistanceNetwork(params, overrides=overrides)
    # Compute exact v6.0 conservative grille total pressure loss @ 480 m3/h using actual v6.0 A_grille (r=53..119.3)!
    q_grille_v6_480 = 0.5 * RHO_AIR * ((480.0 / 3600.0) / net.A_grille) ** 2
    dp_pt_grille_cfd_pa = k_grille_total_cfd * q_grille_v6_480
    net_cal_ref = ResistanceNetwork(params, overrides={**overrides, "K_nozzle_delta": 0.00})
    net_prior_ref = ResistanceNetwork(params, overrides={**overrides, "K_nozzle_delta": 0.03})
    net_k12 = ResistanceNetwork(params, overrides={**overrides, "K_intake_guard": max(k_sweep)})
    net_steel_ref = ResistanceNetwork(params, overrides={**overrides, "K_intake_guard": 0.30})
    net_cons = ResistanceNetwork(params, overrides={**overrides, "K_grille": k_grille_total_cfd})

    catalog = build_fan_catalog()
    fans = {k: FanModel(v) for k, v in catalog.items()}
    if args.primary_fan:
        primary_fan = args.primary_fan
    else:
        p_model = str(params.get("fan", {}).get("model", "FLH175P-DC24V-A2"))
        primary_fan = "FLH175P_A2" if "FLH175" in p_model.upper() else ("19069" if "190" in p_model else "17569")

    evals = {
        k: evaluate_fan_criteria(
            k, f, net,
            eta_override=(args.eta_17569 if k == "17569" else args.eta_inst),
            gate_flow_m3h=args.gate_flow_m3h,
            procurement_gate_pa=args.procurement_gate_pa,
            safe_cap_pwm_pct=boost_pwm_cfg,
        )
        for k, f in fans.items()
    }
    eval_flh175_fair_eta = evaluate_fan_criteria(
        "FLH175P_A2", fans["FLH175P_A2"], net,
        eta_override=args.eta_17569,
        gate_flow_m3h=args.gate_flow_m3h,
        procurement_gate_pa=args.procurement_gate_pa,
        safe_cap_pwm_pct=boost_pwm_cfg,
    )

    # Anti-Regression Hard Assertion (always active for BOTH calibrated & prior modes!)
    dp_gate_x15 = net.total_pa(args.gate_flow_m3h, f_mult=1.5)
    p_req_bare = dp_gate_x15 / args.eta_inst
    p_gate_min_req = p_req_bare * args.gate_margin
    if args.procurement_gate_pa < p_gate_min_req:
        raise AssertionError(
            f"[v6.0 ANTI-REGRESSION FAIL ({active_mode})] procurement_gate_pa ({args.procurement_gate_pa:.1f} Pa) < "
            f"P_req_bare({p_req_bare:.2f}) * {args.gate_margin:.2f} = {p_gate_min_req:.2f} Pa @ {args.gate_flow_m3h:.0f} m3/h!"
        )

    dp_cal = net_cal_ref.total_pa(args.gate_flow_m3h, 1.5)
    dp_pri = net_prior_ref.total_pa(args.gate_flow_m3h, 1.5)
    k_sweep_gate_status = {}
    for kv in k_sweep:
        n_kv = ResistanceNetwork(params, overrides={**overrides, "K_intake_guard": kv})
        p_req_kv = n_kv.total_pa(args.gate_flow_m3h, 1.5) / args.eta_inst
        k_sweep_gate_status[f"k{kv:.2f}".replace(".", "p")] = {
            "p_req_bare_pa": round(p_req_kv, 2),
            "passes_320pa_gate": bool(p_req_kv <= args.procurement_gate_pa),
        }
    p0_4_summary = {
        "active_mode": active_mode,
        "active_K_nozzle_delta": round(net.K_nozzle_delta, 4),
        "target_flow_m3h": round(args.gate_flow_m3h, 1),
        "assumed_eta_inst": args.eta_inst,
        "filter_mult_midlife": 1.5,
        "system_dp_gate_x1p5_pa": round(dp_gate_x15, 2),
        "min_bare_fan_static_pa_exact": round(p_req_bare, 2),
        "min_bare_fan_static_pa_calibrated_knoz0p00": round(dp_cal / args.eta_inst, 2),
        "min_bare_fan_static_pa_prior_knoz0p03": round(dp_pri / args.eta_inst, 2),
        "hard_assertion_margin": args.gate_margin,
        "min_gate_with_margin_pa": round(p_gate_min_req, 2),
        "procurement_gate_pa": round(args.procurement_gate_pa, 1),
        "procurement_gate_self_consistent_pass": True,
        "k_sweep_gate_honesty": k_sweep_gate_status,
        "k_sweep_gate_note": (
            f"Gate >=320 Pa @480 m3/h passes at nominal K_guard=0.85 ({dp_cal / args.eta_inst:.2f} cal / {dp_pri / args.eta_inst:.2f} prior Pa), "
            f"but exceeds 320 Pa if real unchamfered/rough guard K reaches 1.00 "
            f"({k_sweep_gate_status.get('k1p00', {}).get('p_req_bare_pa', 0.0):.2f} Pa in {active_mode} mode) or 1.20 "
            f"({k_sweep_gate_status.get('k1p20', {}).get('p_req_bare_pa', 0.0):.2f} Pa in {active_mode} mode)."
        ),
        "procurement_spec_gate": (
            f">= {args.procurement_gate_pa:.0f} Pa @ {args.gate_flow_m3h:.0f} m3/h and <= 80 W "
            f"(v6.0 integrated PETG guard K={k_nom:.2f}, zero flange choke r=119mm; "
            f"cal req={dp_cal/args.eta_inst:.1f} Pa, prior req={dp_pri/args.eta_inst:.1f} Pa)"
        ),
        "FLH175P_A2_real_at_gate_flow_pa": evals["FLH175P_A2"]["p0_4_procurement_gate"]["bare_p_at_gate_flow_pa"],
        "FLH175P_A2_real_at_gate_flow_w": evals["FLH175P_A2"]["p0_4_procurement_gate"]["bare_w_at_gate_flow_w"],
        "FLH175P_A2_passes_procurement_gate": evals["FLH175P_A2"]["p0_4_procurement_gate"]["pass"],
    }

    fixed_pwms = None
    if args.pwms:
        vals = [int(x.strip()) for x in args.pwms.split(",")]
        fixed_pwms = dict(zip(("sleep", "low", "mid", "high", "boost"), vals))
    elif args.use_params_pwms:
        fixed_pwms = params.get("firmware_speeds_pwm_pct")

    speed_table = build_5_speed_table(
        fans[primary_fan], net, fixed_pwms=fixed_pwms,
        safe_rpm_cap=safe_rpm_cap, p04_f1_worst_hz=p04_f1_worst_hz,
    )
    avoid_b1 = tuple(params.get("simulation_feedback", {}).get("resonance_avoid_rpm", [720, 1020]))
    avoid_b2 = tuple(params.get("simulation_feedback", {}).get("resonance_avoid2_rpm", [1040, 1980]))

    guard_sens, cons_stress = build_guard_sensitivity_and_conservative_floor(
        fans[primary_fan], params, overrides, k_sweep, speed_table,
        args.eta_inst, args.curve_derate, k_grille_total_cfd, dp_pt_grille_cfd_pa, args.gate_flow_m3h,
    )

    stress_matrix = []
    boost_s_ref = speed_table["pwm_pct"]["boost"] / 100.0
    for eta in (0.75, 0.80, 0.84, 0.85):
        for fm in (1.0, 1.5, 2.0):
            op_cap = solve_operating_point(fans[primary_fan], net, boost_s_ref, fm, eta)
            op_100 = solve_operating_point(fans[primary_fan], net, 1.00, fm, eta)
            op_100_cons = solve_operating_point(fans[primary_fan], net_cons, 1.00, fm, eta, args.curve_derate)
            stress_matrix.append({
                "eta_inst_assumed": eta,
                "filter_mult": fm,
                "safe_cap_pwm_pct": speed_table["pwm_pct"]["boost"],
                "q_safe_cap_m3h": op_cap["q_m3h"],
                "p_safe_cap_pa": op_cap["p_pa"],
                "w_safe_cap_w": op_cap["p_elec_w"],
                "q_100_m3h": op_100["q_m3h"],
                "p_100_pa": op_100["p_pa"],
                "w_100_w": op_100["p_elec_w"],
                "q_100_conservative_floor_m3h": op_100_cons["q_m3h"],
            })

    charts_written = []
    if args.no_charts:
        charts_status = "skipped (--no-charts)"
    elif is_calibrated or args.write_prior_charts:
        sfx = "" if is_calibrated else "_prior"
        plot_charts(
            fans, net, net_k12, net_steel_ref, net_cons, evals, speed_table, args.out_dir / "charts",
            primary_fan_key=primary_fan,
            avoid_band1=(float(avoid_b1[0]), float(avoid_b1[1])),
            avoid_band2=(float(avoid_b2[0]), float(avoid_b2[1])),
            gate_flow_m3h=args.gate_flow_m3h,
            procurement_gate_pa=args.procurement_gate_pa,
            safe_rpm_cap=safe_rpm_cap,
            curve_derate=args.curve_derate,
            dp_pt_grille_cfd_pa=dp_pt_grille_cfd_pa,
            chart_suffix=sfx,
        )
        charts_written = [
            str(args.out_dir / "charts" / f"sim1_pq_operating_points{sfx}.png"),
            str(args.out_dir / "charts" / f"sim1_speed_curves{sfx}.png"),
        ]
        charts_status = "written"
    else:
        charts_status = "skipped in prior mode to preserve calibrated sim/charts/sim1_*.png"

    result = {
        "schema_version": schema_ver,
        "active_mode": active_mode,
        "mode": mode_tag,
        "params_sha256": params_sha,
        "charts_status": charts_status,
        "charts_written": charts_written,
        "network_coefficients": {
            "filter_a": net.a,
            "filter_b": net.b,
            "K_hole": round(net.K_hole, 4),
            "K_intake_guard": round(net.K_intake_guard, 4),
            "K_intake_guard_mode": "v6_integrated_petg_11spoke_9ring_bed_chamfered",
            "K_intake_guard_sweep": k_sweep,
            "guard_ref_diameter_mm": net.d_hole_mm,
            "K_nozzle_delta": round(net.K_nozzle_delta, 4),
            "K_turn_vane": round(net.K_turn_vane, 4),
            "K_exp": round(net.K_exp, 4),
            "K_grille": round(net.K_grille, 4),
            "K_grille_total_cfd_conservative": round(k_grille_total_cfd, 4),
            "eta_inst": round(net.eta_inst, 4),
            "areas_m2": {
                "A_hole": round(net.A_hole, 6),
                "A_guard_ref_d128": round(net.A_guard, 6),
                "A_nozzle_in_d131": round(net.A_nozzle_in, 6),
                "A_noz": round(net.A_noz, 6),
                "A_ann": round(net.A_ann, 6),
                "A_grille": round(net.A_grille, 6),
            },
        },
        "eta_inst_disclaimer": (
            "eta_inst (primary 0.80 conservative, 0.84 fair for Ø176 FLH175P-A2 with D_c/D2=1.352 @ r=119) "
            "is an ASSUMED engineering installation derating factor, NOT computed by 3D rotating impeller CFD."
        ),
        "p0_4_procurement_gate_verification": p0_4_summary,
        "fan_evaluations": evals,
        "FLH175P_A2_fair_eta0p84": eval_flh175_fair_eta,
        "intake_guard_sensitivity_sweep": guard_sens,
        "conservative_derated_stress_test": cons_stress,
        "firmware_5_speed_table": speed_table,
        "stress_test_matrix_primary": stress_matrix,
    }

    out_json = args.out_dir / ("sim1_results_calibrated.json" if is_calibrated else "sim1_results_prior.json")
    out_json.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"[Sim1 {mode_tag}] Selected: {primary_fan} | SHA={params_sha[:12]}")
    print(
        f"  v6.0 Gate PASS [{active_mode}]: {args.procurement_gate_pa:.0f} Pa >= "
        f"{p_req_bare:.2f}*{args.gate_margin:.2f}={p_gate_min_req:.2f} Pa @ {args.gate_flow_m3h:.0f} m3/h | "
        f"FLH175P_A2 bare={p0_4_summary['FLH175P_A2_real_at_gate_flow_pa']:.2f} Pa"
    )
    b85 = speed_table["modes"]["boost"]["new_filter"]
    u100 = speed_table["unlocked_100_mode"]["new_filter"]
    sl_b85 = guard_sens["by_mode"]["boost"]["slope_dq_per_plus0p1_k_m3h"]
    print(
        f"  FLH175P_A2 (PETG K={k_nom:.2f}): 85% Cap={b85['q_m3h']:.1f} m3/h ({b85['p_elec_w']:.1f}W) | "
        f"100% Unlock={u100['q_m3h']:.1f} m3/h | sensitivity={sl_b85:+.2f} m3/h per +0.1 K"
    )
    print(f"  5-speed PWM: {speed_table['pwm_pct']} -> Saved: {out_json}")


if __name__ == "__main__":
    main()
