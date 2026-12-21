#!/usr/bin/env python3
"""
Simulation 1 (v5.2): 1D Aerodynamic Resistance Network & Multi-Fan P-Q Operating Point Analysis.
Reads single-source config/params.json (read-only), models candidate fans
(FLH175P_A2 pixel-calibrated, 19069, 17569, 14038, 120mm case fan) using multi-point
curves + fan affinity laws (13%-100% speed), and solves exact operating points against
the 7-component series resistance network:
  1. Filter media: f_mult * (a * Q + b * Q^2)
  2. Filter top hole (d=128 mm): K_hole
  3. Intake finger guard (ref d=128 mm exit jet):
       - Default: Ø130 mm 5mm-aperture Ø0.5mm-wire 304 SS mesh:
           porosity f = (5.0 / 5.5)^2 = 0.8264
           Idelchik Diagram 8-6 (round-wire screen):
             K_screen = 1.3*(1 - f) + (1/f - 1)^2 = 0.2697 (~0.28 w/ Re correction)
           Referenced to Ø128 mm exit jet + retainer lip edge -> K = 0.30
       - Backup comparison: 11-spoke thickened PETG guard P02b (K = 0.85)
  4. Printable bellmouth delta: K_nozzle_delta (0.00 CFD-calibrated vs 0.03 prior)
  5. 90 deg turn + 15 stator vanes: K_turn_vane (ref annular r_in..r_out)
  6. Fairing annular diffuser expansion: K_exp (ref annular r_in..r_out)
  7. Deep outlet grille: K_grille (v5.2: 1.72 for 7.0 mm pitch + 2.0 mm spoke TE, ref grille r_in..r_out)

Also computes an honest conservative stress test combining:
  - Full CFD grille total pressure loss (v3 29.83 Pa incl. 24 deg cant deflection/mixing
    + v5.2 7.0 mm pitch increment ΔK_grille = +0.2285 -> 31.57 Pa, K_grille_total_cfd = 4.1381)
  - -12% manufacturer curve over-rating derating factor (0.88x bare static pressure)
"""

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
    """
    Multi-point P-Q, electrical power, and acoustic curves.
    FLH175P_A2 is pixel-calibrated directly from bom/taobao_shots/fan_chuangze_flh175_a2_spec.png;
    other comparison fans use typical industrial catalog curves pending physical sample bench test.
    """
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
    # Pixel-calibrated from photographed manufacturer datasheet P-Q curve
    # (bom/taobao_shots/fan_chuangze_flh175_a2_spec.png):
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
    """
    7-stage series aerodynamic resistance model (v5.1):
      1. Filter media: f_mult * (a * Q + b * Q^2)
      2. Filter top hole: K_hole referenced to d_hole (128 mm)
      3. Intake finger guard: K_intake_guard referenced to d_hole (128 mm exit jet)
         - Default: Ø130mm 5mm-aperture Ø0.5mm-wire 304 SS mesh
           (porosity f=(5/5.5)^2=0.8264 -> Idelchik Diagram 8-6 K_screen=0.28 ->
            ref Ø128mm jet + retainer lip edge K=0.30 from nozzle.intake_guard_k_steel_mesh)
         - Backup comparison: 11-spoke thickened PETG guard P02b (K=0.85)
      4. Printable bellmouth delta: K_nozzle_delta (0.00 CFD-calibrated vs 0.03 prior)
      5. 90 deg turn + stator vanes: K_turn_vane referenced to annular area r_in..r_out
      6. Fairing annular diffuser expansion: K_exp referenced to annular area r_in..r_out
      7. Deep outlet grille: K_grille referenced to grille gross area r_in..r_out
    """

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
        # 护网压损系数按 Ø128 出口射流动压折算（不按 Ø134 摊薄低估）
        self.A_guard = self.A_hole
        self.A_noz = math.pi * (d_noz_exit / 2.0) ** 2
        self.A_ann = math.pi * (r_vane_out ** 2 - r_vane_in ** 2)
        self.A_grille = math.pi * (r_gr_out ** 2 - r_gr_in ** 2)

        fb = params["simulation_feedback"]
        noz = params["nozzle"]
        self.K_hole = 0.11
        if noz.get("intake_guard_enabled", False):
            # v5.1 默认读取 Idelchik 图 8-6 推导值 K=0.30（5mm 孔 Ø0.5mm 丝 304 钢网，f=0.8264）
            self.K_intake_guard = float(
                noz.get("intake_guard_k_steel_mesh", noz.get("intake_guard_k_idelchik", 0.0))
            )
        else:
            self.K_intake_guard = 0.0
        self.K_nozzle_delta = 0.03  # 先验值；CFD 标定版由 sim2_results.json 覆盖为 0.00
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
    procurement_gate_pa: float = 295.0,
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

    # P0-4 采购门禁校核（严格绑定 CLI --procurement-gate-pa，绝不硬编码）
    p_bare_500 = fan.pressure_pa(500.0, 1.0, eta_inst=1.0)
    w_bare_500 = fan.power_w(500.0, 1.0)
    pass_p0_4_gate = bool((p_bare_500 >= procurement_gate_pa) and (w_bare_500 <= 80.0))

    c_80_ge_480 = op_80_new["q_m3h"] >= 480.0
    c_100_ge_530 = op_100_new["q_m3h"] >= 530.0
    c_eol_ge_380 = op_100_eol["q_m3h"] >= 380.0
    c_stable = op_80_new["stable_region"] and op_100_new["stable_region"] and op_100_eol["stable_region"]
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
            "gate_pa": round(procurement_gate_pa, 1),
            "spec": f"Bare fan rated curve >= {procurement_gate_pa:.1f} Pa @ 500 m3/h and <= 80 W",
            "bare_p_at_500_pa": round(p_bare_500, 1),
            "bare_w_at_500_w": round(w_bare_500, 1),
            "pass": pass_p0_4_gate,
        },
        "criteria": {
            "new_80pct_Q_ge_480": c_80_ge_480,
            "new_100pct_Q_ge_530": c_100_ge_530,
            "eol_x2_100pct_Q_ge_380": c_eol_ge_380,
            "stable_Q_ge_1.3Qpeak_and_dPdQ_lt_0": c_stable,
            "power_at_480_le_80W": c_power_480,
            "sleep_120_achievable": c_sleep_120,
            "p0_4_procurement_gate_pass": pass_p0_4_gate,
            "all_pass": bool(
                c_80_ge_480 and c_100_ge_530 and c_eol_ge_380 and c_stable and c_power_480 and c_sleep_120 and pass_p0_4_gate
            ),
        },
    }


def build_5_speed_table(
    fan: FanModel,
    net: ResistanceNetwork,
    fixed_pwms: dict[str, int] | None = None,
    safe_rpm_cap: float = 3350.0,
) -> dict:
    if fixed_pwms is not None:
        modes = {k: int(fixed_pwms[k]) for k in ("sleep", "low", "mid", "high", "boost")}
    else:
        s_sleep = solve_speed_for_target_flow(fan, net, 120.0, 1.0) or 0.28
        s_low = 0.48
        s_mid = 0.62
        s_high = 0.76
        pwm_boost = min(100, int(math.floor(safe_rpm_cap / fan.spec["rpm_rated"] * 100.0)))
        modes = {
            "sleep": max(20, int(round(s_sleep * 100.0))),
            "low": int(round(s_low * 100.0)),
            "mid": int(round(s_mid * 100.0)),
            "high": int(round(s_high * 100.0)),
            "boost": pwm_boost,
        }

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
            f"Locked by default at <= {safe_rpm_cap:.0f} RPM (boost={modes['boost']}% = {boost_rpm:.0f} RPM <= {safe_rpm_cap:.0f} RPM, "
            f"2.5x = {2.5 * boost_rpm / 60.0:.1f} Hz <= P04 f1_worst 140.17 Hz); unlock 100% (3900 RPM) ONLY after bench phyphox "
            f"tap test confirms P04 f1 >= 162.5 Hz."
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


def build_guard_and_conservative_comparisons(
    fan: FanModel,
    net_steel: ResistanceNetwork,
    net_petg: ResistanceNetwork,
    net_cons_steel: ResistanceNetwork,
    net_cons_petg: ResistanceNetwork,
    speed_table: dict,
    eta_inst: float,
    curve_derate: float = 0.88,
    k_grille_total_cfd: float = 3.9096,
    dp_pt_grille_cfd_pa: float = 29.83,
) -> tuple[dict, dict]:
    mode_list = [(name, speed_table["pwm_pct"][name]) for name in ("sleep", "low", "mid", "high", "boost")]
    mode_list.append(("unlocked_100", 100))

    guard_rows = {}
    cons_rows = {}
    for name, pwm in mode_list:
        s = pwm / 100.0
        st_new = solve_operating_point(fan, net_steel, s, 1.0, eta_inst, 1.0)
        st_mid = solve_operating_point(fan, net_steel, s, 1.5, eta_inst, 1.0)
        st_eol = solve_operating_point(fan, net_steel, s, 2.0, eta_inst, 1.0)

        pt_new = solve_operating_point(fan, net_petg, s, 1.0, eta_inst, 1.0)
        pt_mid = solve_operating_point(fan, net_petg, s, 1.5, eta_inst, 1.0)
        pt_eol = solve_operating_point(fan, net_petg, s, 2.0, eta_inst, 1.0)

        cs_new = solve_operating_point(fan, net_cons_steel, s, 1.0, eta_inst, curve_derate)
        cs_mid = solve_operating_point(fan, net_cons_steel, s, 1.5, eta_inst, curve_derate)
        cs_eol = solve_operating_point(fan, net_cons_steel, s, 2.0, eta_inst, curve_derate)

        cp_new = solve_operating_point(fan, net_cons_petg, s, 1.0, eta_inst, curve_derate)
        cp_mid = solve_operating_point(fan, net_cons_petg, s, 1.5, eta_inst, curve_derate)
        cp_eol = solve_operating_point(fan, net_cons_petg, s, 2.0, eta_inst, curve_derate)

        guard_rows[name] = {
            "pwm_pct": pwm,
            "rpm": st_new["rpm"],
            "noise_dba": st_new["noise_dba"],
            "steel_mesh_k0p30": {
                "q_new_m3h": st_new["q_m3h"],
                "q_mid_x1p5_m3h": st_mid["q_m3h"],
                "q_eol_x2_m3h": st_eol["q_m3h"],
                "dp_guard_new_pa": st_new["breakdown_pa"]["intake_guard"],
                "p_elec_new_w": st_new["p_elec_w"],
            },
            "petg_backup_k0p85": {
                "q_new_m3h": pt_new["q_m3h"],
                "q_mid_x1p5_m3h": pt_mid["q_m3h"],
                "q_eol_x2_m3h": pt_eol["q_m3h"],
                "dp_guard_new_pa": pt_new["breakdown_pa"]["intake_guard"],
                "p_elec_new_w": pt_new["p_elec_w"],
            },
            "delta_petg_minus_steel": {
                "dq_new_m3h": round(pt_new["q_m3h"] - st_new["q_m3h"], 2),
                "dq_new_pct": round((pt_new["q_m3h"] - st_new["q_m3h"]) / max(st_new["q_m3h"], 1e-6) * 100.0, 2),
                "dq_eol_x2_m3h": round(pt_eol["q_m3h"] - st_eol["q_m3h"], 2),
                "ddp_guard_new_pa": round(
                    pt_new["breakdown_pa"]["intake_guard"] - st_new["breakdown_pa"]["intake_guard"], 2
                ),
            },
        }

        cons_rows[name] = {
            "pwm_pct": pwm,
            "rpm": cs_new["rpm"],
            "noise_dba": cs_new["noise_dba"],
            "steel_mesh_conservative_floor": {
                "q_new_m3h": cs_new["q_m3h"],
                "q_mid_x1p5_m3h": cs_mid["q_m3h"],
                "q_eol_x2_m3h": cs_eol["q_m3h"],
                "p_new_pa": cs_new["p_pa"],
                "dp_grille_new_pa": cs_new["breakdown_pa"]["grille"],
                "p_elec_new_w": cs_new["p_elec_w"],
                "dq_vs_nominal_steel_new_m3h": round(cs_new["q_m3h"] - st_new["q_m3h"], 2),
            },
            "petg_backup_conservative_floor": {
                "q_new_m3h": cp_new["q_m3h"],
                "q_mid_x1p5_m3h": cp_mid["q_m3h"],
                "q_eol_x2_m3h": cp_eol["q_m3h"],
                "p_new_pa": cp_new["p_pa"],
                "p_elec_new_w": cp_new["p_elec_w"],
                "dq_vs_nominal_steel_new_m3h": round(cp_new["q_m3h"] - st_new["q_m3h"], 2),
            },
        }

    dp500_steel = net_steel.total_pa(500.0, 1.5)
    dp500_petg = net_petg.total_pa(500.0, 1.5)
    dp500_cons_steel = net_cons_steel.total_pa(500.0, 1.5)
    dp500_cons_petg = net_cons_petg.total_pa(500.0, 1.5)

    guard_summary = {
        "reference_jet_diameter_mm": net_steel.d_hole_mm,
        "steel_mesh_idelchik_derivation": (
            "OD130mm 5mm aperture Ø0.5mm wire 304 SS mesh: porosity f=(5/5.5)^2=0.8264 -> "
            "Idelchik Diagram 8-6 K_screen=1.3*(1-f)+(1/f-1)^2=0.270 (~0.28 w/ Re correction) -> "
            "referenced to Ø128mm exit jet + retainer lip edge = 0.30"
        ),
        "default_steel_mesh_k": round(net_steel.K_intake_guard, 4),
        "backup_petg_11spoke_k": round(net_petg.K_intake_guard, 4),
        "dp_500_x1p5_steel_mesh_pa": round(dp500_steel, 2),
        "dp_500_x1p5_petg_backup_pa": round(dp500_petg, 2),
        "p_req_bare_steel_mesh_pa": round(dp500_steel / eta_inst, 2),
        "p_req_bare_petg_backup_pa": round(dp500_petg / eta_inst, 2),
        "by_mode": guard_rows,
    }

    conservative_summary = {
        "description": (
            f"Honest lower-bound stress test combining full CFD grille total pressure loss "
            f"(dp_pt_grille={dp_pt_grille_cfd_pa:.2f} Pa @480 m3/h -> K_grille={k_grille_total_cfd:.4f} incl. 24 deg cant/mixing) "
            f"AND {int(round((1.0 - curve_derate) * 100))}% vendor P-Q over-rating margin (curve_derate={curve_derate:.2f}) "
            f"on top of eta_inst={eta_inst:.2f} (effective pressure multiplier={eta_inst * curve_derate:.3f})."
        ),
        "k_grille_total_cfd": round(k_grille_total_cfd, 4),
        "dp_pt_grille_cfd_pa": round(dp_pt_grille_cfd_pa, 2),
        "vendor_curve_derate": curve_derate,
        "eta_inst_assumed": eta_inst,
        "effective_static_pressure_multiplier": round(eta_inst * curve_derate, 4),
        "dp_500_x1p5_cons_steel_pa": round(dp500_cons_steel, 2),
        "dp_500_x1p5_cons_petg_pa": round(dp500_cons_petg, 2),
        "p_req_bare_nominal_equiv_steel_pa": round(dp500_cons_steel / (eta_inst * curve_derate), 2),
        "by_mode": cons_rows,
    }
    return guard_summary, conservative_summary


def plot_charts(
    fans: dict[str, FanModel],
    net: ResistanceNetwork,
    net_petg: ResistanceNetwork,
    net_cons_steel: ResistanceNetwork,
    evals: dict,
    speed_table: dict,
    out_dir: Path,
    primary_fan_key: str = "FLH175P_A2",
    avoid_band1: tuple[float, float] = (600.0, 960.0),
    avoid_band2: tuple[float, float] = (1200.0, 1760.0),
    procurement_gate_pa: float = 295.0,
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
    k_steel = net.K_intake_guard
    k_petg = net_petg.K_intake_guard

    # --- Chart 1: Multi-Fan P-Q Curves + Guard Comparison + Stress Test ---
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.0, 6.8), dpi=180)
    q_grid = np.linspace(0, 780, 400)

    f_styles = [
        (net, 1.0, "-", "#111111", 2.2, f"System Steel K={k_steel:.2f} (New x1.0)"),
        (net, 1.5, "--", "#555555", 1.5, f"System Steel K={k_steel:.2f} (Mid x1.5)"),
        (net, 2.0, "-.", "#8c564b", 1.6, f"System Steel K={k_steel:.2f} (EOL x2.0)"),
        (net_petg, 1.0, ":", "#e31a1c", 1.9, f"System PETG Backup K={k_petg:.2f} (New x1.0)"),
    ]
    for n_obj, fm, ls, col, lw, lbl in f_styles:
        ax1.plot(q_grid, [n_obj.total_pa(q, fm) for q in q_grid], linestyle=ls, color=col, lw=lw, label=lbl)

    plot_keys = ("FLH175P_A2", "19069", "17569", "14038", "120_case")
    offset_map = {
        "FLH175P_A2": (26, 26),
        "19069": (44, -26),
        "17569": (18, -32),
        "14038": (-74, 24),
        "120_case": (14, 28),
    }
    for key in plot_keys:
        f = fans[key]
        eta_k = evals[key]["eta_inst_used"]
        qs = np.linspace(0, f.spec["q_max_m3h"], 200)
        ps = [f.pressure_pa(q, 1.0, eta_k) for q in qs]
        lw = 2.8 if key == primary_fan_key else 1.8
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

    # Primary fan @ 85% default modal cap
    q_cap = np.linspace(0, f_prim.spec["q_max_m3h"] * boost_s, 150)
    cap_rpm = int(round(f_prim.spec["rpm_rated"] * boost_s))
    ax1.plot(
        q_cap, [f_prim.pressure_pa(q, boost_s, eta_prim) for q in q_cap],
        color=f_prim.spec["color"], ls="--", lw=1.8,
        label=f"{primary_fan_key} @{boost_pwm}% Cap ({cap_rpm} rpm)",
    )
    op_cap = evals[primary_fan_key]["op_safe_cap_new"]
    ax1.scatter([op_cap["q_m3h"]], [op_cap["p_pa"]], color=f_prim.spec["color"], marker="D", s=54, zorder=7, edgecolor="white")
    ax1.annotate(
        f"Cap {boost_pwm}%\n{op_cap['q_m3h']:.0f} m3/h",
        xy=(op_cap["q_m3h"], op_cap["p_pa"]),
        xytext=(-82, 24),
        textcoords="offset points",
        fontsize=7.8,
        fontweight="bold",
        color=f_prim.spec["color"],
        bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=f_prim.spec["color"], alpha=0.88, lw=0.7),
        arrowprops=dict(arrowstyle="->", color=f_prim.spec["color"], lw=0.9),
        zorder=8,
    )

    ax1.scatter(
        [500.0], [procurement_gate_pa * net.eta_inst],
        marker="*", s=185, color="#e377c2", edgecolor="black", zorder=9,
        label=f"P0-4 Gate: {procurement_gate_pa:.0f} Pa bare ({procurement_gate_pa * net.eta_inst:.0f} Pa inst) @500",
    )

    ax1.axvline(480, color="#2ca02c", ls=":", lw=1.3, alpha=0.85)
    ax1.text(476, 16, "480", color="#2ca02c", fontsize=8.0, fontweight="bold", ha="right")
    ax1.axvline(530, color="#1f77b4", ls=":", lw=1.1, alpha=0.75)
    ax1.text(534, 16, "530", color="#1f77b4", fontsize=8.0, fontweight="bold", ha="left")
    ax1.axvline(380, color="#8c564b", ls=":", lw=1.1, alpha=0.75)
    ax1.text(384, 16, "380", color="#8c564b", fontsize=8.0, fontweight="bold", ha="left")

    ax1.set_xlim(0, 770)
    ax1.set_ylim(0, 560)
    ax1.set_xlabel("Airflow Q [m3/h]", fontsize=10.2)
    ax1.set_ylabel("Installed Static Pressure [Pa]", fontsize=10.2)
    ax1.set_title(
        f"v5.2 Multi-Fan P-Q Operating Points (K_gr={net.K_grille:.2f}, Steel K={k_steel:.2f} vs PETG K={k_petg:.2f})",
        fontsize=10.3, fontweight="bold", pad=8,
    )
    ax1.legend(loc="upper right", fontsize=7.3, ncol=1, framealpha=0.93)

    # Right subplot: Stress-Test Sensitivity across eta_inst in [0.75, 0.90]
    etas = np.linspace(0.75, 0.90, 16)
    q100_new = [solve_operating_point(f_prim, net, 1.00, 1.0, e)["q_m3h"] for e in etas]
    q100_mid = [solve_operating_point(f_prim, net, 1.00, 1.5, e)["q_m3h"] for e in etas]
    q100_eol = [solve_operating_point(f_prim, net, 1.00, 2.0, e)["q_m3h"] for e in etas]
    qcap_new = [solve_operating_point(f_prim, net, boost_s, 1.0, e)["q_m3h"] for e in etas]
    qcap_eol = [solve_operating_point(f_prim, net, boost_s, 2.0, e)["q_m3h"] for e in etas]
    q100_cons = [solve_operating_point(f_prim, net_cons_steel, 1.00, 1.0, e, curve_derate)["q_m3h"] for e in etas]
    qcap_cons = [solve_operating_point(f_prim, net_cons_steel, boost_s, 1.0, e, curve_derate)["q_m3h"] for e in etas]

    ax2.plot(etas, q100_new, color="#7b3294", ls="-", lw=2.3, label="100% Unlocked, Steel x1.0")
    ax2.plot(etas, q100_mid, color="#ff7f0e", ls="--", lw=2.0, label="100% Unlocked, Steel x1.5")
    ax2.plot(etas, q100_eol, color="#d62728", ls="-.", lw=2.0, label="100% Unlocked, Steel x2.0 EOL")
    ax2.plot(etas, q100_cons, color="#c51b7d", ls=":", lw=2.2, label=f"100% Cons. Floor ({dp_pt_grille_cfd_pa:.1f}Pa + -12%)")
    ax2.plot(etas, qcap_new, color="#1f77b4", ls="-", lw=2.1, label=f"{boost_pwm}% Safe Cap, Steel x1.0")
    ax2.plot(etas, qcap_cons, color="#17becf", ls="--", lw=1.8, label=f"{boost_pwm}% Cons. Floor ({dp_pt_grille_cfd_pa:.1f}Pa + -12%)")
    ax2.plot(etas, qcap_eol, color="#8c564b", ls=":", lw=1.8, label=f"{boost_pwm}% Safe Cap, Steel x2.0 EOL")

    ax2.axvspan(0.75, 0.85, color="#bcbd22", alpha=0.11, label="Assumed eta_inst [0.75-0.85]")
    ax2.axvline(eta_prim, color="#333333", ls="-.", lw=1.4, label=f"Primary eta_inst={eta_prim:.2f}")

    ax2.axhline(530, color="#1f77b4", ls="--", lw=0.9, alpha=0.65)
    ax2.text(0.898, 533, "530 New", fontsize=7.6, color="#1f77b4", ha="right")
    ax2.axhline(480, color="#2ca02c", ls="--", lw=0.9, alpha=0.65)
    ax2.text(0.898, 471, "480 Target", fontsize=7.6, color="#2ca02c", ha="right")
    ax2.axhline(380, color="#d62728", ls="--", lw=0.9, alpha=0.65)
    ax2.text(0.898, 383, "380 EOL", fontsize=7.6, color="#d62728", ha="right")

    ax2.set_xlim(0.75, 0.90)
    ax2.set_ylim(330, 620)
    ax2.set_xlabel("Assumed Installation Factor eta_inst [-] (NOT 3D CFD)", fontsize=10.0)
    ax2.set_ylabel(f"{primary_fan_key} Operating Airflow Q* [m3/h]", fontsize=10.2)
    ax2.set_title(f"{primary_fan_key} Stress Test: Nominal vs Conservative Floor (v5.2)", fontsize=10.5, fontweight="bold", pad=8)
    ax2.legend(loc="upper left", fontsize=7.2, ncol=2, framealpha=0.93)

    fig.tight_layout(pad=1.6)
    fig.savefig(out_dir / f"sim1_pq_operating_points{chart_suffix}.png", dpi=180)
    plt.close(fig)

    # --- Chart 2: Speed Family + v5.2 5 Modes (28/48/62/76/85%) + Dual Avoid Bands ---
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16.0, 6.8), dpi=180)
    speeds = [0.20, 0.28, 0.48, 0.62, 0.76, boost_s, 1.00]
    cmap = plt.cm.viridis(np.linspace(0.15, 0.92, len(speeds)))

    for s, col in zip(speeds, cmap):
        qs = np.linspace(0, f_prim.spec["q_max_m3h"] * s, 150)
        ps = [f_prim.pressure_pa(q, s, eta_prim) for q in qs]
        tag = " (Cap)" if abs(s - boost_s) < 1e-4 else (" (Unlock)" if s == 1.0 else "")
        ax1.plot(qs, ps, color=col, lw=2.0 if abs(s - boost_s) < 1e-4 else 1.5,
                 label=f"{int(round(s*100))}% ({int(round(f_prim.spec['rpm_rated']*s))} rpm){tag}")

    ax1.plot(q_grid, [net.total_pa(q, 1.0) for q in q_grid], color="#111111", lw=2.4, label=f"System Steel K={k_steel:.2f} (New)")
    ax1.plot(q_grid, [net.total_pa(q, 2.0) for q in q_grid], color="#8c564b", lw=1.7, ls="-.", label=f"System Steel K={k_steel:.2f} (EOL x2)")
    ax1.plot(q_grid, [net_petg.total_pa(q, 1.0) for q in q_grid], color="#e31a1c", lw=1.6, ls=":", label=f"System PETG K={k_petg:.2f} (New)")

    # Clean non-overlapping offsets for v5.1 28 / 48 / 62 / 76 / 85%
    mode_offsets = {
        "sleep": (-6, 56),
        "low": (38, -20),
        "mid": (46, -24),
        "high": (52, -26),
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
        xytext=(14, -50),
        textcoords="offset points",
        fontsize=7.7,
        fontweight="bold",
        color="#c65102",
        bbox=dict(boxstyle="round,pad=0.2", fc="#fff8eb", ec="#c65102", alpha=0.92, lw=0.8),
        arrowprops=dict(arrowstyle="->", color="#c65102", lw=0.9),
        zorder=9,
    )

    ax1.set_xlim(0, 740)
    ax1.set_ylim(0, 560)
    ax1.set_xlabel("Airflow Q [m3/h]", fontsize=10.2)
    ax1.set_ylabel("Installed Static Pressure [Pa]", fontsize=10.2)
    ax1.set_title(f"{primary_fan_key} Speed Family & v5.2 Modes (K_gr={net.K_grille:.2f}, Cap {boost_pwm}% / {cap_rpm} rpm)", fontsize=10.3, fontweight="bold", pad=8)
    ax1.legend(loc="upper right", fontsize=7.2, ncol=2, framealpha=0.93)

    # Right subplot: Airflow, Power & Noise vs PWM with Dual Resonance Avoid Bands
    pwms = np.linspace(15, 100, 86)
    q_steel_new = [solve_operating_point(f_prim, net, p / 100.0, 1.0, eta_prim)["q_m3h"] for p in pwms]
    q_steel_eol = [solve_operating_point(f_prim, net, p / 100.0, 2.0, eta_prim)["q_m3h"] for p in pwms]
    q_petg_new = [solve_operating_point(f_prim, net_petg, p / 100.0, 1.0, eta_prim)["q_m3h"] for p in pwms]
    q_cons_new = [solve_operating_point(f_prim, net_cons_steel, p / 100.0, 1.0, eta_prim, curve_derate)["q_m3h"] for p in pwms]
    w_new = [solve_operating_point(f_prim, net, p / 100.0, 1.0, eta_prim)["p_elec_w"] for p in pwms]
    dba = [f_prim.noise_dba(p / 100.0) for p in pwms]

    rpm_r = f_prim.spec["rpm_rated"]
    b1_lo, b1_hi = avoid_band1[0] / rpm_r * 100.0, avoid_band1[1] / rpm_r * 100.0
    b2_lo, b2_hi = avoid_band2[0] / rpm_r * 100.0, avoid_band2[1] / rpm_r * 100.0
    cap_pct = safe_rpm_cap / rpm_r * 100.0

    ax2.axvspan(b1_lo, b1_hi, color="#e6ab02", alpha=0.20,
                label=f"Band 1 Avoid [{int(avoid_band1[0])}-{int(avoid_band1[1])} rpm]")
    ax2.axvspan(b2_lo, b2_hi, color="#fb9a99", alpha=0.22,
                label=f"Band 2 Avoid [{int(avoid_band2[0])}-{int(avoid_band2[1])} rpm]")
    ax2.axvspan(cap_pct, 100.0, color="#cccccc", alpha=0.24,
                label=f"Locked >{int(safe_rpm_cap)} rpm (Tap Test)")
    ax2.axvline(cap_pct, color="#444444", ls="--", lw=1.2)

    ax2.plot(pwms, q_steel_new, color="#1f77b4", lw=2.3, label=f"Q Steel K={k_steel:.2f} (New)")
    ax2.plot(pwms, q_steel_eol, color="#1f77b4", lw=1.6, ls="--", label=f"Q Steel K={k_steel:.2f} (EOL x2)")
    ax2.plot(pwms, q_petg_new, color="#ff7f0e", lw=1.7, ls=":", label=f"Q PETG K={k_petg:.2f} (New)")
    ax2.plot(pwms, q_cons_new, color="#c51b7d", lw=1.6, ls="-.", label="Q Cons. Floor (New)")

    # Mark v5.1 5 locked speeds on Q curve (showing clean corridor for 28% and clearance for 48/62/76/85%)
    for mname, mpwm in speed_table["pwm_pct"].items():
        mq = speed_table["modes"][mname]["new_filter"]["q_m3h"]
        ax2.scatter([mpwm], [mq], color="#1f77b4", s=42, zorder=8, edgecolor="white", linewidth=0.9)

    ax2.set_xlabel("PWM Speed Command [%]", fontsize=10.2)
    ax2.set_ylabel("Airflow Q [m3/h]", color="#1f77b4", fontsize=10.2)
    ax2.tick_params(axis="y", labelcolor="#1f77b4")
    ax2.set_xlim(15, 101)
    ax2.set_ylim(0, 680)

    ax2b = ax2.twinx()
    ax2b.spines["top"].set_visible(False)
    ax2b.plot(pwms, w_new, color="#d62728", lw=2.1, label="Elec Power Steel [W]")
    ax2b.plot(pwms, dba, color="#2ca02c", lw=2.1, ls="-.", label="Est. Acoustic Noise [dBA]")
    ax2b.axhline(80.0, color="#d62728", ls=":", lw=0.9, alpha=0.6)
    ax2b.set_ylabel("Electrical Power [W] / Noise [dBA]", color="#d62728", fontsize=10.2)
    ax2b.set_ylim(0, 102)

    h1, lb1 = ax2.get_legend_handles_labels()
    h2, lb2 = ax2b.get_legend_handles_labels()
    ax2.legend(h1 + h2, lb1 + lb2, loc="upper left", fontsize=6.9, ncol=2, framealpha=0.93)
    ax2.set_title(f"{primary_fan_key} Flow, Power & Noise vs PWM (Dual Avoid Bands)", fontsize=10.5, fontweight="bold", pad=8)

    fig.tight_layout(pad=1.6)
    fig.savefig(out_dir / f"sim1_speed_curves{chart_suffix}.png", dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Sim 1 (v5.2): 1D Resistance Network & Multi-Fan P-Q Analysis")
    parser.add_argument("--params", type=Path, default=Path("config/params.json"))
    parser.add_argument("--cfd-json", type=Path, default=None, help="Optional sim2_results.json for CFD calibration")
    parser.add_argument("--primary-fan", type=str, default=None, help="Primary fan key (default: auto from params.json)")
    parser.add_argument("--eta-inst", type=float, default=0.80, help="Assumed conservative installation factor (default 0.80)")
    parser.add_argument("--eta-17569", type=float, default=0.84, help="Fair higher-clearance assumed eta_inst for Ø175/176 fans")
    parser.add_argument("--use-params-pwms", action="store_true", help="Use locked firmware_speeds_pwm_pct from params.json")
    parser.add_argument("--pwms", type=str, default=None, help="Explicit comma-separated sleep,low,mid,high,boost PWM pcts")
    parser.add_argument(
        "--procurement-gate-pa",
        type=float,
        default=295.0,
        help="P0-4 bare fan static pressure procurement gate @ 500 m3/h (v5.2 default 295 Pa: cal 291.2 & prior 294.2 <= 295 Pa)",
    )
    parser.add_argument(
        "--gate-margin",
        type=float,
        default=1.03,
        help="Hard anti-regression margin: procurement_gate_pa >= P_req_bare * gate_margin",
    )
    parser.add_argument(
        "--curve-derate",
        type=float,
        default=0.88,
        help="Conservative vendor P-Q over-rating multiplier for honest stress test (default 0.88 = -12%%)",
    )
    parser.add_argument(
        "--no-charts",
        action="store_true",
        help="Skip generating PNG charts (useful for batch/gate checks without touching sim/charts/)",
    )
    parser.add_argument(
        "--write-prior-charts",
        action="store_true",
        help="In prior mode (without --cfd-json), export charts with _prior suffix instead of skipping",
    )
    parser.add_argument("--out-dir", type=Path, default=Path("sim"))
    args = parser.parse_args()

    params = json.loads(args.params.read_text(encoding="utf-8"))
    params_sha = sha256_file(args.params)
    schema_ver = str(params.get("schema_version", "5.2.0"))
    safe_rpm_cap = float(params.get("fan", {}).get("safe_rpm_cap", 3350.0))
    k_steel = float(params["nozzle"].get("intake_guard_k_steel_mesh", 0.30))
    k_petg_backup = float(params["nozzle"].get("intake_guard_k_petg_backup", 0.85))
    k_grille_params = float(params["simulation_feedback"]["k_grille"])
    boost_pwm_cfg = int(params.get("firmware_speeds_pwm_pct", {}).get("boost", 85))

    is_calibrated = bool(args.cfd_json and args.cfd_json.exists())
    active_mode = "calibrated" if is_calibrated else "prior"

    # Base conservative CFD grille total loss (v3 p=8.0 mm: 29.83 Pa / 7.63 Pa = 3.9096)
    # plus v5.2 7.0 mm pitch & 2.0 mm spoke TE increment ΔK_grille = max(0, K_grille_params - 1.4915)
    k_grille_v3_axial = 1.4915
    q_grille_v3_pa = 7.63
    dp_pt_grille_v3_pa = 29.83
    k_grille_total_cfd_v3 = dp_pt_grille_v3_pa / q_grille_v3_pa
    overrides = {"eta_inst": args.eta_inst}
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
        if cfd.get("params_sha256") == params_sha:
            overrides = {
                "K_hole": fb_cfd.get("K_hole", 0.11),
                "K_nozzle_delta": fb_cfd.get("K_nozzle_delta", 0.0),
                "K_turn_vane": fb_cfd.get("K_turn_vane"),
                "K_exp": fb_cfd.get("K_exp"),
                "K_grille": fb_cfd.get("K_grille"),
                "eta_inst": args.eta_inst,
            }
        else:
            # Historical v3 sim2_results.json: apply CFD bellmouth calibration (K_nozzle_delta=0.00)
            # while honoring v5.2.0 config/params.json single-source K_grille=1.72, K_turn_vane, K_exp!
            overrides = {
                "K_hole": fb_cfd.get("K_hole", 0.11),
                "K_nozzle_delta": fb_cfd.get("K_nozzle_delta", 0.0),
                "eta_inst": args.eta_inst,
            }
        mode_tag = (
            f"v5.2 Pixel-Calibrated CFD-Calibrated (K_nozzle_delta={float(overrides['K_nozzle_delta']):.2f}, "
            f"K_grille={k_grille_params:.2f}, Steel K={k_steel:.2f} @ d128, eta={args.eta_inst:.2f} assumed)"
        )
    else:
        mode_tag = (
            f"v5.2 Prior (K_nozzle_delta=0.03, K_grille={k_grille_params:.2f}, "
            f"Steel K={k_steel:.2f} @ d128, eta={args.eta_inst:.2f} assumed)"
        )

    dk_grille_v52 = max(0.0, k_grille_params - k_grille_v3_axial)
    k_grille_total_cfd = k_grille_total_cfd_v3 + dk_grille_v52
    dp_pt_grille_cfd_pa = dp_pt_grille_v3_pa + dk_grille_v52 * q_grille_v3_pa

    net = ResistanceNetwork(params, overrides=overrides)
    net_cal_ref = ResistanceNetwork(params, overrides={**overrides, "K_nozzle_delta": 0.00})
    net_prior_ref = ResistanceNetwork(params, overrides={**overrides, "K_nozzle_delta": 0.03})
    net_petg = ResistanceNetwork(params, overrides={**overrides, "K_intake_guard": k_petg_backup})
    net_cons_steel = ResistanceNetwork(params, overrides={**overrides, "K_grille": k_grille_total_cfd})
    net_cons_petg = ResistanceNetwork(
        params, overrides={**overrides, "K_intake_guard": k_petg_backup, "K_grille": k_grille_total_cfd}
    )

    catalog = build_fan_catalog()
    fans = {k: FanModel(v) for k, v in catalog.items()}

    if args.primary_fan:
        primary_fan = args.primary_fan
    else:
        p_model = str(params.get("fan", {}).get("model", "19069"))
        primary_fan = "FLH175P_A2" if "FLH175" in p_model.upper() else ("19069" if "190" in p_model else "17569")

    evals = {
        k: evaluate_fan_criteria(
            k, f, net,
            eta_override=(args.eta_17569 if k == "17569" else args.eta_inst),
            procurement_gate_pa=args.procurement_gate_pa,
            safe_cap_pwm_pct=boost_pwm_cfg,
        )
        for k, f in fans.items()
    }
    eval_flh175_fair_eta = evaluate_fan_criteria(
        "FLH175P_A2", fans["FLH175P_A2"], net,
        eta_override=args.eta_17569,
        procurement_gate_pa=args.procurement_gate_pa,
        safe_cap_pwm_pct=boost_pwm_cfg,
    )
    eval_17569_same_eta = evaluate_fan_criteria(
        "17569", fans["17569"], net,
        eta_override=args.eta_inst,
        procurement_gate_pa=args.procurement_gate_pa,
        safe_cap_pwm_pct=boost_pwm_cfg,
    )

    q175_75 = evals["17569"]["op_75_new"]["q_m3h"]
    q175_100 = evals["17569"]["op_100_new"]["q_m3h"]
    reversal_17569 = bool(q175_75 >= 480.0)

    boost_s_ref = boost_pwm_cfg / 100.0
    stress_matrix_primary = []
    for eta in (0.75, 0.80, 0.84, 0.85):
        for fm in (1.0, 1.5, 2.0):
            op80 = solve_operating_point(fans[primary_fan], net, 0.80, fm, eta)
            op_cap = solve_operating_point(fans[primary_fan], net, boost_s_ref, fm, eta)
            op100 = solve_operating_point(fans[primary_fan], net, 1.00, fm, eta)
            op100_cons = solve_operating_point(fans[primary_fan], net_cons_steel, 1.00, fm, eta, args.curve_derate)
            s480 = solve_speed_for_target_flow(fans[primary_fan], net, 480.0, fm, eta)
            op480 = solve_operating_point(fans[primary_fan], net, s480, fm, eta) if s480 is not None else None
            stress_matrix_primary.append({
                "eta_inst_assumed": eta,
                "filter_mult": fm,
                "safe_cap_pwm_pct": boost_pwm_cfg,
                "q_80_m3h": op80["q_m3h"],
                "q_safe_cap_m3h": op_cap["q_m3h"],
                "p_safe_cap_pa": op_cap["p_pa"],
                "w_safe_cap_w": op_cap["p_elec_w"],
                "q_100_m3h": op100["q_m3h"],
                "p_100_pa": op100["p_pa"],
                "w_100_w": op100["p_elec_w"],
                "q_100_conservative_floor_m3h": op100_cons["q_m3h"],
                "s_for_480_pct": round(s480 * 100.0, 1) if s480 is not None else None,
                "w_at_480_w": op480["p_elec_w"] if op480 is not None else None,
                "pass_100_ge_530_if_new": bool(op100["q_m3h"] >= 530.0) if fm == 1.0 else None,
                "pass_100_ge_380_if_eol": bool(op100["q_m3h"] >= 380.0) if fm == 2.0 else None,
            })

    # R2-P0 Anti-Regression Hard Assertion (always active for both calibrated & prior modes)
    dp_500_x15 = net.total_pa(500.0, f_mult=1.5)
    p0_4_req_bare_pa = dp_500_x15 / args.eta_inst
    p0_4_gate_min_required = p0_4_req_bare_pa * args.gate_margin
    if args.procurement_gate_pa < p0_4_gate_min_required:
        raise AssertionError(
            f"[R2-P0 ANTI-REGRESSION FAIL ({active_mode})] procurement_gate_pa ({args.procurement_gate_pa:.1f} Pa) < "
            f"P_req_bare ({p0_4_req_bare_pa:.1f} Pa) * {args.gate_margin:.2f} = {p0_4_gate_min_required:.1f} Pa! "
            f"Reduce duct/grille loss or raise --procurement-gate-pa."
        )

    dp_500_x15_cal = net_cal_ref.total_pa(500.0, f_mult=1.5)
    p_req_bare_cal = dp_500_x15_cal / args.eta_inst
    gate_min_cal = p_req_bare_cal * args.gate_margin
    dp_500_x15_prior = net_prior_ref.total_pa(500.0, f_mult=1.5)
    p_req_bare_prior = dp_500_x15_prior / args.eta_inst
    gate_min_prior = p_req_bare_prior * args.gate_margin
    dp_500_x15_petg = net_petg.total_pa(500.0, f_mult=1.5)
    p0_4_summary = {
        "active_mode": active_mode,
        "active_K_nozzle_delta": round(net.K_nozzle_delta, 4),
        "target_flow_m3h": 500.0,
        "assumed_eta_inst": args.eta_inst,
        "filter_mult_midlife": 1.5,
        "system_dp_500_x1p5_pa": round(dp_500_x15, 1),
        "system_dp_500_x1p5_calibrated_knoz0p00_pa": round(dp_500_x15_cal, 1),
        "system_dp_500_x1p5_prior_knoz0p03_pa": round(dp_500_x15_prior, 1),
        "system_dp_500_x1p5_petg_backup_pa": round(dp_500_x15_petg, 1),
        "min_bare_fan_static_pa_exact": round(p0_4_req_bare_pa, 1),
        "min_bare_fan_static_pa_calibrated_knoz0p00": round(p_req_bare_cal, 1),
        "min_gate_with_margin_calibrated_knoz0p00_pa": round(gate_min_cal, 1),
        "min_bare_fan_static_pa_prior_knoz0p03": round(p_req_bare_prior, 1),
        "min_gate_with_margin_prior_knoz0p03_pa": round(gate_min_prior, 1),
        "min_bare_fan_static_pa_petg_backup": round(dp_500_x15_petg / args.eta_inst, 1),
        "hard_assertion_margin": args.gate_margin,
        "min_gate_with_margin_pa": round(p0_4_gate_min_required, 1),
        "procurement_gate_pa": round(args.procurement_gate_pa, 1),
        "procurement_gate_self_consistent_pass": bool(args.procurement_gate_pa >= p0_4_gate_min_required),
        "procurement_gate_calibrated_knoz0p00_pass": bool(args.procurement_gate_pa >= gate_min_cal),
        "procurement_gate_prior_knoz0p03_pass": bool(args.procurement_gate_pa >= gate_min_prior),
        "procurement_spec_gate": (
            f">= {args.procurement_gate_pa:.0f} Pa @ 500 m3/h and <= 80 W "
            f"[active={active_mode}, K_noz={net.K_nozzle_delta:.2f}: {p0_4_req_bare_pa:.1f}x{args.gate_margin:.2f}={p0_4_gate_min_required:.1f} Pa] "
            f"(v5.2 inner_r=119 + K_grille={net.K_grille:.2f} + Idelchik 8-6 steel mesh K={k_steel:.2f} @ d128; "
            f"cal K_noz=0.00 x{args.gate_margin:.2f}={gate_min_cal:.1f}, "
            f"prior K_noz=0.03 x{args.gate_margin:.2f}={gate_min_prior:.1f} <= {args.procurement_gate_pa:.0f} Pa)"
        ),
        "FLH175P_A2_real_at_500_pa": evals["FLH175P_A2"]["p0_4_procurement_gate"]["bare_p_at_500_pa"],
        "FLH175P_A2_real_at_500_w": evals["FLH175P_A2"]["p0_4_procurement_gate"]["bare_w_at_500_w"],
        "FLH175P_A2_passes_procurement_gate": evals["FLH175P_A2"]["p0_4_procurement_gate"]["pass"],
        "19069_typical_at_500_pa": evals["19069"]["p0_4_procurement_gate"]["bare_p_at_500_pa"],
        "19069_typical_at_500_w": evals["19069"]["p0_4_procurement_gate"]["bare_w_at_500_w"],
        "19069_typical_passes_procurement_gate": evals["19069"]["p0_4_procurement_gate"]["pass"],
        "17569_typical_at_500_pa": evals["17569"]["p0_4_procurement_gate"]["bare_p_at_500_pa"],
        "17569_typical_passes_procurement_gate": evals["17569"]["p0_4_procurement_gate"]["pass"],
    }

    quiet_daily_ref = {
        f"pwm_{p}": solve_operating_point(fans[primary_fan], net, p / 100.0, 1.0, args.eta_inst)
        for p in (28, 48, 55, 62)
    }

    sub_600rpm_quiet_ref = {
        f"pwm_{p}": {
            "pwm_pct": p,
            "new_filter": solve_operating_point(fans[primary_fan], net, p / 100.0, 1.0, args.eta_inst),
            "eol_x2_filter": solve_operating_point(fans[primary_fan], net, p / 100.0, 2.0, args.eta_inst),
        }
        for p in (13, 14, 15)
    }

    clog_power_diag = {}
    for pwm in (30, 50, 70, 85, 90):
        op_n = solve_operating_point(fans[primary_fan], net, pwm / 100.0, 1.0)
        op_e = solve_operating_point(fans[primary_fan], net, pwm / 100.0, 2.0)
        delta_pct = (op_e["p_elec_w"] - op_n["p_elec_w"]) / max(op_n["p_elec_w"], 1e-6) * 100.0
        clog_power_diag[f"pwm_{pwm}"] = {
            "w_new": op_n["p_elec_w"],
            "w_eol_x2": op_e["p_elec_w"],
            "power_delta_pct": round(delta_pct, 2),
            "q_new": op_n["q_m3h"],
            "q_eol_x2": op_e["q_m3h"],
        }

    selected_fan = primary_fan
    fixed_pwms = None
    if args.pwms:
        vals = [int(x.strip()) for x in args.pwms.split(",")]
        fixed_pwms = dict(zip(("sleep", "low", "mid", "high", "boost"), vals))
    elif args.use_params_pwms:
        fixed_pwms = params.get("firmware_speeds_pwm_pct")
    speed_table = build_5_speed_table(fans[selected_fan], net, fixed_pwms=fixed_pwms, safe_rpm_cap=safe_rpm_cap)
    avoid_b1 = tuple(params.get("simulation_feedback", {}).get("resonance_avoid_rpm", [600, 960]))
    avoid_b2 = tuple(params.get("simulation_feedback", {}).get("resonance_avoid2_rpm", [1200, 1760]))
    speed_table["detuning_note"] = (
        f"v5.2 locked breakpoints for {selected_fan} ({int(fans[selected_fan].spec['rpm_rated'])} RPM): "
        f"sleep=28% (1092 rpm, clean corridor between Band 1 {list(avoid_b1)} and Band 2 {list(avoid_b2)}), "
        f"low=48% (1872 rpm, clears Band 2 upper edge 1760 rpm by +112 rpm), "
        f"mid=62% (2418 rpm), high=76% (2964 rpm), boost=85% (3315 rpm <= {int(safe_rpm_cap)} rpm cap, zero false cap alarm); "
        f"100% (3900 rpm) unlocked ONLY after bench phyphox tap test WITH P05a/P05b+modules installed confirms P04 f1 >= 162.5 Hz."
    )

    guard_comp, cons_stress = build_guard_and_conservative_comparisons(
        fans[selected_fan],
        net,
        net_petg,
        net_cons_steel,
        net_cons_petg,
        speed_table,
        args.eta_inst,
        curve_derate=args.curve_derate,
        k_grille_total_cfd=k_grille_total_cfd,
        dp_pt_grille_cfd_pa=dp_pt_grille_cfd_pa,
    )
    cons_stress["v3_dp_pt_grille_cfd_pa"] = round(dp_pt_grille_v3_pa, 2)
    cons_stress["v5_2_grille_delta_k_added"] = round(dk_grille_v52, 4)

    charts_written = []
    if args.no_charts:
        charts_status = "skipped (--no-charts)"
    elif is_calibrated:
        plot_charts(
            fans, net, net_petg, net_cons_steel, evals, speed_table, args.out_dir / "charts",
            primary_fan_key=selected_fan,
            avoid_band1=(float(avoid_b1[0]), float(avoid_b1[1])),
            avoid_band2=(float(avoid_b2[0]), float(avoid_b2[1])),
            procurement_gate_pa=args.procurement_gate_pa,
            safe_rpm_cap=safe_rpm_cap,
            curve_derate=args.curve_derate,
            dp_pt_grille_cfd_pa=dp_pt_grille_cfd_pa,
            chart_suffix="",
        )
        charts_written = [
            str(args.out_dir / "charts" / "sim1_pq_operating_points.png"),
            str(args.out_dir / "charts" / "sim1_speed_curves.png"),
        ]
        charts_status = "written (calibrated primary charts)"
    elif args.write_prior_charts:
        plot_charts(
            fans, net, net_petg, net_cons_steel, evals, speed_table, args.out_dir / "charts",
            primary_fan_key=selected_fan,
            avoid_band1=(float(avoid_b1[0]), float(avoid_b1[1])),
            avoid_band2=(float(avoid_b2[0]), float(avoid_b2[1])),
            procurement_gate_pa=args.procurement_gate_pa,
            safe_rpm_cap=safe_rpm_cap,
            curve_derate=args.curve_derate,
            dp_pt_grille_cfd_pa=dp_pt_grille_cfd_pa,
            chart_suffix="_prior",
        )
        charts_written = [
            str(args.out_dir / "charts" / "sim1_pq_operating_points_prior.png"),
            str(args.out_dir / "charts" / "sim1_speed_curves_prior.png"),
        ]
        charts_status = "written (_prior suffix, calibrated main charts preserved)"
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
            "K_intake_guard_mode": "steel_mesh_130mm_5mm_0p5mmwire_idelchik_8_6",
            "K_intake_guard_petg_backup": round(k_petg_backup, 4),
            "guard_ref_diameter_mm": net.d_hole_mm,
            "K_nozzle_delta": round(net.K_nozzle_delta, 4),
            "K_nozzle_delta_note": "0.00 in CFD-calibrated mode (sim2 OpenFOAM 2a showed printed 45-deg bellmouth equals OEM inlet loss); 0.03 in prior mode.",
            "K_turn_vane": round(net.K_turn_vane, 4),
            "K_exp": round(net.K_exp, 4),
            "K_grille": round(net.K_grille, 4),
            "K_grille_note": params["simulation_feedback"].get("k_grille_v5_2_note", ""),
            "K_grille_total_cfd_conservative": round(k_grille_total_cfd, 4),
            "eta_inst": round(net.eta_inst, 4),
            "areas_m2": {
                "A_hole": round(net.A_hole, 6),
                "A_guard_ref_d128": round(net.A_guard, 6),
                "A_nozzle_in_d134": round(net.A_nozzle_in, 6),
                "A_noz": round(net.A_noz, 6),
                "A_ann": round(net.A_ann, 6),
                "A_grille": round(net.A_grille, 6),
            },
        },
        "eta_inst_disclaimer": (
            "eta_inst (primary assumed 0.80 conservative, fair 0.84 for Ø176 FLH175P-A2 with D_c/D2=1.352 @ inner_r=119) "
            "is an ASSUMED engineering installation derating factor, NOT computed by 3D rotating impeller CFD."
        ),
        "pwm_placeholder_disclaimer": (
            "All 5-speed PWM breakpoints (28/48/62/76/85%) are pre-bench values locked for v5.2 dual tower avoidance bands "
            "([600,960] & [1200,1760] RPM) and <=3350 RPM P04 modal safety; fine-tune after bench FG sweep + phyphox test."
        ),
        "fan_curve_disclaimer": (
            "FLH175P_A2 uses the pixel-calibrated P-Q curve from bom/taobao_shots/fan_chuangze_flh175_a2_spec.png "
            "(24V/3.0A/72W/3900RPM, Q_max=689 m3/h, P_max=639 Pa, 299.1 Pa @500 m3/h, 74 dBA). "
            "NOTE: Same datasheet 3900 vs 4480 RPM tables exhibit a -12.6% affinity-law head deficit at 4480 RPM "
            "(744 vs 851.1 Pa; equivalently 3900 RPM 645 Pa is +14.4% higher than 563.8 Pa scaled down from 4480 RPM); "
            "request verified bench report from vendor before ordering."
        ),
        "honest_audit_disclaimers": {
            "sim2_sim3_p04_pending_bench_rerun": (
                "Whole-tower 3xM6 modal analysis HAS been updated for real STL head mass via sim/sim3_tower_v5_beam_fem.py. "
                "OpenFOAM CFD (sim2) and P04/P03 3D solid modal FEM (sim3, including P04 loaded with P05a/P05b+modules and "
                "P03 inner vane ring torsion) await physical sample measurement of blade exit angle beta2, blade count, "
                "and actual fan mass before final rerun."
            ),
            "clog_power_method_insensitive": (
                f"For FLH175P-A2, electrical power change from new (x1.0) to EOL (x2.0) across 50%-90% PWM is only "
                f"{clog_power_diag['pwm_50']['power_delta_pct']:+.2f}% to {clog_power_diag['pwm_90']['power_delta_pct']:+.2f}% "
                f"(non-monotonic and smaller than thermal/voltage drift); power-drop clog detection "
                f"is insensitive and must not be relied on alone."
            ),
            "vendor_affinity_law_anomaly": (
                "Chuangze spec sheet lists 3900RPM/645Pa vs 4480RPM/744Pa (affinity scaling from 3900 predicts 851.1 Pa -> "
                "-12.6% deficit at 4480; equivalently 3900 RPM 645 Pa is +14.4% above 563.8 Pa scaled down from 4480 RPM) "
                "and BEP bare static efficiency reaches 62.3% (411 m3/h, 386.6 Pa, 70.8 W). Confirm real 3900RPM bench test "
                f"report with seller prior to purchase; see conservative_derated_stress_test (-12% curve + {dp_pt_grille_cfd_pa:.2f} Pa grille loss) "
                "for honest lower bound."
            ),
            "v5_2_procurement_gate_note": (
                f"[active={active_mode}, K_noz={net.K_nozzle_delta:.2f}] With v5.2 4mm wall (inner_r=119mm), "
                f"7.0mm grille pitch + 2.0mm spoke TE (K_grille={net.K_grille:.2f}), and Idelchik 8-6 steel mesh K={k_steel:.2f} @ Ø128 jet: "
                f"calibrated (K_noz=0.00) 500x1.5 req is {p_req_bare_cal:.1f} Pa (x{args.gate_margin:.2f}={gate_min_cal:.1f} Pa) and "
                f"prior (K_noz=0.03) req is {p_req_bare_prior:.1f} Pa (x{args.gate_margin:.2f}={gate_min_prior:.1f} Pa); "
                f"both strictly pass locked gate {args.procurement_gate_pa:.0f} Pa (FLH175P-A2 299.1 Pa PASS)."
            ),
        },
        "p0_4_procurement_gate_verification": p0_4_summary,
        "fan_evaluations": evals,
        "FLH175P_A2_fair_eta0p84": eval_flh175_fair_eta,
        "17569_same_eta_reference": eval_17569_same_eta,
        "intake_guard_comparison": guard_comp,
        "conservative_derated_stress_test": cons_stress,
        "quiet_daily_main_mode_options": quiet_daily_ref,
        "sub_600rpm_quiet_feasibility": sub_600rpm_quiet_ref,
        "reversal_17569_check": {
            "condition": "Generic 2800RPM 17569 achieves Q >= 480 m3/h at <=75% speed",
            "17569_eta_inst_fair": args.eta_17569,
            "17569_q_at_75pct_m3h": q175_75,
            "17569_q_at_100pct_m3h": q175_100,
            "triggered": reversal_17569,
            "selected_fan_model": selected_fan,
        },
        "firmware_5_speed_table": speed_table,
        "clog_power_diagnostics_primary": clog_power_diag,
        "stress_test_matrix_primary": stress_matrix_primary,
        "sensitivity_sweep_primary": stress_matrix_primary,
    }

    out_json = args.out_dir / ("sim1_results_calibrated.json" if is_calibrated else "sim1_results_prior.json")
    out_json.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"[Sim1 {mode_tag}] Selected fan: {selected_fan}")
    print(f"  params.json SHA-256: {params_sha}")
    print(f"  Charts: {charts_status}")
    print(
        f"  P0-4 Gate PASS [active={active_mode}, K_noz={net.K_nozzle_delta:.2f}]: "
        f"{args.procurement_gate_pa:.1f} Pa >= active P_req_bare({p0_4_req_bare_pa:.1f}) * "
        f"{args.gate_margin:.2f} = {p0_4_gate_min_required:.1f} Pa "
        f"(cal K_noz=0.00: {p_req_bare_cal:.1f}*{args.gate_margin:.2f}={gate_min_cal:.1f} Pa | "
        f"prior K_noz=0.03: {p_req_bare_prior:.1f}*{args.gate_margin:.2f}={gate_min_prior:.1f} Pa | "
        f"FLH175P_A2 bare @500 = {p0_4_summary['FLH175P_A2_real_at_500_pa']} Pa)"
    )
    for k, ev in evals.items():
        print(
            f"  {k:10s}: {boost_pwm_cfg}%={ev['op_safe_cap_new']['q_m3h']:6.1f} | "
            f"100%={ev['op_100_new']['q_m3h']:6.1f} | "
            f"EOLx2={ev['op_100_eol_x2']['q_m3h']:6.1f} m3/h | "
            f"P500_bare={ev['p0_4_procurement_gate']['bare_p_at_500_pa']:5.1f}Pa | "
            f"GATE={ev['p0_4_procurement_gate']['pass']}"
        )
    print(
        f"  Guard delta @{boost_pwm_cfg}%/100% (PETG K={k_petg_backup:.2f} vs Steel K={k_steel:.2f}): "
        f"{guard_comp['by_mode']['boost']['delta_petg_minus_steel']['dq_new_m3h']:+.1f} / "
        f"{guard_comp['by_mode']['unlocked_100']['delta_petg_minus_steel']['dq_new_m3h']:+.1f} m3/h"
    )
    print(
        f"  Conservative floor ({dp_pt_grille_cfd_pa:.1f}Pa grille + -12% curve, Steel): "
        f"{boost_pwm_cfg}%={cons_stress['by_mode']['boost']['steel_mesh_conservative_floor']['q_new_m3h']:.1f} | "
        f"100%={cons_stress['by_mode']['unlocked_100']['steel_mesh_conservative_floor']['q_new_m3h']:.1f} | "
        f"100% EOL={cons_stress['by_mode']['unlocked_100']['steel_mesh_conservative_floor']['q_eol_x2_m3h']:.1f} m3/h"
    )
    print("  5-speed PWM:", speed_table["pwm_pct"])
    print(f"  Saved: {out_json}")


if __name__ == "__main__":
    main()
