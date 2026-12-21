#!/usr/bin/env python3
"""
Synchronize 5-speed PWM duties, fan specs, resonance avoidance band, and
config/params.json SHA-256 into firmware/purifier.yaml (strictly read-only on config/params.json).

Usage:
  python3 firmware/sync_params.py           # sync in-place
  python3 firmware/sync_params.py --check   # verify synced (exit 1 on drift)
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PARAMS_PATH = ROOT / "config" / "params.json"
YAML_PATH = ROOT / "firmware" / "purifier.yaml"

BEGIN_MARKER = "# === PARAMS_SYNC_BEGIN ==="
END_MARKER = "# === PARAMS_SYNC_END ==="


def compute_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _extract_rpm_pair(params: dict, field_name: str) -> tuple[int, int]:
    """Read an optional [min, max] RPM band from simulation_feedback or firmware_resonance_avoid."""
    for section_key in ("simulation_feedback", "firmware_resonance_avoid"):
        sec = params.get(section_key)
        if not isinstance(sec, dict):
            continue
        band = sec.get(field_name)
        if isinstance(band, list) and len(band) == 2:
            return int(round(float(band[0]))), int(round(float(band[1])))
        if isinstance(band, dict) and "min" in band and "max" in band:
            return int(round(float(band["min"]))), int(round(float(band["max"])))
    return 0, 0


def extract_avoid_rpm(params: dict) -> tuple[int, int]:
    """Read primary whole-machine resonance avoidance RPM band (Band 1)."""
    return _extract_rpm_pair(params, "resonance_avoid_rpm")


def extract_avoid2_rpm(params: dict) -> tuple[int, int]:
    """Read secondary whole-machine T4 filter-seated rocking RPM band (Band 2)."""
    return _extract_rpm_pair(params, "resonance_avoid2_rpm")


def _format_float_literal(val: float) -> str:
    """Format a float so C++ `${var}f` is always a valid floating-point literal (e.g. 3.6, 4.0)."""
    r2 = round(float(val), 2)
    if round(r2, 1) == r2:
        return f"{r2:.1f}"
    return f"{r2:.2f}"


def render_sync_block(params: dict, sha256_hex: str) -> str:
    speeds = params["firmware_speeds_pwm_pct"]
    fan = params["fan"]
    ppr = int(fan.get("pulses_per_rev", 2))
    rpm_mult = round(1.0 / ppr, 6)
    pwm_freq = int(fan.get("pwm_freq_hz", 25000))
    rated_power_w = float(fan.get("rated_power_w", 72.0))
    rated_rpm = float(fan.get("rated_rpm", 3900.0))
    safe_rpm_cap = int(round(float(fan.get("safe_rpm_cap", rated_rpm))))
    fan_model = str(params.get("simulation_feedback", {}).get("selected_fan_model") or fan.get("model", "FLH175P-DC24V-A2"))
    if "overcurrent_a" in fan:
        overcurrent_a = float(fan["overcurrent_a"])
    else:
        overcurrent_a = max(3.6, (rated_power_w / 24.0) * 1.20)
    overcurrent_str = _format_float_literal(overcurrent_a)
    avoid_min, avoid_max = extract_avoid_rpm(params)
    avoid2_min, avoid2_max = extract_avoid2_rpm(params)

    lines = [
        BEGIN_MARKER,
        f"  # Auto-synced from config/params.json by firmware/sync_params.py (DO NOT EDIT MANUALLY)",
        f'  params_sha256: "{sha256_hex}"',
        f'  selected_fan_model: "{fan_model}"',
        f'  pwm_sleep_min: "17"',
        f'  pwm_sleep: "{int(speeds["sleep"])}"',
        f'  pwm_low: "{int(speeds["low"])}"',
        f'  pwm_mid: "{int(speeds["mid"])}"',
        f'  pwm_high: "{int(speeds["high"])}"',
        f'  pwm_boost: "{int(speeds["boost"])}"',
        f'  pwm_freq_hz: "{pwm_freq}"',
        f'  fan_pulses_per_rev: "{ppr}"',
        f'  fan_rpm_multiplier: "{rpm_mult}"',
        f'  fan_rated_rpm: "{int(round(rated_rpm))}"',
        f'  fan_max_safe_rpm: "{safe_rpm_cap}"',
        f'  fan_overcurrent_a: "{overcurrent_str}"',
        f'  # Whole-machine 3xM6 tower dual resonance avoidance bands (Band 1 + Band 2)',
        f'  avoid_rpm_min: "{avoid_min}"',
        f'  avoid_rpm_max: "{avoid_max}"',
        f'  avoid2_rpm_min: "{avoid2_min}"',
        f'  avoid2_rpm_max: "{avoid2_max}"',
        f"  {END_MARKER}",
    ]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Sync config/params.json into firmware/purifier.yaml")
    parser.add_argument("--params", type=Path, default=PARAMS_PATH)
    parser.add_argument("--yaml", type=Path, default=YAML_PATH)
    parser.add_argument("--apply", action="store_true", help="Explicitly sync in-place (default behavior)")
    parser.add_argument("--check", action="store_true", help="Exit 1 if firmware/purifier.yaml is out of sync")
    args = parser.parse_args()

    params = json.loads(args.params.read_text(encoding="utf-8"))
    sha256_hex = compute_sha256(args.params)
    new_block = render_sync_block(params, sha256_hex)

    yaml_text = args.yaml.read_text(encoding="utf-8")
    pattern = re.compile(
        rf"{re.escape(BEGIN_MARKER)}.*?{re.escape(END_MARKER)}",
        re.DOTALL,
    )
    if not pattern.search(yaml_text):
        print(f"ERROR: Sync markers not found in {args.yaml}", file=sys.stderr)
        return 2

    updated_text = pattern.sub(new_block, yaml_text, count=1)

    if args.check:
        if updated_text != yaml_text:
            print(f"DRIFT DETECTED: {args.yaml} does not match {args.params} (sha256={sha256_hex[:12]}...)", file=sys.stderr)
            return 1
        print(f"OK: {args.yaml} is in sync with {args.params} (sha256={sha256_hex})")
        return 0

    args.yaml.write_text(updated_text, encoding="utf-8")
    print(f"Synced {args.yaml} from {args.params}")
    print(f"  params_sha256: {sha256_hex}")
    print(f"  speeds_pwm_pct: {params['firmware_speeds_pwm_pct']}")
    print(f"  avoid_rpm_band1: {extract_avoid_rpm(params)}")
    print(f"  avoid_rpm_band2: {extract_avoid2_rpm(params)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
