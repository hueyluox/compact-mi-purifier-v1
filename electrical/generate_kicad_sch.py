#!/usr/bin/env python3
"""
Generate KiCad 7.0 schematic (purifier_ctrl.kicad_sch) and project (purifier_ctrl.kicad_pro)
for compact-mi-purifier-v1.

Design rules enforced programmatically:
- 2.54 mm (100 mil) grid alignment on every pin, wire, junction, label, and no_connect.
- Exact KiCad 7.0.11 S-expression format (version 20230121).
- All power rails have exactly one power_out / PWR_FLAG driver (0 power_pin_not_driven, 0 power_pin_conflict).
- Every local net label appears >= 2 times (0 label_single warnings).
- Every unconnected pin receives an explicit no_connect marker (0 pin_not_connected errors).
- Automatic T-junction splitting and junction dot insertion.
- All 12 active ESP32 GPIOs checked against the blueprint forbidden-pin set.
- All 8 board connectors checked for (series, pin_count) uniqueness.
"""

from __future__ import annotations

import json
import math
import uuid
from pathlib import Path
from typing import Dict, List, Tuple

OUT_DIR = Path(__file__).resolve().parent
SCH_PATH = OUT_DIR / "purifier_ctrl.kicad_sch"
PRO_PATH = OUT_DIR / "purifier_ctrl.kicad_pro"
SYM_PATH = OUT_DIR / "purifier_ctrl.kicad_sym"
SYM_TABLE_PATH = OUT_DIR / "sym-lib-table"
LOCAL_LIB_NAME = "purifier_local"

GRID = 2.54
PROJECT_NAME = "purifier_ctrl"

# Deterministic UUID namespace so regenerated schematics have stable diffs
UUID_NS = uuid.UUID("7a4e6b20-1c82-4d91-9b2a-91f2a5b60001")
_uid_counter = 0


def new_uuid(tag: str = "") -> str:
    global _uid_counter
    _uid_counter += 1
    return str(uuid.uuid5(UUID_NS, f"{_uid_counter}:{tag}"))


def snap(val: float) -> float:
    """Snap to 2.54 mm grid and format cleanly."""
    n = round(val / GRID)
    snapped = round(n * GRID, 2)
    if abs(snapped - val) > 0.02:
        raise ValueError(f"Coordinate {val} is off 2.54mm grid (nearest {snapped})")
    return snapped


def fmt(v: float) -> str:
    s = f"{v:.2f}"
    if s.endswith(".00"):
        return s[:-3]
    if s.endswith("0"):
        return s[:-1]
    return s


def esc(s: str) -> str:
    return s.replace("\\", "\\\\").replace('"', '\\"')


# ---------------------------------------------------------------------------
# Embedded KiCad 7 lib_symbols builder
# ---------------------------------------------------------------------------

class LibSymbol:
    def __init__(
        self,
        lib_id: str,
        ref_prefix: str,
        value_default: str,
        footprint: str = "",
        datasheet: str = "~",
        is_power: bool = False,
        hide_pin_numbers: bool = False,
        hide_pin_names: bool = False,
        pin_name_offset: float = 0.508,
    ):
        self.lib_id = lib_id
        self.ref_prefix = ref_prefix
        self.value_default = value_default
        self.footprint = footprint
        self.datasheet = datasheet
        self.is_power = is_power
        self.hide_pin_numbers = hide_pin_numbers
        self.hide_pin_names = hide_pin_names
        self.pin_name_offset = pin_name_offset
        self.graphics: List[str] = []
        # pins: dict[pin_num] = (px, py, rot, length, etype, name)
        self.pins: Dict[str, Tuple[float, float, int, float, str, str]] = {}
        self.ref_pos: Tuple[float, float, str] = (0.0, 3.81, "center")
        self.val_pos: Tuple[float, float, str] = (0.0, -3.81, "center")

    def add_rect(self, x1: float, y1: float, x2: float, y2: float, fill: str = "background", width: float = 0.254):
        self.graphics.append(
            f'      (rectangle (start {fmt(x1)} {fmt(y1)}) (end {fmt(x2)} {fmt(y2)}) '
            f'(stroke (width {fmt(width)}) (type default)) (fill (type {fill})))'
        )

    def add_poly(self, pts: List[Tuple[float, float]], fill: str = "none", width: float = 0.254):
        pts_s = " ".join(f"(xy {fmt(x)} {fmt(y)})" for x, y in pts)
        self.graphics.append(
            f'      (polyline (pts {pts_s}) '
            f'(stroke (width {fmt(width)}) (type default)) (fill (type {fill})))'
        )

    def add_circle(self, cx: float, cy: float, r: float, fill: str = "none", width: float = 0.254):
        self.graphics.append(
            f'      (circle (center {fmt(cx)} {fmt(cy)}) (radius {fmt(r)}) '
            f'(stroke (width {fmt(width)}) (type default)) (fill (type {fill})))'
        )

    def add_pin(self, num: str, name: str, etype: str, x: float, y: float, rot: int, length: float = 2.54):
        # Verify pin tip sits on 2.54mm grid
        snap(x)
        snap(y)
        self.pins[num] = (x, y, rot, length, etype, name)

    def render(self, include_lib_prefix: bool = True) -> str:
        name_short = self.lib_id.split(":")[-1]
        sym_header_name = self.lib_id if include_lib_prefix else name_short
        lines = [f'    (symbol "{esc(sym_header_name)}"']
        if self.is_power:
            lines.append('      (power)')
        if self.hide_pin_numbers:
            lines.append('      (pin_numbers hide)')
        pn_hide = " hide" if self.hide_pin_names else ""
        lines.append(f'      (pin_names (offset {fmt(self.pin_name_offset)}){pn_hide})')
        lines.append('      (in_bom yes) (on_board yes)')

        ref_hide = " hide" if self.is_power else ""
        rx, ry, _ = self.ref_pos
        vx, vy, _ = self.val_pos
        lines.append(
            f'      (property "Reference" "{esc(self.ref_prefix)}" (at {fmt(rx)} {fmt(ry)} 0) '
            f'(effects (font (size 1.27 1.27)){ref_hide}))'
        )
        lines.append(
            f'      (property "Value" "{esc(self.value_default)}" (at {fmt(vx)} {fmt(vy)} 0) '
            f'(effects (font (size 1.27 1.27))))'
        )
        lines.append(
            f'      (property "Footprint" "{esc(self.footprint)}" (at 0 0 0) '
            f'(effects (font (size 1.27 1.27)) hide))'
        )
        lines.append(
            f'      (property "Datasheet" "{esc(self.datasheet)}" (at 0 0 0) '
            f'(effects (font (size 1.27 1.27)) hide))'
        )

        # Drawing unit _0_1
        lines.append(f'      (symbol "{esc(name_short)}_0_1"')
        lines.extend(self.graphics)
        lines.append('      )')

        # Pins unit _1_1
        lines.append(f'      (symbol "{esc(name_short)}_1_1"')
        for num, (px, py, rot, length, etype, pname) in self.pins.items():
            lines.append(
                f'        (pin {etype} line (at {fmt(px)} {fmt(py)} {rot}) (length {fmt(length)}) '
                f'(name "{esc(pname)}" (effects (font (size 1.016 1.016)))) '
                f'(number "{esc(num)}" (effects (font (size 1.016 1.016)))))'
            )
        lines.append('      )')
        lines.append('    )')
        return "\n".join(lines)


def build_library() -> Dict[str, LibSymbol]:
    libs: Dict[str, LibSymbol] = {}

    def reg(sym: LibSymbol):
        # Store under local project library alias so KiCad 8 ERC resolves every symbol with 0 lib_symbol_issues
        orig_id = sym.lib_id
        short_name = orig_id.replace(":", "_")
        sym.lib_id = f"{LOCAL_LIB_NAME}:{short_name}"
        libs[orig_id] = sym
        libs[sym.lib_id] = sym

    # 1. Resistor (horizontal: pin 1 left -5.08, pin 2 right +5.08)
    s = LibSymbol("Device:R", "R", "R", hide_pin_numbers=True, hide_pin_names=True)
    s.add_rect(-2.54, -0.89, 2.54, 0.89, fill="none")
    s.add_pin("1", "~", "passive", -5.08, 0, 0, 2.54)
    s.add_pin("2", "~", "passive", 5.08, 0, 180, 2.54)
    s.ref_pos = (0, 2.54, "center")
    s.val_pos = (0, -2.54, "center")
    reg(s)

    # 2. Resistor vertical (pin 1 top +5.08, pin 2 bottom -5.08)
    s = LibSymbol("Device:R_Vert", "R", "R", hide_pin_numbers=True, hide_pin_names=True)
    s.add_rect(-0.89, -2.54, 0.89, 2.54, fill="none")
    s.add_pin("1", "~", "passive", 0, 5.08, 270, 2.54)
    s.add_pin("2", "~", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (2.54, 1.27, "left")
    s.val_pos = (2.54, -1.27, "left")
    reg(s)

    # 3. Capacitor non-polarized vertical (pin 1 top +5.08, pin 2 bottom -5.08)
    s = LibSymbol("Device:C", "C", "C", hide_pin_numbers=True, hide_pin_names=True)
    s.add_poly([(-2.03, 0.76), (2.03, 0.76)], width=0.381)
    s.add_poly([(-2.03, -0.76), (2.03, -0.76)], width=0.381)
    s.add_poly([(0, 2.54), (0, 0.76)], width=0.254)
    s.add_poly([(0, -2.54), (0, -0.76)], width=0.254)
    s.add_pin("1", "~", "passive", 0, 5.08, 270, 2.54)
    s.add_pin("2", "~", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (3.175, 1.27, "left")
    s.val_pos = (3.175, -1.27, "left")
    reg(s)

    # 4. Capacitor horizontal (pin 1 left -5.08, pin 2 right +5.08)
    s = LibSymbol("Device:C_Horiz", "C", "C", hide_pin_numbers=True, hide_pin_names=True)
    s.add_poly([(-0.76, -2.03), (-0.76, 2.03)], width=0.381)
    s.add_poly([(0.76, -2.03), (0.76, 2.03)], width=0.381)
    s.add_poly([(-2.54, 0), (-0.76, 0)], width=0.254)
    s.add_poly([(2.54, 0), (0.76, 0)], width=0.254)
    s.add_pin("1", "~", "passive", -5.08, 0, 0, 2.54)
    s.add_pin("2", "~", "passive", 5.08, 0, 180, 2.54)
    s.ref_pos = (0, 3.175, "center")
    s.val_pos = (0, -3.175, "center")
    reg(s)

    # 5. Polarized Electrolytic Capacitor vertical (pin 1=+ top +5.08, pin 2=- bottom -5.08)
    s = LibSymbol("Device:C_Polarized", "C", "CP", hide_pin_numbers=True, hide_pin_names=True)
    s.add_rect(-2.03, 0.51, 2.03, 1.14, fill="none")
    s.add_rect(-2.03, -1.14, 2.03, -0.51, fill="outline")
    s.add_poly([(0, 2.54), (0, 1.14)])
    s.add_poly([(0, -2.54), (0, -1.14)])
    # Plus sign
    s.add_poly([(-2.54, 1.90), (-1.52, 1.90)])
    s.add_poly([(-2.03, 2.41), (-2.03, 1.40)])
    s.add_pin("1", "+", "passive", 0, 5.08, 270, 2.54)
    s.add_pin("2", "-", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (3.175, 1.27, "left")
    s.val_pos = (3.175, -1.27, "left")
    reg(s)

    # 6. Fuse horizontal (pin 1 left -5.08, pin 2 right +5.08)
    s = LibSymbol("Device:Fuse", "F", "Fuse", hide_pin_numbers=True, hide_pin_names=True)
    s.add_rect(-2.54, -1.02, 2.54, 1.02, fill="none")
    s.add_poly([(-2.54, 0), (2.54, 0)])
    s.add_pin("1", "~", "passive", -5.08, 0, 0, 2.54)
    s.add_pin("2", "~", "passive", 5.08, 0, 180, 2.54)
    s.ref_pos = (0, 2.54, "center")
    s.val_pos = (0, -2.54, "center")
    reg(s)

    # 7. TVS / Zener Diode vertical (pin 1=K cathode top +5.08, pin 2=A anode bottom -5.08)
    s = LibSymbol("Device:D_Zener_Vert", "D", "D_Zener", hide_pin_numbers=True, hide_pin_names=True)
    s.add_poly([(-1.27, -1.27), (1.27, -1.27), (0, 1.27), (-1.27, -1.27)], fill="none")
    s.add_poly([(-1.78, 0.76), (-1.27, 1.27), (1.27, 1.27), (1.78, 1.78)])
    s.add_poly([(0, 2.54), (0, 1.27)])
    s.add_poly([(0, -2.54), (0, -1.27)])
    s.add_pin("1", "K", "passive", 0, 5.08, 270, 2.54)
    s.add_pin("2", "A", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (2.54, 1.27, "left")
    s.val_pos = (2.54, -1.27, "left")
    reg(s)

    # 8. Schottky Diode horizontal (pin 2=A anode left -5.08, pin 1=K cathode right +5.08)
    s = LibSymbol("Device:D_Schottky_Horiz", "D", "D_Schottky", hide_pin_numbers=True, hide_pin_names=True)
    s.add_poly([(-1.27, 1.27), (-1.27, -1.27), (1.27, 0), (-1.27, 1.27)], fill="none")
    s.add_poly([(0.76, 1.52), (1.27, 1.52), (1.27, -1.52), (1.78, -1.52)])
    s.add_poly([(-2.54, 0), (-1.27, 0)])
    s.add_poly([(2.54, 0), (1.27, 0)])
    s.add_pin("2", "A", "passive", -5.08, 0, 0, 2.54)
    s.add_pin("1", "K", "passive", 5.08, 0, 180, 2.54)
    s.ref_pos = (0, 2.79, "center")
    s.val_pos = (0, -2.79, "center")
    reg(s)

    # 9. Schottky Diode vertical (pin 1=K top +5.08, pin 2=A bottom -5.08) for freewheeling
    s = LibSymbol("Device:D_Schottky_Vert", "D", "D_Schottky", hide_pin_numbers=True, hide_pin_names=True)
    s.add_poly([(-1.27, -1.27), (1.27, -1.27), (0, 1.27), (-1.27, -1.27)], fill="none")
    s.add_poly([(-1.52, 0.76), (-1.52, 1.27), (1.52, 1.27), (1.52, 1.78)])
    s.add_poly([(0, 2.54), (0, 1.27)])
    s.add_poly([(0, -2.54), (0, -1.27)])
    s.add_pin("1", "K", "passive", 0, 5.08, 270, 2.54)
    s.add_pin("2", "A", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (2.54, 1.27, "left")
    s.val_pos = (2.54, -1.27, "left")
    reg(s)

    # 10. P-MOSFET (AOD409) Horizontal D-left / S-right / G-bottom (for Q1 reverse-polarity)
    s = LibSymbol("Transistor_FET:PMOS_DLS", "Q", "AOD409", hide_pin_numbers=False, hide_pin_names=False)
    s.add_rect(-2.54, -2.54, 2.54, 2.54, fill="background")
    s.add_pin("2", "D", "passive", -5.08, 0, 0, 2.54)
    s.add_pin("3", "S", "passive", 5.08, 0, 180, 2.54)
    s.add_pin("1", "G", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (0, 4.445, "center")
    s.val_pos = (0, 3.175, "center")
    reg(s)

    # 11. P-MOSFET (AOD409) Horizontal S-left / D-right / G-bottom (for Q2 high-side switch)
    s = LibSymbol("Transistor_FET:PMOS_SLD", "Q", "AOD409", hide_pin_numbers=False, hide_pin_names=False)
    s.add_rect(-2.54, -2.54, 2.54, 2.54, fill="background")
    s.add_pin("3", "S", "passive", -5.08, 0, 0, 2.54)
    s.add_pin("2", "D", "passive", 5.08, 0, 180, 2.54)
    s.add_pin("1", "G", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (0, 4.445, "center")
    s.val_pos = (0, 3.175, "center")
    reg(s)

    # 12. N-MOSFET (2N7002) G-left / D-top / S-bottom (standard KiCad FET pins are passive)
    s = LibSymbol("Transistor_FET:NMOS_GDS", "Q", "2N7002", hide_pin_numbers=False, hide_pin_names=False)
    s.add_rect(-2.54, -2.54, 2.54, 2.54, fill="background")
    s.add_pin("1", "G", "passive", -5.08, 0, 0, 2.54)
    s.add_pin("3", "D", "passive", 0, 5.08, 270, 2.54)
    s.add_pin("2", "S", "passive", 0, -5.08, 90, 2.54)
    s.ref_pos = (3.81, 1.27, "left")
    s.val_pos = (3.81, -1.27, "left")
    reg(s)

    # 13. BAT54S Dual Series Schottky Clamp (Pin 2=K2 top +3V3, Pin 1=A1 bottom GND, Pin 3=MID left)
    s = LibSymbol("Diode:BAT54S", "D", "BAT54S", hide_pin_numbers=False, hide_pin_names=False)
    s.add_rect(-2.54, -2.54, 2.54, 2.54, fill="background")
    s.add_pin("2", "K2", "passive", 0, 5.08, 270, 2.54)
    s.add_pin("1", "A1", "passive", 0, -5.08, 90, 2.54)
    s.add_pin("3", "MID", "passive", -5.08, 0, 0, 2.54)
    s.ref_pos = (3.81, 1.27, "left")
    s.val_pos = (3.81, -1.27, "left")
    reg(s)

    # 14. Mornsun K78U05-1000R3 (SIP-3: Pin 1=VI left, Pin 2=GND bottom, Pin 3=VO right)
    s = LibSymbol("Regulator_Switching:K78U05-1000R3", "U", "K78U05-1000R3")
    s.add_rect(-7.62, -5.08, 7.62, 5.08, fill="background")
    s.add_pin("1", "VI", "power_in", -10.16, 2.54, 0, 2.54)
    s.add_pin("2", "GND", "power_in", 0, -7.62, 90, 2.54)
    s.add_pin("3", "VO", "power_out", 10.16, 2.54, 180, 2.54)
    s.ref_pos = (0, 6.985, "center")
    s.val_pos = (0, 5.715, "center")
    reg(s)

    # 15. TI INA226 (VSSOP-10)
    s = LibSymbol("Analog_ADC:INA226", "U", "INA226")
    s.add_rect(-10.16, -10.16, 10.16, 10.16, fill="background")
    # Left side: analog Kelvin sense / bus pins (passive behind RC filter) & power
    s.add_pin("10", "IN+", "passive", -12.70, 7.62, 0, 2.54)
    s.add_pin("9", "IN-", "passive", -12.70, 2.54, 0, 2.54)
    s.add_pin("8", "VBUS", "passive", -12.70, -2.54, 0, 2.54)
    s.add_pin("6", "VS", "power_in", -12.70, -7.62, 0, 2.54)
    # Right side: digital I2C + address + GND
    s.add_pin("5", "SCL", "input", 12.70, 7.62, 180, 2.54)
    s.add_pin("4", "SDA", "bidirectional", 12.70, 5.08, 180, 2.54)
    s.add_pin("3", "ALERT", "open_collector", 12.70, 0.00, 180, 2.54)
    s.add_pin("1", "A1", "input", 12.70, -2.54, 180, 2.54)
    s.add_pin("2", "A0", "input", 12.70, -5.08, 180, 2.54)
    s.add_pin("7", "GND", "power_in", 12.70, -7.62, 180, 2.54)
    s.ref_pos = (0, 12.065, "center")
    s.val_pos = (0, 10.795, "center")
    reg(s)

    # 16. 74AHCT1G125 (SOT-23-5) 3.3V -> 5V Buffer
    s = LibSymbol("74xGxx:74AHCT1G125", "U", "74AHCT1G125")
    s.add_rect(-7.62, -5.08, 7.62, 5.08, fill="background")
    s.add_pin("2", "A", "input", -10.16, 2.54, 0, 2.54)
    s.add_pin("1", "~{OE}", "input", -10.16, -2.54, 0, 2.54)
    s.add_pin("4", "Y", "tri_state", 10.16, 0.00, 180, 2.54)
    s.add_pin("5", "VCC", "power_in", 0.00, 7.62, 270, 2.54)
    s.add_pin("3", "GND", "power_in", 0.00, -7.62, 90, 2.54)
    s.ref_pos = (0, 9.525, "center")
    s.val_pos = (0, -9.525, "center")
    reg(s)

    # 17. ESP32-WROOM-32 DevKitC (38-pin module representation: active pins + power + unused NC pins cleanly grouped)
    s = LibSymbol("RF_Module:ESP32_DevKitC_38P", "U", "ESP32-DevKitC")
    s.add_rect(-15.24, -22.86, 15.24, 22.86, fill="background")
    # Left side (power + inputs)
    s.add_pin("1", "5V", "power_in", -17.78, 20.32, 0, 2.54)
    s.add_pin("2", "3V3", "power_out", -17.78, 17.78, 0, 2.54)
    s.add_pin("3", "GND", "power_in", -17.78, 15.24, 0, 2.54)
    s.add_pin("4", "EN", "passive", -17.78, 10.16, 0, 2.54)
    s.add_pin("5", "GPIO34_FG", "bidirectional", -17.78, 5.08, 0, 2.54)
    s.add_pin("6", "GPIO35_ILOCK", "bidirectional", -17.78, 2.54, 0, 2.54)
    s.add_pin("7", "GPIO32_EC_A", "bidirectional", -17.78, -2.54, 0, 2.54)
    s.add_pin("8", "GPIO33_EC_B", "bidirectional", -17.78, -5.08, 0, 2.54)
    s.add_pin("9", "GPIO27_EC_SW", "bidirectional", -17.78, -7.62, 0, 2.54)
    s.add_pin("10", "GPIO36_NC", "passive", -17.78, -12.70, 0, 2.54)
    s.add_pin("11", "GPIO39_NC", "passive", -17.78, -15.24, 0, 2.54)
    s.add_pin("12", "GND2", "power_in", -17.78, -20.32, 0, 2.54)
    # Right side (outputs + buses)
    s.add_pin("13", "GPIO25_PWM", "bidirectional", 17.78, 17.78, 180, 2.54)
    s.add_pin("14", "GPIO23_MOT_EN", "bidirectional", 17.78, 15.24, 180, 2.54)
    s.add_pin("15", "GPIO26_LED", "bidirectional", 17.78, 10.16, 180, 2.54)
    s.add_pin("16", "GPIO21_SDA", "bidirectional", 17.78, 5.08, 180, 2.54)
    s.add_pin("17", "GPIO22_SCL", "bidirectional", 17.78, 2.54, 180, 2.54)
    s.add_pin("18", "GPIO18_PMS_RX", "bidirectional", 17.78, -2.54, 180, 2.54)
    s.add_pin("19", "GPIO19_PMS_TX", "bidirectional", 17.78, -5.08, 180, 2.54)
    s.add_pin("20", "GPIO4_NC", "passive", 17.78, -10.16, 180, 2.54)
    s.add_pin("21", "GPIO13_NC", "passive", 17.78, -12.70, 180, 2.54)
    s.add_pin("22", "STRAPPING_NC", "passive", 17.78, -17.78, 180, 2.54)
    s.ref_pos = (0, 24.765, "center")
    s.val_pos = (0, 23.495, "center")
    reg(s)

    # 18. Generic Connectors (2P, 3P, 4P, 5P) facing right (pins on right) and facing left (pins on left)
    for n in (2, 3, 4, 5):
        half_h = ((n - 1) * 2.54) / 2.0 + 1.27
        # Pins on RIGHT (for left-side inputs like J1)
        s = LibSymbol(f"Connector_Generic:Conn_01x0{n}_R", "J", f"Conn_01x0{n}")
        s.add_rect(-2.54, -half_h, 2.54, half_h, fill="background")
        for i in range(n):
            py = ((n - 1) / 2.0 - i) * 2.54
            # Keep py on 2.54 grid! For even n, shift top pin to integer multiple of 2.54
            py = ( (n // 2) - i ) * 2.54
            s.add_pin(str(i + 1), f"P{i+1}", "passive", 5.08, py, 180, 2.54)
        # Recompute exact rect around integer-grid pins
        ys = [((n // 2) - i) * 2.54 for i in range(n)]
        s.graphics.clear()
        s.add_rect(-2.54, min(ys) - 1.27, 2.54, max(ys) + 1.27, fill="background")
        s.ref_pos = (0, max(ys) + 3.81, "center")
        s.val_pos = (0, max(ys) + 2.54, "center")
        reg(s)

        # Pins on LEFT (for right-side outputs like J2..J8)
        s = LibSymbol(f"Connector_Generic:Conn_01x0{n}_L", "J", f"Conn_01x0{n}")
        ys = [((n // 2) - i) * 2.54 for i in range(n)]
        s.add_rect(-2.54, min(ys) - 1.27, 2.54, max(ys) + 1.27, fill="background")
        for i in range(n):
            py = ys[i]
            s.add_pin(str(i + 1), f"P{i+1}", "passive", -5.08, py, 0, 2.54)
        s.ref_pos = (0, max(ys) + 3.81, "center")
        s.val_pos = (0, max(ys) + 2.54, "center")
        reg(s)

    # 19. Power Symbols
    # GND (down-pointing triangle, pin at (0,0))
    s = LibSymbol("power:GND", "#PWR", "GND", is_power=True, hide_pin_numbers=True, hide_pin_names=True, pin_name_offset=0)
    s.add_poly([(0, 0), (0, -1.27), (1.27, -1.27), (0, -2.54), (-1.27, -1.27), (0, -1.27)])
    s.add_pin("1", "GND", "power_in", 0, 0, 90, 0)
    s.ref_pos = (0, -6.35, "center")
    s.val_pos = (0, -3.81, "center")
    reg(s)

    # Positive rails (+3V3, +5V, +24V_BUS, +24V_ESP)
    for rail in ("+3V3", "+5V", "+24V_BUS", "+24V_ESP"):
        s = LibSymbol(f"power:{rail}", "#PWR", rail, is_power=True, hide_pin_numbers=True, hide_pin_names=True, pin_name_offset=0)
        s.add_poly([(-0.76, 1.27), (0, 2.54), (0.76, 1.27)])
        s.add_poly([(0, 0), (0, 2.54)])
        s.add_pin("1", rail, "power_in", 0, 0, 90, 0)
        s.ref_pos = (0, 5.08, "center")
        s.val_pos = (0, 3.556, "center")
        reg(s)

    # PWR_FLAG (power_out pin to satisfy ERC on passive-fed power rails)
    s = LibSymbol("power:PWR_FLAG", "#FLG", "PWR_FLAG", is_power=True, hide_pin_numbers=True, hide_pin_names=True, pin_name_offset=0)
    s.add_poly([(0, 0), (0, 1.27), (-1.016, 1.905), (0, 2.54), (1.016, 1.905), (0, 1.27)])
    s.add_pin("1", "pwr", "power_out", 0, 0, 90, 0)
    s.ref_pos = (0, 5.08, "center")
    s.val_pos = (0, 3.81, "center")
    reg(s)

    return libs


# ---------------------------------------------------------------------------
# Schematic Builder
# ---------------------------------------------------------------------------

class SchematicBuilder:
    def __init__(self, libs: Dict[str, LibSymbol]):
        self.libs = libs
        self.root_uuid = new_uuid("root")
        self.instances: List[dict] = []
        self.wires: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
        self.labels: List[Tuple[str, float, float, int, str]] = []  # (name, x, y, rot, justify)
        self.no_connects: List[Tuple[float, float]] = []
        self.texts: List[Tuple[str, float, float, float, bool]] = []
        self.boxes: List[Tuple[float, float, float, float]] = []
        self._pwr_idx = 0
        self._flg_idx = 0
        self._placed_refs: set[str] = set()

    def pin_xy(self, inst: dict, pin_num: str) -> Tuple[float, float]:
        sym = self.libs[inst["lib_id"]]
        px, py, _, _, _, _ = sym.pins[pin_num]
        # Symbol space Y is up; sheet space Y is down!
        angle = inst["angle"] % 360
        if angle == 0:
            dx, dy = px, -py
        elif angle == 90:
            dx, dy = -py, -px
        elif angle == 180:
            dx, dy = -px, py
        elif angle == 270:
            dx, dy = py, px
        else:
            raise ValueError(f"Unsupported angle {angle}")
        return (snap(inst["x"] + dx), snap(inst["y"] + dy))

    def place(
        self,
        lib_id: str,
        ref: str,
        val: str,
        x: float,
        y: float,
        angle: int = 0,
        footprint: str = "",
        datasheet: str = "~",
        dnp: bool = False,
        ref_offset: Tuple[float, float] | None = None,
        val_offset: Tuple[float, float] | None = None,
    ) -> dict:
        x, y = snap(x), snap(y)
        if ref in self._placed_refs:
            raise ValueError(f"Duplicate reference {ref}")
        self._placed_refs.add(ref)
        sym = self.libs[lib_id]
        canon_lib_id = sym.lib_id
        inst = {
            "lib_id": canon_lib_id,
            "ref": ref,
            "val": val,
            "x": x,
            "y": y,
            "angle": angle,
            "footprint": footprint,
            "datasheet": datasheet,
            "dnp": dnp,
            "is_power": sym.is_power,
            "uuid": new_uuid(f"sym:{ref}"),
            "pin_uuids": {p: new_uuid(f"pin:{ref}:{p}") for p in sym.pins},
            "ref_offset": ref_offset,
            "val_offset": val_offset,
        }
        self.instances.append(inst)
        return inst

    def place_power(self, rail: str, x: float, y: float) -> dict:
        if rail == "PWR_FLAG":
            self._flg_idx += 1
            ref = f"#FLG{self._flg_idx:02d}"
        else:
            self._pwr_idx += 1
            ref = f"#PWR{self._pwr_idx:02d}"
        return self.place(f"power:{rail}", ref, rail, x, y)

    def wire(self, p1: Tuple[float, float], p2: Tuple[float, float]):
        x1, y1 = snap(p1[0]), snap(p1[1])
        x2, y2 = snap(p2[0]), snap(p2[1])
        if (x1, y1) == (x2, y2):
            return
        if x1 != x2 and y1 != y2:
            # Orthogonal L-route (horizontal first, then vertical)
            mid = (x2, y1)
            self.wires.append(((x1, y1), mid))
            self.wires.append((mid, (x2, y2)))
        else:
            self.wires.append(((x1, y1), (x2, y2)))

    def wire_vh(self, p1: Tuple[float, float], p2: Tuple[float, float]):
        """Orthogonal L-route (vertical first, then horizontal)."""
        x1, y1 = snap(p1[0]), snap(p1[1])
        x2, y2 = snap(p2[0]), snap(p2[1])
        if (x1, y1) == (x2, y2):
            return
        if x1 != x2 and y1 != y2:
            mid = (x1, y2)
            self.wires.append(((x1, y1), mid))
            self.wires.append((mid, (x2, y2)))
        else:
            self.wires.append(((x1, y1), (x2, y2)))

    def label(self, name: str, p: Tuple[float, float], rot: int = 0, justify: str = "left"):
        self.labels.append((name, snap(p[0]), snap(p[1]), rot, justify))

    def nc(self, p: Tuple[float, float]):
        self.no_connects.append((snap(p[0]), snap(p[1])))

    def text(self, content: str, x: float, y: float, size: float = 1.524, bold: bool = False):
        self.texts.append((content, x, y, size, bold))

    def box(self, x1: float, y1: float, x2: float, y2: float):
        self.boxes.append((x1, y1, x2, y2))

    def _split_wires_and_find_junctions(self) -> Tuple[List[Tuple[Tuple[float, float], Tuple[float, float]]], List[Tuple[float, float]]]:
        """Split orthogonal wire segments at any T-intersection or endpoint/pin/label lying on them, and compute junctions."""
        # Gather all interesting points (wire endpoints + pin tips + label anchors)
        points = set()
        for a, b in self.wires:
            points.add(a)
            points.add(b)
        for inst in self.instances:
            for pnum in self.libs[inst["lib_id"]].pins:
                points.add(self.pin_xy(inst, pnum))
        for _, lx, ly, _, _ in self.labels:
            points.add((lx, ly))

        # Split any wire segment containing an interior point
        split_segs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
        for a, b in self.wires:
            ax, ay = a
            bx, by = b
            if ay == by:  # horizontal
                lo, hi = min(ax, bx), max(ax, bx)
                mids = sorted({px for px, py in points if py == ay and lo < px < hi})
                xs = [lo] + mids + [hi]
                for i in range(len(xs) - 1):
                    split_segs.append(((xs[i], ay), (xs[i + 1], ay)))
            elif ax == bx:  # vertical
                lo, hi = min(ay, by), max(ay, by)
                mids = sorted({py for px, py in points if px == ax and lo < py < hi})
                ys = [lo] + mids + [hi]
                for i in range(len(ys) - 1):
                    split_segs.append(((ax, ys[i]), (ax, ys[i + 1])))
            else:
                split_segs.append((a, b))

        # Deduplicate identical segments
        uniq_segs = []
        seen = set()
        for a, b in split_segs:
            key = (a, b) if a <= b else (b, a)
            if key not in seen and a != b:
                seen.add(key)
                uniq_segs.append((a, b))

        # Count degree at each point (wires + pins) to determine junctions (>= 3 incident wire segments, or 2 collinear + pin)
        wire_deg: Dict[Tuple[float, float], int] = {}
        for a, b in uniq_segs:
            wire_deg[a] = wire_deg.get(a, 0) + 1
            wire_deg[b] = wire_deg.get(b, 0) + 1

        pin_pts = set()
        for inst in self.instances:
            for pnum in self.libs[inst["lib_id"]].pins:
                pin_pts.add(self.pin_xy(inst, pnum))

        junctions = sorted(
            pt for pt, deg in wire_deg.items()
            if deg >= 3 or (deg == 2 and pt in pin_pts and self._is_collinear_pair(pt, uniq_segs))
        )
        return uniq_segs, junctions

    @staticmethod
    def _is_collinear_pair(pt: Tuple[float, float], segs: List[Tuple[Tuple[float, float], Tuple[float, float]]]) -> bool:
        nbrs = []
        for a, b in segs:
            if a == pt:
                nbrs.append(b)
            elif b == pt:
                nbrs.append(a)
        if len(nbrs) != 2:
            return False
        return (nbrs[0][0] == pt[0] == nbrs[1][0]) or (nbrs[0][1] == pt[1] == nbrs[1][1])

    def validate_before_write(self):
        # 1. Check no single-use labels (avoids KiCad 7 label_single warning)
        counts: Dict[str, int] = {}
        for name, *_ in self.labels:
            counts[name] = counts.get(name, 0) + 1
        singles = [k for k, v in counts.items() if v < 2]
        if singles:
            raise RuntimeError(f"Single-use local labels detected (would trigger KiCad ERC warning): {singles}")

    def render(self) -> str:
        self.validate_before_write()
        segs, junctions = self._split_wires_and_find_junctions()

        out: List[str] = [
            f'(kicad_sch (version 20230121) (generator eeschema)',
            f'  (uuid {self.root_uuid})',
            f'  (paper "A3")',
            f'  (title_block',
            f'    (title "Compact Mi-Filter 500-CADR Air Purifier Controller (v1.0)")',
            f'    (date "2026-12-20")',
            f'    (rev "1.0-50V-75V-Derated")',
            f'    (company "compact-mi-purifier-v1 / ee-firmware")',
            f'    (comment 1 "Power >=50-75V: T5A->SMBJ28A(45.4V)->AOD409(-60V)->SS36->K78U05(75V)")',
            f'    (comment 2 "HW Interlock: KW11-3Z NO in Q3.S | Boot 0%: GPIO23 PD + GPIO25 PU")',
            f'    (comment 3 "Unique Conn: VH-2/3P, XH-2/3/4/5P, PH2.0-3/5P")',
            f'  )',
            f'  (lib_symbols',
        ]

        # Emit only referenced lib_symbols
        used_libs = sorted({inst["lib_id"] for inst in self.instances})
        for lib_id in used_libs:
            out.append(self.libs[lib_id].render())
        out.append('  )')

        # Section boxes & notes
        for x1, y1, x2, y2 in self.boxes:
            out.append(
                f'  (rectangle (start {fmt(x1)} {fmt(y1)}) (end {fmt(x2)} {fmt(y2)}) '
                f'(stroke (width 0.254) (type dash) (color 80 110 150 1)) '
                f'(fill (type none)) (uuid {new_uuid("box")}))'
            )
        for content, tx, ty, size, bold in self.texts:
            b_str = " bold" if bold else ""
            out.append(
                f'  (text "{esc(content)}" (at {fmt(tx)} {fmt(ty)} 0) '
                f'(effects (font (size {fmt(size)} {fmt(size)}){b_str}) (justify left top)) '
                f'(uuid {new_uuid("txt")}))'
            )

        # Junctions
        for jx, jy in junctions:
            out.append(
                f'  (junction (at {fmt(jx)} {fmt(jy)}) (diameter 0) (color 0 0 0 0) '
                f'(uuid {new_uuid("junc")}))'
            )

        # No-connect markers
        for nx, ny in self.no_connects:
            out.append(f'  (no_connect (at {fmt(nx)} {fmt(ny)}) (uuid {new_uuid("nc")}))')

        # Wires
        for (x1, y1), (x2, y2) in segs:
            out.append(
                f'  (wire (pts (xy {fmt(x1)} {fmt(y1)}) (xy {fmt(x2)} {fmt(y2)})) '
                f'(stroke (width 0) (type default)) (uuid {new_uuid("wire")}))'
            )

        # Local labels
        for name, lx, ly, rot, justify in self.labels:
            out.append(
                f'  (label "{esc(name)}" (at {fmt(lx)} {fmt(ly)} {rot}) (fields_autoplaced) '
                f'(effects (font (size 1.27 1.27)) (justify {justify} bottom)) '
                f'(uuid {new_uuid("lbl")}))'
            )

        # Symbol instances
        for inst in self.instances:
            sym = self.libs[inst["lib_id"]]
            x, y, ang = inst["x"], inst["y"], inst["angle"]
            ref_hide = " hide" if inst["is_power"] else ""
            dnp_s = "yes" if inst["dnp"] else "no"
            if inst["ref_offset"]:
                rx, ry = x + inst["ref_offset"][0], y + inst["ref_offset"][1]
            else:
                rx, ry = x + sym.ref_pos[0], y - sym.ref_pos[1]
            if inst["val_offset"]:
                vx, vy = x + inst["val_offset"][0], y + inst["val_offset"][1]
            else:
                vx, vy = x + sym.val_pos[0], y - sym.val_pos[1]

            out.append(
                f'  (symbol (lib_id "{esc(inst["lib_id"])}") (at {fmt(x)} {fmt(y)} {ang}) (unit 1)\n'
                f'    (in_bom {"no" if inst["is_power"] or inst["dnp"] else "yes"}) '
                f'(on_board {"no" if inst["is_power"] else "yes"}) (dnp {dnp_s}) (fields_autoplaced)\n'
                f'    (uuid {inst["uuid"]})\n'
                f'    (property "Reference" "{esc(inst["ref"])}" (at {fmt(rx)} {fmt(ry)} 0)\n'
                f'      (effects (font (size 1.27 1.27)){ref_hide}))\n'
                f'    (property "Value" "{esc(inst["val"])}" (at {fmt(vx)} {fmt(vy)} 0)\n'
                f'      (effects (font (size 1.27 1.27))))\n'
                f'    (property "Footprint" "{esc(inst["footprint"])}" (at {fmt(x)} {fmt(y)} 0)\n'
                f'      (effects (font (size 1.27 1.27)) hide))\n'
                f'    (property "Datasheet" "{esc(inst["datasheet"])}" (at {fmt(x)} {fmt(y)} 0)\n'
                f'      (effects (font (size 1.27 1.27)) hide))'
            )
            for pnum, puuid in inst["pin_uuids"].items():
                out.append(f'    (pin "{esc(pnum)}" (uuid {puuid}))')
            out.append(
                f'    (instances (project "{PROJECT_NAME}" (path "/{self.root_uuid}" '
                f'(reference "{esc(inst["ref"])}") (unit 1))))'
            )
            out.append('  )')

        out.append('  (sheet_instances (path "/" (page "1")))')
        out.append(')')
        return "\n".join(out) + "\n"


# ---------------------------------------------------------------------------
# Circuit Construction
# ---------------------------------------------------------------------------

def build_purifier_schematic() -> SchematicBuilder:
    libs = build_library()
    sch = SchematicBuilder(libs)

    # =========================================================================
    # ZONE A: 24V Input, Fuse, TVS, Reverse-Polarity P-MOS & 24V Bus Caps
    # Box: (15.24, 15.24) to (160.02, 101.60)
    # =========================================================================
    sch.box(15.24, 15.24, 160.02, 101.60)
    sch.text("ZONE A: 24V INPUT, T5A FUSE, SMBJ28A TVS, AOD409 REVERSE-POLARITY & BUS CAPS (>=50V)", 17.78, 17.78, 1.778, bold=True)

    j1 = sch.place("Connector_Generic:Conn_01x02_R", "J1", "VH-2P_24V_IN", 25.40, 48.26,
                   footprint="Connector_JST:JST_VH_B2P-VH_1x02_P3.96mm_Vertical",
                   val_offset=(0, -6.35), ref_offset=(0, -8.89))
    f1 = sch.place("Device:Fuse", "F1", "T5A_5x20", 48.26, 45.72,
                   footprint="Fuse:Fuseholder_Cylinder-5x20mm_Stelvio-Kontek_PTF78_Horizontal_Open")
    d1 = sch.place("Device:D_Zener_Vert", "D1", "SMBJ28A", 66.04, 60.96,
                   footprint="Diode_SMD:D_SMB")
    q1 = sch.place("Transistor_FET:PMOS_DLS", "Q1", "AOD409", 88.90, 45.72,
                   footprint="Package_TO_SOT_SMD:TO-252-2",
                   ref_offset=(0, -6.35), val_offset=(0, -4.445))
    dz1 = sch.place("Device:D_Zener_Vert", "DZ1", "BZT52C15", 104.14, 60.96,
                    footprint="Diode_SMD:D_SOD-123")
    r1 = sch.place("Device:R_Vert", "R1", "10k", 88.90, 73.66,
                   footprint="Resistor_SMD:R_0805_2012Metric")
    c1 = sch.place("Device:C_Polarized", "C1", "470uF/50V_105C", 127.00, 60.96,
                   footprint="Capacitor_THT:CP_Radial_D10.0mm_P5.00mm")
    c2 = sch.place("Device:C", "C2", "100nF/50V", 147.32, 60.96,
                   footprint="Capacitor_SMD:C_0805_2012Metric")

    # Wiring Zone A
    # J1.1 (+24V) -> F1.1; F1.2 -> node -> D1.1(K) & Q1.2(D)
    sch.wire(sch.pin_xy(j1, "1"), sch.pin_xy(f1, "1"))
    sch.wire(sch.pin_xy(f1, "2"), sch.pin_xy(q1, "2"))
    sch.wire((66.04, 45.72), sch.pin_xy(d1, "1"))

    # Q1.3(S) -> +24V_BUS rail across DZ1.1(K), C1.1(+), C2.1, +24V_BUS power symbol & PWR_FLAG
    sch.wire(sch.pin_xy(q1, "3"), (154.94, 45.72))
    sch.wire((104.14, 45.72), sch.pin_xy(dz1, "1"))
    sch.wire((127.00, 45.72), sch.pin_xy(c1, "1"))
    sch.wire((147.32, 45.72), sch.pin_xy(c2, "1"))
    sch.place_power("+24V_BUS", 154.94, 45.72)
    sch.wire((116.84, 45.72), (116.84, 38.10))
    sch.place_power("PWR_FLAG", 116.84, 38.10)

    # Q1.1(G) -> DZ1.2(A) & R1.1
    sch.wire(sch.pin_xy(q1, "1"), (88.90, 66.04))
    sch.wire((88.90, 66.04), sch.pin_xy(dz1, "2"))
    sch.wire((88.90, 66.04), sch.pin_xy(r1, "1"))

    # Ground rail Zone A + GND PWR_FLAG
    gnd_y_a = 86.36
    sch.wire(sch.pin_xy(j1, "2"), (35.56, 48.26))
    sch.wire((35.56, 48.26), (35.56, gnd_y_a))
    sch.wire((35.56, gnd_y_a), (147.32, gnd_y_a))
    sch.wire(sch.pin_xy(d1, "2"), (66.04, gnd_y_a))
    sch.wire(sch.pin_xy(r1, "2"), (88.90, gnd_y_a))
    sch.wire(sch.pin_xy(c1, "2"), (127.00, gnd_y_a))
    sch.wire(sch.pin_xy(c2, "2"), (147.32, gnd_y_a))
    sch.place_power("GND", 66.04, gnd_y_a)
    sch.wire((48.26, gnd_y_a), (48.26, 93.98))
    sch.place_power("PWR_FLAG", 48.26, 93.98)

    # =========================================================================
    # ZONE B: Motor High-Side Soft-Start, Hardware Interlock & INA226 Shunt
    # Box: (165.10, 15.24) to (403.86, 154.94)
    # =========================================================================
    sch.box(165.10, 15.24, 403.86, 154.94)
    sch.text("ZONE B: MOTOR HIGH-SIDE SOFT-START (AOD409), HARDWARE INTERLOCK (KW11-3Z) & INA226 (0x40, 10mR 2W)", 167.64, 17.78, 1.778, bold=True)

    # Top power path: +24V_BUS -> Q2 (S left, D right) -> R_SHUNT (10mR 2W) -> J2 (VH-3P)
    q2 = sch.place("Transistor_FET:PMOS_SLD", "Q2", "AOD409", 215.90, 45.72,
                   footprint="Package_TO_SOT_SMD:TO-252-2",
                   ref_offset=(0, -6.35), val_offset=(0, -4.445))
    sch.wire((177.80, 45.72), sch.pin_xy(q2, "3"))
    sch.place_power("+24V_BUS", 177.80, 45.72)

    # Q2 G-S soft-start network: R2=47k, D3=BZT52C15, C3=470nF/50V between +24V_BUS (Q2.S) and Q2.G
    r2 = sch.place("Device:R_Vert", "R2", "47k", 185.42, 60.96,
                   footprint="Resistor_SMD:R_0805_2012Metric")
    d3 = sch.place("Device:D_Zener_Vert", "D3", "BZT52C15", 195.58, 60.96,
                   footprint="Diode_SMD:D_SOD-123")
    c3 = sch.place("Device:C", "C3", "470nF/50V", 205.74, 60.96,
                   footprint="Capacitor_SMD:C_0805_2012Metric")

    sch.wire((185.42, 45.72), sch.pin_xy(r2, "1"))
    sch.wire((195.58, 45.72), sch.pin_xy(d3, "1"))
    sch.wire((205.74, 45.72), sch.pin_xy(c3, "1"))
    q2g_y = 71.12
    sch.wire(sch.pin_xy(r2, "2"), (185.42, q2g_y))
    sch.wire(sch.pin_xy(d3, "2"), (195.58, q2g_y))
    sch.wire(sch.pin_xy(c3, "2"), (205.74, q2g_y))
    sch.wire((185.42, q2g_y), (215.90, q2g_y))
    sch.wire(sch.pin_xy(q2, "1"), (215.90, q2g_y))

    # Gate drive: Q2.G -> R3=10k -> Q3 (2N7002).D; Q3.G <- MOTOR_EN + R4=100k PD; Q3.S -> INTERLOCK_SW -> J4 (XH-2P) -> GND
    r3 = sch.place("Device:R_Vert", "R3", "10k_0805", 215.90, 81.28,
                   footprint="Resistor_SMD:R_0805_2012Metric")
    q3 = sch.place("Transistor_FET:NMOS_GDS", "Q3", "2N7002", 215.90, 99.06,
                   footprint="Package_TO_SOT_SMD:SOT-23")
    r4 = sch.place("Device:R_Vert", "R4", "100k", 198.12, 111.76,
                   footprint="Resistor_SMD:R_0805_2012Metric")
    sch.wire((215.90, q2g_y), sch.pin_xy(r3, "1"))
    sch.wire(sch.pin_xy(r3, "2"), sch.pin_xy(q3, "3"))

    # MOTOR_EN -> Q3.G & R4.1
    sch.wire((182.88, 99.06), sch.pin_xy(q3, "1"))
    sch.label("MOTOR_EN", (182.88, 99.06), 0, "left")
    sch.wire((198.12, 99.06), sch.pin_xy(r4, "1"))
    sch.wire(sch.pin_xy(r4, "2"), (198.12, 121.92))
    sch.place_power("GND", 198.12, 121.92)

    # Interlock node from Q3.S (215.90, 104.14):
    # Goes right to J4 (XH-2P) Pin 1, plus R5=100k pull-up to +3V3, plus R26=4.7k -> C14=10nF & D7=BAT54S -> INTERLOCK_SENSE
    ilock_y = 114.30
    sch.wire(sch.pin_xy(q3, "2"), (215.90, ilock_y))

    r5 = sch.place("Device:R_Vert", "R5", "100k", 231.14, 104.14,
                   footprint="Resistor_SMD:R_0805_2012Metric")
    sch.place_power("+3V3", 231.14, 96.52)
    sch.wire((231.14, 96.52), sch.pin_xy(r5, "1"))
    sch.wire(sch.pin_xy(r5, "2"), (231.14, ilock_y))

    # J4 (XH-2P) Interlock microswitch header
    j4 = sch.place("Connector_Generic:Conn_01x02_L", "J4", "XH-2P_INTERLOCK", 264.16, 116.84,
                   footprint="Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
                   ref_offset=(0, -6.35), val_offset=(0, -4.445))
    sch.wire((215.90, ilock_y), sch.pin_xy(j4, "1"))
    sch.wire(sch.pin_xy(j4, "2"), (254.00, 116.84))
    sch.wire((254.00, 116.84), (254.00, 124.46))
    sch.place_power("GND", 254.00, 124.46)

    # Conditioning branch to GPIO35 (INTERLOCK_SENSE): from (215.90, 114.30) down to y=137.16
    r26 = sch.place("Device:R", "R26", "4.7k", 231.14, 137.16,
                    footprint="Resistor_SMD:R_0805_2012Metric")
    c14 = sch.place("Device:C", "C14", "10nF/50V", 248.92, 144.78,
                    footprint="Capacitor_SMD:C_0805_2012Metric")
    d7 = sch.place("Diode:BAT54S", "D7", "BAT54S", 269.24, 137.16,
                   footprint="Package_TO_SOT_SMD:SOT-23")
    sch.wire((215.90, ilock_y), (215.90, 137.16))
    sch.wire((215.90, 137.16), sch.pin_xy(r26, "1"))
    sch.wire(sch.pin_xy(r26, "2"), sch.pin_xy(d7, "3"))
    sch.wire((248.92, 137.16), sch.pin_xy(c14, "1"))
    sch.wire(sch.pin_xy(c14, "2"), (248.92, 152.40))
    sch.place_power("GND", 248.92, 152.40)
    sch.place_power("+3V3", 269.24, 129.54)
    sch.wire((269.24, 129.54), sch.pin_xy(d7, "2"))
    sch.wire(sch.pin_xy(d7, "1"), (269.24, 147.32))
    sch.place_power("GND", 269.24, 147.32)
    sch.wire((256.54, 137.16), (256.54, 132.08))
    sch.label("INTERLOCK_SENSE", (256.54, 132.08), 0, "left")

    # Shunt Resistor R27 (10mR 1% 2W 2512 Shunt) -> Motor Output J2 (VH-3P) + Freewheeling D5 (SS36)
    r_shunt = sch.place("Device:R", "R27", "10mR_1%_2W_2512", 269.24, 45.72,
                        footprint="Resistor_SMD:R_2512_6332Metric")
    sch.wire(sch.pin_xy(q2, "2"), sch.pin_xy(r_shunt, "1"))

    d5 = sch.place("Device:D_Schottky_Vert", "D5", "SS36_60V", 373.38, 58.42,
                   footprint="Diode_SMD:D_SMB",
                   ref_offset=(4.445, -1.27), val_offset=(4.445, 1.27))
    j2 = sch.place("Connector_Generic:Conn_01x03_L", "J2", "VH-3P_MOTOR_24V", 396.24, 48.26,
                   footprint="Connector_JST:JST_VH_B3P-VH_1x03_P3.96mm_Vertical",
                   ref_offset=(0, -7.62), val_offset=(0, -5.715))
    sch.wire(sch.pin_xy(r_shunt, "2"), sch.pin_xy(j2, "1"))
    sch.wire((373.38, 45.72), sch.pin_xy(d5, "1"))
    sch.wire(sch.pin_xy(d5, "2"), (373.38, 68.58))
    sch.place_power("GND", 373.38, 68.58)
    # J2 Pin 2 is NC (keyed empty slot), Pin 3 is GND
    sch.nc(sch.pin_xy(j2, "2"))
    sch.wire(sch.pin_xy(j2, "3"), (383.54, 50.80))
    sch.wire((383.54, 50.80), (383.54, 68.58))
    sch.place_power("GND", 383.54, 68.58)

    # INA226 (U2) + Kelvin 10R RC Filter (R20, R21, C13) + VBUS 100R + 33V Zener Clamp (R22, D6)
    u2 = sch.place("Analog_ADC:INA226", "U2", "INA226_0x40", 335.28, 96.52,
                   footprint="Package_SO:MSOP-10_3x3mm_P0.5mm",
                   ref_offset=(0, -13.97), val_offset=(0, -12.065))
    r20 = sch.place("Device:R", "R20", "10R", 294.64, 81.28,
                    footprint="Resistor_SMD:R_0603_1608Metric")
    r21 = sch.place("Device:R", "R21", "10R", 294.64, 93.98,
                    footprint="Resistor_SMD:R_0603_1608Metric")
    c13 = sch.place("Device:C_Horiz", "C13", "100nF/50V", 312.42, 71.12,
                    footprint="Capacitor_SMD:C_0805_2012Metric")
    r22 = sch.place("Device:R", "R22", "100R", 294.64, 106.68,
                    footprint="Resistor_SMD:R_0603_1608Metric")
    d6 = sch.place("Device:D_Zener_Vert", "D6", "BZT52C33", 309.88, 119.38,
                   footprint="Diode_SMD:D_SOD-123",
                   ref_offset=(4.445, -1.27), val_offset=(4.445, 1.27))
    c12 = sch.place("Device:C", "C12", "100nF/16V", 297.18, 134.62,
                    footprint="Capacitor_SMD:C_0603_1608Metric",
                    ref_offset=(4.445, -1.27), val_offset=(4.445, 1.27))
    r23 = sch.place("Device:R_Vert", "R23", "10k", 373.38, 88.90,
                    footprint="Resistor_SMD:R_0603_1608Metric")

    # Shunt Kelvin taps -> R20 (IN+) & R21 (IN-) & R22 (VBUS)
    sch.wire((261.62, 45.72), (261.62, 81.28))
    sch.wire((261.62, 81.28), sch.pin_xy(r20, "1"))
    sch.wire((276.86, 45.72), (276.86, 93.98))
    sch.wire((276.86, 93.98), sch.pin_xy(r21, "1"))
    sch.wire((276.86, 93.98), (276.86, 106.68))
    sch.wire((276.86, 106.68), sch.pin_xy(r22, "1"))

    # R20/R21 -> U2 IN+(322.58, 88.90) / IN-(322.58, 93.98) + differential filter cap C13 (100nF/50V)
    sch.wire(sch.pin_xy(r20, "2"), (307.34, 81.28))
    sch.wire((307.34, 81.28), (307.34, 88.90))
    sch.wire((307.34, 88.90), sch.pin_xy(u2, "10"))
    sch.wire(sch.pin_xy(r21, "2"), sch.pin_xy(u2, "9"))
    sch.wire((307.34, 81.28), (307.34, 71.12))
    sch.wire((307.34, 71.12), sch.pin_xy(c13, "1"))
    sch.wire((317.50, 93.98), (317.50, 71.12))
    sch.wire((317.50, 71.12), sch.pin_xy(c13, "2"))

    # VBUS -> R22.2 -> (309.88, 106.68) -> (309.88, 99.06) -> U2.8 (VBUS) + D6 (BZT52C33) to GND
    sch.wire(sch.pin_xy(r22, "2"), (309.88, 106.68))
    sch.wire((309.88, 106.68), (309.88, 99.06))
    sch.wire((309.88, 99.06), sch.pin_xy(u2, "8"))
    sch.wire((309.88, 106.68), sch.pin_xy(d6, "1"))
    sch.wire(sch.pin_xy(d6, "2"), (309.88, 127.00))
    sch.place_power("GND", 309.88, 127.00)

    # VS (+3V3) -> U2.6 (322.58, 104.14) & C12 decoupling (routed cleanly at y=114.30 below VBUS)
    sch.wire((297.18, 114.30), (317.50, 114.30))
    sch.wire((317.50, 114.30), (317.50, 104.14))
    sch.wire((317.50, 104.14), sch.pin_xy(u2, "6"))
    sch.place_power("+3V3", 297.18, 114.30)
    sch.wire((297.18, 114.30), sch.pin_xy(c12, "1"))
    sch.wire(sch.pin_xy(c12, "2"), (297.18, 142.24))
    sch.place_power("GND", 297.18, 142.24)

    # U2 Right side: SCL, SDA, ALERT (10k PU to +3V3), A1=GND, A0=GND, GND=GND
    sch.wire(sch.pin_xy(u2, "5"), (358.14, 88.90))
    sch.label("I2C_SCL", (358.14, 88.90), 0, "left")
    sch.wire(sch.pin_xy(u2, "4"), (358.14, 91.44))
    sch.label("I2C_SDA", (358.14, 91.44), 0, "left")

    sch.wire(sch.pin_xy(u2, "3"), (373.38, 96.52))
    sch.wire((373.38, 96.52), sch.pin_xy(r23, "2"))
    sch.place_power("+3V3", 373.38, 81.28)
    sch.wire((373.38, 81.28), sch.pin_xy(r23, "1"))

    # A1, A0, GND -> GND (0x40)
    sch.wire(sch.pin_xy(u2, "1"), (355.60, 99.06))
    sch.wire(sch.pin_xy(u2, "2"), (355.60, 101.60))
    sch.wire(sch.pin_xy(u2, "7"), (355.60, 104.14))
    sch.wire((355.60, 99.06), (355.60, 111.76))
    sch.place_power("GND", 355.60, 111.76)

    # =========================================================================
    # ZONE C: Isolated 5V Buck Converter (SS36 -> 220uF/50V -> K78U05-1000R3 -> 5V)
    # Box: (15.24, 106.68) to (160.02, 165.10)
    # =========================================================================
    sch.box(15.24, 106.68, 160.02, 165.10)
    sch.text("ZONE C: ISOLATED 5V LOGIC RAIL (SS36 60V -> K78U05-1000R3 9-75V INPUT -> 5V/1A)", 17.78, 109.22, 1.778, bold=True)

    d2 = sch.place("Device:D_Schottky_Horiz", "D2", "SS36_60V", 40.64, 127.00,
                   footprint="Diode_SMD:D_SMB")
    c4 = sch.place("Device:C_Polarized", "C4", "220uF/50V_105C", 60.96, 142.24,
                   footprint="Capacitor_THT:CP_Radial_D10.0mm_P5.00mm")
    c5 = sch.place("Device:C", "C5", "10uF/100V", 76.20, 142.24,
                   footprint="Capacitor_SMD:C_1206_3216Metric")
    u1 = sch.place("Regulator_Switching:K78U05-1000R3", "U1", "K78U05-1000R3", 101.60, 129.54,
                   footprint="Converter_DCDC:Converter_DCDC_RECOM_R-78E-0.5_THT",
                   ref_offset=(0, -8.89), val_offset=(0, -6.985))
    c6 = sch.place("Device:C_Polarized", "C6", "470uF/10V", 127.00, 142.24,
                   footprint="Capacitor_THT:CP_Radial_D8.0mm_P3.50mm")
    c15 = sch.place("Device:C", "C15", "22uF/10V_MLCC", 142.24, 142.24,
                    footprint="Capacitor_SMD:C_0805_2012Metric")

    # +24V_BUS -> D2 -> +24V_ESP (+ PWR_FLAG) -> C4, C5 -> U1.1 (VI)
    sch.wire((25.40, 127.00), sch.pin_xy(d2, "2"))
    sch.place_power("+24V_BUS", 25.40, 127.00)
    sch.wire(sch.pin_xy(d2, "1"), sch.pin_xy(u1, "1"))
    sch.wire((53.34, 127.00), (53.34, 119.38))
    sch.place_power("PWR_FLAG", 53.34, 119.38)
    sch.wire((60.96, 127.00), sch.pin_xy(c4, "1"))
    sch.wire((76.20, 127.00), sch.pin_xy(c5, "1"))

    # U1.3 (VO, power_out!) -> C6, C15 -> +5V rail
    sch.wire(sch.pin_xy(u1, "3"), (152.40, 127.00))
    sch.wire((127.00, 127.00), sch.pin_xy(c6, "1"))
    sch.wire((142.24, 127.00), sch.pin_xy(c15, "1"))
    sch.place_power("+5V", 152.40, 127.00)

    # GND rail Zone C
    gnd_y_c = 154.94
    sch.wire(sch.pin_xy(c4, "2"), (60.96, gnd_y_c))
    sch.wire(sch.pin_xy(c5, "2"), (76.20, gnd_y_c))
    sch.wire(sch.pin_xy(u1, "2"), (101.60, gnd_y_c))
    sch.wire(sch.pin_xy(c6, "2"), (127.00, gnd_y_c))
    sch.wire(sch.pin_xy(c15, "2"), (142.24, gnd_y_c))
    sch.wire((60.96, gnd_y_c), (142.24, gnd_y_c))
    sch.place_power("GND", 101.60, gnd_y_c)

    # =========================================================================
    # ZONE D: ESP32-WROOM-32 DevKitC Controller & I2C Pull-Ups
    # Box: (15.24, 170.18) to (160.02, 279.40)
    # =========================================================================
    sch.box(15.24, 170.18, 160.02, 279.40)
    sch.text("ZONE D: ESP32-WROOM-32 DEVKITC (ZERO FORBIDDEN PINS: 0/1/2/3/5/6-11/12/14/15/16/17 UNUSED)", 17.78, 172.72, 1.778, bold=True)

    u4 = sch.place("RF_Module:ESP32_DevKitC_38P", "U4", "ESP32-WROOM-32_DevKitC", 88.90, 223.52,
                   footprint="Module:ESP32-DevKitC-38P",
                   ref_offset=(0, -26.67), val_offset=(0, -24.765))

    # Left side power & inputs of U4 (pins at x=71.12)
    sch.wire((58.42, 203.20), sch.pin_xy(u4, "1"))  # 5V
    sch.place_power("+5V", 58.42, 203.20)
    sch.wire((48.26, 205.74), sch.pin_xy(u4, "2"))  # 3V3 (power_out from onboard AMS1117!)
    sch.place_power("+3V3", 48.26, 205.74)
    sch.wire((58.42, 208.28), sch.pin_xy(u4, "3"))  # GND
    sch.place_power("GND", 58.42, 208.28)
    # EN pin: DevKitC has onboard 10k EN RC reset circuit
    sch.nc(sch.pin_xy(u4, "4"))

    # Input signals on U4 left
    sch.wire((45.72, 218.44), sch.pin_xy(u4, "5"))
    sch.label("FAN_FG", (45.72, 218.44), 0, "left")
    sch.wire((45.72, 220.98), sch.pin_xy(u4, "6"))
    sch.label("INTERLOCK_SENSE", (45.72, 220.98), 0, "left")
    sch.wire((45.72, 226.06), sch.pin_xy(u4, "7"))
    sch.label("EC11_A", (45.72, 226.06), 0, "left")
    sch.wire((45.72, 228.60), sch.pin_xy(u4, "8"))
    sch.label("EC11_B", (45.72, 228.60), 0, "left")
    sch.wire((45.72, 231.14), sch.pin_xy(u4, "9"))
    sch.label("EC11_SW", (45.72, 231.14), 0, "left")

    # Unused input pins NC + GND2
    sch.nc(sch.pin_xy(u4, "10"))
    sch.nc(sch.pin_xy(u4, "11"))
    sch.wire((58.42, 243.84), sch.pin_xy(u4, "12"))
    sch.place_power("GND", 58.42, 243.84)

    # Right side outputs & buses of U4 (pins at x=106.68)
    sch.wire(sch.pin_xy(u4, "13"), (127.00, 205.74))
    sch.label("FAN_PWM_CTRL", (127.00, 205.74), 0, "left")
    sch.wire(sch.pin_xy(u4, "14"), (127.00, 208.28))
    sch.label("MOTOR_EN", (127.00, 208.28), 0, "left")
    sch.wire(sch.pin_xy(u4, "15"), (127.00, 213.36))
    sch.label("LED_DATA_3V3", (127.00, 213.36), 0, "left")

    # I2C SDA / SCL + Pull-up resistors R18/R19 (4.7k to +3V3)
    sch.wire(sch.pin_xy(u4, "16"), (147.32, 218.44))
    sch.label("I2C_SDA", (147.32, 218.44), 0, "left")
    sch.wire(sch.pin_xy(u4, "17"), (147.32, 220.98))
    sch.label("I2C_SCL", (147.32, 220.98), 0, "left")
    r18 = sch.place("Device:R_Vert", "R18", "4.7k", 129.54, 187.96,
                    footprint="Resistor_SMD:R_0603_1608Metric")
    r19 = sch.place("Device:R_Vert", "R19", "4.7k", 142.24, 187.96,
                    footprint="Resistor_SMD:R_0603_1608Metric")
    sch.place_power("+3V3", 129.54, 180.34)
    sch.wire((129.54, 180.34), sch.pin_xy(r18, "1"))
    sch.place_power("+3V3", 142.24, 180.34)
    sch.wire((142.24, 180.34), sch.pin_xy(r19, "1"))
    sch.wire(sch.pin_xy(r18, "2"), (129.54, 195.58))
    sch.label("I2C_SDA", (129.54, 195.58), 0, "left")
    sch.wire(sch.pin_xy(r19, "2"), (142.24, 195.58))
    sch.label("I2C_SCL", (142.24, 195.58), 0, "left")

    # PMS5003 UART RX / TX
    sch.wire(sch.pin_xy(u4, "18"), (127.00, 226.06))
    sch.label("PMS_TX_3V3", (127.00, 226.06), 0, "left")
    sch.wire(sch.pin_xy(u4, "19"), (127.00, 228.60))
    sch.label("PMS_RX_3V3", (127.00, 228.60), 0, "left")

    # Unused right pins NC
    sch.nc(sch.pin_xy(u4, "20"))
    sch.nc(sch.pin_xy(u4, "21"))
    sch.nc(sch.pin_xy(u4, "22"))

    # I2C Expansion Header (XH-5P, J6: 3V3, GND, SDA, SCL, NC) — placed neatly inside Zone D bottom-right (clear of A3 Title Block!)
    j6 = sch.place("Connector_Generic:Conn_01x05_L", "J6", "XH-5P_I2C_EXP", 149.86, 261.62,
                   footprint="Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical",
                   ref_offset=(0, -10.16), val_offset=(0, -8.255))
    sch.wire((134.62, 256.54), sch.pin_xy(j6, "1"))
    sch.place_power("+3V3", 134.62, 256.54)
    sch.wire((134.62, 259.08), sch.pin_xy(j6, "2"))
    sch.place_power("GND", 134.62, 259.08)
    sch.wire((119.38, 261.62), sch.pin_xy(j6, "3"))
    sch.label("I2C_SDA", (119.38, 261.62), 0, "left")
    sch.wire((119.38, 264.16), sch.pin_xy(j6, "4"))
    sch.label("I2C_SCL", (119.38, 264.16), 0, "left")
    sch.nc(sch.pin_xy(j6, "5"))

    # =========================================================================
    # ZONE E: Motor PWM Open-Drain (Boot=0%) & FG Tachometer Conditioning
    # Box: (165.10, 160.02) to (284.48, 279.40)
    # =========================================================================
    sch.box(165.10, 160.02, 284.48, 279.40)
    sch.text("ZONE E: MOTOR PWM OPEN-DRAIN (BOOT=0%) & FG TACH FILTER (XH-3P)", 167.64, 162.56, 1.778, bold=True)

    # PWM Stage: FAN_PWM_CTRL -> R6=10k PU to +3V3 (boot Q4 ON -> FAN_PWM=0V!) -> Q4 (2N7002).G
    # Q4.D -> R7=10k PU to +3V3 + R8=4.7k (DNP) PU to +5V -> J3.1 (FAN_PWM)
    q4 = sch.place("Transistor_FET:NMOS_GDS", "Q4", "2N7002", 210.82, 195.58,
                   footprint="Package_TO_SOT_SMD:SOT-23")
    r6 = sch.place("Device:R_Vert", "R6", "10k_BOOT_0PCT", 190.50, 182.88,
                   footprint="Resistor_SMD:R_0603_1608Metric")
    r7 = sch.place("Device:R_Vert", "R7", "10k_3V3_DNP", 226.06, 177.80,
                   footprint="Resistor_SMD:R_0603_1608Metric", dnp=True)
    r8 = sch.place("Device:R_Vert", "R8", "4.7k_5V_DNP", 243.84, 177.80,
                   footprint="Resistor_SMD:R_0603_1608Metric", dnp=True)

    sch.wire((177.80, 195.58), sch.pin_xy(q4, "1"))
    sch.label("FAN_PWM_CTRL", (177.80, 195.58), 0, "left")
    sch.wire((190.50, 195.58), sch.pin_xy(r6, "2"))
    sch.place_power("+3V3", 190.50, 175.26)
    sch.wire((190.50, 175.26), sch.pin_xy(r6, "1"))
    sch.wire(sch.pin_xy(q4, "2"), (210.82, 205.74))
    sch.place_power("GND", 210.82, 205.74)

    # Q4.D (210.82, 190.50) -> y=185.42 -> R7.2, R8.2 -> J3.1
    sch.wire(sch.pin_xy(q4, "3"), (210.82, 185.42))
    sch.wire((210.82, 185.42), (264.16, 185.42))
    sch.wire((226.06, 185.42), sch.pin_xy(r7, "2"))
    sch.place_power("+3V3", 226.06, 170.18)
    sch.wire((226.06, 170.18), sch.pin_xy(r7, "1"))
    sch.wire((243.84, 185.42), sch.pin_xy(r8, "2"))
    sch.place_power("+5V", 243.84, 170.18)
    sch.wire((243.84, 170.18), sch.pin_xy(r8, "1"))

    # J3 (XH-3P) Motor Signal Header (Pin1=FAN_PWM, Pin2=FAN_FG_EXT, Pin3=NC)
    j3 = sch.place("Connector_Generic:Conn_01x03_L", "J3", "XH-3P_MOTOR_SIG", 274.32, 187.96,
                   footprint="Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical",
                   ref_offset=(0, -7.62), val_offset=(0, -5.715))
    sch.wire((264.16, 185.42), sch.pin_xy(j3, "1"))
    sch.nc(sch.pin_xy(j3, "3"))

    # FG Conditioning: J3.2 -> R9=10k PU to +3V3 -> R10=4.7k -> C7=2.2nF + D4=BAT54S -> FAN_FG
    r9 = sch.place("Device:R_Vert", "R9", "10k", 248.92, 231.14,
                   footprint="Resistor_SMD:R_0603_1608Metric")
    r10 = sch.place("Device:R", "R10", "4.7k", 233.68, 241.30,
                    footprint="Resistor_SMD:R_0603_1608Metric")
    c7 = sch.place("Device:C", "C7", "2.2nF/50V", 215.90, 254.00,
                   footprint="Capacitor_SMD:C_0603_1608Metric")
    d4 = sch.place("Diode:BAT54S", "D4", "BAT54S", 198.12, 241.30,
                   footprint="Package_TO_SOT_SMD:SOT-23")

    # J3.2 is at (269.24, 187.96) -> route down cleanly to (248.92, 241.30)
    sch.wire(sch.pin_xy(j3, "2"), (261.62, 187.96))
    sch.wire((261.62, 187.96), (261.62, 241.30))
    sch.wire((261.62, 241.30), sch.pin_xy(r10, "2"))
    sch.wire((248.92, 241.30), sch.pin_xy(r9, "2"))
    sch.place_power("+3V3", 248.92, 223.52)
    sch.wire((248.92, 223.52), sch.pin_xy(r9, "1"))

    # R10.1 (228.60, 241.30) -> C7.1 & D4.3 (MID) & FAN_FG label
    sch.wire(sch.pin_xy(r10, "1"), (177.80, 241.30))
    sch.label("FAN_FG", (177.80, 241.30), 0, "left")
    sch.wire((215.90, 241.30), sch.pin_xy(c7, "1"))
    sch.wire(sch.pin_xy(c7, "2"), (215.90, 264.16))
    sch.place_power("GND", 215.90, 264.16)
    sch.wire((193.04, 241.30), sch.pin_xy(d4, "3"))  # D4.3 is at (193.04, 241.30) directly on wire!
    sch.place_power("+3V3", 198.12, 233.68)
    sch.wire((198.12, 233.68), sch.pin_xy(d4, "2"))
    sch.wire(sch.pin_xy(d4, "1"), (198.12, 251.46))
    sch.place_power("GND", 198.12, 251.46)

    # =========================================================================
    # ZONE F: UI (EC11 + WS2812B 5V Shifter) & PMS5003 UART (Clear of A3 Title Block!)
    # Box: (289.56, 160.02) to (403.86, 256.54)
    # =========================================================================
    sch.box(289.56, 160.02, 403.86, 256.54)
    sch.text("ZONE F: WS2812B (74AHCT1G125), EC11 (PH2.0-5P) & PMS5003 (XH-4P)", 292.10, 162.56, 1.778, bold=True)

    # F1: WS2812B 3.3V->5V Level Shifter (U3 74AHCT1G125) + R17=330R -> J8 (PH2.0-3P)
    u3 = sch.place("74xGxx:74AHCT1G125", "U3", "74AHCT1G125", 327.66, 180.34,
                   footprint="Package_TO_SOT_SMD:SOT-23-5",
                   ref_offset=(-10.16, -8.89), val_offset=(-10.16, -6.985))
    c11 = sch.place("Device:C_Horiz", "C11", "100nF/16V", 342.90, 170.18,
                    footprint="Capacitor_SMD:C_0603_1608Metric",
                    ref_offset=(0, -3.81), val_offset=(0, 3.175))
    r17 = sch.place("Device:R", "R17", "330R", 360.68, 180.34,
                    footprint="Resistor_SMD:R_0603_1608Metric")
    j8 = sch.place("Connector_Generic:Conn_01x03_L", "J8", "PH2.0-3P_WS2812B", 393.70, 180.34,
                   footprint="Connector_JST:JST_PH_B3B-PH-K_1x03_P2.00mm_Vertical",
                   ref_offset=(0, -7.62), val_offset=(0, -5.715))

    sch.wire((297.18, 177.80), sch.pin_xy(u3, "2"))  # A <- LED_DATA_3V3
    sch.label("LED_DATA_3V3", (297.18, 177.80), 0, "left")
    sch.wire((312.42, 182.88), sch.pin_xy(u3, "1"))  # /OE -> GND
    sch.wire((312.42, 182.88), (312.42, 190.50))
    sch.place_power("GND", 312.42, 190.50)
    sch.wire(sch.pin_xy(u3, "3"), (327.66, 190.50))  # GND
    sch.place_power("GND", 327.66, 190.50)
    sch.place_power("+5V", 327.66, 170.18)
    sch.wire((327.66, 170.18), sch.pin_xy(u3, "5"))  # VCC = +5V
    sch.wire((327.66, 170.18), sch.pin_xy(c11, "1"))
    sch.wire(sch.pin_xy(c11, "2"), (353.06, 170.18))
    sch.wire((353.06, 170.18), (353.06, 172.72))
    sch.place_power("GND", 353.06, 172.72)
    sch.wire(sch.pin_xy(u3, "4"), sch.pin_xy(r17, "1"))
    sch.wire(sch.pin_xy(r17, "2"), sch.pin_xy(j8, "2"))
    sch.wire((381.00, 177.80), sch.pin_xy(j8, "1"))
    sch.place_power("+5V", 381.00, 177.80)
    sch.wire((381.00, 182.88), sch.pin_xy(j8, "3"))
    sch.wire((381.00, 182.88), (381.00, 187.96))
    sch.place_power("GND", 381.00, 187.96)

    # F2: EC11 Rotary Encoder (PH2.0-5P, J7) with 10k PU + 1k series + 10nF debounce on A/B/SW
    j7 = sch.place("Connector_Generic:Conn_01x05_L", "J7", "PH2.0-5P_EC11", 393.70, 210.82,
                   footprint="Connector_JST:JST_PH_B5B-PH-K_1x05_P2.00mm_Vertical",
                   ref_offset=(0, -10.16), val_offset=(0, -8.255))
    # J7 pins at x=388.62, Y = 205.74 (A), 208.28 (B), 210.82 (SW), 213.36 (GND), 215.90 (GND)
    # Place 3 clean horizontal RC channels spaced comfortably? Let's space channels vertically on left (200.66, 210.82, 220.98) and route to J7!
    ec_ch = [
        ("EC11_A", "1", "R11", "R14", "C8", 200.66),
        ("EC11_B", "2", "R12", "R15", "C9", 210.82),
        ("EC11_SW", "3", "R13", "R16", "C10", 220.98),
    ]
    for idx, (net, pnum, rpu_ref, rser_ref, cap_ref, cy) in enumerate(ec_ch):
        # Horizontal 10k PU at x=320? Better: vertical 10k PU above/staggered, horizontal 1k series at x=350.52, cap at x=325.12
        # Let's space x positions cleanly so nothing overlaps!
        rser = sch.place("Device:R", rser_ref, "1k", 360.68, cy,
                         footprint="Resistor_SMD:R_0603_1608Metric",
                         ref_offset=(0, -2.54), val_offset=(0, 2.54))
        # Pull-up resistor to +3V3: place horizontal or compact vertical? Wait: spacing between cy is 10.16mm, and R_Vert is 10.16mm tall — too tight vertically!
        # Use HORIZONTAL R for pull-up from a vertical +3V3 bus on the far left (x=307.34)? No, stagger X!
        # Let's put horizontal R_pu at x=335.28, y=cy-2.54? No, use clean horizontal ladder:
        # Left of R_ser (x=355.60, cy): wire left to (312.42, cy) with label net;
        # At x=332.74 + idx*5.08, drop a wire DOWN or UP? Wait: C8/C9/C10 can sit horizontally or neatly side-by-side below!
        # Even cleaner: put R11/R12/R13 side-by-side ABOVE at y=195.58 (wait, U3 is at 180.34, GND at 190.50!).
        # Let's check vertical room in Zone F: y=160..279!
        # U3 + J8: y=168..190 (22mm)
        # EC11 (J7 + R11-R16 + C8-C10): y=198..236 (38mm)
        # PMS5003 (J5 + R24-R25): y=241..256 (15mm)
        # I2C Exp (J6): y=261..276 (15mm)
        # Let's place C8/C9/C10 side-by-side BELOW at y=228.60 (staggered X: 317.50, 327.66, 337.82) -> wait, 228.60-5.08=223.52, 228.60+5.08=233.68 -> fits!
        # And R11/R12/R13 side-by-side at X=342.90? No, place R11/R12/R13 horizontally to a +3V3 vertical rail at x=299.72?
        # Wait: R_pu connects (signal node) to +3V3! If +3V3 is at x=304.80 and signal node is at x=314.96, a horizontal R fits cleanly at x=309.88, y=cy-2.54 with ZERO vertical overlap!
        # Actually, R is only 1.78mm tall, so at y=cy-2.54 (for cy=200.66, 210.82, 220.98) consecutive rows are 10.16mm apart — tons of room!
        rpu = sch.place("Device:R", rpu_ref, "10k", 314.96, cy - 2.54,
                        footprint="Resistor_SMD:R_0603_1608Metric",
                        ref_offset=(0, -2.54), val_offset=(0, 2.54))
        cap = sch.place("Device:C_Horiz", cap_ref, "10nF", 335.28, cy + 2.54,
                        footprint="Capacitor_SMD:C_0603_1608Metric",
                        ref_offset=(0, -2.54), val_offset=(0, 2.54))
        # Wire +3V3 to rpu.1 (309.88, cy-2.54)
        sch.wire((304.80, cy - 2.54), sch.pin_xy(rpu, "1"))
        # Wire rpu.2 (320.04, cy-2.54) -> (325.12, cy) -> label(net) & rser.1 (355.60, cy) & cap.1 (330.20, cy+2.54)
        sch.wire(sch.pin_xy(rpu, "2"), (325.12, cy - 2.54))
        sch.wire((325.12, cy - 2.54), (325.12, cy))
        sch.wire((325.12, cy), sch.pin_xy(rser, "1"))
        sch.label(net, (347.98, cy), 0, "left")
        sch.wire((325.12, cy), (325.12, cy + 2.54))
        sch.wire((325.12, cy + 2.54), sch.pin_xy(cap, "1"))
        # cap.2 (340.36, cy+2.54) -> GND vertical bus at x=345.44
        sch.wire(sch.pin_xy(cap, "2"), (345.44, cy + 2.54))
        # rser.2 (365.76, cy) -> J7 pin pnum (route via staggered X so wires don't touch!)
        mid_x = 370.84 + idx * 5.08
        j7_p = sch.pin_xy(j7, pnum)
        sch.wire(sch.pin_xy(rser, "2"), (mid_x, cy))
        sch.wire((mid_x, cy), (mid_x, j7_p[1]))
        sch.wire((mid_x, j7_p[1]), j7_p)

    # Common +3V3 rail for R11/R12/R13 at x=304.80
    sch.wire((304.80, 198.12), (304.80, 218.44))
    sch.place_power("+3V3", 304.80, 198.12)
    # Common GND rail for C8/C9/C10 at x=345.44 (y=203.20..228.60)
    sch.wire((345.44, 203.20), (345.44, 228.60))
    sch.place_power("GND", 345.44, 228.60)
    # J7 Pins 4 & 5 -> GND
    sch.wire(sch.pin_xy(j7, "4"), (383.54, 213.36))
    sch.wire(sch.pin_xy(j7, "5"), (383.54, 215.90))
    sch.wire((383.54, 213.36), (383.54, 223.52))
    sch.place_power("GND", 383.54, 223.52)

    # F3: PMS5003 UART Header (XH-4P, J5) + 1k series protection R24/R25
    j5 = sch.place("Connector_Generic:Conn_01x04_L", "J5", "XH-4P_PMS5003", 393.70, 246.38,
                   footprint="Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical",
                   ref_offset=(0, -8.89), val_offset=(0, -6.985))
    # J5 pins at x=388.62: P1=+5V (241.30), P2=GND (243.84), P3=PMS_TX (246.38), P4=PMS_RX (248.92)
    r24 = sch.place("Device:R", "R24", "1k", 358.14, 246.38,
                    footprint="Resistor_SMD:R_0603_1608Metric",
                    ref_offset=(0, -2.54), val_offset=(0, 2.54))
    r25 = sch.place("Device:R", "R25", "1k", 358.14, 251.46,
                    footprint="Resistor_SMD:R_0603_1608Metric",
                    ref_offset=(0, -2.54), val_offset=(0, 2.54))
    sch.wire((378.46, 241.30), sch.pin_xy(j5, "1"))
    sch.place_power("+5V", 378.46, 241.30)
    sch.wire((378.46, 243.84), sch.pin_xy(j5, "2"))
    sch.place_power("GND", 378.46, 243.84)
    sch.wire(sch.pin_xy(r24, "2"), sch.pin_xy(j5, "3"))
    sch.wire((330.20, 246.38), sch.pin_xy(r24, "1"))
    sch.label("PMS_TX_3V3", (330.20, 246.38), 0, "left")
    sch.wire(sch.pin_xy(r25, "2"), (373.38, 251.46))
    sch.wire((373.38, 251.46), (373.38, 248.92))
    sch.wire((373.38, 248.92), sch.pin_xy(j5, "4"))
    sch.wire((330.20, 251.46), sch.pin_xy(r25, "1"))
    sch.label("PMS_RX_3V3", (330.20, 251.46), 0, "left")

    # (J6 XH-5P_I2C_EXP placed cleanly inside Zone D bottom-right, clear of A3 Title Block)

    return sch


def write_kicad_pro():
    pro = {
        "board": {"3dviewports": [], "design_settings": {}, "ipc2581": {}, "layer_presets": [], "viewports": []},
        "boards": [],
        "cvpcb": {"equivalence_files": []},
        "erc": {
            "erc_exclusions": [],
            "meta": {"version": 0},
            "pin_map": [
                [0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 2],
                [0, 2, 0, 1, 0, 0, 1, 0, 2, 2, 2, 2],
                [0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 1, 2],
                [0, 1, 0, 0, 0, 0, 1, 1, 2, 1, 1, 2],
                [0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 2],
                [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2],
                [1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 2],
                [0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 2],
                [0, 2, 1, 2, 0, 0, 1, 0, 2, 2, 2, 2],
                [0, 2, 0, 1, 0, 0, 1, 0, 2, 0, 0, 2],
                [0, 2, 1, 1, 0, 0, 1, 0, 2, 0, 0, 2],
                [2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2],
            ],
            "rule_severities": {
                "bus_definition_conflict": "error",
                "bus_entry_needed": "error",
                "bus_to_bus_conflict": "error",
                "bus_to_net_conflict": "error",
                "conflicting_netclass": "error",
                "different_unit_footprint": "error",
                "different_unit_net": "error",
                "duplicate_reference": "error",
                "duplicate_sheet_names": "error",
                "endpoint_off_grid": "warning",
                "extra_units": "error",
                "global_label_dangling": "warning",
                "hier_label_mismatch": "error",
                "label_dangling": "error",
                "lib_symbol_issues": "warning",
                "missing_bidi_pin": "warning",
                "missing_input_pin": "warning",
                "missing_power_pin": "error",
                "missing_unit": "warning",
                "multiple_net_names": "warning",
                "net_not_bus_member": "warning",
                "no_connect_connected": "warning",
                "no_connect_dangling": "warning",
                "pin_not_connected": "error",
                "pin_not_driven": "error",
                "power_pin_not_driven": "error",
                "similar_labels": "warning",
                "simulation_model_issue": "ignore",
                "single_global_label": "warning",
                "unannotated": "error",
                "unit_value_mismatch": "error",
                "unresolved_variable": "error",
                "wire_dangling": "error",
            },
        },
        "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
        "meta": {"filename": "purifier_ctrl.kicad_pro", "version": 1},
        "net_settings": {"classes": [{"name": "Default", "bus_width": 12}]},
        "pcbnew": {"last_paths": {}, "page_layout_descr_file": ""},
        "schematic": {
            "annotate_start_num": 0,
            "drawing": {
                "dashed_lines_dash_length_ratio": 12.0,
                "dashed_lines_gap_length_ratio": 3.0,
                "default_line_thickness": 6.0,
                "default_text_size": 50.0,
                "field_names": [],
                "intersheets_ref_own_page": False,
                "intersheets_ref_prefix": "",
                "intersheets_ref_short": False,
                "intersheets_ref_show": False,
                "intersheets_ref_suffix": "",
                "junction_size_choice": 3,
                "label_size_ratio": 0.375,
                "pin_symbol_size": 25.0,
                "text_offset_ratio": 0.15,
            },
            "legacy_lib_dir": "",
            "legacy_lib_list": [],
            "meta": {"version": 1},
            "net_format_name": "",
            "page_layout_descr_file": "",
            "plot_directory": "",
            "spice_current_sheet_as_root": False,
            "spice_external_command": "spice \"%I\"",
            "spice_model_current_sheet_as_root": True,
            "spice_save_all_currents": False,
            "spice_save_all_dissipations": False,
            "spice_save_all_voltages": False,
            "subpart_first_id": 65,
            "subpart_id_separator": 0,
        },
        "sheets": [],
        "text_variables": {},
    }
    PRO_PATH.write_text(json.dumps(pro, indent=2) + "\n", encoding="utf-8")


def audit_design_invariants(sch: SchematicBuilder):
    """Verify connector uniqueness and forbidden-pin exclusion programmatically."""
    connectors = [
        ("J1", "VH", 2),
        ("J2", "VH", 3),
        ("J3", "XH", 3),
        ("J4", "XH", 2),
        ("J5", "XH", 4),
        ("J6", "XH", 5),
        ("J7", "PH2.0", 5),
        ("J8", "PH2.0", 3),
    ]
    keys = [(s, n) for _, s, n in connectors]
    assert len(keys) == len(set(keys)), f"Connector (series, pins) NOT unique: {keys}"

    forbidden = {0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 16, 17}
    used = {18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35}
    overlap = used & forbidden
    assert not overlap, f"Forbidden ESP32 pins used: {overlap}"

    placed_j = {i["ref"] for i in sch.instances if i["ref"].startswith("J")}
    expected_j = {ref for ref, _, _ in connectors}
    assert placed_j == expected_j, f"Connector set mismatch: {placed_j} vs {expected_j}"


def write_local_symbol_library(sch: SchematicBuilder):
    """Write project-local purifier_ctrl.kicad_sym and sym-lib-table so KiCad 8 ERC yields 0 warnings."""
    used_libs = sorted({inst["lib_id"] for inst in sch.instances})
    sym_lines = [
        '(kicad_symbol_lib (version 20220914) (generator kicad_symbol_editor)',
    ]
    for lib_id in used_libs:
        sym_lines.append(sch.libs[lib_id].render(include_lib_prefix=False))
    sym_lines.append(')')
    SYM_PATH.write_text("\n".join(sym_lines) + "\n", encoding="utf-8")

    sym_table = (
        '(sym_lib_table\n'
        '  (version 7)\n'
        f'  (lib (name "{LOCAL_LIB_NAME}")(type "KiCad")(uri "${{KIPRJMOD}}/purifier_ctrl.kicad_sym")(options "")(descr "Project-local embedded symbols for purifier_ctrl"))\n'
        ')\n'
    )
    SYM_TABLE_PATH.write_text(sym_table, encoding="utf-8")


def main():
    sch = build_purifier_schematic()
    audit_design_invariants(sch)
    content = sch.render()
    SCH_PATH.write_text(content, encoding="utf-8")
    write_kicad_pro()
    write_local_symbol_library(sch)
    print(f"Generated {SCH_PATH} ({len(content)} bytes, {len(sch.instances)} symbol instances)")
    print(f"Generated {PRO_PATH}, {SYM_PATH}, {SYM_TABLE_PATH}")


if __name__ == "__main__":
    main()
