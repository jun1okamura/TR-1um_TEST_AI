#!/usr/bin/env python3
"""
TR-1um_TEST_AI (Intel 4004 + custom/SRAM128) Custom Floorplan, OpenROAD RePlAce/DPO
Placement, 2-Level Balanced CTS, OpenROAD 2-Metal P&R, SRAM Placement Optimizer,
and OpenSTA Timing Evaluator.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

from config_loader import load_design_and_pdk
from tr1um_place import fill_gap_no_fill1, parse_gate_verilog
from tr1um_prep_views import ensure_pdk_views

DBU = 1000
SITE_W = 5.4
TRACK_OFFSET = 2.7
ROW_H = 59.4
CORE_W = 1840.0
CORE_H = 1840.0

SRAM_W = 1166.1
SRAM_H = 185.6
SRAM_FOREIGN_X = 82.1
SRAM_FOREIGN_Y = 90.1

# Left & Right TAP2 columns (matching design-spec.md: 左右 TAP2・SRAM128・標準セル行)
WEST_TAP_X = 21.6
EAST_TAP_X = 1809.0
ROW_START_X = 32.4    # right of West TAP2 (21.6 + 10.8)
ROW_SITES = 329       # 329 * 5.4 = 1776.6 -> ends at 1809.0 (left of East TAP2)


def snap_grid(val: float, grid: float = SITE_W) -> float:
    return round(round(val / grid) * grid, 4)


def prepare_custom_tech_lef(work_dir: Path) -> Path:
    """
    Create a TR-1um IP62-DRC-clean OpenROAD tech LEF under output/work/:
      - METAL1: WIDTH 1.8, SPACING 1.5 (IP62 min 1.8/1.4), Y-pitch = 4.2 um (OFFSET 2.1)
        -> V1 pad (3.4) to adjacent M1 wire (1.8) clearance = 4.2 - 1.7 - 0.9 = 1.6 >= 1.5 um!
        -> ZERO via-to-wire track blocking AND +28.6% more M1 tracks than 5.4 um!
      - METAL2: WIDTH 3.0, SPACING 2.0 (IP62 min 3.0/2.0), X-pitch = 5.4 um (aligns 1:1 with stdcell pins)
      - VIA1 V1_1x1: exact IP62 1.4x1.4 cut, 1.0 um M1/M2 enclosure (3.4x3.4 pads)
    Never modifies pdk/.
    """
    src = ROOT / "pdk/profiles/tr1um_collateral/openroad/TR-1um_tech_clean.lef"
    dst = work_dir / "TR-1um_tech_4p2m1.lef"
    txt = src.read_text(encoding="utf-8")
    txt = txt.replace(
        "LAYER METAL1\n  TYPE ROUTING ;\n  DIRECTION HORIZONTAL ;\n  PITCH 5.4 ;\n  OFFSET 2.7 ;\n  WIDTH 2.0 ;\n  SPACING 1.6 ;",
        "LAYER METAL1\n  TYPE ROUTING ;\n  DIRECTION HORIZONTAL ;\n  PITCH 4.2 ;\n  OFFSET 2.1 ;\n  WIDTH 1.8 ;\n  SPACING 1.5 ;",
    )
    txt = txt.replace(
        "LAYER METAL2\n  TYPE ROUTING ;\n  DIRECTION VERTICAL ;\n  PITCH 5.4 ;\n  OFFSET 2.7 ;\n  WIDTH 3.4 ;\n  SPACING 2.0 ;",
        "LAYER METAL2\n  TYPE ROUTING ;\n  DIRECTION VERTICAL ;\n  PITCH 5.4 ;\n  OFFSET 2.7 ;\n  WIDTH 3.0 ;\n  SPACING 2.0 ;",
    )
    dst.write_text(txt, encoding="utf-8")
    return dst


def prepare_sram_openroad_lef(work_dir: Path) -> Path:
    """
    Convert custom/SRAM128/SRAM128.lef for OpenROAD:
      - Strip tech MANUFACTURINGGRID header (defined in TR-1um_tech_clean.lef)
      - Rename M1/M2 -> METAL1/METAL2
      - Replace ~1000 fragmented OBS polygons with clean solid METAL1 & METAL2
        obstruction boxes clear of all 15 edge M1 signal pins so GRT/DRT never
        attempts to route over SRAM128 internal arrays (50x faster & 0 macro shorts).
    """
    src = ROOT / "custom/SRAM128/SRAM128.lef"
    dst = work_dir / "SRAM128_openroad.lef"
    txt = src.read_text(encoding="utf-8")
    txt = re.sub(r"^\s*MANUFACTURINGGRID\s+[^;]+;\s*\n", "", txt, flags=re.MULTILINE)
    txt = re.sub(r"\bLAYER\s+M1\b", "LAYER METAL1", txt)
    txt = re.sub(r"\bLAYER\s+M2\b", "LAYER METAL2", txt)
    # Exact edge METAL1 OBS guarding all non-pin border regions of SRAM128 so DRT always
    # exits the 15 M1 edge pins straight outward (prevents M1.S1 inside SRAM128 border!).
    west_pin_ys = [(0.0, 8.8), (21.4, 24.8), (33.4, 36.8), (45.4, 48.8), (57.4, 60.8),
                   (85.6, 89.0), (99.6, 103.0), (119.6, 123.0), (139.6, 143.0), (159.6, 163.0), (176.8, 185.6)]
    east_pin_ys = [(0.0, 8.8), (23.4, 26.8), (48.2, 51.6),
                   (104.8, 108.2), (124.8, 128.2), (144.8, 148.2), (164.8, 168.2), (176.8, 185.6)]
    m1_obs_lines = ["            RECT 6.000 0.000 1161.100 185.600 ;"]
    for i in range(len(west_pin_ys) - 1):
        y1 = west_pin_ys[i][1] + 1.6
        y2 = west_pin_ys[i + 1][0] - 1.6
        if y2 > y1 + 0.2:
            m1_obs_lines.append(f"            RECT 0.000 {y1:.3f} 6.000 {y2:.3f} ;")
    for i in range(len(east_pin_ys) - 1):
        y1 = east_pin_ys[i][1] + 1.6
        y2 = east_pin_ys[i + 1][0] - 1.6
        if y2 > y1 + 0.2:
            m1_obs_lines.append(f"            RECT 1161.100 {y1:.3f} 1166.100 {y2:.3f} ;")
    obs_clean = (
        "    OBS\n"
        "        LAYER METAL1 ;\n"
        + "\n".join(m1_obs_lines) + "\n"
        "        LAYER METAL2 ;\n"
        "            RECT 0.000 0.000 1166.100 185.600 ;\n"
        "    END\n"
        "END SRAM128\n"
    )
    txt = re.sub(r"    OBS\n.*?END SRAM128\n", obs_clean, txt, flags=re.DOTALL)
    dst.write_text(txt, encoding="utf-8")
    return dst


def compute_floorplan(sram_y_mode: str, sram_x_mode: str, num_rows: int = 12) -> dict[str, Any]:
    """
    Compute non-overlapping Y coordinates for `num_rows` stdcell rows + SRAM128 band
    within usable core Y [27.0, 1782.0] um.
    """
    y_min = 32.4
    y_max = 1776.6

    if sram_x_mode == "west":
        sram_x = 108.0
    elif sram_x_mode == "east":
        sram_x = 561.6
    else:  # center
        sram_x = 334.8

    sram_band_h = 237.6  # 27.0 + 185.6 + 25.0 = 237.6 (44 * 5.4)

    if sram_y_mode == "top":
        n_below, n_above = num_rows, 0
    elif sram_y_mode == "bot":
        n_below, n_above = 0, num_rows
    elif sram_y_mode == "mid":
        n_below = num_rows // 2
        n_above = num_rows - n_below
    elif sram_y_mode == "mid_hi":
        n_below = (num_rows * 2) // 3
        n_above = num_rows - n_below
    elif sram_y_mode == "mid_lo":
        n_below = num_rows // 3
        n_above = num_rows - n_below
    else:
        raise ValueError(f"Unknown sram_y_mode: {sram_y_mode}")

    if n_below > 0 and n_above > 0:
        raw_pitch = (y_max - y_min - sram_band_h - 2 * ROW_H) / (num_rows - 2)
        pitch = round(math.floor(raw_pitch / SITE_W) * SITE_W, 4)
        total_span = (num_rows - 2) * pitch + 2 * ROW_H + sram_band_h
        y0 = snap_grid(y_min + (y_max - y_min - total_span) / 2.0)
        row_ys_below = [round(y0 + i * pitch, 4) for i in range(n_below)]
        sram_band_y = round(row_ys_below[-1] + ROW_H, 4)
        sram_y = snap_grid(sram_band_y + 27.0)
        y_above_start = round(sram_band_y + sram_band_h, 4)
        row_ys_above = [round(y_above_start + i * pitch, 4) for i in range(n_above)]
        row_ys = row_ys_below + row_ys_above
    elif n_above == 0:  # TOP
        raw_pitch = (y_max - y_min - sram_band_h - ROW_H) / (num_rows - 1)
        pitch = round(math.floor(raw_pitch / SITE_W) * SITE_W, 4)
        total_span = (num_rows - 1) * pitch + ROW_H + sram_band_h
        y0 = snap_grid(y_min + (y_max - y_min - total_span) / 2.0)
        row_ys = [round(y0 + i * pitch, 4) for i in range(num_rows)]
        sram_band_y = round(row_ys[-1] + ROW_H, 4)
        sram_y = snap_grid(sram_band_y + 27.0)
    else:  # BOT
        raw_pitch = (y_max - y_min - sram_band_h - ROW_H) / (num_rows - 1)
        pitch = round(math.floor(raw_pitch / SITE_W) * SITE_W, 4)
        total_span = (num_rows - 1) * pitch + ROW_H + sram_band_h
        y0 = snap_grid(y_min + (y_max - y_min - total_span) / 2.0)
        sram_y = snap_grid(y0 + 27.0)
        y_above_start = round(y0 + sram_band_h, 4)
        row_ys = [round(y_above_start + i * pitch, 4) for i in range(num_rows)]

    assert sram_y >= 27.0 and sram_y + SRAM_H <= 1782.0, f"SRAM out of bounds: {sram_y}"
    for ry in row_ys:
        assert ry >= 27.0 and ry + ROW_H <= 1782.0, f"Row out of bounds: {ry}"
        assert ry + ROW_H <= sram_y - 16.0 or ry >= sram_y + SRAM_H + 16.0, f"Row {ry} too close to SRAM {sram_y}"

    return {
        "sram_y_mode": sram_y_mode,
        "sram_x_mode": sram_x_mode,
        "sram_x": sram_x,
        "sram_y": sram_y,
        "num_rows": num_rows,
        "row_pitch": pitch,
        "row_ys": row_ys,
        "total_sites": num_rows * ROW_SITES,
    }


def pick_channel_track_y(target_y: float, row_ys: list[float], sram_y: float, y_min: float, y_max: float, exclude_ys: set[float]) -> float:
    m1_pitch, m1_off = 4.2, 2.1
    k_lo = math.ceil((y_min - m1_off) / m1_pitch)
    k_hi = math.floor((y_max - m1_off) / m1_pitch)
    tracks = [round(m1_off + k * m1_pitch, 4) for k in range(k_lo, k_hi + 1)]
    sram_pwr_bands = [(sram_y - 5.4, sram_y + 16.2), (sram_y + 170.0, sram_y + 192.0)]

    for clearance in (10.8, 8.1, 5.4):
        valid = []
        for yt in tracks:
            if any(abs(yt - ey) < 5.0 for ey in exclude_ys):
                continue
            if any(ry - clearance < yt < ry + ROW_H + clearance for ry in row_ys):
                continue
            if any(lo <= yt <= hi for lo, hi in sram_pwr_bands):
                continue
            valid.append(yt)
        if valid:
            return min(valid, key=lambda yt: (abs(yt - target_y), yt))
    raise ValueError(f"No safe M1 track near y={target_y} in [{y_min}, {y_max}]")


def build_core_pins(fp: dict[str, Any]) -> tuple[list[dict[str, Any]], dict[str, tuple[float, float]]]:
    row_ys = fp["row_ys"]
    sram_y = fp["sram_y"]
    pins: list[dict[str, Any]] = []
    centers: dict[str, tuple[float, float]] = {}

    def add_pin(name: str, direction: str, layer: str, x1: float, y1: float, x2: float, y2: float, meta: dict[str, Any]):
        pins.append({
            "name": name, "direction": direction, "layer": layer,
            "x1": x1, "y1": y1, "x2": x2, "y2": y2, **meta,
        })
        centers[name] = ((x1 + x2) / 2.0, (y1 + y2) / 2.0)

    # North pins (M2, y = 1795..1815)
    add_pin("clk",    "INPUT",  "METAL2", 648.3,  1795.0, 651.7,  1815.0, {"pad": "P1",  "edge": "N", "kind": "IN"})
    add_pin("sync",   "OUTPUT", "METAL2", 298.3,  1795.0, 301.7,  1815.0, {"pad": "P2",  "edge": "N", "kind": "OUT"})
    add_pin("cm_rom", "OUTPUT", "METAL2", 1538.3, 1795.0, 1541.7, 1815.0, {"pad": "P15", "edge": "N", "kind": "OUT"})

    # South pins (M2, y = 16..25)
    add_pin("rst",    "INPUT",  "METAL2", 388.3,  16.0,   391.7,  25.0,   {"pad": "P7",  "edge": "S", "kind": "IN"})
    add_pin("d_oe",   "OUTPUT", "METAL2", 1098.3, 16.0,   1101.7, 25.0,   {"pad": "P9",  "edge": "S", "kind": "OUT"})
    add_pin("test",   "INPUT",  "METAL2", 1448.3, 16.0,   1451.7, 25.0,   {"pad": "P10", "edge": "S", "kind": "IN"})

    # West bidirectional pads P6..P3 -> D[0..3]
    west_used: set[float] = set()
    west_specs = [
        (0, "P6", 390.0,  300.0,  340.0,  (355.0,  510.0),  (250.0,  325.0)),
        (1, "P5", 650.0,  740.0,  700.0,  (540.0,  685.0),  (715.0,  890.0)),
        (2, "P4", 1190.0, 1100.0, 1140.0, (1155.0, 1320.0), (960.0,  1125.0)),
        (3, "P3", 1450.0, 1540.0, 1500.0, (1340.0, 1485.0), (1515.0, 1745.0)),
    ]
    for bit, pad, in_y, out_y, hiz_y, in_band, out_band in west_specs:
        ty_in = pick_channel_track_y(in_y, row_ys, sram_y, in_band[0], in_band[1], west_used)
        west_used.add(ty_in)
        add_pin(f"d_in[{bit}]", "INPUT", "METAL1", 37.0, round(ty_in - 1.0, 4), 47.0, round(ty_in + 1.0, 4),
                {"pad": pad, "edge": "W", "kind": "BIDIR_IN", "pad_y": in_y, "pin_y": ty_in})

        ty_out = pick_channel_track_y(out_y, row_ys, sram_y, out_band[0], out_band[1], west_used)
        west_used.add(ty_out)
        add_pin(f"d_out[{bit}]", "OUTPUT", "METAL1", 37.0, round(ty_out - 1.0, 4), 47.0, round(ty_out + 1.0, 4),
                {"pad": pad, "edge": "W", "kind": "BIDIR_OUT", "pad_y": out_y, "pin_y": ty_out})

    # Shared West d_hiz core pin tapping into the vertical M2 d_hiz bus (x=6.0..9.4, y=340..1500)
    ty_hiz = pick_channel_track_y(925.0, row_ys, sram_y, 780.0, 1050.0, west_used)
    west_used.add(ty_hiz)
    add_pin("d_hiz", "OUTPUT", "METAL1", 37.0, round(ty_hiz - 1.0, 4), 47.0, round(ty_hiz + 1.0, 4),
            {"pad": "P3_P6_HIZ", "edge": "W", "kind": "HIZ_BUS", "pad_y": ty_hiz, "pin_y": ty_hiz})

    # East output pads P11..P14 -> cm_ram[0..3]
    east_used: set[float] = set()
    east_specs = [
        (0, "P11", 300.0,  (250.0,  500.0)),
        (1, "P12", 740.0,  (550.0,  890.0)),
        (2, "P13", 1100.0, (950.0,  1290.0)),
        (3, "P14", 1540.0, (1350.0, 1750.0)),
    ]
    for bit, pad, out_y, band in east_specs:
        ty_out = pick_channel_track_y(out_y, row_ys, sram_y, band[0], band[1], east_used)
        east_used.add(ty_out)
        add_pin(f"cm_ram[{bit}]", "OUTPUT", "METAL1", 1793.0, round(ty_out - 1.0, 4), 1803.0, round(ty_out + 1.0, 4),
                {"pad": pad, "edge": "E", "kind": "OUT", "pad_y": out_y, "pin_y": ty_out})

    return pins, centers


def load_netlist(syn_v_path: Path):
    raw_instances, _ = parse_gate_verilog(syn_v_path)
    sram_inst = None
    std_instances: list[tuple[str, str, dict[str, str]]] = []
    for ctype, iname, pmap in raw_instances:
        if ctype == "SRAM128":
            flat_pmap: dict[str, str] = {}
            for pin, val in pmap.items():
                if val.startswith("{") and val.endswith("}"):
                    elems = [e.strip().lstrip("\\").strip() for e in val[1:-1].split(",")]
                    for idx, elem in enumerate(reversed(elems)):
                        flat_pmap[f"{pin}[{idx}]"] = elem
                else:
                    flat_pmap[pin] = val
            sram_inst = (ctype, iname, flat_pmap)
        else:
            std_instances.append((ctype, iname, dict(pmap)))
    assert sram_inst is not None
    return std_instances, sram_inst


def write_def_file(
    path: Path,
    fp: dict[str, Any],
    core_pins: list[dict[str, Any]],
    pin_centers: dict[str, tuple[float, float]],
    components: list[tuple[str, str, str, int | None, int | None, str]],
    active_nets: list[tuple[str, list[str]]],
    include_blockages: bool = True,
) -> None:
    """Write an OpenROAD DEF file. components: (iname, ctype, status 'FIXED'|'PLACED'|'UNPLACED', x, y, orient)."""
    die_w_dbu = int(round(CORE_W * DBU))
    die_h_dbu = int(round(CORE_H * DBU))
    pitch_x_dbu = int(round(SITE_W * DBU))       # 5400 nm (METAL2 / stdcell site pitch)
    offset_x_dbu = int(round(TRACK_OFFSET * DBU))# 2700 nm
    pitch_m1_dbu = 4200                          # 4.2 um via-safe METAL1 track pitch (IP62-clean!)
    offset_m1_dbu = 2100                         # 2.1 um
    num_tracks_x = (die_w_dbu - offset_x_dbu) // pitch_x_dbu
    num_tracks_y_m2 = (die_h_dbu - offset_x_dbu) // pitch_x_dbu
    num_tracks_y_m1 = (die_h_dbu - offset_m1_dbu) // pitch_m1_dbu
    row_start_dbu = int(round(ROW_START_X * DBU))

    lines = [
        "VERSION 5.8 ;",
        'DIVIDERCHAR "/" ;',
        'BUSBITCHARS "[]" ;',
        "DESIGN c4004_core ;",
        f"UNITS DISTANCE MICRONS {DBU} ;",
        f"DIEAREA ( 0 0 ) ( {die_w_dbu} {die_h_dbu} ) ;",
        "",
    ]
    for r, ry in enumerate(fp["row_ys"]):
        ry_dbu = int(round(ry * DBU))
        lines.append(f"ROW ROW_{r} TR1UM {row_start_dbu} {ry_dbu} N DO {ROW_SITES} BY 1 STEP {pitch_x_dbu} 0 ;")
    lines.append("")
    lines.append(f"TRACKS X {offset_x_dbu} DO {num_tracks_x} STEP {pitch_x_dbu} LAYER METAL1 ;")
    lines.append(f"TRACKS Y {offset_m1_dbu} DO {num_tracks_y_m1} STEP {pitch_m1_dbu} LAYER METAL1 ;")
    lines.append(f"TRACKS X {offset_x_dbu} DO {num_tracks_x} STEP {pitch_x_dbu} LAYER METAL2 ;")
    lines.append(f"TRACKS Y {offset_x_dbu} DO {num_tracks_y_m2} STEP {pitch_x_dbu} LAYER METAL2 ;")
    lines.append("")

    lines.append(f"COMPONENTS {len(components)} ;")
    for iname, ctype, status, x, y, orient in components:
        if status == "UNPLACED":
            lines.append(f"  - {iname} {ctype} ;")
        else:
            lines.append(f"  - {iname} {ctype} + {status} ( {x} {y} ) {orient} ;")
    lines.append("END COMPONENTS")
    lines.append("")

    lines.append(f"PINS {len(core_pins)} ;")
    for p in core_pins:
        px = int(round(((p["x1"] + p["x2"]) / 2.0) * DBU))
        py = int(round(((p["y1"] + p["y2"]) / 2.0) * DBU))
        rx1 = int(round((p["x1"] - (p["x1"] + p["x2"]) / 2.0) * DBU))
        ry1 = int(round((p["y1"] - (p["y1"] + p["y2"]) / 2.0) * DBU))
        rx2 = int(round((p["x2"] - (p["x1"] + p["x2"]) / 2.0) * DBU))
        ry2 = int(round((p["y2"] - (p["y1"] + p["y2"]) / 2.0) * DBU))
        lines.append(f"  - {p['name']} + NET {p['name']} + DIRECTION {p['direction']} + USE SIGNAL")
        lines.append(f"    + LAYER {p['layer']} ( {rx1} {ry1} ) ( {rx2} {ry2} )")
        lines.append(f"    + FIXED ( {px} {py} ) N ;")
    lines.append("END PINS")
    lines.append("")

    if include_blockages:
        sx_dbu = int(round(fp["sram_x"] * DBU))
        sy_dbu = int(round(fp["sram_y"] * DBU))
        sram_right_dbu = int(round((fp["sram_x"] + SRAM_W) * DBU))
        hiz_y_dbu = int(round(pin_centers["d_hiz"][1] * DBU))
        blockages = [
            ("METAL2", 6000,    0,       9400,    1840000),  # West d_hiz M2 bus
            ("METAL2", 22600,   0,       31400,   1840000),  # West TAP2 VDD/VSS M2 straps
            ("METAL2", 1810000, 0,       1818800, 1840000),  # East TAP2 VDD/VSS M2 straps
            ("METAL2", 0,       0,       1840000, 2500),     # South OSS_FRAME M2 VSS ring keepout
            ("METAL2", 0,       1837500, 1840000, 1840000),  # North OSS_FRAME M2 VSS ring keepout
            ("METAL1", 0,       0,       19000,   1840000),  # West pad M1 jog strip
            ("METAL1", 1822000, 0,       1840000, 1840000),  # East pad M1 jog & VSS bridge strip
            ("METAL1", 0,       1825000, 1840000, 1840000),  # North M1 VDD bus
            ("METAL1", 0,       0,       1840000, 15000),    # South M1 VDD bus & pad stubs
            # Protect SRAM128 4-corner horizontal M1 VDD/VSS trunks
            ("METAL1", 21000,   sy_dbu - 1600,          sx_dbu + 1000,          sy_dbu + 10400),
            ("METAL1", 21000,   sy_dbu + 175200,        sx_dbu + 1000,          sy_dbu + 187200),
            ("METAL1", sram_right_dbu - 1000, sy_dbu - 1600,   1820000,         sy_dbu + 10400),
            ("METAL1", sram_right_dbu - 1000, sy_dbu + 175200, 1820000,         sy_dbu + 187200),
            # Protect d_hiz M1 tap from West M2 bus (x=6..9.4) to core pin (x=37..47)
            ("METAL1", 0,       hiz_y_dbu - 3000,       37000,                  hiz_y_dbu + 3000),
        ]
        lines.append(f"BLOCKAGES {len(blockages)} ;")
        for lay, bx1, by1, bx2, by2 in blockages:
            lines.append(f"  - LAYER {lay} RECT ( {bx1} {by1} ) ( {bx2} {by2} ) ;")
        lines.append("END BLOCKAGES")
        lines.append("")

    lines.append(f"NETS {len(active_nets)} ;")
    for net, conns in active_nets:
        lines.append(f"  - {net} " + " ".join(conns) + " ;")
    lines.append("END NETS")
    lines.append("")
    lines.append("END DESIGN")
    lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def parse_def_components(def_path: Path) -> dict[str, tuple[str, int, int, str]]:
    """Return {inst_name: (cell_type, x_dbu, y_dbu, orient)}."""
    text = def_path.read_text(encoding="utf-8")
    comp_sec = text.split("COMPONENTS ")[1].split("END COMPONENTS")[0]
    comps: dict[str, tuple[str, int, int, str]] = {}
    for line in comp_sec.splitlines():
        s = line.strip()
        if s.startswith("- "):
            parts = s.split()
            iname, ctype = parts[1], parts[2]
            if "(" in parts:
                idx = parts.index("(")
                x, y, orient = int(parts[idx + 1]), int(parts[idx + 2]), parts[idx + 4]
                comps[iname] = (ctype, x, y, orient)
    return comps


def build_nets_list(std_instances, sram_inst, pin_name_set: set[str]) -> list[tuple[str, list[str]]]:
    all_nets: dict[str, list[tuple[str, str]]] = defaultdict(list)
    for _, iname, pmap in std_instances:
        for pin, net in pmap.items():
            all_nets[net].append((iname, pin))
    for pin, net in sram_inst[2].items():
        all_nets[net].append((sram_inst[1], pin))
    active = []
    for net in sorted(set(all_nets.keys()) | pin_name_set):
        conns = []
        if net in pin_name_set:
            conns.append(f"( PIN {net} )")
        for iname, pname in all_nets.get(net, []):
            conns.append(f"( {iname} {pname} )")
        if len(conns) >= 2:
            active.append((net, conns))
    return active


def legalize_row_no_fill1(row_items: list[tuple[str, str, int, int]]) -> list[tuple[str, str, int, int]]:
    """
    Given [(iname, ctype, start_site, w_sites)] sorted by start_site within [0, ROW_SITES),
    spread cells gently into available row spare sites (providing vertical M2 feedthrough
    channels via FILL2/FILL3 gaps between cells!) while guaranteeing ZERO 1-site gaps
    (FILL1 == 0).
    """
    if not row_items:
        return []
    items = [list(it) for it in sorted(row_items, key=lambda x: x[2])]
    total_w = sum(it[3] for it in items)
    spare = ROW_SITES - total_w
    assert spare == 0 or spare >= 2, f"Row spare={spare} cannot avoid FILL1"

    # Distribute discrete >=2-site M2 feedthrough channels evenly between cells!
    # Every 2-site FILL2 gap gives 2 unobstructed vertical METAL2 routing tracks through the row.
    if spare >= 4 and len(items) >= 2:
        n = len(items)
        # Number of 2-site (or 3-site) feedthrough slots to place across the (n+1) inter-cell gaps
        n_pairs = spare // 2
        rem = spare - 2 * n_pairs
        # Distribute n_pairs evenly across gaps 0..n (with slight preference for interior gaps 1..n-1)
        gaps = [0] * (n + 1)
        for k in range(n_pairs):
            g_idx = 1 + int(round((k + 0.5) * (n - 1) / n_pairs)) if n_pairs <= (n - 1) else int(round((k + 0.5) * (n + 1) / n_pairs))
            g_idx = max(0, min(n, g_idx))
            gaps[g_idx] += 2
        if rem == 1:
            # Add the remaining 1 site to any existing >=2 gap so it becomes >=3 (FILL3, never FILL1!)
            for g_idx in range(n + 1):
                if gaps[g_idx] >= 2:
                    gaps[g_idx] += 1
                    break
        cur = gaps[0]
        for idx, it in enumerate(items):
            it[2] = cur
            cur += it[3] + gaps[idx + 1]
        assert cur == ROW_SITES
        return [(it[0], it[1], it[2], it[3]) for it in items]

    # Clamp left-to-right (enforcing min 0 overlap)
    cur = 0
    for it in items:
        if it[2] < cur:
            it[2] = cur
        cur = it[2] + it[3]
    if cur > ROW_SITES:
        cur = ROW_SITES
        for it in reversed(items):
            if it[2] + it[3] > cur:
                it[2] = cur - it[3]
            cur = it[2]
    assert items[0][2] >= 0 and items[-1][2] + items[-1][3] <= ROW_SITES

    # Fix any 1-site gaps left-to-right
    if items[0][2] == 1:
        items[0][2] = 0
    for i in range(len(items) - 1):
        end_i = items[i][2] + items[i][3]
        gap = items[i + 1][2] - end_i
        if gap == 1:
            items[i + 1][2] -= 1
    trail = ROW_SITES - (items[-1][2] + items[-1][3])
    if trail == 1:
        prev_end = (items[-2][2] + items[-2][3]) if len(items) >= 2 else 0
        if items[-1][2] - prev_end != 0:
            items[-1][2] += 1
        else:
            k = len(items) - 1
            while k > 0 and items[k][2] == items[k - 1][2] + items[k - 1][3]:
                k -= 1
            prev_end_k = (items[k - 1][2] + items[k - 1][3]) if k > 0 else 0
            if items[k][2] - prev_end_k >= 1:
                for m in range(k, len(items)):
                    items[m][2] += 1
            else:
                raise RuntimeError("Row has only 1 total empty site!")

    prev = 0
    for it in items:
        g = it[2] - prev
        assert g == 0 or g >= 2, f"Remaining 1-site gap before {it[0]}: {g}"
        prev = it[2] + it[3]
    assert ROW_SITES - prev == 0 or ROW_SITES - prev >= 2
    return [(it[0], it[1], it[2], it[3]) for it in items]


def run_place_cts_route_sta(
    wdir: Path,
    syn_v: Path,
    cell_info: dict[str, Any],
    fp: dict[str, Any],
    views: dict[str, Path],
    pdk: dict[str, Any],
    clock_period_ns: float = 100.0,
    threads: int = 12,
) -> dict[str, Any]:
    wdir.mkdir(parents=True, exist_ok=True)
    sram_lef = prepare_sram_openroad_lef(wdir)
    core_pins, pin_centers = build_core_pins(fp)
    pin_name_set = {p["name"] for p in core_pins}
    std_instances, sram_inst = load_netlist(syn_v)

    tech_lef = prepare_custom_tech_lef(wdir)
    grt_lef  = views["grt_cells_lef"]
    drt_lef  = views["drt_cells_lef"]
    sc_lib   = ROOT / pdk["views"]["liberty"]
    sram_lib = ROOT / "custom/SRAM128/SRAM128.lib"

    # -------------------------------------------------------------------------
    # Stage A: OpenROAD Global Placement (RePlAce routability-driven) + DPO
    # -------------------------------------------------------------------------
    init_def = wdir / "c4004_init.def"
    gp_def   = wdir / "c4004_gp.def"
    init_comps = [(sram_inst[1], "SRAM128", "FIXED", int(round(fp["sram_x"] * DBU)), int(round(fp["sram_y"] * DBU)), "N")]
    for ctype, iname, _ in std_instances:
        init_comps.append((iname, ctype, "UNPLACED", None, None, "N"))
    init_nets = build_nets_list(std_instances, sram_inst, pin_name_set)
    write_def_file(init_def, fp, core_pins, pin_centers, init_comps, init_nets, include_blockages=True)

    gp_tcl = wdir / "run_gp.tcl"
    gp_tcl.write_text(f"""
read_lef "{tech_lef}"
read_lef "{drt_lef}"
read_lef "{sram_lef}"
read_def "{init_def}"
set_routing_layers -signal METAL1-METAL2
global_placement -density 0.65 -overflow 0.12
write_def "{gp_def}"
exit
""", encoding="utf-8")
    p_gp = subprocess.run(["openroad", "-exit", str(gp_tcl)], capture_output=True, text=True)
    (wdir / "gp.log").write_text(p_gp.stdout + p_gp.stderr, encoding="utf-8")
    if p_gp.returncode != 0 or not gp_def.is_file():
        return {"status": "GP_FAIL", "openroad_drc": 999999}

    # -------------------------------------------------------------------------
    # Stage B: Snap RePlAce (x, y) to TR-1um Rows + 2-Level Balanced CTS + FILL3/2
    # -------------------------------------------------------------------------
    gp_comps = parse_def_components(gp_def)
    clk_buf_net = next(pmap["Y"] for _, iname, pmap in std_instances if iname == "u_bufth_clk")

    row_ys = fp["row_ys"]
    row_start_dbu = int(round(ROW_START_X * DBU))
    pitch_dbu = int(round(SITE_W * DBU))

    # Snap every stdcell from RePlAce (gp_x, gp_y) to nearest TR-1um row with capacity
    row_used: dict[int, int] = defaultdict(int)
    row_buckets: dict[int, list[tuple[str, str, int, int]]] = defaultdict(list)
    inst_row_map: dict[str, int] = {}

    # Sort larger cells first (FFs first) so FFs stay at their exact RePlAce row!
    def gp_sort_key(item):
        ctype, iname, _ = item
        w = int(round(cell_info[ctype]["sites"]))
        _, x, y, _ = gp_comps[iname]
        return (-w, y, x)

    for ctype, iname, _ in sorted(std_instances, key=gp_sort_key):
        _, gx, gy, _ = gp_comps[iname]
        gy_um = gy / DBU
        w_sites = int(round(cell_info[ctype]["sites"]))
        s_target = max(0, min(ROW_SITES - w_sites, int(round((gx - row_start_dbu) / pitch_dbu))))

        # Reserve 12 sites per row (for CTS + RST + HFN buffers + >=2 spare sites for FILL3/FILL2)
        cands = []
        for r, ry in enumerate(row_ys):
            if row_used[r] + w_sites <= ROW_SITES - 12:
                dy = abs((ry + ROW_H / 2.0) - (gy_um + ROW_H / 2.0))
                # Gentle utilization balance penalty so no row overflows 2-metal tracks
                cands.append((dy + row_used[r] * 0.15, r))
        if not cands:
            raise RuntimeError(f"Row capacity exceeded placing {iname} ({ctype})")
        cands.sort()
        best_r = cands[0][1]
        row_buckets[best_r].append((iname, ctype, s_target, w_sites))
        row_used[best_r] += w_sites
        inst_row_map[iname] = best_r

    # 2-Level Balanced CTS Insertion:
    #   u_bufth_clk.Y (clk_buf) -> u_cts_root (BUF_X2) -> u_cts_r<r> (BUF_X2 per row) -> FF.CK
    ff_rows: dict[int, list[tuple[str, int]]] = defaultdict(list)
    inst_pmap_by_name = {iname: pmap for _, iname, pmap in std_instances}
    for ctype, iname, pmap in std_instances:
        if "DFF" in ctype and pmap.get("CK") == clk_buf_net:
            r = inst_row_map[iname]
            _, gx, _, _ = gp_comps[iname]
            ff_rows[r].append((iname, gx))

    cts_buf_cell = "tr1um_os_sc_11t__BUF_X2"
    cts_w = int(round(cell_info[cts_buf_cell]["sites"]))
    cts_instances: list[tuple[str, str, dict[str, str]]] = []

    all_ff_xs = [x for lst in ff_rows.values() for _, x in lst]
    all_ff_rs = sorted(ff_rows.keys())
    root_r = all_ff_rs[len(all_ff_rs) // 2]
    root_s = max(0, min(ROW_SITES - cts_w, int(round(((sum(all_ff_xs) / len(all_ff_xs)) - row_start_dbu) / pitch_dbu))))
    cts_root_net = "clk_cts_trunk"
    cts_instances.append((cts_buf_cell, "u_cts_root", {"A": clk_buf_net, "Y": cts_root_net}))
    row_buckets[root_r].append(("u_cts_root", cts_buf_cell, root_s, cts_w))
    row_used[root_r] += cts_w

    # Per-row CTS leaf buffers placed at horizontal center of each row's FFs
    for r in all_ff_rs:
        leaf_net = f"clk_cts_r{r}"
        leaf_name = f"u_cts_r{r}"
        avg_x = sum(x for _, x in ff_rows[r]) / len(ff_rows[r])
        leaf_s = max(0, min(ROW_SITES - cts_w, int(round((avg_x - row_start_dbu) / pitch_dbu))))
        cts_instances.append((cts_buf_cell, leaf_name, {"A": cts_root_net, "Y": leaf_net}))
        row_buckets[r].append((leaf_name, cts_buf_cell, leaf_s, cts_w))
        row_used[r] += cts_w
        for ff_name, _ in ff_rows[r]:
            inst_pmap_by_name[ff_name]["CK"] = leaf_net

    # Regional RSTB buffering (3 balanced Y-regions -> breaks fanout-59 rst_n with only 3 BUF_X2!)
    rst_n_net = None
    for ctype, iname, pmap in std_instances:
        if "DFF" in ctype and pmap.get("RSTB") in ("rst_n", "rst_sync2_n"):
            rst_n_net = pmap["RSTB"]
            break
    if rst_n_net:
        rst_sinks = []
        for ctype, iname, pmap in std_instances:
            if "DFF" in ctype and pmap.get("RSTB") == rst_n_net:
                r = inst_row_map[iname]
                _, gx, _, _ = gp_comps[iname]
                rst_sinks.append((iname, r, gx))
        rst_sinks.sort(key=lambda s: (s[1], s[2]))
        g_sz = math.ceil(len(rst_sinks) / 3)
        for gi in range(3):
            grp = rst_sinks[gi * g_sz : (gi + 1) * g_sz]
            if not grp:
                continue
            avg_r = grp[len(grp) // 2][1]
            avg_x = sum(s[2] for s in grp) / len(grp)
            best_r = min(
                (r for r in range(len(row_ys)) if row_used[r] + cts_w <= ROW_SITES - 2),
                key=lambda r: (abs(r - avg_r), row_used[r]),
            )
            r_s = max(0, min(ROW_SITES - cts_w, int(round((avg_x - row_start_dbu) / pitch_dbu))))
            r_name, r_net = f"u_rst_g{gi}", f"rst_n_g{gi}"
            cts_instances.append((cts_buf_cell, r_name, {"A": rst_n_net, "Y": r_net}))
            row_buckets[best_r].append((r_name, cts_buf_cell, r_s, cts_w))
            row_used[best_r] += cts_w
            for iname, _, _ in grp:
                inst_pmap_by_name[iname]["RSTB"] = r_net

    # High-Fanout Signal Buffering (fanout >= 26 only: breaks giant 30+ fanout control net with 2-3 BUF_X2)
    sig_sinks: dict[str, list[tuple[str, str, int, int]]] = defaultdict(list)
    out_pins = {"Y", "Q", "QB"}
    for ctype, iname, pmap in std_instances:
        r = inst_row_map[iname]
        _, gx, _, _ = gp_comps[iname]
        for pin, net in pmap.items():
            if pin not in out_pins and pin not in ("CK", "RSTB") and net != clk_buf_net:
                sig_sinks[net].append((iname, pin, r, gx))

    hfn_idx = 0
    for net, sinks in sorted(sig_sinks.items()):
        if len(sinks) < 22:
            continue
        sinks_sorted = sorted(sinks, key=lambda s: (s[2], s[3]))
        n_groups = math.ceil(len(sinks_sorted) / 13)
        g_size = math.ceil(len(sinks_sorted) / n_groups)
        for gi in range(n_groups):
            grp = sinks_sorted[gi * g_size : (gi + 1) * g_size]
            if not grp:
                continue
            avg_r = grp[len(grp) // 2][2]
            avg_x = sum(s[3] for s in grp) / len(grp)
            # Pick nearest row with spare capacity
            best_r = min(
                (r for r in range(len(row_ys)) if row_used[r] + cts_w <= ROW_SITES - 2),
                key=lambda r: (abs(r - avg_r), row_used[r]),
            )
            b_s = max(0, min(ROW_SITES - cts_w, int(round((avg_x - row_start_dbu) / pitch_dbu))))
            b_name = f"u_hfn_{hfn_idx}"
            b_net = f"hfn_net_{hfn_idx}"
            hfn_idx += 1
            cts_instances.append((cts_buf_cell, b_name, {"A": net, "Y": b_net}))
            row_buckets[best_r].append((b_name, cts_buf_cell, b_s, cts_w))
            row_used[best_r] += cts_w
            for iname, pin, _, _ in grp:
                inst_pmap_by_name[iname][pin] = b_net

    all_logic_instances = std_instances + cts_instances
    cts_nets = build_nets_list(all_logic_instances, sram_inst, pin_name_set)

    # Legalize every row (zero overlap, FILL1 == 0) + West/East TAP2 + FILL3/FILL2
    final_comps: list[tuple[str, str, str, int, int, str]] = [
        (sram_inst[1], "SRAM128", "FIXED", int(round(fp["sram_x"] * DBU)), int(round(fp["sram_y"] * DBU)), "N")
    ]
    tap_count = 0
    fill3_count = 0
    fill2_count = 0
    logic_sites = sum(int(round(cell_info[ct]["sites"])) for ct, _, _ in all_logic_instances)

    for r, ry in enumerate(fp["row_ys"]):
        ry_dbu = int(round(ry * DBU))
        # Left & Right TAP2 columns
        final_comps.append((f"TAP_R{r}_W", "tr1um_os_sc_11t__TAP2", "FIXED", int(round(WEST_TAP_X * DBU)), ry_dbu, "N"))
        final_comps.append((f"TAP_R{r}_E", "tr1um_os_sc_11t__TAP2", "FIXED", int(round(EAST_TAP_X * DBU)), ry_dbu, "N"))
        tap_count += 2

        leg = legalize_row_no_fill1(row_buckets.get(r, []))
        cur_site = 0
        fill_idx = 0
        for iname, ctype, s_idx, w_sites in leg:
            gap = s_idx - cur_site
            for ftype in fill_gap_no_fill1(gap):
                fw = 3 if ftype.endswith("FILL3") else 2
                fx = row_start_dbu + cur_site * pitch_dbu
                final_comps.append((f"FILL_R{r}_{fill_idx}", ftype, "FIXED", fx, ry_dbu, "N"))
                fill_idx += 1
                fill3_count += (1 if fw == 3 else 0)
                fill2_count += (1 if fw == 2 else 0)
                cur_site += fw
            cx = row_start_dbu + cur_site * pitch_dbu
            final_comps.append((iname, ctype, "FIXED", cx, ry_dbu, "N"))
            cur_site += w_sites

        trail = ROW_SITES - cur_site
        for ftype in fill_gap_no_fill1(trail):
            fw = 3 if ftype.endswith("FILL3") else 2
            fx = row_start_dbu + cur_site * pitch_dbu
            final_comps.append((f"FILL_R{r}_{fill_idx}", ftype, "FIXED", fx, ry_dbu, "N"))
            fill_idx += 1
            fill3_count += (1 if fw == 3 else 0)
            fill2_count += (1 if fw == 2 else 0)
            cur_site += fw
        assert cur_site == ROW_SITES

    placed_def = wdir / "c4004_core_placed.def"
    write_def_file(placed_def, fp, core_pins, pin_centers, final_comps, cts_nets, include_blockages=True)

    # Save post-CTS netlist JSON for LVS SPICE builder
    (wdir / "cts_netlist.json").write_text(json.dumps({
        "logic_instances": all_logic_instances,
        "sram_inst": sram_inst,
        "core_pins": core_pins,
        "fp": fp,
        "tap2_count": tap_count,
        "fill3_count": fill3_count,
        "fill2_count": fill2_count,
        "cts_buf_count": len(cts_instances),
        "logic_sites": logic_sites,
        "utilization_pct": round(100.0 * logic_sites / fp["total_sites"], 2),
    }, indent=2) + "\n", encoding="utf-8")

    # -------------------------------------------------------------------------
    # Stage C: OpenROAD Global Route -> Guide Expansion -> Detailed Route -> STA
    # -------------------------------------------------------------------------
    routed_def = wdir / "c4004_core_routed.def"
    guide_raw  = wdir / "route.guide"
    guide_exp  = wdir / "route_expanded.guide"
    route_drc  = wdir / "openroad_route_drc.rpt"
    sta_rpt    = wdir / "sta.rpt"

    grt_tcl = wdir / "run_grt.tcl"
    grt_tcl.write_text(f"""
read_lef "{tech_lef}"
read_lef "{grt_lef}"
read_lef "{sram_lef}"
read_def "{placed_def}"
set_routing_layers -signal METAL1-METAL2
set_global_routing_layer_adjustment METAL1 0.10
set_global_routing_layer_adjustment METAL2 0.35
global_route -guide_file "{guide_raw}" -congestion_iterations 60 -allow_congestion -verbose
exit
""", encoding="utf-8")
    p_grt = subprocess.run(["openroad", "-exit", str(grt_tcl)], capture_output=True, text=True)
    grt_log = p_grt.stdout + p_grt.stderr
    (wdir / "grt.log").write_text(grt_log, encoding="utf-8")
    if p_grt.returncode != 0 or not guide_raw.is_file():
        return {"status": "GRT_FAIL", "openroad_drc": 999999}

    # Parse GRT wirelength & congestion
    m_gwl = re.findall(r"Total wirelength:\s*(\d+)\s*um", grt_log)
    grt_wl = int(m_gwl[-1]) if m_gwl else -1

    # Expand routing guides (27 um = 5 tracks padding: tight enough to prevent TritonRoute worker
    # congestion timeouts, while emitting BOTH METAL1 & METAL2 so every net reaches M2 cell pins!)
    PAD, MAX_C = 48000, 1840000
    rect_re = re.compile(r"^(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(METAL[12])$")
    out_g = []
    seen_rects: set[tuple[int, int, int, int, str]] = set()
    for line in guide_raw.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if s == "(":
            seen_rects.clear()
            out_g.append(s)
            continue
        m = rect_re.match(s)
        if m:
            x1, y1, x2, y2 = int(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))
            ex1, ey1, ex2, ey2 = max(0, x1 - PAD), max(0, y1 - PAD), min(MAX_C, x2 + PAD), min(MAX_C, y2 + PAD)
            for lay in ("METAL1", "METAL2"):
                key = (ex1, ey1, ex2, ey2, lay)
                if key not in seen_rects:
                    seen_rects.add(key)
                    out_g.append(f"{ex1} {ey1} {ex2} {ey2} {lay}")
        else:
            out_g.append(s)
    guide_exp.write_text("\n".join(out_g) + "\n", encoding="utf-8")

    # Detailed Route (multi-threaded, stream log directly to file)
    drt_tcl = wdir / "run_drt.tcl"
    drt_tcl.write_text(f"""
set_thread_count {threads}
read_lef "{tech_lef}"
read_lef "{drt_lef}"
read_lef "{sram_lef}"
read_def "{placed_def}"
read_guides "{guide_exp}"
set_routing_layers -signal METAL1-METAL2
detailed_route -output_drc "{route_drc}" -droute_end_iter 45 -verbose 1
write_def "{routed_def}"
exit
""", encoding="utf-8")
    drt_log_path = wdir / "drt.log"
    with drt_log_path.open("w", encoding="utf-8") as lf:
        p_drt = subprocess.run(["openroad", "-threads", str(threads), "-exit", str(drt_tcl)], stdout=lf, stderr=subprocess.STDOUT)
    drt_log = drt_log_path.read_text(encoding="utf-8", errors="replace")

    wl_m = re.findall(r"Total wire length\s*=\s*(\d+)\s*um", drt_log)
    via_m = re.findall(r"Total number of vias\s*=\s*(\d+)", drt_log)
    drc_m = re.findall(r"Number of violations\s*=\s*(\d+)", drt_log)
    wl_um  = int(wl_m[-1]) if wl_m else -1
    vias   = int(via_m[-1]) if via_m else -1
    or_drc = int(drc_m[-1]) if drc_m else (0 if (route_drc.is_file() and route_drc.stat().st_size == 0) else 999)

    # OpenSTA with SRAM128.lib + CTS propagated clock + TR-1um wire RC
    sdc_path = wdir / "c4004_sta.sdc"
    sdc_path.write_text(f"""
create_clock -name core_clk -period {clock_period_ns} [get_ports clk]
set_clock_uncertainty 1.0 [get_clocks core_clk]
set_clock_transition  1.0 [get_clocks core_clk]
set_propagated_clock [get_clocks core_clk]
set all_in [all_inputs -no_clocks]
set_input_delay  -clock core_clk 10.0 $all_in
set_output_delay -clock core_clk 10.0 [all_outputs]
set_driving_cell -lib_cell tr1um_os_sc_11t__BUF_X2 -pin Y $all_in
set_load 0.562135 [all_outputs]
""", encoding="utf-8")

    sta_tcl = wdir / "run_sta.tcl"
    sta_tcl.write_text(f"""
read_lef "{tech_lef}"
read_lef "{drt_lef}"
read_lef "{sram_lef}"
read_liberty "{sc_lib}"
read_liberty "{sram_lib}"
read_def "{routed_def}"
read_sdc "{sdc_path}"
set_wire_rc -signal -resistance 0.00008 -capacitance 0.00012
set_wire_rc -clock  -resistance 0.00008 -capacitance 0.00012
estimate_parasitics -placement
report_checks -path_delay max -fields {{slew cap input_pins fanout}} -digits 3
report_checks -path_delay min -digits 3
report_checks -from [get_pins u_sram128/CE] -path_delay max -digits 3
report_checks -to   [get_pins u_sram128/*]  -path_delay max -digits 3
report_checks -to   [get_pins u_sram128/*]  -path_delay min -digits 3
report_clock_skew -digits 3
report_worst_slack -max -digits 3
report_worst_slack -min -digits 3
exit
""", encoding="utf-8")
    p_sta = subprocess.run(["openroad", "-exit", str(sta_tcl)], capture_output=True, text=True)
    sta_out = p_sta.stdout + p_sta.stderr
    sta_rpt.write_text(sta_out, encoding="utf-8")

    m_smax = re.search(r"worst slack max\s+([+-]?\d+(?:\.\d+)?)", sta_out)
    m_smin = re.search(r"worst slack min\s+([+-]?\d+(?:\.\d+)?)", sta_out)
    m_skew = re.search(r"^\s*([+-]?\d+(?:\.\d+)?)\s+setup skew", sta_out, re.MULTILINE)
    wns_max = float(m_smax.group(1)) if m_smax else None
    wns_min = float(m_smin.group(1)) if m_smin else None
    skew    = float(m_skew.group(1)) if m_skew else None
    # Note: worst path may be half-cycle (T/2 to SRAM128/CE) or full-cycle (T FF->FF).
    # Compute exact Fmax by checking whether worst endpoint is half-cycle (50.000) or full-cycle (100.000).
    est_fmax = None
    if wns_max is not None:
        is_half = bool(re.search(r"50\.000\s+50\.000\s+clock core_clk", sta_out.split("Startpoint:")[1] if "Startpoint:" in sta_out else ""))
        if is_half:
            min_t = 2.0 * (clock_period_ns / 2.0 - wns_max)
        else:
            min_t = clock_period_ns - wns_max
        if min_t > 0:
            est_fmax = round(1000.0 / min_t, 2)

    return {
        "status": "OK" if (or_drc == 0 and routed_def.is_file()) else "DRT_DRC",
        "sram_x": fp["sram_x"],
        "sram_y": fp["sram_y"],
        "num_rows": fp["num_rows"],
        "stdcell_count": len(all_logic_instances),
        "cts_buf_count": len(cts_instances),
        "util_pct": round(100.0 * logic_sites / fp["total_sites"], 2),
        "grt_wl_um": grt_wl,
        "openroad_drc": or_drc,
        "wirelength_um": wl_um,
        "signal_vias": vias,
        "sta_max_slack_ns": wns_max,
        "sta_min_slack_ns": wns_min,
        "clock_skew_ns": skew,
        "est_fmax_mhz": est_fmax,
        "routed_def": str(routed_def),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sweep", action="store_true")
    parser.add_argument("--sram-y", default="mid", choices=["top", "mid_hi", "mid", "mid_lo", "bot"])
    parser.add_argument("--sram-x", default="center", choices=["west", "center", "east"])
    parser.add_argument("--rows", type=int, default=13)
    parser.add_argument("--threads", type=int, default=12)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()

    _, pdk = load_design_and_pdk(ROOT)
    views = ensure_pdk_views(ROOT)
    cell_info = json.loads(views["cell_info_json"].read_text(encoding="utf-8"))
    syn_v = ROOT / "output/work/c4004_core_syn.v"

    if args.sweep:
        from concurrent.futures import ThreadPoolExecutor, as_completed
        candidates = [
            ("top", "west"),
            ("top", "center"),
            ("top", "east"),
            ("bot", "west"),
            ("bot", "center"),
            ("bot", "east"),
        ]
        per_worker_threads = max(2, args.threads // args.workers)

        def run_one(ym: str, xm: str) -> dict[str, Any]:
            tag = f"{ym}_{xm}"
            wdir = ROOT / "output/work/sram_opt" / tag
            fp = compute_floorplan(ym, xm, num_rows=args.rows)
            res = run_place_cts_route_sta(wdir, syn_v, cell_info, fp, views, pdk, threads=per_worker_threads)
            res["tag"] = tag
            print(
                f"[{tag:13s}] SRAM=({fp['sram_x']:5.1f},{fp['sram_y']:6.1f}) "
                f"DRC={res['openroad_drc']:3d} WL={res.get('wirelength_um',-1):7d} um "
                f"Vias={res.get('signal_vias',-1):4d} WNS_max={res.get('sta_max_slack_ns')} ns "
                f"WNS_min={res.get('sta_min_slack_ns')} ns Fmax={res.get('est_fmax_mhz')} MHz",
                flush=True,
            )
            return res

        results = []
        with ThreadPoolExecutor(max_workers=args.workers) as ex:
            futs = [ex.submit(run_one, ym, xm) for ym, xm in candidates]
            for fut in as_completed(futs):
                results.append(fut.result())

        # Sort by (openroad_drc, -est_fmax_mhz, wirelength_um)
        results.sort(key=lambda r: (r["openroad_drc"], -(r.get("est_fmax_mhz") or 0.0), r.get("wirelength_um") or 9999999))
        rpt = ROOT / "output/reports/sram_placement_opt.json"
        rpt.parent.mkdir(parents=True, exist_ok=True)
        rpt.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
        print(f"Saved sweep results -> {rpt.relative_to(ROOT)}")
    else:
        wdir = ROOT / "output/work/c4004_final"
        fp = compute_floorplan(args.sram_y, args.sram_x, num_rows=args.rows)
        res = run_place_cts_route_sta(wdir, syn_v, cell_info, fp, views, pdk, threads=args.threads)
        print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
