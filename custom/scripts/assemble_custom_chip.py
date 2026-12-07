#!/usr/bin/env python3
"""
TR-1um_TEST_AI (Intel 4004 + custom/SRAM128) Full-Chip GDSII & LVS SPICE Assembler.
Run with KLayout Python:
  /Applications/klayout.app/Contents/MacOS/klayout -b -r custom/scripts/assemble_custom_chip.py \
      -rd work_dir=output/work/sram_opt/<best_tag> -rd top_cell=tr_1um_test_ai

Produces:
  - custom/<top_cell>.gds  (Official OSS_FRAME_GIO, 2500x2500 um, DBU=0.001, FILL1=0,
                            SRAM128 macro + 4-corner power trunks, 4 West bidir D[3:0] pads
                            with shared vertical M2 d_hiz bus, 7 BUFTH, 2-level CTS)
  - custom/<top_cell>.cir  (Hierarchical Strict LVS SPICE matching OSS_FRAME + c4004_core + SRAM128)
"""

from __future__ import annotations

import glob
import json
import re
import sys
from pathlib import Path

import pya

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

from config_loader import load_design_and_pdk
from tr1um_def2gds import PAD_LABEL_COORDS, add_box, add_via1
from tr1um_v2spice import parse_spice_subckts, sanitize_spice_net

CORE_OFFSET_X = -920000
CORE_OFFSET_Y = -920000

# SRAM128 GDS origin offset from LEF (FOREIGN SRAM128 82.100 90.100)
SRAM_FOREIGN_X_NM = 82100
SRAM_FOREIGN_Y_NM = 90100
SRAM_W_NM = 1166100
SRAM_H_NM = 185600


def parse_routed_def_custom(def_path: Path, m1_hw: int = 900, m2_hw: int = 1500):
    """Parse OpenROAD routed DEF using exact TR-1um custom wire half-widths (M1=1.8um, M2=3.0um)."""
    text = def_path.read_text(encoding="utf-8")

    comp_sec = text.split("COMPONENTS ")[1].split("END COMPONENTS")[0]
    components = []
    for line in comp_sec.splitlines():
        s = line.strip()
        if s.startswith("- "):
            parts = s.split()
            inst_name, macro_name = parts[1], parts[2]
            idx = parts.index("(")
            x, y, orient = int(parts[idx + 1]), int(parts[idx + 2]), parts[idx + 4]
            components.append((inst_name, macro_name, x, y, orient))

    pins_sec = text.split("PINS ")[1].split("END PINS")[0]
    pins = []
    for pb in pins_sec.split("- ")[1:]:
        lines = [l.strip() for l in pb.strip().splitlines()]
        pname = lines[0].split()[0]
        layer, rect, fixed = None, None, None
        for l in lines:
            if l.startswith("+ LAYER"):
                parts = l.split()
                layer = parts[2]
                rect = (int(parts[4]), int(parts[5]), int(parts[8]), int(parts[9]))
            elif l.startswith("+ FIXED"):
                parts = l.split()
                fixed = (int(parts[3]), int(parts[4]))
        if layer and rect and fixed:
            pins.append((pname, layer, fixed[0] + rect[0], fixed[1] + rect[1], fixed[0] + rect[2], fixed[1] + rect[3]))

    nets_sec = text.split("NETS ")[1].split("END NETS")[0]
    m1_rects, m2_rects, v1_pts = [], [], []
    net_blocks = re.split(r"\n\s*-\s+", "\n" + nets_sec)[1:]
    for nb in net_blocks:
        for line in nb.splitlines():
            s = line.strip()
            if not (s.startswith("+ ROUTED") or s.startswith("NEW")):
                continue
            tokens = s.replace("+", "").replace("ROUTED", "").replace("NEW", "").replace(";", "").split()
            layer = tokens[0]
            idx = 1
            pts = []
            last_x, last_y = None, None
            while idx < len(tokens):
                if tokens[idx] == "(":
                    tx, ty = tokens[idx + 1], tokens[idx + 2]
                    x = last_x if tx == "*" else int(tx)
                    y = last_y if ty == "*" else int(ty)
                    last_x, last_y = x, y
                    if tokens[idx + 3] != ")":
                        ext = int(tokens[idx + 3])
                        idx += 5
                    else:
                        ext = None
                        idx += 4
                    pts.append((x, y, ext))
                else:
                    if last_x is not None:
                        v1_pts.append((last_x, last_y))
                    idx += 1
            hw = m1_hw if layer == "METAL1" else m2_hw
            for i in range(len(pts) - 1):
                x1, y1, e1 = pts[i]
                x2, y2, e2 = pts[i + 1]
                ext1 = hw if e1 is None else e1
                ext2 = hw if e2 is None else e2
                if x1 == x2:
                    by1, by2 = (y1 - ext1, y2 + ext2) if y1 <= y2 else (y2 - ext2, y1 + ext1)
                    bx1, bx2 = x1 - hw, x1 + hw
                else:
                    bx1, bx2 = (x1 - ext1, x2 + ext2) if x1 <= x2 else (x2 - ext2, x1 + ext1)
                    by1, by2 = y1 - hw, y1 + hw
                if layer == "METAL1":
                    m1_rects.append((bx1, by1, bx2, by2))
                elif layer == "METAL2":
                    m2_rects.append((bx1, by1, bx2, by2))

    return components, pins, m1_rects, m2_rects, v1_pts


def build_core_gds(
    core_cell,
    layout,
    stdcell_gds: Path,
    sram_gds: Path,
    components,
    pins,
    m1_rects,
    m2_rects,
    v1_pts,
    meta: dict,
):
    li_m1 = layout.layer(13, 0)
    li_v1 = layout.layer(19, 0)
    li_m2 = layout.layer(20, 0)

    l_std = pya.Layout()
    l_std.read(str(stdcell_gds))
    l_sram = pya.Layout()
    l_sram.read(str(sram_gds))

    copied_cells = {}

    def get_std_cell(macro_name):
        if macro_name in copied_cells:
            return copied_cells[macro_name]
        src_c = l_std.cell(macro_name)
        if src_c is None:
            raise RuntimeError(f"Stdcell '{macro_name}' not found in {stdcell_gds}")
        dst_c = layout.create_cell(macro_name)
        dst_c.copy_tree(src_c)
        copied_cells[macro_name] = dst_c
        return dst_c

    c_sram = layout.create_cell("SRAM128")
    c_sram.copy_tree(l_sram.cell("SRAM128"))

    # Instantiate components (stdcells + SRAM128 macro)
    sram_xy = None
    for _, macro_name, x, y, _ in components:
        if macro_name == "SRAM128":
            sram_xy = (x, y)
            core_cell.insert(pya.CellInstArray(
                c_sram.cell_index(),
                pya.Trans(0, False, x + SRAM_FOREIGN_X_NM, y + SRAM_FOREIGN_Y_NM),
            ))
        else:
            c = get_std_cell(macro_name)
            core_cell.insert(pya.CellInstArray(c.cell_index(), pya.Trans(0, False, x, y)))
    assert sram_xy is not None

    # Signal routing geometries from OpenROAD DRT
    for bx1, by1, bx2, by2 in m1_rects:
        add_box(core_cell, li_m1, bx1, by1, bx2, by2)
    for bx1, by1, bx2, by2 in m2_rects:
        add_box(core_cell, li_m2, bx1, by1, bx2, by2)
    for vx, vy in v1_pts:
        add_via1(core_cell, li_m1, li_v1, li_m2, vx, vy)
    for _, layer, bx1, by1, bx2, by2 in pins:
        add_box(core_cell, li_m1 if layer == "METAL1" else li_m2, bx1, by1, bx2, by2)

    # =========================================================================
    # Power Mesh: West & East Full-Height TAP2 M2 Straps + North/South VDD M1
    # =========================================================================
    # West TAP2 (x=21.6 um): VSS M2 = 22.6..26.0, VDD M2 = 28.0..31.4
    add_box(core_cell, li_m2, 22600, -10000, 26000, 1850000)
    add_box(core_cell, li_m2, 28000,  10000, 31400, 1834000)
    # East TAP2 (x=1809.0 um): VSS M2 = 1810.0..1813.4, VDD M2 = 1815.4..1818.8
    add_box(core_cell, li_m2, 1810000, -10000, 1813400, 1850000)
    add_box(core_cell, li_m2, 1815400,  10000, 1818800, 1834000)

    # North VDD M1 Bus (y=1826..1834) + double V1 to West & East VDD M2 straps
    add_box(core_cell, li_m1, 28000, 1826000, 1818800, 1834000)
    for vx in (29700, 1817100):
        add_via1(core_cell, li_m1, li_v1, li_m2, vx, 1828000)
        add_via1(core_cell, li_m1, li_v1, li_m2, vx, 1832000)
    # 13 x 8.0um M1 fingers to P16 VDDPAD M1 bar
    for xf in range(990000, 1240000, 20000):
        add_box(core_cell, li_m1, xf, 1826000, xf + 8000, 1844000)

    # South VDD M1 Bus (y=10..14) + V1 to West & East VDD M2 straps
    add_box(core_cell, li_m1, 28000, 10000, 1818800, 14000)
    for vx in (29700, 1817100):
        add_via1(core_cell, li_m1, li_v1, li_m2, vx, 12000)

    # West & East VSS Bridges to OSS_FRAME M2 VSS ring (below y=270 um, clear of P6/P11 & d_hiz bus)
    row_ys = meta["fp"]["row_ys"]
    vss_bridge_ys = [ry for ry in row_ys if 27.0 <= ry <= 240.0][:2]
    if not vss_bridge_ys:
        vss_bridge_ys = [27.0]
    for ry_um in vss_bridge_ys:
        yv = int(round(ry_um * 1000))
        add_box(core_cell, li_m2, -10000, yv, 26000, yv + 3400)
        add_box(core_cell, li_m1, 1810000, yv, 1836700, yv + 3400)
        # Note: row-aligned yv already connects M1->M2 inside East TAP2 (no duplicate V1 over CO!)
        if all(abs(ry_um - r) > 0.1 for r in row_ys):
            add_via1(core_cell, li_m1, li_v1, li_m2, 1811700, yv + 1700)
        add_via1(core_cell, li_m1, li_v1, li_m2, 1835000, yv + 1700)
        add_box(core_cell, li_m2, 1833300, yv, 1850000, yv + 3400)

    # =========================================================================
    # SRAM128 4-Corner Power Trunks (M1 -> V1 -> West & East TAP2 M2 Straps)
    # =========================================================================
    sx, sy = sram_xy
    sx_r = sx + SRAM_W_NM
    # Bottom VSS (sy + 0..3.4)
    add_box(core_cell, li_m1, 22600, sy, sx + 3400, sy + 3400)
    add_via1(core_cell, li_m1, li_v1, li_m2, 24300, sy + 1700)
    add_box(core_cell, li_m1, sx_r - 3400, sy, 1813400, sy + 3400)
    add_via1(core_cell, li_m1, li_v1, li_m2, 1811700, sy + 1700)
    # Bottom VDD (sy + 5.4..8.8)
    add_box(core_cell, li_m1, 28000, sy + 5400, sx + 3400, sy + 8800)
    add_via1(core_cell, li_m1, li_v1, li_m2, 29700, sy + 7100)
    add_box(core_cell, li_m1, sx_r - 3400, sy + 5400, 1818800, sy + 8800)
    add_via1(core_cell, li_m1, li_v1, li_m2, 1817100, sy + 7100)
    # Top VDD (sy + 176.8..180.2)
    add_box(core_cell, li_m1, 28000, sy + 176800, sx + 3400, sy + 180200)
    add_via1(core_cell, li_m1, li_v1, li_m2, 29700, sy + 178500)
    add_box(core_cell, li_m1, sx_r - 3400, sy + 176800, 1818800, sy + 180200)
    add_via1(core_cell, li_m1, li_v1, li_m2, 1817100, sy + 178500)
    # Top VSS (sy + 182.2..185.6)
    add_box(core_cell, li_m1, 22600, sy + 182200, sx + 3400, sy + 185600)
    add_via1(core_cell, li_m1, li_v1, li_m2, 24300, sy + 183900)
    add_box(core_cell, li_m1, sx_r - 3400, sy + 182200, 1813400, sy + 185600)
    add_via1(core_cell, li_m1, li_v1, li_m2, 1811700, sy + 183900)

    # =========================================================================
    # Pad Routing: North (IN/OUT), South (IN/OUT), East (OUT), West (4x BIDIR!)
    # =========================================================================
    # North pads: P1=clk (IN), P2=sync (OUT), P15=cm_rom (OUT)
    # P1 (IN): PAD=650, OUT=740, HIZ=700
    add_box(core_cell, li_m2, 650000 - 1700, 1795000, 650000 + 1700, 1843400)
    add_box(core_cell, li_m1, 700000 - 1700, 1826000, 700000 + 1700, 1843400)  # HIZ -> VDD
    add_box(core_cell, li_m2, 740000 - 6000, 1840000, 740000 + 6000, 1843400)  # OUT -> VSS
    # P2 (OUT): PAD=390, OUT=300, HIZ=340
    add_box(core_cell, li_m2, 300000 - 1700, 1795000, 300000 + 1700, 1843400)
    add_box(core_cell, li_m2, 340000 - 6000, 1840000, 340000 + 6000, 1843400)  # HIZ -> VSS
    # P15 (OUT): PAD=1450, OUT=1540, HIZ=1500
    add_box(core_cell, li_m2, 1540000 - 1700, 1795000, 1540000 + 1700, 1843400)
    add_box(core_cell, li_m2, 1500000 - 6000, 1840000, 1500000 + 6000, 1843400)  # HIZ -> VSS

    # South pads: P7=rst (IN), P9=d_oe (OUT), P10=test (IN)
    # Jog on M1 inside y=0..6um and drop V1 directly at core pin X (391.5, 1098.9, 1449.9) -> straight M2!
    # P7 (IN): PAD=390, core_pin=391.5, OUT=300, HIZ=340
    add_box(core_cell, li_m1, 390000 - 1700, -3400, 390000 + 1700, 6000)
    add_box(core_cell, li_m1, 388300, 2600, 393200, 6000)
    add_via1(core_cell, li_m1, li_v1, li_m2, 391500, 4300)
    add_box(core_cell, li_m2, 391500 - 1700, 2600, 391500 + 1700, 25000)
    add_box(core_cell, li_m1, 340000 - 1700, -3400, 340000 + 1700, 14000)  # HIZ -> VDD
    add_box(core_cell, li_m2, 300000 - 6000, -3400, 300000 + 6000, 0)      # OUT -> VSS
    # P9 (OUT): PAD=1190, OUT=1100, core_pin=1098.9, HIZ=1140
    add_box(core_cell, li_m1, 1100000 - 1700, -3400, 1100000 + 1700, 6000)
    add_box(core_cell, li_m1, 1097200, 2600, 1101700, 6000)
    add_via1(core_cell, li_m1, li_v1, li_m2, 1098900, 4300)
    add_box(core_cell, li_m2, 1098900 - 1700, 2600, 1098900 + 1700, 25000)
    add_box(core_cell, li_m2, 1140000 - 6000, -3400, 1140000 + 6000, 0)    # HIZ -> VSS
    # P10 (IN): PAD=1450, core_pin=1449.9, OUT=1540, HIZ=1500
    add_box(core_cell, li_m1, 1450000 - 1700, -3400, 1450000 + 1700, 6000)
    add_box(core_cell, li_m1, 1448200, 2600, 1451700, 6000)
    add_via1(core_cell, li_m1, li_v1, li_m2, 1449900, 4300)
    add_box(core_cell, li_m2, 1449900 - 1700, 2600, 1449900 + 1700, 25000)
    add_box(core_cell, li_m1, 1500000 - 1700, -3400, 1500000 + 1700, 14000) # HIZ -> VDD
    add_box(core_cell, li_m2, 1540000 - 6000, -3400, 1540000 + 6000, 0)     # OUT -> VSS

    # West Bidirectional Pads P6..P3 (D[0..3]):
    # 1. Shared vertical M2 d_hiz bus at x=6.0..9.4, y=338.3..1501.7 connecting all 4 HIZ pins
    add_box(core_cell, li_m2, 6000, 338300, 9400, 1501700)
    for hc in (340000, 700000, 1140000, 1500000):
        add_box(core_cell, li_m1, -3400, hc - 1700, 9400, hc + 1700)
        add_via1(core_cell, li_m1, li_v1, li_m2, 7700, hc)

    pin_by_name = {p["name"]: p for p in meta["core_pins"]}
    # Tap d_hiz core pin (M1) onto the shared M2 d_hiz bus by bridging on M2 over West M1 jogs (x=11.8..14.0)
    # V1 at x=18.0 gives M1=[16.3..19.7] (2.3 um clear of x=14.0) and M2=[16.3..19.7] (2.9 um clear of VSS M2 x=22.6)
    p_hiz = pin_by_name["d_hiz"]
    hy = int(round(p_hiz["pin_y"] * 1000))
    add_box(core_cell, li_m2, 6000, hy - 1700, 19700, hy + 1700)
    add_via1(core_cell, li_m1, li_v1, li_m2, 18000, hy)
    add_box(core_cell, li_m1, 16300, hy - 1000, int(round(p_hiz["x2"] * 1000)), hy + 1000)

    # 2. Each West pad PAD -> d_in[bit] and OUT -> d_out[bit] via M1 jog at x=11.8..14.0
    #    (2.4 um clear of d_hiz pad V1 M1 x<=9.4 and 2.3 um clear of d_hiz tap V1 M1 x>=16.3)
    for bit in range(4):
        for kind, pname in (("BIDIR_IN", f"d_in[{bit}]"), ("BIDIR_OUT", f"d_out[{bit}]")):
            p = pin_by_name[pname]
            pad_y = int(round(p["pad_y"] * 1000))
            py1 = int(round(p["y1"] * 1000))
            py2 = int(round(p["y2"] * 1000))
            px2 = int(round(p["x2"] * 1000))
            add_box(core_cell, li_m1, -3400, pad_y - 1700, 14000, pad_y + 1700)
            add_box(core_cell, li_m1, 11800, min(pad_y - 1700, py1), 14000, max(pad_y + 1700, py2))
            add_box(core_cell, li_m1, 11800, py1, px2, py2)

    # East Output Pads P11..P14 (cm_ram[0..3]): OUT -> core pin, HIZ -> East M2 VSS ring
    east_hiz = {"P11": 340000, "P12": 700000, "P13": 1140000, "P14": 1500000}
    for bit, pad in enumerate(("P11", "P12", "P13", "P14")):
        p = pin_by_name[f"cm_ram[{bit}]"]
        oc = int(round(p["pad_y"] * 1000))
        py1 = int(round(p["y1"] * 1000))
        py2 = int(round(p["y2"] * 1000))
        px1 = int(round(p["x1"] * 1000))
        hc = east_hiz[pad]
        add_box(core_cell, li_m1, 1825000, oc - 1700, 1843400, oc + 1700)
        add_box(core_cell, li_m1, 1825000, min(oc - 1700, py1), 1828400, max(oc + 1700, py2))
        add_box(core_cell, li_m1, px1, py1, 1828400, py2)
        add_box(core_cell, li_m2, 1840000, hc - 6000, 1843400, hc + 6000)  # HIZ -> VSS


def write_lvs_spice(
    out_cir: Path,
    top_cell: str,
    meta: dict,
    components: list,
    pdk: dict,
) -> None:
    """Build hierarchical Strict LVS SPICE: <top_cell> -> OSS_FRAME -> (pads + c4004_core -> stdcells + SRAM128)."""
    stdcell_spice_dir = ROOT / pdk["views"]["stdcell_spice_dir"]
    pad_spice = ROOT / pdk["views"]["pad_spice"]
    sram_spice = ROOT / "custom/SRAM128/simulation/SRAM128.spice"

    subckts: dict[str, tuple[list[str], str]] = {}
    for sp in sorted(glob.glob(str(stdcell_spice_dir / "*.spice"))):
        subckts.update(parse_spice_subckts(Path(sp).read_text(encoding="utf-8")))
    subckts.update(parse_spice_subckts(pad_spice.read_text(encoding="utf-8")))
    sram_subckts = parse_spice_subckts(sram_spice.read_text(encoding="utf-8"))
    subckts.update(sram_subckts)

    core_pins = [
        "clk", "rst", "test",
        "d_in[0]", "d_in[1]", "d_in[2]", "d_in[3]",
        "d_out[0]", "d_out[1]", "d_out[2]", "d_out[3]",
        "d_oe", "d_hiz", "sync", "cm_rom",
        "cm_ram[0]", "cm_ram[1]", "cm_ram[2]", "cm_ram[3]",
        "VDD", "VSS",
    ]
    core_lines = [
        "* Gate-level + SRAM128 LVS core netlist for c4004_core",
        ".SUBCKT c4004_core " + " ".join(core_pins),
    ]
    used_cells: set[str] = set()
    floating_idx = 0

    for cell_type, inst_name, port_map in meta["logic_instances"]:
        used_cells.add(cell_type)
        pin_order, _ = subckts[cell_type]
        conns = []
        for p in pin_order:
            pl = p.lower()
            if pl in ("vdd", "vdd|pad", "pad|vdd"):
                conns.append("VDD")
            elif pl in ("vss", "gnd", "gnd|gnd", "pad|vss"):
                conns.append("VSS")
            elif p in port_map:
                conns.append(sanitize_spice_net(port_map[p]))
            else:
                conns.append(f"__nc_{floating_idx}")
                floating_idx += 1
        clean_inst = re.sub(r"[^A-Za-z0-9_]", "_", inst_name)
        core_lines.append(f"X{clean_inst} {' '.join(conns)} {cell_type}")

    # Instantiate SRAM128 macro using exact pin order from custom/SRAM128/simulation/SRAM128.spice
    sram_ct, sram_iname, sram_pmap = meta["sram_inst"]
    sram_pin_order, _ = subckts["SRAM128"]
    sram_conns = []
    for p in sram_pin_order:
        if p == "VDD":
            sram_conns.append("VDD")
        elif p == "VSS":
            sram_conns.append("VSS")
        else:
            sram_conns.append(sanitize_spice_net(sram_pmap[p]))
    core_lines.append(f"X{sram_iname} {' '.join(sram_conns)} SRAM128")

    # Instantiate all FILL3 / FILL2 active decap cells
    filler_cnt = 0
    for inst_name, macro_name, _, _, _ in components:
        if macro_name.endswith("__FILL3") or macro_name.endswith("__FILL2"):
            used_cells.add(macro_name)
            pin_order, _ = subckts[macro_name]
            conns = ["VDD" if p.lower() == "vdd" else "VSS" for p in pin_order]
            clean_inst = re.sub(r"[^A-Za-z0-9_]", "_", inst_name)
            core_lines.append(f"X{clean_inst} {' '.join(conns)} {macro_name}")
            filler_cnt += 1
    core_lines.append(".ENDS c4004_core")

    # OSS_FRAME with 4 Bidirectional West Pads (P3..P6) + 10 Uni-dir Pads + VDD/VSS
    all_sig_pads = ["P1", "P10", "P11", "P12", "P13", "P14", "P15", "P2", "P3", "P4", "P5", "P6", "P7", "P9"]
    top_pins = all_sig_pads + ["VDD", "VSS"]
    frame_lines = [
        "* Full-chip OSS_FRAME padframe + c4004_core (4 bidirectional West D[3:0] pads)",
        ".SUBCKT OSS_FRAME " + " ".join(top_pins),
        "XP1  P1  VDD VDD VSS VSS OSS_ESD_5V_DIO",             # clk (IN)
        "XP2  P2  VDD VSS net_sync VSS OSS_ESD_5V_DIO",        # sync (OUT)
        "XP3  P3  VDD net_d_hiz net_dout_3 VSS OSS_ESD_5V_DIO",# D[3] (INOUT)
        "XP4  P4  VDD net_d_hiz net_dout_2 VSS OSS_ESD_5V_DIO",# D[2] (INOUT)
        "XP5  P5  VDD net_d_hiz net_dout_1 VSS OSS_ESD_5V_DIO",# D[1] (INOUT)
        "XP6  P6  VDD net_d_hiz net_dout_0 VSS OSS_ESD_5V_DIO",# D[0] (INOUT)
        "XP7  P7  VDD VDD VSS VSS OSS_ESD_5V_DIO",             # rst (IN)
        "XP9  P9  VDD VSS net_d_oe VSS OSS_ESD_5V_DIO",        # d_oe (OUT)
        "XP10 P10 VDD VDD VSS VSS OSS_ESD_5V_DIO",             # test (IN)
        "XP11 P11 VDD VSS net_cmram_0 VSS OSS_ESD_5V_DIO",     # cm_ram[0] (OUT)
        "XP12 P12 VDD VSS net_cmram_1 VSS OSS_ESD_5V_DIO",     # cm_ram[1] (OUT)
        "XP13 P13 VDD VSS net_cmram_2 VSS OSS_ESD_5V_DIO",     # cm_ram[2] (OUT)
        "XP14 P14 VDD VSS net_cmram_3 VSS OSS_ESD_5V_DIO",     # cm_ram[3] (OUT)
        "XP15 P15 VDD VSS net_cmrom VSS OSS_ESD_5V_DIO",       # cm_rom (OUT)
        "XP16_VDD VDD VSS OSS_ESD_5V_VDD",
        "XP8_VSS  VDD VSS OSS_ESD_5V_VSS",
        "Xcore P1 P7 P10 P6 P5 P4 P3 net_dout_0 net_dout_1 net_dout_2 net_dout_3 "
        "net_d_oe net_d_hiz net_sync net_cmrom net_cmram_0 net_cmram_1 net_cmram_2 net_cmram_3 VDD VSS c4004_core",
        ".ENDS OSS_FRAME",
    ]

    wrapper_lines = [
        f"* Top-level MPW submission wrapper ({top_cell})",
        f".SUBCKT {top_cell} " + " ".join(top_pins),
        f"Xframe {' '.join(top_pins)} OSS_FRAME",
        f".ENDS {top_cell}",
    ]

    lib_blocks = []
    for name in sorted(subckts.keys()):
        if name in used_cells or name.startswith("OSS_") or name in sram_subckts:
            lib_blocks.append(subckts[name][1])

    out_cir.parent.mkdir(parents=True, exist_ok=True)
    content = "\n\n".join([
        f"* LVS Reference SPICE for {top_cell} (Intel 4004 + custom/SRAM128 + tr1um_os_sc_11t)",
        "\n".join(wrapper_lines),
        "\n".join(frame_lines),
        "\n".join(core_lines),
        "\n\n".join(lib_blocks),
        "",
    ])
    out_cir.write_text(content, encoding="utf-8")
    print(f"Wrote {out_cir.relative_to(ROOT)} ({len(meta['logic_instances'])} logic + 1 SRAM128 + {filler_cnt} fillers)")


def main() -> None:
    _, pdk = load_design_and_pdk(ROOT)
    wdir = Path(globals().get("work_dir", str(ROOT / "output/work/c4004_final")))
    if not wdir.is_absolute():
        wdir = ROOT / wdir
    top_cell = str(globals().get("top_cell", "tr_1um_test_ai"))

    meta = json.loads((wdir / "cts_netlist.json").read_text(encoding="utf-8"))
    def_path = wdir / "c4004_core_routed.def"
    stdcell_gds = ROOT / pdk["views"]["stdcell_gds"]
    frame_gds = ROOT / pdk["views"]["frame_gds"]
    sram_gds = ROOT / "custom/SRAM128/SRAM128.gds"

    components, pins, m1_rects, m2_rects, v1_pts = parse_routed_def_custom(def_path, m1_hw=1000, m2_hw=1700)
    print(f"DEF loaded: {len(components)} comps, {len(pins)} pins, {len(m1_rects)} M1, {len(m2_rects)} M2, {len(v1_pts)} V1.")

    lay_chip = pya.Layout()
    lay_chip.dbu = 0.001

    l_frame = pya.Layout()
    l_frame.read(str(frame_gds))
    src_gio = l_frame.cell("OSS_FRAME_GIO")

    c_frame = lay_chip.create_cell("OSS_FRAME")
    c_frame.copy_tree(src_gio)

    li_txt = lay_chip.layer(49, 0)
    c_frame.shapes(li_txt).clear()
    pad_labels = []
    for pad, (px, py) in PAD_LABEL_COORDS.items():
        lbl = "VDD" if pad == "P16" else ("VSS" if pad == "P8" else pad)
        pad_labels.append((lbl, px, py))
        c_frame.shapes(li_txt).insert(pya.Text(lbl, pya.Trans(px, py)))

    c_core = lay_chip.create_cell("c4004_core")
    build_core_gds(c_core, lay_chip, stdcell_gds, sram_gds, components, pins, m1_rects, m2_rects, v1_pts, meta)
    c_frame.insert(pya.CellInstArray(c_core.cell_index(), pya.Trans(0, False, CORE_OFFSET_X, CORE_OFFSET_Y)))

    c_sub = lay_chip.create_cell(top_cell)
    c_sub.insert(pya.CellInstArray(c_frame.cell_index(), pya.Trans(0, False, 0, 0)))
    for lbl, px, py in pad_labels:
        c_sub.shapes(li_txt).insert(pya.Text(lbl, pya.Trans(px, py)))

    out_gds = ROOT / "custom" / f"{top_cell}.gds"
    out_cir = ROOT / "custom" / f"{top_cell}.cir"
    lay_chip.write(str(out_gds))
    print(f"Wrote {out_gds.relative_to(ROOT)}")

    write_lvs_spice(out_cir, top_cell, meta, components, pdk)


if __name__ == "__main__":
    main()
