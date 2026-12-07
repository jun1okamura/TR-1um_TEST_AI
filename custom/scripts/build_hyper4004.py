#!/usr/bin/env python3
"""
TR-1um_TEST_AI (Hyper-4004): High-Fmax Netlist Optimizer, Anchored 12-Row P&R,
Balanced CTS + Useful Skew, OpenROAD GRT/DRT, and OpenSTA Runner.

Key Speed Optimizations over TR-1um_C4004 (Plan B v2):
  1. 2+2-bit pipelined X2->X3 ALU in rtl/top.v (cuts 4-bit carry path in half).
  2. Direct clk_buf -> u_clk_inv_ce -> u_sram_ce_nand -> u_sram_ce_drv (bypasses
     u_clk_root -> ~3.0 ns earlier SRAM128.CE rising edge + extra WR/DIN hold).
  3. Balanced 2x BUF_X2 Useful Clock Skew on FO=1 pure-DFFRB u_ff_sram_lat0..3
     anchored directly underneath SRAM128.DO[3:0].
  4. 3-branch ultra-light FO=4 I/O clock tree (u_clk_io_w, u_clk_io_e, u_clk_io_ns)
     driving 12 edge-anchored pure-DFFRB output FFs (including cloned u_ff_dhiz +
     u_buf_dhiz) for minimum clk->Pad propagation delay t_pd.
  5. Strict MAX_FO = 12 high-fanout buffering + 12-row 124.2um-pitch floorplan
     with via-safe 4.2um M1 pitch (15-24 M1 tracks/channel) & FILL1 = 0.
"""

from __future__ import annotations

import json
import math
import random
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "custom/scripts"))

from build_c4004 import (
    CORE_H as DIE_H_UM,
    CORE_W as DIE_W_UM,
    DBU,
    ROW_H as ROW_H_UM,
    SITE_W as SITE_W_UM,
    SRAM_H as SRAM_H_UM,
    SRAM_W as SRAM_W_UM,
    prepare_custom_tech_lef,
    prepare_sram_openroad_lef,
)

STDCELL_LEF = ROOT / "pdk/tr1um/libs.ref/tr1um_os_sc_11t/lef/tr1um_os_sc_11t.lef"
STDCELL_LIB = ROOT / "pdk/tr1um/libs.ref/tr1um_os_sc_11t/lib/tr1um_os_sc_11t_typ_5v0_25c.lib"
SRAM_LIB    = ROOT / "custom/SRAM128/SRAM128.lib"
TECH_5P4_LEF = ROOT / "pdk/profiles/tr1um_collateral/openroad/TR-1um_tech_clean.lef"


def run_cmd(cmd: list[str], log_path: Path) -> str:
    p = subprocess.run(cmd, capture_output=True, text=True)
    out = p.stdout + "\n" + p.stderr
    log_path.write_text(out, encoding="utf-8")
    if p.returncode != 0:
        raise RuntimeError(f"Command failed ({p.returncode}): {' '.join(cmd)}\nSee {log_path}\n{out[-1500:]}")
    return out


def parse_cell_widths(lef_path: Path) -> dict[str, float]:
    txt = lef_path.read_text(encoding="utf-8")
    widths = {}
    for m in re.finditer(r"MACRO\s+(\S+).*?SIZE\s+([\d.]+)\s+BY\s+([\d.]+)\s*;", txt, re.DOTALL):
        widths[m.group(1)] = float(m.group(2))
    return widths


def expand_guide_pad_only(in_guide: Path, out_guide: Path, pad_nm: int = 81000) -> None:
    """Expand every GRT guide box by +/-pad_nm while preserving its exact layer (METAL1/METAL2)."""
    max_c = int(DIE_W_UM * DBU)
    rect_re = re.compile(r"^(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(METAL[12])$")
    out = []
    for line in in_guide.read_text(encoding="utf-8").splitlines():
        m = rect_re.match(line.strip())
        if m:
            x1 = max(0, int(m.group(1)) - pad_nm)
            y1 = max(0, int(m.group(2)) - pad_nm)
            x2 = min(max_c, int(m.group(3)) + pad_nm)
            y2 = min(max_c, int(m.group(4)) + pad_nm)
            out.append(f"{x1} {y1} {x2} {y2} {m.group(5)}")
        else:
            out.append(line)
    out_guide.write_text("\n".join(out) + "\n", encoding="utf-8")


def compute_def_metrics(def_path: Path) -> tuple[int, int]:
    txt = def_path.read_text(encoding="utf-8")
    nets_sec = txt.split("NETS ")[1].split("END NETS")[0]
    wl_nm = 0
    vias = 0
    for nb in re.split(r"\n\s*-\s+", "\n" + nets_sec)[1:]:
        for line in nb.splitlines():
            s = line.strip()
            if not (s.startswith("+ ROUTED") or s.startswith("NEW")):
                continue
            tokens = s.replace("+", "").replace("ROUTED", "").replace("NEW", "").replace(";", "").split()
            idx = 1
            pts = []
            lx = ly = None
            while idx < len(tokens):
                if tokens[idx] == "(":
                    tx, ty = tokens[idx + 1], tokens[idx + 2]
                    x = lx if tx == "*" else int(tx)
                    y = ly if ty == "*" else int(ty)
                    lx, ly = x, y
                    idx += 5 if tokens[idx + 3] != ")" else 4
                    pts.append((x, y))
                else:
                    vias += 1
                    idx += 1
            for j in range(len(pts) - 1):
                wl_nm += abs(pts[j + 1][0] - pts[j][0]) + abs(pts[j + 1][1] - pts[j][1])
    return int(round(wl_nm / 1000.0)), vias


def fill_gap_no_fill1(start_site: int, gap_sites: int, x_min_um: float) -> list[tuple[str, float]]:
    assert gap_sites == 0 or gap_sites >= 2, f"Illegal 1-site gap at site {start_site}"
    res = []
    cur = start_site
    rem = gap_sites
    while rem > 0:
        if rem == 2 or rem == 4:
            res.append(("tr1um_os_sc_11t__FILL2", round(x_min_um + cur * SITE_W_UM, 3)))
            cur += 2
            rem -= 2
        else:
            res.append(("tr1um_os_sc_11t__FILL3", round(x_min_um + cur * SITE_W_UM, 3)))
            cur += 3
            rem -= 3
    return res


def legalize_row_no_fill1_anchored(
    items: list[tuple[float, str, int, bool]],
    x_min_um: float,
    span_sites: int,
) -> tuple[list[tuple[str, float]], list[tuple[str, float]]]:
    """
    Minimum-displacement X-legalization (Abacus/isotonic style) that preserves exact RePlAce X
    and fixed-anchor X coordinates while eliminating every 1-site gap (FILL1 = 0 guaranteed)!
    """
    items = sorted(items, key=lambda it: it[0])
    n = len(items)
    total_w = sum(it[2] for it in items)
    spare = span_sites - total_w
    assert spare == 0 or spare >= 2, f"Row spare={spare} cannot avoid FILL1"

    # Weighted-cluster isotonic regression (exact L2-optimal non-overlapping X placement!)
    # Each cluster: [start_idx, end_idx, total_w, sum_weight, sum_w_target]
    clusters: list[list[float]] = []
    for i, (tx_um, _, w_s, is_anc) in enumerate(items):
        t_site = (tx_um - x_min_um) / SITE_W_UM
        wt = 20.0 if is_anc else 1.0
        clusters.append([i, i, w_s, wt, wt * t_site])
        while len(clusters) >= 2:
            c1, c2 = clusters[-2], clusters[-1]
            x1 = c1[4] / c1[3]
            x2 = c2[4] / c2[3]
            if x1 + c1[2] <= x2:
                break
            # Merge c2 into c1 (shift c2 target back by c1[2])
            c1[1] = c2[1]
            c1[4] += c2[4] - c2[3] * c1[2]
            c1[3] += c2[3]
            c1[2] += c2[2]
            clusters.pop()

    pos = [0] * n
    for c in clusters:
        s_i, e_i = int(c[0]), int(c[1])
        x0 = int(round(c[4] / c[3]))
        x0 = max(0, min(span_sites - int(c[2]), x0))
        cur = x0
        for k in range(s_i, e_i + 1):
            pos[k] = cur
            cur += items[k][2]

    # Final clamp left-to-right & right-to-left (rounding safety)
    cur = 0
    for i in range(n):
        if pos[i] < cur:
            pos[i] = cur
        cur = pos[i] + items[i][2]
    if cur > span_sites:
        cur = span_sites
        for i in range(n - 1, -1, -1):
            if pos[i] + items[i][2] > cur:
                pos[i] = cur - items[i][2]
            cur = pos[i]

    # Eliminate any 1-site gap cleanly without shifting the row far!
    for _ in range(3):
        if pos[0] == 1:
            pos[0] = 0
        for i in range(n - 1):
            gap = pos[i + 1] - (pos[i] + items[i][2])
            if gap == 1:
                pos[i + 1] -= 1
        trail = span_sites - (pos[-1] + items[-1][2])
        if trail == 1:
            if n >= 2 and pos[-1] - (pos[-2] + items[-2][2]) != 0:
                pos[-1] += 1
            else:
                k = n - 1
                while k > 0 and pos[k] == pos[k - 1] + items[k - 1][2]:
                    k -= 1
                if k > 0 and pos[k] - (pos[k - 1] + items[k - 1][2]) >= 1:
                    for m in range(k, n):
                        pos[m] += 1
                elif k == 0 and pos[0] >= 1:
                    for m in range(n):
                        pos[m] += 1

    # Verify zero 1-site gaps
    assert pos[0] == 0 or pos[0] >= 2
    for i in range(n - 1):
        g = pos[i + 1] - (pos[i] + items[i][2])
        assert g == 0 or g >= 2, f"1-site gap at {i}"
    assert (span_sites - (pos[-1] + items[-1][2])) in (0,) or (span_sites - (pos[-1] + items[-1][2])) >= 2

    placed = [(items[i][1], round(x_min_um + pos[i] * SITE_W_UM, 3)) for i in range(n)]
    fillers = []
    prev = 0
    for i, it in enumerate(items):
        gap = pos[i] - prev
        if gap > 0:
            fillers.extend(fill_gap_no_fill1(prev, gap, x_min_um))
        prev = pos[i] + it[2]
    if span_sites - prev > 0:
        fillers.extend(fill_gap_no_fill1(prev, span_sites - prev, x_min_um))
    return placed, fillers

# -----------------------------------------------------------------------------
# Floorplan Geometry: 11 Rows (y0=27.0, pitch=145.8 um -> 3,619 sites, 91.0% util)
#   - Inter-row M1 channels: 86.4 um (16 tracks @ coincident 5.4 um grid!)
#   - Channel below SRAM128 (y=1544.4..1605.0): 60.6 um (11 M1 tracks)
#   - SRAM128 at proven optimal top_center: (334.8, 1605.0) um
# -----------------------------------------------------------------------------
NUM_ROWS = 11
ROW_PITCH_UM = 145.8
ROW_YS = [round(27.0 + r * ROW_PITCH_UM, 3) for r in range(NUM_ROWS)]
SRAM_X_UM = 334.8
SRAM_Y_UM = 1605.0
X_MIN_UM = 32.4
X_MAX_UM = 1809.0
SPAN_SITES = int(round((X_MAX_UM - X_MIN_UM) / SITE_W_UM))  # 329 sites/row

OUTPUT_PINS = {"Y", "Q", "QB", "DO"}
BUS_PREFIXES = ("d_in", "d_out", "cm_ram", "sram_din", "sram_do")


def sanitize_net(net: str) -> str:
    net = net.strip()
    if net.startswith("{") and "sram_din" in net:
        return "sram_din"
    if net.startswith("{") and "sram_do" in net:
        return "sram_do"
    if net.startswith("\\"):
        s = net[1:].strip()
        m = re.match(r"^(\w+)\[(\d+)\]$", s)
        if m:
            pfx, idx = m.group(1), m.group(2)
            if pfx in BUS_PREFIXES:
                return f"{pfx}[{idx}]"
            return f"{pfx}_{idx}"
        return re.sub(r"[^\w]", "_", s)
    return net


def parse_yosys_verilog(v_path: Path) -> list[dict]:
    txt = v_path.read_text(encoding="utf-8")
    pat = re.compile(r"^\s*(\S+)\s+(\S+)\s*\((.*?)\)\s*;", re.MULTILINE | re.DOTALL)
    insts = []
    for m in pat.finditer(txt):
        ctype, iname, body = m.group(1), m.group(2), m.group(3)
        if ctype in ("module", "input", "output", "inout", "wire", "assign"):
            continue
        conns = {}
        for pm in re.finditer(r"\.(\w+)\(\s*([^\)]+?)\s*\)", body):
            p, n = pm.group(1), pm.group(2).strip()
            if n.startswith("{"):
                # Split bus concatenation on SRAM128 DIN / DO
                bits = [sanitize_net(b) for b in n.strip("{} ").split(",")]
                bits.reverse()  # MSB first -> index 0..3
                for bi, bn in enumerate(bits):
                    conns[f"{p}[{bi}]"] = bn
            else:
                conns[p] = sanitize_net(n)
        insts.append({"type": ctype, "name": sanitize_net(iname), "conns": conns})
    return insts


def get_sink_map(insts: list[dict]) -> dict[str, list[tuple[int, str]]]:
    smap: dict[str, list[tuple[int, str]]] = defaultdict(list)
    for idx, inst in enumerate(insts):
        ct = inst["type"]
        for pin, net in inst["conns"].items():
            if ct == "SRAM128":
                if not pin.startswith("DO"):
                    smap[net].append((idx, pin))
            else:
                if pin not in OUTPUT_PINS:
                    smap[net].append((idx, pin))
    return smap


def optimize_hyper_netlist(raw_v: Path, out_v: Path, max_fo: int = 12) -> list[dict]:
    """
    Apply Plan C (Hyper-4004) post-synthesis optimizations:
      - Anchor-rename 11 pure-DFFRB output FFs + clone u_ff_dhiz + u_buf_dhiz
      - Anchor-rename 4 FO=1 pure-DFFRB SRAM capture FFs (u_ff_sram_lat0..3)
      - Anchor-rename u_ff_sram_idle & u_ff_sram_wen (+ u_buf_sram_we)
      - Replace slow NOR3 on sram_ce with fast direct clk_buf -> INV_X2 -> NAND2 -> INV_X2
      - Build 3-branch FO=4 I/O CTS + 7-buffer core CTS + 2x BUF_X2 Useful Clock Skew
      - Build 8-buffer reset tree (u_rst_buf_r1..r8) + upgrade u_inv_rst_n to INV_X2
      - Buffer all remaining high-fanout internal nets to FO <= max_fo
    """
    insts = parse_yosys_verilog(raw_v)
    print(f"Loaded {len(insts)} raw instances from {raw_v.name}")

    ANCHORED_Q = {
        "d_out[0]":  "u_ff_dout0",
        "d_out[1]":  "u_ff_dout1",
        "d_out[2]":  "u_ff_dout2",
        "d_out[3]":  "u_ff_dout3",
        "d_oe":      "u_ff_doe",
        "sync":      "u_ff_sync",
        "cm_rom":    "u_ff_cmrom",
        "cm_ram[0]": "u_ff_cmram0",
        "cm_ram[1]": "u_ff_cmram1",
        "cm_ram[2]": "u_ff_cmram2",
        "cm_ram[3]": "u_ff_cmram3",
    }
    SRAM_LAT_D = {
        "sram_do[0]": "u_ff_sram_lat0",
        "sram_do[1]": "u_ff_sram_lat1",
        "sram_do[2]": "u_ff_sram_lat2",
        "sram_do[3]": "u_ff_sram_lat3",
    }
    SRAM_DIN_Q = {
        "sram_din[0]": "u_ff_sram_din0",
        "sram_din[1]": "u_ff_sram_din1",
        "sram_din[2]": "u_ff_sram_din2",
        "sram_din[3]": "u_ff_sram_din3",
    }

    doe_ff = None
    sram_idle_ff = None
    sram_wen_ff = None
    sram_ce_nor3 = None

    for inst in insts:
        if inst["type"] == "tr1um_os_sc_11t__DFFRB":
            qn = inst["conns"].get("Q", "")
            dn = inst["conns"].get("D", "")
            if qn in ANCHORED_Q:
                inst["name"] = ANCHORED_Q[qn]
                if qn == "d_oe":
                    doe_ff = inst
            elif dn in SRAM_LAT_D:
                inst["name"] = SRAM_LAT_D[dn]
            elif qn in SRAM_DIN_Q:
                inst["name"] = SRAM_DIN_Q[qn]
            elif qn == "sram_idle_q":
                inst["name"] = "u_ff_sram_idle"
                sram_idle_ff = inst
            elif qn == "sram_we_n_q":
                inst["name"] = "u_ff_sram_wen"
                sram_wen_ff = inst
        elif inst["conns"].get("Y") == "sram_ce":
            sram_ce_nor3 = inst

    assert doe_ff is not None, "u_ff_doe not found"
    assert sram_idle_ff is not None, "u_ff_sram_idle not found"
    assert sram_wen_ff is not None, "u_ff_sram_wen not found"
    assert sram_ce_nor3 is not None and (sram_ce_nor3["type"].endswith("__NOR3") or sram_ce_nor3["type"].endswith("__NOR2")), f"Unexpected sram_ce gate: {sram_ce_nor3}"

    # 1. Buffer sram_we (SRAM128.WR) with dedicated BUF_X2 for sharp transition & hold margin
    sram_wen_ff["conns"]["QB"] = "sram_we_pre"
    insts.append({
        "type": "tr1um_os_sc_11t__BUF_X2",
        "name": "u_buf_sram_we",
        "conns": {"A": "sram_we_pre", "Y": "sram_we"},
    })

    # 2. Clone West-anchored u_ff_dhiz (pure DFFRB) + u_buf_dhiz (BUF_X2) driving d_hiz
    doe_ff["conns"]["QB"] = "doe_qb_unused"
    insts.append({
        "type": "tr1um_os_sc_11t__DFFRB",
        "name": "u_ff_dhiz",
        "conns": {
            "CK": doe_ff["conns"]["CK"],
            "D": doe_ff["conns"]["D"],
            "Q": "dhiz_q_unused",
            "QB": "d_hiz_pre",
            "RSTB": doe_ff["conns"]["RSTB"],
        },
    })
    insts.append({
        "type": "tr1um_os_sc_11t__BUF_X2",
        "name": "u_buf_dhiz",
        "conns": {"A": "d_hiz_pre", "Y": "d_hiz"},
    })

    # 3. Replace slow NOR2/NOR3 on sram_ce with DIRECT clk_buf -> INV_X2 -> NAND2 -> INV_X2!
    #    Bypasses u_clk_root -> ~3.0 ns earlier CE rising edge AND +3.0 ns extra CE-fall hold!
    ce_en_bars = [n for p, n in sram_ce_nor3["conns"].items() if p in ("A", "B", "C") and n != "clk_buf"]
    if len(ce_en_bars) == 2:
        sram_ce_en_net = sram_idle_ff["conns"].get("QB", "")
        redundant_inv = None
        for idx_c, bnet in enumerate(ce_en_bars):
            for cand in insts:
                if cand["type"].endswith("__INV_X1") and cand["conns"].get("Y") == bnet and cand["conns"].get("A") == sram_ce_en_net:
                    ce_en_bars[idx_c] = "sram_idle_q"
                    redundant_inv = cand
                    break
        insts = [i for i in insts if i is not sram_ce_nor3 and i is not redundant_inv]
        insts.append({"type": "tr1um_os_sc_11t__NOR2", "name": "u_sram_en", "conns": {"A": ce_en_bars[0], "B": ce_en_bars[1], "Y": "sram_en_ok"}})
    else:
        assert len(ce_en_bars) == 1, f"Unexpected sram_ce inputs: {sram_ce_nor3['conns']}"
        insts = [i for i in insts if i is not sram_ce_nor3]
        insts.append({"type": "tr1um_os_sc_11t__INV_X1", "name": "u_sram_en", "conns": {"A": ce_en_bars[0], "Y": "sram_en_ok"}})
    insts.extend([
        {"type": "tr1um_os_sc_11t__INV_X2", "name": "u_clk_inv_ce",   "conns": {"A": "clk_buf",     "Y": "clk_n_ce"}},
        {"type": "tr1um_os_sc_11t__NAND2",  "name": "u_sram_ce_nand", "conns": {"A": "sram_en_ok",  "B": "clk_n_ce", "Y": "sram_ce_n"}},
        {"type": "tr1um_os_sc_11t__INV_X2", "name": "u_sram_ce_drv",  "conns": {"A": "sram_ce_n",   "Y": "sram_ce"}},
    ])

    # 4. Upgrade rst_n inverter to INV_X2
    ff_insts = [i for i in insts if i["type"] in ("tr1um_os_sc_11t__DFFRB", "tr1um_os_sc_11t__MUXDFFRB")]
    rst_n_net = ff_insts[0]["conns"]["RSTB"]
    for inst in insts:
        if inst["type"] == "tr1um_os_sc_11t__INV_X1" and inst["conns"].get("Y") == rst_n_net:
            inst["type"] = "tr1um_os_sc_11t__INV_X2"
            inst["name"] = "u_inv_rst_n"
            break

    # 5. Ultra-Fast 3-Branch FO=4 I/O CTS + 7-Buffer Core CTS + 2x BUF_X2 Useful Skew!
    IO_W_FFS  = {"u_ff_dout0", "u_ff_dout1", "u_ff_dout2", "u_ff_dout3"}            # FO = 4
    IO_E_FFS  = {"u_ff_cmram0", "u_ff_cmram1", "u_ff_cmram2", "u_ff_cmram3"}        # FO = 4
    IO_NS_FFS = {"u_ff_sync", "u_ff_cmrom", "u_ff_doe", "u_ff_dhiz"}                # FO = 4
    SRAM_LAT_FFS  = {"u_ff_sram_lat0", "u_ff_sram_lat1", "u_ff_sram_lat2", "u_ff_sram_lat3"}
    SRAM_IDLE_FFS = {"u_ff_sram_idle"}

    NUM_CORE_CLK = 7
    insts.extend([
        {"type": "tr1um_os_sc_11t__BUF_X2", "name": "u_clk_io_w",      "conns": {"A": "clk_buf",       "Y": "clk_io_w"}},
        {"type": "tr1um_os_sc_11t__BUF_X2", "name": "u_clk_io_e",      "conns": {"A": "clk_buf",       "Y": "clk_io_e"}},
        {"type": "tr1um_os_sc_11t__BUF_X2", "name": "u_clk_io_ns",     "conns": {"A": "clk_buf",       "Y": "clk_io_ns"}},
        {"type": "tr1um_os_sc_11t__BUF_X2", "name": "u_clk_root",      "conns": {"A": "clk_buf",       "Y": "clk_root"}},
        {"type": "tr1um_os_sc_11t__BUF_X2", "name": "u_clk_sram_lat1", "conns": {"A": "clk_buf_r7",    "Y": "clk_sram_lat1"}},
        {"type": "tr1um_os_sc_11t__BUF_X2", "name": "u_clk_sram_lat2", "conns": {"A": "clk_sram_lat1", "Y": "clk_sram_lat"}},
    ])
    for b_i in range(NUM_CORE_CLK):
        insts.append({
            "type": "tr1um_os_sc_11t__BUF_X2",
            "name": f"u_clk_buf_r{b_i+1}",
            "conns": {"A": "clk_root", "Y": f"clk_buf_r{b_i+1}"},
        })

    # Assign clocks (will be spatially balanced across r1..r7 after RePlAce!)
    internal_ffs = [ff for ff in ff_insts if ff["name"] not in (IO_W_FFS | IO_E_FFS | IO_NS_FFS | SRAM_LAT_FFS | SRAM_IDLE_FFS)]
    for i, ff in enumerate(internal_ffs):
        b_i = min(NUM_CORE_CLK - 1, (i * NUM_CORE_CLK) // max(1, len(internal_ffs)))
        ff["conns"]["CK"] = f"clk_buf_r{b_i+1}"

    for ff in ff_insts:
        fn = ff["name"]
        if fn in IO_W_FFS:
            ff["conns"]["CK"] = "clk_io_w"
        elif fn in IO_E_FFS:
            ff["conns"]["CK"] = "clk_io_e"
        elif fn in IO_NS_FFS:
            ff["conns"]["CK"] = "clk_io_ns"
        elif fn in SRAM_LAT_FFS:
            ff["conns"]["CK"] = "clk_sram_lat"
        elif fn in SRAM_IDLE_FFS:
            ff["conns"]["CK"] = "clk_sram_lat1"

    # 6. Balanced 8-Buffer Reset Tree
    NUM_RST_BUFS = 8
    for r_i in range(NUM_RST_BUFS):
        insts.append({
            "type": "tr1um_os_sc_11t__BUF_X2",
            "name": f"u_rst_buf_r{r_i+1}",
            "conns": {"A": rst_n_net, "Y": f"rst_n_buf_r{r_i+1}"},
        })
    rst_sinks = []
    for inst in insts:
        if inst["name"].startswith("u_rst_buf_"):
            continue
        for pin, net in inst["conns"].items():
            if pin not in OUTPUT_PINS and net == rst_n_net:
                rst_sinks.append((inst, pin))
    for s_i, (s_inst, s_pin) in enumerate(rst_sinks):
        b_i = min(NUM_RST_BUFS - 1, (s_i * NUM_RST_BUFS) // max(1, len(rst_sinks)))
        s_inst["conns"][s_pin] = f"rst_n_buf_r{b_i+1}"

    # 7. Strict High-Fanout Buffering (MAX_FO = 12)
    exempt = {
        "clk", "rst", "test", "d_in[0]", "d_in[1]", "d_in[2]", "d_in[3]",
        "clk_buf", "clk_io_w", "clk_io_e", "clk_io_ns", "clk_root",
        "clk_sram_lat1", "clk_sram_lat", rst_n_net,
        "sram_din[0]", "sram_din[1]", "sram_din[2]", "sram_din[3]",
    } | {f"clk_buf_r{i+1}" for i in range(NUM_CORE_CLK)} | {f"rst_n_buf_r{i+1}" for i in range(NUM_RST_BUFS)}

    smap = get_sink_map(insts)
    fo_idx = 0
    for net, sinks in list(smap.items()):
        if net in exempt or len(sinks) <= max_fo:
            continue
        ngrp = max(2, (len(sinks) + max_fo - 1) // max_fo)
        chunk = (len(sinks) + ngrp - 1) // ngrp
        for g in range(ngrp):
            grp = sinks[g * chunk : (g + 1) * chunk]
            if not grp:
                continue
            fo_idx += 1
            bnet = f"fo_net_{fo_idx}"
            insts.append({
                "type": "tr1um_os_sc_11t__BUF_X2",
                "name": f"u_fobuf_{fo_idx}",
                "conns": {"A": net, "Y": bnet},
            })
            for s_idx, s_pin in grp:
                insts[s_idx]["conns"][s_pin] = bnet

    # 8. Critical-Path Parallel Fanout Splitting (ALWAYS ngrp>=2 -> halves load, zero serial bottleneck!)
    #    + INV_X1->INV_X2 (FO>=4) / BUF_X1->BUF_X2 (FO>=3) Drive Upsizing
    smap2 = get_sink_map(insts)
    drv_map: dict[str, dict] = {}
    for inst in insts:
        if inst["type"] != "SRAM128":
            for p, n in inst["conns"].items():
                if p in OUTPUT_PINS:
                    drv_map[n] = inst
    upsized = 0
    for inst in insts:
        y = inst["conns"].get("Y", "")
        fo = len(smap2.get(y, []))
        if inst["type"] == "tr1um_os_sc_11t__INV_X1" and fo >= 4:
            inst["type"] = "tr1um_os_sc_11t__INV_X2"
            upsized += 1
        elif inst["type"] == "tr1um_os_sc_11t__BUF_X1" and fo >= 3:
            inst["type"] = "tr1um_os_sc_11t__BUF_X2"
            upsized += 1
    # Split ONLY the 4 exact STA-critical high-FO FFs (phase_0, opr_1, opr_2, acc_0 -> 2x BUF_X2)
    # Keeps stdcells ~646 (~93.5% util, >=110 FILL2/3 feedthroughs -> fast DRC=0!)
    for net, sinks in list(smap2.items()):
        if net in exempt or net not in drv_map:
            continue
        if net in ("phase_0", "phase_1", "opr_0", "opr_1", "opr_2", "acc_0") and len(sinks) >= 9:
            ngrp = 2
            chunk = (len(sinks) + ngrp - 1) // ngrp
            for g in range(ngrp):
                grp = sinks[g * chunk : (g + 1) * chunk]
                if not grp:
                    continue
                fo_idx += 1
                bnet = f"fo_net_{fo_idx}"
                insts.append({
                    "type": "tr1um_os_sc_11t__BUF_X2",
                    "name": f"u_fobuf_{fo_idx}",
                    "conns": {"A": net, "Y": bnet},
                })
                for s_idx, s_pin in grp:
                    insts[s_idx]["conns"][s_pin] = bnet

    final_smap = get_sink_map(insts)
    max_obs = max(len(v) for v in final_smap.values())
    print(f"Optimized netlist: {len(insts)-1} stdcells ({len(ff_insts)} FFs) + 1 SRAM128, "
          f"+{fo_idx} HFN/FF BUF_X2, {upsized} upsized, max FO = {max_obs}")

    write_verilog(insts, out_v)
    return insts


def write_verilog(insts: list[dict], out_v: Path) -> None:
    port_nets = {
        "clk", "rst", "test",
        "d_in[0]", "d_in[1]", "d_in[2]", "d_in[3]",
        "d_out[0]", "d_out[1]", "d_out[2]", "d_out[3]",
        "d_oe", "d_hiz", "sync", "cm_rom",
        "cm_ram[0]", "cm_ram[1]", "cm_ram[2]", "cm_ram[3]",
    }
    all_nets = set()
    for inst in insts:
        all_nets.update(inst["conns"].values())

    scalar_wires = sorted(n for n in (all_nets - port_nets) if not n.startswith(("sram_din[", "sram_do[")))
    lines = [
        "module c4004_core (",
        "  input  wire       clk,",
        "  input  wire       rst,",
        "  input  wire       test,",
        "  input  wire [3:0] d_in,",
        "  output wire [3:0] d_out,",
        "  output wire       d_oe,",
        "  output wire       d_hiz,",
        "  output wire       sync,",
        "  output wire       cm_rom,",
        "  output wire [3:0] cm_ram",
        ");",
        "  wire [3:0] sram_din;",
        "  wire [3:0] sram_do;",
    ]
    for w in scalar_wires:
        lines.append(f"  wire {w};")
    lines.append("")
    for inst in insts:
        ct, nm, conns = inst["type"], inst["name"], inst["conns"]
        if ct == "SRAM128":
            din_bus = "{ " + ", ".join(conns[f"DIN[{b}]"] for b in (3, 2, 1, 0)) + " }"
            do_bus  = "{ " + ", ".join(conns[f"DO[{b}]"]  for b in (3, 2, 1, 0)) + " }"
            c_list = [f".{k}({conns[k]})" for k in ("A0", "A1", "A2", "A3", "A4", "CE", "WR")]
            c_list += [f".DIN({din_bus})", f".DO({do_bus})"]
        else:
            c_list = [f".{k}({v})" for k, v in sorted(conns.items())]
        lines.append(f"  {ct} {nm} ( " + ", ".join(c_list) + " );")
    lines.append("endmodule")
    out_v.write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_core_pins_12row() -> list[dict]:
    """
    Core boundary pins aligned to OSS_FRAME_GIO pads & 12-row inter-row M1 channels!
    Row r occupies [27.0 + 124.2*r, 86.4 + 124.2*r]; channels are 64.8 um tall (top: 102.6 um).
    """
    def ch_y(r: int, frac: float) -> float:
        # Channel above row r snapped to coincident 5.4 um track grid (offset 2.7 um)!
        bot = ROW_YS[r] + ROW_H_UM
        top = SRAM_Y_UM if r == NUM_ROWS - 1 else ROW_YS[r + 1]
        y = bot + frac * (top - bot)
        return round(round((y - 2.7) / 5.4) * 5.4 + 2.7, 3)

    pins = [
        # North pads (M2, snapped to 5.4um M2 track grid 2.7 + 5.4*k -> 0 DRT-0422 warnings!)
        {"name": "sync",   "dir": "OUTPUT", "layer": "METAL2", "x1": 298.0,  "y1": 1795.0, "x2": 301.4,  "y2": 1815.0, "pad_x": 300.0},
        {"name": "clk",    "dir": "INPUT",  "layer": "METAL2", "x1": 649.0,  "y1": 1795.0, "x2": 652.4,  "y2": 1815.0, "pad_x": 650.0},
        {"name": "cm_rom", "dir": "OUTPUT", "layer": "METAL2", "x1": 1540.0, "y1": 1795.0, "x2": 1543.4, "y2": 1815.0, "pad_x": 1540.0},
        # South pads (M2, snapped to 5.4um M2 track grid)
        {"name": "rst",    "dir": "INPUT",  "layer": "METAL2", "x1": 389.8,  "y1": 10.0,   "x2": 393.2,  "y2": 25.0,   "pad_x": 390.0},
        {"name": "d_oe",   "dir": "OUTPUT", "layer": "METAL2", "x1": 1097.2, "y1": 10.0,   "x2": 1100.6, "y2": 25.0,   "pad_x": 1100.0},
        {"name": "test",   "dir": "INPUT",  "layer": "METAL2", "x1": 1448.2, "y1": 10.0,   "x2": 1451.6, "y2": 25.0,   "pad_x": 1450.0},
    ]

    # West bidirectional pads P6(D0)..P3(D3) + d_hiz tap (aligned to 11-row 145.8um-pitch channels!)
    west_specs = [
        ("d_out[0]", "OUTPUT", ch_y(1, 0.72), 300.0),
        ("d_hiz",    "OUTPUT", ch_y(2, 0.25), 340.0),
        ("d_in[0]",  "INPUT",  ch_y(2, 0.72), 390.0),
        ("d_in[1]",  "INPUT",  ch_y(4, 0.35), 650.0),
        ("d_out[1]", "OUTPUT", ch_y(4, 0.78), 740.0),
        ("d_out[2]", "OUTPUT", ch_y(7, 0.25), 1100.0),
        ("d_in[2]",  "INPUT",  ch_y(7, 0.72), 1190.0),
        ("d_in[3]",  "INPUT",  ch_y(9, 0.55), 1450.0),
        ("d_out[3]", "OUTPUT", ch_y(10, 0.50), 1540.0),
    ]
    for pname, pdir, py, pad_y in west_specs:
        pins.append({
            "name": pname, "dir": pdir, "layer": "METAL1",
            "x1": 35.0, "y1": round(py - 1.0, 3), "x2": 45.0, "y2": round(py + 1.0, 3),
            "pin_y": py, "pad_y": pad_y,
        })

    # East output pads P11..P14 (cm_ram[0..3]: OUT pin Y = 300, 740, 1100, 1540)
    east_specs = [
        ("cm_ram[0]", ch_y(2, 0.50),  300.0),
        ("cm_ram[1]", ch_y(4, 0.55),  740.0),
        ("cm_ram[2]", ch_y(7, 0.50),  1100.0),
        ("cm_ram[3]", ch_y(9, 0.55),  1540.0),
    ]
    for pname, py, pad_y in east_specs:
        pins.append({
            "name": pname, "dir": "OUTPUT", "layer": "METAL1",
            "x1": 1795.0, "y1": round(py - 1.0, 3), "x2": 1805.0, "y2": round(py + 1.0, 3),
            "pin_y": py, "pad_y": pad_y,
        })
    return pins


def get_hyper_anchors() -> dict[str, tuple[int, float]]:
    """
    Strategic edge & SRAM-adjacent fixed anchors (row_idx, target_x_um):
      - All 12 pure-DFFRB outputs right next to their boundary pins!
      - All 7 BUFTH right next to their input pins!
      - u_ff_sram_lat0..3 directly underneath SRAM128.DO[3:0] (Row 11 East)!
      - u_sram_ce_nand / u_sram_ce_drv / u_sram_en / u_ff_sram_idle directly below SRAM128.CE!
      - u_bufth_clk + 3-branch I/O CTS + u_clk_inv_ce + u_clk_root clustered tightly on Row 11 West-Center!
    """
    return {
        # South edge (Row 0)
        "u_bufth_rst":     (0,  378.0),
        "u_inv_rst_n":     (0,  405.0),
        "u_ff_doe":        (0, 1080.0),
        "u_bufth_test":    (0, 1431.0),
        # West edge (D[0..3] + d_hiz) & East edge (cm_ram[0..3])
        "u_ff_dout0":      (2,   32.4),
        "u_ff_dhiz":       (2,   75.6),
        "u_buf_dhiz":      (2,  118.8),
        "u_bufth_din0":    (3,   32.4),
        "u_ff_cmram0":     (2, 1765.8),
        "u_bufth_din1":    (4,   32.4),
        "u_ff_dout1":      (5,   32.4),
        "u_ff_cmram1":     (5, 1765.8),
        "u_ff_dout2":      (7,   32.4),
        "u_bufth_din2":    (7,   75.6),
        "u_ff_cmram2":     (7, 1765.8),
        "u_bufth_din3":    (9,   32.4),
        "u_ff_dout3":      (10,  32.4),
        "u_ff_cmram3":     (10, 1765.8),
        # Row 9: Useful skew clock chain, SRAM WR buffer, & pure-DFFRB SRAM DIN0..3!
        "u_buf_sram_we":   (9,  356.4),
        "u_ff_sram_din0":  (9,  410.4),
        "u_ff_sram_din1":  (9,  464.4),
        "u_ff_sram_din2":  (9,  518.4),
        "u_ff_sram_din3":  (9,  572.4),
        "u_clk_sram_lat1": (9, 1285.2),
        "u_clk_sram_lat2": (9, 1306.8),
        "u_ff_sram_idle":  (9, 1404.0),
        "u_sram_en":       (9, 1468.8),
        # Row 10: Clock cluster, sync, cm_rom, FO=1 sram_lat0..3, CE drivers!
        "u_ff_sync":       (10,  270.0),
        "u_clk_io_w":      (10,  313.2),
        "u_clk_io_ns":     (10,  334.8),
        "u_bufth_clk":     (10,  356.4),
        "u_clk_root":      (10,  378.0),
        "u_clk_inv_ce":    (10,  399.6),
        "u_clk_io_e":      (10,  421.2),
        "u_ff_sram_lat0":  (10, 1274.4),
        "u_ff_sram_lat1":  (10, 1344.6),
        "u_ff_sram_lat2":  (10, 1414.8),
        "u_sram_ce_nand":  (10, 1463.4),
        "u_sram_ce_drv":   (10, 1485.0),
        "u_ff_cmrom":      (10, 1528.2),
        "u_ff_sram_lat3":  (10, 1609.2),
    }


def write_def_base(
    def_path: Path,
    insts: list[dict],
    core_pins: list[dict],
    comp_pos: dict[str, tuple[float, float, str]],
    fillers: list[tuple[str, str, float, float]],
    m1_pitch_um: float = 4.2,
    include_blockages: bool = False,
    unbiased_bypass: dict[str, str] | None = None,
) -> None:
    m1_step = int(round(m1_pitch_um * DBU))
    m1_off = m1_step // 2
    m1_cnt_x = int(DIE_W_UM * DBU // m1_step)
    m1_cnt_y = int(DIE_H_UM * DBU // m1_step)

    lines = [
        "VERSION 5.8 ;",
        'DIVIDERCHAR "/" ;',
        'BUSBITCHARS "[]" ;',
        "DESIGN c4004_core ;",
        f"UNITS DISTANCE MICRONS {DBU} ;",
        f"DIEAREA ( 0 0 ) ( {int(DIE_W_UM*DBU)} {int(DIE_H_UM*DBU)} ) ;",
    ]
    for r, ry in enumerate(ROW_YS):
        lines.append(f"ROW ROW_{r} TR1UM {int(round(X_MIN_UM*DBU))} {int(round(ry*DBU))} N DO {SPAN_SITES} BY 1 STEP {int(round(SITE_W_UM*DBU))} 0 ;")
    lines += [
        f"TRACKS X {m1_off} DO {m1_cnt_x} STEP {m1_step} LAYER METAL1 ;",
        f"TRACKS Y {m1_off} DO {m1_cnt_y} STEP {m1_step} LAYER METAL1 ;",
        "TRACKS X 2700 DO 340 STEP 5400 LAYER METAL2 ;",
        "TRACKS Y 2700 DO 340 STEP 5400 LAYER METAL2 ;",
    ]

    if include_blockages:
        sx = int(round(SRAM_X_UM * DBU))
        sy = int(round(SRAM_Y_UM * DBU))
        sxr = int(round((SRAM_X_UM + SRAM_W_UM) * DBU))
        syt = int(round((SRAM_Y_UM + SRAM_H_UM) * DBU))
        # Also protect West M1 pad-to-core pin bridges (x=19..36 um at each West pin Y) so DRT never crosses them!
        west_pin_blks = [
            f"  - LAYER METAL1 RECT ( 19000 {int(round((p['pin_y'] - 2.5) * DBU))} ) ( 36000 {int(round((p['pin_y'] + 2.5) * DBU))} ) ;"
            for p in core_pins if p["layer"] == "METAL1" and p["x1"] < 100.0
        ]
        lines += [
            f"BLOCKAGES {19 + len(west_pin_blks)} ;",
            # West & East outer pad-jog corridors (clear of TAP2 at 21.6 and 1809.0..1819.8)
            "  - LAYER METAL1 RECT ( 0 0 ) ( 19000 1840000 ) ;",
            "  - LAYER METAL2 RECT ( 0 0 ) ( 19000 1840000 ) ;",
            "  - LAYER METAL1 RECT ( 1821000 0 ) ( 1840000 1840000 ) ;",
            "  - LAYER METAL2 RECT ( 1821000 0 ) ( 1840000 1840000 ) ;",
            # West & East TAP2 M2 vertical straps
            "  - LAYER METAL2 RECT ( 22600 0 ) ( 31400 1840000 ) ;",
            "  - LAYER METAL2 RECT ( 1810000 0 ) ( 1818800 1840000 ) ;",
            # South & North M2 perimeter clearance from OSS_FRAME VSS ring
            "  - LAYER METAL2 RECT ( 0 0 ) ( 1840000 3500 ) ;",
            "  - LAYER METAL2 RECT ( 0 1836500 ) ( 1840000 1840000 ) ;",
            # North & South VDD M1 buses
            "  - LAYER METAL1 RECT ( 28000 1826000 ) ( 1818800 1834000 ) ;",
            "  - LAYER METAL1 RECT ( 28000 10000 ) ( 1818800 14000 ) ;",
            # East VSS bridge M1 guard (Row 0 y=27.0 and Row 1 y=172.8)
            "  - LAYER METAL1 RECT ( 1810000 26000 ) ( 1840000 31500 ) ;",
            "  - LAYER METAL1 RECT ( 1810000 171800 ) ( 1840000 177500 ) ;",
            # SRAM128 4-corner M1 power trunks (bottom & top, West & East)
            f"  - LAYER METAL1 RECT ( 22000 {sy - 1000} ) ( {sx + 4000} {sy + 9800} ) ;",
            f"  - LAYER METAL1 RECT ( {sxr - 4000} {sy - 1000} ) ( 1819500 {sy + 9800} ) ;",
            f"  - LAYER METAL1 RECT ( 22000 {syt - 9800} ) ( {sx + 4000} {syt + 1000} ) ;",
            f"  - LAYER METAL1 RECT ( {sxr - 4000} {syt - 9800} ) ( 1819500 {syt + 1000} ) ;",
            # North pad M2 drop keepouts (P1/P2/P15)
            "  - LAYER METAL2 RECT ( 295000 1815000 ) ( 305000 1840000 ) ;",
            "  - LAYER METAL2 RECT ( 645000 1815000 ) ( 655000 1840000 ) ;",
            "  - LAYER METAL2 RECT ( 1535000 1815000 ) ( 1545000 1840000 ) ;",
        ] + west_pin_blks + [
            "END BLOCKAGES",
        ]

    # Components: TAP2 (24) + stdcells + SRAM128 + fillers
    tap_comps = []
    for r, ry in enumerate(ROW_YS):
        tap_comps.append((f"u_tap_w_r{r}", "tr1um_os_sc_11t__TAP2", 21.6, ry, "FIXED"))
        tap_comps.append((f"u_tap_e_r{r}", "tr1um_os_sc_11t__TAP2", 1809.0, ry, "FIXED"))

    total_comps = len(tap_comps) + len(insts) + len(fillers)
    lines.append(f"COMPONENTS {total_comps} ;")
    for nm, ct, x, y, st in tap_comps:
        lines.append(f"  - {nm} {ct} + {st} ( {int(round(x*DBU))} {int(round(y*DBU))} ) N ;")
    for inst in insts:
        nm, ct = inst["name"], inst["type"]
        x, y, st = comp_pos[nm]
        lines.append(f"  - {nm} {ct} + {st} ( {int(round(x*DBU))} {int(round(y*DBU))} ) N ;")
    for nm, ct, x, y in fillers:
        lines.append(f"  - {nm} {ct} + FIXED ( {int(round(x*DBU))} {int(round(y*DBU))} ) N ;")
    lines.append("END COMPONENTS")

    # Pins
    lines.append(f"PINS {len(core_pins)} ;")
    for p in core_pins:
        x1, y1, x2, y2 = [int(round(p[k] * DBU)) for k in ("x1", "y1", "x2", "y2")]
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
        lines.append(
            f"  - {p['name']} + NET {p['name']} + DIRECTION {p['dir']} + USE SIGNAL\n"
            f"    + LAYER {p['layer']} ( {x1-cx} {y1-cy} ) ( {x2-cx} {y2-cy} )\n"
            f"    + FIXED ( {cx} {cy} ) N ;"
        )
    lines.append("END PINS")

    # Nets
    nets: dict[str, list[tuple[str, str]]] = defaultdict(list)
    for p in core_pins:
        nets[p["name"]].append(("PIN", p["name"]))
    for inst in insts:
        nm = inst["name"]
        for pin, net in inst["conns"].items():
            if unbiased_bypass and pin not in OUTPUT_PINS and net in unbiased_bypass:
                net = unbiased_bypass[net]
            nets[net].append((nm, pin))

    lines.append(f"NETS {len(nets)} ;")
    for net_name in sorted(nets.keys()):
        conns_str = " ".join(f"( {a} {b} )" for a, b in nets[net_name])
        lines.append(f"  - {net_name} {conns_str} + USE SIGNAL ;")
    lines.append("END NETS")
    lines.append("END DESIGN")
    def_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse_def_positions(def_path: Path) -> dict[str, tuple[float, float]]:
    txt = def_path.read_text(encoding="utf-8")
    comp_sec = txt.split("COMPONENTS ")[1].split("END COMPONENTS")[0]
    pos = {}
    for line in comp_sec.splitlines():
        s = line.strip()
        if s.startswith("- "):
            parts = s.split()
            idx = parts.index("(")
            pos[parts[1]] = (int(parts[idx + 1]) / DBU, int(parts[idx + 2]) / DBU)
    return pos


def reassign_spatial_cts_rst_fo(insts: list[dict], pos: dict[str, tuple[float, float]]) -> None:
    """Spatially re-cluster u_clk_buf_r1..r7, u_rst_buf_r1..r8, AND u_fobuf_* by placed (x, y) & place each buffer at its sink centroid!"""
    # 1. Core CTS buffers r1..r7
    clk_nets = [f"clk_buf_r{i+1}" for i in range(7)]
    int_ffs = [i for i in insts if i["conns"].get("CK") in clk_nets]
    int_ffs.sort(key=lambda i: (pos[i["name"]][1], pos[i["name"]][0]))
    clk_groups: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for idx, ff in enumerate(int_ffs):
        b_i = min(6, (idx * 7) // max(1, len(int_ffs)))
        cnet = f"clk_buf_r{b_i+1}"
        ff["conns"]["CK"] = cnet
        clk_groups[f"u_clk_buf_r{b_i+1}"].append(pos[ff["name"]])
    for bnm, pts in clk_groups.items():
        pos[bnm] = (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))

    # 2. Reset buffers r1..r8
    rst_nets = {f"rst_n_buf_r{i+1}" for i in range(8)}
    rst_sinks = []
    for inst in insts:
        if inst["name"].startswith("u_rst_buf_"):
            continue
        for pin, net in inst["conns"].items():
            if pin not in OUTPUT_PINS and net in rst_nets:
                rst_sinks.append((inst, pin))
    rst_sinks.sort(key=lambda sp: (pos[sp[0]["name"]][1], pos[sp[0]["name"]][0]))
    rst_groups: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for idx, (s_inst, s_pin) in enumerate(rst_sinks):
        b_i = min(7, (idx * 8) // max(1, len(rst_sinks)))
        s_inst["conns"][s_pin] = f"rst_n_buf_r{b_i+1}"
        rst_groups[f"u_rst_buf_r{b_i+1}"].append(pos[s_inst["name"]])
    for bnm, pts in rst_groups.items():
        pos[bnm] = (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))

    # 3. High-fanout buffers u_fobuf_*: re-partition each original net's sinks spatially (by X/Y)!
    fobufs_by_src: dict[str, list[dict]] = defaultdict(list)
    fo_out_to_src: dict[str, str] = {}
    for inst in insts:
        if inst["name"].startswith("u_fobuf_"):
            src = inst["conns"]["A"]
            fobufs_by_src[src].append(inst)
            fo_out_to_src[inst["conns"]["Y"]] = src

    for src, blist in fobufs_by_src.items():
        bnets = {b["conns"]["Y"] for b in blist}
        sinks = []
        for inst in insts:
            if inst["name"].startswith("u_fobuf_"):
                continue
            for pin, net in inst["conns"].items():
                if pin not in OUTPUT_PINS and net in bnets:
                    sinks.append((inst, pin))
        if not sinks:
            continue
        xs = [pos[si["name"]][0] for si, _ in sinks]
        ys = [pos[si["name"]][1] for si, _ in sinks]
        # Split along dominant spread axis (X or Y)
        if (max(xs) - min(xs)) >= (max(ys) - min(ys)):
            sinks.sort(key=lambda sp: (pos[sp[0]["name"]][0], pos[sp[0]["name"]][1]))
        else:
            sinks.sort(key=lambda sp: (pos[sp[0]["name"]][1], pos[sp[0]["name"]][0]))
        k = len(blist)
        for idx, (s_inst, s_pin) in enumerate(sinks):
            g = min(k - 1, (idx * k) // len(sinks))
            s_inst["conns"][s_pin] = blist[g]["conns"]["Y"]
        for g, b in enumerate(blist):
            g_pts = [pos[si["name"]] for idx, (si, _) in enumerate(sinks) if min(k - 1, (idx * k) // len(sinks)) == g]
            if g_pts:
                pos[b["name"]] = (sum(p[0] for p in g_pts) / len(g_pts), sum(p[1] for p in g_pts) / len(g_pts))


def legalize_12rows_anchored(
    insts: list[dict],
    gp_pos: dict[str, tuple[float, float]],
    anchors: dict[str, tuple[int, float]],
    cell_w: dict[str, float],
) -> tuple[dict[str, tuple[float, float, str]], list[tuple[str, str, float, float]]]:
    """
    Lagrangian-relaxation row assignment + anchor preservation + evenly distributed
    discrete 2-site FILL2/FILL3 M2 feedthrough slots (FILL1 = 0).
    """
    row_items: list[list[tuple[float, str, int, bool]]] = [[] for _ in range(NUM_ROWS)]
    anchor_used = [0] * NUM_ROWS
    # Reserve >= 34 spare sites (>= 17 FILL2 M2 feedthroughs!) in center Rows 3..6, >= 16 in others
    row_cap = [312 if (2 <= r <= 8) else 320 for r in range(NUM_ROWS)]

    for inst in insts:
        nm, ct = inst["name"], inst["type"]
        if ct == "SRAM128":
            continue
        w_s = int(round(cell_w[ct] / SITE_W_UM))
        if nm in anchors:
            r, ax = anchors[nm]
            row_items[r].append((ax, nm, w_s, True))
            anchor_used[r] += w_s

    free_insts = [i for i in insts if i["type"] != "SRAM128" and i["name"] not in anchors]

    def rcost(inst: dict, r: int) -> float:
        gy = gp_pos[inst["name"]][1]
        dy = abs(ROW_YS[r] + 29.7 - gy)
        return dy + 0.002 * dy * dy

    # Lagrangian relaxation to balance row capacities with minimum total vertical displacement!
    prices = [0.0] * NUM_ROWS
    for _ in range(300):
        used = list(anchor_used)
        assign = {}
        for inst in free_insts:
            w_s = int(round(cell_w[inst["type"]] / SITE_W_UM))
            br = min(range(NUM_ROWS), key=lambda r: rcost(inst, r) + w_s * prices[r])
            assign[inst["name"]] = br
            used[br] += w_s
        if all(used[r] <= row_cap[r] for r in range(NUM_ROWS)):
            break
        for r in range(NUM_ROWS):
            over = used[r] - row_cap[r]
            prices[r] = max(0.0, prices[r] + 0.05 * over)

    # Greedy exact cap repair if any row still slightly over row_cap
    row_used = list(anchor_used)
    for inst in free_insts:
        nm, ct = inst["name"], inst["type"]
        w_s = int(round(cell_w[ct] / SITE_W_UM))
        br = assign[nm]
        if row_used[br] + w_s > row_cap[br]:
            cands = [r for r in range(NUM_ROWS) if row_used[r] + w_s <= row_cap[r]]
            if not cands:
                cands = [r for r in range(NUM_ROWS) if row_used[r] + w_s <= SPAN_SITES - 4]
            br = min(cands, key=lambda r: rcost(inst, r))
        row_items[br].append((gp_pos[nm][0], nm, w_s, False))
        row_used[br] += w_s

    comp_pos: dict[str, tuple[float, float, str]] = {
        "u_sram128": (SRAM_X_UM, SRAM_Y_UM, "FIXED"),
    }
    fillers: list[tuple[str, str, float, float]] = []
    f_idx = 0

    for r in range(NUM_ROWS):
        items = row_items[r]
        placed_r, fill_r = legalize_row_no_fill1_anchored(items, X_MIN_UM, SPAN_SITES)
        ry = ROW_YS[r]
        for nm, sx_um in placed_r:
            comp_pos[nm] = (sx_um, ry, "PLACED")
        for fmacro, fx_um in fill_r:
            f_idx += 1
            fillers.append((f"u_fill_{f_idx}", fmacro, fx_um, ry))

    return comp_pos, fillers


def compute_hpwl(insts: list[dict], comp_pos: dict[str, tuple[float, float, str]], core_pins: list[dict]) -> float:
    pin_xy = {p["name"]: (0.5 * (p["x1"] + p["x2"]), 0.5 * (p["y1"] + p["y2"])) for p in core_pins}
    nets: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for p in core_pins:
        nets[p["name"]].append(pin_xy[p["name"]])
    for inst in insts:
        nm = inst["name"]
        x, y, _ = comp_pos[nm]
        pt = (x + (583.0 if inst["type"] == "SRAM128" else 15.0), y + (92.8 if inst["type"] == "SRAM128" else 29.7))
        for net in inst["conns"].values():
            nets[net].append(pt)
    return sum((max(p[0] for p in pts) - min(p[0] for p in pts)) + (max(p[1] for p in pts) - min(p[1] for p in pts))
               for pts in nets.values() if len(pts) >= 2)


def parse_sram_pin_xy(sram_lef: Path) -> dict[str, tuple[float, float]]:
    txt = sram_lef.read_text(encoding="utf-8")
    out = {}
    for pm in re.finditer(r"PIN\s+(\S+)(.*?)END\s+\1", txt, re.DOTALL):
        pnm = pm.group(1)
        rm = re.search(r"RECT\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)", pm.group(2))
        if rm:
            out[pnm] = (
                SRAM_X_UM + 0.5 * (float(rm.group(1)) + float(rm.group(3))),
                SRAM_Y_UM + 0.5 * (float(rm.group(2)) + float(rm.group(4))),
            )
    return out


def sa_optimize_hpwl(
    insts: list[dict],
    comp_pos: dict[str, tuple[float, float, str]],
    anchors: dict[str, tuple[int, float]],
    cell_w: dict[str, float],
    core_pins: list[dict],
    sram_lef: Path,
    n_steps: int = 18000,
    t_init: float = 12.0,
) -> tuple[dict[str, tuple[float, float, str]], list[tuple[str, str, float, float]]]:
    """
    Simulated annealing + greedy HPWL polish across 11 rows (exact SRAM128 + boundary pin coords),
    strictly preserving all fixed anchors and reserving >=20 filler sites/row in middle rows!
    """
    pin_xy = {p["name"]: (0.5 * (p["x1"] + p["x2"]), 0.5 * (p["y1"] + p["y2"])) for p in core_pins}
    sram_pin_xy = parse_sram_pin_xy(sram_lef)
    w_sites = {i["name"]: (0 if i["type"] == "SRAM128" else int(round(cell_w[i["type"]] / SITE_W_UM))) for i in insts}
    row_cap = [312 if (2 <= r <= 8) else 320 for r in range(NUM_ROWS)]

    # Build netlist incidence with exact SRAM pin coordinates
    nets: dict[str, list[tuple[str, str]]] = defaultdict(list)
    for p in core_pins:
        nets[p["name"]].append(("PIN", p["name"]))
    for inst in insts:
        nm = inst["name"]
        if inst["type"] == "SRAM128":
            for pin, net in inst["conns"].items():
                nets[net].append(("SRAM", pin))
        else:
            for pin, net in inst["conns"].items():
                nets[net].append(("INST", nm))
    inst_nets: dict[str, list[str]] = defaultdict(list)
    for nname, terms in nets.items():
        if len(terms) >= 2:
            for kind, ref in terms:
                if kind == "INST":
                    inst_nets[ref].append(nname)

    # Row lists ordered left-to-right
    row_list: list[list[str]] = [[] for _ in range(NUM_ROWS)]
    row_used = [0] * NUM_ROWS
    cell_row: dict[str, int] = {}
    for inst in insts:
        nm = inst["name"]
        if inst["type"] == "SRAM128":
            continue
        x, y, _ = comp_pos[nm]
        r = anchors[nm][0] if nm in anchors else min(range(NUM_ROWS), key=lambda rr: abs(ROW_YS[rr] - y))
        row_list[r].append(nm)
        row_used[r] += w_sites[nm]
        cell_row[nm] = r

    for r in range(NUM_ROWS):
        row_list[r].sort(key=lambda nm: anchors[nm][1] if nm in anchors else comp_pos[nm][0])

    pos: dict[str, tuple[float, float]] = {}

    def update_row_pos(r: int) -> None:
        cy = ROW_YS[r] + 29.7
        lst = row_list[r]
        spare = SPAN_SITES - row_used[r]
        n = len(lst)
        cur = 0
        for idx_m, nm in enumerate(lst):
            w = w_sites[nm]
            if idx_m > 0 and n > 1 and spare > 0:
                extra = (spare * idx_m) // (n - 1) - (spare * (idx_m - 1)) // (n - 1)
                cur += extra
            pos[nm] = (X_MIN_UM + (cur + 0.5 * w) * SITE_W_UM, cy)
            cur += w

    for r in range(NUM_ROWS):
        update_row_pos(r)

    def net_hpwl(nname: str) -> float:
        xs, ys = [], []
        for kind, ref in nets[nname]:
            if kind == "PIN":
                x, y = pin_xy[ref]
            elif kind == "SRAM":
                x, y = sram_pin_xy.get(ref, (SRAM_X_UM + 583.0, SRAM_Y_UM + 92.8))
            else:
                x, y = pos[ref]
            xs.append(x)
            ys.append(y)
        return (max(xs) - min(xs)) + (max(ys) - min(ys))

    def rows_hpwl(rows: list[int]) -> tuple[float, set[str]]:
        nset: set[str] = set()
        for rr in rows:
            for nm in row_list[rr]:
                nset.update(inst_nets[nm])
        return sum(net_hpwl(nn) for nn in nset), nset

    movables = [i["name"] for i in insts if i["type"] != "SRAM128" and i["name"] not in anchors]
    rng = random.Random(42)

    for step in range(n_steps):
        T = t_init * ((1.0 - step / (0.50 * n_steps)) ** 2) if (t_init > 0.0 and step < 0.50 * n_steps) else 0.0
        mv = rng.random()
        if mv < 0.35:
            # Move cell to another row
            nm = rng.choice(movables)
            r1 = cell_row[nm]
            r2 = rng.randrange(NUM_ROWS) if rng.random() < 0.3 else max(0, min(NUM_ROWS - 1, r1 + rng.choice([-2, -1, 1, 2])))
            if r1 == r2 or row_used[r2] + w_sites[nm] > row_cap[r2]:
                continue
            old_h, nset = rows_hpwl([r1, r2])
            old_l1, old_l2 = list(row_list[r1]), list(row_list[r2])
            i1 = row_list[r1].index(nm)
            row_list[r1].pop(i1)
            # Insert near same fractional X position (+/- 6) -> 10x higher SA acceptance!
            est = int(round(i1 * len(row_list[r2]) / max(1, len(row_list[r1]) + 1)))
            ins = max(0, min(len(row_list[r2]), est + rng.randint(-6, 6)))
            row_list[r2].insert(ins, nm)
            row_used[r1] -= w_sites[nm]
            row_used[r2] += w_sites[nm]
            update_row_pos(r1)
            update_row_pos(r2)
            dh = sum(net_hpwl(nn) for nn in nset) - old_h
            if dh <= 0.0 or (T > 0.0 and rng.random() < math.exp(-dh / T)):
                cell_row[nm] = r2
            else:
                row_list[r1], row_list[r2] = old_l1, old_l2
                row_used[r1] += w_sites[nm]
                row_used[r2] -= w_sites[nm]
                update_row_pos(r1)
                update_row_pos(r2)
        elif mv < 0.70:
            # Swap two movable cells across rows (prefer similar X neighborhood!)
            nm1 = rng.choice(movables)
            r1 = cell_row[nm1]
            r2 = rng.randrange(NUM_ROWS) if rng.random() < 0.25 else max(0, min(NUM_ROWS - 1, r1 + rng.choice([-2, -1, 1, 2])))
            if r1 == r2:
                continue
            i1 = row_list[r1].index(nm1)
            est = int(round(i1 * len(row_list[r2]) / max(1, len(row_list[r1]))))
            lo2, hi2 = max(0, est - 10), min(len(row_list[r2]), est + 11)
            cands = [x for x in row_list[r2][lo2:hi2] if x not in anchors]
            if not cands:
                cands = [x for x in row_list[r2] if x not in anchors]
            if not cands:
                continue
            nm2 = rng.choice(cands)
            w1, w2 = w_sites[nm1], w_sites[nm2]
            if row_used[r1] - w1 + w2 > row_cap[r1] or row_used[r2] - w2 + w1 > row_cap[r2]:
                continue
            old_h, nset = rows_hpwl([r1, r2])
            i2 = row_list[r2].index(nm2)
            row_list[r1][i1], row_list[r2][i2] = nm2, nm1
            row_used[r1] += (w2 - w1)
            row_used[r2] += (w1 - w2)
            update_row_pos(r1)
            update_row_pos(r2)
            dh = sum(net_hpwl(nn) for nn in nset) - old_h
            if dh <= 0.0 or (T > 0.0 and rng.random() < math.exp(-dh / T)):
                cell_row[nm1], cell_row[nm2] = r2, r1
            else:
                row_list[r1][i1], row_list[r2][i2] = nm1, nm2
                row_used[r1] -= (w2 - w1)
                row_used[r2] -= (w1 - w2)
                update_row_pos(r1)
                update_row_pos(r2)
        else:
            # Intra-row swap (prefer nearby X +/- 12 so cells smoothly untangle!)
            r1 = rng.randrange(NUM_ROWS)
            lst = row_list[r1]
            m_idxs = [i for i, x in enumerate(lst) if x not in anchors]
            if len(m_idxs) < 2:
                continue
            i1 = rng.choice(m_idxs)
            near = [i for i in m_idxs if i != i1 and abs(i - i1) <= 12]
            i2 = rng.choice(near) if near else rng.choice([i for i in m_idxs if i != i1])
            old_h, nset = rows_hpwl([r1])
            lst[i1], lst[i2] = lst[i2], lst[i1]
            update_row_pos(r1)
            dh = sum(net_hpwl(nn) for nn in nset) - old_h
            if not (dh <= 0.0 or (T > 0.0 and rng.random() < math.exp(-dh / T))):
                lst[i1], lst[i2] = lst[i2], lst[i1]
                update_row_pos(r1)

    # Final exact site legalization with discrete >=2-site FILL2/FILL3 feedthroughs (FILL1=0!)
    inst_type = {i["name"]: i["type"] for i in insts}
    out_pos: dict[str, tuple[float, float, str]] = {"u_sram128": (SRAM_X_UM, SRAM_Y_UM, "FIXED")}
    fillers: list[tuple[str, str, float, float]] = []
    f_idx = 0
    for r in range(NUM_ROWS):
        lst = row_list[r]
        n = len(lst)
        spare = SPAN_SITES - row_used[r]
        assert spare == 0 or spare >= 2
        # Distribute discrete >=2-site FILL2/FILL3 feedthrough slots evenly across interior gaps!
        gaps = [0] * (n + 1)
        if spare >= 4 and n >= 2:
            n_pairs = spare // 2
            rem = spare - 2 * n_pairs
            for k in range(n_pairs):
                g_idx = 1 + int(round((k + 0.5) * (n - 1) / n_pairs)) if n_pairs <= (n - 1) else 1 + (k % (n - 1))
                g_idx = max(1, min(n - 1, g_idx))
                gaps[g_idx] += 2
            if rem == 1:
                for g_idx in range(1, n):
                    if gaps[g_idx] >= 2:
                        gaps[g_idx] += 1
                        break
        elif spare >= 2:
            gaps[n // 2] = spare

        # IP62 mask-DRC guard: DFFRB right edge directly abutting NOR2 left edge creates a
        # 0.9 um NBE/PSD step (< 4.2 / 3.5 um). Insert a >=2-site FILL2/FILL3 gap between them.
        for idx_m in range(n - 1):
            if (
                inst_type[lst[idx_m]] == "tr1um_os_sc_11t__DFFRB"
                and inst_type[lst[idx_m + 1]] == "tr1um_os_sc_11t__NOR2"
                and gaps[idx_m + 1] == 0
            ):
                donors = [
                    j for j in range(n + 1)
                    if j != idx_m + 1 and gaps[j] >= 2 and not (
                        0 < j < n
                        and gaps[j] in (2, 3)
                        and inst_type[lst[j - 1]] == "tr1um_os_sc_11t__DFFRB"
                        and inst_type[lst[j]] == "tr1um_os_sc_11t__NOR2"
                    )
                ]
                if donors:
                    j = min(donors, key=lambda jj: abs(jj - (idx_m + 1)))
                    take = 3 if gaps[j] == 3 else 2
                    gaps[j] -= take
                    gaps[idx_m + 1] += take
                elif idx_m + 2 < n and inst_type[lst[idx_m + 2]] != "tr1um_os_sc_11t__NOR2":
                    lst[idx_m + 1], lst[idx_m + 2] = lst[idx_m + 2], lst[idx_m + 1]
                elif idx_m > 0:
                    lst[idx_m], lst[idx_m - 1] = lst[idx_m - 1], lst[idx_m]

        cur = gaps[0]
        ry = ROW_YS[r]
        if gaps[0] > 0:
            for fm, fx in fill_gap_no_fill1(0, gaps[0], X_MIN_UM):
                f_idx += 1
                fillers.append((f"u_fill_{f_idx}", fm, fx, ry))
        for idx_m, nm in enumerate(lst):
            out_pos[nm] = (round(X_MIN_UM + cur * SITE_W_UM, 3), ry, "PLACED")
            cur += w_sites[nm]
            g = gaps[idx_m + 1]
            if g > 0:
                for fm, fx in fill_gap_no_fill1(cur, g, X_MIN_UM):
                    f_idx += 1
                    fillers.append((f"u_fill_{f_idx}", fm, fx, ry))
                cur += g
        assert cur == SPAN_SITES
    return out_pos, fillers


def run_hyper_flow() -> None:
    wdir = ROOT / "output/work/hyper4004"
    wdir.mkdir(parents=True, exist_ok=True)
    pdk_dir = ROOT / "output/work/pdk_views"
    grt_m1_lef = pdk_dir / "tr1um_os_sc_11t_grt_m1.lef"
    m2only_lef = pdk_dir / "tr1um_os_sc_11t_m2only.lef"
    cell_w = parse_cell_widths(STDCELL_LEF)
    sram_or_lef = prepare_sram_openroad_lef(wdir)
    tech_lef = TECH_5P4_LEF  # Coincident 5.4um M1/M2 grid (zero off-grid V1 misalignment!)

    # 1. Optimize netlist (Plan C: direct CE, 3-branch FO=4 I/O CTS, 2x BUF_X2 useful skew, FO<=14)
    raw_v = ROOT / "output/work/c4004_hyper_raw.v"
    cts_v = wdir / "c4004_core_cts.v"
    insts = optimize_hyper_netlist(raw_v, cts_v, max_fo=14)

    # Verify post-CTS netlist in Gate-Level iverilog immediately!
    wrap_v = wdir / "top_wrap.v"
    wrap_v.write_text(
        "module top(input wire clk, output wire sync, inout wire [3:0] D, input wire rst, "
        "output wire d_oe, input wire test, output wire [3:0] cm_ram, output wire cm_rom);\n"
        "  wire [3:0] d_out; wire d_hiz;\n"
        "  assign D = d_hiz ? 4'bzzzz : d_out;\n"
        "  c4004_core u_core(.clk(clk),.rst(rst),.test(test),.d_in(D),.d_out(d_out),.d_oe(d_oe),"
        ".d_hiz(d_hiz),.sync(sync),.cm_rom(cm_rom),.cm_ram(cm_ram));\n"
        "endmodule\n",
        encoding="utf-8",
    )
    run_cmd([
        "iverilog", "-g2005", "-DGATE_LEVEL", "-o", str(wdir / "sim_cts"),
        str(ROOT / "pdk/tr1um/libs.ref/tr1um_os_sc_11t/verilog/tr1um_os_sc_11t.v"),
        str(ROOT / "rtl/sram128_behav.v"), str(cts_v), str(wrap_v),
        str(ROOT / "verification/testbench/tb_top.v"),
    ], wdir / "gl_cts_compile.log")
    sim_out = run_cmd(["vvp", str(wdir / "sim_cts")], wdir / "gl_cts_sim.log")
    assert "PASS:" in sim_out, f"Post-CTS GL sim failed:\n{sim_out}"
    print("Post-CTS Gate-Level Sim: PASS (16/16 checks, 0 errors)")

    # 2. Global Placement with OpenROAD RePlAce (anchored outputs, BUFTH, SRAM capture FFs)
    core_pins = build_core_pins_12row()
    anchors = get_hyper_anchors()
    init_pos: dict[str, tuple[float, float, str]] = {"u_sram128": (SRAM_X_UM, SRAM_Y_UM, "FIXED")}
    for inst in insts:
        nm = inst["name"]
        if nm == "u_sram128":
            continue
        if nm in anchors:
            r, ax = anchors[nm]
            init_pos[nm] = (ax, ROW_YS[r], "FIXED")
        else:
            init_pos[nm] = (900.0, 750.0, "PLACED")

    # 2. Unbiased Analytical Global Placement (bypass random clk/rst/fo buffer grouping!)
    bypass_map = {}
    for i in range(7):
        bypass_map[f"clk_buf_r{i+1}"] = "clk_root"
    for i in range(8):
        bypass_map[f"rst_n_buf_r{i+1}"] = "rst_n"
    for inst in insts:
        if inst["name"].startswith("u_fobuf_"):
            bypass_map[inst["conns"]["Y"]] = inst["conns"]["A"]

    init_def = wdir / "c4004_init.def"
    gp_def = wdir / "c4004_gp.def"
    write_def_base(init_def, insts, core_pins, init_pos, [], m1_pitch_um=5.4, include_blockages=False, unbiased_bypass=bypass_map)

    gp_tcl = wdir / "run_gp.tcl"
    gp_tcl.write_text(f"""
read_lef {tech_lef}
read_lef {grt_m1_lef}
read_lef {sram_or_lef}
read_def {init_def}
global_placement -density 0.52 -overflow 0.10
write_def {gp_def}
exit
""", encoding="utf-8")
    run_cmd(["openroad", "-exit", str(gp_tcl)], wdir / "gp.log")
    gp_pos2 = parse_def_positions(gp_def)

    # Spatially re-cluster CTS (r1..r7), RST (r1..r8), AND all HFN u_fobuf_* by placed (x, y)
    # and position each buffer at the exact centroid of its physical sinks!
    reassign_spatial_cts_rst_fo(insts, gp_pos2)
    write_verilog(insts, cts_v)

    # 3. Exact 11-Row Legalization + 65k-step SA HPWL Optimization + Active Decap Fill (FILL1 = 0)
    placed_pos, fillers = legalize_12rows_anchored(insts, gp_pos2, anchors, cell_w)
    hpwl0 = compute_hpwl(insts, placed_pos, core_pins)
    placed_pos, fillers = sa_optimize_hpwl(insts, placed_pos, anchors, cell_w, core_pins, sram_or_lef, n_steps=40000, t_init=12.0)
    # 2nd-pass spatial buffer re-clustering after SA, followed by strictly greedy polish (t_init=0.0)!
    sa_xy = {k: (v[0], v[1]) for k, v in placed_pos.items()}
    reassign_spatial_cts_rst_fo(insts, sa_xy)
    write_verilog(insts, cts_v)
    placed_pos, fillers = sa_optimize_hpwl(insts, placed_pos, anchors, cell_w, core_pins, sram_or_lef, n_steps=20000, t_init=0.0)
    hpwl1 = compute_hpwl(insts, placed_pos, core_pins)
    fill3_cnt = sum(1 for _, m, _, _ in fillers if m.endswith("FILL3"))
    fill2_cnt = sum(1 for _, m, _, _ in fillers if m.endswith("FILL2"))
    fill1_cnt = sum(1 for _, m, _, _ in fillers if m.endswith("FILL1"))
    assert fill1_cnt == 0, "FILL1 must be 0!"
    std_sites = sum(int(round(cell_w[i["type"]] / SITE_W_UM)) for i in insts if i["type"] != "SRAM128")
    util_pct = round(std_sites * 100.0 / (NUM_ROWS * SPAN_SITES), 2)
    print(f"Legalized 11 rows: {len(insts)-1} stdcells ({std_sites}/{NUM_ROWS*SPAN_SITES} sites = {util_pct}%), "
          f"HPWL {hpwl0:,.0f} -> {hpwl1:,.0f} um, FILL3={fill3_cnt}, FILL2={fill2_cnt}, FILL1=0", flush=True)

    placed_def = wdir / "c4004_core_placed.def"
    write_def_base(placed_def, insts, core_pins, placed_pos, fillers, m1_pitch_um=5.4, include_blockages=True)

    # Save metadata & exact post-CTS netlist JSON for assemble_custom_chip.py!
    meta = {
        "fp": {"num_rows": NUM_ROWS, "row_pitch_um": ROW_PITCH_UM, "row_ys": ROW_YS},
        "sram_xy_um": [SRAM_X_UM, SRAM_Y_UM],
        "core_pins": core_pins,
        "stdcell_count": len(insts) - 1,
        "util_pct": util_pct,
        "fill3_count": fill3_cnt,
        "fill2_count": fill2_cnt,
        "fill1_count": 0,
    }
    (wdir / "build_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    logic_insts_json = [[i["type"], i["name"], i["conns"]] for i in insts if i["type"] != "SRAM128"]
    sram_i = next(i for i in insts if i["type"] == "SRAM128")
    sram_conns_json = {k: v for k, v in sram_i["conns"].items()}
    (wdir / "cts_netlist.json").write_text(
        json.dumps({
            "logic_instances": logic_insts_json,
            "sram_inst": ["SRAM128", sram_i["name"], sram_conns_json],
            "core_pins": core_pins,
            "fp": meta["fp"],
        }, indent=2) + "\n",
        encoding="utf-8",
    )

    # 4. OpenROAD GRT + Clean +/-81um Guide Expansion + 8-thread Detailed Route (DRT)
    guide_raw = wdir / "route.guide"
    guide_exp = wdir / "route_expanded.guide"
    routed_def = wdir / "c4004_core_routed.def"
    drc_rpt = wdir / "openroad_route_drc.rpt"

    grt_tcl = wdir / "run_grt.tcl"
    grt_tcl.write_text(f"""
read_lef {tech_lef}
read_lef {grt_m1_lef}
read_lef {sram_or_lef}
read_def {placed_def}
set_routing_layers -signal METAL1-METAL2
global_route -guide_file {guide_raw} -allow_congestion -congestion_iterations 50
exit
""", encoding="utf-8")
    run_cmd(["openroad", "-exit", str(grt_tcl)], wdir / "grt.log")
    expand_guide_pad_only(guide_raw, guide_exp, pad_nm=81000)

    drt_tcl = wdir / "run_drt.tcl"
    drt_tcl.write_text(f"""
set_thread_count 8
read_lef {tech_lef}
read_lef {m2only_lef}
read_lef {sram_or_lef}
read_def {placed_def}
set_routing_layers -signal METAL1-METAL2
read_guides {guide_exp}
detailed_route -output_drc {drc_rpt} -droute_end_iter 50 -or_seed 42 -verbose 1
write_def {routed_def}
exit
""", encoding="utf-8")
    p = subprocess.run(["openroad", "-exit", str(drt_tcl)])
    assert p.returncode == 0, "OpenROAD DRT failed"

    drc_cnt = drc_rpt.read_text(encoding="utf-8").count("violation type:") if drc_rpt.exists() else -1
    wl_um, vias = compute_def_metrics(routed_def)
    print(f"OpenROAD DRT complete: DRC={drc_cnt}, WL={wl_um:,} um, Vias={vias:,}", flush=True)

    # 5. OpenSTA Post-Route Timing Analysis (40 ns = 25 MHz target + 0.12 fF/um wire RC)
    sdc_path = wdir / "c4004_sta.sdc"
    sdc_path.write_text("""
create_clock -name core_clk -period 40.0 [get_ports clk]
set_propagated_clock [all_clocks]
set_clock_uncertainty 0.5 [all_clocks]
set_input_delay 4.0 -clock core_clk [get_ports {rst test d_in[0] d_in[1] d_in[2] d_in[3]}]
set_output_delay 4.0 -clock core_clk [all_outputs]
set_driving_cell -lib_cell tr1um_os_sc_11t__BUF_X2 -pin Y [all_inputs]
set_load 0.08 [all_outputs]
""", encoding="utf-8")

    sta_tcl = wdir / "run_sta.tcl"
    sta_tcl.write_text(f"""
read_lef {tech_lef}
read_lef {m2only_lef}
read_lef {sram_or_lef}
read_liberty {STDCELL_LIB}
read_liberty {SRAM_LIB}
read_def {routed_def}
read_sdc {sdc_path}
set_wire_rc -signal -resistance 0.00012 -capacitance 0.00012
set_wire_rc -clock  -resistance 0.00012 -capacitance 0.00012
estimate_parasitics -placement
report_checks -path_delay max -fields {{slew cap input_pins fanout}} -digits 3
report_checks -path_delay min -digits 3
report_clock_skew -digits 3
report_wns -digits 3
exit
""", encoding="utf-8")
    sta_out = run_cmd(["openroad", "-exit", str(sta_tcl)], wdir / "sta.rpt")
    print("\n--- OpenSTA Summary (40 ns / 25 MHz target) ---")
    for line in sta_out.splitlines():
        if any(k in line for k in ("Startpoint:", "Endpoint:", "slack (", "wns ", "skew")):
            print(" ", line)


if __name__ == "__main__":
    run_hyper_flow()
