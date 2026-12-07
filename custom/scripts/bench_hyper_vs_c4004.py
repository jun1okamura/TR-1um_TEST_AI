#!/usr/bin/env python3
"""
Head-to-Head Post-Layout ngspice Benchmark:
  TR-1um_TEST_AI v2 (Hyper-4004) vs. TR-1um_C4004 (Plan B v2)

Uses the EXACT SAME extraction conversion (prep_spice_sim.py rules: XM -> M *_mst,
MPE_mst for OSS_* L>=1.9u, W>=100u finger split), official IP62 BSIM3 v3.3 models,
VDD = 5.0 V, 25 C, CL = 1.0 pF on all 14 signal pads, INIT_STEPS = 34, and .option klu.

Benchmarks:
  - Test 1 (1 MHz):  ALU/ACC & 3-bit DCL multi-bank cm_ram[3:0]
  - Test 2 (1 MHz):  SRAM128 Index Regs (FIM, LD, ADD, INC, SRC, WRR)
  - Test 3 (1 MHz):  SRAM128 Stack (JMS, BBL) & JCN (test=0)
  - Test 4 (Sweep):  9+7 Worst-Case 4-bit Full-Carry Stress (exact TR-1um_C4004 run_spice_tests.py deck)
  - All88  (Sweep):  11-cycle / 88-state Full-Bus Every-State Benchmark @ 0.96*T_clk
                     (FIM, SRC, LD, ADD, INC, WRR, JMS, BBL, WRR; verified against iverilog golden RTL)
  - Wire-C (Sweep):  Post-route 0.12 fF/um lumped wire-capacitance annotated full-chip Test 4 & All88
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
MODELS_DIR = ROOT / "pdk/tr1um/libs.tech/spice/models"
WORK_DIR = ROOT / "output/work/spice_hyper"
NGSPICE_BIN = os.environ.get("NGSPICE_BIN") or shutil.which("ngspice") or "ngspice"
INIT_STEPS = 34


def join_continuation_lines(raw_lines: list[str]) -> list[str]:
    joined: list[str] = []
    for line in raw_lines:
        s = line.strip()
        if not s or s.startswith("*"):
            continue
        if s.startswith("+") and joined:
            joined[-1] += " " + s[1:].strip()
        else:
            joined.append(s)
    return joined


def convert_extracted_for_ngspice(ext_path: Path, out_path: Path) -> tuple[str, list[str], dict]:
    """Exact TR-1um_C4004 prep_spice_sim.py conversion + return top subckt name, ports, and stats."""
    raw_lines = ext_path.read_text(encoding="utf-8").splitlines()
    joined = join_continuation_lines(raw_lines)
    out_lines = [f"* Post-Layout Extracted Netlist prepared for ngspice from {ext_path.name}"]

    cur_subckt = ""
    subckt_ports: dict[str, list[str]] = {}
    subckt_bodies: dict[str, list[str]] = {}

    for line in joined:
        up = line.upper()
        if up.startswith(".SUBCKT "):
            toks = line.split()
            cur_subckt = toks[1]
            subckt_ports[cur_subckt] = toks[2:]
            subckt_bodies[cur_subckt] = []
        elif up.startswith(".ENDS"):
            cur_subckt = ""
        elif cur_subckt:
            subckt_bodies[cur_subckt].append(line)

        clean = line.replace("\\$", "_n_").replace("$", "_d_").replace("|", "_")

        if re.match(r"^XM", clean):
            clean = re.sub(r"^XM", "M", clean)
            m_l = re.search(r"\bL=([0-9.]+)u\b", clean, re.I)
            l_val = float(m_l.group(1)) if m_l else 1.0
            pmos_mdl = "MPE_mst" if (cur_subckt.startswith("OSS_") and l_val >= 1.9) else "PMOS_mst"
            clean = re.sub(r"\bPMOS\b", pmos_mdl, clean)
            clean = re.sub(r"\bNMOS\b", "NMOS_mst", clean)
            clean = re.sub(r"\bMPE\b", "MPE_mst", clean)
            clean = re.sub(r"\bMNE\b", "MNE_mst", clean)
            clean = re.sub(r"\bNMOSE\b", "MNE_mst", clean)

            m_w = re.search(r"\bW=([0-9.]+)u\b", clean, re.I)
            if m_w:
                w_val = float(m_w.group(1))
                if w_val >= 100.0:
                    fingers = int(round(w_val / 50.0))
                    w_each = w_val / fingers
                    clean = re.sub(r"\bm=\d+\b", "", clean, flags=re.I)
                    clean = re.sub(r"\bW=[0-9.]+u\b", f"W={w_each:g}u M={fingers}", clean, flags=re.I)
                    for param, unit in [("AS", "p"), ("AD", "p"), ("PS", "u"), ("PD", "u")]:
                        mp = re.search(rf"\b{param}=([0-9.]+){unit}\b", clean, re.I)
                        if mp:
                            val = float(mp.group(1)) / fingers
                            clean = re.sub(rf"\b{param}=[0-9.]+{unit}\b", f"{param}={val:.4g}{unit}", clean, flags=re.I)
                    clean = re.sub(r"\s+", " ", clean).strip()
        elif re.match(r"^D", clean):
            # KLayout MyWriter emits Area=1 Pj=1 m=1 $A=12.96p $P=14.4u -> _d_A=... _d_P=...
            ma = re.search(r"_d_A=([0-9.eE+-]+[a-zA-Z]*)", clean, re.I)
            mp = re.search(r"_d_P=([0-9.eE+-]+[a-zA-Z]*)", clean, re.I)
            clean = re.sub(r"\s+_d_[AP]=[0-9.eE+-]+[a-zA-Z]*", "", clean, flags=re.I)
            clean = re.sub(r"\bA=([0-9.]+p)\b", r"AREA=\1", clean)
            clean = re.sub(r"\bP=([0-9.]+u)\b", r"PJ=\1", clean)
            if ma:
                clean = re.sub(r"\bArea=[0-9.eE+-]+[a-zA-Z]*", f"AREA={ma.group(1)}", clean, flags=re.I)
            if mp:
                clean = re.sub(r"\bPj=[0-9.eE+-]+[a-zA-Z]*", f"PJ={mp.group(1)}", clean, flags=re.I)

        out_lines.append(clean)

    out_path.write_text("\n".join(out_lines) + "\n", encoding="utf-8")

    # Find top subcircuit (prefer OSS_FRAME, else tr_1um_test_ai)
    top_sub = "OSS_FRAME" if "OSS_FRAME" in subckt_ports else list(subckt_ports.keys())[-1]
    top_ports = subckt_ports[top_sub]

    # Compute hierarchical transistor counts
    def count_in(name: str, split_fingers: bool = False) -> Counter:
        c: Counter = Counter()
        for stmt in subckt_bodies.get(name, []):
            toks = stmt.split()
            if stmt.startswith("XM"):
                mdl = toks[5]
                mult = 1
                if split_fingers:
                    mw = re.search(r"\bW=([0-9.]+)u\b", stmt)
                    if mw and float(mw.group(1)) >= 100.0:
                        mult = int(round(float(mw.group(1)) / 50.0))
                c[mdl] += mult
            elif stmt.startswith("D"):
                c[toks[3]] += 1
            elif stmt.startswith("X"):
                c += count_in(toks[-1], split_fingers)
        return c

    chip_c = count_in(top_sub, False)
    chip_f = count_in(top_sub, True)
    stats = {
        "top_subckt": top_sub,
        "top_ports": top_ports,
        "mos_combined": int(sum(chip_c[k] for k in ("PMOS", "NMOS", "MPE", "MNE", "NMOSE"))),
        "mos_fingers": int(sum(chip_f[k] for k in ("PMOS", "NMOS", "MPE", "MNE", "NMOSE"))),
        "diodes": int(chip_c["DN"]),
        "breakdown_fingers": dict(chip_f),
    }
    return top_sub, top_ports, stats


def compute_routed_net_wirelength_um(def_path: Path) -> dict[str, float]:
    text = def_path.read_text(encoding="utf-8")
    nets_sec = text.split("NETS ")[1].split("END NETS")[0]
    net_wl: dict[str, float] = defaultdict(float)
    for nb in re.split(r"\n\s*-\s+", "\n" + nets_sec)[1:]:
        net_name = nb.split()[0]
        wl_nm = 0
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
                    idx += 1
            for i in range(len(pts) - 1):
                wl_nm += abs(pts[i + 1][0] - pts[i][0]) + abs(pts[i + 1][1] - pts[i][1])
        net_wl[net_name] = wl_nm / 1000.0
    return dict(net_wl)


def build_wirec_netlist(
    cir_path: Path,
    extracted_sim_path: Path,
    def_path: Path,
    out_path: Path,
    cap_ff_per_um: float = 0.12,
) -> tuple[str, list[str], float]:
    """
    Build wire-C annotated full-chip SPICE using fast *_mst models + extracted SRAM128
    + exact per-net routed wire capacitance (0.12 fF/um) inside c4004_core.
    """
    # Extract SRAM128 and its child subckts from extracted_sim_path so SRAM has real AS/AD/PS/PD
    ext_lines = extracted_sim_path.read_text(encoding="utf-8").splitlines()
    ext_subckts: dict[str, list[str]] = {}
    cur = None
    for l in ext_lines:
        up = l.strip().upper()
        if up.startswith(".SUBCKT "):
            cur = l.strip().split()[1]
            ext_subckts[cur] = [l]
        elif cur is not None:
            ext_subckts[cur].append(l)
            if up.startswith(".ENDS"):
                cur = None

    sram_sub_names = [k for k in ext_subckts if "SRAM" in k.upper() or k.startswith(("DEC", "BIT", "SA", "WD", "PC", "MUX", "INV", "BUF", "NAND", "NOR", "AND", "OR", "TG", "DFF"))]
    # Safer: keep only subckts referenced from SRAM128 transitively
    def collect_deps(root_name: str, seen: set[str]) -> None:
        if root_name in seen or root_name not in ext_subckts:
            return
        seen.add(root_name)
        for l in ext_subckts[root_name][1:-1]:
            s = l.strip()
            if s.upper().startswith("X"):
                child = s.split()[-1]
                collect_deps(child, seen)

    sram_deps: set[str] = set()
    collect_deps("SRAM128", sram_deps)

    net_wl = compute_routed_net_wirelength_um(def_path)
    src_lines = join_continuation_lines(cir_path.read_text(encoding="utf-8").splitlines())

    out: list[str] = [f"* Wire-C Annotated ({cap_ff_per_um} fF/um) Full-Chip Netlist for ngspice"]
    skip_sub = False
    cur_sub = ""
    top_ports: list[str] = []
    injected_c_ff = 0.0

    # Replace SRAM128 + its schematic children with extracted ones (fast *_mst + real AS/AD/PS/PD)
    sram_skip_names = set(sram_deps)
    # Also detect schematic SRAM128 subckt port order
    cir_sram_ports: list[str] = []
    for l in src_lines:
        if l.upper().startswith(".SUBCKT SRAM128 "):
            cir_sram_ports = l.split()[2:]
            break
    ext_sram_ports = ext_subckts["SRAM128"][0].split()[2:] if "SRAM128" in ext_subckts else cir_sram_ports

    for l in src_lines:
        up = l.upper()
        if up.startswith(".SUBCKT "):
            toks = l.split()
            cur_sub = toks[1]
            if cur_sub in sram_skip_names:
                skip_sub = True
                continue
            if cur_sub == "OSS_FRAME":
                top_ports = toks[2:]
            out.append(l)
            continue
        if up.startswith(".ENDS"):
            if skip_sub:
                skip_sub = False
                cur_sub = ""
                continue
            if cur_sub.lower() == "c4004_core":
                cidx = 0
                for nname, wl_um in sorted(net_wl.items()):
                    c_ff = wl_um * cap_ff_per_um
                    if c_ff > 0.01:
                        out.append(f"Cw_{cidx} {nname} VSS {c_ff:.3f}f")
                        injected_c_ff += c_ff
                        cidx += 1
            out.append(l)
            cur_sub = ""
            continue
        if skip_sub:
            continue

        # Remap X_u_sram128 port order if extracted SRAM128 port order differs from cir SRAM128
        if cur_sub.lower() == "c4004_core" and l.strip().endswith(" SRAM128"):
            toks = l.split()
            inst = toks[0]
            nets = toks[1:-1]
            if len(nets) == len(cir_sram_ports) and cir_sram_ports != ext_sram_ports:
                pmap = {p.upper(): n for p, n in zip(cir_sram_ports, nets)}
                reordered = [pmap[p.upper()] for p in ext_sram_ports]
                out.append(f"{inst} " + " ".join(reordered) + " SRAM128")
                continue

        clean = l
        if re.match(r"^M", clean):
            m_l = re.search(r"\bL=([0-9.]+)u\b", clean, re.I)
            l_val = float(m_l.group(1)) if m_l else 1.0
            pmos_mdl = "MPE_mst" if (cur_sub.startswith("OSS_") and l_val >= 1.9) else "PMOS_mst"
            clean = re.sub(r"\bPMOS\b", pmos_mdl, clean)
            clean = re.sub(r"\bNMOS\b", "NMOS_mst", clean)
            clean = re.sub(r"\bMPE\b", "MPE_mst", clean)
            clean = re.sub(r"\bMNE\b", "MNE_mst", clean)
            clean = re.sub(r"\bNMOSE\b", "MNE_mst", clean)
        elif re.match(r"^D", clean):
            clean = re.sub(r"\bA=([0-9.]+p)\b", r"AREA=\1", clean)
            clean = re.sub(r"\bP=([0-9.]+u)\b", r"PJ=\1", clean)
        out.append(clean)

    # Append extracted SRAM128 hierarchy
    for sname in sorted(sram_deps):
        out.extend(ext_subckts[sname])

    out_path.write_text("\n".join(out) + "\n", encoding="utf-8")
    return "OSS_FRAME", top_ports, injected_c_ff / 1000.0


def build_pwl_clk(num_steps: int, T_ns: float, tr_ns: float) -> str:
    pts = [(0.0, 0.0), (T_ns - tr_ns, 0.0)]
    for k in range(1, num_steps + 1):
        t_rise = k * T_ns
        t_fall = (k + 0.5) * T_ns
        pts.append((t_rise, 5.0))
        pts.append((t_fall - tr_ns, 5.0))
        pts.append((t_fall, 0.0))
        pts.append(((k + 1.0) * T_ns - tr_ns, 0.0))
    return " ".join(f"{t:.3f}n {v:.1f}" for t, v in pts)


def build_bus_pwl(inst_bytes: list[tuple[int, int]], T_ns: float, tr_ns: float) -> tuple[str, dict[int, str]]:
    en_pts = [(0.0, 0.0)]
    d_pts = {b: [(0.0, 0.0)] for b in range(4)}
    for i, (m1_nib, m2_nib) in enumerate(inst_bytes):
        base = INIT_STEPS + 8 * i
        t_m1_start = (base + 3.0) * T_ns + min(18.0, 0.15 * T_ns)
        t_m2_start = (base + 4.0) * T_ns + min(5.0, 0.10 * T_ns)
        t_m2_end = (base + 5.0) * T_ns

        en_pts.append((t_m1_start - tr_ns, 0.0))
        en_pts.append((t_m1_start, 1.0))
        en_pts.append((t_m2_end - tr_ns, 1.0))
        en_pts.append((t_m2_end, 0.0))

        for b in range(4):
            v1 = 5.0 if ((m1_nib >> b) & 1) else 0.0
            v2 = 5.0 if ((m2_nib >> b) & 1) else 0.0
            d_pts[b].append((t_m1_start - 2.0 * tr_ns, 0.0))
            d_pts[b].append((t_m1_start - tr_ns, v1))
            d_pts[b].append((t_m2_start - tr_ns, v1))
            d_pts[b].append((t_m2_start, v2))
            d_pts[b].append((t_m2_end + tr_ns, v2))
            d_pts[b].append((t_m2_end + 2.0 * tr_ns, 0.0))

    en_str = " ".join(f"{t:.3f}n {v:.1f}" for t, v in en_pts)
    d_strs = {b: " ".join(f"{t:.3f}n {v:.1f}" for t, v in d_pts[b]) for b in range(4)}
    return en_str, d_strs


def make_deck(
    title: str,
    netlist_path: Path,
    top_subckt: str,
    top_ports: list[str],
    inst_bytes: list[tuple[int, int]],
    T_ns: float,
    test_pin_v: float = 5.0,
    meas_lines: list[str] | None = None,
) -> str:
    num_inst = len(inst_bytes)
    num_steps = INIT_STEPS + 8 * num_inst
    t_stop = (num_steps + 0.2) * T_ns
    tr_ns = max(0.2, min(2.0, T_ns * 0.02))
    t_step = max(0.4, T_ns / 80.0)

    clk_pwl = build_pwl_clk(num_steps, T_ns, tr_ns)
    en_pwl, d_pwls = build_bus_pwl(inst_bytes, T_ns, tr_ns)
    t_rst_fall = 0.25 * T_ns

    # Map subckt port names cleanly to canonical pad nodes P1..P15, VDD, VSS
    # (P8 is VSS, P16 is VDD inside OSS_FRAME)
    pin_conn = []
    for p in top_ports:
        pu = p.upper()
        if pu in ("P1", "P2", "P3", "P4", "P5", "P6", "P7", "P9", "P10", "P11", "P12", "P13", "P14", "P15", "VDD", "VSS"):
            pin_conn.append(pu)
        elif pu == "P8":
            pin_conn.append("VSS")
        elif pu == "P16":
            pin_conn.append("VDD")
        else:
            pin_conn.append(p)

    deck = [
        f"* {title}",
        ".param vthMP=0 vthMN=0 vthMPE=0 vthMNE=0 magRR=1 magRS=1 magCSIO=1",
        f'.include "{MODELS_DIR}/models_IP62_cap_v5p1.lib"',
        f'.include "{MODELS_DIR}/models_IP62_diode_v2.lib"',
        f'.include "{MODELS_DIR}/models_IP62_mos_v2.lib"',
        f'.include "{MODELS_DIR}/models_IP62_res_v5.lib"',
        f'.include "{netlist_path}"',
        "",
        ".options method=gear reltol=2e-3 abstol=1e-11 vntol=1e-5 itl4=40",
        ".option klu",
        "",
        "VVDD VDD 0 5.0",
        "VVSS VSS 0 0.0",
        "",
        f"Xchip {' '.join(pin_conn)} {top_subckt}",
        "",
        "* 1.0 pF load capacitance on all 14 signal pads",
        "CP1  P1  0 1.0p",
        "CP2  P2  0 1.0p",
        "CP3  P3  0 1.0p",
        "CP4  P4  0 1.0p",
        "CP5  P5  0 1.0p",
        "CP6  P6  0 1.0p",
        "CP7  P7  0 1.0p",
        "CP9  P9  0 1.0p",
        "CP10 P10 0 1.0p",
        "CP11 P11 0 1.0p",
        "CP12 P12 0 1.0p",
        "CP13 P13 0 1.0p",
        "CP14 P14 0 1.0p",
        "CP15 P15 0 1.0p",
        "",
        f"VP1  P1  0 PWL({clk_pwl})",
        f"VP7  P7  0 PWL(0 5.0 {t_rst_fall:.3f}n 5.0 {t_rst_fall + tr_ns:.3f}n 0.0)",
        f"VP10 P10 0 {test_pin_v:.1f}",
        "",
        f"Vdrv_en drv_en 0 PWL({en_pwl})",
        f"Vrom_d0 rom_d0 0 PWL({d_pwls[0]})",
        f"Vrom_d1 rom_d1 0 PWL({d_pwls[1]})",
        f"Vrom_d2 rom_d2 0 PWL({d_pwls[2]})",
        f"Vrom_d3 rom_d3 0 PWL({d_pwls[3]})",
        "Bd0 P6 0 I = V(drv_en) * (V(P6) - V(rom_d0)) / 100.0",
        "Bd1 P5 0 I = V(drv_en) * (V(P5) - V(rom_d1)) / 100.0",
        "Bd2 P4 0 I = V(drv_en) * (V(P4) - V(rom_d2)) / 100.0",
        "Bd3 P3 0 I = V(drv_en) * (V(P3) - V(rom_d3)) / 100.0",
        "",
        f".tran {t_step:.3f}n {t_stop:.3f}n 0 {max(0.4, T_ns / 40.0):.3f}n",
    ]
    if meas_lines:
        deck.extend(meas_lines)
    deck.extend([".end", ""])
    return "\n".join(deck)


def sample_nib_meas(prefix: str, rel_step_idx: int, T_ns: float, frac: float = 0.9) -> list[str]:
    t_samp = (INIT_STEPS + rel_step_idx + frac) * T_ns
    return [
        f".meas tran {prefix}_d0 FIND v(P6) AT={t_samp:.3f}n",
        f".meas tran {prefix}_d1 FIND v(P5) AT={t_samp:.3f}n",
        f".meas tran {prefix}_d2 FIND v(P4) AT={t_samp:.3f}n",
        f".meas tran {prefix}_d3 FIND v(P3) AT={t_samp:.3f}n",
        f".meas tran {prefix}_doe FIND v(P9) AT={t_samp:.3f}n",
    ]


def decode_nibble(meas: dict[str, float], prefix: str) -> tuple[int, float]:
    val = 0
    for b in range(4):
        if meas.get(f"{prefix}_d{b}", 0.0) > 2.5:
            val |= (1 << b)
    return val, meas.get(f"{prefix}_doe", 0.0)


def run_one_spice(sp_path: Path) -> tuple[str, int, float, dict[str, float]]:
    t0 = time.time()
    log_path = sp_path.with_suffix(".log")
    if log_path.exists():
        txt = log_path.read_text(encoding="utf-8", errors="replace")
        if "Total elapsed time" in txt:
            meas: dict[str, float] = {}
            for line in txt.splitlines():
                m = re.match(r"^\s*([A-Za-z0-9_]+)\s*=\s*([-+0-9.eE]+)", line)
                if m:
                    meas[m.group(1).lower()] = float(m.group(2))
            if len(meas) >= 5:
                return sp_path.name, 0, 0.0, meas
    env = os.environ.copy()
    env["OMP_NUM_THREADS"] = "1"
    res = subprocess.run(
        [NGSPICE_BIN, "-b", "-o", str(log_path), str(sp_path)],
        capture_output=True,
        text=True,
        env=env,
    )
    elapsed = time.time() - t0
    meas = {}
    if log_path.exists():
        for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
            m = re.match(r"^\s*([A-Za-z0-9_]+)\s*=\s*([-+0-9.eE]+)", line)
            if m:
                meas[m.group(1).lower()] = float(m.group(2))
    return sp_path.name, res.returncode, round(elapsed, 2), meas


# Exact 11-cycle (88-state) unified benchmark program covering FIM/SRC/LD/ADD/INC/WRR/JMS/BBL/WRR
ALL88_INSTS = [
    (0x2, 0x0),  # c0: FIM P0
    (0xA, 0x5),  # c1: 0xA5 -> R0=0xA, R1=0x5
    (0x2, 0x1),  # c2: SRC P0 -> X2=0xA, X3=0x5
    (0xA, 0x0),  # c3: LD R0  -> ACC=0xA
    (0x8, 0x1),  # c4: ADD R1 -> ACC=0xF
    (0x6, 0x1),  # c5: INC R1 -> R1=0x6
    (0xE, 0x2),  # c6: WRR    -> X2=0xF (PartA = c0..c6, 56 states)
    (0x5, 0x0),  # c7: JMS 0x00A (cycle 1)
    (0x0, 0xA),  # c8: 0x0A   -> pushes return PC=0x009, jumps to 0x00A
    (0xC, 0x9),  # c9: BBL 9  -> pops PC=0x009, ACC=0x9
    (0xE, 0x2),  # c10: WRR   -> A1..A3=0x009, X2(ph6)=0x9 (D3=1, D0=1!)
]

TEST4_INSTS = [
    (0x2, 0x0),  # FIM P0
    (0x9, 0x7),  # 0x97 -> R0=9, R1=7
    (0xA, 0x0),  # LD R0 -> 9
    (0x8, 0x1),  # ADD R1 -> 9+7 = 0, CY=1 (worst-case 4-bit full carry!)
    (0xF, 0x5),  # RAL -> ACC=1, CY=0
    (0x8, 0x0),  # ADD R0 -> 1+9 = 0xA
    (0xE, 0x2),  # WRR -> X2=0xA, A1..A3=0x006
]


def get_all88_golden() -> list[dict[str, int]]:
    """Simulate ALL88_INSTS on rtl/top.v with iverilog to get exact 88-state golden reference."""
    tb_path = WORK_DIR / "tb_all88_golden.v"
    vvp_path = WORK_DIR / "tb_all88_golden.vvp"
    cases_m1 = "\n".join(f"            {i}: rom_m1 = 4'h{m1:X};" for i, (m1, _) in enumerate(ALL88_INSTS))
    cases_m2 = "\n".join(f"            {i}: rom_m2 = 4'h{m2:X};" for i, (_, m2) in enumerate(ALL88_INSTS))
    tb_src = f"""`timescale 1ns/1ps
module tb_all88_golden;
    reg clk = 0, rst = 1, test = 1;
    reg [3:0] d_in = 0;
    wire [3:0] d_out, cm_ram;
    wire d_oe, d_hiz, sync, cm_rom;
    c4004_core dut (
        .clk(clk), .rst(rst), .test(test),
        .d_in(d_in), .d_out(d_out), .d_oe(d_oe), .d_hiz(d_hiz),
        .sync(sync), .cm_rom(cm_rom), .cm_ram(cm_ram)
    );
    integer step, cyc, ph;
    reg [3:0] rom_m1, rom_m2;
    always @(*) begin
        rom_m1 = 4'h0; rom_m2 = 4'h0;
        case (cyc)
{cases_m1}
            default: rom_m1 = 4'h0;
        endcase
        case (cyc)
{cases_m2}
            default: rom_m2 = 4'h0;
        endcase
    end
    initial begin
        #12; rst = 0;
        for (step = 1; step <= {INIT_STEPS + 8 * len(ALL88_INSTS)}; step = step + 1) begin
            #25; clk = 1; #25;
            if (step >= {INIT_STEPS}) begin
                cyc = (step - {INIT_STEPS}) / 8;
                ph  = (step - {INIT_STEPS}) % 8;
                if (ph == 3) d_in = rom_m1;
                else if (ph == 4) d_in = rom_m2;
                else d_in = 4'h0;
            end
            #25; clk = 0; #24;
            if (step >= {INIT_STEPS} && step < {INIT_STEPS + 8 * len(ALL88_INSTS)}) begin
                $display("GOLD %0d %0d %0d %0d %0d %0d %0d",
                    cyc, ph, sync, cm_rom, cm_ram, d_oe, d_out);
            end
            #1;
        end
        $finish;
    end
endmodule
"""
    tb_path.write_text(tb_src, encoding="utf-8")
    sram_behav = ROOT / "rtl/sram128_behav.v"
    subprocess.run(
        ["iverilog", "-g2005", "-o", str(vvp_path), str(sram_behav), str(ROOT / "rtl/top.v"), str(tb_path)],
        check=True,
    )
    out = subprocess.check_output(["vvp", str(vvp_path)], text=True)
    golden: list[dict[str, int]] = []
    for line in out.splitlines():
        if line.startswith("GOLD "):
            _, c, ph, sy, cr, cmr, doe, dout = line.split()
            golden.append({
                "cyc": int(c), "ph": int(ph),
                "sync": int(sy), "cm_rom": int(cr),
                "cm_ram": int(cmr), "d_oe": int(doe), "d_out": int(dout),
            })
    assert len(golden) == 88, f"Expected 88 golden states, got {len(golden)}"
    return golden


def make_all88_meas(T_ns: float, frac: float = 0.96) -> list[str]:
    meas: list[str] = []
    for s in range(88):
        c, ph = s // 8, s % 8
        t_samp = (INIT_STEPS + s + frac) * T_ns
        p = f"s{c}_{ph}"
        meas.extend([
            f".meas tran {p}_sy FIND v(P2) AT={t_samp:.3f}n",
            f".meas tran {p}_cr FIND v(P15) AT={t_samp:.3f}n",
            f".meas tran {p}_r0 FIND v(P11) AT={t_samp:.3f}n",
            f".meas tran {p}_r1 FIND v(P12) AT={t_samp:.3f}n",
            f".meas tran {p}_r2 FIND v(P13) AT={t_samp:.3f}n",
            f".meas tran {p}_r3 FIND v(P14) AT={t_samp:.3f}n",
            f".meas tran {p}_oe FIND v(P9) AT={t_samp:.3f}n",
            f".meas tran {p}_d0 FIND v(P6) AT={t_samp:.3f}n",
            f".meas tran {p}_d1 FIND v(P5) AT={t_samp:.3f}n",
            f".meas tran {p}_d2 FIND v(P4) AT={t_samp:.3f}n",
            f".meas tran {p}_d3 FIND v(P3) AT={t_samp:.3f}n",
        ])
    t_s0 = INIT_STEPS * T_ns
    t_s1 = (INIT_STEPS + 88) * T_ns
    meas.append(f".meas tran i_vdd_avg AVG i(VVDD) FROM={t_s0:.3f}n TO={t_s1:.3f}n")
    # Key t_pd probes
    t_sync = (INIT_STEPS + 7.0) * T_ns
    t_cmrom = (INIT_STEPS + 2.0) * T_ns
    t_doe = (INIT_STEPS + 3.0) * T_ns
    t_dout = (INIT_STEPS + 8.0) * T_ns
    meas.extend([
        f".meas tran tpd_sync TRIG v(P1) VAL=2.5 RISE=1 TD={t_sync - 0.2*T_ns:.3f}n TARG v(P2) VAL=2.5 RISE=1 TD={t_sync - 0.2*T_ns:.3f}n",
        f".meas tran tpd_cmrom TRIG v(P1) VAL=2.5 RISE=1 TD={t_cmrom - 0.2*T_ns:.3f}n TARG v(P15) VAL=2.5 RISE=1 TD={t_cmrom - 0.2*T_ns:.3f}n",
        f".meas tran tpd_doe TRIG v(P1) VAL=2.5 RISE=1 TD={t_doe - 0.2*T_ns:.3f}n TARG v(P9) VAL=2.5 FALL=1 TD={t_doe - 0.2*T_ns:.3f}n",
        f".meas tran tpd_dout0 TRIG v(P1) VAL=2.5 RISE=1 TD={t_dout - 0.2*T_ns:.3f}n TARG v(P6) VAL=2.5 RISE=1 TD={t_dout - 0.2*T_ns:.3f}n",
    ])
    return meas


def check_all88(meas: dict[str, float], golden: list[dict[str, int]]) -> tuple[int, list[str], int]:
    errs: list[str] = []
    parta_errs = 0
    for g in golden:
        c, ph = g["cyc"], g["ph"]
        p = f"s{c}_{ph}"
        def bit(k: str) -> int:
            return 1 if meas.get(f"{p}_{k}", 0.0) > 2.5 else 0
        sy = bit("sy")
        cr = bit("cr")
        cmr = bit("r0") | (bit("r1") << 1) | (bit("r2") << 2) | (bit("r3") << 3)
        oe = bit("oe")
        dout = bit("d0") | (bit("d1") << 1) | (bit("d2") << 2) | (bit("d3") << 3)
        st_err = []
        if sy != g["sync"]:
            st_err.append(f"sync={sy}!={g['sync']}")
        if cr != g["cm_rom"]:
            st_err.append(f"cmrom={cr}!={g['cm_rom']}")
        if cmr != g["cm_ram"]:
            st_err.append(f"cmram={cmr:X}!={g['cm_ram']:X}")
        if oe != g["d_oe"]:
            st_err.append(f"doe={oe}!={g['d_oe']}")
        if g["d_oe"] == 1 and dout != g["d_out"]:
            st_err.append(f"D={dout:X}!={g['d_out']:X}")
        if st_err:
            errs.append(f"c{c}:ph{ph}({','.join(st_err)})")
            if c < 7:
                parta_errs += 1
    return len(errs), errs, parta_errs


def make_test4_meas(T_ns: float) -> list[str]:
    meas: list[str] = []
    meas.extend(sample_nib_meas("pc6_l", 8 * 6 + 0, T_ns, 0.9))
    meas.extend(sample_nib_meas("pc6_m", 8 * 6 + 1, T_ns, 0.9))
    meas.extend(sample_nib_meas("pc6_h", 8 * 6 + 2, T_ns, 0.9))
    meas.extend(sample_nib_meas("final_acc", 8 * 6 + 6, T_ns, 0.9))
    t_s7 = (INIT_STEPS + 7.0) * T_ns
    t_s2 = (INIT_STEPS + 2.0) * T_ns
    t_s3 = (INIT_STEPS + 3.0) * T_ns
    t_s8 = (INIT_STEPS + 8.0) * T_ns
    meas.extend([
        f".meas tran tpd_sync TRIG v(P1) VAL=2.5 RISE=1 TD={t_s7 - 0.2*T_ns:.3f}n TARG v(P2) VAL=2.5 RISE=1 TD={t_s7 - 0.2*T_ns:.3f}n",
        f".meas tran tpd_cmrom TRIG v(P1) VAL=2.5 RISE=1 TD={t_s2 - 0.2*T_ns:.3f}n TARG v(P15) VAL=2.5 RISE=1 TD={t_s2 - 0.2*T_ns:.3f}n",
        f".meas tran tpd_cmram0 TRIG v(P1) VAL=2.5 RISE=1 TD={t_s2 - 0.2*T_ns:.3f}n TARG v(P11) VAL=2.5 RISE=1 TD={t_s2 - 0.2*T_ns:.3f}n",
        f".meas tran tpd_doe TRIG v(P1) VAL=2.5 RISE=1 TD={t_s3 - 0.2*T_ns:.3f}n TARG v(P9) VAL=2.5 FALL=1 TD={t_s3 - 0.2*T_ns:.3f}n",
        f".meas tran tpd_dout0 TRIG v(P1) VAL=2.5 RISE=1 TD={t_s8 - 0.2*T_ns:.3f}n TARG v(P6) VAL=2.5 RISE=1 TD={t_s8 - 0.2*T_ns:.3f}n",
        f".meas tran i_vdd_avg AVG i(VVDD) FROM={INIT_STEPS * T_ns:.3f}n TO={(INIT_STEPS + 56.0) * T_ns:.3f}n",
    ])
    return meas


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--c4004-ref", type=str, default="", help="Optional path to TR-1um_C4004 OSS_FRAME_sim.spice for cross-check")
    args = ap.parse_args()

    WORK_DIR.mkdir(parents=True, exist_ok=True)

    ext_src = ROOT / "output/gds/tr_1um_test_ai.extracted"
    ext_sim = WORK_DIR / "tr_1um_test_ai_sim.spice"
    top_sub, top_ports, ext_stats = convert_extracted_for_ngspice(ext_src, ext_sim)
    print(f"[PREP] Extracted sim netlist: {ext_sim.name}, top={top_sub}, MOS(fingers)={ext_stats['mos_fingers']}, diodes={ext_stats['diodes']}", flush=True)

    wirec_sim = WORK_DIR / "tr_1um_test_ai_wirec.spice"
    wc_sub, wc_ports, wc_total_pf = build_wirec_netlist(
        ROOT / "custom/tr_1um_test_ai.cir",
        ext_sim,
        ROOT / "output/work/hyper4004/c4004_core_routed.def",
        wirec_sim,
        cap_ff_per_um=0.12,
    )
    print(f"[PREP] Wire-C sim netlist: {wirec_sim.name}, total injected core wire C = {wc_total_pf:.2f} pF", flush=True)

    golden88 = get_all88_golden()
    print(f"[PREP] Verified 88-state golden reference from rtl/top.v (c10:ph6 D_OUT=0x{golden88[-2]['d_out']:X})", flush=True)

    jobs: list[tuple[str, Path]] = []

    # Functional Tests 1, 2, 3 @ 1 MHz
    t1_insts = [(0xD, 0x5), (0xF, 0x2), (0xF, 0x5), (0xF, 0x4), (0xE, 0x2), (0xF, 0xD), (0x0, 0x0)]
    t1_meas = sample_nib_meas("wrr_acc", 8 * 4 + 6, 1000.0) + [
        f".meas tran cmram{i} FIND v(P{11+i}) AT={(INIT_STEPS + 8*6 + 2 + 0.9)*1000.0:.3f}n" for i in range(4)
    ] + [
        f".meas tran cmrom_a3 FIND v(P15) AT={(INIT_STEPS + 8*6 + 2 + 0.9)*1000.0:.3f}n",
        f".meas tran sync_x3 FIND v(P2) AT={(INIT_STEPS + 7 + 0.9)*1000.0:.3f}n",
    ]
    p_t1 = WORK_DIR / "hyper_test1.sp"
    p_t1.write_text(make_deck("Hyper Test 1", ext_sim, top_sub, top_ports, t1_insts, 1000.0, 5.0, t1_meas))
    jobs.append(("t1", p_t1))

    t2_insts = [(0x2, 0x0), (0xA, 0x5), (0xA, 0x0), (0x8, 0x1), (0x6, 0x1), (0x2, 0x1), (0xE, 0x2)]
    t2_meas = sample_nib_meas("src_r0", 8 * 5 + 6, 1000.0) + sample_nib_meas("src_r1", 8 * 5 + 7, 1000.0) + sample_nib_meas("wrr_acc", 8 * 6 + 6, 1000.0)
    p_t2 = WORK_DIR / "hyper_test2.sp"
    p_t2.write_text(make_deck("Hyper Test 2", ext_sim, top_sub, top_ports, t2_insts, 1000.0, 5.0, t2_meas))
    jobs.append(("t2", p_t2))

    t3_insts = [(0x5, 0x1), (0x2, 0x3), (0xC, 0x9), (0x1, 0x1), (0x4, 0x5), (0xE, 0x2)]
    t3_meas = (
        sample_nib_meas("jms_pcl", 8*2+0, 1000.0) + sample_nib_meas("jms_pcm", 8*2+1, 1000.0) + sample_nib_meas("jms_pch", 8*2+2, 1000.0) +
        sample_nib_meas("bbl_pcl", 8*3+0, 1000.0) + sample_nib_meas("bbl_pcm", 8*3+1, 1000.0) + sample_nib_meas("bbl_pch", 8*3+2, 1000.0) +
        sample_nib_meas("jcn_pcl", 8*5+0, 1000.0) + sample_nib_meas("jcn_pcm", 8*5+1, 1000.0) + sample_nib_meas("jcn_pch", 8*5+2, 1000.0) +
        sample_nib_meas("bbl_acc", 8*5+6, 1000.0)
    )
    p_t3 = WORK_DIR / "hyper_test3.sp"
    p_t3.write_text(make_deck("Hyper Test 3", ext_sim, top_sub, top_ports, t3_insts, 1000.0, 0.0, t3_meas))
    jobs.append(("t3", p_t3))

    # Test 4 (9+7 worst-case 4-bit full-carry stress) Extracted Sweep
    t4_freqs = [10.0, 28.5, 29.0, 29.5, 30.0, 30.5, 31.0, 32.0]
    for f in t4_freqs:
        tag = f"{f:g}".replace(".", "p")
        p = WORK_DIR / f"hyper_t4_{tag}MHz.sp"
        p.write_text(make_deck(f"Hyper Test4 {f}MHz", ext_sim, top_sub, top_ports, TEST4_INSTS, 1000.0 / f, 5.0, make_test4_meas(1000.0 / f)))
        jobs.append((f"t4_{f}", p))

    # All88 (88-state full-bus benchmark @ 0.96*T_clk) Extracted Sweep
    a88_freqs = [10.0, 28.5, 29.0, 29.5, 30.0, 30.5, 31.0, 32.0]
    for f in a88_freqs:
        tag = f"{f:g}".replace(".", "p")
        p = WORK_DIR / f"hyper_a88_{tag}MHz.sp"
        p.write_text(make_deck(f"Hyper All88 {f}MHz", ext_sim, top_sub, top_ports, ALL88_INSTS, 1000.0 / f, 5.0, make_all88_meas(1000.0 / f)))
        jobs.append((f"a88_{f}", p))

    # Wire-C Annotated (0.12 fF/um) Sweep: Test 4 & All88
    wc_freqs = [20.0, 22.0, 24.0, 25.0, 26.0]
    for f in wc_freqs:
        tag = f"{f:g}".replace(".", "p")
        p = WORK_DIR / f"hyper_wc_t4_{tag}MHz.sp"
        p.write_text(make_deck(f"Hyper WireC Test4 {f}MHz", wirec_sim, wc_sub, wc_ports, TEST4_INSTS, 1000.0 / f, 5.0, make_test4_meas(1000.0 / f)))
        jobs.append((f"wct4_{f}", p))
        p2 = WORK_DIR / f"hyper_wc_a88_{tag}MHz.sp"
        p2.write_text(make_deck(f"Hyper WireC All88 {f}MHz", wirec_sim, wc_sub, wc_ports, ALL88_INSTS, 1000.0 / f, 5.0, make_all88_meas(1000.0 / f)))
        jobs.append((f"wca88_{f}", p2))

    # Optional TR-1um_C4004 reference cross-check on exact same All88 deck
    c4004_freqs = [28.0, 28.5, 29.0]
    if args.c4004_ref and Path(args.c4004_ref).exists():
        ref_path = Path(args.c4004_ref).resolve()
        ref_ports = ["P1", "P10", "P11", "P12", "P13", "P14", "P15", "P2", "P3", "P4", "P5", "P6", "P7", "P9", "VDD", "VSS"]
        for f in c4004_freqs:
            tag = f"{f:g}".replace(".", "p")
            p = WORK_DIR / f"c4004_a88_{tag}MHz.sp"
            p.write_text(make_deck(f"C4004 All88 {f}MHz", ref_path, "OSS_FRAME", ref_ports, ALL88_INSTS, 1000.0 / f, 5.0, make_all88_meas(1000.0 / f)))
            jobs.append((f"ref_a88_{f}", p))

    print(f"[RUN] Launching {len(jobs)} ngspice simulations ({args.workers} workers)...", flush=True)
    raw_res: dict[str, tuple[int, float, dict[str, float]]] = {}
    t_all = time.time()
    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        fut_to_key = {ex.submit(run_one_spice, p): k for k, p in jobs}
        done_cnt = 0
        for fut in as_completed(fut_to_key):
            k = fut_to_key[fut]
            name, rc, el, meas = fut.result()
            raw_res[k] = (rc, el, meas)
            done_cnt += 1
            if done_cnt % 8 == 0 or done_cnt == len(jobs):
                print(f"  progress: {done_cnt}/{len(jobs)} ({time.time()-t_all:.1f}s)", flush=True)

    summary: dict = {"ext_stats": ext_stats, "wirec_total_pf": round(wc_total_pf, 2), "func": {}, "t4": [], "all88": [], "wc_t4": [], "wc_all88": [], "ref_all88": []}

    # Functional Tests 1-3
    _, _, m1 = raw_res["t1"]
    acc1, doe1 = decode_nibble(m1, "wrr_acc")
    cmram = [m1.get(f"cmram{i}", 0.0) for i in range(4)]
    t1_pass = (acc1 == 0x3) and (doe1 > 2.5) and (cmram[0] < 2.5) and (cmram[1] > 2.5) and (cmram[2] > 2.5) and (cmram[3] < 2.5) and (m1.get("cmrom_a3", 0) > 2.5) and (m1.get("sync_x3", 0) > 2.5)
    summary["func"]["test1"] = {"pass": t1_pass, "acc": hex(acc1), "cmram_v": [round(v, 2) for v in cmram]}
    print(f"\n=== Test 1 (1MHz ALU/DCL): {'PASS' if t1_pass else 'FAIL'} | ACC=0x{acc1:X} cmram={[round(v,2) for v in cmram]} ===")

    _, _, m2 = raw_res["t2"]
    r0, _ = decode_nibble(m2, "src_r0")
    r1, _ = decode_nibble(m2, "src_r1")
    acc2, _ = decode_nibble(m2, "wrr_acc")
    t2_pass = (r0 == 0xA) and (r1 == 0x6) and (acc2 == 0xF)
    summary["func"]["test2"] = {"pass": t2_pass, "r0": hex(r0), "r1": hex(r1), "acc": hex(acc2)}
    print(f"=== Test 2 (1MHz SRAM Regs): {'PASS' if t2_pass else 'FAIL'} | R0=0x{r0:X} R1=0x{r1:X} ACC=0x{acc2:X} ===")

    _, _, m3 = raw_res["t3"]
    jms_pc = (decode_nibble(m3, "jms_pch")[0] << 8) | (decode_nibble(m3, "jms_pcm")[0] << 4) | decode_nibble(m3, "jms_pcl")[0]
    bbl_pc = (decode_nibble(m3, "bbl_pch")[0] << 8) | (decode_nibble(m3, "bbl_pcm")[0] << 4) | decode_nibble(m3, "bbl_pcl")[0]
    jcn_pc = (decode_nibble(m3, "jcn_pch")[0] << 8) | (decode_nibble(m3, "jcn_pcm")[0] << 4) | decode_nibble(m3, "jcn_pcl")[0]
    bbl_acc, _ = decode_nibble(m3, "bbl_acc")
    t3_pass = (jms_pc == 0x123) and (bbl_pc == 0x002) and (jcn_pc == 0x045) and (bbl_acc == 0x9)
    summary["func"]["test3"] = {"pass": t3_pass, "jms": hex(jms_pc), "bbl": hex(bbl_pc), "jcn": hex(jcn_pc), "acc": hex(bbl_acc)}
    print(f"=== Test 3 (1MHz Stack/JCN): {'PASS' if t3_pass else 'FAIL'} | JMS=0x{jms_pc:03X} BBL=0x{bbl_pc:03X} JCN=0x{jcn_pc:03X} ACC=0x{bbl_acc:X} ===")

    def eval_t4(prefix: str, freqs: list[float], bucket: list, label: str) -> None:
        print(f"\n=== {label} ===")
        print(f"{'Freq':>6} | {'Pass':>4} | {'PC6':>5} | {'ACC':>3} | {'sync':>6} | {'cmrom':>6} | {'doe':>6} | {'dout':>6} | {'Pwr(mW)':>7}")
        for f in freqs:
            _, _, mf = raw_res[f"{prefix}_{f}"]
            pc6 = (decode_nibble(mf, "pc6_h")[0] << 8) | (decode_nibble(mf, "pc6_m")[0] << 4) | decode_nibble(mf, "pc6_l")[0]
            accf, doef = decode_nibble(mf, "final_acc")
            ok = (pc6 == 0x006) and (accf == 0xA) and (doef > 2.5)
            row = {
                "freq_mhz": f, "pass": ok, "pc6": f"0x{pc6:03X}", "acc": f"0x{accf:X}",
                "tpd_sync_ns": round(mf.get("tpd_sync", 0.0) * 1e9, 2),
                "tpd_cmrom_ns": round(mf.get("tpd_cmrom", 0.0) * 1e9, 2),
                "tpd_cmram0_ns": round(mf.get("tpd_cmram0", 0.0) * 1e9, 2),
                "tpd_doe_ns": round(mf.get("tpd_doe", 0.0) * 1e9, 2),
                "tpd_dout0_ns": round(mf.get("tpd_dout0", 0.0) * 1e9, 2),
                "i_vdd_ma": round(abs(mf.get("i_vdd_avg", 0.0)) * 1e3, 3),
                "power_mw": round(abs(mf.get("i_vdd_avg", 0.0)) * 5.0e3, 2),
            }
            bucket.append(row)
            print(f"{f:6.1f} | {'PASS' if ok else 'FAIL':>4} | 0x{pc6:03X} | 0x{accf:X} | {row['tpd_sync_ns']:6.2f} | {row['tpd_cmrom_ns']:6.2f} | {row['tpd_doe_ns']:6.2f} | {row['tpd_dout0_ns']:6.2f} | {row['power_mw']:7.2f}")

    def eval_a88(prefix: str, freqs: list[float], bucket: list, label: str) -> None:
        print(f"\n=== {label} ===")
        print(f"{'Freq':>6} | {'All88':>5} | {'PartA':>5} | {'Errs':>4} | {'sync':>6} | {'cmrom':>6} | {'doe':>6} | {'dout':>6} | {'Pwr(mW)':>7} | First Err")
        for f in freqs:
            _, _, mf = raw_res[f"{prefix}_{f}"]
            nerr, errs, pa_err = check_all88(mf, golden88)
            row = {
                "freq_mhz": f, "all88_pass": nerr == 0, "parta_pass": pa_err == 0,
                "n_errs": nerr, "first_errs": errs[:4],
                "tpd_sync_ns": round(mf.get("tpd_sync", 0.0) * 1e9, 2),
                "tpd_cmrom_ns": round(mf.get("tpd_cmrom", 0.0) * 1e9, 2),
                "tpd_doe_ns": round(mf.get("tpd_doe", 0.0) * 1e9, 2),
                "tpd_dout0_ns": round(mf.get("tpd_dout0", 0.0) * 1e9, 2),
                "i_vdd_ma": round(abs(mf.get("i_vdd_avg", 0.0)) * 1e3, 3),
                "power_mw": round(abs(mf.get("i_vdd_avg", 0.0)) * 5.0e3, 2),
            }
            bucket.append(row)
            fe = errs[0] if errs else "-"
            print(f"{f:6.1f} | {'PASS' if nerr==0 else 'FAIL':>5} | {'PASS' if pa_err==0 else 'FAIL':>5} | {nerr:4d} | {row['tpd_sync_ns']:6.2f} | {row['tpd_cmrom_ns']:6.2f} | {row['tpd_doe_ns']:6.2f} | {row['tpd_dout0_ns']:6.2f} | {row['power_mw']:7.2f} | {fe}")

    eval_t4("t4", t4_freqs, summary["t4"], "Hyper-4004 Extracted: Test 4 (9+7 Worst-Case 4-bit Carry)")
    eval_a88("a88", a88_freqs, summary["all88"], "Hyper-4004 Extracted: All88 (88-state Full-Bus @ 0.96*T_clk)")
    eval_t4("wct4", wc_freqs, summary["wc_t4"], f"Hyper-4004 Wire-C ({wc_total_pf:.1f} pF): Test 4 (9+7)")
    eval_a88("wca88", wc_freqs, summary["wc_all88"], f"Hyper-4004 Wire-C ({wc_total_pf:.1f} pF): All88")
    if args.c4004_ref and Path(args.c4004_ref).exists():
        eval_a88("ref_a88", c4004_freqs, summary["ref_all88"], "TR-1um_C4004 Ref Extracted: All88 Cross-Check")

    out_json = ROOT / "output/reports/hyper_vs_c4004_spice.json"
    out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved full benchmark JSON -> {out_json}")


if __name__ == "__main__":
    main()
