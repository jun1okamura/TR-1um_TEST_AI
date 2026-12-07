#!/usr/bin/env python3
"""
TR-1um_TEST_AI (Intel 4004 + custom/SRAM128) Transistor-Level ngspice Verification
& Fmax Evaluator using Official IP62 BSIM3 v3.3 Models.

Evaluates BOTH:
  1. KLayout layout-extracted full-chip netlist (output/gds/tr_1um_test_ai.extracted)
     with real GDS-extracted AS/AD/PS/PD diffusion parasitics.
  2. Post-route wire-capacitance-annotated full-chip netlist (custom/tr_1um_test_ai.cir
     + exact per-net routed DEF wire C at 0.12 fF/um across all 625 internal nets +
     real extracted SRAM128.extracted subcircuit).

Program executed on the 16 physical chip pads (P1..P16):
  - Reset (active-high P7) + 2-stage sync + 32-clock hardware SRAM128 zero-clear
  - 0x000: FIM R0R1, 0x59   (20, 59)  -> Writes R0=5, R1=9 to SRAM128[0..1]
  - 0x002: LD R0            (A0)      -> Reads R0=5 from SRAM128[0]
  - 0x003: ADD R1           (81)      -> Reads R1=9, ALU 5+9 = 0xE, CY=0
  - 0x004: DAA              (FB)      -> ALU 0xE+6 = 0x14 -> ACC=4, CY=1
  - 0x005: XCH R2           (B2)      -> Reads R2=0 (proves clear!), writes 4 to SRAM128[2]
  - 0x006: INC R2           (62)      -> Reads R2=4, ALU 4+1=5, writes 5 to SRAM128[2] in X3
  - 0x007: LD R2            (A2)      -> Reads R2=5 from SRAM128[2]
  - 0x008: WMP              (E1)      -> Drives ACC=0x5 (0101) onto bidir pads P3..P6 in X2,
                                         cm_rom=1 & cm_ram[0]=1 in M2, sync=1 in X3!
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import sys
import time
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent

# 9-byte ROM program (104 clocks total after reset clear: 3 + 2 + 32 + 72 = 109 clocks)
ROM_BYTES = {
    0x000: 0x20,  # FIM R0R1 (word 1)
    0x001: 0x59,  # FIM data 0x59 (word 2)
    0x002: 0xA0,  # LD R0 -> 5
    0x003: 0x81,  # ADD R1 -> 5+9 = E
    0x004: 0xFB,  # DAA -> 4, CY=1
    0x005: 0xB2,  # XCH R2 -> R2=4, ACC=0
    0x006: 0x62,  # INC R2 -> R2=5
    0x007: 0xA2,  # LD R2 -> ACC=5
    0x008: 0xE1,  # WMP -> drives 0x5 on D[3:0] in X2, cm_rom & cm_ram[0] in M2!
}

# Expected cycle-by-cycle sequence starting at first A1:
#   rst = 1 during clk edges 0, 1 (rst falls at t = 1.6*T)
#   edge 2: rst_sync1_n <= 1, rst_n <= 0 (SRAM[0] cleared on every negedge while clr_done=0!)
#   edge 3: rst_n releases 0->1 while CK=1. Because tr1um_os_sc_11t__MUXDFFRB applies RSTB
#           only to the slave latch, master already sampled pc+1=1 while CK=0, so pc becomes 1
#           right after edge 3 (1 cycle earlier than ideal Verilog reset).
#   edges 4..33: pc increments 2->3->...->31, clearing SRAM[1..31].
#   edge 34: pc==31 -> clr_done <= 1, phase <= A1, pc <= 0, u_ff_doe <= 1!
#   So Cycle 34 (between edge 34 and edge 35) is Instruction 0 (0x000) Phase A1!
FIRST_A1_CYC = 34


def compute_routed_net_wirelength_um(def_path: Path) -> dict[str, float]:
    """Compute exact routed wirelength (um) per net from OpenROAD routed DEF."""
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
            lx, ly = None, None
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


def prepare_sim_netlist_extracted(out_path: Path) -> Path:
    """Copy KLayout-extracted full-chip SPICE (already uses XM PMOS/NMOS/MPE/MNE with real AS/AD/PS/PD)."""
    src = ROOT / "output/gds/tr_1um_test_ai.extracted"
    txt = src.read_text(encoding="utf-8")
    # KLayout writes diode area/perim as Area=... Pj=... -> ngspice .model DN D takes area=... pj=...
    # Also fix any '$A'/'$P' if present; standard KLayout MyWriter emits Area= and Pj= (ngspice accepts area/pj!)
    out_path.write_text(txt, encoding="utf-8")
    return out_path


def prepare_sim_netlist_wirec(out_path: Path, def_path: Path, cap_ff_per_um: float = 0.12) -> tuple[Path, float]:
    """
    Build simulation-ready post-route full-chip SPICE from custom/tr_1um_test_ai.cir:
      - Convert M... PMOS/NMOS/MPE/MNE -> XM... so they call IP62 .subckt models cleanly
      - Replace schematic SRAM128 with KLayout-extracted SRAM128 (real AS/AD/PS/PD!)
      - Inject exact per-net routed wire capacitance (cap_ff_per_um * L_net) into c4004_core!
    """
    src_cir = (ROOT / "custom/tr_1um_test_ai.cir").read_text(encoding="utf-8")
    net_wl = compute_routed_net_wirelength_um(def_path)

    # Convert M-prefix MOSFET lines to XM-prefix for IP62 .subckt PMOS/NMOS/MPE/MNE
    out_lines = []
    in_core = False
    tot_wire_c_ff = 0.0
    for line in src_cir.splitlines():
        s = line.strip()
        if s.upper().startswith(".SUBCKT C4004_CORE"):
            in_core = True
            out_lines.append(line)
            continue
        if in_core and s.upper().startswith(".ENDS"):
            # Inject routed wire capacitance for every internal routed net!
            out_lines.append(f"* Exact post-route interconnect capacitance ({cap_ff_per_um} fF/um from routed DEF)")
            c_idx = 0
            for net_name, wl_um in sorted(net_wl.items()):
                c_ff = wl_um * cap_ff_per_um
                if c_ff < 0.1:
                    continue
                snet = re.sub(r"[^A-Za-z0-9_\[\]]", "_", net_name)
                out_lines.append(f"Cwire_{c_idx} {snet} VSS {c_ff:.3f}f")
                tot_wire_c_ff += c_ff
                c_idx += 1
            in_core = False
            out_lines.append(line)
            continue

        # Replace M<name> d g s b (PMOS|NMOS|MPE|MNE) ... -> XM<name> ...
        if re.match(r"^[Mm]\S+\s+\S+\s+\S+\s+\S+\s+\S+\s+(PMOS|NMOS|MPE|MNE)\b", s):
            out_lines.append("X" + line.lstrip())
        elif re.match(r"^[Dd]\S+\s+\S+\s+\S+\s+DN\b", s, re.IGNORECASE):
            # ngspice .model DN D expects area= / pj= (not A= / P=)
            fixed = re.sub(r"\bA=", "area=", line)
            fixed = re.sub(r"\bP=", "pj=", fixed)
            out_lines.append(fixed)
        else:
            out_lines.append(line)

    out_path.write_text("\n".join(out_lines) + "\n", encoding="utf-8")
    return out_path, tot_wire_c_ff


def build_rom_pwl(period_ns: float, total_cycles: int) -> tuple[str, dict[int, list[tuple[float, float]]]]:
    """
    Generate PWL waveforms for external ROM driving D[3:0] during M1 & M2 of each of the 9 cycles
    (0x000..0x008), plus an enable signal `rom_en` (5V during M1/M2, 0V otherwise) that controls
    voltage-controlled switches onto pads P3..P6 so there is ZERO bus contention!
    """
    # ROM data changes 2 ns after posedge of M1 / M2, and releases 2 ns after posedge of X1!
    t_edge = 0.8  # transition time (ns)
    rom_en_pts = [(0.0, 0.0)]
    bit_pts = {b: [(0.0, 0.0)] for b in range(4)}

    for instr_idx in range(9):
        byte_val = ROM_BYTES[instr_idx]
        hi_nib = (byte_val >> 4) & 0xF
        lo_nib = byte_val & 0xF
        c_m1 = FIRST_A1_CYC + instr_idx * 8 + 3
        c_m2 = c_m1 + 1
        c_x1 = c_m1 + 2

        t_m1_on  = c_m1 * period_ns + 0.15 * period_ns
        t_m2_sw  = c_m2 * period_ns + 0.10 * period_ns
        t_m2_off = c_x1 * period_ns + 0.04 * period_ns

        rom_en_pts.extend([
            (t_m1_on - t_edge, 0.0), (t_m1_on, 5.0),
            (t_m2_off - t_edge, 5.0), (t_m2_off, 0.0),
        ])
        for b in range(4):
            v_hi = 5.0 if ((hi_nib >> b) & 1) else 0.0
            v_lo = 5.0 if ((lo_nib >> b) & 1) else 0.0
            prev_v = bit_pts[b][-1][1]
            bit_pts[b].extend([
                (t_m1_on - t_edge, prev_v), (t_m1_on, v_hi),
                (t_m2_sw - t_edge, v_hi),   (t_m2_sw, v_lo),
                (t_m2_off, v_lo),
            ])

    def fmt_pwl(pts):
        return " ".join(f"{t:.3f}n {v:.2f}" for t, v in pts)

    return fmt_pwl(rom_en_pts), {b: fmt_pwl(bit_pts[b]) for b in range(4)}


def generate_spice_tb(
    tb_path: Path,
    dut_netlist: Path,
    period_ns: float,
    pad_load_pf: float = 2.0,
) -> dict[str, float]:
    """Generate an ngspice full-chip testbench for clock period `period_ns`."""
    total_cycles = FIRST_A1_CYC + 9 * 8 + 2  # 109 cycles
    t_stop_ns = total_cycles * period_ns
    t_half = period_ns / 2.0
    t_rf = min(1.0, period_ns * 0.02)

    # Reset active-high for first 1.6 cycles, falls cleanly before edge 2
    t_rst_fall = 1.6 * period_ns

    rom_en_pwl, rom_bit_pwls = build_rom_pwl(period_ns, total_cycles)

    # Exact measurement sample times (just before posedge at end of each phase = 0.85 * T into phase):
    # Instruction 8 (WMP, 0x008):
    c_i8_a1 = FIRST_A1_CYC + 8 * 8      # cycle 99: A1 -> D = 8 (1000)
    c_i8_a3 = c_i8_a1 + 2               # cycle 101: A3 -> cm_rom = 1
    c_i8_m2 = c_i8_a1 + 4               # cycle 103: M2 -> cm_rom = 1, cm_ram[0] = 1
    c_i8_x2 = c_i8_a1 + 6               # cycle 105: X2 -> d_oe = 1, D = 0x5 (0101) !!
    c_i8_x3 = c_i8_a1 + 7               # cycle 106: X3 -> sync = 1
    # Also sample Instruction 0 (0x000) A1 and Instruction 2 (0x002) A1 to verify PC progression!
    c_i0_a1 = FIRST_A1_CYC              # cycle 35: D = 0, d_oe = 1
    c_i2_a1 = FIRST_A1_CYC + 2 * 8      # cycle 51: D = 2 (0010), d_oe = 1

    def ts(cyc: int) -> float:
        return (cyc + 0.85) * period_ns

    meas_times = {
        "i0_a1": ts(c_i0_a1),
        "i2_a1": ts(c_i2_a1),
        "i8_a1": ts(c_i8_a1),
        "i8_a3": ts(c_i8_a3),
        "i8_m2": ts(c_i8_m2),
        "i8_x2": ts(c_i8_x2),
        "i8_x3": ts(c_i8_x3),
    }

    mos_lib = ROOT / "pdk/tr1um/libs.tech/spice/models/models_IP62_mos_v2.lib"
    dio_lib = ROOT / "pdk/tr1um/libs.tech/spice/models/models_IP62_diode_v2.lib"

    tb_text = f"""* TR-1um_TEST_AI Full-Chip Transistor-Level ngspice Fmax Testbench
* Clock Period = {period_ns:.2f} ns (Freq = {1000.0/period_ns:.2f} MHz), VDD = 5.0 V, Temp = 25 C
.option klu reltol=2e-3 abstol=1e-10 vntol=1e-3 method=gear maxord=2 trtol=7 gmin=1e-12
.temp 25
.param vthMP=0 vthMN=0 vthMPE=0 vthMNE=0

.include "{mos_lib}"
.include "{dio_lib}"
.include "{dut_netlist}"

* Power supplies
Vdd vdd 0 5.0
Vss vss 0 0.0

* Single-phase clock on P1 (rising edge at t = 0, T, 2T, ...)
Vclk p1 0 PULSE(0 5.0 0n {t_rf:.3f}n {t_rf:.3f}n {t_half - t_rf:.3f}n {period_ns:.3f}n)

* Active-high reset on P7
Vrst p7 0 PWL(0n 5.0 {t_rst_fall:.3f}n 5.0 {t_rst_fall + t_rf:.3f}n 0.0)

* TEST input on P10 (held high)
Vtest p10 0 5.0

* External 4001 ROM driver with tri-state switches onto bidirectional pads P6(D0)..P3(D3)
Vrom_en rom_en 0 PWL({rom_en_pwl})
Vrom_d0 rom_d0 0 PWL({rom_bit_pwls[0]})
Vrom_d1 rom_d1 0 PWL({rom_bit_pwls[1]})
Vrom_d2 rom_d2 0 PWL({rom_bit_pwls[2]})
Vrom_d3 rom_d3 0 PWL({rom_bit_pwls[3]})
.model SW_ROM SW(vt=2.5 vh=0.2 ron=200 roff=100Meg)
S_d0 rom_d0 p6 rom_en 0 SW_ROM
S_d1 rom_d1 p5 rom_en 0 SW_ROM
S_d2 rom_d2 p4 rom_en 0 SW_ROM
S_d3 rom_d3 p3 rom_en 0 SW_ROM

* External pad capacitive loads ({pad_load_pf} pF per signal pin)
Cp2  p2  0 {pad_load_pf}p
Cp3  p3  0 {pad_load_pf}p
Cp4  p4  0 {pad_load_pf}p
Cp5  p5  0 {pad_load_pf}p
Cp6  p6  0 {pad_load_pf}p
Cp9  p9  0 {pad_load_pf}p
Cp11 p11 0 {pad_load_pf}p
Cp12 p12 0 {pad_load_pf}p
Cp13 p13 0 {pad_load_pf}p
Cp14 p14 0 {pad_load_pf}p
Cp15 p15 0 {pad_load_pf}p

* Weak 10Meg pull-downs on bidir bus to prevent floating DC singular matrix
Rpd3 p3 0 10Meg
Rpd4 p4 0 10Meg
Rpd5 p5 0 10Meg
Rpd6 p6 0 10Meg

* Full-chip DUT instantiation (exact 16-pin OSS_FRAME_GIO order)
* .SUBCKT tr_1um_test_ai P1 P10 P11 P12 P13 P14 P15 P2 P3 P4 P5 P6 P7 P9 VDD VSS
Xdut p1 p10 p11 p12 p13 p14 p15 p2 p3 p4 p5 p6 p7 p9 vdd vss tr_1um_test_ai

.tran {max(0.5, period_ns/40.0):.3f}n {t_stop_ns:.2f}n uic

* End-to-end functional measurements at physical chip pads!
.meas tran i0_a1_doe  FIND v(p9)  AT={meas_times['i0_a1']:.3f}n
.meas tran i2_a1_d1   FIND v(p5)  AT={meas_times['i2_a1']:.3f}n
.meas tran i2_a1_d0   FIND v(p6)  AT={meas_times['i2_a1']:.3f}n
.meas tran i8_a1_d3   FIND v(p3)  AT={meas_times['i8_a1']:.3f}n
.meas tran i8_a1_d2   FIND v(p4)  AT={meas_times['i8_a1']:.3f}n
.meas tran i8_a1_d1   FIND v(p5)  AT={meas_times['i8_a1']:.3f}n
.meas tran i8_a1_d0   FIND v(p6)  AT={meas_times['i8_a1']:.3f}n
.meas tran i8_a3_rom  FIND v(p15) AT={meas_times['i8_a3']:.3f}n
.meas tran i8_m2_rom  FIND v(p15) AT={meas_times['i8_m2']:.3f}n
.meas tran i8_m2_ram0 FIND v(p11) AT={meas_times['i8_m2']:.3f}n
.meas tran i8_x2_doe  FIND v(p9)  AT={meas_times['i8_x2']:.3f}n
.meas tran i8_x2_d3   FIND v(p3)  AT={meas_times['i8_x2']:.3f}n
.meas tran i8_x2_d2   FIND v(p4)  AT={meas_times['i8_x2']:.3f}n
.meas tran i8_x2_d1   FIND v(p5)  AT={meas_times['i8_x2']:.3f}n
.meas tran i8_x2_d0   FIND v(p6)  AT={meas_times['i8_x2']:.3f}n
.meas tran i8_x3_sync FIND v(p2)  AT={meas_times['i8_x3']:.3f}n
.meas tran avg_idd    AVG  i(Vdd) FROM={FIRST_A1_CYC * period_ns:.2f}n TO={t_stop_ns:.2f}n

.end
"""
    tb_path.write_text(tb_text, encoding="utf-8")
    return meas_times


def run_ngspice_point(tb_path: Path, period_ns: float) -> dict:
    t0 = time.time()
    p = subprocess.run(["ngspice", "-b", str(tb_path)], capture_output=True, text=True)
    elapsed = round(time.time() - t0, 2)
    out = p.stdout + "\n" + p.stderr
    vals = {}
    for m in re.finditer(r"^\s*([a-z0-9_]+)\s*=\s*([+-]?\d+\.\d+e[+-]?\d+|[+-]?\d+(?:\.\d+)?)", out, re.MULTILINE):
        vals[m.group(1)] = float(m.group(2))

    def bit(k: str) -> int:
        if k not in vals:
            return -1
        if vals[k] >= 3.5:
            return 1
        if vals[k] <= 1.5:
            return 0
        return -1

    # Check ALL expected logic values at the physical chip pads!
    a1_i8 = (bit("i8_a1_d3") << 3) | (bit("i8_a1_d2") << 2) | (bit("i8_a1_d1") << 1) | bit("i8_a1_d0") \
            if all(bit(f"i8_a1_d{b}") >= 0 for b in range(4)) else -1
    wmp_val = (bit("i8_x2_d3") << 3) | (bit("i8_x2_d2") << 2) | (bit("i8_x2_d1") << 1) | bit("i8_x2_d0") \
              if all(bit(f"i8_x2_d{b}") >= 0 for b in range(4)) else -1

    checks = {
        "i0_a1_doe==1":  bit("i0_a1_doe") == 1,
        "i2_a1==2":      bit("i2_a1_d1") == 1 and bit("i2_a1_d0") == 0,
        "i8_a1==8":      a1_i8 == 0x8,
        "i8_a3_rom==1":  bit("i8_a3_rom") == 1,
        "i8_m2_rom==1":  bit("i8_m2_rom") == 1,
        "i8_m2_ram0==1": bit("i8_m2_ram0") == 1,
        "i8_x2_doe==1":  bit("i8_x2_doe") == 1,
        "i8_x2_WMP==5":  wmp_val == 0x5,
        "i8_x3_sync==1": bit("i8_x3_sync") == 1,
    }
    passed = (p.returncode == 0) and all(checks.values())
    avg_idd_ma = round(-vals["avg_idd"] * 1000.0, 3) if "avg_idd" in vals else None
    power_mw = round(avg_idd_ma * 5.0, 2) if avg_idd_ma is not None else None
    return {
        "period_ns": period_ns,
        "freq_mhz": round(1000.0 / period_ns, 2),
        "pass": passed,
        "elapsed_s": elapsed,
        "avg_idd_ma": avg_idd_ma,
        "power_mw": power_mw,
        "a1_i8_hex": f"0x{a1_i8:X}" if a1_i8 >= 0 else "X",
        "wmp_hex": f"0x{wmp_val:X}" if wmp_val >= 0 else "X",
        "checks": checks,
        "voltages": {k: round(v, 3) for k, v in vals.items() if k != "avg_idd"},
    }


def summarize_mode(mode: str, pts: list[dict]) -> dict:
    pts_sorted = sorted(pts, key=lambda x: -x["period_ns"])
    last_pass = None
    first_fail = None
    for res in pts_sorted:
        if res["pass"]:
            last_pass = res["period_ns"]
        else:
            first_fail = res["period_ns"]
            break
    fmax_mhz = round(1000.0 / last_pass, 2) if last_pass else 0.0
    print(
        f"  => [{mode:9s}] SPICE Fmax = {fmax_mhz:.2f} MHz "
        f"(T_min_pass = {last_pass} ns, T_max_fail = {first_fail} ns)",
        flush=True,
    )
    return {
        "mode": mode,
        "t_min_pass_ns": last_pass,
        "t_max_fail_ns": first_fail,
        "fmax_mhz": fmax_mhz,
        "points": pts_sorted,
    }


def run_batch(jobs: list[tuple[str, float, Path]], max_workers: int) -> list[tuple[str, dict]]:
    def _worker(job: tuple[str, float, Path]) -> tuple[str, dict]:
        mode, T, tb = job
        res = run_ngspice_point(tb, T)
        status = "PASS" if res["pass"] else "FAIL"
        pwr = f", P={res['power_mw']}mW" if res["power_mw"] is not None else ""
        print(
            f"  [{mode:9s}] T={T:6.1f} ns ({res['freq_mhz']:5.2f} MHz) -> {status} "
            f"(PC_A1={res['a1_i8_hex']}, WMP={res['wmp_hex']}{pwr}, t={res['elapsed_s']}s)",
            flush=True,
        )
        return mode, res

    with ThreadPoolExecutor(max_workers=min(max_workers, len(jobs))) as ex:
        return list(ex.map(_worker, jobs))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true", help="Run only T=100ns smoke test on both netlists")
    parser.add_argument("--workers", type=int, default=16, help="Parallel ngspice worker processes")
    args = parser.parse_args()

    wdir = ROOT / "output/work/spice_fmax"
    wdir.mkdir(parents=True, exist_ok=True)
    def_path = ROOT / "output/work/c4004_final/c4004_core_routed.def"

    ext_sp = prepare_sim_netlist_extracted(wdir / "tr_1um_test_ai_extracted_sim.sp")
    wc_sp, tot_c_ff = prepare_sim_netlist_wirec(wdir / "tr_1um_test_ai_wirec_sim.sp", def_path, cap_ff_per_um=0.12)
    print(f"Prepared SPICE netlists: extracted + wireC (total annotated wire C = {tot_c_ff/1000.0:.2f} pF @ 0.12 fF/um)", flush=True)

    if args.smoke:
        tb_e = wdir / "tb_smoke_ext_100ns.sp"
        tb_w = wdir / "tb_smoke_wc_100ns.sp"
        generate_spice_tb(tb_e, ext_sp, 100.0)
        generate_spice_tb(tb_w, wc_sp, 100.0)
        with ThreadPoolExecutor(max_workers=2) as ex:
            r_e, r_w = list(ex.map(lambda p: run_ngspice_point(p, 100.0), [tb_e, tb_w]))
        print("=== SMOKE (extracted @ 100ns / 10MHz) ===")
        print(json.dumps(r_e, indent=2))
        print("=== SMOKE (wire_c @ 100ns / 10MHz) ===")
        print(json.dumps(r_w, indent=2))
        return

    # Stage 1: Coarse sweep for BOTH extracted and wire_c simultaneously in parallel!
    coarse = [140.0, 100.0, 80.0, 65.0, 55.0, 45.0, 38.0, 30.0]
    netlists = {"extracted": ext_sp, "wire_c": wc_sp}
    stage1_jobs = []
    for mode, sp in netlists.items():
        for T in coarse:
            tb = wdir / f"tb_{mode}_{T:.1f}ns.sp"
            generate_spice_tb(tb, sp, T)
            stage1_jobs.append((mode, T, tb))

    print(f"\n=== Stage 1: Parallel Coarse Sweep ({len(stage1_jobs)} jobs, workers={args.workers}) ===", flush=True)
    results_by_mode: dict[str, list[dict]] = {"extracted": [], "wire_c": []}
    for mode, res in run_batch(stage1_jobs, args.workers):
        results_by_mode[mode].append(res)

    # Stage 2: Parallel fine sweep (1-2 ns step) across each mode's exact pass/fail bracket!
    stage2_jobs = []
    for mode, sp in netlists.items():
        s1 = summarize_mode(mode, results_by_mode[mode])
        hi, lo = s1["t_min_pass_ns"], s1["t_max_fail_ns"]
        if hi is not None and lo is not None and (hi - lo) > 1.5:
            span = hi - lo
            step = 1.0 if span <= 10.0 else 2.0
            t = lo + step
            while t < hi - 0.1:
                T_fine = round(t, 1)
                tb = wdir / f"tb_{mode}_{T_fine:.1f}ns.sp"
                generate_spice_tb(tb, sp, T_fine)
                stage2_jobs.append((mode, T_fine, tb))
                t += step
        elif hi is not None and lo is None:
            # Passed even at fastest coarse point! Probe faster down to 16 ns!
            for T_fine in [26.0, 23.0, 20.0, 18.0, 16.0]:
                tb = wdir / f"tb_{mode}_{T_fine:.1f}ns.sp"
                generate_spice_tb(tb, sp, T_fine)
                stage2_jobs.append((mode, T_fine, tb))

    if stage2_jobs:
        print(f"\n=== Stage 2: Parallel Fine Sweep ({len(stage2_jobs)} jobs, workers={args.workers}) ===", flush=True)
        for mode, res in run_batch(stage2_jobs, args.workers):
            results_by_mode[mode].append(res)

    print("\n=== Final SPICE Fmax Summary ===", flush=True)
    r_ext = summarize_mode("extracted", results_by_mode["extracted"])
    r_wc  = summarize_mode("wire_c",    results_by_mode["wire_c"])

    summary = {
        "total_wire_c_pf": round(tot_c_ff / 1000.0, 2),
        "cap_ff_per_um": 0.12,
        "pad_load_pf": 2.0,
        "vdd_v": 5.0,
        "temp_c": 25.0,
        "first_a1_cyc": FIRST_A1_CYC,
        "extracted_no_wire_c": r_ext,
        "post_route_with_wire_c": r_wc,
    }
    rpt = ROOT / "output/reports/spice_fmax.json"
    rpt.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved SPICE Fmax report -> {rpt.relative_to(ROOT)}", flush=True)


if __name__ == "__main__":
    main()
