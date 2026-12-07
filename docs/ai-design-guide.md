# AI-Assisted Chip Design Guide (`docs/ai-design-guide.md`)

This guide explains how designers collaborate with **Gemini / Antigravity** (or compatible AI agents) on the **OpenSUSI × Google AI-Assisted Chip Design Platform** to go **from GitHub to Silicon** on **OpenSUSI TR-1um**.

---

## 1. Platform Workflow

1. **Create Your Design Repo from the Template**: Start from `OpenSUSI/TR-1um_MPW_template_2027` (`git clone --recurse-submodules`).
2. **Author Your Specification & Reference Materials**: Describe your chip's architecture, 14-signal I/O pinout (`OSS_FRAME_GIO`), and PPA goals in [`docs/design-spec.md`](design-spec.md), place supporting datasheets/papers/diagrams in [`reference/`](../reference/README.md), and update project metadata in [`design.yaml`](../design.yaml).
3. **Collaborate with Gemini / Antigravity**:
   - The agent automatically reads `AGENTS.md`, `GEMINI.md`, `tools/versions.yaml`, `.agents/skills/*/SKILL.md`, `design.yaml`, `pdk/profiles/tr1um.yaml`, `docs/design-spec.md`, and `reference/`.
   - It generates/refines `rtl/top.v`, `constraints/timing.sdc`, `constraints/pin_order.cfg`, and `verification/testbench/tb_top.v`.
4. **Run the Deterministic TR-1um EDA Pipeline (Locally, in Docker, or via GitHub Actions)**:
   ```bash
   bash flow/run_all.sh
   ```
   Every push to GitHub triggers `.github/workflows/design-ci.yml` inside `ghcr.io/opensusi/opensusi-eda:v0.4.0`, running all 10 sign-off gates (`rtl_sim`, `synth`, `gl_sim`, `floorplan`, `route`, `precheck`, `drc`, `lvs`, `mdp_ip62`, `sta`) and uploading `GDSII_MDP` and `GDSII_drawing` artifacts.
5. **Inspect Telemetry & Iterate**:
   - Inspect `output/reports/summary.json` for functional sim, cell count, core utilization, STA WNS/Fmax, wirelength, DRC, LVS, and IP62 status.
   - Iterate on RTL/constraints while keeping `flow/`, `scripts/`, `pdk/`, and `.github/` untouched.
6. **MPW Shuttle Submission (`OpenSUSI/OpenSUSI_AI_MPW_TR2027_TEST`)**:
   - Copy the passing GitHub Actions Run URL (`https://github.com/<owner>/<repo>/actions/runs/<run_id>`) and submit it with your confirmed order at **`https://www.opensusi.org/mpw-submission`** (Method 1: Custom GDSII).

---

## 2. Digital RTL vs. Full-Custom / Analog Mode on TR-1um

`TR-1um_MPW_template_2027` supports two design modes on the exact same official `OpenSUSI/TR-1um` PDK and sign-off pipeline:

- **Digital RTL Mode (`design.mode: "rtl"`, default)**: Synthesizable Verilog-2001 RTL (`rtl/top.v`) flows through `iverilog` → `Yosys` → TR-1um `TAP2` placement → `OpenROAD` GRT/DRT → `KLayout` full-chip GDSII + Strict LVS + MDP/IP62 + `OpenSTA`.
- **Custom / Analog / Mixed-Signal Mode (`design.mode: "custom"`)**: Place your full-chip GDSII (using official `OSS_FRAME*`) and LVS SPICE netlist under `custom/` (optionally with an `ngspice 45.2` batch testbench). See [`custom/README.md`](../custom/README.md) for details.
