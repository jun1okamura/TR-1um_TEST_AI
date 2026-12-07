# Design Specification (`docs/design-spec.md`)

> Designer-authored target specification used by both human engineers and Gemini / AI Agents.

## 1. Overview

- **Design Name**: `TR-1um_TEST_AI` (Intel 4004-compatible 4-bit Microprocessor)
- **Target Platform**: OpenSUSI × Google AI-Assisted Chip Design Platform
- **Target PDK**: OpenSUSI **TR-1um** (`1.0 µm` CMOS, 2-Metal `M1`/`M2`, `5.0 V`, 16-pin `OSS_FRAME_GIO`, `2500 × 2500 µm` die)
- **Standard Cell Library**: **`tr1um_os_sc_11t`** ([`pdk/tr1um/libs.ref/tr1um_os_sc_11t/`](../pdk/tr1um/libs.ref/tr1um_os_sc_11t/))
- **Reference Datasheet**: [`reference/intel-4004.pdf`](../reference/intel-4004.pdf)
- **Hard Macro**: [`custom/SRAM128/`](../custom/SRAM128/) (`SRAM128`: 32 word × 4 bit 6T SRAM マクロ)

---

## 2. 設計指示 (Design Directives)

本設計では、以下の 2 点を必須のアーキテクチャ・実装要件とする。

### 2.1 シングルクロック動作 (Single-Clock Operation)
- オリジナル Intel 4004 の 2 相クロック（Φ1 / Φ2）ではなく、**単相システムクロック `clk`（`P1`）のみで動作**させる。
- 8 フェーズ命令サイクル（`A1` → `A2` → `A3` → `M1` → `M2` → `X1` → `X2` → `X3`）および外部バス制御（`D[3:0]`, `d_oe`, `sync`, `cm_rom`, `cm_ram[3:0]`）は、すべて単相 `clk` 基準で生成・駆動する。
- リセット入力 `rst`（`P7`, Active-High）は `clk` ドメインへ 2 段同期化し、リセット解除後に 32 クロックかけて `SRAM128` 全ワードをゼロクリアする。

### 2.2 `custom/SRAM128` ハードマクロの使用
- 内部レジスタ／スタック記憶領域（32 word × 4 bit）の実装には、標準セル FF 群ではなく **[`custom/SRAM128/`](../custom/SRAM128/) のハードマクロ `SRAM128` を使用する**。
- **使用ビュー一覧**:
  - Layout (GDSII): [`custom/SRAM128/SRAM128.gds`](../custom/SRAM128/SRAM128.gds)
  - Abstract (LEF): [`custom/SRAM128/SRAM128.lef`](../custom/SRAM128/SRAM128.lef)（外形 `1166.1 × 185.6 µm`）
  - Timing (Liberty): [`custom/SRAM128/SRAM128.lib`](../custom/SRAM128/SRAM128.lib)（`typical / 5.0 V / 25 °C`、`min_pulse_width_high = 6.0 ns`, `min_pulse_width_low = 18.5 ns`）
  - Netlist (SPICE): [`custom/SRAM128/simulation/SRAM128.spice`](../custom/SRAM128/simulation/SRAM128.spice) / [`custom/SRAM128/SRAM128.extracted`](../custom/SRAM128/SRAM128.extracted)
- **マクロピン定義**:
  - 入力: `A0`..`A4`（5-bit アドレス）, `DIN[3:0]`（4-bit 書込データ）, `CE`（立ち上がりでアクセス開始・立ち下がりでプリチャージ）, `WR`（`0`=Read / `1`=Write）
  - 出力: `DO[3:0]`（4-bit 読出データ。リード毎にプリチャージで一度 `0` になるため、`CE↑ + cell_rise` 以降でサンプルすること）
  - 電源: `VDD`, `VSS`
- **フローモード**: `SRAM128` ハードマクロ配置および双方向パッド（`D[3:0]`）統合を行うため、最終サインオフは `design.mode: "custom"`（公式 `OSS_FRAME_GIO` + `SRAM128` + `tr1um_os_sc_11t` 標準セル混載）で実行する。

### 2.3 標準セルライブラリ (`tr1um_os_sc_11t`) の使用
- デジタルロジック・フリップフロップ・入力バッファ・クロックツリー・タップ／デキャップフィラーには、公式 OpenSUSI TR-1um 標準セルライブラリ **`tr1um_os_sc_11t`**（[`pdk/tr1um/libs.ref/tr1um_os_sc_11t/`](../pdk/tr1um/libs.ref/tr1um_os_sc_11t/)）を使用する。
- 禁止セル規定に従い、`tr1um_os_sc_11t__FILL1` は使用禁止（`FILL1 = 0`、`FILL3`/`FILL2` のみでデキャップ充填）とし、通常論理合成では `DEL1` / `RSLATCH` を除外する。

### 2.4 入力バッファ (`BUFTH`) 規定
- すべての外部入力信号（`clk`, `rst`, `test` および双方向バス `D[3:0]` の入力経路の計 **7 本**）は、パッドから内部ロジックへ接続する初段に必ずシュミットトリガ入力バッファ **`tr1um_os_sc_11t__BUFTH`** を 1 段経由させる。
- 論理合成時に `BUFTH` が最適化除去されないよう、明示的インスタンス（`(* keep *)`）としてネットリストに保持する。

### 2.5 クロックツリー合成 (CTS) とクロックスキュー最適化
- `clk`（`P1`）は初段 `u_bufth_clk`（`tr1um_os_sc_11t__BUFTH`）で波形整形した後、以下の 3 系統で分配する：
  1. **I/O 出力 FF 専用 3 分岐高速 CTS**（`u_clk_io_w` / `u_clk_io_e` / `u_clk_io_ns`, 各 `FO=4`）を `clk_buf` から直接駆動し、`t_pd` を `20.8〜23.6 ns` に短縮する。
  2. **コア行別バランス型 CTS**（`u_clk_root` → 空間クラスタ別 `BUF_X2` リーフ群）で全内部 FF を低スキュー駆動する。
  3. **Useful Clock Skew（`2 × BUF_X2`）** により `SRAM128.DO[3:0]` 捕捉 FF（`u_ff_sram_lat0..3`）のクロックを意図的に遅延させ、半サイクル `SRAM128` リード窓を拡大する。
- `SRAM128.CE` は `u_clk_root` を迂回し、`clk_buf → u_clk_inv_ce (INV_X2) → u_sram_ce_nand → u_sram_ce_drv (INV_X2)` の最短グリッチフリー経路で駆動することで、`CE↑` 立ち上がりを早めつつ `CE↓` 後のホールド余裕を両立させる。

---

## 3. Padframe & Pinout (`OSS_FRAME_GIO` 16-Pin Package)

Defined authoritatively in [`constraints/pin_order.cfg`](../constraints/pin_order.cfg).
All signal pads use `OSS_ESD_5V_DIO` inside **`OSS_FRAME_GIO`** (`P8 = VSS`, `P16 = VDD`).

### 3.1 パッド配置表 (`OSS_FRAME_GIO` 16ピン割り当て)

| パッド番号 | パッド座標・辺 | 信号名 | I/O 種別 | パッドセル | 機能説明 |
| :---: | :---: | :--- | :---: | :--- | :--- |
| **P1** | 北辺 (Top / N) | `clk` | `IN` | `OSS_ESD_5V_DIO` | 単相システムクロック入力 (内部初段 `BUFTH` + 行別クロック木駆動) |
| **P2** | 北辺 (Top / N) | `sync` | `OUT` | `OSS_ESD_5V_DIO` | 8フェーズ命令サイクル同期パルス出力 (`X3` フェーズで Active-High, `u_ff_sync` 直出し) |
| **P3** | 西辺 (Left / W) | `D[3]` | `INOUT` (Bidir) | `OSS_ESD_5V_DIO` | 4-bit マルチプレクス アドレス/命令/データ双方向バス bit 3 (入力初段 `BUFTH` 経由、出力 `u_ff_dout3` 直出し) |
| **P4** | 西辺 (Left / W) | `D[2]` | `INOUT` (Bidir) | `OSS_ESD_5V_DIO` | 4-bit マルチプレクス アドレス/命令/データ双方向バス bit 2 (入力初段 `BUFTH` 経由、出力 `u_ff_dout2` 直出し) |
| **P5** | 西辺 (Left / W) | `D[1]` | `INOUT` (Bidir) | `OSS_ESD_5V_DIO` | 4-bit マルチプレクス アドレス/命令/データ双方向バス bit 1 (入力初段 `BUFTH` 経由、出力 `u_ff_dout1` 直出し) |
| **P6** | 西辺 (Left / W) | `D[0]` | `INOUT` (Bidir) | `OSS_ESD_5V_DIO` | 4-bit マルチプレクス アドレス/命令/データ双方向バス bit 0 (入力初段 `BUFTH` 経由、出力 `u_ff_dout0` 直出し) |
| **P7** | 南辺 (Bottom / S) | `rst` | `IN` | `OSS_ESD_5V_DIO` | リセット入力 (Active-High、内部初段 `BUFTH` 経由、2段同期化＋解除後32クロック `SRAM128` 全ゼロクリア) |
| **P8** | 南辺 (Bottom / S) | `VSS` | `POWER` | `OSS_ESD_5V_VSS` | グラウンド (`0.0 V`) — 4辺 `M2` `VSS` リングおよびコア `TAP2` 列に直結 |
| **P9** | 南辺 (Bottom / S) | `d_oe` | `OUT` | `OSS_ESD_5V_DIO` | データバス出力イネーブル出力 (`A1..A3`, `X1`, およびライト系 `X2`/`SRC X2..X3` で High, `u_ff_doe` 直出し) |
| **P10** | 南辺 (Bottom / S) | `test` | `IN` | `OSS_ESD_5V_DIO` | `JCN` 命令用外部テスト条件入力 (内部初段 `BUFTH` 経由) |
| **P11** | 東辺 (Right / E) | `cm_ram[0]` | `OUT` | `OSS_ESD_5V_DIO` | Active-High RAM バンク選択ストローブ出力 bit 0 (`3-bit DCL` 全8パターン対応, `u_ff_cmram0` 直出し) |
| **P12** | 東辺 (Right / E) | `cm_ram[1]` | `OUT` | `OSS_ESD_5V_DIO` | Active-High RAM バンク選択ストローブ出力 bit 1 (`3-bit DCL` 全8パターン対応, `u_ff_cmram1` 直出し) |
| **P13** | 東辺 (Right / E) | `cm_ram[2]` | `OUT` | `OSS_ESD_5V_DIO` | Active-High RAM バンク選択ストローブ出力 bit 2 (`3-bit DCL` 全8パターン対応, `u_ff_cmram2` 直出し) |
| **P14** | 東辺 (Right / E) | `cm_ram[3]` | `OUT` | `OSS_ESD_5V_DIO` | Active-High RAM バンク選択ストローブ出力 bit 3 (`3-bit DCL` 全8パターン対応, `u_ff_cmram3` 直出し) |
| **P15** | 北辺 (Top / N) | `cm_rom` | `OUT` | `OSS_ESD_5V_DIO` | Active-High ROM バンク選択ストローブ出力 (`A3` および `OPR=4'hE` の `M2` で High, `u_ff_cmrom` 直出し) |
| **P16** | 北辺 (Top / N) | `VDD` | `POWER` | `OSS_ESD_5V_VDD` | 電源 (`5.0 V`) — 左右 `TAP2`・`SRAM128`・全11標準セル行に給電 |

---

## 4. Physical & PPA Targets & Verified Sign-Off Results (TR-1um — Hyper-4004 v2.4e)

### 4.1 マイクロアーキテクチャ高速化施策 (Hyper-4004)
- **2+2-bit パイプライン ALU (`X2 → X3`)**: `ADD`/`SUB`/`ADM`/`SBM`/`IAC`/`DAC`/`DAA` の 4-bit フルキャリー伝播を `X2`（下位 2 bit + 中間キャリーレジスタ）と `X3`（上位 2 bit）の 2 サイクルに分割し、最悪キャリー伝播パス（`9 + 7`）の論理段数を半減。
- **レジスタ駆動 `SRAM128.DIN[3:0]`**: 純 `DFFRB`（`u_ff_sram_din0..3`）による直結駆動で半サイクル SRAM 書込セットアップ経路を撤廃。
- **先行デコード制御レジスタ群**: 起動完了 1 サイクル先行レジスタ `init_last_q` および M2/X3 先行デコードレジスタ（`is_src_q`, `is_io_wr_q`, `is_fin_c1_q`, `fin_cyc_q`）により、早期クロック駆動の `u_ff_dout0..3` / `u_ff_doe` への組合せ段数を最小化。
- **高ファンアウト 2 並列バッファ分割 & 低温度 SA 配置**: `phase[1:0]`, `opr[2:0]`, `acc[0]` の高負荷ネットを 2 並列 `BUF_X2` 分割（最大 `FO = 14`）、`SRAM128` 最適 `top_center (334.8, 1605.0) µm` 配置＋低温度 SA 最適化で総配線長 `408,290 µm`（`TR-1um_C4004` の `409,187 µm` より短縮）を達成。

### 4.2 サインオフ・PPA・`ngspice` 実測結果

| Metric | Target | Verified Result (Hyper-4004) |
| :--- | :--- | :--- |
| **Test 4 (`9+7` 最悪キャリー) Extracted Fmax (`ngspice`)** | `> 22.50 MHz` (`TR-1um_C4004`) | **`28.00 MHz`** (`+24.4%`, FAIL @ `28.5 MHz`) |
| **All88 (厳密 88 状態全バス) Extracted Fmax (`ngspice`)** | `> 26.00 MHz` (同一デッキ `TR-1um_C4004`) | **`28.50 MHz`** (`0 errs`, FAIL @ `28.6 MHz`) |
| **Wire-C (`49.0 pF`, `0.12 fF/µm`) Fmax (`ngspice`)** | `> 12.20 MHz` (v1) | **`26.00 MHz`** (Test 4) / **`27.00 MHz`** (All88) |
| **OpenSTA (`0.12 fF/µm` 配線 RC 込み @ 25 MHz)** | `WNS >= 0.0 ns` | **`WNS = 0.000 ns`** (`+4.998 ns` slack → `28.57 MHz`) |
| **出力遅延 `t_pd` (`d_oe` / `sync` / `cm_rom` / `D[0]`)** | `<= 24.0 ns` | **`20.79 / 22.16 / 22.19 / 23.62 ns`** (`28.5 MHz`) |
| **消費電力 (`VDD = 5.0 V`, `CL = 1.0 pF × 14`)** | — | **`19.86 mW`** (`10 MHz`) / **`55.80 mW`** (`28.0 MHz`) / **`58.49 mW`** (`28.5 MHz`) |
| **標準セル / FF / MOS フィンガー数** | `FILL1 = 0` | `652` cells (`81` FFs) + `1 SRAM128` / `7,878` MOS / `FILL3=8, FILL2=89, FILL1=0` |
| **総配線長 / ビア数 (`OpenROAD DRT`)** | `0` OpenROAD DRC | **`408,290 µm`** / `2,932` vias / `0` DRC |
| **機能検証 (`tb_top.v` & 全 46 命令 `tb_c4004.v`)** | 全件 PASS | **PASS**（RTL・ポスト CTS ゲートレベルとも全 21 命令グループ・16 チェック通過、SPICE Test 1〜3 PASS） |
| **MPW 5 項目サインオフ (`flow/run_all.sh`)** | 全ゲート PASS | **PASS**（Precheck `FILL1=0`, KLayout DRC `0`, LVS `Match`, IP62 Mask DRC `0`） |
