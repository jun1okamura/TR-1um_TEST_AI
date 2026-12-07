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

### 2.5 クロックツリー合成 (CTS)
- `clk`（`P1`）は初段 `u_bufth_clk`（`tr1um_os_sc_11t__BUFTH`）で波形整形した後、**バランス型クロックツリー（CTS：ルート `BUF_X2` → 各標準セル行ローカル `BUF_X2` バッファ群）** により全フリップフロップへ分配し、クロックスキューおよび遷移時間（slew）を低減する。
- `SRAM128.CE` は `clk` ルートからグリッチフリーな負論理ゲート（`CE = (~clk_root) & sram_en`）で駆動し、クロックツリー遅延を利用して `CE↓` 後の `DIN`/`WR` ホールド余裕（`>= 3.0 ns`）と `CE↑ → DO` セットアップ余裕を両立させる。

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

## 4. Physical & PPA Targets (TR-1um)

| Metric | Target |
| :--- | :--- |
| Clock Period / Frequency | TBD (default `<= 100.0 ns` / `>= 10.0 MHz`) |
| OpenROAD / KLayout DRC | `0` violations |
| KLayout LVS (Strict Ports) | `Match` |
| MDP / IP62 Mask DRC | `0` violations |
