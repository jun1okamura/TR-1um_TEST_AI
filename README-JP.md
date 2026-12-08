# OpenSUSI × Google AI 支援チップ設計プラットフォーム — MPW 設計テンプレート (`TR-1um_MPW_template_2027`)

> Language: [English (README.md)](README.md) | **日本語**

OpenSUSI × Google AI 支援チップ設計プラットフォーム（**TR-1um MPW 2027**）向けの標準 **GitHub-to-Silicon** チップ設計リポジトリテンプレートです。

- **ターゲット PDK**: 公式 OpenSUSI **TR-1um**（`1.0 µm` CMOS, 2 層メタル `M1`/`M2`, `5.0 V`, 16 ピン `OSS_FRAME_GIO`, `2500 × 2500 µm` ダイ）
  - 上流 PDK Submodule: [`https://github.com/OpenSUSI/TR-1um`](https://github.com/OpenSUSI/TR-1um)（`v2.2701.0` / `main`、`pdk/tr1um/` にマウント済み）
  - PDK プロファイル: [`pdk/profiles/tr1um.yaml`](pdk/profiles/tr1um.yaml)（詳細は [`pdk/README.md`](pdk/README.md) を参照）
- **対応設計モード**:
  - `design.mode: "rtl"` — デジタル RTL-to-GDSII（`iverilog` → `Yosys` → `OpenROAD` → `KLayout` 10-gate サインオフ）
  - `design.mode: "custom"` — フルカスタム / アナログ / ミックスドシグナル（`ngspice 45.2` + `KLayout` + 公式 `OSS_FRAME*`、[`custom/README.md`](custom/README.md) 参照）
- **固定 EDA コンテナ**: `ghcr.io/opensusi/opensusi-eda:v0.4.0`（`OpenSUSI/OpenSUSI_AI_MPW_TR2027_TEST` と 1:1 整合）

---

## 1. リポジトリ構成とガバナンスポリシー

OpenSUSI × Google AI 支援チップ設計プラットフォーム標準のディレクトリ構成です。

```text
TR-1um_MPW_template_2027/
├── README.md                 # 英語版ドキュメント
├── README-JP.md              # 日本語版ドキュメント（本ファイル）
├── AGENTS.md                 # AI エージェント共通契約 (Prefix / 固定)
├── GEMINI.md                 # Gemini / Vertex AI 専用インストラクション (Prefix / 固定)
├── design.yaml               # プロジェクト・PDK・PPA 目標・CI 統合設定 (Prefix スキーマ固定)
├── pdk/                      # 公式 TR-1um PDK (Git Submodule) + アダプタプロファイル
│   ├── README.md             # TR-1um PDK ポリシー & Git Submodule ガイド
│   ├── profiles/             # TR-1um PDK アダプタ定義 (tr1um.yaml)
│   └── tr1um/                # 公式 TR-1um Git Submodule (OpenSUSI/TR-1um @ v2.2701.0)
├── rtl/
│   └── top.v                 # 合成可能 RTL（リファレンス: 4-bit Registered ALU/Accumulator）
├── custom/                   # フルカスタム / アナログ GDSII & SPICE 作業領域 (design.mode: custom)
├── constraints/
│   ├── timing.sdc            # SDC タイミング制約
│   └── pin_order.cfg         # パッドフレーム／信号ピン割り当て
├── verification/
│   └── testbench/
│       └── tb_top.v          # 自己チェック付き RTL・ゲートレベルテストベンチ
├── flow/
│   ├── common.sh             # 共通設定・ツール検出
│   ├── synth.sh              # Stage 1: 検証 + RTL Sim + Yosys 合成 + Gate-Level Sim
│   ├── floorplan.sh          # Stage 2: フロアプラン + 配置 + TAP/Decap 挿入
│   ├── place_route.sh        # Stage 3: OpenROAD GRT/DRT + フルチップ GDSII + LVS SPICE 生成
│   ├── signoff.sh            # Stage 4: Precheck + DRC + Strict LVS + MDP/IP62 + STA
│   └── run_all.sh            # GitHub-to-Silicon 一気通貫パイプライン
├── scripts/
│   ├── config_loader.py      # 依存なしの YAML & pin_order.cfg ローダ
│   ├── validate.py           # テンプレート規約・スキーマ・ピン整合・サインオフゲート検証
│   ├── package.py            # MPW Submission Gateway 提出バンドル & SHA-256 マニフェスト生成
│   ├── pre_check.py          # KLayout MPW GDSII Precheck（トップセル・DBU・外形・フレーム）
│   ├── tr1um_place.py        # TR-1um 汎用 TAP2 配置 & FILL3/FILL2 デキャップフィラー
│   ├── tr1um_def2gds.py      # TR-1um DEF → フルチップ GDSII & OSS_FRAME 配線
│   └── tr1um_v2spice.py      # TR-1um Verilog + DEF → LVS SPICE (.cir) 生成
├── .github/
│   ├── actions/              # 再利用可能アクション (checkout-pdk, setup-klayout)
│   └── workflows/
│       └── design-ci.yml     # CI/CD + GCP Cloud Batch 連携 + MPW サインオフ (Prefix / 固定)
├── docs/
│   ├── design-spec.md        # 設計者が記述する目標仕様書（Gemini への一次入力）
│   └── ai-design-guide.md    # AI 支援チップ設計ワークフローガイド
├── reference/                # 設計チップ向け参考資料（論文・データシート・仕様書・図面等）
└── output/                   # GCP / CI 管理出力先 (Prefix / 固定)
    ├── gds/
    ├── reports/
    └── logs/
```

### ガバナンスポリシー

| 項目 | ポリシー |
| :--- | :--- |
| フォルダ構成 | **Prefix（固定）** |
| `GEMINI.md` / `AGENTS.md` | **Prefix（固定）** |
| `design.yaml` | **Prefix（スキーマ固定・値のみ編集可）** |
| `.github/` | **Prefix（固定）** |
| `output/` | **Prefix（GCP / CI 管理）** |

---

## 2. クイックスタート（TR-1um）

### 前提ツール（ローカル実行時）
> Docker コンテナ（`OpenSUSI-EDA-Container`）を使用する場合はローカルへの個別インストール不要です。

- `python3`（標準ライブラリのみ、外部 `pip` パッケージ不要）
- `iverilog` / `vvp`
- `yosys`
- `openroad`
- `klayout`（`0.30.13` 推奨。Linux の `PATH` および macOS `/Applications/klayout.app` を自動検出）

### フルパイプライン実行
```bash
bash flow/run_all.sh
```

個別ステージごとに実行する場合:
```bash
python3 scripts/validate.py --stage pre
bash flow/synth.sh
bash flow/floorplan.sh
bash flow/place_route.sh
bash flow/signoff.sh
python3 scripts/validate.py --stage post
python3 scripts/package.py
```

### 主な出力成果物
- `output/gds/<top_cell>.gds` — サインオフ済みフルチップ GDSII（TR-1um では `2500 × 2500 µm` `OSS_FRAME_GIO`）
- `output/gds/<top_cell>.cir` — 階層 LVS 参照 SPICE ネットリスト
- `output/gds/<mdp_file>` — MDP / IP62 マスクデータ準備済み GDSII
- `output/reports/summary.json` — CI および Gemini 向けの統合 PPA・サインオフ結果 JSON
- `output/package/<top_cell>_mpw_bundle.tar.gz` — MPW 提出用バンドル + `manifest.json`

---

## 3. 設計者ワークフローと Gemini への指令方法

### 3.1 テンプレートの Clone と事前準備

1. **Submodule を含めて Clone する**:
   ```bash
   git clone --recurse-submodules <YOUR_REPO_URL>
   ```
   *(公式 `OpenSUSI/TR-1um` の `v2.2701.0` サブモジュールが `pdk/tr1um/` にマウントされます。)*

2. **設計者側の入力ファイルを編集・配置する**:
   - [`design.yaml`](design.yaml): `project`（設計名・`github_user`）、`design.top_cell`、使用する `pdk`、PPA 目標（`targets`）の **値のみ** 更新します（スキーマキーは削除しないこと）。
   - [`docs/design-spec.md`](docs/design-spec.md): 設計したい回路の機能仕様、ピン配置、受け入れ条件を記述します（日本語・英語どちらでも可）。
   - [`reference/`](reference/README.md): *(任意)* 参考論文、データシート、ブロック図、プロトコル仕様、期待値ベクタなどの参考資料を配置します。

### 3.2 Gemini / Antigravity への伝え方（パターン A / B / C）

このリポジトリを開くと、Gemini / Antigravity は [`AGENTS.md`](AGENTS.md) と [`GEMINI.md`](GEMINI.md) を自動的に読み込みます。そのため、EDA フローの手順や DRC/LVS ルール、編集禁止ルールを毎回プロンプトに書く必要はありません。

- **パターン A — `docs/design-spec.md` を書いてから一気に実装・サインオフさせる（基本）**:
  > `docs/design-spec.md` と `reference/` の資料をもとに、現在の PDK 向けに `rtl/top.v`・`constraints/pin_order.cfg`・`constraints/timing.sdc`・`verification/testbench/tb_top.v` を実装し、`flow/run_all.sh` で全ゲート（RTL/GL Sim・P&R・Precheck・DRC・LVS・STA）が PASS するまで仕上げてください。

- **パターン B — 仕様検討から Gemini と相談して始める**:
  > `reference/` に入れた資料をもとに、現在の PDK 制約（ピン数・セル数上限）に収まる回路仕様を `docs/design-spec.md` にドラフトしてください。合意できたら RTL 実装とサインオフ検証に進みます。

- **パターン C — PPA 改善・デバッグの反復**:
  > `output/reports/summary.json` を確認し、クリティカルパスをパイプライン化して Fmax を 20 MHz 以上（またはセル数を目標値以下）に改善したうえで、再度全ゲート PASS させてください。

### 3.3 Sign-off と MPW 提出手順

仕様書（`docs/design-spec.md`）・参考資料（`reference/`）および RTL・制約・テストベンチが整ったら、以下の手順で Sign-off と提出パッケージ生成を行います。

1. **Sign-off パイプラインを実行する**（環境に応じて 3 通り）:
   - **ローカル実行（または Gemini からの自動実行）**:
     ```bash
     bash flow/run_all.sh
     ```
   - **Docker コンテナ実行（`OpenSUSI-EDA-Container`：ローカル EDA 構築不要・本番同一環境）**:
     ```bash
     docker run --rm --platform linux/amd64 -v "$PWD:/work" ghcr.io/opensusi/opensusi-eda:v0.4.0 bash flow/run_all.sh
     ```
   - **GitHub push → GitHub Actions CI 実行**:
     ```bash
     git add design.yaml docs/design-spec.md reference/ rtl/ constraints/ verification/
     git commit -m "feat: implement design and constraints"
     git push origin main
     ```
     Push で [`.github/workflows/design-ci.yml`](.github/workflows/design-ci.yml) が自動実行され、TR-1um フル Sign-off 後に **`GDSII_MDP`**（`IP62_<project_id>.gds`）および **`GDSII_drawing`**（`tr_1um_<project_id>.gds`）アーティファクトが自動アップロードされます。

2. **Sign-off 結果を確認する（`output/reports/summary.json`）**:
   ```bash
   cat output/reports/summary.json
   ```
   以下を確認します:
   - `"overall_status": "PASS"` であること
   - `checks` の全 10 ゲート（`rtl_sim`, `synth`, `gl_sim`, `floorplan`, `route`, `precheck`, `drc`, `lvs`, `mdp_ip62`, `sta`）がすべて `"PASS"` であること
   - `openroad_drc == 0`, `klayout_drc_errors == 0`, `lvs_match == true`, `ip62_drc_errors == 0`, `sta_wns_ns >= 0.0` であること
   - NG がある場合は `output/logs/*.log` や `output/reports/{drc.lyrdb,lvs.lvsdb,sta.rpt}` を確認し、修正して手順 1 を再実行します。

3. **最終確認と TR-1um MPW シャトルへの提出**:
   - 必要に応じて KLayout GUI で `output/gds/<top_cell>.gds` を目視確認します。
   - **Method 1（標準）**: パスした GitHub Actions Run URL（`https://github.com/<owner>/<repo>/actions/runs/<run_id>`、`GDSII_MDP` / `GDSII_drawing` を含む）をコピーし、確定注文のリンクから **`https://www.opensusi.org/mpw-submission`** 経由で `OpenSUSI/OpenSUSI_AI_MPW_TR2027_TEST` へ提出します。
