<div align="center">

<img src="./assets/logo.svg" alt="hard-scifi-physics-vfx logo" width="148" />

# hard-scifi-physics-vfx

**ハードSFニュートン宇宙飛行力学 · 6-DoF 推力配分ソルバー · レンダリング前ハードゲート物理監査 · 航空宇宙物理リファレンス**

<p>
  <a href="./README.md"><img src="https://img.shields.io/badge/%E8%AF%AD%E8%A8%80-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-374151?style=for-the-badge" alt="简体中文"></a>
  <a href="./README.zh-TW.md"><img src="https://img.shields.io/badge/%E8%AA%9E%E8%A8%80-%E7%B9%81%E9%AB%94%E4%B8%AD%E6%96%87-374151?style=for-the-badge" alt="繁體中文"></a>
  <a href="./README.en.md"><img src="https://img.shields.io/badge/Language-English-374151?style=for-the-badge" alt="English"></a>
  <a href="./README.ja.md"><img src="https://img.shields.io/badge/%E8%A8%80%E8%AA%9E-%E6%97%A5%E6%9C%AC%E8%AA%9E-2563eb?style=for-the-badge" alt="日本語"></a>
</p>

<p>
  <img src="https://img.shields.io/badge/Python-3.10%2B%20Zero%20Deps-059669?style=flat-square" alt="Python Zero Dependencies">
  <img src="https://img.shields.io/badge/Blender-5.x%20Compatible-ea580c?style=flat-square" alt="Blender 5.x">
  <img src="https://img.shields.io/badge/Physics%20Gate-Hard%20Blocking-dc2626?style=flat-square" alt="Hard Blocking Gate">
  <img src="https://img.shields.io/badge/Aerospace%20Ref-Optional%20Sanity--Check-7c3aed?style=flat-square" alt="Optional Aerospace Reference">
  <img src="https://img.shields.io/badge/Unit%20Tests-27%20Passed-16a34a?style=flat-square" alt="27 Unit Tests Passed">
</p>

</div>

---

## 概要

`hard-scifi-physics-vfx` は、**AI エージェント（Codex / Claude Code / Antigravity / Copilot CLI など）および Blender 5.x によるハードSF映像・VFX制作**向けに設計された共有エージェントスキルおよびゼロ依存 Python ツールチェーンです。

宇宙空間での戦闘シーン制作で繰り返し発生する物理破綻を解決するため、**再利用可能な 6-DoF 剛体推力配分ソルバー、技術規範マニュアル、レンダリング前に自動で異常を遮断するハードゲート監査スクリプト、そして任意の航空宇宙・機械力学サニティチェック集**を統合しています。基礎的なニュートン力学の因果律（「高スロットルで真空急減速」「手動RCSと機体ロールの不整合」「脅威のない空域での無意味な回避機動」「曳光弾の機体後方貫通」「着弾前の早すぎる爆発」「無重力空間でのキノコ雲」）を確実に防ぎつつ、合理的なSF技術設定を縛ることなく軌道・大気圏再突入・熱設計・回転機構・大気圏飛行における不自然な物理エラーを検知・修正できます。

---

## 主な機能と任意リファレンス

1. **6-DoF 剛体ニュートン推力配分ソルバー（[`scripts/thruster_solver.py`](./scripts/thruster_solver.py)）**
   - 外部ライブラリ依存ゼロ（Python 3 標準ライブラリのみ）。等間隔およびスローモーション等の非均一タイムスタンプ $\tau(f)$ に対応。
   - 位置系列 $\mathbf{p}(\tau)$、単位クォータニオン姿勢 $\mathbf{q}(\tau)$、質量 $m$、慣性テンソル $\mathbf{I}$、実体スラスター配置リストから、機体座標系の線加速度 $\mathbf{a}_b = \mathbf{q}^{-1}\ddot{\mathbf{p}}$、角速度 $\boldsymbol{\omega}_b$、角加速度 $\dot{\boldsymbol{\omega}}_b$ および必要力・トルク $\mathbf{F}_{\text{req}}, \boldsymbol{\tau}_{\text{req}}$ を厳密に逆算。
   - 対角前処理付き適応リスタート FISTA と高精度 Active-Set 法により非負推力コマンド $u_k(\tau) \in [0, 1]$ を最適化し、正規化力・トルク残差 `< 2%` を達成。
   - **真空フライ・バイ・ワイヤ宇宙戦闘機**の標準スラスター配置プリセット（主エンジン `+Y`、重心ゼロモーメント腕の腹部向心 `+Z` RCS、後部ピッチ RCS、両翼端純ロール偶力 RCS、腹鰭ヨー RCS）と7次 $C^3$ 連続スムースステップ `c3_smoothstep` を標準搭載。
2. **宇宙飛行力学・脅威因果回避ドクトリン（[`references/newtonian-spaceflight.md`](./references/newtonian-spaceflight.md)）**
   - すべての主エンジンと RCS ノズルを 6-DoF ソルバーで一元駆動することを義務付け、孤立した手動 RCS キーフレームを禁止；
   - $C^3$ 連続の滑らかなロール軌道と翼端ロール偶力 RCS の 100% 同期、巡航時（角加速度ゼロ）の姿勢制御完全消灯を強制；
   - **脅威因果トリガー回避**：通常時は安定した水平巡航を維持し、実際の飛来弾が直進予測コリドーに侵入した場合のみ非対称3D回避を実行（「空気を避ける」無意味な揺動を排除）。
3. **弾道計算・砲口動的クリッピング・着弾因果律（[`references/ballistics-and-ordnance.md`](./references/ballistics-and-ordnance.md)）**
   - 評価済みハードポイント `matrix_world` からの発射、母機初速の継承、前方攻撃視錐台、全フレームでの速度ベクトル接線整列（カニ歩き防止）；
   - **砲口動的クリッピング**：$s_{\text{tail}} = \max(0, s_{\text{front}} - L_{\text{streak}})$ により、長い曳光弾やマズルフラッシュが自機胴体・エンジン後方へ突き抜ける現象を完全防止；
   - **早発爆発ゼロの因果律**：すべての爆発・閃光・OpenVDB プルーム・装甲破口について `fx_first_frame >= impact_frame` を強制。
4. **レンダリング前ハードゲート物理監査（[`scripts/audit_newton_physics.py`](./scripts/audit_newton_physics.py)）**
   - **Fail-Closed 設計**：閾値違反・空監査（`total_checks_executed == 0`）・スキーマ不一致・`NaN/Inf` 非有限値・チャネル欠落・範囲外推力 `u ∉ [0,1]`・エフェクト時刻矛盾のいずれかがあれば終了コード `1` でレンダリングを遮断し、レポートの `coverage` に実監査項目を明示。
   - スタンドアロン JSON と Blender 5.x ヘッドレス `.blend` 実シーン監査（辺対辺の厳密クリアランス・閉空間内包貫通検知・`BVHTree` 着弾誤差・両面対称性・Zero-G 流体ドメイン実在確認）に対応。
5. **機械力学・航空宇宙物理サニティチェック集（[`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md)）**
   - **任意の参考資料（レンダリング遮断なし）**。高比推力核融合エンジンや人工重力などの自由なSF表現を制限せず、剛体慣性・回転系コリオリ力・非弾性衝突・二面動つりあいと歯車比・軌道力学・真空プルーム・再突入空力加熱・放射熱平衡・定常旋回・空力弾性フラッターの公式を用いて意図しない物理破綻を素早く補正できます。

---

## 1. ハードゲート監査基準一覧（Mandatory Hard Gate）

| 監査項目 | ハード基準（超過時は `FAIL` でレンダリング遮断） |
|---|---|
| 機体 G 荷重・躍度（Jerk） | 通常戦闘機 `≤ 9.0 G`（耐G液槽 `≤ 12.5 G`）、主力艦 `≤ 2.0 G`、Jerk `≤ 120 G/s` |
| スロットル–加速度の因果律 | `throttle > 0.5` かつ逆噴射なし時、真空での持続的逆減速（$a_\parallel < -0.5\text{ m/s}^2$）を禁止 |
| 6-DoF 推力配分・RCS 同期 | 正規化残差 `< 2%`；翼端ロール偶力が $\dot{\omega}_y$ に 100% 追従；腹部向心 RCS 有効腕長 `≤ 0.05 m` |
| 脅威因果トリガー回避 | 回避機動ウィンドウ内に実在する飛来弾が直進コリドー `≤ 20 m` を通過（空振り回避 0 件） |
| 砲口クリッピング・弾道整列 | 発射点誤差 `< 0.15 m`、視錐台 `≤ 20°`、迎角ズレ `< 1.5°`、曳光・火光の機体後方貫通ゼロ |
| 装甲着弾・早発爆発ゼロ | `BVHTree` 表面誤差 `< 0.5 m`、外法線対向、`fx_first_frame >= impact_frame`（早発 0 件） |
| Zero-G 流体・クリアランス対称 | `gravity = buoyancy_density = buoyancy_heat = 0.0`；離艦クリアランス `≥ 0.5 m`；対称封合検証 |

---

## 2. 任意エンジニアリング物理サニティチェック領域（Non-Blocking）

> 詳細は [`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md)（中国語マニュアル＋標準工学公式集）を参照。パラメータ概算や明らかな物理矛盾の発見にのみ使用し、**レンダリングを強制停止しません**。

| 専門分野 | 収録する主要計算手法・公式 | 修正できる典型的な物理破綻 |
|---|---|---|
| **剛体力学・慣性** | $t\text{-}n$ 曲率加速度、回転系コリオリ項 $2\boldsymbol{\omega}\times\mathbf{v}_{\text{rel}}$、ダランベール慣性力、非弾性反発係数 $e<1$、偏心衝突スピン $\omega'=m_bv_bd_\perp/I$、平行軸の定理 $I_P=\bar{I}+md^2$ | 重心直撃なのに戦艦が激しくスピンする、装甲着弾がビリヤード玉のように完全弾性反発する、回転宇宙ステーション内で落体が直線落下する |
| **回転機構・歯車列** | 一面静つりあい $\sum m_i\mathbf{R}_i=0$ 対 二面動つりあい $\sum m_i\mathbf{R}_i z_i=0$、外接歯車速比 $\omega_2/\omega_1=-N_1/N_2$ と複合歯車列 | 片側モジュールが吹き飛んだ遠心ステーションが揺れず安定回転を続ける、大歯車が小歯車より高速回転する、外接歯車が同方向に回る |
| **軌道・推進・再突入・熱制御** | 活力方程式（Vis-Viva）と $r=R+h$、ホーマン／双楕円遷移、軌道面変更 $\Delta V=2V_i\sin(\alpha/2)$、ツィオルコフスキーの公式、真空不足膨張ノズル、弾道再突入最大G $a_{\max}=\frac{V^2\beta\sin\gamma}{2e}$・鈍頭総熱量 $Q=\frac{m}{4}\frac{C_f}{C_D}(V_i^2-V_f^2)$、ステファン＝ボルツマン放射 $Q=\varepsilon\sigma A T^4$ | 真空プルームに大気マッハダイヤモンドを描く、放熱パネルなしで真空瞬間凍結する、低軌道で無造作に $60^\circ$ 急旋回する、針状機首が $7.7\text{ km/s}$ で大気突入し無傷 |
| **大気圏飛行・空力弾性** | 誘導抗力と高G加速失速、定常水平旋回 $n=1/\cos\phi$・$R=V^2/(g\tan\phi)$、慣性乗積 $I_{xz}$ を含む 6-DoF オイラー方程式、短周期／フゴイド／ダッチロール／スパイラルモード、前進翼ねじり発散と曲げねじりフラッター | 大気圏内で翼を水平（$\phi=0^\circ$）のまま高速急旋回する、失速を「低速のみ」と誤認する、超過速度分解時に主翼が単調に上下するだけ |

---

## ディレクトリ構成

```text
hard-scifi-physics-vfx/
├── SKILL.md                                             # エージェントスキル入口および5段階ハードゲート
├── README.md / README.zh-TW.md / README.en.md / README.ja.md  # 4言語ドキュメント（ボタン切替）
├── assets/                                              # ブランドロゴ（logo.svg / logo.png）および SNS プレビュー画像
├── agents/openai.yaml                                   # マルチツール連携メタデータ
├── references/
│   ├── newtonian-spaceflight.md                         # 6-DoF 力学・推力配分・C³ ロール・脅威因果回避
│   ├── ballistics-and-ordnance.md                       # 発射物理・砲口動的クリッピング・着弾因果律
│   ├── zerog-vfx-and-acoustics.md                       # Zero-G OpenVDB・破断慣性・真空音響・AgX 色管理
│   ├── blender-physics-and-rigging-qa.md                # Blender 5.x ベイク・対称封合・BVHTree QA・負フレーム予熱
│   └── engineering-dynamics-and-aerospace-reference.md  # 任意・機械力学＆航空宇宙物理サニティチェック集
└── scripts/
    ├── thruster_solver.py                               # ゼロ依存 6-DoF 剛体ニュートン推力配分ソルバー
    ├── audit_newton_physics.py                          # JSON / Blender .blend 対応ハードゲート物理監査
    └── test_audit_newton_physics.py                     # 正・負27項目のユニットテスト（ヘッドレス Blender＆2段階敵対的回帰テスト含む）
```

---

## クイックスタート＆導入方法

### AI エージェントスキルとして使用
本リポジトリをお使いのツールの `skills/hard-scifi-physics-vfx/` ディレクトリ（例：`~/.codex/skills/`、`~/.claude/skills/`、`~/.gemini/config/skills/` またはプロジェクト内 `.agents/skills/`）へクローンまたはシンボリックリンクするだけで、エージェントが [`SKILL.md`](./SKILL.md) と全リファレンス・スクリプトを自動認識します。

### CLI スタンドアロン実行

```bash
set -euo pipefail

# 1. 全27項目のユニットテストを実行（外部依存ゼロ；Blender 5.x 導入環境では .blend 実機＆敵対的回帰監査も自動実行）
python scripts/test_audit_newton_physics.py -v

# 2. 6-DoF 剛体推力配分コマンドを計算（段階別の独立出力先）
python scripts/thruster_solver.py --input flight_pose.json --json-out 01_thruster_alloc.json

# 3. JSON テレメトリの単体ハードゲート監査（前段階のレポートを上書きしない独立パス）
python scripts/audit_newton_physics.py --input physics_telemetry.json --json-out 02_telemetry_audit.json

# 4. Blender ヘッドレス .blend シーン実機監査（独立パス；--blender-exe にローカルの Blender を指定）
python scripts/audit_newton_physics.py \
  --blend shot.blend \
  --config scene_audit_config.json \
  --blender-exe "/path/to/blender" \
  --json-out 03_scene_audit.json
```
