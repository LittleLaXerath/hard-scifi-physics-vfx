<div align="center">

<img src="./assets/logo.svg" alt="hard-scifi-physics-vfx logo" width="148" />

# hard-scifi-physics-vfx

**硬科幻牛頓空天動力學 · 6-DoF 推力分配計算器 · 算圖前硬攔截物理稽核 · 工程空天物理糾錯參考**

<p>
  <a href="./README.md"><img src="https://img.shields.io/badge/%E8%AF%AD%E8%A8%80-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-374151?style=for-the-badge" alt="简体中文"></a>
  <a href="./README.zh-TW.md"><img src="https://img.shields.io/badge/%E8%AA%9E%E8%A8%80-%E7%B9%81%E9%AB%94%E4%B8%AD%E6%96%87-2563eb?style=for-the-badge" alt="繁體中文"></a>
  <a href="./README.en.md"><img src="https://img.shields.io/badge/Language-English-374151?style=for-the-badge" alt="English"></a>
  <a href="./README.ja.md"><img src="https://img.shields.io/badge/%E8%A8%80%E8%AA%9E-%E6%97%A5%E6%9C%AC%E8%AA%9E-374151?style=for-the-badge" alt="日本語"></a>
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

## 簡介

`hard-scifi-physics-vfx` 是一套專為 **AI Agent（Codex / Claude Code / Antigravity / Copilot 等）與 Blender 5.x 硬科幻影視製作** 打造的共用物理技能包與零相依 Python 工具鏈。

它將硬科幻太空空戰實戰中反覆踩坑的物理與視覺特效規律，沉澱為**可重複使用的 6-DoF 剛體推力分配計算器、工程規範手冊、算圖前自動阻斷的程式化硬攔截稽核腳本，以及一套可選的工程動力學與空天物理常識糾錯手冊**——既能強制守住基礎牛頓因果底線（杜絕「高油門真空倒減速」「手寫 RCS 失步」「無威脅閃空氣」「曳光倒穿機身」「未命中搶先爆炸」「太空爆炸冒出地球蘑菇雲」），又能在不束縛合理科幻設定的前提下，隨時糾偏軌道、再入、熱控、旋轉機構與大氣飛行中意外引入的荒謬物理錯誤。

---

## 核心能力與可選參考

1. **6-DoF 剛體牛頓推力分配計算器（[`scripts/thruster_solver.py`](./scripts/thruster_solver.py)）**
   - 零外部相依（純 Python 3 標準函式庫），支援等距與非均勻慢動作時間戳 $\tau(f)$。
   - 輸入位置序列 $\mathbf{p}(\tau)$、單位四元數姿態 $\mathbf{q}(\tau)$、質量 $m$、慣量張量 $\mathbf{I}$ 與實體噴口清單，精確反解機體座標系線加速度 $\mathbf{a}_b = \mathbf{q}^{-1}\ddot{\mathbf{p}}$、角速度 $\boldsymbol{\omega}_b$、角加速度 $\dot{\boldsymbol{\omega}}_b$ 及需求力與力矩 $\mathbf{F}_{\text{req}}, \boldsymbol{\tau}_{\text{req}}$。
   - 採用對角預條件自適應重啟 FISTA 搭配精確有效集（Active-Set）求解非負推力指令 $u_k(\tau) \in [0, 1]$，歸一化力／力矩殘差 `< 2%`。
   - 內建**純真空模擬大氣操控（Fly-by-Wire Space Fighter）**標準噴口預設（主引擎 `+Y`、質心零力臂腹部向心 `+Z` RCS、尾部俯仰 RCS、左右翼尖橫滾力偶、腹鰭偏航 RCS）及七次 $C^3$ 平滑函式 `c3_smoothstep`。
2. **空天動力學與因果規避規範（[`references/newtonian-spaceflight.md`](./references/newtonian-spaceflight.md)）**
   - 強制以 6-DoF 計算器統一驅動全部主引擎與 RCS 噴口，嚴禁手寫孤立 RCS 開關曲線；
   - $C^3$ 連續絲滑橫滾約束，翼尖橫滾力偶 100% 跟隨橫滾角加速度，平飛零角加速度時完全熄滅；
   - **威脅因果觸發規避**：預設平穩平飛，僅在真實近距來襲彈藥穿越直飛預判走廊時觸發非對稱閃避，嚴禁「閃空氣」。
3. **武器彈道、砲口動態裁剪與零提前爆炸（[`references/ballistics-and-ordnance.md`](./references/ballistics-and-ordnance.md)）**
   - 掛點即時 `matrix_world` 發射、初速繼承、前向攻擊視錐、全影格速度切向對齊（零蟹行）；
   - **砲口動態裁剪零後穿紅線**：$s_{\text{tail}} = \max(0, s_{\text{front}} - L_{\text{streak}})$，嚴禁曳光與槍口火光倒穿機身或引擎後方；
   - **全片零提前爆炸因果律**：所有爆炸火球、閃光、OpenVDB 煙羽與裝甲破口皆須滿足 `fx_first_frame >= impact_frame`，嚴禁未命中搶跑起爆與幽靈火花。
4. **算圖前硬攔截物理稽核（[`scripts/audit_newton_physics.py`](./scripts/audit_newton_physics.py)）**
   - **Fail-Closed 門禁**：任一硬紅線未通過、輸入格式錯誤、空稽核（`total_checks_executed == 0`）、非有限數（`NaN/Inf`）、通道缺失、推力指令越界 `[0,1]` 或特效時序衝突，均回傳非零退出碼 `1` 阻斷算圖，並於報告 `coverage` 欄位詳列覆蓋範圍。
   - 支援獨立遙測 JSON 與 Blender 5.x 背景 `.blend` 實景（精確邊對邊淨空、封閉體完全包含穿模、`BVHTree` 命中、雙向對稱封合、Zero-G 流體域）雙模式。
5. **工程動力學與空天物理可選糾錯參考（[`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md)）**
   - **非強制硬門禁**，不限制高比衝核融合引擎或人工重力等合理科幻設定；彙整剛體慣量、旋轉系科氏力、非彈性碰撞、雙面動平衡與齒輪比、軌道力學、火箭羽流、再入加熱、真空輻射散熱、大氣協調盤旋與氣動彈性顫振公式，用於快速發現並修正無意引入的荒謬物理穿幫。

---

## 一、硬性稽核紅線速查（Mandatory Hard Gate）

| 稽核項目 | 硬性紅線（超限即 `FAIL` 阻斷算圖） |
|---|---|
| 戰機 / 主力艦過載與加加速度（Jerk） | 常規戰機 `≤ 9.0 G`（液態抗荷 `≤ 12.5 G`）、主力艦 `≤ 2.0 G`、Jerk `≤ 120 G/s` |
| 油門–加速度因果 | `throttle > 0.5` 且無反推時，禁止真空持續倒減速（$a_\parallel < -0.5\text{ m/s}^2$） |
| 6-DoF 推力分配與 RCS 同步 | 歸一化殘差 `< 2%`；翼尖橫滾力偶 100% 跟隨 $\dot{\omega}_y$；腹部向心 RCS 有效力臂 `≤ 0.05 m` |
| 威脅因果觸發規避 | 規避機動區間內必有真實來襲彈穿越直飛預判走廊 `≤ 20 m`（0 次閃空氣） |
| 砲口裁剪與彈道對齊 | 掛點誤差 `< 0.15 m`、視錐 `≤ 20°`、蟹行 `< 1.5°`、曳光／火光零倒穿機身 |
| 迎彈面命中與零提前爆炸 | `BVHTree` 表面誤差 `< 0.5 m`、外法線迎彈、`fx_first_frame >= impact_frame`（0 搶跑） |
| Zero-G 流體與淨空對稱 | `gravity = buoyancy_density = buoyancy_heat = 0.0`；離艙淨空 `≥ 0.5 m`；對稱封合達標 |

---

## 二、可選工程物理糾錯涵蓋範圍（Optional Sanity-Check，非強制）

> 詳見 [`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md)，僅用於按需參數估算與排查明顯違背物理常識的畫面／腳本錯誤，**不作為算圖阻斷項目**。

| 工程專題 | 收錄核心計算方法與公式 | 典型可糾正的荒謬錯誤 |
|---|---|---|
| **剛體動力學與慣量** | $t\text{-}n$ 曲率加速度、旋轉系科氏力項 $2\boldsymbol{\omega}\times\mathbf{v}_{\text{rel}}$、d'Alembert 慣性力、非彈性碰撞恢復係數 $e<1$、偏心致旋 $\omega'=m_bv_bd_\perp/I$、平行軸定理 $I_P=\bar{I}+md^2$ | 砲彈正中質心卻讓戰艦瘋狂打轉、巨觀裝甲撞擊按 100% 彈性動能守恆反彈、旋轉太空站內拋出物沿直線不偏轉、隨意亂填慣量張量或重複計算剛體動能 |
| **旋轉機構與齒輪** | 單面靜平衡 $\sum m_i\mathbf{R}_i=0$ vs 雙面動平衡 $\sum m_i\mathbf{R}_i z_i=0$、外嚙合齒輪速比 $\omega_2/\omega_1=-N_1/N_2$ 與複式輪系轉向 | 離心太空站炸掉一側模組仍原地穩轉不章動、機械砲塔／關節大齒輪轉得比小齒輪快或外嚙合齒輪同向旋轉 |
| **軌道、推進、再入與真空熱控** | Vis-Viva 活力公式與 $r=R+h$、霍曼／雙橢圓門檻、傾角機動 $\Delta V=2V_i\sin(\alpha/2)$、齊奧爾科夫斯基火箭方程式、拉瓦爾噴管真空欠膨脹、彈道再入過載 $a_{\max}=\frac{V^2\beta\sin\gamma}{2e}$ 與鈍體總熱載 $Q=\frac{m}{4}\frac{C_f}{C_D}(V_i^2-V_f^2)$、真空輻射平衡 $Q=\varepsilon\sigma A T^4$ | 真空尾焰畫出緊縮大氣馬赫環、太空戰艦「暴露真空瞬間結冰」卻無散熱翼、近地高速瞬間硬拐 $60^\circ$ 軌道面、尖頭戰機以 $7.7\text{ km/s}$ 垂直扎進大氣毫髮無傷 |
| **大氣飛行與氣動彈性** | 誘導阻力與高速加速失速、協調盤旋 $n=1/\cos\phi$ 與 $R=V^2/(g\tan\phi)$、含慣性積 $I_{xz}$ 的完整 6-DoF 歐拉方程式、短週期／Phugoid／荷蘭滾／螺旋模態、前掠翼扭轉發散與彎扭顫振 | 大氣戰機平著機翼（$\phi=0^\circ$）高速畫小圓急拐彎、大氣中只把失速當作「飛得太慢」、高速俯衝解體時機翼只做呆板上下慢扇 |

---

## 目錄結構

```text
hard-scifi-physics-vfx/
├── SKILL.md                                             # Agent 技能入口與五步強制門禁
├── README.md / README.zh-TW.md / README.en.md / README.ja.md  # 四語說明文件（按鈕切換）
├── assets/                                              # 品牌 Logo（logo.svg / logo.png）與 GitHub 社交預覽圖
├── agents/openai.yaml                                   # 跨工具介面設定
├── references/
│   ├── newtonian-spaceflight.md                         # 6-DoF 動力學、推力分配、C³ 橫滾與威脅規避
│   ├── ballistics-and-ordnance.md                       # 武器彈道、砲口裁剪與零提前爆炸因果律
│   ├── zerog-vfx-and-acoustics.md                       # Zero-G OpenVDB、結構斷裂、真空聲學、AgX 防偏色
│   ├── blender-physics-and-rigging-qa.md                # Blender 5.x 烘焙、對稱封合、BVHTree 零穿模與負影格預熱
│   └── engineering-dynamics-and-aerospace-reference.md  # 可選工程動力學與空天物理糾錯手冊（非強制）
└── scripts/
    ├── thruster_solver.py                               # 零相依 6-DoF 剛體牛頓推力分配求解器
    ├── audit_newton_physics.py                          # 獨立 JSON / Blender .blend 硬攔截稽核腳本
    └── test_audit_newton_physics.py                     # 27 項正／反單元測試（含 Blender 背景實景與兩輪對抗回歸測試）
```

---

## 快速開始與 Agent 接入

### 作為 AI Agent Skill 使用
將本倉庫複製或建立符號連結至對應工具的 `skills/hard-scifi-physics-vfx/` 目錄（如 `~/.codex/skills/`、`~/.claude/skills/`、`~/.gemini/config/skills/` 或專案 `.agents/skills/`），Agent 即可自動載入 [`SKILL.md`](./SKILL.md) 並呼叫全部參考手冊與腳本。

### 命令列獨立執行

```bash
set -euo pipefail

# 1. 執行全部 27 項單元測試（零外部相依；若本機安裝 Blender 5.x 會自動加測 .blend 實景與對抗回歸稽核）
python scripts/test_audit_newton_physics.py -v

# 2. 求解 6-DoF 剛體推力分配指令（獨立輸出路徑）
python scripts/thruster_solver.py --input flight_pose.json --json-out 01_thruster_alloc.json

# 3. 獨立 JSON 遙測硬攔截稽核（獨立報告路徑，嚴禁覆蓋前序階段報告）
python scripts/audit_newton_physics.py --input physics_telemetry.json --json-out 02_telemetry_audit.json

# 4. Blender 背景 .blend 場景實景稽核（獨立報告路徑；以 --blender-exe 指定本機 Blender 路徑）
python scripts/audit_newton_physics.py \
  --blend shot.blend \
  --config scene_audit_config.json \
  --blender-exe "/path/to/blender" \
  --json-out 03_scene_audit.json
```
