<div align="center">

<img src="./assets/logo.svg" alt="hard-scifi-physics-vfx logo" width="148" />

# hard-scifi-physics-vfx

**硬科幻牛顿空天动力学 · 6-DoF 推力分配计算器 · 渲染前硬拦截物理审计 · 工程空天物理纠错参考**

<p>
  <a href="./README.md"><img src="https://img.shields.io/badge/%E8%AF%AD%E8%A8%80-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-2563eb?style=for-the-badge" alt="简体中文"></a>
  <a href="./README.zh-TW.md"><img src="https://img.shields.io/badge/%E8%AA%9E%E8%A8%80-%E7%B9%81%E9%AB%94%E4%B8%AD%E6%96%87-374151?style=for-the-badge" alt="繁體中文"></a>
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

## 简介

`hard-scifi-physics-vfx` 是一套面向 **AI Agent（Codex / Claude Code / Antigravity / Copilot 等）与 Blender 5.x 硬科幻影视制作** 的共享物理技能包与零依赖 Python 工具链。

它将硬科幻太空空战实战中反复踩坑的物理与视效规律沉淀为**可复用的 6-DoF 刚体推力分配计算器、工程规范手册、渲染前自动阻断的程序化硬拦截审计脚本，以及一套可选的工程动力学与空天物理常识纠错手册**——既能强制守住基础牛顿因果底线（杜绝“高油门真空倒减速”“手写 RCS 失步”“无威胁躲空气”“曳光后穿机身”“未命中抢跑爆炸”“太空爆炸冒地球蘑菇云”），又能在不束缚合理科幻设定的前提下，随时纠偏轨道、再入、热控、旋转机构与大气飞行中的荒谬物理错误。

---

## 核心能力与可选参考

1. **6-DoF 刚体牛顿推力分配计算器（[`scripts/thruster_solver.py`](./scripts/thruster_solver.py)）**
   - 零外部依赖（纯 Python 3 标准库），支持均匀及非均匀慢镜时间戳 $\tau(f)$。
   - 输入位置序列 $\mathbf{p}(\tau)$、单位四元数 $\mathbf{q}(\tau)$、质量 $m$、惯量张量 $\mathbf{I}$ 与实体喷口清单，精确反解机体系线加速度 $\mathbf{a}_b = \mathbf{q}^{-1}\ddot{\mathbf{p}}$、角速度 $\boldsymbol{\omega}_b$、角加速度 $\dot{\boldsymbol{\omega}}_b$ 及需求力/力矩 $\mathbf{F}_{\text{req}}, \boldsymbol{\tau}_{\text{req}}$。
   - 采用对角预条件自适应重启 FISTA + 精确有效集（Active-Set）求解非负推力指令 $u_k(\tau) \in [0, 1]$，归一化力/力矩残差 `< 2%`。
   - 内置**纯真空模拟大气操控（Fly-by-Wire Space Fighter）**标准喷口预设（主引擎 `+Y`、质心零力臂腹部向心 `+Z` RCS、尾部俯仰 RCS、左右翼尖横滚力偶、腹鳍偏航 RCS）及七次 $C^3$ 平滑函数 `c3_smoothstep`。
2. **空天动力学与因果规避规范（[`references/newtonian-spaceflight.md`](./references/newtonian-spaceflight.md)）**
   - 强制用 6-DoF 计算器统一驱动全部主引擎与 RCS 喷口，严禁手写孤立 RCS 曲线；
   - $C^3$ 连续丝滑横滚约束，翼尖横滚力偶 100% 跟随横滚角加速度，平飞零角加速度时全熄灭；
   - **威胁因果触发规避**：默认平稳平飞，仅在真实近距来袭弹进入直飞走廊时触发非对称闪避，严禁“躲空气”。
3. **武器弹道、炮口动态裁剪与零提前爆炸（[`references/ballistics-and-ordnance.md`](./references/ballistics-and-ordnance.md)）**
   - 挂点实时 `matrix_world` 发射、初速继承、前向攻击视锥、全帧速度切向对齐（零蟹行）；
   - **炮口动态裁剪零后穿红线**：$s_{\text{tail}} = \max(0, s_{\text{front}} - L_{\text{streak}})$，严禁曳光与枪口火光后穿机身或引擎；
   - **全片零提前爆炸因果律**：所有爆炸火球、闪光、VDB、破口必须满足 `fx_first_frame >= impact_frame`，严禁未命中抢跑起爆与幽灵火花。
4. **渲染前硬拦截物理审计（[`scripts/audit_newton_physics.py`](./scripts/audit_newton_physics.py)）**
   - **Fail-Closed 门禁**：任一硬红线不通过、输入结构错误、空审计（`total_checks_executed == 0`）、非有限数（`NaN/Inf`）、通道缺失、推力指令越界 `[0,1]` 或特效时序冲突，均直接返回非零退出码 `1` 阻断渲染，并在报告 `coverage` 字段明示已覆盖审计域。
   - 支持独立遥测 JSON 与 Blender 5.x 后台 `.blend` 实景（精确边对边净空、封闭体完全包含穿模、`BVHTree` 命中、双向对称封合、Zero-G 流体域）双模式。
5. **工程动力学与空天物理可选纠错参考（[`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md)）**
   - **非强制硬门禁**，不限制高比冲聚变引擎或人工重力等合理科幻设定；集中汇总刚体惯量、旋转系科里奥利力、非弹性碰撞、双面动平衡与齿轮比、轨道力学、火箭羽流、再入加热、真空辐射散热、大气协调盘旋与气动弹性颤振公式，用于快速发现并纠正无意引入的荒谬物理错误。

---

## 一、硬性审计红线速查（Mandatory Hard Gate）

| 审计项 | 硬性红线（超限即 `FAIL` 阻断渲染） |
|---|---|
| 战机 / 主力舰过载与 Jerk | 常规战机 `≤ 9.0 G`（液态抗荷 `≤ 12.5 G`）、主力舰 `≤ 2.0 G`、Jerk `≤ 120 G/s` |
| 油门–加速度因果 | `throttle > 0.5` 且无反推时，禁止真空持续倒减速（$a_\parallel < -0.5\text{ m/s}^2$） |
| 6-DoF 推力分配与 RCS 同步 | 归一化残差 `< 2%`；翼尖横滚力偶 100% 跟随 $\dot{\omega}_y$；腹部向心 RCS 有效力臂 `≤ 0.05 m` |
| 威胁因果触发规避 | 规避机动窗口内必有真实来袭弹穿越直飞预判走廊 `≤ 20 m`（0 次躲空气） |
| 炮口裁剪与弹道对齐 | 挂点误差 `< 0.15 m`、视锥 `≤ 20°`、蟹行 `< 1.5°`、曳光/火光零后穿机身 |
| 迎弹面命中与零提前爆炸 | `BVHTree` 表面误差 `< 0.5 m`、外法线迎弹、`fx_first_frame >= impact_frame`（0 抢跑） |
| Zero-G 流体与净空对称 | `gravity = buoyancy_density = buoyancy_heat = 0.0`；离舱净空 `≥ 0.5 m`；对称封合达标 |

---

## 二、可选工程物理纠错覆盖域（Optional Sanity-Check，非强制）

> 详见 [`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md)，仅用于按需参数估算与排查明显违背物理常识的画面/脚本错误，**不作为渲染阻断项**。

| 工程专题 | 收录核心计算方法与公式 | 典型可纠正的荒谬错误 |
|---|---|---|
| **刚体动力学与惯量** | $t\text{-}n$ 曲率加速度、旋转系科里奥利项 $2\boldsymbol{\omega}\times\mathbf{v}_{\text{rel}}$、d'Alembert 惯性力、非弹性碰撞恢复系数 $e<1$、偏心致旋 $\omega'=m_bv_bd_\perp/I$、平行轴定理 $I_P=\bar{I}+md^2$ | 弹丸正中质心却让战舰疯狂打转、宏观装甲撞击按弹性动能 100% 守恒、旋转空间站内抛出物沿直线不偏转、乱填惯量张量或双算刚体动能 |
| **旋转机构与齿轮** | 单面静平衡 $\sum m_i\mathbf{R}_i=0$ vs 双面动平衡 $\sum m_i\mathbf{R}_i z_i=0$、外啮合齿轮速比 $\omega_2/\omega_1=-N_1/N_2$ 与复式轮系转向 | 离心空间站被炸掉一侧模块仍原地稳转不章动、机械炮塔/关节大齿轮转得比小齿轮快或外啮合齿轮同向旋转 |
| **轨道、推进、再入与真空热控** | Vis-Viva 活力公式与 $r=R+h$、霍曼/双椭圆阈值、倾角机动 $\Delta V=2V_i\sin(\alpha/2)$、齐奥尔科夫斯基火箭方程、拉瓦尔喷管真空欠膨胀、弹道再入过载 $a_{\max}=\frac{V^2\beta\sin\gamma}{2e}$ 与钝头总热载 $Q\propto C_f/C_D$、真空辐射平衡 $Q=\varepsilon\sigma A T^4$ | 真空尾焰画出紧缩大气马赫环、太空战舰“暴露真空瞬间结冰”却无散热翼、近地高速瞬间硬拐 $60^\circ$ 轨道面、尖头战机 $7.7\text{ km/s}$ 垂直扎进大气毫发无损 |
| **大气飞行与气动弹性** | 诱导阻力与高速加速失速、协调盘旋 $n=1/\cos\phi$ 与 $R=V^2/(g\tan\phi)$、含惯性积 $I_{xz}$ 的完整 6-DoF 欧拉方程、短周期/Phugoid/荷兰滚/螺旋模态、前掠翼扭转发散与弯扭颤振 | 大气战机平着机翼（$\phi=0^\circ$）高速画小圆急拐弯、大气中仅把失速当成“飞得慢”、高速俯冲解体时机翼只做呆板上下慢扇 |

---

## 目录结构

```text
hard-scifi-physics-vfx/
├── SKILL.md                                             # Agent 技能入口与五步强制门禁
├── README.md / README.zh-TW.md / README.en.md / README.ja.md  # 四语说明（简/繁/英/日按钮切换）
├── assets/                                              # 品牌 Logo（logo.svg / logo.png）与 GitHub 社交预览图
├── agents/openai.yaml                                   # 跨工具接口配置
├── references/
│   ├── newtonian-spaceflight.md                         # 6-DoF 动力学、推力分配、C³ 横滚与威胁规避
│   ├── ballistics-and-ordnance.md                       # 武器弹道、炮口裁剪与零提前爆炸因果律
│   ├── zerog-vfx-and-acoustics.md                       # Zero-G OpenVDB、结构断裂、真空声学、AgX 防偏色
│   ├── blender-physics-and-rigging-qa.md                # Blender 5.x 烘焙、对称封合、BVHTree 零穿模与负帧预热
│   └── engineering-dynamics-and-aerospace-reference.md  # 可选工程动力学与空天物理纠错手册（非强制）
└── scripts/
    ├── thruster_solver.py                               # 零依赖 6-DoF 刚体牛顿推力分配求解器
    ├── audit_newton_physics.py                          # 独立 JSON / Blender .blend 硬拦截审计脚本
    └── test_audit_newton_physics.py                     # 27 项正/反单元测试（含 Blender 后台实景与两轮对抗回归测试）
```

---

## 快速开始与 Agent 接入

### 作为 AI Agent Skill 使用
将本仓库克隆或软链接到对应工具的 `skills/hard-scifi-physics-vfx/` 目录（如 `~/.codex/skills/`、`~/.claude/skills/`、`~/.gemini/config/skills/` 或项目 `.agents/skills/`），Agent 即可自动读取 [`SKILL.md`](./SKILL.md) 并调用全部参考手册与脚本。

### 命令行独立运行

```bash
set -euo pipefail

# 1. 运行全部 27 项单元测试（零外部依赖；若本机安装 Blender 5.x 会自动加测 .blend 实景与对抗回归审计）
python scripts/test_audit_newton_physics.py -v

# 2. 求解 6-DoF 刚体推力分配指令（独立输出路径）
python scripts/thruster_solver.py --input flight_pose.json --json-out 01_thruster_alloc.json

# 3. 独立 JSON 遥测硬拦截审计（独立报告路径，严禁覆盖其他阶段报告）
python scripts/audit_newton_physics.py --input physics_telemetry.json --json-out 02_telemetry_audit.json

# 4. Blender 后台 .blend 场景实景审计（独立报告路径；通过 --blender-exe 指定本机 Blender 路径）
python scripts/audit_newton_physics.py \
  --blend shot.blend \
  --config scene_audit_config.json \
  --blender-exe "/path/to/blender" \
  --json-out 03_scene_audit.json
```
