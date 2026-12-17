<div align="center">

# hard-scifi-physics-vfx

**硬科幻牛顿空天动力学 · 6-DoF 推力分配计算器 · 武器弹道与渲染前硬拦截物理审计技能**

<p>
  <a href="./README.md"><img src="https://img.shields.io/badge/%E8%AF%AD%E8%A8%80-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-2563eb?style=for-the-badge" alt="简体中文"></a>
  <a href="./README.en.md"><img src="https://img.shields.io/badge/Language-English-374151?style=for-the-badge" alt="English"></a>
</p>

<p>
  <img src="https://img.shields.io/badge/Python-3.10%2B%20Zero%20Deps-059669?style=flat-square" alt="Python Zero Dependencies">
  <img src="https://img.shields.io/badge/Blender-5.x%20Compatible-ea580c?style=flat-square" alt="Blender 5.x">
  <img src="https://img.shields.io/badge/Physics%20Gate-Hard%20Blocking-dc2626?style=flat-square" alt="Hard Blocking Gate">
  <img src="https://img.shields.io/badge/Unit%20Tests-18%20Passed-16a34a?style=flat-square" alt="18 Unit Tests Passed">
</p>

</div>

---

## 简介

`hard-scifi-physics-vfx` 是一套面向 **AI Agent（Codex / Claude Code / Antigravity / Copilot 等）与 Blender 5.x 硬科幻影视制作** 的共享物理技能包与零依赖 Python 工具链。

它将硬科幻太空空战实战中反复踩坑的物理与视效规律沉淀为**可复用的 6-DoF 刚体推力分配计算器、工程规范手册、以及渲染前自动阻断的程序化硬拦截审计脚本**——彻底杜绝“高油门真空倒减速”“手写 RCS 与滚转不同步”“无威胁空域躲空气”“长条曳光后穿机身”“弹头未触面提前爆炸”“太空爆炸冒地球蘑菇云”等常见穿帮。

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
   - 任一硬红线不通过直接返回非零退出码 `1` 阻断渲染；支持独立遥测 JSON 与 Blender 5.x 后台 `.blend` 实景（`BVHTree` 命中/穿模/对称封合/Zero-G 流体域）双模式。
5. **工程动力学与空天物理可选纠错参考（[`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md)）**
   - **非强制硬门禁**，不限制合理科幻设定；集中收录刚体惯量与偏心致旋、旋转系科里奥利力、非弹性碰撞、双面动平衡与齿轮比、轨道力学与火箭方程、真空欠膨胀羽流、大气再入过载/钝头加热、真空 $T^4$ 辐射散热、大气协调盘旋与气动弹性颤振等经典公式及「常见荒谬物理错误速查表」，用于按需核验与纠正穿帮。

## 硬性审计红线速查

| 审计项 | 硬性红线（超限即 `FAIL` 阻断渲染） |
|---|---|
| 战机 / 主力舰过载与 Jerk | 常规战机 `≤ 9.0 G`（液态抗荷 `≤ 12.5 G`）、主力舰 `≤ 2.0 G`、Jerk `≤ 120 G/s` |
| 油门–加速度因果 | `throttle > 0.5` 且无反推时，禁止真空持续倒减速（$a_\parallel < -0.5\text{ m/s}^2$） |
| 6-DoF 推力分配与 RCS 同步 | 归一化残差 `< 2%`；翼尖横滚力偶 100% 跟随 $\dot{\omega}_y$；腹部向心 RCS 有效力臂 `≤ 0.05 m` |
| 威胁因果触发规避 | 规避机动窗口内必有真实来袭弹穿越直飞预判走廊 `≤ 20 m`（0 次躲空气） |
| 炮口裁剪与弹道对齐 | 挂点误差 `< 0.15 m`、视锥 `≤ 20°`、蟹行 `< 1.5°`、曳光/火光零后穿机身 |
| 迎弹面命中与零提前爆炸 | `BVHTree` 表面误差 `< 0.5 m`、外法线迎弹、`fx_first_frame >= impact_frame`（0 抢跑） |
| Zero-G 流体与净空对称 | `gravity = buoyancy_density = buoyancy_heat = 0.0`；离舱净空 `≥ 0.5 m`；对称封合达标 |

## 目录结构

```text
hard-scifi-physics-vfx/
├── SKILL.md                                   # Agent 技能入口与五步强制门禁
├── README.md / README.en.md                   # 中英双语说明
├── agents/openai.yaml                         # 跨工具接口配置
├── references/
│   ├── newtonian-spaceflight.md               # 6-DoF 动力学、推力分配、C³ 横滚与威胁规避
│   ├── ballistics-and-ordnance.md             # 武器弹道、炮口裁剪与零提前爆炸因果律
│   ├── zerog-vfx-and-acoustics.md             # Zero-G OpenVDB、结构断裂、真空声学、AgX 防偏色
│   ├── blender-physics-and-rigging-qa.md      # Blender 5.x 烘焙、对称封合、BVHTree 零穿模与负帧预热
│   └── engineering-dynamics-and-aerospace-reference.md  # 可选工程动力学与空天物理纠错手册（非强制）
└── scripts/
    ├── thruster_solver.py                     # 零依赖 6-DoF 刚体牛顿推力分配求解器
    ├── audit_newton_physics.py                # 独立 JSON / Blender .blend 硬拦截审计脚本
    └── test_audit_newton_physics.py           # 18 项正/反单元测试（含 Blender 后台实景测试）
```

## 快速开始

```bash
# 1. 运行全部 18 项单元测试（零外部依赖；若本机安装 Blender 5.x 会自动加测 .blend 实景审计）
python scripts/test_audit_newton_physics.py

# 2. 求解 6-DoF 刚体推力分配指令
python scripts/thruster_solver.py --input flight_pose.json --json-out thruster_alloc.json

# 3. 独立 JSON 遥测硬拦截审计
python scripts/audit_newton_physics.py --input physics_telemetry.json --json-out physics_audit_report.json

# 4. Blender 后台 .blend 场景实景审计（通过 --blender-exe 指定本机 Blender 可执行路径）
python scripts/audit_newton_physics.py \
  --blend shot.blend \
  --config scene_audit_config.json \
  --blender-exe "/path/to/blender" \
  --json-out physics_audit_report.json
```
