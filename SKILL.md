---
name: hard-scifi-physics-vfx
description: >-
  硬科幻牛顿空天动力学、6-DoF 推力分配求解、武器挂点弹道、零重力爆破/刚体断裂、真空声学、AgX 防偏色与对称防穿模程序化质检技能（主本位于 D:\SKILLS\hard-scifi-physics-vfx）。
  当制作写实太空战机缠斗、星舰轨道炮战、导弹/机炮/激光弹道、Zero-G OpenVDB 爆炸与舰体解体，或在 Blender 5.3 渲染前生成 6-DoF 推力指令与执行硬拦截物理审计时使用；与 cinematic-sci-fi 配合执行。
---

# 硬科幻物理与影视特效 (`hard-scifi-physics-vfx`)

共享主本位于 `D:\SKILLS\hard-scifi-physics-vfx`。本机 Blender 5.3 位于 `D:\Blender Workbench\Blender\blender.exe`。

## 与 `cinematic-sci-fi` 的分工配合

| 技能 | 核心职责 | 协作顺序 |
|---|---|---|
| `cinematic-sci-fi` | 原型三视图核对、舰型比例与剪影、资产母版与实例组织、机位语言、构图、太空布光、Three.js 预演 | 1. 定原型轮廓与机位布光 → 3. 审定构图后做 EEVEE / Cycles 出片 |
| `hard-scifi-physics-vfx` | 6-DoF 空天轨迹与 `thruster_solver.py` 推力分配、$C^3$ 横滚与威胁因果规避、冷气 RCS 姿态、挂点实时发射与炮口裁剪、五级火力与零提前爆炸、Zero-G VDB 与断裂、真空声学、对称封合与硬拦截物理审计 | 2. 注入物理动力学与推力求解 → 运行 `audit_newton_physics.py` 全项 `PASS` 后解锁渲染 |

## 核心脚本与参考文献（按需打开）

- **通用工具 `scripts/thruster_solver.py`**：零依赖 6-DoF 刚体牛顿推力分配计算器（输入 $\mathbf{p}(\tau)$、$\mathbf{q}(\tau)$、$m$、$\mathbf{I}$ 与物理喷口清单，精确反解 $\mathbf{F}_{\text{req}}, \boldsymbol{\tau}_{\text{req}}$ 并求解 $u_k(\tau) \in [0, 1]$，内置 `fly_by_wire_fighter_preset` 纯真空模拟大气操控预设与 `c3_smoothstep`）。
- [空天牛顿飞行与推进因果律](references/newtonian-spaceflight.md)：零阻力方程、$a_\parallel$–油门因果耦合、$C^2$ 光滑包线与分级过载、**强制 6-DoF 推力分配计算器驱动**、**$C^3$ 连续横滚**、**纯真空模拟大气操控**、**威胁因果触发规避（禁躲空气）**与轨道尺度。
- [武器弹道、挂点发射与火力分级](references/ballistics-and-ordnance.md)：挂点实时 `matrix_world`、**炮口动态裁剪零后穿红线**、初速继承、前向攻击视锥、全帧速度切向对齐、`BVHTree` 迎弹面命中、**全片零提前爆炸因果律**与五级火力视觉规范。
- [零重力爆破、结构断裂、光学与声学](references/zerog-vfx-and-acoustics.md)：Zero-G OpenVDB（零重力零浮力）、非均匀剪切断裂与恒速自旋残骸、真空传导声学、AgX 阵营防偏色。
- [Blender 5.3 物理烘焙、对称封合与防穿模 QA](references/blender-physics-and-rigging-qa.md)：确定性缓存、不对称解包舱门镜像封合、炮塔/挂架 `BVHTree` 零穿模、开场负帧预热。
- [工程动力学与空天物理参考手册（可选纠错工具箱）](references/engineering-dynamics-and-aerospace-reference.md)：**非强制硬门禁**；汇总刚体惯量与平行轴估算、旋转系科里奥利力、非弹性碰撞恢复系数、双面动平衡与齿轮速比、二体轨道与变倾角 $\Delta V$、拉瓦尔喷管真空羽流、弹道再入过载与钝头气动加热、真空 $T^4$ 辐射热平衡、大气协调盘旋与 6-DoF 惯性耦合及气动弹性颤振公式，用于快速排查和纠正无意引入的荒谬物理错误。

## 强制物理门禁检查流（Hard Physics Gate）

在任何 EEVEE 参考版或 Cycles 终渲启动前，必须按顺序通过以下五道门禁；任一硬性审计失败（非零退出码）必须阻断渲染并返修源码：

1. **资产对称与零穿模预检**：检查解包模型不对称开口是否已按闭合对侧镜像封合；用 `BVHTree` 验证炮塔、翼下挂架、起落架与舰壳之间零穿模、最小飞行净空达标（离舱 `≥ 0.5 m`，高速近掠大舰体 `≥ 15 m`）。
2. **开场预热与时间轴完备性**：开场第 1 帧（`F0001`）通过负帧预热实现“激战已打响”，空中已有双方在途弹体与先期战损爆点/焦痕；全序列音频/重拍卡点 `0` 帧误差。
3. **航迹、6-DoF 推力分配与威胁因果建表**：验证全载具轨迹 $C^2$ 连续、横滚角 $C^3$ 平滑、分级过载未越限、无“高油门真空倒减速”；**强制调用 `thruster_solver.py` 统一驱动全部主引擎与 RCS 喷口**（残差 `< 2%`、横滚角加速度与翼尖 RCS 100% 同步、腹部向心 RCS 零寄生力矩）；接近段无威胁平稳平飞，规避机动窗口必有真实近距来袭威胁（禁躲空气）。
4. **弹道与爆炸全链路核验**：验证发射起点与挂点吻合、目标位于前向视锥、弹体全帧对齐瞬时速度（无蟹行）、**曳光与枪口火光动态裁剪零后穿机身**、`BVHTree` 外装甲迎弹面命中、**全片 `fx_first_frame >= impact_frame`（0 次未命中先爆炸）**且命中事件 `100%` 触发爆炸与 VDB/碎屑。
5. **运行 6-DoF 推力计算与程序化硬拦截审计（每步严格检查退出码且分路径落盘，严禁覆盖前序失败报告）**：

```powershell
# 0) 生成 6-DoF 刚体推力分配指令（零外部依赖，失败立即中止）
python "D:\SKILLS\hard-scifi-physics-vfx\scripts\thruster_solver.py" `
  --input ".\05_lookdev_qa\flight_pose.json" `
  --json-out ".\05_lookdev_qa\01_thruster_alloc.json"
if ($LASTEXITCODE -ne 0) { throw "Stage 0 thruster_solver failed (exit $LASTEXITCODE); render blocked." }

# 1) 独立 JSON 遥测审计（注意：须传入规范遥测结构，不可直接传入原始求解器输出；独立报告路径）
python "D:\SKILLS\hard-scifi-physics-vfx\scripts\audit_newton_physics.py" `
  --input ".\05_lookdev_qa\physics_telemetry.json" `
  --json-out ".\05_lookdev_qa\02_telemetry_audit_report.json"
if ($LASTEXITCODE -ne 0) { throw "Stage 1 telemetry physics gate FAILED (exit $LASTEXITCODE); render blocked." }

# 2) Blender 5.3 后台直接审查 .blend 场景几何、BVHTree 净空/包含/对称与动力学曲线（独立报告路径）
& "D:\Blender Workbench\Blender\blender.exe" --background --factory-startup --disable-autoexec --python-exit-code 1 `
  --python "D:\SKILLS\hard-scifi-physics-vfx\scripts\audit_newton_physics.py" -- `
  --blend ".\02_scenes\shot02.blend" `
  --config ".\05_lookdev_qa\scene_audit_config.json" `
  --json-out ".\05_lookdev_qa\03_scene_audit_report.json"
if ($LASTEXITCODE -ne 0) { throw "Stage 2 Blender scene physics gate FAILED (exit $LASTEXITCODE); render blocked." }
```

> **放行硬规则（Fail-Closed）**：仅当以上全部阶段退出码均为 `0`、第 0 步求解器 `01_thruster_alloc.json` 满足 `summary.residual_pass_2pct == true`，且第 1/2 步审计报告（`02_telemetry_audit_report.json` / `03_scene_audit_report.json`）均为 `"status": "PASS"`、`coverage.total_checks_executed > 0`（并逐项核实本镜头所需审计域的 `executed > 0` 与 `skipped == 0`）时，才允许解锁渲染；任一阶段失败必须立即中止，严禁覆盖前序失败报告或跳过拦截。

## 核心公式与红线速查

- **轴向前向加速度**：$a_\parallel(t) = \mathbf{a}(t) \cdot \hat{\mathbf{f}}_{\text{body}}(t)$。真空中 `throttle > 0.5`（无反推喷口开启时）严禁出现持续倒减速（$a_\parallel < -0.5\text{ m/s}^2$）。
- **挂点发射初速继承**：$\mathbf{v}_0 = \mathbf{v}_{\text{craft}}(t_0) + v_{\text{rail}}\,\hat{\mathbf{d}}_{\text{muzzle}}(t_0)$。
- **弹体瞬时切向朝向**：$\hat{\mathbf{f}}_{\text{ord}}(t) = \text{normalize}\big(\mathbf{p}(t+\Delta t)-\mathbf{p}(t-\Delta t)\big)$，全飞行帧偏角 `< 1.5°`（严禁写死常向量导致蟹行）。
- **迎弹面外装甲命中**：`BVHTree.ray_cast` 表面偏差 `< 0.5 m` 且 $\hat{\mathbf{n}}_{\text{hit}} \cdot \hat{\mathbf{v}}_{\text{in}} < 0$。

| 检查指标 | 硬性红线（超出即 `FAIL` 阻断渲染） |
|---|---|
| 常规战机线性过载 | `≤ 9.0 G`（液态呼吸抗荷座舱峰值 `≤ 12.0 G`，硬红线 `12.5 G`） |
| 主力战舰线性过载 | `≤ 2.0 G`（大型攻城巡洋舰推荐 `≤ 1.0 G`） |
| 瞬时加速度突变（Jerk） | `≤ 120 G/s`（杜绝 `39 G / 82 G` 撞墙急刹与瞬移折线） |
| 高油门倒减速 | `throttle > 0.5` 且无反推时，禁止连续 `≥ 3` 帧 $a_\parallel < -0.5\text{ m/s}^2$ |
| 6-DoF 推力分配残差 | 全帧力/力矩归一化求解残差 `< 2%`（`< 0.02`），禁止手写孤立 RCS 开关曲线 |
| 横滚角加速度与翼尖 RCS 同步 | $|\dot{\omega}_y| > 0.15\text{ rad/s}^2$ 帧对应翼尖力偶 100% 同步点火（0 漏喷/反向）；平飞零角加速度时姿态 RCS 全熄 |
| 腹部向心平移 RCS 力矩 | `rcs_trans` 净寄生有效力臂 `≤ 0.05 m`（质心零力臂纯 `+Z` 向心力） |
| 威胁因果触发规避 | 机动窗口（`\|lateral_g\| > 0.5 G` 或 `\|bank\| > 8°`）必有真实来袭弹穿越直飞走廊 `≤ 20 m`（禁躲空气） |
| 武器发射点偏离挂点 | `< 0.15 m`（实时 `matrix_world` 世界坐标） |
| 炮口动态裁剪零后穿 | `s_tail = max(0, s_head - L_streak)`；全帧曳光尾端与枪口火光不后穿炮口安全边界与机身/引擎后方 |
| 前向攻击视锥夹角 | `≤ 20°`（机炮扫射 `≤ 10°`、火箭弹 `≤ 18°`、速度夹角 `≤ 22°`） |
| 弹体/尾焰蟹行偏角 | 全飞行帧 `< 1.5°`（推荐 `< 1.0°`） |
| 弹着点外装甲贴合度 | `< 0.5 m`（且所有命中必须真实触发爆炸，禁漏吞） |
| 全片零提前爆炸因果律 | 全片任何爆炸/火球/闪光/烟羽/破口必须满足 `fx_first_frame >= impact_frame`（0 次未命中抢跑起爆） |
| Zero-G OpenVDB 流体参数 | `gravity = 0.0` 且 `buoyancy_density = 0.0`、`buoyancy_heat = 0.0` |
| 载具/结构最小净空 | `≥ 0.5 m`（高速近掠大型敌舰推荐 `≥ 15 m`） |
