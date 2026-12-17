# hard-scifi-physics-vfx

硬科幻牛顿空天动力学、6-DoF 刚体推力分配计算器、武器挂点弹道、零重力爆破/刚体断裂、真空声学、AgX 防偏色与渲染前硬拦截物理审计技能（Agent Skill + 零依赖 Python 工具链，兼容 Blender 5.x）。

## 目录结构

```text
hard-scifi-physics-vfx/
├── SKILL.md                                   # 技能入口与五道强制物理门禁
├── agents/openai.yaml                         # 跨工具接口元数据
├── references/
│   ├── newtonian-spaceflight.md               # 6-DoF 牛顿飞行、推力分配铁律、C³ 横滚、模拟大气操控、威胁因果规避
│   ├── ballistics-and-ordnance.md             # 挂点发射、炮口动态裁剪零后穿、零提前爆炸因果律、五级火力尺度
│   ├── zerog-vfx-and-acoustics.md             # Zero-G OpenVDB、非均匀断裂、真空声学、AgX 阵营防偏色
│   └── blender-physics-and-rigging-qa.md      # Blender 5.x 确定性缓存、镜像封合、BVHTree 零穿模、负帧预热
└── scripts/
    ├── thruster_solver.py                     # 零依赖 6-DoF 刚体牛顿推力分配求解器（含 Fly-by-Wire 预设）
    ├── audit_newton_physics.py                # 独立 JSON / Blender .blend 渲染前硬拦截物理审计脚本
    └── test_audit_newton_physics.py           # 18 项正/反单元测试（含 Blender 后台实景测试）
```

## 核心特性

1. **6-DoF 刚体牛顿推力分配求解器 (`scripts/thruster_solver.py`)**
   - 零外部依赖（纯 Python 3 标准库），支持均匀及非均匀慢镜时间戳 $\tau(f)$。
   - 精确反解机体系线加速度 $\mathbf{a}_b = \mathbf{q}^{-1}\ddot{\mathbf{p}}$、李代数角速度 $\boldsymbol{\omega}_b$、角加速度 $\dot{\boldsymbol{\omega}}_b$ 及欧拉刚体需求力/力矩，求解非负有界推力指令 $u_k(\tau) \in [0, 1]$（归一化残差 `< 2%`）。
   - 内置纯真空模拟大气操控（Fly-by-Wire Space Fighter）标准推力器布局预设与七次 $C^3$ 平滑曲线 `c3_smoothstep`。
2. **渲染前硬拦截物理审计 (`scripts/audit_newton_physics.py`)**
   - 支持独立遥测 JSON 与 Blender 5.x 后台 `.blend` 实景审计（任一硬红线不通过则返回非零退出码 `1` 阻断渲染）：
     - 分级线性过载、$C^2$ Jerk 突变与油门–加速度因果校验
     - 6-DoF 推力分配残差（`< 2%`）、横滚角加速度与翼尖 RCS 100% 同步、腹部向心平移 RCS 零寄生力矩
     - 威胁因果触发规避（禁止无威胁“躲空气”）
     - 挂点发射误差、前向视锥、弹体全帧瞬时速度切向对齐（零蟹行）、炮口动态裁剪零后穿机身
     - `BVHTree` 外装甲迎弹面命中、全片零提前爆炸因果律（`fx_first_frame >= impact_frame`）
     - Zero-G OpenVDB 零重力/零浮力、对称船壳封合、载具净空与开场负帧预热

## 快速开始

```bash
# 1. 运行全部单元测试（零外部依赖；如本机已安装 Blender 5.x 会自动加测 .blend 场景审计）
python scripts/test_audit_newton_physics.py

# 2. 求解 6-DoF 推力分配指令
python scripts/thruster_solver.py --input flight_pose.json --json-out thruster_alloc.json

# 3. 独立 JSON 遥测硬拦截审计
python scripts/audit_newton_physics.py --input physics_telemetry.json --json-out physics_audit_report.json

# 4. Blender 后台 .blend 场景实景审计（通过 --blender-exe 指定本机 Blender 路径）
python scripts/audit_newton_physics.py \
  --blend shot.blend \
  --config scene_audit_config.json \
  --blender-exe "/path/to/blender" \
  --json-out physics_audit_report.json
```
