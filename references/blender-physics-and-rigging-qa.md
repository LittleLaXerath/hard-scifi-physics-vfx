# Blender 5.3 物理烘焙、对称封合与防穿模 QA

## 1. Blender 5.3 确定性仿真与批处理规范

1. **Blender 5.x API 兼容**：
   - 动画动作使用 Blender 5.x **Slotted Actions**（`action.layers[0].strips[0].channelbag(slot, ensure=True)`），不再假设旧版 `action.fcurves` 直接存在。
   - EEVEE 引擎枚举与色彩空间检查在后台进程内显式读取并写入报告。
2. **物理烘焙确定性与相对路径**：
   - 所有刚体、粒子与 OpenVDB 缓存必须固定随机种子（`seed`），并在工程保存前显式检查缓存路径（统一使用相对于工程根目录的 `//cache/...` 相对路径，禁止写死不可移植的临时盘路径）。
   - **跳帧不漂移验证**：从中间帧直接读取（如先渲染 `F001`、跳到 `F1332`、再回跳 `F0721`）时，刚体状态、VDB 序列帧号与挂点位置必须与连续顺序播放完全一致。
3. **后台隔离与并发安全**：
   - 所有审计与批处理脚本必须通过 `--background --factory-startup --disable-autoexec --python-exit-code 1` 独立调用 `D:\Blender Workbench\Blender\blender.exe`。
   - **严禁向其他进程正在渲染的工程目录写文件或覆盖缓存**。

---

## 2. 不对称解包资产镜像封合校验

许多从游戏解包转换的舰船或载具模型（尤其是带有单侧发射舱口、检修口或单侧武装模块的重型战舰）天生在左右对称轴（`-X` / `+X`）上处于**一侧闭合、另一侧敞开**的非对称状态。仅靠旋转单块舱门骨骼盖住上半段，往往会在下半段或腹侧留下深黑凹槽与裸露的内部支架。

### 标准封合与程序化校验流程

1. **参照闭合侧镜像补全**：
   - 先核对完整闭合侧（例如 `-X` 侧）与目标侧（`+X` 侧）的截面轮廓、层数与涂装接缝；
   - 若某区段属于“巡航/战斗闭合态应严密合拢”的外装甲，在预处理阶段直接提取闭合侧对应区间的完整外装甲网格（红灰斜壁、下折边等），沿局部 `X` 轴负缩放/镜像并清理翻转法线（`bmesh.ops.recalc_face_normals`），对齐贴合到敞开侧，同时隐藏或拆除伸出外壳外的裸露内支架与多余液压连杆。
2. **双视角实拍 + 对称程序校验**：
   - 在正交/斜视角对比图中并排渲染 **左侧（`-X`）vs 右侧（`+X`）同机位对称特写** 与 **船尾正视轮廓**；
   - 用 `BVHTree` 把 `-X` 侧外表面顶点按 `x -> -x` 镜像到 `+X` 侧求最近表面距离：除明确设计为非对称的功能构件（如单侧舰桥/雷达天线）外，主体船壳对称误差应保持亚分米/分米级，无任何敞开黑缝。

---

## 3. 炮塔 / 挂架与舰壳 `BVHTree` 零穿模验证

1. **禁止从船体内部盲射射线定位炮塔**：
   - 绝不能使用从舰体中心或下方盲目穿透多层甲板的固定射线（例如从 `(x, y, -200)` 向上 `+Z` 射穿舰腹再穿出内甲板）来安置炮台底座，否则底座极易穿插露头在错误水平平台之上。
   - **正确定位法**：先对已完成镜像封合的外部船壳 Mesh 建立世界坐标 `BVHTree`，从**目标安装区域外侧安全包围盒之外沿预期外法线反方向向内**执行 `ray_cast`，命中外表面后沿命中小面法线外推底座半厚（并校核底座 Bounding Box 与邻近凸起甲板 `overlap` 为 `0`）。
2. **全帧时间轴碰撞与净空审计**：
   - 对母舰腹舱离舱段、近距离桶滚/俯冲拉起段、以及编队汇合段，逐帧对求值后的网格建立 `BVHTree`（或安全包络凸壳）执行 `tree_a.overlap(tree_b)` 与最近距离测算：
     - **离舱释放段**：载具外包络与母舰腹舱壁最小几何净空 **`≥ 0.5 m`**；
     - **高速俯冲掠飞大型舰体 / 巨炮**：最小几何净空 **`≥ 15.0 m`**（防止低模穿进敌舰炮管再钻出）；
     - **全片船体帧对**：碰撞重叠对数为 **`0`**。

---

## 4. 开场「激战早已打响（In Medias Res）」负帧预热规则

空战或太空海战开场最常见的“摆拍感”，是 `F0001–F0010` 双方舰船和战机在画框里静静悬停排好队，直到第 `11` 帧第一个音乐鼓点响起才同时开出第一炮。

### 负帧预热规范

1. **模拟时间从负帧起算**（如 `F-90 .. F0000`）：
   - 武器发射周期、弹道飞行插值、受击爆炸与 OpenVDB 烟羽的起始循环均提前至 `t < 0`（如 `-3.75 s .. 0 s`）运行；
   - 使得在切入 **`F0001`** 第一帧的瞬间，满足以下三个可程序化审计的硬指标：
     - **空中在途弹体 `≥ 6` 枚**（必须同时包含敌我双方阵营火力）；
     - **在燃战损爆点 `≥ 1–2` 处**（已处于爆发中期或消散中的火球、OpenVDB 烟羽、火星与先期冷却焦痕贴花）；
     - **首个音乐重拍（如 `F0011`）** 依然保留一轮更具气势的同步重击齐射，作为节奏强调而非“从零开始的声响”。

---

## 5. `audit_newton_physics.py --blend` 场景审计配置模板

```json
{
  "frame_start": 1,
  "frame_end": 2040,
  "step": 1,
  "forward_axis": "+Y",
  "crafts": [
    {"name": "Eagle_1", "class": "fighter_liquid_g", "throttle_prop": "engine_throttle"},
    {"name": "Super_Destroyer_2", "class": "capital_ship"}
  ],
  "ordnance": [
    {
      "id": "Rocket_R1",
      "weapon_type": "rocket",
      "shooter": "Eagle_1",
      "muzzle_object": "Pod_R_Tube_1",
      "projectile_object": "Rocket_Fly_R1",
      "frame_range": [1332, 1358],
      "target_object": "Siege_Cruiser_Hull",
      "target_hit_pos": [12.4, 480.2, -18.6],
      "impact_frame": 1358,
      "explosion_triggered": true
    }
  ],
  "clearance_pairs": [
    {"a": "Eagle_1", "b": "Super_Destroyer_2", "required_m": 0.5, "frames": [515, 560, 625]},
    {"a": "Eagle_1", "b": "Siege_Cruiser_Hull", "required_m": 15.0, "frames": [1370, 1390, 1410]}
  ],
  "symmetry_objects": [
    {"name": "Siege_Cruiser_Hull", "tolerance_m": 0.25}
  ],
  "fluid_domains": ["VDB_Explosion_Domain"],
  "opening_state": {
    "frame": 1,
    "active_projectiles": 8,
    "factions_firing": ["SuperEarth", "Automaton"],
    "preexisting_impacts": 2
  }
}
```

