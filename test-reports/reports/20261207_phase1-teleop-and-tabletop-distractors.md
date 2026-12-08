# 阶段一前置验收：上肢 14 关节遥操作与桌面干扰物场景改造

## 一、改动范围

围绕《任务手册》共同前置二（上肢遥操作）与前置三（桌面干扰物与连续多回合随机摆放）完成闭环实现，严守 `x2_grasp` 105 文件哈希锁定与 Unity 递送/掉落裁判不改动两条红线：

1. **前置二：上肢 14 关节与夹爪遥操作（`upper_body_teleop`）**
   - 新增 ROS 2 节点 [upper_body_teleop.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/workflow/upper_body_teleop.py) 并在 [CMakeLists.txt](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/CMakeLists.txt) 注册可执行入口 `upper_body_teleop`。
   - 对接 [control.md](../../Sim2Real/sim/docs/interfaces/control.md) 定义的全部上肢/夹爪 AimDK 接口：`/aimdk_5Fmsgs/srv/SetMcAction`（先 `STAND_DEFAULT` 再 `UPPERBODY_REMOTE_SPLIT`）、`/mc/upper_body_command`（14 关节，使用 `/clock` 保持 `<200 ms` 时间新鲜度）、`/aima/hal/joint/hand/command`（0~1）、`/aima/hal/joint/arm/state` 与 `/aima/hal/joint/hand/state`。
   - 支持**双模式切换**：① **14 关节单轴步进模式**（`Tab` 切左右臂，`1`–`7` 选关节，`[`/`]` 步进并按真实关节限位裁剪）；② **末端笛卡尔 IK 增量模式**（`I/K/J/L/U/O` 沿基坐标系 XYZ 步进，只读复用 `x2_arm` 的 `NativeX2ArmIKSolver`，不修改 `x2_grasp`）；以及夹爪开合（`G`/`C`/`V`/`B`）与平滑预备姿态（`R` 收臂 / `H` 水平预抓取姿态）。
   - 新增单元测试 [test_upper_body_teleop.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/test/test_upper_body_teleop.py) 并补充入口点集成检查 [test_package_integration.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/test/test_package_integration.py)。

2. **前置三：Unity 桌面干扰物与可配置随机摆放**
   - 新增纯逻辑确定性布局规划器 [TabletopDistractorPlanner.cs](../../GeWu-X2/Assets/Scripts/Simulation/Competition/TabletopDistractorPlanner.cs)：按种子在三张工作台表面生成物理真实（`Collider + Rigidbody`、非 `ElderCareTargetItem`）的日常桌面干扰物（书本、圆柱罐、马克杯、盒装杂物等），强制校验桌面边界、与目标物边缘净空（`≥ 6.5 cm`）、干扰物间距（`≥ 3.5 cm`）以及目标前向抓取通道净空。
   - 在 [CompetitionRuntimeController.cs](../../GeWu-X2/Assets/Scripts/Simulation/Competition/CompetitionRuntimeController.cs) 与 [CompetitionWebSocketServer.cs](../../GeWu-X2/Assets/Scripts/Simulation/Transport/CompetitionWebSocketServer.cs) 中接入启动参数 `--tabletop-distractors`、`--target-offset-range` 及操作接口命令 `set_distractors`（同步更新 [operator.md](../../Sim2Real/sim/docs/interfaces/operator.md)），支持同一份 Player 在**无干扰物 / 有干扰物**两种档位间切换，并零改动 `EvaluateJudge()` / `CompleteDelivery()` / 掉落与环境碰撞裁判。
   - 新增 EditMode 测试 [TabletopDistractorPlannerTests.cs](../../GeWu-X2/Assets/Tests/Editor/Competition/TabletopDistractorPlannerTests.cs) 与 [OperatorWebSocketTests.cs](../../GeWu-X2/Assets/Tests/Editor/Competition/OperatorWebSocketTests.cs) 的 `set_distractors` 契约用例。

---

## 二、自动化单测与构建校验

- **Player 程序集 SHA-256**：`DDA321A9633EC24AE51ABFE24C350040FA1258253BF5212291DF9F26F9791587`（构建于仓外 `E:\X02Run\20261207_2155_phase1-teleop-distractors\build\Windows\`）。
- **Unity EditMode**（`TabletopDistractorPlannerTests` + `OperatorWebSocketTests` + `ObstacleLayoutPlannerTests` + `GripperEnvironmentJudgeTests`）：**51/51 通过**。
- **ROS 源码完整性**（`verify_source.py`）：**105 个 SDK 文件 + 10 个仿真资源校验通过**。
- **ROS pytest**（`test_upper_body_teleop.py` + `test_package_integration.py` + `test_aimdk_joint_feedback.py`）：**68/68 通过**。
- **WebSocket 干扰物动态切换实测**：见 [distractor-ws-probe.json](../runs/20261207_2155_phase1-teleop-distractors/distractor-ws-probe.json)，`Ready` 状态下即时切换 `enabled=true/false` 均返回 `success=true` 并准确上报 5 件干扰物坐标。

---

## 三、前置二实测：上肢遥操作物理抓起水杯

通过 `--grasp-bench` 将机器人重置到水杯桌前（ROS `(0.60, -1.91, -90°)`），完全经由 `UpperBodyTeleopNode` 与 `UpperBodyTeleopState` 按键序列（`r → b → h → l → i×7 → g → u×6 → p → 7 → ]`）执行上肢控制与夹爪闭合，完整记录见 [teleop-grasp-result.json](../runs/20261207_2155_phase1-teleop-distractors/teleop-grasp-result.json) 与 [teleop-verify.log](../runs/20261207_2155_phase1-teleop-distractors/teleop-verify.log)：

| 核验指标 | 实测值 | 判定 |
|---|---|---|
| 仿真状态 | `running`（无跌倒/无碰撞中断） | PASS |
| `judge_metrics.target_held` | `true` | PASS |
| `judge_metrics.target_lifted` | `true` | PASS |
| `target_vertical_displacement_m` | **`0.126 m`**（抬升 12.6 cm，阈值 ≥ 5 cm） | PASS |
| `gripper_environment_contact_count` | **`0`** | PASS |
| `max_non_target_displacement_m` | **`0.000 m`** | PASS |
| 右爪物理保持状态（`servo_right`） | `holding=true, ready=true, fault=false`，双爪驱动力矩 `+0.802 / -0.790 N·m` | PASS |

---

## 四、前置三实测：有桌面干扰物下 8 轮连续 baseline 回归

启动参数附加 `--tabletop-distractors`，连续跑 8 轮（`seed=42` 四物品各 1 轮 + `seed=123` 随机摆放与随机家具四物品各 1 轮），明细见 [summary.json](../runs/20261207_2155_phase1-teleop-distractors/summary.json) 与 [results.json](../runs/20261207_2155_phase1-teleop-distractors/results.json)：

| 轮次 | 种子 | 干扰物数 | 目标 | 结果 | 耗时 (s) | 导航碰撞 | 备注 |
|---:|---:|---:|---|---|---:|---:|---|
| 1 | 42 | 5 | `milk` | **PASS** | 176.14 | 0 | 顺利绕过同桌红杯与绿盒完成抓递 |
| 2 | 42 | 5 | `medicinebottle` | **PASS** | 166.72 | 0 | 邻近新增蓝罐干扰物下正确定位并递送 |
| 3 | 42 | 5 | `medicinebox` | **PASS** | 228.55 | 0 | 同桌蓝书与青罐干扰物下零碰撞完成 |
| 4 | 42 | 5 | `cup` | **FAIL** | 300.01 | 0 | 离线 Grounding 误受同桌蓝罐 `distractor_cup_can` 干扰，框选视觉目标 `[0.481, -0.121, 0.139]`（偏移水杯中心约 13.5 cm），抓取点 `X=0.371` 超出右臂上限 `0.36` 被 SDK 拒抓 |
| 5 | 123 | 4 | `milk` | **PASS** | 185.88 | 0 | 随机目标摆放 + 随机家具 + 桌面干扰物通过 |
| 6 | 123 | 4 | `medicinebottle` | **PASS** | 160.21 | 0 | 随机目标摆放 + 随机家具 + 桌面干扰物通过 |
| 7 | 123 | 4 | `medicinebox` | **PASS** | 229.47 | 0 | 随机目标摆放 + 随机家具 + 桌面干扰物通过 |
| 8 | 123 | 4 | `cup` | **PASS** | 144.92 | 0 | 随机目标摆放 + 随机家具 + 桌面干扰物通过 |

### 关键对比结论（无干扰物 vs 有干扰物 baseline）

- **无干扰物历史对照**：同静态纯骨架图下 `seed=42`（[4/4](../runs/20261207_1502_phase2-replan-seed42/summary.json)）与 `seed=123`（4/4，见 [动态障碍回归](../runs/20261207_1519_phase2-replan-seeds-7-123-2026/summary.json)）合计 **8/8（100%）**；全量多批停步修复后累计 **60/63（95.24%）**。
- **有桌面干扰物 baseline**：本次 8 轮通过 **7/8（87.5%）**、**8/8 零导航碰撞、7/7 零夹爪碰干扰物**，通过轮均耗时 **184.56 s**。
- **干扰物有效性验证**：`seed=42 / cup` 一轮中，桌面新增蓝罐干扰物（`distractor_cup_can`，位于水杯与药瓶中间 `Z=0.479`）直接诱发了 baseline 离线 Grounding DINO 的视觉误框，印证了《任务手册》中“桌上加东西会导致单帧 Grounding + IK 出错”的设定，为后续**任务二（大模型工具调用闭环）**与**任务一（开源 VLA 直接推理）**建立了清晰可复现的对照基准线。
