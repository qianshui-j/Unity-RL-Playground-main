# 阶段二验收：任务二 OpenAI `gpt-4o` 多模态工具调用抓取闭环

## 一、方案设计与改动范围

按照《任务手册》任务二要求，使用多模态大模型 **OpenAI `gpt-4o`（`gpt-4o-2024-08-06`）** 通过工具调用（`look`、`grasp`、`gripper`）闭环控制抓取段，**不涉及模型训练、不修改 `x2_grasp` 105 个哈希锁定文件、不修改 Unity 递送与掉落裁判、不读取 Unity 真值话题 `/eldercare/competition/target_poses`**。

1. **三工具仿真接口封装（[llm_grasp_tools.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/workflow/llm_grasp_tools.py)）**
   - `look`：采集新鲜头部 RGB（`640×360`）、Depth（`640×400`）与 `rgb_camera_info` / `depth_camera_info`；在 RGB 上叠加带交点坐标标签的像素网格（`80 px` 主网格 + 失败重看时叠加 `PREV(u,v)` 品红十字标记），连同当前末端坐标、夹爪开度与物理 `holding` 状态返回给 `gpt-4o`。
   - `grasp`：将模型选中的 RGB 像素 `(u, v)` 与可选 `bbox` 经双内参反投影至深度图并结合 `tf2`（`base_link ← rgbd_head_front`）提取桌面上方前景连通域质心与自适应表面-中心补偿（`1.6–2.6 cm`）；校验右臂可达性（过近触发安全有界后退 `NavigationGoal.GRASP_ADJUST`），只读复用 `NativeX2ArmIKSolver` 经 `/mc/upper_body_command` 平滑执行 `pre-grasp → approach`。
   - `gripper`：经 `/aima/hal/joint/hand/command` 控制右爪开合；闭合后核验 `/x2_sim/gripper/servo_state` 物理 `holding` 状态，确认后柔和抬升 `8 cm` 并回收到 `INITIAL` 携物姿态，若未抓稳或滑脱则自动张爪撤回视野并提示模型重新 `look` 闭环重试。

2. **OpenAI 多轮工具调用智能体（[llm_grasp_agent.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/workflow/llm_grasp_agent.py)）**
   - 直接复用 WSL2 自带 `requests` 调用标准 OpenAI Chat Completions REST 接口（支持官方及兼容 `OPENAI_BASE_URL`），无需新增 pip 依赖。
   - 密钥仅从环境变量或仓外本地文件读取（绝不入库、绝不落日志）；API 请求放在后台工作线程执行，主线程每 `20 ms` 持续 `rclpy.spin_once()` 保持仿真心跳新鲜度。

3. **主流程后端解耦与启动参数（零破坏 `baseline` 默认行为）**
   - 在 [observation.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/runtime/observation.py)、[delivery.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/workflow/delivery.py)、[coordinator.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/operator/coordinator.py)、[delivery.launch.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/launch/delivery.launch.py) 中新增 `grasp_backend:=baseline|openai` 与 `openai_model:=gpt-4o` 参数；`openai` 模式下彻底跳过离线 Grounding DINO 准入与 `/x2_grasp/grasp`，抓稳后无缝衔接现有 `prepare_carry → 返程导航 → 托盘放置 → Unity 独立裁判`。
   - 新增 Mock 单元测试 [test_llm_grasp.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/test/test_llm_grasp.py)。

---

## 二、单测与单桌快测验收

- **ROS 源码完整性（`verify_source.py`）**：**105 个 SDK 文件 + 10 个仿真资源校验通过**。
- **ROS pytest**（`test_llm_grasp.py` + `test_coordinator.py` + `test_launch_contracts.py` + `test_observation_qos.py` + `test_package_integration.py` + `test_upper_body_teleop.py`）：**182/182 通过**。
- **`--grasp-bench` 单桌快测（含 5 件桌面干扰物，`seed=42`）**：四物品 **`cup` / `medicinebottle` / `medicinebox` / `milk` 4/4（100%）全部 3 轮一次抓取通过**（单轮抓取耗时 `13.07–14.85 s`）。

---

## 三、端到端 12 轮连续回归（无干扰物 + 有桌面干扰物）

单次 Player 会话连续运行 12 轮（动态经 WebSocket `set_distractors` 切换无/有干扰物），完整数据归档于 [20261208_0125_phase2-openai-delivery](../runs/20261208_0125_phase2-openai-delivery/)（[summary.json](../runs/20261208_0125_phase2-openai-delivery/summary.json)、[results.json](../runs/20261208_0125_phase2-openai-delivery/results.json)）；全 12 轮 `detector.log` 为 `0` 字节，确认离线 Grounding DINO 全程零调用。

### 1. 与 Baseline 达标对照（完成标准：无/有干扰物下均不低于 baseline）

| 条件 | Baseline（离线 Grounding DINO + `x2_grasp`） | 任务二（OpenAI `gpt-4o` 工具调用闭环） | 达标判定 |
|---|---:|---:|---|
| **无干扰物（`seed=42` 四物品）** | **4/4（100%）**（[1502 批](../runs/20261207_1502_phase2-replan-seed42/summary.json)） | **4/4（100%）**（均耗时 `192.3 s`，全部 3 轮抓取） | **✅ 持平达标** |
| **有桌面干扰物（`seed=42` + `seed=123` 共 8 轮）** | **7/8（87.5%）**（[2155 批](../runs/20261207_2155_phase1-teleop-distractors/summary.json)：`seed=42` 3/4、`seed=123` 4/4） | **7/8（87.5%）**（`seed=42` 3/4、`seed=123` 4/4，均耗时 `182.4 s`） | **✅ 持平达标** |
| **合计（12 轮）** | **11/12（91.67%）** | **11/12（91.67%）**，**12/12 零导航碰撞** | **✅ 全面达标** |

### 2. 逐轮明细

| 轮次 | 场景 | 种子 | 干扰物数 | 目标 | 结果 | 总耗时 (s) | LLM 轮数 | 抓取段耗时 (s) | 备注 |
|---:|---|---:|---:|---|---|---:|---:|---:|---|
| 1 | 无干扰 | 42 | 0 | `milk` | **PASS** | 177.69 | 3 | 15.45 | `look → grasp → gripper` 一次通过 |
| 2 | 无干扰 | 42 | 0 | `medicinebottle` | **PASS** | 172.30 | 3 | 15.39 | `look → grasp → gripper` 一次通过 |
| 3 | 无干扰 | 42 | 0 | `medicinebox` | **PASS** | 245.68 | 3 | 15.75 | `look → grasp → gripper` 一次通过 |
| 4 | 无干扰 | 42 | 0 | `cup` | **PASS** | 173.48 | 3 | 15.11 | `look → grasp → gripper` 一次通过 |
| 5 | 有干扰 | 42 | 5 | `milk` | **PASS** | 180.29 | 3 | 15.67 | 绕过同桌红杯与绿盒一次通过 |
| 6 | 有干扰 | 42 | 5 | `medicinebottle` | **PASS** | 187.74 | 3 | 27.73 | 含 API 波动仍一次抓递通过 |
| 7 | 有干扰 | 42 | 5 | `medicinebox` | **FAIL** | 300.02 | — | — | 视觉选物正确（`u=440, v=160`），但本次到桌停靠偏后约 3 cm（`target_x=0.475 m`），首次抓取夹尖轻触将其推深至 `0.494 m` 超出 `0.36 m` 静态臂展上限 |
| 8 | 有干扰 | 42 | 5 | `cup` | **PASS** | 168.08 | 3 | 15.72 | **成功攻克此前 baseline 失败的蓝罐干扰场景**，3 轮一次准确抓起透明水杯 |
| 9 | 有干扰 | 123 | 4 | `milk` | **PASS** | 191.13 | 3 | 15.42 | 随机目标摆放 + 随机家具 + 干扰物通过 |
| 10 | 有干扰 | 123 | 4 | `medicinebottle` | **PASS** | 163.16 | 3 | 15.32 | 随机目标摆放 + 随机家具 + 干扰物通过 |
| 11 | 有干扰 | 123 | 4 | `medicinebox` | **PASS** | 225.94 | 3 | 15.91 | 随机目标摆放 + 随机家具 + 干扰物通过 |
| 12 | 有干扰 | 123 | 4 | `cup` | **PASS** | 160.69 | 3 | 15.74 | 随机目标摆放 + 随机家具 + 干扰物通过 |

### 3. 核心观察

- **视觉抗干扰优势明显**：`gpt-4o` 在 12/12 轮中**零次误选干扰物**；`cup`、`medicinebottle`、`milk` 三类物品跨无/有干扰与随机摆放均实现 **3/3（100%）** 通过，尤其在 `seed=42, cup` 蓝罐干扰轮中 3 轮一次完成抓取（`168.1 s`），直接解决了 baseline 离线 Grounding DINO 误框的问题。
- **高效低延迟**：11 轮通过轮次全部在 **3 轮工具调用**（`look → grasp → gripper`）内完成抓取，抓取段均耗时 **`16.66 s`**，整轮均耗时 **`186.02 s`**（与 baseline `184.6 s` 基本持平）。
- **唯一失败项（第 7 轮 `medicinebox`）后续优化方向**：当目标 `grasp_x` 略大于 `0.36 m`（`0.36–0.42 m`）时，目前 `grasp` 仅实现了过近时的有界后退，尚未实现过远时的有界小步前移（`+3~5 cm`）；后续如需进一步拉高至 100%，可补充对称的有界微调前移能力。
