# X02 养老递送仿真测试报告归档

本目录集中保存受 Git 追踪的**轻量化仿真测试报告与核心运行日志**，采用 **数据与分析解耦** 结构：
- `runs/`：所有测试批次按时间戳平铺（`<YYYYMMDD_HHMM_short-tag>/`），落盘后路径永久不变，便于跨里程碑交叉对照。
- `reports/`：按修复或优化里程碑沉淀的对比分析报告，引用 `runs/` 中对应批次作为证据。

> 临时工程副本、Unity `build/`、打包日志、一次性跑测/分析脚本以及 GB 级逐帧流 `events.jsonl` 不在此归档，统一存放在仓库外临时目录（规范见根目录 [AGENTS.md](../AGENTS.md)）。

---

## 一、里程碑分析报告（`reports/`）

| 日期 | 报告 | 涉及批次 | 核心结论 |
|---|---|---|---|
| 2026-12-06 | [Unity 停步速度缓存缺陷修复前后分析](reports/20261206_stop-velocity-cache-fix.md) | 停步修复前 51 轮 vs 修复后 8 轮 | 通过率从 **62.0%（31/50；含额外 1 轮为 31/51，60.8%）** 提升至 **87.5%（7/8）**，16/16 次主停靠零回弹；剩余关注点为 10g 药瓶抓取对中容差与药盒搬运耗时 |
| 2026-12-07 | [种子摆放修复与四场景 24 轮回归](reports/20261207_seed-placement-regression.md) | 种子 42 基线 12 轮；种子 7、123 各 12 轮 | 修复种子显示与目标摆放未生效的问题；两个新增种子四场景各 3 轮，**24/24** 通过，实际摆放坐标逐轮核对 |
| 2026-12-07 | [可移动家具布局泛化与双触发动态重规划回归](reports/20261207_dynamic-obstacles-and-replanning.md) | 种子 42 去烘焙基线 4 轮；种子 7、123、2026 新布局 12 轮 | 移除 313 个静态幽灵障碍格，接入全图 0.45 m 膨胀 BFS 布局预检与 ROS 双触发异步重规划；合计 **15/16（93.75%）** 通过、**16/16 零碰撞到桌**，唯一失败（`seed=7, cup`）定位为离线 RGB Grounding 误框 `medicinebottle` |
| 2026-12-07 | [阶段一前置验收：上肢 14 关节遥操作与桌面干扰物场景改造](reports/20261207_phase1-teleop-and-tabletop-distractors.md) | `upper_body_teleop` 物理抓杯 1 轮；有桌面干扰物 `seed=42/123` 连续 8 轮 | 新增 `upper_body_teleop`（14 关节 + 笛卡尔 IK + 夹爪），实测零碰撞夹起水杯抬升 `12.6 cm`；新增可切换桌面干扰物（`--tabletop-distractors` / `set_distractors`），有干扰物 baseline 8 轮 **7/8（87.5%）**，其中 `seed=42, cup` 受同桌蓝罐干扰误框，确立后续 VLA/大模型对照线 |
| 2026-12-08 | [阶段二验收：任务二 OpenAI `gpt-4o` 多模态工具调用抓取闭环](reports/20261208_phase2-openai-tool-calling-grasp.md) | `gpt-4o` 单桌快测 4/4；自动化无干扰 4 轮 + 有干扰 8 轮；手动 `seed=87` 有干扰 4 轮 | 封装 `look`/`grasp`/`gripper` 三工具接入 OpenAI `gpt-4o` 实现零训练抓取闭环（零调用 Grounding DINO、零改动 `x2_grasp` 与 Unity 裁判）；自动化 12 轮 **11/12（91.67%）**（无干扰 **4/4**、有干扰 **7/8**，双档达标）；手动新种子 `seed=87` 有干扰 **3/4**（`cup`/`medicinebox`/`milk` 均 3 轮一次通过），针对 `medicinebottle` 远端极限区 IK 失败已补齐对称有界小步前移（≤7 cm）与远端报错引导 |

---

## 二、全部测试批次时间线（`runs/`，共 21 批次 / 138 轮）

| 时间 | 批次目录 | 里程碑 / 阶段标签 | 通过率 | 测试物品分布 | 批次说明与日志 |
|---|---|---|---:|---|---|
| 12/04 20:06 | [20261204_2006_delivery](runs/20261204_2006_delivery/) | `baseline` | 1/1 | cup×1 | 首次端到端跑通验证；含 `delivery-1.log`、`services-1.log`、`Player-1.log` |
| 12/04 20:40 | [20261204_2040_delivery-hd](runs/20261204_2040_delivery-hd/) | `baseline` | 0/4 | medicinebottle×2, medicinebox×1, milk×1 | 1280×720 高清相机流复测（3 轮起步心跳超时 + 1 轮返程停步回弹）；含 `delivery-2.log`、`Player-2.log` |
| 12/04 20:55 | [20261204_2055_delivery-sd](runs/20261204_2055_delivery-sd/) | `baseline` | 2/3 | medicinebottle×1, medicinebox×2 | 切换 640×360 默认分辨率后复测（1 轮药盒 300s 超时）；含 `delivery-3.log`、`Player-3.log` |
| 12/04 21:46 | [20261204_2146_delivery](runs/20261204_2146_delivery/) | `baseline` | 3/4 | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 四物品连续回归；含 `Player-20261204-214607.log` |
| 12/05 18:51 | [20261205_1851_delivery](runs/20261205_1851_delivery/) | `baseline` | 1/2 | cup×1, milk×1 | 含唯一一次牛奶返程抬升夹爪擦碰托盘记录；含 `Player-20261205-185110.log` |
| 12/05 19:56 | [20261205_1956_milk-phase-diagnostic](runs/20261205_1956_milk-phase-diagnostic/) | `baseline` | 0/3 | milk×3 | 牛奶阶段定位诊断（3 轮去程停步回弹）；含 `coordinator.log`（对应 Player 日志见下一批次 `Player-20261205-194233.log`） |
| 12/05 20:06 | [20261205_2006_milk-raise-fix](runs/20261205_2006_milk-raise-fix/) | `milk-raise-trial` | 6/13 | milk×13 | 牛奶临时慢速抬升轨迹试验（12/05 20:06 ~ 12/06 09:24）；含 `summary.json`、`coordinator.log`、`Player-20261205-194233.log`、`Player-20261206-091036.log` |
| 12/05 22:09 | [20261205_2209_delivery](runs/20261205_2209_delivery/) | `milk-raise-trial` | 2/2 | milk×1, medicinebox×1 | 晚间复测；含 `Player-20261205-220902.log` |
| 12/06 09:58 | [20261206_0958_delivery](runs/20261206_0958_delivery/) | `milk-raise-trial` | 3/3 | milk×2, cup×1 | 早间复测；含跨批次连续运行日志 `Player-20261206-095841.log`（覆盖 09:58 ~ 13:21） |
| 12/06 11:13 | [20261206_1113_delivery](runs/20261206_1113_delivery/) | `milk-raise-trial` | 11/13 | milk×4, cup×3, medicinebottle×3, medicinebox×3 | 多轮四物品回归（1 轮药盒 5.0° 禁抓 + 1 轮水杯返程停步回弹）；含 `delivery-rerun-20261206-112743.log` |
| 12/06 12:12 | [20261206_1212_delivery-milk-rollback](runs/20261206_1212_delivery-milk-rollback/) | `milk-rollback` | 2/2 | milk×2 | 回滚牛奶原抬升轨迹后验证；含 `delivery_milk_rollback_20261206_121229.log` 及回滚日志 |
| 12/06 14:44 | [20261206_1444_delivery-extra](runs/20261206_1444_delivery-extra/) | `milk-rollback` | 0/1 | milk×1 | 修复构建前旧版 Player 额外 1 轮（返程停步回弹失败）；含 `Player-20261206-144437.log` |
| 12/06 15:13 | [20261206_1513_stop-fix-8rounds](runs/20261206_1513_stop-fix-8rounds/) | `stop-velocity-fix` | **7/8** | cup×2, medicinebottle×2, medicinebox×2, milk×2 | 修复 Unity 停步速度缓存缺陷后 8 轮回归；含 `results.json`、`gait-report.json`、`baseline-gait.json`、`progress.jsonl`、8 回合明细与 `stack-1/` 日志 |
| 12/07 09:00–09:38 | [20261207_0846_four-scenes-12](runs/20261207_0846_four-scenes-12/) | `seed42-12rounds` | **12/12** | milk×3, medicinebottle×3, medicinebox×3, cup×3 | 当前源码构建 Player，四物品各 3 轮全部通过；整轮平均 186.7 秒，药盒最慢 270.5 秒；含 `summary.json`、12 回合明细与 `stack-1/` 日志 |
| 12/07 10:06–11:20 | [20261207_0956_seed-placement-24](runs/20261207_0956_seed-placement-24/) | `seed-placement-fix` | **24/24** | milk×6, medicinebottle×6, medicinebox×6, cup×6 | 种子 7、123 各 12 轮，各场景 3 轮；实际摆放逐轮核对，平均 184.2 秒；含 `summary.json`、24 回合明细及拆分的 `player.log` |
| 12/07 15:03–15:18 | [20261207_1502_phase2-replan-seed42](runs/20261207_1502_phase2-replan-seed42/) | `dynamic-obstacle-replan` | **4/4** | milk×1, medicinebottle×1, medicinebox×1, cup×1 | 纯骨架静态图 v2 + ROS 双触发重规划下种子 42 原位基线；0 碰撞，平均 191.3 秒，共 17 次切路径（含 1 次 `ClearEntireCostmap` 自愈） |
| 12/07 15:19–15:59 | [20261207_1519_phase2-replan-seeds-7-123-2026](runs/20261207_1519_phase2-replan-seeds-7-123-2026/) | `dynamic-obstacle-replan` | **11/12** | milk×3, medicinebottle×3, medicinebox×3, cup×3 | 种子 7、123、2026 新家具布局回归（均 1 次通过 0.45 m BFS 预检）；12/12 零碰撞到桌，通过轮均 180.8 秒；`seed=7, cup` 因离线 Grounding 误框邻近药瓶被 SDK 拒抓 |
| 12/07 17:10–17:27 | [20261207_1710_manual-seeds-34-89](runs/20261207_1710_manual-seeds-34-89/) | `dynamic-obstacle-replan` | **2/3** | cup×1, milk×2 | 手动 3 轮验证（新种子 34、89，均 1 次通过 BFS 预检、0 碰撞）：`seed=34, cup`（142.3 s）与 `seed=89, milk` 复跑（163.5 s）通过；`seed=89, milk` 首轮去程桌前刹停尾段航向回摆至 -6.26°（`gait_amplitude` 保持 0，非旧版停步缓存反弹），原地有界航向修正漂移 12.5 cm 超出 12 cm 预算；含 `summary.json`、`results.json`、3 回合 `result.json`、`player_ready`、`player.log`、`delivery.log` |
| 12/07 21:55–22:52 | [20261207_2155_phase1-teleop-distractors](runs/20261207_2155_phase1-teleop-distractors/) | `phase1-teleop-distractors` | **7/8** (+teleop 1/1) | milk×2, medicinebottle×2, medicinebox×2, cup×2 (+teleop cup×1) | 阶段一共同前置验收：`upper_body_teleop` 物理抓起水杯并抬升 12.6 cm（0 碰撞）；`--tabletop-distractors` 连续 8 轮（`seed=42` 3/4、`seed=123` 4/4），均耗时 184.6 s，8/8 零导航碰撞，`seed=42, cup` 受新增同桌蓝罐干扰致离线 Grounding 误框；含 `summary.json`、`results.json`、`teleop-grasp-result.json`、`distractor-ws-probe.json`、8 回合明细及核心日志 |
| 12/08 01:25–02:05 | [20261208_0125_phase2-openai-delivery](runs/20261208_0125_phase2-openai-delivery/) | `phase2-openai-gpt4o` | **11/12** | milk×3, medicinebottle×3, medicinebox×3, cup×3 | 阶段二任务二（OpenAI `gpt-4o` `look`/`grasp`/`gripper` 工具闭环）连续 12 轮：无干扰 `seed=42` **4/4（100%）** + 有干扰 `seed=42` **3/4** + 有干扰 `seed=123` **4/4**，均耗时 186.0 s，12/12 零导航碰撞，11 轮全为 3 轮一次抓取通过且 `cup` 3/3 全过；`detector.log` 为 0 字节（全程未调用 Grounding DINO）；含 `summary.json`、`results.json`、12 回合明细及核心日志 |
| 12/08 09:36–09:47 | [20261208_0936_manual-openai-seed87-distractors](runs/20261208_0936_manual-openai-seed87-distractors/) | `phase2-openai-gpt4o` | **3/4** | cup×1, medicinebox×1, milk×1, medicinebottle×1 | 手动新种子 `seed=87` + 5 件桌面干扰物 OpenAI `gpt-4o` 四物品验证（1 次通过 BFS 预检、4/4 零导航碰撞）：`cup`（153.9 s）、`medicinebox`（214.9 s）、`milk`（173.2 s）均 3 轮一次抓取通过，均耗时 180.7 s；`medicinebottle` 视觉选点准确（`u=400, v=160`）但位于右臂远端极限区（`grasp_x=0.356` 钳位 `0.352 m`，最佳 IK 误差 `0.0159 m`），已据此在 `llm_grasp_tools.py` 补齐对称有界小步前移（≤7 cm）与远端报错引导；含 `summary.json`、`results.json`、4 回合 `result.json`、`player_ready` 及 `player.log` |

---

## 三、当前状态速览

- **阶段二任务二验收（[20261208_0125_phase2-openai-delivery](runs/20261208_0125_phase2-openai-delivery/) + 手动 [20261208_0936_manual-openai-seed87-distractors](runs/20261208_0936_manual-openai-seed87-distractors/)）**：OpenAI `gpt-4o` 多模态工具调用闭环（`look`/`grasp`/`gripper`）自动化 12 轮连续回归 **11/12（91.67%）**、**12/12 零导航碰撞**（无干扰 **4/4**、有干扰 **7/8**，均达标）；叠加手动新种子 `seed=87` 有干扰 4 轮 **3/4**（`cup`/`medicinebox`/`milk` 全部 3 轮一次通过、4/4 零碰撞），合计 **14/16（87.5%）**，并已针对 `medicinebottle` 远端极限区 IK 失败补齐有界小步前移（≤7 cm）与远端报错引导，详见 [阶段二 OpenAI 工具调用抓取报告](reports/20261208_phase2-openai-tool-calling-grasp.md)。
- **阶段一前置验收（[20261207_2155_phase1-teleop-distractors](runs/20261207_2155_phase1-teleop-distractors/)）**：新增上肢 14 关节 + 笛卡尔 IK + 夹爪遥操作 `upper_body_teleop` 并实测零碰撞抓起水杯（抬升 `12.6 cm`）；新增桌面干扰物规划与 `--tabletop-distractors` / `set_distractors` 开关，连续 8 轮有干扰物 baseline 回归 **7/8（87.5%）**（`seed=42` 3/4、`seed=123` 4/4，均耗时 `184.6 s`，8/8 零碰撞），详见 [阶段一前置验收报告](reports/20261207_phase1-teleop-and-tabletop-distractors.md)。
- **最新无干扰物回归（[20261207_1502_phase2-replan-seed42](runs/20261207_1502_phase2-replan-seed42/) + [20261207_1519_phase2-replan-seeds-7-123-2026](runs/20261207_1519_phase2-replan-seeds-7-123-2026/) + 手动 [20261207_1710_manual-seeds-34-89](runs/20261207_1710_manual-seeds-34-89/)）**：纯骨架静态图（去除 4 组可移动家具 313 个烘焙占用格）+ 0.45 m 膨胀 BFS 布局预检 + ROS 双触发异步重规划，自动化 16 轮 **15/16（93.75%）**（详情见 [动态障碍与重规划分析](reports/20261207_dynamic-obstacles-and-replanning.md)），叠加手动新种子 `34/89` **2/3**（`seed=34, cup` 142.3 s、`seed=89, milk` 复跑 163.5 s），合计 **17/19（89.47%）**、**19/19 零碰撞**。
- **停步修复后累计（[20261206_1513_stop-fix-8rounds](runs/20261206_1513_stop-fix-8rounds/) 起共 6 批次 / 63 轮）**：通过 **60/63（95.24%）**，累计 3 次失败：1 次超轻药瓶抓取碰歪致放置掉落（`20261206_1513` 第 2 轮）、1 次离线 Grounding 误将药瓶框选为水杯被 SDK 拒抓（`20261207_1519` 第 4 轮）、1 次牛奶去程桌前刹停尾段航向回摆触发原地修正时漂移超限（`20261207_1710` 第 2 轮）。
- **待跟进项**：
  1. `seed=7, cup` 在桌前停靠精确（与历史通过轮次仅差 1.1 cm / 0.08°）的情况下，离线 RGB Grounding 单次检测误框邻近 `medicinebottle`（33.7 cm 偏移），后续可评估 `cup` 偏右摆放时的视觉 prompt 或单次重检策略。
  2. `seed=89, milk` 首轮去程桌前正常刹停尾段航向回摆至 `-6.26°`（`gait_amplitude` 归零后无反弹），触发原地有界航向修正时脚下漂移 `12.5 cm` 略超 `12 cm` 上限；同种子复跑一次停稳通过，后续可关注有界航向修正的漂移余量或入停角速度收敛。
  3. `seed=42` 药盒最慢 259.7 s（新布局三轮 221.2–226.0 s），距 300 s 上限余 40.3 s；搬运耗时仍有波动。
  4. 药瓶近几批全过；此前 [停步修复分析](reports/20261206_stop-velocity-cache-fix.md) 记录过超轻瓶抓取碰歪、放置掉落，后续扩大摆放范围时仍需观察。
