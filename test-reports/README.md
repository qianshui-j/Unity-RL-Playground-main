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
| 2026-12-08 | [OpenAI 有界前移与远端引导 16 轮实测](reports/20261208_openai-forward-adjust-16rounds.md) | `seed=87` 8 轮；新种子 `801`、`6965` 各 4 轮，全部开启桌面干扰物 | **11/16（68.75%）**、16/16 零导航碰撞，`seed=87` 药瓶 **2/2**；成功前移 `moved_forward=True` 为 **0 次**，第 15 轮 4 cm 前移请求实际位移 9.04 cm 后触发导航运动上限，新增机制尚未完成端到端验收 |
| 2026-12-08 | [OpenAI 递送加固候选：24 轮结果、停靠边界与回滚经验](reports/20261208_openai-hardening-lessons.md) | 九批预验证 24 个自然回合，另 2 轮中断；正式三种子 24 轮；另 2 批零场景启动失败 | 正式 **18/24（75%）**，药瓶 **2/6**；预验证 **11/24**。21 个载物末段停点合同通过，但 6 次预测残差超出配置范围。候选未达保留要求，已回滚到开始前 `b53b9fe` 并重建核验，保留首次里程碑 Unity 停步缓存修复与全部实验记录 |
| 2026-12-08 | [Santa 托盘药瓶落点内移 A/B](reports/20261208_medicinebottle-tray-x-ab.md) | 药瓶 A/B 12 轮，候选四物品回归 4 轮 | 放置 X 从 0.700 m 调到 0.735 m。首次开爪的瓶底净余量由 −1.14 至 −0.41 cm 变为 2.16 至 4.29 cm，候选 4/4 可测样本达标。完整递送对照 5/6、候选 3/6，四物品回归 4/4 |
| 2026-12-08 | [手动 `seed=42` 四轮复盘：旧版 Player 回弹、左下停靠与边缘落点](reports/20261208_manual-seed42-docking-and-edge-placement.md) | 手动 `seed=42` 4 轮 + 历史 11 批跨里程碑对照 | 实测 **3/4**（牛奶通过、药瓶返程失败）；定位 8/8 主停靠步态反弹峰值 **19.2–40.0**，系误启动 12/04 修复前旧 Player 所致；证实左下停靠早在 `868068d` 即存在且与重规划无关，水杯/药盒贴边主因为 OpenAI 抓持更深（+3.0–3.6 cm）叠加 `tool_map_x=0.700 m` 未同步内移 |

---

## 二、全部测试批次时间线（`runs/`，共 38 批次 / 233 个自然回合，另有 1 轮人工中断、1 轮软件中断；其中 2 批启动失败为 0 回合）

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
| 12/08 10:33–11:30 | [20261208_1028_openai-forward-adjust-16rounds](runs/20261208_1028_openai-forward-adjust-16rounds/) | `phase2-openai-forward-adjust` | **11/16** | cup×4, medicinebottle×4, medicinebox×4, milk×4 | `gpt-4o` + 桌面干扰物连续验证：`seed=87` **6/8**（药瓶 **2/2**）、新种子 `801` **3/4**、`6965` **2/4**；16/16 零导航碰撞、零夹爪环境接触，成功前移 0 次；第 15 轮 4 cm 前移请求实际位移 9.04 cm 后被导航上限终止。含 16 轮结果与四组件日志；详见[专题报告](reports/20261208_openai-forward-adjust-16rounds.md) |
| 12/08 13:40–13:50 | [20261208_1340_arrival-calibration](runs/20261208_1340_arrival-calibration/) | `arrival-diagnostic` | **0/2** | medicinebottle×1, medicinebox×1；另 cup×1 人工中断 | 修复过程诊断：药瓶支撑确认与静稳等待混用导致继续下探；药盒连续到达超时，末段仿真/墙钟比约 0.30。人工中断不计自然失败，不计正式 24 轮 |
| 12/08 13:53–14:06 | [20261208_1352_visible-calibration](runs/20261208_1352_visible-calibration/) | `arrival-calibration` | **4/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 支撑锁定修复后四物品通过，XY 模型关闭；采集空载/携物各 4 次停步，供候选模型标定。可见窗口不构成实时率稳定的证明 |
| 12/08 14:08–14:09 | [20261208_1408_arrival-model-validation](runs/20261208_1408_arrival-model-validation/) | `arrival-startup-failure` | **0 回合** | 未启动场景 | 设置 `arrival_xy_empty_model` 的 `ros2 param set` CLI 超过 25 s 超时，Player 与场景未启动；不计物理任务失败 |
| 12/08 14:10–14:11 | [20261208_1410_arrival-model-validation](runs/20261208_1410_arrival-model-validation/) | `arrival-startup-failure` | **0 回合** | 未启动场景 | 同一参数设置 CLI 再次超过 25 s 超时，Player 与场景未启动；单独保留启动证据，不计物理任务失败 |
| 12/08 14:13–14:21 | [20261208_1412_arrival-model-validation](runs/20261208_1412_arrival-model-validation/) | `arrival-candidate-v1` | **0/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 首版预测捕获区过窄，反复前后追点后超出速度适用域；4 次均确认物理停稳后失败，未作为已验收配置 |
| 12/08 14:23–14:33 | [20261208_1422_arrival-capture-v2](runs/20261208_1422_arrival-capture-v2/) | `arrival-candidate-v2` | **3/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 药瓶/药盒/水杯通过，返程径向误差 1.85–2.81 cm；牛奶位置先到而朝向仍差约 25°，触发反向保护并确认停稳后失败。后续曾试验提前航向收敛，仍未通过；本批不计正式 24 轮 |
| 12/08 14:41–14:48 | [20261208_1441_arrival-heading](runs/20261208_1441_arrival-heading/) | `arrival-heading-candidate` | **1/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 水杯通过；牛奶航向提前收敛但横向尚差 13 cm，药瓶返程与药盒去程速度域失败。零平移指令仍有物理漂移；后续仅空载试验侧向优先，载物恢复原接近方式。候选最终撤回 |
| 12/08 14:55–14:59 | [20261208_1454_arrival-lateral](runs/20261208_1454_arrival-lateral/) | `arrival-corridor-diagnostic` | **未完成** | milk×1 软件中断 | 侧移门禁拒绝后，候选诊断中的 NumPy 布尔值导致 JSON 序列化异常、导航服务退出；未进入抓取，其余三轮未启动。属于候选软件缺陷，单列中断；不计自然任务成败或正式 24 轮 |
| 12/08 15:02–15:04 | [20261208_1501_milk-corridor](runs/20261208_1501_milk-corridor/) | `arrival-corridor-diagnostic` | **0/1** | milk×1（seed=87） | 新鲜 map 走廊采样点 cost=254 触发拒绝，前向余量 31.34 cm 大于保留 10 cm；停止已确认，未进入抓取。该证据未证明门禁过保守或路径可安全通过；不计正式 24 轮 |
| 12/08 15:08–15:09 | [20261208_1507_milk-rectangle](runs/20261208_1507_milk-rectangle/) | `empty-arrival-prototype` | **0/1** | milk×1（seed=87） | 矩形走廊仍因新鲜 map 的 cost=254 采样点被拒，前向余量 28.95 cm 大于保留 10 cm；停止已确认，未抓取。空载候选未通过，原型已外存并从正式源码撤回；下一 pilot 关闭 empty 模型、仅验 loaded，不计正式 24 轮 |
| 12/08 15:17–15:30 | [20261208_1516_loaded-only-validation](runs/20261208_1516_loaded-only-validation/) | `loaded-only-candidate-v2` | **3/4 full；4/4 nav** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 既有去程（empty={}）+载物 XY v2；4 轮载物返程满足导航合同，径向误差 2.16–3.75 cm。药瓶支撑锁定后未静止，未开爪即失败，仍计完整递送失败；全部 owned 清理确认。本批不计正式 24 轮，导航与原 12 返程样本另附验证数据 |
| 12/08 15:32–16:41 | [20261208_1532_openai-hardening-24rounds](runs/20261208_1532_openai-hardening-24rounds/) | `openai-hardening-candidate` | **18/24** | cup×6, medicinebottle×6, medicinebox×6, milk×6 | `gpt-4o` + 桌面干扰物，87/801/6965 各 8 轮，分别 6/8、5/8、7/8；药瓶 2/6。三次静稳未开爪失败、一次返程重规划受阻、一次抓取接触故障后全开掉落（高度匹配旧回退）、一次几何受限且禁前移后耗尽尝试。候选已回滚；详见[经验教训与回滚报告](reports/20261208_openai-hardening-lessons.md) |
| 12/08 18:30–18:41 | [20261208_1828_medicinebottle-dock-2cm](runs/20261208_1828_medicinebottle-dock-2cm/) | `medicinebottle-dock-forward-2cm` | **1/3** | medicinebottle×3 | `seed=6965`、`gpt-4o`、桌面干扰开启，返程目标 X 从 0.40 m 调到 0.42 m。返程物理停稳 **2/3**，相对同种子历史停点平均前移 **2.14 cm**（历史 1 样本），1 轮在返程前失败，1 轮放置掉落。含逐轮结果和停稳对比核验 |
| 12/08 19:05–19:31 | [20261208_1903_seed42-eight-deliveries](runs/20261208_1903_seed42-eight-deliveries/) | `seed42-current-regression` | **8/8** | cup×2, medicinebottle×2, medicinebox×2, milk×2 | `seed=42`、`gpt-4o`、开启 5 件桌面干扰物，四种物品各跑两轮。milk 2/2、medicinebottle 2/2、medicinebox 2/2、cup 2/2。返程物理停稳 **8/8**，导航碰撞 0 次、夹爪环境接触 0 次。含逐轮结果、停稳位姿核验及核心日志 |
| 12/08 20:28–21:24 | [20261208_2020_bottle-tray-x-ab](runs/20261208_2020_bottle-tray-x-ab/) | `medicinebottle-tray-x-ab` | **12/16** | medicinebottle×13, milk×1, medicinebox×1, cup×1 | `seed=42/6965`、`gpt-4o`、开启桌面干扰物。对照 5/6、候选 3/6，进入放置后各为 5/5、3/4。候选首次开爪瓶底净余量 2.16–4.29 cm，四物品回归 4/4。见[对比报告](reports/20261208_medicinebottle-tray-x-ab.md) |
| 12/08 21:59–22:14 | [20261208_2159_manual-seed42-4rounds](runs/20261208_2159_manual-seed42-4rounds/) | `manual-seed42-diagnostic` | **3/4** | milk×1, medicinebottle×1, cup×1, medicinebox×1 | 手动 `seed=42`、`gpt-4o` 四物品回归（0 碰撞、0 夹爪环境接触）：`milk`（177.4 s，2.7 cm）、`cup`（167.7 s，5.6 cm）、`medicinebox`（247.2 s，6.1 cm）通过，`medicinebottle` 返程停靠时因误启动 12/04 修复前旧版 Player 触发停步步态反弹（`ga: 5.25→36.58`、机身甩偏 `-18.37°`）导致原地修正漂移超限失败；8/8 主停靠均检测到步态反弹（19.2–40.0）。含 `summary.json`、`results.json`、`gait-report.json`、`player_ready`、4 回合 `result.json` 与核心日志；详见[复盘报告](reports/20261208_manual-seed42-docking-and-edge-placement.md) |

---

## 三、当前状态速览

- **手动 `seed=42` 4 轮复盘（[2159 批次](runs/20261208_2159_manual-seed42-4rounds/)）**：**3/4 通过**（牛奶/水杯/药盒通过，药瓶返程失败）。实证定位该批误启动了 12/04 修复前旧版 Unity Player（无桌面干扰物、8/8 主停靠出现 `19.2–40.0` 步态反弹）；跨批次对照确认左下停靠早在 `868068d` 即已存在且与动态重规划无关，而水杯/药盒贴边落点主因是 OpenAI 抓持深度比原 SDK 深 3.0–3.6 cm 且 `tool_map_x=0.700 m` 未同步内移。[复盘报告](reports/20261208_manual-seed42-docking-and-edge-placement.md)
- **药瓶落点内移实测**。候选 `0.735 m` 的 4 个首次开爪样本均达到 1.5 cm 瓶底余量。A/B 内有一次候选撤手后未确认托盘支撑的失败。四物品回归 4/4。[对比报告](reports/20261208_medicinebottle-tray-x-ab.md)
- **此前加固候选验证未达保留要求**：[1532 批次](runs/20261208_1532_openai-hardening-24rounds/)完成 24 轮，**18/24（75%）**；87、801、6965 分别 **6/8、5/8、7/8**。水杯 5/6、药瓶 2/6、药盒 5/6、牛奶 6/6。六次失败均保留，没有用补跑替换；见[经验教训与回滚报告](reports/20261208_openai-hardening-lessons.md)。
- **1532 批次的加固候选已回滚到 `b53b9fe`，WSL 原源码重建与哈希核验通过**。该批的 HTTP、Carry、XY 模型、精调核算与药瓶门禁等候选已撤下。首次里程碑的 Unity 停步速度缓存修复和之后已提交的历史功能继续保留。[回滚记录](runs/20261208_1532_openai-hardening-24rounds/rollback/verification.json) · [Unity 停步速度缓存修复](reports/20261206_stop-velocity-cache-fix.md)
- **预验证单列**：九批共有 24 个自然回合，完整任务 **11/24**，另 1 轮人工中断、1 轮候选软件中断；1408、1410 参数设置超时，场景未启动，均为 0 回合。[1516](runs/20261208_1516_loaded-only-validation/)的 **载物导航 4/4、完整任务 3/4** 说明导航合同通过不能替代任务验收。
- **正式停靠与异常路径分别评价**：[1532 物理审计](runs/20261208_1532_openai-hardening-24rounds/physics/verification.json)的 21 个载物末段停点合同全部通过，平均后偏 1.52 cm、左偏 2.05 cm、径向 2.67 cm；但 6/21 预测残差越界，最大超出配置范围 11.23 mm。79 次 HTTP 请求均正常完成，Carry 故障恢复没有自然触发，不能据此宣称异常路径已实测修复。
- **原 1028 证据继续有效**：12 个返程停稳终点全部后左，平均后偏 4.10 cm、左偏 5.92 cm；原第 5 轮是抓取成功后的反馈过期，第 6、10 轮取消的网络原因仍未确定。原第 15 轮实际平面位移约 9.04 cm，主要来自横向漂移；前移成功样本仍为 0。原 [16 轮报告](reports/20261208_openai-forward-adjust-16rounds.md)及数据保留，细化判断见本轮报告。
- **后续重新实施的重点**：所有故障退出分支的持物安全、空载与载物各自的物理运动适用域、药瓶支撑后的角运动和实际脱夹。零平移指令不保证无漂移，0.8 s 开度保持不等于开爪减速，3 s 墙钟不等于 3 s 仿真演化；安全拒绝和完整任务成功应分别验收。
