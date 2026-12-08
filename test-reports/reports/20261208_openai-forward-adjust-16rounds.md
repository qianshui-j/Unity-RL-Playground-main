# OpenAI `gpt-4o` 有界前移与远端引导：桌面干扰物 16 轮实测

## 一、测试条件与构建核查

- **版本**：提交 `b53b9fe` 的 [llm_grasp_tools.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/workflow/llm_grasp_tools.py)。同步至 WSL `~/x02-sim` 后，关键文件逐字节一致；增量构建输出 `Verified 105 SDK files and 10 simulation resources`，`eldercare_delivery` 1/1 编译通过；`test_llm_grasp.py` 定向 pytest **6/6** 通过。
- **运行条件**：同一次独立 Player 会话，全部 16 轮开启 `--tabletop-distractors`，ROS 域 `70`，离线检测器端口 `18766` 仅用于启动健康检查，抓取后端为 OpenAI `gpt-4o`。固定种子 `87` 跑四物品各两轮；测试前随机固定的新种子为 `801`、`6965`，各跑四物品一轮。测试时间为 **2026-12-08 10:33:50–11:30:16（北京时间）**。
- **状态门禁**：[启动自检](../runs/20261208_1028_openai-forward-adjust-16rounds/player_ready_preflight.json) 为 `passed=true`、`hardware_ready=true`、`owner=""`。每轮结束后等待 Unity `Ready`，`episode_id` 从 1 到 16 逐轮递增，最后复位到 17；详见 [progress.jsonl](../runs/20261208_1028_openai-forward-adjust-16rounds/progress.jsonl)。
- **数据**：[本批次目录](../runs/20261208_1028_openai-forward-adjust-16rounds/)包含 [summary.json](../runs/20261208_1028_openai-forward-adjust-16rounds/summary.json)、[results.json](../runs/20261208_1028_openai-forward-adjust-16rounds/results.json)、16 个逐轮 `result.json` 与四组件核心日志。含逐帧事件的大体积原始数据保留在仓库外 WSL 运行目录，未归档。

## 二、通过率、碰撞与耗时

| 种子 | 轮次 | 通过 | 备注 |
|---:|---:|---:|---|
| `87` | 8 | **6/8** | `medicinebottle` **2/2**；牛奶臂反馈过期、水杯抓取等待取消各 1 轮 |
| `801` | 4 | **3/4** | 药瓶首次闭爪未抓稳，正向偏移被拒后抓取等待取消 |
| `6965` | 4 | **2/4** | 药瓶释放时掉落；药盒前移调整触发导航运动上限失败 |
| **合计** | **16** | **11/16（68.75%）** | `cup` 3/4、`medicinebottle` 2/4、`medicinebox` 3/4、`milk` 3/4 |

16 轮的**导航碰撞总数为 0**，夹爪环境接触计数总数也为 **0**。`detector.log` 仅有一行启动就绪信息（48 字节），四组件核心日志未记录 `POST /detect` 或 Grounding DINO 推理调用。整轮耗时按 Unity `elapsed_sec` 计，**全轮平均 208.61 秒、最大 300.03 秒**；11 个通过轮平均 **180.49 秒**、最大 **239.47 秒**。13 轮有完整抓取结果，其抓取段平均 **16.85 秒**、最大 **26.68 秒**；这 13 轮记录了 **68,465 tokens**，平均 **5,266.5 tokens/轮**。第 6、10、15 轮抓取提前异常退出，完整抓取耗时和 token 用量未落盘，不能计作 0。

## 三、16 轮逐轮结果

| 轮次 | 种子 | 目标 | 结果 | 整轮秒数 | 抓取秒数 | Tokens | 关键观察 |
|---:|---:|---|---|---:|---:|---:|---|
| [01](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-01-s87-medicinebottle/result.json) | 87 | `medicinebottle` | **PASS** | 150.95 | 15.51 | 4,226 | 3 次工具调用一次抓稳 |
| [02](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-02-s87-medicinebottle/result.json) | 87 | `medicinebottle` | **PASS** | 155.53 | 15.36 | 4,383 | 3 次工具调用一次抓稳 |
| [03](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-03-s87-cup/result.json) | 87 | `cup` | **PASS** | 160.28 | 18.78 | 9,613 | 首次误点远背景，`look()` 后重新选点通过 |
| [04](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-04-s87-medicinebox/result.json) | 87 | `medicinebox` | **PASS** | 214.85 | 14.68 | 4,220 | 3 次工具调用一次抓稳 |
| [05](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-05-s87-milk/result.json) | 87 | `milk` | **FAIL** | 300.03 | 15.02 | 4,331 | 已抓稳，返程阶段臂反馈过期 |
| [06](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-06-s87-cup/result.json) | 87 | `cup` | **FAIL** | 300.00 | — | — | `look()` 后等待 API 响应时抓取被取消 |
| [07](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-07-s87-medicinebox/result.json) | 87 | `medicinebox` | **PASS** | 218.24 | 14.95 | 4,221 | 3 次工具调用一次抓稳 |
| [08](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-08-s87-milk/result.json) | 87 | `milk` | **PASS** | 186.40 | 15.20 | 4,344 | 3 次工具调用一次抓稳 |
| [09](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-09-s801-cup/result.json) | 801 | `cup` | **PASS** | 154.46 | 15.29 | 4,411 | 5 件桌面干扰物，一次抓稳 |
| [10](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-10-s801-medicinebottle/result.json) | 801 | `medicinebottle` | **FAIL** | 300.01 | — | — | 未抓稳；正向 `x_offset_m` 被拒，随后抓取等待取消 |
| [11](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-11-s801-medicinebox/result.json) | 801 | `medicinebox` | **PASS** | 239.47 | 19.44 | 4,363 | 本批次通过轮最慢 |
| [12](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-12-s801-milk/result.json) | 801 | `milk` | **PASS** | 166.46 | 17.27 | 4,347 | 3 次工具调用一次抓稳 |
| [13](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-13-s6965-cup/result.json) | 6965 | `cup` | **PASS** | 159.58 | 26.68 | 11,303 | 首次闭爪未抓稳，重看重抓后通过 |
| [14](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-14-s6965-medicinebottle/result.json) | 6965 | `medicinebottle` | **FAIL** | 152.30 | 15.51 | 4,365 | 抓取与返程完成，释放时目标掉落 |
| [15](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-15-s6965-medicinebox/result.json) | 6965 | `medicinebox` | **FAIL** | 300.01 | — | — | 前移调整实际运动 9.04 cm，导航保护报错 |
| [16](../runs/20261208_1028_openai-forward-adjust-16rounds/rounds/round-16-s6965-milk/result.json) | 6965 | `milk` | **PASS** | 179.22 | 15.40 | 4,338 | 3 次工具调用一次抓稳 |

第 5、6、10、15 轮在 ROS 提前失败后，Unity 仍运行至 300 秒终态；表中整轮时间包含这段等待。它们不能用 ROS 报错出现时刻代替 Unity 整轮耗时。

## 四、新增前移机制与远端报错核查

**成功返回 `moved_forward=True`：0/16 轮。** 四轮药瓶中，`seed=87` 两轮通过，但抓取选点分别为 `(400,240)` 与 `(400,160)`，规划末端 `x=0.3437/0.3404 m`，均无需前移；因此这两次通过不能归因于新增前移机制。16 轮中没有被工具结果记录的 `IK failed`，也没有成功前移后的 `look() → grasp() → gripper()` 链路可供验收。

**第 15 轮确有一次前移请求，但执行失败。** 在 `look()` 后，导航请求 `697273` 使用 `GRASP_ADJUST`：诊断首样本位姿为 `(0.0557, -2.1159, -3.0971)`，目标为 `(0.0157, -2.1174, -3.0972)`，沿机器人朝向请求约 **4.00 cm** 前移。末样本位姿为 `(0.0247, -2.2008, -3.0610)`；相对首样本的**前向投影 3.47 cm、横向漂移 8.34 cm、平面总位移 9.04 cm**。导航器的 `grasp_adjust_max_motion=0.08 m` 在报告 `0.090 m` 时终止请求，ROS 错误为 `Grasp adjustment exceeded its motion limit: 0.090 m.`。工具调用因异常未返回结果，也未记录触发前 `grasp_x`、IK 最佳误差或 `moved_forward=True`；无法仅凭该结果判断是轻微越界分支还是远端 IK 分支。**请求步长和实测前向投影均未超过 7 cm，但平面总位移超过 7 cm 且触发了导航保护；成功前移后的累计 7 cm 预算仍无端到端样本可验。** 该轮导航碰撞与夹爪环境接触均为 0，且未进入后续重看与抓持。

| 轮次 | 运行时远端反馈 | 模型后续行为 |
|---:|---|---|
| 03 `cup` | 首次 `(u,v)=(560,240)` 对应 `grasp_x=0.508 m`，远超过 `0.36 m` 上界；提示检查背景或远边并禁止正向 `x_offset_m` | 模型重新 `look()`，改选 `(480,240)`，未叠加正向偏移，最终通过 |
| 10 `medicinebottle` | 首次抓取规划 `x=0.3384 m`，闭爪未形成物理持有；重看后模型给 `x_offset_m=+0.010 m`，使规划 `grasp_x=0.3692 m`，工具拒绝并提示移除正向偏移 | 拒绝后等待下一次 API 响应时被取消，无后续重试可供观察 |

两条已记录的超距错误均给出“过远/右臂可达边界”语义，并阻止继续执行过远抓取；但**运行时均未出现精确字样 `Target is TOO FAR`**（第 10 轮使用 `Target is too far`）。模型在第 10 轮确实尝试过一次正向偏移，保护逻辑将其拦截；拒绝后的模型行为因取消而未知。专门的远端 IK 失败引导文案在本批次未被触发，不能据此判定已完成端到端验证。

## 五、失败轮次定位

| 轮次 | 阶段与直接证据 | 定位与边界 |
|---:|---|---|
| 05 `seed=87, milk` | `grasp` 规划 `x=0.3100 m`，3 次工具调用确认物理持有；`returning` 阶段报 `AimDK arm feedback is stale` | 臂关节反馈超过代码的 0.5 秒新鲜度门槛，返程中止；结果未证明反馈中断的外部成因，碰撞/夹爪接触均为 0 |
| 06 `seed=87, cup` | `picking` 阶段 `look()` 成功后报 `OpenAI grasp canceled while awaiting API response` | 取消由抓取代理健康检查路径触发；结果快照显示 Unity `running`，缺少可确认的网络或状态变化根因，无 `grasp_x` 可报告 |
| 10 `seed=801, medicinebottle` | `picking` 阶段首次规划 `x=0.3384 m`、闭爪未持有；第二次 `x_offset_m=+0.010` 被 `grasp_x=0.3692 m` 超距保护拒绝；随后等待取消 | 正向偏移保护有效，但本轮因后续取消失败；原始事件中记录的 Unity 竞争状态均为 `running`，无法确定取消健康检查为何短暂判为不健康 |
| 14 `seed=6965, medicinebottle` | `releasing` 阶段裁判报 `target dropped: MedicineBottle`；抓取规划 `x=0.2962 m`，递送距离 `0.325 m`，托盘支撑为假、瓶体倾斜 `143.1°` | 释放稳定性失败，非导航碰撞或夹爪环境碰撞；本轮未触发前移 |
| 15 `seed=6965, medicinebox` | `picking` 阶段请求 4 cm 朝前调整，导航测得 9.04 cm 位移并报 `0.090 m` 运动上限 | 横向漂移导致 `GRASP_ADJUST` 保护失败；工具未返回，因此无可核对的抓取选点与 IK 误差 |

当前最明确的新增机制实测结果是：一次 4 cm 前移目标因横向漂移在 9.04 cm 实际位移时被导航保护终止，后续应优先定位这段 `GRASP_ADJUST` 轨迹，再重复能稳定触发前移的端到端样本。

## 六、归档与退出核查

本批次归档 **24 个文件、4,078,632 字节**，最大单文件 `player.log` **3,044,379 字节**，低于单文件 5 MB、总计 20 MB 警戒线；无 `events.jsonl`、录包、媒体、临时脚本或 `.pid`。对归档候选文件的密钥模式、`data:image` 与长 base64 串扫描均为 0 命中。按 **D → Player → B → A** 顺序退出后，本批次进程 PID 均已结束，`17447`、`18765`、`18766` 无连接残留。项目源码和 Unity 裁判未修改，也未执行 `git push`。
