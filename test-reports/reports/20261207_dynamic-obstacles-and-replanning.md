# 可移动家具布局泛化与双触发动态重规划回归

## 一、背景与改动范围

此前静态地图将可移动家具烘焙为固定占用格，且 `Chair` 勾选了 `Batching Static`；ROS 侧 [executor.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/navigation/executor.py) 仅在收到新目标时调用一次 `ComputePathToPose`，无法在家具换位后消除旧位置“幽灵障碍物”或在中途实时绕障。

本次分两阶段完成闭环改造（均不改动 `src/x2_grasp` 105 个上游 SDK 文件）：

1. **阶段一（Unity 端静态/动态解耦 + 可达性预检）**：
   - 将可行走区域内的 4 组家具标记为 [MovableObstacleItem](../../GeWu-X2/Assets/Scripts/Simulation/Competition/MovableObstacleItem.cs)（`chair_0`、`trashcan_0` 含盖 `3`、`trashcan_1` 含盖 `3 (1)`、`laundry_basket_0` 含子网格 `0`/`1`），清除全部 `StaticEditorFlags`（并在打包处理器中兜底清理）；保留 `Chair (1)` 固定在封闭隔间内（老人 `santa` 就座位置）。
   - 重新导出并成对更新 ROS 与 Unity `AimdkMaps` 静态骨架图（`id=1, version=2`，`82×122`，`0.05 m/cell`，`imageSha256: b970bb52e9dd43bf4ca7ada4e301f2cb63e6eceea50059144465d68c43cf746a`），占用格由 `1520` 降至 `1207`（移除 `313` 个幽灵障碍格）。
   - 增强 [UnityPhysicsObstaclePublisher](../../GeWu-X2/Assets/Scripts/Simulation/Sensors/UnityPhysicsObstaclePublisher.cs)：水平射线 `180 -> 360`（1° 间隔），新增 `-0.55 m` 低位射线（离地约 `0.15 m`）。
   - 新增纯逻辑规划器 [ObstacleLayoutPlanner](../../GeWu-X2/Assets/Scripts/Simulation/Competition/ObstacleLayoutPlanner.cs)：`seed == 42` 保持原位基线；非 42 种子基于独立哈希流逐件增量采样并执行 `0.45 m` 膨胀 BFS（含 O(delta) 回滚与未膨胀视线检查），保证出生点、退离净空点、4 个桌前停靠点与返程点全连通。
   - 操作接口 [CompetitionWebSocketServer](../../GeWu-X2/Assets/Scripts/Simulation/Transport/CompetitionWebSocketServer.cs) 新增 `obstacle_layout_valid`、`obstacle_layout_attempts` 与 `obstacle_positions_unity` 字段（文档见 [operator.md](../../Sim2Real/sim/docs/interfaces/operator.md)）。
2. **阶段二（ROS 端双触发异步重规划）**：
   - 在 [executor.py](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/navigation/executor.py) 中订阅 `/global_costmap/costmap`，在巡航段（`TARGET`/`TRANSIT`）实现**周期重规划（默认 1.5 s，后台异步不停车）**与**前方阻挡即刻重规划（前视 1.8 m，触发时先发零速制动再异步绕行，目标周围 0.45 m 忽略桌沿射线抖动）**。
   - 通过独立异步状态隔离 `self.current_handle`，并在起步转身（`departure_turn`）、连续桌前到达（`transit_arrival_active`）、精停区（`parking_region`）、倒车起步与剩余距离 `< 0.75 m` 时自动门控禁止切路径；切换采用滞回规则（`blocked_detour` / `lower_obstacle_cost` / `shorter_path`）防振荡；阻挡重规划失败时触发一次 `ClearEntireCostmap` 恢复，连续失败 3 次按 `NavigationStatus.FAILED` 干净退出。
   - 在 [override.yaml](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/config/navigation/override.yaml) 显式配置 6 项 `path_replan_*` 参数，在 [nav2.yaml](../../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/config/navigation/nav2.yaml) 将 `global_costmap` 的 `update_frequency`（`2.0 -> 5.0`）与 `publish_frequency`（`1.0 -> 5.0`）提升至 5 Hz。

## 二、测试环境与自动化单测

- **基准提交**：`02c07d4e3357cb1a5947e9c22df4067470ebfd00`（含阶段一、二未提交改动）。
- **Player 程序集 SHA-256**：`D020CBF4E861757B929429D8E7A8E281EC217B7462B354B2C405220AA9B50D78`（增量构建于仓库外 `E:\X02Run\`）。
- **运行栈**：Windows Unity Player + WSL2 Ubuntu 22.04 ROS 2 Humble + 离线 RGB 检测器；RGB `640×360`、深度 `640×400`、`3 Hz`、仿真倍速 `1`。
- **单测与源码校验**：
  - `python -m unittest discover -s GeWu-X2/Tools/Maps/tests -v`：**2/2 通过**。
  - Unity EditMode（`ObstacleLayoutPlannerTests` 等 5 个测试集）：**43/43 通过**。
  - WSL2 `verify_source.py`：**105 个 SDK 文件 + 10 个仿真资源校验通过**。
  - WSL2 ROS pytest：全量 `test/navigation/` + `test_configuration.py` **883/883 通过**；第 2149 行折行适配 100 列后重新 `colcon build` 并复跑安装态 `test_path_replan.py`（19 用例）+ `test_static_map_configuration.py` + `test_configuration.py` **41/41 通过**。（环境未安装 `ruff`，已人工核验新增/改动文件均为 LF 换行且行宽 ≤ 100 列。）

## 三、各种子家具实际摆放核对

所有非基线种子均在 `attempts=1` 一次通过 `0.45 m` 膨胀全图可达性预检（`obstacle_layout_valid=true`）；下表列出相对 `seed=42` 原位的水平位移与偏航角变化（Unity 坐标 `[x, z]`，单位 m）：

| 家具 ID | `seed=42`（基线） | `seed=7`（位移 / Δyaw） | `seed=123`（位移 / Δyaw） | `seed=2026`（位移 / Δyaw） |
|---|---|---|---|---|
| `chair_0` | `(-1.179, -0.367)` 180.0° | `(+0.354, +0.787)`（1.919 m / -14.5°） | `(+0.149, +0.866)`（1.812 m / -120.1°） | `(-1.922, -0.994)`（0.972 m / +20.0°） |
| `laundry_basket_0` | `(+0.332, -1.152)` 230.5° | `(-2.133, -0.818)`（2.487 m / +72.7°） | `(-0.139, -0.037)`（1.210 m / +54.6°） | `(+0.312, +1.074)`（2.226 m / -153.4°） |
| `trashcan_0` | `(-0.087, +0.017)` 122.6° | `(+0.629, -0.812)`（1.095 m / -112.0°） | `(-1.985, -1.201)`（2.255 m / +95.4°） | `(+0.189, -1.246)`（1.293 m / +15.2°） |
| `trashcan_1` | `(+1.286, -0.347)` 122.6° | `(-1.555, -1.214)`（2.971 m / +31.6°） | `(-0.865, -0.294)`（2.152 m / -102.7°） | `(+0.765, -0.292)`（0.524 m / +28.7°） |

## 四、端到端物理回归结果

归档批次：
- 批次 1（原位基线去静态烘焙验证）：[20261207_1502_phase2-replan-seed42](../runs/20261207_1502_phase2-replan-seed42/summary.json)（`seed=42`，4 轮）
- 批次 2（新家具布局泛化验证）：[20261207_1519_phase2-replan-seeds-7-123-2026](../runs/20261207_1519_phase2-replan-seeds-7-123-2026/summary.json)（`seed=7, 123, 2026`，12 轮）

### 1. 与历史烘焙静态图批次对照

| 批次 / 种子 | 静态图 | 通过率 | 导航碰撞 | 牛奶 | 药瓶 | 药盒 | 水杯 | 通过轮均耗时 |
|---|---|---:|---:|---|---|---|---|---:|
| 历史 [seed=42（12 轮）](../runs/20261207_0846_four-scenes-12/summary.json) | 含家具烘焙 | 12/12 | 0 | 3/3，178.2 s | 3/3，164.9 s | 3/3，246.7 s | 3/3，156.9 s | 186.7 s |
| 历史 [seed=7（12 轮）](../runs/20261207_0956_seed-placement-24/summary.json) | 含家具烘焙 | 12/12 | 0 | 3/3，177.2 s | 3/3，164.9 s | 3/3，244.3 s | 3/3，157.6 s | 186.0 s |
| 历史 [seed=123（12 轮）](../runs/20261207_0956_seed-placement-24/summary.json) | 含家具烘焙 | 12/12 | 0 | 3/3，173.7 s | 3/3，166.5 s | 3/3，231.5 s | 3/3，157.8 s | 182.4 s |
| **本次 `seed=42`（4 轮）** | 纯骨架 v2 | **4/4** | **0** | 1/1，181.3 s | 1/1，165.5 s | 1/1，259.7 s | 1/1，158.9 s | **191.34 s** |
| **本次 `seed=7`（4 轮）** | 纯骨架 v2 | **3/4** | **0** | 1/1，177.7 s | 1/1，148.9 s | 1/1，221.2 s | 0/1，300.0 s* | **182.60 s** |
| **本次 `seed=123`（4 轮）** | 纯骨架 v2 | **4/4** | **0** | 1/1，184.1 s | 1/1，160.6 s | 1/1，226.0 s | 1/1，147.7 s | **179.61 s** |
| **本次 `seed=2026`（4 轮）** | 纯骨架 v2 | **4/4** | **0** | 1/1，184.2 s | 1/1，164.3 s | 1/1，221.3 s | 1/1，153.0 s | **180.71 s** |

- 合计 **15/16（93.75%）** 整轮任务通过，**16/16（100%）** 导航到桌成功且 **0 碰撞**。
- 新布局批次 11 轮通过均耗时 **180.83 s**（略快于历史烘焙图基线 `186.7 s` 与 `184.2 s`）；`seed=42` 原位在移除静态烘焙后需中途实时绕开处于走廊中部的原位椅子/垃圾桶，均耗时 `191.34 s`（+4.6 s）。

### 2. 逐轮重规划遥测统计

16 轮共执行 **742 次**滞回保路判定（`hysteresis_kept_current`），实际切路径 **27 次**（其中 `blocked_detour` 23 次、`shorter_path` 3 次、`lower_obstacle_cost` 1 次），无路径往复振荡；`seed=42 / medicinebottle` 出现 1 次 `blocked_failure`（Nav2 status 6），通过 `ClearEntireCostmap` 自动恢复并顺利完成递送。

| 批次 | 轮次 | 种子 | 目标 | 结果 | 时长 (s) | 碰撞 | 里程 (m) | 切路径 | 切换原因 / 关键计数 |
|---|---:|---:|---|---|---:|---:|---:|---:|---|
| 批次 1 | 1 | 42 | `milk` | PASS | 181.30 | 0 | 18.986 | 5 | `blocked_detour`×5（滞回保路 36，候选阻挡 9） |
| 批次 1 | 2 | 42 | `medicinebottle` | PASS | 165.52 | 0 | 19.996 | 5 | `blocked_detour`×4 + `lower_obstacle_cost`×1；`blocked_failure`×1 自愈（滞回 37） |
| 批次 1 | 3 | 42 | `medicinebox` | PASS | 259.68 | 0 | 21.257 | 4 | `blocked_detour`×4（滞回 82，候选阻挡 9） |
| 批次 1 | 4 | 42 | `cup` | PASS | 158.85 | 0 | 19.622 | 3 | `blocked_detour`×3（滞回 35，候选阻挡 8） |
| 批次 2 | 1 | 7 | `milk` | PASS | 177.74 | 0 | 17.383 | 1 | `blocked_detour`×1（滞回 47） |
| 批次 2 | 2 | 7 | `medicinebottle` | PASS | 148.91 | 0 | 17.126 | 1 | `blocked_detour`×1（滞回 34） |
| 批次 2 | 3 | 7 | `medicinebox` | PASS | 221.16 | 0 | 18.016 | 1 | `blocked_detour`×1（滞回 60） |
| 批次 2 | 4 | 7 | `cup` | **FAIL*** | 300.00 | 0 | 7.984 | 1 | `blocked_detour`×1（滞回 14；见下节根因） |
| 批次 2 | 5 | 123 | `milk` | PASS | 184.13 | 0 | 19.483 | 0 | 无切换（滞回 50，候选阻挡 2） |
| 批次 2 | 6 | 123 | `medicinebottle` | PASS | 160.61 | 0 | 18.906 | 0 | 无切换（滞回 42，候选阻挡 1） |
| 批次 2 | 7 | 123 | `medicinebox` | PASS | 226.01 | 0 | 19.935 | 1 | `shorter_path`×1（滞回 66，候选阻挡 4） |
| 批次 2 | 8 | 123 | `cup` | PASS | 147.68 | 0 | 17.998 | 1 | `shorter_path`×1（滞回 38） |
| 批次 2 | 9 | 2026 | `milk` | PASS | 184.17 | 0 | 18.406 | 1 | `shorter_path`×1（滞回 49） |
| 批次 2 | 10 | 2026 | `medicinebottle` | PASS | 164.30 | 0 | 18.183 | 1 | `blocked_detour`×1（滞回 42） |
| 批次 2 | 11 | 2026 | `medicinebox` | PASS | 221.35 | 0 | 18.898 | 1 | `blocked_detour`×1（滞回 68） |
| 批次 2 | 12 | 2026 | `cup` | PASS | 153.04 | 0 | 17.935 | 1 | `blocked_detour`×1（滞回 42） |

完整逐轮明细见 [批次 1 results.json](../runs/20261207_1502_phase2-replan-seed42/results.json) 与 [批次 2 results.json](../runs/20261207_1519_phase2-replan-seeds-7-123-2026/results.json)。

## 五、唯一失败轮次（`seed=7, cup`）根因定位

`20261207_1519_phase2-replan-seeds-7-123-2026` 第 4 轮（`seed=7, cup`）在 `sim=479.58 s` 零碰撞完成桌前单次停稳后，于 `sim=481.13 s` 被 `x2_grasp` SDK 拒抓（随后 Unity 等待至 300 s 超时）：
> `桌前实际停车位置未通过原 SDK 抓取检查：API画框目标不可达（抓取点=[0.344, 0.043, 0.145]，视觉目标=[0.454, 0.043, 0.150]）：抓取点 Y=0.043 比右臂可达上限 -0.10 更靠中线`

提取原始 `events.jsonl` 中 `navigation_diagnostics`、`targets` 与 `grasp_handoff` 对比历史 [20261207_0956_seed-placement-24](../runs/20261207_0956_seed-placement-24/results.json) 同种子轮次：

| 轮次（`seed=7, cup`） | 停靠 ROS 位姿 `(x, y, yaw)` | Grounding `map_target` ROS `(x, y, z)` | `base_link` 视觉向量 | 结果 |
|---|---|---|---|---|
| 历史 ep4（0956 批） | `(0.6074, -1.9037, -89.45°)` | `(0.3325, -2.3369, 0.810)`（命中 `cup`） | `[0.430, -0.276, 0.165]` | PASS |
| 历史 ep8（0956 批） | `(0.6079, -1.9096, -92.06°)` | `(0.3300, -2.3390, 0.819)`（命中 `cup`） | `[0.439, -0.262, 0.174]` | PASS |
| 历史 ep12（0956 批） | `(0.6093, -1.9073, -93.92°)` | `(0.3330, -2.3376, 0.809)`（命中 `cup`） | `[0.446, -0.249, 0.164]` | PASS |
| **本次 ep4（1519 批）** | **`(0.6020, -1.9129, -89.37°)`** | **`(0.6505, -2.3659, 0.795)`（误框 `medicinebottle`）** | **`[0.454, +0.042, 0.150]`** | **FAIL** |

- `seed=7` 桌面上两件物品真值坐标（与历史 0956 批完全一致）：`cup`（`targets[0]`）为 ROS `(0.3133, -2.3733, 0.773)`，`medicinebottle`（`targets[1]`）为 ROS `(0.6535, -2.3874, 0.773)`。
- 本次导航停靠与历史通过的 ep4 仅相差 **Δx = -5.4 mm、Δy = -9.2 mm（平面 1.07 cm）、Δyaw = +0.08°**，且与 `seed=42/123/2026` 通过轮次停靠位姿（`x ∈ [0.599, 0.606]`、`yaw ∈ [-91.6°, -89.4°]`）完全一致。
- 4 组移动家具在 `seed=7` 中均位于机器人背后 `1.56–4.3 m` 处，不在面朝 `+X` 桌面时的相机视野内。
- **结论**：失败原因为**离线 RGB Grounding 单次检测（`attempt 1/1`）误将邻近的 `medicinebottle`（误差 2.2 cm）框选为 `cup`（偏离真值 33.7 cm）**，随后被未改动的 SDK 右臂可达性检查拦截；**与阶段一家具布局及阶段二动态重规划无关**。因此本轮未对 `executor.py` 或 `delivery.py` 做范围外改动，后续可单独评估 `cup` 在偏右摆放（`seed=7` 相对 `123`/`2026` 偏右 6.6 cm）时的视觉 prompt/重试策略。

## 六、归档说明

两批均仅归档轻量结构化结果与核心运行日志（单文件最大 `player.log` 分别为 `1.02 MB` 和 `2.31 MB`，合计 `4.66 MB`，未超过 5 MB/20 MB 阈值），`events.jsonl` 与 Windows Player 构建产物保留在仓库外运行目录。
