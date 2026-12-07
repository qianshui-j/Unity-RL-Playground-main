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

---

## 二、全部测试批次时间线（`runs/`，共 15 批次 / 95 轮）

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

---

## 三、当前状态速览

- **最新回归（[20261207_0956_seed-placement-24](runs/20261207_0956_seed-placement-24/)）**：种子 7、123 各 12 轮，四物品各 3 轮，Unity 与 ROS 均确认成功，合计 **24/24（100%）**；整轮平均用时 184.2 秒。此前 [种子 42 的 12 轮](runs/20261207_0846_four-scenes-12/)亦为 12/12。
- **待跟进项**：
  1. 药盒新增两种子均为 3/3，但本批最慢一轮耗时 257.3 秒，距 300 秒上限 42.7 秒；搬运耗时仍有波动。
  2. 药瓶在两种新增摆放下各为 3/3；此前 [停步修复分析](reports/20261206_stop-velocity-cache-fix.md) 记录过超轻瓶抓取碰歪、放置掉落，后续扩大摆放范围时仍需观察。
