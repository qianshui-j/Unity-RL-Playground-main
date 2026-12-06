# Workspace Agent Guidelines

本仓库包含 `GeWu-X2/`（Unity 编辑器工程）、`Sim2Real/sim/`（仿真 Player + ROS 2）、`Sim2Real/real/`（真机 ROS 2）以及 `test-reports/`（受 Git 追踪的轻量化测试报告归档）。子目录内的 `AGENTS.md` 补充各自模块的构建、代码风格与运行细则。

## 1. 保持代码库纯净：运行时产物必须放到仓库之外

执行临时打包、批量仿真、压测、排障或复现实验时，**禁止在代码库内创建临时运行目录或残留全量运行时产物**（例如根目录 `logs/`、`build/`、`tmp/`，或 `Sim2Real/sim/.diagnostics/`、`Sim2Real/sim/validation/`）。

- **Windows 端默认临时运行目录**：统一放在代码库之外的 `E:\X02Run\` 下，建议按批次建子目录（如 `E:\X02Run\<YYYYMMDD_HHMM_short-tag>\`），用于存放临时工程副本、临时 Unity `build/`、打包日志（`build*.log`）、`.pid` 文件等。
- **WSL 端原始仿真输出目录**：统一放在 WSL 本地目录（如 `/home/ubuntu-22/x02-sim/validation/<run_id>/` 或 `/tmp/x02-runs/<run_id>/`），用于存放含逐帧事件流 `events.jsonl`、rosbag 等原始大体积输出。
- **一次性辅助脚本**（如临时 `run-simulation.mjs`、`analyze-*.py`、`*.bash`）：
  仅放在上述仓库外临时目录或 Agent 自身的 scratch 目录中，**不要留在代码库内**；只有需要长期复用的正式工具，经用户确认后才归入对应模块的 `Tools/` 或 `scripts/`。

## 2. 轻量化测试报告统一归档到 `test-reports/`

成批次的回归测试或关键实验结束后，从仓库外运行目录**仅提取轻量化结果**归档到仓库根目录的 `test-reports/`，采用 **数据（`runs/`）与分析（`reports/`）解耦** 的结构：

- **批次数据目录（`test-reports/runs/`）**：
  - 统一命名为 `test-reports/runs/<YYYYMMDD_HHMM_short-tag>/`（按时间平铺，使用客观时间戳 + 短主题标签，**不要使用 `pre-fix` / `post-fix` 等相对目录名**）。
  - 批次目录落盘后路径保持稳定，不再因后续新修复而搬迁。
- **允许归档的文件（轻量、可进 Git）**：
  - 结构化报告：`result.json`、`results.json`、`submission.json`、`verification.json`、`player_ready_*.json`、`gait-report.json`、`baseline-gait.json`、`summary.json`、`progress.jsonl`
  - 核心运行日志：`delivery.log`、`services.log`、`detector.log`、`readiness.log`、`coordinator.log`、`player.log`（仅保留有效测试批次对应的运行日志）
- **禁止归档进仓库的文件**：
  - Unity 工程副本（`GeWu-X2/`、`Library/`）、临时 `build/` 二进制产物、Unity 打包日志（`build*.log`）
  - 大体积逐帧流、录包与媒体文件（`events.jsonl`、`*.bag`、`*.mcap`、`*.mp4`）
  - 一次性跑测/分析脚本、`.pid` 文件、临时 URDF/资产拷贝
  - **体积警戒线**：单个文件 > 5 MB 或单次归档总计 > 20 MB 时，先告知用户确认是否剔除或外存，不要直接写入 `test-reports/`。
- **同步更新总览与里程碑报告**：
  - 每次新增 `test-reports/runs/<batch>/` 后，必须在 `test-reports/README.md` 的批次时间线总表末尾追加一行（记录时间、目录链接、里程碑标签、通过率、测试物品分布与简明说明）。
  - 若本次实验对应重要修复或性能优化里程碑，在 `test-reports/reports/<YYYYMMDD_topic>.md` 编写对比分析报告，并在 `test-reports/README.md` 的里程碑表格中挂接链接。
  - `test-reports/` 下所有 Markdown 文件链接一律使用**仓库内相对路径**，禁止写入本机绝对路径（`file:///E:/...`）或 `file://wsl.localhost/...`。

## 3. 清理与安全红线

- 清理临时产物时，只清理明确指定的临时目录，**严禁删除、覆盖或误清仓库核心源码与资源目录**（`GeWu-X2/Assets`、`GeWu-X2/Packages`、`GeWu-X2/ProjectSettings`、`Sim2Real/`、`test-reports/`）。
- 仓库外目录（如 `E:\X02Run\`、WSL `/home/ubuntu-22/x02-sim/validation/`）默认**只读不删**，除非用户明确指令清理。
