# Unity-RL-Playground

面向智元灵犀 X2（AgiBot X2）的护理取物演练与 Sim2Real 工作区。仓库按场景拆成三块：**Unity 编辑器演示**、**仿真 Player + ROS 算法**、**真机抓取与导航取水**，并在根目录配套提供 **Windows + WSL2 仿真环境配置指南**、**轻量化测试报告归档（`test-reports/`）** 与 **工作区协作规范（`AGENTS.md`）**。日常开发请先选定目标场景，再进入对应文档阅读详细说明。

## 仓库结构

```text
Unity-RL-Playground/
├── AGENTS.md                # 工作区与 Agent 协作规范（仓库纯净度、产物外置、报告归档与安全红线）
├── README.md                # 仓库总览与导航入口
├── 环境配置指南.md           # Windows 宿主机 + WSL2 (Ubuntu 22.04) 护理递送仿真配置与运行手册
├── GeWu-X2/                 # Unity 2022.3 编辑器工程（离线/在线语音 + 场景内导航抓取）
├── Sim2Real/
│   ├── sim/                 # 预构建 Unity Player + ROS 2 Humble 护理递送仿真
│   └── real/                # 真机 ROS 2：x2_grasp 视觉抓取 + x2_fetch 导航取水
└── test-reports/            # 轻量化仿真测试报告归档（runs/ 批次数据 + reports/ 里程碑分析）
```

| 目录 / 文档 | 用途 | 是否需要 Unity Editor | 是否需要 ROS 2 |
| --- | --- | --- | --- |
| [环境配置指南.md](环境配置指南.md) | Windows + WSL2 仿真从零搭建、独立 Player 构建、日常 A→B→C→D 运行与 RViz / 重规划实时监控 | 按需（仅源码构建 Player 时） | 是（WSL2 Humble） |
| [AGENTS.md](AGENTS.md) | 仓库纯净度、仓库外运行目录、测试报告归档与清理安全红线 | 否 | 否 |
| [GeWu-X2](GeWu-X2/) | Unity 仿真场景工程：物理/步态/夹爪执行、可移动家具随机布局（BFS 预检）与操作界面 | 是（2022.3） | 否（完整递送需配合 ROS） |
| [Sim2Real/sim](Sim2Real/sim/) | 预构建 Player 负责物理/执行；ROS 负责视觉、纯骨架静态图 + 双触发动态重规划导航、抓取与递送协调 | 否（用预构建 Player） | 是（Humble） |
| [Sim2Real/real](Sim2Real/real/) | 真机视觉抓取与官方导航取水流程 | 否 | 是（Humble + AimDK） |
| [test-reports](test-reports/) | 受 Git 追踪的轻量化仿真回归批次数据（`runs/`）与里程碑分析报告（`reports/`） | 否 | 否 |

三块可独立使用。`sim` 与 `real` 共用相近的抓取思路（`x2_grasp`），但部署边界不同：仿真走 Player + Zenoh/DDS；真机走 AimDK 与厂家导航/MC。

## 快速入口

### 1. GeWu-X2：Unity 仿真工程

适合在 Unity Editor 中查看或修改场景、导出纯骨架静态 Nav2 地图，或构建独立仿真 Player。

1. Unity Hub 添加并打开 `GeWu-X2/`（推荐 `2022.3.62f3` / `2022.3.62f3c1`）。
2. 打开 `Assets/Scenes/ElderCareSimulation.unity`，点击 Play（仅查看场地与操作界面；完整递送需联动外部 ROS 2 服务）。
3. 种子 `42` 保留标定摆放与家具原位；非 `42` 种子确定性随机化目标摆放与 4 组可移动家具布局（内置 0.45 m 膨胀 BFS 全图可达性预检）。

完整说明见 [GeWu-X2/README.md](GeWu-X2/README.md)。

### 2. Sim2Real/sim：仿真递送

适合不装 Unity Editor、用预构建 Player + ROS 跑完整护理递送。

```bash
cd Sim2Real/sim
source /opt/ros/humble/setup.bash
cd example/ros2_ws
python3 verify_source.py
export MAKEFLAGS=-j2
colcon build --parallel-workers 2
source install/setup.bash
cd ../..

# 宿主机启动 Player，再启动递送协调
source example/setup.bash
PYTHONPATH="$PWD/example/ros2_ws/src/eldercare_delivery${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m eldercare_delivery.runtime.player
bash example/ros2_humble.bash exec ros2 launch eldercare_delivery delivery.launch.py
```

Ubuntu 24.04 上建议 Player 本机运行，ROS 算法用 Docker Humble：`example/ros2_docker.bash`。  
**Windows 11 宿主机 + WSL2 (Ubuntu 22.04)** 环境的从零配置（Unity Player 构建、离线视觉检测器、镜像网络与 ROS 2 编译）及日常 A → B → C → D 四终端运行流程，请直接查阅根目录 [环境配置指南.md](环境配置指南.md)。  
Linux 侧完整步骤见 [Sim2Real/sim/README.md](Sim2Real/sim/README.md) 与 [运行指南](Sim2Real/sim/docs/getting-started.md)。

仿真工作区仅构建三个包：`aimdk_msgs`、`x2_grasp`、`eldercare_delivery`。

### 3. Sim2Real/real：真机抓取与取水

适合在真机上做视觉抓取，以及「官方 SLAM/PNC 导航 + RGB-D/腿部里程计/MC 接近 + 网页选瓶 + 抓取返航」。

- 抓取包：`src/x2_grasp`（AprilTag / Grounding / 自动仲裁）
- 取水编排：`src/x2_fetch`（当前正式入口为官方导航版本）

首次真机必须保持 `execute:=false`，确认目标坐标、TF、IK 与轨迹后再开真实运动。  
当前官方取水入口示例：

```bash
cd Sim2Real/real
# 环境与路径按现场机器人调整，详见子目录 README
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/path/to/official_maps/301 execute:=true
```

完整说明见 [Sim2Real/real/README.md](Sim2Real/real/README.md) 与 [当前流程](Sim2Real/real/docs/CURRENT_FLOW.md)。

## 测试报告与工作区规范

- **仿真测试报告归档（[test-reports/](test-reports/)）**：采用 **数据（`runs/`）与分析（`reports/`）解耦** 的轻量化归档结构，受 Git 追踪。批次数据按时间戳平铺（`<YYYYMMDD_HHMM_short-tag>/`），包含结构化结果与核心运行日志；里程碑对比分析沉淀在 `reports/` 中。完整批次时间线、历史回归数据与当前基线状态见 [test-reports/README.md](test-reports/README.md)。
- **工作区与 Agent 协作规范（[AGENTS.md](AGENTS.md)）**：
  - **运行时产物外置**：临时工程副本、Unity `build/`、打包日志、一次性跑测/分析脚本及大体积逐帧流（如 `events.jsonl`、`*.bag`）严禁留在代码库内，统一输出到仓库外运行目录（Windows 端默认 `E:\X02Run\`，WSL 端如 `~/x02-sim/validation/` 或 `/tmp/x02-runs/`）。
  - **轻量化归档同步**：每轮回归测试结束后，仅提取轻量化结果与有效运行日志归档至 `test-reports/runs/`，并同步更新 [test-reports/README.md](test-reports/README.md)（涉及重要修复或优化时补充 `test-reports/reports/` 分析文档）。
  - 子模块细则另见 [Sim2Real/sim/AGENTS.md](Sim2Real/sim/AGENTS.md) 与 [Sim2Real/real/AGENTS.md](Sim2Real/real/AGENTS.md)。

## 文档索引

| 模块 | 入口 |
| --- | --- |
| Windows + WSL2 仿真环境配置与运行 | [环境配置指南.md](环境配置指南.md) |
| 工作区与 Agent 协作规范 | [AGENTS.md](AGENTS.md)（子模块：[sim](Sim2Real/sim/AGENTS.md) / [real](Sim2Real/real/AGENTS.md)） |
| 仿真测试报告归档总览 | [test-reports/README.md](test-reports/README.md) |
| Unity 编辑器演示 | [GeWu-X2/README.md](GeWu-X2/README.md) |
| 仿真总览 | [Sim2Real/sim/README.md](Sim2Real/sim/README.md) |
| 仿真文档目录 | [Sim2Real/sim/docs/README.md](Sim2Real/sim/docs/README.md) |
| 仿真架构 | [Sim2Real/sim/docs/architecture.md](Sim2Real/sim/docs/architecture.md) |
| 真机总览 | [Sim2Real/real/README.md](Sim2Real/real/README.md) |
| 真机文档导航 | [Sim2Real/real/docs/README.md](Sim2Real/real/docs/README.md) |
| 真机当前流程 | [Sim2Real/real/docs/CURRENT_FLOW.md](Sim2Real/real/docs/CURRENT_FLOW.md) |

## 环境与依赖（摘要）

| 场景 | 主要依赖 |
| --- | --- |
| GeWu-X2 | Unity 2022.3；首次打开需联网拉取 Registry 包；工程内含 ML-Agents、ROS TCP Connector、URDF Importer、Sherpa 等本地包 |
| Sim2Real/sim | Linux x86_64（或 Windows 11 + WSL2 Ubuntu 22.04 镜像网络，详见 [环境配置指南.md](环境配置指南.md)）；ROS 2 Humble；CycloneDDS；离线 Grounding DINO 检测器；可选 Docker Humble（Ubuntu 24.04） |
| Sim2Real/real | Ubuntu 22.04；ROS 2 Humble；AimDK / `aimdk_msgs`；Pinocchio（ROS apt）；RGB-D 相机与 TF |

密钥与凭据不要写入公开仓库。GeWu-X2 的百度 ASR、真机 Grounding 的 `ARK_API_KEY` 等均应使用本机环境或权限受限配置文件。

## 安全提示

- **真机**：默认 dry-run；确认急停可用、工作空间清空后再 `execute:=true`。
- **仿真重试**：抓取卡住约 10–15 秒或 Console 反复同一阶段日志时，先停 Play 再重开，不要无状态变化地无限等待。
- **仓库纯净与清理**：临时构建、批量仿真输出与大体积日志请按 [AGENTS.md](AGENTS.md) 放在仓库外目录；清理临时产物时注意保护仓库源码与 `test-reports/` 归档。
- **分发**：不要公开上传含 API Key / Secret / Token 的工程副本。

## 许可证

各子目录许可证以对应 `LICENSE` / 第三方声明为准。`Sim2Real/real` 主项目采用 Apache-2.0；Unity 资源、AimDK、远端视觉服务及第三方模型仍受各自条款约束。
