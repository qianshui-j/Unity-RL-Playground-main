# Unity-RL-Playground

面向智元灵犀 X2（AgiBot X2）的护理取物演练与 Sim2Real 工作区。仓库按场景拆成三块：**Unity 编辑器演示**、**仿真 Player + ROS 算法**、**真机抓取与导航取水**。日常开发请先选定目标场景，再进入对应子目录阅读详细文档。

## 仓库结构

```text
Unity-RL-Playground/
├── GeWu-X2/                 # Unity 2022.3 编辑器工程（离线/在线语音 + 场景内导航抓取）
└── Sim2Real/
    ├── sim/                 # 预构建 Unity Player + ROS 2 Humble 护理递送仿真
    └── real/                # 真机 ROS 2：x2_grasp 视觉抓取 + x2_fetch 导航取水
```

| 目录 | 用途 | 是否需要 Unity Editor | 是否需要 ROS 2 |
| --- | --- | --- | --- |
| [GeWu-X2](GeWu-X2/) | 场景内完整演示：语音唤醒、定位、NavMesh 导航、抓取 | 是（2022.3） | 否 |
| [Sim2Real/sim](Sim2Real/sim/) | 预构建 Player 负责物理/执行；ROS 负责视觉、导航、抓取与递送协调 | 否（用预构建 Player） | 是（Humble） |
| [Sim2Real/real](Sim2Real/real/) | 真机视觉抓取与官方导航取水流程 | 否 | 是（Humble + AimDK） |

三块可独立使用。`sim` 与 `real` 共用相近的抓取思路（`x2_grasp`），但部署边界不同：仿真走 Player + Zenoh/DDS；真机走 AimDK 与厂家导航/MC。

## 快速入口

### 1. GeWu-X2：Unity 编辑器演示

适合在本机直接打开场景、用语音或按键触发取药瓶 / 药盒 / 水杯 / 牛奶。

1. Unity Hub 添加并打开 `GeWu-X2/`（推荐 `2022.3.62f3`）。
2. 打开 `Assets/X02ElderCare/Scenes/demo.unity`，点击 Play。
3. 语音：说「灵犀」唤醒后说目标词；或按住 `V` 使用百度 ASR。
4. 快捷键：`1`–`4` 直接选择四个目标物品。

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
完整步骤见 [Sim2Real/sim/README.md](Sim2Real/sim/README.md) 与 [运行指南](Sim2Real/sim/docs/getting-started.md)。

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

## 文档索引

| 模块 | 入口 |
| --- | --- |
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
| Sim2Real/sim | Linux x86_64（或 Windows 便携 Player + WSL2）；ROS 2 Humble；CycloneDDS；可选 Docker Humble（Ubuntu 24.04） |
| Sim2Real/real | Ubuntu 22.04；ROS 2 Humble；AimDK / `aimdk_msgs`；Pinocchio（ROS apt）；RGB-D 相机与 TF |

密钥与凭据不要写入公开仓库。GeWu-X2 的百度 ASR、真机 Grounding 的 `ARK_API_KEY` 等均应使用本机环境或权限受限配置文件。

## 安全提示

- **真机**：默认 dry-run；确认急停可用、工作空间清空后再 `execute:=true`。
- **仿真重试**：抓取卡住约 10–15 秒或 Console 反复同一阶段日志时，先停 Play 再重开，不要无状态变化地无限等待。
- **分发**：不要公开上传含 API Key / Secret / Token 的工程副本。

## 许可证

各子目录许可证以对应 `LICENSE` / 第三方声明为准。`Sim2Real/real` 主项目采用 Apache-2.0；Unity 资源、AimDK、远端视觉服务及第三方模型仍受各自条款约束。
