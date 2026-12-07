# X02 ElderCare

护理取物仿真由预构建 Unity Player 与 ROS 2 Humble 算法组成：Player 负责场景、物理、传感器、底层执行、安全保护与练习评分；ROS 负责视觉、导航、抓取、递送协调及完成判定。Player 通过内置 zenohc 与随包 `zenoh-bridge-ros2dds` 接入 ROS 域。平台和验收边界见 [原生 Zenoh 接入](docs/zenoh-transport.md)。

本仓库不再包含 Unity Editor 工程树；日常运行不需要安装 Unity。重编 Player 或改场景请从完整备份恢复。

```text
build/                    预构建 Unity Player
example/
  dds/                    CycloneDDS 回环配置（宿主 / Docker）
  ros2_ws/src/            完整流程使用的3个包
  ros2_ws/build|install|log
  dependencies/           离线模型与检测环境版本记录
  setup.bash              项目、模型及仿真域环境
  ros2_humble.bash / ros2_docker.bash
  docker/                 Humble 算法镜像与 compose
docs/                     使用指南、接口与验证方法
validation/               本地验证输出（Git忽略）
```

## 构建与运行

从仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
cd example/ros2_ws
python3 verify_source.py
export MAKEFLAGS=-j2
colcon build --parallel-workers 2
source install/setup.bash
cd ../..
```

Ubuntu 24.04 宿主上 Player 与 Zenoh bridge 仍在本机运行，ROS 算法改用 Docker Humble：

```bash
bash example/ros2_docker.bash build --parallel-workers 2
bash example/ros2_docker.bash sim reuse_worker:=true worker_port:=8766
```

```bash
# 宿主机 Player
source example/setup.bash
PYTHONPATH="$PWD/example/ros2_ws/src/eldercare_delivery${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m eldercare_delivery.runtime.player

# Player 就绪后启动递送协调器
bash example/ros2_humble.bash exec ros2 launch eldercare_delivery delivery.launch.py
# Ubuntu 24.04：bash example/ros2_docker.bash exec ros2 launch eldercare_delivery delivery.launch.py
```

任务由 Player 界面的“开始任务”提交。完整说明见 [运行指南](docs/getting-started.md)。

## 开发入口

- [系统结构与运行职责](docs/architecture.md)
- [ROS包分组与构建](example/README.md)
- [递送运行包（含双触发动态重规划与 RViz/监控脚本）](example/ros2_ws/src/eldercare_delivery/README.md)
- [比赛接口](docs/interfaces/competition.md) / [导航接口](docs/interfaces/navigation.md) / [WebSocket 操作接口](docs/interfaces/operator.md)
- [文档索引](docs/README.md)
- [Windows + WSL2 环境配置、RViz 与重规划实时监控指南](../../环境配置指南.md)
- [轻量化测试报告归档](../../test-reports/README.md)
