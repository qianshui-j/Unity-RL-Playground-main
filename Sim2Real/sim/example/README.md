# ROS完整递送示例

接口、导航、抓取和递送包位于同一个标准工作空间[`ros2_ws/`](ros2_ws/README.md)。

```text
example/
├── ros2_ws/
│   ├── src/                 # 3个完整流程运行包，直接按包名排列
│   ├── build/
│   ├── install/
│   └── log/
├── dependencies/            # 固定离线视觉模型
├── docker/                  # Ubuntu 24.04 宿主用的 Humble 镜像与 compose
├── setup.bash               # 模型、ROS域、Cyclone DDS环境
├── build.bash               # 可选的colcon build快捷入口
├── ros2_humble.bash          # Ubuntu 22.04 本机 Humble 快捷入口
└── ros2_docker.bash          # Ubuntu 24.04 Docker Humble 快捷入口
```

| 包 | 职责 |
| --- | --- |
| `aimdk_msgs` | Unity原生AimDK消息和服务定义 |
| `x2_grasp` | 抓取动作与机械臂控制，内含`x2_arm`、`x2_common`、C++逆运动学扩展及可选的Unity几何快照 |
| `eldercare_delivery` | 导航消息/动作、Nav2及速度接入、视觉、导航/抓取协调、放置、生命周期观测及最终结果校验 |

## 标准构建

从仓库根目录进入工作空间：

```bash
source /opt/ros/humble/setup.bash
cd example/ros2_ws
python3 verify_source.py
export MAKEFLAGS=-j2
colcon build --parallel-workers 2
source install/setup.bash
```

抓取源码位于`ros2_ws/src/x2_grasp`，原始105文件完整性清单保持不变。
`urdf/simulation/`中的附加模型由独立清单校验，递送运行时不加载这些模型，
也不执行全身碰撞预测；Unity继续负责真实碰撞和保护。
构建产物直接位于本工作空间的`build/install/log`。

快捷方式仍可从仓库根目录使用：

```bash
bash example/build.bash --parallel-workers 2
bash example/ros2_humble.bash sim worker_python:=/path/to/detector/python3
bash example/ros2_humble.bash exec ros2 launch eldercare_delivery delivery.launch.py
```

Ubuntu 24.04 宿主改用 Docker Humble（Player 仍在本机）：

```bash
bash example/ros2_docker.bash build --parallel-workers 2
bash example/ros2_docker.bash sim reuse_worker:=true worker_port:=8766
bash example/ros2_docker.bash exec ros2 launch eldercare_delivery delivery.launch.py
```

这些快捷脚本只加载一个工作空间，不改变标准colcon布局。使用独立宿主机检测器时，
在服务命令中设置`reuse_worker:=true`。

仅控制Unity接口时只需`aimdk_msgs`，参见[控制接口](../docs/interfaces/control.md)。
完整构建、三个运行终端、Windows/WSL及停止顺序见[运行指南](../docs/getting-started.md)。
本工作空间包含上述3个运行包。递送包用`ament_cmake`统一生成接口并安装Python运行模块；
导航实现在其`navigation/`子模块内，地图位于`maps/`，导航测试位于`test/navigation/`。
