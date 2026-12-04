# 完整递送示例的 ROS 2 工作空间

这是一个标准的 ROS 2 Humble / colcon 工作空间。完整流程使用的包都在同一个
`src/` 下，构建和环境加载只需一次。

```text
ros2_ws/
├── src/
│   ├── aimdk_msgs/
│   ├── x2_grasp/
│   └── eldercare_delivery/
├── build/                   # colcon生成，Git忽略
├── install/                 # colcon生成，Git忽略
├── log/                     # colcon生成，Git忽略
├── colcon.meta
├── .editorconfig
├── pyproject.toml
├── ROBOT_SOURCE_SHA256.json
├── SIMULATION_SOURCE_SHA256.json
└── verify_source.py
```

`x2_grasp`包含`x2_arm`、`x2_common`及C++逆运动学扩展；
源码、URDF和参数完整保留。它声明了对`aimdk_msgs`的依赖，
colcon会自动按接口→抓取/导航→递送的顺序构建。

## 构建

在新的Humble终端，从本目录执行：

```bash
source /opt/ros/humble/setup.bash
python3 verify_source.py
export MAKEFLAGS=-j2
colcon build --parallel-workers 2
source install/setup.bash
```

`colcon.meta`保留抓取包此前使用的Release、系统Python及`BUILD_TESTING=OFF`构建配置，
不修改其105个原始文件。项目的递送、导航测试通过colcon执行。
只接入 Player AimDK 接口时，可以使用`colcon build --packages-select aimdk_msgs`。

工作空间包含3个ROS包，不依赖MoveIt。SDK继续使用原有URDF计算IK；
`x2_grasp/urdf/simulation/`保存可选的Unity碰撞模型和导出快照，利用现有URDF
目录安装规则分发，由`SIMULATION_SOURCE_SHA256.json`单独核验。
递送流程不读取这些附加模型，不重建深度碰撞场景，也不做机器人碰撞预测。
夹爪开度和释放判据直接消费Unity的实测反馈。

## 运行完整流程

每个ROS运行终端先加载：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
source ../setup.bash
```

服务终端：

```bash
ros2 launch eldercare_delivery services.launch.py \
  worker_python:=/path/to/detector/environment/bin/python3
```

已有独立检测器时改用`reuse_worker:=true`，该进程继续由原终端管理。
另行启动Unity Player，待就绪后在第三个终端运行：

```bash
ros2 launch eldercare_delivery delivery.launch.py
```

在Unity界面点击开始后，ROS执行定位、导航、抓取、返程、放置及即时释放检查，并作最终完成判定。
启动服务不等于自动提交任务。

Windows原生Player配合WSL时，在加载`../setup.bash`之前设置：

```bash
export X02_DDS_CONFIG="$(cd ../.. && pwd)/example/dds/cyclonedds-windows.xml"
```

两侧使用相同ROS domain。Windows Player自行启动原生桥接，不依赖WSL运行仿真。
完整部署和停止说明见[运行指南](../../docs/getting-started.md)。

## 命名与代码规范

包目录名、`package.xml` 的 `name`、CMake `project`、Python 包名和 ament 索引
标记使用同一个 `snake_case` 名称。`eldercare_delivery` 用 `ament_cmake` 同包生成
`msg/`、`action/` 接口并安装 Python 模块；接口类型名为 `eldercare_delivery/msg/*`
及 `eldercare_delivery/action/*`。运行代码按职责归入包内模块；测试使用
`test_<被测模块>.py`，launch 文件使用 `<职责>.launch.py`。Python 类名使用
`PascalCase`，函数、变量和模块使用 `snake_case`，常量使用 `UPPER_SNAKE_CASE`。

`eldercare_delivery` 的视觉接入模块、可执行入口和 ROS 节点名统一为 `local_vision`；
`grasp_nodes.launch.py` 组合 SDK 节点，`grasp.launch.py` 负责启动监督器，
`services.launch.py` 组合完整服务。UI 协调类为 `UiBridge`。
`use_bench_time` 明确表示观测记录优先使用 bench 仿真时钟。
不再为这些内部职责使用历史 `portable` 前缀。

`eldercare_delivery.navigation` 的导航执行器统一使用 `eldercare_navigation_executor`；
执行器直接消费 AimDK 定位并配对同戳 Unity TF，保留实测高度和倾角，
同时提供必要的 `/odom` 基座兼容输出，不订阅自身输出；独立 relay 已退役。
仿真参数组合使用 `simulation_navigation.launch.py`。
共享暂停时钟位于 `eldercare_delivery.navigation.pause_clock`，时钟回退 TF 缓冲位于
`eldercare_delivery.navigation.tf_clock`；二者都是 Python 模块，不注册为 ROS 可执行入口。
正式递送的 `navigation.launch.py` 只启动一个执行器；
`navigation_stack.launch.py` 组合地图、Nav2、速度桥及可选参考选择器，
`simulation_navigation.launch.py` 提供仿真默认值。

AimDK 消息、话题和服务，SDK 的 `x2_grasp`、`x2_arm`、`x2_common` 名称，
以及 Unity Player 命令行参数属于既有外部接口，按其契约保留。
重复实例检查还识别已退役节点名，避免旧进程抢占控制。

自有 Python 使用四空格缩进、100 列目标行宽、单引号和 LF，由本目录
`pyproject.toml` 中固定的 Ruff 版本统一检查；编辑器基础设置见 `.editorconfig`。
在独立开发工具环境安装并从本目录执行：

```bash
python3 -m pip install ruff==0.11.13
ruff check .
ruff format --check .
```

修改时使用 `ruff format <文件或包目录>`，避免手工压缩多条语句到一行。
`build/install/log` 和按 105 文件基线保留的 `src/x2_grasp` 不参与格式化；
不得为通过格式检查而重写 SDK 文件或更新其哈希清单。
接口来源记录、消息和服务原始字节也不受编辑器自动规范化。

测试需先完成构建并加载安装环境，命令与已知验证缺口见
[验证说明](../../docs/validation.md)。构建、单元测试与四目标物理验收分别记录。

```bash
colcon test --packages-select eldercare_delivery \
  --return-code-on-test-failure
colcon test-result --verbose
```

仿真运行时，单元测试必须使用独立的 ROS 域，例如设置
`ROS_DOMAIN_ID=171 X02_SIM_DOMAIN_ID=171` 后再执行上述 ROS 测试。
测试会创建并销毁与生产节点同名的节点；共用仿真域会干扰 Zenoh 桥接路由，
导致定位反馈中断。物理任务验收继续使用仿真原有的域。

发生源码或入口改名后，colcon 增量安装可能保留旧文件。更新已有部署时先将对应包的
旧生成安装目录移出工作空间，再重新构建该包；源码以 `src/` 为准。
