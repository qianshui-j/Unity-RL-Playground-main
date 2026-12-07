# eldercare_delivery

正式护理递送运行包，同时拥有导航接口与实现。源码按职责分为`navigation`、
`workflow`、`safety`、`operator`、`perception`、
`runtime`；配置按`grasp`、`navigation`、`perception`和`runtime.json`组织，
正常使用从ROS installed share读取。SDK URDF用于IK，Unity提供实际关节、手部开度、
TF和物理接触反馈；本包不依赖MoveIt，不加载附加碰撞模型或执行碰撞预测。

正式入口：

```bash
ros2 launch eldercare_delivery services.launch.py worker_python:=/path/to/detector/python3
ros2 run eldercare_delivery player
ros2 launch eldercare_delivery delivery.launch.py
```

services只拥有platform/grasp/navigation，Player和递送协调器是独立步骤。成功的启动探针退出不关闭会话，服务非零退出会停止会话。递送协调器先通过Ready检查，再根据Unity发布的Running状态执行每个回合一次。ROS不接收界面命令，不调用Unity开始、暂停、重置等接口，也不回传运行阶段。

`grasp_runtime`管理自己启动的检测/SDK子进程；显式复用的宿主机检测进程仍由原终端管理。不同仿真域由环境统一继承，显式`--ros-domain`可覆盖。

任务入口执行完整递送。检测固定为本地离线模型；递送协调器检查RGB／深度数据是否已收到，
不检查帧年龄。Windows Player + WSL ROS使用指南中的宿主机启动命令及 `reuse_worker:=true`。

完整构建和宿主机方式见仓库 `docs/getting-started.md`，运行职责见 `docs/architecture.md`。
抓取由`x2_grasp`提供，桌边IK可达性、放置及实测释放检查由本包提供；
`grasp_adapter`为每个目标应用`config/grasp/handoff.json`中的IK偏移副本，
仍由原SDK完成抓取动作；药瓶默认向前2 cm、向下1 cm，其它目标沿用基础参数。
Unity负责碰撞和夹爪物理，完整任务需要实际物理验收。

## 导航与接口

`msg/` 定义 `NavigationGoal`、`NavigationCancel`、`NavigationStatus`，
`action/` 定义 `NavigateRoute`。类型名分别为 `eldercare_delivery/msg/*`、
`eldercare_delivery/action/*`，由本包的 `ament_cmake` 构建统一生成。
Python 运行模块和生成接口安装到同一包，源码执行通过标准 namespace path 扩展
找到已构建的消息；运行前仍需加载本工作空间的 `install/setup.bash`。

`navigation/` 包含路径跟踪与精停执行器、参考目标选择器、AimDK 速度桥、
定位初始化器、Nav2 就绪门禁、手动控制及定位/暂停时钟内部模块。
执行器直接读取 `/slam/lidar_odom` 并配对同戳 Unity TF，单点发布 `/odom`，
保留完整高度和倾角；Unity 独占机器人 TF。

| 启动入口 | 用途 |
|---|---|
| `services.launch.py` | 正式递送服务，只启动一个导航执行器 |
| `navigation.launch.py` | 按 baseline→override 启动正式递送执行器 |
| `navigation_stack.launch.py` | 地图、Nav2、速度桥与可选参考选择器/执行器 |
| `simulation_navigation.launch.py` | 导航组合的仿真默认值 |
| `reference_navigation.launch.py` | 单独启动参考选择器和执行器 |
| `aimdk_interface.launch.py` | 仅启动 AimDK 速度桥 |

参考组合设置 `reference_navigation:=false` 后，需要另行启动提供基座里程计的
执行器或替代实现；正式服务由自身导航入口提供。静态纯骨架地图（version 2，排除可行走区
4 组可移动家具）位于 `maps/eldercare_static/`，Nav2 参数位于 `config/navigation/nav2.yaml`
（`global_costmap` 更新与发布频率为 5 Hz），巡航段双触发异步动态重规划参数（`path_replan_*`，
支持周期重规划、1.8 m 前方阻挡即刻绕行、滞回防振荡与 `ClearEntireCostmap` 自愈）位于
`config/navigation/override.yaml`，相关测试位于 `test/navigation/`（含 `test_path_replan.py`）。
可视化与实时诊断可使用 `rviz/navigation.rviz` 以及实时重规划监控脚本
`scripts/watch_replan.py`（订阅 `/eldercare/navigation_executor/diagnostics` 的 `path_replan` 字段）。
详细协议与参数边界见仓库 `docs/interfaces/navigation.md`。

## 构建和测试

从 `example/ros2_ws` 执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to eldercare_delivery
source install/setup.bash
colcon test --packages-select eldercare_delivery --return-code-on-test-failure
colcon test-result --verbose
```

已有部署迁移时，先把两个退役包及递送包旧构建方式的 `build/`、`install/` 产物
移出工作空间，再按三包布局重建。消息类型归属已变化，所有消费者应同时更新；
旧消息包和导航包不作为兼容别名继续安装。
