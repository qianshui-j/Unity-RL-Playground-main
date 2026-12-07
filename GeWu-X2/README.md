# Unity仿真工程

Unity 2022.3.62f3（`96770f904ca7`，中国版对应 `2022.3.62f3c1`）负责场景、物理、传感器、步态与夹爪执行、可移动家具随机布局（BFS 可达性预检）、操作界面和练习评分。导航、抓取规划和递送完成由外部 ROS 2 Humble 负责。在 Unity Hub 中添加本目录。Linux 首次构建与运行见 [运行指南](../Sim2Real/sim/docs/getting-started.md)，Windows + WSL2 完整配置与独立构建见根目录 [环境配置指南.md](../环境配置指南.md)。

## 使用流程

### 在编辑器里打开

1. 打开 `Assets/Scenes/ElderCareSimulation.unity`，按 Play。
2. 等待机器人恢复稳定站姿。站稳后界面可用，右侧显示头部 RGB 与深度画面。
3. 只按 Play、不启动下面的 ROS 时，可以查看场地和操作界面，完整递送不会执行。

打包后的 Player 先进入 `Assets/Scenes/SimulationStartup.unity`，显示加载进度，再异步进入主场景。编辑器调试直接打开主场景即可。构建时两个场景都要启用，启动场景在前。

### 跑完整护理递送

命令在仓库根目录执行（本 Unity 工程的上一级）。默认 Zenoh 端口 **7447**，ROS domain **70**。需要三个终端，按这个顺序启动。

1. ROS 服务（检测、抓取、导航）：

```bash
bash example/ros2_humble.bash sim worker_python:=/path/to/detector/python3
```

2. 仿真窗口。编辑器里已经按 Play 时，用当前窗口，不要再开 Player。否则：

```bash
source example/setup.bash
PYTHONPATH="$PWD/example/ros2_ws/src/eldercare_delivery${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m eldercare_delivery.runtime.player
```

3. 机器人站稳、界面就绪后，启动递送协调器：

```bash
bash example/ros2_humble.bash exec ros2 launch eldercare_delivery delivery.launch.py
```

然后在 Unity 界面选择物品和种子，点击 **开始任务**。种子 `42` 保持标定目标摆放与家具原位基线；其他种子按确定性哈希同时微调目标位置（每轴 ≤ 4 cm）并重排可行走区 4 组可移动家具（`MovableObstacleItem` + `ObstacleLayoutPlanner`，内置 0.45 m 膨胀全图 BFS 可达性预检，在 Ready 态修改种子并回车即可实时预览）。任务只能从界面或默认端口 **8765** 的 WebSocket 提交（Windows 独立 Player 推荐使用 `--operator-port 18765`）。正式回合时限为 **300 秒**。递送完成后显示 **递送完成**；下一轮先点 **终止并重置**，回到 Ready 再开始。

常用快捷键：F1 连接设置，F2 侧栏，F3 事件记录，F5–F8 四种视角。F7 为俯视全场，再按一次重置手动旋转、平移和缩放。Esc 关闭设置。

退出时先 **终止并重置**，确认 Ready 且 ROS 旧动作已清理，再依次关闭协调器、Player 和服务。

## 目录

| 目录 | 职责 |
|---|---|
| `Assets/Scenes/` | 构建场景 |
| `Assets/RobotModel/Geometry/` | 机器人与支撑碰撞网格 |
| `Assets/RobotModel/Policy/` | 步态策略与来源记录 |
| `Assets/SceneEnvironment/Materials/` | 场景、地面和道具标签材质 |
| `Assets/SceneEnvironment/` | 房间、道具、人物、环境材质/贴图、字体与shader |
| `Assets/Scripts/Simulation/` | 控制、比赛、传感器、坐标、地图、表情屏、呈现、传输及诊断 |
| `Assets/Scripts/ElderCare/` | 护理物品类型、目标与区域标记 |
| `Assets/Scripts/Generated/RosMessages/` | Unity侧生成的ROS消息 |
| `Assets/Editor/{Build,Setup,Export,Diagnostics}/` | Player构建、场景/消息配置、几何/地图导出及诊断 |
| `Assets/Tests/Editor/` | 按职责分组的EditMode测试，共用既有测试程序集 |
| `Assets/Tests/Runtime/` | 独立接口验证组件与物理测试台，不等同于PlayMode测试集 |
| `Assets/Resources/` | 保持原相对加载名的运行资源 |
| `Assets/StreamingAssets/` | 离线语音模型、预置地图、DDS桥接及许可声明 |
| `Assets/Settings/` | URP和XR配置 |
| `Assets/Plugins/` | 原生插件 |
| `Packages/` | 注册表配置与五个嵌入式源码包 |

资源与脚本移动时保留`.meta`、GUID和序列化字段，并同步构建设置与编辑器工具中的路径。
组件改名或调整命名空间时，使用`MovedFrom`记录原类型身份，同步代码与反射引用；
不要为目录整理改变程序集名称、ROS接口或资源加载名。

## 代码组织与命名

按实际职责放置脚本：步态、关节和命令执行归`Simulation/Control/`，
夹爪执行及机械联动归`Control/Grippers/`，接触观测归`Simulation/Sensors/`，
跟随相机和操作界面归`Simulation/Presentation/`。
`ElderCare/`只保存护理领域内容；生成消息放在`Generated/RosMessages/`，
嵌入式第三方包保留其自身结构与公开命名。
编辑器工具放在`Assets/Editor/`的职责子目录，测试按被验证的职责分组。

C#使用四空格缩进和Allman大括号；类、方法、属性使用PascalCase，
字段、参数、局部变量使用camelCase。组件文件名与类名一致；
名称描述职责，避免`new`、`v2`等临时后缀。
项目自有类型的缩写使用`Ros2`、`Aimdk`、`Ui`、`Rgbd`，
例如`Ros2VelocityCommandSubscriber`和`X02LocomotionAgent`。
新仿真组件使用`NavigationSimulation`命名空间；已有全局类型按需迁移，
不为了目录对齐批量改变类型身份。
基础编辑规则见`Assets/.editorconfig`。

序列化和外部协议优先于拼写统一：保留已有Inspector字段
（例如步态的`fixbody`、`ActionNum`、`vr`、`vd`、`wr`），
保留JSON字段、生成消息、AimDK/SDK名称、URDF关节与TF名称。
字段确需改名时使用`FormerlySerializedAs`，并核验场景和预制体原值。
私有变量改名也要检查测试中的`GetField`、`GetMethod`等字符串引用。

正式主场景为`ElderCareSimulation.unity`，步态模型为`X02LocomotionPolicy.onnx`。
药盒文字贴图和材质均命名为`MedicineBoxLabel`，木纹地面材质为`WoodFloor.mat`。
这些资源保留原GUID；模型和贴图保留原始字节，场景中的对象名称不随文件名调整。

本轮组件名称映射如下，脚本GUID与已序列化字段保持原值：

| 原名称 | 当前名称 |
|---|---|
| `X02newAgent` | `X02LocomotionAgent` |
| `Unity.MLAgentsExamples.CameraFollow` | `NavigationSimulation.RobotCameraFollow` |
| `ROS2CmdVelSubscriber` | `Ros2VelocityCommandSubscriber` |
| `ROS2GroundTruthOdometryPublisher` | `AimdkLocalizationPublisher` |
| `ROS2SimulationClockPublisher` | `SimulationClockPublisher` |

## 构建

关闭本工程Editor，从外层仓库根目录执行：

```bash
"$UNITY_EDITOR" -batchmode -quit -nographics -projectPath "$PWD/unity" \
  -executeMethod NavigationSimulation.CompetitionPlayerBuilder.BuildLinux \
  -logFile /tmp/x02-linux-build.log
```

默认输出 `build/Linux/X02ElderCareSimulator`，与ROS运行配置一致。Windows方法为 `BuildWindows`，输出 `build/Windows/`。自定义 `--competition-build-path` 的相对路径以本Unity工程根目录为基准。
自定义路径可改变目录，但文件名须保留 `X02ElderCareSimulator`（Windows 加 `.exe`）。
构建目录自带便携启动脚本和说明，复制整个目录后运行 `run-simulator.cmd` 或
`run-simulator.sh`，无需依赖原工程位置。
应用图标源文件为 `Assets/Resources/OperatorUi/GongxunAppIcon.png`。
构建入口会同步默认图标与 Standalone 各尺寸图标；替换图片时保留其 `.meta`，
重新构建后再打包和签名。
Player 以轻量 `Assets/Scenes/SimulationStartup.unity` 作为首场景，
异步进入 `ElderCareSimulation.unity`；构建入口会维护两个场景的顺序。
编辑器仍可直接打开主场景调试。启动页与主界面共用包含窗口按钮的顶部栏。
操作图标统一来自Lucide，离线图集为`Assets/Resources/OperatorUi/LucideAtlas.png`；
原始SVG、版本清单及生成说明见`Tools/Presentation/README.md`。

地图导出方法为 `NavigationSimulation.UnityNav2MapExporter.ExportElderCareBatch`，默认排除挂载 `MovableObstacleItem` 的可移动家具，导出纯骨架静态图（version 2）至 `../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/maps/eldercare_static/`（并同步更新 `Assets/StreamingAssets/AimdkMaps/`；可移动家具运行时通过 `/unity/obstacles` 注入 5 Hz 动态 costmap）。消息生成读取 `../Sim2Real/sim/example/ros2_ws/src/aimdk_msgs/`；几何导出写入当前工作空间的机器人模型配置包，并读取唯一正式SDK的URDF。

构建和运行Unity本身不需要源码位置中的ROS包；编辑器的消息、几何、地图协作工具需要同级ROS源码。完整护理任务需要外部ROS服务。
