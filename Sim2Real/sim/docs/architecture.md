# 系统结构与运行职责

## 模块边界

Unity负责仿真世界和执行事实：物理步态、关节/夹爪、传感器、碰撞、操作界面、安全保护和本地练习评分。ROS负责决定动作及任务完成：RGB-D定位、路径、桌边安全交接、抓取、返程、放置和即时释放检查。

Unity通过步态策略、HAL和夹爪机械联动执行ROS速度与关节指令。
任务规划与求解由外部ROS负责。

地图查询、重定位及机器人 TF 的实现归 Unity。全局入口使用所选地图的
map→torso_link，内部链使用实际连杆姿态；base_link 跟随实际 pelvis，
保留高度和倾角。ROS 导航直接消费这棵树，在算法内部处理二维状态，
不发布第二条机器人 TF，也不要求 Unity 提供导航专用投影 frame。
导航执行器直接订阅 `/slam/lidar_odom` 并配对同戳躯干到基座 TF，
内部使用转换后的基座状态，同时单点发布 `/odom` 供递送观测和其他消费者使用。
没有独立里程计 relay；执行器不订阅自身输出。
坐标树、定位生命周期与接口约束见[地图与定位接口](interfaces/localization.md)。

AimDK控制模块5.1.1、5.1.3、5.1.4、5.1.5、5.1.8由Unity原生实现，
模式服务、输入源服务、上肢命令、MC状态和手部类型查询均不需要ROS转发节点。
仅接入这些接口时，ROS只需
`aimdk_msgs`与标准运行环境；[控制接口](interfaces/control.md)说明具体边界。
正式递送所需视觉接入与流程协调代码位于`eldercare_delivery`。

正式递送的头、臂、腰、腿反馈直接来自四组 AimDK `JointStateArray` 状态话题，
手部实际归一化开度来自 `HandStateArray`，Unity 不再发布 `/joint_states`。
夹爪机构、碰撞与机械限位由Unity执行。ROS不读取夹爪模型反解角度；
开手使用新鲜的手部实测开度，释放结果按实际接触、支撑和物体速度确认。
桌边阶段保留SDK的IK可达性检查，已移除ROS全身碰撞预测及深度碰撞场景重建。

音频设备也由Unity本地执行：AimDK服务和话题作为协议入口，PCM、文件和
本地TTS音频通过Unity AudioSource播放，麦克风通过Unity Microphone采集。
接口、QoS和平台实现见[音频接口](interfaces/audio.md)。

头部表情也由Unity本地绘制，采用贴合头壳的无碰撞屏幕和程序化纹理。
ROS通过AimDK表情服务控制播放，标准状态回传至ROS，预览图像为可选诊断；
协议与仿真差异见[表情屏接口](interfaces/screen.md)。

`eldercare_delivery`的子内容按实际职责组织：

- `workflow/`：递送阶段、只读桌边IK检查与托盘放置。
- `navigation/`：AimDK 定位输入、路径跟踪、精停、速度桥接及导航就绪检查。
- `safety/`：连续物理停稳、即时释放检查与证据条件。
- `operator/`：只读观察Unity生命周期，按回合启动任务，管理算法就绪、动作取消和清理。
- `perception/`：离线检测服务；可以由独立Python环境在宿主机运行。
- `runtime/`：子进程管理、传感器观测、资源路径、Player与启动健康检查。
- `config/grasp/`、`config/navigation/`、`config/perception/`、`config/runtime.json`：各自拥有的配置。
- `launch/`：ROS组件组合，负责进程拓扑，不实现抓取或导航算法。

抓取包位于`example/ros2_ws/src/x2_grasp`：`x2_grasp`组织抓取动作，
`x2_arm`提供机械臂规划与命令客户端，`x2_common`提供音频等公共功能。
逆运动学求解器使用Pinocchio，C++实现经pybind11编译为`_x2_ik_native`扩展；
`ik_backend=auto`在扩展可用时选择C++后端，否则使用Python后端。
这里的C++后端描述求解器实现方式，不代表整套抓取由Unity或机器人固件执行。
`aimdk_msgs`单独保存AimDK通信消息与服务定义，接口来源记录位于其`source/`目录。
目标名称、识别描述与别名由递送配置提供给SDK既有 `TargetCatalog`，
识别适配层复用相同目录，HTTP检测器只接收规范名称和本次目录描述。
检测器独立于ROS与SDK，不维护另一份物品目录，不依赖Unity任务序号消歧。
递送包的 `grasp_adapter` 在SDK单个目标处理入口应用本次IK参数副本，
继续复用SDK原有动作队列、识别、规划、执行、取消及退出流程；
桌边只读规划复用相同偏移函数。该兼容边界依赖已固定的SDK内部入口，
升级SDK时须核对入口契约，不能只更新源码哈希。
`ROBOT_SOURCE_SHA256.json`保留原始105文件哈希，SDK实现、URDF和参数不变。
`SIMULATION_SOURCE_SHA256.json`单独记录迁入`x2_grasp/urdf/simulation/`的附加模型，
`verify_source.py`核对两份清单及未登记文件；该检查不证明厂商认证或完整抓取成功。
导航消息/动作定义归`eldercare_delivery/msg/`及`action/`，运行实现归其`navigation/`子模块。
本包通过`ament_cmake`同时生成接口并安装Python运行模块；消息字段和话题名保持原契约，
类型名统一为`eldercare_delivery/msg/*`与`eldercare_delivery/action/*`。
地图、RViz与Nav2配置也归递送包，可选物理几何快照归`x2_grasp`，递送不加载它们。
AimDK接口、抓取SDK和完整递送共3个包在同一个colcon工作空间构建，不依赖MoveIt；
生成产物位于`example/ros2_ws/{build,install,log}`，只需加载一份`install/setup.bash`。

机器人碰撞边界和凸包顶点使用相同的 URDF 连杆坐标系，并通过碰撞体层级路径
配对。这些静态记录不构成第二套运行时物理世界。
快照与模型的版本更新、验证和安装资源同步见 [碰撞几何说明](collision-geometry.md)。

## 启动与就绪

Player 首先加载轻量 `SimulationStartup` 场景，显示与工作台共享的应用标题栏及
加载进度，随后异步加载主场景。主场景的幂等运行时安装入口在 `sceneLoaded`
阶段补齐，确保它们仍早于组件 `Start`；直接打开主场景时仍使用原初始化入口。
加载页等待本地站姿就绪和相机完成首帧，不依赖 Zenoh 或 ROS 算法在线。窗口控制归
`Presentation/DesktopWindow`，Windows 与 Linux X11 的原生操作与 UI 绘制分开。
Windows关闭请求排队到主循环处理，并在退出前移除原生窗口回调，避免在回调栈中
卸载Mono。图标使用离线Lucide图集；SVG来源、固定版本和生成工具位于
`unity/Tools/Presentation/`，许可证随Player分发。

```mermaid
flowchart LR
  S[services.launch] --> P[Nav2 / base bridge]
  S --> G[检测健康检查 → x2_grasp节点组]
  S --> N[单个导航执行器]
  U[独立Unity Player / 原生zenohc] <--> Z[Player拥有的 zenoh-bridge-ros2dds]
  Z <--> P
  Z <--> G
  R[Unity完成站姿恢复并发布Ready] --> O[ROS递送协调器]
  Z --> R
  W[本地界面 / WebSocket] --> U
  U --> T[发布Running与目标状态]
  T --> O
  O --> N
  O --> G
```

Unity负责开始、暂停、继续和重置；ROS没有这些操作接口。
操作协议见[WebSocket操作接口](interfaces/operator.md)。
Unity恢复站姿期间发布`resetting`，实际站稳后发布`ready`；
开始后发布`running`，ROS协调器在传感器、导航和抓取就绪后按会话/回合去重执行。
ROS状态超过一秒未更新会终止当前算法任务，恢复通信后需要重置再开始，避免重复执行旧任务。

暂停意图由Unity写入状态。导航取消停稳，抓取/放置在安全动作边界释放控制；
Unity确认控制已释放、命令安静、根及关节停稳后暂停物理。继续操作也归Unity。
重置时Unity关闭执行门禁并建立新回合，ROS取消旧子动作，确认清理结束才接纳新任务。
运行阶段不再发送给Unity；右侧原阶段区域展示头部RGB与深度实时画面。

正式工作流只支持完整递送。感知使用同帧RGB-D、检测框及对应时刻TF；
协调器要求已收到图像，不按图像年龄阻止启动。算法结果保存在ROS输出目录。

## 完成判定

`/eldercare/competition/status`是项目自定义的仿真生命周期与物理观测协议，
不是AimDK定义。旧`finished`状态未恢复。Unity使用既有`Stopped`生命周期和
`delivery_completed`事实标记表示本地物理递送完成，物品刚落到托盘不会提前撤销HAL控制。

ROS按导航/抓取动作结果、实测开手和撤手反馈推进任务，然后使用同回合的新鲜
物理反馈即时检查释放、托盘支撑、物体速度及控制状态，不再等待3秒稳定确认或
额外10秒释放观察。动作与完成前的检查仍受回合超时和
碰撞/跌倒保护约束。Unity在物品稳定支撑、实际释放、夹爪分离、控制释放、
目标位置及机器人停稳条件满足后，自行结束本轮，冻结物理和计时并显示“递送完成”。
ROS最终检查允许同回合的物理完成状态，但仍验证全部释放事实；
只在自身动作成功、清理完成且观察到Unity本地完成后保存`passed`。
ROS不请求暂停仿真，也不向Unity发送完成阶段。完成回合需要由本地界面或WebSocket重置。
本地练习得分本身不代表ROS全任务通过。
清理仍须终止子动作、释放控制并确认物理停稳；失败状态使用对应静止判定。

AimDK自己的动作完成定义保持不变，例如`PncTaskResponse.TASK_STATUS_FINISHED=4`
表示对应导航任务结束，不表示整个护理递送流程完成。

表情播放使用独立状态：服务成功表示已接受；`/face_ui_proxy/status` 的
`FINISHED=3`表示Unity本地动画时序结束，并非GPU呈现确认，也不参与比赛裁判。
音频服务成功同样不表示已播完；`PLAYER_STATE_STOPED`可来自排空、主动停止或抢占，
不能单凭它证明某次请求完整成功播放。

## 进程退出

服务组合只拥有自身ROS组件，不拥有另开终端的Player、递送协调器或显式复用的检测服务。Player 拥有随包启动的本平台 Zenoh DDS bridge；Windows 直接启动原生 EXE 并通过 Job Object 回收，Linux 通过监督管道回收。Windows 仿真与桥接不依赖 WSL，WSL 可单独承载 ROS 算法。服务进程非零退出时关闭该服务会话；成功的Nav2启动探针正常退出不会触发关闭。不会通过自动重启隐藏失败。

正常退出先从Unity界面或WebSocket重置，等待Ready及ROS子动作清理，再关闭协调器、Player与服务。运行控制权与动作确认属于既有工作流，不由目录组织代替。
