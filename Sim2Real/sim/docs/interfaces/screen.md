# Unity 表情屏与 AimDK 接口

Unity 在机器人 `head_pitch_link` 上显示程序化表情。实现参考指定的
Unity-Agent-Playground：256×160 平滑纹理、青色表情、圆角屏幕和头壳拟合，
屏幕不带 Collider。28 个表情 ID 使用本项目绘制的动画，并非智元官方视频。

协议依据：2026-10-12 重新获取的
[AimDK_X2 1.1.0 屏幕控制文档](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/interactor/screen.html)。
消息与服务定义现已从固定 SDK 逐字导入，包含表情、模式与状态常量；
页面及 SDK 哈希见 `example/ros2_ws/src/aimdk_msgs/source/sdk-contract.json`，
界面绘制来源见 `unity/Assets/Scripts/Simulation/Screen/NOTICE.md`；
Apache-2.0 许可随 Player 的 StreamingAssets 分发。

## 服务与话题

| 名称 | 类型 | 方向 / QoS |
|---|---|---|
| `/aimdk_5Fmsgs/srv/PlayEmoji` | `aimdk_msgs/srv/PlayEmoji` | 播放单个表情 |
| `/aimdk_5Fmsgs/srv/PlayEmojiGroup` | `aimdk_msgs/srv/PlayEmojiGroup` | 按顺序播放表情组 |
| `/face_ui_proxy/status` | `aimdk_msgs/msg/FaceEmojiStatus` | Unity→ROS；声明 BEST_EFFORT / TRANSIENT_LOCAL / depth 1，桥接后的QoS见下文 |
| `/x2_sim/screen/state` | `std_msgs/msg/String` | Unity→ROS；RELIABLE / TRANSIENT_LOCAL；可选 JSON诊断 |
| `/x2_sim/screen/image` | `sensor_msgs/msg/Image` | Unity→ROS；声明 BEST_EFFORT / VOLATILE；1Hz，256×160 rgba8 |

由 Unity 经内置 zenohc 和随包原生 `zenoh-bridge-ros2dds` 提供全部接口，
不启动旧 ROS TCP Endpoint。Windows 表情绘制与桥接均不依赖 WSL；
WSL 可以作为 ROS 客户端运行环境。

## 播放规则

- `mode=1`：单个表情播放一次；表情组依次播放一次。
- `mode=2`：单个表情重复；表情组按原顺序循环。
- 当前正在播放时，新请求优先级大于或等于当前优先级即覆盖；较低优先级
  被忽略，服务返回 `success=false` 和原因。没有后台排队或恢复被覆盖的表情。
- 未知 ID、非法 mode、空列表或超过128项的列表整体拒绝，不会播放有效前缀。
- 单次播放结束保留最后一帧，并释放优先级；之后较低优先级也可以开始。
- 播放计时使用 Unity 单调的非缩放时间，暂停物理或调整仿真倍速不会改变表情速度。
- 服务响应中的 `CommonResponse` 按文档保留默认值：`status.value=0`、
  `header.code=0`。**请读取外层 `success` 与 `message`**。

`/face_ui_proxy/status` 在开始、播放项切换和单次完成时发送，播放期间额外
每秒发送一次。`time_to_end_ms` 只包含当前项剩余时长，不累计后续项和循环。
被覆盖的表情不发送 STOPPED(4)。`error_code` 保持未启用的0。
在Unity中显式禁用控制器或显示组件会停止当前播放（STOPPED=4）；
控制器禁用/销毁时解绑两项服务，重新启用后可重新注册。
外部播放统一使用这两项标准服务，私有命令入口及消息绑定已移除。

### 仿真与机器人固件的差异

- Unity 使用程序化图片层，所以 `display_type=4`，资源标识为
  `procedural://x02/emoji/<id>`；不是机器人上的可读取视频路径。
- 初始空闲发 IDLE(0)，接受请求发 RUNNING(2)，单次结束发 FINISHED(3)。
  网页说明当前固件实际主要发送 RUNNING(2)；Unity 补充完成事件方便确认单次播放。
- RPC 传输调用 ID 未暴露给 Unity 回调，因此服务由仿真生成 `trace_id`，
  成功响应的 `message` 同时带出该值，这是仿真扩展；
  标准客户端可通过状态的 ID、优先级及新 sequence 关联播放。
- `/x2_sim/screen/state` 的 `last_request_trace_id`、`last_request_success`、
  `error` 提供最近服务请求的可选诊断；拒绝请求不会改变官方状态话题中的活跃 trace。
  该诊断还包含显示是否就绪、当前名称、播放状态、渲染帧数和剩余时间。
- 当前实现表情相关接口，不提供 PlayVideo / PlayVideoGroup。

### 桥接 QoS 与历史样本

2026-10-12重新核对在线文档，仍要求BEST_EFFORT + TRANSIENT_LOCAL。
当前随包`zenoh-bridge-ros2dds 1.10.1`应用`preserve_writer_qos.patch`，
保留Unity声明的BEST_EFFORT，不再强制提升为RELIABLE。
depth 1为本地设置，在线接口表没有指定history/depth。

BEST_EFFORT发布端不能匹配RELIABLE读者。
TRANSIENT_LOCAL声明不保证迟加入读者收到完成事件；
标准客户端在播放期间订阅状态和心跳，
兼容全部枚举；不强依赖 Unity 补充的 FINISHED 事件或私有诊断话题。
不应提高官方状态话题的发布可靠性来适配读者。

## ID 与本地动画时长

以下时长是 Unity 动画时长，不是官方视频时长。

| ID | 含义 | 秒 |
|---|---|---:|
| 1 | 眨眼 | 1 |
| 10、11 | 平静·眼睛变化 | 各3 |
| 20 | 平静·游戏 | 3 |
| 30–33 | 卖萌四种变体 | 各2.5 |
| 40、50 | 闭眼、睁眼 | 各1 |
| 60 | 无聊 | 3 |
| 70 | 异常 | 2 |
| 80 | 睡着 | 4 |
| 90 | 快乐 | 3 |
| 100、101 | 加倍开心、狂喜 | 各3 |
| 110、120、130 | 悲伤、同情、疑惑 | 各3 |
| 140 | 震惊 | 2.5 |
| 150、160、170 | 撒娇、严肃、思考 | 各3 |
| 180、190 | 愤怒、加倍愤怒 | 各2.5 |
| 200、210 | 崇拜、加倍崇拜 | 各3 |
| 220 | 充电 | 4 |

## ROS 使用示例

仓库根目录，先构建新增接口：

```bash
bash example/ros2_humble.bash build --packages-select aimdk_msgs
```

Windows Player + 镜像网络 WSL 的每个 ROS 终端先设置：

```bash
export X02_DDS_CONFIG="$PWD/unity/Assets/StreamingAssets/ZenohBridge/cyclonedds-windows.xml"
```

调用官方服务播放快乐表情：

```bash
bash example/ros2_humble.bash exec ros2 service call \
  /aimdk_5Fmsgs/srv/PlayEmoji aimdk_msgs/srv/PlayEmoji \
  "{emotion_id: 90, mode: 1, priority: 10}"
```

通过标准服务循环播放快乐、崇拜：

```bash
bash example/ros2_humble.bash exec ros2 service call \
  /aimdk_5Fmsgs/srv/PlayEmojiGroup aimdk_msgs/srv/PlayEmojiGroup \
  "{emotion_ids: [90, 200], mode: 2, priority: 10}"
```

按网页订阅实时状态，可使用best-effort：

```bash
bash example/ros2_humble.bash exec ros2 topic echo \
  /face_ui_proxy/status aimdk_msgs/msg/FaceEmojiStatus \
  --no-daemon --qos-reliability best_effort --qos-durability transient_local
```

当前发布端为 BEST_EFFORT，RELIABLE 读者无法与之匹配；
停止发布后的历史重放须单独验证，不能通过提高订阅可靠性获得保证。
`--no-daemon` 让该终端直接发现话题，避免复用其他域或旧网络配置的ROS CLI守护进程。

屏幕位于机器人脸正面；默认全景视角可能看到背面，可拖动场景视口调整观察角度，
也可通过 `/x2_sim/screen/image` 查看同一份表情像素。

用相同或更高优先级请求 `mode=1` 可结束先前循环。表情不会自动跟随任务或音频变化，
避免覆盖外部ROS控制。

## 工程入口

- ROS定义：`example/ros2_ws/src/aimdk_msgs/{msg,srv}/`
- C#生成：`NavigationSimulation.CompetitionMessageGenerator.GenerateAimdkScreenMessages`
- 场景安装：`NavigationSimulation.CompetitionSceneInstaller.InstallAimdkScreenRuntime`
- 图像与贴合检查：`NavigationSimulation.AimdkScreenValidation.Capture`
- ROS集成探针：`unity/Tools/Zenoh/tests/screen_probe.py`

场景安装只添加表情组件与Shader引用。显示无法初始化时服务明确失败，
不会仅更新状态来假装已经显示。原任务判定、物理碰撞和控制算法不因表情改变。
