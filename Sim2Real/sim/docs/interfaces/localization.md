# AIMDK 地图与定位

Player提供地图查询、重定位状态、`map/torso_link`全局定位及机器人TF。
完整递送的验收状态和未完成项见[验证说明](../validation.md)。
本页不声明真实激光 SLAM、建图接口或 5.5.3 自主导航接口已经实现。

## 重定位与全局定位

向 `/integrated_command` 发送 `start_relocalization:<map_id>`，
约 1 秒后向 `/relocalization_pose` 发送初始像素位姿：

```bash
ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local \
  /integrated_command std_msgs/msg/String "{data: 'start_relocalization:1'}"
# 约 1 秒后：
ros2 topic pub --once --qos-reliability best_effort \
  /relocalization_pose geometry_msgs/msg/Pose \
  '{position: {x: 51.0, y: 26.0, z: 0.0}, orientation: {w: 1.0}}'
```

上述像素是当前场景初始站位附近的估计，不适用于已移动到其他位置的机器人。
命令使用 RELIABLE + TRANSIENT_LOCAL，初始位姿使用 BEST_EFFORT + VOLATILE；
仿真实现的 KEEP_LAST depth 为 1。官方话题表未规定 depth。

首次未定位时不发布 `/slam/lidar_odom` 或 map 到机器人的根 TF。
成功后以标称墙钟 10 Hz 发布真实 torso_link 的三维位置、完整四元数和
躯干局部坐标下的速度；frame_id=map、child_frame_id=torso_link。
时间戳使用当前运行模式的统一 ROS 时基，速度按相同时间戳差分。
协方差为零，表示这里使用确定性的仿真真值，不表示实机定位精度。
仿真时钟暂停时不重复发布相同时间戳的样本；定位状态保持有效。

本项目的初始估计准入约定为：命令后 1 秒至 15 秒内接收，
像素位于地图自由区域，位置误差不超过 0.75 m、地图 yaw 误差不超过 45°。
初始 z 固定为 0，四元数须有限且非零；校验使用归一化的地图 yaw，
不把用户给出的高度或倾角写进真实躯干输出。
这些误差门限及非零姿态处理是仿真实现约定，官方零姿态示例未规定该行为。
初始估计用于校验，不能瞬移机器人或修改已有地图注册。

重复命令重新进入等待状态；无效 ID、错误估计和超时不会建立定位。
重置、切图请求或传输失效撤销定位发布，恢复需要新的命令和初始估计。
建图命令只给出不支持的诊断，不创建或保存地图。

`/x2_sim/localization/state` 是仿真诊断扩展，包含 session_id、generation、
state、地图标识、错误以及本次定位的时间边界，不属于官方消息。
项目 ROS 消费者用它清理旧回合缓存，并校验定位样本时间戳；
外部客户端也应使用新鲜样本确认本次请求，不能把任何历史 Odometry
都解释为刚刚重定位成功。

## Unity TF 所有权

Unity 根据实际连杆姿态维护整棵树，以 `map → torso_link` 为全局入口。
腰部链反向连接到实际 pelvis；`x2_measured/pelvis → base_link` 使用
已核定的模型单位固定关系，因此 base_link 保留实际高度、roll、pitch 和 yaw。
双臂、双腿、真实夹爪、相机安装及光学坐标关系均由 Unity 采样。
相机与点云需要时，统一 TF 发布入口提供对应采集时间的变换，
不以 GPU 回读完成或网络到达时间替代采集时间。
夹爪包含 SDK 定义的 20 个机械节点；没有独立 ArticulationBody 的固定节
和闭环参考节点也从实际 Transform 采样，重复视觉网格不作为机械 TF。
RGB-D 可在首次定位前独立发布；查询图像时刻的 map 变换时，必须选择
本次定位建立后的图像，不能要求旧图像具有当时尚未建立的全局定位链。

Unity 不发布导航投影 frame。ROS 示例只消费 Unity 的 TF，
由导航执行器按同一采样时间的 torso→base_link 换算完整基座里程计供 `/odom` 使用；
其 header 为 map、child 为 base_link，不广播或覆盖机器人 TF。
执行器内部直接消费该结果，是 `/odom` 的唯一发布者，不订阅自身输出。
定位失效、状态心跳过期、会话/代次变化和仿真时钟回退清理 TF 配对及速度历史；
恢复首帧速度为零，暂停期间不重复发布相同时间戳来伪造新测量。
临时心跳过期时导航停车等待新反馈，不直接判任务失败；
明确失定位、会话/代次变化或时钟回退仍撤销当前导航请求。
Nav2 内部提取二维状态，局部和全局参考均使用 map。
树中的名称与所有权如下：

```text
map
└─ torso_link
   ├─ x2_measured/waist_pitch_link
   │  └─ x2_measured/waist_yaw_link
   │     └─ x2_measured/pelvis
   │        ├─ base_link
   │        └─ 双腿实际连杆链
   ├─ x2_measured/head_yaw_link
   │  └─ x2_measured/head_pitch_link → 相机安装及光学坐标链
   ├─ 左臂实际连杆链 → 左夹爪
   └─ 右臂实际连杆链 → 右夹爪
```

双臂、双腿和相机链的文字为结构说明，具体frame取自实际命名连杆。
除 `torso_link`与 `base_link`外，机器人连杆使用 `x2_measured/`前缀。
当前SDK模型的pelvis/base_link为单位固定关系；腰部链由实际姿态反向连接，
不能用固定的torso高度偏移替代。每个child只有一个父节点和一个权威发布者。
定位与RGB-D采样共用Unity发布入口，按child/stamp去重；
ROS不另发map→odom、odom→base_link或第二份机器人状态TF。
重置、切图或定位失效后，消费者需校验会话、定位代次和新采样，
不能用TF缓存或TRANSIENT_LOCAL残留样本证明重新就绪。

## 查询已有地图

Player 自身提供 `/aimdk_5Fmsgs/srv/GetStoredMapByName`，
类型为 `aimdk_msgs/srv/GetStoredMapByName`。该服务不需要
Nav2 或 `eldercare_delivery` 节点运行。
请求、响应及递归消息定义来自官方 SDK v1.1.0 制品，
包含 `Region` 的官方常量；来源、制品哈希和字段核验记录见
[来源记录](aimdk-localization-source.json)。

```bash
source /opt/ros/humble/setup.bash
source example/ros2_ws/install/aimdk_msgs/share/aimdk_msgs/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=70
ros2 service call /aimdk_5Fmsgs/srv/GetStoredMapByName \
  aimdk_msgs/srv/GetStoredMapByName '{map_name: eldercare}'
```

ROS 域和 DDS 配置须与 Player 一致；Windows Player 与 WSL 客户端的配置
见 [Zenoh 接入说明](../zenoh-transport.md)。服务使用既有 ROS 服务通信实现。
官方文档未指定该服务的特殊 QoS，本项目不额外声明固件服务 QoS。

预置地图位于 Unity 工程的 `Assets/StreamingAssets/AimdkMaps/`，
构建时随 Player 分发：

| 项目 | 值 |
|---|---|
| 名称 | `eldercare`，精确匹配、区分大小写 |
| ID / 版本 | `1` / `2`，重启和重复查询保持稳定（v2 移除可行走区 4 组可移动家具，仅保留静态骨架） |
| 尺寸 | 82 × 122 |
| 分辨率 | 0.05 米/格 |
| 栅格原点 | `(-2.04999995, -3.04999995, 0)`，原点 yaw=0 |
| 地图与 Unity 世界 | `ROS x=Unity z, ROS y=-Unity x, ROS z=Unity y` 后为单位变换 |
| 栅格顺序 | 自左下角起，x 方向连续，逐行向上；值为 `-1/0/100` |
| 拓扑 | 未配置；五个拓扑数组均为空 |

成功返回 `code=0`，包含元数据、栅格、稳定 ID/版本和 PNG 路径。
`map_info.resolution` 使用标准 `nav_msgs/MapMetaData` 的米/格。
`map_load_time` 保持零值：预置资源没有实时建图或地图创建时间。
`map_path` 是 **Player 所在机器** 的绝对路径，不是远程下载 URL；
Windows 路径不能直接在另一台 Linux 客户端读取。栅格经服务返回，
PNG 可从对应 Player 交付目录获取。

非零返回码是本项目的仿真约定，官方只规定零表示成功：

| 返回码 | 行为 |
|---|---|
| `1` | 空名称、未知名称或大小写不匹配；不返回地图 ID/栅格 |
| `2` | 地图目录缺失、配置损坏、PNG 损坏或不一致、名称/ID 重复；整个目录拒绝提供有效地图 |

启动时校验元数据、栅格长度和值域、PNG 哈希、图像尺寸及图像与栅格逐格一致性。
目录内任意地图损坏或名称/ID 有歧义时，服务继续可查询并返回 `2`，
Player 日志给出具体原因。运行时地图视为只读快照；
修复磁盘资源后重启 Player 才装载修复结果，不提供地图创建、编辑或保存 API。

## 资源来源与更新

地图来自仓库已有的
`example/ros2_ws/src/eldercare_delivery/maps/eldercare_static/`，
导入器转换已有地图，不重新采样场景。
既有资源变更后，可执行以下转换与打包命令：

```bash
python3 unity/Tools/Maps/import_existing_map.py \
  example/ros2_ws/src/eldercare_delivery/maps/eldercare_static \
  unity/Assets/StreamingAssets/AimdkMaps --id 1 --version 1
```

同一地图更新数据时保留 ID 并显式增加版本号。导入工具检查原有
PGM、YAML、场景导出元数据的维度、分辨率、原点和阈值含义；
只接受已知的现有世界注册关系，不推断新场景的地图注册。
资源 JSON 记录原始 PGM 和元数据哈希，PNG 由该 PGM 无损转换。
`.meta` 文件须随资源一起保留。

运行时地图模型支持显式 `mapFromWorldTranslation`（ROS 米制 xyz）
和 `mapFromWorldYaw`（ROS 绕 z 的弧度），计算
`T_map_torso=T_map_world×T_world_torso`。定位根、目标物和传感器使用
同一地图注册；ROS 导航执行器消费 map/torso_link，并通过 Unity 的真实 TF
换算 map/base_link。

资源中的 `grid_map_info.txt` 为后续重定位提供像素原点：
第一行为 pixel/m，第二行为原点 u/v，第三行为宽/高。
与 `MapMetaData` 的角点原点相区别，本项目以左上角像素中心为 `(u,v)=(0,0)`，
采用半格偏移；零旋转时与官方给出的
`x=(u-origin_u)/pixels_per_metre`、`y=-(v-origin_v)/pixels_per_metre`
一致。这是对官方未完整规定的像素取样位置所作的仿真约定。
非零地图原点旋转由地图模型显式变换。
初始姿态 yaw 用于校验地图朝向，初始 z 必须为零；真实输出的高度和倾角
来自 torso_link 的实际姿态，具体准入约定见上文。

## 验证

接口客户端探针仅导入标准 Python、`rclpy` 与 `aimdk_msgs`：

```bash
python3 unity/Tools/Zenoh/tests/stored_map_probe.py \
  --output validation/aimdk-localization/stored-map.json
# Windows Player + WSL 客户端时加 --windows-bridge
```

探针检查实际服务发现、CDR 往返、重复查询稳定性、数据值域/尺寸、
空拓扑和未知名称失败行为。跨 Player 重启的 ID/数据一致性需要
比较不同运行的报告。资源与坐标测试入口为 `AimdkStoredMapTests`，
导入一致性测试入口为：

```bash
python3 -m unittest discover -s unity/Tools/Maps/tests -v
```

定位与TF回归还应覆盖多站位、多朝向、含平移与旋转的地图注册、
腰部运动、同戳RGB-D变换、定位失效及恢复。每个平台使用实际Player运行，
分别记录接口结果和完整任务结果；当前业务边界见[验证说明](../validation.md)。
