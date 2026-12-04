# X02 比赛接口

正式启动入口在ROS运行包，见[当前运行说明](../../example/ros2_ws/src/eldercare_delivery/README.md)。
旧Unity导航/抓取求解器、自动任务入口和NavMesh组件已移除。

## 责任边界

Unity Player 提供物理环境、时钟、地图对应的世界真值、机器人状态、底层关节/步态执行、重置、安全保护及本地评分。外部 ROS 节点负责导航、抓取规划、任务流程和完成判定。本页的`/eldercare/competition/*`属于项目自定义仿真接口，不是AimDK标准接口。

接口公布四个物体的仿真位姿和元数据，供任务约定下的定位、诊断及裁判核验。
当前正式抓取感知通过外部ROS的RGB-D与离线检测执行。

## 生命周期

| 方向 | 名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| Unity -> ROS | `/eldercare/competition/status` | `std_msgs/msg/String` | JSON：episode、状态、时间、目标、种子和判定详情 |
| Unity -> ROS | `/eldercare/competition/target_poses` | `geometry_msgs/msg/PoseArray` | `map` 坐标下物理/渲染包围盒中心位姿，不使用导入模型底部 pivot |
| Unity -> ROS | `/eldercare/competition/target_metadata` | `std_msgs/msg/String` | 位姿数组对应的 index、id、type、available 和 ROS FLU 顺序的 size_m |
| ROS -> Unity | `/eldercare/competition/events` | `std_msgs/msg/String` | 选手侧可审计练习事件：episode_id、event_id、rule_id、detail |
| Unity -> ROS | `/eldercare/competition/score` | `std_msgs/msg/String` | 单轮得分与分项证据 |
| ROS -> Unity | `/eldercare/competition/visualization` | `std_msgs/msg/String` | JSON 路径或语义标注；仅显示选手提交结果，不以场景真值冒充识别结果 |

可视化 JSON 的 `kind` 为 `path/obstacle/table/clear`，坐标系必须为
`frame_id=map`。路径使用 `points:[{x,y,z},...]`；标注使用唯一 `id`、
显示 `label`、中心 `position` 和平面 `size`。只有路径已经实际显示且机器人
到达作业区后，练习评分才记录“展示规划路径并准确到达作业区”。

状态为`paused/stopped/failed`时任务动作被禁止，机器人跌倒、环境碰撞、目标掉落和超时保护仍生效。
物品落到托盘不立即终止动作；Unity等候夹爪分离、执行器释放控制、物品稳定及机器人停稳，
满足本地完成条件后发布`stopped`与`delivery_completed:true`，冻结计时和物理。
Unity不发布`finished`，ROS运行阶段仍只在算法端记录。

启动和复位期间状态为`resetting`，不接受任务动作。Unity同步恢复站姿驱动目标、
清零关节速度及旧命令，恢复`STAND_DEFAULT`；在实际根速度、角速度、倾角、高度、
全身关节速度与步态均稳定持续0.25秒后才发布`ready`。这段准备不计入任务时限。
开始操作再次由Unity确认当前姿态可用。根节点仍是自由物理基座，运行中不靠锁根或反复瞬移维持就绪。
ROS只等待Unity生命周期完成，不另加4秒启动等待或5秒Ready保持窗口。
重置关闭执行门禁并恢复站姿；ROS观察回合变化后取消旧子动作，确认清理后才接纳新任务。

开始、暂停、继续、重置、目标和种子选择只通过Unity本地界面或
[WebSocket操作接口](operator.md)执行。ROS侧只观察生命周期状态；
`pause_requested`表示待完成的暂停意图。不存在ROS UI命令/状态桥接。
运行阶段只保存在ROS本地工作流记录中，Unity右侧显示头部RGB与深度画面。

## 底盘和观测

| 方向 | 名称 | 类型 |
| --- | --- | --- |
| ROS -> Unity | `/aima/mc/locomotion/velocity` | `aimdk_msgs/msg/McLocomotionVelocity` |
| ROS -> Unity | `/aimdk_5Fmsgs/srv/SetMcInputSource` | `aimdk_msgs/srv/SetMcInputSource` |
| Unity -> ROS | `/slam/lidar_odom` | `nav_msgs/msg/Odometry` |
| Unity -> ROS | `/clock` | `rosgraph_msgs/msg/Clock` |
| Unity -> ROS | `/unity/obstacles` | `sensor_msgs/msg/PointCloud2` |

底盘命令和控制权均有超时，断联后速度归零。比赛执行器使用学习步态直接驱动关节和物理底座，不对根节点做瞬移；零速时仍由策略维持动态平衡。目标速度边界为前后 `-1.0～+1.2 m/s`、侧向 `-1.0～+1.0 m/s`、角速度 `-1.0～+1.0 rad/s`。启动门限和步态deadband保持原有逻辑，加速度上限仍为 `0.45/0.45 m/s²` 和 `0.50 rad/s²`。

超出目标速度边界的命令会被限幅，违规时间仍按每秒5秒折算为罚时。连续0.20秒超过速度边界或触发既有严重加速度保护，或持续0.10秒尝试把机器人足迹移入障碍物，会进入`failed`。边界内速度不再被旧的低速包络限幅或记为超速。watchdog断流停车不计为加速度违规。`/eldercare/competition/status`的`navigation_metrics`包含`path_length_m`、`unsafe_command_sec`、`limiter_interventions`、`collision_count`、`collision_blocked_sec`、`penalty_sec`和`adjusted_time_sec`。

## 机械臂和夹爪

Unity直接提供AimDK控制服务、上肢话题和HAL反馈，详见[控制接口](control.md)：

| 方向 | 名称 | 类型 |
| --- | --- | --- |
| ROS -> Unity | `/aima/hal/joint/arm/command` | `aimdk_msgs/msg/JointCommandArray` |
| Unity -> ROS | `/aima/hal/joint/arm/state` | `aimdk_msgs/msg/JointStateArray` |
| ROS -> Unity | `/aima/hal/joint/hand/command` | `aimdk_msgs/msg/HandCommandArray` |
| Unity -> ROS | `/aima/hal/joint/hand/state` | `aimdk_msgs/msg/HandStateArray` |

手臂使用 14 个 SDK 原始关节名和弧度单位。命令支持 position、velocity、effort、stiffness、damping，非法数值被忽略，位置按 SDK/URDF 限位截断，0.25 秒断流后保持实测位置。CLAW 夹爪位置归一化为 `0=闭合`、`1=打开`。

抓取轨迹规划及命令发送使用 `example/ros2_ws/src/x2_grasp/` 抓取包，
直接连接Unity提供的AimDK服务和话题。ROS负责导航、停车交接、抓取、
返程与放置的顺序；Unity负责真实关节/夹爪执行、反馈和物理判定。

## 最终完成的判据

导航/抓取动作完成后，ROS执行放置与撤手，
根据同回合的新鲜实测释放、支撑、速度和控制权反馈执行即时检查。
不再等待3秒稳定确认或额外10秒释放观察。检查允许`running`或同回合已由Unity
物理判定完成的`stopped + delivery_completed:true`；两种状态都必须满足全部释放事实，
不能用暂停、任意Stopped或成功文本代替真实物理反馈。
Unity本地结束还要求目标离递送点小于0.10 m、稳定放置达到场景设定时间、
无夹爪/底盘碰撞且根和关节实际停稳。结束后计时冻结，不能被继续按钮恢复。
ROS在释放核验、子动作清理及新鲜的Unity本地完成状态全部确认后保存`passed`；
清理失败不得报告通过。ROS不发送仿真开始、暂停、重置或完成阶段。
结果字段`release_observation`记录`confirmation_mode=immediate`及确认样本时间，
不再表示持续观察窗口。
这些是本项目ROS递送程序的检查，不宣称为AimDK标准行为。

## AimDK 一致性

接口定义位于`example/ros2_ws/src/aimdk_msgs`，既有SDK来源记录在
`UPSTREAM.json`；表情接口另有`SCREEN_INTERFACE_SOURCE.json`。
接口更新后应重新构建ROS消息并同步生成Unity绑定。

Player 可用 `--ros-ip ADDRESS --ros-port PORT` 配置Zenoh连接，默认本机
7447。Player自动启动随包的本平台原生DDS bridge；不再提供旧TCP Endpoint。
