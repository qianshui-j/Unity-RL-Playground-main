# 外部 ROS 2 导航参考方案

`eldercare_delivery.navigation` 提供可替换的 ROS 侧导航实现，不是 Unity Player 的运行依赖。
Unity 提供已有地图查询、重定位、实际躯干定位、完整机器人 TF、动态障碍和目标位姿。
参考节点选择停靠位姿，调用 Nav2 求路，再用真实基座反馈跟踪路径。
当前定位和 TF 迁移仍在联调，验收范围见 [定位说明](localization.md)。

```text
Unity /eldercare/competition/target_poses
                    -> eldercare_navigation_demo
Unity /slam/lidar_odom + Unity torso_link→base_link TF
                    -> eldercare_navigation_executor 内部基座状态 -> /cmd_vel
                    -> 同一执行器兼容输出 /odom -> 递送观测及其他消费者
Nav2 ComputePathToPose -> eldercare_navigation_executor 路径跟踪
/cmd_vel -> aimdk_velocity_bridge -> /aima/mc/locomotion/velocity -> Unity
```

定位和目标使用所选地图的 `map` 坐标，先完成 Unity/ROS 轴向转换，再应用地图注册。
Unity 发布的 `base_link` 与实际 pelvis 重合，保留高度和倾角；
参考执行器输出的 `/odom` 同样是完整 `map/base_link` 位姿，不能用投影隐藏身体运动。
输入参数为 `localization_topic`，兼容输出参数为 `base_odom_topic`；
二者分别默认 `/slam/lidar_odom` 和 `/odom`，必须不同。
执行器直接使用转换结果，不通过自身 `/odom` 输出绕回；独立 relay 已退役。
Nav2 在算法内部使用二维状态，局部与全局参考均为 map。
ROS 不广播机器人 TF，没有第二条 odom→base_link，也不建立恒等 map→odom。
当前方案使用仿真真值定位，不声明真实 SLAM。

巡航通过独立的`path_max_forward/lateral/angular`配置，默认0.6/0.5/0.5，
单位依次为m/s、m/s、rad/s。`path_speed_scale`仅缩放巡航速度，
不再从`docking_max_*`派生。前视距离控制路径取点，直线巡航不再被该距离数值限速。
近目标切换到原有精停速度和容差，桌边标定运动不使用巡航上限。
路径中的原地转向另设 `path_turn_max_angular`，通用默认 0 表示沿用巡航转向上限，
生产值 1.0 rad/s；只在 TRANSIT 朝向误差超过 `path_heading_tolerance` 时生效，按误差减速。
该上限同样受 `path_speed_scale` 缩放，行进拐弯、携物返程、连续桌前到达和精停保持各自原上限。
当前物理回归将 `path_max_angular` 设为 1.0 rad/s；携物 TARGET 的曲线航向增益
由 `path_tracking_yaw_gain` 配置，默认 1.25、当前候选 2.0。
曲线平移上限仍由实际请求的角速度与原圆弧关系计算，前向巡航上限仍为 0.4 m/s；
TRANSIT 的路径跟踪增益不受该参数影响。候选是否稳定以四类全流程物理回归为准。

生产配置的 `departure_turn_hold` 在首个去程路径纯转向段内部加入有界位置反馈，
固定入口前视方向，保留真实三维定位；只滤波控制使用的水平位置，不改变 TF 或 `/odom`。
补偿向量不超过 0.18 m/s，原转向上限仍为 1.0 rad/s。原生速度通道及其加速度限制保持。
完成转向后在 0.6 s 内渐退反馈并继续路径；没有新增 `NavigationGoal` 模式或站姿等待。
暂停清空速度历史但保留原位置边界；换请求、定位失效或桌前接管会结束该反馈。
`diagnostics.departure_turn` 提供 `phase`、`anchor`、`reference_yaw`、原始位移、滤波误差、
补偿向量和是否限幅。这里的转向状态独立于旧 `captured` 字段。
按用户要求移除起步转身的地图/实测机体包络净空检查及其专用订阅，
转身不再因该检查的数据缺失、过期或净空不足而中止；保留漂移、倾角、时间及控制反馈约束。
已移除相邻转身采样时间戳间隔超过 0.3 s 即终止任务的检查；恢复新鲜反馈后可继续使用
原位置参考和有界补偿。执行器对当前里程计、时钟推进及控制反馈的新鲜度检查仍保留。

## 启动与替换

```zsh
source /opt/ros/humble/setup.zsh
source example/ros2_ws/install/setup.zsh
ros2 launch eldercare_delivery navigation_stack.launch.py rviz:=true
```

默认启动已有地图初始化器，按 AIMDK 流程查询 `eldercare` 并发送初始像素估计。
`initial_pixel_u`、`initial_pixel_v`、`initial_yaw` 应对应实际站位；
已由其他客户端初始化时可传 `initialize_localization:=false`。
初始化器不依赖 Nav2 就绪或全局 TF；就绪门禁在定位有效、地图匹配、
基座 TF 新鲜后才激活导航，并在失定位时暂停，重置后重新检查。

Unity 目标和开始操作通过本地界面或[WebSocket](operator.md)完成。
参考导航使用独立的 `/eldercare/navigation_demo/target_index`（`std_msgs/msg/UInt32`）选择导航目标，
仅在 Unity 为 `running` 时执行，不改变 Unity 裁判目标。也可向
`/eldercare/navigation_demo/goal_pose` 发送 `geometry_msgs/msg/PoseStamped` 手工目标。

完整 launch 可通过 `reference_navigation:=false` 关闭参考算法，此时需另行启动提供基座
里程计输出的执行器或替代实现。正式递送由自身导航 launch 启动唯一执行器。
`reference_navigation.launch.py` 只启动参考选择器和执行器，便于与已有 Nav2 组合。
`aimdk_interface.launch.py` 仅启动速度桥接，不产生 `/odom` 或启动导航算法。取消和返航接口是：

```zsh
ros2 service call /eldercare/navigation_demo/cancel std_srvs/srv/Trigger '{}'
ros2 service call /eldercare/navigation_demo/return_home std_srvs/srv/Trigger '{}'
```

该参考执行器支持请求替换、取消、超时和返回状态。它不是正式的动态避障性能声明；比赛队伍可以保留地图/odom/AimDK 边界并完全替换停靠策略、规划器和控制器。

导航消息由同一递送包生成：`eldercare_delivery/msg/NavigationGoal`、
`NavigationCancel`、`NavigationStatus`，路线动作是
`eldercare_delivery/action/NavigateRoute`。字段和现有话题保持不变；
迁移部署应重新构建全部消费者，不混用旧消息包生成的类型。

执行器兼容的有界内部模式（消息字段不变）：`CLEARANCE=7` 沿目标航向向后清场，达到目标纵向平面前约 0.08 m
时释放后退指令并返回成功，不检测物理停稳、不等待站姿、不执行停稳后补充动作，
供起步直接衔接桌前导航。横向漂移范围为 ±0.30 m，预算 35 秒，仍检查新鲜反馈和运行状态，
不启动低速横移追点。`RETREAT=4` 携物退让到达原捕获范围后同样立即返回成功，
不等待站姿、速度归零或稳定计时，由工作流直接发起返程 `TARGET`；
保留新鲜反馈与退离范围检查，桌前抓取及最终放置前的停稳合同保持。
`FACE_TABLE=8` 仅调整桌面航向，捕获误差 0.04 rad、停稳后最多 5°，
实际漂移上限 0.12 m，35 秒预算及最多一次停稳后补充动作；失败时禁止机械臂准备和 SDK 抓取。
新模式使用既有直接速度通道，避免普通平滑器的停车尾迹继续推动机器人。
当前生产起点先按新鲜里程计实测位置和航向后退 0.60 m（`CLEARANCE`），
不等待物理停稳，随后只发一个 `TRANSIT`，按所选物品直接使用
`workflow/delivery.py:GOALS` 的桌前目标与桌面法向。`ALIGN=6` 模式及
`departure_turn_*` 专用参数已删除，模式编号 6 不再接受；不下发独立起点转向目标。
`path_initial_reverse_distance=0.0`，路线转向由同一次请求的路径跟踪处理。
生产启用 `transit_align_heading=true`、`transit_continuous_arrival=true`。
最后规划路段边走边对齐，距目标 0.08 m、机体横向误差 0.03 m、朝向误差 0.06 rad 内捕获；
捕获后只停车一次，停稳后仍核验位置 0.30 m 和航向 5°。
预算 35 秒，失败不追加追点或补转，也不回退到旧的停车后精确对接。
Nav2 允许在目标 0.50 m 范围内寻找路径终点；连续末段可接纳不超过 0.55 m 的终点偏差。

当前去程不再使用共同中央点、`CENTER_TURN=9`、`FACE_TABLE=8`、
桌外瞄准或二次入口对齐。上述有界转向消息保留兼容接口，不能绕过实际正对检查。
桌前 `GraspHandoff.admit_at_table` 检查实际停稳、新视觉与原 SDK 完整轨迹准入。
仅 SDK 近身拒绝可触发有界后退恢复：先校验后退候选可达，再以 `GRASP_ADJUST` 后退，
停稳后重新感知并完整校验；每次请求 2～5 cm、累计至多 10 cm、实测总位移至多 12 cm，
最多三次并受既有交接预算约束。其他错误中止；准入成功后原抓取入口才抬臂。
详见[直接桌前导航](../plans/direct-table-navigation.md)。

停车区域合同新增 `capture_policy=measured_forward`，只接受 0.20 m/s 的单向前进；
在剩余前向距离 0.08 m 时按实际里程计释放指令，允许连续前进中的小侧向修正；
停止后保留原物理停稳检查，禁用停车补偿脉冲。区域外停车会返回失败，
只有重新感知后原 SDK 对实际位姿的完整抓取检查通过，流程才可交接；不会把名义区域当作抓取许可。
该策略不携带或声称通过旧平台停车标定。旧 `calibrated` 分支的 0.08/0.3 m/s 合同保持原语义。

正式递送 profile 开启 `target_precision_control`：TARGET 最终停靠段的移动和停止
走同一条直接速度通道，避免正常通道的平滑拖尾继续推动机器人；
路径跟随保持正常通道。停止后仍核验实际位姿和物理停稳，不放宽停车容差。
该参数在通用执行器中默认关闭，位于递送包 `config/navigation/override.yaml`。

巡航段（`TARGET`/`TRANSIT`）支持双触发异步路径重规划（`path_replan_enabled`，默认 `true`），订阅 `/global_costmap/costmap`（`nav2.yaml` 已将 `global_costmap` 更新与发布频率设为 5 Hz）：周期触发默认 `path_replan_interval_sec=1.5`（后台异步不停车），前方阻挡触发前视 `path_replan_obstacle_lookahead=1.8` m、致命阈值 `path_replan_lethal_cost=253`（忽略目标 0.45 m 内桌沿射线抖动；触发时先发零速制动再异步绕行）。起步转身、连续桌前到达、精停区、倒车起步及剩余距离小于 `path_replan_min_remaining_distance=0.75` m 时门控禁止切路径；切换采用滞回规则（`path_replan_improvement_margin=0.15`）防振荡，阻挡重规划失败触发一次 `ClearEntireCostmap` 恢复，连续失败 `path_replan_max_consecutive_failures=3` 次返回 `NavigationStatus.FAILED`。`diagnostics.path_replan` 实时输出 `phase`、`trigger`、`reason`、`blocked_distance_m` 与 `waypoint_count`。

## 地图重生成

修改固定场景碰撞体后，通过 Unity 菜单 `Robotics > Navigation 2 > Export static Nav2 map`，或执行：

```zsh
"$UNITY_EDITOR" -batchmode -quit -nographics -projectPath "$PWD/x02-eldercare" \
  -executeMethod NavigationSimulation.UnityNav2MapExporter.ExportElderCareBatch \
  -logFile /tmp/x02-map-export.log
```

地图导出到 `example/ros2_ws/src/eldercare_delivery/maps/eldercare_static/`，构建后随ROS包安装，分辨率为 0.05 m/cell；默认排除挂载 `MovableObstacleItem` 的可移动家具及其联动部件（批处理可传 `-nav2IncludeMovableObstacles` 临时包含），可移动家具与任务物体通过 `/unity/obstacles` 进入运行时 costmap。当前工作区已包含导出地图，也可重新导出后构建或通过`map:=...`指定地图。
