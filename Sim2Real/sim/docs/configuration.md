# 配置位置与优先级

牛奶两爪接触保持的执行参数位于 `OmniHandGripperController`：
`enableClawContactHold=true`、`contactPreloadDegrees=4`、
`contactTargetSpeedDegrees=10`、`contactStiffness=40`、`contactDamping=6`。
保持使用 SDK 命令给定的有限力矩，本场景每爪最大 1.4 N·m。
Player 参数 `--disable-claw-contact-hold` 仅用于关闭该功能进行物理对照；
`--claw-hold-preload-deg`、`--claw-hold-stiffness`、`--claw-hold-damping`
可覆盖相应保持参数。它们不改变普通开合驱动参数或步态策略。
执行语义及独立诊断流见[原生控制接口](interfaces/control.md)，
设计与验收目标见[接触稳定方案](plans/milk-gripper-contact-stability.md)。

| 设置 | 所有者/位置 |
|---|---|
| Player默认输出 | `example/ros2_ws/src/eldercare_delivery/config/runtime.json` |
| 外部操作入口 | Player `--operator-host`、`--operator-port`，默认 `127.0.0.1:8765`；协议见[WebSocket](interfaces/operator.md) |
| 正式回合上限 | Unity场景的`CompetitionRuntimeController.episodeTimeoutSeconds`，默认300秒，仅UI展示 |
| x2_grasp基础与递送覆盖参数 | `config/grasp/baseline.yaml`、`override.yaml` |
| 桌边IK预算、目标IK偏移与已标定运动模型 | `config/grasp/handoff.json` |
| 导航基础与精调覆盖 | `config/navigation/baseline.yaml`、`override.yaml` |
| 目标名称、识别描述、别名、夹持和音频绑定 | `config/grasp/override.yaml`，复用SDK目标目录 |
| 检测模型/固定版本/置信度与尺寸过滤 | `config/perception/offline_grounding.json` |
| SDK运动学URDF | `example/ros2_ws/src/x2_grasp/urdf/x2_ultra_plus_omnipicker_omnipicker.urdf` |
| 可选机器人/目标物理几何快照 | `example/ros2_ws/src/x2_grasp/urdf/simulation/`，递送运行时不加载 |
| 实际离线权重 | `example/dependencies/huggingface/hub/` |
| ROS环境、缓存与项目位置 | `example/setup.bash`及环境入口 |
| ROS构建、安装和日志 | `example/ros2_ws/{build,install,log}` |
| 世界、机器人、碰撞和裁判 | Unity场景及ProjectSettings |

完整流程在 `example/ros2_ws` 这一份colcon工作空间内构建。

Unity 不再接收 ROS 运行阶段来切换时钟速度。仿真速度保留至多 2 倍的控制速率上限；
旧 `--grasp-sim-speed` 参数若设置更低值，现对整个仿真应用该上限。

表中省略完整前缀的config路径位于`eldercare_delivery`包。安装后通过ROS share定位；源码回退也按包名发现，不依赖旧文件深度。

抓取参数加载次序为baseline→override，导航为baseline→override。修改参数后需要重新验证对应行为。

四个规范目标为 `cup`、`medicinebottle`、`medicinebox`、`milk`。
SDK抓取、桌边感知和识别适配层读取同一份SDK目标目录；
旧 `bottle` 仅作为药瓶别名，`bread` 仅作为药盒迁移别名，牛奶始终使用 `milk`。
药盒识别描述为 `an upright orange pill box.`，对应场景中的直立橙色药盒。
本地检测请求携带目录中的描述，检测器不保存另一份名称、提示词或标签目录；
`selection_overrides` 只保存可选的置信度和尺寸过滤差异，新目标使用默认过滤即可。
HTTP检测协议版本为2，响应必须匹配请求的目标、描述、图像哈希和尺寸；
复用服务还须匹配模型配置哈希与协议版本。既有旧服务不自动重启或覆盖。
需要独立检测服务时，`services.launch.py` 与 `delivery.launch.py` 的 `worker_port`
须选择同一个本地端口。
目标音频使用SDK已有的通用完成素材，避免旧面包播报；描述不会自动生成语音。

`handoff.json` 的 `target_ik_offsets_m` 按SDK规范目标名保存抓取点偏移，
坐标为机器人 `base_link`。药瓶默认 `forward=0.02`、`vertical=-0.01`：
在原SDK参数上增加2 cm前伸、降低1 cm抓取高度，
对应 `grasp_x_offset=0.02`、`grasp_plane_z=0.13523001108115546`。
桌边IK准入、停车候选和实际SDK抓取共享此计算；每个目标使用基础参数的副本，
偏移不随重试累加，也不带入杯子、药盒或牛奶。

导航执行器的 `localization_topic` 默认 `/slam/lidar_odom`，`base_odom_topic` 默认 `/odom`。
输入使用 AimDK 躯干定位加同戳 Unity TF，输出为完整基座里程计，两个话题必须不同。
`navigation.launch.py` 公开同名参数；独立的 `start_odom_relay` 参数已退役。
改变兼容输出话题时应同步配置递送观测、参考目标选择器和 Nav2 的实际消费者。

递送速度配置位于两份`override.yaml`及`config/navigation/nav2.yaml`，
原始SDK参数文件保持不变：

- 路径前视距离0.35 m、航向窗口0.35 rad，路径交接距离0.05 m；
  最后一个路径段距预备点0.30 m时固定切入停车控制，
  避免机体漂移跨越距离边界后又切回路径航向控制。
  步态切换不再额外固定等待，连续实测停车确认保留1.0 s。
  中央位置独立使用0.30 m容差、`transit_align_heading=false`，不要求先对齐固定航向，DIRECT中间接近点使用0.08 m/0.12 rad容差。
  局部目标采用历史成功抓取附近的实际基座位置，不将一次观测的停车偏差直接加到目标上；
  抓取停车区域及新鲜SDK IK准入保持独立。
- 巡航与精停独立配置：`path_max_forward/lateral/angular` 为
  0.4 m/s、0.5 m/s、1.0 rad/s。路径朝向误差超过 `path_heading_tolerance` 时，
  去程 TRANSIT 原地转向单独使用 `path_turn_max_angular=1.0 rad/s`，接近路径朝向时按误差减速；
  通用默认值 0 表示沿用巡航转向上限。`path_speed_scale`同步缩放这两类路径上限。
  生产配置启用 `departure_turn_hold=true`，在去程首段纯转向内固定参考方向并保持入口位置。
  位置/速度增益为 `departure_turn_position_gain=1.5`、`departure_turn_velocity_gain=0.25`，
  平移补偿向量模长限制 `departure_turn_correction_limit=0.18 m/s`，不使用行进最小速度抬升。
  定位滤波周期 0.6 s，反馈启用/退出半径为 0.035/0.015 m；转向退出后 0.6 s 渐退补偿，
  不增加导航请求或停稳等待。漂移超过 0.25 m、预算超过 20 s 或物理反馈异常时停止。
  已按要求移除起步转身的地图/实测碰撞包络净空检查，不再为该检查订阅地图和完整机体 TF。
  只对去程首段转向生效，携物返程、普通行进拐弯和桌前到达保持原控制。
  普通路径经过20 Hz Nav2速度平滑器，其包络为0.6/0.5/1.0，覆盖执行器上限，
  横移与转向的负向限值同步，倒退精停保留0.20 m/s限制。
  Unity和AimDK速度桥的接口边界为前后
  -1.0～+1.2 m/s、侧向±1.0 m/s、转向±1.0 rad/s，启动门限保持原有逻辑。
  修改ROS速度参数时须同时核对Player实际包络，不能只按发送值判断提速。
  加速度上限仍为0.45、0.45、0.50。提高DWB参数不会直接提高递送执行器的速度：
  该执行器调用Nav2求路径，然后自己跟踪里程计。直线路径按巡航速度前进，
  曲线受可用角速度约束，最后一段按剩余距离减速；进入目标邻域后使用精停上限。
  携物 TARGET 的 `path_tracking_yaw_gain` 默认 1.25，当前物理候选为 2.0；
  根据实际请求的转速计算原有圆弧限速，去程 TRANSIT 的跟踪增益不变。
  目标去程使用0.35 m前视距离与0.35 rad转向门限，
  先修正明显航向误差，再沿路径前进，降低绕椅子时切角的风险。
  直线前进上限仍为0.4 m/s，曲线和目标邻域会降低速度。
  精停指令包络为0.4 m/s、0.3 m/s、0.6 rad/s；
  近目标转向上限、DIRECT各轴上限和退让纵向上限由独立参数配置，
  DIRECT前后指令为0.20～0.25 m/s、侧向为0.30 m/s，
  不再额外压到旧策略的0.12/0.08；这是策略输入，不能视为实际机体速度。
  DIRECT以`direct_yaw_gain=3`修正航向，先将航向误差收敛到0.12 rad再平移。
  移动时的转向最小指令为0.15 rad/s；DIRECT原地转向为0.30～0.60 rad/s；预备点转向下限由独立的
  `transit_min_angular=0.30`配置，避免微调参数影响桌外转向。
  DIRECT通过`direct_separate_axes`每次只修正一个平移轴；先在桌外消除侧向误差，
  当前轴进入位置容差的一半后才换轴，不因另一轴误差稍大而反复切换。
  单轴DIRECT复用方向匹配的实测停车偏移（平移最多6 cm、航向最多0.08 rad），
  提前捕获补偿后的目标；换向时不使用上一方向的尾迹，最终仍检查原目标位姿与物理停稳。
  旧标定分支保留0.08 m/s模型；正式抓取入口使用下述0.20 m/s实测捕获分支。
  AimDK桥接的运动发送跟随Unity时钟推进，避免同一时间戳发送不同非零速度；
  停车及看门狗零速度仍立即发送。
- 起点先沿新鲜里程计测得的机身朝向后退 0.80 m（`CLEARANCE`），不等待物理停稳，随后
  再下发所选桌前的一个 `TRANSIT`，目标包含靠近桌子的坐标和桌面正对朝向。
  不再单独下发起步朝向请求；首段路径转向使用上述 `departure_turn_*` 反馈参数。
  `path_initial_reverse_distance=0.0`，过道转角纳入同一个 Nav2 规划请求。
  去程开始前将手臂收至既有 `INITIAL` 关节姿态；桌前停稳并通过航向及 SDK 检查后执行原 SDK 抓取。
- 四类目标按 `workflow/delivery.py:GOALS` 直接导航到各自桌前，并在行走末段对齐桌面。
  保留 `transit_continuous_arrival=true`，捕获后一次停稳；不经过共同中央点，
  不下发中央转身、桌前独立转身或二次入口对齐。
  `GraspHandoff.admit_at_table` 检查实际停稳、正对、新视觉及原 SDK 可达性。
  SDK 明确报告近身不可达或接近距离不足时，先验证后退候选的 SDK 可达性，
  再以 `GRASP_ADJUST` 沿机身后方微调并重新感知。候选抓取前伸以 SDK 近身下限加
  0.05 m 为目标；每次请求后退 0.02～0.05 m，累计请求不超过 0.10 m，
  实测总位移不超过 0.12 m，最多 `final_adjust_max_attempts=3` 次，恢复预算沿用
  `handoff_total_timeout_seconds`。微调成功只代表停稳并取得进展，仍须新视觉和完整 SDK 检查。
  其他错误直接退出。详见[直接桌前导航](plans/direct-table-navigation.md)。
  当前物理回归候选将停止前捕获范围设为 `transit_capture_distance=0.08 m`、
  `transit_capture_yaw=0.03 rad`，`transit_arrival_reverse=true`。
  已移除 `transit_capture_phase_start/end`：实测位置和朝向满足后立即停车，
  不再保持上一条移动指令等待相位。接近速度使用距离与朝向联合调节，降低小朝向误差造成的过度减速。
  `target_continuous_arrival=true` 让返程在最后直通路段、距递送目标不超过 0.55 m 时
  连续接入对位；不在 0.30 m 处先停稳，也不经过旧对接的内部轴切换停稳等待。
  递送移动捕获范围为 0.05 m、横向 0.03 m、预测停车朝向 0.03 rad，
  最终仍检查原 0.12 m/0.15 rad 和真实物理停稳。距目标 0.35 m 内，
  用最近 0.25 s（有效跨度至少 0.10 s）里程计朝向变化估计 0.35 s 转动尾量，
  预测补偿限幅 ±0.10 rad，近端转向上限 0.30 rad/s，不修改 Unity 步态。
  停后位置仍合格、朝向超差且不超过 0.35 rad 时允许一次纯朝向恢复：
  最多 12 s、相对停车位置漂移不超过 0.12 m、累计实际转角不超过 0.50 rad，
  仍不得离开原位置容差；转速指令 0.15～0.30 rad/s，无 XY 追点。
  恢复后重新确认真实停稳并检查原朝向容差，第二次超差直接失败；
  去程恢复成功后还须通过新视觉和完整 SDK 检查才抓取。
  携物退离使用既有 precision 速度入口（`retreat_precision_control=true`），
  `retreat_max_forward/lateral/angular=0.25/0.30/0.60`，`retreat_yaw_gain=3.0`；
  桌外退离位置容差 `retreat_position_tolerance=0.15 m`。退离到位即返回成功，
  不等待站姿、低速度或持续停稳，直接衔接返程导航；反馈新鲜度与原退离范围检查保留。
  药盒退离目标额外向机身右侧偏移 0.40 m，避开左臂经过水杯一排的路径。
  返回接收台使用目标 `(0.40,2.05,0)`（水杯 `(0.37,2.05,0)`）和原 `docking_position_tolerance=0.12 m`，
  避免过近抬臂碰台面，同时保持原托盘放置点；仍须四类物理回归验证。
- 抓取朝向由 `workflow/handoff.py` 的 `TABLE_HEADINGS` 固定：牛奶 0°、
  水杯/药瓶 −90°、药盒 −180°。`FACE_TABLE=8` 捕获误差 0.04 rad、
  停稳后允许误差 5°，实际转向漂移最多 0.12 m；预算 35 秒、最多一次补充动作。

以下桌外区域规划参数仅供历史候选追溯，当前直接桌前生产入口不调用：
- 中央转向后由新鲜视觉和原 SDK 规划桌外抓取路线。前伸候选 `0.31/0.29/0.27` m，
  区域中心及八角完整轨迹均须可达。实际入口已对齐时省略额外追点，否则先在桌外对齐，
  再按固定桌面航向连续前进。新的 `measured_forward` 靠近速度为 0.20 m/s，
  连续侧向修正限幅 ±0.12 m/s、转向修正 ±0.30 rad/s，剩余 0.08 m 时释放指令。
  停止后不执行补偿脉冲、不反向追点；原物理停稳和最终实际 SDK 检查保留。
  停稳后先检查朝向，必要时只允许一次有界正对请求；重新感知并证明 SDK 可达后再准备抓取。
  `Delivery.grasp` 在抬臂前、原 SDK action 下发前再次强制检查实际朝向。
  有界转向复用控制反馈已满足的连续 1 秒物理停稳，不重复串行等待。
  中央实际位姿若已通过正对桌面和原 SDK 检查，直接交接，省去无必要的接近。
  若中央转向后偏离名义抓取路线超过 0.35 m，或距抓取点前向超过 0.85 m，先到其后方 0.55 m 的桌外观测点，
  再进行视觉与 SDK 准入；倒退超过 0.20 m 时先退后侧移。
  生产 RGB-D 识别必须位于对应固定桌中心 0.55 m 范围内；错桌目标只触发换视角。
- 行进拐弯、携物返程、通用对接、近目标转向上限当前为 0.60 rad/s，去程路径原地转向上限为 1.0 rad/s，
  巡航前向仍为 0.40 m/s。
  Nav2 使用矩形轮廓 `x∈[-0.35,0.40]、y∈[-0.35,0.35]`，点云过滤高度为
  地图坐标 0.05～1.5 m；不代表全姿态机械臂三维避障。
  详见[桌外抓取入口方案](plans/preplanned-grasp-entry.md)及[导航接口](interfaces/navigation.md)。
- 步态对齐`X02ElderCareStandalone_最新版本`的`X02newAgent`：确定性策略每0.01 s推理，
  左右腿完整周期60个策略步、0.6 s；策略动作倍率为1，
  腿部行走驱动刚度/阻尼为200/10，抬腿振幅在0.30 s启动、0.80 s停止。
  当前`Assets/RobotModel/Policy/X02LocomotionPolicy.onnx`来自该独立版本的
  `Assets/X02ElderCare/Models/ML/X02NavigationPolicy.onnx`，SHA256为
  `fdc7f51e0d2b1685fb1d97e930cbdd8f3cb716a1000f9226a7a3528a6c711c9b`。
  ROS零速站立、控制权、重置及碰撞/跌倒保护继续由现有运行时管理。
  自由基座停车分支的关节阻尼由`standingJointDamping`独立配置，候选值为80；
  停车刚度800及重心反馈25/10保持原值，行走驱动仍为200/10。
  行走和停车物理积分均为0.005 s，策略推理、动作和相位仍保持100 Hz；
  `parkingKneeBendDegrees=32`。这些默认值与当前运行版本对齐，
  行走策略、关节目标公式、步态周期及SDK动作保持原值。
  普通自由基座停车先保留策略的零速度平衡，直到步幅不大于1度、实测水平速度
  不大于0.06 m/s、角速度不大于0.15 rad/s、倾角不大于3度，才允许在支撑相
  切换到站姿控制；不能仅凭相位到达就停用策略。抓取前的连续实测停稳要求独立保留。
  交接后，以停车瞬间实测关节角为起点，在0.60 s内使用同一插值进度恢复站姿，
  避免髋、膝、踝各自变速导致停车姿态突变。重置和紧急停止保持原有路径。
  `Ros2VelocityCommandSubscriber.fullCycleNavigationStop`选择普通显式导航停车的
  完整周期支撑边界（第0拍）；步态周期、推理和行走驱动参数保持原值，
  实际停稳仍以物理反馈判断。当前实测在部分停车姿态仍存在持续晃动，
  上述导航配置尚未通过四类物品完整递送验收。
  等待时策略速度输入已归零。权限撤销或任务失败禁用速度订阅器后，
  步态组件仍自行完成零速度平衡与停车交接。
- 掉杯和超时继续判失败、拒绝新任务指令，但仍直立且未进入保护的机器人保留物理站立支撑。
  `/x2_sim/control/state.can_hold_stopped_posture`由Unity按当前生命周期、硬件、姿态、
  步态故障与保护锁存计算；ROS只在同一局、反馈新鲜且该字段为`true`时请求`STAND_DEFAULT`，
  并继续确认连续实测停稳。该请求不会恢复速度、手臂或夹爪指令权限。
  碰撞继续立即失败并封锁任务动作；尚直立、未进入姿态保护时允许完成制动并保持腿部支撑。
  实际跌倒、步态故障和显式阻尼/被动模式保持被动保护路径，禁止用此入口恢复站立；
  失败后只有重置才能开始新任务。
  暂停及运行中的停稳判定使用重置完成后的实际承重高度，避免出生落地沉降与正常停车屈膝
  叠加后超过5 cm限制；启动/重置准入及独立跌倒判定仍使用原出生高度和原保护阈值。
- SDK完成后保持上身控制的初始14关节姿态（`workflow/delivery.py:INITIAL`），
  再从桌边后退。取消额外携物抬臂和躯干晃动末端补偿，闭夹目标保持原值。
  携物前要求新鲜的独立夹持 holding，条件已满足即通过；最多2秒未建立则失败。
  ready 仅诊断静止状态，正常小幅爪片运动不会单独阻止携物。
  搬运期间固定发送初始关节目标，持续检查实测关节反馈和夹持故障。
  完整递送效果以最新物理回归记录为准。
- 抓取仅规划右臂，普通轨迹与接近轨迹各1.0 s，初始收夹0.5 s，
  抓取收夹1.2 s；失败感知的重试间隔0.1 s。
  笛卡尔采样间距、机械限位和原SDK实现保持不变。

桌边区域只做代数可达范围检查和中心IK，停车后用新视觉检查实际位置的IK；
不再对8个假设角点重复规划完整抓取。抓取完成后按新鲜的实际持物反馈推进，
放置按手臂跟踪反馈推进，不再另加固定3秒和2秒等待。
停车区域规划保留前伸余量；实测停车后的抓取准入直接使用SDK范围检查及完整IK，
不再额外把SDK的0.22～0.36 m前伸范围缩为0.23～0.35 m。
药盒侧移优先选择符合实际前向漂移范围的持航模型，记录位于
`config/grasp/calibration/lateral_heading_hold.json`：
侧向指令0.30 m/s、前向指令−0.02 m/s，转向偏置0.04 rad/s、反馈增益1.2，
保留0.15 rad/s的补偿上限。对齐与移动共用停车尾迹的航向中点，
药盒航向区域半宽0.04 rad，并继续检查整个区域的前伸余量和实际停车后的SDK IK。
该记录只证明重复运动与停稳样本，完整递送结果需单独验证。
停车候选可按已标定侧移漂移拟合前向位置，再经过区域余量和SDK IK检查，
不因固定的几个抓取距离与模型稍有偏差而优先回退到开环侧移。
候选航向与执行器共用相对于机器人实测航向的靠近范围。
每次桌边观察首先检查当前位置的SDK抓取规划，已可达时直接抓取。
开手分段保持合计2.4 s，药盒相同开度的重复保持合并为0.8 s，
放置短段的最短轨迹时间1.5 s、撤手最短时间3.0 s，仍按关节行程增加必要的运动时间；
药盒脱夹支撑、牛奶开手前支撑及最终释放的实测条件保留。
牛奶先按实测夹爪开度有限开手，再向后上方撤手，最后完全张开，
避免夹爪在瓶身旁完成全部开合行程。第二段撤手前继续确认真实脱夹、支撑
和低运动状态；支持面接触本身不等于释放成功。
最终物品允许平放，不要求直立；倾角继续作为遥测记录，
抓取前碰倒、机器人跌倒和其他安全判定保持有效。
递送端仅在SDK拒绝尚未接受的命令提交时短暂重试，最多3次，
处理上一条终态结果早于忙标志清除的竞态；已经接受后失败或取消的动作不重放。
启动与重置的站姿恢复交给Unity，不再设置ROS固定4秒启动等待、5秒Ready窗口或重置前重复停稳等待。
取消、回合/定位隔离、执行反馈时效和
真实释放确认继续有效；Unity继续负责碰撞、跌倒及机械保护。

桌边首次空检测后，通过AimDK的 `HEAD_ONLY` 控制改变头部朝向，再请求新RGB-D帧；
每个视角只尝试一次识别，不在相同视角重复等待。头部动作等待实测关节到位和
到位之后的新RGB帧，仍使用同帧深度及同戳TF，不通过转动头部修改底盘停车几何。
搜索失败时在回合与定位仍有效的情况下恢复原头部姿态，取消或故障时停止搜索。

正式回合上限由 Unity 本地配置为 300 秒，仅在 Unity UI 展示。
ROS 不设置或回读上限，Player 启动器不传入覆盖值：

```bash
ros2 run eldercare_delivery player --width 1600 --height 900
ros2 run eldercare_delivery player --player-build /path/to/Player --print-command
```

宿主机调用方式同运行指南的`python -m eldercare_delivery.runtime.player`。窗口支持1600×900和1280×720。构建路径相对仓库根，Unity自定义构建参数的相对路径则相对`unity/`。

`X02_SIM_DOMAIN_ID`统一仿真服务域，默认70；Cyclone DDS配置将接口限制为回环地址，
`ROS_LOCALHOST_ONLY=0`用于Windows/WSL发现。检测Python由`worker_python`指定，
外部检测用`reuse_worker=true`。已有地图通过服务launch的`map`参数选择。
