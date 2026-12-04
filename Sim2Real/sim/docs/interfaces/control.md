# Unity 原生 AimDK 控制接口

实现范围为 AimDK 控制模块的 5.1.1、5.1.3、5.1.4、5.1.5、5.1.8。
接口由 Unity 内的控制组件实现，经随 Player 打包的 Windows/Linux 原生
Zenoh DDS bridge 暴露。ROS 客户端只需 `aimdk_msgs` 和 ROS 2 标准运行环境，
不需要启动 `robot_hal`、递送协调器或旧的仿真控制转发节点。

## 接口清单

| 章节 | 接口 | 类型 |
| --- | --- | --- |
| 5.1.1 | `/aimdk_5Fmsgs/srv/GetMcAction` | `aimdk_msgs/srv/GetMcAction` |
| 5.1.1 | `/aimdk_5Fmsgs/srv/SetMcAction` | `aimdk_msgs/srv/SetMcAction` |
| 5.1.3 | `/aimdk_5Fmsgs/srv/SetMcInputSource` | `aimdk_msgs/srv/SetMcInputSource` |
| 5.1.3 | `/aimdk_5Fmsgs/srv/GetCurrentInputSource` | `aimdk_msgs/srv/GetCurrentInputSource` |
| 5.1.4 | `/aima/mc/common/state` | `aimdk_msgs/msg/McCommonState` |
| 5.1.5 | `/mc/upper_body_command` | `aimdk_msgs/msg/UpperBodyCommandArray` |
| 5.1.8 | `/aima/hal/joint/hand/command` | `aimdk_msgs/msg/HandCommandArray` |
| 5.1.8 | `/aima/hal/joint/hand/state` | `aimdk_msgs/msg/HandStateArray` |
| 5.1.8 | `/aimdk_5Fmsgs/srv/GetHandType` | `aimdk_msgs/srv/GetHandType` |
| 5.1.9（状态） | `/aimdk_5Fmsgs/srv/GetAllJointState` | `aimdk_msgs/srv/GetAllJointState` |
| 5.1.9（状态） | `/aima/hal/joint/arm/state` | `aimdk_msgs/msg/JointStateArray` |
| 5.1.9（状态） | `/aima/hal/joint/head/state` | `aimdk_msgs/msg/JointStateArray` |
| 5.1.9（状态） | `/aima/hal/joint/waist/state` | `aimdk_msgs/msg/JointStateArray` |
| 5.1.9（状态） | `/aima/hal/joint/leg/state` | `aimdk_msgs/msg/JointStateArray` |

同时提供 `GetAllJointState`，让`x2_arm`等客户端可以直接读取头部2、双臂14、
腰部3及腿部12个关节的实际状态。它不代表新增整套5.1.9关节控制功能。

Unity 已移除通用 `/joint_states` 发布，正式递送直接订阅四组标准 `JointStateArray`，
不经服务轮询或 `sensor_msgs/JointState` 转发。
四组按同一物理采样捕获，需要完整反馈时只组合相同 `meas_stamp` 的31关节样本。
双臂运动及跟踪直接读取14关节的臂状态，不依赖其他分组是否收齐。
抓取运动入口处理新到达的反馈，最多等待2秒取得有效臂状态，不增加固定停顿；
接收年龄及原始测量年龄均须小于0.5秒。
重复发布不刷新测量新鲜度；故障、过期或回合变化后拒绝旧数据。
对小于0.5秒的时钟领先，每组最多暂存32个采样，等ROS时钟达到原始
`meas_stamp` 后才交付，并保留原始接收时间；不会改写时间戳或提前使用未来状态。
故障立即撤销缓存，容量淘汰的旧时刻不能凭重复包重新进入。
桌边IK检查使用Unity的map/base TF，不加载全身碰撞模型。
等待TF时固定一份有效反馈，过期、故障或定位代次改变后重新取样；
图像目标仍按图像时刻转入世界坐标，不跨定位代次混用。
`x2_arm`等客户端也可直接查询 `GetAllJointState`。
服务保留官方字段拼写 `reponse`，成功时响应头 code=0、status=SUCCESS；
未绑定或无效的关节返回故障和失败响应，不以默认零值冒充测量。
官方页面取证和 SDK 字段核验见 [关节状态来源](aimdk-joint-state-source.json)。

运控状态、手部状态及四组关节状态发布端使用 `BEST_EFFORT + TRANSIENT_LOCAL`；
上肢命令、底层手部命令订阅端使用 `BEST_EFFORT + VOLATILE`。
随包原生桥接应用固定补丁，保留这些QoS声明，不再强制提高发布端可靠性。
底层手臂话题沿用5.1.9的QoS表；这不扩大该章节的功能实现范围。

## 消息版本

新增消息按官方公开下载的 **SDK v1.1.0** 原始文件引入，字段顺序、宽度、
固定数组和服务拼写均保留。来源、逐文件SHA256及网页取证哈希位于
`example/ros2_ws/src/aimdk_msgs/CONTROL_INTERFACE_SOURCE.json`。

中文网页与SDK有两处明显枚举差异：SDK的 `McFsmState.STABLE=2`，
`McHandStatus.OMNI_PICKER=2000`，而网页表格分别写成4和2。本实现采用SDK值，
客户端应使用消息常量。`HandType.CLAW=2`属于另一个枚举，不要与
`McHandStatus.OMNI_PICKER`混用。

## 模式和控制边界

支持 `PASSIVE_DEFAULT`、`DAMPING_DEFAULT`、`JOINT_DEFAULT`、
`STAND_DEFAULT`、`LOCOMOTION_DEFAULT`、`HEAD_ONLY`、`UPPERBODY_REMOTE_SPLIT`。
零力矩、阻尼模式实际改变身体关节驱动，并暂停步态写入；不通过关闭再启用
ML-Agent来切模式，避免隐式回合重置。末端执行器保持独立。
位控模式使用有限力矩保持关节位置；稳定站立/走跑使用现有物理步态。

`SetMcAction`使用非空自定义`source`和`command.action_desc`；
旧`command.action`字段不再选模式。空输入源、未知模式、姿态不允许、
安全保护、硬件未就绪、运动中及无切换路径分别返回对应拒绝码。
进入头部或上肢遥控前先切换到稳定站立。上肢遥控保留底盘输入管理。

仅使用这些接口控制仿真时，无需先调用自定义比赛start服务或选择递送物体。
比赛暂停/失败时仍拒绝继续运动；零力矩和阻尼请求保留安全接管能力。
这些模式不包含起身、预设舞蹈或灵创动作（5.1.6/5.1.7不在本次范围）。

## 输入源

`McLocomotionVelocity` 三个目标速度字段的执行边界如下，状态话题
`/aima/mc/common/state` 中的 `speed_status` 使用相同边界：

| 字段 | 下限 | 上限 | 单位 |
| --- | --- | --- | --- |
| `forward_velocity` / `forward_bounds` | -1.0 | +1.2 | m/s |
| `lateral_velocity` / `lateral_bounds` | -1.0 | +1.0 | m/s |
| `angular_velocity` / `angular_bounds` | -1.0 | +1.0 | rad/s |

前后界限不对称，负值分别表示后退、右移和右旋（ROS FLU）。
Unity接收器和ROS速度桥对每个轴独立限幅。启动门限、步态deadband、
加速度平滑、零速停车与超时规则沿用原有逻辑；小速度指令不新增硬过滤。
禁止底盘运动的模式下，状态回报边界均为零。
导航规划器仍可选择更低的任务速度，任务速度不代表接口上限。

速度输入使用注册/启用状态和优先级仲裁。较高优先级可接管；同优先级不抢占。
任何已注册且启用的输入源发送全零速度均可停车，但不会改变当前输入源或
刷新非零指令超时。超时后速度归零，查询仍保留最后选中的输入源。
禁用、删除当前输入源会清除选择；不会复活早先被拒绝的低优先级命令。

六个系统源名称保留，不允许二开增删改、启停或冒用。仿真没有生成虚假的
遥控器、APP、群控平台输入。建议二开源使用 `sdk_` 前缀。

上肢位置话题与速度/身体姿态仲裁入口分开。官方SDK的`upper_body_control.py`
示例使用未注册的非空`source`，本实现保持这一用法；上肢命令和模式服务
不会冒充当前速度输入源。

## 上肢与夹爪

上肢消息头时间差超过200 ms会被丢弃；时间戳全零按到达时刻处理。
HEAD_ONLY仅处理2个头部位置；上肢遥控仅处理14个手臂位置和手部数据，
忽略头部目标。单位为弧度，限位保持真实关节配置。
上半身位置模式保持最后一次已接纳的手臂位置目标，支持`x2_arm`的有限轨迹
结束后等待实测到位；不要求为同一个位置目标持续补发命令。
显式停止、切模式、暂停、失败、重置或独占租约失效仍清除目标并保持实测位置。
头部与底层关节入口的断流处理保持原规则。
这是本项目的仿真执行约定；公开页面规定了 200 ms 接收时间戳检查，
未规定此处的位置保持策略，不能将它标为官方固件承诺。
上肢消息不含刚度、阻尼或力矩增益字段，位置目标沿用 HAL 已配置的
`defaultStiffness`、`defaultDamping` 和 `maximumForce`；
不以另一组硬编码增益覆盖这些设置。它们是有限仿真驱动参数，
不表示 SDK 消息新增字段或实机固件的控制器增益。
静态负载反馈在目标连续 50 ms 不再变化后才积分，
避免将轨迹运动中的正常跟踪滞后累积成位置偏置。

当前场景安装OmniPicker，`GetHandType`报告左右CLAW。夹爪命令每侧一个元素，
不依赖调试用`name`字段；`position/velocity/acceleration/deceleration/effort`
均为0–1。左右手独立验证；NONE、ERROR、类型不匹配、错误数组长度或非法数值
不会影响另一侧有效命令。归一化速度、加减速度及力矩映射到明确的有限仿真驱动。
从左右夹面不同的保持角度恢复归一化开合命令时，每个夹面沿自身角度开始运动，
使用原有速度、加减速度及力矩限制，避免平均角度造成某个夹面先反向松开。

仿真抓持观测要求双侧实际碰撞接触，并按当前碰撞体几何核验间隙。
近乎平行的夹持面使用真实碰撞接触点作为距离计算起点；起点按碰撞体对隔离，
仅在本物理步或紧接的下一物理步有效，重置时清除。每次仍重新计算当前距离，
初次抓持的默认 1 mm 间隙及 5 mm 深度穿透拒绝条件保持。
这属于仿真物理观测，不是 AimDK 手部消息或触觉硬件反馈。

手部反馈使用实测位置、速度和驱动力矩，夹爪名字为`claw`，
状态区分到位、移动、堵转及非主动释放后的接触丢失。
OmniPicker的逻辑速度由相邻真实物理行程样本及其物理时间差得到，
与其归一化position描述同一个开合量；刚性接触中的求解器关节速度
不直接当作该逻辑行程速度。每侧一个归一化开度不表示两个独立夹面角度。
正式递送直接读取标准 `HandStateArray`，同时检查接收年龄、原始测量年龄和定位代次。
夹爪故障监测还读取仿真专用 `/x2_sim/gripper/servo_state`，要求接收与测量年龄
均小于 250 ms、回合一致；不会从标准平均开度反推两片爪片角度。
Unity的CLAW position为两个实际归一化夹面开度的平均值。释放初始命令使用
`min(1, 2 * position + 0.02)`作为保守上界，避免非对称夹持时先收紧某个夹面；
不把平均值伪造为两个独立角度，也不读取URDF反解夹爪。
开手后的脱离、支撑、倾角和物体速度仍按Unity的新鲜物理反馈确认。
堵转同时要求未到位、低实测速度、
持续未取得行程进展及实测归一化负载不低于 0.05；250 ms、0.01 行程/秒及
负载门限均为项目选择，不是官方固件门限。没有负载的静止不能直接判为堵转。
硬件断开时保留最后有效状态数组，并报告失效类型；
禁用、重新启用及回合重置会清除发布缓存，等待新物理样本。
无触觉硬件的夹爪不会伪造触觉读数。

CLAW 闭合请求在双侧真实接触同一刚体、法线相对且有负载持续 80 ms 后，
可以进入两爪独立的有限预紧保持。目标以各爪接触角度为参考，默认向内预紧最多
4°，尊重原命令的开度限制；以最多 10°/s 平滑切换，且不超过原命令的速度，
零速度命令不推进预紧目标；原命令的有限力矩限制仍生效。
保持参考不会跟随物体滑动而逐帧重设，也不使用比赛活动目标或 held 判定。
重复开度请求不会重新锚定或退出保持；相对已接受请求的累计变化超过 0.002 才作为新请求，
连续小幅开手不能无限续期旧保持。新开度退出保持时从每片爪片的实测
角度分别恢复开合轨迹，防止开手先追赶旧的对称闭合目标。

独立保持采用刚度 40、阻尼 6；普通开合仍用原驱动配置，默认每爪力矩上限仍是 1.4 N·m。
保持阶段连续 200 ms 满足有负载、参考切换完成及滤波单爪角速度不超过 15°/s
后报告 ready。SDK 返回后的携物动作及起步前要求新鲜的 holding，
状态已满足即通过，最多 2 秒未建立则失败，不增加固定等待。
ready 只诊断爪片静止状态，不作为携物准入；行走中检查新鲜 holding 和 fault。
接触种子的采样时间和年龄统一使用双精度物理时间，避免长运行时间后把上一物理步误判为过期。
持续失去已建立保持的同体双侧接触
100 ms 或传感器失效仍会报告 fault，
ROS 取消正在执行的抓取或携物运动并走原有停车处理。掉落裁判的接触丢失宽限
仍保持原规则。暂停、复位、控制权切换及停止清理保持状态，安全停止优先。

抓取 SDK 返回初始姿态后，携物阶段固定使用 `workflow/delivery.py` 中的 14 关节
`INITIAL` 目标及原夹紧开度；不再执行额外的携物抬臂或躯干晃动末端补偿。
保持通过原上身控制位置话题和有限关节驱动实现；托盘放置时退出该保持并执行原放置轨迹。

仿真专用 `std_msgs/String` JSON 流 `/x2_sim/gripper/servo_state` 包含 schema_version、
episode_id、物理采样 stamp_sec/stamp_nanosec、physics_time，以及左右侧 enabled、
requested、holding、ready、fault、mode、两爪实测角度/滤波角速度、驱动目标、
实测驱动力矩、力矩上限及保持参数。角度单位为度，角速度为度/秒，力矩为 N·m；
它不表示新增的官方 AimDK 触觉消息，也不把驱动力矩当成夹面法向力。
左右手分别保存同一物理刚体的双夹面接触证据，支持同一刚体的复合碰撞体；
识别不读取比赛活动目标，也不要求运行原始接触诊断发布器。
每次使用本步／上步接触种子重新检查当前间隙、穿透和相反法线。
初次抓持还要求有实测驱动负载，接触持续丢失后才报告掉落；
主动开手清除抓持证据。丢失宽限使用物理时间，暂停时不会仅靠墙钟推进。
接触采样组件／碰撞体失效时，状态流将该侧类型标为 ERROR 并清除抓持证据，
不会把观测不可用误报为掉落；组件恢复或夹面替换后可重绑定。
`GetHandType`仍查询已安装执行器及驱动可用性，驱动命令校验不依赖接触诊断；
消费手部反馈时须同时检查该状态包内的手部类型。

OmniHand的10轴消息可映射到已绑定的10个主动关节，但当前场景没有该硬件，
没有验证真实灵巧手动作、固件手势库或触觉响应。不要把夹爪仿真当作灵巧手验收。
当前夹爪会拒绝灵巧手子模式。

真实机器人底层手部控制仍需按官方要求停止MC对手部的接管。Unity中没有
厂商MC后台进程，底层话题直接驱动仿真夹爪；应停止上肢手部目标流后再使用
底层手部话题，避免两个命令来源交替覆盖。

## 反馈时间和模型

portable仿真由Player发布唯一的 `/clock`，使用与AimDK状态相同的硬件UTC，
ROS侧SDK、导航和操作桥使用 `use_sim_time=true` 订阅该时钟。
物理暂停时该时钟仍推进，以保留硬件命令的实际新鲜度判断；
`simulation_time_s` 仍记录物理仿真时间。普通非portable模式的 `/clock` 保留缩放仿真时间。
这避免Windows与WSL系统时钟不同步导致有效命令越过原200毫秒准入窗口，
不通过修改命令头或放宽准入窗口处理时钟差。

仿真四组关节状态保持原有50 Hz反馈节奏，并在物理步按该节奏读取实测状态，
避免将硬件推荐频率直接套用到Unity造成额外负载。
2026-10-13官方中文latest关节控制页的硬件参考频率为
arm/waist/leg 500 Hz、head 333 Hz；这不是当前仿真频率的承诺。
仿真仅发送新的物理采样，不补发已错过的周期，也不重复发送同一 `meas_stamp`。
实际发布频率仍受运行负载限制。
ROS按同一采样时间组合各组，最多缓存32个不完整采样时刻，
并保留0.5秒测量新鲜度检查。

运控状态按10 Hz调度，手部状态目标按200 Hz调度，与
2026-10-12 官方中文 latest 末端执行器页一致；线上也明确负载增大时可能下降。
独立探针以5秒窗口检查受控测试负载下192–208 Hz，
沿用原50 Hz检查的相对允差，没有扩大相对范围。
该验收窗口是项目测试选择，不是官方允差或每包硬实时5 ms保证。
物理采样频率由Unity固定步长决定。手部发布可重复最近的物理样本，
`header.meas_stamp`保留真实采样时间，重复发布不应当作新的物理观测。
探针同时报告独立 meas_stamp 数、重复样本包数及最大接收间隔；
不能把200 Hz发布描述成200 Hz独立物理采样。

颈部沿URDF轴、角度和力矩限制驱动。原导入器为五个无`inertial`定义的头部
传感器坐标帧各生成了1 kg默认刚体；安装工具移除这5 kg重复质量，保留原
Transform、摄像机与TF位置。真实头部质量和颈部力矩上限未提高。

## 只安装接口包

在Humble环境构建仓库中的`aimdk_msgs`即可：

```bash
source /opt/ros/humble/setup.bash
cd example/ros2_ws
colcon build --packages-select aimdk_msgs
source install/aimdk_msgs/share/aimdk_msgs/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=70
```

WSL客户端与Windows Player使用相同domain，并使用仓库提供的
`unity/Assets/StreamingAssets/ZenohBridge/cyclonedds-windows.xml`作为
`CYCLONEDDS_URI`。Windows Player直接启动自己的原生桥接程序。
旧`robot_hal`已移除，不能与这些Unity服务同时运行。

查询示例：

```bash
ros2 service call /aimdk_5Fmsgs/srv/GetMcAction aimdk_msgs/srv/GetMcAction '{}'
ros2 service call /aimdk_5Fmsgs/srv/GetHandType aimdk_msgs/srv/GetHandType '{}'
ros2 service call /aimdk_5Fmsgs/srv/GetAllJointState aimdk_msgs/srv/GetAllJointState '{}'
ros2 service call /aimdk_5Fmsgs/srv/SetMcAction aimdk_msgs/srv/SetMcAction \
  '{source: sdk_example, command: {action_desc: STAND_DEFAULT}}'
```

仅用于本机仿真隔离域的完整探针在
`unity/Tools/Zenoh/tests/run_aimdk_control.bash`。它清理ROS覆盖层环境后，
只加载Humble和`aimdk_msgs`，检查不依赖任务包、SDK或旧适配器。
验收要求与未完成项见[验证说明](../validation.md)。
