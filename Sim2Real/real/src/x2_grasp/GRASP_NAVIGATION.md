# 抓取 → 高层后退3秒 → 官方导航到301/test/2

专用入口 `grasp_then_navigate_301.launch.py` 默认导航到地图301/test任务/显示点名2，`execute=false`、`target=bottle`、`retreat_duration=3.0`、`retreat_speed=0.8`。定时后退直接持续发送-0.8m/s指令3秒，不经过低速起步或距离制动；随后发送零速度1秒、释放输入源并交接官方导航。实际速度和距离由机器人运动响应决定；官方到点导航独立使用 `max_forward_speed=0.2`。

```zsh
cd /home/agi/x2_grasp_ws-test
# 仅预检及抓取规划，不切模式、不运动、不停止手柄应用
zsh -f scripts/start_grasp_navigation.zsh
# 实际执行一次完整流程
zsh -f scripts/start_grasp_navigation.zsh execute:=true
```

运行前须在官方App完成301定位、摆好目标并预留后退、制动及持物通行空间。默认0.8m/s持续3秒对应理论2.4米，实际距离包含起步及停止响应的影响，当前不测量或限制后退距离。真实执行会抓取一次；已经持物时不要重复运行此入口。

## 已抓取后继续后退和导航

16:22的单次白瓶抓取已经夹起并回位。如果仍持物，先人工确认夹持及通行空间，使用显式续跑入口：

```zsh
cd /home/agi/x2_grasp_ws-test
# 只读验证保存点、导航接口及行走反馈，不重新识别、不抓取、不运动
zsh -f scripts/start_grasp_navigation.zsh start_stage:=navigation
# 已确认持物并回位：稳定关节、切回站立、后退3秒、零速度1秒后导航到2点
zsh -f scripts/start_grasp_navigation.zsh start_stage:=navigation execute:=true
```

`start_stage`默认`grasp`，只有显式`navigation`才跳过已经完成的抓取。续跑不会启动视觉、抓取或C++手臂命令发布服务，
不等待Grasp Action服务、不发送夹爪/手臂命令，但仍验证14关节无故障且当前姿态稳定、站立、定位、点位及MC/手臂控制反馈。
这不是自动持物检测或自动断点恢复；须由操作人确认物体已经夹住且机械臂已经回位，不应用于未完成或中途失败的抓取。
默认`execute=false`在续跑模式也不切模式、不后退、不导航、不停止RC。任何阶段失败均退出，不自动重复抓取或导航。

`scripts/robot_env.zsh`按ROS→Aima→AimDK→本工作区加载zsh环境，过滤Aima环境中旧的setup.bash加载行，
避免在zsh中混用setup.bash；缺少环境文件会在启动前退出。可通过`X2_GRASP_WS`指定工作区，
非默认安装可设置`X2_ROS_ROOT`或`X2_AIMDK_WS`。需要手动使用ros2命令时先`source scripts/robot_env.zsh`。

## 2026-10-01 上游 test 更新

本地已合并上游 `a5ed9ec`（2026-10-01 12:43:54 +08:00），包含前一提交
`c451bb5` 的本地标定配置入口。301入口和通用入口均透传 `config_file` 到抓取服务；
默认继续使用当前现场 `unified_grasp.yaml`，保留抓取高度0.18223001108115544米、
抬升0.05米、软件深度配准及外参。

持物回位先检查已知关节路线；净空不足时生成保持高位的笛卡尔中间点，撤回准备姿态XY后再下降，
最后恢复抓取前的精确关节姿态。所有段均在任何运动前采样检查关节限位、最低高度、前伸和中线边界；
高位中间点使用原抓取轴IK，初始姿态不重新求IK，也不追加未经检查的最终回位段。
301流程仍通过专用Grasp Action确认回位后，再进行站立、后退和官方导航交接。

同步并构建新版本后，可选择独立的完整标定文件：

```bash
ros2 run x2_grasp local_calibration init ~/.config/x2_grasp/local.yaml
ros2 run x2_grasp local_calibration check ~/.config/x2_grasp/local.yaml
ros2 launch x2_grasp grasp_then_navigate_301.launch.py \
  config_file:=$HOME/.config/x2_grasp/local.yaml execute:=false
```

`config_file` 是完整ROS参数文件，启动前执行上游校验。独立标定文件中的
`execute: true` 不会覆盖launch默认的 `execute=false`。

## 流程

1. 查询官方保存任务和目标点，确认地图、导航接口、里程计、MC输入服务和RC管理接口可用。显示点名“2”按 `site_name` 匹配，不能用内部编号2代替。地图/任务ID、内部点位编号及姿态每次实时查询，不硬编码目标坐标。
2. 确认站立，切到上身控制模式，执行一次抓取。检查14个手臂关节无故障、回到抓取前姿态并稳定，切回并回读 `STAND_DEFAULT/RUNNING`。
3. 通过官方EM临时停止手柄RC应用，防止其持续零速度覆盖行走；启动独立恢复进程。原本已停止的RC保持原状态。不提升输入优先级、不修改内置RC输入源。
4. 定时模式注册自己的MC输入源（priority40、300ms超时），使用官方 `/aima/mc/locomotion/velocity`，约50Hz持续发送-0.8m/s共3秒。计时从输入源使能成功后开始。取消、MC/手臂控制反馈中断、模式异常、关节故障、外部速度输入或控制权丢失仍退出；RC恢复进程异常也会停止。后退过程中不等待SLAM定位状态，不使用SLAM或腿里程计位姿、横向/朝向偏差、累计位移、距离制动或无进度条件中断定时动作。
5. 计时结束立即发送零速度，持续1秒后删除自己的输入源。通过既有官方模式切换确认回到站立，接受新的MC及手臂控制反馈，再进入导航交接；不再使用SLAM速度、最低后退距离或位置连续稳定2秒作为定时后退完成条件。日志只确认指令窗口完成，明确实际后退距离未测量，不把计时结束当作到点或已退出桌边的独立证明。`retreat_duration=0`的距离模式仍使用原位移/偏差/里程计一致性及停稳验收。
6. 定时模式仅要求MC/手臂反馈接收间隔不超过500ms，不用源时间戳年龄或SLAM/腿里程计更新阻断后退和交接。输入源释放后最多等待3秒获取新的MC/手臂反馈；保存点位查询完成后在导航前再次检查。重新确认官方301定位、任务空闲及保存点位后，用官方PNC `task_type=2, pnc_mode=0`导航到301/test/2，保留官方避障。仅匹配本次task_id/map_id/type的FINISHED判定成功。距离模式继续使用原四路反馈时效检查。
7. 结束或异常时先零速度/删除自有输入源/取消自己的PNC或Grasp任务，再恢复并验证RC应用。Ctrl+C同样清理。独立恢复进程在父进程退出、被杀或超时后尝试恢复RC；EM/网络不可用时会明确报恢复失败，不能保证硬件或网络故障下恢复成功。

## 模式交接故障处理

官方PNC返回17（LOCAL_OPTIMAL_FAILED）、20（RECOVERY_GLOBAL）或21（RECOVERY_LOCAL）时，
协调器等待官方重规划/恢复，不发送STOP或重复START，也不重置原navigation_timeout（默认180秒）。
恢复状态首次接收及状态变化会记录日志；只有匹配当前任务的FINISHED=4判成功。
FAILED=2、恢复超时22及其他原有拒绝状态仍退出并清理，取消、定位检查及RC恢复保持。
这只修复仓库过早取消官方恢复，不修改官方局部轨迹曲率/碰撞检查，也不保证重规划必然成功。

定时后退运动中允许官方`STAND_DEFAULT`或`LOCOMOTION_DEFAULT`的运行100/过渡200状态，
不再要求正在后退时始终为站立100。过渡不增加额外时间窗口、不延长retreat_duration；未知模式/状态仍报实际值并退出。
零速度1秒及输入源释放后，协调器只允许从行走模式请求回到站立，沿用原有官方切换与RUNNING回读机制；
不增加新的门限或里程计条件，不开放新的目标模式请求，速度0.8、默认时长3秒及显式参数覆盖保持。

模式切换请求带当前时间戳。官方明确拒绝且返回 `code=9`（MotionBusy，当前动作正在播放）时，最多等待15秒，每次间隔至少0.5秒重新查询模式和14手臂关节，再尝试切换；切换中（status200/300）只回读，不重复发切换命令。请求成功后另留15秒确认目标模式达到RUNNING，不能仅凭服务接受就启动下一阶段。其他拒绝码、关节故障、未知模式或中断立即退出，错误保留完整code/status/message。

本地C++命令流在所有发布及收尾完成后，先释放busy标志再报告成功/取消/失败，避免客户端收到结果后立即提交下一段时被旧busy标志误拒绝。该修复不意味着官方运控的MotionBusy已被清除，二者属于不同层。

若MotionBusy持续超过等待窗口，不自动打断未知动作、不停止或重启运动控制器，也不跳过抓取前/后站立确认。应先通过官方控制端结束占用动作并确认可进入站立；若状态仍不一致，需进一步排查官方运控。此次失败若发生在“Starting grasp”之前，程序没有执行本次抓取，更不会后退或导航。

## 参数与接口

- `retreat_speed:=0.8`：301入口默认值，定时模式直接发送固定-0.8m/s指令；允许的最大值0.8m/s。通用入口默认0.15，距离模式仍减速制动。指令值不保证实际达到的速度。
- `retreat_duration:=3.0`：301入口默认高层后退3秒；允许0至3秒，0使用旧距离模式。通用入口默认0。
- `retreat_distance:=0.5`：距离模式的目标距离；允许0至0.5米，0显式跳过后退。大于0时不限制定时模式的实际位移。
- `retreat_timeout:=30.0`：距离模式的运动超时；距离模式随后最多8秒验收停稳。定时模式按retreat_duration计时，随后零速度1秒。
- `max_forward_speed:=0.2`、`target_radius:=0.25`：官方导航参数。
- `rc_em_host:=10.0.1.40`：运动板官方EM地址；只管理其中的rc应用。
- `grasp_timeout:=180.0`、`navigation_timeout:=180.0`。
- `start_stage:=grasp`：完整流程；`start_stage:=navigation`：人工确认已经持物并回位后仅继续后退和导航。

通用任务入口：

```bash
ros2 launch x2_grasp grasp_then_navigate.launch.py \
  destination_source:=task_site map_name:=301 task_name:=test site_name:=2 \
  retreat_speed:=0.8 retreat_duration:=3.0 execute:=false
```

普通地图NaviPoint可用 `destination_source:=map_point map_name:=地图名 point_id:=内部编号`。任务点名、保存任务ID和NaviPoint编号是不同概念。

当前机器人ROS PNC接收端不支持type7相对后退，因此已移除该后退请求路径。高层速度后退不是PNC避障导航，不应据此假定机器人会自动绕开后方障碍；只在已清空的短距离使用。导航阶段使用官方PNC避障。

2026-09-30现场分段执行曾完成后退约0.52米及官方导航到1点。集成版本新增提前制动、停稳验收和RC恢复管理；测试及本轮完整实机执行结果以 `HANDOFF.md` / `DEPLOYMENT-test.md` 为准，不能把旧分段成功当成集成版本已验收。Grasp Action成功仍不独立证明物体被夹住。

2026-10-01 16:22修复后的单次真实抓取已夹起白瓶并通过实测回位，尚未进行本次完整后退/导航运动验收。

历史2026-09-30集成实机运行结果：抓取成功，后退阶段因SLAM源时间戳超过0.25秒停止，未导航。此后时效上限改为500ms。2026-10-01 09:39启动的一轮，抓取及后退停稳通过，但交接时odom年龄0.524秒导致未下发导航。之后增加停稳后的限时新反馈等待，当前后退时间默认3秒；部署和验证结果以交接文档为准，不代表已完成新的真机运动验收。
