# 抓取、后退 0.5 米，再使用官方导航

**2026-09-30 18:18 实机更正：当前后退入口不可用。** 官方 ROS 接收端实际拒绝 `task_type=7`（日志 `unknown task_type: 7`）。SDK枚举、内部行为树及消息序列化通过，并不代表ROS接收入口支持。当前程序对非零 `retreat_distance` 在抓取前直接报错；未实现并验证另一种受支持的后退传输前，不会运行完整流程。以下后退说明描述待完成的流程，不能当作实机验收结果。`retreat_distance:=0`仅保留原有不后退流程，不应据此自动跳过用户要求的后退步骤。

新入口：`grasp_then_navigate.launch.py`。将一次抓取与**官方任务中保存的点位**或**地图 NaviPoint**串联，使用机器人上已安装、运行的官方 PNC 导航模块，保留避障。

**地图点位 ID 不等于 App 保存任务 ID，也不等于界面上显示的点位名称。** 机器人 v1.1.4 已验证支持通过 `/task_master/request_json` 查询保存任务，通过 `/task_master/response_json` 返回记录。程序先按当前地图查询任务列表，再按保存任务 ID 查询详细点位，用 `site_name` 精确匹配显示名称。本入口只前往指定点位，不执行任务中的讲解、动作或循环。

## 本机配置：地图 301 / test 任务 / 1 点

用户于 2026-09-30 确认这个目标。专用 launch 已填好地图、任务和点位名称，默认抓取 `bottle`：

```bash
source scripts/robot_env.bash
# 预览，不抓取运动、不发导航
ros2 launch x2_grasp grasp_then_navigate_301.launch.py
# 实际执行：抓取成功并回位，后退0.5米，随后导航至1点
ros2 launch x2_grasp grasp_then_navigate_301.launch.py execute:=true
```

也可使用通用入口：

```bash
ros2 launch x2_grasp grasp_then_navigate.launch.py \
  destination_source:=task_site map_name:=301 task_name:=test site_name:=1 execute:=false
```

本次只读核对：地图 ID `1790758963334`，保存任务 ID `1877746888050999296`，显示名称“1”的内部 `comment_id` 为 **0**（内部编号 1 对应显示名称“2”）。1 点的世界坐标约为 `(1.16124, 0.89104)` m，从保存四元数提取的 yaw 为 `-1.33891` rad。程序每次启动实时查询，不硬编码这些坐标或大整数 ID；任务名重复、点位缺失、地图不一致时直接停止。抓取后会再次检查原任务点位没有被编辑。

查询采用实机验证的 `TaskGetFixLineIntroTaskListWithMapId`：type 0 获取任务元数据，type 2 获取点位详情；仅接受匹配随机请求 ID 的成功反馈。保存任务 ID 始终按整数/十进制字符串处理，避免大于 2^53 时精度丢失。导航仍通过公开的 PNC 接口执行，并生成独立的运行任务 ID。

## 普通地图 NaviPoint 的使用

机器人需已安装导航选装组件，官方导航服务已启动，并在目标地图完成定位。官方 App 的其他任务应已结束。不要同时运行旧的抓取 launch 或其他上肢控制程序。

构建方式与 `DEPLOYMENT-test.md` 相同。加载工作区后，先只读查询地图，确认服务返回 `code: 0`、`map_id` 和 `navi_points`：

```bash
source scripts/robot_env.bash
ros2 service call /aimdk_5Fmsgs/srv/GetStoredMapByName \
  aimdk_msgs/srv/GetStoredMapByName "{map_name: '你的地图名'}"
```

预览示例（地图名及数字 12 必须换成查询所得的真实值）：

```bash
ros2 launch x2_grasp grasp_then_navigate.launch.py \
  map_name:='你的地图名' point_id:=12 target:=bottle execute:=false
```

`execute=false` 会检查地图、导航服务、定位并执行抓取规划，不切模式、不执行抓取运动、不发送导航。实际执行将同一命令的参数改为 `execute:=true`。默认导航速度上限为 0.2 m/s，可用 `max_forward_speed` 调整（本入口上限 0.5）；到点半径 `target_radius` 默认 0.25 m。`grasp_timeout` 和 `navigation_timeout` 默认各 180 秒。

## 执行顺序和退出

1. 从官方任务查询接口或 `GetStoredMapByName` 读取目的点，确认定位地图一致、任务引擎空闲及导航话题可用。
2. 确认/切换至 `STAND_DEFAULT`，再切换至 `UPPERBODY_REMOTE_SPLIT`，每次检查服务返回及模式 RUNNING 回读。
3. 发送一次 Grasp Action，等待成功。失败、取消、超时均不进入导航。
4. 检查 14 个手臂关节无故障，回到抓取前位置误差不超过 0.10 rad，速度不超过 0.10 rad/s，持续 1 秒。随后切回并确认 `STAND_DEFAULT`。
5. 重新检查定位和空闲状态，通过 `/aima/te/pnc_task_request` 发起官方相对直移（`task_type=7`、`pnc_mode=0`）：`base_link` 下位置 `(-0.5, 0, 0)`、相对朝向为单位四元数，保持朝向后退。没有使用会先转向目标的直线导航类型3，也没有直接发布速度。
6. 等待后退任务 `FINISHED=4`，再次检查地图、保存点位、定位及任务引擎空闲，再发起地图导航（`task_type=2`、`pnc_mode=0`）到原目的点。
7. 两段使用各自独立的运行 task_id；每段开始清空反馈，只接受该段 task_id、map_id、task_type 匹配的消息。后退的完成反馈不会让到点导航提前结束。

后退参数：`retreat_distance:=0.5`（米，允许0至0.5，0跳过后退）、`retreat_speed:=0.15`（m/s，最大0.2）、`retreat_timeout:=30.0`（秒）。两个launch均提供这些参数，默认执行开关仍为false。后退受阻、无应答、超时、定位丢失或被中断时发送该段STOP，整个流程退出，不会继续去1点。

接口依据是本机安装的 `PncTaskRequest.TASK_TYPE_DIRECT_NAVI_TO_RELATIVE=7`、官方 `DirectNaviToRelative` 行为树及 `ToPose` 控制器；该控制器启用碰撞检查，纵向停止容差为0.05米。后退0.5米是请求位移，实际位移遵循官方控制器精度。此扩展依赖现场安装版本；公开网页的导航例程主要描述类型2。本次代码和消息序列化验证不代表已经验证真实后退行走；首次运行需确保机器人后方及持物通行空间足够。

导航无应答、失败、暂停、定位丢失、状态超时或 Ctrl+C 时，对本次导航任务发送 STOP。该话题为 BEST_EFFORT，STOP 发送不等于已确认物理停止。取消抓取时请求 Action 取消；整套 launch 在协调节点退出后关闭。流程只运行一次，不自动重试抓取或导航，也不自动开爪。

原抓取 Action 的成功表示动作执行完成，**不证明已夹住物体**。新增关节检查也不等于验证了持物姿态。切回站立及行走时夹爪是否持续夹持、手臂姿态和持物通行空间尚需实机验证；本次仅新增程序，没有启动机器人运动。

## 接口依据与验证边界

- [官方导航接口](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/perception/navigation.html)：PNC 请求、事件反馈、定位状态、QoS、模式要求。
- [官方 SLAM 接口](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/perception/SLAM.html)：`GetStoredMapByName`、`NaviPoint`。
- [官方模式切换](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/control_mod/modeswitch.html)。

2026-09-30 已恢复机器人连接。任务 JSON 查询通过真实接口验证，并使用已安装官方库内的 Protobuf 描述确认字段含义；数据库仅用于只读交叉核对，运行程序不依赖直接读取任务数据库。当前定位已回读为地图 301、LOCALIZATION。最新构建和测试结果见工作区 `DEPLOYMENT-test.md`。持物模式交接及行走尚未进行实机运动验证。
