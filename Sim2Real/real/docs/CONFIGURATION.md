# 配置参考

2026-10-25 回归补充：0.3m/s配合200ms里程计延迟的仿真出现停车越位，末段减速距离现取max(0.10m, 2×配置速度×(当前位姿反馈年龄+指令租期))，反馈延迟时提前减速，正常反馈仍可达到0.3m/s巡航。不增加失效门限，不删除越位检查；这是控制策略，不是实测制动标定。

2026-10-25 选瓶快照交接修复：rgbd_odom_mc在进入等待选瓶前初始化里程计订阅。节点按同一选择ID、同一图像时间戳配对有效选择框与base_link RGB-D，固定本会话第一对数据，通过selection_snapshot回执告知网页。网页等回执后才提交接近请求，收到回执即停止初始连续跟踪；若已发布有效框而后续跟踪失锁，仍在原4秒交接期限内等待该帧深度回执。节点保留已配对数据，不让后来失锁覆盖；新选择/新任务清除旧快照，旧帧、未来帧、错ID/坐标系、非有限坐标不能生成快照。接近直接使用该已确认图像及其拍摄时刻里程计/TF，不再要求进入接近阶段后再跟踪一帧。未取得同帧RGB-D不接受运动请求；到位重新核对和旧calibrated_mc流程保持。


2026-10-25 接近速度改为0.30m/s：按用户要求，官方launch和节点的approach_mc_speed默认改为0.30，允许范围(0,0.30]，仍受approach_max_speed限制。rgbd_odom_mc在MC确认接管后以配置速度巡航，每段最后10cm按比例减速，按原到位判据发送零速并释放；速度计算乘上配置速度比例，使0.3m/s在一般短段也能实际达到。接管确认前仍最多0.04m/s；没有提前确认或修改厂家输入源。适用于该后端的选瓶前搜索和选瓶后接近。此条替代历史0.10m/s及旧减速公式描述，旧calibrated_mc继续使用标定速度。


2026-10-25 运动表现门限清理：按用户要求，rgbd_odom_mc统一取消段内/段间0.10rad偏航判停、0.20rad身体倾角判停、3秒无进展及结束位移不足判停、6cm最小步长，以及按0.5m/s推算的单样本里程计跳变拒绝；此前反向1cm/横向6cm的PATH_DEVIATION也已删除。运动中的朝向仍用于速度坐标转换，位姿仍用于到位和累计路程计算，不以更大阈值替代这些检查。取消/MC控制权与有效模式、指令续期、反馈失联、非有限坐标/无效四元数/错坐标系、RGB-D时间配对、目标过近/越界、最终抓取核对及速度/单段/总路程/段数/总时长预算继续保留。长时间不动最终按总时长结束；大幅里程计跳变仍可能耗尽路程预算。旧calibrated_mc的标定与运动检查保持。


2026-10-25 路径偏差检查移除：按用户要求，当前 rgbd_odom_mc 删除单次后退超过1cm或横向偏离超过6cm触发 PATH_DEVIATION 的检查，适用于该后端的接近和选瓶前搜索。短暂后摆或横向摆动不再因此中断；前向净进度仍用于剩余距离，实际累计路程仍计入预算。偏航、无进展、里程计跳变、反馈失联、MC控制权/租期、取消和最终抓取核对继续有效。旧 calibrated_mc 的路径检查保持原逻辑。


2026-10-25 MC释放确认修复：零速保持后必须收到DISABLE和DELETE成功响应，并收到操作之后的新MC状态；不再要求input_source.name改变，因为厂家反馈可能保留最后源名。服务失败/超时未知、零速发送错误或后续状态缺失仍锁住流程。每段重新注册使用新UUID源名，避免缓存的旧源名被误当成新一段控制权确认；释放未确认时禁止重新注册。两后端退出运动循环时先撤销非零租期，再记录本段原始结束原因、watchdog fault、累计位移和剩余进度，最后清理。运动错误和清理错误分别保留，清理异常不再覆盖原始运动原因；日志系统关闭也不会阻止零速释放。没有新增独立停稳确认。

2026-10-25 MC交接修复：厂家只有在收到注册/启用源的有效非零指令后才进行仲裁，ENABLE本身不会切源。两种接近后端改为ADD/ENABLE后立即进入已有受限运动循环；首段指令同时经过模式/反馈、指令租期和位姿/路径预算检查，等待MC反馈确认本源。rgbd_odom_mc在确认前速度最多0.04m/s，确认后使用配置速度；未确认期间的实际位移同样计入段内及总路程。两秒确认期限从ENABLE完成后开始计，不再包含注册服务耗时；无位移超时从控制权确认后计时。高优先级源或linkswarm出现即停止申请；超时、取消或反馈失效均零速并释放本源，不修改厂家pnc/rc等预置源。已确认后失去控制权仍停止，不重新抢回。日志输出申请源/当前源及优先级和确认结果，便于区分厂家仲裁与视觉问题。

2026-10-25 接近时效更新：rgbd_odom_mc取消独立150ms里程计/身体TF候选门限，统一使用现有0.5秒底盘反馈失效保护；不是取消全部检查。初始目标定位取消所选图像1秒、处理后RGB-D 0.8秒的源帧龄拒绝，改为等待拍摄时间晚于本次定位开始的新同会话RGB-D，并在图像拍摄时刻匹配里程计。固定第一份新目标观测等待其对应里程计/TF，避免延迟时不断追逐更新图像。准备过程同时等待有效位姿和目标，在grasp_ready_timeout（默认8秒）及接近总预算内重试瞬态反馈/TF/图像配对缺失；取得结果后直接复用，避免capture_target重复查询。运动仍只按固定目标和腿部里程计执行。急停/取消、MC控制权/指令租期、反馈失联、速度/路程/偏航/异常跳变、图像与里程计时间配对及最终抓取检查保留。原150ms图像插值间隔/60ms单侧配对条件属于坐标配对精度，不是本次删除的“距现在150ms”门限，仍保留。

2026-10-25 搜索与网页更新：取消搜索阶段RGB-D源帧龄0.8秒立即失败门限，改为识别前后等待两路时间戳晚于本次等待开始时刻的新帧。默认每轮等待5秒、最多3轮，由search_frame_wait_timeout/search_frame_retries控制，并受search_scan_timeout和search_timeout总预算限制。等待期间机器人不移动；API识别期间短暂深度延迟不取消在途识别。相同时间戳反复发布不算更新，长期停流仍有界失败。无瓶搜索运动期间仍检查数据是否继续更新（默认最多5秒未更新），各段位移预算保留；这一修改不取消首次RGB-D定位、身体TF或最终抓取的各自有效性检查。

失败后网页仍按观看需求提供彩色实时预览，抓取禁用；断流保留最后一帧并标注暂停，不把旧画面当成实时帧。旧检测结果清除，避免重新使用。网页深度就绪判断也改为时间戳持续推进，使用相同更新等待配置；不再按处理后深度源帧龄1秒禁用按钮。


2026-10-25 固定前缘间距更新：新 `rgbd_odom_mc` 在网页选瓶/点击抓取后直接按RGB-D计算前进量，取消移动前的候选枚举和完整抓取IK；到位后再由抓取后端规划。默认身体前缘模型偏移 `approach_body_front=0.15m`（来自现有导航轮廓，非本轮实测），目标前向间距 `approach_target_clearance=0.20m`，对应物品在base_link前方0.35m，控制容差0.02m。横向保持在右手范围或作最小调整，过近不继续前进；不保证到位后IK一定可达。完整说明见 `docs/RGBD_ODOM_MC_APPROACH.md`。此条取代下文新模式移动前运行完整预规划的描述；旧calibrated_mc行为保留。


2026-10-25 更新：`rgbd_odom_mc` 接近阶段已解除官方导航反馈依赖，不检查官方 SLAM/地图绑定、任务引擎状态、`/slam/lidar_odom` 或 `map→base_link`。只使用 RGB-D、腿部里程计及身体内部 TF、MC 和手臂反馈。去程请求在流程内结束后即可交给 MC，不等待官方状态心跳；保留本流程未结束请求的交接保护。没看到瓶子时沿当前身体正前方最多走两小段，不再根据地图桌子坐标计算方向。去程和返航仍使用原官方导航，返航时若定位不可用会停止返航。MC 输入源确认、失锁/超时/位移预算/清理保护保留。详见 `docs/RGBD_ODOM_MC_APPROACH.md`。

2026-10-23 最新接近模式：官方入口默认 `approach_backend:=rgbd_odom_mc`，使用 RGB-D、局部里程计和 MC 分段接近；依据用户已确认现场通道畅通的前提，不订阅障碍栅格、不加载 `approach_profile`。默认指令速度上限 `approach_mc_speed:=0.10` m/s，接近段目标前减速；每段按实际位移核算，结束发送零速并释放控制源。RGB-D 按拍摄时间匹配里程计，段内更新剩余接近距离，段后重新评估同一瓶子。保留失锁/过期/无进展/偏航/控制权丢失/累计预算保护与 `confirm_stopped=false`。这些默认值是运行阈值，不是实测起停标定；源码测试不等于实体步态验收。旧标定与栅格模式可用 `approach_backend:=calibrated_mc approach_profile:=/绝对路径/标定.yaml` 回退；以下早期条目中的“必须提供标定”仅适用于该旧模式。新实现见仓库 `docs/RGBD_ODOM_MC_APPROACH.md`。

[文档导航](README.md) · [简体中文](../README.md) · [English](README.en.md) · [Français](README.fr.md)

统一配置文件为 `src/x2_grasp/config/unified_grasp.yaml`。安装后的文件位于功能包 share 目录。
修改源码配置后需要重新构建，或在开发阶段使用 `--symlink-install`。

## 官方取水的选瓶前搜索

2026-10-23 选瓶前搜索更新：官方取水默认 `search_before_selection:=true`。到达桌前后先主动识别，无需打开网页；只有识别明确没有水瓶时，才朝已保存的桌前站位受控接近，最多2段、每段上限0.25米、搜索累计上限0.5米。每段后重新识别，发现瓶子即进入网页选瓶/点击抓取；选瓶后继续原有视觉评估和分段微调。搜索与后续微调共用0.8米累计路程预算。两段后仍未发现、相机/深度过期、识别错误/超时或障碍检查失败会终止；不会将识别失败当作“没有瓶子”。保留 `confirm_stopped=false`。搜索移动同样需要已验收的 `approach_profile`，目前现场尚未提供；默认不会盲走。`search_before_selection:=false` 可恢复原先直接等待网页选瓶的流程；`task_mode:=navigation_only` 自动跳过搜索。关闭 `start_web` 或 `visual_approach` 时需一并关闭搜索。

## 抓取类型目录

抓取类型在文件顶部的 `/**.ros__parameters` 中定义，并同时应用到 Grounding 和抓取节点：

```yaml
/**:
  ros__parameters:
    target_names: [cup, bread, bottle]
    target_descriptions: [一次性纸杯, 长条袋装面包, 长条药瓶]
    target_aliases: [paper_cup=cup, medicine_bottle=bottle]
    target_grip_close_positions: [0.10, 0.10, 0.10]
    target_pcm_paths: [cup.pcm, bread.pcm, bottle.pcm]
    default_pcm_path: grasp_complete.pcm
```

`target_names`、`target_descriptions`、`target_grip_close_positions` 和 `target_pcm_paths`
四个数组按下标一一对应且长度必须一致。`target_aliases` 独立使用 `别名=标准名称` 映射，
不要求与目标数量相同，可以为空数组。名称只能使用
小写字母、数字、下划线和连字符，并且必须以字母开头。

例如增加苹果：

```yaml
target_names: [cup, bread, bottle, apple]
target_descriptions: [一次性纸杯, 长条袋装面包, 长条药瓶, 红色苹果]
target_aliases: [paper_cup=cup, medicine_bottle=bottle, fruit=apple]
target_grip_close_positions: [0.10, 0.10, 0.10, 0.25]
target_pcm_paths: [cup.pcm, bread.pcm, bottle.pcm, ""]
default_pcm_path: grasp_complete.pcm
```

`target_pcm_paths` 优先指定每种类型自己的提示音。数组项为空、文件不存在或无法读取时，会
自动播放 `default_pcm_path` 指定的通用补救提示音。需要单独提示音时，将新的 16 kHz、
单声道、S16LE PCM 放入 `src/x2_grasp/audio/` 并修改对应数组项。配置长度不一致、别名指向
不存在的类型、重复名称、空描述或夹爪值超出 `[0, 1]` 时，节点会拒绝启动。

通用提示音由可复现脚本生成：

```bash
python3 scripts/generate_completion_tone.py
```

补救音频为 1.6 秒 C 大调上行铃音和弦，不包含语音，格式固定为 16 kHz、单声道、S16LE
原始 PCM。

## RGB-D 定位

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `alignment_mode` | `aligned` | 深度对齐模式 |
| `rgb_coordinate_mode` | `rectified` | RGB 坐标解释方式 |
| `sync_slop_sec` | `0.04` | RGB 与 Depth 同步容差 |
| `held_frame_queue_size` | `8` | 等待 API 时保留的深度帧数量 |
| `detection_slop_sec` | `2.0` | 检测框与图像时间容差 |
| `min_depth_m` | `0.05` | 最小有效深度 |
| `max_depth_m` | `20.0` | 最大有效深度 |
| `target_frame` | `base_link` | 输出目标坐标系 |

如果相机已经提供对齐深度，保持 `alignment_mode: aligned`。只有经过标定并填写有效外参后，
才能使用软件对齐模式。

## AprilTag

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `tag_id` | `0` | 目标标签 ID |
| `tag_size_m` | `0.080` | 标签实际边长，单位米 |
| `stable_frames` | `8` | 稳定发布需要的连续帧数 |
| `max_spread_m` | `0.010` | 稳定窗口最大离散度 |
| `max_reproj_error_px` | `3.0` | 最大重投影误差 |
| `min_side_pixels` | `40.0` | 标签最小图像边长 |
| `publish_mode` | `continuous` | `once` 或 `continuous` |

`tag_size_m` 必须测量打印后标签黑色外边界的实际尺寸。尺寸错误会按比例影响深度估计。

## Grounding

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `model` | 配置文件值 | 火山方舟模型 ID |
| `base_url` | 北京区域 API | HTTPS API 地址 |
| `api_key_env` | `ARK_API_KEY` | 密钥环境变量 |
| `request_timeout_seconds` | `30.0` | 单次网络请求超时 |
| `bbox_selection` | `largest` | 检测框选择方式 |

不要在统一配置中填写真实 `api_key`。优先使用环境变量。

## 感知重试

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `grounding_retry_attempts` | `3` | 最大尝试次数 |
| `grounding_retry_delay` | `1.0` | 重试间隔 |
| `grounding_attempt_timeout` | `35.0` | 单轮 Grounding 超时 |
| `localization_result_timeout` | `5.0` | 等待三维定位超时 |
| `timeout` | `300.0` | AprilTag 等待总超时 |

## IK 与抓取几何

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `arm_side` | `auto` | `auto` 分别验证左右臂规划并选择关节运动量较小的一侧；也可固定为 `left` 或 `right` |
| `ik_backend` | `auto` | `auto` 优先原生 C++ 并在扩展缺失时回退；`native` 禁止回退；`python` 用于对照和排查 |
| `command_backend` | `auto` | AimDK 可用时本包自动构建、安装和启动 C++ 节点；`native` 禁止回退；`python` 保留兼容路径 |
| `gripper_reach` | `0.11` | 末端 frame 到抓取中心距离 |
| `tag_depth` | `0.03` | 标签平面到物体中心的 X 偏移 |
| `standoff` | `0.12` | 预抓取水平距离 |
| `grasp_x_offset` | `0.05` | 抓取点 X 修正 |
| `grasp_plane_z` | `0.262` | 预抓取和抓取高度 |
| `post_grasp_lift` | `0.06` | 抓取后抬升距离 |
| `min_post_grasp_lift` | `0.04` | 允许的最低抬升距离 |
| `cartesian_step` | `0.015` | 笛卡尔路径离散步长 |
| `grasp_axis_orientation_eps` | `0.087` | 抓取轴方向容差，弧度 |

自动选臂仍受安全可达域约束：右臂用于机器人右侧（负 Y），左臂用于机器人左侧（正 Y）。
若首选侧完整分段 IK 不可解，会尝试另一侧；两侧均不可解时 Action 返回各自失败原因。这些参数与
机器人末端 frame、夹爪结构和桌面高度直接相关，不能照搬到不同硬件。

统一 launch 可直接覆盖后端：

```bash
ros2 launch x2_grasp unified_grasp.launch.py \
  mode:=apriltag ik_backend:=native execute:=false
```

生产部署建议先用 `native` 做启动检查，确认扩展和 ABI 正常后再使用默认 `auto`。性能回归时
必须分别显式指定 `python` 和 `native`，不要用 `auto` 代替对照组。

## 持物关节回程

抓取后的抬升和短程高位后撤仍使用原有笛卡尔 IK。后续回位优先使用两段已知关节目标：
后撤终点 → 去程准备姿态 → 本次任务初始姿态，反馈为 `returning_high`、`returning`。
若第一段连续关节路径不满足净空、前伸或中线要求，改用抓取轴 IK 按 `cartesian_step`
生成高位中间点：先回到准备姿态的XY，高度保持在后撤终点、准备姿态及最低抬升平面三者的最大值；
再通过 `return_lowering` 降到原准备关节角，最后 `returning` 回到精确的任务初始关节角。
不会为初始姿态重新求解固定朝向 IK。每阶段共使用 `duration`，按该阶段中间点数量均分。
每个笛卡尔段最多128个中间点，超出或IK失败拒绝规划，不缩短路线或放宽检查。

开始运动前，检查所有回位端点为 14 个有限关节角且无需有效限位裁剪，非执行臂保持初始
关节角。沿每段关节直线至少取 20 个区间，最大单关节采样间隔不超过 `0.005 rad`，
包含两端点；Python/C++ 发布端的 smoothstep 只改变沿同一关节直线的时间进度。

- 高位段最低 Z：后撤终点和准备姿态两者较低高度，与
  `grasp_plane_z + min_post_grasp_lift` 两者取大值。
- 下降段最低 Z：高位中间姿态和原准备姿态两者较低高度；只有完成高位转移后才允许下降。
- 最终恢复段最低 Z：准备姿态和初始姿态两者较低高度，回到已知的初始高度。
- 每阶段最大 X：该阶段两端点的较大 X，避免回程再次向桌面方向前摆。
- 每段向中线边界：取两端点的本侧 Y 距离与 `ARM_CENTERLINE_CLEARANCE` 的最小值。
  左臂本侧距离为 Y，右臂为 −Y；不允许路径比这个边界更靠中线。

新增的中间点同样检查14个有限且无需裁剪的关节角、非执行臂不动、FK位置误差及相邻点之间的完整关节路径。
下降直线不满足检查时也用笛卡尔中间点细分，并校验最后回到原准备关节角的连接段；
准备姿态到初始姿态仍必须通过原检查，不因高位转移可解而省略最终恢复检查。

以上末端边界使用 `high_retract_position_tolerance`（默认 `0.005 m`）作为容差，
不再用该值要求整段路径贴合笛卡尔直线。任何端点或中间采样不满足条件时，规划失败，
不自动放宽边界或直接跳到初始姿态。回程仍可能因为关节路径检查失败而被拒绝。

回程不约束工具朝向，夹爪保持闭合；FK 采样仅检查末端 frame，不覆盖物体体积、手臂连杆、
自碰撞、环境碰撞或采样点之间的连续碰撞。需维持竖直的持物任务需要另加姿态约束规划。
升级后必须用本机初始姿态和目标重新 dry-run。需要回退旧行为时恢复此前版本
`c451bb5` 的规划器和执行器，并重新构建；不要只恢复单个模块。

## 轨迹和夹爪

`duration`、`approach_duration` 控制轨迹段时长。
`target_grip_close_positions` 数组中的值范围为 `0.0` 到 `1.0`，其中 `0.0` 表示完全闭合，`1.0` 表示完全
张开。应根据物体硬度和尺寸逐个标定。

机械臂轨迹和夹爪命令由 `x2_command_publisher` 按 50 Hz 发布。节点参数
`publish_rate_hz`、`max_delta_per_step`、`deadline_tolerance_ms`、`watchdog_ms` 和
`hold_on_stop` 位于 YAML 的 `x2_command_publisher` 段。修改前必须核对 AimDK 控制器期望
频率、QoS、watchdog 和取消后的 hold 契约。详细说明见 [发布管理](PUBLISHING.md)。

## Action 和执行

`action_name` 默认 `/x2_grasp/grasp`。`execute` 默认 `false`。`skip_mode_switch` 只应用于已经由
外部系统完成控制模式管理的部署，不应为了绕过模式切换错误而启用。
