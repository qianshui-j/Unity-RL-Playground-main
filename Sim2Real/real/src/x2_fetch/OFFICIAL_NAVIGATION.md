2026-10-25 默认改为启动自动去桌子取水：`fetch_water_official.launch.py` 的 `startup_destination` 默认是 `桌子`。官方定位及原导航就绪后只提交一次任务，不启动ASR/原始音频采集、不播报启动问候，也不等待出发前“好嘞”回复。到桌后仍在网页选择水瓶并点击抓取，后续RGB-D接近/横移纠偏/抓取及返航递水沿用原流程。完成、失败或取消不会自动重复；自动模式不订阅语音文本，audio_enabled始终false。节点通用默认startup_destination为空，其他入口保持原交互。

沿用原启动命令、scene_dir和execute参数即可；默认execute仍为false，实体执行仍使用原命令中的`execute:=true`。可用`startup_destination:=桌子`指定目标；恢复语音入口使用`startup_destination:='' asr_backend:=doubao`。场景中必须已有对应的已保存点位，未匹配时报告失败，不自动选其他点。启动仍保留原20/32/34秒节点错峰，未调整为开机自启，也未自动选择瓶子。

# 官方 SLAM 与导航取水入口

2026-10-25 固定前缘间距更新：新 `rgbd_odom_mc` 在网页选瓶/点击抓取后直接按RGB-D计算前进量，取消移动前的候选枚举和完整抓取IK；到位后再由抓取后端规划。默认身体前缘模型偏移 `approach_body_front=0.15m`（来自现有导航轮廓，非本轮实测），目标前向间距 `approach_target_clearance=0.20m`，对应物品在base_link前方0.35m，控制容差0.02m。横向保持在右手范围或作最小调整，过近不继续前进；不保证到位后IK一定可达。完整说明见 `docs/RGBD_ODOM_MC_APPROACH.md`。此条取代下文新模式移动前运行完整预规划的描述；旧calibrated_mc行为保留。


2026-10-25 更新：`rgbd_odom_mc` 接近阶段已解除官方导航反馈依赖，不检查官方 SLAM/地图绑定、任务引擎状态、`/slam/lidar_odom` 或 `map→base_link`。只使用 RGB-D、腿部里程计及身体内部 TF、MC 和手臂反馈。去程请求在流程内结束后即可交给 MC，不等待官方状态心跳；保留本流程未结束请求的交接保护。没看到瓶子时沿当前身体正前方最多走两小段，不再根据地图桌子坐标计算方向。去程和返航仍使用原官方导航，返航时若定位不可用会停止返航。MC 输入源确认、失锁/超时/位移预算/清理保护保留。详见 `docs/RGBD_ODOM_MC_APPROACH.md`。

2026-10-23 最新接近模式：官方入口默认 `approach_backend:=rgbd_odom_mc`，使用 RGB-D、局部里程计和 MC 分段接近；依据用户已确认现场通道畅通的前提，不订阅障碍栅格、不加载 `approach_profile`。默认指令速度上限 `approach_mc_speed:=0.10` m/s，接近段目标前减速；每段按实际位移核算，结束发送零速并释放控制源。RGB-D 按拍摄时间匹配里程计，段内更新剩余接近距离，段后重新评估同一瓶子。保留失锁/过期/无进展/偏航/控制权丢失/累计预算保护与 `confirm_stopped=false`。这些默认值是运行阈值，不是实测起停标定；源码测试不等于实体步态验收。旧标定与栅格模式可用 `approach_backend:=calibrated_mc approach_profile:=/绝对路径/标定.yaml` 回退；以下早期条目中的“必须提供标定”仅适用于该旧模式。新实现见仓库 `docs/RGBD_ODOM_MC_APPROACH.md`。

2026-10-23 选瓶前搜索更新：官方取水默认 `search_before_selection:=true`。到达桌前后先主动识别，无需打开网页；只有识别明确没有水瓶时，才朝已保存的桌前站位受控接近，最多2段、每段上限0.25米、搜索累计上限0.5米。每段后重新识别，发现瓶子即进入网页选瓶/点击抓取；选瓶后继续原有视觉评估和分段微调。搜索与后续微调共用0.8米累计路程预算。两段后仍未发现、相机/深度过期、识别错误/超时或障碍检查失败会终止；不会将识别失败当作“没有瓶子”。保留 `confirm_stopped=false`。搜索移动同样需要已验收的 `approach_profile`，目前现场尚未提供；默认不会盲走。`search_before_selection:=false` 可恢复原先直接等待网页选瓶的流程；`task_mode:=navigation_only` 自动跳过搜索。关闭 `start_web` 或 `visual_approach` 时需一并关闭搜索。

2026-10-23 微调修复：官方取水默认启用 `visual_approach:=true`。去程距目标不超过1米的13/31可转入网页选瓶和接近评估。已移除会被厂家近目标捷径直接判成功的PNC短目标，改由独立MC控制器执行经标定的前进/侧移。先检查同配置完整抓取规划及实时局部栅格中的身体/脚步扫掠范围，执行中检查位移、控制权、视觉和障碍新鲜度。默认单段0.25米、累计0.8米、最多4段、45秒、速度上限0.3m/s。保留 `confirm_stopped=false`，零速持续时间来自标定，不恢复低速样本停稳确认。

需要移动时必须提供 `approach_profile:=/绝对路径/已验收标定.yaml`；模板位于本包 `config/approach_profile.template.yaml`，默认未验收且不含猜测的运动参数。缺少标定时明确报 `CALIBRATION_REQUIRED`，不会发送MC指令；已经在抓取范围内的目标仍可走原抓取流程。MC速度接口不自动继承PNC避障，不能仅将模板改为verified就启用。必须实测起停/侧移、输入源超时、脚步包络及栅格图层的可通行语义。`execute=false` 不会注册移动输入源或发送非零速度。实现与剩余实测项见仓库 `docs/VISUAL_APPROACH_FIX_20261023.md`。

新增 `official_slam.launch.py` 与 `fetch_water_official.launch.py`，采用机器人的官方 SLAM、地图管理和 PNC。官方入口独立构建启动链，直接调用 AimDK；不加载 agibot-x2-navigation 的环境、导览参数、Python包或启动文件。独立标点工具与DDS配置也位于x2grasp中。历史自研入口的环境保留在scripts/fetch_nav2_env.zsh，官方流程不使用它。

厂家 SLAM/地图管理/PNC 应处于正常运行状态。先退出 `Develop_Nav`，回到 Ready/Business，并保持机器人稳定站立；本入口不会自行切系统模式或重启厂家应用。此前此机切换 Develop_Nav 后雷达/IMU话题丢失，切回后仍需检查数据，必要时按厂家操作恢复。

## 已有官方地图301

2026-10-20已从机器人地图数据库只读确认：名称`301`，ID`1790758963334`。使用已有地图时执行下面命令导出并打开标点网页，无须重新建图或保存：

```zsh
cd /home/agi/x2_grasp_ws
source scripts/official_env.zsh
ros2 launch x2_fetch official_slam.launch.py mode:=export map_name:=301
```

在8092网页标点并保存后停止此launch，再运行：

```zsh
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/home/agi/x2_official_maps/301 execute:=false
```

本机301/test台本的“桌子”已接入points.yaml，可直接说“去桌子帮我拿一瓶水”；该点配置了语音别名“桌上”，也支持“帮我去桌上拿瓶水”。其他官方App台本点目前仍需明确导入或在内置网页标记。以下新建图步骤仅用于需要新地图时。

## 1. 官方建图

机器人终端：先正常停止其他自研定位/导航入口。名称已存在时会拒绝覆盖。

```zsh
cd /home/agi/x2_grasp_ws
source scripts/official_env.zsh
ros2 launch x2_fetch official_slam.launch.py \
  mode:=mapping map_name:=fetch_official_20261020
```

看到“建图中”后，通过原有遥控方式走完地图；此 launch 不发送走路速度。

在机器人另一个已加载相同环境的终端保存：

```zsh
ros2 service call /x2_official/save_map std_srvs/srv/Trigger '{}'
```

服务最多等待约120秒确认地图。成功后自动导出到 `/home/agi/x2_official_maps/fetch_official_20261020/`，并在机器人回环端口8092启动x2grasp内置的官方地图点位编辑器。**Ctrl+C 不自动保存地图**。如果先停止了建图接入程序，可重新启动 `mode:=save map_name:=同名` 保存仍在运行的官方建图。

## 2. 标记新地点

本地电脑建立转发（如果该转发已存在，无须重复）：

```zsh
ssh -N -L 8092:127.0.0.1:8092 agi@192.168.1.246
```

打开 http://127.0.0.1:8092/，标记机器人面对桌子的准确站位、朝向，命名“桌子”或“厨房”，保存。保存直接写机器人场景目录的 `points.yaml`。

导出的 `official_map.json` 与点位都绑定官方 map_id 和地图摘要。不要直接复制此前 FAST-LIO 的台本坐标。官方原始文件不会被修改。

## 3. 定位和完整流程

标点完成后，先 Ctrl+C 停止上一条 `official_slam` launch（会关闭其编辑器），再启动完整入口。

```zsh
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/home/agi/x2_official_maps/fetch_official_20261020 \
  execute:=false
```

`execute=false` 用于定位、语音文字和抓取规划预览，不发送 PNC 导航、模式、机械臂或夹爪指令。准备执行时，正常停止预览后将最后一行改为 `execute:=true`。未配置点位导航参数时，去程回退到 `official_max_speed=0.2`、`official_target_radius=0.25`。目标范围用于目标被占据时的可达判断，不代表停车精度；到桌后的抓取距离需要现场验证。

本地 Humble RViz：

```zsh
distrobox enter x2-guide-humble-rviz -- zsh -f \
  /home/zlq/桌面/x2grasp/scripts/start_official_rviz.zsh
```

入口会自动检查已有官方定位：目标地图ID一致、定位状态有效且持续收到有效实时里程计时，提示“已沿用官方地图…的有效实时定位，无需 RViz 重定位”，直接进入后续问候和收音流程。厂家导航一直开启且已经在301定位时，直接启动取水launch即可，不必打开RViz或再点击初始位姿。

RViz用于可选监看，显示 `/x2_official/map` 和官方 `/slam/lidar_odom` 驱动的机器人二维位置/朝向。只有尚未在目标地图定位成功、或需要人工纠正定位时，才用 **2D Pose Estimate** 标出实际位置和朝向；适配器先发送官方重定位命令，等待至少1秒后发送转换后的像素初始位姿。仅加载地图不会发送重定位命令。此界面不含 Nav2 控制面板，官方 PNC 由语音任务调用。

官方取水入口启动后，先等待当前官方地图定位成功、持续收到有效实时位姿、任务引擎空闲且语音组件就绪，再播报“你好，有什么需要帮忙的吗？”，随后开启麦克风。单有地图加载或slam_state=3不会触发问候，必须有有效官方里程计。定位失效时暂停收音。问候在execute=false预览模式也会实际播放；播报期间暂停收音，依据官方TTS预计时长（无有效时长时按文本长度估计）加短暂余量后恢复，避免识别自身声音。若TTS失败会在终端警告，等待回声余量后仍开启收音。

你回答“去桌子帮我拿一瓶水”：实际执行时再次核对导航就绪，再执行：记录当前A点 → 播报并官方导航到桌子 → 网页选择水瓶抓取 → 右手持物回位、稳定站立 → “已经拿到啦，我来递给你。” → 官方导航返回A点 → 松右爪。

网页仍为机器人回环18880端口，需要本地SSH转发后打开 http://127.0.0.1:18880/。当前已有18880转发时可直接打开。可取消任务：

```zsh
ros2 service call /x2_fetch/cancel std_srvs/srv/Trigger '{}'
```

只会停止本入口自己发出的PNC任务，不自动松爪或继续返航。不会停用原厂RC应用。

## 接口与坐标

- 官方 SLAM：`/integrated_command`（Reliable/TransientLocal，depth1），建图/保存/重定位；`GetStoredMapByName`确认保存与map_id；`/relocalization_pose`用像素坐标。
- 官方 PNC：`/aima/te/pnc_task_request`（BestEffort/Volatile），type=2、NORMAL避障；仅同一task_id/map_id/type的FINISHED表示成功，17/18/20/21继续等待官方恢复，超时不重发START。状态18表示路径受阻，继续等待厂家重规划，不修改厂家碰撞或感知时效检查，仍受原任务超时约束。
- `/task_master/state`和`/slam/lidar_odom`共同判定定位，检查地图ID与新鲜度。通过连续位姿变化确认停车，不假设Odometry中的空twist字段代表静止。
- 官方PNG的空闲/障碍颜色由其YAML图例解码，白色未知不会当作空闲。
- `grid_map_info.txt` 的尺度是pixel/m：x=(u-u0)/scale，y=-(v-v0)/scale。导出时做上下方向和半格偏移，保持栅格显示与官方世界坐标对应；内置编辑器直接使用官方像素/米变换。显示符号的地图平面投影不修改真实TF。

接口来源：[AimDK SLAM](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/perception/SLAM.html)、[AimDK 导航](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/perception/navigation.html)、[官方坐标转换](https://x2-aimdk.agibot.com/en/latest/Interface/perception/navigation.html)、[厂家应用与模式前提](https://x2-aimdk.agibot.com/zh-cn/latest/Interface/perception/visualization.html)。同时核对了机器人实际安装的AimDK消息字段。

## 按任务阶段降低 CPU 占用

官方取水入口默认 `low_cpu:=true`。前往桌子和返航时，自研 RGB-D 定位与 grounding 取消图像订阅，官方传感器、SLAM、感知和导航持续运行。到桌子准备抓取时自动恢复；网页取得新鲜彩色帧和深度处理就绪消息后开放识别、选择和抓取。抓取过程中保留所需锁帧，下一次视觉会话清除旧图像和检测框。

网页只有在任务允许且有人查看时才生成预览，预览为最高5Hz、宽640、JPEG质量70；识别使用原始图像尺寸。后台标签页停止请求图像和自动识别。无人订阅时不构造发布自研对齐深度调试图。降载阶段网页显示任务状态，恢复后重新显示实时图像。

需要恢复原先持续处理方式时，在同一启动命令后加 `low_cpu:=false`。独立抓取入口默认不启用阶段休眠。此优化不改变厂家感知时效阈值、运动控制频率或系统模式；实际导航延迟收益需完整路线验证。


## 官方台本参数与状态处理（2026-10-21）

点位可保存独立的去程配置；地图编辑器支持显示、修改并保留它：

```yaml
navigation:
  max_speed: 0.8
  target_radius: 1.5
```

301 的桌子半径 1.5 来自官方 test 台本，速度 0.8 来自该任务成功运行时 PNC 的实际配置；原位置、朝向和别名保留。默认 `official_use_point_navigation=true`，点位配置覆盖去程启动参数，未配置的字段回退到启动参数。速度支持 (0,0.8] m/s，半径至少 0.25 m。

返 A 始终使用独立参数 `official_return_max_speed=0.2`、`official_return_target_radius=0.25`，不继承桌子参数。厂家内部受阻范围可能与请求值不同；此前请求0.25时内部日志使用1.0，不能据此承诺0.25m停车误差。

状态17/18/20/21/30继续等待，只有4算成功；31仍结束失败。30不会重发START或重置原超时。日志记录请求参数、状态变化、结束时距离，以及定位失效的具体分支。低CPU模式保持可用。

先只验证去桌子（不进入抓取和返航）：

```zsh
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/home/agi/x2_official_maps/301 execute:=true task_mode:=navigation_only
```

在相同目标范围下对比0.2速度时，显式关闭点位覆盖；这是单独一轮测试，不自动加速重试：

```zsh
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/home/agi/x2_official_maps/301 execute:=true task_mode:=navigation_only \
  official_use_point_navigation:=false official_max_speed:=0.2 official_target_radius:=1.5
```

恢复完整取水时使用 `task_mode:=fetch`（默认）。部署和隔离测试不代表实机起步曲率问题已解决，需对照观察轨迹并验证到点抓取可达性。
