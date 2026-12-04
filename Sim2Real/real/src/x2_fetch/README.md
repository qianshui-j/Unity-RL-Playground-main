当前实际使用 `fetch_water_official.launch.py`：官方 SLAM/PNC 导航 → RGB-D/腿部里程计/MC 接近 → 网页选瓶 → 右手抓取 → 以 0.30m/s 后退约 0.50m → 官方导航返航。完整步骤和指令见仓库根目录的 [当前流程说明](../../docs/CURRENT_FLOW.md)；官方地图和导航接口见 [OFFICIAL_NAVIGATION.md](OFFICIAL_NAVIGATION.md)。本文件后面的旧入口说明保留用于兼容和历史参考。

2026-10-21：自研导航入口已对齐官方取水的交互顺序。定位成功且 Nav2 就绪后，机器人说“你好，有什么需要帮忙的吗？”，等播报结束再开始无唤醒词收音。识别地点后暂停收音、回复“好嘞，我这就去xx帮你拿”，记录 A 点并前往地点；到点保留网页识别、选择水瓶和点击抓取。右手抓取、持物回位、稳定站立后说“已经拿到啦，我来递给你。”，返回 A 点松右爪。`execute=false` 预览也会播放启动问候，但不发导航目标或手臂动作；预览问候只要求定位锁定。定位失效或任务忙碌时暂停收音。

机器人启动指令（使用已保存的 10 月 20 日 19:58 自研地图及点位）：

```zsh
cd /home/agi/x2_grasp_ws
source scripts/fetch_nav2_env.zsh
MAP_DIR=/home/agi/agibot-x2-navigation/pcd_maps/x2_mapping_20261020_1958
ros2 launch x2_fetch fetch_water.launch.py \
  map_yaml:="$MAP_DIR/nav2_map/projected_map.yaml" \
  localization_params:="$MAP_DIR/localization/localization_robot.yaml" \
  nav2_params:="$MAP_DIR/localization/nav2_params.yaml" \
  points_file:="$MAP_DIR/points.yaml" \
  execute:=true
```

该入口使用同一自研地图生成的 PCD、二维地图和点位；官方 301 的 `scene_dir` 和坐标不能直接用于 NDT/Nav2。`navigation_timeout` 控制每段去程/返程超时，默认 180 秒。地点支持 `aliases`；上述机器人场景的“桌子”已增加 `aliases: [桌上]`，两种说法仍导航到该点的原始坐标。启动脚本 `scripts/start_fetch_water.zsh` 也已改为加载 `fetch_nav2_env.zsh`。

官方 SLAM/导航新入口：`official_slam.launch.py` 用于新建官方地图、保存并打开点位编辑器；`fetch_water_official.launch.py` 复用语音、网页抓取和返航流程，使用官方 PNC。操作指令见 [OFFICIAL_NAVIGATION.md](OFFICIAL_NAVIGATION.md)。该入口不运行 FAST-LIO/NDT/Nav2 或自研速度桥。

2026-10-20 收音流程更新（已同步并构建，95项隔离测试通过）：`fetch_water.launch.py`（包括复用它的 `voice_navigation.launch.py`）
先等待定位及导航就绪，完成启动问候后再订阅麦克风并识别。`execute=true` 使用 `/navigation/ready`；
`execute=false` 定位预览使用 `/localization/map_odom_locked`。
音频进程可提前初始化，但定位未就绪时没有本程序的音频订阅。
定位失效、接单或任务忙时暂停，清空录音与识别队列，丢弃仍在处理的旧识别结果；
空闲/完成且定位就绪时恢复。任务状态超过3秒未更新也暂停。
终端出现“麦克风监听已开启：直接说取水指令即可”后再说话。
独立 `asr_test.launch.py` 不要求定位。状态 `/x2_fetch/status` 新增
`audio_enabled`、`navigation_ready`、`localization_locked`，便于检查。

2026-10-20 最新（已同步并构建）：保留网页“识别→选择水瓶→点击抓取”。
抓取成功、持物回位、切回 STAND_DEFAULT 后，自动播报“已经拿到啦，我来递给你。”并返航；到 A 点自动松右爪。
去除重复回位验证及 TTS 失败中断，TTS 服务失败/不可用仅警告；没有增加人工确认。
抓取成功、底盘停止、关节反馈/故障、模式和导航许可等运动保护仍保留。
已同步至机器人 /home/agi/x2_grasp_ws（实际 x2_grasp_ws-test），x2_fetch Release 构建成功，隔离测试 68 项全部通过。
安装源码路径和 launch 参数加载核对通过；未启动真实任务或发送实际运动命令。
备份及日志：/home/agi/.local/state/x2-grasp/fetch-grasp-speech-20261020-155407/。
详见 diagnostics/fetch-grasp-speech-20261020/REPORT.md；本节取代历史说明中“TTS失败阻止导航”的行为。

2026-10-19 最新：用户要求先测试交互，已把语音回复并入原 `asr_test.launch.py`，默认reply_enabled=true。
无需地图、无需唤醒；例如“去客厅给我拿水”→“好嘞，我这就去客厅帮你拿”，仅回复，不导航。
默认测试地点厨房/客厅/卧室/餐厅/书房/办公室，可用reply_locations覆盖；reply_enabled=false保留文字测试。
独立测试状态控制收音和ASR暂停/恢复，播报后终端提示“已恢复监听”。机器人构建、67项隔离测试通过。
详见 diagnostics/asr-test-20261019/INTERACTION_REPLY.md。本节取代后文“asr_test不播报”的历史说明。

2026-10-19 最新：已接入“ASR取水指令→按地图点名称选地点→好嘞，我这就去xx帮你拿→导航”。
支持厨房/客厅等多个已保存名称，拒绝未知/歧义/无效点；接单即暂停ASR，确认TTS成功后才发goal。
新入口 `voice_navigation.launch.py` 仅到点；`fetch_water.launch.py`保留完整抓取返航；独立asr_test仍只测文字。
机器人构建成功，56项隔离测试通过；用户确认尚未新建地图，因此没有实机导航。
地图及准确点位准备好后再execute=true，参数和验证见 diagnostics/asr-test-20261019/VOICE_NAVIGATION.md。

## 语音回复并导航到地图地点

无需唤醒，直接说“去厨房给我拿一瓶水”或“去客厅给我取水”。
机器人按地图点名称匹配，回复“好嘞，我这就去厨房帮你拿”后导航；TTS失败或不可用只记录警告，不中断任务。
`voice_navigation.launch.py`仅导航到点；`fetch_water.launch.py`继续网页抓取并返航。
`asr_test.launch.py`现在默认测试语音识别和确认回复，不导航；传reply_enabled:=false仅看文字。地图尚未新建，必须先建图、定位并在编辑器保存准确站位和朝向。

```zsh
cd /home/agi/x2_grasp_ws
source scripts/fetch_nav2_env.zsh
ros2 launch x2_fetch voice_navigation.launch.py execute:=true \
  map_yaml:=/实际路径/map.yaml \
  localization_params:=/实际路径/localization.yaml \
  nav2_params:=/实际路径/nav2_params.yaml \
  points_file:=/home/agi/.config/x2_fetch/points.yaml start_editor:=true
```

地点使用waypoints[].name，例“厨房”“客厅”。不要重名，一次说一个地点。
拒绝缺少地点或点位有歧义的指令；默认execute=false只预览，不发导航目标，启动问候仍播报。

2026-10-19 最新：按用户要求去除唤醒词，默认 raw 麦克风连续 VAD 分句→豆包识别。
无需说“灵犀灵犀”，直接说话，停顿约0.8秒提交；取水流程仅idle/completed监听。
机器人已同步构建，42项隔离测试通过；真实VAD离线音频通过ROS输出完整语句。
启动 `source scripts/fetch_env.zsh` 后 `ros2 launch x2_fetch asr_test.launch.py`，仅文字测试。
agent保留only_voice。详见 diagnostics/asr-test-20261019/DIRECT_ASR.md，以下唤醒说明为历史记录。

2026-10-19 最新：语音入口默认改为独立 raw 音频 + 本地“灵犀灵犀”唤醒，不再依赖 agent 唤醒。
机器人已安装KWS/VAD、同步构建；41项隔离测试通过，真实KWS样例验证成功。
启动 `source scripts/fetch_env.zsh` 后 `ros2 launch x2_fetch asr_test.launch.py`；
先说“灵犀灵犀”，看到“已唤醒”再说“去厨房给我拿一瓶水”。仅文字测试，无运动。
实机唤醒识别率仍需用户开口验收，agent 保留 only_voice。
详见 diagnostics/asr-test-20261019/RAW_WAKE.md，取代后文先原生唤醒的历史说明。

# 语音取水、网页选物、右手持物返航

入口：`ros2 launch x2_fetch fetch_water.launch.py`。

流程：定位就绪 → 问候 → 播报结束后收音 → 按保存的地点名称/别名匹配取水指令 → 回复确认 → 接单时记录 `map -> base_link` 的位置和朝向为 A 点 →
Nav2 导航到厨房 → 确认底盘停止、稳定站立，再切上身控制 → 等待网页选水瓶 →
固定右手抓取、保持夹紧回位 → 一次核对关节回位 → 确认 `STAND_DEFAULT/RUNNING` →
自动播报“已经拿到啦，我来递给你。” →
Nav2 返回 A 点 → 确认停止和稳定站立 → 打开右爪。到 A 点没有额外伸手动作。

## 范围和准备

- 新地图尚未建立，本包不填入虚构坐标，也不默认使用旧公司地图。
- 新增包放在抓取工作区；导航工作区源码不改动。
- 网页基于机器人 `diagnostics/camera_viewer.py`，保留视频、识别框和区域显示；左侧标记为无夹爪，
  只允许选 bottle，关闭独立复位按钮。区域为预设几何投影，实际可达性以完整 IK/轨迹预检为准。
- 新增 `hold_after_grasp`，仅此入口打开；原抓取默认行为保持。持物回程不放松净空检查。
- 网页选择必须有效；缺少/过期选框会失败，不自动改选其他瓶子。抓取失败停止，不盲目重试。
- 稳定站立由 `GetMcAction` 回读确认，不把模式请求受理当作完成。
- 返航前连续 3 次核对 14 个关节与抓取初始姿态的最大偏差不超过 0.12 rad、速度不超过 0.05 rad/s。
  此检查不等于独立证明夹持成功。
- 没有物体夹持传感器闭环。流程成功不能证明瓶子一直夹牢，松爪 Action 成功也不等于位置反馈确认。
- 速度桥使用原导航包，运动许可为“导航定位许可且任务正在去程/返程”；抓取阶段关闭许可。
  不与旧 guided/tour、其他 Nav2 或其他速度桥同时运行。

## 构建

机器人上使用 zsh，先加载已有导航包和 AimDK，再构建本工作区：

```zsh
cd /home/agi/x2_grasp_ws-test
source scripts/robot_env.zsh
source /home/agi/agibot-x2-navigation/install/setup.zsh
source /home/agi/aimdk/install/local_setup.zsh
colcon build --packages-select x2_grasp x2_fetch --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DOpenCV_DIR=/usr/lib/aarch64-linux-gnu/cmake/opencv4 \
  -Daimdk_msgs_DIR=/home/agi/aimdk/install/aimdk_msgs/share/aimdk_msgs/cmake
source install/local_setup.zsh
```

## 地图点编辑器

导航工作区带有旧 `aimdk_msgs` 安装副本；`scripts/fetch_nav2_env.zsh` 会清除重复消息路径，
再加载机器人 AimDK，确保 Python 消息和类型支持库均使用新版。
仅重复 source 不一定改变已有路径的先后顺序。

建图后准备当前场景的三份配置：Nav2 地图 YAML、指向新 PCD 的 NDT YAML、Nav2 参数 YAML。
复制点位模板，使用原编辑器打开：

```zsh
mkdir -p ~/.config/x2_fetch
cp -n src/x2_fetch/config/fetch_points.yaml ~/.config/x2_fetch/points.yaml
ros2 run agibot_tour waypoint_editor \
  --map-yaml /绝对路径/新地图/projected_map.yaml \
  --route-file ~/.config/x2_fetch/points.yaml --no-browser
```

在地图上新增 `name: 厨房`、`name: 客厅` 等唯一地点名，分别保存准确站位与面向桌子的 yaw。
ASR按name选择目标，旧kitchen参数不再固定导航目的地。每次接单重新读取文件，修改后下个任务生效；
进行中的任务固定使用接单时坐标。A 点是动态位姿，不写入点位文件、不覆盖地图编辑内容。
启动时还可 `start_editor:=true` 打开相同文件的编辑服务。

## 语音文字输入

### 单独测试 ASR（机器人端）

独立入口不启动导航、抓取或模式切换，不依赖取水状态节点；默认启用确认TTS回复。
机器人麦克风 PCM/VAD 进入豆包音频模型，结果发到测试专用话题，命中地点后语音确认，不会触发取水运动：

```zsh
cd /home/agi/x2_grasp_ws
source scripts/fetch_env.zsh
ros2 launch x2_fetch asr_test.launch.py
```

等待“直接语音识别已就绪”，直接说“厨房”或“去厨房给我拿一瓶水”，无需唤醒词。终端显示
`ASR：去厨房给我拿一瓶水` 和 `关键词：厨房、水、拿`（示例，实际以识别结果为准）。
不需要新地图。默认测试地点厨房、客厅、卧室、餐厅、书房、办公室，机器人回复“好嘞，我这就去xx帮你拿”。
播报期间暂停监听，看到“已恢复监听”再说下一句。reply_enabled:=false关闭回复；reply_locations可覆盖测试地点列表。
Ctrl+C 退出。另一个同环境终端可订阅：

```zsh
ros2 topic echo /x2_asr_test/text
ros2 topic echo /x2_asr_test/keywords
```

默认 `asr_backend:=doubao`，系统 Python 即可；复用 `credential_config` 指向的现有抓取配置，
按环境变量、配置值、密钥文件的原有优先级读取 Key，不把 Key 放入 launch 参数。
当前 Key 已验证可用，音频模型为 `doubao-seed-2-1-lite-260915`，可通过 `ark_model` 覆盖。
画框仍使用原 pro 模型；该 pro 版本不支持音频，两个模型分别配置。
音频在 VAD 句末后上传并转写，再输出文字；不会边说边出字。默认请求超时 30 秒。
独立测试默认 `mic_stream_id:=-1` 自动接收首个有效 VAD 流，单句不混合不同麦克风；
raw 模式通过 `raw_channel:=0` 选择真实麦克风；`mic_stream_id` 用于VAD流选择。
每 10 秒打印音频包/完整语句统计，无音频时检查麦克风和 DDS，不自动重启或改变官方 agent。
本入口使用豆包音频转写，官方 ASR 文字接口不参与。Vosk 保留为可选本地后端：

```zsh
ros2 launch x2_fetch asr_test.launch.py asr_backend:=vosk
```

本地后端自动选择已安装的 `/home/agi/.venvs/x2-fetch-asr/bin/python` 和
`/home/agi/models/vosk-model-small-cn-0.22`；可用 `asr_python`、`asr_model` 覆盖。

### 取水入口语音后端

默认 `asr_backend:=doubao`，同样复用 grasp_config 中的 Key 来源和 base_url，使用独立音频模型。
只在 idle/completed 监听，任务期间丢弃音频；云端失败只报错，不把错误文本当成指令，也不自动切后端。
对纯静音不调用云端；模型输出必须为包含 text 字符串的 JSON，否定词交给原关键词规则过滤。
真实麦克风/口音效果仍需现场测试，不能将模型请求成功视为整机语音验收。

可选 `asr_backend:=external`：已有 ASR 将**最终文字**以 `std_msgs/msg/String` 发布到
`text_topic`（默认 `/x2_fetch/asr_text`）。这是本包定义的集成入口，**不是声称厂家已有此话题**。
当前查到的官方公开 ROS 接口只有降噪/VAD 音频，没有可直接配置的官方 ASR 文字话题。
本包不伪造官方 ASR，也没有实现尚未取得回调协议的 LinkSoul SDK。

可选 `asr_backend:=vosk` 是可运行的本地后端：默认原始麦克风经本地VAD分句（16 kHz S16LE 单声道）
→ VAD 分句 → Vosk 中文识别 → 相同文字入口。只在 idle/completed 监听，任务期间丢弃音频，
避免自身播报重复触发；只接受完整句子。此后端**不是官方 ASR**，需另外安装依赖和模型。

可在独立 Python 环境安装可选依赖，不替换 ROS 的 NumPy/OpenCV：

```zsh
/usr/bin/python3 -m venv --system-site-packages ~/.venvs/x2-fetch-asr
~/.venvs/x2-fetch-asr/bin/pip install vosk==0.3.45
```

从 https://alphacephei.com/vosk/models 下载并解压 `vosk-model-small-cn-0.22`，传入模型目录。
默认raw模式不需要唤醒。只有显式选择 `audio_source:=agent` 时，官方音频入口仍需要原生唤醒。
本包不会擅自修改 agent 运行模式或重启 agent。默认 `mic_stream_id:=-1` 自动选择有效 VAD 流，
不同固件可通过 `mic_stream_id` 固定指定，需以实机消息为准。

## 启动预览

先使用针对新厨房相机、桌高、水瓶描述的完整 `grasp_config`；不要把旧白瓶标定当作新场景已标定。
不启导航的预览入口如下，仍需外部已有 TF 才能记录 A 点：

```zsh
zsh -f scripts/start_fetch_water.zsh \
  start_navigation:=false execute:=false \
  grasp_config:=/绝对路径/厨房标定.yaml
```

预览不发送导航 goal、模式、手臂和夹爪运动；网页选择会运行同样的持物 IK 预检。
也可传入新地图配置启动预览：默认 `start_nav2=true`，定位就绪后启用 Nav2 和代价地图；
`execute=false` 关闭底盘速度桥及抓取执行。只看定位时额外传 `start_nav2:=false`。

## 与导览导航参数对齐（2026-10-20）

`tour.launch.py` 是已有 Nav2 上的任务层；取水和导览均复用 `NavigationAdapter`。
取水入口现在直接读取已安装的 `agibot_tour/guided_navigation.launch.py` 的导航默认参数，
使用它的 MPPI 控制器配置、行为树、终点减速和速度桥设置，不启动导览台本或第二个任务管理器。
`nav2_params` 不传时默认使用导航包的 `config/nav2_params_robot25_mppi.yaml`；显式传入时仍以用户文件为准。
入口会核对行为树中的 controller_id/goal_checker_id 是否由该参数文件加载，避免 MPPI 行为树搭配旧 RPP 文件。

`navigation_workspace`、`map_yaml`、`localization_params` 和 `points_file` 仍使用当前场景；
其余导览导航参数可按同名 launch 参数覆盖。Nav2 由 `start_nav2` 控制（默认 true），
实体速度桥仍只在 `execute=true` 时启动。执行模式不允许关闭 Nav2。
速度桥复用底层导航 launch 的唯一节点，仅对该节点重映射运动许可；抓取期间仍禁止底盘运动。
导航 Action 名称/类型和服务端等待时间可用 `navigate_action`、`navigate_action_type`、`action_server_timeout` 配置。

本次参数对齐没有修正已确认的 map→odom 约 71.6° 倾斜，不能作为定位或实机导航验收。
当前已经运行的进程继续使用启动时参数，更新只在下次启动生效。

## 完整入口

使用 ROS launch 指令时，先在机器人 zsh 中加载组合环境（不启动节点）：

```zsh
cd /home/agi/x2_grasp_ws
source scripts/fetch_nav2_env.zsh
ros2 launch x2_fetch fetch_water.launch.py \
  map_yaml:=/绝对路径/新地图/projected_map.yaml \
  localization_params:=/绝对路径/新地图/localization_robot.yaml \
  nav2_params:=/绝对路径/新地图/nav2_params.yaml \
  grasp_config:=/绝对路径/厨房标定.yaml \
  asr_backend:=doubao execute:=true
```

完成建图/标定后，在确认已有导航和速度桥已停止的前提下运行：

```zsh
zsh -f scripts/start_fetch_water.zsh \
  map_yaml:=/绝对路径/新地图/projected_map.yaml \
  localization_params:=/绝对路径/新地图/localization_robot.yaml \
  nav2_params:=/绝对路径/新地图/nav2_params.yaml \
  points_file:="$HOME/.config/x2_fetch/points.yaml" \
  grasp_config:=/绝对路径/厨房标定.yaml \
  asr_backend:=doubao execute:=true
```

若选本地识别，在上面命令中将 `asr_backend:=doubao` 换为：

```zsh
asr_backend:=vosk \
asr_model:="$HOME/models/vosk-model-small-cn-0.22" \
asr_python:="$HOME/.venvs/x2-fetch-asr/bin/python"
```

需先通过 RViz 给新地图设置初始位姿，等待 `/navigation/ready` 为 true，再说取水指令。
所有节点均错峰启动，约 36 秒后组件陆续就绪；阶段推进依赖实际反馈，不依赖固定延时。

本机打开 SSH 隧道（网页仅监听机器人 loopback）：

```zsh
ssh -N -L 18880:127.0.0.1:18880 -L 8091:127.0.0.1:8091 agi@192.168.1.246
```

浏览器打开 http://127.0.0.1:18880；地图编辑器为 http://127.0.0.1:8091。
到厨房后页面开放扫描和 bottle 抓取，保留人工识别、选择水瓶和点击抓取。
成功回位并切回稳定站立后，自动播报“已经拿到啦，我来递给你。”并返航，最后自动松右爪，无需再次确认。
去除重复的回位验证和播报失败中断；抓取成功、底盘停止、手臂无故障及模式切换等运动保护保留。

不接语音服务时，可先验证文字入口（execute=true 会启动真实任务）：

```zsh
ros2 topic pub --once /x2_fetch/asr_text std_msgs/msg/String "{data: '去厨房给我拿一瓶水'}"
ros2 topic echo /x2_fetch/status
```

取消：`ros2 service call /x2_fetch/cancel std_srvs/srv/Trigger '{}'`。
取消/失败不会自动松爪；失败后保持 failed，处理现场并重新启动后才能接新任务。
Ctrl+C 停止组合入口。该软件取消不替代硬件急停。

## 本地 Humble RViz

机器人只启动一次本包组合 launch，不需另外进入导航仓库启动第二套导航。
本机只显示机器人地图、costmap、规划路径和 base_link，不启动 Nav2 或速度桥：

```zsh
distrobox enter x2-guide-humble-rviz -- zsh /home/zlq/桌面/x2grasp/scripts/start_fetch_rviz.zsh
```

脚本自动选择到机器人 192.168.1.246 的本机网卡 IPv4，配置 Fast DDS 单播发现、
domain 0、localhost_only 0。机器人换 IP 时用 `X2_ROBOT_IP` 环境变量指定。
RViz 固定坐标系 map；导航未启动或未建图时没有地图属于预期状态。
`X2 Robot Position` 显示由实时 map→base_link 得到的二维机器人轮廓、朝向箭头和 X2 标签，
轮廓读取当前 Nav2 配置。显示投影到地图平面上方，避免高度差导致符号被地图遮挡；
不修改实际定位 TF，TF 过期后符号自动消失。这是导航位置符号，不是完整关节模型。
需要初始定位时使用 2D Pose Estimate；取水任务由 ASR 和网页驱动。

## 验证结果

本次构建、隔离测试结果和未验收项见 [VERIFICATION.md](VERIFICATION.md)。

```zsh
PYTHONPATH=src/x2_fetch:src/x2_grasp python3 -m pytest src/x2_fetch/test \
  src/x2_grasp/test/test_grasp_planner.py src/x2_grasp/test/test_grasp_executor.py
```

本包需要新地图、厨房点位、现场标定，以及可用的 ASR 文字后端后才能完成语音实机闭环。
