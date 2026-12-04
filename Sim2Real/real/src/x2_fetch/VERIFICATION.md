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

# 2026-10-19 验证记录

最新：用户要求改接豆包。现有 Key 已通过 lite-260915 音频调用和公开音频实际转写验证，
独立及取水入口均默认 doubao；源码已同步构建，机器人37项隔离测试通过。
真实模型启动/退出正常，麦克风仍需用户唤醒说话测试。见仓库 `diagnostics/asr-test-20261019/DOUBAO.md`。
下文均为此前开发/部署阶段记录。

后续用户已授权正式工作区同步构建，部署完成：机器人 `/home/agi/x2_grasp_ws-test`。
使用 `source scripts/fetch_env.zsh` 处理导航旧消息覆盖，再运行 ROS launch。
Release 两包构建成功，Python 463 通过、3 个旧失败，C++ 两套件通过。
未运行真实运动；详见仓库 `diagnostics/deploy-fetch-20261019/REPORT.md`。
下文保留先前隔离开发阶段的验证记录。

新入口：`fetch_water.launch.py`；未覆盖机器人现有部署，未执行真实运动。

机器人隔离工作区：`/tmp/x2-fetch-review-20261019-e9XoWO`。
机器人使用系统 Python 3.10、ROS 2 Humble 和已安装 AimDK 构建，
`x2_grasp`、`x2_fetch` 两包构建成功，`ros2 launch ... --show-args` 成功。
构建和启动环境加载顺序见 README；导航安装中的旧 aimdk_msgs 不能覆盖 AimDK 新消息。

测试采用 `ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1`，官方服务名对应模拟服务，
不连接实际运动控制。新增包 19 项全部通过，包括真实 ROS Action/Service 通信的
往返状态机、网页目标代理、右手松爪和阶段限制。
全套 Python 测试 463 通过、3 失败；同样的 3 项在未修改的机器人部署源码中复现：

- `test_ik_seed_candidates_only_perturb_right_arm`：旧测试期望 8 个初值，当前实现为 10 个。
- `test_full_plan_returns_home_when_fixed_axis_home_ik_is_unreachable[left/right]`：旧模拟求解器缺少 `fk_axis`。

日志位于隔离工作区 `tests_final.log`、`fetch_tests.log`；原部署对照日志
`/tmp/x2-fetch-baseline-tests.log`。本机相关回归 76 项通过，zsh 语法和 diff 空白检查通过。

尚未验收：真实厨房地图定位与导航、持瓶行走、现场标定和完整抓取轨迹、
真实语音输入。官方 ASR 文字发布器尚未接入；可选 Vosk 代码已提供，但依赖和模型未安装。
网页区域为几何投影，最终可达性需 IK/轨迹预检；没有夹持传感器证明瓶子夹牢。
