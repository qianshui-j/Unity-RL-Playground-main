# Unity 本地 AimDK 音频接口

Unity 负责本地音频播放、设备采集与协议处理。ROS 客户端继续使用
`aimdk_msgs`；所有音频服务由 Unity 经原生 Zenoh DDS bridge 注册，ROS
适配器不代替 Unity 返回播放成功。

实现位于 `unity/Assets/Scripts/Simulation/Audio/`。正式场景中的
`AimdkAudioController` 使用一个非空间化的 `AudioSource`，将 S16LE
PCM 解码、下混音和重采样为 16kHz 单声道，通过流式 `AudioClip` 播放。
`AimdkMicrophoneCapture` 使用 Unity `Microphone` 读取本机真实设备。
流式播放为音频线程预取预留至少两块启动缓冲，避免首次开播时出现
静音间隙；完整文件和已经结束的短流可以直接开始播放。
短流未发送空结束包时，在输入静默150 ms后播放已收到的真实样本；
该等待门限是项目选择。自然停止按最后内容帧的 DSP 时间及设备缓冲排空，
不会把音频线程提前取完队列当成扬声器已经播完。

## 服务

服务前缀统一为 `/aimdk_5Fmsgs/srv/`，类型包为 `aimdk_msgs/srv/`。

| 服务名 | 本地行为 |
| --- | --- |
| `RequestAudioFocus` | 申请焦点；高或相等有效优先级抢占旧持有者 |
| `AbandonAudioFocus` | 按申请时的包名、优先级和权重三元组释放焦点 |
| `GetVolume` / `SetVolume` | 查询／设置 0–100 音量，作用于 Unity AudioSource |
| `GetMute` / `SetMute` | 查询／设置静音，保留音量值 |
| `StopAudioPlay` | 停止 AudioSource，清空 PCM 和 TTS 队列，取消旧播放请求 |
| `PlayAudioFile` | 从 Unity 所在机器读取裸 `.pcm` 或 S16LE PCM `.wav` 文件并播放 |
| `PlayTts` | 本机文本合成，音频经 Unity AudioSource 播放；支持优先级和打断 |
| `GetMicSourceRequest` | 查询当前本地麦克风源，0 为内置，1 为外置 |
| `SetMicSourceRequest` | 切换本机真实录音设备；不可用时返回 `NOT_READY` |

音量设为 0 会自动静音，设为正数会取消静音；单独设置静音不改变音量。
非法音量不会被截断为一个可接受值。

焦点服务的 `reponse` 字段保留官方原始拼写。有效申请的公共状态
`SUCCESS=1` 只表示已处理，是否获得焦点须读取
`focus_response.focus_gain`。低优先级不会取得焦点。相等优先级允许
抢占；同包再次申请静默更新。权重推荐0–99，同时兼容`x2_common.blocking_audio`
客户端使用的100。有效优先级按 `priority * 100 + priority_weight` 比较。
释放响应的 `focus_gain` 为 false；三元组不匹配时不会释放实际持有者。

PCM 发送者须先取得焦点。`token_id` 为预留字段，不用作授权或去重。
`x2_common.blocking_audio`客户端使用空PCM包结束流，Unity接受此标记并排空剩余音频。
焦点释放不会截断已经提交的尾部样本。

文件播放会自动管理其焦点。返回成功表示文件已接受；完成状态通过
播放状态话题观察。指定 `play_stamps` 时使用 UTC 时间。`file_path`
是 Unity 宿主机上的父目录，`file_name` 是文件名，例如
`D:/Audio` 和 `speech.wav`。
默认父目录为 Unity StreamingAssets，可在组件中配置
`defaultAudioDirectory`。裸 PCM 必须填写声道和采样率；WAV 从文件头
读取格式。单文件限制 64MiB／120秒，拒绝 MP3、空数据和截断样本。

TTS 使用独立的优先级队列：高等级打断低等级；同等优先级是否打断
由 `is_interrupted` 控制。不打断的请求排队；打断会清理旧队列和
正在合成的旧请求。错误码、字段顺序与官方 v1.1.0 定义一致。
`is_success=true` 表示本地合成完成并进入播放队列，完成仍通过
`play_state` 观察；`estimated_duration` 保持协议默认 0。

## 话题

QoS依据2026-10-12在线核对的AimDK_X2 1.1.0
`Interface/interactor/voice.html`。发布和订阅两端分别声明可靠性；
音频播放订阅显式设置`reliable: true`，对应RELIABLE / VOLATILE。
表中未列出的history/depth不是该网页规定值，当前为仿真本地队列设置。

| 话题 | 类型 | QoS | 方向 |
| --- | --- | --- | --- |
| `/aima/hal/audio/playback` | `AudioPlayback` | RELIABLE / VOLATILE | ROS → Unity |
| `/aima/hal/audio/focus_response` | `FocusResponse` | RELIABLE / TRANSIENT_LOCAL | Unity → ROS |
| `/aima/hal/audio/play_state` | `PlayStateChange` | BEST_EFFORT / TRANSIENT_LOCAL | Unity → ROS |
| `/aima/hal/audio/capture` | `AudioCapture` | RELIABLE / VOLATILE | Unity → ROS |
| `/agent/process_audio_output` | `ProcessedAudioOutput` | BEST_EFFORT / TRANSIENT_LOCAL | Unity → ROS |

焦点通知仅在抢占时向旧包发布 `focus_gain=false`。正常申请和释放结果
由服务响应提供。播放状态使用官方常量 `PLAYER_STATE_CLOSED=0`、
`PLAYER_STATE_PLAYING=1`、`PLAYER_STATE_STOPED=2`。

额外诊断话题 `/x2_sim/audio/state` 为 JSON，提供焦点持有者、播放包、
静音／音量、待播样本数、实际由 Unity 音频回调消费的样本数与能量、
DSP 时间和最近错误。

`BEST_EFFORT + TRANSIENT_LOCAL`声明不保证晚订阅者重放历史样本。请在播放前订阅
事件话题；后加入的观察者可读取持续发布的`/x2_sim/audio/state`。
焦点通知保持文档要求的可靠传输，播放状态和VAD保持尽力传输。

## 本地设备与平台

Windows x86_64 的 TTS 使用随工程提供的
`Plugins/AimdkAudio/Windows/x86_64/x02_unity_speech.dll`。插件仅调用
本机 Windows SAPI 将文字合成为 WAV，扬声器播放统一由 Unity 执行。
它优先选择已安装的中文声音，其他文字使用系统默认声音。没有本地
合成器或合成失败时返回失败，不生成静音来冒充成功。
当前尚未提供其他平台的 TTS 合成插件；PCM、文件播放和 Unity
麦克风代码本身没有绑定 Windows SAPI。

原生源码和可复现构建脚本位于 `Plugins/AimdkAudio/Source/`：

```powershell
& unity/Assets/Plugins/AimdkAudio/Source/build-windows.ps1
```

构建需要 x64 MinGW g++ 和 Windows SDK 的 x64 `sapi.lib`。可以用
`-Compiler` 和 `-SapiLibrary` 显式指定位置。

麦克风源默认按 Unity 设备列表索引 0／1 映射，也可在组件中明确设置
`builtInDevice` 和 `externalDevice`。没有对应设备时设置服务返回
`NOT_READY=100`。采集反映实际本机声道数，`ref_channels=0`；
不会用复制或静音声道冒充真机的四麦克风和两个回采通道。
RAW 按实际设备采样率划分 30ms 帧，非整数帧数按连续包累计取整以避免时钟漂移；
采集时间由录音游标和实际采样率计算，主线程补发积压时不改成新的采样时间。
VAD 使用已有 PCM 下混／重采样器转为 16kHz 单声道，再按 40ms 帧输出，
使用可配置 RMS 阈值和静音结束时长。
BEGIN最多携带200ms总窗口，包含触发检测的40ms帧，
因此该帧之前最多保留160ms；这是项目选择，不是官网规定的前滚长度。
它是本地声音活动检测，
不包含真机 agent 的唤醒词、ASR 或交互运行模式服务。
VAD 触发时先发送前滚积压，后续约 25Hz；采集帧可因主线程调度批量发送，
不能把分块长度当成硬实时发布间隔。VAD 的 meas_stamp 保留首样本时间，
stamp 记录发送时间，两者使用宿主机 UTC。麦克风独立于物理暂停持续工作。
设备未就绪时查询／切换返回 NOT_READY；录音停止或环形缓冲被覆盖时终止该流，
不把旧音频重新标记为新采样。实际设备与两平台声音的验收边界见
[验证说明](../validation.md)。

## 构建与调用

ROS接口新增后重新构建`aimdk_msgs`；Unity端同步生成消息并重新构建Player，
由Player启动随包Zenoh DDS bridge。Unity中生成类型及安装场景组件的批处理入口为
`NavigationSimulation.CompetitionSceneInstaller.PrepareAimdkAudioRuntime`，
再按 `docs/getting-started.md` 构建 Windows Player。

例如，WSL 中查询和设置音量：

```bash
bash example/ros2_humble.bash exec ros2 service call \
  /aimdk_5Fmsgs/srv/GetVolume aimdk_msgs/srv/GetVolume '{}'
bash example/ros2_humble.bash exec ros2 service call \
  /aimdk_5Fmsgs/srv/SetVolume aimdk_msgs/srv/SetVolume '{audio_volume: 70}'
```

本地 TTS：

```bash
bash example/ros2_humble.bash exec ros2 service call \
  /aimdk_5Fmsgs/srv/PlayTts aimdk_msgs/srv/PlayTts \
  '{tts_req: {text: "音频接口已经就绪", priority_level: {value: 6}, priority_weight: 0, domain: "operator", trace_id: "example", is_interrupted: false}}'
```

## 定义来源

对照官方 `zh-cn/latest/Interface/interactor/voice.html` 的音频章节和
Python 示例，以及公开 SDK v1.1.0 的消息定义：

- `PlayStateType.value` 为 `uint8`。
- `PlayTtsResponse.error_code` 为最后一个 `uint8` 字段。
- 官方状态常量保留 `STOPED` 拼写。

官网文件播放备注存在与其 srv 字段不一致的描述。本实现遵循该章
状态码说明及官方 Python 文件播放例程：成功为 1，焦点拒绝为 2，
参数或文件无效为 5。
