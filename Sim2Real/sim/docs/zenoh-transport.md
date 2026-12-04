# 原生 Zenoh 接入与分发

## 目标与边界

Unity 2022.3 的 Windows x86_64 和 Linux x86_64 Player 直接加载
`Assets/Plugins/Zenoh` 中的 zenohc 1.10.1。C# 客户端从现有 Unity
消息对象生成 ROS 2 CDR 数据，不经 ROS-TCP Endpoint。随包的独立
`zenoh-bridge-ros2dds` 进程负责 Zenoh 与 ROS 2 DDS 之间的转换。

ROS 算法环境固定为 ROS 2 Humble。推荐在 Ubuntu 22.04 x86_64 本机运行；
Ubuntu 24.04 宿主上 Player 与 Linux bridge 可本机运行，算法侧用
`example/ros2_docker.bash`（Humble 容器、`network_mode: host`）对接同一
`127.0.0.1` DDS 回环。Windows Player
直接启动随包的 `windows-x86_64/zenoh-bridge-ros2dds.exe`，仿真和桥接
不依赖 WSL、Python 或本机 ROS 安装。Linux Player 在本机启动 Linux bridge。默认使用
`127.0.0.1:7447` 与 domain 70，ROS 各进程必须使用相同 domain。
安装 `ros-humble-rmw-cyclonedds-cpp`，仿真 ROS 进程使用
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。`example/ros2_humble.bash` 与
`example/ros2_docker.bash` 自动设置该值，实机 `real` 入口保持原默认实现。仅验证话题不足以
证明服务兼容；Humble 默认 Fast DDS 的服务映射不能直接用于此 bridge。
Linux bridge 运行时主机校验接受 Ubuntu 22.04 与 24.04；bridge 二进制仍在 22.04 构建。
Linux 本机共享 `StreamingAssets/ZenohBridge/cyclonedds.xml` 将双方 DDS 接口限定为
127.0.0.1，并显式启用回环组播。`ROS_LOCALHOST_ONLY=0` 防止重复添加
接口，不代表开放外部 DDS 通信。C# 服务调用需等待对应 ROS 服务发现完成，
话题出现与服务路由建立是独立事件。
接口同时设置 `prefer_multicast=true`，让只有一个图像订阅者时也使用
Linux 回环组播。否则本机 WSL 镜像网络会将回环单播经 Windows 网关转发，
大型 UDP 报文的 IP 分片可能丢失；可靠订阅或多个订阅者会掩盖这个问题。
Player 验证探针因此使用单个 best-effort 图像订阅并检查至少三组同戳图像对。
高清RGB-D组播会同时占用各DDS参与者的接收缓冲区。Linux配置请求16 MiB接收缓冲，
避免大帧突发挤掉定位、里程计和任务状态；只增大内核上限不会改变已启动进程的套接字。
本机运行前可执行以下临时设置，随后重启bridge和ROS服务：

```bash
sudo sysctl -w net.core.rmem_max=16777216
```

该设置重启系统后恢复默认；XML在系统上限较低时仍允许启动，应同时检查实际缓冲区和反馈时效。

Windows 默认使用 `cyclonedds-windows.xml`，将 DDS 限定为回环单播，
避免 Windows 与镜像 WSL 的组播端口冲突；UDP 消息和片段分别限制为
1400B 与 1200B，避免跨 Windows/WSL 的 IP 分片。
使用 WSL 运行 ROS 算法时，需要 WSL2 镜像网络，并在每个 ROS 终端中先设置：

```bash
export X02_DDS_CONFIG="$PWD/unity/Assets/StreamingAssets/ZenohBridge/cyclonedds-windows.xml"
```

然后通过 `example/ros2_humble.bash` 启动服务、UI 和测试。WSL 只运行 ROS 节点，
不启动 Linux Zenoh bridge。上述两种默认配置均不开放 LAN DDS。
控制/状态发布和服务请求使用较高的 Zenoh 优先级；可靠控制在拥塞时等待发送，
不会沿用默认的静默丢弃策略。图像、压缩图像和点云使用独立的低优先级队列，
拥塞时允许丢帧，避免大帧占用控制反馈的发送队列。

## 生命周期与配置

`ROSConnection` 拥有原生会话及 bridge。Windows 使用内核 Job Object
回收其直接启动的原生 bridge；Linux 监督进程读取 Player
的 stdin 管道，EOF 后终止并回收自己启动的 bridge。端口被占用时
报错，不接管其他服务。原生回调复制载荷，Unity 主线程负责消息分派。

- `--ros-ip`、`--ros-port`：Zenoh TCP 监听地址与端口。
- `--ros-domain`：覆盖 `X02_SIM_DOMAIN_ID`，默认 70。
- `X02_DDS_CONFIG`：Windows bridge 与 ROS 包装器可使用的 DDS XML 路径；
  跨系统设置时分别使用各自系统的绝对路径。
- `--zenoh-no-bridge`：使用操作者预先启动的 bridge，Player 不拥有其生命周期。
- `--zenoh-profile`：在 Player 日志中记录耗时至少 20ms 的发布调用，
  分开报告 CDR 序列化和原生发布耗时；默认关闭。

两个平台的 bridge 启动最多等待 1 分钟。
端口可监听后仍需原生会话成功建立，启动错误输出会保留在诊断中。

旧 TCP Endpoint 源码、构建依赖和兼容启动开关已移除。
ROS launch 不再提供旧 `start_endpoint` 和 TCP `port` 参数；桥接端口由 Player 管理。
Unity连接包展示名为`X02 ROS 2 Zenoh Connector`，UPM标识及目录为
`com.x02.robotics.ros2-zenoh-connector`，C#命名空间和程序集前缀为
`X02.Robotics.ROS2ZenohConnector`。脚本及资产`.meta` GUID保留；
代码导入、程序集引用、反射字符串和消息生成模板一并迁移，不提供旧命名空间别名。
外部项目需同步更新引用，并用新生成器重新生成消息代码。

## AIMDK QoS 基线

以2026-10-12在线读取的AimDK_X2 1.1.0接口表为准。
逐页URL、响应SHA256及核对表保存在`unity/Tools/Zenoh/contracts/aimdk-qos.json`。
这里只列当前已接入的话题，不把未实现的传感器列为已支持。

| 话题 | Unity端 | Reliability | Durability |
| --- | --- | --- | --- |
| `/aima/mc/locomotion/velocity` | 订阅 | BEST_EFFORT | VOLATILE |
| `/mc/upper_body_command` | 订阅 | BEST_EFFORT | VOLATILE |
| `/aima/hal/joint/arm/command`、`/aima/hal/joint/hand/command` | 订阅 | BEST_EFFORT | VOLATILE |
| `/aima/mc/common/state` | 发布 | BEST_EFFORT | TRANSIENT_LOCAL |
| `/aima/hal/joint/arm/state`、`/aima/hal/joint/hand/state` | 发布 | BEST_EFFORT | TRANSIENT_LOCAL |
| `/aima/hal/audio/playback` | 订阅 | RELIABLE | VOLATILE |
| `/aima/hal/audio/focus_response` | 发布 | RELIABLE | TRANSIENT_LOCAL |
| `/aima/hal/audio/play_state`、`/agent/process_audio_output` | 发布 | BEST_EFFORT | TRANSIENT_LOCAL |
| `/aima/hal/audio/capture` | 发布 | RELIABLE | VOLATILE |
| `/face_ui_proxy/status` | 发布 | BEST_EFFORT | TRANSIENT_LOCAL |
| `/aima/hal/sensor/rgbd_head_front/`下RGB、深度、两项CameraInfo及压缩RGB | 发布 | RELIABLE | VOLATILE |

接口表没有规定history/depth，当前KEEP_LAST和各组件的队列深度是本地选择，
不能标为官方要求。`/x2_sim/`、`/eldercare/`、`/joint_states`、`/tf`等
仿真或标准话题不套用AIMDK专用接口表。

订阅API的`reliable`参数从`ROSConnection`经`RosTopicState`传入原生
Zenoh发现声明，重连继续使用保存的值。默认BEST_EFFORT以保持已有控制订阅；
音频播放显式选择RELIABLE。同话题多个回调必须采用相同可靠性，冲突声明会报错。
当前订阅端固定VOLATILE，不声称提供TRANSIENT_LOCAL历史订阅API。
发布端通过`reliable`和`latch`分别声明可靠性和持久化。
Zenoh发送优先级、拥塞策略和DDS QoS是不同层的设置，不能互相代替；
现有大帧发送队列仍允许拥塞丢帧，DDS的RELIABLE声明不构成端到端零丢帧保证。

官方BEST_EFFORT发布端不得为满足RELIABLE读者而被桥接提升。
TRANSIENT_LOCAL声明也不构成best-effort迟加入读者已经收到历史样本的证据。
逐端点验证使用`unity/Tools/Zenoh/tests/qos_probe.py`，
迟加入行为使用同目录的`history_probe.py`。结果须绑定实际平台与bridge构建。

## 验收顺序

1. 核对两个平台的原生库 ABI、发现协议、CDR、可靠性及持久化 QoS。
2. 编译 Player，实测 ROS ↔ C# 的话题、服务、迟加入订阅及退出回收。
3. 在完整场景核验传感器、控制反馈和服务，随后核验任务与恢复流程。
4. 构建每个平台的便携归档，用本地 Mzee 身份签名并验证签名和解压后启动。

源码与成功编译不能替代上述运行证据。将每次运行结果写入本地`validation/`，
并记录源码、Player和bridge身份；业务状态见[验证说明](validation.md)。

## 依赖来源与恢复

先在 Ubuntu 22.04 执行
`bash unity/Tools/Zenoh/build_bridge_linux.sh <Linux缓存目录> <输出bridge路径>`。
需要 Rust/rustup、CMake、LLVM/Clang 开发包；脚本根据上游文件使用
Rust 1.97.1，并使用锁定的 Cargo 依赖构建 bridge，生成来源记录。

Windows桥接同样从固定源码构建：在PowerShell 7执行
`unity/Tools/Zenoh/build_bridge_windows.ps1 -CacheDirectory <缓存目录> -OutputBinary <输出exe> -LibClangDirectory <libclang.dll目录>`。
需要Visual Studio 2022 C++ Build Tools、CMake、Rust 1.97.1和原生x64 libclang。
Windows构建与运行均不依赖WSL。

两个构建脚本都应用`preserve_writer_qos.patch`，移除上游对DDS发布者
强制RELIABLE的覆盖，保留Unity声明的可靠性。来源记录包含补丁SHA256。

然后执行
`python unity/Tools/Zenoh/install_dependencies.py --cache <下载目录> --linux-bridge <输出bridge路径> --windows-bridge <输出exe>`，
从 Eclipse Zenoh 官方 1.10.1 release 获取固定版本的zenohc，验证下载包SHA256，
验证两个桥接的源码、补丁及产物哈希，并保存
文件哈希和来源到 `Assets/Plugins/Zenoh/dependencies.json`。
不得混用其他版本的 DLL、SO 与 C# ABI。
Linux bridge 从固定哈希的官方源码在 Ubuntu 22.04 构建。同版本官方
GNU bridge 要求 GLIBC_2.38；官方 musl bridge 也不是独立静态可执行文件，
依赖额外 musl 与 libgcc 运行库。zenohc 动态库使用已检查依赖兼容性的官方 GNU SO。

旧 Player 无法连接当前传输。需要回退时，应恢复完整的旧源码和对应构建，
包括当时的 Endpoint 包；当前版本没有运行时切换到旧协议的入口。
本变更不迁移业务数据。

## 便携分发与 Mzee 签名

在 Windows PowerShell 7 中，对完成构建的 Player 执行：

```powershell
pwsh -File unity/Tools/Distribution/package_windows.ps1
pwsh -File unity/Tools/Distribution/package_linux.ps1
```

两个脚本都先检查随包Zenoh二进制、配置及新Connector程序集，再使用当前
用户证书存储中的 `CN=Mzee` 签名。私钥保留在本地证书存储，不导出。
Windows默认生成单文件EXE，内嵌完整Player、固实LZMA载荷、托管解码器与校验清单。
构建需要Python 3.10+和Windows自带的.NET Framework x64 C#编译器，可通过`-Python`指定解释器。
最终外层EXE和内层Player都签名，校验文件在最终签名后生成。
Linux使用tar.xz（xz -9e）。压缩不删减运行资源。
如需Windows目录归档，另用`package_windows_archive.ps1 -SevenZip <7z.exe路径>`。
不需要 NSIS，也不写入安装记录或创建绝对路径快捷方式。
校验拒绝缺失的新程序集、内部名称不符及残留旧Connector程序集。
分发排除调试符号、Unity标记为DoNotShip的目录和ML-Agents运行计时文件
`*_timers.json` 及 `Logs/`，避免运行诊断混入正式载荷。

单文件启动器参考Unity-Agent-Playground实现，源代码、来源说明和测试位于
`unity/Tools/Distribution/SingleFile/`。运行端无需Python、7-Zip或Unity Editor。
首次启动自动释放资源至`%LOCALAPPDATA%\GongxunSimulator\Portable\<载荷版本>`；
后续启动校验并复用缓存，损坏缓存会重建。`X02_PORTABLE_CACHE`可指定缓存父目录，
`--portable-extract-only`仅准备和校验资源，不启动Unity。关闭应用后可删除缓存。
正常启动显示可取消的准备进度，随后交接给Unity已有的加载页面。

`unity/Tools/Distribution/tests/test_connector_package.ps1 -PlayerDirectory <构建目录>`
验证程序集校验的正反案例。解包后、首次运行前，可用
`python unity/Tools/Distribution/tests/verify_distribution.py --windows-directory <解压目录> --sevenzip <7z.exe路径> --linux-archive <已验签tar.xz>
--output <报告路径>`逐文件比对两平台载荷与构建。运行后的安装目录可能新增诊断文件，
不应拿它与未经运行的安装载荷直接作全目录相等比较。
单文件EXE使用`python unity/Tools/Distribution/tests/verify_single_file.py --exe <最终EXE> --cache-parent <独立验证缓存>
--output <报告路径>`验证；该入口实际运行签名后的EXE解包，再对比运行资源与Player构建。

- Windows：`release/X02ElderCareSimulator-Windows-x86_64-Portable.exe`。
  只需复制并双击这一个文件，不要求管理员权限；SHA256校验文件和JSON记录为可选验证材料，
  不是运行依赖。单文件指分发形式，Unity运行资源仍会自动释放到本地缓存。
- Linux：`release/X02ElderCareSimulator-Ubuntu22.04-x86_64-Portable.tar.xz`，
  普通可解压归档，附带 `.p7s` 分离式 CMS 签名，使用同一 Mzee 证书和 SHA256。
  验签后解包，执行 `./run-simulator.sh`；需要 Ubuntu 22.04 x86_64 的 bash、
  python3 和图形环境，仿真端无需 ROS 安装。

启动器自动启动随包 bridge。单文件版日志默认位于缓存版本目录的`Logs/Player.log`，
可用`-logFile`指定其他位置；目录版脚本将日志写入自身`Logs/Player.log`。
整个目录可移动，无需保留工程源码。Unity 和系统仍可能保存窗口偏好及驱动缓存；
便携表示免安装、目录可复制，并非承诺不产生任何系统缓存。

Mzee 证书 SHA256 指纹：
`5D1446ECB67479CCFE0AD7BEB1CE232248F0B1117C48DEFBE84504803F5B23ED`。
仓库 `unity/Tools/Distribution/Mzee.pem` 仅含公钥证书。先通过可信渠道确认其指纹，
再在 Ubuntu 22.04 使用它验证分发文件：

```bash
openssl x509 -in unity/Tools/Distribution/Mzee.pem -noout -fingerprint -sha256
openssl cms -verify -binary -inform DER \
  -in release/X02ElderCareSimulator-Ubuntu22.04-x86_64-Portable.tar.xz.p7s \
  -content release/X02ElderCareSimulator-Ubuntu22.04-x86_64-Portable.tar.xz \
  -CAfile unity/Tools/Distribution/Mzee.pem -purpose any -out /dev/null
mkdir -p /tmp/x02-player
tar -xJf release/X02ElderCareSimulator-Ubuntu22.04-x86_64-Portable.tar.xz -C /tmp/x02-player
/tmp/x02-player/run-simulator.sh
```

脚本额外生成 `.json` 校验记录，不是运行时必需文件。本地签名没有时间戳，
证书有效期截至 2029-10-07。新机器需要自行确认并信任 Mzee 身份；
签名脚本不会自动修改系统信任根。
