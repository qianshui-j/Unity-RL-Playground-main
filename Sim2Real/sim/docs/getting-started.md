# 环境、构建与启动

如果只需要用ROS控制Unity的AimDK接口，请使用[原生控制接口指南](interfaces/control.md)：
只构建`aimdk_msgs`，启动Player即可。下面的Nav2、检测器和`x2_grasp`步骤
用于完整护理递送程序。

命令从外层仓库根目录执行。ROS运行平台是Linux x86_64，也可在Windows的WSL2 Ubuntu 22.04中运行，Unity Player运行在Windows宿主机或Linux本机。本仓库不再依赖 Unity Editor 安装或 Editor 脚本；使用预构建 Player。需要Humble、Nav2、抓取包的Pinocchio/OpenCV/pybind11编译依赖、检测Python环境和兼容驱动，不需要MoveIt。模型已保留在`example/dependencies/`，无需运行时下载。

Ubuntu 24.04 上 Linux Player 与 Zenoh bridge 可直接在本机运行；ROS 算法侧使用
`example/ros2_docker.bash`（Humble 容器、`network_mode: host`），不要在 24.04 本机安装 Jazzy 替代 Humble。

Player 直接使用 Plugins 中的 zenohc，自动启动随包的独立 DDS bridge。
默认 Zenoh 端口为 7447，ROS domain 为 70。ROS 工作区已移除
旧 TCP Endpoint 及其启动参数。原生依赖恢复、桥接选项及验收状态见
[原生 Zenoh 接入](zenoh-transport.md)。
在 Ubuntu 22.04 安装 `sudo apt install ros-humble-rmw-cyclonedds-cpp`；
仿真各 ROS 终端通过 `ros2_humble.bash` 使用 Cyclone DDS，保证服务协议一致。
Ubuntu 24.04 的 Docker 入口同样设置 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。

## 首次构建

1. 确认已有预构建 Player：`build/Linux/X02ElderCareSimulator`（或 Windows 便携包）。本树已去掉 Unity Editor 工具；若缺失 Player，从完整备份恢复，不要在本树用 Editor 重编。
2. 地图随 `eldercare_delivery` 安装资源提供；可用`map:=/path/to/map.yaml`覆盖。
3. 在单个标准工作空间构建接口、当前抓取实现和递送服务：

   ```bash
   source /opt/ros/humble/setup.bash
   cd example/ros2_ws
   python3 verify_source.py
   export MAKEFLAGS=-j2
   colcon build --parallel-workers 2
   cd ../..
   ```

   全部3个包的输出都位于`example/ros2_ws/{build,install,log}`。
   `x2_grasp`和包内`x2_arm`来自实际使用的抓取实现，不再需要单独构建或加载第二个工作空间。

`build/Linux/` 和 `build/Windows/` 都是可整体复制的便携目录，构建后自带
`run-simulator.sh` 或 `run-simulator.cmd` 及 `README-portable.txt`。
将完整目录复制到可写位置，运行对应脚本即可，启动不依赖原始仓库或当前工作目录。
日志保存在便携目录的 `Logs/Player.log`。Windows 无需安装器、WSL、Python 或 ROS；
Linux 便携分发按 Ubuntu 22.04 x86_64 验签与说明打包；本仓库在 Ubuntu 24.04 上可直接运行
已构建的 Linux Player，并配合 Docker Humble 跑算法。Windows默认分发为单文件EXE：只需复制并双击
`X02ElderCareSimulator-Windows-x86_64-Portable.exe`，启动器自动准备和校验资源，
无需手动解压。缓存位于`%LOCALAPPDATA%\GongxunSimulator\Portable`，后续启动复用。
外部 ROS 算法环境仍需独立准备。单文件EXE、可选目录归档及Linux tar.xz的签名说明见
[便携分发](zenoh-transport.md#便携分发与-mzee-签名)。

Player 先显示带旋转指示与图标呼吸动画的轻量加载页，异步载入主场景，
显示实际阶段进度，再等待本地站姿与相机就绪；
不会把 ROS 算法连接当作加载完成条件。准备过久时可进入工作台检查。
顶部只有一条应用标题栏，设置与全屏、最小化、最大化/还原、关闭同排；
拖动左侧标题区域移动窗口，双击该区域最大化/还原。Windows 与 Linux X11/XWayland
隐藏系统原有标题栏，保留系统窗口操作。Esc 可关闭设置。
默认窗口为1920×1080，自动按当前显示器工作区等比例缩小并居中；
显式 `-screen-width/-screen-height` 参数仍优先。设置提供1280×720、
1600×900、1920×1080和推荐窗口。任务操作固定在左侧面板底部；展开事件记录时，
两侧面板向下延伸以填满底部空隙，收起后恢复。
俯视（F7）默认横向展示完整场地，出发区位于左上方；取景随中央展示框尺寸自动适配，
展开事件记录也不会裁掉场地。再次按F7可重置手动旋转、平移和缩放。
侧栏、事件抽屉和设置窗口支持可反向打断的过渡；动画使用独立于仿真暂停的时间。
设置打开期间屏蔽工作台快捷键、按钮和视角拖动，关闭后恢复原来的键盘焦点。
操作图标统一使用随包的 Lucide 图集，窗口最大化与全屏分别提供独立按钮；
全屏时通过四角收回图标返回窗口模式。开源 SVG、固定版本和许可证保留在工程中。

## 三个运行终端

服务终端（Ubuntu 22.04 本机 Humble）：

```bash
source example/setup.bash
source /opt/ros/humble/setup.bash
source example/ros2_ws/install/setup.bash
ros2 launch eldercare_delivery services.launch.py \
  worker_python:=/path/to/detector/environment/bin/python3
```

或快捷方式：`bash example/ros2_humble.bash sim worker_python:=/path/to/detector/python3`。

它启动基础服务、检测器、`x2_grasp`抓取节点和导航执行器。默认domain70/localhost；修改时使用一致的`X02_SIM_DOMAIN_ID`。

宿主机Player终端（22.04 / 24.04 相同）：

```bash
source example/setup.bash
PYTHONPATH="$PWD/example/ros2_ws/src/eldercare_delivery${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m eldercare_delivery.runtime.player
```

递送协调器终端，在Player就绪后运行：

```bash
source example/setup.bash
source /opt/ros/humble/setup.bash
source example/ros2_ws/install/setup.bash
ros2 launch eldercare_delivery delivery.launch.py
```

Unity在启动及重置时恢复稳定站姿，站稳后才发布Ready。递送协调器通过同回合的新鲜Ready检查后监听状态。
Unity界面或WebSocket开始本轮仿真，ROS观察Running状态后执行算法。修改这项生命周期逻辑后须重新构建Player。

## Ubuntu 24.04：本机 Player + Docker Humble

24.04 上不安装本机 Humble。先构建算法镜像与工作空间：

```bash
# Docker Hub 不可达时可指定镜像源，例如：
# export X02_ROS_BASE_IMAGE=dockerproxy.net/library/ros:humble
bash example/ros2_docker.bash image
bash example/ros2_docker.bash build --parallel-workers 2
```

三个终端：

```bash
# 1) 宿主机 Player
source example/setup.bash
PYTHONPATH="$PWD/example/ros2_ws/src/eldercare_delivery${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m eldercare_delivery.runtime.player

# 2) 宿主机检测器（无可用 GPU 时使用 --device cpu）
source example/setup.bash
PYTHONPATH="$PWD/example/ros2_ws/src/eldercare_delivery${PYTHONPATH:+:$PYTHONPATH}" \
  /path/to/detector/python3 -m eldercare_delivery.perception.detector \
  --config "$PWD/example/ros2_ws/src/eldercare_delivery/config/perception/offline_grounding.json" \
  --serve --port 8766 --device cpu

# 3) Docker 内 ROS 服务；Player 就绪后再开递送协调器
bash example/ros2_docker.bash sim reuse_worker:=true worker_port:=8766
bash example/ros2_docker.bash exec ros2 launch eldercare_delivery delivery.launch.py
```

容器使用 host 网络与本机 Zenoh/DDS 回环通信；检测器留在宿主机，由 `reuse_worker:=true` 复用。
仓库在容器内固定挂载为 `/workspace/x02-eldercare`，避免宿主机路径含非 ASCII 字符时 CMake/rosidl 失败。

## 独立检测环境

如果检测Python只在宿主机可用，先在宿主机运行：

```bash
source example/setup.bash
PYTHONPATH="$PWD/example/ros2_ws/src/eldercare_delivery${PYTHONPATH:+:$PYTHONPATH}" \
  /path/to/detector/python3 -m eldercare_delivery.perception.detector \
  --config "$PWD/example/ros2_ws/src/eldercare_delivery/config/perception/offline_grounding.json" \
  --serve --port 8766
```

服务终端为`services.launch.py`传入`reuse_worker:=true`，它会核对完整模型配置证明，但不接管这个检测进程的退出。

目标名称、描述和别名统一来自`eldercare_delivery/config/grasp/override.yaml`中的SDK目录，
离线检测协议版本为2；升级后旧检测服务需由原终端重启。
如需保留既有服务，可为新检测器选择其他端口，并为`services.launch.py`和`delivery.launch.py`
同时传入相同的`worker_port:=8775`。服务会核对协议版本与配置哈希，避免静默复用旧识别配置。

## Windows Player 与 WSL ROS

使用预构建的 Windows Player（`build/Windows/` 或单文件便携 EXE）；本树不再提供 Editor 构建入口。
Player 直接启动随包的 Windows 原生 bridge，仿真端不依赖 WSL、Python 或 ROS 安装。
日常使用可以直接双击同目录的 `run-simulator.cmd`，它保留下文所需参数。
WSL 用于运行 ROS 算法；从同一仓库的`/mnt/d/...`目录执行上面的ROS构建命令。
本文的 Windows/WSL 联调使用镜像网络，两侧通过`127.0.0.1`通信。
在每个 WSL ROS 终端中，从仓库根目录先执行：

```bash
export X02_DDS_CONFIG="$PWD/example/dds/cyclonedds-windows.xml"
```

然后由`ros2_humble.bash`启动 ROS 服务和递送协调器，仿真使用 domain 70。
该配置使用回环单播与小 UDP 片段，避免跨 Windows/WSL 的组播端口冲突和
IP 分片丢失；包装器设置`ROS_LOCALHOST_ONLY=0`，接口仍限定为回环。
不要在 WSL 额外启动 Linux Zenoh bridge。Linux 本机 Player 使用默认的
`cyclonedds.xml`，无需上述环境变量。

Player包含Unity本地AimDK音频服务。播放、TTS、麦克风接口及本地设备配置见
[音频接口说明](interfaces/audio.md)。

先在Windows启动独立检测器，指定具有兼容PyTorch与Transformers的Windows Python环境：

```powershell
$env:HF_HUB_CACHE = "$PWD/example/dependencies/huggingface/hub"
& $env:DETECTOR_PYTHON -B `
  example/ros2_ws/src/eldercare_delivery/eldercare_delivery/perception/detector.py `
  --config example/ros2_ws/src/eldercare_delivery/config/perception/offline_grounding.json `
  --device cpu --serve --port 8766
```

CPU配置使用12线程、256像素短边，检测框仍映射回原相机像素。等待检测器输出ready，再在WSL启动`bash example/ros2_humble.bash sim reuse_worker:=true`。Windows另开PowerShell启动Player：

```powershell
& ./build/Windows/X02ElderCareSimulator.exe `
  --x2-portable-grasp --grasp-bench --disable-bootstrap `
  --ros-ip 127.0.0.1 --ros-port 7447 --sim-speed 1 `
  --rgbd-hd --no-compressed-rgb --free-base --control-render-60hz `
  -popupwindow -screen-fullscreen 0
```

最后在WSL启动上面的`delivery.launch.py`，通过Player的开始按钮提交任务。保留这些Player参数，尤其是控制、抓取、RGB-D与外部ROS模式参数。

正式回合的 300 秒上限由 Unity 场景配置并在本地 UI 展示，
不通过 ROS 设置、回读或启动参数覆盖。超时由 Unity 判定，ROS 根据失败状态停止动作。

停车抓取交接阶段不按视觉帧年龄拒绝输入。SDK感知配对同帧RGB-D并使用相机标定，
桌边检查按图像采集时间戳查询TF，不重建额外的碰撞深度场景；事件中的`age_seconds`
记录实际帧年龄，`frame_age_checks_enabled=false`标明该设置。
控制反馈、里程计和硬件执行阶段的时效校验继续有效。

## 操作与停止

正常递送结束时，Unity依据真实释放、托盘支撑、撤手与停稳条件自行停止计时，
显示绿色“递送完成”；ROS会独立核验完整动作结果并保存报告。
完成回合使用“终止并重置”恢复Ready后再开始，不能用“继续”重启已结束回合。

选择物品和种子，待Unity站姿就绪后点击开始。操作也可通过[WebSocket](interfaces/operator.md)提交，默认端口8765。重复开始会拒绝；暂停等待算法释放控制与实际停稳，继续可撤回待完成的暂停。重置由Unity立即关闭旧回合执行门禁并恢复站姿，ROS收到状态变化后取消旧子动作，确认清理结束才接纳下一回合。右侧显示RGB和深度画面，ROS结果保存在递送输出目录。F1连接设置、F2侧栏、F3事件、F5–F8四种视角。

退出先“终止并重置”，确认Ready及ROS旧动作清理结束后关闭协调器、Player和服务。失败后保留本轮输出，恢复使用原按钮流程；不要并行启动旧参考协调器或第二个TCP/抓取图。

顶栏只显示“桥接”和“接口”：前者表示 Zenoh 连接状态，后者表示本地 WebSocket
是否监听，均不代表 ROS 算法就绪、回合应答或完成。RGB／深度直接看右侧画面。
