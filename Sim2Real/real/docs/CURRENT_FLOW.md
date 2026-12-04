# 当前官方自动取水流程

本文描述当前机器人上实际使用的 `fetch_water_official.launch.py` 流程。工作区在机器人上通常通过 `/home/agi/x2_grasp_ws` 访问，实际目录为 `x2_grasp_ws-test`。

## 流程

1. 官方 SLAM 进入 `localization`，加载 `scene_dir` 中的官方地图和点位。
2. 定位有效后，取水节点自动提交一次“去桌子拿水”任务。当前默认 `startup_destination=桌子`，不接入 ASR，也不等待语音。
3. 官方 PNC 导航到桌子。导航到桌前受阻时，流程可以转入视觉搜索和接近评估。
4. 底盘切到 `STAND_DEFAULT`，网页后台用 RGB-D 识别水瓶。识别到水瓶后进入网页选瓶；未识别到时会沿身体前方搜索并重新识别。
5. 在网页点击水瓶后，程序释放底盘控制，切换到上半身控制模式，并在停车位置重新识别当前水瓶，获取新的 RGB-D 坐标。
6. `rgbd_odom_mc` 根据这一次 RGB-D 坐标计算方向和距离，使用腿部里程计与 MC 高层速度接近目标。默认目标是机器人身体前缘距水瓶约 `0.20m`，前进速度上限 `0.30m/s`，横移速度 `0.35m/s`。
7. 视觉接近完成后执行右手抓取并保持夹持。
8. 抓取完成后切回 `STAND_DEFAULT`，直接以 `0.30m/s` 后退约 `0.50m`，然后使用官方导航返回任务开始时记录的 A 点。
9. 返回 A 点后执行递送和松右爪，任务结束。

后退阶段是定时直接反向 MC 指令，不用视觉目标、里程计终点、路径终点或后退后的停稳确认。MC 输入源注册、指令发送、取消和释放属于控制传输过程；它们不是后退距离判断。若日志中没有出现后退源的 `MC控制权已确认`，需要先处理 MC 仲裁，否则实际后退可能不完整。

## 启动执行

机器人终端使用 zsh：

```zsh
cd /home/agi/x2_grasp_ws
source scripts/official_env.zsh
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/home/agi/x2_official_maps/301 \
  execute:=true
```

当前入口默认参数包括：

| 参数 | 当前值 | 作用 |
| --- | --- | --- |
| `startup_destination` | `桌子` | 自动任务目标；空字符串时不自动提交任务 |
| `task_mode` | `fetch` | 完整取水、抓取、返航流程 |
| `approach_backend` | `rgbd_odom_mc` | RGB-D＋腿部里程计＋MC 接近 |
| `search_before_selection` | `true` | 到桌后先后台识别水瓶 |
| `visual_approach` | `true` | 启用视觉接近 |
| `approach_mc_speed` | `0.30` | 前进/斜向接近速度上限，单位 m/s |
| `approach_mc_lateral_speed` | `0.35` | 纯横移速度，单位 m/s |
| `approach_distance_limit` | `0.8` | 视觉接近累计路程预算，单位 m |
| `low_cpu` | `true` | 去程和返航降低自研 RGB-D 处理负载 |
| `start_web` | `true` | 启动网页识别服务 |
| `web_port` | `18880` | 网页回环端口 |

预览模式使用同一流程但不发送实体运动：

```zsh
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/home/agi/x2_official_maps/301 \
  execute:=false
```

只测试官方导航、不进入网页抓取：

```zsh
ros2 launch x2_fetch fetch_water_official.launch.py \
  scene_dir:=/home/agi/x2_official_maps/301 \
  execute:=true task_mode:=navigation_only
```

## 打开抓取网页

在本地电脑建立 SSH 转发，保持这个终端不要退出：

```zsh
ssh -N -o ServerAliveInterval=30 \
  -L 18880:127.0.0.1:18880 \
  agi@192.168.1.246
```

浏览器打开：

```text
http://127.0.0.1:18880/
```

网页操作顺序：等待相机画面 → 点击水瓶框或列表中的水瓶 → 等待停车后重新识别 → 等待抓取完成。网页扫描只用于识别和选择，不会单独恢复已经失败的任务。

## 查看状态和日志

另开机器人终端并加载环境：

```zsh
cd /home/agi/x2_grasp_ws
source scripts/official_env.zsh
ros2 topic echo /x2_fetch/status --once
```

查看当前阶段：

```zsh
ros2 topic echo /x2_fetch/status
```

重点阶段包括 `outbound`、`visual_search`、`waiting_for_selection`、`visual_align`、`grasping`、`post_grasp_retreat`、`returning` 和 `completed`。网页状态接口也可直接查看：

```zsh
curl http://127.0.0.1:18880/status
```

查看本次 launch 日志：

```zsh
latest=$(find ~/.ros/log -mindepth 1 -maxdepth 1 -type d -printf '%T@ %p\n' | sort -nr | head -1 | cut -d' ' -f2-)
sed -n '1,260p' "$latest/launch.log"
```

视觉识别回复保存在：

```text
~/.local/state/x2-grasp/vision-responses/
```

取消当前取水任务：

```zsh
ros2 service call /x2_fetch/cancel std_srvs/srv/Trigger '{}'
```

正常停止整个入口使用启动终端的 `Ctrl+C`。停止后不要重复提交抓取；先查看 `/x2_fetch/status` 和 launch 日志确认阶段。

## 构建和打包

机器人上构建两个功能包：

```zsh
cd /home/agi/x2_grasp_ws
source /opt/ros/humble/setup.zsh
source /home/agi/aimdk/install/local_setup.zsh
colcon build --packages-select x2_grasp x2_fetch --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.zsh
```

本仓库的当前源码包可以在仓库根目录生成，不包含 `.git`、构建产物、安装产物、运行日志和历史诊断大文件：

```zsh
tar --exclude=x2grasp/.git \
  --exclude=x2grasp/build \
  --exclude=x2grasp/install \
  --exclude=x2grasp/log \
  --exclude=x2grasp/diagnostics \
  --exclude=x2grasp/.pytest_cache \
  -czf /home/zlq/桌面/x2grasp-current-flow-20261026.tar.gz \
  -C /home/zlq/桌面 x2grasp
```

解包后仍需在目标机器人上加载其 ROS、AimDK 和工作区环境，再构建；压缩包不包含认证密钥、地图数据或机器人运行状态。
