# 文档入口

| 读者任务 | 当前文档 |
|---|---|
| 接收源码、安装环境、构建和启动 | [getting-started.md](getting-started.md) |
| 外部开始、暂停、重置及目标选择 | [WebSocket操作接口](interfaces/operator.md) |
| 理解Unity/ROS/SDK责任与运行状态 | [architecture.md](architecture.md) |
| 修改连接、模型、时限、窗口和配置 | [configuration.md](configuration.md) |
| 运行测试、理解验收边界 | [validation.md](validation.md) |
| 仅用aimdk_msgs直接控制Unity模式、上肢和夹爪 | [原生控制接口](interfaces/control.md) |
| 接入比赛通信接口 | [比赛接口](interfaces/competition.md)、[导航接口](interfaces/navigation.md) |
| 查询Player预置地图、重定位与机器人TF | [地图与定位接口](interfaces/localization.md) |
| 接入Unity本地音频服务与话题 | [音频接口](interfaces/audio.md) |
| 接入头部表情标准服务与状态 | [表情屏接口](interfaces/screen.md) |
| 查看ROS目录和构建产物位置 | [ROS目录说明](../example/README.md) |
| 配置原生Zenoh传输、构建与验签分发包 | [原生Zenoh接入](zenoh-transport.md) |
| 源码交付范围 | [交付说明.md](交付说明.md) |
| 查看实时率诊断、并行化修复与四目标回归记录 | [Unity 运行性能记录](plans/unity-runtime-performance.md) |
| 查看牛奶两爪接触振荡的修复设计与验收标准 | [夹爪接触稳定方案](plans/milk-gripper-contact-stability.md) |

日常使用以这些指南和运行包README为准。验证输出写入本地 `validation/`；
接口契约与来源记录随源码保留，不依赖实验报告目录。

执行计划记录后续工作和验证进度，不替代当前启动指南。
