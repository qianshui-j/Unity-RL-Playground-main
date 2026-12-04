# AimDK接口契约来源

`sdk-contract.json`保存固定SDK归档的SHA256、递归消息/服务字段与常量，
以及2026-10-12采集的屏幕、音频和末端执行器网页来源。
同目录的三份HTML为这些网页的原始响应，按契约中的SHA256核对。

该目录是源码核验输入，不记录某次本地实现的通过状态。
在仓库根运行 `unity/Tools/Zenoh/tests/interface_definition_probe.py`
可对照SDK字段检查ROS定义与Unity绑定。
