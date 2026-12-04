# 碰撞几何与版本快照

实际碰撞和夹爪机构由Unity维护。ROS递送已移除全身碰撞预测，不加载下述附加模型。
静态快照统一放在`example/ros2_ws/src/x2_grasp/urdf/simulation/`，供离线核对和导出维护，
随抓取包现有URDF安装规则分发；SDK IK继续使用原有独立URDF。
`SIMULATION_SOURCE_SHA256.json`单独核验这些资源，原始105文件SDK清单保持不变。

Unity 的显示网格和机器人碰撞网格分别维护。高精度显示资源位于
`unity/Assets/RobotModel/Geometry/X2/meshes/`；需要简化的碰撞资源位于
`unity/Assets/RobotModel/Geometry/TaskSupportMeshes/meshes/`。简化后的凸包必须
完整包住原始几何，并经 Unity 实际烘焙验证，不能接受 partial hull。

左右肩的 `*_shoulder_roll_link_0.asset` 直接依据 X2 显示网格重建，
放在上述 TaskSupportMeshes 目录。源显示顶点先按实际场景的 Visuals
变换转换到对应 MeshCollider 局部坐标，再生成保守凸包。左肩
118 顶点／232 三角面，右肩 120 顶点／236 三角面。

碰撞网格变更后，Unity导出、ROS物理顶点快照、measured collision参数和
provenance SHA256必须同步更新。二进制场景依赖使用Unity AssetDatabase核对，
不能仅凭GUID文本检索判定模型已无引用。

边界和顶点导出使用同一个 URDF 连杆坐标系。固定夹爪子连杆即使没有独立
`ArticulationBody`，仍应使用自身的命名连杆坐标系。碰撞体通过
`(link, collider_path)` 配对；路径包含层级、sibling index 和组件 index，
因此同一个连杆下的多个 `Cylinder` 不会互相覆盖。修改对象层级后需要重新导出。

## 重新生成

在仓库根目录执行。关闭该项目的 Editor，设置匹配的 `UNITY_EDITOR`。
Python 环境需要 NumPy 和 SciPy。

```bash
"$UNITY_EDITOR" -batchmode -quit -nographics -projectPath "$PWD/unity" \
  -executeMethod X2GeometryDump.ExportRobotGeometry \
  -logFile /tmp/x02-robot-bounds.log

"$UNITY_EDITOR" -batchmode -quit -nographics -projectPath "$PWD/unity" \
  -executeMethod X2PhysicalMeshExporter.Dump \
  -logFile /tmp/x02-physical-meshes.log

MODEL="$PWD/example/ros2_ws/src/x2_grasp/urdf/simulation"
python3 unity/Tools/Geometry/physical_mesh_snapshot.py \
  --raw /tmp/x2_physical_meshes.json \
  --bounds "$MODEL/unity_robot_geometry.json" \
  --output "$MODEL/physical_convex_meshes.json"

python3 unity/Tools/Geometry/update_collision_bounds.py \
  --bounds "$MODEL/unity_robot_geometry.json" \
  --urdf-directory "$MODEL"
```

Windows 上顶点导出默认写入系统临时目录中的 `x2_physical_meshes.json`，
具体路径会写入 Unity 日志；将 `--raw` 参数替换为该路径。

当前主场景名为`ElderCareSimulation.unity`，顶点导出入口为
`X2PhysicalMeshExporter.Dump`。既有快照中的`test.unity`和
`X2PhysicalMeshDump`是生成时的来源记录，文件重命名不改写这些记录或其哈希；
重新导出时才由当前工具写入新的来源名称。

快照生成器会拒绝漏项、重复路径、元数据不匹配或没有对应边界的网格。
模型更新工具只同步已存在的 measured collision 参数及版本标记，
保留关节、轴、限位、mimic 和其他 SDK 结构。新增或删除碰撞体时，
还需更新模型中对应的 collision 元素，不能只修改哈希。

`bounds_sha256` 是边界文件原始字节的 SHA256。`.gitattributes` 保留这些文件原始字节，
快照和两个 xacro 的版本标记必须来自同一次导出。旧导出文件没有
`collider_path`，需要重新生成，不能直接交给新生成器。

## 验证与安装资源

```bash
python3 -m pytest unity/Tools/Geometry/tests -q

"$UNITY_EDITOR" -batchmode -nographics -projectPath "$PWD/unity" \
  -runTests -testPlatform EditMode \
  -testFilter 'RobotCollisionMeshTests;CompetitionUiGlyphTests' \
  -testResults /tmp/x02-collision-tests.xml \
  -logFile /tmp/x02-collision-tests.log

bash example/ros2_humble.bash build \
  --packages-select x2_grasp
```

导出后先运行上述快照测试并审查差异，再显式更新`SIMULATION_SOURCE_SHA256.json`，
不要修改原始SDK的`ROBOT_SOURCE_SHA256.json`来掩盖差异。
需要分发更新后的静态记录时重建`x2_grasp`；递送运行时不消费这些记录。
Unity物理网格变更仍需重建Player，ROS静态文件不会改变正在运行的Unity物理。
