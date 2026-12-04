# 本地重新标定

[文档导航](README.md) · [配置参考](CONFIGURATION.md)

换机器人、相机、夹爪或桌面后，可通过 `local_calibration` 入口创建一份独立配置，
记录本机测量值、检查参数，再由统一 launch 加载。配置保存在用户目录，不会覆盖随包安装的默认值。

这个入口负责配置创建和校验；相机外参需要来自本机已有的标定结果或另行测量。
它不自动求解相机内外参，也不连接机器人或发送运动命令。

## 1. 创建本地配置

安装依赖并重新构建本包后，加载工作区：

```bash
source install/setup.bash
ros2 run x2_grasp local_calibration init \
  "$HOME/.config/x2_grasp/calibrations/my_robot.yaml"
```

文件已存在时命令会报错，避免覆盖已有标定。每个机器人、桌面或夹爪组合可使用不同文件名。
生成文件是一份完整配置；初始数值仍是项目默认值，不能视为已经完成标定。

如果已测得 `base_link` 下所需的抓取高度，可以在创建时录入，例如：

```bash
# 0.20 仅演示命令格式，必须替换成本机测量值，单位米。
ros2 run x2_grasp local_calibration init \
  "$HOME/.config/x2_grasp/calibrations/my_table.yaml" --grasp-plane-z 0.20
```

也可在不安装 ROS 的开发机使用源码入口（需要 PyYAML）：

```bash
PYTHONPATH=src/x2_grasp python3 -m x2_grasp.local_calibration init ./my_robot.yaml
```

## 2. 确认相机和坐标标定

编辑新建 YAML 的 `x2_rgbd_localizer.ros__parameters`：

| 参数 | 本地确认方法 |
| --- | --- |
| RGB、Depth、CameraInfo 话题 | 填写本机实际话题，核对图像尺寸及 CameraInfo 是否对应当前图像 |
| `alignment_mode` | 驱动已将深度配准至 RGB 时用 `aligned`；否则使用 `software` 并填写 Depth→RGB 外参 |
| `rgb_coordinate_mode` | 原始 RGB 图像使用 `raw`；已去畸变的 RGB 图像使用 `rectified` |
| `depth_scale` | 根据驱动深度编码和单位确认；`0.0` 使用程序自动判断，不用它补偿坐标系错误 |
| `target_frame` | 抓取流程使用 `base_link`；确认相机到 `base_link` 的 TF 与当前安装一致 |

使用软件配准时，必须同时填写：

```yaml
alignment_mode: software
software_extrinsics_set: true
```

`depth_to_rgb_rotation` 为按行排列的 9 个旋转矩阵元素；
`depth_to_rgb_translation_m` 为 3 个以米为单位的平移量。
方向为从深度光学坐标系到 RGB 光学坐标系：

```text
p_rgb = R_depth_to_rgb × p_depth + t_depth_to_rgb
```

将本机已标定的数值填入原有数组。旋转矩阵应满足 `RᵀR = I`、`det(R) = +1`，
数值检查容差与定位器保持一致，为 `1e-6`。不要把其他机器人的外参复制为本机标定，
也不要用单位矩阵代替尚未获得的外参。此变换不能替代相机到 `base_link` 的 TF。

AprilTag 模式还需在 `x2_apriltag_detector.ros__parameters` 中填写本机使用的
`tag_id`、实测 `tag_size_m`，并核对该检测器的图像和 CameraInfo 话题。

选取多个位置的已知参照点，核对输出坐标与参照点在 `base_link` 中的测量值，
包括近处、远处和左右位置。记录误差和适用范围；只检查一个点不能说明整个工作区准确。
先解决坐标和配准误差，再调整抓取补偿。

## 3. 标定抓取位置与抬升

编辑 `x2_grasp_node.ros__parameters`。当前规划使用：

```text
抓取 X = 视觉目标 X + AprilTag 模式的 tag_depth - gripper_reach + grasp_x_offset
抓取 Y = 视觉目标 Y
抓取 Z = grasp_plane_z
```

`grasp_plane_z` 是 `base_link` 坐标系中的固定抓取高度，直接替换视觉目标 Z，
不是视觉高度的偏移量，也不能直接当作桌面高度。
应根据本机坐标基准、物体希望被夹持的位置和末端几何测得该高度。
改变桌面或夹持位置后重新测量，并在 dry-run 中检查末端目标。

| 参数 | 标定含义 |
| --- | --- |
| `gripper_reach` | IK 末端 frame 到抓取中心的伸出补偿；增大它会减小末端目标 X |
| `grasp_x_offset` | 抓取 X 修正；增大它会增大末端目标 X |
| `tag_depth` | AprilTag 模式的 X 方向附加补偿，Grounding 不使用 |
| `post_grasp_lift` | 抓取后的抬升量，需要验证抬升和整个持物回位路径均可规划 |
| `min_post_grasp_lift` | 最低抬升要求，不能大于 `post_grasp_lift` |

先按夹爪几何确定 `gripper_reach`，再检查是否需要 `grasp_x_offset`。
两者在公式中以差值出现，不能仅凭同一个位置误差分别确定。
不要通过降低最低抬升要求或放宽 IK 容差来代替重新标定。

目标识别描述位于 `/**.ros__parameters.target_descriptions`，
可以修改为本地目标的外观；它影响识别对象，不是几何标定。
若新增目标，同步更新配置中按下标对应的四个目标数组。

## 4. 检查配置并试规划

```bash
ros2 run x2_grasp local_calibration check \
  "$HOME/.config/x2_grasp/calibrations/my_robot.yaml"

ros2 launch x2_grasp unified_grasp.launch.py \
  config_file:="$HOME/.config/x2_grasp/calibrations/my_robot.yaml" \
  mode:=apriltag execute:=false
```

Grounding 使用相同 `config_file`，将模式改为 `grounding` 并按原有方式设置 API 密钥。
新配置不需要重新构建；更改后重新启动节点即可加载。
`mode`、`arm_side`、`ik_backend`、`command_backend`、`execute` 仍由 launch 参数控制，
其中 `execute` 默认始终为 `false`，不因文件中的值改成真实执行。

在另一个已加载环境的终端提交目标：

```bash
ros2 action send_goal /x2_grasp/grasp x2_grasp/action/Grasp \
  "{target: bottle}" --feedback
```

若修改了 `action_name`，使用对应的 Action 名称。检查目标坐标、选臂、预抓取、抬升、
高位回撤和回位规划结果。更改参数后重新运行相关目标和姿态的 dry-run。

`check` 检查配置结构、标定数字和旋转矩阵，以及已有抓取参数约束；
launch 也会在启动节点前执行这些检查。通过校验只说明配置满足检查项，
不代表相机标定准确、TF 可用、IK 可达或持物路径无碰撞。

确认本机标定和完整规划后，按[真机执行流程](USAGE.md)使用同一个 `config_file`，
显式指定 `execute:=true`。本工具不会自动启动实机验证。

## 5. 保存标定记录

在配置旁记录机器人、相机和夹爪标识，测量日期、桌面条件、坐标基准、内外参来源、
参照点误差以及已验证的目标/姿态。更换硬件或场景时创建新文件，保留旧配置便于对比。
密钥继续放在环境变量或私有密钥文件中，不写入标定配置。
