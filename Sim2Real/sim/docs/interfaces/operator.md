# 仿真操作接口

开始、暂停、继续、重置、目标与种子选择由 Unity 执行。本地界面和 WebSocket
使用同一个操作入口。ROS 接收 `/eldercare/competition/status`，不提供或调用这些
生命周期操作，也不向 Unity 发送递送阶段。机器人 AimDK 控制与传感器接口保持独立。

Player 默认监听 `ws://127.0.0.1:8765/operator/`。通过
`--operator-host HOST --operator-port PORT` 指定监听地址和端口。
远程访问需显式设置可访问的监听地址，并由部署环境控制访问；此接口没有用户认证。

每个请求为一个 JSON 文本消息，最大 4096 字节；支持分片文本，最多 8 个同时连接。
每个请求对应一个 JSON 响应。先查询当前回合：

```json
{"id":"inspect-1","command":"status"}
```

响应包含 `id`、`success`、`message`、`episode_id`、`state`、
`target_index`、`seed`、`pause_requested`、`delivery_completed`、`elapsed_sec`、
`obstacle_layout_valid`、`obstacle_layout_attempts` 和 `tabletop_distractors_enabled`。
选中目标时还包含 `target_position_unity`（Unity 世界坐标的 x、y、z），
存在可移动家具时还包含 `obstacle_positions_unity`（按家具 `obstacleId` 映射当前 `[x, y, z, yaw_deg]`），
开启桌面干扰物时还包含 `distractor_positions_unity`（按干扰物 ID 映射 `[x, y, z, yaw_deg]`），
可用于在开跑前核对种子对应的实际摆放与全图可达性预检结果。
所有修改请求必须携带当前 `episode_id`，
旧回合命令会被拒绝。请求按 Unity 主线程顺序执行。

```json
{"id":"start-1","command":"start","episode_id":1,"target_index":0,"seed":42}
{"id":"pause-1","command":"pause","episode_id":1}
{"id":"resume-1","command":"resume","episode_id":1}
{"id":"reset-1","command":"reset","episode_id":1,"seed":42}
```

| 命令 | 附加参数 | 条件与行为 |
| --- | --- | --- |
| `status` | 无 | 查询状态，不要求回合号 |
| `start` | `target_index`，可选 `seed`（省略时保留当前种子） | Ready 且站姿稳定，选择目标并进入 Running |
| `reset` | 可选 `seed`（省略时保留当前种子） | 递增回合号，清除命令并恢复站姿；重置过程中拒绝重复请求 |
| `pause` | 无 | Running 时请求暂停；动作释放控制、机器人实际停稳后由 Unity 冻结仿真 |
| `resume` | 无 | 取消尚未完成的暂停请求，或在 Paused 时继续仿真 |
| `select_target` | `target_index` | 仅 Ready；目标索引 0..3 |
| `set_seed` | `seed` | 仅 Ready；种子为 uint32 |
| `set_distractors` | `enabled` | 仅 Ready；布尔值，开关桌面干扰物（也支持启动参数 `--tabletop-distractors`） |
| `start_practice` | 无 | 仅 Ready；开始本地练习计时 |

目标顺序为水杯、药瓶、药盒、牛奶。无效 JSON、未知命令、非法参数、
状态不允许或回合号不匹配时返回 `success:false`。
`reset` 成功表示已接受复位；必须查询到新回合的 `ready` 后才能开始。
种子 42 保留既有标定摆放与家具基线位置；其他种子对各物品产生可复现的水平位移，
每个轴最多 4 cm 并限制在工作台可支撑范围内，同时按确定性哈希重排可行走区的可移动家具
（`chair_0`、`trashcan_0`、`trashcan_1`、`laundry_basket_0`），并在静态骨架栅格上以
0.45 m 保守膨胀半径完成全图 BFS 可达性预检（最多 64 次重采样，全部失败时回退基线并将
`obstacle_layout_valid` 置为 `false`）。外部命令改变种子后，本地面板会同步显示当前种子；
在本地面板 `Ready` 状态下修改种子并回车也会立即触发 `set_seed` 预览布局。

ROS 递送协调器通过新鲜、同一会话和回合的 Unity 状态启动算法，每个回合只执行一次。
算法结果保存在 ROS 的结果文件中，不反向控制 Unity 的暂停、重置或界面。
Unity 右侧原任务阶段区域显示头部 RGB 和深度画面，计时、评分和仿真状态继续显示。

Unity独立确认目标已释放并稳定支撑、夹爪已分离、执行器释放控制且机器人停稳后，
发布`state:"stopped"`和`delivery_completed:true`，冻结本轮计时及物理，
界面显示“递送完成”。结束后需要`reset`建立新回合，`resume`不会重启已完成回合。
该本地物理判定不替代ROS对导航、抓取、撤手和释放反馈的完整检查。
