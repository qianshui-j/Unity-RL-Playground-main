# X2仿真抓取实验记录：水杯正式100轮

整理日期：2026-12-10；水杯实验执行日期：2026-12-09。本轮准入、排障、正式结果和审计勘误统一写在这份README中。

本次待提交内容收敛为这份README和正式100轮的result.json。原始录制、完整日志、原始runner结果副本、标定和准入材料继续在本地保留，不随本次Git提交。只调整文档和Git归档范围，没有改代码、实验配置、正式结果或质量标记，也没有启动实验。

## 本次Git保留哪些文件

- 1份README：实验经过、结果口径、失败原因、数据质量和审计勘误都在本文。
- 100份正式result.json：种子1000–1049，每个种子的baseline和OpenAI各1份，成功与失败全部保留。
- 26份仍在第一段批次，74份仍在续跑批次，路径不搬迁。每份结果都带有目标、种子、姿态、判定、数据质量、原始录制定位及相关校验信息。
- 本轮其他文件已撤出暂存区并加入本地排除规则，后续普通git add不会再把它们带入。本地文件不删除。

本次共101个待提交文件。此前已提交的历史递送归档保持原样，索引放在本文末尾；不将历史递送率与本轮抓取率混算。

[直接查看正式100轮明细](#正式100轮明细)

## 1. 先看结论

仅水杯完成了正式执行：种子1000–1049，每个种子baseline和OpenAI各执行一次，共50对、100次。药瓶、药盒和牛奶仍暂缓，原四目标计划没有完成。

水杯结果需要分开看：

| 问题 | baseline | OpenAI | 应如何理解 |
|---|---:|---:|---|
| 按原要求，夹住正确杯子并在至少5厘米高度连续保持1秒，且反馈和裁判条件满足了吗？ | 2/50（4%） | 46/50（92%） | 严格物理成功证据 |
| 再保留原来的数据质量失败判定，最终有多少成功？ | 2/50（4%） | 41/50（82%） | 原保留判定；没有改标 |
| 不要求举到5厘米，只看正确抓取、连续持有及无已记录违规碰撞呢？ | 28/50（56%） | 46/50（92%） | 事后补充指标，不替代前两行 |
| 有多少轮通过原数据质量门槛？ | 48/50 | 45/50 | 与抓取结果分开统计；双方都合格的有43对 |

baseline并非只夹住过两次。有28轮确认抓到并持有目标杯，其中26轮没有满足原来的高度和连续时间要求。两组动作也不同：baseline机械臂末端名义上抬5厘米，规划受限时可接受4厘米；OpenAI工具名义上抬8厘米。末端动作距离不等于杯子的实际抬升高度，仍须读取物理反馈。

**这批数据能比较两套完整抓取方案，不能把成功率差全部归因于模型看图能力。** 两组起点和布局配对，但视觉处理、三维定位、动作轨迹、重试及停止时机并不相同。

本批baseline实际使用本地Grounding DINO tiny，按最高置信度选框。独立审计初稿把仓库中的豆包备用实现当成本批后端，这项判断已撤回。另一项勘误是：历史最高高度不能代替当前高度，1039 baseline就是一个明确例子。

下文包含汇总、计算口径和逐轮明细。原summary、results索引和单独分析报告不再随本次提交，避免同一结果分散在多份文件。

## 2. 本报告的证据范围

为避免把“别人报告已检查”写成“这次又检查了一遍”，以下分开说明。

| 证据层次 | 覆盖范围 | 可以支持什么 |
|---|---|---|
| 实验时保存的核验清单 | 各批次原始流、文件哈希、源码和Player、准入与终止结果 | 这些检查点当时记录的结果 |
| 独立审计者提交的覆盖说明 | 449个原始流条目，分为409个CDR流和40个SQLite流；另报告重算4922个不可变输入 | 下文涉及这次全量审计的结论归于该说明；本次归档没有重复全部检查 |
| 归档前的复核 | 100行附表的原判定、严格物理证据字段、质量标记及流哈希前缀；100份原始runner副本；统计计算；全部50条baseline识别结果；OpenAI取帧戳及关键失败证据 | 支持主要数字和两项勘误，不扩大为新的全量流校验 |

100份原始runner结果快照继续在本地保存，不随本次Git提交；此前与仓外 `result.run_once.json` 的SHA256核对一致。Git保留的是完成分析和质量复核后的 `result.json`，其中保存原始runner结果的SHA256。两者不是应逐字节相同的副本。1012、1035、1039、1047 OpenAI在全窗口采样复核后由运行器当时的成功变为质量失败；原始输出没有覆盖。

独立审计者报告，对正式100个流做了CRC、哈希、物理判定所需消息解码、媒体质量及模型决策检查；对非正式流只做结构、CRC、哈希或数据库可读性检查，没有逐条解码全部消息。40个SQLite流中，38个有独立历史哈希锚点；`storage_admission_e_01`、`storage_admission_e_02` 缺少这种锚点，只能确认其当前可读、大小和计数与记录相符。

以下事项仍不能宣称完成：

- 没有逐帧目视检查全部图像，不能排除所有黑帧、错帧或画面冻结。
- 本次归档没有重读全部449个流，也没有再次重哈希4922个输入。
- 已删除的WSL副本无法重新读取，迁移前后的比较依赖当时保存的清单。
- 早期Depth分层结论引用已有探针、抓包及核验记录，没有在本次重新分析全部原始网络字节。
- 文件可读、CRC或哈希一致，均不等于媒体无缺帧，也不等于实验解释必然正确。

## 3. 这一轮实验是怎样推进的

最初计划四目标100对，后来因准入问题缩小为水杯和药瓶，再缩小为仅水杯50对。非正式测试、场景重置和启动失败不计入正式成功率。

| 阶段 | 做了什么 | 当时结论与证据 |
|---|---|---|
| 首次四目标准入 | 21次标定、24次重放、27次水杯冒烟，共72个非正式样本 | 抓取负载下RGB-D录制缺配，未冻结，正式0对；阶段说明已合并至本文 |
| WSL数据迁移与Depth诊断 | 481个文件迁移；3轮有效无动作采集，另保留启动失败记录 | 校验后删除本批WSL副本；定位两帧源端Zenoh丢弃；阶段说明已合并至本文 |
| 双后端与跨目标负载准入 | 5次标定、83次重放、36次策略，共124个非正式回合 | 水杯6轮负载通过，药盒主线程降速阻塞；阶段说明已合并至本文 |
| 牛奶和运行器续测 | 23次重放、2次负载、取消与异常恢复等，共31个非正式回合 | 牛奶第二轮负载未过采样门槛；阶段说明已合并至本文 |
| 取消分类修复及牛奶诊断 | 22个非正式回合，14项分类单测，最终8/8分项验收 | 仓外运行器取消分类通过；四组参数仍未解决牛奶负载采样问题；阶段说明已合并至本文 |
| 水杯和药瓶准入 | 15次重放、7次负载 | 水杯通过，药瓶首轮负载名义缺帧估算12.77%超限；阶段说明已合并至本文 |
| 水杯早期启动失败 | 监督检查早于检测器完全就绪 | 0次策略，保留一个传感器流；启动记录（完整材料留在本地） |
| 水杯第一段正式执行 | 8个新非正式actor、50个无策略场景检查、26次正式策略 | 1012 OpenAI数据质量超限后停止；阶段说明已合并至本文 |
| 水杯续跑 | 新增74次正式策略，另保留一个策略前启动失败流 | 与旧26次合计100次，完成水杯50对；阶段说明已合并至本文 |

水杯正式执行跨两个Player/ROS运行阶段，分别包含26次和74次策略。停止规则在观察到质量问题后经用户授权修订，相关记录见续跑修订（完整材料留在本地）和质量处理修订（完整材料留在本地）。不能把它描述成规则从未变化的一次连续运行。

## 4. 三种抓取统计分别在说什么

### 4.1 原严格物理条件

在同一运行会话和同一回合内，至少连续1.0物理秒同时满足：

- Unity运行正常，没有暂停、释放、故障或裁判违规。
- 目标水杯已被持有，当前抬升高度至少0.05米，并满足原 `target_lifted` 字段条件。
- 右爪 `holding=true`、`fault=false`。
- 时钟、关节、夹爪和裁判反馈新鲜完整。

连续时间按唯一servo物理采样计算。锁存的“曾抬起”、历史最高高度、SDK返回成功和递送稳定时间，都不能替代当前条件。

### 4.2 原保留判定与数据质量

有物理成功证据的回合，也可能因为录制质量不合格而保留失败。1012 OpenAI就是这种情况。原质量标签没有删除或改成合格。

因此，“执行了50次”“50次数据都合格”和“50次抓取都成功”是三个不同问题。本批只完成每后端50次执行，没有完成每后端50个数据质量合格回合。

### 4.3 事后补充：夹住正确杯子并持续持有

该指标取消5厘米要求，统一检查正确水杯至少连续持有1秒、右爪无故障、策略结束时仍持有，以及无已记录违规碰撞。它只说明观测窗口内的抓取持有，不证明长期搬运稳定，也不证明未被监控部位绝对无接触。

baseline为28/50，OpenAI为46/50，差36个百分点。补充成功中，baseline的1029、1032仍为数据不合格；OpenAI的1012、1035、1039、1044、1047仍为数据不合格。

### 4.4 配对统计

表内四格依次为“双方成功／仅baseline成功／仅OpenAI成功／双方失败”。

| 口径 | baseline | OpenAI | 四格 | OpenAI−baseline | 精确双侧McNemar p |
|---|---:|---:|---|---:|---:|
| 原严格物理证据，50对 | 2/50（4%） | 46/50（92%） | 2／0／44／4 | +88个百分点 | 1.1368683772e-13 |
| 原保留判定，50对 | 2/50（4%） | 41/50（82%） | 2／0／39／9 | +78个百分点 | 3.6379788071e-12 |
| 双方数据质量合格的43对 | 2/43（4.65%） | 39/43（90.70%） | 2／0／37／4 | +86.0465个百分点 | 1.4551915228e-11 |
| 事后补充持有指标，50对 | 28/50（56%） | 46/50（92%） | 26／2／20／2 | +36个百分点 | 0.0001211166382 |

McNemar检验比较同一种子下两组结果的不一致情况。这里的p值描述本批配对结果，不能消除动作差异、停止规则修订或事后选定指标带来的解释限制。43对质量合格子集中OpenAI为39次成功：原41次保留成功中，1029、1032两对因baseline质量不合格而被排除。

## 5. baseline为什么是2次严格成功、28次持有成功

| 主要情况 | 数量 | 证据与解释 |
|---|---:|---|
| 满足原严格物理条件 | 2 | 种子1000、1033 |
| SDK完成且持有水杯，但未满足严格高度和连续条件 | 26 | 不能把它们说成完全没有抓到杯子，也不能改算原正式成功 |
| 工作空间拒绝 | 10 | 检测定位后的抓取点越界，例如过远或过于接近身体中线 |
| IK路径失败 | 4 | 机械臂接近过程的逆运动学求解失败 |
| 右爪碰到蓝罐 | 8 | Player日志明确出现 `distractor_cup_can` |
| 合计 | 50 | 质量标签另行叠加，不作为另一项互斥物理原因 |

10轮工作空间拒绝为1003、1004、1009、1013、1016、1018、1028、1034、1040、1044；4轮IK路径失败为1020、1025、1030、1041；8轮碰蓝罐为1001、1005、1019、1024、1036、1038、1043、1049。

26轮SDK持杯但严格失败，需要把“当时高度”和“曾经最高”分开：

- 5轮的当前最高记录和锁存最大高度字段都低于5厘米：1011、1012、1023、1029、1046。
- 20轮至少有一条当前高度记录达到5厘米，但没有连续1秒满足全部严格条件。
- 1039 baseline是另一种情况：锁存最大高度字段为0.050米，策略窗口171条原始当前高度记录最高仅0.049米，没有观测到当前高度达到5厘米。

换一个角度按锁存最大高度统计，确实是21轮字段不低于0.05米，但其中包含1039，**不能写成21轮都观测到当前高度达到5厘米**。这些字段发布时只有三位小数，本报告不推断没有发布的更高精度值。

原接触流没有对方碰撞体身份，因此旧结果中的8个接触身份仍为 `unknown`；第一段Player日志（完整材料留在本地）和续跑Player日志（完整材料留在本地）补充了蓝罐身份。补充解释不改写旧字段。

## 6. OpenAI的四轮物理失败

| 种子 | 发生了什么 | 不应怎样误解 |
|---:|---|---|
| 1004 | 首次闭爪后出现 `target_tipped` 目标倾倒扣分；后续再次观察和尝试定位，局部调整约0.089660米后超限，最终未持有 | 不应只用最后一条“局调超限”掩盖前面的目标倾倒 |
| 1016 | 3次定位抓取调用、3次闭爪、4次观察，10个工具回合后仍未建立有效持有 | 不是没有重试，也没有证据归因为API故障 |
| 1031 | 出现目标倾倒扣分，随后目标掉落、Unity进入失败；最终高度−0.166米，倾角148.8°，命令流随后取消 | “command stream canceled”是后续表现，不是完整原因 |
| 1048 | 第一次抓取定位后触发局部调整，约0.091756米超限，闭爪前结束 | 实际闭爪尝试为0，不能说成抓住后滑脱 |

1004和1031存在目标倾倒违规，1016没有形成有效持有，1048没有开始物理闭爪。因此取消5厘米要求后，这四轮仍未转为补充成功。

| 尝试与恢复统计 | baseline | OpenAI |
|---|---:|---:|
| 策略执行 | 50 | 50 |
| 首次物理尝试达到严格成功 | 2 | 46 |
| 物理尝试／物理重试 | 36／0 | 51／2 |
| 感知调用／感知重试 | 50／0 | 55／5 |
| 策略重试 | 0 | 4 |
| 实际局部调整次数／总距离 | 0／0米 | 2／0.181416米 |

OpenAI的2次物理重试均来自1016。46轮成功均在第一次物理尝试达到严格条件；只有1008成功轮有落爪前策略重试，两次实际局部调整都发生在失败轮。所以额外恢复预算是两组差异，但不能说46轮成功主要靠多次闭爪或移动重试。

1044的原字段 `first_physical_success=false` 与“只有一次物理尝试且有严格成功窗口”不一致，受原质量失败处理影响。保留原字段并作说明；物理首次成功统计采用独立物理证据。

两组策略耗时均值约13.005秒和20.660秒。停止时机不同：baseline后端返回但未满足严格条件时还会继续等一段时间；OpenAI成功时严格窗口通常已经形成。因此记录或持有片段更长，不能直接解释为长期稳定性更好。

## 7. 起始条件是否公平

### 7.1 环境和起点确实做了配对

50对使用相同的请求姿态和容差，杯子及家具、干扰物布局在同对内一致。干扰物数量随种子为3–6个，两组每对一致。没有使用备用种子或重跑已经启动的策略。

实测两组起点平面位置差最大约0.074毫米；14关节对应角度差约0.0004弧度，约0.02°。共同初始关节姿态误差约0.0044弧度以内，低于0.01弧度容差。最大重置位置误差约10.604毫米，处于12.5975毫米冻结容差内。执行顺序按计划交替，两种先后顺序各25对。

水杯起点来自真实导航并接近桌边后的 `calibration_9101_cup_01`，不是直接使用导航目标GOALS。请求姿态为 `[0.6037108898624112, -1.9223327637340553, -1.5638995004031853]`，航向容差0.01弧度。两组均使用站姿、开启干扰物，正式阶段不做去程、再次接近桌边、返程或放置。

共同几何检查使用真值和固定IK包络，只属于评估与准入。它证明杯子所在位置有共同可达空间，**不保证感知误选后的抓取点或实际整条路径仍可达**。因此后续工作空间或IK失败不能倒算成策略前无效场景。

### 7.2 两套抓取实现并不相同

| 方面 | baseline | OpenAI |
|---|---|---|
| 视觉识别 | 本批启动 `local_vision`，本地Grounding DINO tiny | 固定 `gpt-4o-2024-08-06`，看图并调用工具 |
| 模型输入处理 | RGB编码JPEG后，检测器配置短边256、长边上限455 | 640×360 RGB加坐标网格及历史失败标记，JPEG质量88 |
| 选框或选点 | 最高检测置信度，不是最大面积框 | 模型选像素和可选框，再由工具处理深度局部簇及质心 |
| 目标描述 | “a transparent drinking cup.” | 明确说明透明杯，并排除蓝罐、橙色药瓶 |
| RGB与Depth | 近似同步，容差0.04秒，保留8个对齐帧 | 独立读取各路最新缓存，没有强制同戳 |
| 三维变换TF | 查询定位图像时刻 | 查询最新TF |
| 末端名义抬升 | 5厘米，规划受限时可接受4厘米 | 8厘米 |
| 后撤和收臂 | SDK固定动作阶段 | 工具分4段抬升、后撤并恢复初始姿态 |
| 重试和局部调整 | 没有额外桌边重规划 | 保留观察重试及有界局部调整 |
| 总抓取上限 | 外层120秒，内部还有自身预算 | 外层120秒，另有75秒和10轮工具预算 |

本批baseline模型为 `IDEA-Research/grounding-dino-tiny`，revision为 `a2bb814dd30d776dcf7e30523b00659f4f141c71`，检测配置SHA256为 `e92e5ed9bec1b9dcf87409e925c063db6dbfa7451173d4495232781baa732ee5`。默认置信度阈值0.45，水杯覆盖阈值0.4；全部50条原始识别结果均为 `highest_confidence_local_test`。

依据：第一段检测器记录（完整材料留在本地）、续跑检测器记录（完整材料留在本地）、[选框实现](../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/perception/local_vision.py)、[检测器预处理](../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/perception/detector.py)、[固定模型配置](../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/config/perception/offline_grounding.json)、[baseline抬升配置](../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/config/grasp/baseline.yaml)、[OpenAI工具](../Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/eldercare_delivery/workflow/llm_grasp_tools.py)。

仓库中虽有豆包备用实现，但它没有作为本批运行后端的证据。不能再引用那条备用路径来解释本批结果。本地模型有revision和配置哈希，不应要求它提供云端模型的响应指纹。

## 8. 录制正常，不代表每次策略取帧都同步

### 8.1 原数据质量标签保留

| 回合 | 严格物理证据 | 原质量标记 | 原因 |
|---|---|---|---|
| 1012 OpenAI | 成功 | 不合格 | 全窗口名义缺帧估算11.2903% |
| 1029 baseline | 失败 | 不合格 | 四路缺配，低于99% |
| 1032 baseline | 失败 | 不合格 | 四路缺配，低于99% |
| 1035 OpenAI | 成功 | 不合格 | 全窗口名义缺帧估算14.5161% |
| 1039 OpenAI | 成功 | 不合格 | 全窗口名义缺帧估算10.1695% |
| 1044 OpenAI | 成功 | 不合格 | 四路缺配，低于99% |
| 1047 OpenAI | 成功 | 不合格 | 全窗口名义缺帧估算10.3448% |

这里的1039 OpenAI质量问题，与前述1039 baseline高度问题是两个不同回合。

| 录制层指标 | baseline | OpenAI |
|---|---:|---:|
| 唯一RGB帧率范围 | 2.81217–3.00368 Hz | 2.56082–3.00180 Hz |
| 最大RGB源戳间隔 | 0.51158秒 | 0.65615秒 |
| 最低四路同戳率 | 98.2456% | 98.1132% |
| 最低图像时刻TF可用率 | 100% | 100% |

RGB统一640×360，原生Depth为640×400，关闭bootstrap，名义采样为3Hz，没有启用高清，也没有证据支持10Hz。

“名义缺帧”是按3Hz估算应有多少帧，再与实际唯一帧数比较。全窗口预期数使用 `round(跨度秒×3)+1`；另一种逐间隙估算累计 `round(间隔×3)-1`。没有源序号时，这些数字不是已经查明的丢包条数。1029缺一条Depth的具体层次仍未定位，不能直接归因为网络。

### 8.2 OpenAI工具实际使用的输入

55次实际观察记录中，11次RGB、Depth和两路CameraInfo并非全部同戳，其中4次RGB与Depth不同戳。最大RGB/Depth差为0.3445191秒，四路最大跨度为0.350091秒。

受影响种子为1000、1001、1003、1006、1008（两次）、1011、1013、1014、1016、1044。工具各自读取最新缓存，三维定位又查询最新TF，因此录包中“图像时刻TF可用率100%”不能证明工具真正使用了图像时刻TF。

baseline的50次定位记录中，图像戳与录得的RGB及最近Depth戳一致；但它使用近似同步，CameraInfo实际消费快照也没有完整独立记录，因此同样不能声称其四路输入每次都严格同戳。

这些新增审计发现单独说明，不悄悄改变原质量标签。对抓取结果的影响尚未定量分离。

### 8.3 模型记录和真值隔离

OpenAI共160条响应的实际模型均为 `gpt-4o-2024-08-06`；请求temperature为0。记录的指纹为 `fp_4c910a9acf`（50条）和 `fp_b7b91e2e47`（110条），未切换模型。独立审计说明检查了脱敏请求，未发现目标真值、种子、场景或裁判字段进入模型请求。

多模态API直接接收的是带网格RGB和文本、工具结果；Depth、CameraInfo及TF由抓取工具用于计算，不是各自作为独立图像直接发送。

Unity真值与裁判字段只用于评估。VLA导出代码有显式白名单，但正式目录没有实际导出清单，所以本批不能宣称已经交付并验收VLA训练数据集。

## 9. 原始证据、数据迁移和文件不变性

### 9.1 原始流清单

下表来自独立审计者对既有引用清单的归并。它描述原始流，不是物理回合数量，也不是本次新增流。

| 批次 | 流数 | 清单报告字节数 |
|---|---:|---:|
| 首次四目标准入 | 81 | 30,935,485,552 |
| Depth诊断有效采集 | 3 | 1,005,118,156 |
| 双后端负载准入 | 128 | 10,505,641,364 |
| 牛奶与运行器续测 | 32 | 1,999,640,056 |
| 取消分类与牛奶诊断 | 22 | 1,915,443,552 |
| 水杯与药瓶准入 | 22 | 1,737,473,396 |
| 水杯冻结停止阶段 | 85 | 6,785,228,448 |
| 更早一次水杯启动失败 | 1 | 127,294,068 |
| 水杯续跑新增 | 75 | 9,213,560,964 |
| 合计 | 449 | 64,224,885,556 |

其中水杯停止、早期启动失败和续跑三部分共161个流、16,126,083,480字节，是449个流的一部分，不应再加一次。原始RGB/Depth、CameraInfo、时钟、TF、14关节、上肢与HAL命令、夹爪命令和状态、servo、决策及场景信息均按批次保留。

没有 `/tf_static` 源发布者；固定机器人和相机边保存在 `/tf`。零条 `/tf_static` 不能单独证明录制损坏。

### 9.2 WSL迁移及删除授权

用户在本聊天中的明确授权摘录如下，省略了目的目录和后续排障要求：

> 逐文件校验后再删除WSL副本并回收C盘空间，只处理本批数据、保留全部原始证据。

这补充了独立审计者当时没有收到的授权原文。删除范围仅为已完成逐文件校验的本批WSL副本，不能扩展到其他目录。

迁移核验（完整材料留在本地）记录481个文件、28,310,479,345字节，源端与目标端SHA256一致后才删除该批副本；VHDX定向压缩记录缩减28,481,421,312字节。独立审计者报告再次核对了E盘副本与清单。本次归档没有再次迁移、删除、关闭WSL或压缩磁盘。

这些是对应检查点的历史数据，不代表今天任意时刻C盘的剩余容量。原副本已经删除，不能声称本次又完成了一次源、目标实时比对。

### 9.3 Player和核心文件

实验时HEAD记录为 `625ee941c1856fc28254002811dc6a588235d600`。正式阶段核验记录显示4922个不可变源码、部署和Player输入一致；仓库端和部署端SDK检查均为105个SDK文件、10个仿真资源通过。独立审计者另报告这些输入在其审计时仍一致，本次文档归档没有重新执行全量检查。

实际Player EXE SHA256为 `61e7d9c78f0c3fff027d0c3139b1e53775100776ea8dc8511921ca23cefaf0d2`，程序集SHA256为 `dda321a9633ec24ae51abfe24c350040fa1258253bf5212291df9f26f9791587`。见第一段核验（完整材料留在本地）和续跑核验（完整材料留在本地）。

早期4923项文件列表包含1个ML-Agents生成计时输出。计时输出会变化，应与4922个不可变输入分开，不能把“全部4923项目前都没变”作为结论。检查点哈希一致，也不能排除检查点之间曾变化后又恢复的情况。

## 10. 早期排障和运行器验收能说明什么

早期Depth诊断记录支持：两帧消息在Unity原生提交后进入Zenoh低优先级丢弃路径，没有进入bridge的DDS发送。这两帧可定位为源端Zenoh队列丢弃，不能靠下游DDS重传恢复；但不能把这个原因套用到每一帧缺失。

调试抓包曾增加接收开销。低日志量下256组媒体配齐只覆盖无动作窗口，不构成抓取负载验收。药盒后来表现为Unity主线程降速；牛奶部分窗口物理时钟约3Hz、墙钟只有约2.56–2.60Hz，更符合源端墙钟采样变慢，而非已经证实的网络丢包。

运行器的命令、抓取、API等待、局部导航取消有终态和新Ready回合证据；异常退出后也有取消自有动作及安全重置记录。14项分类单测和最终8/8分项验收通过，但单测不是物理回合，分项通过也不等于四目标综合准入通过。

空闲的“观察—录制—观察”对照中，录制帧率下降点估计约0.00181%和0.00071675%。结论只限空闲录制，不外推为所有抓取负载开销均已验收。

1013 OpenAI首次启动因缺少仓外锁目录，在ROS节点创建和动作发布之前退出；对应传感器流保留。随后 `startup02` 才是真实策略执行，恢复关联文件指向它。因此按100个唯一种子与后端组合计数，不按目录数重复计数。

## 11. 需要纠正和继续保留的解释

| 表述 | 本报告采用的解释 |
|---|---|
| 未归档审计初稿把baseline写成豆包API、最大面积选框 | 撤回。本批是本地Grounding DINO tiny，最高置信度选框 |
| 21轮baseline都观测到当前高度达到5厘米 | 撤回。21轮只是锁存最大高度字段达线，其中20轮有当前高度达线记录；1039例外 |
| baseline只抓到过两次杯子 | 不准确。28轮有正确持有证据，但只有2轮满足原严格物理条件 |
| 抓取成功就等于数据质量合格 | 不成立。物理结果、原保留判定、质量标记分别报告 |
| TF录制可用率100%就代表实际输入完全同步 | 不成立。实际取帧和查询时刻另有缺口 |
| 接触字段为0或unknown就证明全身绝对无碰撞 | 不成立。只在发布字段和监控覆盖范围内解释 |
| 相同起点就能把全部差距归因于模型 | 不成立。完整抓取链和动作时序也不同 |
| 水杯100次完成代表四目标计划完成 | 不成立。药瓶、药盒、牛奶仍暂缓 |
| 有VLA白名单就代表实际数据集已导出验收 | 不成立。只有实现证据，缺实际导出清单 |
| 1044首次物理成功字段为false，就没有首次成功证据 | 不成立。保留该字段并说明矛盾，物理证据单列 |

将来若要比较模型本身，应另开批次统一动作与输入同步、明确恢复预算和停止窗口，再完成对应准入。不得修改本批姿态或后端后继续混入同一结果集，也不得重写本批历史失败。

若继续排障，应分别查清1029、1032、1044缺配发生在哪层；补充实际取帧和CameraInfo快照、图像时刻TF、接触对象身份及VLA实际导出验收。这些只是后续建议，本次没有执行。

## 正式100轮明细

下表逐项链接到保留的100份正式结果。原判定、物理证据、补充指标、质量标记和哈希前缀保持不变；1039 baseline按勘误后的高度口径解释。正式JSON文件没有修改。

证据缩写：

- `R1`：run_id `20261209_154116_cup50-ready`；保留该阶段26份正式结果。
- `R2`：run_id `20261209_170425_cup50-resume_4c9e`；保留该阶段74份正式结果。
- 除 1013 OpenAI 使用 `formal_1013_cup_1013_openai_startup02` 外，trial_id 为 `formal_<seed>_cup_<seed>_<backend>`；原始流为对应 `trial_id + "_recording"`。
- 表中保留原始流SHA256前10位；完整哈希和录制标识可在对应结果JSON中追溯。完整核验清单继续在本地留存。

“原判定”保留历史成功/失败及质量失败；“严格”是原 5 cm＋连续 1 秒严格物理证据；“补充”仅是事后持有指标，不覆盖前两者。

| seed | backend | 原判定 | 严格 | 补充 | 原质量标记 | 主要失败原因 | 证据标识 |
|---:|---|---|---|---|---|---|---|
| 1000 | baseline | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1000_cup_1000_baseline/result.json)；R1·40eb75c961 |
| 1000 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1000_cup_1000_openai/result.json)；R1·be868a7d27 |
| 1001 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1541_cup50-paired/trials/formal_1001_cup_1001_baseline/result.json)；R1·fd934748b8 |
| 1001 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1001_cup_1001_openai/result.json)；R1·921b549f6a |
| 1002 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1002_cup_1002_baseline/result.json)；R1·07172ff640 |
| 1002 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1002_cup_1002_openai/result.json)；R1·b5d6d7f2de |
| 1003 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1003_cup_1003_baseline/result.json)；R1·ba33df947d |
| 1003 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1003_cup_1003_openai/result.json)；R1·a72e005d46 |
| 1004 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1004_cup_1004_baseline/result.json)；R1·1c581eeb28 |
| 1004 | openai | 失败 | 否 | 否 | 合格 | 目标倾倒；二次策略/局调0.08966m后未持有 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1004_cup_1004_openai/result.json)；R1·de9e069360 |
| 1005 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1541_cup50-paired/trials/formal_1005_cup_1005_baseline/result.json)；R1·59c2c6606f |
| 1005 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1005_cup_1005_openai/result.json)；R1·079c5e1db7 |
| 1006 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1006_cup_1006_baseline/result.json)；R1·deaf6643f2 |
| 1006 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1006_cup_1006_openai/result.json)；R1·a3e37e17cd |
| 1007 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1007_cup_1007_baseline/result.json)；R1·b7dbce18c5 |
| 1007 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1007_cup_1007_openai/result.json)；R1·ffacf0472f |
| 1008 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1008_cup_1008_baseline/result.json)；R1·ba13b654e0 |
| 1008 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1008_cup_1008_openai/result.json)；R1·5cc58e4b54 |
| 1009 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1009_cup_1009_baseline/result.json)；R1·2d60de15a7 |
| 1009 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1009_cup_1009_openai/result.json)；R1·67bb15968f |
| 1010 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1010_cup_1010_baseline/result.json)；R1·6931c7118f |
| 1010 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1010_cup_1010_openai/result.json)；R1·e80992b3fe |
| 1011 | baseline | 失败 | 否 | 是 | 合格 | 峰值<5cm；SDK持杯 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1011_cup_1011_baseline/result.json)；R1·3d786bdb99 |
| 1011 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1011_cup_1011_openai/result.json)；R1·8e3d89c5e9 |
| 1012 | baseline | 失败 | 否 | 是 | 合格 | 峰值<5cm；SDK持杯 | [结果](runs/20261209_1541_cup50-paired/trials/formal_1012_cup_1012_baseline/result.json)；R1·236d703bb3 |
| 1012 | openai | 失败（质量） | 是 | 是 | 不合格·缺帧估算 | — | [结果](runs/20261209_1541_cup50-paired/trials/formal_1012_cup_1012_openai/result.json)；R1·bf9136a963 |
| 1013 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1013_cup_1013_baseline/result.json)；R2·5672e6ae1c |
| 1013 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1013_cup_1013_openai_startup02/result.json)；R2·d2372395da·startup02 |
| 1014 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1014_cup_1014_baseline/result.json)；R2·b6cf079d2d |
| 1014 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1014_cup_1014_openai/result.json)；R2·e612887a10 |
| 1015 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1015_cup_1015_baseline/result.json)；R2·5804c6cc97 |
| 1015 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1015_cup_1015_openai/result.json)；R2·9749b8c60f |
| 1016 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1016_cup_1016_baseline/result.json)；R2·899c355da2 |
| 1016 | openai | 失败 | 否 | 否 | 合格 | 3次闭爪未持有，10 turns | [结果](runs/20261209_1704_cup50-resume/trials/formal_1016_cup_1016_openai/result.json)；R2·39e141c096 |
| 1017 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1017_cup_1017_baseline/result.json)；R2·0fb187bfdc |
| 1017 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1017_cup_1017_openai/result.json)；R2·6b725dfb43 |
| 1018 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1018_cup_1018_baseline/result.json)；R2·43826e8755 |
| 1018 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1018_cup_1018_openai/result.json)；R2·99b42171af |
| 1019 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1704_cup50-resume/trials/formal_1019_cup_1019_baseline/result.json)；R2·cdbd07f01e |
| 1019 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1019_cup_1019_openai/result.json)；R2·cc73f3c0a0 |
| 1020 | baseline | 失败 | 否 | 否 | 合格 | IK路径失败 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1020_cup_1020_baseline/result.json)；R2·fe0a29ef05 |
| 1020 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1020_cup_1020_openai/result.json)；R2·81335d8c32 |
| 1021 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1021_cup_1021_baseline/result.json)；R2·a3862c4c25 |
| 1021 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1021_cup_1021_openai/result.json)；R2·9fee06634c |
| 1022 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1022_cup_1022_baseline/result.json)；R2·8295df630c |
| 1022 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1022_cup_1022_openai/result.json)；R2·cdaec8f97b |
| 1023 | baseline | 失败 | 否 | 是 | 合格 | 峰值<5cm；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1023_cup_1023_baseline/result.json)；R2·898844967e |
| 1023 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1023_cup_1023_openai/result.json)；R2·ad9f24cbd8 |
| 1024 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1704_cup50-resume/trials/formal_1024_cup_1024_baseline/result.json)；R2·ae1400fa54 |
| 1024 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1024_cup_1024_openai/result.json)；R2·83ea55bfa1 |
| 1025 | baseline | 失败 | 否 | 否 | 合格 | IK路径失败 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1025_cup_1025_baseline/result.json)；R2·c918688cf0 |
| 1025 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1025_cup_1025_openai/result.json)；R2·455adec4db |
| 1026 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1026_cup_1026_baseline/result.json)；R2·4662ba9563 |
| 1026 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1026_cup_1026_openai/result.json)；R2·b9d2af3837 |
| 1027 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1027_cup_1027_baseline/result.json)；R2·1990c83044 |
| 1027 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1027_cup_1027_openai/result.json)；R2·d2a624f1ed |
| 1028 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1028_cup_1028_baseline/result.json)；R2·6e87e6ffb1 |
| 1028 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1028_cup_1028_openai/result.json)；R2·156f7d1d49 |
| 1029 | baseline | 失败 | 否 | 是 | 不合格·Depth缺配 | 峰值<5cm；SDK持杯；另Depth缺配 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1029_cup_1029_baseline/result.json)；R2·f3dc8beb03 |
| 1029 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1029_cup_1029_openai/result.json)；R2·c4b54023af |
| 1030 | baseline | 失败 | 否 | 否 | 合格 | IK路径失败 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1030_cup_1030_baseline/result.json)；R2·66ca379f5c |
| 1030 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1030_cup_1030_openai/result.json)；R2·92a58f469e |
| 1031 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1031_cup_1031_baseline/result.json)；R2·2ffd529633 |
| 1031 | openai | 失败 | 否 | 否 | 合格 | 目标倾倒/掉落，命令随之取消 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1031_cup_1031_openai/result.json)；R2·bd43355a68 |
| 1032 | baseline | 失败 | 否 | 是 | 不合格·Depth缺配 | ≥5cm但连续严格窗不足；SDK持杯；另Depth缺配 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1032_cup_1032_baseline/result.json)；R2·6186a482cf |
| 1032 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1032_cup_1032_openai/result.json)；R2·2be8bc7ec6 |
| 1033 | baseline | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1033_cup_1033_baseline/result.json)；R2·af0848ae35 |
| 1033 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1033_cup_1033_openai/result.json)；R2·512bcfcb30 |
| 1034 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1034_cup_1034_baseline/result.json)；R2·9c8d176c2d |
| 1034 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1034_cup_1034_openai/result.json)；R2·135eed2034 |
| 1035 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1035_cup_1035_baseline/result.json)；R2·67c316726f |
| 1035 | openai | 失败（质量） | 是 | 是 | 不合格·缺帧估算 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1035_cup_1035_openai/result.json)；R2·ee247f0d38 |
| 1036 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1704_cup50-resume/trials/formal_1036_cup_1036_baseline/result.json)；R2·2d882e740a |
| 1036 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1036_cup_1036_openai/result.json)；R2·5e5663b3f3 |
| 1037 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1037_cup_1037_baseline/result.json)；R2·8a2058cfa7 |
| 1037 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1037_cup_1037_openai/result.json)；R2·c1017714fb |
| 1038 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1704_cup50-resume/trials/formal_1038_cup_1038_baseline/result.json)；R2·9cb8065611 |
| 1038 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1038_cup_1038_openai/result.json)；R2·5d38b35a4f |
| 1039 | baseline | 失败 | 否 | 是 | 合格 | 锁存最大0.050m；171条当前高度记录最高0.049m，未达到连续严格条件；SDK仍持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1039_cup_1039_baseline/result.json)；R2·d791cefa0d |
| 1039 | openai | 失败（质量） | 是 | 是 | 不合格·缺帧估算 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1039_cup_1039_openai/result.json)；R2·cf17d25898 |
| 1040 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1040_cup_1040_baseline/result.json)；R2·fb6a0c4bb7 |
| 1040 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1040_cup_1040_openai/result.json)；R2·fff700722a |
| 1041 | baseline | 失败 | 否 | 否 | 合格 | IK路径失败 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1041_cup_1041_baseline/result.json)；R2·06bfc8ab83 |
| 1041 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1041_cup_1041_openai/result.json)；R2·f2d6a2ecaf |
| 1042 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1042_cup_1042_baseline/result.json)；R2·17cbcd7f96 |
| 1042 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1042_cup_1042_openai/result.json)；R2·901fa34d25 |
| 1043 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1704_cup50-resume/trials/formal_1043_cup_1043_baseline/result.json)；R2·9f40aae09e |
| 1043 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1043_cup_1043_openai/result.json)；R2·57fc98942e |
| 1044 | baseline | 失败 | 否 | 否 | 合格 | 工作空间拒绝 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1044_cup_1044_baseline/result.json)；R2·12037e863d |
| 1044 | openai | 失败（质量） | 是 | 是 | 不合格·Depth缺配 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1044_cup_1044_openai/result.json)；R2·824248607d |
| 1045 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1045_cup_1045_baseline/result.json)；R2·20ff6755fe |
| 1045 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1045_cup_1045_openai/result.json)；R2·ac306ff7b5 |
| 1046 | baseline | 失败 | 否 | 是 | 合格 | 峰值<5cm；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1046_cup_1046_baseline/result.json)；R2·5080c913aa |
| 1046 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1046_cup_1046_openai/result.json)；R2·f006d98cff |
| 1047 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1047_cup_1047_baseline/result.json)；R2·1b17041ad9 |
| 1047 | openai | 失败（质量） | 是 | 是 | 不合格·缺帧估算 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1047_cup_1047_openai/result.json)；R2·73e586b98f |
| 1048 | baseline | 失败 | 否 | 是 | 合格 | ≥5cm但连续严格窗不足；SDK持杯 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1048_cup_1048_baseline/result.json)；R2·babf09acbb |
| 1048 | openai | 失败 | 否 | 否 | 合格 | 闭爪前局调0.091756m超限 | [结果](runs/20261209_1704_cup50-resume/trials/formal_1048_cup_1048_openai/result.json)；R2·7c58d3fdf1 |
| 1049 | baseline | 失败 | 否 | 否 | 合格 | 右爪碰蓝罐（Player日志） | [结果](runs/20261209_1704_cup50-resume/trials/formal_1049_cup_1049_baseline/result.json)；R2·a544e07c4e |
| 1049 | openai | 成功 | 是 | 是 | 合格 | — | [结果](runs/20261209_1704_cup50-resume/trials/formal_1049_cup_1049_openai/result.json)；R2·958764eb96 |


---

## 此前已提交的递送实验索引

以下保留本轮开始前HEAD中的历史总览及其已提交链接。它们是独立历史实验，不属于这次新增的100轮结果，也不增加本次待提交文件数量；其中状态描述以当时记录为准。
本目录集中保存受 Git 追踪的**轻量化仿真测试报告与核心运行日志**，采用 **数据与分析解耦** 结构：

- `runs/`：所有测试批次按时间戳平铺（`<YYYYMMDD_HHMM_short-tag>/`），落盘后路径永久不变，便于跨里程碑交叉对照。
- `reports/`：按修复或优化里程碑沉淀的对比分析报告，引用 `runs/` 中对应批次作为证据。

> 临时工程副本、Unity `build/`、打包日志、一次性跑测/分析脚本以及 GB 级逐帧流 `events.jsonl` 不在此归档，统一存放在仓库外临时目录（规范见根目录 [AGENTS.md](../AGENTS.md)）。

---

### 历史记录：一、里程碑分析报告（`reports/`）

| 日期 | 报告 | 涉及批次 | 核心结论 |
|---|---|---|---|
| 2026-12-06 | [Unity 停步速度缓存缺陷修复前后分析](reports/20261206_stop-velocity-cache-fix.md) | 停步修复前 51 轮 vs 修复后 8 轮 | 通过率从 **62.0%（31/50；含额外 1 轮为 31/51，60.8%）** 提升至 **87.5%（7/8）**，16/16 次主停靠零回弹；剩余关注点为 10g 药瓶抓取对中容差与药盒搬运耗时 |
| 2026-12-07 | [种子摆放修复与四场景 24 轮回归](reports/20261207_seed-placement-regression.md) | 种子 42 基线 12 轮；种子 7、123 各 12 轮 | 修复种子显示与目标摆放未生效的问题；两个新增种子四场景各 3 轮，**24/24** 通过，实际摆放坐标逐轮核对 |
| 2026-12-07 | [可移动家具布局泛化与双触发动态重规划回归](reports/20261207_dynamic-obstacles-and-replanning.md) | 种子 42 去烘焙基线 4 轮；种子 7、123、2026 新布局 12 轮 | 移除 313 个静态幽灵障碍格，接入全图 0.45 m 膨胀 BFS 布局预检与 ROS 双触发异步重规划；合计 **15/16（93.75%）** 通过、**16/16 零碰撞到桌**，唯一失败（`seed=7, cup`）定位为离线 RGB Grounding 误框 `medicinebottle` |
| 2026-12-07 | [阶段一前置验收：上肢 14 关节遥操作与桌面干扰物场景改造](reports/20261207_phase1-teleop-and-tabletop-distractors.md) | `upper_body_teleop` 物理抓杯 1 轮；有桌面干扰物 `seed=42/123` 连续 8 轮 | 新增 `upper_body_teleop`（14 关节 + 笛卡尔 IK + 夹爪），实测零碰撞夹起水杯抬升 `12.6 cm`；新增可切换桌面干扰物（`--tabletop-distractors` / `set_distractors`），有干扰物 baseline 8 轮 **7/8（87.5%）**，其中 `seed=42, cup` 受同桌蓝罐干扰误框，确立后续 VLA/大模型对照线 |
| 2026-12-08 | [阶段二验收：任务二 OpenAI `gpt-4o` 多模态工具调用抓取闭环](reports/20261208_phase2-openai-tool-calling-grasp.md) | `gpt-4o` 单桌快测 4/4；自动化无干扰 4 轮 + 有干扰 8 轮；手动 `seed=87` 有干扰 4 轮 | 封装 `look`/`grasp`/`gripper` 三工具接入 OpenAI `gpt-4o` 实现零训练抓取闭环（零调用 Grounding DINO、零改动 `x2_grasp` 与 Unity 裁判）；自动化 12 轮 **11/12（91.67%）**（无干扰 **4/4**、有干扰 **7/8**，双档达标）；手动新种子 `seed=87` 有干扰 **3/4**（`cup`/`medicinebox`/`milk` 均 3 轮一次通过），针对 `medicinebottle` 远端极限区 IK 失败已补齐对称有界小步前移（≤7 cm）与远端报错引导 |
| 2026-12-08 | [OpenAI 有界前移与远端引导 16 轮实测](reports/20261208_openai-forward-adjust-16rounds.md) | `seed=87` 8 轮；新种子 `801`、`6965` 各 4 轮，全部开启桌面干扰物 | **11/16（68.75%）**、16/16 零导航碰撞，`seed=87` 药瓶 **2/2**；成功前移 `moved_forward=True` 为 **0 次**，第 15 轮 4 cm 前移请求实际位移 9.04 cm 后触发导航运动上限，新增机制尚未完成端到端验收 |
| 2026-12-08 | [OpenAI 递送加固候选：24 轮结果、停靠边界与回滚经验](reports/20261208_openai-hardening-lessons.md) | 九批预验证 24 个自然回合，另 2 轮中断；正式三种子 24 轮；另 2 批零场景启动失败 | 正式 **18/24（75%）**，药瓶 **2/6**；预验证 **11/24**。21 个载物末段停点合同通过，但 6 次预测残差超出配置范围。候选未达保留要求，已回滚到开始前 `b53b9fe` 并重建核验，保留首次里程碑 Unity 停步缓存修复与全部实验记录 |
| 2026-12-08 | [Santa 托盘药瓶落点内移 A/B](reports/20261208_medicinebottle-tray-x-ab.md) | 药瓶 A/B 12 轮，候选四物品回归 4 轮 | 放置 X 从 0.700 m 调到 0.735 m。首次开爪的瓶底净余量由 −1.14 至 −0.41 cm 变为 2.16 至 4.29 cm，候选 4/4 可测样本达标。完整递送对照 5/6、候选 3/6，四物品回归 4/4 |
| 2026-12-08 | [手动 `seed=42` 四轮复盘：旧版 Player 回弹、左下停靠与边缘落点](reports/20261208_manual-seed42-docking-and-edge-placement.md) | 手动 `seed=42` 4 轮 + 历史 11 批跨里程碑对照 | 实测 **3/4**（牛奶通过、药瓶返程失败）；定位 8/8 主停靠步态反弹峰值 **19.2–40.0**，系误启动 12/04 修复前旧 Player 所致；证实左下停靠早在 `868068d` 即存在且与重规划无关，水杯/药盒贴边主因为 OpenAI 抓持更深（+3.0–3.6 cm）叠加 `tool_map_x=0.700 m` 未同步内移 |

---

### 历史记录：二、全部测试批次时间线（`runs/`，共 38 批次 / 233 个自然回合，另有 1 轮人工中断、1 轮软件中断；其中 2 批启动失败为 0 回合）

| 时间 | 批次目录 | 里程碑 / 阶段标签 | 通过率 | 测试物品分布 | 批次说明与日志 |
|---|---|---|---:|---|---|
| 12/04 20:06 | [20261204_2006_delivery](runs/20261204_2006_delivery/) | `baseline` | 1/1 | cup×1 | 首次端到端跑通验证；含 `delivery-1.log`、`services-1.log`、`Player-1.log` |
| 12/04 20:40 | [20261204_2040_delivery-hd](runs/20261204_2040_delivery-hd/) | `baseline` | 0/4 | medicinebottle×2, medicinebox×1, milk×1 | 1280×720 高清相机流复测（3 轮起步心跳超时 + 1 轮返程停步回弹）；含 `delivery-2.log`、`Player-2.log` |
| 12/04 20:55 | [20261204_2055_delivery-sd](runs/20261204_2055_delivery-sd/) | `baseline` | 2/3 | medicinebottle×1, medicinebox×2 | 切换 640×360 默认分辨率后复测（1 轮药盒 300s 超时）；含 `delivery-3.log`、`Player-3.log` |
| 12/04 21:46 | [20261204_2146_delivery](runs/20261204_2146_delivery/) | `baseline` | 3/4 | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 四物品连续回归；含 `Player-20261204-214607.log` |
| 12/05 18:51 | [20261205_1851_delivery](runs/20261205_1851_delivery/) | `baseline` | 1/2 | cup×1, milk×1 | 含唯一一次牛奶返程抬升夹爪擦碰托盘记录；含 `Player-20261205-185110.log` |
| 12/05 19:56 | [20261205_1956_milk-phase-diagnostic](runs/20261205_1956_milk-phase-diagnostic/) | `baseline` | 0/3 | milk×3 | 牛奶阶段定位诊断（3 轮去程停步回弹）；含 `coordinator.log`（对应 Player 日志见下一批次 `Player-20261205-194233.log`） |
| 12/05 20:06 | [20261205_2006_milk-raise-fix](runs/20261205_2006_milk-raise-fix/) | `milk-raise-trial` | 6/13 | milk×13 | 牛奶临时慢速抬升轨迹试验（12/05 20:06 ~ 12/06 09:24）；含 `summary.json`、`coordinator.log`、`Player-20261205-194233.log`、`Player-20261206-091036.log` |
| 12/05 22:09 | [20261205_2209_delivery](runs/20261205_2209_delivery/) | `milk-raise-trial` | 2/2 | milk×1, medicinebox×1 | 晚间复测；含 `Player-20261205-220902.log` |
| 12/06 09:58 | [20261206_0958_delivery](runs/20261206_0958_delivery/) | `milk-raise-trial` | 3/3 | milk×2, cup×1 | 早间复测；含跨批次连续运行日志 `Player-20261206-095841.log`（覆盖 09:58 ~ 13:21） |
| 12/06 11:13 | [20261206_1113_delivery](runs/20261206_1113_delivery/) | `milk-raise-trial` | 11/13 | milk×4, cup×3, medicinebottle×3, medicinebox×3 | 多轮四物品回归（1 轮药盒 5.0° 禁抓 + 1 轮水杯返程停步回弹）；含 `delivery-rerun-20261206-112743.log` |
| 12/06 12:12 | [20261206_1212_delivery-milk-rollback](runs/20261206_1212_delivery-milk-rollback/) | `milk-rollback` | 2/2 | milk×2 | 回滚牛奶原抬升轨迹后验证；含 `delivery_milk_rollback_20261206_121229.log` 及回滚日志 |
| 12/06 14:44 | [20261206_1444_delivery-extra](runs/20261206_1444_delivery-extra/) | `milk-rollback` | 0/1 | milk×1 | 修复构建前旧版 Player 额外 1 轮（返程停步回弹失败）；含 `Player-20261206-144437.log` |
| 12/06 15:13 | [20261206_1513_stop-fix-8rounds](runs/20261206_1513_stop-fix-8rounds/) | `stop-velocity-fix` | **7/8** | cup×2, medicinebottle×2, medicinebox×2, milk×2 | 修复 Unity 停步速度缓存缺陷后 8 轮回归；含 `results.json`、`gait-report.json`、`baseline-gait.json`、`progress.jsonl`、8 回合明细与 `stack-1/` 日志 |
| 12/07 09:00–09:38 | [20261207_0846_four-scenes-12](runs/20261207_0846_four-scenes-12/) | `seed42-12rounds` | **12/12** | milk×3, medicinebottle×3, medicinebox×3, cup×3 | 当前源码构建 Player，四物品各 3 轮全部通过；整轮平均 186.7 秒，药盒最慢 270.5 秒；含 `summary.json`、12 回合明细与 `stack-1/` 日志 |
| 12/07 10:06–11:20 | [20261207_0956_seed-placement-24](runs/20261207_0956_seed-placement-24/) | `seed-placement-fix` | **24/24** | milk×6, medicinebottle×6, medicinebox×6, cup×6 | 种子 7、123 各 12 轮，各场景 3 轮；实际摆放逐轮核对，平均 184.2 秒；含 `summary.json`、24 回合明细及拆分的 `player.log` |
| 12/07 15:03–15:18 | [20261207_1502_phase2-replan-seed42](runs/20261207_1502_phase2-replan-seed42/) | `dynamic-obstacle-replan` | **4/4** | milk×1, medicinebottle×1, medicinebox×1, cup×1 | 纯骨架静态图 v2 + ROS 双触发重规划下种子 42 原位基线；0 碰撞，平均 191.3 秒，共 17 次切路径（含 1 次 `ClearEntireCostmap` 自愈） |
| 12/07 15:19–15:59 | [20261207_1519_phase2-replan-seeds-7-123-2026](runs/20261207_1519_phase2-replan-seeds-7-123-2026/) | `dynamic-obstacle-replan` | **11/12** | milk×3, medicinebottle×3, medicinebox×3, cup×3 | 种子 7、123、2026 新家具布局回归（均 1 次通过 0.45 m BFS 预检）；12/12 零碰撞到桌，通过轮均 180.8 秒；`seed=7, cup` 因离线 Grounding 误框邻近药瓶被 SDK 拒抓 |
| 12/07 17:10–17:27 | [20261207_1710_manual-seeds-34-89](runs/20261207_1710_manual-seeds-34-89/) | `dynamic-obstacle-replan` | **2/3** | cup×1, milk×2 | 手动 3 轮验证（新种子 34、89，均 1 次通过 BFS 预检、0 碰撞）：`seed=34, cup`（142.3 s）与 `seed=89, milk` 复跑（163.5 s）通过；`seed=89, milk` 首轮去程桌前刹停尾段航向回摆至 -6.26°（`gait_amplitude` 保持 0，非旧版停步缓存反弹），原地有界航向修正漂移 12.5 cm 超出 12 cm 预算；含 `summary.json`、`results.json`、3 回合 `result.json`、`player_ready`、`player.log`、`delivery.log` |
| 12/07 21:55–22:52 | [20261207_2155_phase1-teleop-distractors](runs/20261207_2155_phase1-teleop-distractors/) | `phase1-teleop-distractors` | **7/8** (+teleop 1/1) | milk×2, medicinebottle×2, medicinebox×2, cup×2 (+teleop cup×1) | 阶段一共同前置验收：`upper_body_teleop` 物理抓起水杯并抬升 12.6 cm（0 碰撞）；`--tabletop-distractors` 连续 8 轮（`seed=42` 3/4、`seed=123` 4/4），均耗时 184.6 s，8/8 零导航碰撞，`seed=42, cup` 受新增同桌蓝罐干扰致离线 Grounding 误框；含 `summary.json`、`results.json`、`teleop-grasp-result.json`、`distractor-ws-probe.json`、8 回合明细及核心日志 |
| 12/08 01:25–02:05 | [20261208_0125_phase2-openai-delivery](runs/20261208_0125_phase2-openai-delivery/) | `phase2-openai-gpt4o` | **11/12** | milk×3, medicinebottle×3, medicinebox×3, cup×3 | 阶段二任务二（OpenAI `gpt-4o` `look`/`grasp`/`gripper` 工具闭环）连续 12 轮：无干扰 `seed=42` **4/4（100%）** + 有干扰 `seed=42` **3/4** + 有干扰 `seed=123` **4/4**，均耗时 186.0 s，12/12 零导航碰撞，11 轮全为 3 轮一次抓取通过且 `cup` 3/3 全过；`detector.log` 为 0 字节（全程未调用 Grounding DINO）；含 `summary.json`、`results.json`、12 回合明细及核心日志 |
| 12/08 09:36–09:47 | [20261208_0936_manual-openai-seed87-distractors](runs/20261208_0936_manual-openai-seed87-distractors/) | `phase2-openai-gpt4o` | **3/4** | cup×1, medicinebox×1, milk×1, medicinebottle×1 | 手动新种子 `seed=87` + 5 件桌面干扰物 OpenAI `gpt-4o` 四物品验证（1 次通过 BFS 预检、4/4 零导航碰撞）：`cup`（153.9 s）、`medicinebox`（214.9 s）、`milk`（173.2 s）均 3 轮一次抓取通过，均耗时 180.7 s；`medicinebottle` 视觉选点准确（`u=400, v=160`）但位于右臂远端极限区（`grasp_x=0.356` 钳位 `0.352 m`，最佳 IK 误差 `0.0159 m`），已据此在 `llm_grasp_tools.py` 补齐对称有界小步前移（≤7 cm）与远端报错引导；含 `summary.json`、`results.json`、4 回合 `result.json`、`player_ready` 及 `player.log` |
| 12/08 10:33–11:30 | [20261208_1028_openai-forward-adjust-16rounds](runs/20261208_1028_openai-forward-adjust-16rounds/) | `phase2-openai-forward-adjust` | **11/16** | cup×4, medicinebottle×4, medicinebox×4, milk×4 | `gpt-4o` + 桌面干扰物连续验证：`seed=87` **6/8**（药瓶 **2/2**）、新种子 `801` **3/4**、`6965` **2/4**；16/16 零导航碰撞、零夹爪环境接触，成功前移 0 次；第 15 轮 4 cm 前移请求实际位移 9.04 cm 后被导航上限终止。含 16 轮结果与四组件日志；详见[专题报告](reports/20261208_openai-forward-adjust-16rounds.md) |
| 12/08 13:40–13:50 | [20261208_1340_arrival-calibration](runs/20261208_1340_arrival-calibration/) | `arrival-diagnostic` | **0/2** | medicinebottle×1, medicinebox×1；另 cup×1 人工中断 | 修复过程诊断：药瓶支撑确认与静稳等待混用导致继续下探；药盒连续到达超时，末段仿真/墙钟比约 0.30。人工中断不计自然失败，不计正式 24 轮 |
| 12/08 13:53–14:06 | [20261208_1352_visible-calibration](runs/20261208_1352_visible-calibration/) | `arrival-calibration` | **4/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 支撑锁定修复后四物品通过，XY 模型关闭；采集空载/携物各 4 次停步，供候选模型标定。可见窗口不构成实时率稳定的证明 |
| 12/08 14:08–14:09 | [20261208_1408_arrival-model-validation](runs/20261208_1408_arrival-model-validation/) | `arrival-startup-failure` | **0 回合** | 未启动场景 | 设置 `arrival_xy_empty_model` 的 `ros2 param set` CLI 超过 25 s 超时，Player 与场景未启动；不计物理任务失败 |
| 12/08 14:10–14:11 | [20261208_1410_arrival-model-validation](runs/20261208_1410_arrival-model-validation/) | `arrival-startup-failure` | **0 回合** | 未启动场景 | 同一参数设置 CLI 再次超过 25 s 超时，Player 与场景未启动；单独保留启动证据，不计物理任务失败 |
| 12/08 14:13–14:21 | [20261208_1412_arrival-model-validation](runs/20261208_1412_arrival-model-validation/) | `arrival-candidate-v1` | **0/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 首版预测捕获区过窄，反复前后追点后超出速度适用域；4 次均确认物理停稳后失败，未作为已验收配置 |
| 12/08 14:23–14:33 | [20261208_1422_arrival-capture-v2](runs/20261208_1422_arrival-capture-v2/) | `arrival-candidate-v2` | **3/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 药瓶/药盒/水杯通过，返程径向误差 1.85–2.81 cm；牛奶位置先到而朝向仍差约 25°，触发反向保护并确认停稳后失败。后续曾试验提前航向收敛，仍未通过；本批不计正式 24 轮 |
| 12/08 14:41–14:48 | [20261208_1441_arrival-heading](runs/20261208_1441_arrival-heading/) | `arrival-heading-candidate` | **1/4** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 水杯通过；牛奶航向提前收敛但横向尚差 13 cm，药瓶返程与药盒去程速度域失败。零平移指令仍有物理漂移；后续仅空载试验侧向优先，载物恢复原接近方式。候选最终撤回 |
| 12/08 14:55–14:59 | [20261208_1454_arrival-lateral](runs/20261208_1454_arrival-lateral/) | `arrival-corridor-diagnostic` | **未完成** | milk×1 软件中断 | 侧移门禁拒绝后，候选诊断中的 NumPy 布尔值导致 JSON 序列化异常、导航服务退出；未进入抓取，其余三轮未启动。属于候选软件缺陷，单列中断；不计自然任务成败或正式 24 轮 |
| 12/08 15:02–15:04 | [20261208_1501_milk-corridor](runs/20261208_1501_milk-corridor/) | `arrival-corridor-diagnostic` | **0/1** | milk×1（seed=87） | 新鲜 map 走廊采样点 cost=254 触发拒绝，前向余量 31.34 cm 大于保留 10 cm；停止已确认，未进入抓取。该证据未证明门禁过保守或路径可安全通过；不计正式 24 轮 |
| 12/08 15:08–15:09 | [20261208_1507_milk-rectangle](runs/20261208_1507_milk-rectangle/) | `empty-arrival-prototype` | **0/1** | milk×1（seed=87） | 矩形走廊仍因新鲜 map 的 cost=254 采样点被拒，前向余量 28.95 cm 大于保留 10 cm；停止已确认，未抓取。空载候选未通过，原型已外存并从正式源码撤回；下一 pilot 关闭 empty 模型、仅验 loaded，不计正式 24 轮 |
| 12/08 15:17–15:30 | [20261208_1516_loaded-only-validation](runs/20261208_1516_loaded-only-validation/) | `loaded-only-candidate-v2` | **3/4 full；4/4 nav** | cup×1, medicinebottle×1, medicinebox×1, milk×1 | 既有去程（empty={}）+载物 XY v2；4 轮载物返程满足导航合同，径向误差 2.16–3.75 cm。药瓶支撑锁定后未静止，未开爪即失败，仍计完整递送失败；全部 owned 清理确认。本批不计正式 24 轮，导航与原 12 返程样本另附验证数据 |
| 12/08 15:32–16:41 | [20261208_1532_openai-hardening-24rounds](runs/20261208_1532_openai-hardening-24rounds/) | `openai-hardening-candidate` | **18/24** | cup×6, medicinebottle×6, medicinebox×6, milk×6 | `gpt-4o` + 桌面干扰物，87/801/6965 各 8 轮，分别 6/8、5/8、7/8；药瓶 2/6。三次静稳未开爪失败、一次返程重规划受阻、一次抓取接触故障后全开掉落（高度匹配旧回退）、一次几何受限且禁前移后耗尽尝试。候选已回滚；详见[经验教训与回滚报告](reports/20261208_openai-hardening-lessons.md) |
| 12/08 18:30–18:41 | [20261208_1828_medicinebottle-dock-2cm](runs/20261208_1828_medicinebottle-dock-2cm/) | `medicinebottle-dock-forward-2cm` | **1/3** | medicinebottle×3 | `seed=6965`、`gpt-4o`、桌面干扰开启，返程目标 X 从 0.40 m 调到 0.42 m。返程物理停稳 **2/3**，相对同种子历史停点平均前移 **2.14 cm**（历史 1 样本），1 轮在返程前失败，1 轮放置掉落。含逐轮结果和停稳对比核验 |
| 12/08 19:05–19:31 | [20261208_1903_seed42-eight-deliveries](runs/20261208_1903_seed42-eight-deliveries/) | `seed42-current-regression` | **8/8** | cup×2, medicinebottle×2, medicinebox×2, milk×2 | `seed=42`、`gpt-4o`、开启 5 件桌面干扰物，四种物品各跑两轮。milk 2/2、medicinebottle 2/2、medicinebox 2/2、cup 2/2。返程物理停稳 **8/8**，导航碰撞 0 次、夹爪环境接触 0 次。含逐轮结果、停稳位姿核验及核心日志 |
| 12/08 20:28–21:24 | [20261208_2020_bottle-tray-x-ab](runs/20261208_2020_bottle-tray-x-ab/) | `medicinebottle-tray-x-ab` | **12/16** | medicinebottle×13, milk×1, medicinebox×1, cup×1 | `seed=42/6965`、`gpt-4o`、开启桌面干扰物。对照 5/6、候选 3/6，进入放置后各为 5/5、3/4。候选首次开爪瓶底净余量 2.16–4.29 cm，四物品回归 4/4。见[对比报告](reports/20261208_medicinebottle-tray-x-ab.md) |
| 12/08 21:59–22:14 | [20261208_2159_manual-seed42-4rounds](runs/20261208_2159_manual-seed42-4rounds/) | `manual-seed42-diagnostic` | **3/4** | milk×1, medicinebottle×1, cup×1, medicinebox×1 | 手动 `seed=42`、`gpt-4o` 四物品回归（0 碰撞、0 夹爪环境接触）：`milk`（177.4 s，2.7 cm）、`cup`（167.7 s，5.6 cm）、`medicinebox`（247.2 s，6.1 cm）通过，`medicinebottle` 返程停靠时因误启动 12/04 修复前旧版 Player 触发停步步态反弹（`ga: 5.25→36.58`、机身甩偏 `-18.37°`）导致原地修正漂移超限失败；8/8 主停靠均检测到步态反弹（19.2–40.0）。含 `summary.json`、`results.json`、`gait-report.json`、`player_ready`、4 回合 `result.json` 与核心日志；详见[复盘报告](reports/20261208_manual-seed42-docking-and-edge-placement.md) |

---

### 历史记录：三、当前状态速览

- **手动 `seed=42` 4 轮复盘（[2159 批次](runs/20261208_2159_manual-seed42-4rounds/)）**：**3/4 通过**（牛奶/水杯/药盒通过，药瓶返程失败）。实证定位该批误启动了 12/04 修复前旧版 Unity Player（无桌面干扰物、8/8 主停靠出现 `19.2–40.0` 步态反弹）；跨批次对照确认左下停靠早在 `868068d` 即已存在且与动态重规划无关，而水杯/药盒贴边落点主因是 OpenAI 抓持深度比原 SDK 深 3.0–3.6 cm 且 `tool_map_x=0.700 m` 未同步内移。[复盘报告](reports/20261208_manual-seed42-docking-and-edge-placement.md)
- **药瓶落点内移实测**。候选 `0.735 m` 的 4 个首次开爪样本均达到 1.5 cm 瓶底余量。A/B 内有一次候选撤手后未确认托盘支撑的失败。四物品回归 4/4。[对比报告](reports/20261208_medicinebottle-tray-x-ab.md)
- **此前加固候选验证未达保留要求**：[1532 批次](runs/20261208_1532_openai-hardening-24rounds/)完成 24 轮，**18/24（75%）**；87、801、6965 分别 **6/8、5/8、7/8**。水杯 5/6、药瓶 2/6、药盒 5/6、牛奶 6/6。六次失败均保留，没有用补跑替换；见[经验教训与回滚报告](reports/20261208_openai-hardening-lessons.md)。
- **1532 批次的加固候选已回滚到 `b53b9fe`，WSL 原源码重建与哈希核验通过**。该批的 HTTP、Carry、XY 模型、精调核算与药瓶门禁等候选已撤下。首次里程碑的 Unity 停步速度缓存修复和之后已提交的历史功能继续保留。[回滚记录](runs/20261208_1532_openai-hardening-24rounds/rollback/verification.json) · [Unity 停步速度缓存修复](reports/20261206_stop-velocity-cache-fix.md)
- **预验证单列**：九批共有 24 个自然回合，完整任务 **11/24**，另 1 轮人工中断、1 轮候选软件中断；1408、1410 参数设置超时，场景未启动，均为 0 回合。[1516](runs/20261208_1516_loaded-only-validation/)的 **载物导航 4/4、完整任务 3/4** 说明导航合同通过不能替代任务验收。
- **正式停靠与异常路径分别评价**：[1532 物理审计](runs/20261208_1532_openai-hardening-24rounds/physics/verification.json)的 21 个载物末段停点合同全部通过，平均后偏 1.52 cm、左偏 2.05 cm、径向 2.67 cm；但 6/21 预测残差越界，最大超出配置范围 11.23 mm。79 次 HTTP 请求均正常完成，Carry 故障恢复没有自然触发，不能据此宣称异常路径已实测修复。
- **原 1028 证据继续有效**：12 个返程停稳终点全部后左，平均后偏 4.10 cm、左偏 5.92 cm；原第 5 轮是抓取成功后的反馈过期，第 6、10 轮取消的网络原因仍未确定。原第 15 轮实际平面位移约 9.04 cm，主要来自横向漂移；前移成功样本仍为 0。原 [16 轮报告](reports/20261208_openai-forward-adjust-16rounds.md)及数据保留，细化判断见本轮报告。
- **后续重新实施的重点**：所有故障退出分支的持物安全、空载与载物各自的物理运动适用域、药瓶支撑后的角运动和实际脱夹。零平移指令不保证无漂移，0.8 s 开度保持不等于开爪减速，3 s 墙钟不等于 3 s 仿真演化；安全拒绝和完整任务成功应分别验收。
