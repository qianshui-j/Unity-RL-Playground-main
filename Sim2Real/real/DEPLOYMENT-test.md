2026-10-26 抓取后直接后退再返航已部署：抓取完成并切STAND_DEFAULT后，增加post_grasp_retreat，直接以0.30m/s后退0.50m，再使用导航返回A点；后退不使用视觉/里程计终点、路径/停车距离或后退后停稳确认。工作流删除抓取后机械臂回位确认和返航后的停稳等待；保留站立模式切换、MC输入源交接/释放、取消和底层通信。默认参数post_grasp_retreat_distance=.50、post_grasp_retreat_speed=.30。Release构建成功，22项相关隔离回归通过，本地workflow/视觉53通过1跳过；直接反向速度单测确认-0.30m/s。首次calibrated_mc-release_failed测试仅有ROS teardown线程警告，原日志保留。无实体动作，重启原launch加载。报告/备份diagnostics/post-grasp-retreat-20261026/REPORT.md及机器人同名state目录。

2026-10-26 官方导航里程计0.5秒新鲜度门限已移除：该门限来自x2_fetch OfficialNavigation适配层，不是厂家PNC原始错误。删除收到里程计时年龄过滤、localization_issue本地接收年龄和消息时间戳年龄三处<=0.5s拒绝；停止样本不再附加dt<=0.5条件，仍保留map frame、有限值/四元数、时间戳递增、地图绑定、官方状态及定位协议检查。最新失败0.521s不再由该门限阻断。Release构建成功，官方导航与问候10项、官方导航单测9项通过，含0.521s回归；源码/安装模块核对一致。无实体导航或运动；重启原launch加载。报告/备份diagnostics/official-odom-age-gate-removal-20261026/REPORT.md及机器人同名state目录。

2026-10-25 横移意图与续期暂停恢复已部署：针对22:49纠偏已获MC但31秒后COMMAND_EXPIRED，纠偏规划显式传递横移意图，避免坐标变换极小dx使横移退回0.30m/s减速分支，确认MC后沿纠偏方向保持0.35m/s（受原全局速度上限）。rgbd_odom_mc过期旧指令先原子撤销并零速暂停，仅生产循环重新health/里程计计算后续发新租期；暂停仍检查取消/失权/反馈/期限/路径，释放清状态且保留generation隔离。原120ms租期、300ms厂家输入超时与预算未放宽，calibrated_mc仍过期停止；检查中再过期及零速发布失败仍结束。增加速度策略和暂停/恢复日志。Release构建、正式安装107个不同隔离测试通过（84专项+23回归），本地41项通过，9文件/4安装模块一致；首轮双故障注入时序失败修正测试后通过，原日志保留。含320ms生产停顿零速恢复后完成及暂停故障、浮点误差短横移死区回归。无实体动作或重启；重启原launch加载。现场旧日志不足以确认31秒不动的全部根因，未宣称实体抓取验收。报告/备份diagnostics/lateral-renewal-fix-20261025/REPORT.md及机器人同名state目录。

2026-10-25 分段预算提前拒绝已修复部署：最新22:36:22任务因DISTANCE_BUDGET到固定间距超过剩余预算结束，尚未抓取；重新RGB-D坐标(0.580658,0.153320,0.265432)，需继续约0.380m纠偏。删除clearance_segment整条预测路线必须装入剩余预算的要求，按原单段/剩余预算分段推进，额度用尽仍停，不重置累计路程；新增待移动/剩余预算/累计路径日志。用户要求所有门禁全部删除未照搬：保留取消/控制权/反馈/有效坐标/模式/执行许可/机械臂解算及有限运动预算等必要执行条件。用本次坐标与合成剩余额度旧安装复现同错，新安装87项隔离回归通过、本地40项通过，Release构建成功，7文件及2安装模块一致。原日志缺纠偏前剩余预算，不能归因精确位移消耗或宣称现场抓取已解决；无实体动作，重启原launch加载。报告/备份diagnostics/segment-budget-fix-20261025/REPORT.md及机器人同名state目录。

2026-10-25 运动中预测过近判停已删除部署：按用户要求删除rgbd_odom_mc运动循环内预测目标X小于grasp_target_x_min的TARGET_TOO_CLOSE分支，不新增替代门限；横移按计划进度结束，停车后沿既有新RGB-D抓取/纠偏流程。现场起点X=0.24714m，仅距0.24边界约7mm；新增左右横移合成12mm前向里程计偏移回归，旧安装复现同错，新安装通过（不宣称现场发生该12mm位移）。机器人x2_fetch Release构建、17项隔离回归通过，本地32项策略通过，5文件同步及安装模块哈希一致。初始目标处理、最终抓取规划及其他控制流程未改。无实体动作或任务重启；重启原launch加载。备份/日志见diagnostics/predicted-close-removal-20261025/REPORT.md及机器人同名state目录。

2026-10-25 持物回位规划修复已部署：先按用户要求本地提交890dacf保存修复前源码/测试/文档（diagnostics备份日志留本地），随后实施修复。回位不再只套用固定抓取方向，增加姿态过渡及可达姿态引导；原高位直线不通时，在原净空范围内选高度并可按现有standoff向外侧绕行，再后撤到准备点X、下降回准备/初始关节。持物模式从已解后撤前缀中选择能接上完整回位的方案；后续起点使用实际FK，保留原精度/净空/关节/取消等要求，未加人工确认或运行门禁。增加初始关节与路径失败/选路诊断。旧安装用本次目标+历史站姿复现9.14mm回位IK失败，非本次初始关节精确重放；新原生3点回放通过约0.6秒/计划，Python约11秒。最终机器人103项回归全部通过，含两后端真实URDF及实际smoothstep几何；本地55通过12模型跳过。补齐测试桩fk_axis并修正旧种子计数断言，求解种子生成器本轮未改；早期规划/测试失败日志保留。两包Release构建、9文件及2安装模块一致。本轮无实体运动或任务重启，重启原launch加载；外侧绕行的实机持瓶效果待验证。报告/备份diagnostics/holding-return-repair-20261025/REPORT.md及机器人同名state目录。

2026-10-25 停车后当前水瓶重识别及网页扫描修复已部署：取消旧目标像素投影/唯一原瓶匹配，释放并切上半身后识别当前画面，单瓶直接取、多瓶按框面积最大（同面积按回复顺序），以新帧RGB-D坐标抓取或沿原流程纠偏。NONE明确报未识别到水瓶；不再依赖旧目标里程计或额外投影TF，保留请求会话/同帧深度交接。水瓶描述改为通用饮用水瓶，支持透明/不同颜色瓶盖/直立横放。网页手动扫描独立于抓取许可，失败后可扫描看框；真实busy和错误明确显示，轮询不覆盖扫描反馈，失败后不自动反复识别，扫描不恢复任务/触发运动。两包Release及最终fetch重建成功，81个不同隔离用例分批通过（7网页、61识别/扫描/深度、13运动），另8项JS桩交互检查通过。两次失败为NONE模拟格式及低CPU空闲清框测试预期，修正后通过，原日志保留。11文件及3安装模块/配置一致，无实体动作或真实模型调用；重启原launch并刷新网页加载。备份/报告diagnostics/current-bottle-rescan-20261025/REPORT.md及机器人同名state目录。

2026-10-25 横移恒速0.35m/s已部署：用户反馈低速指令被底盘忽略，rgbd_odom_mc纯横移新增approach_mc_lateral_speed=0.35，总速度上限默认0.35；取得MC后横移不再末段降速，到位零速释放，前进/斜向仍0.30上限及原减速。MC确认前≤0.04、取消/失权/租期/反馈/运动预算保持，无新增运行阶段门禁。Release构建，正式安装37项策略/launch及12项运动隔离测试通过，共49项；左右及9cm短横移模拟≤0.3死区仍完成停车抓取，包含纠偏取消/缺目标/路程预算及前进延迟/控制权/租期回归。10文件及3安装模块/launch一致。运行launch无显式速度覆盖，需重启原launch加载；未启动实体动作，真实低速死区及恒速制动尚未实测。备份/报告diagnostics/lateral-speed-035-20261025/REPORT.md及机器人同名state目录。

2026-10-25 目标位置偏差判停已删除部署：finalize_selection不再比较新RGB-D与预测的8cm三维差异，按最新有效坐标继续抓取或原XY纠偏，预测仅记日志；旧calibrated_mc规划后2×vision_noise同类TARGET_CHANGED拒绝也删除。无新阈值/模型调用。不是关闭所有检查：同瓶/同帧/有效坐标、抓取范围/后端规划、急停/取消/控制权/模式/硬件故障及运动预算保留。旧安装用21:07坐标精确复现8cm失败；新版本5项坐标/错误交接、5项高度变化/左右纠偏/目标变化及6项相关回归分批通过，共16个不同用例。前移20cm仿真会追加纠偏后用尽原4段预算；旧测试成功预期及一处断言插入位置已修正，未改变预算，原失败日志保留。Release构建，7文件两端及安装node一致。无实体动作，重启原launch加载；自动去桌子/无ASR保持。报告/备份diagnostics/target-delta-removal-20261025/REPORT.md及机器人同名state目录。

2026-10-25 默认启动自动去桌子取水已部署：官方launch默认startup_destination=桌子，沿用原定位/导航就绪后提交一次任务，不启动ASR/raw收音、不订阅语音文本，跳过启动问候和出发前好嘞播报；到桌后仍网页选瓶，再RGB-D接近/纠偏/抓取及返航递水。完成/失败/取消不自动重发，自动提交不清除取消。网页显示自动任务和实际地点；通用节点默认空目标保持其他入口兼容，恢复语音用startup_destination空字符串。原execute默认false及节点错峰保持，沿用原实体启动参数。Release构建、show-args通过，19个不同隔离用例分批通过（18项回归，网页新增1项，后续5/4复测含重复）；首轮Launch测试对象字符串断言错误已修正，DDS退出提示仍有。10文件及2安装模块/launch/说明一致，无实体启动或运动；重启原launch加载。报告/备份diagnostics/autostart-table-20261025/REPORT.md及机器人同名state目录。

2026-10-25 瓶身深度补采样已修复部署：同帧检测中心无有效深度时，改从检测框长轴内部70%长度/20%宽度取有效深度中位数，兼容竖瓶/横瓶；中心有值优先原路径，所有采样限制在框内和图像内。保留原深度有效范围，不新增样本数/置信度/运动门限或模型调用。日志记录采样方式/有效数量/深度，整片无值记录无效及超范围数量。fetch按图像时间戳接收既有PerceptionStatus，最终同步失败时输出具体深度原因，旧帧错误不污染本次。两包Release构建，19项C++、4项安装定位专项、6项纠偏回归通过，共29项；10文件两端一致，安装node及localizer与源码/构建产物一致。未启动实体任务/运动，重启原launch加载；透明瓶/框内背景仍影响估计，现场效果待验收。报告/备份diagnostics/depth-body-fix-20261025/REPORT.md及机器人同名state目录。

2026-10-25 识别回复格式兼容已修复部署：run_scan删除“解析框数等于非空行数”，网页/搜索/到位核对复用原带类别框提取，接受说明、围栏、跨行和同一行多框，保留全部候选。统一文本块及空内容处理；只有明确NONE（含围栏）表示无目标，空/无法解析分别报错。沿用原类别/坐标/身份/深度处理，无新增门限、门禁、模型调用或重试。completion文本及阶段、图像时间戳、选择/请求ID、response ID/finish_reason、解析结果/扫描错误保存至机器人 ~/.local/state/x2-grasp/vision-responses/；无请求图片/认证信息，写入失败只警告。Release构建成功，正式安装41项隔离测试、本地36项解析测试通过（含重复），9文件两端及2安装模块一致。原20:30回复未保存，无法追溯其具体排版；修复已验证排版误拒绝及最终同瓶/强制图像框交接，不代表实体抓取验收。无实体动作或任务重启，重启原launch加载。报告/备份 diagnostics/scan-format-fix-20261025/REPORT.md及机器人同名state目录。

2026-10-25 停车后横向纠偏已实现部署：最终同瓶新RGB-D通过既有核对后，XY不在右手范围不再直接结束；切回站立，使用该帧及拍摄时刻里程计重新固定目标，平移纠偏后复用原模式交接和最终抓取。x已可抓则仅纠左右，使用原范围及原5cm内侧余量；本例(0.424,+0.108,0.267)目标(0.424,-0.15,0.267)，向左规划25.8cm。遵从用户不新增门限/验证/门禁：未加两轮限制、IK预检查或停稳检测，保留原取消/反馈/释放/模式与最终身份处理；原路程/段数/截止时间不重置，移动中不识别。网页显示纠偏，日志显示最终xyz及实际目标间距。旧安装仿真复现范围失败，新安装6项专项及62项回归通过（有重复），本地25项通过；Release构建、7文件两端/4安装模块一致。无实体动作或重启任务，重启原launch加载，实机效果待验证。报告/备份diagnostics/lateral-correction-fix-20261025/REPORT.md及机器人同名state目录。

2026-10-25 模式交接状态机已修复部署：选瓶接近释放后明确确认STAND_DEFAULT/RUNNING，再等待0.5秒并切UPPERBODY_REMOTE_SPLIT。共享mode函数最多3次请求、间隔至少2秒、循环期限15秒；TRANSITION200只等不重发，仅在已知允许的RUNNING源模式申请，忙碌码8/9/100/101/102可有界重试，硬拒绝/异常模式/查询失败/取消/关节故障/未知结果停止。记录实际mode/status/code、每次请求返回及失败最后状态，不再只有笼统超时。正式安装29项隔离测试通过（13模式真实ROS服务、8接近交接、8导航取水），Release构建成功，4文件两端及安装node一致；退出有底层DDS解绑提示。未执行实体模式切换/运动/抓取或重启任务，原launch重启加载；厂家的实际转换仍待验证。报告/备份diagnostics/upperbody-state-handoff-20261025/REPORT.md及机器人同名state目录。

2026-10-25 按用户要求增加底盘释放到上半身模式交接间隔：选瓶接近成功结束（含预算停车转抓取）后等待0.5秒，再进入原抓取准备/UPPERBODY_REMOTE_SPLIT切换。使用stop.wait，等待期间取消立即终止；不新增停稳判定，模式确认及最终RGB-D核对保留。x2_fetch Release构建成功，正式安装8项隔离测试通过，验证两后端正常路径、预算停车各结果及等待取消；3文件两端/安装node一致。未启动实体动作或重启任务，重启原launch加载。仅验证延时/流程，不宣称厂家模式超时已解决。报告/备份diagnostics/upperbody-handoff-delay-20261025/REPORT.md及机器人同名state目录。

2026-10-25 路程预算停车后继续抓取核对已修复部署：rgbd_odom_mc选瓶接近在段内路径达界或停车后路径超预算时，零速并成功释放MC后结束底盘接近，进入原有最终新RGB-D核对和抓取，不再发下一段或强求精确前缘20cm。记录stop_reason/travelled/next_action=verify_grasp；只处理这两个运动结束原因，取消、失权/反馈/租期、释放失败及规划拒绝不转换。保留身份/新帧/抓取范围/8cm一致性及抓取后端IK，不能盲抓；搜索与旧后端不变。旧安装新增场景复现DISTANCE_BUDGET直接失败，新安装22项隔离测试通过，涵盖预算停车可抓、过远/丢失、取消/释放失败及运动/最终核对回归；里程计假位移转新观测后仍TARGET_CHANGED拒绝。Release构建成功，3文件及安装node一致。无实体动作/重启，重启原launch加载。报告/备份diagnostics/grasp-after-budget-stop-20261025/REPORT.md及机器人同名state目录。

2026-10-25 缓存rc导致MC申请误拒绝已修复部署：申请阶段不再仅凭当前源优先级较高就报CONTROL_TAKEN，由厂家根据非零输入时效和优先级仲裁。保持本源priority40、RGB-D确认前≤0.04m/s、两秒未确认零速释放、linkswarm独占拒绝和确认后失权停止不重抢，不改rc/pnc预置源。旧安装过期rc+持续零速广播仿真精确复现原错；新安装46项隔离测试通过（两后端过期/活跃rc、pnc、独占、取消、接管、延迟确认及单测）。首轮旧接管仿真发生在确认前，预期错误不符；已明确改在确认后接管，无额外运行时代码变动。x2_fetch Release构建成功，3文件两端及安装模块一致。未发实体动作或重启任务，重启原launch加载；实机效果待验证。报告/备份diagnostics/rc-acquisition-fix-20261025/REPORT.md及机器人同名state目录。

2026-10-25 选瓶快照交接修复已部署：等待选瓶前启动里程计缓存，按选择ID及图像时间戳配对有效框与base_link RGB-D，锁定第一对数据并发布selection_snapshot回执；网页等匹配回执才提交接近，已有有效框后允许深度晚于后续失锁到达，回执后停止初始跟踪。接近直接复用该帧及其拍摄时刻里程计/TF，不再因后来失锁否决已保存目标；新点击/新任务清旧快照、禁止复用前次帧，无配对深度不接受运动。旧calibrated_mc及到位抓取核对保持。回归另发现0.3m/s+200ms里程计延迟越位，减速距离改为max(0.10m,2×配置速度×(反馈年龄+租期))，正常反馈仍0.3巡航，延迟时提前减速，不增失效门限或删除越位检查。正式安装隔离测试41个不同用例分批通过：首轮15专项、6网页，初次回归11通过/1越位失败，修正后27项复测通过（含重复）；7文件两端/3安装模块一致、Release构建成功。无实体运动或重启，重启原launch加载。报告/备份diagnostics/selection-snapshot-fix-20261025/REPORT.md及机器人同名state目录。实体制动未标定/验收，旧Ctrl-C网页异常及厂家不持续前进原因未在本轮解决。

2026-10-25 按用户要求将rgbd_odom_mc接近速度改为0.30m/s：官方launch与节点默认approach_mc_speed=0.30，合法范围(0,0.30]，保留approach_max_speed上限。MC确认前仍≤0.04m/s，确认后巡航0.3m/s，每段最后10cm按配置速度比例减速，避免旧公式让17cm段永远达不到0.3；到位仍零速释放。适用于选瓶前搜索与接近，旧calibrated_mc标定速度不变。初版全段恒速在delayed_ack仿真出现TARGET_OVERSHOT，最终保留减速而未删除越界检查。最终机器人9项测试及本地30项通过，共39项；验证实际指令峰值0.3、末段降速、对角/搜索/短段、取消/租期、低速覆盖及全局速度上限。8文件两端及3安装模块/1安装launch一致，Release构建成功；无实体动作或任务重启，重启原launch加载。报告/备份diagnostics/approach-speed-03-20261025/REPORT.md及机器人同名state目录；未宣称实机步态制动或18:31不动原因已验收。

2026-10-25 用户要求统一移除类似运动判停门限：17:58任务18:00:14因段内偏航>0.10rad触发HEADING_DRIFT。现rgbd_odom_mc删除段内/段间偏航、0.20rad倾角、3秒无进展/结束位移不足、6cm最小步长及按0.5m/s推算的里程计跳变拒绝；反向1cm/横向6cm PATH_DEVIATION已在前轮删除。朝向仍用于速度坐标转换，累计路径仍记账。保留取消、有效模式/控制权/指令租期/释放、反馈失联、有效坐标及图像配对、目标边界/最终抓取、速度/单段/总路程/段数/时长预算；旧calibrated_mc检查不变。旧安装偏航仿真复现同错，新安装4专项+14回归通过，本地46项通过，共64项；专项覆盖0.15rad偏航跨段、3.4秒延迟起步、4cm调整、倾斜位姿新旧策略。9文件两端和5安装模块一致、Release构建成功，无实体运动或重启，原launch重启加载。证据/备份diagnostics/motion-gates-removal-20261025/REPORT.md及机器人同名state目录。未宣称实体步态、固定站位下偏航后的前缘距离或此前偶发指令续期时序已验收。

2026-10-25 按用户要求移除当前rgbd_odom_mc的PATH_DEVIATION检查：删除单次后退>1cm及横向偏离>6cm判停（含选瓶前搜索与接近），去掉未用横向阈值；按前向净进度计算剩余距离，实际累计路程仍核算。旧calibrated_mc不变，其他取消/反馈/MC/偏航/无进展/跳变/预算/最终抓取检查保留。旧安装起步后摆仿真复现同错；新安装后摆1.6cm、横移7cm两专项分别通过，10项回归通过，共12个不同用例。前两轮有COMMAND_EXPIRED时序失败，未修改租期，不能宣称一次全通过或该时序问题已修复。5文件两端和2安装模块哈希一致，Release构建成功。没有实体运动或重启，原launch重启后加载。报告与备份：diagnostics/path-guard-removal-20261025/REPORT.md及机器人同名state目录。

2026-10-25 MC释放确认与错误覆盖已修复部署：release不再要求MC源名变化，零速后须DISABLE/DELETE均成功且收到操作之后的新MC状态；服务失败/未知、零速错误或状态断流仍阻止后续动作。每段使用新UUID源名，防止缓存旧名字误确认下一段控制权，前次释放未确认禁止重新注册。两后端退出运动循环先撤销非零租期，记录原始原因/watchdog/累计位移/剩余进度，再清理；运动与清理错误同时保留，日志关闭不妨碍释放。旧安装按保留源名场景复现同错，新安装隔离43个不同用例通过（4+9专项、30回归，-W error），含多段继续并抓取、取消、释放后断流、双重异常、未知结果禁止再注册及原仲裁流程。5文件两端及2安装模块一致，Release构建成功；未启动实体任务，原launch下次启动加载。上次实机首个运动停止原因已被旧日志覆盖，不能追溯恢复；未宣称完整实机抓取已验证，Ctrl-C网页异常未修复。报告/备份diagnostics/mc-release-fix-20261025/REPORT.md及机器人同名state目录。

2026-10-25 MC交接循环等待已修复部署：厂家要求注册/启用后收到有效非零指令才仲裁，旧实现仅发零速等待切源因此CONTROL_UNCONFIRMED。两接近后端ADD/ENABLE后进入原受限运动循环，同时等MC确认；新rgbd_odom_mc确认前≤0.04m/s，首段同样受租期/反馈/路径和位移预算保护，计入实际路程。2秒确认从ENABLE后计，无进展计时从确认后计；高优先级源/取消/失联/超时均零速释放，不修改厂家pnc/rc，不在失权后自动重抢。新增源名称/优先级/确认日志。仿真已改为ENABLE不切源、非零指令按超时和优先级仲裁、零速不续期、超时保持源名；旧安装复现同错，新安装隔离38项通过（11专项+27回归，-W error），含过期PNC接管、活跃PNC拒绝、确认前取消/高优先源、延迟确认限速及原运动异常流程。5文件两端和2安装模块一致，Release构建成功；无实体运动/启动，原launch重启加载。实机交接效果仍待运行验证。报告/备份diagnostics/mc-handoff-20261025/REPORT.md及机器人同名state目录。

2026-10-25 接近重复时效门限已简化并部署：用户要求删除150ms及所有检查，已明确不删除急停/取消、反馈失联停车和运动/抓取边界。rgbd_odom_mc删除额外150ms当前里程计/身体TF候选窗口，统一已有0.5秒反馈失效保护；初始定位去掉跟踪图像1秒、RGB-D 0.8秒源帧龄拒绝，固定本阶段第一份有效新目标等待对应历史里程计/TF，准备在既有8秒与总预算内重试并直接复用结果，避免重复查询及追逐新图像。仍保留图像时刻配对150ms插值/60ms单侧、最终同帧/身份/抓取范围、MC租期/控制权/失联和运动预算。5文件两端及2安装模块一致、Release构建成功；正式安装域187隔离22个不同用例通过（10+12），包括200ms里程计、1.1秒RGB-D延迟完整成功，以及取消/接管/失联/最终目标拒绝和tf_lag复测。既有DDS/Destroyable退出提示未根治。原实体任务已退出，无实体动作或重启；下次原launch启动加载。报告/备份diagnostics/approach-age-gates-20261025/REPORT.md及机器人同名state目录。

2026-10-25 搜索0.8秒门限和网页空白修复已部署：按用户要求删除选瓶前搜索固定RGB-D源帧龄0.8秒判死；改为识别前后等待本阶段新帧，默认每轮5秒/最多3轮，受单次识别和总搜索预算约束；仅递增时间戳保持流活跃，重复旧帧/停流最终停止。网页处理后深度改按更新连续性就绪；任务失败保留实时RGB预览，停流保留最后帧，清除旧检测并显示错误、禁用抓取。首次目标定位/最终抓取有效性及身体TF门限未取消。回归另发现到位核对RGB早于TF导致未来外推，改同图时间TF最多等待0.5秒、不替换时刻。8文件两端及3安装文件一致，Release构建成功，正式安装隔离22个不同相关用例分批通过；初次旧导航定位瞬态和测试退出guard-condition竞态仍记录，不能宣称全套一次无错或修复旧TF压力问题。未启动实体任务，需重启原launch加载。报告/备份diagnostics/search-frame-wait-20261025/REPORT.md及机器人同名state目录。

2026-10-25 单次RGB-D定位接近已部署：用户要求识别一次得到方向/距离，移动中不重复识别。rgbd_odom_mc在开始接近时将图像时刻物品坐标转换并固定在leg_odom，保存一次停车目标；分段只依赖腿部里程计，网页暂停跟踪，不因后续跟踪失效/图像过期而停止，也不追随目标变化。保留前缘20cm、实际路程/MC/里程计/身体TF/手臂/取消保护。到位释放MC并切上肢后，仅做一次识别核对：预测物品位置投影匹配唯一瓶子，锁定新鲜同帧RGB-D，与预测偏差≤8cm且满足抓取范围才抓取；缺失/多瓶歧义/过期/会话错误则保持停止，不自动改选。物品须保持原位。旧calibrated_mc及选瓶前无瓶搜索不变。9文件及5安装模块一致、Release构建成功，本地50项、正式安装隔离75个不同用例分批通过（6+7+62，-W error）；旧tf_lag压力用例未复测，DDS关闭Warning仍有。无实体动作，重启原launch加载。报告与备份diagnostics/snapshot-approach-20261025/REPORT.md及机器人同名state目录。

2026-10-25 已按用户要求移除外来源速度消息停止保护并同步构建：删除共享VisualApproachController的/aima/mc/locomotion/velocity订阅及foreign()，不再仅因rc/其他来源数据包报CONTROL_TAKEN；输入源仲裁交给MC，McCommonState反馈显示实际控制源切换时仍停止。作用于rgbd_odom_mc及calibrated_mc；前缘20cm策略、MC租期/反馈/取消/零速释放保持。3文件两端哈希及安装模块一致，Release构建成功；正式安装域187/localhost隔离17项通过（-W error，64.94s），包含两后端50Hz rc零速/未选中非零广播下完成接近抓取、真实接管/取消/租期/释放失败。未启动实体任务，重启原launch生效。旧身体TF压力问题未复测或声称修复。报告/备份diagnostics/rc-message-guard-removal-20261025/REPORT.md及机器人同名state目录。

2026-10-25 固定前缘20cm直接接近已部署：用户明确最终身体前缘距物品20厘米。rgbd_odom_mc不再枚举候选/移动前做抓取IK，直接RGB-D几何算距＋腿部里程计＋MC分段接近；到位再由抓取后端完整规划。默认approach_body_front=0.15（来自现有导航轮廓，非实体实测）、approach_target_clearance=0.20，目标物品base_link x=0.35；指前向间距，2cm控制容差不保证物理精度。横向最小调整至右手范围，不因进入旧0.48m边界提前结束；已近不后退，过近拒绝。保留0.10m/s、0.8m/4段/45s、6cm最小步长、MC与视觉/身体TF保护，旧calibrated_mc不变。9文件哈希和3安装文件一致，Release构建成功；本地46项、机器人正式安装隔离51项通过（-W error），测试禁止新接近路径调用GraspPreview并核对最终间距。旧tf_lag压力问题本次未复测/未声称修复。无实体动作，需重启原launch。报告及备份diagnostics/fixed-clearance-20261025/REPORT.md和机器人同名state目录。

2026-10-25 接近阶段解除官方导航依赖已部署：rgbd_odom_mc的搜索/视觉接近不再读取官方定位、地图绑定、任务状态或map TF，直接用RGB-D＋腿部里程计/身体TF＋MC高层速度；无瓶时沿身体正前方最多两段。仅检查本流程去程请求已结束，保留MC控制源/反馈/指令租期/视觉有效性及预算，未恢复独立停稳确认。去程/返航仍用PNC，返航定位未恢复则拒绝。补图像时刻可转换腿部样本选择，保持150ms身体TF/60ms单侧图像匹配门限。10文件两端哈希一致、4安装模块一致、Release构建成功。本地149通过/17跳过；正式安装隔离域187相关99用例中98分批通过，1个tf_lag场景反复ODOMETRY_TF_SYNC失败（最新消息71ms但150ms窗口无同期身体TF），本地反馈时序问题仍未解决，未放宽阈值。无实体运动或任务重启。原launch重启加载；报告与备份diagnostics/direct-mc-20261025/REPORT.md及机器人同名state目录。

2026-10-24 RGB-D＋里程计＋MC 接近已正式部署：用户要求同步并构建，13文件两端哈希一致，安装Python/launch与源码一致，x2_fetch Release构建成功。官方入口默认approach_backend=rgbd_odom_mc、approach_mc_speed=0.10、approach_profile空，execute默认false。正式安装隔离域187/localhost回归262项分批通过（138+29+95），两次时效保护触发后独立复测通过，未放宽运行阈值；退出仍有Destroyable未取回异常提示，不能宣称无时序/退出问题。未启动实体任务或运动；实体起停和完整抓取效果待验证。备份与报告diagnostics/rgbd-odom-mc-deploy-20261024/REPORT.md，机器人同名state目录。此条取代10月23日“正式安装尚未切换”的待部署状态。

2026-10-23 RGB-D＋里程计＋MC 新后端已在本地实现：官方launch默认rgbd_odom_mc，无需approach_profile，依据用户已确认现场通道畅通的前提；默认0.10m/s，保留控制源/指令租期/视觉里程计失效及路程限制。补图像时刻里程计匹配和150ms内同期身体TF，避免最新腿部里程计领先TF的未来外推。最终本地148通过/17跳过；机器人早期专项已验证正常/异常场景，最终全量回归期间192.168.1.246失联(No route to host)，结果未取回。正式源码/安装尚未更新，勿声称已部署或已验收实体移动。测试目录和原文件备份在机器人~/.local/state/x2-grasp/rgbd-odom-mc-20261023/；恢复连接后先取full-tests-final.log，再按清单同步/构建/核验。无实体动作。详见diagnostics/rgbd-odom-mc-20261023/REPORT.md和docs/RGBD_ODOM_MC_APPROACH.md。

2026-10-23 RGB-D延迟修复已部署：同步接收与配准解耦，单槽保留最新帧对、worker独占射线缓存、会话generation阻止旧结果回填；保留原投影/锁定帧与0.8秒门限，补排队/计算/源帧龄日志。网页ROS回调与订阅增删串行，异常traceback写ROS日志、official launch网页output=both；FetchNode资源销毁移至执行器停止之后。10文件哈希一致，两包Release构建成功，13项几何、本地137项、生产隔离231项以-W error通过无pytest警告。生产真实相机复测：完整探针帧龄中位约0.28秒/最大0.51秒，轻量约0.20秒/最大0.35秒，7508次持续检查无过期。原20:27网页崩溃堆栈缺失，不能宣称原异常已回溯定位。未发实体动作，approach_profile现场标定仍缺失，需要移动仍拒绝。报告diagnostics/rgbd-latency-fix-20261023/REPORT.md；机器人同名state目录before-all.tar.gz、before-runtime.tar.gz可回退。

2026-10-23 选瓶前搜索已部署：官方fetch默认search_before_selection=true，到桌前先后台识别（无需开网页），明确没看到水瓶才朝保存站位最多接近2段，每段≤0.25m、搜索累计≤0.5m，逐段再识别，看到即进入网页选瓶/点击抓取；之后视觉微调与搜索共用0.8m路程预算。识别错误/超时/相机深度过期、障碍或两段仍未发现均停止，不盲走；confirm_stopped=false保留。navigation_only跳过，可search_before_selection=false回退。12文件哈希一致、Release构建成功，本地137通过/17跳过，机器人专项14通过、完整229通过/1条退出InvalidHandle线程警告。没有启动实体运动；现场approach_profile仍空，需移动会报CALIBRATION_REQUIRED，实际两段接近尚待标定和验收。报告diagnostics/preselection-search-20261023/REPORT.md，机器人同名state目录before-all.tar.gz备份。

2026-10-23 MC视觉微调修复已部署：移除PNC 25cm短目标假到达路径，改独立MC前进/侧移、最近可抓取站位及同配置纯IK预规划，包含提前停车范围检查；实时局部栅格扫掠/未知/过期保护，指令租期看门狗、实测位移、控制源交接，保留confirm_stopped=false。17文件哈希一致，Release构建成功；本地128项、机器人完整207项通过，退出句柄竞态修订后16项ROS微调以-W error复测通过无警告。现场尚无已验收起停/侧移、输入源超时及栅格语义标定：approach_profile默认空，需要移动会报CALIBRATION_REQUIRED，不能宣称实体微调已可用；原地已可抓目标可继续抓取。未发实体动作。报告diagnostics/mc-approach-fix-20261023/REPORT.md，机器人备份同名state目录before-all.tar.gz。

2026-10-23 官方取水视觉接近已同步：按用户要求去掉独立停稳确认。去程13/31且有效定位、距目标≤1m可接续网页选瓶；按同一水瓶实时RGB-D生成官方PNC短目标（每段≤0.25m、累计≤0.8m、最多4段、45s、速度上限0.3），保留厂家避障，非直接速度绕障。失锁/过期/取消/再次受阻终止；上肢模式后重新锁定同时间戳框/RGB/深度，后端确认才抓取。其他失败/返航不接续，Nav2原停稳策略保留。两个包Release构建成功，16文件哈希一致；本地55项、新增隔离流程7项及网页/往返等11项通过，最终安装完整隔离回归181项通过（103.80秒），见diagnostics/visual-approach-20261023/deployed-tests.log。未启动实体任务，桌前微调效果待实测，PNC仍可能阻挡。备份机器人同名state目录before-all.tar.gz；报告diagnostics/visual-approach-20261023/REPORT.md。

2026-10-21 官方test参数对齐已部署：官方适配器30继续等待4，31仍失败，原超时/一次START保持。点位navigation参数贯穿解析/编辑/PNC；301桌子新增max_speed0.8,target_radius1.5（分别来自成功PNC配置/官方台本），坐标朝向别名不变。返A独立默认0.2/0.25；official_use_point_navigation=false可用启动参数对照，task_mode=navigation_only可仅到点。新增具体定位失效与请求/状态/结束距离日志。机器人Release构建成功，149项隔离回归通过（退出DDS清理警告），末次距离日志快照修订后9项官方协议复测通过，11文件哈希一致。本地45项及编辑器JS语法通过。未启动实体任务/发运动，起步曲率与实际抓取可达性待实测。报告diagnostics/official-task-alignment-20261021/REPORT.md，机器人同名state目录备份源码及points.before.yaml。

2026-10-21 test对比修正诊断：官方21:12:55成功，目标与取水相同。取水21:09起步219点轨迹因曲率15.39965>15拒绝，之后距目标2.9357m，受阻范围1.0m返回31。官方test速度0.8（取水0.2），保存半径1.5（取水请求0.25/内部1.0），先行走134点轨迹后距目标0.57577m走30→4成功；不能仅归因点位障碍或保证改速度/半径能修复。另确认official_navigation未将30作为进行中，会提前取消成功路径，需补齐但本轮尚未修改。只读诊断，无运动参数修改/发任务。报告diagnostics/test-vs-fetch-20261021/REPORT.md；此条补充此前21:09诊断。

2026-10-21 21:09最新取水不动原因：301已有定位成功沿用，ASR桌上匹配桌子，PNC任务1792588172642收到目标(5.275,2.364,0.369)。全局113点后局部无有效轨迹，终点附近(5.151,2.175)轮廓碰撞cost254/padding5cm/朝向采样3/12；33.392厂家返回31 GOAL_BLOCK_ABORT，之后适配器STOP并failed。感知时差170/230/211/221ms均<500ms，本轮无定位失效错误，不能再归因此前CPU/数据过期。21:10:14用户Ctrl+C退出。需查桌子附近官方障碍图、定位和停靠朝向，未修改点位/阈值或发动作。证据diagnostics/pnc-status31-20261021/REPORT.md，机器人同名state目录。

2026-10-21 CPU降载已部署：官方fetch默认low_cpu=true，导航/返航取消自研RGBD和grounding图像订阅，到点自动恢复；网页单RGB订阅、按观看需求5Hz/640宽/质量70编码，原图用于识别，检查新鲜彩色与depth frame_ready；旧会话检测/强制框清理，锁定深度保留供在途抓取，下一会话清除。对齐深度调试图按订阅者生成。两包Release构建成功，137项回归通过，末次缓存清理修改后相关3项复测通过，C++两套通过，7文件哈希一致。原地相机对照单RGBD节点处理113.41%单核CPU、休眠7.70%，分别65帧/0帧，约省1.06核；不是整机占用。未启动实体任务/运动，未改厂家绑核或时效阈值，完整路线仍待验证。报告diagnostics/cpu-load-20261021/REPORT.md；机器人备份同名state目录。可low_cpu=false回退策略。

2026-10-21 已有官方定位接入已部署：official_slam在目标地图状态及有效实时odom满足时自动map_loaded→localized，提示已沿用无需RViz。删除无条件要求重定位的提示，5秒未确认才提示继续等待/必要时手动设置；官方随后恢复也会接入，人工纠正入口保留。取水原有问候/收音定位条件保持，未自动发送重定位或修改阈值。机器人Release构建成功、15项隔离回归通过（DDS退出清理Warning）、3文件哈希一致；未启动实体任务。报告diagnostics/reuse-official-localization-20261021/REPORT.md，机器人备份同名state目录。本改动不代表20:29感知超时及局部规划失败已修复。

2026-10-21 20:29走一步停止日志已导出：ASR/桌子目标成功，PNC任务1792585766979先局部轨迹无解/status18并重规划；感知stale523/609ms>厂家500ms。20:29:28.365起适配器发三次STOP，28.518报官方定位状态失效；20:30:02才用户Ctrl+C。SLAM同段odom队列超限、回放lag477.7ms，仍28.968报告GOOD，疑似输出延迟触发适配器0.5s新鲜度，但旧错误不记录具体localized失败分支，不能断言真正丢定位/TF掉。仅只读诊断未改阈值/代码/发动作。详见diagnostics/one-step-stop-20261021/REPORT.md；机器人证据同名state目录。

2026-10-21 19:32 前向相机检查完成，用户另明确授权“切回Ready，继续原地检查”。RGB-D实测12秒彩色/深度各361帧约30Hz、时间戳和图像内容持续更新，深度有效94.39%、保存帧无小于0.5m读数，无硬件损坏证据。一次Ready请求受理后，雷达恢复10Hz、雷达IMU约199Hz、雷达—IMU TF恢复。迁移中曾Ready/IN_MOVE和状态查询超时，最终19:32:26确认Business/IN_READY，已退出Develop_Nav；运动保持STAND_DEFAULT/RUNNING。官方SLAM进程未见，/slam/lidar_odom发布者0，感知有发布者但16秒及最终10秒均无障碍点云；map→base_link不通。感知配置依赖官方odom，必须恢复301有效定位后再看障碍分布。此前18:38起步扫掠cost255且感知延迟596/757ms不能归因相机坏。未发Goal/速度/手臂/重定位指令、未改碰撞或500ms阈值。本轮报告 diagnostics/front-sensors-20261021/REPORT.md，rgb.jpg/depth_preview.png及原始topic统计均已导出；机器人证据/home/agi/.local/state/x2-grasp/front-sensors-20261021/。

2026-10-21 19:12 用户明确授权切自主开发模式并查TF，已实际执行一次 MigrateSystemState(Develop_Nav)。切换前Business/IN_READY，雷达约10Hz、雷达IMU约182Hz，lidar_imu_chest_front↔lidar_chest_front可查询；19:11:16厂家hal_sensor_orin收到关闭信号并退出，后续两窗口雷达/雷达IMU消息和发布者均0。19:12:21新监听器确认Develop_Nav/IN_READY，lidar_imu_chest_front缺失，torso_link→lidar_chest_front及关节TF、身体IMU仍在；运动仍STAND_DEFAULT/RUNNING。未切回Ready或重启应用，当前保持Develop_Nav、原始雷达不可用，自研导航/建图暂不能正常工作。首次探针字段/QoS问题已修正，首轮未发迁移，比较以正式before和after-fresh为准。报告 diagnostics/develop-nav-tf-20261021/REPORT.md；机器人原始证据/home/agi/.local/state/x2-grasp/develop-nav-tf-20261021/。本次已受控复现模式切换与HAL退出，取代此前只有相关性的描述；厂家具体停用配置尚未追查。

2026-10-21 自研 Nav2 取水入口流程已对齐官方入口：fetch_water.launch.py 现在定位锁定且执行时 Nav2 就绪后，等待语音组件就绪并播报“你好，有什么需要帮忙的吗？”，播报余量后收音。共用现有接单回复、网页选瓶/点击抓取、右手持物回位站立、拿到播报、返 A 松爪流程。修复 start_fetch_water.zsh 错误加载官方环境，改用 fetch_nav2_env.zsh；新增可传 navigation_timeout 默认180秒。19:58自研地图桌子增加桌上别名，原(5.124,-0.777,-0.016)不变，没有导入官方301坐标。机器人 Release 构建成功，130项隔离测试全部通过，启动脚本 --show-args 及真实点位解析通过。未启动实体任务，TF/定位/行驶效果仍需现场验证；此前地图问题没有在本次修改中处理。备份 /home/agi/.local/state/x2-grasp/nav2-flow-alignment-20261021/；报告 diagnostics/nav2-flow-alignment-20261021/REPORT.md。自研入口必须 source scripts/fetch_nav2_env.zsh；官方入口继续用 official_env.zsh。

2026-10-21 18:37轮次不走原因及修复：收音已结束，18:38:13识别“帮我去桌上拿瓶水”，成功匹配桌子并播报，记录A(-0.42487,0.03048,yaw0.53452)，PNC收到任务1792579093414目标(5.275,2.364,0.369)并规划250点路径。起步spin_sweep左右cost255，转向检查受阻，PNC发18/GOBAL_PATH_BLOCK并准备Global Replan；同时perception stale596/757ms>500ms。适配器误把18当终止并STOP，现仅官方fetch适配器改为在原超时内等待18恢复，不重发START，不放宽碰撞/时效，不改旧grasp导航逻辑；终止失败/取消/超时仍STOP。已同步Release构建，9项官方协议与往返回归通过。真实起步转向/感知问题尚未现场验收。此次无运动指令，需用户重启原launch。报告diagnostics/pnc-block18-20261021/REPORT.md。

2026-10-21 18:32最新任务未接单已修复：官方18:33:02重定位结果0成功；问候完成后18:33:42 ASR为“帮我去桌上拿瓶水”，保存名桌子无别名，日志未找到唯一地点，未发导航目标。已在workflow支持显式aliases并为301桌子添加aliases:[桌上]，坐标/官方绑定保留；别名只在去/到/在后或句首匹配，避免把未知餐桌上误当桌上，多目标/冲突/否定仍拒绝。机器人Release构建成功，38项相关回归通过，实际点位文件解析两种说法结果相同。launch18:33:59被用户Ctrl+C停止，需重启加载代码。未下发实体命令。证据diagnostics/table-alias-20261021/。

2026-10-21 最新交互顺序按用户要求改回定位成功后问候：官方launch设置greeting_requires_localization=true、listen_requires_localization=true。启动问候前直接检查官方定位条件（地图绑定有效、状态同地图、有效新鲜odom、任务引擎空闲），语音组件也就绪后才说“你好，有什么需要帮忙的吗？”，播报余量后收音；定位失效暂停收音。仅slam_state3无odom不问候。机器人Release构建及5项针对官方问候/定位/launch回归通过，无实体播报或运动启动。上轮官方定位得分0.6665<0.8的问题本次没有修改厂家阈值或代为重定位，仍需用户准确定位；旧launch重启后配置生效。证据diagnostics/greeting-localized-20261021/。

2026-10-21 18:25任务不动已查明：最新launch在18:26:44被用户Ctrl+C停止。ASR正确识别“帮我去桌子上拿瓶水”，18:26:09进入waiting_for_navigation，未发PNC目标。厂家SLAM18:25:30虽初步NDT匹配成功，最终校验0.666518787986336<0.8，报2d reloc failed，官方重定位结果4204；之后12秒只读探针/task_master仍main_state0/slam_state3/map301，但/slam/lidar_odom两个QoS订阅均0消息。PNC接收端存在。地图模式状态不能代表有可用定位位姿。未改厂家阈值、未切模式、未重启任务或下发运动。需要用户在301正确位置朝向重定位并取得实时odom；报告diagnostics/official-no-motion-20261021/REPORT.md。

2026-10-21 官方取水入口已与自研导航脱钩：fetch_water_official.launch.py独立构建，只接AimDK SLAM/地图/PNC、抓取和语音，不包含旧fetch_water.launch或导览参数。official_env.zsh仅source ROS+SDK+抓取local_setup并清理旧导航路径，DDS脚本位于本仓库；fetch_env.zsh已改为该官方环境入口，旧Nav2环境另存fetch_nav2_env.zsh仅历史兼容。官方模式不加载agibot_tour、不订阅TF/旧导航话题，点位编辑器改为x2_fetch.official_editor，RViz脚本独立。机器人Release构建成功、118项回归通过，另已在无旧导航overlay环境验证官方启动/建图定位/PNC抓取返航；官方301台本只读查询成功。8092编辑器已切新模块，301桌子points.yaml SHA256仍03d22b730e85ae962057a060de3d8fa7e046d43697b171c17725b8b825a4da8f。没有启动实际取水或发实体动作。报告diagnostics/official-independent-20261021/REPORT.md。

2026-10-21 已接入官方301已有“桌子”：用户指出已有目标，查询/task_master只读台本接口发现test台本1877746888050999296，comment_id0/site_name桌子，米制位姿(5.2750429,2.364075)、yaw0.368725。经既有编辑器HTTP修订检查导入到301/points.yaml为(5.275,2.364,0.369)，保留map_id/摘要绑定，真实语音解析“去桌子帮我拿一瓶水”验证通过。无需用户重新标点。此前“点位为空”只指新导出的文件，官方台本一直已有桌子；不再要求重新标记。未发送导航或实体动作。来源和备份见diagnostics/prepare-official-301-20261021/。

2026-10-21 301场景已补齐：用户完整启动失败，因为/home/agi/x2_official_maps/301原先不存在，而非厂家301地图丢失。已只读从官方map_id1790758963334导出map.pgm/map.yaml/official_map.json/points.yaml到该目录；点位仍为空，等待用户标记。机器人tmux x2_points_official_301启动既有编辑器8092，本地8092 SSH转发已重建。未启动定位/取水/动作。错误提示已澄清已有地图应mode:=export，无须重新建图。此后用户保存的机器人points.yaml为权威，不用本地旧副本覆盖。

2026-10-21 官方取水问候流程已部署：fetch_water_official启动后等待ASR/原始音频前端发布者发现，播报“你好，有什么需要帮忙的吗？”，按TTS预计时长/文本时长加余量后收音，不再要求定位成功。execute=false也真实播放启动问候。收音期间收到任务而导航未就绪时，保留请求最多等待navigation_timeout，随后执行；忙碌/播报仍暂停收音。一般Nav2入口默认行为保留。机器人Release构建及完整隔离测试通过，未启动实体问候/导航/抓取；详情diagnostics/greeting-20261021/REPORT.md。

2026-10-20 最新地图选择：用户改用已有官方地图301；只读查询机器人map.db确认map_id=1790758963334。启动official_slam mode:=export map_name:=301即可导出并打开8092标点，后续scene_dir=/home/agi/x2_official_maps/301。尚未实际启动或导出场景。修复两个launch的纯数字map_name被ROS解释为整数：ParameterValue(value_type=str)，已同步到机器人symlink安装路径，3项针对launch参数的测试通过。使用说明已增加301流程；旧App台本点不自动导入。

2026-10-20 21:25 官方 SLAM/PNC 新入口已同步构建：用户选择用官方 SLAM 重新建图、标点。新增 official_slam.launch.py（建图/保存/导出/重定位+8092标点）与 fetch_water_official.launch.py（保留语音、网页右手抓取、持物回位站立、播报、返A松爪）。官方地图PNG按厂家BGR图例解码，grid_map_info转换像素/米并绑定map_id/摘要；旧FAST-LIO点位不能直接使用。地图验证状态、官方定位状态和新鲜odom共同控制收音/导航；PNC仅匹配本次task_id确认结果。机器人Release构建成功，111项localhost隔离测试通过（DDS退出清理Warning），实际既有官方地图只读兼容性检查通过。没有启动实机建图/导航、切换模式或发送动作。上次模式Develop_Nav且传感器缺失，仍需恢复厂家应用/Ready/Business后验证；新地图尚未建立。操作见src/x2_fetch/OFFICIAL_NAVIGATION.md，证据diagnostics/official-slam-navigation-20261020/REPORT.md。机器人备份及日志/home/agi/.local/state/x2-grasp/official-slam-navigation-20261020/。

2026-10-20 20:52 RViz/Nav2预览已修改部署：start_nav2默认true，execute=false启动Nav2但不启动实体速度桥；增加真实TF驱动的二维机器人轮廓/朝向标记，显示投影不改TF。机器人Release构建和100项隔离测试通过（DDS退出清理Warning）。新版预览实际启动因雷达/IMU15秒无数据退出；20:50查询Develop_Nav/IN_READY，用户确认切过模式，尚未确认切回恢复。因此实时标记/costmap未验收。当前编辑器保留、RViz打开，预览已退出，无Goal/模式切换/动作。用户最新要求导出日志。报告 diagnostics/nav2-preview-20261020/REPORT.md；机器人备份同名state目录。

2026-10-20 20:37 运行状态更新：用户启动execute=false完整入口被重复运行保护拒绝，原因是后台x2_new_map_localization_20261020仍在运行。已向该tmux发送Ctrl+C并确认launch/FAST-LIO2/NDT进程全部退出，仅点位编辑器保留。用户可重跑原预览指令，尚未代为启动完整入口，无导航/抓取动作。退出时relocalizer有既有重复rclpy.shutdown错误，不是本次启动拒绝的原因。

2026-10-20 20:35 新地图全流程准备：用户最新要求“先不接通”。机器人tmux x2_new_map_localization_20261020仅定位（Nav2/桥关闭），本地Humble RViz已打开；用户initialpose已收到并重新锁定。12秒探针TF新鲜，map->odom倾斜5.143°、map->base5.248°，不是此前71°，但当前估计机器人轮廓77格中18占据/14未知，必须核对实际位置，不能把锁定视为定位准确。新“桌子”轮廓采样77格均空闲。完整execute入口脚本已备妥未运行；无Goal/ASR任务/抓取。后续切完整入口前需正常停止此仅定位进程。报告 diagnostics/full-task-new-map-20261020/REPORT.md。

2026-10-20 20:13 新地图台本已保存核对：x2_mapping_20261020_1958/points.yaml含“桌子”(5.124,-0.777,-0.016)，机器人网页直接保存生效，已拉取本地，两端SHA256为771df43fe96786e8969287fec8aa891fb7f48a97e96587e2dc478d335f71fca9。真实台本/语音解析及白色地图格核对通过。编辑器保持运行，无定位/导航启动；后续必须使用新19:58场景配置，TF仍待实测。详见 diagnostics/map-preparation-20261020-1958/POINTS_SAVED.md。

2026-10-20 20:10 新地图已处理至可标记：新场景x2_mapping_20261020_1958，23片26017099点合并为489238点。原始点云推定地面相对Z倾斜86.614度；保留原始合并并记录刚性旋转，用校正PCD统一生成二维地图377x405/0.05m和定位配置。机器人tmux x2_points_20261020_1958仅编辑器，http://127.0.0.1:8091/转发及网页均验证并打开。points.yaml初始为空，由用户保存，机器人文件为权威；不要用本地旧副本覆盖。没有启动定位/Nav2/桥或发Goal；离线校正未证明实时TF问题解决。旧16:22地图和“桌子”保留。报告 diagnostics/map-preparation-20261020-1958/REPORT.md。

2026-10-20 收音优化已部署：完整取水/语音导航入口定位及导航就绪后才创建麦克风/ASR音频订阅；定位预览等待定位锁定。忙碌或定位失效时取消订阅、清空缓存并丢弃旧识别结果，独立asr_test不要求定位。网络恢复后机器人Release构建、95项隔离测试全部通过，无警告；完整入口show-args及安装路径通过。没有启动实际任务或发送动作。备份 /home/agi/.local/state/x2-grasp/audio-after-localization-20261020-193724/；报告 diagnostics/audio-after-localization-20261020/REPORT.md。保留scoped=False修复；既有TF倾斜未修复，定位锁定不等于已验证几何正确。

2026-10-20 最新启动退出已修复并部署：17:34:49首错 start_nav2 does not exist，是上一轮参数对齐新增GroupAction默认scoped=True导致异步回调丢参数。改为scoped=False；真实LaunchService无硬件回归在修复前精确复现、修复后通过。机器人重建和74项隔离测试通过（无警告），show-args通过；没有重启实体任务或发送动作。TF约71.6度倾斜仍未修复。报告 diagnostics/launch-scope-fix-20261020/REPORT.md；机器人备份 /home/agi/.local/state/x2-grasp/launch-scope-fix-20261020-173734/。

2026-10-20 导览参数对齐（已同步构建）：用户要求当前导航采用导览参数。
fetch_water 读取已安装 guided_navigation.launch.py 的导航默认值，底层复用同一定位/Nav2及唯一速度桥；
仅桥节点的许可输入重映射至取水综合许可，抓取阶段仍停底盘。当前场景 nav2_params.yaml 已切换导览MPPI配置，旧RPP已备份。
机器人74项隔离测试通过、1条既有退出清理线程警告；show-args通过，未重启运行中的任务或发送运动命令。
已确认的map→odom约71.6度倾斜尚未修复，参数对齐不等于实机导航验收。
备份 /home/agi/.local/state/x2-grasp/tour-navigation-alignment-20261020-173016/；
详见 diagnostics/tour-navigation-alignment-20261020/REPORT.md。

2026-10-20 最新（已同步并构建）：保留网页“识别→选择水瓶→点击抓取”。
抓取成功、持物回位、切回 STAND_DEFAULT 后，自动播报“已经拿到啦，我来递给你。”并返航；到 A 点自动松右爪。
去除重复回位验证及 TTS 失败中断，TTS 服务失败/不可用仅警告；没有增加人工确认。
抓取成功、底盘停止、关节反馈/故障、模式和导航许可等运动保护仍保留。
已同步至机器人 /home/agi/x2_grasp_ws（实际 x2_grasp_ws-test），x2_fetch Release 构建成功，隔离测试 68 项全部通过。
安装源码路径和 launch 参数加载核对通过；未启动真实任务或发送实际运动命令。
备份及日志：/home/agi/.local/state/x2-grasp/fetch-grasp-speech-20261020-155407/。
详见 diagnostics/fetch-grasp-speech-20261020/REPORT.md；本节取代历史说明中“TTS失败阻止导航”的行为。

2026-10-19 最新：用户要求先测试交互，已把语音回复并入原 `asr_test.launch.py`，默认reply_enabled=true。
无需地图、无需唤醒；例如“去客厅给我拿水”→“好嘞，我这就去客厅帮你拿”，仅回复，不导航。
默认测试地点厨房/客厅/卧室/餐厅/书房/办公室，可用reply_locations覆盖；reply_enabled=false保留文字测试。
独立测试状态控制收音和ASR暂停/恢复，播报后终端提示“已恢复监听”。机器人构建、67项隔离测试通过。
详见 diagnostics/asr-test-20261019/INTERACTION_REPLY.md。本节取代后文“asr_test不播报”的历史说明。

2026-10-19 最新：已接入“ASR取水指令→按地图点名称选地点→好嘞，我这就去xx帮你拿→导航”。
支持厨房/客厅等多个已保存名称，拒绝未知/歧义/无效点；接单即暂停ASR，确认TTS成功后才发goal。
新入口 `voice_navigation.launch.py` 仅到点；`fetch_water.launch.py`保留完整抓取返航；独立asr_test仍只测文字。
机器人构建成功，56项隔离测试通过；用户确认尚未新建地图，因此没有实机导航。
地图及准确点位准备好后再execute=true，参数和验证见 diagnostics/asr-test-20261019/VOICE_NAVIGATION.md。

2026-10-19 最新：按用户要求去除唤醒词，默认 raw 麦克风连续 VAD 分句→豆包识别。
无需说“灵犀灵犀”，直接说话，停顿约0.8秒提交；取水流程仅idle/completed监听。
机器人已同步构建，42项隔离测试通过；真实VAD离线音频通过ROS输出完整语句。
启动 `source scripts/fetch_env.zsh` 后 `ros2 launch x2_fetch asr_test.launch.py`，仅文字测试。
agent保留only_voice。详见 diagnostics/asr-test-20261019/DIRECT_ASR.md，以下唤醒说明为历史记录。

2026-10-19 最新：语音入口默认改为独立 raw 音频 + 本地“灵犀灵犀”唤醒，不再依赖 agent 唤醒。
机器人已安装KWS/VAD、同步构建；41项隔离测试通过，真实KWS样例验证成功。
启动 `source scripts/fetch_env.zsh` 后 `ros2 launch x2_fetch asr_test.launch.py`；
先说“灵犀灵犀”，看到“已唤醒”再说“去厨房给我拿一瓶水”。仅文字测试，无运动。
实机唤醒识别率仍需用户开口验收，agent 保留 only_voice。
详见 diagnostics/asr-test-20261019/RAW_WAKE.md，取代后文先原生唤醒的历史说明。

## 2026-10-01 20:57：导航17状态恢复修复（已同步并构建，无运动）

按用户要求修复协调器收到17/LOCAL_OPTIMAL_FAILED立即取消PNC的问题。
17、20/RECOVERY_GLOBAL、21/RECOVERY_LOCAL继续等待官方恢复，记录状态变化；不STOP、不重发START，
不新增或延长超时，沿用原navigation_timeout默认180秒。只有当前任务FINISHED=4成功，
FAILED=2、恢复超时22和其他既有拒绝状态、取消、定位检查及RC清理保持。
不修改官方局部轨迹曲率/碰撞检查；这不保证官方重规划必然成功。

同步2个生产模块、2个回归测试和GRASP_NAVIGATION。远端基线一致、无执行进程，保存7文件备份后部署。
Release/symlink-install/BUILD_TESTING=ON构建成功，本地相关112项、机器人Python438项及2个C++测试目标通过。
真实安装AimDK枚举和Python源/安装摘要核对通过，默认2点、3秒和execute=false保持；未执行新一轮运动。
备份：/home/agi/.local/state/x2-grasp/navigation-recovery-fix-20261001/before.tar.gz；回退还原5个修改文件后重新构建。
记录：diagnostics/navigation-recovery-fix-20261001/REPORT.md；保留其他未提交修改，无Git提交或分支。

## 2026-10-01 20:31：默认导航点2（已同步并构建，无运动）

按用户要求将301/test预设site_name默认由1改为2，保留字符串匹配及实时保存点查询，内部编号/坐标不硬编码。
修改301 launch、test_calibration_launch.py、GRASP_NAVIGATION及README；历史记录不覆盖。
远端4文件及2个交接文档与本地基线一致，无执行进程，备份6文件后同步4文件。
Release/symlink-install构建成功，本地20项相关测试通过；机器人Python419项无跳过通过，2个C++测试目标通过。
安装launch与本地摘要一致，zsh入口默认site_name=2。真实execute=false续跑预检成功，
官方test任务显示点名2对应内部ID1，目标x=2.632、y=1.548、yaw=0.182，节点正常退出且未发送运动请求。
速度、后退默认3秒、零速度1秒、execute=false、生产标定、既有修复和官方PNC策略均保持；未新增限制。

原zsh一键入口现在默认前往2点；旧命令中显式site_name:=1仍会覆盖默认值，应删除或改为2。
备份：`/home/agi/.local/state/x2-grasp/navigation-site2-20261001/before.tar.gz`；回退恢复源文件后重新构建。
记录：`diagnostics/navigation-site2-20261001/REPORT.md`；未启动真实抓取/后退/导航，未提交Git。

## 2026-10-01：后退运动模式及站立交接最小修复（已部署，无新运动）

用户表示实机测试已通过，要求不新增额外限制。修改high_level_retreat.py、grasp_navigation_node.py、
2个既有测试及GRASP_NAVIGATION说明；运动中允许STAND_DEFAULT/LOCOMOTION_DEFAULT运行100或过渡200，
保持原定时截止，不新增过渡窗口或里程计/距离/偏差门限。零速度1秒及源删除后调用既有官方站立切换，
协调器只允许从行走回站立，不新增目标模式。速度、默认3秒及显式参数、500ms接收反馈及其他现有故障清理保持。

部署前5个源/测试/说明和2个交接文档基线两端一致，无执行进程；备份后同步并Release/symlink-install构建成功。
本地169项定向及全量371通过26跳过；机器人Python419项无跳过通过，2个C++测试目标通过。
安装Python模块与本地一致，生产config、301默认launch、holding_return摘要不变，仅已有CMP0148开发警告。
未启动执行服务或发送新的模式、抓取、后退、导航命令；没有重做用户已完成的实机运动验收。
备份：`/home/agi/.local/state/x2-grasp/retreat-mode-handoff-20261001/before.tar.gz`；回退恢复对应源码并重建。
记录：`diagnostics/retreat-mode-handoff-20261001/REPORT.md`。保留未提交修改，未创建Git提交或分支。

## 2026-10-01 19:30：固定0.8m/s定时后退（已同步并构建）

用户要求同步并构建；确认机器人无执行进程且4个文件基线一致后，备份并同步高层后退、协调节点、回归测试及使用文档。机器人Release/symlink-install构建成功，完整Python403项及C++15项通过，colcon汇总421项（含3个套件条目）、0错误/失败/跳过。
实际安装模块与本地摘要一致，独立run_timed已安装；zsh入口确认默认retreat_speed=0.8、retreat_duration=3.0、execute=false。本轮未启动真实抓取、模式切换、后退或导航；固定速度3秒的实际距离仍待实机验收。
备份：`/home/agi/.local/state/x2-grasp/timed-retreat08-20261001-1928/before.tar.gz`；本地验证：`diagnostics/timed-retreat08-20261001/REPORT.md`及同目录构建/测试/安装记录。保留其他既有现场修改，未创建Git提交。

## 2026-10-01：固定0.8m/s定时后退（本地完成，未部署）

用户要求取消定时后退的自定义偏差/里程计/距离制动限制，指定速度0.8m/s。已新增独立定时执行：-0.8m/s持续3秒→零速度1秒→删除自有输入源→站立及新MC/手臂反馈→官方PNC。距离模式继续使用原规则。
定时模式仅保留取消、控制反馈中断/故障、模式/控制权及输入源超时清理；SLAM/腿里程计不阻断定时后退和交接，导航前仍确认官方定位及目标。
本地全量354通过26跳过，最后已知故障前禁止非零命令改动后相关105项通过；语法及diff检查通过。修改4个源码/测试/说明文件，部署包：`diagnostics/timed-retreat08-20261001/deploy.tar.gz`。
机器人网络不可达，用户明确确认尚未开机；本轮未同步、未重启、未发送实际运动。机器人仍运行上一次已部署的3秒参数及原偏差保护逻辑。待开机后备份、同步、验证，当前不能声称该简化逻辑已部署或实机验收。

## 2026-10-01：后退时间3秒（已部署，无新运动）

按用户要求，301入口默认retreat_duration=3.0，节点允许范围0至3秒，通用入口默认0。同步2个launch、协调节点、2个既有测试及GRASP_NAVIGATION文档；安装源码通过既有symlink-install生效，已确认摘要一致。
机器人162项相关测试通过，包含3秒计时停步；实际安装节点初始化确认接受3.0并拒绝3.001，execute=false且未运行工作流。zsh入口--show-args确认默认3.0。
备份：`/home/agi/.local/state/x2-grasp/retreat3s-20261001/before.tar.gz`。保留既有现场配置及运动保护，未发送实际抓取、后退、导航或模式命令；3秒实机运动未验收。
证据：`diagnostics/retreat3s-20261001/REPORT.md`。

## 2026-10-01 16:35：完整抓取导航入口及已持物续跑（已部署）

复用既有301/test/1流程，新增zsh一键入口和`start_stage:=navigation`，避免已完成抓取后重复夹取。
完整流程仍为抓取一次→实测回位→站立→后退2秒→停稳/新反馈→官方PNC到1点→RC恢复。
续跑不启动视觉、抓取服务或手臂命令发布器，不要求Grasp Action可用，但保留关节、站立、定位及行走验收。
默认execute=false保持，新增阶段反馈日志。修改2个导航模块、2个launch、3个既有测试、1个新测试、
GRASP_NAVIGATION/README和2个zsh脚本；同步前摘要核对一致、无执行进程，保留既有修改。

Release/symlink-install构建通过，仅已有CMP0148警告；本地定向99项、全量345通过26跳过，
机器人Python393项无跳过通过、2个C++测试目标通过。安装源码一致，zsh入口--show-args解析通过。
16:35真实续跑入口execute=false预检成功，只启动协调节点、查询实际保存点位及接口，不发送抓取/模式/运动，正常退出。
当前夹爪负载较16:22降低，不能确认仍持瓶；续跑前需人工确认已持物并回位。完整实机行走尚未验收。
生产config、holding_return修复和ark_http关闭思考摘要未改变，后退默认2秒及500ms反馈保护保持。

入口：`cd /home/agi/x2_grasp_ws-test && zsh -f scripts/start_grasp_navigation.zsh execute:=true`。
续跑：同入口增加`start_stage:=navigation`；省略execute:=true仅做无运动预检。
备份：`/home/agi/.local/state/x2-grasp/workflow-integration-20261001/before.tar.gz`；还原相关源文件后重新构建，
新增zsh脚本及新测试不在旧备份中，回退时移出并保留，不强制清理工作区。
记录：`diagnostics/workflow-integration-20261001/REPORT.md`；未提交Git，未自动重新抓取或导航。

## 2026-10-01：持物回位路线修复已部署，无运动预览通过

针对15:44 returning_high净空失败，新增保持高位的笛卡尔中间点，再独立下降到准备姿态并恢复精确初始关节。
已知两段关节路径可用时继续复用；初始姿态不重新求解IK。所有新端点、连续关节插值、下降与最终回位均完整预检，
不降低原高度或5mm容差，不删除前伸、中线、限位、非执行臂、取消或失败保护，每个笛卡尔段最多128个点。
修改并同步holding_return.py、grasp_planner.py、test_holding_return.py、test_grasp_executor.py、README.md及docs/CONFIGURATION.md。
机器人修改前基线SHA256与本地原始版本核对一致、无执行进程，保存含6文件及HANDOFF/DEPLOYMENT的备份后部署。

本地322项通过、26跳过（另1个ROS依赖测试文件未执行）；机器人Python370项通过无跳过，2个C++测试目标通过，
Release/BUILD_TESTING=ON/symlink-install构建成功。源码及安装模块一致，只存在已有CMP0148开发警告。
只读当前姿态复算：Python/native均复现旧路线拒绝，再通过新路线14个高位点及实际smoothstep检查，
最低高位Z=0.232093859米、严格恢复初始14关节。16:06:54实际301/native IK execute=false预览整轮通过，未运动。

16:10只读确认UPPERBODY_REMOTE_SPLIT/status100、14手臂关节无故障、301定位正常、任务空闲、RC Running，
所有执行服务退出。没有切模式、实际夹取、后退或导航，实际动作尚未验收；原标定、默认execute=false、
后退2秒及画框thinking.disabled保持，既有改动未回滚，未提交Git。
备份：`/home/agi/.local/state/x2-grasp/return-route-fix-20261001-160242/before.tar.gz`；回退还原相关源文件后重新构建。
证据：`diagnostics/return-route-fix-20261001/REPORT.md`及原始测试/复算/预览日志。

## 2026-10-01 15:05：画框请求默认关闭深度思考（已部署）

用户明确要求默认关闭深度思考。`ark_http.py`的请求体显式增加`thinking: {type: disabled}`，
更新`test_ark_http.py`的请求契约及README后，保存机器人原3文件备份、同步并colcon构建。
本地相关14项通过；机器人Python343项、C++15项全部通过，安装模块请求字段验证通过。
API30秒与视觉35秒超时、抓取参数及所有运动保护均保持。

实际301入口execute=false预览第一轮约4.17秒返回框及坐标，无API超时；抓取IK通过后，
仍被returning_high最低高度检查拦截（z=0.2169，minimum=0.2222）。未执行真实抓取或行走。
修改前备份：`/home/agi/.local/state/x2-grasp/api-timeout-20261001/before-thinking-disabled.tar.gz`。
详细日志与证据：`diagnostics/api-timeout-20261001/REPORT.md`。

## 2026-10-01 14:01：上游test同步及构建完成

用户开启机器人后授权同步构建。远端合并前源码与本地备份一致、无活动抓取/导航进程；
保存含src/.git/build/install的完整备份后，将机器人test快进到
`a5ed9ec4a5c1382431d5a1105a00f40b7169e6b2`并恢复现场未提交修改。
已同步301和通用入口的config_file、标定入口、预检持物关节回位修复，以及全部本地兼容修改。

Release构建成功，保留既有CMake CMP0148开发警告。Python343项、C++15项测试全部通过；
colcon统计361项（含3个套件条目），0错误/失败/跳过。原生IK、标定校验及301/统一launch参数解析通过；
安装文件与合并源码一致，源码/文档131个文件两端SHA256一致。现场参数和默认execute=false保留。
未启动执行服务，没有新抓取、后退、导航或模式切换。

备份：`/home/agi/.local/state/x2-grasp/deploy-upstream-20261001-a5ed9ec/before.tar.gz`。
详细证据：`diagnostics/deploy-upstream-20261001/REPORT.md`。

## 2026-10-01：上游 test 最新推送合并（本地完成，远端待部署）

本地工作区已合并到`a5ed9ec4a5c1382431d5a1105a00f40b7169e6b2`，包含可选本地标定配置和
预检关节路径持物回位修复。301与通用抓取导航入口新增`config_file`透传；统一抓取入口兼容
原专用Action、skip_mode_switch、错峰启动及execute=false不启动命令发布器。
现场标定、抓取高度0.18223001108115544米、抬升0.05米、2秒后退、导航和既有兼容修复均保留。
离线Python测试297通过、24跳过，包含真实URDF路径检查；本机没有ROS2，未构建或运行launch。
SSH两次返回`No route to host`，尚未同步机器人或修改其运行服务。
本轮记录及待部署事项：`diagnostics/upstream-test-20261001/REPORT.md`。

## 2026-10-01：模式交接及命令流竞态修复（已部署，整机仍阻塞）

本轮修改并同步 `grasp_navigation_node.py`、`command_publisher_node.cpp`、2个回归测试文件和GRASP_NAVIGATION.md，机器人colcon构建成功。既有AimDK C++接口兼容修改及其他未提交变更保留；没有提交Git。
模式切换补当前时间戳，仅code9在15秒窗口内等待重试，间隔至少0.5秒，每次检查模式及关节；status200/300只回读，接受后单独确认RUNNING。其他拒绝立即退出，完整code/status/message保留。C++在流收尾后先释放busy，再报告Action终态，防止立即提交下一段被旧标志拒绝；不改变命令内容、频率、运动限制或默认execute=false。
本地定向39项通过，离线239项通过、20项跳过（另2个ROS依赖文件未执行）；机器人Python289项通过、2个C++测试目标通过。独立localhost DDS域217、隔离输出话题连续242个Action（221成功、20无效输入中止、1取消）通过，没有向实际机械臂/夹爪控制话题发布。
10:49:44实机站立切换验证约15.006秒超时，官方持续返回code9/status2“当前动作正在播放”。先前临时停RC仍返回相同错误，RC已恢复验证Running。当前UPPERBODY_REMOTE_SPLIT/status100、14手臂关节无故障、301定位正常、任务空闲；没有新抓取/后退/导航。仓库问题已修复，不代表官方MotionBusy解除，需要通过官方控制端结束占用动作并确认站立；拒绝持续时进一步排查官方运控，不绕过或强制重启。
备份：`/home/agi/.local/state/x2-grasp/mode-busy-fix-20261001-104446/before.tar.gz`。回退恢复对应源文件并重新构建，安装入口可能为构建产物软链接。构建已有CMP0148开发警告，不影响本轮成功。

## 2026-10-01：后退2秒及停稳后刷新反馈（已部署）

按用户要求，301入口默认retreat_duration从1.0改为2.0，协调节点允许范围同步为0至2秒，通用入口保持duration=0。默认execute=false，后退速度上限0.8、导航速度上限0.2及原运动限制均未放宽。
新增停稳后的限时新反馈等待：仅在速度输入源已释放、STAND_DEFAULT/RUNNING及原停稳验收完成后，最多等待3秒更新SLAM、腿里程计、MC和手臂反馈；保存点位查询后，在导航前再次刷新。500ms源时间戳年龄及接收间隔保护保留，等待期间不发送运动指令。持续过期或其他故障仍退出；运动过程中仍立即检查，不在运动中重试过期数据。
部署前核对7个文件与本地基线一致、无活动执行进程，保留修改前备份，再同步源文件和测试。安装模块读取及launch参数解析确认新代码和默认2.0生效。本地相关139项通过，离线全量222项通过、20项跳过（另2个ROS依赖文件未执行）；机器人Python全量272项通过。实际ROS订阅只读验证新反馈等待通过，未执行新的抓取、后退或导航。
最终只读状态：301定位、main_state=0、STAND_DEFAULT/status100、14手臂关节故障码均0，无执行进程。新的2秒真机运动流程尚未验收。
备份：`/home/agi/.local/state/x2-grasp/retreat2s-feedback-20261001-095626/before.tar.gz`，包含7个修改前源文件/测试/说明及原HANDOFF.md、DEPLOYMENT-test.md。
相关背景：2026-10-01 09:39启动的一轮，后退停稳测得0.218m，随后odom年龄0.524秒超过0.500秒，未发送导航；本次针对停稳交接阶段增加新反馈等待，不代表移除安全门限。

## 2026-09-30：后退反馈阈值调整到500ms

按用户要求，high_level_retreat.py 中 SLAM odom 和腿里程计 leg 的源时间戳年龄及本地接收间隔上限从0.25秒改为0.5秒。MC/手臂原有0.5秒保持，未来时间戳及其他运动检查保持。新增0.254/0.500/0.501秒边界回归。本地和远端相关41项测试通过，远端安装模块读取确认新阈值。已同步，两端未启动运动；下次启动原launch命令生效。远端修改前备份在 ~/.local/state/x2-grasp/feedback-500ms/high_level_retreat.py.before。

## 2026-09-30：重新摆瓶后抓取完成，后退准备超时退出

用户调整位置后启动一次完整 execute=true 流程。抓取动作及持瓶回位完成，切回 STAND_DEFAULT。后退配置为1秒、速度上限0.8m/s；进入后退准备时 odom 源时间戳年龄0.254秒超过0.250秒限制，未记录 Retreat reference，尚未注册后退速度源，未下发官方导航。此次未完成完整流程，不应重复抓取。
退出后只读确认301地图、slam_state=3、main_state=0、STAND_DEFAULT/status100、14手臂关节无故障；官方RC恢复并验证Running(120177)。执行服务已退出。本次没有修改代码、阈值或重试行走。
记录：diagnostics/timed-retry-1790774634991/REPORT.md。

## 2026-09-30：用户再次要求完整流程，近身距离检查拒绝

本次按现有抓取→高层后退1秒（上限0.8）→官方301/test/1重新启动一次execute=true。预检301定位、站立、14关节无故障通过，照片确认白瓶在桌面。
视觉目标约(0.2567,-0.1461,0.1725)，计算抓取点x=0.1967米，小于0.22米近身限制，规划直接拒绝。未执行抓取动作、后退或导航。没有改动代码或放宽限制。退出后恢复STAND_DEFAULT并回查。此次失败不同于此前return_lowering回位IK失败，后者也尚未修复。
记录：diagnostics/timed-retry-1790774460789/REPORT.md。

## 2026-09-30：后退1秒版本已部署，本次抓取规划未通过

301入口默认retreat_duration=1.0、retreat_speed=0.8上限，停稳后官方导航301/test/1，62项相关测试两端通过。用户摆好后启动一次execute=true，但抓取return_lowering第12/14步IK失败，没有实际抓取、后退或导航。
再次摆瓶并执行只读预览，仍在同一步骤失败。只读复算增加到3000/6000迭代仍未完成回位规划；没有把这些参数修改部署，也没有放宽约束。瓶子当前在桌面，本轮未抓取。最后恢复站立并回读状态。不要再反复让用户摆瓶，下一步应诊断起始姿态下的回位轨迹。
记录：diagnostics/timed-301-20260930/REPORT.md。

## 2026-09-30：301入口改为高层后退1秒，已同步

用户最新指定抓取后高层后退1秒再导航。301 launch新增retreat_duration=1.0，速度上限仍0.8。计时结束发零速度，确认实际后退并停稳后才导航；不再要求退满0.5米，原反馈/输入所有权/位移上界等保护保留。通用入口duration=0仍使用距离模式。两端62项相关测试通过，机器人--show-args确认默认值1.0。
本轮只有execute=false预览，目标(0.379,-0.146)导致右臂回位IK失败，没有运动。相机确认瓶子已放回桌面；已请用户向机器人靠近5厘米、向右手侧移5厘米，等待摆好后执行。记录：diagnostics/timed-301-20260930/REPORT.md。

## 2026-09-30 20:52：完整入口已部署；抓取成功，后退反馈过期停止

已同步并构建完整301入口（后退上限0.8m/s、距离0.5m，官方导航301/test/1），默认execute=false。机器人220项Python全量通过；后续EM等待修复及新增回归通过。
本次真实抓取一次成功并回位站立，图片确认夹起。RC切换3秒超时导致首次流程在后退前退出，已修复为10秒及最终状态确认；之后没有重复抓取，从后退续行。续行因SLAM源时间戳超过0.25秒触发停止，尚未导航、未到1点。最后正常位移记录约0.078m，不是最终位移。
最终301定位、任务空闲、STAND_DEFAULT/RUNNING、14关节无故障、RC Running(77842)，执行服务退出。后续不要重复抓取或直接补退，先诊断反馈时效并核实剩余距离。没有放宽保护阈值。
记录：diagnostics/integrated-301-20260930/REPORT.md。

## 2026-09-30：完整入口已集成、同步及构建，等待摆瓶

现已将高层速度后退接入grasp_then_navigate_301.launch.py：retreat_speed默认0.8、距离0.5，后退停稳验收后通过官方PNC导航301/test/1。已移除不支持的type7后退调用，新增剩余距离/测得速度制动、SLAM/腿里程计交叉检查、2秒到位验收、RC独立恢复进程及单实例执行锁。保持execute=false默认。
本地187项通过、20跳过（离线缺少相关运行依赖）；机器人220项Python测试通过，colcon构建通过，真实接口只读检查通过。机器人地图301、站立、14关节无故障、RC Running。
用户授权同步并执行一次完整流程。当前仅执行了execute=false预览：白瓶视觉x约0.281米，抓取x约0.221米，过近躯干拒绝；没有抓取/模式/行走命令。已请用户将瓶子远离机器人约5厘米，等待回复。现场授权仍有效；摆好后继续一次完整流程。记录：diagnostics/integrated-301-20260930/。

## 2026-09-30：按用户最新要求写入0.8参数

用户将本轮修改重点明确为写入0.8参数：301专用launch的retreat_speed默认值已改为0.8m/s，协调节点参数上限同步为0.8；导航速度默认0.2、execute=false。64项相关测试通过，launch默认值静态核对通过。本次没有整合现场高层后退执行器，prepare中不支持task_type7的兼容性拦截仍保留，因此写入参数不代表完整launch已可实机执行。远端网络连接待恢复，暂未确认同步部署。未发送机器人运动。

## 2026-09-30 18:56：后退约0.52米，官方导航到1点完成

用户确认当前地图朝向与实际一致，按告知从当前姿态新建0.5米后退段。高层指令达到-0.8m/s上限；偏差检查中途停止，但停稳后独立SLAM确认本段后退0.52米。再次连续2秒确认到位/静止/健康后，单独下发官方TYPE2任务1790765790517，返回FINISHED，success=true，到达301/test/1。没有重复抓取。
RC最后恢复Running(161106)，自身临时输入源已删除。此次使用诊断执行器，正式launch未集成；停止后剩余运动约0.25米，后续必须评估制动距离和躯干姿态监测，不能照搬为可靠自动化。后续不要再补退或重复导航本次任务。
详情：diagnostics/retreat-nav-current-20260930/REPORT.md。

## 2026-09-30 18:50：0.8m/s请求未发送运动

已在diagnostics/highlevel-retreat-nav-08-20260930设置后退速度上限0.8m/s并复制到机器人，11项限制测试通过。只读预检发现当前SLAM朝向较原累计后退起点偏差约14度，超过0.20rad范围。用户确认没有人为移动或转动。20秒静止复核位移估计变化约9毫米、朝向约0.10度，但不能解释相对原起点的累计差异。没有重置起点或放宽检查，本轮未发送速度/导航/抓取指令，未停止RC。需要先核实地图定位朝向与实际朝向，重新确认后退参考和可用空间，再继续运动；不要直接复用原累计位移起点。
记录：diagnostics/highlevel-retreat-nav-08-20260930/REPORT.md。

## 2026-09-30 18:39：高层后退速度上限0.5m/s，反馈过期停止

用户要求高层后退并导航，随后要求速度提高至0.5m/s。诊断控制器已设上限0.5m/s，保留起步加速、接近目标减速和反馈时效检查。先前低速尝试发生少量后退后停滞，发现遥控端持续发布零速度；用户确认手柄连接但未操作。此次通过官方EM临时停止RC应用，执行结束已恢复并确认Running。
此次因SLAM里程计源时间戳超过0.25秒限制立即停止；未确认达到0.5m/s，未完成累计0.5米后退，未发送到1点的导航。临时输入源已删除，执行服务退出。最终只读回查：301定位正常、任务空闲、STAND_DEFAULT/RUNNING、14手臂关节无故障。不要重复抓取。
高层控制器仅在诊断目录，尚未接入正式launch；正式launch的非零后退兼容性拦截仍保留。诊断几何/速度限制11项测试通过。详情：diagnostics/highlevel-retreat-nav-20260930T102804/REPORT.md。

# test 分支重新部署（2026-09-29）

## 2026-09-30 18:18 实机兼容性更正

真实后退请求被ROS官方接收端以unknown task_type:7拒绝；之前构建/测试/序列化不能证明受支持。已部署抓取前的兼容性阻断，非零retreat_distance直接报错，防止再次先抓取后失败；64项相关测试通过。完整“抓取→后退→导航”仍未实现成功。详见HANDOFF.md最新条目。

## 2026-09-30：增加后退步骤（已部署）

两个grasp_then_navigate入口默认抓取回位后，先调用官方相对直移后退0.5米，再导航目的点。后退默认请求速度0.15m/s、超时30秒；保持感知/碰撞检查，失败停止。修正多段任务反馈隔离及任务ID唯一性。构建通过，本地与机器人分别63项相关测试通过，实机消息序列化只读验证通过；尚未真实执行后退。详见diagnostics/retreat-change-20260930/REPORT.md。

## 2026-09-30 抓取后导航入口（已部署、构建及只读验证）

用户确认：先抓取，然后前往**地图 301 下 test 任务中名称为 1 的点位**。
新增专用入口 `grasp_then_navigate_301.launch.py`，默认 execute=false、target=bottle；
通用入口 `grasp_then_navigate.launch.py` 同时支持 App 任务点位与普通地图 NaviPoint。
抓取成功后检查实际关节回位、站立模式回读、地图定位，随后调用官方 PNC 导航，保留避障。
旧 unified_grasp launch 增加可选的模式交接、Action 名和错峰启动参数，保留原默认配置。
安装项增加协调节点、说明文档和 python3-yaml 依赖；保留此前现场改动。

机器人连接已恢复，已同步代码并完成 Release 构建。被修改的原文件备份在机器人
`/home/agi/.local/state/x2-grasp/navigation-301-20260930/before.tgz`。
任务数据通过官方 `/task_master/request_json` 的只读查询获取；type=0 返回任务元数据，type=2 返回点位详情。
字段依据机器人 v1.1.4 已安装官方 Protobuf 描述，并通过真实查询验证。
保存任务 ID、界面点名、内部点编号及 PNC 运行任务 ID 分开处理，避免误选“2”点。

当前核对：地图 ID 1790758963334；test 任务 ID 1877746888050999296；“1”点内部 comment_id=0。
用户重建地图后旧地图 ID 1789719267203 已失效，程序不会沿用旧地图坐标。
实际坐标由任务接口实时查询；抓取后再次核对原点位没有被编辑。

验证：机器人端 184 项 Python + 15 项 C++ 测试全部通过；colcon 汇总含 3 个套件条目，共 202，0错误/失败/跳过。
本地离线 151 项通过、18 项依赖原生后端的测试跳过，另两份 ROS 依赖文件由机器人完整执行。
专用 launch --show-args 通过；只读预检确认 LOCALIZATION/地图301、任务引擎空闲、STAND_DEFAULT/RUNNING、14手臂关节无故障。
真实 AimDK PncTaskRequest 构造和序列化/反序列化通过；没有发布运动、模式切换或抓取请求。持物交接及行走未实机验证。

说明：[GRASP_NAVIGATION.md](src/x2_grasp/GRASP_NAVIGATION.md)。
证据：[本轮报告](diagnostics/navigation-301-20260930/REPORT.md)。

## 2026-09-29 原部署记录

上游：https://github.com/AgiBot-Community/agibot-X2-grasp-demo/tree/test
提交：3f5a4d25e241663d79b0102e82ff74babd6010d1
机器人：agi@192.168.1.246
工作区：/home/agi/x2_grasp_ws-test，入口 /home/agi/x2_grasp_ws。

全新源码替换，旧现场代码和记录完整保存在 HANDOFF.md 所列备份中。
以下为本次部署兼容差异（git diff 可审阅）：
- command_publisher_node.cpp：适配当前 AimDK 的固定 14 元素手臂数组。
- CMakeLists.txt：去除 PYTHON_SOABI 前导点，修正 ROS Python 类型支持模块文件名。
- unified_grasp.yaml：仅恢复该机器人既有 RGB-D 软件配准及外参；其余使用上游默认值。
- unified_grasp.launch.py：将抓取参数展开，确保参数探测节点取得配置；execute=false 不启动 C++ 命令服务。
- scripts/robot_env.bash 和 start_robot.sh：加载机器人环境，默认 grounding/native IK/execute=false。
- diagnostics/camera_viewer.py：保留既有只读相机预览入口。

旧自定义跟踪补偿和高位保持逻辑未迁入。上游真实执行含下降回位流程，抓取平面仍为上游默认0.262m；本次不验证真实抓取。
历史右腕故障见 HANDOFF.md，本次不进行运动或模式切换。

## 验证结果（19:51）

- 机器人 Release 全新构建成功，BUILD_TESTING=ON；保留 CMake 兼容警告，不影响编译。
- Python 133项、C++ 15项全部通过。colcon汇总含3个测试套件条目，共151，0错误/失败/跳过。
- 本地离线测试100通过、18跳过，另有2个依赖ROS的文件未执行；机器人已完成完整测试。
- 原生IK可用；Grasp、ExecuteCommand、PerceptionStatus消息序列化通过。
- x2-grasp-test服务运行中；启动日志确认grounding、execute=False；Grasp Action可发现。
- 实时配准深度图1280×720、32FC1。
- 只读回查模式UPPERBODY_REMOTE_SPLIT/RUNNING；右腕pitch仍error_code=32，其余13个手臂关节为0。
- 没有发送抓取目标、运动、夹爪或模式切换命令。未调用远端视觉识别API，未验收真实抓取。
- x2-camera-viewer仍在运行。

证据：[部署验证日志](diagnostics/deploy-20260929-1945/)。
远端证据：/home/agi/.local/state/x2-grasp/deploy-20260929-1945。
补丁：[robot-compat.patch](diagnostics/deploy-20260929-1945/robot-compat.patch)。

## 构建与启动

```bash
cd /home/agi/x2_grasp_ws-test
source /home/agi/.aima/env/bashrc
source /home/agi/aimdk/install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-select x2_grasp \
  --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DOpenCV_DIR=/usr/lib/aarch64-linux-gnu/cmake/opencv4
source scripts/robot_env.bash
colcon test --packages-select x2_grasp --event-handlers console_direct+
colcon test-result --verbose
systemd-run --user --unit=x2-grasp-test --collect \
  /home/agi/x2_grasp_ws-test/scripts/start_robot.sh
systemctl --user status x2-grasp-test --no-pager
```

服务为本次开机的临时用户服务，不自动随开机启动。
日志：`journalctl --user -u x2-grasp-test -n 100 --no-pager`。
停止：`systemctl --user stop x2-grasp-test`。

## 回退

先停止 x2-grasp-test；将当前工作区另行改名保留，再将
`/home/agi/x2_grasp_ws-test-backup-20260929-1945` 恢复为
`/home/agi/x2_grasp_ws-test`。原 build/install 的绝对软链接会恢复有效。
相机预览入口也位于该路径，回退后应核对预览服务。
回退不代表允许实机运动；历史故障状态仍需处理。

## 部署后的现场抓取配置（20:47）

根据后续抓取请求，白瓶描述及grasp_plane_z已恢复为当前木桌标定（0.18223001108115544m）。
执行时临时skip_mode_switch=true，使用独立回读确认的模式交接；结束后恢复false。
已完成一次真实流程，服务停止，关节无故障；证据边界详见[抓取报告](diagnostics/grasp-20260929-204220/REPORT.md)。

20:58再次抓取并录像：post_grasp_lift改为0.05m，原0.04m最低值及所有IK误差要求保持不变；完整预检及一次实际流程完成。当前抓取服务停止，默认启动仍execute=false。见[录像报告](diagnostics/grasp-video-20260929-204919/REPORT.md)。
# 2026-10-19：取水入口部署更新

已按用户要求同步至机器人 `/home/agi/x2_grasp_ws-test`（入口 `/home/agi/x2_grasp_ws`），
完整备份 `/home/agi/x2_grasp_ws-test-backup-20261019-161118`。
`x2_grasp`、`x2_fetch` Release 构建成功；Python 463 通过、3 个已复现旧失败，C++ 两套件通过。
新增组合环境 `source scripts/fetch_env.zsh` 修复导航旧 AimDK 消息遮蔽，再使用 ros2 launch。
启动参数可正常显示，未启动真实运动。新地图/点位/标定/ASR 文字输入仍需配置。
详见 [部署报告](diagnostics/deploy-fetch-20261019/REPORT.md)。

# 2026-10-19：独立 ASR 入口

后续按用户要求已改接豆包默认：同一 Key 的 lite-260915 音频模型权限与真实公开音频转写通过，
机器人 x2_fetch 再构建成功、37项隔离测试通过。独立和取水入口均默认 doubao。
最新详情见 [豆包接入记录](diagnostics/asr-test-20261019/DOUBAO.md)。

`x2_fetch/asr_test.launch.py` 已部署并构建；Vosk 独立环境和中文模型已安装，
机器人28项隔离测试通过、实际模型启动正常，尚需用户唤醒说话测试。
详情见 [ASR 测试报告](diagnostics/asr-test-20261019/REPORT.md)。
