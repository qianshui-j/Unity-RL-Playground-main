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

2026-10-20 地点已保存：机器人本场景 points.yaml 含“桌子” (0.331,-0.836,-1.55)，
真实地点解析及白色地图栅格核对通过；已同步本地副本。此前独立定位已正常停止，
仅点位编辑器保留。完整入口要显式传入本场景 map/localization/nav2/points_file，
语音说“去桌子帮我拿一瓶水”。本轮没有启动完整取水或实际导航。
详见 diagnostics/map-preparation-20261020/POINTS_SAVED.md。

2026-10-20 地图准备：本场景 x2_mapping_20261020_1622 的三维/二维地图已有且两端 SHA256 一致。
已创建场景 localization 配置和 points.yaml；机器人 tmux x2_points_20261020 提供编辑器，
本地 http://127.0.0.1:8091/ 转发可用，地点由用户手动标记。x2_map_localization_20261020 仅定位，
地图服务/NDT active，等待用户 RViz 初始位姿；无 Nav2/controller/速度桥，未发送目标。
修复 x2_fetch 点位模板空 route 导致编辑器拒绝启动：改成零秒 wait，waypoints 仍为空。
取水前先正常停止独立定位并使用本场景 points_file，不能启动第二套定位。详见 diagnostics/map-preparation-20261020/REPORT.md。

2026-10-20 模式排查更新：用户确认雷达恢复前做了整机重启。只读实测当前为 Business/IN_READY，
原始雷达/IMU 发布者及雷达—IMU TF 已存在；此前 Develop_Nav 下两路数据/TF 缺失。
不要继续把“先切 Develop_Nav”当作本机已验证的建图前置步骤，也不要擅自切换模式复现。
模式与丢失有关联，具体应用停用原因未确认；未验证 Business 下可并行接入自研与原厂导航。
详情 diagnostics/mapping-mode-20261020/REPORT.md。本次只读检查，没有启动或停止应用/运动。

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

# 部署交接（2026-09-29）

## 2026-10-19 16:50：原生交互已按用户要求切为 only_voice

SetAgentProperties key2=only_voice 成功，PC3 agent 经官方级联正常停止并显式重新启动。
新PID41204，/agent/process_audio_output 有新agent发布者。保留音频处理，关闭厂家大模型交互。
未自动启动 ASR 测试，用户自行唤醒说话验证；未执行运动。不要未经用户要求切回 normal。
详情 diagnostics/asr-test-20261019/AGENT_ONLY_VOICE.md。

## 2026-10-19：ASR 已按用户要求改为豆包默认

现有抓取 Key 实测能调用 `doubao-seed-2-1-lite-260915` 音频输入，公开示例音频真实转写成功。
原 pro 画框模型不支持音频，画框保持原模型。独立和取水 launch 默认 asr_backend=doubao，
复用现有 Key 文件、不在参数中暴露 Key；Vosk 保留可选。机器人已同步构建，隔离测试37项通过。
`ros2 launch x2_fetch asr_test.launch.py asr_backend:=doubao`，先 source scripts/fetch_env.zsh。
短时启动与退出正常，检查时无麦克风数据，仍需唤醒说话；没有运动。
见 diagnostics/asr-test-20261019/DOUBAO.md，本节取代后文“默认Vosk/ASR未接”的历史状态。

## 2026-10-19：独立 ASR 测试入口已部署

`source scripts/fetch_env.zsh` 后运行 `ros2 launch x2_fetch asr_test.launch.py`。
官方音频 + Vosk，默认专用测试话题，不接导航抓取，不依赖取水状态。独立 venv 和中文小模型已安装。
x2_fetch 构建成功、机器人隔离测试28项通过，实际模型加载正常；测试时无音频，尚需唤醒说话验收。
未切换 agent 模式，短时启动检查后已停止。见 diagnostics/asr-test-20261019/REPORT.md。

## 2026-10-19：取水入口已同步正式工作区并构建

用户明确要求同步构建，已部署到机器人 `/home/agi/x2_grasp_ws-test`，入口软链接 `/home/agi/x2_grasp_ws`。
完整备份 `/home/agi/x2_grasp_ws-test-backup-20261019-161118`。Release 两包构建成功，
Python 463 通过、3 个已复现旧失败，C++ 两套件通过，launch 参数检查通过。
新增 `source scripts/fetch_env.zsh` 排除导航旧 aimdk_msgs 遮蔽；不要只重复 source 假定顺序已修正。
未执行真实运动，未启动取水服务。仍缺新地图/kitchen/现场标定/ASR文字输入。
见 [部署报告](diagnostics/deploy-fetch-20261019/REPORT.md)。

## 2026-10-01 21:58：用户确认右爪张开测试无动作，定位至官方夹爪识别/设备链路

用户确认右爪没有动作，要求查原因。21:39和21:44同一HAL话题全开指令各发布99帧、有1个订阅者，
但状态右手列表始终为空。官方GetHandType查询左右均0；SDK HandType定义0为NONE/无状态、2为CLAW。
运动板10.0.1.40的EM显示hal_ethercat、hal_485、mc均Running，不是没有启动官方驱动。
官方HAL在发布状态，但目前没有提供夹爪手型、关节位置/力矩，已定位到官方设备识别/驱动链路这一层，
不能仅凭此断言是线缆、供电、配置还是具体硬件故障。GetAllJointIsReady=true不等于夹爪已经识别；
全局诊断列表为空、GetHdsDiagnosticInfo超时也不能证明夹爪正常。

还发现独立StandaloneHandAPI及仓库C++夹爪消息没有填header时间戳，官方手部命令时间诊断异常。
21:57:56做同一右爪全开对照：每帧填当前stamp/meas_stamp，95帧共2秒；前后GetHandType仍左右0，
670条状态无非空右手反馈，不能把未填时间戳当作已证实的唯一根因，也没有声称对照已物理张开。
本轮没有持久修改生产代码、重启HAL、改设备配置或发送闭合/手臂/底盘命令。
后续需要运动板hal_ethercat设备初始化/通信日志；该板SSH免密被拒绝，已询问用户可用登录方式，凭据不得写入仓库。
证据与报告：diagnostics/gripper-no-response-20261001/REPORT.md。

## 2026-10-01 21:39：按用户要求发送右爪全开，实际张开未获反馈确认

用户询问爪子为何不张开，随后明确要求打开。最新21:31抓取流程日志21:31:56进入打开阶段，
21:32:04右爪重新设置0.100夹取，随后回位和导航，流程没有抓取后自动释放阶段；导航后来status18退出。
本轮使用独立官方HAL夹爪接口，只打开该次抓取使用的右爪，不移动手臂/底盘或切模式。
21:39:10命令话题发现1个订阅者，right_position=1.0持续2秒，99帧完成发布，left_position为空。
没有非空右手状态反馈，不能把completed=true当作物理张开到位。
此前2秒只读采样377条HandStateArray，左右hand_type均0、left_hands/right_hands为空，发布者hal_ethercat_x22728。
这只确认状态话题在发布，不提供当前夹爪位置/力矩或故障依据；实际动作需现场确认，不能断言硬件卡死。
执行证据：diagnostics/open-right-gripper-20261001/open.log。未修改生产代码。

## 2026-10-01 21:14：按用户要求切换行走模式，官方回读确认

21:20最终状态：用户回复“停止程序”。21:19:19检查时流程已退出，无抓取/导航/手臂发布进程，未再启动。
当时STAND_DEFAULT/100，再请求LOCOMOTION_DEFAULT返回code0/status1，但15秒回读仍站立，未确认行走成功。
21:20:25独立GetMcAction仍STAND_DEFAULT/RUNNING（100），且无仓库执行进程。
没有把请求接受当作实际切换完成，没有通过发送非零速度强制行走；当前按程序停止、站立状态交接。

21:17最新回读已回到UPPERBODY_REMOTE_SPLIT/100，不得把本条首次切换成功当当前持续行走状态。
21:14:33用户另起抓取流程，将模式切回上身控制；该流程后来status18退出。
21:16再次准备切行走时已处LOCOMOTION_DEFAULT/200，官方拒绝重复请求code8（Current state is moving），未绕过拒绝。
21:16:52又有新抓取流程PID14991启动，21:17:16至23回读均UPPERBODY_REMOTE_SPLIT/100。
目前等待用户确认是否停止这段抓取流程再切行走，未擅自取消它；后续以新的模式回读为准。

用户要求切换为行走模式。切换前无仓库抓取/导航/手臂命令执行进程，官方GetMcAction为UPPERBODY_REMOTE_SPLIT/100。
使用官方SetMcAction先请求STAND_DEFAULT并回读确认，再请求LOCOMOTION_DEFAULT，两次返回code=0/status=1。
随后独立GetMcAction确认LOCOMOTION_DEFAULT/RUNNING（100），不是仅凭请求成功判断切换完成。
只发送上述模式请求，没有发送速度、导航、抓取或夹爪请求，没有修改生产代码或重启控制器。
执行证据：diagnostics/walking-mode-20261001/mode-switch.log。

## 2026-10-01 20:57：导航局部失败17过早取消修复，已同步构建，无新运动

按用户要求修复并同步。navigation_status将17/LOCAL_OPTIMAL_FAILED、20/RECOVERY_GLOBAL、
21/RECOVERY_LOCAL识别为当前官方导航仍待恢复，不再抛终止异常、发STOP或重复START。
协调器记录恢复状态变化与恢复后RUNNING，不重复刷同一状态；每个新任务重置记录。
匹配当前task_id/map_id/type才接收，只有FINISHED=4算成功；原navigation_timeout默认180秒不重置或延长，
FAILED=2、恢复超时22及其他既有拒绝状态、取消、定位检查和清理/RC恢复保持。
没有修改官方曲率/碰撞策略，也没有新增门限；只允许官方自己重规划，不能保证最终局部轨迹必然可行。

修改2个Python生产模块、2个既有测试及GRASP_NAVIGATION。部署前5文件与本地修改前基线一致，
远端无执行进程，保存含文档的7文件备份后同步5文件并Release/symlink-install/BUILD_TESTING=ON构建成功。
本地相关112项通过；机器人Python全量438项无跳过通过，2个C++测试目标通过。
新增覆盖17重复反馈→20→21→RUNNING→FINISHED不STOP/不重启、持续17到原超时后清理、
17后最终失败/恢复超时/取消、外部任务恢复反馈忽略；所有测试使用模拟运动接口。
机器人真实安装AimDK枚举及Python安装模块核对通过，安装/源文件摘要一致；默认导航2点、3秒、execute=false保持。
本轮未实例化执行节点或发送抓取、后退、模式、导航运动请求；没有做新一轮实机导航验收。
备份：/home/agi/.local/state/x2-grasp/navigation-recovery-fix-20261001/before.tar.gz。
证据：diagnostics/navigation-recovery-fix-20261001/REPORT.md。保留既有修改，未提交Git。

## 2026-10-01 20:49：2点已正确下发，转身后局部轨迹不可行，协调器取消了官方重规划

最新真实运行20:48:14启动，目录2026-10-01-20-48-14-165817-agi-80523。
这次确实site_name='2'/internal ID=1，目标[2.631560279,1.548259667,0.181895822]；
与前一轮20:42实际指定1点的情况不同，不得继续以参数覆盖或近目标只转向完成解释本次。
抓取及回位完成，后退仍显式1秒，零速度、删除源、站立及新控制反馈交接通过。
20:49:27.978协调器发送PNC任务1790858967975，官方27.980接收正确2点坐标。
官方全局路径65点生成成功，SpinToNearExtend先将朝向对齐路径，29.850转向成功后切TrackingController。
局部轨迹生成后被TrajectorySelectorTask判不可行：t=4.4处曲率48.059672超过最大15，
该处速度0.051392m/s、日志kMinVelocityThreshold=0.1；没有上一条或failsafe可复用轨迹。
官方因此记录No Valid Trajectory、LOCAL_OPTIMAL_FAILED，并20:49:30.027发布status=17，随后Switch To Global Replan。
协调器navigation_status仅0/1等待、4成功，所有其他状态均抛异常，把17也当终止失败，
20:49:30.044发STOP，官方30.049收到取消，打断了后续全局重规划；31.350恢复RC后报status=17退出。
官方PncTaskResponse.msg定义17=TASK_STATUS_LOCAL_OPTIMAL_FAILED，终止失败2另有定义。
本次只转身不行走的直接原因是局部可执行轨迹选择失败，仓库立即取消17状态进一步阻断官方恢复。
日志未证明重规划必然成功；不应仅删除曲率/碰撞检查或把status17当成功。
本轮只读取证、归档和更新交接，没有修改控制/导航代码，没有再次抓取或执行运动。
证据：diagnostics/navigation-site2-20261001-2049/REPORT.md。

## 2026-10-01 20:42：最新运行实际仍指定1点，官方近目标分支只转向后完成

用户要求查看最新导航失败原因。本轮只读检查，没有重新抓取、后退、导航或修改运行代码。
最新真实运行20:40:51启动，目录2026-10-01-20-40-51-085049-agi-74329，20:42:08所有流程节点正常退出。
协调日志明确site name='1'/internal ID=0；本次参数文件/tmp/launch_params_krwk_ywq为
execute=true、start_stage=grasp、site_name='1'、retreat_duration=1.0、retreat_speed=0.8。
已部署安装launch仍site_name默认2且摘要aa37703667701b20071e57bd693679412697cdd9077b9011d1de183ce69f299f，
与上一轮部署一致。因此本次显式运行参数覆盖了默认2点及3秒，并非2点部署失败。
历史启动命令存在site_name:=1和retreat_duration:=1.0，但历史未包含本次精确时间戳，不能断言本次由哪条历史命令启动。

抓取Action及实测回位完成；后退指令-0.8m/s持续1秒、零速度1秒、删除源、站立及新反馈交接通过。
20:42:04.600协调器发送PNC任务1790858524599，官方20:42:04.603接收目标
[1.161244069,0.891036678,-1.338905527]，这是1点而非2点。
官方20:42:04.676记录Goal is Too Close，比较值0.376192/0.140711低于0.6/0.6，
选择SpinToGoalCollisionAbort，只转向；20:42:05.430返回FINISHED，协调器随后正常结束并恢复RC。
PNC历史base_link起始距1点约0.402米，结束仍距约0.435米；没有发往2点，也没有规划无路径报错。
正确下一次应显式site_name:=2或删除site_name:=1；已持物并回位时用start_stage:=navigation避免重复抓取。
本轮未替用户执行新的运动。证据与报告：diagnostics/navigation-site-override-20261001-2042/REPORT.md。

## 2026-10-01 20:31：默认导航改为301/test/2点，已同步并构建，无运动

用户要求导航点改为2点、同步并构建。301入口site_name默认由字符串1改为2，
显示点名仍实时从官方test任务查询，不把数字2当内部编号，不硬编码坐标；保留site_name显式覆盖能力。
修改301 launch、现有launch回归测试、GRASP_NAVIGATION及README，历史1点运行记录保留。
部署前两端4文件及交接文档摘要一致，无执行进程；保存6文件备份后同步4文件并Release/symlink-install构建。

本地20项相关测试通过；机器人Python全量419项无跳过通过，2个C++测试目标通过，构建成功。
安装launch摘要与本地一致，真实zsh入口--show-args显示site_name默认2，其他参数保持。
20:31真实入口start_stage=navigation/execute=false只读预检成功：任务test ID1877746888050999296，
显示点名2对应内部ID1，地图ID1790758963334，实时坐标x=2.632、y=1.548、yaw=0.182。
日志明确“existing grasp was not repeated”“no navigation was sent”“no motion was sent”，协调节点正常退出。
本轮没有发送抓取、模式切换、后退或导航执行请求，没有调整官方近目标策略或新增门限，无执行进程。
速度0.8、后退默认3秒、零速度1秒、execute=false及既有模式/抓取回位修复保持。

完整启动指令仍为`cd /home/agi/x2_grasp_ws-test && zsh -f scripts/start_grasp_navigation.zsh execute:=true`，
现在默认前往2点；旧命令如显式site_name:=1会覆盖默认值，需删除或改为site_name:=2。
已持物并回位时增加start_stage:=navigation，避免重复抓取。本轮仅同步构建及只读验证，未启动上述真实运动命令。
备份：`/home/agi/.local/state/x2-grasp/navigation-site2-20261001/before.tar.gz`。
报告与原始证据：`diagnostics/navigation-site2-20261001/REPORT.md`；保留既有未提交修改，未提交Git。

## 2026-10-01 20:14：导航点已发送，官方PNC近目标分支只转向即返回完成

用户要求查看最新日志，随后要求继续。本轮仅只读检查、归档和更新交接，没有发送新的运动请求。
最新真实运行20:12:49启动，目录2026-10-01-20-12-49-265052-agi-49257，20:14:04全部节点正常退出。
抓取及实测回位通过，-0.8m/s定时后退1秒完成、零速度1秒、源删除、站立及新反馈交接均成功；
本次仍显式retreat_duration=1.0，并非默认3秒。已部署模式修复安装摘要一致，本次没有模式误判或反馈超时。

20:14:00.975协调器发送官方PNC任务1790856840972；官方running_planning.log在20:14:00.978明确记录
收到同一task_id，目标[1.161244069,0.891036678,-1.338905527]、地图1790758963334，20:14:01.139返回RUNNING。
因此不是导航点没有发送。官方行为树在20:14:01.183记录比较值0.515805/0.176958、近目标门限0.6/0.6，
随后明确“Goal is Too Close”，选择SpinToGoalCollisionAbort控制器，只调整朝向。
20:14:01.775日志“Direct Spin To Goal”、行为树success、task_status4/FINISHED；协调器20:14:01.797因此判完成。
任务接收时官方base_link位置[0.814855,1.312206]距目标约0.545米，转向完成时[0.819839,1.332197]仍距约0.558米。
PNC在未平移到目标坐标的情况下按自身近目标策略返回完成，解释了现场看起来没有导航行走。
本次不是请求丢失、未导航交接、RC提前恢复或规划无路径；RC恢复发生在官方FINISHED之后。

参数target_radius=0.25是官方请求中的目标占用/可达范围参数，不能当成此次行为树近目标0.6门限的替代。
后续若要求确实平移到1点，应核实官方近目标行为树策略或其精确到点接口，不新增仓库拒绝门限、
不盲目重复抓取或仅重发同一请求。当前本轮没有修改官方/仓库运行参数或生产代码。
20:17只读任务状态301定位正常、任务空闲；SLAM torso_link约[0.6864,1.2884]，这是稍后的状态，
不是导航结束瞬间位置，不能混同官方历史base_link证据。无抓取/导航执行进程。

官方原始日志：`/agibot/data/log/log_20261001_192754/pnc/running_planning.log`。
报告、PNC相关窗口、协调/抓取/launch日志和本次参数：`diagnostics/navigation-short-circuit-20261001-2014/REPORT.md`。

## 2026-10-01：按用户要求最小修复后退模式误判及站立交接，已部署，无新运动

用户表示实机测试已经通过，要求不增加额外限制。本轮只修改运动期模式识别和结束交接，
没有增加过渡超时、SLAM/腿里程计、位移、偏差或停稳门限，也没有重新执行实机运动。
定时后退允许官方STAND_DEFAULT/LOCOMOTION_DEFAULT的运行100或过渡200，
不会因正常行走/过渡不再是站立100而停止；过渡仍计入原retreat_duration，不延长后退窗口。
未知模式/状态错误现在带实际action_desc/status，既有反馈故障、取消、控制权及源清理处理保持。
后退结束零速度1秒、删除自有输入源后，调用原有官方模式切换确认STAND_DEFAULT/RUNNING，
再按原反馈/定位/保存点流程下发PNC。协调器只新增“从行走回站立”的当前模式识别，
没有开放请求行走或从行走直接进入上身控制，模式切换等待/拒绝处理沿用原有机制。

速度0.8、默认3秒、显式retreat_duration覆盖、默认execute=false、标定及抓取回位修复均未改动。
修改2个生产Python模块、2个既有回归测试和GRASP_NAVIGATION说明；部署前摘要与远端基线一致，
无执行进程，保存7文件（含交接文档）备份后同步5文件并Release/symlink-install构建成功。
本地定向169项通过，全量371通过26跳过（另test_ros_contract.py未执行）；
机器人Python419项无跳过全部通过，2个C++测试目标通过，仅已有CMP0148开发警告。
新增回归覆盖1/3秒行走过渡不截断或延长计时、释放源后才切站立、站立拒绝不完成交接、
行走回站立及请求模式范围不扩大。安装模块摘要与本地一致，无执行进程。

本轮没有发送模式切换、抓取、后退或导航实机请求；用户的实机验收陈述与本轮软件验证分开记录，
没有把构建或单元测试当作新一轮整机运动成功，也没有重复抓取。
备份：`/home/agi/.local/state/x2-grasp/retreat-mode-handoff-20261001/before.tar.gz`。
报告与测试/构建/安装证据：`diagnostics/retreat-mode-handoff-20261001/REPORT.md`；保留原有未提交修改，未提交Git。

## 2026-10-01 19:34最新实机运行：抓取完成，后退已触发但被模式检查中止，未导航

用户要求查看最新一次为何没有后退和导航。本轮仅检查并归档日志，没有重启或再次执行运动。
最新真实运行目录2026-10-01-19-34-00-544374-agi-12932，execute=true、start_stage=grasp。
该次协调参数retreat_duration=1.0、retreat_speed=0.8，覆盖了已部署301入口默认3秒；不是以3秒运行。
19:34:56抓取Action进入completed；实测回位通过后19:34:58确认STAND_DEFAULT。
19:35:08临时释放RC，自有MC输入源ADD/ENABLE成功，已进入Timed retreat并发送-0.8m/s。
19:35:08.803记录elapsed=0.27秒，此后没有command window complete或handoff complete，
19:35:09.836删除自有输入源；19:35:11恢复并验证RC Running，随后报Standing handoff not confirmed，协调器退出1。

结合安装源码，失败发生在后退运动中的health检查：timed且active时硬性要求MC action_desc为STAND_DEFAULT、
status为100；不满足就抛异常。后退异常导致run_sequence未能返回retreat，后续check_ready/navigate均未执行。
最新日志没有Starting official PNC task，不是已经下发导航后规划失败，也不是旧SLAM偏差/500ms时间戳错误。
该错误日志未记录当时实际action_desc/status，不能确认属于正常行走/过渡状态变化还是异常模式；
后续修复应先保留实际模式诊断并区分运动期与结束后的站立交接，而非直接取消未知模式/故障保护。
只能确认曾发送后退指令，未记录实际位移，不能声称机器人已退了特定距离。

当前只读GetMcAction与MC话题均STAND_DEFAULT/status100，14手臂关节无故障、301定位正常、任务空闲、RC Running。
无抓取/导航执行进程。报告、原始launch/协调/抓取日志及实际参数：`diagnostics/grasp-nav-failure-20261001-1934/REPORT.md`。
本轮没有修改生产代码/参数或重新发送抓取、模式、后退、导航命令。

## 2026-10-01 19:30：固定0.8m/s、3秒定时后退已同步并构建

用户开启机器人后要求同步并构建。连接恢复，确认无抓取/导航/命令发布执行进程，远端4个待改文件与上一轮已部署基线一致。保存4文件及交接文档备份后同步本地简化逻辑，保留其他现场修改。
机器人Release/symlink-install构建成功（18.8秒，仅已有CMP0148开发警告）；完整colcon测试通过：Python403项、C++15项，汇总421项（含3个CTest套件条目），0错误/失败/跳过。实际安装high_level_retreat.py和grasp_navigation_node.py摘要与本地一致，确认独立固定速度定时分支已安装；真实zsh入口--show-args默认retreat_speed=0.8、retreat_duration=3.0、execute=false。
当前已部署行为：使能自有速度源后持续-0.8m/s共3秒→零速度1秒→释放源→站立及新MC/手臂反馈→官方PNC到301/test/1；定时阶段不再使用自定义偏差/SLAM/腿里程计/距离制动限制，保留前条所列取消、控制故障/反馈及源清理。理论指令位移2.4米，实测距离未验收。
本轮没有启动抓取/导航执行服务或发送模式、夹爪、后退及导航命令；构建通过不等于实机运动验收。机器人不再是旧偏差保护版本，后续以本条为准。
远端备份及构建/测试记录：`/home/agi/.local/state/x2-grasp/timed-retreat08-20261001-1928/`；本地证据：`diagnostics/timed-retreat08-20261001/REPORT.md`及build.log、test.log、test-result.log、installed-verification.log。

## 2026-10-01：按用户要求简化定时后退，固定0.8m/s持续3秒（本地完成，机器人关机未同步）

用户明确同意“低速定时后退→零速度1秒→官方导航”方案，但指定直接使用0.8m/s并执行修改。已在本地将定时模式独立为run_timed：输入源使能成功后约50Hz发送-0.8m/s共3秒，再发送零速度1秒、删除自己的输入源、回读站立并取得新MC/手臂反馈，随后由既有协调器下发官方PNC。301默认3秒及速度0.8已经配置，不需改launch。
定时模式不再读取SLAM/腿里程计作为起步、运动、停止或交接条件，移除横向/偏航、位移上界、里程计一致性、无进度及距离制动；不再等待SLAM实测低速/位置稳定2秒。后退中不等待官方定位状态，但导航前仍核对301定位、任务空闲及保存点。距离模式duration=0仍沿用原几何检查。
保留取消、关节故障、MC/手臂接收反馈中断（500ms）、运动中模式异常、外部速度输入/控制权丢失、MC输入源300ms失效和RC恢复进程检查。定时模式不用源时间戳年龄作为停止条件。日志只确认指令窗口及交接，不宣称实测后退距离或停稳位置。
本地4文件修改：high_level_retreat.py、grasp_navigation_node.py、test_high_level_retreat.py和GRASP_NAVIGATION.md。离线全量354通过26跳过（另忽略ROS契约测试），最终增加已知故障前禁止非零命令后相关105项通过，语法及diff检查通过。已有未提交修改保留。
SSH两次返回No route to host，用户已确认“没开”。本轮没有同步到机器人、没有实际运动或重启服务；机器人仍为上一轮3秒默认值与原有偏差保护版本。不要把本地简化逻辑当作已部署。
部署包及验证记录：`diagnostics/timed-retreat08-20261001/`；待机器人开机后先核对基线/无执行进程并保存备份，再同步、验证实际安装模块和机器人测试。本次授权为修改功能，不包含立即重新抓取或运动。

## 2026-10-01：后退时间改为3秒，已同步并验证

用户明确要求将后退时间改为3秒。301入口默认retreat_duration=3.0，协调节点允许范围从0至2秒改为0至3秒，通用入口仍默认0（距离模式）。对应launch说明、使用文档及现有回归测试同步更新。
机器人修改前确认无执行进程，保存备份后同步6个文件。安装Python模块及launch通过现有symlink-install读取新源码；安装模块摘要与本地一致，无需重建C++。
机器人162项相关测试通过，包含3秒计时后零速度及停稳验收；实际安装节点仅初始化检查确认3.0可接受、3.001被拒绝，execute=false且未运行工作流；zsh入口--show-args确认默认3.0。
本轮未重新抓取、后退、导航或发送模式/夹爪命令。速度、位移、偏差、反馈时效、控制权及停稳保护保持；3秒是指令时间上限，不保证触发保护时仍运行满3秒，也未修复16:40的后退偏差停止。
远端备份：`/home/agi/.local/state/x2-grasp/retreat3s-20261001/before.tar.gz`；报告及回归日志：`diagnostics/retreat3s-20261001/REPORT.md`。尚未验收3秒真机运动。

## 2026-10-01 16:35：抓取→回位→站立→后退2秒→导航1点入口完善并部署

用户要求实现抓取+导航整个流程。本轮复用既有串联逻辑与已修复回位规划，增加zsh一键启动和显式续跑，
未立即重新抓取或移动机器人。目标沿用地图301/test任务/显示点名1；不是内部编号1，实时查询当前内部编号0。
完整流程：只读点位/接口预检→站立→上身模式→抓取一次→实测14关节回位→站立→临时释放RC→
高层后退2秒→停稳及新反馈验收→官方PNC避障导航→清理自身任务并恢复RC。任何失败均退出，不自动重复抓取。

新增`start_stage`：默认grasp保持完整流程；navigation用于人工确认已持物并回位后继续后退和导航。
续跑不启动视觉/抓取/C++手臂发布器、不等待Grasp Action、不发送手臂或夹爪命令；仍检查关节稳定和模式交接。
续跑execute=false只读检查保存点、PNC及行走反馈，不发送任何运动、不停止RC，不要求桌面仍有待识别目标。
协调节点现在记录Grasp Action阶段反馈和工作流开始/完成状态，便于确定失败发生在哪个交接阶段。

机器人zsh完整流程（瓶子已经放回桌面、手中不持物后使用）：
`cd /home/agi/x2_grasp_ws-test && zsh -f scripts/start_grasp_navigation.zsh execute:=true`。
默认预览：`zsh -f scripts/start_grasp_navigation.zsh`。
已确认仍持物并回位后续跑：`zsh -f scripts/start_grasp_navigation.zsh start_stage:=navigation execute:=true`。
续跑只读预检：`zsh -f scripts/start_grasp_navigation.zsh start_stage:=navigation`。
环境脚本`robot_env.zsh`按ROS/Aima/AimDK/本工作区加载，过滤Aima中的旧setup.bash行，缺文件在启动前报错。

备份后同步12个源码/测试/文档/脚本文件并Release构建成功。本地99项定向测试通过、全量345通过26跳过
（另未执行ROS依赖test_ros_contract.py）；机器人Python393项全部通过，2个C++测试目标通过。
覆盖完整流程顺序、续跑禁止抓取、失败交接、导航失败清理、Grasp结果检查、阶段反馈、条件launch和zsh环境/参数。
安装源码摘要一致，launch参数解析通过。16:35真实zsh续跑入口execute=false预检成功，仅启动协调节点，
实时查询目标x=1.161、y=0.891、yaw=-1.339，日志确认“existing grasp was not repeated”和“no motion was sent”，
节点正常退出，无抓取/导航执行进程。没有将无运动预检当作实际到点验收。

16:35最终只读：UPPERBODY_REMOTE_SPLIT/status100、14手臂关节无故障、301定位正常、任务空闲、RC Running。
右夹爪position0.094118、effort0.066667、state0、faultcode0，与16:22夹取后负载明显不同；
不能假定白瓶仍在手里，实际续跑前须人工确认持物，或放回目标并从完整流程开始。
本轮没有重新抓取、切模式、后退、导航或控制夹爪；生产标定、默认execute=false、2秒后退、500ms反馈保护及关闭思考保持。
端到端实机行走仍待下一次授权及现场准备，历史官方路径不可用也不能由预检排除。

修改前备份：`/home/agi/.local/state/x2-grasp/workflow-integration-20261001/before.tar.gz`。
报告、摘要及验证证据：`diagnostics/workflow-integration-20261001/REPORT.md`；未创建Git提交或分支。

## 2026-10-01 16:22：用户授权一次真实白瓶抓取，夹起并回位完成

用户要求“启动抓取”。16:21现场检查无执行进程，301定位正常、任务空闲、RC Running、14手臂关节无故障；
右夹爪position0、低负载、无故障，相机确认白瓶仍在桌面。通过共享文件锁防止并发，只启动单独抓取入口。
官方STAND_DEFAULT和UPPERBODY_REMOTE_SPLIT切换均回读status100成功；随后standalone服务采用
grounding/native IK/native命令后端、execute=true、skip_mode_switch=true（协调端已经验证模式，不绕过保护）。
仅提交一个bottle目标，Goal ID d088c9d91cc349e19c830c094fa93a15，没有重试、后退或导航。

16:21:43提交，视觉约2.4秒返回目标[0.360611308,-0.137837715,0.192006105]米；
完整右臂抓取及修复后的14个高位回位中间点规划通过，再进入实际运动。左臂不可达不影响右臂执行。
夹取、抬升、高位撤离、高位回位、下降及最终恢复均完成；Action status4/SUCCEEDED、success=true、error为空。
随后独立读取14关节，连续1秒满足任务初始角度偏差不超过0.10rad、速度不超过0.10rad/s，确认实际回位。
录像可见夹爪夹住白瓶、将其带离桌面并撤回；回位后瓶子超出头下相机视野，不能仅凭最后空桌图证明持续持物。
最终右夹爪position0.270588、effort0.752941、state2、faultcode0，支持仍存在夹持接触，但不是独立物体在爪检测。
16:22:27最终UPPERBODY_REMOTE_SPLIT/status100、14关节无故障、301定位正常、任务空闲、RC Running。
已正常停止本轮launcher PID151038及4个子进程，复查无抓取/导航执行进程；默认execute=false及全部参数保持。
后续应先确认持物，避免再次发送重复抓取；本轮不包含后退或导航验收。

原始机器人记录：`/home/agi/.local/state/x2-grasp/single-grasp-20261001-162120/`。
本地日志、前后状态、夹爪时序、视频与报告：`diagnostics/single-grasp-20261001-162120/REPORT.md`。
一次性执行脚本：`diagnostics/start-single-grasp-20261001.py`，需要机器人ROS环境及显式运行记录目录，不是默认启动入口。

## 2026-10-01：持物回位路线已修复并部署，实时无运动预览通过

用户要求修复15:44的returning_high净空失败。保留原高度、5mm容差、前伸、中线、限位及非执行臂保护，
不再把低位准备姿态直接当作高位转移终点。原已知关节路线若可通过检查仍直接复用；否则用原抓取轴IK
按cartesian_step生成高位中间点，先回到准备姿态XY、保持高位，再经return_lowering下降到原准备关节角，
最后returning恢复精确的任务初始关节角。初始姿态不重新求固定朝向IK，避免旧的初始姿态不可解问题。
所有端点、相邻关节插值、下降段及最终恢复均在实际运动前验证；无效FK/限位/非执行臂/IK/取消仍拒绝或退出。
下降直线不合格时只尝试同样预检的笛卡尔细分，每段最多128个中间点，不放宽保护。

修改holding_return.py、grasp_planner.py、2个回归测试及README/CONFIGURATION文档，备份后同步机器人并构建。
本地全量322项通过、26跳过（另外test_ros_contract.py未执行）；机器人Python全量370项通过、无跳过，
2个C++测试目标通过，Release构建成功，仅已有CMP0148开发警告。新增真实URDF、记录姿态及镜像左臂回归，
Python/native均通过；覆盖低准备姿态、高位转移、下降细分、取消、无效关节、非执行臂、FK误差及工作量上界。

只读复算使用机器人当前14关节及15:44目标，两个后端都先复现旧直接路线z=0.2170/minimum=0.2222失败，
新路线均生成14个高位中间点，按实际smoothstep验证最低Z=0.232093859米，高于名义最低0.222230011米；
高位撤离后再下降，最后目标严格等于初始14关节。安装模块SHA256与新源文件一致。

16:06:54真实301入口execute=false预览成功，最新视觉目标[0.362690888,-0.137171448,0.190744898]米，
右臂完整抓取/回位规划通过，日志明确“Grasp preview complete; execute=false, no navigation was sent”，
所有服务正常退出。左臂仍因目标在右侧不可达，但右臂可用，整轮预览成功。
本轮仅只读服务、模型规划及无运动预览，未发送模式切换、手臂、夹爪、后退或导航执行命令，未重复真实抓取。
实际持物动作尚待验收，不可将预览成功当作已经夹起或导航完成。

16:10最终只读状态：UPPERBODY_REMOTE_SPLIT/status100，14手臂关节故障码均0，地图名称301、
ID1790758963334、slam_state3、任务空闲、RC Running，无抓取/导航执行进程。
生产标定、后退默认2秒、execute=false、画框关闭深度思考的修改均保留，既有未提交修改未回滚，未提交Git。

修改前备份：`/home/agi/.local/state/x2-grasp/return-route-fix-20261001-160242/before.tar.gz`。
证据与只读复算脚本：`diagnostics/return-route-fix-20261001/REPORT.md`；原始机器人记录在上述备份同目录。

## 2026-10-01 15:44：最新抓取仍被持物回位净空检查拦截（仅查看日志）

用户要求查看最新日志。机器人最新一轮15:44:05启动、15:44:26抓取规划失败，15:44:28所有子进程退出。
不是此前15:38的目标过近：本次视觉目标X=0.366058米，抓取X=0.306058米，预抓取与6段接近IK均成功。
官方STAND_DEFAULT及UPPERBODY_REMOTE_SPLIT切换成功；视觉约2秒返回1个瓶子框，未出现API超时或MotionBusy。
右臂2/4/5cm抬升及6段高位后撤IK也全部成功，随后返回：
`returning_high: return path loses clearance (z=0.2170, minimum=0.2222)`。
左臂因目标Y=-0.135621米位于右侧，不满足左臂Y至少+0.10米而无法作为替代。

失败仍在完整运动前规划，不是已经夹起瓶子后回位失败。holding_return把高位撤离末端连接回准备关节姿态，
并要求该关节插值路径满足抓取平面+最低抬升的持物高度；路径采样点低于当前允许高度而被拒绝。
此前14:14只读复算已发现低位准备姿态与高位回程净空不匹配；该代码尚未修复，本轮再次复现。
需要修复持物回位路线，使转移段保持净空、随后再下降，而不是继续以挪瓶解决或放宽保护。

抓取日志及C++发布器日志未出现命令流执行记录，未进入实际夹取、后退或导航。
截至15:45只读进程检查无执行服务。本轮仅读取并归档日志/代码、更新记录，没有提交抓取/识别/模式/运动请求，未改生产代码或参数。
证据：`diagnostics/grasp-failure-20261001-1544/REPORT.md`及同目录原始日志。

## 2026-10-01 15:38：用户授权一次真实抓取，目标过近，规划中止

用户明确要求执行并开始一段抓取流程。本轮仅执行白瓶抓取入口，不启动后退或导航。
开始前实时读取14手臂关节均无故障、任务空闲、301定位正常，右夹爪position0、低负载、无故障；
相机确认白瓶仍横躺在桌面。当前没有旧抓取服务，上午PID123661等进程已不存在，未对旧PID发送信号。

本轮先通过官方SetMcAction切到STAND_DEFAULT并回读RUNNING，再切到UPPERBODY_REMOTE_SPLIT并回读RUNNING，
两次均成功，此次没有复现此前MotionBusy。随后以grounding/native IK/native命令后端、execute=true启动单独抓取服务，
仅因为协调端已完成并确认上述切换，服务使用skip_mode_switch=true避免重复切换；没有跳过规划或运动保护。
仅提交一个 `/x2_grasp/grasp` 目标 `bottle`，Goal ID `8f831cc3b5aa4f52be5379c645ee23a4`。

15:38:34提交目标，约2秒完成视觉识别，目标坐标[0.2881712691,-0.1173758128,0.1871734221]米。
15:38:36在规划阶段中止，Action返回status6/ABORTED、success=false：
右臂“抓取点太靠近躯干，无法保留安全接近距离”；左臂因Y=-0.117米不可达。
现场gripper_reach0.11、grasp_x_offset0.05，计算抓取X=0.2281712691米；
预抓取可达下限0.22米，只剩0.0081712691米，少于规划要求的0.01米最小接近距离。
本次未进入实际夹取或手臂轨迹发布，C++服务日志没有命令流执行记录；后图确认白瓶仍在桌上。
此前持物回位净空问题本轮尚未检查到，不能据此认定已修复。

失败后没有重试抓取，通过SIGINT清理本轮launcher PID108398及所有子进程，并确认无抓取/导航执行进程。
最终UPPERBODY_REMOTE_SPLIT/status100，14手臂关节故障码均0，右夹爪position0/faultcode0，
301定位正常、任务空闲、RC Running。本轮没有修改生产代码、运动参数、默认execute=false或关闭思考配置。
下一步需将瓶子沿桌面向远离机器人方向移动约5厘米，再进行完整规划预检；回位问题仍须通过预检确认。

原始日志、前后状态和图像：`diagnostics/single-grasp-20261001-153813/`；
机器人原始记录：`/home/agi/.local/state/x2-grasp/single-grasp-20261001-153813/`。

## 2026-10-01 15:05：画框默认关闭深度思考，已部署并完成无运动预览

用户要求排查视觉超时，并明确要求默认关闭深度思考。机器人DNS/TLS/HTTP响应正常，
凭据及模型调用有效；同一张诊断图像关闭思考2.921秒返回1个框，原始默认请求8.252秒返回框。
实际修改前301预览仍出现一次30秒超时，重试约23.6秒后识别成功；不能将历史超时全部归因于思考。

已在`ark_http.py`的画框请求中显式添加`thinking: {type: disabled}`，更新请求契约测试及说明，
同步机器人并重新构建。API30秒、单次视觉35秒及运动参数/回位检查保持。
本地14项相关测试通过；机器人Python343项和C++15项全部通过，安装客户端请求字段确认通过。

15:05的`execute=false`实际301预览第一轮约4.17秒返回瓶子框和目标坐标，随后各段IK成功，
但持物回位仍报`returning_high: return path loses clearance (z=0.2169, minimum=0.2222)`。
因此默认关闭思考已生效、该次视觉请求未超时，但完整抓取仍受此前回位路线问题阻塞。
两次预览均未发送手臂、夹爪、模式切换、后退或导航执行命令；没有启动C++命令发布器。

修改前备份：`/home/agi/.local/state/x2-grasp/api-timeout-20261001/before-thinking-disabled.tar.gz`。
排查与验证记录：`diagnostics/api-timeout-20261001/REPORT.md`；原始日志同目录。

## 2026-10-01：最新14:29失败为视觉API读超时（仅查看日志）

用户再次要求查看最新日志。实际最近流程14:27:38启动、14:29:29退出；
模式切换及每次RGB-D帧获取成功，但三次画框API请求各等待约30秒后报
`The read operation timed out`，没有返回检测框或目标坐标，尚未进入抓取IK/回位预检。
现场API请求超时30秒、单次视觉定位等待35秒。日志不能进一步区分网络链路或服务端耗时原因。
此前14:11的回位净空问题未在本轮被验证解决，不能将本轮API失败当作回位已经恢复。
本轮仅查看日志/配置，没有修改参数或代码，没有提交识别/抓取/运动请求。
记录：`diagnostics/grasp-failure-20261001-1429/REPORT.md`，原始日志同目录。

## 2026-10-01 14:14：最新抓取被回位净空检查拦截（仅诊断，未改代码）

用户要求查看最新失败日志。实际最近一轮14:10:48启动、14:11:11失败：模式切换及视觉识别成功，
右臂抓取各段IK成功，但returning_high报`return path loses clearance (z=0.2171, minimum=0.2222)`；
左臂因目标Y=-0.1249米位于右侧而不可达。失败发生在运动前规划阶段，未夹取、后退或导航。

仅调用GetAllJointState/GetMcAction读取反馈后，用最新目标坐标和原生IK复算，复现相同错误。
现场准备姿态末端Z约0.182084米，而持物回位最低名义Z=抓取平面+0.04=0.222230米，
扣除5mm容差后界限0.217230米；准备终点本身不满足净空，整段最低采样Z约0.179714米。
日志0.2171只代表首个失败采样点，不能据此微调容差；需要修复回位路线，使撤离段满足高度后再下降。
当前只读确认UPPERBODY_REMOTE_SPLIT/status100、14手臂关节无故障、无相关执行进程。
本轮未改生产代码/参数，未提交抓取目标或发运动、模式命令。
记录：`diagnostics/grasp-failure-20261001-1411/REPORT.md`，日志及只读复算脚本同目录。

## 2026-10-01 14:01：上游test已同步并构建，301入口验证通过

用户开启机器人并明确要求同步、构建。只读核对远端源码与本地合并前备份完全一致，
未发现活动抓取、导航或命令发布进程。部署前完整备份源码、Git状态、现场脚本及build/install：
`/home/agi/.local/state/x2-grasp/deploy-upstream-20261001-a5ed9ec/before.tar.gz`（权限600）。

机器人`/home/agi/x2_grasp_ws-test`已从`3f5a4d2`快进至
`a5ed9ec4a5c1382431d5a1105a00f40b7169e6b2`。使用本地Git bundle同步上游历史，
恢复现场未提交修改并解决统一launch冲突，再同步已验证的合并源码；远端stash保留。
`/home/agi/x2_grasp_ws`入口软链接仍指向该工作区。

Release、BUILD_TESTING=ON、symlink-install构建成功；只有既有CMake CMP0148开发警告。
机器人Python测试343项、C++测试15项全部通过；colcon汇总361项（包含3个测试套件条目），
0错误、0失败、0跳过。原生IK可用，Python和原生后端真实URDF回位测试均执行。
`local_calibration check`及301/统一launch的`--show-args`通过；新config_file入口已安装。
安装后的launch及回位模块与合并源码一致，源码/文档131个文件的SHA256两端完全一致。
现场抓取高度0.18223001108115544米、抬升0.05米、5mm容差、execute=false均保留。

本次仅同步、构建及验证，未启动抓取/导航服务，未执行运动或模式切换；结束后再次确认无相关执行进程。
后续运行仍用`ros2 launch x2_grasp grasp_then_navigate_301.launch.py`，默认execute=false。
既有官方MotionBusy和持物状态需要在真实运行前重新确认，本次构建不代表整机运动验收。

记录：`diagnostics/deploy-upstream-20261001/REPORT.md`；远端日志、验证脚本、文件清单保存在上述状态目录。
回退需停止相关服务、恢复备份源码和安装产物，或恢复源码后重新构建；不要直接删掉当前未提交修改。

## 2026-10-01：上游 test 合并到301入口（本地完成，机器人待同步）

用户要求将test最新推送合并到`grasp_then_navigate_301.launch.py`。
本地`/home/shuai/Desktop/x2-grasp`已从`3f5a4d2`快进到上游
`a5ed9ec4a5c1382431d5a1105a00f40b7169e6b2`（2026-10-01 12:43:54 +08:00），
包含`c451bb5`的可选本地标定入口和`a5ed9ec`的持物关节回位修复。
301→通用抓取导航→统一抓取入口均透传`config_file`；保留专用Grasp Action、
独立模式交接、错峰启动和预览不启动命令发布器。
当前现场抓取高度0.18223001108115544米、抬升0.05米、深度配准及外参、
后退2秒、500ms反馈时效、导航301/test/1、RC恢复和C++命令流竞态修复均保留。

本地离线测试297通过、24跳过；已安装临时Python Pinocchio依赖并执行真实URDF回位测试。
`test_ros_contract.py`因本机没有ROS2而未收集；原生后端及ROS依赖项仍有跳过。
现场标定校验、Python语法检查和git差异检查通过。未进行ROS2构建或实机验收。

两次SSH连接`agi@192.168.1.246`均返回`No route to host`，因此机器人源码、安装目录和
运行服务未更新。此前11:03确认的预览服务状态仅为历史记录，本次无法确认当前状态。
联网后需先检查机器人实际文件差异和运行服务，保存远端备份，再同步源文件并colcon构建，
验证301入口`--show-args`；同步构建不代表授权执行新的抓取、后退或导航。

合并前备份、测试日志和待同步源码包保存在
`/home/shuai/.local/state/x2-grasp/upstream-20261001-a5ed9ec/`；本轮stash保留。
详细记录：`diagnostics/upstream-test-20261001/REPORT.md`。

## 2026-10-01 10:59：抓取预览服务已后台启动（未执行运动）

用户要求启动。启动前只读确认UPPERBODY_REMOTE_SPLIT/status100、14手臂关节无故障、地图名称301/实际ID1790758963334、slam_state3、任务空闲、RC Running，无既有抓取/导航执行进程。由于官方MotionBusy尚未确认解除且持物状态未核实，本次只启动服务，不自动提交目标，不启动完整抓取/后退/导航流程。

通过机器人zsh原生环境及nohup后台启动：

```zsh
ros2 launch x2_grasp unified_grasp.launch.py \
  mode:=grounding ik_backend:=native execute:=false stagger_nodes:=true
```

launcher PID123661；RGBD定位器PID123852、Grounding识别服务PID123892、Grasp服务PID123975。11:03再次验证所有进程存活，`/x2_grasp/grasp` Action就绪，实际进程加载参数execute=false、ik_backend=native、source=grounding。预览模式未启动C++命令发布器；没有发送Grasp目标、模式切换、夹爪、速度或导航命令，未调用识别API。SSH断开后服务保持后台运行。

日志：`/home/agi/.local/state/x2-grasp/service-start-20261001-105942/launch.log`；PID文件同目录launch.pid。停止本次服务可在机器人执行 `kill -INT 123661`，由ROS launch结束其子进程。不要再启动第二套抓取服务；切换完整流程前先停此服务，并确认官方动作占用已解除、站立及当前持物状态。

## 2026-10-01：模式交接错误处理及命令流竞态修复（已部署，官方MotionBusy仍未解除）

最新10:21:54启动、10:22:11失败的一轮，在“Starting grasp”之前被官方 `SetMcAction` 拒绝切换到站立，未开始本次抓取、后退或导航。现场直接读取完整返回：`code=9, status=2, message=当前动作正在播放，无法切换到 STAND_DEFAULT，请稍后重试`。临时暂停官方RC后同样拒绝，已通过独立恢复进程恢复并验证RC Running，因此没有证据将该拒绝归因于手柄占用。没有停止或重启运动控制器，没有通过其他模式绕过拒绝。

仓库修复：模式切换请求补上当前时间戳；仅对明确拒绝的code9做最多15秒、间隔至少0.5秒的等待重试，每次重新读取模式和14手臂关节；切换中只回读，接受后必须另行确认目标RUNNING。其他拒绝/故障/中断立即退出。完整官方code/status/message写入日志及最终异常，避免原先仅显示“Mode switch rejected”。

另修复10:00轮出现的本地C++命令流交接竞态：原先先返回Action终态、再释放executing标志，客户端立即提交下一段时可能被误拒绝；现在全部发布及收尾完成后先释放标志，再通知终态。该本地竞态与官方code9不是同一个错误，尚无证据证明二者有因果关系。

验证：本地定向39项通过，离线全量239项通过、20项跳过（另2个ROS依赖测试文件未执行）；机器人Python全量289项通过，colcon构建成功，2个C++测试目标通过。机器人localhost独立DDS域217及隔离arm/hand话题，连续执行221个成功命令、20个无效输入中止和1个取消，共242个Action，通过结果后立即发送下一段验证，没有连接机器人控制话题。构建仅有已有CMake CMP0148开发警告。

实机新代码仅尝试站立切换，10:49:44约15.006秒后明确超时，持续code9；没有执行新的抓取、后退或导航。最终 `UPPERBODY_REMOTE_SPLIT/status100`、14手臂关节故障码均0、RC Running、任务空闲，地图名称301、实际地图ID1790758963334、slam_state3。官方公共动作状态曾报告player_state0/IDLE，与拒绝信息不一致，不能据此强行切模式。当前不能宣称整机恢复：需先在官方控制端结束占用动作并确认站立；若仍code9，应继续排查官方运控状态。

部署前确认无活动抓取/导航/命令发布进程，并保存源文件、测试、文档及安装入口：`/home/agi/.local/state/x2-grasp/mode-busy-fix-20261001-104446/before.tar.gz`。回退应还原源文件并重新colcon构建。保持后退默认2秒、execute=false及所有原运动保护；已有持物状态未核实，不自动重复抓取。

## 2026-10-01：后退2秒及停稳后刷新反馈（已部署，未执行新运动）

用户要求后退时间改为2秒，并采用停稳后等待新鲜反馈再导航的方案。301入口默认 `retreat_duration=2.0`，通用入口仍默认0（距离模式），允许范围扩展到0至2秒；后退速度上限0.8m/s、导航速度上限0.2m/s及默认 `execute=false` 保持。
500ms源时间戳年龄及本地接收间隔门限未删除。后退计时结束发零速度，沿用原停稳2秒验收并删除自己的速度输入源、确认站立；随后每次最多等待3秒获取新的SLAM、腿里程计、MC和手臂反馈，保存点位查询完成后在导航前再次等待新反馈。等待期间不发送后退速度、不重复抓取；持续过期、移动、模式异常、关节故障仍拒绝导航。运动中的过期检查立即停止行为及原位移/偏航/控制权保护保持，提前触发运动边界仍退出，不保证必定运动满2秒。

本轮修改、备份和同步已完成。本地相关139项通过，离线全量222项通过、20项跳过，另2个ROS依赖测试文件未执行；机器人Python全量272项通过。安装模块包含新方法，`--show-args`确认默认2.0、execute=false；实际ROS订阅只读验证在约70ms内获取新反馈，通过导航交接检查，但未下发导航或速度。
最后只读回查：地图301、slam_state=3、main_state=0、STAND_DEFAULT/status100，14手臂关节故障码均0，没有抓取/导航执行进程。本轮未重新抓取、后退或导航，尚未验收新的2秒实机完整流程。
机器人修改前备份：`/home/agi/.local/state/x2-grasp/retreat2s-feedback-20261001-095626/before.tar.gz`。

最新现场背景：09:21启动的一轮日志显示抓取、后退及官方导航FINISHED；09:39启动的一轮抓取回位及后退停稳通过（测得0.218m），交接时odom年龄0.524秒超过0.500秒，未下发PNC导航。本轮针对后一问题增加限时新反馈等待。物体实际夹持状态未在本轮用图像确认；再次执行完整抓取入口前必须确认当前是否持物，避免重复抓取。

## 2026-10-01：zsh 启动指令

用户指定使用 zsh。以下命令在机器人端执行；本地仓库为 `/home/shuai/Desktop/x2-grasp`，机器人部署目录为 `/home/agi/x2_grasp_ws-test`。
已只读确认机器人安装了 zsh，ROS、AimDK 和工作区均有 `setup.zsh`。厂商仅提供 `/home/agi/.aima/env/bashrc`，其中包含 ROS Bash 初始化及设备/DDS 环境变量；在 zsh 中过滤 Bash 初始化行后加载其余配置，不直接 source `setup.bash` 或 `scripts/robot_env.bash`。

### 登录及环境加载（每个终端都需要）

```zsh
ssh agi@192.168.1.246
zsh
cd /home/agi/x2_grasp_ws-test
source /opt/ros/humble/setup.zsh
source <(sed '/setup\.bash/d' /home/agi/.aima/env/bashrc)
source /home/agi/aimdk/install/setup.zsh
source /home/agi/x2_grasp_ws-test/install/setup.zsh
```

Grounding 模式需已配置 `ARK_API_KEY` 或 `~/.x2_arm/api_key.yaml`。凭据不要写入仓库。

### 仅抓取：启动服务及提交预览

终端 A 加载上述环境后启动，默认不执行运动：

```zsh
ros2 launch x2_grasp unified_grasp.launch.py \
  mode:=grounding ik_backend:=native execute:=false
```

终端 B 同样登录机器人并加载上述环境，再提交白瓶抓取预览：

```zsh
ros2 action send_goal /x2_grasp/grasp x2_grasp/action/Grasp \
  "{target: bottle}" --feedback
```

### 完整流程：抓瓶 → 后退 → 官方导航 301/test/1

与仅抓取服务二选一启动，不要同时运行。该入口自动提交任务，不需要另发 Action；以下为不执行运动的预览：

```zsh
ros2 launch x2_grasp grasp_then_navigate_301.launch.py \
  execute:=false target:=bottle \
  retreat_duration:=2.0 retreat_speed:=0.8 \
  max_forward_speed:=0.2
```

当前执行配置为后退 2 秒上限、速度上限 0.8m/s，停稳验收及新反馈检查后官方导航到地图301/test任务/1点，导航速度上限0.2m/s。实际运动需在现场安全确认及授权后将 `execute:=false` 改为 `execute:=true`；本轮仅修改、部署和只读验证，没有执行新运动。
最近一次现场记录为已完成抓取、在后退准备阶段退出，随后反馈阈值已调整到500ms；重新运行完整入口前必须确认当前持瓶状态，避免重复抓取。历史故障和执行结果见下文，不因新增启动指令而改变。
使用 Ctrl+C 退出前台 launch；不要把退出命令视为急停替代。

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


## 2026-09-30 18:18：抓取成功，后退接口不受支持（重要更正）

用户确认后方空间后执行一次抓取，照片确认夹起，回位和站立交接成功。后退任务1790763506451被官方ROS接收端拒绝：unknown task_type:7。后退未执行，后续到1点请求未发送。超时后STOP并退出。
此前仅凭SDK枚举、内部行为树和序列化推断支持是错误的。已修正prepare：非零retreat_distance在抓取前报兼容性错误，阻止再次重复抓取；本地/机器人64项相关测试通过。带后退流程尚未完成，不能宣称可执行。当前已抓取，不要重新抓取。
HTTP PncService/ActionGetState只读查询可用，但现场enable_rpc=false，未验证RPC运动限速/应答/取消，不可盲试或改官方配置绕过。没有调用RPC运动。
记录：diagnostics/grasp-retreat-nav-20260930T101509/REPORT.md。

## 2026-09-30 18:12：新增抓取后先后退0.5米

按用户最新要求修改并部署：抓取及回位成功 → 官方相对直移后退0.5米 → FINISHED后重新预检 → 导航301/test/1。类型7、base_link相对x=-0.5、pnc_mode=0，保持避障；受阻/超时即STOP并结束。每段独立ID、清空并隔离反馈。默认execute=false。
本地及机器人63项相关测试通过，机器人构建、launch参数及真实SDK消息序列化通过。此轮没有实际后退或其他运动，首次实机运行仍需核对后方空间。
记录：diagnostics/retreat-change-20260930/REPORT.md；使用说明：src/x2_grasp/GRASP_NAVIGATION.md。

## 2026-09-30 18:01：用户要求完整抓取并导航重试

本次新授权后完成白瓶抓取，照片确认夹起，回位及站立交接通过。官方导航任务1790762497206生成路径后返回11（SPIN_BLOCK）；日志为转身碰撞检查及等待超时。已发送STOP，官方确认to_idle完成，未到1点。最终301定位正常、任务空闲、STAND_DEFAULT/RUNNING、14关节无故障。
先清出机器人周围转身空间再考虑仅导航重试；不要把取消时反馈4误认为到达。本次没有改动代码或安全参数。
记录：diagnostics/grasp-nav-retry-20260930T095944/REPORT.md。

## 2026-09-30 17:35：用户再次要求仅导航到1点

已下发官方PNC任务1790760948505，反馈RUNNING后FAILED=2；日志仍为无有效路径。发送STOP后执行服务退出，未到1点；没有重复抓取或发送手臂/夹爪命令。
修正新节点DDS发现竞争：PNC端点检查最多等待10秒，随后重新核对定位/空闲状态；12项传输测试通过，代码及测试已同步机器人。
记录：diagnostics/nav1-direct-20260930-173421/REPORT.md。

## 2026-09-30 17:24–17:30 最新运行结果

用户授权抓取后导航。白瓶初次位置过近中线，用户移好并确认手移开后，完成一次真实右臂抓取及回位；照片确认白瓶被夹起。
回位检查和STAND_DEFAULT交接成功，但官方PNC两次返回FAILED=2，日志为全局规划无有效路径。第二次仅导航，无重复抓取。
未到达1点。最终回读STAND_DEFAULT/RUNNING、14手臂关节无故障，执行服务均退出。夹爪离开相机视野后的持续夹持未独立确认。
后续应从导航问题继续，本轮已抓取，不要直接重跑包含抓取的完整入口。
证据：diagnostics/run-nav-301-20260930/REPORT.md。

## 2026-09-30 最新：抓取后前往地图301/test任务/1点

用户已确认该目标。新专用入口 `grasp_then_navigate_301.launch.py` 已部署到远端并构建，默认 execute=false。
官方任务查询和导航消息序列化已实机只读验证；184 Python + 15 C++ 测试通过。
最后回读：地图301已定位、任务引擎空闲、STAND_DEFAULT/RUNNING、14手臂关节无故障。
当前地图ID为1790758963334；“1”点实际内部编号为0，不能填入point_id=1替代。
本轮未执行抓取、模式切换或行走；持物交接仍需实机验证。详情见 DEPLOYMENT-test.md 和 diagnostics/navigation-301-20260930/REPORT.md。

## 2026-09-29 历史

本次按用户要求重新获取 GitHub test 分支，提交 3f5a4d25e241663d79b0102e82ff74babd6010d1，替换旧工作区。
旧的 bounded_tracking/v2、到位检查及高位保持改动仅保留于备份，不属于本次上游代码。

旧记录于 19:30 报告右腕 pitch error_code=32、模式 UPPERBODY_REMOTE_SPLIT，未完成抓取。
本次部署不确认该硬件问题已消除；只启用 execute=false，不发送运动、夹爪或模式切换。
真实抓取前需先处理故障，并重新检查现场、标定、控制模式和上游回位行为。

## 2026-10-19：新增导航取水入口，未覆盖实机部署

新增 `src/x2_fetch/launch/fetch_water.launch.py` 和 `scripts/start_fetch_water.zsh`。
接 ASR 文字关键词，动态记录 A 点，厨房网页选瓶右手持物回位，稳定站立后返航并松右爪。
导航源码未修改；地图编辑器共享点位 YAML，尚无新地图和 kitchen 点。
官方 ASR 文字回调未接通，提供 external 文字入口和可选 Vosk 音频识别。
机器人仅在 `/tmp/x2-fetch-review-20261019-e9XoWO` 隔离构建/测试，无真实运动。
详见 `src/x2_fetch/README.md`、`src/x2_fetch/VERIFICATION.md`。
原工作区已有大量未提交改动，本次未清理或回退；不要把整个 diff 视作本次修改。

本地完整备份：/home/shuai/Desktop/x2-grasp-backup-20260929-1945
远端完整备份：/home/agi/x2_grasp_ws-test-backup-20260929-1945
历史证据与详细交接保存在上述目录的 HANDOFF.md、ISSUES.md 和 diagnostics/。
远端 build/install 含原路径软链接，回退需把备份恢复到原路径，必要时重新构建。

部署结果详见 DEPLOYMENT-test.md。

## 本次部署完成状态（19:51）

构建、全部133项Python及15项C++测试、原生IK、消息序列化、Action发现、实时深度图检查通过。
x2-grasp-test运行于execute=false；相机预览保留。未发送抓取目标或任何运动/模式命令。
只读回查确认UPPERBODY_REMOTE_SPLIT/RUNNING，右腕pitch故障码32仍存在。
后续实机运动必须先处理该故障，不能把部署完成视为抓取验收通过。

## 2026-09-29 20:47：故障清除后执行白瓶抓取

用户确认已解决故障。回查默认站立、14关节无故障。恢复木桌白瓶描述和已标定抓取高度0.18223m后完整预览通过。
上肢交接PASS；执行一次真实bottle目标，Action SUCCEEDED，全部阶段完成。最终14关节无故障，模式仍UPPERBODY_REMOTE_SPLIT/RUNNING。
x2-grasp-test已停止，无额外复位或开爪；临时skip_mode_switch已恢复false。照片显示白瓶离开桌面，末端不可见，稳固夹持未独立确认。
上游没有实际到位确认，最终相对初始关节最大变化0.05062rad，不把命令成功解释为精确复位。
详见[本轮报告](diagnostics/grasp-20260929-204220/REPORT.md)。

## 2026-09-29 20:58：再次抓取并录制头下相机

用户要求再次抓取并录制头下相机，确认白瓶摆好、夹爪已空及手移开。初次摆放超前伸范围，用户移近后通过可达检查，但6cm抬升的高位返回IK失败。
仅改变求解初值无效；恢复STAND_DEFAULT成功。保持原容差与4cm最低抬升要求，离线验证5cm抬升可行，配置post_grasp_lift由0.06改为0.05，完整实时预检通过。
上肢交接PASS，临时skip_mode_switch=true后执行一次真实bottle目标，Action SUCCEEDED。独立监测关节故障、遥测和录像健康，本次未触发停止。
最终14关节无故障，模式UPPERBODY_REMOTE_SPLIT/RUNNING。抓取和录像服务均停止；skip_mode_switch恢复false，抬升保留5cm。未追加开爪、复位或运动。
相机/aima/hal/sensor/rgbd_head_front/rgb_image，1280×720、10fps。正式原片197.9秒，操作片段64.7秒（grasp.mp4）；视频无音轨。原片保留在机器人~/.local/state/x2-grasp/grasp-video-20260929-204919/recording/camera.avi。
详见[录像及报告](diagnostics/grasp-video-20260929-204919/REPORT.md)。
