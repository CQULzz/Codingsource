# Tunnel 和 TARE 专用试验采集接口

2026-12-19，供探索、导航、集成共同冻结前核对。旧的 tunnel_120_design/draft_plan.json 是早期估计，已被 [120 秒方案](../../../src/scout_exploration/TUNNEL120_PROPOSAL.md) 取代。未启动实跑，不改 79、已排 77 的 sensor 或前沿两臂。

* 每个新组从独立原点启动。Tunnel 依次 rate_path_ticks、approx_path_ticks、pair_path_ticks，再单列 frontier_nearest_ticks。N=1201，实体仿真戳 100000000 … 120100000000 ns。TARE 专场预留 N=391，末戳 39100000000 ns。均只计 N−1 个区间，v1 是静止初始观测。
* 组内 feedback/trajectory.jsonl 保留 N 行完整实体，首行没有 source_status，后续第 k+1 行的 source_status 为控制器实际收到的第 k 版原文解码对象，source_version、source_plan_ns、nav_ack_ns 对应 k。signed_m 与 turn_rad 为该次下发量，实体和 odom_xyyaw 是执行后读回，cloud_sha256 对应原始 PointCloud2.data。拒绝只能零步，超时或失配停机并另列不完整。
* feedback/terminal.json 为控制器专属签收，含 frames=N、intervals=N−1、stamp_ns=nav_ack_ns=source_plan_ns=N×100000000、source_version=N、source_status 原对象、source_status_raw 原字符串、source_status_sha256、entity_xyyaw、odom_xyyaw、motion_issued=false、locked=true、published_steps=N、path_poses、session、trajectory_sha256。最后一次许可仅取自该文件，不能用审计回调替代。vN 的 executed_* 可检查 vN−1→N 的实姿支持，vN 的新选择不能计为实际起步。控制器保持最后世界无步进，等外层核对成功并给出绑定本次会话、轨迹和末回执的封存回条后退出。
* 组根 rejection_cdr.zip 和 rejection_cdr.json 保存 N 组按实际 ns 时间戳归档的原始 /scout/ht 和 /scout/odom，沿用 [raw_pairs](../pair87_capture/packets.py) 的索引和格式。wire.zip 与 wire.json 另存 /scout/navigation_status、/scout/path、/scout/execution_status 和 /scout/actions 的原始 CDR，保留一戳多条执行反馈。audit.jsonl 是另一个订阅者的记录。旁路回调顺序不可认作规划器内部消费顺序。规划器侧还需在冻结快照接入消费处顺序记录，见 [旧档顺序验证](../tunnel_120_design/planning_order.py)。
* 每臂独立新目录建议预留 12 GiB，原始档软限 8 GiB，旁路不重复写点云，保留每扫实体记录的点云 SHA。首末检查之外复核每个版本的时间、授权、路径、到达、拒绝、支撑、原始消息和实体步进，再做独立网格扫体。缺失任何主证据必须保留尾缺，禁止补造面积和重跑挑结果。
* 门控仅装入专用快照的 execute_path.py。主仓、旧冻结件和既定两项 77 运行不变。外层需设置 SCOUT_SIM_OBSERVATION_LIMIT、SCOUT_SIM_TRACE_RECEIPTS=1 和独立 SCOUT_SIM_EVIDENCE。正式冻结与运行待调度确认。 

## 专用快照生成

消费处文件位于每个臂根目录 planning_order.jsonl，使用 SCOUT_STUDY_JOURNAL 指定该绝对路径。单线程事件 join 绑定输入 CDR 的 SHA，execution 保存原文与实际接纳结果，issued 保留稳定输出摘要及 study 字段。专用四臂的 study 调用 scout_exploration.study_record.snapshot 和 record。终态再逐项核对链、版本、实际已收执行反馈与控制器原稿，无缺口才计可复原。TARE 专场只复用预算和采集，另接桥回执。

正式冻结脚本须在归档前将原始 src/scout_sim/scripts/execute_path.py 内容替为 stage.render(原始路径)，src/scout_navigation/scout_navigation/node.py 内容替为 stage_planner.render(原始路径)，新增同包 trial_order.py。两项 render 的输入均须严格匹配已审阅基版散列，返回 Python 源码 bytes。只在未来独立冻结快照生成，不覆盖主工程。请与正式冻结清单一起收录此目录的运行与复核脚本和基版散列。现阶段仍在 CPU 自测，待预检通过后再冻结。

## 采集与封存顺序

冻结包应由探索组的 tunnel_study.py 负责生成。安装快照只运行其 instrumentation/supervisor.py 监管程序。verify-install 只核对普通安装及 checked.json。run 限制于本机域 77、指定 NVMe 根的全新 tunnel120_ 标签，并检查本臂顺序与上臂清退、安全状态。build.json、cmd.json、capture.json、result.json、sweep.json 和 released.json 对应必需运行记录。正式运行须另获调度放行。停止不依赖外部轮询最后一行，不按已测面积或连续拒绝截短。

1. 控制器在发出第 N 个物理步前锁死后续发布。先发布本帧实姿、点云和上一动作的执行反馈，再接收本版 Path 与导航状态。末版没有新 tracking、reached 或超时零步。每个动作只用一次真实授权，每一拒绝只允许零步。执行端所有公开反馈同序保存到 feedback/published_feedback.jsonl。末版再读一次 Gazebo 终姿，写盘和原子发布 feedback/terminal.json。
2. 序号绑定原始 CDR 与接收墙钟。末戳以所有六话题、控制器实际发布事件数、规划器实际消费事件数和未丢失的完整 CDR 为准。独立校验每版路径动作词、控制许可、反馈原文、实姿、控制效果和终态，逐版校验规划器日志链和输入消息散列。所有索引、文件和回执完成后才允许写 feedback/seal.json。控制器读取该文件，再核一次物理实姿和时钟，写 feedback/closed.json 后正常退出。若未收到签收或校验失败则锁存停止，保留不完整目录和失败原因。异常清退不伪造已释放。
3. 仅在启动与正常退出的五个实际 PID 逐项相符、已不在 /proc 后生成释放凭据。独立扫体与先验、实测支撑判据另列。实跑的资产、代码、参数与完整性仍由独立评分程序检查。过期先验和硬障、无支撑分项保留，以免把过期先验误报为硬障。

### TARE 特殊入口

tare_control.py inspect 只检查项目代码、Indoor 或 Tunnel 资产、原版二进制、YAML 及上游地形配置散列。未来另行冻结 TARE 清单，含 checked 与 tare，前者为经核准的同一五包普通安装，后者为本次 inspect 输出。必须另给独占时段。run 在批准的新 tare39_ 目录内只复制八个项目适配器脚本，保留相对目录层级，使用专用绝对路径 sim_tare.launch.py。持有域 77 与原域 81 文件锁，原生桥在域 81 独立检查参与者。双域无硬件控制和全域转发。调用 sim_live_check.verify_bridge 对应桥目录的 receipts.jsonl，原生 391 帧三元组和发令记录替代四臂的规划器顺序链。新原生签收、独立控制签收和 3 个原生 PID 均另验。地形进程非零退出与未回收分开报告。普通四臂入口不会自行启动 TARE。

## 离线证据

- [计数和错戳保护](budget_test.json)对旧 Indoor 三段前缀核对计步、拒绝、锁存和归档覆盖保护。[控制回调](transport_test.json)将存档的原始 Path 和导航状态按两种到达顺序交给新闸门及原控制律。61 读回时前 60 动作与原档一致，末版没有新发令。按 62 读回时第 61 动作也一致，因旧档末图缺失按未完成处理，未产生替代回执。两项均为组件验算，不是新闭环或有效终态签收。
- [原始包](packet_store_test.json)对 61 份同戳原档逐字节验算，并保留 125 条执行事件。第 62 份旧档、损坏索引、重复或缺包不能通过正式检查。旧档没有动作话题，单独用已留存的动作元数据测试编解码。[独立控制复核](receipts_test.json)另验证 61 次路径跟踪、八次历史拒绝和终态格式。
- [规划器记录](order_test.json)从旧 Tunnel 实测重放四个独立历史。各策略 v1–21 与旧路径一致，v22 与旧策略路径首次分歧，每组在该版停止。检查 88 个事件、44 次反馈消费和日志尾截断。这是旧输入下的候选与记录检查，不能证明当年回调次序，也不能把旧图当作这四种策略的实跑结果。
