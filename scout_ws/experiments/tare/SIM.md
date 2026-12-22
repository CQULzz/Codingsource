# 原版 TARE 选点接 Scout 导航

本实验仅替换探索选点。上游 [TARE b6760adb](https://github.com/caochao39/tare_planner/tree/b6760adb4280b379567c76f4e684ce628e28ef71) 使用现有 ARM64 原版程序和两个 AEDE 地形进程，保留各场景原版 YAML 与未声明的 `kUseFrontier`。依赖、来源和已知退出异常见 [原版复现](README.md)。Scout 侧沿用同一任务的一份 Engine、Mission 和 Roadmap，使用现有导航、仿真 3 m 固定先验及完整扫体检查。实验由 `COLCON_IGNORE` 隔离，默认启动与主安装均未改动。

**截至本轮只完成历史输入 CPU 复算和离线接口测试。** 未启动域 77、GPU 或新仿真。以下 39 秒试验入口供联合冻结和后续调度，尚无车辆执行、目标到达或闭环覆盖收益证据。

## 从扫描到本帧许可

1. [sim_stream.py](sim_stream.py) 核验场景、射线表、帧名、滚动点格式及连续时戳。轴心在底盘坐标为 (0.1725, 0, 0.84849) m，发射环半径 0.03498 m。第 n 扫的末戳为 n × 100 ms，原生输入采用上一末姿的扫描开始轴心及开始时戳，第一扫从已核对的场景起姿开始。雷达姿态与车体同向，扭转时考虑偏心速度。原始 XYZ 已在 map，直接保留，第四列填零仅用于承载 XYZI。Scout 按本扫末姿和末戳 HT 接入。该转换逐帧复现两份[历史 CDR](../../evidence/sim/tare_wire/README.md)的 F 与 wire 散列。
2. [sim_native.py](sim_native.py) 持有域 81 文件锁和独立 rclpy Context。启动前检查本机回环、域空闲、可执行文件和 YAML 散列，启动后检查读写者数量、参数及 12 m 初始化点。每帧只发布雷达里程和配准点云，等待两种同戳地形。第 5n 扫还要等齐 `way_point`、`local_path`、`global_path`、`runtime`、`runtime_breakdown` 与 `exploration_finish`。收到的墙钟顺序和输入上界写入 native.jsonl。原版内部回调和地形融合先后不可从外部证明。第 5n 扫前绝不读第 5n+1 扫的内容作决策。
3. [SimBridge.submit(cloud, odom, previous_feedback)](sim_bridge.py) 返回 `state, source_frame, valid_through, sensor_xyz, goal, index, stamp_ns, cloud_sha256, previous_feedback, reset, waiting_ms`。v1–4 为 `await_first`。本协议显式等待计算完成，v5 当帧可用至 v9，v10 替换。此前[真实 bag 回执适配](OFFLINE.md)的日志在 v5 地图处理后才收齐，须 v6 才使用，两种时序分开。PointStamped 缺少朝向，按原生输入轴心至路点的水平连线取航向，旋转轴心偏移并扣除得到底盘 XY。仅组内冻结，不把可视化路径下发。候选仅有原版本轮给出的一个点。无局部路径或水平退化时停驶。finish 保持停止，不自行生成返航目标。
4. [TareEngine](sim_bridge.py) 使用 baseline 搜索、full 更新和 progress 前缀。每张新图重新检查或重算，`verified_prefix` 只确认局部观察段。控制器报告段尾 `reached` 不代表已到达原版延伸目标。只有当前实姿和精确目标满足 Scout 的 `at_final_goal` 时清除该组。实际拒绝或故障时撤回路径，下一帧先发送一次独立 `reset_waypoint`，核对并排除原版额外回传的当前位置。然后等到下一完整五扫组。可能选到原来的点。禁止用 Scout 自动目标替补，禁止伪造下一帧里程。
5. [sim_planner.py](sim_planner.py) 在原生握手后创建唯一 `scout_planner`。先订阅 points 和执行状态，再创建路径、状态发布者以及 HT 和里程订阅者。按头戳凑齐三元组。控制回执只接受上一版、上一发令戳、对应 nav_ack_ns 且本帧实体读回在场的事件。同戳 stopped 仅记账。自 v2 起，即使前一版发出空路径，三元组齐备后仍须等待该版本唯一的下一实体读回。前一扫无许可时另核对没有位移或转角，避免把停驶回执当成失败重选。实姿按 XY 和归一化角差的联合误差小于 2×10⁻⁷ 核对。沿用 Planner.publish 和 Planner.reject，拒绝发空路径。出现丢帧、异常、超时或部分六回执时终止本轮，已有当前输入时尝试发空路径和 input_rejected，试验按不完整处理。
6. 每组原生等待上限 45 墙秒，重选回执上限 8 秒，规划器自首个本帧输入起用 105 秒截止检查，控制器最终保护为 120 秒。原生计算慢时暂停仿真时间，不跳扫。没有 /cmd_vel、实车入口或第二个路径发布者。

## CPU 实测记录

| 归档和输出 | 完整输入 | 五扫组 | 等待 | 新核验前缀 | 余路重验 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Indoor CMU 预检](../../evidence/tare/sim_cpu02/summary.json) | 10 | 2 | 4 | 6 | 0 |
| [Indoor CMU](../../evidence/tare/sim_cpu82_01/summary.json) | 82 | 16 | 4 | 29 | 49 |
| [Indoor 含转向](../../evidence/tare/sim_turn64_01/summary.json) | 64 | 12 | 4 | 19 | 41 |
| [显式重选协议测试](../../evidence/tare/sim_reset10_01/summary.json) | 10 | 2 | 8 | 2 | 0 |

前两项使用同一档，10 帧预检不能作为额外独立样本。两份长档的尾部各有 2 和 4 个完整三元组，沿用上一组。后面缺 HT 的观测均未追加。两份长档均未出现自然导航拒绝，未使用原控制器的历史回执去确认新路线。协议测试在 v5 后显式请求重选，额外停止点 (0.2925, 0, 0.842646778) m 被排除，v6–9 等待，v10 得到下一计算目标。历史 [Tunnel 10 扫](../../evidence/tare/sim_tunnel10_01/summary.json) 用原版 tunnel.yaml 计算两组，缺同戳 HT，因此只留 proposals.jsonl，不做 Scout 通过判定。另有两份旧档各 41 组三维扫描与里程匹配，[复核记录](../../evidence/tare/sim_check.json)含两场全部 82 组 F 与 wire 匹配。

[重复性审计](../../evidence/tare/sim_variability.json)逐项区分原始 data 字节、去掉 PCL 填充并排序的 XYZI，以及强度大于 0.5 的碰撞点 XYZ 多重集合。两份长档从 v2 起 HT 已不同，原生输入在 v1–54 相同，v5 的原版路点已不同。相同三元组的两对短重复在 v5、v10 都给出不同路点，但每对相应的 Scout 首段相同。第一对在 v1 的扩展地形点数为 2065 和 9611，未记录排序摘要。第二对的两类地形原始 data 摘要均逐帧不同，排序后的普通地形 10 帧完全相同，排序后的扩展地形及碰撞点只在 v10 不同，碰撞点数分别为 7238 和 7381。外部收到的地形顺序在 v4、v6、v7 不同。原生 TARE 存在随机采样和异步回调，结果不能归因为单一因素。

在 scout_ws 下串行运行。以下前五条 bash 命令会建立本机域 81。其余检查只读本机档案，离线测试不新建 ROS 上下文。所有重跑标签应使用尚不存在的新名称。冻结历史审计脚本默认读取上表原始证据。

```bash
bash experiments/tare/sim_cpu.bash fresh_cmu --frames 82
bash experiments/tare/sim_cpu.bash fresh_turn --archive indoor_farwire01 --frames 64
bash experiments/tare/sim_cpu.bash fresh_reset --frames 10 --reset-probe
bash experiments/tare/sim_cpu.bash fresh_tunnel --legacy tunnel --frames 10
bash experiments/tare/sim_repeat.bash fresh_repeat
source /opt/ros/humble/setup.bash
source /mnt/data/lzz/Orin/workspace/sim_arm64/ros_overlay/install/local_setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/evidence/tare/launch_check"
export PYTHONPATH="$PWD/src/scout_navigation:$PWD/src/scout_perception:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
nice -n 15 python3 -B experiments/tare/sim_check.py
nice -n 15 python3 -B experiments/tare/sim_variability.py
nice -n 15 python3 -B experiments/tare/sim_contract.py
nice -n 15 python3 -B -m pytest -q -p no:cacheprovider experiments/tare/test_sim_bridge.py experiments/tare/test_waypoint_adapter.py
```

[本轮 16 项离线回归通过](../../evidence/tare/sim_contract_tests.txt)。离线预检在内存渲染仿真组的受限控制器和带记录钩子的规划器，并使用五张历史三元组实际调用带钩子的发布方法，消息仅送入进程内检查器。TARE 专场使用自己的 receipts.jsonl，兼容共同快照中的发布钩子，不将 TARE 当作四臂探索策略采样。

[接口检查记录](../../evidence/tare/sim_contract.json)来自 [sim_contract.py](sim_contract.py)。它对照旧档核验 10 帧 HT 和里程 CDR 的散列，将这 10 次 TARE 选点对应的 Path、动作和导航状态在内存重新编码，核对消息尺寸、原始 JSON、路径几何和许可。分别以 v1 等待、v5 通过的独立样本检查 Path 与状态的两种先后顺序和控制器锁止分支，共 8 例。锁止分支没有新运动或新执行反馈。旧档第 2 帧车体已移动，不能拼成 TARE 等待时的闭环轨迹。

另核对独立的 Indoor 门口旧档 v939–946。实体轨迹证实 8 次拒绝后均为零步。16 条同戳停驶反馈全部排除，只能从旁路核实 7 条下一帧反馈。旁路缺失 v947，不能用实体行补签。以上检查未启动 ROS 上下文，未执行新原生回放或仿真。脚本继承外层设备可见性，仅限制 BLAS 等 CPU 线程。

## 仿真组接入和终帧验收

必须使用[采集接口](../../evidence/sim/tunnel_120_capture/INTERFACE.md)约定的专用快照。仿真组负责持有域 77 跨试验锁，检查域 77 和 81 空闲、独立存储余量和源码散列，加载含 budget.py 的受限执行器、启动 scout_study_recorder 并管理封存和清退。该执行器的首次放行要求记录器已经订阅六个话题。原有主安装不具备 391 帧锁，实验启动文件会拒绝它。入口依赖本机 Humble、CycloneDDS、原有五包和 GPU 感知、仿真资产，以及 [TARE 运行依赖](README.md)。若实验脚本随快照复制，保持 scout_ws/experiments/tare 及 scout_ws/evidence/tare 的相对结构。原版三进程使用独立 81 域，严禁转发整个域。

[tare_control.py](../../evidence/sim/tunnel_120_capture/tare_control.py) 是 39 秒专场监管入口。沿用父快照的安装核验，单独核验场景资产和八件适配器。仿真组在获准窗口内启动，设置 SCOUT_SIM_OBSERVATION_LIMIT=391、SCOUT_SIM_TRACE_RECEIPTS=1 和独立 SCOUT_SIM_EVIDENCE。禁用重复 planner。令 ARM 表示本次专场根目录，TARE_LABEL 为与根目录同名的新标签。日志位于 ARM/bridge/evidence/tare/TARE_LABEL。以下命令仅核查本地资产与代码，需要在 scout_ws 下运行。

```bash
python3 -B evidence/sim/tunnel_120_capture/tare_control.py inspect "$PWD" --scene indoor
```

[supervisor.py](../../evidence/sim/tunnel_120_capture/supervisor.py) 中的 collect 和 seal 使用 bridge 分支。先收齐控制器和规划器各自的 terminal.json，经 verify_store 和 verify_receipts 核对原始 CDR 与控制链，再调用 `verify_bridge(out, root, count, frames, nav, sent)`。其中 out 为专场日志目录，root 为 ARM，count 为 391，frames 是 rejection_cdr.json 的 frames，nav 是 iter_commands 返回的有序状态，sent 是 published_feedback.jsonl 逐行解码的列表。TARE 使用 receipts.jsonl 替代四臂的 planning_order.jsonl。该检查逐版核对三份输入、实际读回、join、staged_before_publish、issued 和归档原文。封存前无需退出文件。封存后另核对 closed.json、exit.json 和 seal.chain.sha256，防止清退时证据发生变化。四臂的 run 入口仍按 1201 帧执行，不能直接传入 TARE。

- 默认 Indoor，亦可显式选择 tunnel。固定 cmu、flat、0.1 s 步进及 120 s 导航等待。原生桥先准备订阅者及初姿，不让上游在接入前丢首扫。控制器 v1 静止取得首张观测，v1–391 共 391 次 HT、里程和点云以及同戳导航状态和路径，v1–390 的回执分别对应下一实体步。v391 接收原版第 79 组第一扫，不产生 v395 输出。其状态和路径照常发布，控制器在接收前锁住后续发步。只累计 390 个区间即 39 秒。末帧 `executed_*` 描述此前的最后一步。
- evidence/tare/标签 下的 inputs.json、parameters.json、request.json、native.jsonl、decisions.jsonl、receipts.jsonl 与 terminal.json 依次用于核对程序与配置、源输入、原生组和额外停止回执、候选与路径、真实 CDR 摘要及反馈消费顺序、最后发布。每次 join 记录本次消费的反馈及三份原始 CDR 的摘要，issued 记录发令版本与动作。单次发布不代表已签收。仿真组独立保存 feedback/trajectory.jsonl、feedback/terminal.json、published_feedback.jsonl、两套 CDR 索引与 ZIP 和几何复核。控制器终回执绑定原始导航 JSON、散列、会话和完整轨迹。监管程序核验后封存，控制器再核实无新运动，完成 closed.json。规划器在 v391 后保持等待统一清退。
- 原生桥记录三个子进程 PID 和各自日志。SIGINT 和 SIGTERM 触发停止，等待中轮询取消标志，清退时对存活子进程先发 SIGINT，超时依次 terminate 和 kill，逐个 wait 并写 exit.json。上级应另核对组内全部 PID 及未残留进程。不能把退出非零等同未回收。两份长档均为 TARE 0、两地形 −6，SIGINT 后 rclcpp guard condition 上下文无效，全部已回收。显式重选试验普通地形退出 0，扩展地形 −6。保留全部异常供报告。sim_cpu01 因沙箱无法枚举 DDS 接口在建节点阶段失败，未启动子进程。
- [sim_live_check.py](sim_live_check.py) 只接收新闭环证据。关闭并封存之后执行下列命令。缺失或不匹配的签收、越界运动、组不全、重选归属错误或 CPU 档会被拒绝。它检查原生和控制链，仿真组的独立扫体、HT 复算、原始 CDR 归档与封存检查仍须单独完成。

```bash
python3 -B "$ARM/bridge/experiments/tare/sim_live_check.py" "$ARM/bridge/evidence/tare/$TARE_LABEL" "$ARM/feedback/terminal.json"
```
