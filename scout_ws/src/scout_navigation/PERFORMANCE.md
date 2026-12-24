# Scout 导航提速与复测

## 2026 年 12 月 24 日全程回放与闭环

在同一台 Jetson AGX Orin 上对照 [b304e37](https://github.com/CQULzz/Codingsource/commit/b304e370ce6e356dd4e8389f2de30b90a28c4906) 的已安装优化版。ROS 2 Humble，CycloneDDS，关闭 RViz，OpenMP 与 OpenBLAS 各一个线程，原始权重、FP32、4 cm、八方向和规划门限不变。运行中不切换功耗模式。每个版本独立启动，按顺序运行。以下表格的默认方式用一组前后对照，另列可选调度复测。机器负载、缓存及温度会影响单次数字。

| 测量点 | b304e37 | 本轮 | 口径 |
|---|---:|---:|---|
| 十月 358 帧，感知端收到同戳回执 | 2.350 Hz | **4.073 Hz** | 默认串行，+73.3% |
| 十月 358 帧，独立订阅端收到导航状态 | 2.350 Hz | 4.072 Hz | 默认串行 |
| Indoor 短程，Gazebo 实体回读 | 2.552 Hz | **3.194 Hz** | 63 次实体回读，+25.1% |
| Indoor 短程，独立订阅端收到导航状态 | 2.553 Hz | 3.189 Hz | 62 个已执行间隔 |

频率用第 4 个样本到末样本之间的实际间隔数除以墙钟时间。前三帧仍核对内容。十月两轮各 358 次同戳回执，每个受检话题均匹配，其中目标在锁定后才开始，共 339 条。导航状态有 197 帧 `unsupported_pose`、153 帧 `unsafe_ingress`、3 帧 `no_verified_hub`、3 帧 `verified` 和 2 帧 `hybrid_budget`。拒绝和搜索超预算均参与统计。回放用固定录制轨迹，未控制车辆。

| 十月每帧耗时 | 旧中位数 | 新中位数 | 旧 P95 | 新 P95 | 新最大值 |
|---|---:|---:|---:|---:|---:|
| 感知计算 | 172.83 ms | 110.50 ms | 194.29 ms | 124.61 ms | 141.88 ms |
| 原始消息处理开始至感知发布完成 | 201.68 ms | 141.66 ms | 227.22 ms | 156.65 ms | 174.63 ms |
| 导航地图更新和规划 | 177.96 ms | 59.60 ms | 253.35 ms | 99.98 ms | 283.60 ms |
| 原始消息处理开始至同戳回执 | 423.41 ms | 235.94 ms | 514.70 ms | 284.10 ms | 450.03 ms |

### 单帧时间花在哪里

按同一批 355 帧的**均值**拆分默认回放的处理至回执时间。旧版 415.47 ms，新版 237.70 ms。累计计时相减得到分项，单独的中位数不能相加。

| 项目 | 旧均值 | 新均值 | 新占比 |
|---|---:|---:|---:|
| 高程融合、筛选和上下文 | 80.66 ms | 35.04 ms | 14.7% |
| HT8 方向推理与输出检查 | 77.63 ms | 67.87 ms | 28.6% |
| 感知内其他工作，含回传与统计 | 14.26 ms | 7.81 ms | 3.3% |
| 输入解码、消息构造和发布等 | 29.61 ms | 30.20 ms | 12.7% |
| 导航建图、接入和路网更新 | 168.03 ms | 60.35 ms | 25.4% |
| 规划 | 2.29 ms | 2.58 ms | 1.1% |
| 未单独计时的余额，含消息传输、配对与导航输出 | 42.98 ms | 33.85 ms | 14.2% |

尾差来自四舍五入。HT8 结构与权重未改，不能将该列的波动解释为网络本身加速。十月多数帧未通过接入或起止姿态检查，规划均值不能外推给探索和长程返航。感知计时细节见[感知对照](../scout_perception/PERFORMANCE.md)。

### 同步闭环

短程采用 `pair_path_ticks`，仿真时间 3 秒触发返航。第 31 帧切换，第 61 帧停稳。两轮前 62 个受控间隔的导航结果、动作、点云摘要与 63 个实体回读去除时钟耗时后逐一相同。两轮退出时均未收到第 63 帧的新导航结果，该帧没有后续控制。总路程 2.32 m，倒行 1.16 m，回到初姿，实测面积 32.7056 m²。新版独立检查 178 个扫体区间、2,148 个地面探针未见异常。此短程未离开起点先验。

**长程返航。** 另行运行 `pair_path_ticks`、`return_after_s:=30` 和 `return_profile:=detour`。第 301 帧在 (10.20, −1.92, 0) 处开始返航。第 380 和 410 帧选中两个局部站，第 482 帧重新得到回原点的完整路径。第 745、746 次实体回读均确认回到初姿并静止。共 746 次实体回读、745 个有同戳授权的控制间隔。第 746 次没有后续动作，不计入授权数。

| 阶段 | 计时间隔 | 实体回读频率 | 平均间隔 | 中位间隔 | P95 | 最长间隔 |
|---|---:|---:|---:|---:|---:|---:|
| 去程，第 4 至 300 版 | 297 | 2.671 Hz | 374.34 ms | 364.47 ms | 458.28 ms | 842.85 ms |
| 返程，第 301 至 745 版 | 445 | 2.305 Hz | 433.79 ms | 424.51 ms | 520.44 ms | 759.14 ms |
| 合计 | 742 | 2.439 Hz | 409.99 ms | 399.76 ms | 514.89 ms | 842.85 ms |

每步推进 100 ms 仿真时间，计时的 742 个间隔均超过这个时长。长程吞吐量以实体回读为准。下表按区间平均耗时核算，占比以全程平均间隔为分母。

| 项目 | 去程均值 | 返程均值 | 全程均值 | 全程占比 |
|---|---:|---:|---:|---:|
| 高程融合、筛选和上下文 | 32.32 ms | 31.05 ms | 31.56 ms | 7.7% |
| HT8 方向推理与输出检查 | 71.75 ms | 73.55 ms | 72.83 ms | 17.8% |
| 感知计算的其他部分 | 8.69 ms | 8.50 ms | 8.58 ms | 2.1% |
| 感知输入和发布等 | 26.46 ms | 25.42 ms | 25.84 ms | 6.3% |
| 导航地图、接入与路网 | 74.44 ms | 103.48 ms | 91.86 ms | 22.4% |
| 规划 | 17.25 ms | 28.30 ms | 23.88 ms | 5.8% |
| 其他环节合计 | 143.42 ms | 163.47 ms | 155.45 ms | 37.9% |

用本次主机日志时间戳进一步拆分其余 155.45 ms。实体回读至感知开始约 15.16 ms。感知发布日志至导航输出日志扣除地图与规划计时后约 48.10 ms。导航输出日志至下一次实体回读约 92.19 ms。这些间隔包含仿真推进、传感器生成、ROS 传输与配对、导航输出、控制和等待，不能归给单个模块。预热后最长的第 196 个间隔用时 842.85 ms，其中规划占 455.48 ms。长程未对 b304e37 作同条件配对。

路程 22.6932 m，倒行 8.6999 m，去重实测面积从 3.8112 增至 95.9392 m²。按 0.97 m × 0.74 m 包络计算，338 个完整平移区间处于起点 3 m 圈外，计入跨界区间的圈外部分共 15.0451 m。另用 0.93 m × 0.70 m 包络独立核对场景，2,785 个扫体区间、33,432 个支撑探针未见异常。与早期封存轨迹 `detour01_return_indoor_30_01` 逐一核对，746 次实体回读的位姿、点云摘要、动作和对应的 745 次授权去除计时后相同。仍使用起点先验。未检验轮地接触、制动或实车安全，也未达到稳定 10 Hz。

### 可选连续回放

连续的同步录制回放可设置 `overlap_replay:=true`。它让单个后台线程持有录制游标、GPU 管线和独立地图。在导航处理当前帧时，最多准备下一帧。主线程确认当前同戳回执后才会发布下一帧的时钟、TF、里程、点云和地图。缺回执或退出时丢弃未发布内容。逐帧步进、异步回放和仿真均不使用该模式，默认关闭。

| 十月实录 | 同戳回执频率 | 独立导航订阅频率 | 处理至回执中位数 | P95 | 最大值 |
|---|---:|---:|---:|---:|---:|
| 第 1 次 | 6.599 Hz | 6.599 Hz | 237.87 ms | 293.16 ms | 551.72 ms |
| 第 2 次 | 6.514 Hz | 6.514 Hz | 239.65 ms | 294.58 ms | 534.84 ms |

两次均跑至文件末尾，各有 358 帧同戳回执和 339 条已锁定目标消息。对照旧版，所有受检话题的记录摘要、次序和非计时结果均匹配。预取把两帧的部分处理时间重叠起来，单帧延迟包含等待发布的时间。这些频率只代表录制回放吞吐量，不能用来估计闭环控制周期。

调试阶段的首次预取试验收齐 358 次回执，但独立记录器缺第 80 帧点云，未计入上表。此后只在预取模式将点云、高程和里程发布深度调为 8，与同步 HT 一致。有限队列在过载时仍可能漏记，复测要检查日志的完整性。

### 实现和回退

- 可选的 [C++17 扩展](native/grid_ops.cpp)处理十字净空排名、跨图块狭口、停车足迹和旧低分合并。默认 `SCOUT_GRID_BACKEND=auto`。扩展未编译时走 Python，`native` 要求加载成功，`python` 强制走 Python。启动日志显示实际后端。设置后重新启动节点。
- 复用几何前逐位核对直接测量、占据否决和支撑。图块有变化时，只有候选所在的 16 × 16 格分块及其八邻块的证据都未变，才保留该候选整组朝向均被拒绝的记录。停车模板最大偏移由编码时检查。成功停车、移动和转向不跨版复用。每版仍检查风险、低分和方向。沿原跨度顺序保留首个拒绝格。
- 连续扫体使用原双精度矩形和原采样间隔。接入候选保留前十名边界的同分同姿态项，拆分长转向后再按原动作顺序排序。ROS 发布前仍先检查整批消息，Humble 发布端复用预检得到的 CDR 字节。
- 用空间分桶排除确定在访问半径之外的点，保留原距离比较。候选到达朝向按相对位移和本版允许朝向缓存。单线程发布器复用轨迹中不可变的公共前缀，投影高度或前缀改变时重建，所有嵌套时间戳逐帧更新。

### 固定输入下的导航计算

| 输入 | 核对帧数 | 中位数，旧 → 新 | 降幅 | P95，旧 → 新 |
|---|---:|---:|---:|---:|
| 十月实录 | 358 | 179.44 → 55.80 ms | 68.9% | 267.85 → 116.71 ms |
| 九月实录 | 64 | 88.35 → 44.52 ms | 49.6% | 216.89 → 160.97 ms |
| Indoor 固定轨迹 | 82 | 101.30 → 57.79 ms | 42.9% | 117.11 → 63.18 ms |

[离线程序](test/compare_navigation.py)在同一批输入上交替运行两个独立的 Engine。用墙钟计量 `ingest` 和 `plan`，不含磁盘、解码、感知、ROS 通信与比对。每组前三帧仅参加一致性核验。两份实录采用自动目标，Indoor 固定目标为 `3.2,0,0` 且启用原仿真先验。**504/504 帧匹配**，包含非计时状态、动作、路径、接入、候选、路网、低分历史和动作缓存的插入顺序、地图证据、已评分字节和已驶足迹，还比较了两类占据图、轨迹、路径和标记的 CDR 字节。

### 如何复测

按[交接手册](../../../HANDOFF.md)配置模型、录制、仿真资产和 ROS 依赖。对照的两个版本各用独立构建和安装目录，避免把本轮扩展带入旧版。先在相应仓库根目录执行 `./scout build`。以下命令只加载可信的 b304e37。浅克隆需先取得该提交。

**离线导航。** `SEPTEMBER_HT` 指向九月 `frame_*.npz` 目录，`OCTOBER_HT` 指向含逐帧编号子目录的目录，每个子目录有成对的 `ht.cdr` 与 `odom.cdr`。`INDOOR_OBS` 指向已关闭的 `indoor_farwirecmu01/observations` 目录。三个目录均来自外部实验档案。

```bash
source /opt/ros/humble/setup.bash
source scout_ws/install/local_setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 SCOUT_GRID_BACKEND=native
REF=$(mktemp -d)
git archive b304e370ce6e356dd4e8389f2de30b90a28c4906:scout_ws/src/scout_navigation/scout_navigation | tar -x -C "$REF"
TEST=scout_ws/src/scout_navigation/test
python3 -B -m pytest -q -rs "$TEST/test_grid_backend.py" "$TEST/test_display_cost.py" "$TEST/test_ros_rates.py"
python3 -B "$TEST/compare_navigation.py" sim "$INDOOR_OBS" --reference "$REF" --check-messages --frames 82 --goal 3.2,0,0
python3 -B "$TEST/compare_navigation.py" cdr "$OCTOBER_HT" --reference "$REF" --check-messages --frames 358
python3 -B "$TEST/compare_navigation.py" npz "$SEPTEMBER_HT" --reference "$REF" --check-messages --frames 64
```

**ROS 2 回放和仿真。** 每版在干净终端执行一次，记录两个 `OUT` 的绝对路径。按交接手册设置 `HT` 和 `BAG`。确保回放域 97 和仿真域 77 空闲。首帧会加载模型和编译 CUDA 代码。各轮顺序执行，关闭 RViz。仿真开始后，另开终端观察 `exploration-sim/trajectory.jsonl`，确认返抵初姿、最终到达且至少已有 63 次实体回读后按 Ctrl+C，等节点正常退出。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 SCOUT_SIM_TRACE_RECEIPTS=1
OUT=$(mktemp -d)
echo "$OUT"
./scout replay recording:=october domain_id:=97 weights:="$HT" bag:="$BAG" \
  rviz:=false hold:=false max_frames:=358 record:="$OUT/replay.jsonl" >"$OUT/replay.log" 2>&1
./scout exploration scene:=indoor policy:=pair_path_ticks return_after_s:=3 weights:="$HT" \
  rviz:=false record:="$OUT/exploration.jsonl" sim_record_dir:="$OUT/exploration-sim" >"$OUT/exploration.log" 2>&1
./scout audit --mode return --events "$OUT/exploration.jsonl" --trajectory "$OUT/exploration-sim/trajectory.jsonl"
python3 -B scout_ws/src/scout_sim/scripts/check_sweep.py "$OUT/exploration-sim/gazebo_mesh.f64" "$OUT/exploration-sim/trajectory.jsonl"
```

**可选预取。** 在新版根目录用另一个新目录运行到文件末尾。不要加步进参数。复现上面两轮时分别保留输出。

```bash
JOINT=$(mktemp -d)
echo "$JOINT"
./scout replay recording:=october domain_id:=97 weights:="$HT" bag:="$BAG" \
  rviz:=false hold:=false max_frames:=0 overlap_replay:=true \
  record:="$JOINT/replay.jsonl" >"$JOINT/replay.log" 2>&1
```

**核对。** 在新版根目录将 `BEFORE`、`AFTER` 设为两版的 `OUT`。连续回放要求完整 358 帧。仿真只比两轮共同执行的 62 个间隔和 63 次实体回读。脚本会在缺失、重复、错戳或结果不一致时报错。长程使用交接手册的 `return_after_s:=30 return_profile:=detour` 命令和 `--require-outside-prior` 审计。

```bash
TEST=scout_ws/src/scout_navigation/test
python3 -B "$TEST/compare_ros_rates.py" replay "$BEFORE" "$AFTER" --frames 358 --complete-replay
python3 -B "$TEST/compare_ros_rates.py" replay "$BEFORE" "$JOINT" --frames 358 --complete-replay
python3 -B "$TEST/compare_ros_rates.py" exploration "$BEFORE" "$AFTER" --frames 62 --check-topics
```

**只有一轮日志时。** 去掉第二个目录参数即可输出一份报告。`observed` 是观测数量，不代表与其他版本一致。将上面仿真命令的 `return_after_s:=3` 改为 `return_after_s:=30 return_profile:=detour` 可采集长程数据，保留相同文件名。先执行 `./scout audit --mode return`，再把 `--frames` 设为本次实际的 `controlled_intervals`。将 `LONG` 设为该轮的输出目录。下例按本次长程的 745 个区间统计。

```bash
python3 -B "$TEST/compare_ros_rates.py" replay "$AFTER" --frames 358 --complete-replay
python3 -B "$TEST/compare_ros_rates.py" exploration "$LONG" --frames 745 --check-topics
```

回放的 `report.mean_latency_breakdown` 以单帧处理至回执的时间为分母。仿真的 `report.simulation.overall` 和 `report.simulation.phases` 分别统计全程和各阶段。`mean_period_breakdown` 以连续实体回读的墙钟间隔为分母。第 k 次规划授权第 k 到 k+1 次实体回读之间的动作，按第 k 次规划的 `handoff.phase` 归类。`within_sim_step` 统计实际耗时未超过相应仿真时长的区间数。未标明阶段的输入归为 `unclassified`。

---

## 历史记录 · bf73a79 至 b304e37

以下是早期 22 帧回放与 194 帧导航配对。测试窗口较短，不与上面的 358 帧结果合并。

2026-12-24 在同一台 Jetson AGX Orin 上，对照[上一版 bf73a79](https://github.com/CQULzz/Codingsource/commit/bf73a7982aa8d7fa71673635b602863f9ffaf429)。两个版本均使用默认优化版感知、ROS 2 Humble、原始模型及相同启动参数。关闭 RViz，限制 OpenBLAS 和 OpenMP 各用一个线程。未连接实车。

### 实际 ROS 2 频率

| 观察位置 | 旧版 | 新版 | 变化 |
|---|---:|---:|---:|
| 十月实录，感知节点收到同戳导航回执 | 2.61 Hz | 3.42 Hz | +30.9% |
| 十月实录，独立订阅端收到导航状态 | 2.61 Hz | 3.41 Hz | +30.7% |
| Indoor 探索返航，独立订阅端收到导航状态 | 2.29 Hz | 2.62 Hz | +14.5% |
| Indoor 探索返航，Gazebo 实体回读 | 2.29 Hz | 2.62 Hz | +14.1% |

频率按首末墙钟时刻间的间隔数除以经过时间。前三帧只核对结果。十月用第 4 至 22 帧，Indoor 用第 4 至 62 个导航状态及第 4 至 63 个实体回读。每版各跑一次，先旧后新。设备负载和热状态会影响结果，不能把这一次的频率增幅全算在导航上。感知代码本轮未改，十月感知管线耗时中位数仍从 159.35 ms 波动至 140.76 ms，Indoor 从 142.81 ms 到 136.22 ms。当前尚未稳定达到 10 Hz。

| 单帧耗时 | 旧版中位数 | 新版中位数 | 旧版 P95 | 新版 P95 |
|---|---:|---:|---:|---:|
| 十月，从开始处理输入到收到同戳回执 | 289.76 ms | 253.31 ms | 675.63 ms | 417.99 ms |
| 十月，导航建图与规划之和 | 62.76 ms | 56.02 ms | 456.34 ms | 223.44 ms |
| Indoor，导航建图与规划之和 | 123.84 ms | 93.00 ms | 177.99 ms | 101.54 ms |

十月 22 个导航状态、Indoor 62 个导航状态和 63 个实体回读在去除墙钟和耗时字段后逐条一致，含控制器收到的上一版授权、车辆姿态、动作和点云摘要。十月回放没有底盘控制。Indoor 使用 `pair_path_ticks`，首次观测后 3 秒仿真时间切换返航。第 31 帧切换，第 61 帧确认停稳，62 个控制间隔均有同戳授权。总路程 2.32 m，倒行 1.16 m，最终位置与朝向均为零。两轮的第 63 帧均无下一个控制间隔，退出时均未收到该帧导航状态。

两轮返航审计均通过。独立扫体核对每轮 178 个区间、2,148 个地面探针，未出现报警。短程任务全程在 3 m 起始先验圈内，未验证轮地接触动力学。启动、首次 CUDA 编译、退出时间未计入稳态频率。新版 Indoor 预热后仍有单帧导航耗时 428.8 ms，不能按平均频率保证控制期限。

### 相同输入下的导航计算

[配对程序](test/compare_navigation.py)使用两个独立 Engine，按帧交替先后顺序，读取同一组已录制 HT 地图和里程。计时包括 `ingest` 和 `plan`，排除磁盘、解码、感知、ROS 传输和结果比较。每组前三帧参与校验，计时从第四帧开始。下表取安装包复测结果。

| 输入 | 帧数 | 中位数，旧 → 新 | 降幅 | P95，旧 → 新 |
|---|---:|---:|---:|---:|
| 九月实录 16_40_20 | 64 | 138.76 → 85.11 ms | 38.7% | 460.85 → 203.49 ms |
| 十月实录 17_00_43 | 48 | 116.47 → 78.73 ms | 32.4% | 490.76 → 268.93 ms |
| Indoor 固定轨迹 indoor_farwirecmu01 | 82 | 151.65 → 97.34 ms | 35.8% | 193.69 → 109.37 ms |

194 帧全部匹配。比较内容包括非计时状态、完整路径、动作串、接入段、路网候选顺序与边、低分历史、当前版已检查动作及已驶足迹。拒绝也计入，九月与十月分别有 40 帧和 28 帧接入未通过。实录采用自动目标，Indoor 用 `3.2,0,0` 及原仿真先验。这组固定输入只能说明计算差异，无法验证闭环到达或安全性。

### 实现边界

- 按地图版本把局部支撑和直测格分开打包，整车掩码一次检查全部格子。缺少图块按无证据处理。拒绝时按原有顺序恢复首个缺格及原因，每个方向门仍读取当版证据。
- 只提前排除尺寸不符且完全位于图块内部的连续区间。触及图块边缘的片段先合并，随后再判断宽度。保留原有狭口和候选顺序。
- 使用双精度数组计算连续姿态的封闭矩形，转向时先合并覆盖格。保留全部采样角、几何余量和边界容差。跨帧仅复用相对几何及固定动作价格。
- 直线段按步数乘以单步整数纳秒，转向仍逐动作计价后复用。每个候选的碰撞检查、评分、排序及搜索预算保留。分辨率、方向阈值、先验区域和逐帧回执要求均未变。
