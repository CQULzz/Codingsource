# Indoor 同信息闭环试验

**检验问题**　在同一控制模型、沿途去重和重规划规则下，对预计抵达状态的后继做有向搜索和扫体核验，能否比单步重选及几何近似提高实测覆盖曲线面积？只在同一起点各运行一次，结果限于本场景。先比较各组实际动作首次分歧，再解释差值。若没有分歧、没有后继提案或核验组未胜过两组对照，均不得据此声称覆盖改善。[文献与两个反例](RELATED_WORK.md)区分沿途积分的既有先例、同轨影子排序与实际运动。

## 冻结条件

- 使用同一份五包普通安装、原始 GPU 感知、Indoor 原点 (0,0,0)、固定半径 3 m 先验、CMU 时间方差、平地版、基线路网和同一执行器。无 RViz、外部指定目标或控制输入。每臂独立重启仿真，固定顺序为 `rate_path_ticks`、`approx_path_ticks`、`pair_path_ticks`。只调整策略名和输出路径。
- 首段沿用导航与探索的 4 个位置、每个至多 2 个朝向、真实位姿接入与扫体门槛。首段搜索每请求至多 12 条新边，1 次 Hybrid 调用、120 次 Hybrid 展开、600 次路网 A* 展开。原始首站仍以站点代理提名。若实测枢纽无解，三组共用可逆的先验内临时平移，不给启动动作增加假想后继。对常规首站，忽略距离不超过 0.32 m 或名义下界超过 15 秒的后继，按两站端点预测并集除以代价下界预排，同分按首段序号、目标元组升序，取至多 6 项。这个有限名单可能遗漏沿途收益较高的路线。
- 三组都记录提案。单步只排首段。近似对每个提案取名义最廉价的几何基元串，按动作字典序破同分，不核验第二段。核验组从首段回放的终姿、终挡按同一预算逐项调用有向规划器。后继在首段完成后的图与运动检查缓存副本上共用查询，不回写任务。后两组允许单站胜出。两者的差异包括核验和另找路线，不能单归因于拒绝某个动作。
- 都在当前地图沿预计平移回读位置按 96 条全周射线取首个未知边界，跨位置和站点去重，过滤根位置，启动时另扣原地可见集。沿途代理格不计实测。时间含连续接入、逐动作按 0.06 m 或 0.12 rad 上限向上取整、每站 1 帧确认，总计至多 150 × 100 ms。先按并集格数除以总控制时间降序，依次按首段短、最小裕量大、终姿元组小、单站优先破同分，余者保留提案顺序。实际只发首段，每帧校验剩余动作，到达或失效按新观测重选。运动/回执同步等待不超过 120 秒墙钟，计算耗时另报。
- 实体预算 390 个 100 ms 回读，首个为起始观测。只读第 2 至 390 个实体回读随附的 389 条上一步同戳导航回执，独立审计器漏收另报。**主指标**为 v1 至 v389 的累计实测地面面积梯形积分，直接测得的唯一格数乘 0.0016 m²。无 v390 面积外推。报告终值、墙钟、倒车、共线重走、转角、最长无增长或无运动、到达误差、停滞、撤边及后继兑现。首站未达或尚无下一次选择不计未兑现。实体动作截至 v390，独立场景网格复核扫体。未完成、缺回执、扫体冲突、没有可比前缀及持平均保留，不挑选重跑结果。
- 新选择通过 `decision_version == version` 识别。每次选中时的 `exploration_choice.route_audit` 有 `menu.first` 的 [终姿含挡、动作串、裕量、帧数、沿途代理数]，`menu.proposed` 的 [首段序号、后继目标] 及 `ordered` 的 [序号、后继或空、总帧数、并集格数、后继设想动作或空]。`verified_continuations` 是运动核验通过数，`verified_in_budget` 再筛控制预算。比较分歧前的完整首段名单、排序、提案、控制回执、点云摘要、实姿和有效地图摘要。哈希只含任务有效掩码、获准八方向分数及关联历史，不代表完整原始传感张量。没有选中的帧仅有状态、失败原因和查询数，遇到这类未能核对菜单的前缀即标为不可归因。分叉后各自按本车观测重规划。

## 离线预检

在 `scout_ws` 内执行。预检直接重放无损 87 对已有 HT 与同戳里程。原轨迹归属旧 `pair`，其他选择均为当前快照的条件排序。不会启动 ROS 节点或 GPU。下述 `freeze` 产生一份新快照，仅在需要新实验时使用。已封存的试验直接用原快照，避免与变化中的工作树混用。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
scripts=src/scout_exploration/test
nice -n 15 python3 -B "$scripts/preflight_study.py" evidence/sim/pair87_capture/frozen87
python3 -B "$scripts/path_ticks_study.py" freeze evidence/exploration/path_ticks_study_new
```

## 构建与交接

仿真组在新的 Humble 终端使用以下命令。已有通过 `check-install` 的冻结构建可以直接复用。每次试验用新目录，严禁覆盖已经运行的组。构建时不加载其他 Scout overlay。启动前协调空闲的 GPU 与本机域 77。仅显式 `run` 启动本机 Gazebo。每组自动停止，需确认域已释放再启动下一组，出现异常保留目录及日志。构建目录只存软件与锁，实跑输出统一留在仿真证据目录。

```bash
source /opt/ros/humble/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export CCACHE_DISABLE=1 CMAKE_BUILD_PARALLEL_LEVEL=2 CXX=/usr/bin/g++ CC=/usr/bin/gcc
study="$PWD/evidence/exploration/path_ticks_study"
trial="$(mktemp -d "$PWD/evidence/sim/path_ticks.XXXXXXXX")"
build="$(mktemp -d /tmp/scout_path_ticks.XXXXXXXX)"
tar -xzf "$study/src.tar.gz" -C "$build"
(cd "$build" && sha256sum --check --quiet "$study/sources.sha256" && colcon build --base-paths src --parallel-workers 2)
source "$build/install/local_setup.bash"
scripts="$build/src/scout_exploration/test"
python3 -B "$scripts/path_ticks_study.py" check-install "$study"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export SCOUT_CACHE_DIR="$trial/cache" ROS_HOME="$trial/ros" ROS_LOG_DIR="$trial/ros/log"
python3 -B "$scripts/path_ticks_study.py" run "$study" "$trial" rate_path_ticks
python3 -B "$scripts/path_ticks_study.py" run "$study" "$trial" approx_path_ticks
python3 -B "$scripts/path_ticks_study.py" run "$study" "$trial" pair_path_ticks
python3 -B "$scripts/compare_study.py" "$study" "$trial" > "$trial/comparison.json"
```

`compare_study.py` 仅离线读档。若有组缺失或不完整则列出失败，并跳过三组差值；扫体异常单列并返回非零。不得把未兑现的预测或某组未发起后继查询视为实测收益。此试验不能代替多起点、多地图的独立重复。
