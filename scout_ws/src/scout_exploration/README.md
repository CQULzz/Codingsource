# Scout 探索决策

与导航在同一 Python 进程中运行。复用 `scout_navigation` 已移植的 [Explorer 全周射线与可见集](../scout_navigation/scout_navigation/explore.py)、路网和整车核验。传入已接收 HT 的同一份 `Mission` 和 `Roadmap`。调用者先核验连续实姿接入，串行进行地图更新、规划与反馈。无需单独的 ROS 节点。

```python
from scout_exploration import coverage, decide, report

counts = coverage(mission)    # 可在每次 ingest 后调用，包括接入被拒的帧
d = decide(mission, graph)    # 导航 Engine(mode="exploration") 已调用此接口
if d["plan"] is not None:
    route = d["plan"]          # graph.plan 的首段原样返回，交由导航复核与执行
    target = d["choice"]["end"]  # (ix, iy, heading_id, 预计终挡)
# 执行器确实返回终态时，传入当时下发的 d
# report(mission, d, "reached")  # 或 "failed"、"stalled"、"invalidated"
```

## 调用和结果

`decide(mission, graph, *, policy="pair", budget_ns=15_000_000_000, sense_ns=100_000_000, shortlist=4, heading_options=2, max_continuations=6, plan_limits=None, bridge=None, route_audit=False)`。

| 策略 | 同一批经过导航核验的首段如何排序 |
| --- | --- |
| `nearest` | 名义到达及观测时间最短 |
| `gain` | 首站预测新增格数最多 |
| `rate` | 首站预测新增格数除以到达及观测时间，更新后重选 |
| `approx` | 加入双站去重收益，第二段只使用导航平移与转角耗时下界，标记 `lower_bound` |
| `pair` | 从首段回放终点的坐标、朝向、挡位核验第二段，单站与已通过的双站收益率择优 |
| `escape` | 实验策略。优先选择经另一观测点绕出并返回本轮出发姿态的方案。否则在核验可原路退回的目标中按往返收益率选点 |

返回兼容 `Explorer.decide()` 的字典，含 `task, version, root, policy, observed, budget_ns, sense_ns, status, plan, candidates, failures, continuation_trials`。成功时 `status="selected"` 并含 `choice`。每行候选含 `goal, end, gain, ns, predicted_union, total_ns, score, next_goal`。用导航的 `world(end)` 将前三项转成米、弧度。`next_goal` 与 `next_word` 只描述当前地图上的假设，不可跨帧下发。返回的 `ports` 含首段查询过的目标，`continuation_checks` 记录通过核验的后继及其时间下界与规划时间。全程未读未来观测。

- 每个候选位置用 96 条全周射线，各投至多 60 格，遇否决格或第一处缺证停止。同位置不同朝向共用同一预测集合。两站取并集，原地转头没有新收益。候选离起点及两站间距均需大于 0.32 m。射线范围是沿用原型的局部估计，尚未校准为传感器的实际探测距离。
- 优先未驶、高收益枢纽。短名单至少两处时保留一个近点。默认每位置评估沿来向和反向的可停朝向。第二段按乐观收益率从高到低核验，低于当前最优的上界无需再查。最多尝试 6 次，截断记为 `continuations_truncated`。未胜出的候选行不保证已穷尽其最佳后继。
- `budget_ns` 限制格点运动和每站观测的名义总耗时。连续接入、实际换挡、计算与排队耗时另计。`decision_ms` 为本次选点墙钟耗时。每次路由的默认 `plan_limits` 为 `max_edges=12, max_hybrid=1, hybrid_cap=120, astar_cap=600`，可按键覆盖。所有策略共用首段预算和同一套风险门槛。
- `plan=None` 时应清空旧路径。可见 `unsafe_root`、`no_verified_service`、`no_predicted_frontier` 或 `cooldown`。查看 `causes` 与 `failures` 区分 `insufficient_evidence`、`temporary_veto`、`hard_obstacle`、`direction_rejected`、`search_budget`、`time_budget` 与 `no_graph_route`。检查到的局部拒绝原因可能并存。没有图路只说明当前搜索图未接通，不能证明物理无路或探索完成。若连续实姿接入已被导航拒绝，导航直接报告 `unsafe_ingress`。
- 终态回报按任务实例和决策序号识别。仅对相同目标附近 0.32 m 暂缓重选，失效、到达、失败、停滞分别冷却 1、2、3、4 个地图版本，包含报告当版。重复报告和旧序号不重复生效。整批首段搜索失败时，下个版本先尝试其他位置。未回报执行不产生到达记录。固定轨迹回放不发送执行反馈。

## 仿真启动和脱困

仅当普通候选都未得到可用首段、已经有真实地面观测、根姿态在固定起点先验内时，才尝试 `graph.bootstrap_sites()`。临时姿态由导航在固定 3 m 先验内产生，要求邻近和前方具有真实地面支撑，进场、再平移一步及原路退回都经过核验。探索器还会扣除原地全周可见集，按不同位置的新增预测与运动耗时排序，再核对本版 `graph.plan` 返回的动作与证明完全一致。成功时 `bootstrap=True`、`unvisited=False`，`bootstrap_proof` 含进场、继续和退出动作。临时姿态不进入常规枢纽和实测覆盖。开局只执行首段，下一次重选仍先查常规候选。

默认演示保持 `pair`。要在同一导航器试算脱困策略，调用 `decide(mission, graph, policy="escape")`。它检查的是返回**本轮已核验的格点出发姿态**，没有承诺返回任务起点或精确连续实姿。所有证明只在本地图版本生效。

1. 从每个首段的预计终挡回放反向动作，核验能否回到出发位置和朝向，允许终挡不同。对启动候选也计入回退时间。当前动作模型中正反耗时相同，仍需分别审计扫体与方向门槛。
2. 常规候选还会尝试从首站前往另一处具有新增预测的候选，再从实际第二段终挡回放该站进场动作的反向序列。必须不同于原路退回的第一步，离开首站 0.32 m 时的位移与原退路夹角至少 90°，到第二站前不能先回出发点附近，离开首站后不能再次穿过其 0.32 m 邻域。这个局部几何条件允许远端共享路段，不证明全图存在两条不相交路径。
3. 在总运动与观测预算内，优先选通过上述核验的绕行方案，再按去重收益除以完整往返时间排序。没有核验通过的绕行时可选原路退回。两者都没有则返回 `no_verified_return`。只有首段交给执行器。择优优先级可能牺牲即时收益，需单独验证长期代价。

`escape="verified"` 表示当前版本绕行及回程均通过。`only_retreat_verified=True` 仅说明只证实了可退回。`search_budget`、`time_budget`、`unknown_evidence`、`not_evaluated` 与 `unknown` 都不证明只剩一条路。仅当枚举当前可原地到达的朝向后，所有不同于回退的第一步均被明确否决时，才记 `departure="no_other_first_step"`。这一结论限于当前离散动作。某条反向动作被明确拒绝记为 `retreat.status="word_rejected"`，不排除其他返回方式。每个候选的 `escape_causes` 记录预算、缺证或路径几何筛除等原因。

## 覆盖口径与验证

`d["coverage"]` 与 `coverage(mission)` 读取同一版本的 `Mission.measured_seen`。按世界格对实际输入的 `me` 取历史并集，`measured_cells` 与 `measured_m2` 为累计值，`new_cells` 与 `new_m2` 为相对上次采样版本的增量。同版重复调用返回相同统计。`fresh` 是本帧新接收的实测，用于导航解除临时否决，可能含重复观测。`ob`、硬障碍 `hard`、3 m 先验、插补及预测均不单独贡献地面覆盖。先验范围内后来真实测到的格可计一次。没有独立定义的有效地面总面积时，只报告实测面积，不报覆盖百分比。

从 `scout_ws` 目录运行以下命令。最后一项使用感知同事从真实 bag `16_40_20` 导出的连续 64 个 `registered` 快照。运行时不启 GPU、不启动仿真或控制。缺少本地第 35 帧会跳过对应的实测包接口测试。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to scout_exploration
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/scout_exploration/test/test_policy.py
mkdir -p evidence/exploration
nice -n 15 python3 -B src/scout_exploration/test/replay_decisions.py \
  evidence/perception/registered/frame_{0001..0064}.npz > evidence/exploration/registered_final.jsonl
```

本轮快照中，40 帧接入受拒，7 帧未找到核验通过的首段，17 帧通过。第 53、60 帧选中双站方案。同一候选表上与单站收益率、近似后继相比，17 次均未改变首段。其中 10 次只有一个可选位置。该结果仅验证固定轨迹下的接口和决策行为。研究边界、待证伪假设和论文链接见 [相关工作](RELATED_WORK.md)。本机未入库的逐帧记录见 `scout_ws/evidence/exploration/README.md`。

用已封存的 ROS 2 bag 做小样本对照，按同戳读取 GridMap 和里程计，不启动 DDS 或执行器。脚本把每一帧依次接入，只有指定帧调用决策，未注入动作反馈。两次运行分别使用各自的导航缓存。比较脚本逐行核对首段的预计终姿、收益、耗时与风险余量。缺少本地 bag 时不运行此段。

```bash
for scene in indoor_raw01 indoor_explorewire01 tunnel_explorewirecmu01; do
  if [ "$scene" = indoor_raw01 ]; then frames="1 2 3 4 10 20 32"; else frames="1 22 42"; fi
  for policy in pair escape; do
    nice -n 15 python3 -B src/scout_exploration/test/sim_snapshots.py \
      "evidence/sim/$scene/observations" --frames $frames --policy "$policy" \
      > "evidence/exploration/${scene}_${policy}.jsonl"
  done
done
python3 -B src/scout_exploration/test/compare_snapshots.py evidence/exploration \
  indoor_raw01 indoor_explorewire01 tunnel_explorewirecmu01 > evidence/exploration/compare_snapshots.jsonl
```

两场已有探索轨迹各 3 个重选时刻，首段均未改变。另一个 Indoor 指定目标轨迹的 7 个快照中有 1 次改选。此处只比较从已产生的相同观测出发会选什么，替代路线没有执行。

## 可选的沿途预测与执行计时

默认 `pair` 保留原查询逻辑。原策略的 `choice.same_menu` 保存同一批已核验首段上 `rate`、`approx` 的排序结果。对 ROS 日志只统计 `version == decision_version` 的新决策。复核旧轨迹时可以用 `route_audit=True` 附加下表各组在原策略实际查询子集上的排序。这个子集会受旧版剪枝影响。

另有一组固定提案的可选策略。使用同一批已核验首段，第二站按旧站点预测并集与时间下界之比预排，排除过近或时间下界超出预算的方案，最多取 `max_continuations` 项。进入名单后不再按首站得分提前退出，也不剔除端点增量为零的后继。每组均按自己的时间口径检查完整预算。仍沿用旧首站生成与路由器，因此这些策略只比较有限路线中的排序，不保证在全部路线中最优。

| 口径 | 单步重选 | 未检查第二段地形的几何近似 | 逐动作核验两段 |
| --- | --- | --- | --- |
| 站点预测与名义代价 | `rate_fixed` | `approx_fixed` | `pair_fixed` |
| 站点预测与仿真计时 | `rate_ticks` | `approx_ticks` | `pair_ticks` |
| 沿途预测与名义代价 | `rate_path` | `approx_path` | `pair_path` |
| 沿途预测与仿真计时 | `rate_path_ticks` | `approx_path_ticks` | `pair_path_ticks` |

```python
# bridge 由导航器刚完成的连续接入检查提供。实姿已经在格点上时入口为空。
d = decide(mission, graph, policy="pair_path_ticks", bridge=engine.bridge)
# 离线同菜单比较。实际返回 pair_fixed 的首段，其他组仅作排序审计。
audit = decide(mission, graph, policy="pair_fixed", bridge=engine.bridge, route_audit=True)
shadow = audit["route_audit"]["ranking"]
```

- `path` 在每个预计平移采样位置投射沿用原版的 96 条全周射线。2:1 格点动作还包括控制器到达中间位置时的 4 cm 量化格。各位置共用本次决策的当前观测，位置去重后再合并预测集合。原地转向、重走同一位置和拆站均不能重复得分。物理遮挡与未来新观测仍可能改变实际结果。格数是第一处未知边界的代理量，不能换算为新增实测面积。
- `ticks` 按 AEDE 默认每帧 100 ms、0.6 m/s、1.2 rad/s，逐动作向上取整，首站和可选第二站各加一次到达确认，已包含 `sense_ns`。不为换挡另加惩罚。只计算仿真运动与确认时间，墙钟计算、路径撤销和外部停顿不在预测内。若调用方省略 `bridge`，输出为 `lattice_only`，没有计入连续实姿至格点根的接入段。非格点接入应传入检查过的原始 `bridge`。
- 新近似对照从同一提案的几何基元簇中选名义代价最低的动作序列，用它计算相同的沿途代理与执行时间。它不查询后继地形，也不下发该序列。原 `approx` 只使用下界，没有可供射线积分的动作序列，两者分别保留。所有实际下发的首段仍使用导航器核验结果。
- `route_audit=True` 仅适用于 `pair` 和 `pair_fixed`，记录每个完整候选的动作、时间与两种收益，以及独立的 `scoring_ms`。在线常规调用只计算所选策略所需的排序和同口径单步对照。默认预算 15 s 只约束假设路线，未设置墙钟兜底。实测耗时见本机 `evidence/exploration/FACTORIAL.md`。

### 复核

从 `scout_ws` 运行以下命令，沿用前述 Humble 环境。输入是已有实测 HT 或仿真产生的 HT，脚本只离线解码。启用 `--all-rays` 时，会把批量计算的沿途预测逐位置与原版标量射线比较。固定提案与旧查询使用不同的搜索缓存和任务历史副本，地图证据共用。非连续抽查时刻只在指定帧查询，未假定车辆到达。新采集的紧凑包还需要实际的逐段到达反馈。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
python3 -B -m pytest -q -p no:cacheprovider src/scout_exploration/test/
python3 -B src/scout_exploration/test/compare_closed_loop.py evidence/sim > evidence/exploration/frozen_39s.json
for scene in indoor_raw01 indoor_explorewire01 tunnel_explorewirecmu01; do
  if [ "$scene" = indoor_raw01 ]; then frames="1 2 3 4 10 20 32"; else frames="1 22 42"; fi
  nice -n 15 python3 -B src/scout_exploration/test/route_factorial.py \
    "evidence/sim/$scene/observations" --frames $frames --all-rays \
    > "evidence/exploration/${scene}_fixed_factorial.jsonl"
done
python3 -B src/scout_exploration/test/summarize_factorial.py evidence/exploration/*_fixed_factorial.jsonl \
  > evidence/exploration/factorial_summary.json
```

### 三组同条件闭环

[冻结协议与运行入口](PATH_TICKS_STUDY.md)给出 `rate_path_ticks`、`approx_path_ticks`、`pair_path_ticks` 三组的构建、独立启动与离线复核方法。三组都记录当前有效证据与首段名单、后继提案的摘要和本组可选路线顺序。后继探查使用临时搜索缓存，避免带入下一轮。旧 `pair` 仍是默认演示。前 87 帧的离线复算及证据边界见[复核简报](../../evidence/exploration/FROZEN_87.md)。

[实跑复核与后继预算诊断](../../evidence/exploration/path_ticks_receipts/README.md)保留首次三组同轨的结果。新增下界与补位脚本只读取归档，未接入线上策略。

### 独立传统对照

[最近可观测前沿法](FRONTIER.md)提供 `frontier_nearest_ticks`、`nearest_ticks`、`gain_ticks`。前者提取实测开放侧的连通边界，按全周可见性提名可停车位置。后两者沿用单步沿途组的候选，分别按控制帧和站点预测格排序。均使用原导航器与跟踪器。独立入口为 `test/frontier_study.py`，不向既有三组快照追加结果。
