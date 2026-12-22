# TARE 低频路点接入 Scout 的离线核验

[原版运行记录](README.md)只提供路点和路径。这里读两轮未修改的 TARE 回执、同一条真实 `16_40_20` 轨迹和已经生成的 `registered` HT，检查 Scout 在每次接收新图后能否核验一条路线。整个测试没有启动节点、调用 GPU、发布控制或反馈到达。路点的有效期、航向换算和重试规则均由本适配器规定。

## 接口与时序

```python
from scout_navigation.engine import Engine
from waypoint_adapter import WaypointAdapter

adapter = WaypointAdapter(Engine(mode="navigation", sim_prior=False))
# 按日志顺序分发。初始化输出可能先于第一张图。
receipt = adapter.receive(tare_event)   # 只传六种规划输出，逐条调用
result = adapter.ingest(packet, measured_xyyaw, base, lidar)  # 每个新观测只调用一次
```

- 每次任务只建一个 Engine，沿用其中的 Mission 与 Roadmap。`base`、`lidar` 分别是实测底盘和雷达到局部 ENU 的 4×4 变换。每次 `ingest` 都从实姿接入，禁止先验和路径续接。每个 `map` 记录保留实姿、实测格数、来源、有效目标、接入结果、原生导航结果、路径和 `stop_required`。后者表达适配器要求，不能据此推断车辆已经停下。
- `prefix_frames=0` 的路点单列排除，用首帧雷达实姿检查其是否固定前视 12 m。之后第 n 扫的 `way_point`、`local_path`、`global_path`、`exploration_finish`、`runtime`、`runtime_breakdown` 全部收齐才锁存。只接收原生每五扫一组的日志，组内先后按回执顺序。组不全时禁止跨入下一帧，重复或未来回执、重放旧图等情况会清空目标与路径、报错并终止该流。原版使用墙钟发布，外部只知道输出到达时已发送多少帧，无法证明该周期融合了全部地形数据。
- `PointStamped` 没有航向。适配器把路点当作雷达位置提示，取锁存时雷达到路点的水平连线方向为目标航向 θ，将实测底盘至雷达的平面偏移旋转 θ 后从路点 XY 中扣除。仅做平面转换，原始 Z 留作记录。目标在 v(n+1) 至 v(n+5) 固定，期间每帧用 `Engine.plan()` 完整重算。拒绝即丢弃路线，下一张图仍在有效期才重试。新一轮输出重新计算目标，超期清空等待。不会替换成自动目标、执行 TARE 的可视化路径或根据规划推演后续实姿。
- 流式[复核程序](offline_waypoints.py)每收到一条输入记录才取下一张归档图。扫描戳、ENU 插值夹持时戳、原点和两种点云 SHA-256 对齐；实姿及外参对照 HT 归档的矩阵最大绝对误差上限为 `1e-12`。原包仅用 Humble 的消息类型和 CDR 反序列化，未初始化 ROS 通信。

## 两次原版输出的前 15 帧

[upstream15 逐帧结果](../../evidence/tare/upstream15_adapter.jsonl)与 [real15 逐帧结果](../../evidence/tare/real15_adapter.jsonl) 均为 v1–5 等待、v6–10 使用 v5 路点、v11–15 使用 v10 路点。v15 的路点在实录结束时刚收齐，尚未用于规划。

| 实录 | 完整路点组 | 等待帧 | 首次规划 / 重试 | 接入拒绝 | 路线核验通过 | v15 累计实测格 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| upstream15 | 3 | 5 | 2 / 8 | 10 | 0 | 19,227 |
| real15 | 3 | 5 | 2 / 8 | 10 | 0 | 19,227 |

以 upstream15 为例，v5 扫描戳为 `1788252022403379202` ns。路点和完整组分别在记录开始后 6.105646 s 与 6.189569 s 收到。底盘实姿 (0.010207, −0.007388, 0.953450)，雷达位置 (0.119363, 0.127244, 0.786135) m，安装平移 (0.1725, 0, 0.78499) m。首个计算路点 (3.439754, −0.979553, 0.786135) m 在两次运行中相同，换算后的底盘目标为 (3.276106 m, −0.925004 m, −0.321751 rad)。从 v10 开始，两次运行给出的路点不同。

real15 内部的 v10 和 v15 两个传感器路点 XYZ 完全相同，均为 (4.019363, 6.427244, 0.786135) m。每组锁存时使用当时的雷达实姿重算方位，底盘目标的平面位置因此相差 0.5122 mm，航向相差 0.002969 rad。目标只在同一组有效期内保持固定，跨组可能变化。

首次规划在 v6 被 `unsafe_ingress` 拒绝。实姿静止车身包含支撑未知的世界栅格 (−14, −6)，导航返回 `unknown`，搜索次数为 0。两次实录的全部尝试都在接入阶段被拒绝，无法判断这些目标是否可达。

## 停止提供新 TARE 输出后的延续测试

仅续读同一包后面的真实 HT 和实姿。v16–20 分别持有本轮 v15 的目标，v21 首次超期。TARE 没有在这六帧运行。

| 输入 | 帧 | 首次规划 / 重试 | 接入拒绝 | 路线核验通过 | 末帧累计实测格 | 末帧处理 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| upstream15 | v16–20 | 1 / 4 | 5 | 0 | 24,101 | 保持目标，路径为空 |
| real15 | v16–20 | 1 / 4 | 5 | 0 | 24,101 | 保持目标，路径为空 |
| 两轮各自 | v21 | 0 / 0 | 0 | 0 | 26,105 | 丢弃 v15 目标，等待 |

这里的拒绝统计只算规划尝试。v21 仍更新地图并检查实姿接入，未调用规划器。累计实测格来自 `Mission.measured_seen`，固定轨迹由 bag 提供，两轮共享同一输入，不能把这些格数当作 TARE 探索增益。此样本只验证拒绝、重试、替换和过期。成功核验、路线实际执行、到达以及闭环覆盖均未验证。

## 复核命令

在 `scout_ws` 下运行。需要本机真实 bag、两份原版回执和 `evidence/perception/registered/frame_0001.npz` 至 `frame_0021.npz`。加 `--recorded-only` 可在最后一组回执后结束。使用新目录保存重跑结果。

```bash
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export PYTHONPATH="$PWD/src/scout_navigation:$PWD/src/scout_perception:$PYTHONPATH"
out=$(mktemp -d evidence/tare/offline.XXXXXX)
for label in upstream15 real15; do
  nice -n 15 python3 -B experiments/tare/offline_waypoints.py "$label" > "$out/${label}_adapter.jsonl" || break
done
nice -n 15 python3 -B -m pytest -q -p no:cacheprovider experiments/tare/test_waypoint_adapter.py
nice -n 15 python3 -B experiments/tare/adapter_summary.py > "$out/adapter_summary.json"
cmp "$out/adapter_summary.json" evidence/tare/adapter_summary.json
```

[回归结果](../../evidence/tare/adapter_checks.txt)覆盖两份实录、仅前缀与延续测试的前缀一致性、无效事件流清理和禁止先验。[汇总脚本](adapter_summary.py)独立从原包重算，逐条比对 `evidence/tare/` 内两份已存适配日志，仅忽略导航的 `map_ms` 和 `planner_ms`。输出[分段统计、跨组变化量与文件哈希](../../evidence/tare/adapter_summary.json)。更改源码或重新生成已存日志会改变文件哈希。
