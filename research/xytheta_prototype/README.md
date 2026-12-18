# Scout 任务内 XYθ 导航与探索原型

从八方向可通过性图生成稀疏有向路网，再用同一张图给探索目标报价。代码单独放在 `research/xytheta_prototype`，复用工作区中的 Scout 运动学、扫体、基元簇和 Hybrid A*。不启动仿真、模型、ROS 或车辆。

## 快速复跑

在 Orin 工作区根目录使用系统 Python 3 和 NumPy。画图另需 Pillow 与 Noto Sans CJK SC。全部单测在内存中构造输入。

```bash
cd Codingsource
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B -m unittest -v research.xytheta_prototype.test_prototype
python3 -B -m research.xytheta_prototype.demo
```

[已保存的逐段记录](demo.json)包括地图版本、方向干预、未驶枢纽、被撤边、两种局部连接、动作词、探索候选、新观测和失败。第二条命令输出 JSON 到标准输出。可用 `python3 -B -m research.xytheta_prototype.draw` 从已保存的 JSON 重画[路线图](route.png)。

![窄口通行回归](route.png)

## 接入已有多方向图

```python
from research.xytheta_prototype import Mission, Explorer, from_world

root = from_world(0., 0., 0., 0)  # x、y 米，车头弧度，实际来挡
m = Mission("demo-01", root, sim_prior=True)  # 仅仿真可用固定 3 m 先验
m.ingest_ht(first_packet, task=m.task, parent=0, root=root)
e = Explorer(m)
route = e.graph.plan((72, 0, 0))  # 世界格、16 档朝向编号，末挡可省
decision = e.decide(policy="pair", budget_ns=15_000_000_000)
if decision["plan"] is not None:
    proposed, check = e.graph.prefix(decision["plan"], atoms=3)
    # 这是离线提案。外部执行器另行核准并回传实测状态与新观测。
    m.ingest_ht(next_packet, task=m.task, parent=1, root=measured_root,
                readbacks=measured_intermediate_states)
    next_decision = e.decide()
```

- `Mission.ingest_ht` 接收已世界对齐、前缘参考的 HT 数据。时间戳 `ns` 为递增整数。`xy=(中心 x 米, 中心 y 米, 0.04)`。`ph/v/ob/me` 是 241×241 布尔支撑、有效分、障碍和直测掩码，`h` 为同尺寸高度，`s` 为 8×241×241 概率。原生数组行列分别沿世界 −x、−y。方向通道从 +x 开始逆时针。当前窗替换旧证据，窗外延续，直测历史独立保存。一次任务使用一个 Mission。
- `Mission.ingest_public(packet)` 可读取已发布 T72 **公开图层的离线副本**，使用世界低角和 [y,x,k]，检查任务、父令牌、时序、当前评分与风险键。可评分但尚未交付的方向不会用先验补过。该函数不做原生验签，不签发运动许可。未对接在线 T72 服务。
- `Mission.update` 接收世界格增量。每个 `scores[(x,y)]` 是长度 8 的分数。显式用 `replace` 标出需要撤回旧支撑和分数的格。新增实障全任务锁存。仅在仿真启用先验时，历史方向低分也锁存。先验不产生直测、评分、访问或覆盖。看不到地面且缺少可用先验时拒绝。
- 状态为 `(ix,iy,h,gear)`。4 cm 世界格，16 个非均匀航向见 N39 的 `T.TH`，挡位为 −1、0、1。实姿不在格心或角档时明确拒绝。接入任意连续实姿仍需单独核验入图连接。`F/R` 代表前移和倒车，`+/-` 表示原地转一档。只有实际回读进入访问历史。缺中间回读时，未驶标签只相对已提交的姿态样本成立。

### 读文件

```bash
python3 -B -m research.xytheta_prototype --task demo-01 --goal 72 0 0 frame0.npz
python3 -B -m research.xytheta_prototype --task demo-01 --policy pair frame0.npz frame1.npz
```

文件名为调用示例。每份 NPZ 除 HT 字段外需含标量字符串 `task`、零起父版本整数 `parent`、三元组 `root_m=(x,y,yaw)` 和整数 `gear`。可附 N×4 整数数组 `readbacks`。输出每帧一行 JSON。按记录帧逐页报价只算历史回放，不把后页自动认作新决策的执行结果。

## 两条候选算法

**导航。** 只按固定分块保留代表可能错过窄口的横向位置与允许朝向。任务地图把 8 个方向分数投给 16 个车头档对应的前缘读者，平移至少 0.50，原转至少 0.65，倒车按车头取分。全车闭格扫体、前缘、车心和最终停姿逐步验证。先从全部直测地形按 24×24 格块的横纵净空和中心距离选点，逐个验证停姿与至少一种后续运动。对有两侧实障的轴向窄口增加中点及进出口轴向姿态，保留已扫未驶点。无须先开车走过。

A* 使用乐观时间下界搜索近邻有向路点。每条候选边在真实来挡上试基元簇，直达或折线快连失败再调有界 Hybrid A*。连接价格和失败写回本版有向边，失败后重搜。只返回整词复核通过的首条可行解，不保证全局最低代价。默认近邻半径 40 格，每次查询最多 36 条新连接、5 次 Hybrid A*，每次最多展开 400 个标签，全局最多展开 3500 个标签。截断、缺证与无候选分别记录，均不能证明物理上无路。换版重建枢纽，并逐条复核旧成功边。旧动作词只作提案，不能跨版执行。

**探索。** 单目标收益率可能忽略到达后的接续代价。用 96 条全向射线看至 60 格，把遇到的首批未知格去重得预测集 G。实障遮挡，已见过但本版缺证的格不计新收益。以未驶优先、可见格数量与距离筛出短名单，默认最多 4 个位置、每处 2 个朝向。对各到姿实际调用导航，并从首段终挡尝试第二段。以 t 表示动作名义耗时，s 为每次观测名义耗时，默认 0.1 秒。在总预算内取下式最大者对应的首个目标。

```text
单目标     |Gi| / (t0i + s)
双目标     |Gi ∪ Gj| / (t0i + tij + 2s)
```

只提议第一段，收新观测后重算。第二段是当前图上的假设，不使用未来回波。可切换 `gain` 最大累计预测格数或 `rate` 单目标收益率。预测格数不是覆盖率。名义运动时间不含计算、排队、换挡延迟与真实制动，尚不能用作车载实时指标。

**计算规模。** N 个已知格的行列索引和候选排序约 O(N log N)，每版全量重建，另加旧边逐动作复核与访问样本筛查。单轮路网 A* 约 O((V+E) log V)，失败可触发多轮，局部连接另计。对 K 个候选到姿，双目标最多需要 O(K²) 次路由查询。长任务中的地图增长、缓存和重建成本仍需测量。

## 本次证据及边界

全部为合成机制回归，无独立测试集、传感器噪声、真实 HT 推理、Gazebo 或实车。窄口规则在看到固定分块的失败后加入，该例属于开发样本。尚未完成最近文献与独立强基线核对，不主张新颖性或普遍优胜。

| 检查 | 留下的结果 |
| --- | --- |
| 方向改变 | 非涉路通道降低，原路三段保持。涉路通道降到 0.1，撤一段，另两段保留。可换姿倒车通过，平面路线没变。关闭先验的普通模式下，恢复分数可重新直行。 |
| 窄口 | 0.84 m 开口，固定分块耗尽 Hybrid 调用预算。补 3 个窄口位置后，9861 个直测格提取 24 个位置，21 个未驶。原路线撤 3 段。一次 Hybrid 搜索预算耗尽，重新选路后由基元簇接通。 |
| 独立 Hybrid 检查 | 两种轴向通过姿态都遇低分，快连失败，Hybrid A* 经侧向偏移到达原目标。 |
| 连续探索 | 首次到 x=−0.96 m，新观测见墙，第二目标为 x=+0.96 m。无墙对照中第二目标为 x=−1.92 m。三种策略在有墙例中动作相同，未验证双目标增益。 |

原有纯函数来自 [N39 运动学](../navigation/s02/n39/terrain.py)、[N70 状态推进](../navigation/s02/n70/board.py)、[N71 局部连接](../navigation/s02/n71/connect.py)、[N71 下界](../navigation/s02/n71/roads.py)、[N85 扫体](../navigation/s02/n85/masks.py) 和 [C73 固定先验](../leader/s02/c73/prior.py)。未改动它们。接下来应在获准的原生 Indoor 输入上核对连续实姿、传感时序、局部退化与独立扫体，再比较完整同动作图、普通重规划与旧新模块组合。
