> **[中文交接手册](HANDOFF.md)** · **[Scout ROS 2 统一程序 · 构建与启动](ROS2.md)** · [工作空间](scout_ws/README.md) · [演示手册](scout_ws/tools/SCOUT_DEMO.md)。

从仓库根目录运行 `./scout --help`。回放录制用 `./scout build replay`，仿真导航和探索用 `./scout build`。外置权重、录制和场景的准备方法见[运行说明](ROS2.md)。

已有同一次仿真的任务记录和实体轨迹时，无需安装 ROS 或构建工作空间。使用 `./scout audit --help` 查看核验参数，使用 `./scout view --events nav.jsonl --trajectory nav/trajectory.jsonl --output nav.html` 生成可离线打开的交互页面。把示例路径换成自己的文件，输出文件须为新文件。

以下保留原项目的历史说明。

# Scout 复杂地形导航与未知环境探索

**激光雷达已经扫到了岔路，Scout 还没开进去。能否提前判断该从哪个方向进入、能否安全通过，以及通过后还能去哪里？** 本项目围绕这个问题研究两种共用一张任务地图的方法。导航负责从当前位姿找到可执行的路径，探索负责在未知环境中选择值得前往的下一个位姿。

**历史原型进度（[当前统一入口](ROS2.md)）**　[XYθ 离线原型](research/xytheta_prototype/README.md)已能在合成场景中建图、选路和重新选点。现有 ROS 2 工程提供感知、仿真和路径跟踪组件。新算法尚未接成可统一启动的 ROS 2 系统。下文将研究假设与已有证据分开说明。

## 研究思路与候选创新点

### 一、从多方向可通过性地图提取稀疏有向路网

单个可通过性分数很难表达“沿坡面能走、横切坡面风险高”这类情况。若把八个方向的最低分作为整格的分数，可能封掉可行方向。若只取最高分，又可能放行风险过高的动作。这里要保留方向证据，直到规划器检查具体动作时再作判断。

1. **在单次任务中累积 XYθ 地图。** 将点云和位姿对齐，用 CuPy/CUDA 构建高程图，再由原权重 HT 网络输出八方向可通过性分数。地图按世界坐标记录地形支撑、障碍、直测范围和方向评分，另用实际行驶轨迹记录访问历史。新观测更新当前区域，窗外保留既有信息。原型使用 4 cm 栅格和 16 个离散车头朝向，八个网络输出通道与车头朝向分别处理。
2. **把已扫地形压缩为路网。** 在有实测支撑的地形上，依据净空、可停姿态和后续可行动作提取枢纽，在窄口中部和出入口补充关键姿态。枢纽可来自车辆尚未驶过的区域。记路网为 $\mathcal{G}_t=(\mathcal{P}_t,\mathcal{E}_t)$，其中 $P_i=(x_i,y_i,\theta_i)$。对每个方向分别验证连接，允许从 A 到 B 与从 B 到 A 的可行性或代价不同。
3. **分层规划并核对整车运动。** 路网 A* 先选候选路点。路点之间优先使用运动基元簇快连，按车头方向、进退挡、地形风险和整车扫过的空间逐步筛选。复杂窄口或快连失败时尝试有界 Hybrid A*。把连接代价和失败结果写回当前版本的有向边，再按需选路。搜索预算耗尽只表示本次未找到解。
4. **依据新观测修正路线。** 地图更新后复核旧边，撤销失去地形支撑或出现新风险的连接。当前原型每版重建枢纽并复核旧成功边。仅更新受影响的枢纽和边、降低长任务重建成本，仍是待验证的优化方向。

**核心假设**　在相同地形证据和运动约束下，已扫未驶枢纽能帮助发现沿既有轨迹建图时遗漏的通路，方向筛选能减少危险放行，稀疏化能降低完整 XYθ 搜索的代价。三项贡献分别检验。只有基线在相同预算下遗漏、且 Scout 实际安全通过的路线，才计为新发现的安全路径。

### 二、利用到达朝向与后继可达性探索未知环境

两个目标可能看到同样多的未知区域，却给车辆留下不同的后续选择。例如，驶入狭窄死端后只能原路倒退，另一处岔口则能顺着当前朝向进入下一片区域。探索器需要把到达后的姿态和继续行驶的代价纳入选点。

当前[探索原型](research/xytheta_prototype/explore.py)在同一张路网上评估候选目标。它先规划到目标 $i$ 的可行路径，再从该路径预计到达的位置、朝向和挡位尝试连接目标 $j$。用 $G_i$ 和 $G_j$ 表示基于当前地图、考虑遮挡后预计能新看到的栅格集合。以单目标收益率为基准，只有两段均可行且满足剩余时间预算时，才考虑双目标方案。

$$
S(i)=\frac{|G_i|}{t_{0i}+s},\qquad
S(i,j)=\frac{|G_i\cup G_j|}{t_{0i}+t_{ij}+2s}
$$

其中 $t_{0i}$ 和 $t_{ij}$ 是两段名义运动时间，$s$ 是单次观测耗时。并集去掉了重复可见区域。第二段仅用于评估，车辆先执行第一段的获准动作，收到新点云和位姿后重新选择。该公式是当前候选方法，尚未证实长期收益。

Scout 使用 360° 激光雷达。原型从位置向全周投射射线，避免因车头旋转而把同一片地面重复记作新收益。朝向仍会改变可行动作和下一段路径的代价。实际覆盖只统计传感器新测得的有效区域，预测格、重复观测和仿真起点周围 3 m 安全先验均不计入新增覆盖。

**待验证的问题**　在首个动作相同的情况下，新观测与后继通路的差异能否改变后续选择，并在长任务中减少回摆、增加有效覆盖？[已有合成例](research/xytheta_prototype/README.md)中，新墙改变了第二个目标，但三种策略作出了相同选择。这个例子验证了重新决策机制，尚未证明双目标方法优于普通重规划。

## 统一 ROS 2 系统的目标与当前断点

目标是由一个 ROS 2 launch 入口组织感知、任务地图、导航、探索和执行反馈。指定目标导航和自主探索共用同一份任务地图、路网与局部规划器，区别在于目标由用户给定还是由探索器选出。

```mermaid
flowchart LR
    A["点云、位姿与 TF"] --> B["CuPy 高程图与 HT 八方向推理"]
    B --> C["任务内 XYθ 地图与有向路网"]
    C --> D["探索目标选择"]
    C --> E["路网 A* 与局部连接"]
    D --> E
    G["指定目标"] --> E
    E --> F["轨迹复核、跟踪与执行"]
    F -->|"CMU AEDE 运动后的新观测"| A
```

目前[旧启动文件](source/home/lzz/HT_Explo_cmu_20261110/src/tare_planner/launch/explore_ht.launch.py)调用的是 TARE。新原型以 Python 类和离线文件为入口，还缺以下三处连接。

| 连接处 | 已有接口与待完成工作 |
| --- | --- |
| 感知 → 任务地图 | [旧回放配置](source/home/lzz/ele_scout_kit_github_20260827/src/ele_scout_kit/config/ht_global_local.yaml)启用 `aggregate_only: true`，只发布聚合结果。接入时须保留八个方向层，并将高程、有效性、障碍与直测掩码按同一时刻和坐标系交给 [`Mission.ingest_ht`](research/xytheta_prototype/terrain.py)。 |
| 实际位姿 → 路网 | 里程计输出连续位姿，原型的 `from_world` 只接受格心和离散朝向。须从实测位姿构造并验证接入路网的首段，直接取整会跳过这段运动的风险检查。 |
| 规划 → 跟踪 → 再决策 | [原型](research/xytheta_prototype/roadmap.py)输出动作序列，[旧跟踪器](source/home/lzz/HT_Explo_cmu_20261110/src/tare_planner/src/ht_cost/xytheta_follower.cpp)订阅 `/ht_xytheta_path` 上的 `nav_msgs/Path`。需保留前进、倒车与原地转向的执行语义，并把实际位姿、拒绝或完成状态及动作后的新点云送回同一任务。 |

## 核心代码索引

| 要解决的问题 | 建议入口 | 当前用途 |
| --- | --- | --- |
| 如何逐帧读入 ROS 2 bag？ | [逐帧播放器](source/home/lzz/ele_scout_kit_github_20260827/src/ele_scout_kit/scripts/step_bag_player.py) · [已有回放脚本](source/home/lzz/ele_scout_kit_github_20260827/run_august_bag_global_ht_gif.sh) | 点云交付、回执与可视化 |
| 如何用 GPU 生成高程图？ | [工程版 elevation_mapping_cupy_2204](source/home/lzz/cmu_mapper_20261110/src/elevation_mapping_cupy_2204/) · [融合核](source/home/lzz/cmu_mapper_20261110/src/elevation_mapping_cupy_2204/elevation_mapping_cupy/script/elevation_mapping_cupy/deterministic_fusion.py) | 采用项目修改版，含确定性融合 |
| HT 如何给出八方向评分？ | [网络定义](source/home/lzz/HT_Explo_review/tools/ht_cupy_bridge/model.py) · [CuPy 与 HT 桥接](source/home/lzz/HT_Explo_review/tools/ht_cupy_bridge/cupy_to_ht.py) · [ROS 2 节点](source/home/lzz/ele_scout_kit_github_20260827/src/ht_traversability_ros2/) | 需自备匹配权重、CUDA、CuPy 和 PyTorch |
| 如何积累任务地图与提取已扫未驶枢纽？ | [Mission](research/xytheta_prototype/terrain.py) · [Roadmap](research/xytheta_prototype/roadmap.py) | 4 cm 栅格，8 个方向评分，16 个航向档与挡位 |
| 如何从路点连接到可执行动作？ | [路网搜索](research/xytheta_prototype/roadmap.py) · [基元簇与 Hybrid A*](research/navigation/s02/n71/connect.py) · [扫体检查](research/navigation/s02/n85/masks.py) | 快连失败后尝试有界精细搜索，重新检查旧边 |
| 如何选择探索目标？ | [Explorer](research/xytheta_prototype/explore.py) · [策略对照](research/strategy/s02/e91/policy.py) · [新观测触发改令](research/strategy/s02/e111/switch.py) | 支持多种候选规则，真实覆盖收益待验证 |
| 用什么环境运行车辆？ | [CMU AEDE](source/home/lzz/cmu_sim_20261110/) · [Indoor](source/home/lzz/cmu_sim_20261110/src/vehicle_simulator/launch/system_indoor.launch) · [Tunnel](source/home/lzz/cmu_sim_20261110/src/vehicle_simulator/launch/system_tunnel.launch) | 需另备场景模型和仿真依赖 |
| 如何复用已有控制与探索基线？ | [原版 TARE](source/home/lzz/tare_native_20261110/) · [HT 版 TARE](source/home/lzz/HT_Explo_cmu_20261110/src/tare_planner/) · [路径跟踪器](source/home/lzz/HT_Explo_cmu_20261110/src/tare_planner/src/ht_cost/xytheta_follower.cpp) | 原版与改版分别构建，避免同名 ROS 包冲突 |
| 如何衡量探索覆盖？ | [覆盖曲线](research/leader/s02/bs/curves.py) · [计分逻辑](research/sim/s02/p103/raw103.py) | 区分先验、预测收益与实际新增观测 |

## 离线原型

在本仓库根目录下，使用带 NumPy 的 Python 3.10 或更新版本。下列命令仅使用代码构造的合成场景，不连接 ROS、GPU 或车辆。

```bash
python3 -B -m unittest -v research.xytheta_prototype.test_prototype
python3 -B -m research.xytheta_prototype.demo
```

[原型说明](research/xytheta_prototype/README.md)列出了 NPZ 格式、方向通道、世界坐标、位姿、收益与搜索限制。[合成示例记录](research/xytheta_prototype/demo.json)和下图可直接查看。

![合成窄口例中的 XYθ 枢纽与重规划](research/xytheta_prototype/route.png)

## 验证路线与对照

先用真实 rosbag 检查点云、TF、GPU 高程图、HT 八方向评分和路径规划的时间与空间对齐。固定轨迹回放不能提供另一路线上的新观测。接着在 CMU AEDE 的 Indoor、Tunnel 环境中验证连续决策，逐次记录首段动作、执行结果、新点云、地图更新和下一次选择。首次闭环只验证机制，长程对照还需要到达已扫未驶目标、经历分岔并作出后续选择。

| 要检验的贡献 | 对照与判据 |
| --- | --- |
| 方向信息是否改变安全性和可达性 | 与二维聚合图、普通方向分层规划比较。分别统计危险放行、整车扫体冲突、碰撞、到达及失败原因。 |
| 未驶枢纽与稀疏化各有什么作用 | 关闭已扫未驶枢纽，比较实际安全通过的新路线。再与相同运动基元的完整 XYθ 搜索和直接 Hybrid A* 比较规划时间、内存、路径代价和漏解。 |
| 后继可达性是否改善长期探索 | 与最近前沿、累计收益、单目标收益率、同信息普通重规划和原版 TARE 比较。报告有效覆盖全曲线、指定覆盖率首达时间、无效行驶与旋转、返航和计算代价。 |

在相同场景、起姿、传感条件和任务预算下交叉组合新旧导航与新旧探索策略，区分路径能力和选点策略的贡献。各次运行只使用本次实际运动产生的观测，保留平局、退化和未完成结果。

[GPU 接入](research/terrain/s02/t119/)、[逐束建图](research/terrain/s02/t121/)、[连续导航服务](research/navigation/s02/n125/)、[仿真主端](research/sim/s02/p115/)和[融合端](research/integration/s02/i148/)保存了阶段性实现。部分模块依赖历史工作区路径、外部回调、特定版本或独立执行环境。它们可用来查阅接口与迁移逻辑，目前没有统一的端到端启动命令。

## 历史脚本的 Python 兼容性

本机 Python 3.10 静态解析发现两处版本差异，保留原源码。[旧 PCD 仿真脚本](source/home/lzz/HT_Explo_cmu_20261110/tools/pcd_sim/run_sim.py#L53) 使用 Python 3.12 支持的嵌套引号语法。[高程融合测试](source/home/lzz/cmu_mapper_20261110/src/elevation_mapping_cupy_2204/elevation_mapping_cupy/script/elevation_mapping_cupy/tests/test_deterministic_fusion.py#L202) 在下标中展开元组，需要 Python 3.11 或更新版本。两处均不在上述 XYθ 离线示例的导入路径中。

## 资产边界

- `source/home/lzz/` 保留已有 ROS 2 工程的相对目录，便于定位跨工程引用。只在所需的独立工作区构建，避免在仓库根目录递归构建全部同名包。
- `research/` 收录算法和集成源码选集。保留已有模块名以兼容 Python 导入。部分历史脚本还引用未收录的旧实验框架。首图草稿位于 [first_map_draft](research/terrain/s02/first_map_draft/)。
- [indoor_arm64](indoor_arm64/) 和 [sim_arm64](sim_arm64/) 保存 Orin 构建与检查脚本，需要原环境变量、依赖与外部资源。脚本里的旧绝对路径需要在新环境中核对。
- 未纳入 rosbag、实测点云、原始地图、模型权重、仿真大模型、编译产物、运行日志、设备凭据、历史对话和评审资料。项目自用的 Fixposition 地址以文档示例地址代替。历史子工程说明中提及的预装依赖和本地文件以本仓库实际内容为准。
- HT 原权重文件名为 `student_best_epoch_weights.pth`。自行从获准的原始来源取得，并按[模型及权重校验值](research/terrain/s02/t119/contract119.py)核对。请勿将权重、原始数据或本机配置提交到仓库。
- 各组件保留原有版权与许可声明。参阅 [Scout Kit 依赖说明](source/home/lzz/ele_scout_kit_github_20260827/THIRD_PARTY.md)、[HT 工程依赖说明](source/home/lzz/HT_Explo_cmu_20261110/THIRD_PARTY.md)及各子目录中的许可证。仓库没有向所有组件统一授予新的许可。
