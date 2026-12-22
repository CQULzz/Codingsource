# Scout 单层二维 A* 离线参照

本目录被 COLCON_IGNORE 隔离。核心输入是同一时刻能获得的观测、实姿和原锁定目标。没有发布器、控制服务、GPU 推断、道路菜单或其它规划器的路径输入。首次运行前锁定的[方案](../../evidence/garage/planar_reference_01/REGISTERED.md)与[汇总及失败](../../evidence/garage/planar_reference_01/README.md)可独立核对。

## 首轮复算

在 scout_ws 目录内运行。每一输出名必须是新名，脚本拒绝覆盖。依赖本机封存的原始观测，运行无需加载 ROS。复现环境为 Python 3.10、NumPy 1.21.5、SciPy 1.8.0。

```bash
cd experiments/planar_reference
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
nice -n 15 python3 -B run.py --out check_a
nice -n 15 python3 -B run.py --out check_b
nice -n 15 python3 -B checks/verify.py --first check_a --repeat check_b --out check_audit
nice -n 15 python3 -B checks/report.py --audit check_audit --out check_table
```

[inputs.py](inputs.py) 校验封存源码、原始帧索引与字节散列。9 月 16_40_20 取原始 NPZ，16_38_58 取 real86.3mx6dmo1 的 HT 和同戳里程 CDR。仿真取 sim77_four_v32/tunnel193_baseline_pair01 与 sim77_four/t119_baseline_first01 的 rejection_cdr.zip，只打开 HT 和里程成员。NVMe 根为 /mnt/data/scout_research_20261219。每个状态先按时间重建至指定帧，逐臂独立清空动作及模板缓存。数据共同前缀复用只限已累积观测。两条真实轨迹无先验，仿真沿用原点半径 3 m 固定整格先验。每次重建均以此时的真实位姿接入，不沿前一条候选路径推进。

[planar.py](planar.py) 实现带欧氏下界的单标签 [A*](https://doi.org/10.1109/TSSC.1968.300136)。[Nav2 Humble 的 Node2D](https://github.com/ros-navigation/navigation2/blob/humble/nav2_smac_planner/src/node_2d.cpp#L59-L100) 可供对照八邻域及按落点标量加权的思路。本项目单独实现闭格、禁切角和缺分处理，没有调用 Nav2 插件。用半格网 [欧氏距离变换](https://theoryofcomputing.org/articles/v008a019/) 求格心至禁格闭方形的最短距离。车体内切圆只给硬排除的必要条件，较大外接半径用于几何软罚。无朝向标量只用于二维假设，最终逐方向核验保留原始门。原 N95 traditional 带车头和挡位，不能承担这个单标签对照。

[posterior.py](posterior.py) 对冻结路线逐层确定正反两种驱动和原转，验证所有动作、连续接入接出、带边界的整车支撑及原方向读点，再用封存的执行器纯函数预演首控。原子名义价为行程加绝对转角乘 2/π，按每步 10⁹ 标度取整。它不表示实际耗时。每个动作请求含缓存命中，原子强制回放也计费。连续几何和纯二维开销在阶段计时中单列。 [checks/verify.py](checks/verify.py) 另走边界 KD 树、稀疏 Dijkstra、单个固定格内逐原子松弛，逐一对照两次结果。验收计算不向参赛算法反馈路线。

首轮未简化。仅删除连续共线的显示点且能逐点无损解压，才保持相同的搜索与控制任务。拐点插值或捷径会改变几何和门读点，必须单列。后续单独登记的 [16 向视线简化](../../evidence/garage/planar_reference_01/post_smooth/REGISTERED.md) 仍在任何方向后验之前锁定位置序列。

## 视线后处理配对

[接口](post_smooth/solver.py) 的 query 接收现成 MeteredLayer、原入口格状态和目标姿态，返回兼容导航核心的格点计划与动作，或拒绝原因。调用端负责实姿进出图、连续复核与首步控制。原始同态试验每次独立冷启，完整入口见 [study.py](post_smooth/study.py)。冻结后只增加外部审计器，不改参赛源码。在本目录执行以下命令。

```bash
nice -n 15 python3 -B post_smooth/software_checks.py
nice -n 15 python3 -B post_smooth/study.py --out ps_check_a
nice -n 15 python3 -B post_smooth/study.py --out ps_check_b
nice -n 15 python3 -B checks/verify_sight.py --first ps_check_a --repeat ps_check_b --out ps_audit
```

[两臂全表与预登记](../../evidence/garage/planar_reference_01/post_smooth/README.md)记录所有通过与失败。代价积分不增加的约束适用于每一条替代弦。二维后处理严格先于方向复核，任何退化保持原样。

## four77 接口与等价核验

[全枚举入口](four77_adapter/adapter.py) 从固定散列的 four77 原 Engine 创建私有定义，只增加比较 profile 和对应求解器分派。 [支配剪枝入口](price_review/bounded.py) 在该私有定义中仅替换已固定 XY 后的动态规划函数。调用方可使用与冻结版节点相同签名的 `planar_reference.price_review.bounded.Engine`，或用 `create(goal, profile)` 建立本试验限定配置。置入 Python 搜索路径的目录为 scout_ws/experiments 和原封存 four77/source/src/scout_navigation。仅提供本机 CPU 入口，未修改现行入口、打包清单或节点。任何闭环任务另行冻结记录器、启动参数和权限。

二维候选名为 `planar_mean` 与 `planar_mean_ps16`。前者是逐格八邻域，后者额外作无方向积分约束的 16 向简化。后验动态规划只有沿固定位置串转向与换挡的权限。共同前缀提名、筛查和重验会使用方向，不能把整个方案描述为完全无方向的导航器。全枚举和剪枝共用候选名，必须同时记录入口模块与源码散列。每个私有 Engine 仅用于一个任务，不向其传递比较臂的路径或后续观测。

在本目录运行以下离线核验。现有资料可直接读，输出名须未使用。核价脚本以既有 checked 和 repeat 为依据。等价脚本依赖已封存的 price.json，优化重算依赖原 equality.json。此设计使临时结果不能自动替代已验版本。

```bash
nice -n 15 python3 -B four77_adapter/replay.py --out adapter_new
nice -n 15 python3 -B price_review/cost_audit.py --out review_new
nice -n 15 python3 -B price_review/equivalence.py --out proof_new
nice -n 15 python3 -B price_review/replay_ranked.py --out pair_new_a
nice -n 15 python3 -B price_review/replay_ranked.py --out pair_new_b
nice -n 15 python3 -B checks/candidate.py --first pair_new_a --repeat pair_new_b --out candidates_new
```

[费用与首处分歧](../../evidence/garage/planar_reference_01/price_review/README.md) · [运行必需文件和输入摘要](../../evidence/garage/planar_reference_01/price_review/candidates.json) · [初版全枚举及比较器失败](../../evidence/garage/planar_reference_01/four77_adapter/README.md)。十月保留观测只由离线验收脚本访问，候选运行时不依赖任何离线结果文件。
