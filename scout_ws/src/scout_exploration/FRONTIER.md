# 最近可观测前沿对照

**目的**　与传统的分区前沿选点做独立的系统比较。共用实姿、HT、3 m 启动先验、全周射线、路网、跟踪、到达反馈与失败恢复。允许不同的前沿提名。要单独估计后继核验的影响，仍需查看[原三组协议](PATH_TICKS_STUDY.md)。本试验使用另一个快照，不能拼入已封存的三组结果。

## 方法来源与适配

[Yamauchi，CIRA 1997，§§2.2–2.3](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated2/yamauchi_frontier_explor.pdf)从已知开放空间一侧提取邻接未知区域的边界，将邻接边界格分组，按机器人尺度排除过小片段，再寻找最近的可达未访前沿。在到达或无法继续后重新扫描选点。[m-explore 源码](https://github.com/hrnr/m-explore/blob/noetic-devel/explore/src/frontier_search.cpp)从未知侧判断四邻域空闲格，以八连通扩展前沿，并组合距离与区域规模。这里采用前者的开放侧边界、四邻接和八连通分组，明确调整了三点。

1. `direct` 中的格子至少有一个四邻格同时不在 `seen` 与 `veto`，才进入开放侧边界。这里的开放格表示直接观测的地面支撑，整车可通行性另查。8 邻连通跨瓦片分组。优先至少 19 格的区域，取规划车宽 0.74 m 除以 0.04 m 向上取整。计数只是大小代理，不能据此推断开口宽度或通行。小片段保留作后备，防止窄口被完全删除。先验、插补和已知硬障不能充当实测开放侧边界。仅统计本图版本，不持久化区域编号。
2. 不能把未知格、区域质心或前沿边界直接下发给车体。先从本版全部合规枢纽发出相同的 96 条、60 格全周射线，若某个首个未知格紧邻区域中的边界格，就建立该位置与区域的关联。记录一对边界格和射线命中格供复核。同位置共享观测，朝向只影响运动。每区优先选尚未延期、未驶、靠近边界的观测位置，再按可见格数、车距和坐标破同分。跨区依次比较是否延期、是否已驶、是否小片段、区内候选顺位、最近边界距离、区域大小等。最多 4 个不同位置，保留 1 个最近可观测位置，避免选点集中在远处不可达区域。每处最多 2 个可停朝向。
3. 复用同一 `graph.plan` 与实姿接入。对已核验、正收益、总计不超过 150 帧的首段，依次优先未驶位置、较大片段、预计到达帧数少、运动裕量大、终姿元组小。对同一目标只按任务回执冷却。未驶按导航的实测轨迹及车体距离判断，不等同于原论文的终身前沿黑名单。保留已驶位置作为后备。无常规核验首段时，满足原有启动条件才调用可逆临时平移，与单步沿途策略采用相同的全周去重和预算。后继查询次数为零。所有朝向、方向风险和扫体按本版导航判定。

因此名称为 **Scout 共同执行器下的最近可观测前沿法**。并未复现 Yamauchi 的原传感器、深度优先路径规划或 ROS explore_lite 的代价函数。它只在有界短名单里找最近可执行服务点，不能保证全局最近。

## 可执行策略

| 选项 | 提名 | 选择依据 |
| --- | --- | --- |
| `frontier_nearest_ticks` | 先提取连通前沿再投影到可观测位置 | 未驶、区域规模分档、实际控制器模型到达帧数 |
| `nearest_ticks` | 与 `rate_path_ticks` 相同 | 控制器模型到达帧数最少 |
| `gain_ticks` | 与 `rate_path_ticks` 相同 | 首站全周预测未知格最多，同分选帧数少的 |
| 旧 `nearest`、`gain` | 沿用旧枢纽名单 | 旧名义代价或站点代理，保留历史行为 |

三个新选项均在当前地图下计算可执行首段和沿途代理，用相同帧数检查预算。后两个选项与单步沿途组复核首段、预排后继清单和排序，均不查询后继地形。传统前沿组按自身提名计算一份同候选沿途单步反事实。额外统计不参与常规选点，不应将这份实现的墙钟时间解释为最简传统算法的下限。成功时 `choice.traditional_audit` 记录准则、有序下标、首段动作、提名来源、方向余量、站点收益、地图与名单摘要、同候选沿途排序和失败。失败时沿用原状态与诊断，不把搜索耗尽解释为无路。

在含新模块的安装中，仿真组可按正常方式指定一种策略。若当前仍使用封存的三组安装，请另建新安装。

```bash
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=frontier_nearest_ticks rviz:=false
```

## 离线验证与独立闭环

工作目录为 `scout_ws`。下列复核仅在旧轨迹重选时刻调用各策略，逐帧恢复历史，不执行替代路线。每个前沿格按标量四邻域复核，并验证连通分区、各目标的射线命中、扫体动作、到达帧数预算及排序。旧 Tunnel 记录缺少后加的反事实名单，复核共有字段。详见[本机预检记录](../../evidence/exploration/TRADITIONAL.md)。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
scripts=src/scout_exploration/test
nice -n 15 python3 -B "$scripts/traditional_audit.py" evidence/sim/pair87_capture/frozen87
nice -n 15 python3 -B "$scripts/traditional_audit.py" evidence/sim/tunnel_explorewirecmu01
```

[独立入口](test/frontier_study.py)只接受 `frontier_nearest_ticks` 与 `pair_path_ticks` 两组的独立清单，按顺序各运行一次。复用三组启动器的同一控制节拍、场景、安装校验、回执和扫体复核。务必在同一独立安装上重跑参照组。先用新目录封存，然后在新的 Humble 终端按[构建步骤](PATH_TICKS_STUDY.md)设置变量、解包并构建，从新安装读取脚本。仅在仿真窗口空闲时执行两条 `run`。下列第一条 `freeze` 只用于另建试验，本机已有独立快照时直接指定对应目录并跳过。

```bash
study="$PWD/evidence/exploration/frontier_study_new"
python3 -B src/scout_exploration/test/frontier_study.py freeze "$study"
# 另行完成五包独立构建并加载安装，设置 trial、scripts、ROS 及缓存环境后再执行
python3 -B "$scripts/frontier_study.py" check-install "$study"
python3 -B "$scripts/frontier_study.py" run "$study" "$trial" frontier_nearest_ticks
python3 -B "$scripts/frontier_study.py" run "$study" "$trial" pair_path_ticks
python3 -B "$scripts/frontier_study.py" compare "$study" "$trial" > "$trial/frontier_comparison.json"
```

共同完整前缀 v1–389 的实测地面面积梯形积分为主指标。运动截至 v390，评估到达、倒车、严格共线重走、转向、停顿、出先验和失败。两组的首段提名不同，因此比较首个分歧前的地图、点云、实姿和反馈，允许目标名单不同。未通过同输入核对、缺失回执、动作未分歧及扫体告警都要分别报告。不得用单场单次比较推断普遍优越性。

## TARE 接入边界

[当前原版 TARE](../../experiments/tare/README.md)在域 81 处理实测固定轨迹，原生地形分析和 TARE 规划器已能输出局部路径。其 `/way_point` 不含航向，首次是固定向前 12 m 的初始化点，后续前视点也可超出观测区。若做共同执行器对照，需要把仿真已配准点云、雷达外参与里程送至原生地形和规划器，逐 5 扫锁存原版规划输出，保留源观测组、墙钟和实际下发戳。仿真点的 beam_id 不能冒充强度。等待期间仍需逐帧出停驻回执。须预先定义传感器至底盘的目标转换、朝向、目标超界与失败重选规则，交由唯一 Scout 规划器认证、反馈。不能直接转发原版局部路径，也不能在一帧内先发旧目标再通过 `/goal_pose` 覆盖。共同执行器实验应标明“原版 TARE 选点 + Scout 导航执行”，与原生 AEDE 整套跟踪闭环分列。[实验适配与真实历史三元组核对](../../experiments/tare/SIM.md)已完成。39 秒闭环需另行调度，首四扫等待、组内停顿和拒绝保留在实测时轴。
