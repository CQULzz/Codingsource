# Scout XYθ 导航与执行复核

[导航耗时、ROS 2 实测频率与配对复测](PERFORMANCE.md)

默认尝试构建 C++17 网格扩展，需 C++17 编译器和匹配的 Python 开发头文件。环境变量 `SCOUT_GRID_BACKEND` 取 `auto`、`native` 或 `python`。默认 `auto` 在扩展缺失或旧版缺少新接口时使用 Python。`native` 在这两种情况下中止。升级后请重新构建，并通过启动日志中的 `grid_backend` 确认实际后端。

原生后端在当前地图上批量检查停车、前进、倒车与转向，按原顺序返回首个拒绝原因和格点。它也合并跨图块的狭口，统计完整扫体的实测、先验、硬障和过期格。旧地图只能提供重新比对过支撑与否决位的停车失败记录。移动、转向和方向分数逐版检查。带风险否决或待补分数的动作仍经过 Python 检查。Humble 单线程发布器只复用未变的路径姿态和路网绘图点，每帧仍更新时戳并检查、序列化整组消息。

已归档返航可用 [compare_return.py](test/compare_return.py) 从同戳 HT、里程计与上次执行反馈重建。程序核对归档哈希、逐版授权和十个输出话题，不启动 ROS 节点。输入格式与命令见[复测说明](PERFORMANCE.md)。

从工作空间根目录运行。安装、权重和 GPU 依赖见[总说明](../../README.md)。真实回放不会启动跟踪器。仿真使用隔离域 77。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch scout_bringup replay.launch.py max_frames:=48 goal:=0.08,4.36,1.5707963267948966
ros2 launch scout_bringup replay.launch.py max_frames:=55 goal:=auto
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=3.2,0,0 variance_profile:=cmu
```

前三条准备命令执行一次。后三个启动场景每次选一个。RViz 的 **2D Goal Pose** 通过 `/goal_pose` 发送 map 坐标系下的完整位姿，覆盖当前目标。自动模式锁定第一个能从当前观测核验到达的未驶枢纽。手动等待可用总入口的 `goal:=manual`。

## 如何读结果

- 规划器严格配对同一时间戳的 `/scout/ht` GridMap 与 `/scout/odom`。241 × 241，0.04 m，八通道从 +x 起逆时针，每 45° 一档。GridMap 按列主序解包到原生 `[-x,-y]`。底盘半长 0.485 m，半宽 0.37 m。平移前缘分数门槛 0.50，原转 0.65。倒挡仍按车头方向核验。
- 任务内地图分块保存。新窗口替换当前支撑和分数，窗外保留最近观测。确认的硬冲突在单次任务内锁存，临时拒绝仅由新直接观测解除。中心和前缘均满足条件才可使用方向评分。仿真先验固定在原始起点 (0,0) 的 3 m 圆内，整格必须落在圆内。先验不进入直接测量或覆盖率。
- `/scout/navigation_status` 为 JSON。分别查看 `requested_goal`、`lattice_goal`、`planned_end` 和 `at_final_goal`。入口和出口用连续实姿核验，失败时清空路径。远目标未知时，只有仿真可先下发可复核的接近段，`intermediate=true`。原目标保持不变。到达必须匹配最终位置和朝向，不能据中间路点的跟踪回执判定。
- `/scout/path` 的首点为真实回读姿态。每一段对应 `/scout/actions` 的一个字符，`F/R` 表示前进和倒车，`+/-` 表示原地左转和右转。`/scout/global_path` 是路网路点。灰蓝为候选邻接，金黄为已验证有向边，玫红为撤边。每次地图改版清空当前解缓存，旧边只有复核成功才可作为候选。仿真经回读沿原动作推进时，逐段重验剩余轨迹。预算耗尽仅表示本次搜索未找到解。
- `measured_m2` 是历史唯一直接实测地面面积。`untraversed_m2` 为当前有效实测地面减去实测车姿间的保守整车扫体。两者分母不同。`/scout/untraversed` 只把此集合标 100，其余为 -1。回放的平移与转向混合段按相邻中心和最短航向插值，按最大位移和转角扩大包络。跳帧期间无法还原未知的实际曲线。候选路径从未写入访问记录。
- `swept_*` 为本次规划的扫体统计，`executed_*` 按相邻仿真回读估算刚完成的动作并对照新页。核对发令前证据使用下方 `check_commands.py`。覆盖率不由任何路径统计推算。探索时 `goal_type` 区分 `bootstrap`、`hub` 和 `none`。启动观测姿态仅在实测非空且固定先验足够时提出，并在当前地图验证后继平移和回撤。预测后继不会直接执行。

## 离线复核

以下命令读取已保存的真数据，均不会发控制消息。在工作空间根目录运行。先生成 `evidence/perception/registered/` 时序快照或保存仿真 rosbag，原始权重和观测文件均留在本机。

```bash
ros2 run scout_navigation audit_packet --paths --goal 0.08,4.36,1.5707963267948966 evidence/perception/registered/frame_{0001..0048}.npz
python3 src/scout_navigation/test/direction_audit.py evidence/perception/registered/frame_{0001..0048}.npz
python3 src/scout_navigation/test/check_commands.py evidence/sim/indoor_farwirecmu01/observations
python3 -m pytest -q src/scout_navigation/test/test_navigation.py
```

方向消融只比较同一观测上的选路机制。三种策略使用相同控制、实测支撑、预算和末姿，二维最小和最大聚合的输出再交给八方向原始分数复验。固定轨迹不提供另一决策下的未来观测。只据此不能推断实车安全或长期优势。

### 第二个目标如何改变选路

下面的脚本在独立实例按时间顺序首次锁定目标之后，才把同一目标交给三个无共享搜索缓存的规划器。每段动作的前缘穿格另用线段与闭格相交法校验。绘图依赖 Matplotlib 和 Noto CJK 字体。

```bash
python3 src/scout_navigation/test/direction_audit.py --goal auto evidence/perception/registered/frame_{0001..0055}.npz > evidence/navigation/direction_audit_causal55.json
python3 src/scout_navigation/test/plot_direction.py evidence/navigation/direction_audit_causal55.json evidence/perception/registered evidence/navigation/direction_causal35.png
```

在 16_40_20 记录第 35 帧，选择器第一次锁定 (1.92 m, 1.92 m, 26.565°)。八方向方案使用基元和一次 Hybrid A*，得到 2.139 m 路径。最大聚合给出 1.927 m 路径，其中一次转向需要前缘 (1.32 m, 2.28 m) 处的 45° 分数。该通道为 0.64445，低于 0.65 门槛，最大值为 0.99984。最小聚合在连续实姿入图时即被拒绝。

第 35–55 帧中，八方向和最大聚合各输出 4 条路径。前者都通过原分数复核，后者在第 35、36、38 帧分别有 1、6、2 个不合门槛的方向读数。第 37 帧两者持平。第 36 帧八方向耗尽 Hybrid A* 预算，第 55 帧最大聚合耗尽该预算。最小聚合没有输出。目标由八方向选择器产生，连续帧相互关联，这 21 帧不应作为独立试验估算成功率。

复用来源为 CQULzz/Codingsource 的 `148492cf03e90329860222953e7e7b20821829c6`。任务地图、路网和全向射线来自 `research/xytheta_prototype`。运动、前缘、扫体及连接器分别取自 `n39`、`n70`、`n71`、`n82`、`n85`，固定先验由 `c73/prior.py` 迁移。已修正连续运动调用超覆盖穿格时米和格数混用的问题。独立几何核验见 `test/readers.py`，不依赖生产穿格函数。

## 有限分辨率修复与强基线

ROS 参数 `search_profile:=baseline` 为默认配置。也可在统一入口选择 `search_profile:=repair`。两者共用入图、出图、扫体和方向风险检查。下例用同一真实记录前 55 帧自动选点。

```bash
ros2 launch scout_bringup replay.launch.py max_frames:=55 goal:=auto search_profile:=repair
```

每次地图改版都会清空搜索结果，前一版成功边必须逐段重新核验。8 cm 闭集的键仍然区分 16 种航向和 3 个挡位。两个相差 4 cm 的车身中心可能共享同一个位置键，但对应不同的地形证据。原 Hybrid A* 在此类位置合并后若队列耗尽，且确实记录过合并，`repair` 仅用该次连接未花掉的展开额度重新做 4 cm 搜索。单次连接最多 400 次展开，一个查询最多五次 Hybrid 连接、36 条新边、3,500 次全局 A* 展开。碰撞、低分、未知支撑和终挡约束都保留。没有证据表明失败源于合并时，仍按原流程处理。`repair_attempts`、`repair_connections`、`repair_expansions` 统计当前地图版上发生的细化、恢复连边和细化展开次数。

第 36 帧中，中心格 (8,42) 和 (8,43) 都朝 +y、前进挡、同一粗桶。两处右转所需的 90° 前缘分数分别为 0.649428 和 0.689056，恰好跨过 0.65 门槛。更早的 (8,38) 与 (8,39) 合并已使前进链丢失。原路网耗尽五次局部连接，粗搜索共展开 20 次。仅开启修复后，首条失败连接的粗搜与细搜分别展开 4 次和 33 次，最终整条路径 2.339 m，1,840 个扫体格均有实测支撑，75 个方向读数全部通过。此处仅核对规划路径。

### 实验复现

从工作空间根目录、加载安装环境后运行。以下脚本仅使用保存的 HT 数据，不发布控制指令。`compare_profiles.py` 还从手动回放审计记录中读取实际 RViz 点击的时间戳和位姿。

```bash
python3 src/scout_navigation/test/check_alias.py > evidence/navigation/alias36.json
python3 src/scout_navigation/test/search_audit.py evidence/perception/registered > evidence/navigation/search_paired_final.jsonl
python3 src/scout_navigation/test/search_audit.py evidence/perception/registered --sparse-only --repeats 5 > evidence/navigation/search_sparse_5.jsonl
python3 src/scout_navigation/test/compare_profiles.py evidence/perception/registered --manual-log evidence/replay/manual48.jsonl > evidence/navigation/profiles64_v1.jsonl
python3 -m pytest -q src/scout_navigation/test/test_navigation.py src/scout_navigation/test/test_refine.py
```

`search_audit.py` 按时序加载前 55 帧。固定任务取前 48 帧，独立自动选点器第 35 帧锁定目标后，第二项任务取第 35–55 帧。共 69 个目标与帧的组合，其中 48 个无法连续入图，14 个终态缺乏支撑，剩余 7 个才进入搜索。每次从同一实姿接入、同一地图新建互相隔离的缓存，无历史有效边提示。直接 Hybrid A* 同时检查 8 cm 和 4 cm 闭集，均允许终点快速连接。完整格 A* 以 4 cm、16 航向和实际挡位为标签，允许改进后重开。直接和完整搜索分别给足 200,000 次展开上限，所有成功结果都重走连续末段、整车扫体和独立方向穿格检查。

| 方案 | 有解组合 | 第 36 帧长度 | 第 48 帧长度 | 第 55 帧长度 |
|---|---:|---:|---:|---:|
| 冻结路网 | 6/7 | 连接调用上限 | 2.547 m | 4.597 m |
| 仅修复位置合并 | 7/7 | 2.339 m | 2.547 m | 4.597 m |
| 修复及有界降价，仅离线 | 7/7 | 2.043 m | 1.943 m | 4.597 m |
| 直接 Hybrid A*，8 cm 闭集 | 6/7 | 粗桶队列耗尽 | 2.138 m | 3.522 m |
| 直接 Hybrid A*，4 cm 闭集 | 7/7 | 2.043 m | 1.943 m | 3.836 m |
| 完整格 A* | 7/7 | 2.043 m | 1.943 m | 3.836 m |

代价为累计平移米数加累计绝对转角弧度数的 2/π 倍。该代价和实际执行时长须分开报告。额外的离线 `RefinedRoadmap` 使用余下预算改善已验证解，只接受相同终态且代价更低的路线。第 55 帧预算用尽，保留原解。第 47 帧代价降低时最小方向余量也从 0.0388 减至 0.0050。改价有代价和风险余量之间的取舍，未接入 ROS。额外的完整格对照 `full_turn` 共享细化的转向下界，允许任意沿已访问轴的分数步长，平面位移最省的松弛解最多用两条轴。遍历单轴及双轴组合，计入起终朝向间访问这些轴所需的最少转向。七个案例均与原始完整格 A* 的最终整数代价相同。

冷热仅区分当前地图的动作检查缓存，静态几何模板均先预热。两次都重建路网，禁用完整路径和旧边提示，单列构图、搜索、独立复核的墙钟和进程时间，不包含共同的传感器、地图加载和候选目标选择。五轮轮换顺序实测中，第 36 帧冷搜索中位数为原版 179.6 ms、仅修复 33.5 ms、另加降价 43.4 ms，构图分别约 79 ms。另六个案例仅修复的动作、扫体和展开数与原版一致。第 48 帧额外降价将冷搜索中位数从 45.3 ms 增至 128.7 ms。完整格加转向下界的直接搜索在多个短距离案例更快。样本只来自同一固定轨迹，不能推断总体速度、导航成功率或实际安全优势。

三条完整 64 帧时序的版本化输出见 `profiles64_v1.jsonl`。每帧断言旧层拒绝查询、新版缓存重置、旧边重验以及每条成功路径的精确终点和独立方向读数。自动锁定目标可发路径页数从 4 增至 5，固定目标从 5 增至 7，真实 RViz 手动记录保持 10。固定目标第 52、57 帧恢复，第 53 帧两者都有解，长度从 2.561 m 变为 1.425 m。第 52 帧最小方向余量仅 0.000557，真实安全性仍需独立验证。手动任务在第 48 帧收到目标，之前的等待页面不能算导航失败。

## 旧边撤销和未驶枢纽消融

以下命令在工作空间根目录运行。撤边图读取 `aligned55.jsonl` 和 `repair55_dds.jsonl`，在真实快照上重建前 37 帧，逐帧对照两份 ROS 日志的时间戳、车姿、目标、状态、动作串、路径长度、撤边和扫体读数。图中标记的旧边来自离线重建。

```bash
python3 src/scout_navigation/test/plot_repair.py evidence
python3 src/scout_navigation/test/hub_audit.py evidence/perception/registered evidence/navigation/profiles64_v1.jsonl > evidence/navigation/hub_audit_v1.jsonl
python3 src/scout_navigation/test/summarize_hubs.py evidence/navigation/hub_audit_v1.jsonl > evidence/navigation/hub_summary_v1.json
python3 src/scout_navigation/test/terminal_audit.py evidence/perception/registered evidence/navigation/hub_audit_v1.jsonl > evidence/navigation/terminal_audit_v1.jsonl
```

`repair36_37.png` 展示一次真实观测更新。第 36 帧，上一帧的首条边因扫体格 (−0.16, 1.16) m 受拒。第 37 帧，旧枢纽前缘 (1.32, 2.28) m 处的 45° 分数从 0.662302 降至 0.601084。两条旧边都要在该位置转向，因而同时撤销。新路径保持直行经过该处，长 1.721 m。回放车姿来自记录，不能由此推断执行其他动作后的观测。

在上述三条 64 帧任务中，81 个组合还未获得目标，75 个在共同入口或终态检查时受拒。其余 36 个组合使用同一真实车姿和同一终点，逐个新建空搜索缓存。删去中间枢纽时仍保留显式终点，地图、扫体、所有方向读数及运动约束均不变。直接搜索不受路网 1.6 m 邻接半径限制。

| 方法 | 36 个可搜索组合中返回路径 | 其中超出 1.6 m 的 6 个组合 | 构图及查询合计中位数 |
|---|---:|---:|---:|
| 修复版路网 | 22 | 6 | 144.6 ms |
| 移除按保守访问半径判定的未驶枢纽 | 17 | 1 | 137.2 ms |
| 移除中心不在实测扫体内的枢纽 | 15 | 0 | 142.9 ms |
| 直接 4 cm Hybrid A* | 22 | 6 | 189.6 ms |
| 完整 4 cm A* 与转向下界 | 22 | 6 | 20.2 ms |

两种未驶定义不同。在线访问半径由外接圆、半格对角线和 0.10 m 余量组成，容易把接近车辆但仍在扫体外的中心标为已访问。实际扫体定义按相邻实测车姿估算。移除后者损失的 7 条路径中，有 6 条超出邻接半径。两个直接搜索均能解出路网找到的全部目标，未发现路网独有的可达组合。按前 2,000 次局部搜索展开计，两个直接方案分别返回 20 和 21 条。自动目标第 55 帧，路网用了 1,200 次局部展开，完整格用了 2,799 次，前者的名义代价也从完整搜索的 5.689 增至 8.040。全局图搜索、构图和基元检查仍有单独成本，不能按局部展开数推算等时限结果。

上表为逐组合一次冷缓存采样，计时含建图和查询，不含共享的任务地图、输入与独立末端复核。为了只改变可用枢纽集合，两个删点方案也先提取全量枢纽再筛除。全部 14 个完整格正向搜索耗尽的组合都可用末端反向检查独立解释。13 个组合最后一步的 4 种动作全部被拒。固定目标第 56 帧仅有 5 个格姿可反向到达，外部的 12 条入边全部被拒。该检查放宽挡位约束以保守判断，最多检查 100 个格姿，超出时结论为未知。目前仅用于离线解释，不改变线上规划。

### 五方案共享的终点反查

```bash
python3 src/scout_navigation/test/hub_audit.py evidence/perception/registered evidence/navigation/profiles64_v1.jsonl --terminal-precheck 100 > evidence/navigation/hub_reversed_v1.jsonl
python3 src/scout_navigation/test/summarize_hubs.py evidence/navigation/hub_reversed_v1.jsonl > evidence/navigation/hub_reverse_summary_v1.json
```

预检在独立动作缓存中执行。各方案计入相同的预检耗时，不复用反查过程的通过性缓存或路径提示，原正向上限保持不变。14 个封闭终点直接拒绝，这组反查耗时中位数为 0.39 ms。22 个未确定组合继续走原搜索。五方案各自的返回状态是否成功、动作串、代价和扫体均与不反查时相同。36 个组合内，反查、构图和查询合计中位数依次为完整修复路网 115.46 ms、按访问半径删点 109.22 ms、按实测扫体删点 105.83 ms、直接 4 cm Hybrid A* 10.26 ms、完整 4 cm A* 与转向下界 10.18 ms。此处仅用于对照，ROS 规划器不启用反向预检。

## 远目标绕行与执行检查

只有仿真指定目标可下发中间观察段。默认 `prefix_profile:=progress` 先尝试净进度至少 0.20 m、距当前格姿 0.24–1.60 m 的实测枢纽，再尝试固定先验内的边界姿态。远目标缺支撑时，实际下发终点为 `intermediate_target`，原始目标始终保持。确认硬障仍会否决指定终点。回放和实车不使用启动先验。

可选的 `prefix_profile:=detour` 在上述候选均不可用时，允许观察点暂时远离终点。已知远目标在候选图中连接失败或预算耗尽时也允许提出观察段。只考虑中心未被实测扫体覆盖的实测枢纽，选取到根 0.40–2.80 m 且预计能看到当前车姿未见的首个未知格的位置。每个候选按 360° 可见性去重，不因原地旋转增加预测收益。以预测增量、额外绕行距离及已核验的接入代价筛选。还必须从实际到达挡位验证反向返回、向外延伸至少 0.24 m、延伸后原路返回。对当前最终目标记住已耗尽的观察位置，后续不再把其 0.40 m 内的位置作为新观察站。这一限制不禁止经过该处或抵达真正的终点。所有证明只对当前观测有效，实际动作必须继续逐页复核。

```bash
python3 src/scout_navigation/test/diagnose_prefix.py evidence/sim/indoor_door_baseline01
python3 src/scout_navigation/test/check_detour.py evidence/sim/indoor_door_baseline01 > evidence/navigation/door_detour_v1.jsonl
source /mnt/data/lzz/Orin/workspace/sim_arm64/ros_overlay/install/local_setup.bash
python3 src/scout_navigation/test/control_boundary.py > evidence/navigation/control_boundary.json
```

第一轮 Indoor 狭口任务只下达 (1.16, 16.36, π/2)，第 45 帧到达 (0, 1.20, π/2) 后连续八次没有可核验前缀。停在距离狭口入口约 13.61 m 的位置。完整 CDR 对照到第 44 帧状态和动作相同。第 45 帧绕行策略建议朝 (0.96, 1.00, π) 行驶 1.007 m，至最终目标的距离暂增 0.157 m，预测可见 28 个新增前沿格。1,230 个规划扫体格中有 1,150 个实测、80 个使用先验。35 个方向读数中 16 个有分、19 个依赖先验。离线回放在首次动作分歧处停止，不能证明随后能驶过狭口。

`control_boundary.py` 从仿真包导入控制器的单步函数，只读取保存的里程计、路径、同戳许可与实体轨迹。五份 Indoor 与 Tunnel 记录中 318 次后续回读包括 305 次非静止，含 28 次部分平移和 24 次部分转向。对照单步命令、时间戳、版本和实体位姿均一致。该结果不包含轮胎打滑或真实硬件。可选的沿途探索计时策略还会接收通过核验的连续入图动作。真实回放第 48 帧接入动作 `+R-` 在控制器默认速度上限下额外计入 5 个控制周期。默认 pair 的行为保持不变。

### 狭口任务的发令证据与后续观测

从工作空间根目录读取归档。需要已经安装的 ROS 消息定义，脚本仅反序列化 CDR，无需启动节点。

```bash
python3 -B src/scout_navigation/test/replay_prefix.py evidence/sim/indoor_door_detour01 > evidence/navigation/door_detour01_review.json
python3 -B src/scout_navigation/test/detour_observation.py evidence/sim/indoor_door_detour01 evidence/sim/indoor_door_baseline01 evidence/navigation/door_decision
python3 -B src/scout_navigation/test/prefix_orientation.py evidence/sim/indoor_door_detour01 --limit 469 > evidence/navigation/door_orientation.json
```

独立运行的绕行版和原版在前 45 帧有完全相同的 HT 和里程计 CDR 哈希，前 44 帧动作串相同。第 45 帧原版停止，绕行版发出观察段。第 46 帧才出现首次输入差异。脚本在第 45 帧冻结预测首格集合与已测面积，随后对照实体回读。第 83 帧实际到达观察位姿 (0.96, 1.00, π)。期间距最终目标暂增 0.157 m，实测新增 5,344 格即 8.5504 m²，其中包括预报的 28 个首格中的 22 个。总面积增量包含行进期间的全部新测格，不能全部归因于到达位姿。

该次归档有 483 个实体回读、470 对 HT 和里程计、470 个导航状态。导航状态从第 470 帧起出现缺口，连续核验范围截止于第 469 帧的发令和第 470 帧的回读。12 次观察段决策、457 次余段重验对应 469 次非静止动作，逐步复核发令版本、动作、车体扫过的格和独立穿格得到的前缘读数。115 次实体扫体部分依赖先验，798 个方向读数中 85 个依赖先验。第 469 帧中心 (2.88, 8.96) m，距目标仍有 7.60 m，尚未进入狭口。图见 `evidence/navigation/door_decision.png`。

同一记录有九处选择了实测中间枢纽且无需连续入图。固定当帧地图、中心和挡位，保留回撤与后续平移核验，离线比较已选朝向与沿来路、沿目标方向的近邻朝向。第 99 帧持平，其余八处各自的控制周期估计从 44 减至 34。每处独立比较首次决策，不能把各处收益累加成另一条实际轨迹的节省时间。

### 增量构图离线对照

```bash
python3 -B src/scout_navigation/test/incremental.py evidence/perception/registered evidence/navigation/incremental_witness_real64.jsonl --limit 64 --witness
python3 -B src/scout_navigation/test/incremental.py evidence/sim/indoor_door_detour01 evidence/navigation/incremental_witness_detour469.jsonl --limit 469 --witness
```

两种方法从当前同一地形层各取空动作缓存，逐帧轮换先后顺序。重新排序候选并提取窄口。整车支撑窗口按 16 个航向及全部动作模板取最大整数半径，逐块比较精确字节。只有窗口相同才复用该格姿和动作的支撑布尔值。启用 `--witness` 后，如果上次导致拒绝的扫体格仍缺支撑，可以直接排除该动作。方向分数、低分锁存、先验计数、裕量和旧边拒绝细节均使用当前地图。此对照不复用任何旧路径许可。

| 归档 | 帧数 | 全量中位耗时 | 使用支撑窗和拒绝格的中位耗时 | 旧边重验 / 撤销 |
|---|---:|---:|---:|---:|
| 真实回放 16_40_20 | 64 | 70.31 ms | 65.87 ms | 14 / 8 |
| Indoor 绕行连续段 | 469 | 123.19 ms | 64.61 ms | 22 / 0 |
| 同一连续段末 20 帧 | 20 | 144.82 ms | 73.05 ms | 1 / 0 |

逐帧比较站点、航向、窄口和每条旧边复核结果，并对照仿真的已记录动作。中位数只计上述提取与旧边复核，不含共同的地图融合、搜索、控制和感知。时间大部分用于候选站点，旧边样本稀少。单独比较整窗但不复用拒绝格的更早测试中，真实 64 帧从 74.16 ms 增至 86.84 ms。不同轮次的墙钟数会随同机负载变化。不能据此断言整体系统具有相同比例的加速。

### 可选的局部支撑复用

统一入口参数 `update_profile:=full` 保持原行为。选择 `update_profile:=incremental` 后，图刷新时才使用上述整窗和阻塞格复用。每个窗口半径 17 格，包含车体、前缘读数点和对应底盘中心。任务对象改变或版本不连续时丢弃上一版缓存，过期地形层拒绝查询。每一条旧边逐个动作检查，遇到缓存中的支撑拒绝会重新寻找当前首个拒绝格和原因。规划、实际控制余段和最终扫体复核继续走当前地形层。状态新增 `update_checks` 计数。站点排序和窄口提取仍遍历全图。

```bash
python3 -B src/scout_navigation/test/compare_updates.py evidence/perception/registered --limit 64 > evidence/navigation/update_online_real64.jsonl
python3 -B src/scout_navigation/test/compare_updates.py evidence/sim/indoor_door_detour01 --limit 469 > evidence/navigation/update_online_detour469.jsonl
python3 -B src/scout_navigation/test/compare_updates.py evidence/sim/indoor_door_detour02 --limit 719 > evidence/navigation/update_detour02_719.jsonl
python3 -B -m pytest -q src/scout_navigation/test/test_updates.py
```

两个独立的规划器实例各自从空任务按时间接收相同的观测。逐帧比对整条动作、路径、所有非计时和非配置状态、实际扫体位图、当前未驶位图、历史访问、方向枢纽、边与撤销反馈。真实 64 帧和第一次绕行 469 帧相同。纳入任务地图、实测车体记录、连续入图和图刷新后的单轮中位耗时分别为 115.87→114.06 ms 和 202.10→145.34 ms，未包括路径搜索和控制。在第二次绕行前 719 帧，两组都保留 `detour`，只改变更新方式。两边逐帧相同，27 条旧边全部重验，0 条撤销。该次摄取耗时中位数 224.62→159.07 ms，只代表该段同轨迹输入。专项回归把真实 HT 快照平移到四个负坐标分块交界，并受控改变单个证据位或方向通道，覆盖临时拒绝解除、硬障锁存、跳版、换任务、首个拒绝格变化和缺分。此类扰动仅用于检查缓存失效。

### 方向评分缺口前的观察动作

`prefix_profile:=probe` 仅适用于指定目标仿真。原 `progress` 和 `detour` 配置保留。目标已能停车但完整连接失败时，若距目标超过 0.32 m，也允许尝试中间观察段。常规接近枢纽失败后、远处绕行之前，在当前格姿周围 1.6 m 内最多展开 160 个标签，沿已经核验的动作寻找实测且车身未驶过的中心。要求净接近目标至少 0.20 m，最后一步为平移，沿同方向再走一步必须更近且因缺方向分数受拒。禁止执行缺分步。必须能停车，并从实际到达挡位按逆动作回到格姿，再反向走完连续入图动作回到实测起姿。确认后登记有向边供下一版重验。回撤是当前图上的可行性检查，不会自动执行。新图仍可能撤销该边。

```bash
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=1.16,16.36,1.5707963267948966 variance_profile:=cmu terrain_profile:=flat search_profile:=baseline prefix_profile:=probe update_profile:=full
python3 -B src/scout_navigation/test/check_probe.py evidence/sim/indoor_door_detour02 > evidence/navigation/probe02_causal.jsonl
python3 -B src/scout_navigation/test/probe_boundary.py evidence/sim/indoor_door_detour02 --version 719 > evidence/navigation/probe_boundary719.json
python3 -B src/scout_navigation/test/crossing_audit.py evidence/sim/indoor_door_detour02 --version 719 > evidence/navigation/crossing02_719.jsonl
python3 -B src/scout_navigation/test/check_passage.py evidence/sim/indoor_door_detour02 --version 719 > evidence/navigation/door02_aperture719.json
python3 -B src/scout_navigation/test/passage_summary.py evidence/sim/indoor_door_detour02 --bounds .6479683 1.7088 14.79743 15.79743 > evidence/navigation/door02_paired_geometry.json
```

第二轮 `detour` 仿真共 942 对 HT 与里程计，942 条导航状态，943 个实体回读。结论仅使用连续配对的前 942 个回读。车身在第 711–730 帧与开口重叠，车心没有穿过入口。第 935–942 帧连续八次无可验证观察段后停车，车心 (3.84, 15.36) m，距目标仍有 2.8605 m。五个进程正常退出。

第 719 帧原版转向侧方，经 3.46204 m 到另一处观察点的方案预测仅有三个新增首格。此时路网报告的三个窄口均位于目标开口以外。完整 4 cm XYθ A* 用尽 200,000 次展开。独立检查终点的 16 个朝向，12 个连停车所需支撑都不全，其余四个的四条最后入边均被拒。仅取消历史低分锁存也无变化。指定朝向的两个平移动作缺前缘评分，两种原转缺扫体支撑。这一帧不能完成整个目标。

仅在离线评价时使用入口位置，在线算法没有门口坐标。第 515 帧第一次在窗口内覆盖入口纵坐标，第 527 帧首次有满足支撑的跨线动作，第 667 帧才出现同时有方向许可的跨线动作。第 719 帧前进、倒车和斜向合计 472 种正向跨入口平移中，244 种缺支撑、208 种遇到拒绝格、15 种缺分、3 种低分，仅两种朝 −y 倒车通过。车心跨越第 377–395 行前方的 19 条横截线时都没有可用动作。撤去历史低分约束后依然如此。

上述 472 个动作按车心跨线定义。取 16 个朝向的前进或倒车，保留 Δy 为正且线段与开口内 y=14.79743 m 横截线相交的所有起点。长度跨两格的斜线会检查两种起始行。先逐动作检查运动扫体与前缘分数，再检查终态停车。两条通过的动作均为 h=12 的倒车，起点 (31,369) 或 (32,369)，终点 y=370。车头仍指向 −y，因此分别读取同列 y=357、358 的 k=6 分数。x=32 再倒车到 y=376 时，下一步要查 y=364 和 365，前者为 0.7252，后者无分。原 `detour` 实跑直到第 872 帧才首次在 (32,365,6) 获得分数 0.56872。这是另一条轨迹的后续证据，不能用于第 719 帧。另一个感知统计只比较正向直行，以 x=26..33、车心起始 y=357..408 的 416 个前进动作计算正向读数，去重后共 424 个前缘格。两个统计的动作和分母不同。

`check_probe.py` 比对到首次动作分歧即止。在前 718 帧与原记录一致，第 719 帧提议由 (1.32,14.40,−π/2) 到 (1.28,15.04,−π/2)，长 0.64944 m，924 个扫体格全为实测，23 个方向读数无需先验。最小方向余量仅 0.003119。下一步会缺少 (32,365,6) 的方向分数。该提议仅在当帧地图离线核验，实际是否穿过入口要另看独立闭环。上方新试验的启动命令保留 `update_profile:=full`，与第二轮原版只改变 `prefix_profile`。离线 `check_probe.py` 的新分支使用增量更新，另由同为 `detour` 的独立 719 帧对照隔离更新方式的影响。受控回归分别使用原起点和偏移 4 mm 的起点，验证反向接回实姿。再把一个方向分数改为 0.01，下一版必须撤销观察边且不得沿用原余段。

### Garage 下坡的局部复核

```bash
python3 -B src/scout_navigation/test/grade_prefix.py evidence/garage/grade10_down_01 > evidence/navigation/grade_down145.json
```

10 m 下坡在第 145 帧连接预算耗尽，中心 y=5.76 m。归档窄带只覆盖中心横向各九格及两个轴向通道。用逐帧哈希绑定的原始带检查直行及原路回撤，至 6.72 m、7.36 m 和 9.72 m 均通过。到 9.76 m 首次缺少 (0,256,2) 的评分，完整终段共缺七格。新策略遇到该预算拒绝会尝试已测枢纽，但当帧评分边界离车 3.96 m，超出探查半径。仅凭窄带无法确定路网会选择哪个枢纽，也无法评价随后实际观测。

### 第一次缺分观察的实际闭环

同一 Indoor 单目标任务采用 `probe` 和全量更新。第 719 帧首个缺分观察计划获得许可，实际只执行两次原转，每次 +0.12 rad。前缘读数 (32,354,k=6) 依次为 0.503119、0.502820、0.499612，第三次已低于平移门槛 0.50。第 721 帧原串第 7 步倒车和逆串第 10 步前进均失效。规划器放弃余段并重规划。第 720 帧有一条旧边重验，第 721 帧的边变化列表为空，因此此处只记录余段失效。第 939–946 帧连续八次拒绝，终点误差 2.86049 m，未通过。归档中有 946 对同戳 HT 与里程计、946 条决策回执和 947 个实体回读。最后一个回读没有下一轮决策，不计为额外配对。

从第 719 帧起，在每张新图上单独复核已经执行的动作能否原路回到发令姿态。228 个时点中 215 个能回，13 个因方向分数缺失被拒，发生在第 861–865、939–946 帧。这些拒绝没有扫体支撑缺口。第 876 帧才首次收到 (32,365,k=6) 的评分，不能倒用于第 719 帧。原路回撤可行性不代表执行过回撤，也不能排除其他返程。

~~~bash
p=evidence/sim/indoor_door_probe01
python3 -B src/scout_navigation/test/probe_steps.py "$p" --stop 728
python3 -B src/scout_navigation/test/return_audit.py "$p" --version 719
python3 -B src/scout_navigation/test/channel_contract.py "$p" 719 720 721 725 861 876 939
python3 -B src/scout_navigation/test/probe_alternatives.py "$p" --begin 719 --stop 721
~~~

七帧 CDR 的 683,912 个有分通道值逐个对照消息中原始数据，64 种离散动作的前缘穿格一致。索引按车头方向取八扇区，正交偏 12 格，斜向两轴各偏 9 格。前进和倒车使用同一车头方向的评分，平移门槛为 0.50，原地转向为 0.65。此处只核对工程读数和门槛，HT 训练数据没有独立倒车标签，不能据此证明倒车动力学安全。

### 可选的雷达中心观察分支

只有指定数值目标、启用仿真先验、域 77 的平面 Indoor 和 Tunnel 导航入口支持 `prefix_profile:=sensor`。入口校验场景、射线表散列和 `aede_planar_helios` 标定。默认仍是 `progress`。真实数据、其他传感器、Garage 和自主探索均不采用该外参。

从 `rays.bin` 中按每束 56 字节读取编号、时间偏移、发射位置和方向。两个场景各有 48,845 束，表的 SHA-256 均为 `2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662`。车体系发射环轴心 (0.1725, 0, 0.84849) m，半径 0.03498 m。根据每对实测底盘姿态的平移和最短转角插值，轴心采样间距上界为 2 cm。候选轴心至历史采样点的最近距离必须大于两倍环半径加半格对角线及 1 cm 插值余量。已到过或已选过的底盘中心整格去重，不因原地转身得分。已驶位图始终使用实测整车扫体。

保留原有 160 次队列展开。常规枢纽和缺分探测都无候选且目标停车通过时，才从车身曾扫过、仍有实测支撑的格中寻找新的雷达观察位置。对当前和候选轴心各用 96 条全周射线估计 2.4 m 内的首个未知格，遇到遮挡即停，至少需要一个新增首格。它只预测可能观测到的格，不能预测方向评分一定补齐。用相邻航向侧移连接，单独限制为最多 160 个基元串，保留原 1.6 m 范围、名义代价上限、方向门槛、停车及正反核验。新建观察段时复核连续入图和反向接回实测起姿，每张新图重新核验未完成的路线。仅对该分支，与控制器一致地跳过位置差不超过 1e−12 m 且角差不超过 1e−10 rad 的已完成原转。

~~~bash
p=evidence/sim/indoor_door_probe01
python3 -B src/scout_navigation/test/scanner_contract.py
python3 -B src/scout_navigation/test/check_probe.py "$p" --profile sensor --update full
python3 -B src/scout_navigation/test/sensor_work.py "$p" --begin 719 --stop 721 --repeat 5
source /mnt/data/lzz/Orin/workspace/sim_arm64/ros_overlay/install/local_setup.bash
python3 -B src/scout_navigation/test/sensor_partial.py "$p" --version 719
python3 -B -m pytest -q src/scout_navigation/test
~~~

逐版重放在第 721 帧首次出现规划分歧，前 720 帧所核对的动作、目标、支撑和方向门数均与原记录一致。该帧只有 (31,371,h=12) 通过观察位置筛选，原方法因车身已覆盖而排除。路径到 (1.24, 14.84, −π/2) 长 1.65889 m，原绕行计划长 3.64093 m。1,179 个扫体格均实测，55 个方向门均有分，离散往返最小余量 0.139088，计入连续入图和接回实姿后为 0.101477。雷达轴心 (1.24, 14.6675) m，距离最近历史轴心 0.44721 m。只预测增加 **1 格** (45,418)。下一步缺少 (31,360,k=6)，两格不同，无法保证补齐或通行。

同版交错运行五轮，原探测 389 次动作查询，中位 13.19 ms，无候选。加后备共 890 次查询，中位 135.76 ms。后备试了 46 个基元串，逐步检查 387 次，正反向独立复核各 42 次。相同 890 次查询预算用于扩大原队列，中位 31.89 ms，仍无候选。上限改为 12,000 次展开，19,510 次查询仍无候选。查询次数包含缓存命中和重验，不含几何排序和可见性射线等运算。这里只测候选生成，额外开销明显，无法推断整个导航系统的收益。

实际控制器函数在第 719–724 帧给出的动作仍与原回读一致。第 725 帧跳过约 1.51e−14 rad 的已到位残差后首次产生控制分歧，原记录前进 0.06 m，新路径要求原转 −0.12 rad。此后停止摄取原轨迹 CDR。只固定第 725 帧地图作控制接口回归，51 个计算步骤到达候选姿态，逐步正反核验最小余量 0.137095。4 mm 位置偏离、反向偏转、去掉一个评分或一个支撑格均拒绝。以上检查使用已归档的地图与离线控制函数，真实新观测仍可使路线失效。

### 实测轨迹回退与终点缺分诊断

两项实验开关互相独立，默认均为 `none`。仅在本机域 77 的 Indoor、Tunnel 定高数值目标下使用。保留 `search_profile:=baseline|repair` 与 `update_profile:=full|incremental` 的原设置。已协调仿真时段后，可在工作空间加载安装环境，并用下例同时启用两项。

~~~bash
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=1.16,16.36,1.5707963267948966 prefix_profile:=sensor recovery_profile:=measured terminal_profile:=evidence
~~~

- `recovery_profile:=measured` 要求 `prefix_profile:=sensor` 和雷达标定。仅在里程计证实曾到达该次观察终点且普通规划无法提供核准前缀时，才沿同一次探测的实测轨迹逆序寻找回退段。每个子步和停车均在当前地图核验，要求控制几何、整车支撑与方向门同时通过。找到可逆的新视点分支或回到原探测起点后停止回退，按新观测重新规划。旧分支不能授权发令。回退中每个版本检查实姿与剩余路段，停滞、偏离、拒绝或新失效均清空动作。记录见 `recovery_proof`。几何不同的雷达轴心不能保证测到新地形。
- `terminal_profile:=evidence` 要求 `prefix_profile:=detour|probe|sensor`。每一版重新检查终点停车及必要方向分，缓存仅含几何。对接出动作非空的精确目标，取生产接出函数所允许的连续连接族，按实际分拆后末动作求共同读点，仅作诊断。对接出为空且仍需进入目标格的情形，枚举最后一个格动作 F、R、正转、反转。仅当四者的共同必要读点都因无分被拒、起终姿支撑有效且距离满足原观察前缀门槛时，才跳过该次终点搜索，仍允许核准的观察和实测回退。已到达、空格路径、无接入、支撑失效、存在可用先验或低分否决均不能据此跳过。硬障优先停车。分数恢复时若观察余段仍有效，另试终点查询，失败则保留该余段。详见 `terminal_evidence`，其中 `search_skipped` 只描述本次终点查询。该必要条件无法证明全局无路，恢复分数也不等于存在可行路径。

本机归档回归可用 `python3 -B -m pytest -q src/scout_navigation/test/test_optional_profiles.py`。其中读取原始 CDR 的测试在缺少本机档案时跳过。第 30、31 帧来自 t119 的同一轨迹，用另设数值目标复核缺分、复得与失败重试，不能据此声称新目标闭环到达。早期实测回退闭环使用另一版入口，在 Indoor 狭口发生两次实际回退并重选方向，最后仍因连续拒绝停住，未到达目标。新开关组合的能力须由独立闭环另行确认。
