# Scout · 复杂地形导航与探索

**[接手请先读交接手册](../HANDOFF.md)** · [发布版构建与启动](../ROS2.md)

**[打开 Scout 中文离线演示](evidence/visual/index.html)** · [按专题查看启动命令](evidence/visual/launch_guide.html) · [运行 ROS 2 与 RViz](tools/SCOUT_DEMO.md) · [统一入口验证](evidence/replay/unified_01/README.md) · [研发记录](AGENTS.md)

**[从一个入口启动 ROS 2](#在本机启动)**。先加载本机 Humble 和工作空间，再运行 `ros2 launch scout_bringup scout.launch.py check_only:=true` 检查默认九月实录的配置。去掉检查参数会打开 RViz 和真实数据回放，回放没有车辆控制。用 `mode` 切换导航、探索和 Garage 仿真。原四个专用入口继续可用。

离线演示从隧道实走开始，可切换到实录换点、室内探索、返航、坡面和失败复盘。本机直接打开，无需启动 ROS。Git 克隆不含 `evidence/` 下的实录、图片、查看器和核验记录。[首页源码与还原方法](tools/inspect_scout/README.md#本地演示总入口)随工具保留。

**主安装更新。** 回放、导航和探索可以[按变化更新路网](tools/SCOUT_DEMO.md#按变化更新路网)，默认仍为全量更新。规划器计算连续动作扫过的车身范围时，会跳过上一步已覆盖的重复格，逐动作检查方向风险。[主安装 409 项测试通过](evidence/replay/sweep_main_01/regression_01.log)。室内返航的离线重算显示长路线受益较多，短路线有退化。586 次回调均超过 100 毫秒，尚未验证在线实时性。

2026-12-22 本地主安装已合入实录重选、定时返航和实姿图层。原默认行为保留。[20 秒触发](evidence/replay/return20_02/README.md)时室内与隧道均返抵初姿并停稳。[30 秒触发](evidence/replay/return30_01/README.md)时隧道返抵，室内距家 8.67 米失去连接并停车。以上现场均使用同源独立安装。主安装已构建核对，尚未重跑这些闭环。

**2026-12-23 · 室内 30 秒返航对照。** 两次定高仿真在第 380 版读到同一输入。[默认档](evidence/replay/return30_01/README.md)失去连接，在距家 8.67 米处停车。[显式绕行档](evidence/replay/return_detour_01/RESULT.md)先后抵达两个实测枢纽，第 482 版重新接通整路，第 744 版回到初始位置和朝向，随后停稳。返航 10.90 米，其中倒车 8.70 米。[逐版核对](evidence/navigation/return_detour_actual01/README.md)显示本场只用到普通实测枢纽，专门的观察绕行未触发。实跑使用独立安装，主安装尚未重跑。见[两条命令](tools/SCOUT_DEMO.md#室内-30-秒返航对照)和[合入前复核](evidence/replay/detour_merge_review_01/README.md)。已发布检查点保留原版。

**[并排看返航实屏和十月点拖](evidence/visual/rviz_03/index.html)**。 [室内刚切换返航](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_indoor_v301.png) → [室内撤边停车](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_indoor_v380.png) · [隧道刚切换返航](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_tunnel_v301.png) → [隧道回到初姿](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_tunnel_v515.png)。这四张 RViz 总览重放同一批仿真归档的原始消息。紫线是实际行驶轨迹，白线是当帧核准的路线。[同批跟车页](evidence/replay/private_overview_release_02/diagnosis_01/README.md)在室内首张因两线重合而未通过。12 月 23 日只加宽归档视图中的紫线，[四张跟车原屏与全图对照](evidence/replay/private_overview_release_03/review_01/README.md)均已核对。

**室内探索，39 秒四组对照。** [覆盖曲线与四条实迹](evidence/visual/cross391_prep/cross391.png) · [同目标下的路线与实控](evidence/visual/cross391_prep/cross391_mechanism.png) · [逐帧核验](evidence/visual/cross391_prep/README.md)。本场采用沿途信息率选点时，两种求解器的实测面积积分均高于前沿选点。沿途稀疏路网的积分最高（2,664.11 m²·s），沿途完整格的末面积最大（114.69 m²）。每种组合仅运行一次，不能据此判断普遍优势或实时性。

**原地转向后能否继续返航？** [独立试验](evidence/replay/pivot02_handoff_01/RESULT.md)在第 380 版开始右转，11 拍后找到新路，又走了 1.659 米。第 455 版起搜索预算耗尽，最终停在距家 8.36 米处。[旧路所缺的两格](evidence/navigation/return_pivot_actual02/README.md)到第 424 版、车辆已经换位后才同时恢复，旧路始终未接通。原地重观仅在独立安装测试。主程序使用[默认与可选绕行命令](tools/SCOUT_DEMO.md#室内-30-秒返航对照)，可对照[两场 RViz 原图](evidence/visual/return380_prep/detour_rviz.html)。

独立 ROS 2 Humble 工作空间。上游为 [Codingsource](https://github.com/CQULzz/Codingsource/tree/148492cf03e90329860222953e7e7b20821829c6)，本机位于同级目录 `../upstream/Codingsource`。以前工程与数据保留在原处。开发边界与恢复说明见 [AGENTS.md](AGENTS.md)。

[坡上转向](#坡上转向与横坡) · [狭口回退与改线](#实测回退与改线) · [10 m 双向坡面](#garage-坡面闭环与历史失败) · [真实回放与换点](#在本机打开真实回放) · [仿真导航与探索](#仿真导航与探索) · [狭口复验](#indoor-狭口的局部探入与回撤) · [探索对照](#两场连续探索与单场策略比较) · [重建](#安装与重建)

**[直接打开十月实录离线查看器](evidence/visual/oct86_viewer.html)** · [操作说明和数据核验](tools/inspect_scout/README.md#十月实录-358-帧双方案离线查看器)。从 **v23** 开始，点击方案卡对照原回放签发的锁定目标路线与 `auto_reselect` 在原图上独立重算的路线。两者共用 358 帧实录位姿，均未控制车辆。拷贝时请将入口和相邻的 `oct86_layers/` 文件夹放在一起，保留全部 352 个数值分块。

**[直接打开室内探索离线查看器](evidence/visual/indoor391_viewer.html)** · [操作说明和数据核验](tools/inspect_scout/README.md#indoor391-自主探索离线查看器)。回放来自专用版本 v31b 已封存的 Scout 仿真。打开“重选时暂停”，在 **v1、22、85、196、314** 查看五次选点和原候选，在“面积曲线”查看累计实测面积。五次均未选后继。39 秒截止时第五段尚未完成，末帧的剩余计划未执行。

**[直接打开隧道离线查看器](evidence/visual/tunnel_main_viewer.html)** · [操作说明和数据核验](tools/inspect_scout/README.md#tunnel-主安装-237-帧离线查看器)。浏览器可直接打开本机文件。内容来自主安装 `32d4079` 的历史仿真，不提供实时控制。跳到 **v131**，打开“计划扫体”和“方向读格”，可看到路线经过的 3 个已测未驶中间站。v237 仅有新观测与执行回读，地图由当帧观测和实姿递推，已清除旧计划。

**[直接打开隧道 rolling 单臂复盘](evidence/visual/rolling_viewer.html)** · [操作说明和数据核验](tools/inspect_scout/README.md#tunnel120-仅-rolling-单臂--两次尾段缺分与停车)。在 **v502、v506** 查看两次远段方向分缺失。近段来自原始路径消息，未签发的远段按已存动作串还原。第七站之后车辆实际倒行 0.68 m，实测面积没有增加。

**室内单目标失败复盘。** [Short26 总图](evidence/visual/short26/overview.png)与[逐拍核对](evidence/visual/short26/README.md)记录 888 次实姿回读。仿真车驶过 18.45 米，最后距目标 24.25 米，未进入指定闸区。实际执行中有 12 次同位往返转向。此场不能判断门洞可否通过。

## 在本机启动

在 Jetson 的新终端加载主工作空间。新环境先按[安装与重建](#安装与重建)准备依赖。原始 bag、模型、场景和以下本机证据均不随 Git 分发。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

启动前可先读各模式参数和执行一次静态预检。带星号的选项仅在对应模式生效。

```bash
ros2 launch scout_bringup scout.launch.py --show-args
ros2 launch scout_bringup scout.launch.py check_only:=true
```

加上 `check_only:=true` 可检查下方任一模式的启动选项和 HT 主权重文件是否存在。回放还核对袋目录的 `metadata.yaml`，定高仿真核对 `scout_sim` 包，坡面仿真核对 Garage 启动文件和插件。检查不启动任何节点，不验证模型、GPU、完整场景、物理或执行器。另见[感知资产逐项检查](src/scout_perception/README.md#在新目录部署)和[仿真环境配置](src/scout_sim/README.md#换机设置)。

```bash
# 以下命令各自启动一个任务
ros2 launch scout_bringup scout.launch.py
ros2 launch scout_bringup scout.launch.py mode:=replay recording:=october
ros2 launch scout_bringup scout.launch.py mode:=navigation scene:=indoor goal:=3.2,0,0
ros2 launch scout_bringup scout.launch.py mode:=exploration scene:=tunnel policy:=pair
ros2 launch scout_bringup scout.launch.py mode:=garage grade:=turn
```

默认回放使用本机域 85。定高仿真在域 77，坡面仿真在域 79。Garage 需先运行 `experiments/garage/build.sh`，其内部任务参数在统一入口名为 `garage_mode`，默认 `navigation`。其他参数及专用入口的示例见下表。

**每次只选一条。** 在启动终端按 Ctrl+C，等整组退出再换场景。只关 RViz 时仿真可能继续运行。

| 先看什么 | 主工作区命令 | 已经验证到哪一步 |
|---|---|---|
| [十月实录与换点](#十月实录的在线重算与换点) | `ros2 launch scout_bringup replay.launch.py recording:=october` | 旧独立安装已实跑 GPU 和 RViz。默认停在第 22 帧，支持换点，无控制。当前主安装已核对启动入口。 |
| [隧道长程导航](#仿真导航与探索) | `ros2 launch scout_bringup navigation.launch.py scene:=tunnel goal:=-7.68,2.88,-0.7853981633974483` | [主安装历史版本带图直达](#隧道主安装带图实跑)，终姿后三次静止回读。另有[六种方法的闭环对照](evidence/visual/tunnel193_six/guide.html)。 |
| [室内自主探索](#两场连续探索与单场策略比较) | `ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair` | 可在 RViz 看首站、后继候选、实测面积和轨迹。下列 39 秒对照用专用安装，主命令没有计时截止。 |
| [室内 30 秒返航对照](tools/SCOUT_DEMO.md#室内-30-秒返航对照) | `ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair_path_ticks return_after_s:=30 return_profile:=detour` | 定时返航默认采用 `progress`。此命令只在返航阶段启用 `detour`。不设 `return_after_s` 时关闭计时。 |
| [Garage 坡面转向](#坡上转向与横坡) | `ros2 launch scout_bringup garage.launch.py grade:=turn` | 主安装历史版本已在 RViz 显示第 95 帧终姿。需先构建 Garage 插件。 |

### 两项研究目前有哪些证据

- **已扫未驶区域能否提前用于规划。** [主安装隧道全图](evidence/visual/tunnel_main_01.png)中，5 个全局姿态连接成 99 个局部姿态。第 131 帧路线包含 2,182 个已测未驶格，随后实姿离散回读扫及 2,169 格，计入转动过程后扫及 2,175 格。代价也很明确，[四组比较](evidence/navigation/long_pair01/README.md)里完整格搜索的路径最短、总查询最少，路网维护耗费大。[十月实录](evidence/visual/oct86_replay.png)还记录了支撑丢失后清空路径的反例。
- **探索能否更早获得覆盖。** [室内四组单次试验](evidence/exploration/tare_v31b_results/FOUR.md)中，Scout 自主组 39 秒末实测面积最大，为 114.3088 m²，面积时间积分最高的是同格续用组。另三组用原版 TARE 每五扫生成路点，均由 Scout 导航执行。首次控制分歧前已有原生路径差异，不能将全程差值单独归因于调度。[较早对照缺帧](#indoor-391-帧探索对照)，[旧隧道试验中断](#tunnel-120-秒探索中断)，两次都未给出正式组间差值。

### 两份实录的同预算规划比较

从十月和第二份实录依次读入 358 和 667 帧实姿与 HT。按历史自动选点结果，在其中 270 帧用同一个目标考查三法。每种方法每帧最多发起 16,384 次动作层请求，维护、查询、缓存命中与整路核验均扣额度。二维建图、视线简化和部分连续几何另计，三者的总计算量不同。见[对照方法](evidence/garage/real_planar_targets_01/METHOD.md)与[逐帧原表](evidence/garage/real_planar_targets_01/tables_01/pages.csv)。

| 规划方法 | 核准整路的帧数 / 270 | 至少核准过一次的目标数 / 31 | 270 帧维护与查询 CPU 秒 |
|---|---:|---:|---:|
| 二维均值 A*，简化后沿线检查方向 | 65 | 20 | 101.666 |
| 稀疏有向枢纽路网，逐帧全量维护 | 114 | 28 | 121.248 |
| 完整 XYθ 格 A* | 166 | 31 | 94.137 |

[完整格在这批目标上找到的整路最多。](evidence/garage/real_planar_targets_01/RESULTS.md)其中 48 帧仅完整格通过，另有 1 帧仅稀疏路网通过。二维法未通过而其他方法有解的 102 帧中，63 帧的锁定路线没有足够车身支撑，39 帧有支撑和齐全读数，却因方向分值过低而失败。原目标来自稀疏算法的成功筛选，存在选择偏倚。相邻帧相关，车辆始终沿记录轨迹运动，表中次数不能换算为驾驶到达率。第二包第 584 帧后曾中断，[恢复段](evidence/garage/real_planar_targets_01/RESUME.md)只补做无目标维护。

[同额复核](evidence/navigation/real_ports01/README.md)将可复用的朝向检查按原逻辑次数扣费。稀疏路网仍核准 114 帧，原 38 次有目标时维护超额均未消失。全部 1,025 帧维护与查询的 CPU 总时间由 388.025 降至 361.013 秒，其中 324 帧变慢。仅看 249 个维护中断帧，总时间反增至 146.486 秒，原值 138.366 秒。测试采用独立计费安装，未启用低分增量或扫体差集，计时来自不同轮次。普通主安装命令没有这项计费上限。

### 导航与探索研究进展索引

| 任务 | 记录与结论边界 |
|---|---|
| [八方向几何盲核图](evidence/visual/blind_direction.png) · [逐行核验](tools/inspect_scout/README.md) | 在 Indoor 和 Tunnel 的 29,224 个假设正驶动作中，154 个从起姿无干涉变为底盘或轮胎相交。支撑检查已排除全部 154 个，无法估算方向层的额外拦截率。 |
| [Indoor 39 s 四组回执](evidence/exploration/tare_v31b_results/FOUR.md) | 每组一次，391 组同戳观测、390 次执行。Scout 积分 2,664.11112 m²·s，同格续用组 2,667.99496 m²·s。三组 TARE 的两个地形进程均在终帧锁止后异常退出，已全部回收。[Scout 的六个已测未驶中间站](evidence/visual/indoor391_hubs.png)均有后续实姿回读。 |
| [Tunnel 120 s 四组](evidence/exploration/relay_child_results/FOUR.md) · [实走对照图](evidence/visual/relay120_four.png) | 基线与三种中继各有 1,201 组观测、1,200 个间隔。四组实测面积积分均为 11,277.70224 m²·s，末值均为 104.1152 m²，最后 89.4 s 无增长。中继从 v475 改变控制，各多倒行 0.68 m，未增加覆盖。第三组锁释放时刻无法还原，见[宿主说明](evidence/exploration/relay_child_results/HOST_TIMING.md)。 |
| [Tunnel 旧试验截尾](evidence/exploration/tunnel120_v31a/interrupted.md) | v580 截止，57.9 s。v475–579 拒绝 105 次。[可见性分析](evidence/visual/tunnel475_visibility.png)只解释旧图 v475 的收益预测。无 120 s 积分，与新基线分开保存。 |
| [Tunnel 最长可停段恢复](evidence/exploration/longest_results_01/RESULTS.md) · [边界图](evidence/visual/tunnel_longest/boundary.png) · [轨迹和覆盖](evidence/visual/tunnel_longest/outcome.png) · [离线工具](tools/inspect_scout/closed_runs/LONGEST.md) | 独立闭环与历史保持组各一轮。多倒行 6.72 米，只多测到 2 格（0.0032 平方米），120 秒积分多 0.17856 平方米·秒，整场墙钟多 396.444 秒。第 685 版再次停发，尚未解决长期停滞。 |
| [定时返航](evidence/visual/index.html#return) · [初始路径筛查](evidence/replay/return_review/SCREEN.md) | [20 秒触发](evidence/replay/return20_02/README.md)时室内和隧道均返回初姿并停稳，实走 6.76 m 和 4.07 m。隧道首次中断另存。[30 秒触发](evidence/replay/return30_01/README.md)时隧道实走 8.16 m 并停稳，室内从 v380 开始拒发，最终距家 8.67 m。四次起初都有完整计划。 |

## 在本机直接看 Scout 下坡

本机已构建 ROS 2 工作空间和 Garage 插件。在 Jetson AGX Orin 上打开新终端，执行以下四行。新工作空间先按下文编译五包，再执行一次 `bash experiments/garage/build.sh`。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch scout_bringup garage.launch.py
```

Garage 入口自动切换至本机域 79，显示坡面、实测高程、朝 +y 的 HT 评分和原车网格。目标为 `(0, 3.6, π/2)`。紫色轨迹来自每帧三维实测里程计，所有标有 **XY** 的计划和路网画在当前车底高度附近，只用于观察平面规划。高程与 HT 默认叠加，单独看评分时可关闭 **Elevation (m)**。想从上方看时，在 **Views** 面板选择 **Garage overhead**，返回斜视选择 **Slope profile**。建议保持启动时的 RViz 打开到终点。

终态左上角显示 **Goal pose confirmed**，仿真停止推步并维持画面，Ctrl+C 退出整组。无界面运行可加 `rviz:=false`，默认自动退出。入口打印新的 `Garage evidence` 目录，在每次运行后可执行 `bash experiments/garage/verify.sh <该目录>` 复核轨迹。启动脚本只读已构建插件，控制、传感与导航均由同一套 Garage 适配器启动。

[实测下坡中](evidence/garage/main_entry_20261219_011246/rviz_slope.png) · [实测到达](evidence/garage/main_entry_20261219_011246/rviz_arrival.png) · [独立轨迹与同戳核验](evidence/garage/main_entry_20261219_011246/result.json) · [三次坡面试验复核图](evidence/visual/garage_compare.png)

同一坡段还可选 10 m 下坡或上坡。以下命令每次只运行一条，退出后再换方向。去掉 `prefix_profile:=probe` 使用默认 `progress`。这两个预设各自带起点、终点和 320 帧上限。省略 `grade` 仍为原 3.6 m 演示。

```bash
ros2 launch scout_bringup garage.launch.py grade:=down prefix_profile:=probe
ros2 launch scout_bringup garage.launch.py grade:=up prefix_profile:=probe
```

**主安装已在 RViz 中完成 10 m 下坡。** [第 145 帧](evidence/garage/main_down_01/run/rviz_near_145.png)选取 0.96 m 的实测枢纽段，[第 169 帧](evidence/garage/main_down_01/run/rviz_near_169.png)核准余下 3.28 m，[第 251 帧](evidence/garage/main_down_01/run/rviz_stopped.png)确认终姿。沿地面走 10.0308 m，下降 0.7856 m。[251 组同戳数据、三维扫体和 2,259 束抽样通过](evidence/garage/main_down_01/run/result.json)。末次仿真实体回读 25.1 s，启动至退出共 252.48 s 墙钟时间。末次执行状态为 `tracking`，未另发 `reached`。终止依据是同戳规划确认与实姿。

本次停稳截图后向启动器发送 Ctrl+C 对应的 SIGINT，七个子进程已全部回收。**RViz 和 gzserver 未正常退出**，启动器升级信号后分别返回 −15 和 −9。另五个正常退出。详见[版本、耗时、图号与结束记录](evidence/replay/pivot_main/main_down_01.md)。当前 Garage 入口将 SIGINT 后的宽限从 5 秒调至 20 秒，之后到 SIGKILL 仍留 5 秒。[进程测试](evidence/replay/grade_turn/README.md)仅验证了参数和信号传递。[较早的独立冻结试验](evidence/garage/ingress_protocol_01/report.json)上、下坡都达到了 10 m，未含主安装的同点转向改动。

**10 m 上坡实跑。** 主安装 `e02d034` 在[第 145 帧](evidence/garage/main_up_01/run/rviz_near_145.png)核准实测枢纽段 0.96 m，在[第 169 帧](evidence/garage/main_up_01/run/rviz_near_169.png)核准余下 3.28 m，经 250 次前进在[第 251 帧](evidence/garage/main_up_01/run/rviz_stopped.png)确认终姿。沿坡走 10.0308 m，上升 0.7856 m。[251 组同戳核对、三维扫体和 2,259 束抽样均通过](evidence/garage/main_up_01/run/result.json)。仿真 25.1 s，启动至退出墙钟 270.05 s。

[修后下坡第 169 帧斜视](evidence/replay/mission_display_slope_02/v169.png) · [同帧俯视](evidence/replay/mission_display_overhead_01/v169.png)。两张图是 **RViz 归档回放**。实测已走 6.72 m，白线为当时核准的 3.28 m 水平规划，尚未执行。原始 HT、里程、规划状态和完整局部路径来自该帧记录。轨迹来自此前的三维里程计。未保存完整的全局路点和路网，已隐藏这些图层。

### 坡上转向与横坡

结束上一场后，可用下列命令从 10 m 下坡的起点出发。只指定一个局部目标 `(3.2, 2.4, 0)`，车头最终朝 +x，不给中间路点。该预设自动使用 `probe`、320 帧上限和终姿方向的 **s0**。相机对准场景中部，默认斜视。

```bash
ros2 launch scout_bringup garage.launch.py grade:=turn
```

**转向实跑。** 主安装 `e02d034` 的[实测枢纽段](evidence/garage/main_turn_01/run/rviz_near_32.png)之后是[第二次右转计划](evidence/garage/main_turn_01/run/rviz_near_56.png)和[横坡末段](evidence/garage/main_turn_01/run/rviz_near_87.png)，[第 95 帧确认终姿](evidence/garage/main_turn_01/run/rviz_stopped.png)。14 个原地转向间隔合计右转 90°，80 个前进间隔沿地面走 4.1135 m，下降 0.1885 m，末姿横滚 −4.492°。[同戳核对、三维扫体与 855 束抽样均通过](evidence/garage/main_turn_01/run/result.json)。仿真 9.5 s，启动至退出墙钟 94.00 s。

转向与上坡都使用原始 GPU 感知。两组的七个子进程和独立旁录均正常退出，发出 SIGINT 后启动器分别用 1.82、1.87 s 退出，均短于原 5 s 宽限，未验证长等待故障已消失。两组分别有 5 帧、7 帧跨话题回调反序，不报告端到端时延。见[实跑图号、逐门核对及版本](evidence/replay/grade_turn/README.md)。运动学到达不能保证横坡停车，独立[轮地接触参照](experiments/garage/ode_reference/HOLD.md)中历史参数下零轮速目标仍在 6 s 内下滑 0.855 m，接触参数未经实车标定。

[较早的转向轨迹图](evidence/visual/garage_turn.png)来自[独立冻结版本](evidence/garage/turn_protocol_01/independent/HANDOFF.md)。车辆分三次原地右转共 90°，经两段斜下坡和 0.32 m 横坡，在第 95 帧到达。三维路程 4.1135 m，下降 0.1885 m，末姿横滚 −4.492°。该轮主监视器漏收第 37 帧 HT，[计时脚本失败](evidence/garage/turn_protocol_01/console.log)，常规核验未通过。[五话题独立记录](evidence/garage/turn_protocol_01/independent/cdr_verification.json)保存了全部 95 张 HT 和对应路径，可独立核验运动与到达。未回填主监视器或估算端到端时延。早期[进程检查脚本](evidence/garage/turn_protocol_01/independent/PROCESS_VERSION.md)未留存，不能完整复现当时的 PID 和锁检查。现有源码重算的[八份运动、传感和计划报告](evidence/replay/grade_turn/README.md)与原档逐字节一致。

## 在本机打开真实回放

先结束上一场仿真。回放只读取实测记录，适合在 RViz 中检查八方向地图、换点和逐帧规划。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch scout_bringup replay.launch.py
```

**先等终端显示 `v48 ... verified`**。默认从实测运动袋 `rosbag2_2026_09_01-16_40_20` 逐帧重算前 48 张可配准点云，固定演示目标为 `(0.08, 4.36, π/2)`。该目标依据本段数据选择，便于复现。前期车底与目标附近证据不够时会看到空路径。默认停留在末帧，便于反复选点。首次 CUDA 编译可能需要一分钟。Ctrl+C 结束。

1. 在 RViz 的 **HT headings** 展开八方向。取消 s0 后勾选 s2 可切至北向。每次选一个方向，红色表示低分，绿色表示高分。取消整组后勾选 **Elevation (m)** 查看高程。空洞或无评分处不代表可通行。
2. 青色枢纽来自已扫未驶区域，深蓝色表示已驶。灰蓝连线是候选，金色箭头是核验边，玫红箭头是撤销边。紫线来自实测车辆轨迹，橙线连接全局路点，白线是带姿态的规划路径。可在 **Directed roadmap** 中单独开关各类标记。
3. 左上角 **Measured area** 显示累计实测面积、增量与未驶面积，并列出目标直距、路径长度、第一项计划动作或拒绝原因。橙色金环 **Next waypoint** 标出全局折线首个有平移的路段终点，小折角表示该段方向。金环不代表新核验了一条边。无路径或只剩原地转向时会清空。打开 **Scanned, undriven** 叠加已扫未驶栅格。该层排除先验、硬障碍、当前证据不足的格和实际车辆经过的扫体。没有可信总面积时只报 m²。
4. 点击 **2D Goal Pose**，在地图上按住左键拖出车头方向，释放后重新规划。第 48 帧可尝试 `(0.52, 4.2)` 并朝上。拒绝时旧路径清空。回放不控制车辆，后续位姿仍由 bag 提供。
5. 默认俯视图跟随 `base_footprint`，固定坐标系为 `map`。长程轨迹可能移出屏幕。用滚轮缩小，或从 **Panels → Add New Panel → Views** 打开视图面板，双击 **Mission overview** 查看以起点为中心的总图。双击 **Follow Scout** 恢复跟随。已在主安装上用 RViz 本身的视图管理器[实测切换](evidence/replay/rviz_presets.log)。

[实测 RViz](evidence/replay/rviz_aligned48.png) · [48 帧核验结果](evidence/replay/summary_aligned48.json) · [换点后画面](evidence/replay/rviz_goal_changed.png) · [换点记录](evidence/replay/summary_sync48.json) · [动态路线画面](evidence/replay/rviz_aligned55.png)

**新版界面的归档复查**　[第 35 帧选择路点](evidence/replay/mission_display_01/v35.png) → [第 36 帧撤边并清空](evidence/replay/mission_display_01/v36.png) → [第 37 帧重连](evidence/replay/mission_display_01/v37.png) → [第 55 帧改线](evidence/replay/mission_display_01/v55.png)。这四张 RViz 截图来自原包点云、归档 GPU 地图与同戳导航回执。路线按原顺序重算并核对。图中原始点云保留了在线 GPU 预处理会去掉的车体回波。没有重新推理或控制车辆。[复查程序](tools/check_mission_display.py)加 `--check-only` 可离线检查，用 `--indoor` 切换到下文狭口记录。

### 十月实录的在线重算与换点

**[两次原生点拖](evidence/visual/goal09/index.html)**。主安装第 09 次在第 41 帧同图接管并签发新路，自动计划 19 姿、1.10335 米，换点后 17 姿、0.67911 米。新目标为 (−0.57813, −5.57411) 米。两次目标不同，不能用计划长度比较性能。保留[逐点复核](evidence/replay/private_release_09/review_01/README.md)与[返航归档实屏](evidence/visual/rviz_03/index.html)。规划使用已存的 41 组 HT 和里程，未重跑感知，车辆未执行。

**12 月 23 日，RViz 原生点拖。** [第 41 帧初算](/mnt/data/scout_research_20261219/review02_private_goal_08/before.png)有 19 个姿态、1.10335 米的自动计划。[点拖后](/mnt/data/scout_research_20261219/review02_private_goal_08/after.png)目标移到 (−0.63967, −5.60488) 米，自动锁定解除，仍在原图重算。终姿连接未通过，旧白线清空。紫线始终是录制轨迹，车辆没有执行。此次[原生交互核验](evidence/replay/private_release_08/review_01/README.md)使用旧独立安装和已存的 41 组 HT 与里程，未重跑感知。此前[一次等待超时](evidence/replay/private_release_07/timeout_01/README.md)未产生输入。下文另列原始点云在线回放和早期话题换点。

`recording:=october` 读取 10 月 28 日的 Helios 点云、同包静态变换、URDF 和 ENU 定位。按点云头戳插值，未逐点去畸变。默认用 `goal:=auto` 锁定首次核准的目标。依据既有记录选择第 22 帧停留，便于观察和换点。换点只改变规划，位姿始终来自实录。运行速度受 GPU 和逐帧导航回执限制。

```bash
ros2 launch scout_bringup replay.launch.py recording:=october
# 或逐帧看撤边，首次停在第 20 帧
ros2 launch scout_bringup replay.launch.py recording:=october step:=true step_from:=20 max_frames:=23
# 在另一已加载工作空间的终端执行一次前进一步，共三次到第 23 帧
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 ros2 service call /scout/next_frame std_srvs/srv/Trigger '{}'
```

在默认停帧用 **2D Goal Pose** 选点，也可传 `max_frames:=0` 重算全包。省略 `recording` 仍走九月的 48 帧演示。十月只接受已核对元数据及数据库散列的原包。可用 `bag:=...` 指向保留原目录名的副本。

[独立安装](/mnt/data/scout_research_20261219/october_install_01/)的两轮实跑都启用 RViz 和日志旁录。逐帧轮有 [23 次同戳回执](/mnt/data/scout_research_20261219/october_view_step_01/summary.json)，[逐帧比对](/mnt/data/scout_research_20261219/october_view_step_01/compare.json)中，HT 与里程输入指纹、局部和全局路径以及选定状态字段与全包记录一致。[第 20 帧](/mnt/data/scout_research_20261219/october_view_step_01/v20.png) → [第 21 帧](/mnt/data/scout_research_20261219/october_view_step_01/v21.png) → [第 22 帧](/mnt/data/scout_research_20261219/october_view_step_01/v22.png) → [第 23 帧](/mnt/data/scout_research_20261219/october_view_step_01/v23.png)，白线从 47、31、34 个姿态变为空，玫红箭头标记被撤销的边。

默认轮的[首条末帧路径](/mnt/data/scout_research_20261219/october_view_default_01/v22.png)长 1.10178 m。经 RViz 使用的 `/goal_pose` 话题给出 (0.52, −2.88, 0)，[同戳换点后](/mnt/data/scout_research_20261219/october_view_default_01/v22_manual.png)核准 22 个姿态、0.66178 m。[旁录](/mnt/data/scout_research_20261219/october_view_default_01/summary.json)使用话题发布，未测试鼠标点击。两个启动器和各四个节点退出码均为 0。[主安装核对](evidence/replay/october_review/main_02/main.json)覆盖 44 个模块、7 份入口及显示资源、3 个仿真脚本、建图配置与四个入口参数。[独立安装 314 项回归](evidence/replay/october_review/regression_01.log)与[主安装 12 项启动测试](evidence/replay/october_review/main_02/recording_test.log)均通过。

### 十月实录的归档回看

[10 月 28 日实录的同窗路线与撤边](evidence/visual/oct86_replay.png)来自[独立 GPU 回放](/mnt/data/scout_research_20261219/oct86.dnbiagm2/sealed.json)。全包 358 次同戳回执、2,148 条原始消息。第 20 帧锁定目标 (0.96, −2.88, −0.46365 rad)，仅第 20–22 帧核准路径，第 23 帧两条路径清空并撤销一条边。[旧路径复查](evidence/perception/october_resume.bPRqj6uf/oct86_authorization.json)显示，当帧质量检查否决了车体扫过范围内的一个格子 (27, −73)，该格没有硬障标记。旧路径的 36 次方向检查均通过。固定录制轨迹不能证明规划路线已执行。

在本机已加载工作空间的终端中，第一行核对档案。第二行打开第 22 帧，关闭 RViz 退出。去掉 `--frame 22` 可顺播第 20–23 帧。另可指定 `--frame 26` 查看该格重新获得测量、路径仍为空的时刻。

```bash
python3 -B tools/check_mission_display.py --october --check-only
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp python3 -B tools/check_mission_display.py --october --frame 22
```

[档案和退回显示的四项检查](evidence/replay/october_review/offline01.log)已通过。已实开 RViz 并核对[第 20 帧](evidence/replay/mission_display_october_01/v20.png)、[第 21 帧](evidence/replay/mission_display_october_01/v21.png)、[第 22 帧](evidence/replay/mission_display_october_01/v22.png)和[第 23 帧](evidence/replay/mission_display_october_01/v23.png)，[查看器和 RViz 均正常退出](evidence/replay/october_review/october_01/release.json)。点云取自原始包，以同包标定和扫描头戳插值，不作逐点去畸变，可能保留在线预处理会去掉的车体回波。白线为核准局部路径，橙线来自全局路点，紫线为实际录制轨迹。青框或粉框是用于复查的单格标记。没有原始完整路网标记，已隐藏该图层。归档入口不接受换点，不控制车辆，不重算模型或路径。

## 安装与重建

当前采用本机已有 Ubuntu 22.04 ARM64、Python 3.10、ROS 2 Humble、CycloneDDS、colcon、rviz2、grid_map_msgs、grid_map_rviz_plugin、rviz_2d_overlay_msgs 和 rviz_2d_overlay_plugins。GPU 进程单独载入本机 CUDA、CuPy、PyTorch 和原始模型。上游仓库没有附带模型、bag、离线仿真依赖与场景。原始目录与 GPU 依赖详见 [感知](src/scout_perception/README.md) 和 [仿真](src/scout_sim/README.md)。感知优化档位与实测边界见 [性能说明](src/scout_perception/PERFORMANCE.md)。其他设备尚未验证。无 CPU 感知分支。

在未加载旧 overlay 的新 shell 中执行。将 ccache 限定在工作区，可避开受限终端无法写入系统临时目录的问题。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
export CCACHE_DIR="$PWD/build/ccache" CCACHE_TEMPDIR="$PWD/build/ccache/tmp"
mkdir -p "$CCACHE_TEMPDIR"
colcon build --base-paths src --symlink-install --parallel-workers 3
source install/setup.bash
```

提交 `a18a827` 已从 Git 归档完成[五包独立构建](evidence/replay/clean_a18a827/build.log)。与归档逐字节比对了 [40 个运行时模块与 7 份入口和显示文件](evidence/replay/clean_modules_a18a827.json)，四个启动入口的参数清单与当时的主安装一致。[156 项回归全部通过](evidence/replay/clean_a18a827/pytest.log)。测试用本机已存观测和另行构建的 Garage 插件，未启动新的 GPU 试验。要复核该版，在新终端中先加载 Humble，再执行 `source /mnt/data/scout_research_20261219/recovery/a18a827/install/local_setup.bash`。主安装测试请另开终端，按上文加载后在工作空间执行 `ROS_LOG_DIR="$PWD/log/tests" python3 -B -m pytest -q -rs`。

另有 `2eb7e56` 的[五包构建](build/clean_2eb7e56/build.log)和[205 项回归](build/clean_2eb7e56/pytest.log)。[41 个模块、7 份启动和显示资源、3 个仿真脚本](build/clean_2eb7e56/clean_modules.json)及四个入口已比对。该版与上述上坡、转向实跑版本的运行文件一致，早于下述两个导航开关。在新终端加载 Humble 后执行 `source build/clean_2eb7e56/install/local_setup.bash` 可载入该独立构建。主安装构建仅搜索 `src`，避免同时发现证据目录内的冻结包。

只编译回放链可加 `--packages-up-to scout_bringup`。ARM64 的启动文件仅为 RViz 预载已有 GridMap 和 2D overlay 插件，避免退出时插件先于 rclcpp 析构而崩溃。图形界面不可用时传 `rviz:=false`。

## 回放、单步和记录

以下命令每次选择一条，默认均启用同戳导航回执。传 `bag:=目录`、`weights:=文件` 可更换对应资产。是否实时取决于最慢的处理阶段，`rate:=1.0` 是播放上限。仅调试吞吐量时可设 `sync_nav:=false`，此时导航可能跳帧。

```bash
# 先验证到达代价，再锁定找到的第一个已扫未驶目标
ros2 launch scout_bringup replay.launch.py goal:=auto max_frames:=55
# 在相同的自动目标时序上启用可选的细格搜索修复
ros2 launch scout_bringup replay.launch.py goal:=auto max_frames:=55 search_profile:=repair
# 交互选点，回放完整包
ros2 launch scout_bringup replay.launch.py goal:=manual max_frames:=0
# 首帧自动处理，后续逐次释放
ros2 launch scout_bringup replay.launch.py step:=true
# 在另一已加载工作空间的终端中推进一次
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 ros2 service call /scout/next_frame std_srvs/srv/Trigger '{}'
```

无界面复验时使用新的输出文件名。逐帧核验时间戳、八向有效格数、路径起点与长度、空路径、先验和回执。审核结果是运行一致性证据，不能证明车辆已经安全通过。

```bash
run="$PWD/evidence/replay/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$(dirname "$run")"
ros2 launch scout_bringup replay.launch.py rviz:=false hold:=false record:="$run.jsonl" >"$run.log" 2>&1
python3 tools/check_replay.py "$run.jsonl" "$run.log"
# 对本机已有的 55 帧自动选点记录逐戳比对
python3 -B tools/compare_repair.py evidence/replay/aligned55 evidence/replay/repair55_dds
```

另一终端可向已停止读包、继续等待目标的回放进程发指令。先用 `ros2 launch scout_bringup replay.launch.py goal:=manual` 启动，等第 48 帧显示 `waiting_goal`。以下命令与 RViz 使用同一入口，见 [手动选点复验](evidence/replay/summary_manual48.json)。

```bash
source /opt/ros/humble/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 ros2 topic pub --once -w 1 /goal_pose geometry_msgs/msg/PoseStamped '{header: {frame_id: map}, pose: {position: {x: 0.52, y: 4.2}, orientation: {z: 0.7071067812, w: 0.7071067812}}}'
```

规划器在 `/scout/goal` 显示目标。格点和离散航向仅用于搜索。末端要从离散姿态连续连接到给定目标，检查平移、转向和扫体。若返回 `unsafe_egress`，不会把离散近似当作成功。仿真可用经过核验的中间目标获得新观测，`verified_prefix` 仅表示能够执行前一段。是否抵达最终位姿还要看实际里程计与 `at_final_goal`。

## 仿真导航与探索

### 隧道主安装带图实跑

加载本机主工作空间后，只给出最终目标。观察面板中的“仅实测枢纽段”转为完整规划，直到“终姿已确认”。到达后会继续显示并等待新目标，按 Ctrl+C 停止整组。

```bash
ros2 launch scout_bringup navigation.launch.py scene:=tunnel goal:=-7.68,2.88,-0.7853981633974483
```

[本轮完整轨迹与已扫未驶图](evidence/visual/tunnel_main_01.png) · [逐格与动作复核](evidence/visual/tunnel_main_01.json) · [复核脚本](tools/inspect_scout/tunnel_main_run.py)

第 131 帧的[全局路径原文](/mnt/data/scout_research_20261219/tunnel_main_01/wire/0131_global_path.cdr)中，5 个姿态对应[局部路径原文](/mnt/data/scout_research_20261219/tunnel_main_01/wire/0131_path.cdr)的第 1、25、49、73、99 个姿态。四段都由运动基元连接。核准时固定了 2,182 个已测未驶格，再用后续实体回读检查。其中 2,169 格由离散姿态覆盖，另 6 格在连续转动中扫及。其余 7 格没有实驶覆盖证据。它说明车确实驶入了规划时提前测到的区域。此前[四组独立对照](evidence/navigation/long_pair01/README.md)均到达同一目标，路网基线总查询更多，未证明路网能独占通路或缩短整体搜索。

主安装 `32d4079` 用以上[原命令](/mnt/data/scout_research_20261219/tunnel_main_01/command.json)带 RViz 跑通。以下四张现场图来自同一窗口。截图按左上角规划面板编号，底部 ROS 时钟各已前进 0.1 秒。各图层独立刷新，逐帧结论取自带时间戳的原消息。

| 现场图 | 对应的状态和实姿 |
|---|---|
| [第 111 帧，全车离开先验区](/mnt/data/scout_research_20261219/tunnel_main_01/outside_trigger_v111_panel_v111.png) | 0.93 × 0.70 m 实体外接矩形首次完全离开起点半径 3 m。此时只核准了 0.74 m 观察段。 |
| [第 131 帧，首次连通末段](/mnt/data/scout_research_20261219/tunnel_main_01/full_route_trigger_v131_panel_v131.png) | 路线长 4.23765 m，99 个姿态，148 次方向检查。2,693 个扫体格均有实测支撑，其中 2,182 个在当帧的已测未驶栅格内，后续离散实姿扫及其中 2,169 个。 |
| [第 199 帧，接近目标](/mnt/data/scout_research_20261219/tunnel_main_01/approach_trigger_v199_panel_v199.png) | 离目标 1.48 m，重验剩余路线后计划倒车。 |
| [第 236 帧，终姿已确认](/mnt/data/scout_research_20261219/tunnel_main_01/confirmed_terminal_trigger_v236_panel_v236.png) | 第 234 帧首次确认 (−7.68, 2.88, −π/4)，第 235–237 次实体回读均静止。全程 9.113 m，其中倒车 8.993 m。 |

[逐帧核对](evidence/replay/tunnel_main/verified_01.json)覆盖 3,074 份[原始消息](/mnt/data/scout_research_20261219/tunnel_main_01/arrival.jsonl)，包括 237 对 HT 与里程、236 次规划及其[下一次实体回读](/mnt/data/scout_research_20261219/tunnel_main_01/sim/trajectory.jsonl)。末帧只收到新观测。旁录没有复制规划器的接收缓冲区。[事后几何复核](evidence/replay/tunnel_main/sweep_01.json)检查 839 个细分区间，未发现扫体冲突。本轮使用主安装的默认维护和搜索配置，未设置专用试验的 16,384 次请求上限，不能代替预算对照。仅验证定高运动学。

[启动器原文](/mnt/data/scout_research_20261219/tunnel_main_01/launch.log)记录六个子进程正常退出。首版摘要的进程名匹配漏掉了带点的 `execute_path.py-6`，已在逐帧核对中按 PID 重查，保留原摘要。[宿主复核](evidence/replay/tunnel_main/after_tunnel_main_01.json)中观察器、启动器和六个节点均已退出，端口和锁已释放。

### 其他场景和探索

每次启动一个场景。上层入口自动设置本机域 77，按观测回执推进，不需在 shell 预先改域。导航省略 `goal` 时在 RViz 选择目标。场景资产来自 CMU AEDE，采用定高运动学、逐束 CUDA 射线和 Gazebo 实体回读。详细限制与独立扫体复核见 [仿真说明](src/scout_sim/README.md)。

```bash
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=3.2,0.0,0.0
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=0.64,0.0,0.0
ros2 launch scout_bringup navigation.launch.py scene:=tunnel goal:=3.2,0.0,0.0
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair
ros2 launch scout_bringup exploration.launch.py scene:=tunnel policy:=pair
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=rate
```

**在启动终端按 Ctrl+C 停止整组进程**，等所有进程退出再启动下一场。只关闭 RViz 时后台仿真会继续。仿真要求 `use_sim_time:=true`，若设置过 `ROS_DISCOVERY_SERVER`，请换用不含该变量的终端。回放仅在其启动环境中移除该变量，默认本机域 85，拒绝进入仿真域 77 和 79。主仿真使用本机回环、独立 Gazebo 端口与私有命名空间，跟踪器检查路径与回执的发布者和时间戳。回放与仿真应串行使用 GPU。主命令不限仿真时长，39 秒试验的定时复现见[专用脚本](tools/frozen_39s/README.md)。

仿真默认 `variance_profile:=cmu`，采用原始 CMU 时间方差标定。显式传 `variance_profile:=t119` 可复核历史设置。真实 bag 仍只使用 T119。仅仿真采用固定初始位置半径 3 m 安全先验，先验不计实测覆盖。探索在规划进程内调用 [探索策略](src/scout_exploration/README.md)，按 360° 雷达建模，复用导航的方向地图、路网及动作核验。长期探索收益、复杂地形安全性与科研优越性尚待对照。

探索时展开 **Exploration targets**。橙点和箭头表示候选位置与到达朝向，绿框是首站。蓝色虚环表示经过核验的后继设想，淡紫虚环仅为估计，两者都未下发。灰蓝断线端帽表示首段搜索超限，粉色叉表示姿态被拒，浅灰尖角表示其他未核准结果。左上角的决策帧可能早于当前观测帧，沿途会重验剩余路径。右下角 **Coverage history** 按观测时间显示最近 60 秒内最多 601 个实测面积样本，按等时区间取末值，`┊` 表示空区间。

[探索第 62 帧](evidence/replay/mission_display_explore_01/v62.png) · [第 87 帧选点与面积曲线](evidence/replay/mission_display_explore_01/v87.png)。这两张 RViz 归档画面按截至当帧的观测重建，没有重放点云。第 87 帧，首站为 (2.36, 2.40) m，后继设想为 (2.88, 2.88) m，实测面积从 3.81 增至 35.66 m²。首次显示的[第 22 帧](evidence/replay/mission_display_explore_01/v22.png)曲线被窗口边缘裁切，保留原图。增加首次重绘后，[复验第 22 帧](evidence/replay/mission_display_explore_02/v22.png)完整显示了 0.1–2.2 s、3.81–27.99 m² 的曲线。

在有本机归档的工作空间可运行 `python3 -B tools/check_mission_display.py --exploration --check-only`。程序逐帧读取 [87 组原始 HT 与里程计消息](evidence/sim/pair87_capture/frozen87/observations.json)，按原反馈顺序重建计划，核对目标、动作、面积、路网统计和后继。连续位姿接入修正后，[13 帧的临时入图状态](evidence/replay/pivot_main/differences.json)变为同点转向。这些帧都在重验旧路径，已选计划未变。此检查不启动仿真、推理或 RViz。

## 实际验证与边界

- 连续平移方向查询修正后，已重跑 48 与 55 帧两种模式，均逐帧检查时间戳、路径终姿与未驶覆盖层。默认回放获得 48 次同戳回执。39 帧接入不安全、7 帧目标等姿态不受支持，最后两帧成功。第 48 帧有 40,530 个获准评分且方向值不同的格，12 个枢纽中 11 个未驶。用两段运动基元规划出 60 姿态、2.54703 m 的路线。末帧累计实测 94.544 m²，当前实测未驶 77.7008 m²。核验包含 81 个方向查询和 1,663 个扫体支撑格，全部有实测支持。早期联调使用同一 `/goal_pose` 话题改变终点后，同帧得到 41 姿态、1.71870 m 的路线。加入精确终姿连接后，同一命令在手动复验中为 42 姿态，平移长度相同。
- [55 帧锁定目标](evidence/replay/summary_aligned55.json) 也逐帧等待同戳回执。区别在于使用 `goal:=auto`，第 35 帧首次选出并锁定 (1.92, 1.92, 0.464)。当帧由基元与 Hybrid A* 连出 2.13906 m，第 36 帧撤销一条边并因搜索预算耗尽清空路径，第 37 帧从新实测位姿重新连出 1.72122 m。第 55 帧用三段基元与一段 Hybrid A* 连出 4.5972 m，107 个姿态。末帧累计实测 103.5808 m²，当前实测未驶 83.7424 m²。55 帧中有 4 帧核验通过，40 帧首段被拒，7 帧姿态不受支持，3 帧没有通过的枢纽，1 帧耗尽预算。完整重跑的[订阅记录](evidence/replay/aligned55.jsonl)与[运行日志](evidence/replay/aligned55.log)可用 `tools/check_replay.py --frames 55` 核验。首轮界面演示有 55 个感知回执，独立记录器漏存一帧。加深审计队列后重跑已记录完整。
- [可选修复的自动选点比对](evidence/replay/compare_repair55.json)用两次独立 ROS 回放核对 55 个同戳位姿、目标、HT 摘要和动作。第 35 帧锁定同一目标，第 36 帧均撤销一条边。默认 `search_profile:=baseline` 输出空路径，`repair` 用剩余额度新增 33 次细格展开，恢复 53 姿态、2.33939 m 的路径。75 个方向检查与 1,840 个扫体格均有实测支撑。第 37 帧又撤销两条修复边，重回相同路径。两轮仅第 36 帧的动作序列不同，见[逐帧示意](evidence/navigation/repair36_37.png)和[回放回执](evidence/replay/summary_repair55_dds.json)。只核对摘要，不能证明 GPU 张量逐位相同。车辆轨迹来自 bag，未执行修复动作。
- [48 帧 GPU 实测](evidence/replay/aligned48.log)中，Orin 并发运行时 GPU 流水线中位 318.75 ms，其中 HT 中位 115.13 ms，同步回放每帧处理至规划回执的中位耗时为 471.97 ms。该计时始于 [回放节点](src/scout_perception/scout_perception/node.py) 完成读包、位姿插值及节拍等待之后，止于同一进程收到并解析同戳导航状态。包含 GPU 处理、消息转换、发布、规划和返回等待，不含传感器采集、执行器、显示或回放前的读包等待。PyTorch 峰值分配 50.92 MiB，保留池最大 112 MiB，CuPy 内存池最大 262.72 MiB。各分配器的统计不能直接相加当作整机显存占用。现阶段不满足 10 Hz 实时运行。
- Indoor、Tunnel 的 0.64 m 短目标已见实测反馈到达，仍在先验范围。在 [Indoor 3.2 m 复验](evidence/sim/indoor_farwirecmu01/result.json) 中，显式选择 CMU 时间方差后到达先验半径以外，终姿 475 个车体格均有直接测量。[事后几何复核](evidence/sim/indoor_farwirecmu01/sweep.json)检查了 83 个实测位姿和 242 个细分区间，未标记扫体冲突。该结论仅限当前定高模型和这条轨迹，历史 T119 方差参数的同目标运行未成功。[Tunnel 3.2 m](evidence/sim/tunnel_farcmu01/sweep.json) 也记录到达并完成扫体复核。原始运行记录、失败与轨迹见 [仿真记录](evidence/sim/README.md)。[固定轨迹复核图表](tools/inspect_scout/README.md) 与 ROS 在线画面分开保留。
- [Indoor](evidence/sim/indoor_explore02/trajectory.jsonl) 与 [Tunnel](evidence/sim/tunnel_explore02/trajectory.jsonl) 探索在第 22、42 个仿真步分别到达 (0.8, 0) 与 (1.4, −0.2)。两场景前两段相同且都在先验范围。后续 [Indoor](evidence/sim/indoor_explorewire01/trajectory.jsonl) 与 [Tunnel](evidence/sim/tunnel_explorewirecmu01/trajectory.jsonl) 的独立记录均出现第三次到达，两个场景方差配置不同，不能直接归因于策略差异。这些短段验证了反馈与再次决策，尚无长期覆盖领先证据。
- 实验日志、原图、权重及原始数据只在本机保留，未随 Git 提交。只拷贝代码需要重新生成运行证据。

### 第二份实测记录与接收完整性

预先选定的 `16_38_58` 实测记录前 64 帧都返回 `unsafe_ingress`，未锁定自动目标。该段为固定轨迹，见[双实测接入图](evidence/visual/real_ingress.png)与[独立接入核查](evidence/perception/real_second.liPC4LnS/independent.json)。感知进程收到 64 次同戳导航回执，独立监听保存的 64 张 HT 地图全部可按接收时的 SHA-256 重建。主审计缺第 42 张，另 63 张摘要与独立记录一致。该次主审计完整性检查失败，原记录保留缺口。见[两套记录对账](evidence/perception/real_second.liPC4LnS/dual_audit.json)。

同步回放的 HT 发布历史已从 1 张加深到 8 张。仿真、非同步回放及其他输出保持原配置。使用原始 GridMap 的[隔离试验](tools/AUDIT_HISTORY.md)在深度 1 时复现了参考读者完整、另一读者单缺第 42 张的现象。深度 8 在该组共 72 个预期接收条目中没有缺失，独立发送进程的内存增幅比深度 1 多约 23.45 MiB。原场没有记录内核丢包或线程调度情况，不能据此判定唯一原因。

修后在域 86 独立重启了两轮真实 GPU 回放。[前 64 帧复验](evidence/perception/real_second.ornxDSXJ/completed.json)及[全包 667 帧](evidence/perception/real_second_full.vX2DyW3E/completed.json)都收齐了主记录、同戳规划回执和独立 HT 监听。两轮前 64 张 HT 消息的 SHA-256 均与原轮独立监听逐张一致。旧记录的缺口保留原状。

整包仅第 198 帧核准 2.16515 m、46 个姿态的路径。第 199 帧撤销一条边，连续两帧耗尽 Hybrid A* 预算。另有 639 帧接入被拒、25 帧目标姿态不受支持。整包累计实测 697.1248 m²，末帧实测未驶 405.0096 m²。GPU 流水线、HT 和处理至同戳导航回执的中位耗时分别为 188.301、71.351 和 662.365 ms。[全包统计](evidence/perception/real_second_full.vX2DyW3E/summary.json)与[逐帧接入核查](evidence/perception/real_second_full.vX2DyW3E/timeline.json)均基于固定实车轨迹，车辆从未执行上述规划。

[全程接入窗口](evidence/visual/real667_windows.png)中有 28 帧成功接入。[第 198、199 帧的同一片地面](evidence/visual/real667_compare.png)上，旧路径扫体的 2,061 格在两帧都有实测支撑。116 项方向检查都有评分，但次帧有 30 项低于门槛。该帧撤销一条边，新搜索耗尽预算。记录中未列出所有候选边的失败原因，无法把搜索失败完全归因于这 30 项。

再次独立录制时，原始 HT、里程、全局和局部路径、导航状态及动作共 6 路均保存了 667 帧。[核验报告](/mnt/data/scout_research_20261219/audit86.1Bg4co6u/verified.json)显示，HT 原始字节和核对的规划决策均与前轮一致。[第 198 帧原始 ROS 路径](evidence/replay/mission_display_second_01/v198.png)中，全局中间路点为 [`(−11.52, −7.68, 2.03444)`](evidence/replay/mission_display_second_01/v198.json)。[第 199 帧](evidence/replay/mission_display_second_01/v199.png)两条路径均清空。青点和粉点按两帧各自实测地图复核前一条路线，粉点为 30 项低分涉及的 28 个位置。这是只读 RViz 归档显示，未重新规划或运动。使用 `python3 -B tools/check_mission_display.py --second --check-only` 核对数据。

### Indoor 狭口的局部探入与回撤

在原始 Indoor 的墙与方块间选取净宽 1.0608 m、纵深 1 m 的开口。只给定一个终点，开口边界和网格只用于评价。已加载工作空间后可用下列命令观察同目标的绕行策略。省略 `prefix_profile` 使用默认 `progress`，显式指定 `detour` 允许短时远离目标以收集观测。

```bash
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=1.16,16.36,1.5707963267948966 prefix_profile:=detour
```

仿真面板的“计划首动作”来自当帧动作串。“上步实测”来自连续两帧的实测位姿差，间隔不符时等待连续位姿。只有前段核验通过时，同时显示前段终点和最终目标。[第 719 帧](evidence/replay/mission_display_indoor_01/v719.png)上步右转、计划左转。[第 946 帧](evidence/replay/mission_display_indoor_01/v946.png)静止，9 项观察段尝试耗尽搜索预算。这两张 RViz 截图仅重放归档的 HT、里程、目标与按原动作串核实的路径，没有实时运行仿真。归档未重发点云、完整路网和累计占用栅格，**Observed terrain** 因而显示未收到数据。

- [基线与首次绕行](evidence/visual/door_compare.png)的前 45 帧点云和 HT 摘要一致。[第 45 帧](evidence/visual/door_branch.png)基线停车，绕行方案选中可核验的倒车观察段。首次绕行原始记录仅能连续核验至第 469 帧，未推算后续缺口。
- [第二次绕行](evidence/visual/door_overlap.png)重现前 469 个动作和 470 次回读。整场有 943 次实体回读、942 组同戳 HT 与里程和 942 份导航回执。独立旁路在第 372 帧缺少点云摘要，最后一次静止回读没有对应地图和决策。934 次运动都核对了前一帧许可。车身在[第 711–730 帧](evidence/sim/indoor_door_detour02/finite_overlap.json)部分探入，第 725 帧最深 18.358 cm。[连续扫体](evidence/sim/indoor_door_detour02/continuous_overlap.json)的最大探入深度在 18.457 至 18.465 cm 之间。车心始终在开口外，未穿过。第 935–942 帧连续 8 次未获得路径，末姿距目标 2.860 m。见[逐项判定](evidence/sim/indoor_door_detour02/verdict.json)与[原始脚本恢复和复核](tools/door_recovery/README.md)。
- 将命令中的参数改为 `prefix_profile:=probe` 可运行[独立探测闭环](evidence/sim/indoor_door_probe01/comparison.json)。第 719 帧首先选出不同路径，提议倒车探入 0.649 m。该方案只执行了两次各 +0.12 rad 的转向。第 721 帧，[第 6 方向在世界格 (32, 354) 的读数](evidence/navigation/probe01_first_steps.json)从 0.50312、0.50282 降到 0.49961，低于 0.50。原路径余段与原回撤动作均未通过重验，规划器改选绕行，未记录显式撤边。
- 上述第二次绕行与探测在第 723 帧首次出现约 1.5 × 10⁻¹⁴ rad 的偏航数值差。第 724 帧，绕行组继续转向，探测组按改选的绕行路径倒车 0.06 m，HT 原始消息首次不同。探测组有 [947 次实体回读与 946 份导航回执](evidence/sim/indoor_door_probe01/verdict.json)，末次未配对为静止回读。车身最深[探入约 25.50 cm](evidence/sim/indoor_door_probe01/gate_review.json)，车心仍未进入，终姿和距目标的 2.860 m 误差与第二次绕行相同。
- `update_profile:=incremental` 可在回放、定高导航或探索时复用未变化的扫体支撑检查。默认 `full` 全量核验。[实测 64 帧](evidence/navigation/update_online_real64.jsonl)和[首次绕行 469 帧](evidence/navigation/update_online_detour469.jsonl)的离线双引擎逐版对比中，已核对的状态、路径等均一致。入图中位耗时分别从 115.87 降到 114.06 ms、从 202.10 降到 145.34 ms，只计入图、接入与路网维护，不含规划或 GPU。

#### 雷达换位后的停车

用 `prefix_profile:=sensor` 可选择[雷达换位观察](src/scout_navigation/README.md#可选的雷达中心观察分支)。限域 77 的 Indoor、Tunnel 定高导航，需显式指定数值目标。启动前逐项检查场景名和[射线表](evidence/replay/rays_f1d110d.json)。可将上例中的 `detour` 替换为 `sensor`。默认仍为 `progress`。

[独立闭环图](evidence/visual/door_sensor.png)来自冻结版 `f1d110d`。第 721 帧选择换位，实走 1.65889 m。第 775 帧车心首次进入开口，第 776 帧抵达观察点 `(1.24, 14.84, −π/2)`。此时[车心进入 4.257 cm，车身最深探入 50.757 cm](evidence/sim/indoor_door_sensor01/gate_review.json)。**没有穿过开口，离任务终点还有 1.5221 m，朝向差 π。** [783 组同戳观测和导航回执](evidence/sim/indoor_door_sensor01/verdict.json)中，775 次运动均有前一帧许可。最后一次静止的实体回读没有对应地图。

[与 probe 的逐帧核对](evidence/sim/indoor_door_sensor01/comparison.json)显示，第 721 帧首次选取不同路径，第 725 帧首次发出不同控制，第 726 帧实姿、点云、里程计和 HT 首次分流。两次试验用的源码和仿真二进制有变化，不能作单变量因果比较。预测新增的唯一未知格 `(45,418)` 在第 724 帧已实测，早于运动分流，无法归功于换位。继续倒车所需的 `(31,360,6)` 在第 721–783 帧始终无有效分数。[评分窗口复核](evidence/exploration/path_ticks_receipts/sensor_context.md)发现，51 × 51 窗中始终有 267 个位置距来源过远，超过 260 个的上限。

第 776–783 帧连续八次返回 `no_verified_prefix`，局部和全局路径都已清空。[离线逐帧复核](evidence/exploration/path_ticks_receipts/sensor_routes.md)表明原路回退能通过这八版地图的检查。车辆没有执行回退，尚无回退能通往终点的证据。用 `python3 -B tools/check_mission_display.py --sensor --check-only` 可只读检查上述试验的四个归档画面数据。

[换位计划](evidence/replay/mission_display_sensor_01/v721.png) → [刚进开口](evidence/replay/mission_display_sensor_01/v775.png) → [路径清空](evidence/replay/mission_display_sensor_01/v776.png) → [末次静止](evidence/replay/mission_display_sensor_01/v783.png)。蓝框由里程计姿态和车身尺寸生成，黄色虚线为离线评价边界。两者只在归档图上显示。局部路径来自原始消息，全局路径只有两个端点或为空，均已与摘要核对。

[运行计时](evidence/replay/pivot_main/timing_sensor.json)记录了 554.092 s 墙钟时间，末次地图与末次实体回读分别为 78.3 和 78.4 仿真秒。0.1 s 是仿真步长，实机处理未达到 10 Hz。导航进程内任务地图与路网更新的中位耗时为 228.58 ms，首百帧为 93.905 ms，尾百帧为 325.63 ms。该阶段含已驶与扫体检查，不含 GPU 高程建图。规划中位耗时为 26.46 ms。首尾地形、实测面积、路网和设备负载可能同时变化，无法把差异单独归因于地图规模。

#### 实测回退与改线

[实走轨迹](evidence/visual/door_recovery.png)与[狭口放大及终点证据](evidence/visual/door_recovery_gate.png)来自独立冻结的 [recovery01](evidence/sim/indoor_door_recovery01/README.md)。同一终点，原换位组第 776 帧停车，本组沿实际来路前进 0.88 m 回到先前位置，第 798 帧改选并实际执行绕行。第二次回退倒车 1.12 m，之后再次改线。**未穿越，最后仍距目标 2.3803 m。** 1,098 次实体回读，1,097 组导航与执行器回执。独立 HT 和里程原文缺第 351、553 帧，全程累计复核只到第 350 帧。后段按在档原文单列。

[终点证据核对](src/scout_perception/DOOR_EVIDENCE.md)显示，三份完整历史中原目标最后一个非零动作所需的前缘格 (29,421,s2) 始终无有效方向评分。回退组只核在档单帧。此必要条件限制精确终姿，不能单独解释途中所有失败。

**离线打开狭口记录。** 在已加载本工作空间的新终端内执行。第一条只查档案。第二条在专用本机域 85 打开第 798 帧，关闭 RViz 退出。去掉 `--frame 798` 顺播 776、798、805、900、1027、1055 和 1097 七个关键帧。请先结束其他回放。

```bash
python3 -B tools/check_mission_display.py --recovery --check-only
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp python3 -B tools/check_mission_display.py --recovery --frame 798
```

**七帧均已在本机 RViz 开窗复核。** [原路退离](evidence/replay/mission_display_recovery_02/v776.png) → [核准绕行](evidence/replay/mission_display_recovery_02/v798.png) → [离开旧线](evidence/replay/mission_display_recovery_02/v805.png) → [实走绕行段](evidence/replay/mission_display_recovery_02/v900.png) → [计划倒车](evidence/replay/mission_display_recovery_02/v1027.png) → [改选枢纽段](evidence/replay/mission_display_recovery_02/v1055.png) → [清空路径并静止](evidence/replay/mission_display_recovery_02/v1097.png)。

[七帧原始消息与面板](evidence/replay/optional_profiles/recovery_cards.json)已核对。白线是该帧核准的完整局部路径，紫线仅从第 754 帧起连接连续里程。蓝框和黄色虚线只用来评价车体与开口的位置。原全局路径缺少中间点原文，画面不补线。该回放不进行新推理、规划或控制。

首次复看时，[Garage 专用截图器拒绝了归档窗口](evidence/replay/retreat_review/recovery_01/run.log)，回放器退出 1。改用[限定同一父进程和窗口标题的截图器](tools/capture_archive.c)后，七张图均来自同一 RViz 窗口。[回放器和 RViz 均退出 0](evidence/replay/retreat_review/recovery_02/release.json)，[本机域和进程已释放](evidence/replay/retreat_review/recovery_02/host_release.json)。

主安装从 `9b45026` 起支持以下组合。**两项默认均为 `none`**，原默认观察策略仍为 `progress`。与旧回退试验同组选项可用第一条；第二条另外启用终点证据检查。以下命令分别运行，均要求加载工作空间，且本机域 77 与 GPU 空闲。

```bash
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=1.16,16.36,1.5707963267948966 prefix_profile:=sensor recovery_profile:=measured
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=1.16,16.36,1.5707963267948966 prefix_profile:=sensor recovery_profile:=measured terminal_profile:=evidence
```

回退只用于 `sensor`，按当前地图逐步复查历史路段。终点检查还可配 `detour`、`probe`。两者限 Indoor、Tunnel 定高导航和显式数值目标。仅在共同必要读点缺分等条件满足时跳过当次终点搜索，观察和回退仍须核准。见[使用条件](src/scout_navigation/README.md#实测轨迹回退与终点缺分诊断)。主安装已[构建](evidence/replay/optional_profiles/build_main_host.log)并通过[导航与入口 152 项测试](evidence/replay/optional_profiles/pytest_main.log)，旧回退实跑未包含第二项，不能作为新组合的闭环验证。

#### 固定标定下规划器的共同中断

[Indoor 的四种规划器](evidence/visual/t119_four.png)采用同一目标 (3.20, 0, 0)，每版最多 16,384 次动作核验请求，显式保留旧标定 `t119`。基线和修补均停在 2.12 m，完整格搜索到 2.20 m。直接 Hybrid A* 到 2.16 m，旁录缺第 13 帧，不能与完整组做全程原始输入对照。四组均未到达。[逐窗复核](src/scout_perception/T119_INTERRUPTS.md)显示，三组第一处中断均在第 54 帧，一个窗口后沿的实测源过期，前方读点仍有支撑但已无方向分。该结果只针对本次场景、标定和预算。

#### Tunnel 定点导航四组对照

[独立冻结组 Tunnel193](evidence/navigation/long_pair01/README.md)使用同一起点和目标 (−7.68, 2.88, −π/4)，四组均确认到达。[逐组终版](evidence/navigation/long_pair01/tunnel193_final.json)包含 978 份决策和 1,956 份匹配的原始观测。基线和修补的控制相同，均行驶 9.1129 m，未触发修补。直接 Hybrid A* 行驶 9.2643 m，完整格搜索行驶 8.9419 m。计入逐帧维护后，基线和修补各请求 1,012,417 次核验，直接 Hybrid A* 为 41,582 次，完整格搜索为 31,007 次。本目标上完整格搜索的行程最短、总请求最少。各组仅一次，不据此推断其他场景表现。

[四组轨迹与维护开销](evidence/visual/tunnel193_four.png)显示，路网两组各有 98.89% 的查询来自维护。[第 131 帧近景](evidence/visual/tunnel193_v131.png)中，原核准路径的 2,693 个扫体格含 2,182 个已测未驶格。后续离散回读覆盖其中 2,169 格，另有 6 格仅在原地右转过程中扫及，其余 7 格仅属于保守包络。该实例说明路径确实使用了提前测到的地形，不能据此推断其他规划器无法到达。

#### Indoor 定点导航中断

[Indoor276 首组](evidence/navigation/indoor276_pair01/README.md)在第 268 次实体回读后中断。[已执行的 267 个间隔](evidence/navigation/indoor276_pair01/prefix_check.json)共走 9.9427 m，末次回读仍在跟踪，距目标 1.8102 m。最后一对 HT、里程已接收，未产生下一项运动授权。外层监督器报告 ROS 上下文已关闭，最初触发原因不明。五个子进程[已独立核对退出](evidence/navigation/indoor276_pair01/final_release.json)。驱动没有封存全程，另三组未启动。该轮不计到达、规划失败或组间差值。

### 两场连续探索与单场策略比较

两次独立 `policy:=pair` 试验均有 390 个 Gazebo 实体回读、389 个导航回执，7 次自主选点，6 次确认到达。两次第七段均未完成。路程与最远车心距离截至 39.0 秒。实测面积、已驶支撑与先验复核只至 38.9 秒，未补最后 100 ms。面积排除固定起点先验。场景总可观测面积未知，暂不报百分比。

| 场景和独立几何复核 | 行驶路程 | 车心距起点最大值 | 整车首次离开先验 | 累计实测面积首末值 |
| --- | ---: | ---: | ---: | ---: |
| [Indoor](evidence/sim/indoor_explorelongrvizcmu01/sweep.json) | 14.354 m | 9.790 m | 18.3 s | 3.8112 → 94.4000 m² |
| [Tunnel](evidence/sim/tunnel_explorelongcmu01/sweep.json) | 15.957 m | 9.455 m | 18.2 s | 4.8096 → 106.2528 m² |

[实测 RViz](evidence/sim/indoor_explorelongrvizcmu01/rviz_1797610566643351949.png) · [轨迹与面积](evidence/visual/long_explore.png) · [整车离圈复核](evidence/visual/long_cross.png)

另一组[冻结版本 Indoor 配对](evidence/sim/pair_rate_39s/README.md)从同一构建分别重启模拟器。两个策略都达到 6 个目标。第 62 帧首次选不同目标，此前点云哈希、实体姿态与 HT 摘要一致。第 389 帧 `pair` 实测 94.4000 m²，单站 `rate` 为 99.7792 m²。**前瞻方案少观测 5.3792 m²，倒车少 10.1205 m**。三次入选的核验后继在下一轮均改选。该组没有显示前瞻覆盖优势。已完成 12 段的控制器逐步计时可复算全部 664 步。见[同窗对照图](evidence/visual/policy_compare.png)、[分歧动作](evidence/visual/policy_branch.png)和[复核源码](tools/frozen_39s/README.md)。

### 同一控制预算下的三策略闭环

另一份[独立冻结协议](src/scout_exploration/PATH_TICKS_STUDY.md)让每组按预计行驶用时和沿途去重观测选择目标。单站重选 `rate_path_ticks`、几何近似后继 `approx_path_ticks` 和有向核验后继 `pair_path_ticks` 在 Indoor 原点各独立运行一次。[三组的完整实测轨迹、点云摘要及动作一致](evidence/sim/path_ticks.AQnGQM55/mechanism.json)。5 次选择均下发相同首段，4 次到达。核验组的 24 个后继提案有 9 个通过运动检查，其中 7 个符合时间预算，评分均低于当轮最优单站。近似组也没有选中后继。控制器回执完整。独立旁路缺三条摘要，分别是单站组的第 48 帧点云和第 64 帧 HT，以及核验组的第 10 帧点云。

三组均行驶 15.4316 m，倒车 3.2810 m。第 390 帧实体终姿均为 `(12.84, 0.36, −2.3562)`。第 1–389 帧实测面积均从 3.8112 增至 113.7536 m²，38.8 仿真秒的面积曲线积分均为 **2641.30464 m²·s**。本次后继核验未改变实际运动，也未改善覆盖。[三组结果](evidence/sim/path_ticks.AQnGQM55/comparison.json)及[完整轨迹图](evidence/visual/path_ticks.png)仅在该协议内比较，与上文旧版 `pair`、`rate` 试验分开报告。

[最近可观测前沿对照](src/scout_exploration/FRONTIER.md)使用独立冻结版本，指定 `policy:=frontier_nearest_ticks`，由 Scout 执行器核验动作。[两组相同起点的 Indoor 闭环](evidence/visual/frontier_compare.png)各记录 390 帧实体回读和 389 次导航决定。第 389 帧，`pair_path_ticks` 实测 113.7536 m²，最近前沿组 75.1808 m²，面积曲线积分相差 716.36864 m²·s。前沿组第 321 帧缺独立 HT 摘要，保留了导航和控制回执。两组都未填补第 390 帧的地图或导航状态。

[选点核对](evidence/visual/frontier_choices.json)显示 24 项双段提案有 9 项通过后继核验，7 项进入预算排名，**最终没有选中后继**。两组同时改变了候选生成和排序，不能把面积差归因于后继核验。另见[同菜单下的到达朝向和回退](evidence/exploration/path_ticks_receipts/successor_poses.md)。

### Tunnel 120 秒探索中断

[首组原始记录](evidence/exploration/tunnel120_v31a/interrupted.md)止于第 580 帧，共 57.9 仿真秒、579 份计划。两套原档各有 580 对 HT 和里程，最终实测并集 104.1152 m²。第 475–579 帧连续 105 次在预算内未选出正收益观察段。监督器随后收到 ROS 上下文退出异常，[现存日志](evidence/sim/tunnel120_v31a/FAILURE.md)无法确认触发源。该轮缺少终态记录，120 秒正式积分和组间差值为空，未补帧或重开。此处是自主探索，和四组均到达的 Tunnel193 定点导航分开评价。

[七站实迹与覆盖停滞](evidence/visual/tunnel120_prefix.png)中，末次新增实测格在第 307 帧，之后 27.3 s 未再增长。[第 528 帧复核](tools/inspect_scout/README.md#tunnel120-单步策略的异常截尾)显示，8 个站点预计有新观测，最近一站直距 12.48026 m，而 150 个控制周期全速直行最多 9 m。两条候选路线各需 335 个周期，均未执行。预计新增格不能计入实测面积。

### Indoor 391 帧探索对照

新一轮[四组闭环记录](evidence/exploration/tare_v31b_results/FOUR.md)和[轨迹与面积图](evidence/visual/indoor391_v31b_four.png)均已完成。每组 391 个观测、390 个动作间隔。预登记的首次平移前保留路径相对五扫刷新，面积积分增加 14.70944 m²·s，末值增加 3.0592 m²。三对调度的上游几何一致性均未通过。三个 TARE 选点组在终帧锁止后出现地形进程退出码 −6，外层驱动返回 1，已全数回收。Scout 组正常退出。各组均只有一次，不推断长期或跨场景优势。

**以下为较早的两组试验。**

[预注册配对未通过](evidence/exploration/tunnel120/indoor391_result.md)。两组各记录 391 帧实体、390 个 100 ms 间隔。第一组由原版 TARE 每五扫给出路点，Scout 负责导航和执行。见[组合系统实迹](evidence/visual/indoor391_tare.png)与[末段转向和路径重选](evidence/visual/indoor391_pivot.png)。78 个完整五扫组都分配了目标，另有末次单扫。第 230–390 帧的 161 个控制周期都在原地转向。该组完整 39 秒的实测面积积分为 2,242.64136 m²·s，末值 74.6608 m²。两个上游地形进程退出码为 −6，规划器退出 0，[进程已回收](evidence/sim/indoor391_01/released.json)。

[Scout 自主组轨迹](evidence/visual/indoor391_scout.png)的[独立采集](evidence/sim/indoor391_01/scout39_01/capture.json)仅保存 390 张 HT，缺第 77 帧。导航日志有相应签收，下一帧有实移。独立面积只能连续核到第 76 帧的 44.5520 m²。按[原登记](evidence/exploration/tunnel120/REGISTERED.md)不补帧、不重试，[正式两组差值为空](evidence/exploration/tunnel120/indoor391_result.json)。该轮无法给两种系统排名，也不能把末段转向外推到 TARE 原生局部规划与跟踪链路。

### Garage 坡面闭环与历史失败

[Garage](experiments/garage/README.md) 使用域 79 和带轮胎接触约束的三维姿态。车辆按几何接触约束运动，未验证轮胎牵引、打滑和悬架动力学。该模式有独立的 `garage.launch.py` 入口，不在 Indoor/Tunnel 的 `scene` 列表中。两场定高仿真仍用 `terrain_profile:=flat`。只在 Indoor 或 Tunnel 传入 `terrain_profile:=local_plane` 会切换地面估计器，车模仍为定高。下列命令用于独立无界面实验。

```bash
bash experiments/garage/build.sh
GARAGE_RUN_NAME="sample_$(date +%Y%m%d_%H%M%S)" bash experiments/garage/run.sh sample slope
bash experiments/garage/run.sh navigation slope goal:=0.0,3.6,1.5707963267948966 max_frames:=160
```

坡面和平地各三帧的[独立 GPU 复算](evidence/perception/garage_profile.png)中，原始点云沿 +y 拟合坡度分别为 −4.492° 与 0°。坡面末帧有 4,664 个直接实测格和 1,273 个八向可评分格。方向判定差异集中在缺测边缘，需进一步查证。首轮 [3.60 m 下坡闭环](evidence/garage/nav36_01/finish.log)运行 160 帧后停在 0.68 m，未到达。第 18 帧起连续 143 帧报告 `goal_hard_obstacle`，不能把感知否决当作确认存在实体障碍。此处保留失败样本供回归使用。

[20 帧复验](evidence/garage/nav36_02/compare.json)逐帧匹配首次运行的点云哈希、位姿、控制和回执。目标包络格 (−1, 97) 的法向残差从第 17 帧的 −19.995 mm 变为第 18 帧的 −20.134 mm，越过 20 mm 否决阈值。原始失败与后续感知试验应分开评价。

修复仅用于坡面实验中首次观测空格的融合。原始高度占位值会把首次回波拉低约 18.35 mm，改为直接使用首批有效实测，保留原有否决阈值。见[同输入诊断](evidence/perception/nav36_diagnosis.json)。[修后无界面运行](evidence/garage/nav36_03/result.json)与[启用 RViz 后的主入口](evidence/garage/main_entry_20261219_011246/result.json)均在第 91 帧到达。后者核对了全部 91 组同戳观测、路径与反馈。在 4.492° 连续下坡上沿地表走 3.6111 m，高程下降 0.2828 m，8.9 秒时含余量的整车包络离开 3 m 先验，9.1 秒末姿和 `at_final_goal` 均匹配。实测面积为 98.816 m²。三维扫体及 819 束抽样均通过。控制器在暂停前最后一条 `execution_status` 仍为 `tracking`，未单独发出 `reached`。

主窗口两张斜视图均正常。停稳后新加入的[第二个俯视窗口](evidence/garage/main_entry_20261219_011246/rviz_overhead.png)没有收到此前动态 TF 与时钟，坐标轴报警，三维车模和轨迹由持久话题提供。[独立计时复核](evidence/garage/main_entry_20261219_011246/timing.json)发现第 9、60、66 帧先处理 HT 后处理对应点云，第 9 帧还先处理了导航状态。订阅端出现反序，整轮不报墙钟或端到端时延。CUDA 事件测得高程建图和 HT 中位数分别为 124.700 ms 和 68.845 ms，只代表这两个阶段。

同一坡段的 10 m 目标试验用独立冻结版本各运行 320 帧。[下坡](evidence/garage/grade10_down_01/result.json)和[反向上坡](evidence/garage/grade10_up_01/result.json)均走到平面距离 5.76 m，沿坡面约 5.778 m，高程分别变化 −0.453 m 与 +0.453 m。两次都在第 145 帧开始报告 `edge_budget`，余下 176 次决策均未核准新路，距目标还差 4.24 m。[两臂复核](evidence/garage/pair10_report.json)找出双方均实际走过的 38 个共同路段，共 1.52 m。首次拒绝时，两边均有 2,489 个实测支撑格，沿直线到终点需读的 107 个方向格分别缺 7 个。该对照没有说明某一坡向不可通过，较短目标的成功也不能外推至 10 m。

随后在冻结版本 `aef7081` 上将四组各自重启一次。同方向使用相同的地形、起终点配置和运行预算。查看[四组实驶轨迹](evidence/visual/grade10_four.png)和[下坡微转](evidence/visual/grade10_pivot.png)。同方向前 145 帧点云、里程计与 HT 散列一致，首次平移差异出现在第 146 帧。

| 冻结配置 | 上坡 | 下坡 |
| --- | --- | --- |
| `progress` | [5.76 m](evidence/garage/grade10_up_progress_01/result.json)，未到达 | [5.76 m](evidence/garage/grade10_down_progress_01/result.json)，未到达 |
| `probe` | [10.00 m](evidence/garage/grade10_up_probe_01/result.json)，第 251 帧确认终姿 | [6.72 m](evidence/garage/grade10_down_probe_01/result.json)，余 3.28 m |

第 145 帧，两向 `probe` 均以 `measured_hub` 获得 0.96 m 实测枢纽前段，未选用专用方向探测。第 169 帧，两向均核准完整路径。上坡继续前进至终点，下坡在接下来的 151 个有回读间隔中交替微转约 ±1.15 µrad，平移为零。接入规划把距格心约 3.73 × 10⁻¹⁰ m 的数值误差编成转向、倒车和转回，执行器跳过极短倒车，余段又因航向差不能沿用。当前代码已修正这类接入动作。该组仅各运行一次，不能估计跨场景成功率。

[**只改变连续接入后的双向复验图**](evidence/visual/grade10_repaired.png)来自 `aef7081` 加[单文件补丁](evidence/garage/ingress_protocol_01/preflight.json)的冻结安装。保留 `probe`、相同先验与同一组安全检查。[下坡](evidence/garage/grade10_down_ingress_01/result.json)与[上坡](evidence/garage/grade10_up_ingress_01/result.json)各有 251 组同戳消息、250 次前进。两组都到达，三维路程各 10.0308 m，高程分别变化 −0.7856 m 和 +0.7856 m。先验之外的固定中段，64 条边共 2.56 m 有双向实驶和方向评分。每组复核了三维扫体和 2,259 束抽样。每组各有 7 帧跨话题回调反序，两轮均不报告端到端时延。

见[双向实测评分和规划](evidence/visual/grade10_repaired_maps.png)。[下坡新旧对照](evidence/garage/ingress_protocol_01/down_comparison.json)中，前 169 帧里程、点云和 HT 相同。修正后的第 169 帧首动作变为前进，第 170 帧实际前进 4 cm。[上坡新旧对照](evidence/garage/ingress_protocol_01/up_comparison.json)中，计划在第 73 帧已不同，两次运行的实际控制、姿态、点云和 HT 仍逐帧相同。两组分别只跑一次。用 `python3 -B tools/check_mission_display.py --garage down --check-only` 可离线复核原始第 167–173 帧及显示内容，改为 `up` 可核对另一个方向。详见[坡面复核命令](experiments/garage/README.md#最小接入修复复验)。

[对向通行筛选](src/scout_perception/OPPOSITE_TRANSITS.md)发现部分离开实驶路线的格段有稳定的方向分歧。对其中 25 段的[静态外形核对](src/scout_perception/PRISM_CONTACTS.md)发现安全棱柱与柱面相交，名义底盘和四轮未见穿透。最小底盘间隙仅 19.688 mm，保留 20 mm 的筛查余量。这批格段没有执行运动，不能作为实驶通行或碰撞样本。

### 尚未验证的科研问题

[方向聚合、完整格搜索与枢纽消融](src/scout_navigation/README.md)已有固定轨迹小样本。还需做同预算、多场景、多起终姿的二维 A*、普通方向分层、直接 Hybrid A*、完整 XYθ、原工程及稀疏路网闭环比较。[上游 TARE](experiments/tare/README.md)已用 15 帧真实点云生成路点和局部规划，未执行路点。另有[室内 391 帧四组仿真](#indoor-391-帧探索对照)，其中三组用原版 TARE 选点，由 Scout 导航和执行。三组的两个地形进程均在终帧锁止后异常退出，已回收。仍待验证同等传感器和运动限制下包含原版循迹器的 TARE 全栈、多场景前沿对照和后继选点的实际收益。应分别记录覆盖曲线、耗时、失败、回退和几何冲突。当前没有充分证据证明跨场景优势、坡道可靠通过或实车安全性。

## 联调约定

统一坐标系 `map`，姿态右手系，距离 m，角度 rad。发布侧沿用传感器观测时间。各进程使用本地 DDS，回放联调域 85，感知与导航单测分别可用 86、87，仿真开发域 77。回放不启动跟踪器和控制发布者。

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| /scout/points、/scout/elevation | sensor_msgs/PointCloud2 | 世界点云、高程点云 |
| /scout/odom、/tf | nav_msgs/Odometry、tf2_msgs/TFMessage | map → base_footprint 的连续实测位姿 |
| /scout/ht | grid_map_msgs/GridMap | 4 cm，241 × 241，h、ph、me、v、ob、hard、fresh、s0…s7。s0 沿 +x，其余逆时针每 45° |
| /goal_pose | geometry_msgs/PoseStamped | RViz 2D Goal Pose 交互目标 |
| /scout/path、/scout/global_path、/scout/trajectory | nav_msgs/Path | 可执行路径、全局路点、已驶轨迹 |
| /scout/roadmap、/scout/exploration_targets | visualization_msgs/MarkerArray | 有向路网与候选 |
| /scout/observed、/scout/goal | nav_msgs/OccupancyGrid、geometry_msgs/PoseStamped | 观测覆盖、当前目标 |
| /scout/untraversed | nav_msgs/OccupancyGrid | 100 表示当前实测未驶，其他为 −1 |
| /scout/coverage_display | rviz_2d_overlay_msgs/OverlayText | 仅在开启 RViz 时从状态生成，支持按观测时间查看面积变化 |
| /scout/measured_history、/scout/selected_leg | rviz_2d_overlay_msgs/OverlayText、visualization_msgs/MarkerArray | 探索实测面积曲线、全局首个有平移的路段终点 |
| /scout/actions、/scout/navigation_status | std_msgs/String | JSON 动作与规划状态，低频导航输出 reliable + transient_local，深度 1 |

路径失败时清空旧路径，跟踪器要停止并等待新的有效命令。接入仿真时仅在隔离的仿真环境中发布控制，回放固定轨迹不能用作运动反馈。当前处于联调阶段。
