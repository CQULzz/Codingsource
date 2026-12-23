# 在本机查看 Scout 规划与返航

**[打开本机六个专题](../evidence/visual/index.html)** · [按专题查看命令](../evidence/visual/launch_guide.html) · [20 秒与 30 秒返航](../evidence/visual/index.html#return) · [四组隧道复盘](../evidence/visual/index.html#failure)

首页只读展示已归档试验。Git 克隆不含 `evidence/` 目录，离线页需本机证据文件。要直接启动 ROS 2，按下文准备依赖与终端环境即可。

看历史结果可直接打开[隧道六法闭环](../evidence/visual/tunnel193_six/guide.html)、[室内 39 秒导航与探索交叉对照](../evidence/visual/cross391_prep/README.md)和[隧道 120 秒恢复记录](../evidence/exploration/longest_results_01/RESULTS.md)，另有[两张大图及离线工具](inspect_scout/closed_runs/LONGEST.md)。恢复组多倒行 6.72 米，只增加 2 个实测格。两份真实包另作[固定轨迹三法比较](../README.md#两份实录的同预算规划比较)。原车未执行对照路线。

先在图形终端进入本机 `scout_ws`。新环境先按[依赖与构建](../README.md#安装与重建)准备模型、实录、CUDA 与场景。一次只运行一个任务，退出时在启动终端按 Ctrl+C，等全部子节点退出。以下命令使用主安装。实录和返航结果取自之前独立安装的实跑。当前主装又更新了路网与扫体计算，尚未重跑这些闭环。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

## 从统一入口选择任务

先检查本次任务。将 `check_only:=true` 加到其他模式也可以预检。该命令只解析启动选项、检查 HT 主权重路径及对应输入。它不会运行模型、节点、物理或控制器。另用[感知预检](../src/scout_perception/README.md#在新目录部署)检查外置文件和库路径。

```bash
ros2 launch scout_bringup scout.launch.py --show-args
ros2 launch scout_bringup scout.launch.py check_only:=true recording:=october
```

正式运行时，选择下面一条。默认回放无控制。域 77 的两个任务和域 79 的 Garage 只控制仿真实体。Garage 需要独立构建，详见[依赖说明](../src/scout_sim/README.md#garage-的独立依赖)。

```bash
ros2 launch scout_bringup scout.launch.py mode:=replay recording:=october
ros2 launch scout_bringup scout.launch.py mode:=navigation scene:=indoor goal:=3.2,0,0
ros2 launch scout_bringup scout.launch.py mode:=exploration scene:=tunnel policy:=pair
ros2 launch scout_bringup scout.launch.py mode:=garage grade:=turn
```

原四个专用入口也保留。下方示例沿用原命令。可将 `replay.launch.py` 替换为 `scout.launch.py mode:=replay`，导航和探索同理。Garage 内部任务改用 `garage_mode` 指定。

## 看真实点云和同帧换点

```bash
ros2 launch scout_bringup replay.launch.py recording:=october goal:=auto_reselect step:=true step_from:=20 max_frames:=43
```

提示暂停后，在另一个同环境终端执行以下命令，每次前进一帧。紫色轨迹来自已录制里程，白线是规划。该入口没有控制器。

```bash
ROS_DOMAIN_ID=85 ros2 service call /scout/next_frame std_srvs/srv/Trigger '{}'
```

第 23 帧旧目标支撑不足，同帧换点。第 24 帧搜索超预算，原路线消失。第 31 帧解除自动锁定。[较早的第 41、43 帧](../evidence/replay/view85_01/README.md)通过本机话题 `/goal_pose` 验证同图重算。启动说明页中的验证范围止于这次话题试验。

**手动操作时**，停在第 41 帧，选择 RViz 的 **2D Goal Pose**。用左键按住目标位置，拖出车头朝向再松开。查看面板是否从“初算”变成“重算 1”，确认图戳不变，金色箭头移到新目标。首次人工换点会关闭自动选点。若新路线未通过，白线会清空。紫色实录轨迹不随目标变化。

[12 月 23 日的原生点拖](../evidence/replay/private_release_08/review_01/README.md)使用旧独立安装和已存的 41 组 HT 与里程。[换点前](/mnt/data/scout_research_20261219/review02_private_goal_08/before.png)自动目标约 (−0.96, −5.76) 米，白线长 1.10 米。[换点后](/mnt/data/scout_research_20261219/review02_private_goal_08/after.png)目标约 (−0.64, −5.60) 米，终姿连接被地图否决。原生接管通过，未得到新路线。此前[等待超时](../evidence/replay/private_release_07/timeout_01/README.md)的场次没有输入。

[第 09 次点拖](../evidence/visual/goal09/index.html)使用主安装和同一批已存 HT、里程。新点约 (−0.57813, −5.57411) 米，重算核准 17 姿、0.67911 米。两次目标不同，均未执行。见[轨迹和路径逐点复核](../evidence/replay/private_release_09/review_01/README.md)。[返航实屏](../evidence/visual/rviz_03/index.html)可对照同一时刻的跟车与总览。另见[室内单目标 888 帧总图](../evidence/visual/short26/overview.png)及[失败复核](../evidence/visual/short26/README.md)，车未到指定闸区。

## 看仿真探索与返航

以下每次任选一条。仅限本机 AEDE 定高仿真，切换目标为本场首张图对应的实际位置和朝向。20 秒指任务相对时长，首图 ROS 戳 0.1 秒，v201 图戳为 20.1 秒。实际回程另计。省略 return_after_s 就关闭定时返航。中继默认关闭。运行中手动换点会取消定时任务，新目标等下一张配对地图签发。启动初期依赖 3 米先验，先验不计入实测新增。

```bash
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair_path_ticks return_after_s:=20
ros2 launch scout_bringup exploration.launch.py scene:=tunnel policy:=rate_path_ticks return_after_s:=20
```

[两场 20 秒](../evidence/replay/return20_02/README.md)均实走返抵并停稳。室内回程 6.76 米，隧道回程 4.066 米。原隧道第一次试验中断，未算成功。改为 [30 秒](../evidence/replay/return30_01/README.md)时，隧道回程 8.155 米并停稳，室内在第 380 帧失去连接，停在距起点 8.67 米处。首次找到完整路径不保证后续实走通过。

### 室内 30 秒返航对照

完成上面的环境准备后，先用 `ros2 launch scout_bringup exploration.launch.py --show-args` 确认安装列出 `return_profile`。若只有旧入口，请按[安装与重建](../README.md#安装与重建)构建含该选项的版本，再在新终端加载。两场分开运行，第一场停稳或持续停车后，在启动终端按 Ctrl+C，等全部子节点退出再运行第二场。

**第一场用默认 `progress`。** 省略 `return_profile` 即可。[原场](../evidence/replay/return30_01/README.md)从第 380 版起拒发路径，停在距家 8.67 米处。

```bash
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair_path_ticks return_after_s:=30
```

**第二场只增加 `return_profile:=detour`。** [原场](../evidence/replay/return_detour_01/RESULT.md)在第 380、410 版选了两个实测枢纽。它们是中间站，最终目标仍是初始位置和朝向。第 482 版重新接通整路，第 744 版首次回家。第 746 版已有两次连续静止回读，最后一条实体记录为第 747 版。

```bash
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair_path_ticks return_after_s:=30 return_profile:=detour
```

两场都从首张图的 0.1 秒起算，任务满 30 秒时为第 301 版，图戳 30.1 秒。回程另计。RViz 中可对照目标、枢纽、局部路径与实际轨迹。显式档回程 10.903 米，其中倒车 8.700 米。[复核](../evidence/navigation/return_detour_actual01/README.md)确认本场未触发专门的观察绕行。上述帧号来自独立安装的一次定高仿真对照，主安装还没有重跑。

RViz 的 **Goal** 显示当前目标，浅紫点标出计划扫体中的纯先验格，青箭头标上一步平移。**Scanned, undriven** 可查看扫描过但车身未到的区域。**HT headings** 默认只显示 s0，切换方向时先取消当前层。原完整面板有时遮挡返航路线。面板任务时间、曲线使用的消息戳、底部异步 ROS 时钟含义不同。终点依据实体初姿、朝向及连续静止回读确认。截图和执行回执单独一项都不能确认成功。

### 比较返航前后的地图

[打开两场返航的同帧实屏对照页](../evidence/visual/rviz_03/index.html)，可并排查看跟车与全图，另有十月点拖前后的截图。

| 归档 | 开始返航 | 后续状态 |
|---|---|---|
| 室内默认档 | [第 301 版](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_indoor_v301.png)的计划长 11.00 米，实测覆盖 94.63 平方米 | [第 380 版](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_indoor_v380.png)撤销两条边，无连接候选，白色计划线清空 |
| 隧道默认档 | [第 301 版](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_tunnel_v301.png)的计划长 8.16 米，实测覆盖 104.07 平方米 | [第 515 版](/mnt/data/scout_research_20261219/review02_private_overview_02/compact_tunnel_v515.png)车身回到初姿，实测覆盖 104.32 平方米 |

以上四张总览取自 [第二次归档显示](../evidence/replay/private_overview_release_02/diagnosis_01/README.md)，每张有独立的 RViz 窗口。该批跟车视图在室内第 301 版的 38 处可检轨迹坐标都与白线重合，无法单独辨认紫线。首批的[空白、旧页和混层问题](../evidence/replay/private_release_05/overview01_diagnosis_02/README.md)另行保留。归档查看没有重新推理或驱动车辆。

[第三批的四张跟车原屏和对应总览](../evidence/replay/private_overview_release_03/review_01/README.md)逐一列出相同版本。只有归档跟车配置中的紫线宽度从 0.04 米增加至 0.13 米，原阈值不变。室内第 301 版的 38 个可见轨迹采样位置现在全部能辨认出紫线与白黄线。完整路线要在总览看。

### 按变化更新路网

下列命令在室内绕行返航的基础上启用两项可选更新。要比较默认设置，请用上文的第二场命令单独再运行一次。两者都使用当前主装的扫体计算。

```bash
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair_path_ticks return_after_s:=30 return_profile:=detour update_profile:=ports incremental_low:=true
```

- `update_profile` 默认为 `full`。回放、导航和探索可选 `ports`，仅复用依赖未变的枢纽朝向检查。路径和边仍须通过当前地图的验证。
- `incremental_low` 默认为 `false`，用于复用历史低分界限。只在本机域 77 的 Indoor 或 Tunnel 导航、探索中启用，需要仿真时钟和仿真先验，保持 `relay_profile:=off`。实录回放不提供该选项。Garage 不提供上面两项更新。
- [两项更新的离线对照](../evidence/navigation/detour_ports02/README.md)使用已保存的室内返航输入，普通档 140 拍、绕行档 446 拍的回调 CPU 总时间分别下降 61.1% 和 56.9%。两项一起开启，不能分摊为单项收益。
- [另一次配对](../evidence/navigation/sweep_delta01/README.md)在两项均开启时只改相邻动作的扫体计算。两档回调 CPU 总时间分别下降 8.4% 和 10.4%。普通档 P95 由 353.6 增至 356.2 毫秒，绕行档第 380–481 版短前缀平均由 184.15 增至 184.69 毫秒。两轮的百分比不能直接相加。586 次回调均超过 100 毫秒，且计时未含感知、DDS 和仿真。

### 怎样看同额对照

普通启动命令不限制每帧的动作层请求次数。[实录三法研究版](../evidence/garage/real_planar_targets_01/RESULTS.md)每帧每法限 16,384 次，路网维护也从中扣除。在 270 个有目标帧，完整格、稀疏路网、二维法分别核准 166、114、65 条整路。[单独替换朝向维护](../evidence/navigation/real_ports01/README.md)仍按原次数扣费，稀疏路网仍为 114 条。270 帧维护与查询的 CPU 总时间由 121.248 降至 107.375 秒，有 66 帧变慢。该研究版没有同时启用低分增量或扫体差集。运行上面的仿真命令无法重现实录的固定输入和计费规则。
