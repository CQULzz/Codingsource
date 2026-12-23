# Scout 仿真与真实回放数据图

## 本地演示总入口

[首页源文件](index.html)仅包含页面样式、文字和相对链接。Git 克隆不含本机 `evidence/`。准备好同一份本地演示图和查看器后，在 `scout_ws` 根目录运行以下命令还原首页。命令保留已有页面，并逐字节核对它与源码是否相同。可用浏览器直接打开 `evidence/visual/index.html`。

~~~bash
mkdir -p evidence/visual
cp -n tools/inspect_scout/index.html evidence/visual/index.html
cp -n tools/inspect_scout/launch_guide.html evidence/visual/launch_guide.html
cmp tools/inspect_scout/index.html evidence/visual/index.html
cmp tools/inspect_scout/launch_guide.html evidence/visual/launch_guide.html
~~~

[双击打开六个专题](../../evidence/visual/index.html) · [主 README 对接与文件清单说明](../../evidence/visual/INDEX.md) · [浏览器实测](../../evidence/visual/index_browser.json) · [测试程序](index_test.mjs) · [交付校验和](../../evidence/visual/index.sha256)

各专题右上角的 [ROS 2 启动说明](launch_guide.html)按当前任务展开，展示已构建本机的准备条件、启动与退出方式。命令取自[项目操作说明](../SCOUT_DEMO.md)和[工作区 README](../../README.md)。浏览器只显示文本，不会启动 ROS、GPU 或显示进程。实录按录制轨迹重算，仿真导航和探索才有实体反馈。失败复盘只提供历史记录。首页源件与说明页应一同放入本机证据目录。

首页仅引用原有图和查看器。首屏为主安装 Tunnel 实体实走，切换到实录换点、自主探索、自动返航、坡面或失败复盘时才加载对应本地图。十月查看器的 v19–24 数值内置，其余 352 个无损分块在同目录 oct86_layers。完整复制时须保留该目录和原文件名。网页不要求启动任何服务。切换专题可沿浏览器历史返回。仅展示签收版本和有明确边界的失败记录。新增场次可由 index.html 的 topics.return.more 单独链接，不用改原图。

[隧道专题](../../evidence/visual/index.html#paths)新增独立的 Tunnel193 [六法总图](../../evidence/visual/tunnel193_six/six.png)、[转向近景](../../evidence/visual/tunnel193_six/six_detail.png)和[计时与复算说明](../../evidence/visual/tunnel193_six/guide.html)。六法同起点、同目标，各运行一次，与首图的 237 帧主安装演示分档。仿真秒按每拍 0.1 秒换算，墙钟记录整轮启动至结束。近景没有分段墙钟。首页还保留 [Indoor 三轮返航](../../evidence/visual/pivot391_prep/pivot_rviz.html)及[探索四组交叉对照](../../evidence/visual/cross391_prep/cross391.png)。[已封存任务的读者清单](closed_runs/README.md)列出各项原档、核验工具和运行顺序。

## 探索 30 秒后的自动返航 · 两场单次闭环仿真

[同尺度总图](../../evidence/visual/return30_pair.png) · [原始 RViz 画面与两个数据图，直接本地打开](../../evidence/visual/return30_pair_rviz.html) · [室内转角及逐拍动作](../../evidence/visual/indoor30_return.png) · [室内五张原图](../../evidence/visual/indoor30_return_rviz.html) · [等比例检查](../../evidence/visual/return30_pair_layout.json) · [文件散列](../../evidence/visual/return30_pair.sha256)

从 [Indoor 30_01](/mnt/data/scout_research_20261219/review02_return_indoor_30_01/) 和 [Tunnel 30_01](/mnt/data/scout_research_20261219/review02_return_tunnel_30_01/) 分别核回[两场清退、扫体和签收](../../evidence/replay/return30_01/)。室内 441 个观测、440 拍、7,107 份旁录消息，隧道 516 个观测、515 拍、8,251 份旁录消息。按序核 HT、里程、规划和实体签收，原 observed、untraversed 及历史轨迹逐格或逐姿对照。再比对[室内导航复核](../../evidence/navigation/return_indoor30_01/README.md)与[隧道导航复核](../../evidence/navigation/return_tunnel30_01/README.md)的路径散列、里程、出界距离与验停。两轮首个原始头戳均为 0.1 s。v301 任务经过 30.0 s，观测戳 30.1 s，截图底栏 ROS 时钟 30.20 s。首张留图是 v2。十张原图嵌入本地页后逐张解码比对原 SHA-256。显示异步，不代表全部图层同时冻结。原 RViz 未打开 Scanned, undriven，数据图用归档原网格与顺序重建结果。

- [Indoor 摘要](../../evidence/visual/indoor30_return.json)与[逐帧核验包](../../evidence/visual/indoor30_return_frames.json.gz)。v301 的 264 姿原路长 10.99529 m。v325 余路改变，v334 首控首次改变，v335 读到差异。实走 1.85058 m，含倒行 1.58225 m。v379 末次前进 2.944 cm 在 v380 读回。v380 姿态 (8.56, −1.36) m、153.435°，距初姿 8.66736 m。v380–440 共 61 个动作间隔均为空路、零动作，到 v440 已静止 6.0 s，追加 v441 共 6.1 s。v441 没有新导航。实扫 1,764 格中 367 格为车身新驶过，车心在去程扫体外行程、整车完全分离行程均为 0。余路与实发都未使用先验。
- [v380 同图原因与局部动作](../../evidence/visual/indoor30_reason.json)。原导航只报 no_candidate，具体归因来自离线核验。两个车身格 (94, −19)、(94, −18) 在 v253 有新测量，v379 在图窗西侧之外仍有历史支撑，v380 重入图窗后历史实测保留，当前地面缺测，没有否决或硬障标记。旧路前 100 个动作、细分 141 拍，共 4.34164 m 仍可过。第 142 拍拟倒行 6 cm 的车身扫体缺这两格，其四项方向检查全过。原 9 条边中 7 条复验通过，另 2 条撤销。三个备选配置的 0.974427 m 与原余路开头 14 动作、30 拍重合。固定 v380 图只用当时及以前的观测，不把未下发前段、备选或其后的结果当作实走。不能据此判定物理无解或已经恢复。
- [Tunnel 摘要](../../evidence/visual/tunnel30_return.json)与[逐帧核验包](../../evidence/visual/tunnel30_return_frames.json.gz)。v301 原计划 193 姿态都依序实走，返航 8.15529 m，184 拍前进、28 拍转向、3 拍静止。v506 位置到原点，v513 才恢复初始朝向，v514、515 静止确认，v516 仅回读。车心离开去程扫体的实测段为 5.28049 m。整车分离段 v415–485 共 71 拍，平移 2.62627 m，包含 7 拍原地转向。深绿带是这些间隔的实际闭格扫体并集，两种距离不相加。返航 2,937 个新增车身格与 158 个新增实测格分开计数。方向和车身余路分别有 88 和 49 帧用到先验，实发下一拍均未用先验。
- 两张地图都是 75 像素每米，显示触发时局部图，保留全部真实轨迹、3 m 圈和扫体。总格数按完整任务图统计。使用 pair_path_ticks 与 rate_path_ticks 的两场各一次，环境和去程选点策略都不同。无排名或实车安全结论。

从 scout_ws 复核。需要同一批签收归档、截图和现有的纯几何读取函数。只画图可从后两项开始，保持原 PNG 截图可读。

~~~bash
for name in return_indoor30 indoor30_reason return_tunnel30 return_indoor30_plot return30_plot
do
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B "tools/inspect_scout/$name.py" || exit 1
done
sha256sum -c evidence/visual/return30_pair.sha256
~~~

## 第三份实录 · 四个转动读格的坐标一致性

[原始西向图和 16 个方向分](../../evidence/visual/third_rotation.png) · [旧路线与逐键复核](../../evidence/visual/third_rotation.json) · [图面和颜色核验](../../evidence/visual/third_rotation_layout.json) · [读取程序](third_rotation_read.py) · [制图](third_rotation_plot.py) · [文件散列](../../evidence/visual/third_rotation.sha256)

按[预登记](../../evidence/perception/rotation_cross_v1/PROTOCOL.md)核 756 条索引，独立解码四个签发时刻和各自下一版的并集 v97、98、104、105、106、107，含 36 份 CDR、6 份源上下文和 18 份非零相位原生模型输出。世界读格、方向与掩码同步正逆置换，不插值。按原姿态序列与原动作复算 596 个读键实例和 19,072 个八方向读数，逐项核[感知独立账](../../evidence/perception/cross_review_01/README.md)。本组只核必要六版的原张量，未重新运行网络或调用控制。两处地图直接读取原始 HT 的 s4 层，标出格心和对应中心参考格，未把参考格当连续车心。

- 四条原获准路线签发时，路线内去重后共 298 个读键，跨路线去重为 218 个。平移 260 个均无通过状态变化。原地转动 38 个中 4 个跨越 0.65。v104 的三处与 v105 的一处都在世界 Y = 0.20 m、X = −3.40 至 −3.28 m。相同物理西向在四种坐标表示下分别读原生 s4、s6、s0、s2。图中 16 个颜色均按未舍入分数检查，90° 四项未过、270° 两项未过，原轴和 180° 的四项都通过。坐标旋转没有改变实际车头。
- v104→105 与 v105→106 固定旧路在原轴的方向门均过，旧扫体分别有 3、0 个当前缺测格。两次实际回放均在新实姿另签路径。v106→107 固定旧路在 180° 下方向门均过，原扫体仍缺 1 格，实际新实姿被拒接入。上一条路线重读与下一版导航决定分开。原录制位姿固定，没有执行计划，不能据此判断安全。该实录属于已知样本，两个相邻时刻也不能当独立地形试验。

从 scout_ws 按序运行 third_rotation_read.py 和 third_rotation_plot.py，使用上面的单线程 CPU 前缀。重绘需要 v104 和 v105 原 HT。程序先从原件读数，再开交叉核验账。

## 探索 20 秒后自动返航 · 两场单次闭环仿真

[同尺度总图](../../evidence/visual/return20_pair.png) · [十张原始 RViz 画面与回执对照，单文件离线打开](../../evidence/visual/return20_pair_rviz.html) · [Indoor 摘要](../../evidence/visual/indoor20_return.json) · [Indoor 逐帧](../../evidence/visual/indoor20_return_frames.json.gz) · [Tunnel 摘要](../../evidence/visual/tunnel20_return.json) · [Tunnel 逐帧](../../evidence/visual/tunnel20_return_frames.json.gz) · [等比例复核](../../evidence/visual/return20_pair_layout.json) · [散列](../../evidence/visual/return20_pair.sha256)

仅取 [Indoor 20_01](/mnt/data/scout_research_20261219/review02_return_indoor_20_01/) 与 [Tunnel 20_02](/mnt/data/scout_research_20261219/review02_return_tunnel_20_02/)。前者 [回执核验](../../evidence/replay/display_review/audit_review02_return_indoor_20_01.json) 和 [导航复核](../../evidence/navigation/return_reader02/indoor20_check01.json) 均已对照。后者 [回执核验](../../evidence/replay/return20_02/audit_review02_return_tunnel_20_02.json) 已对照。Tunnel 20_01 中断，单独保留，未读入总图。两场场景和策略不同，不据此给出算法排名。末帧只保留 HT、里程和执行回读，不补导航决策。离线页收录原 PNG 字节，时钟经逐张目检，未启动浏览器。两场首帧 v1 消息戳均为 0.1 s，首张截图均为 v2。返航触发与左上面板同为 v201，任务经过 20.0 s，HT 和里程戳 20.1 s，原图右下横轴末值 20.1 s，底栏 ROS Time 20.20 s。不能推断全部图层同步冻结。截图未开启 Scanned, undriven，HT 仅显示 s0。

逐帧核 5,961 和 4,970 份旁录消息散列。从 v1 解析 HT、里程、动作、控制状态、原路径与实体回读，核对 682 份原轨迹、已观测和未驶栅格。v201 固定触发底图，逐世界格比对历史实测减否决、当版直接支撑减去程整车并集。直接支撑按当时任务地图口径，含仍有效的窗外历史，不等于当扫 fresh。v228 的 Indoor 发布地面有 63 格仅保留历史，当版已失去直接支撑，其中 19 格在余路扫体。规划观察器为旁路，不能替代消费缓冲。实际位姿以逐拍实体和里程对齐为准。正常退出及原网格扫体复核只说明该次仿真，不等同接触力学或实车安全。

- 原计划与实际车心轨迹重合处只画实际一条，方向箭头沿运动。去程反序只作未执行的静态长度参照。室内去程 7.55529 m，返程 6.76000 m，169 拍全倒行。隧道去程 7.43857 m，返程 4.06627 m，4 拍倒行 0.22627 m，再用 7 拍原地左转 45°，96 拍前进 3.84 m。v201 两场原局部计划 170 与 103 个姿态均依序回读。隧道转向期间有中间反馈，原计划扫体 2,531 格和逐拍实走 2,524 格分开。
- 去程参考为 v1 至 v201 实姿连续闭格并集，4 cm 一格。保守扫体半长 0.485 m、半宽 0.37 m，外观深绿带以车身 0.93 m × 0.70 m 画出。车心进入去程整车并集外的直测格，按正长度计 3.56 m、2.76 m，角点仅触不计。逐拍整车都与去程无交集且在触发与签发时均为直测的部分，Indoor 为 v238–285 发出、v239–286 读回的 1.92 m，Tunnel 为 v248–282 发出、v249–283 读回的 1.40 m。车身相对去程新驶过 1,631、1,503 格，均已在触发图直接支撑。随后新观测 20、1,724 格是另外的集合，未回填底图。
- 两场初段都用固定 3 m 先验。Indoor 余路在 v214–254 有方向检查使用先验，峰值 17 项。v228–268 有车身格使用先验，峰值 45 格。v244 同时有 45 格和 11 项，实发下一拍的 494 格与 2 项均不依赖先验。两场返航 172、110 个实发间隔均无先验支撑或方向豁免。Tunnel 余路同样无先验。Indoor 首达 v370，v371–372 静止确认，v373 再静止。Tunnel 首达 v308，v309–310 静止确认，v311 再静止。两场终姿均回到起点和 0° 朝向。

在 scout_ws 下复算。执行入口只做离线 CPU 读档，保留原收件和外部审计散列。已有逐帧包时可单独运行最后一个绘图脚本。离线对照页另需原始截图。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/return_indoor20.py
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/return_tunnel20.py
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/return20_plot.py
sha256sum --check --quiet evidence/visual/return20_pair.sha256
```

## real86 固定输入旋转 · v198 / v199

[旋转机制图](../../evidence/visual/rotation198.png) · [独立核验 JSON](../../evidence/visual/rotation198.json) · [版面检查](../../evidence/visual/rotation198_layout.json) · [散列](../../evidence/visual/rotation198.sha256) · [读档脚本](rotation_read.py) · [制图脚本](rotation_plot.py)

该页只读已封存的 `real86.3mx6dmo1` 两个真实时刻。原始 291×291 `float32` 输入绕整数图心做 0°、90°、180°、270° 离散旋转，输出按世界轴和方向通道映回后再逐项核对。v198 的固定原路线 116 个检查键在四相位分别为 116、116、115、115 个通过，180° 与 270° 各有一个不同的 `s1` 平移键低于 0.50。v199 四相位分别有 30、33、24、30 个低于门槛。非零相位低分并集为 35 个，其中 20 个四相位都低。270° 的 30 个低分中有 1 个已在 v198 低分，新增跌破为 29 个。

图中 A/B 两个读格是原路线第 30 / 27 动作的方向门，颜色只用于显示 v198 原 `s1` 通道的空间位置。车身扫体、Path、读格和车心参考格均来自原记录。旋转试验没有转动车头、没有执行控制，也不能推出碰撞、可通行或物理安全结论。v199 原坐标的撤边和 `hybrid_budget` 是该帧自己的回执，不能归因于图像坐标旋转。

在 `scout_ws` 下可用低优先 CPU 复核。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/rotation_read.py
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/rotation_plot.py
sha256sum --check --quiet evidence/visual/rotation198.sha256
```

第 2 版逐格按未舍入分数判定并打印 16 项。v199 的 A 点在 180° 和 270° 分别为 0.526113 和 0.585969，均通过。B 四项仍都低于 0.50。A、B 相对各自车心参考格的 X 和 Y 偏移各 0.36 m，斜距 0.509 m。车心参考格来自原动作触及的闭格，不代表实车经过这些格的中心。原图东北向 s1 仅供定位，方向按每个动作单独检查。v199 的 116 项都取旧计划固定读格，独立于新实姿搜索。两个物理时刻各有四种坐标选择。原始模型输出来自[固定输入试验](../../evidence/perception/rotation_consistency_v1/PROTOCOL.md)。[旧版误标及留档说明](../../evidence/visual/rotation198_superseded_v1/README.md)仅用于追溯。第 2 版 PNG 的 SHA-256 为 `b828e7a95d2423ed3e368c6cde3058cf2e9d37117aac59f2d0906f0444b4cb3f`，独立核验 JSON 未改动。

## Tunnel120 中继四臂 · 正式核验

[一页总图](../../evidence/visual/relay120_four.png) · [曲线、实走和分歧数据](../../evidence/visual/relay120_four.json) · [四臂逐帧核验包](../../evidence/visual/relay120_four_frames.json.gz) · [版面检查](../../evidence/visual/relay120_four_layout.json) · [散列](../../evidence/visual/relay120_four.sha256)

[正式签收一](../../evidence/exploration/relay_child_results/four.json)与[正式签收二](../../evidence/sim/relay_stdin_01/four_review.json)的 SHA-256 同为 `61a5e81d6ed04d8bda7171413deb3e15f1141a01a8ee8f27163d68b8a585de2f`，均为 scored=true。核[清退记录](../../evidence/sim/relay_stdin_01/final_release.json)及每臂独立签收后，从[原始归档](/mnt/data/scout_research_20261219/sim77/tunnel120_relay01/)复算 4,804 帧、4,800 个间隔。消费端与旁录端共 9,608 对消息逐字节相等。每帧核原 HT、里程、Path、动作、状态和实体回读。压缩 JSON 的每帧 cdr 按 HT、里程、Path、动作存 SHA-256。积分用 v1 至 v1201 相邻帧实测格数之和除以 12,500，末帧无控制。固定 3 m 先验、插补和预测不计入实测。

- 每种策略仅有一次闭环仿真。四臂七次到站回读均在 v22、63、86、150、254、368、475。末次实增 v307，65,072 格、104.1152 m²，积分 11,277.70224 m²·s。按登记顺序，rolling 减 baseline、truncate 减 rolling、arrival 减 truncate 三项主分差均为 0。整条面积曲线和末图实测并集相等。三中继的轨迹、实控、HT、里程、云摘要及局部路径相同，共用一条线。图上全程箭头指实际平移方向。
- 普通策略到 v475 因预算内无正收益而拒发。首个不同派发和控制源均为 v475，此刻输入相同。v476 姿态、云和两份原消息首次不同，v490 车心位置首次不同。基线末姿 (−9.60, −0.96, −90°)，中继三臂末姿 (−8.92, −0.96, −180°)。多出的 14 拍右转和 17 拍倒行使拒发由 726 降至 695 拍，未增加实测。基线 72.7 s 连续静止包含到站确认 1 拍，中继末段静止 69.5 s。
- v475 和 v502 两次派发同一远站意向，各核准近段 150 拍，实走 27、4 拍。两次近段、远站、整路的格数预测依次为 0 / 15 / 41 和 0 / 15 / 48，余段都未下发。v502 和 v506 的原门事件分别对应 (−107, −24, 4) 和 (−103, 0, 4)，地面有支撑但读不到西向分。前者同帧重选，后者为空路径，此后无旧路执行。两次均为中继撤销，路网撤边为 0。可用下方 rolling 单臂查看器放大读格。
- arrival 的第一次同位置、同平移和同预测集两种终姿都需要整路 335 拍、余段 186 拍，第二次只有一个合格项。实际改选终姿 0 次，三中继都未抵达任一切点，切点后对照样本量为 0。无法据此估计保留意向或改姿的效果。上一轮 v580 异常截尾未加入。truncate 的[退出与重启后查锁](../../evidence/exploration/relay_child_results/HOST_TIMING.md)分别记录。原主管 12 月 21 日 03:58 返回时外层仍持锁，12 月 22 日重启后才试取新锁，原锁释放时刻未知。

在 scout_ws 下按序运行 [逐臂原件读取](relay_four_read.py)、[双签收对照](relay_four_join.py)及[制图](relay_four_plot.py)。只做 CPU 离线核对，已交付的压缩核验包也可单独供后两步使用。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/relay_four_read.py
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/relay_four_join.py
nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/relay_four_plot.py
sha256sum --check --quiet evidence/visual/relay120_four.sha256
```

## Tunnel120 仅 rolling 单臂 · 两次尾段缺分与停车

[打开离线复盘](../../evidence/visual/rolling_viewer.html) · [原件核验和逐帧回读](../../evidence/visual/rolling_viewer_audit.json) · [浏览器检查](../../evidence/visual/rolling_viewer_browser.json) · [文件散列](../../evidence/visual/rolling_viewer.sha256) · [生成程序](rolling_viewer_build.py) · [页面](rolling_viewer.html) · [地图交互](rolling_viewer.js) · [离线回归](rolling_viewer_test.mjs)

双击 `evidence/visual/rolling_viewer.html` 即可单独使用。浏览器需支持 DecompressionStream。默认停在 v502 并列出前后两帧。可点“车体”看朝向与倒行，点“读格 A / B”放大窗口边缘，再用左右键单步。关键帧按钮会重置到全景。时间轴分 v474–507 与 v508–1201 两段，也可直接输入版本。滚轮缩放，拖动平移，双击地图复位。原始旗标和执行回执在页末展开。

- 输入仅有[签收的 rolling 单臂](../../evidence/exploration/relay_child_results/ROLLING.md)、[双档原件](/mnt/data/scout_research_20261219/sim77/tunnel120_relay01/rolling/)、该轮冻结运动几何和[两次尾段失分核验](../../evidence/exploration/tail_withdrawal_v2/ROLLING.md)。先核单臂签收和清退散列，逐字节比对两档 1,201 对 HT 与里程，核原局部 Path、动作、导航状态各 1,201 份，执行状态 3,103 份。检查 1,200 个实发间隔和实体回读，终帧未再发令。v1 起递推全任务图并逐帧核对实测、直测、否决与可读分计数。展示裁剪到世界格 X = −308…141、Y = −97…57，原点为仿真世界原点，格距 4 cm。图窗外保留既有地图值，没有用后帧回填。
- 绿线是当前近段原始 Path，蓝线只连 v475 至当前的车心回读。橙色未发尾段来自原始动作串，按冻结格点规则还原，校对终姿及平移格序列散列。撤销时用上一帧原始 Path 去掉已走一步作红褐色近段，点划线为相应旧尾段。两次均核剩余姿态、整段支撑与去重方向检查键。尾段假设车心只解释读格位置，无法当作实际姿态。两次均是同一远站的中继意向失效，非路网撤边。
- v475 确认第七站，14 拍右转后 v489→490 首次倒行。v501→502，A (−107, −24) 回到 HT 窗内，支撑仍在，原近段 123/123 项通过，尾段 185/186 项通过。v502 改选，v504 A 的 fresh 为 1，仍无方向分。v505→506，B (−103, 0) 入窗，原近段 186/186 项通过，尾段 212/213 项通过。两格最后有效原分分别来自 v351、v347，任务图保留到 v501、v505，均约 0.99990463。缺分与低于 0.50 的实数分开，未作碰撞推定。
- v506 收到末次 4 cm 倒行回读，当前 Path 为空，随后 695 个间隔零运动。v475 后实走 0.52 + 0.16 = 0.68 m，未到任一切点。最后一次实测增长为 v307，复盘区间一直是 65,072 格、104.1152 m²。重搜限制与旧词撤销分开。本页无其它臂结果，无未走路段的实测增益或安全结论。

在 scout_ws 下运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/rolling_viewer_build.py` 从原件重建。用 `nice -n 19 ionice -c 3 node tools/inspect_scout/rolling_viewer_test.mjs` 核本机 Chrome 直接打开的结果。回归覆盖全部 728 个展示帧的地图 CRC、读格、实姿、Path 长度和控制，滚轮、拖动、图层、首末边界及六档屏宽。复查交付版本用 `sha256sum --check --quiet evidence/visual/rolling_viewer.sha256`。导出文件可离线使用，生成与测试均不启动 ROS、仿真或 GPU 感知。

## 创新一 · 八方向正驶候选与独立几何盲核

[查看一页中文图](../../evidence/visual/blind_direction.png) · [独立计数与原读格](../../evidence/visual/blind_direction.json) · [逐行核验](blind_direction_run.py) · [绘图](blind_direction_plot.py) · [配对判据](../../evidence/perception/directional_geometry_v1/PAIRING.md) · [独立几何封存](../../evidence/garage/blind_direction_geometry_01/READY_FOR_PERCEPTION.json) · [联接主表](../../evidence/perception/directional_geometry_v1/join/opportunity.csv)

问题是通过支撑检查后，方向分能否额外拦下起姿分离、沿动作才新增的几何干涉。按封存几何明细，逐阶段合并底盘盒和离地 5 mm 以上的四轮圆柱，排除轮地支撑、接地带、参考体和加余量体。支撑另按原任务图的整车扫体、车心和前缘读点检查。看作离线假设，未由此新增动作或控制。仿真网格的静态几何不能替代物理安全标定。

- 以 1 起原行号对齐 [29,224 个匿名查询](../../evidence/perception/directional_geometry_v1/blind/queries.jsonl)、[方向判决](../../evidence/perception/directional_geometry_v1/observations/verdicts.jsonl)、[读格明细](../../evidence/perception/directional_geometry_v1/observations/details.jsonl.gz)、[几何表](../../evidence/garage/blind_direction_geometry_01/actions.csv)、[18,976 条几何明细](../../evidence/garage/blind_direction_geometry_01/details.jsonl.gz)与[正式联接](../../evidence/perception/directional_geometry_v1/join/joined.jsonl.gz)。核八个查询字段、几何编号反向引用、各站八向完整性及方向闭格。用保存的 87,672 门次原始分数复算当前方向、同像素八头均值和同车心八偏移均值。核验引入先验和历史后的布尔判决，并与联接矩阵、机会表、配对表和分组计数比较。没有重新搜索或使用运行中的资料。
- Indoor 12,296 条、Tunnel 16,928 条，起姿干涉共 4,188 条，新增 154 条，全段分离 24,882 条。新增的 37 条 Indoor、117 条 Tunnel 均未获支撑，其中 61 条只有否决格、93 条另有未知格，154 条均含当前硬障。支撑通过后能供方向分识别的新增干涉为零，额外拦截率不估计。同场景、同车心、同向仅取最早帧后，18,976 条中有 98 条新增干涉，仍无通过支撑者。同站、相邻站与重复各帧均有相关性。
- 19,569 条获支撑，含 1,111 条需先验。在保持原先验规则时，926 条因方向分缺失且不能由先验替代而退出，3 条当前分低于 0.50，再因历史低分减少 366 条，剩 18,274 条。原始分缺失不计低分。同车心均值对每个闭格车心读八个偏移位置各自对应的方向分，同像素均值固定在一个前缘像素读全部八头。三类读法均有完整分数且相关格全直接支撑的 13,717 条，原方向和同车心均值全过，同像素均值额外拒绝 17 条。若仅要求全直接支撑且原方向有分，17,096 条中当前方向独过 41 条，同像素均值独过 3 条。两种分母不可混用。
- 图中 #9261 是新增干涉中唯一原方向齐分者。左前轮在一步中新增干涉，支撑已见 5 个否决格和 4 个未知格。#4245 具有完整支撑，两格当前 s4 都高于 0.50，仅历史记忆令其被拒。另在 JSON 保留 #6372，三格当前硬障，四项原方向最低 0.574336，同像素平均最低 0.342864，同车心八偏移缺分。其新增相交仅见加余量体，底盘和四轮始终分离，故未把它当成合并实体新增干涉示例。

在 scout_ws 下运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/blind_direction_plot.py --recheck` 复核原件并重绘。去掉 --recheck 则只按已核 JSON 重绘。

## Indoor detour02 v903 固定车心与固定读格

[打开五列等比例图](../../evidence/visual/heading903_geometry.png) · [原读格、动作与净距复核](../../evidence/visual/heading903_geometry.json) · [绘图与核验程序](heading903_plot.py) · [几何组五个姿态](../../evidence/garage/heading_geometry_01/fixed_centre_01/figure.json) · [几何核验](../../evidence/garage/heading_geometry_01/RESULTS.md) · [感知原样本](../../evidence/perception/heading_sensitivity_v1/v903/)

仅蓝列为仿真实体 v903、v904 两拍和 v905 回读。重读[封存原包](../../evidence/sim/indoor_door_detour02/rejection_cdr.zip)的三份里程和两张原 HT，检查感知选区逐层逐格一致，核原动作、回读和各读分。图中分数统一取 v903。当时启动读格 A 为 (92,393)，沿实际 63.435° 车头投影 0.4825 m 落在 B 格 (88,395)。固定原车心分别查 s1、s2 时，前缘移到不同格，两档都通过。固定 B 再按 45° 和 90° 的格偏移反推，两个起点相隔 379.47 mm。按 45° 格偏移反推时，起姿左后轮和底盘均与场景方块相交。若改用 0.4825 m 连续距离反推，两起点相隔 369.29 mm，45° 起姿底盘仍有 8.634 mm 净距，左后轮仍与方块相交。实际两拍始终有净距，没有发生这项相交，也没有穿门。

各列同一 XY 视窗，图画起姿，表列连续全段最小水平净距。原生东面 x = 2.7088 m。五条直移的 X 均不减，按各高度带的起姿最西角投影到有限东面，独立复核车体、加余量包络、底盘与四轮外接盒的几何距离。原轮圆柱实际相交分类取自几何组，不能由外接盒相交直接推出。余四列为 56.569 mm 的几何假设，未执行。事后场景几何不作为规划输入，亦不构成方向分数的物理标定。

在 scout_ws 下运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/heading903_plot.py`，不用 ROS、GPU 或仿真。

## 十月实录 358 帧双方案离线查看器

[双击入口](../../evidence/visual/oct86_viewer.html) · [同目录数值分块](../../evidence/visual/oct86_layers/) · [核验明细](../../evidence/visual/oct86_viewer_audit.json) · [离线浏览器检查](../../evidence/visual/oct86_viewer_browser.json) · [整套校验和](../../evidence/visual/oct86_viewer.sha256) · [生成程序](oct86_viewer_build.py) · [页面模板](oct86_viewer.html) · [交互逻辑](oct86_viewer.js) · [回归脚本](oct86_viewer_test.mjs)

双击 evidence/visual/oct86_viewer.html。入口约 13.6 MB，旁边的 oct86_layers 目录约 451 MB。拷贝整套时请保留目录名与相对位置。入口单独保存也带有 358 帧旗标、车迹、计划和事件，以及 v19–24 的完整高程和原始八向分。v19 的上一帧 v18 仍需分块。使用支持 DecompressionStream 的新版浏览器，不需要网络、服务、ROS 或 GPU。缺块不会借用其它帧。只有查看器内部的本地脚本需要读取，不需要放宽安全设置。

- 初始停在 v23。点两张方案卡切换当帧路线，点地图固定世界格，选参照帧比较当前与先前，Esc 回到自动定位。v19–24 近景窗口固定，其他时段可改看整张 HT 或全程坐标。时间轴从上至下是原锁定、自动重选、重选方案的前帧提案在当前图上的失效记录。蓝线只到当前位姿，未执行路线按当前和上一帧分色。地图每格 4 cm，北向上，坐标轴等比例。方向格 s0 为东，其余逆时针每 45° 一档。读格来自保存的动作与冻结车模，不由车身落点猜测。对比条按 0–1，显示值四舍五入，展开可读原 float32。
- 原锁定解码[十月封存档](/mnt/data/scout_research_20261219/oct86.dnbiagm2/) 2,148 个 CDR，逐帧核原始头戳、插值包围时间、实姿、六话题散列和三份回执。用冻结版 measured_sweep 递推已驶包络，逐帧比对全任务图的累计实测、有效支撑、否决与有效未驶格数。包络是相邻实录定位之间的保守估计。HT 只画选定时刻的原窗口，历史硬障、有效否决、当前 ob 和已驶独立保留。h 为融合高程，既有高度不自动构成支撑。累计实测、有效支撑和已驶不是互斥分区。
- 自动重选取[安装版逐版记录](../../evidence/navigation/ingress_reselect01/october01.jsonl)中 arms.baseline，校对[逐版配对](../../evidence/navigation/auto_reselect01/paired01.jsonl)和[冻结复验](../../evidence/perception/october_resume.bPRqj6uf/frozen_v2/frames.jsonl)。车迹来自 2026 年 10 月 28 日 17_00_43 实录，位姿按原扫描头戳配准，未逐点去畸变，ENU 首帧平移归零。原锁定为 DDS 存档，自动重选为安装版 Planner 和 Engine 内存回调，不含 DDS 与 RViz。没有换轨迹、控制、到达或安全标定。原放行至签收中位 537.76 ms、P95 为 686.52 ms，明显长于扫描间隔中位 100.13 ms。
- 原方案只有 v20–22 有完整提案。v23 (27, −73) 的 h 仍为 −0.042279858 m，原分变缺失，质量否决使原站停车支撑变为 512 / 513，旧路 36 项方向门均通过。自动重选改锁后同帧得到 36 姿态。v24 旧路在 (9, −52)、(11, −68) 两格缺支撑，新站停车支撑仍完整，新搜索耗尽 Hybrid 预算。v31 解锁，v41 再锁，v43 可在 (−28, −150) 检查 s5 由约 0.87991 降为 0.32753 的前路失效。自动重选 120 帧有提案，其中 117 帧目标不同。21 次改锁和 6 次解锁属于选站事件，前路失效 69 次指换图复读，不等同撤边或改锁。
- 在 scout_ws 下运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/oct86_viewer_build.py` 从封存原件重建。重建只读测量和回调，不运行搜索或传感推理。浮点数按低字节至高字节拆成四组，使用无损 deflate，逐帧解压后比较全部 h 和有效分值的原始位。其余方向值原为 NaN，按本帧掩码标缺失。复核可运行 `nice -n 19 ionice -c 3 node tools/inspect_scout/oct86_viewer_test.mjs` 和 `sha256sum --check --quiet evidence/visual/oct86_viewer.sha256`。离线验证包括 358 帧 CRC、首末、实指针拖动、快速跳转、6 种宽度、只复制入口时缺当前或参照块的提示与恢复。

## Indoor391 自主探索离线查看器

[打开单文件回放](../../evidence/visual/indoor391_viewer.html) · [逐帧原档核验与五次菜单](../../evidence/visual/indoor391_viewer_audit.json) · [浏览器回归记录](../../evidence/visual/indoor391_viewer_browser.json) · [交付散列](../../evidence/visual/indoor391_viewer.sha256) · [生成程序](indoor_viewer_build.py) · [页面模板](indoor_viewer.html) · [选点与曲线](indoor_viewer_explore.js) · [浏览器测试](indoor_viewer_test.mjs)

双击 evidence/visual/indoor391_viewer.html 即可查看，不需安装依赖、联网或启动服务。打开“重选时暂停”可逐站看实际选点。点击右侧原始菜单中的位置回到当次选点，点选地图固定世界格，切换版本查看该格状态。点击“面积曲线”查看累计实测面积，可选叠加同期三组 TARE 交接记录。时间轴、跳转、播放与地图分层沿用 Tunnel 查看器的操作方式，空格播放或暂停，左右键单步，Home / End 到首末。

- 原件为[已签收的 v31b Scout 单臂](/mnt/data/scout_research_20261219/sim77/scout39_v31bpair/)，对应[独立回执与面积核验](../../evidence/visual/indoor391_v31b_pair_path_ticks.json)。逐帧核 391 对消费与旁录 HT、里程字节，核局部 Path、动作、导航状态各 391 份及 785 条执行状态。按原序复建直测、硬障、否决和已驶层，逐帧与导航账计数核对。未保存全局路径、路网或发布版任务图。底图由截至该帧的 HT 和实姿复算。只画原本发布的局部路径和真实回读，不插值执行，也不从后图补早帧。
- v1、22、85、196、314 原菜单每次有 4 个位置，按原顺序标 A 至 D，同址不同朝向分别列出。提名姿态为 8、8、6、7、7，入围首段为 8、4、5、4、6。原选项在提名中的零基序号为 0、0、2、0、4，在入围菜单中为 0、0、1、0、3。入围词从本帧根按原动作复算终姿与控制拍数；另核原菜单散列、派发原词与当帧顺序。表内是当时的含确认预计拍数及视野代理格数。9 个未入围项均为原局部 Hybrid 预算触顶，不能解释为碰撞。后继按单独查询、核准和预算内可排序分列，五次均未选后继。在途保留上一次的原始菜单，不能当作持续重评。
- 车心 v81、整车 v103 离开起点 3 m 固定先验圈。路径方向检查最后一次使用先验为 v12，计划闭格扫体为 v33，实际回读扫体为 v34。关闭先验只影响显示，纯先验始终不计入累计实测面积。原图 391 个时刻、390 个签收间隔共 39.0 s，v22、85、196、314 先确认上站再选点。第五段实走 77 拍，原预计 119 拍。v391 在途，实姿 (12.88,0.40) m，距目标 (14.40,1.88) m 直线约 2.122 m，原剩余路径 2.126 m、39 姿态。末帧保留原始提案，无下一拍执行。已走 15.488 m，其中倒行 3.338 m，累计实测 71,443 格、114.3088 m²。
- 可选同期曲线来自[已签收的四臂对照](../../evidence/visual/indoor391_v31b_four.json)及受其散列约束的三个历史核验件，核每臂 391 点、逐帧时刻、末值及梯形积分。三组使用 TARE 每五扫选点与 Scout 规划控制，上游局部路径在交接动作分歧前已经变化，不能作单因素对照。三组原生 TARE 的两个地形进程均在终帧锁止后异常退出，已全部清退。曲线按各自真实时间，仅显示截至当前帧的样本，不补点或挪开重叠曲线。末帧面积为 Scout 最高，时间积分为同格保留最高。
- 在 scout_ws 下从冻结档复算可运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/indoor_viewer_build.py`。需要本组的原档读取模块和 Tunnel 查看器共享的无损差分函数。可选运行 `nice -n 19 ionice -c 3 node tools/inspect_scout/indoor_viewer_test.mjs`，Linux 上需 Node.js 和本机 Chrome。以独立临时配置及关闭 GPU 的本地浏览器检查 391 帧地图、计划扫体、重选暂停、双向拖动、首末边界、固定格在 v85→196→85 的未驶→已驶→未驶、6 个屏宽和 0 条网络请求。打开流水线生成的 HTML 本身无上述环境依赖。

## Tunnel 主安装 237 帧离线查看器

[打开单文件回放](../../evidence/visual/tunnel_main_viewer.html) · [原包与逐格核验记录](../../evidence/visual/tunnel_main_viewer_audit.json) · [浏览器回归](../../evidence/visual/tunnel_main_viewer_browser.json) · [交付散列](../../evidence/visual/tunnel_main_viewer.sha256) · [生成程序](tunnel_viewer_build.py) · [页面模板](tunnel_viewer.html) · [浏览器测试](tunnel_viewer_test.mjs)

直接双击 evidence/visual/tunnel_main_viewer.html 或拖入浏览器。单文件包含全部显示数据，无联网、无服务、无原档路径依赖。tools 下的模板不含数据。首帧默认暂停，用时间轴拖动，空格播放或暂停，左右键单步，Home / End 到首末。按 v131 后打开“计划扫体”“方向读格”和“跟随近景”，可查看原路线与第 3 站同址的转动读点。可点选世界格固定读数，拖动到其它帧查看支撑变化，再点同格或按 Esc 取消。

- 取自[主安装 Tunnel 封存原档](/mnt/data/scout_research_20261219/tunnel_main_01/)和[原始独立核验](../../evidence/replay/tunnel_main/verified_01.json)。读取并校验 3,074 个 CDR，与[本组原审计](../../evidence/visual/tunnel_main_01.json)逐包和逐路点复核。时间轴按头戳减去首帧 0.1 s，显示 0 至 23.6 s。动画只切换已记录帧，不插值执行或补图。实走 9.113 m，其中倒车 8.993 m。蓝箭头放大最近非零平移方向，原地转向或静止时保留最近一次平移的版本，橙箭头始终为实姿车头。
- v1–236 按序解码原始 HT、里程、实体回执、导航状态、动作、目标、轨迹、局部与全局 Path、两张任务图及 roadmap 六类标记。核 236 个实发运动间隔，每次动作只在下一帧读回后才计入实走。直测、否决、整格先验、历史硬障、已驶和累计实测独立保留。已驶用相邻实姿保守闭格包络累计，与闭环所用规则相同。实姿矩形用于整车离圈判据。v1 的 475 个已驶格全无直测。v1–57 均有部分已驶格在直测之外。原始 observed、untraversed 和重建结果逐格相等，格数也与导航原文吻合。
- v111 首次整车离开固定 3 m 先验圈。v131 首获完整路线，5 个全局姿态在 99 个局部姿态中为第 1、25、49、73、99 个。3 个中间站均有原 roadmap 标记，按当时实姿扫体均为直测未驶。计划扫体 2,693 格，其中已测未驶 2,182 格。v124–130 的全局起终点同位置、朝向不同，保留两个姿态。每帧原动作串和局部路径复算读格及检查数，方向格优先显示有分检查中余量最小的一项，全为先验时显示首个无分检查，未评分不记为低分。v131 的 148 项中，示例格 (−159,39) 读取 s7，原值约 0.999838，门槛 0.65。读格用于解释本档规则，不据此认定倒车物理安全。
- v234 到达终姿，v234–236 为一姿态停车路径，三次静止间隔到 v237 签收。v237 只有 HT、里程和执行回执，未发布导航、路线、路网标记或任务图。查看器清除所有旧计划及方向读点，仅用本帧新观测和实姿递推地图。所得状态与 v236 逐格相等，直测 62,441，已驶 5,468，已测未驶 56,973，否决 1,087，累计实测 62,444 格。
- 固定显示世界格范围 x = −300…136、y = −92…150，格心距 4 cm，横纵同尺度。地图逐帧存变化区间及异或值，正向、反向更新均逐帧核对逐格 SHA-256，浏览器每次定位再核 CRC32。整段可逆，任意跳转只显示所选时刻状态。切换图层只影响配色和可见性。关闭“已驶与轨迹”后底图显示全部直测，当帧读数不变。
- 在 scout_ws 下用 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/tunnel_viewer_build.py` 从封存原件生成。可选运行 `nice -n 19 ionice -c 3 node tools/inspect_scout/tunnel_viewer_test.mjs`。测试需要 Linux 的 Node.js 与本机 Chrome，可用 CHROME_BIN 指定可执行路径。测试使用独立临时配置、禁用 GPU，通过进程管道打开本地 file 页面，无监听服务。对 237 帧逐帧复核，实际指针拖动到 v199 再回 v56，固定世界格 v131→234→131 验证未驶→已驶→未驶，核暂停、停止、首末、层开关、6 个屏宽及 0 条网络请求。直接查看无需运行任何命令。

## Indoor391 两段探索路线中的实测未驶中间站

[主图](../../evidence/visual/indoor391_hubs.png) · [四页原候选、分段逐拍回读和网格](../../evidence/visual/indoor391_hubs.json) · [等比例、范围、文字和散列检查](../../evidence/visual/indoor391_hubs_layout.json) · [核验脚本](indoor391_hubs_run.py) · [绘图脚本](indoor391_hubs_plot.py)

使用[已封存的 Scout 单臂](/mnt/data/scout_research_20261219/sim77/scout39_v31bpair/)与[四法首段原始对照](../../evidence/garage/planar_reference_01/exploration_queries_01/RESULTS.md)。按[登记范围](../../evidence/garage/planar_reference_01/exploration_queries_01/REGISTERED.md)只复核此臂 v1–314 观测，核封存和容器全档散列。原始 HT 与里程计的消费档、旁录档逐字节一致，Path、动作、状态和实体反馈逐戳对齐。四次非启动决策的原始 HT 历史、八向分、否决与回读扫体等均与当次数值页逐格相符。后图没有回填决策页。仅读取已存动作串，不发控制，不重做搜索。其他三法均是同页离线查询，预算单位不同。

- v85 在原提名次序里选第 2 项，v196 为第 0 项，均从 0 起算。v85 的已合格菜单内序号为 1。起始离散根分别为 (72,24,1,0)、(168,0,15,0)，两种规划同段同根、同目标朝向，原终挡约束任意，原路网和完整格 A* 均以前进挡到达。中间站来自原路网返回的 waypoints，并逐个核到原始 Path 的姿态。完整格 A* 的摘要只列起终点，图中虚线按完整动作串恢复，含实际转折。
- 两段依次用到的站心格为 (96,24)、(120,24)、(144,24) 和 (192,0)、(216,−24)、(240,−48)。发令时六格均直测、未被历史实姿闭格扫体扫过。站心格先在 v101、125、149 和 v212、246、270 被车身扫到，车心在 v113、137、161 和 v224、255、279 首次对齐相应站姿。原始 Path 的 101 和 102 个姿态全部依次对齐。到达终姿 v195、313，再各付一拍静止确认至 v196、314。连续 111 和 118 个已签收间隔共 229 拍，实走 4.238 和 4.595 m，均无倒车。完整格 A* 同目标预计 105 和 102 拍，未执行。
- 两段发令时的计划闭格扫体共 2,870 和 3,250 格，均有直测支撑，含 276 和 0 格同时在固定 3 m 先验范围内。扫体用已核版本的 motion.template 第 0 项，含终停，另验读点、车心支撑与方向门。图中橙色小格只在当时直测未驶集合内比较。逐 0.1 s 的 measured_sweep 并集与其重合 2,300 / 2,317 和 2,671 / 2,697 格，差 17 和 26 格。计入当时已驶部分后，两段整个计划扫体各另差 4 格，共 21 和 30 格，均在原转动包络内且与逐拍扫体八邻接。将同一批回读按原始相邻路点合并转动后，扫体逐格等于完整计划。闭格包络是几何估计，不能解释成物理接触、漏跟踪或传感新增。
- 按[四法原账](../../evidence/garage/planar_reference_01/exploration_queries_01/queries.csv)与逐页 JSON 复核。排除 v1 的 8 个启动候选，v22、85、196、314 共提名并查询 8、6、7、7 个姿态，按页去重相加得 16 个位置。原路网、只取已驶中间站、完整格 A*、直接 Hybrid 分别合格 19、4、21、16 个姿态，位置分别为 10、2、12、9。完整格包含所有原路网合格项，另多 v22 项 2 和 v196 项 4。只过滤中间站，目标和路径内地面不受此限制。消融少 15 项，其中 11 项即使把所有已驶格和根都当作末跳出发点，直线距离仍超过该路网 40 格即 1.60 m 的注入半径。两例最近已驶格为 (87,21) 和 (183,−3)，到目标约 3.347 和 3.672 m，原方案最后一跳分别为 1.358 和 0.920 m。余下 4 项仅确认消融图没有连接。该结论限于当前路网规则与这组候选，不推断其他搜索不可达、等算力优势或物理安全。

在 scout_ws 下运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/indoor391_hubs_plot.py --recheck`。去掉 `--recheck` 用图组已存 JSON 重绘。原始来源和哈希、逐拍证据、未重合格坐标、同目标动作串均可从图组 JSON 查验。

## Tunnel v475 停留点可见性与 150 拍限制

[全图及三个同尺度视点](../../evidence/visual/tunnel475_visibility.png) · [逐线结果、世界地图、两条旧候选及逐拍预测](../../evidence/visual/tunnel475_visibility.json) · [图面检查与散列](../../evidence/visual/tunnel475_visibility_layout.json) · [独立复算](visibility475_run.py) · [绘图脚本](visibility475_plot.py)

仅使用[旧截尾仿真](../../evidence/exploration/tunnel120_v31a/interrupted.md)和[原始归档](/mnt/data/scout_research_20261219/sim77/tunnel120_v31a/rate_path_ticks/)。核原容器 SHA-256 后只解码 v1–475 的双档 HT、里程计和相应实体反馈，核账本到 v475 issued 为止，并核该帧发布的 Path、动作、状态。v475 车心 (−9.60, −0.96) m，刚完成上一站的到达确认，未发新路径，实际零动作。后续 105 次拒绝的统计和 v580 截尾来自[已归档的停滞报告](../../evidence/exploration/tunnel120_v31a/interrupted.json)，未参与地图或可见性复算。本轮无 120 s 成绩。没有读入其他实跑组。

- [原放宽复核](../../evidence/exploration/local_visibility475/current.json)与[独立十字形复核](../../evidence/exploration/local_visibility475/independent.json)均与原决策的证据摘要吻合。150 拍扣 1 拍确认，接入 0 拍。核 16 个离散朝向各 4 个运动基元，在每个取整采样点，原扫体模板包含半径 0.37 m 内接圆的 277 格，且相邻采样在各坐标轴最多跨一格。用实测支撑加整格在起点固定 3 m 圈内且未否决的先验做必要支撑检查，允许每拍向八邻格移动，不设朝向、转向和方向门限制。149 拍的连通放宽区域含根 34,592 个格心，全部有实测支撑。地图中绿色只表示这组放宽位置，不代表真实可达或已授权。历史实测去重 65,072 格，当前有效实测支撑 65,070 格，否决集合 1,197 格。
- 按原可见性算法去掉根，34,591 个视点各发 96 条半径 60 格的全周射线，3,320,736 条中 779,285 条被否决截断，2,541,451 条直到半径上限仍全有支撑。故预测未测格为零。另放宽至仅要求十字形 33 格支撑，不作连通筛选并保留根，35,150 个视点中仍无正值。排查范围覆盖原候选名单以外的点。这只解释固定 v475 地图和原代理的预测，移动后真实会测到什么仍未知。
- [原菜单与两条被拒候选](../../evidence/exploration/relay_v1/snapshots.json)在 v475 的原始控制字、[离线首段](../../evidence/exploration/relay_v1/trace.json)的前后缀及其坐标摘要均核对。两条候选经过相同 XY，分别以正挡向东或倒挡朝西结束，地图只画一条。按倒挡方案，14 拍右转、135 拍倒行向东、1 拍确认，切点 (−4.20, −0.96) m，预测新增 0。后续还需 186 拍。整路一次确认共 335 拍，若拆分则多 1 拍。按整路一次确认计，从第 315 拍 (2.12, −0.88) m 才开始预测未测格。沿途不同未测格共 41 个，重算集合与原 path_set_sha256 一致，含远站 (2.88, −0.88) m 可见的 15 个。两条均未派发。名册中 8 个有收益站点的控制拍数下界最小为 327，不能代替已核验候选整路的 335 拍。
- 事后追加距离复核。未测且未被否决、与有效实测支撑共边的世界格有 191 个。所有放宽视点均为 direct，射线遇角点时同时检查两侧，任一侧否决即停，仅两侧都有支撑才进对角格。因此有收益的首个未测格必在这 191 个格内。视点最东列 x = −91，合格未测格最西列 x = 110，在同一行 y = −39 取到等号。格心间距 201 格，视点至最近闭格边界为 200.5 格，即 8.02 m，严格超过 60 格或 120 格。保持 96 个方向并将半径增至 120 格，含根计算 3,320,832 条，1,736,131 条被否决，1,584,701 条沿途全有支撑，未测命中为零。120 格取自 HT 发布半宽，仅是敏感性检查。

在 scout_ws 执行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 19 ionice -c 3 python3 -B tools/inspect_scout/visibility475_plot.py --recheck` 可从原档复算后重绘。去掉 --recheck 可从已核 JSON 重绘。程序不查询新路径，不启动 ROS、GPU 或仿真。

## Indoor276 stdin01 同一已知目标的两次闭环仿真

[共同实驶轨迹和逐次搜索图](../../evidence/visual/indoor276_stdin01.png) · [两组逐版请求、原始路径与共同回读](../../evidence/visual/indoor276_stdin01.json) · [等比例、文字与散列核对](../../evidence/visual/indoor276_stdin01_layout.json) · [原档核验脚本](indoor276_stdin_run.py) · [绘图脚本](indoor276_stdin_plot.py)

按[单独登记](../../evidence/navigation/indoor276_stdin01/registration.json)和[正式复核](../../evidence/navigation/indoor276_stdin01/results01.json)取[直接 Hybrid A* 原档](/mnt/data/scout_research_20261219/sim77_four_v32/indoor276_direct_hybrid_pair01/)及[全格 A* 原档](/mnt/data/scout_research_20261219/sim77_four_v32/indoor276_full_grid_pair01/)，各自与同名加 _consumer 后缀的规划输入目录交叉核对。首次独立验收脚本[误指路径](../../evidence/navigation/indoor276_stdin01/reader_incident.md)，修正读取位置后只复查原档，两组均未重跑。每组 5 个子进程都正常退出，发出中断信号后没有新增回执。每种方法只完成一次同目标任务，不作独立重复或跨场景排名。[早期 baseline 中断](../../evidence/navigation/indoor276_pair01/README.md)和[repair 关停拒验](../../evidence/navigation/indoor276_remaining/README.md)均未纳入。

- 每组 301 帧的 602 份 HT 和里程原文均在旁录与消费端逐字节相符。独立解码局部路径和导航状态，与当帧回执、执行控制及下一步实体回读核对。两组 HT、里程、局部路径的逐帧散列一致，点云仅核记录摘要。两组状态类别、控制字、动作和全部 302 个实体姿态相同，状态中的方法与计数分别保留。v302 仅有里程和回读，无新 HT、规划或控制。
- 世界格边长 4 cm。底图为 v1–301 的 me 并集，共 59,328 格、94.9248 m²，仅表示曾实测。车心在 v83 越过 3 m，按 0.93 × 0.70 m 车身矩形最近点复算，整车在 v97 离圈。回执中计划扫体和回读扫体用先验的末帧分别为 v32、v33。v231 首次给出完整路径，原地左转 21 拍后倒行 48 拍。实驶 11.752935 m，其中倒行 2.715290 m。v300 和 v301 均在目标 (10.56, −2.88) m、朝向 135° 发出零动作。
- 直接搜索请求逐帧累加 direct_search.queries 中的 requests，其他决策为 action_work.requests 扣除维护与直接搜索后的余数。直接 Hybrid A* 与全格 A* 各搜索 10 次，分别请求 832 与 1,380 次。其他决策各 51,865 次，维护各 585 次，后二者逐帧相同。总数含缓存命中，为 53,282 与 53,830 次，其中实际计算 48,119 与 48,856 次。请求量差在 v1 首现，v231 最大，均与直接搜索差额吻合。两组总请求峰值均在 v21。日志中直接查询耗时合计分别约 163.51 与 203.60 ms，规划总耗时分别为 11,751.62 与 11,588.08 ms。计时范围不同，单次观测不能据此给出速度优劣结论。

在 scout_ws 执行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 15 python3 -B tools/inspect_scout/indoor276_stdin_plot.py --recheck` 可复核原件和重绘。去掉 --recheck 可直接从已核 JSON 重绘。

## Tunnel 主安装 32d4079 闭环仿真

[运行主图](../../evidence/visual/tunnel_main_01.png) · [逐帧数据、原始路点、方向检查与逐格集合](../../evidence/visual/tunnel_main_01.json) · [图面核验](../../evidence/visual/tunnel_main_01_layout.json) · [原始回读复核](tunnel_main_run.py) · [绘图脚本](tunnel_main_plot.py)

只使用[本轮主安装原件](/mnt/data/scout_research_20261219/tunnel_main_01/)、[同轮核验](../../evidence/replay/tunnel_main/verified_01.json)、[同轮几何报告](../../evidence/replay/tunnel_main/sweep_01.json)和[主安装清单](../../evidence/replay/october_review/main_02/main.json)。按接收索引核对 3,074 个原始文件的散列，逐帧解析 HT、里程、已观测与未驶图、目标、轨迹、局部和全局路径、状态、动作与执行回执。路网 MarkerArray 仅核原件散列，图中没有用它反推路点。独立旁录反映已发布消息，没有第二套规划输入原档。启动日志确认六个进程正常退出，清退摘要早期正则遗漏 execute_path.py 的条目以原始日志核对。两幅地图横纵均为等比例，近景放大 3 倍。与旧 v32 冻结对比的观测档分开。

- 车心在 v93 首次越过 3 m。按 0.93 × 0.70 m 车体矩形到起点的最近距离，v110 仍在圈内 9.17 mm，v111 已在圈外 44.15 mm。最后一次计划使用先验方向门为 v52，回读扫体最后包含先验为 v54。整车离圈时刻与最后使用先验时刻不同。
- [v131 全局 CDR](/mnt/data/scout_research_20261219/tunnel_main_01/wire/0131_global_path.cdr)直接给出含首尾的 5 个姿态，对应[局部 CDR](/mnt/data/scout_research_20261219/tunnel_main_01/wire/0131_path.cdr)第 1、25、49、73、99 姿。4 段连接均用基元。按[动作原文](/mnt/data/scout_research_20261219/tunnel_main_01/wire/0131_actions.cdr)与每个路点复核，前 72 步倒行 2.88 m，右转 2 个基元后斜向倒行 24 步 1.357645 m。全局各点分别在 v131、155、179、203、234 出现在实体回读中。末 45° 右转用了 7 个控制间隔。局部 99 姿全部按序匹配。
- v131 计划扫体 2,693 个格全部有当帧实测支撑，148 个方向检查均通过，未使用先验。与同帧未驶图相交得 2,182 个已测未驶格，另 511 格已驶。冻结该集合后单独复核 v132–234，离散姿态覆盖 2,169 格，含转动过程的回读扫体覆盖 2,175 格。另 7 格只在计划包络内。这里的扫体为按实姿和保守几何复算的结果，未当作轮胎触地观测。
- 237 个实体时刻，236 个控制间隔，倒车 195、前进 3、原转 35、停稳 3。实驶 9.112935 m，其中倒车 8.992935 m，v66–68 前进 0.120 m。v234 已达标，来源 v234–236 的三个零动作分别读回至 v235–237。末帧有 HT、里程和执行反馈，无新增规划。仿真里程和方向检查不构成 HT 倒行安全标定。上图以 v236 的已观测图展示轨迹，v131 的近景只按 v131 及以前的材料核算。

在 scout_ws 运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 15 python3 -B tools/inspect_scout/tunnel_main_plot.py --recheck` 可复核原件并出图。去掉 --recheck 可直接重绘。

## Indoor391 v31b 四组闭环仿真

[四组主图](../../evidence/visual/indoor391_v31b_four.png) · [数据与输入散列](../../evidence/visual/indoor391_v31b_four.json) · [图面核验](../../evidence/visual/indoor391_v31b_four_layout.json) · [比较脚本](indoor391_v31b_compare.py) · [绘图脚本](indoor391_v31b_four.py)

[预登记](../../evidence/exploration/tare_handoff/four391_v31b.json)、[正式比较结果](../../evidence/sim/foreground_v4/four391_comparison.json)和[清退记录](../../evidence/sim/foreground_v4/final_release.json)的运行顺序、同一场景与四组终态均通过。首帧实姿、点云摘要、HT 及里程原文相同。各组只计一次，未混入早期样本。图上 0 s 对应 v1，39 s 对应 v391。每组 390 次动作与下一次实体回读相符，终帧仅签收。面积取 4 cm 世界格实测并集，梯形积分包含等待。首帧均为 3.8112 m²，没有设覆盖率分母。三组 TARE 每五扫提供路点，四组共用 Scout 的规划、授权与执行。

- 39 s 末 Scout 的实测面积最大，为 114.3088 m²。同格保留的时间积分最高，为 2667.99496 m²·s。名次只描述本次试验。预登记主比较为保留到首次平移减五扫刷新，积分 +14.70944 m²·s，终值 +3.0592 m²。两组到 v235 的实测面积相同，原生局部路径首异 v60，实发控制首异 v235，实体与地图首异 v236。另两对 TARE 的原生局部路径首异 v5，实发控制首异 v10。三对均不满足控制分开前上游几何相同的条件，差距不能单独归因于交接方式。
- [Scout 独立逐帧数据](../../evidence/visual/indoor391_v31b_pair_path_ticks.json) · [原档](/mnt/data/scout_research_20261219/sim77/scout39_v31bpair/) · [回执与终态核对](../../evidence/sim/foreground_v4/indoor391_pair_path_ticks_lifecycle.json)。独立复核了 1,567 项顺序记录、785 条执行反馈和双档 782 份 HT 与里程。390 步均许可，前进 264、原地转动 63、倒车 59、到站静止 4 步。实驶 15.488124 m，倒车 3.337544 m。v22、85、196、314 到站，第五站原估 119 步，余 77 步。v332–390 倒车，截止时距第五站 2.121509 m。24 次后继试算中 9 次核验通过，7 次在预算内，5 次选点均未选用双段路径。没有证据把本组表现归为双段前瞻收益。
- 三组 TARE 启动时各有 4 步等待，386 步获准。各组地形进程的退出异常和封存资格独立核查。四组均已清退，前三组外层返回码 1，Scout 为 0。以下三图保留各自逐帧细节。

- [五扫刷新组轨迹和实测面积](../../evidence/visual/indoor391_v31b_refresh.png) · [逐帧数据](../../evidence/visual/indoor391_v31b_refresh.json) · [图面核验](../../evidence/visual/indoor391_v31b_refresh_layout.json) · [本轮原始档](/mnt/data/scout_research_20261219/sim77/tare39_v31brefresh/) · [清退后复核](../../evidence/sim/foreground_v4/indoor391_refresh_verified.json)
- [同格保留组航向往复](../../evidence/visual/indoor391_v31b_same_lattice.png) · [逐帧数据与尾段分组](../../evidence/visual/indoor391_v31b_same_lattice.json) · [图面核验](../../evidence/visual/indoor391_v31b_same_lattice_layout.json) · [本轮原始档](/mnt/data/scout_research_20261219/sim77/tare39_v31bsame/) · [清退后复核](../../evidence/sim/foreground_v4/indoor391_same_lattice_verified.json)
- [首次平移保留组的三次交接](../../evidence/visual/indoor391_v31b_first_translation.png) · [逐帧数据与交接核对](../../evidence/visual/indoor391_v31b_first_translation.json) · [图面核验](../../evidence/visual/indoor391_v31b_first_translation_layout.json) · [本轮原始档](/mnt/data/scout_research_20261219/sim77/tare39_v31bfirst/) · [清退后复核](../../evidence/sim/foreground_v4/indoor391_first_translation_verified.json)
- [逐包核对脚本](indoor391_v31b_run.py)读取各自的 feedback 封存、轨迹、双档 HT 和里程、wire 状态、路径、控制字与执行反馈。每臂 391 次观测和 390 个控制间隔。以各自 4 cm 地图的 me 世界格并集复算面积，未计入起点 3 m 先验。按原 Path 逐步验算实发动作并核对下一次实体回读。v391 仅签收，无额外运动。
- 原生输入取扫首，Scout 规划采用同一帧的扫尾时间。原生路点按扫描索引、点云摘要和 join 至 issued 的墙钟区间关联。两类地形回执各有 382 帧与扫首相同，另各 9 帧早 1 ns，原始记录保留。每五扫一组，共 78 组，另余一帧。启动路点不入组。原始路点平面坐标沿目标航向回移 0.1725 m 得到换算目标。许可、动作路径所属的组和实际位移分别核查。
- 五扫刷新组 v5 首次许可，v6 首次读回前进 4 cm。v5 与 v10 的原生路点相同，Scout 前缀终点和首控有变。实驶 12.615391 m，倒车 0 m。前四次等候，后 386 次获准。最长连续无平移为 0.9 s，末 0.6 s 原地转动仍未结束。
- 同格保留组 v10、15、20 换用当组许可并继续 v5 路径，共 15 步。实驶 13.247351 m，倒车 0 m。v365–391 车心始终在 (12.16, 2.16) m，26 步均转向。v365、375、385 原路径先转到 45° 才需倒行，实际只转到 56.56° 就被换掉。v370、380 先转到 90° 才需前进，转到即被替换。v390 仅执行一次左转。v368 起 2.3 s 历史实测面积不增长。
- 首次平移保留组 v235–237、v240–241、v345 的 6 次许可使用早期路径，新路点等待与保留路径对应同一批间隔。v237、241、345 分别前进 5.657、6、6 cm，下一帧读回后应用新路点。末段 v381→389 原转 0.8 s，v389、390 发令恢复前进。实驶 12.920050 m，倒车 0 m。
- 三臂各自的仿真终态封存通过。原生规划器退出码 0，两个地形进程在关停时报上下文失效，退出码 −6。所有进程均已回收。未观察到截止后的行为，不将未完成的转动外推为永久停滞。

从 scout_ws 运行[刷新图](indoor391_v31b_plot.py)、[同格保留图](indoor391_v31b_same.py)或[首次平移图](indoor391_v31b_first.py)，去掉 --recheck 可以从对应 JSON 重绘。

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
nice -n 15 python3 -B tools/inspect_scout/indoor391_v31b_four.py --recheck
nice -n 15 python3 -B tools/inspect_scout/indoor391_v31b_plot.py
nice -n 15 python3 -B tools/inspect_scout/indoor391_v31b_same.py
nice -n 15 python3 -B tools/inspect_scout/indoor391_v31b_first.py
sha256sum --check --quiet evidence/visual/figures.sha256
~~~

## Indoor391 第四站的到达朝向与有限出口

[首段、方向读格与首次控制分歧图](../../evidence/visual/indoor391_v196.png) · [复算数据](../../evidence/visual/indoor391_v196.json) · [图面核验](../../evidence/visual/indoor391_v196_layout.json) · [独立核对](indoor391_heading_run.py) · [绘图](indoor391_heading_plot.py)

本项用 [Scout 原档](/mnt/data/scout_research_20261219/sim77/scout39_v31bpair/)及[有限出口诊断](../../evidence/exploration/heading_exit391/README.md)。[诊断登记](../../evidence/exploration/heading_exit391/REGISTERED.md)在观察四组整体结果后、计算出口前制定。[原菜单](../../evidence/exploration/heading_exit391/current/pair_path_ticks.json.gz)与[独立候选核验](../../evidence/exploration/heading_exit391/independent.json.gz)固定后，另作[共同地图检查](../../evidence/exploration/heading_exit391/DECISION_CHECK.md)、[首个不同控制前复核](../../evidence/exploration/heading_exit391/decision_cut.json.gz)和[汇总](../../evidence/exploration/heading_exit391/cut_summary.json)。探索组首次导出因端点几何比较异常[退出](../../evidence/exploration/heading_exit391/decision_initial.log)，空输出不入图。绘图依据最终三例记录，并独立按序读取原 HT，复核 v196、203、218、224 的已给路径、出口可用拍数与预测格集合。未用之后的地图替代共同观测。

- 首段同一有序平移的原菜单配对共 3 组，均非等时抵达。v1、85 第一拍就有分歧，v196 的前 28 拍相同。到各组首次控制必须分开的源图，备选新增可用端点 1 组，新增预测格 0 组。这里只检查原候选及已列出的有限直行出口，不能据此断言不存在弯路。
- v196 从 (6.72, 0) m 指向同一站点 (10.52, −1.92) m，95 次平移位置一致。实发 h15 在 118 拍后以原朝向确认到达。h7 候选计划倒行抵达，需 132 拍，未执行。两条首段和候选出口均不依赖先验。16 个方向排除原路后留 15 个，每种到站朝向各核对已存的 58 条转向及直行串。v196 原朝向的东向短串只差 (284, −48) 的 s0，那里已有实测支撑、v=0、八方向均缺分，未见质量否决或硬障。反向车头倒行读取 (260, −48) 的 s4，得 0.99990463。平移门槛 0.50，转动门槛 0.65。[全串核查](../../evidence/exploration/heading_exit391/full_gates.json.gz)还包括其他无法按时通过的实现。没有将缺分解释为低分，也未推测缺分的根因。
- v196 两个朝向可在同等剩余 18 拍内使用 4、5 个出口，出口预测格并集为 11、15 格。预测按 96 条射线、最长 60 格，扣除首段及起点。互斥出口的并集不能当成一次行驶的收益。v203 原朝向正东短串即可通过，原缺分格 s0 为 0.99905318，双方 7 个出口与 24 个预测格相同。v196 独有的 (289, −30)、(289, −29) 在当时的图外，v201 加入 me，首次 fresh 分别为 v250、234。(285, −75)、(288, −73) 在 v216、218 加入 me 且当帧 fresh。因此到 v218 四格已计入实测历史，到 v224 只两格有新观测。每格状态见[原始数据包复核](../../evidence/exploration/heading_exit391/observed_packet.json)。
- v224 实姿为 (7.68, 0, 0 rad)，下一控制分别为 −0.12、+0.12 rad。原 150 拍余 122，首段尚需 90、104 拍。共同保留 18 拍则出口集合和预测集合完全相同，均为 11 个方向、58 格。按各自余时 32、18 拍则为 15、11 个方向和 62、58 格。备选少方向 3、4、11、12。该图额外 4 格与 v196 的 4 格位置不同。
- 其后仅对照[原执行分支回读](../../evidence/exploration/heading_exit391/real_labels.json)及[事后恢复检查](../../evidence/exploration/heading_exit391/observed_recovery.json)。原方案 v313 到站，v314 确认，之后 10 拍原地右转，v324 发出前进，v325 实体回读向南 4 cm，同期累计实测加 91 格。没有经过正东端点，未执行另一候选，也未向其分配后续反馈。

在 scout_ws 运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 15 python3 -B tools/inspect_scout/indoor391_heading_plot.py --recheck`，使用上节核过的 Scout 逐帧数据。去掉 --recheck 可从独立复算 JSON 重绘。

## 十月原始锁点与离线同帧重选

[同窗地图与 358 帧对照图](../../evidence/visual/oct86_reselect.png) · [逐帧复算与窗口读格](../../evidence/visual/oct86_reselect.json) · [图面核验](../../evidence/visual/oct86_reselect_layout.json) · [复核脚本](oct86_reselect_run.py) · [绘图脚本](oct86_reselect_plot.py)

输入为下节同一[实录封存](/mnt/data/scout_research_20261219/oct86.dnbiagm2/)与感知组的[冻结版结果](../../evidence/perception/october_resume.bPRqj6uf/frozen_v2/frames.jsonl)、[现版结果](../../evidence/perception/october_resume.bPRqj6uf/engine_v2/frames.jsonl)、[两版检查](../../evidence/perception/october_resume.bPRqj6uf/engine_summary_v2.json)、[v23 细目](../../evidence/perception/october_resume.bPRqj6uf/frozen_v2/v23.json)和[五帧窗口](../../evidence/perception/october_resume.bPRqj6uf/frozen_v2/visual_22_26.json)。两份 358 帧记录逐条及散列一致。本图只在 CPU 上解读每帧六话题原件，按序更新 4 cm 格，按已给控制字和路点复核前一帧旧串和当帧路径，未再做搜索、推理或控制。原回放采用首次锁定的自动目标，离线策略只在已锁站的停车包络由全支撑变为缺支撑时触发同帧重选。未用强制数值目标或每帧重新冷启动的结果代替原回放和重选。两者都沿实录位姿，目标变化，不构成同目标到达试验。

- v22 原站支撑 513/513。v23 原站缺 (27, −73) 一格，原回放未给路径。离线选择 (0.96, −1.92) m，朝向 63.435°，得到 1.572275 m、36 姿、35 个动作的替代路径。首符号指原转 0.03364 rad，后一符号才是前进 9.23 cm。无执行。
- v24 用新图复核 v23 的替代路径，1,583 格内 (9, −52)、(11, −68) 受质量否决，无硬障标记且均缺八方向评分。原 85 个实际方向检查全过。两格均在新站停车包络外，新站仍有 513/513 格支撑，未重选。v24 新实姿向新站搜索报 hybrid_budget，返回空路径。原回放仍报原站 unsupported_pose。v25–26 两组均因未知格 (3, −91) 拒绝接入。
- 原站仅 v20–22 有路径。离线策略给出 120 条，其中 117 条前往其他站。27 次触发中 21 次当帧另获路径，4 次接入被拒，2 次没有核验通过的站。复核 120 条已给路径共 210,135 次扫体格和 8,951 次方向检查，计数含帧间重复。下一帧复查失效 69 条，20 条只缺支撑、30 条只有方向分数不足、19 条两者兼有。失效后当帧另有路径 42 次，空路径 27 次。未将通过帧数或面积换算为安全、到达或实时能力。

从 scout_ws 运行 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 15 python3 -B tools/inspect_scout/oct86_reselect_plot.py --recheck`。需要下节的 oct86_replay.json 作为原回放交叉检查。去掉 --recheck 可直接从独立核对结果重绘。

## 十月实车记录的逐帧回放

[同窗原始路径和 v23 目标支撑变化](../../evidence/visual/oct86_replay.png) · [逐帧数据及四个原始地图窗口](../../evidence/visual/oct86_replay.json) · [图面核验](../../evidence/visual/oct86_layout.json) · [独立核对](oct86_run.py) · [绘图](oct86_plot.py)

[封存目录](/mnt/data/scout_research_20261219/oct86.dnbiagm2/)的 [sealed.json](/mnt/data/scout_research_20261219/oct86.dnbiagm2/sealed.json) 绑定了原帧索引、三份回执索引和时间记录。以[原输入头戳与 ENU 插值索引](../../evidence/perception/october_input/first.json)核对 358 帧。对每帧六个 CDR 文件复核散列并解析 HT、里程、局部与全局路径、动作和状态，逐帧比对生产、消费、归档放行时间和同戳确认。另与[感知逐段检查](../../evidence/perception/october_resume.bPRqj6uf/oct86_authorization.json)和[窗口索引](../../evidence/perception/october_resume.bPRqj6uf/oct86_visual_manifest.json)交叉核对。地图按 4 cm 世界格对齐，首帧平移归零。姿态按每次扫描头戳插值，未逐点去畸变。原轨迹长 42.56466 m，未让规划器驱动车辆，无仿真先验、闭环控制或到达证据。

- v20 自动锁定 (0.96, −2.88, −0.463648 rad)。仅 v20–22 通过，局部路径依次为 47、31、34 个姿态。图中蓝线来自 path.cdr，全局路径只有量化接入根与目标两个姿态。
- v22 到 v23 实录车心移动 0.12925 m。**固定旧串换图**，1,364 个支撑格中仅世界格 (27, −73) 受当帧质量否决。这格没有硬障标记，八方向分数全缺，未被原串的方向检查读取。36 个实际方向检查全部通过，最小余量为 0.245629。**当帧新请求**的实际位姿和接入根分别有 489/489、475/475 格支撑，目标包络只剩 512/513。冻结实现先检起终姿，v23 报 unsupported_pose，撤销 1 条边，A* 出队与 Hybrid 调用均为零，路径和动作串均为空。
- 原始头戳跨度 35.69809 s，扫描间隔中位 100.13 ms。按 [timings.jsonl](/mnt/data/scout_research_20261219/oct86.dnbiagm2/timings.jsonl) 和生产端单调时钟复核，release_to_ack 中位 537.76 ms、P95 686.52 ms，排除输入读取、配速和等待上一帧归档。与 summary.json 的 process_to_ack 起点不同。同步回放逐帧等待，未达到采集速度。

## Indoor276 修补组清退失败

[单独失败摘要](../../evidence/visual/indoor276_repair_failure.json) · [核对脚本](indoor276_failed.py) · [原始终态与错误](../../evidence/navigation/indoor276_remaining/repair_failed_exit.json) · [事后诊断](../../evidence/navigation/indoor276_remaining/repair_check01.json) · [原始目录](/mnt/data/scout_research_20261219/sim77_four_v32/indoor276_repair_pair01/)

逐条比对了 307 个决策与其后实体回读，共 308 个实体时刻。末次只有里程回读，未增加规划对。末姿 (10.56, −2.88, 135°) 与目标一致，最后 7 个决策报 at_goal。307 个决策中修补尝试均为 0。关停时规划、感知与 gzserver 分别以 1、1、−9 退出，原驱动与清退程序均返回 1。资源已释放，原批次未获验收，终态成功字段保留空值。直接 Hybrid A* 与全格 A* 未启动，未形成正式配对。运行 `python3 -B tools/inspect_scout/indoor276_failed.py` 可复核原始散列与轨迹，仅生成失败记录。

## Tunnel193 同目标四组闭环仿真

[轨迹、实发动作与维护代价](../../evidence/visual/tunnel193_four.png) · [四组逐帧数据与六对首差异](../../evidence/visual/tunnel193_four.json) · [v131 扫体近景](../../evidence/visual/tunnel193_v131.png) · [逐格与转动核验](../../evidence/visual/tunnel193_v131.json) · [两图布局与散列](../../evidence/visual/tunnel193_layout.json)

[原档根目录](/mnt/data/scout_research_20261219/sim77_four_v32/)下分别读取 tunnel193_{baseline,repair,direct_hybrid,full_grid}_pair01 和同名加 _consumer 的消费端档案。核对 [v32 冻结散列](../../evidence/navigation/four77_v32/seal.json)、[正式报告](../../evidence/navigation/long_pair01/tunnel193_final.json)和[清退记录](../../evidence/navigation/long_pair01/final_release.json)。[独立回执脚本](tunnel193_run.py)逐包比对 1,956 份 HT 和里程原文，解析 978 份局部路径与 978 份状态，从原路径复算控制动作，逐帧核对下一次实体回读。末次实体只保留里程审计及轨迹回读，不增加同戳规划对。点云只比对记录摘要。支撑复算只调用当前与冻结版本同散列的运动几何，未执行搜索、仿真或 ROS。

- 四组均在 (−7.68, 2.88, −π/4) 连续静止两次。基线与修补 235 次控制、原始路径及输入相同，修补尝试为 0。直接 Hybrid A* 在 v28 先发不同动作，v29 观测分开。基线与全格 A* 的路径在 v131 已不同，v131–178 实发相同，v179 分别倒 4 cm 和右转 0.12 rad，v180 观测分开。分开后各自解释。
- 四组最后一次计划方向门使用先验均为 v52。基线、修补、全格的实发扫体在源图上最后用先验为 v53，回读扫体为 v54，车心和整车分别在 v93、v111 首次离开 3 m 圆。直接 Hybrid A* 对应 v60、v61、v125、v143。车体按 0.93 × 0.70 m 矩形计算，规划包络为 0.97 × 0.74 m。方向门计数含逐帧重复检查。
- 启动墙钟包含管线开销。235、273 个控制间隔分别经过 23.5、27.3 s，末戳为 23.6、27.4 s。请求含缓存命中，维护与决策相加为总请求，fresh 是其中的实际计算子集。路网两组各有 1,001,137 次维护请求，占总数 98.89%。各组仅一次，不据此评价吞吐能力或普遍优劣。
- [近景脚本](tunnel193_focus.py)先冻结 v131 的已驶并集和实测支撑，再复算原始 99 姿路径的格及方向检查。与[独立逐格表](../../evidence/garage/long_navigation_review_01/verified/v131_cells.csv)、[原路径分解](../../evidence/garage/long_navigation_review_01/verified/v131_path.json)、[几何汇总](../../evidence/garage/long_navigation_review_01/verified/summary.json)及[连续检查](../../evidence/garage/long_navigation_review_01/continuous.json)相符。2,693 格中 511 格已驶，2,182 格已测未驶。v132–234 的回读依次履行原路径，其间 2,169 格在离散姿态下扫及，另有 6 格只在原地右转中扫及。对 13 个非端点格另用两段直行矩形、2,048 等分转弧中点及最大位移外扩复核。余下 7 格仅属计划保守包络。全局路径未保存原始 CDR，四个连接的端点由局部路径、全局摘要与实姿对齐推得。
- [Indoor276 首轮清退](../../evidence/navigation/indoor276_pair01/final_release.json)只有基线启动。[首轮中断记录](../../evidence/navigation/indoor276_pair01/README.md)止于 268 次回读，无完整封存，不报规划失败、配对或组间差值。

### 离线复核与重绘

从 scout_ws 根目录依次执行以下命令。去掉 --recheck 可从图组 JSON 直接重绘。[四组绘图](tunnel193_plot.py)会一并生成[局部近景](tunnel193_detail.py)。两项复核均只用 CPU。

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
nice -n 15 python3 -B tools/inspect_scout/tunnel193_plot.py --recheck
nice -n 15 python3 -B tools/inspect_scout/oct86_plot.py --recheck
sha256sum --check --quiet evidence/visual/figures.sha256
~~~

## Tunnel120 单步策略的异常截尾

[七次到站、实测面积与 v528 未执行候选](../../evidence/visual/tunnel120_prefix.png) · [逐帧核验](../../evidence/visual/tunnel120_prefix.json) · [图面与散列检查](../../evidence/visual/tunnel120_layout.json) · [原始消息核对](tunnel120_run.py) · [站点与控制周期复算](tunnel120_sites.py) · [制图](tunnel120_plot.py)

[原始归档](/mnt/data/scout_research_20261219/sim77/tunnel120_v31a/rate_path_ticks/)记录到 57.9 s。规划消费与独立旁录各有 580 对同戳 HT、里程，1,160 份消息逐包相符。579 条回执对应 579 个执行间隔，另核对 1,271 条反馈事件。[退出记录](../../evidence/sim/tunnel120_v31a/rate_after.json)与[截尾检查](../../evidence/sim/tunnel120_v31a/prefix_check.json)显示 ExternalShutdownException，原始触发方未记录。v580 有实体回读、HT 和里程，缺本帧授权、终回执与封存。**未补帧、未计 120 秒成绩或组间差值。**

- 七次静止到站读回依次为 v22、63、86、150、254、368、475。车心在 v180、0.93 × 0.70 m 实体在 v198、0.97 × 0.74 m 包络在 v199 首次完全离开起点 3 m 圆。自 v60 起，已驶扫体回执全部有实测支撑。自 v110 起，计划方向门未再使用先验。实走 18.45778 m，含倒行 13.77778 m。
- v307 最后新增 2 格，历史实测并集达到 65,072 格，合 104.1152 m²，之后 27.3 s 未增长。v474 最后平移读回，随后静止确认第七站。v475–579 的 105 次拒绝均为空动作串、空路径，v476–580 均无平移或转向。菜单摘要相同，地图证据摘要逐帧变化。
- v528 的站点 XY 和离散运动下界来自[探索组的同版诊断](../../evidence/exploration/tunnel120_v31a/v528_preview.json)。按当帧之前及当帧的 HT 验算 103 站、74 个未驶站、54,734 个已扫未驶格。站点按距已记录量化车心的阈值分类，格子按直接支撑扣除历次车体扫格，两者口径不同。96 条 2.4 m 射线预测 8 个站有收益。最近一站直距 12.48026 m，150 个控制周期全速直行最多 9 m。
- 对同帧记录的两条未派发路线逐格复核。两串车心轨迹重合，终姿一条朝东正挡、一条朝西倒挡。每串均需平移 312、转向 22、确认 1 个周期，合计 335 个周期，超过上限。目标处预计可见 15 格，沿途并集预计 41 格，均没有实际执行后的新增面积证据。

从 scout_ws 根目录运行以下命令可复核全部原始消息并重绘。去掉 --recheck 可由已保存的逐帧记录重绘。

~~~bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 nice -n 15 python3 -B tools/inspect_scout/tunnel120_plot.py --recheck
sha256sum --check --quiet evidence/visual/figures.sha256
~~~

## Indoor 定点任务 t119 的四种规划器

[同窗轨迹、截停与评分窗口](../../evidence/visual/t119_four.png) · [逐帧动作和读格核验](../../evidence/visual/t119_four.json) · [原始记录复算](t119_run.py) · [制图脚本](t119_plot.py)

本图对应 [four77 冻结组](../../evidence/navigation/four77/seal.json)在 [sim77_four](/mnt/data/scout_research_20261219/sim77_four/) 的四份 `t119_*_first01` 闭环仿真。起点为原点，目标为 (3.20, 0, 0)，单位为 m、m、rad。按每帧 0.1 s 对齐，决策 v 的动作由实体 v+1 读回。每次只执行批准路径的下一步。任务从第一份回读起计时，末帧没有新的决策。该任务是预选的困难样本，不能据此估计总体成功率。

| 规划器 | HT 与里程计对数 / 决策 | 前进步 | 连续预算截停 | 末位 x | 任务时长 |
| --- | ---: | ---: | --- | ---: | ---: |
| baseline | 61 / 61 | 53 | v54–61 | 2.12 m | 6.1 s |
| repair | 61 / 61 | 53 | v54–61 | 2.12 m | 6.1 s |
| full_grid | 63 / 63 | 55 | v56–63 | 2.20 m | 6.3 s |
| direct_hybrid，仅诊断 | 61 / 62 | 54 | v55–62 | 2.16 m | 6.2 s |

- [三份完整记录](../../evidence/navigation/first01/accepted01.json)的共同输入持续到 v54。基线与修补组的实发动作、路径和输入全程一致。修补组 v1–53 的 repair_attempts 为 0，预算截停回执没有这个字段。完整格搜索与基线的路径和实发动作在 v54 首次分开，实体、点云摘要、HT 与里程计在 v55 首次出现差异。[直接 Hybrid](../../evidence/navigation/first01/direct_hybrid02.json)漏存 v13 原始 HT，连续前缀只有 12 帧。该组保留实际路径、动作与位置，未从其他组补帧，缺口后只核局部读格。
- [旧路复核](../../evidence/navigation/first01/reason01.jsonl)与[逐窗观测](../../evidence/perception/t119_first01/windows_blind.json)和原包相符。v54 车心在 2.12 m。世界格 (50,0) 最后一次新测在 v31，2.3 s 后过期。它位于读格 (75,0) 的 51 × 51 评分窗口左侧，窗口内仅该格过期。读格自身仍有实测支撑，s0 从 0.999884 变为无分，最远角超出半径 3 m 的起点先验圆。旧直线路径第 10 步才会读到这里。2.48 → 2.52 m 是离线重验的车心位置。完整格搜索在 v54、v55 两次改选，各仅前进 4 cm。v55、v56 的旧路分别在第 15、23 步读到无分格 (76,−1)、(77,−1)。
- 每个决策最多 16,384 次动作核验请求，包括维护和缓存命中。v54 基线与修补均有 3,790 次维护请求，4,769 次新核验已包含维护中的新核验。达到上限后未提供可执行路径。各臂连续八次拒绝，空路径和零运动均经回读确认，随后提前结束。四臂均未到达，预算限制下不能认定无路。
- 三份完整记录共 161 次前进，按发令时的 HT 与 4 cm 直行扫体独立复算，每一步都至少部分使用先验。各自前四步全部依赖先验，末次前进各有 349 格实测及 145 格由先验支撑。后续回读帧中的 executed_prior_cells 采用更新后的地图，不能替代发令帧的计数。

从 scout_ws 根目录运行以下命令可核验原始记录并重绘。只读取冻结组及原包，使用与冻结清单哈希匹配的本地运动几何函数，没有启动 ROS、仿真、GPU 或规划器。

~~~bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/t119_plot.py
~~~

## 第二份真实记录的方向层与二维均值

[同起同目标路径与方向读格](../../evidence/visual/real198_direction_mean.png) · [控制步与读格明细](../../evidence/visual/real198_direction_mean.json) · [生产 Roadmap 查询记录](../../evidence/navigation/reversibility/case198_01.json) · [离线复核脚本](case198_plot.py)

方向层路径来自第二份真实记录 v198 的原始回放。导航组另行以八向均值离线查询，沿用相同实姿、目标、支撑和缺测掩码、接入动作 `+F+` 与站点端口。图中两条路径都未执行。复核使用 [v198 与 v199 归档](/mnt/data/scout_research_20261219/real86.3mx6dmo1/frames/)中 12 份同帧原始消息，并由本地控制与运动几何函数重算子步。

- 方向层路径 2.16515 m、74 步，均值路径 2.54779 m、95 步，含 0.96167 m 倒行。前 11 步相同，第 12 步原方向右转 0.12 rad，均值路径前进 4 cm。
- 按原方向规则重查均值路径，第 49 步车心为 (−10.96, −7.60) m，前缘格 (−283,−199) 中心为 (−11.32, −7.96) m。该格均值 0.790270，所需 s5 为 0.540527，低于转向门槛 0.65。
- 在 v199 地图上固定旧起点重验，方向层路径按方向、均值规则分别在第 37、44 步未通过。均值路径分别在第 41、52 步未通过。另看 v199 新实姿，实录车心移动约 8.34 cm，原导航撤销 1 条边，预算内未找到新路径。两项检查的起点不同，不能据此判定哪条路线实际更安全。

~~~bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/case198_plot.py
~~~

## Indoor 狭口退离与再次尝试

[两次退离与实际行迹](../../evidence/visual/door_recovery.png) · [指定终姿的前缘格与背墙](../../evidence/visual/door_recovery_gate.png) · [图源核验](../../evidence/visual/recovery_plot.json) · [逐帧动作](../../evidence/visual/recovery_motion.json) · [事后几何](../../evidence/visual/recovery_geometry.json)

[恢复轮](/mnt/data/scout_research_20261219/sim77/indoor_door_recovery01/)有 1,098 次实体回读、1,097 次签收，HT 与里程计原包配对 1,095 帧，缺 v351、v553。连续原包前缀 350 帧，主订阅另缺 v349 的 HT 摘要。[参考轮](/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01/)和恢复轮在 v776 首次发出不同动作，v777 位姿、点云和可核 HT 首异。v776 前共有 774 张可比的同戳 HT，均一致，两个缺口保留为空。

- v776–798 朝南前进 22 步，沿原路退离 0.88 m。v805 首次离开此前全部车心线段，v808 到达预览 `+FFF` 的终点。实际绕到东侧，未穿越狭口。
- v1027–1055 倒行退离 1.12 m。随后批准路径与预览 `−RRR` 只有 `−R` 相同，没有到达预览终点。末姿 (3.32, 15.36, π/2)，距目标 2.380 m，连续八次未找到可核前缀，实际停住且未到达。
- 世界格 (29,421) 是进入指定离散终姿所需的前缘读格，距背墙 7 cm。v655–1097 共 443 帧有实测支撑且 s2 缺分。末帧 51 × 51 窗口有 1,083 个超距格，规则最多允许 260 个。对同版场景网格作事后检查，在回波端点各轴误差不超过 1 cm 的假设下，乐观下界仍有 663 个超距格。几何真值未提供给导航。这一局部必要条件不能推广到物理上无法穿门。

从 scout_ws 根目录执行[绘图脚本](recovery_plot.py)，带 --recheck 会先运行[轨迹复查](recovery_motion.py)及[几何复查](recovery_geometry.py)。省略该选项则核对已保存的摘要并重绘。

~~~bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/recovery_plot.py --recheck
sha256sum --check --quiet evidence/visual/figures.sha256
~~~

## Indoor 39 秒过程诊断

[五扫路点与 Scout 前缀重选](../../evidence/visual/indoor391_pivot.png) · [已封存的组合系统](../../evidence/visual/indoor391_tare.png) · [归档失败的 Scout 过程](../../evidence/visual/indoor391_scout.png) · [图源逐帧核对](../../evidence/visual/indoor391_plot.json) · [原始地图与控制消息](../../evidence/visual/indoor391_map.json) · [五扫输出与实际动作](../../evidence/visual/indoor391_bridge.json)

两轮均有 391 次实体回读，390 个 100 ms 控制间隔。任务时刻按 (v−1) × 0.1 s 计。用 v 的授权匹配 v+1 的实体回读。第 391 帧仅签收，未再发起运动。两张过程图使用相同的世界坐标、横纵比例和时间、面积轴。先验圈半径为 3 m，以 0.93 × 0.70 m 实体矩形到起点的最近距离判定整车越界。按世界坐标将每张 HT 的 me 掩码逐格去重，每格 0.0016 m²，先验不计入实测。两份归档共复核 5,479 条原始 CDR。**正式配对失败，未计算配对积分或末值差。**

- [tare39_01](/mnt/data/scout_research_20261219/sim77/tare39_01/) 使用原版 TARE 每五扫输出的传感器路点，由 Scout 规划和控制。前四步等待，v5 开始平移。v10 首次转向，四步后恢复平移。v230 最后一次平移回读，随后 161 步全为原地转向。v236 最后新增 2 格，之后 15.5 s 没有新增。391 张原始 HT 的历史并集与导航回执逐帧相符。原生规划进程退出码为 0，两个地形进程均为 −6，全部回收。
- v230–390 的 33 批原生局部、全局路径各自保持相同的有序 XYZ。v235 起，两种原始路点间距 3.06 cm，两个前缀终点间距 96 cm。已批准路径按转角逐段展开，正转批首个平移步为第 8 步，反转批为第 6 步。实际 32 批各执行 5 步，最后一批只执行 1 步。上述现象属于本轮组合系统，不能单独归因于上游选点。旧路径余段在当帧地图上的可行性引用[既有核验](../../evidence/exploration/tunnel120/indoor391_residual.json)，本次只复核几何计时，没有执行旧路径或推断后续收益。
- [scout39_01](/mnt/data/scout_research_20261219/sim77/scout39_01/) 缺时间戳 7.7 s 的 v77 原始 HT，任务时刻为 7.6 s。主订阅有该帧的局部统计摘要，不能恢复格位。独立历史并集止于 v76，v77 起均留空。橙色虚线另取 v78 至 v391 的导航累计回执，不跨缺口连线。第 391 帧仅有末次签收，缺 seal.json、closed.json，正式结果为 incomplete。五次选点中前四次有到达记录，最后目标尚差 2.122 m。

从 scout_ws 执行[绘图及交叉核验](indoor391_plot.py)。完整复算会先运行[原始消息读取](indoor391_map.py)和[五扫衔接检查](indoor391_bridge.py)，只读保存的记录。仅重绘可去掉 --recheck。

~~~bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/indoor391_plot.py --recheck
sha256sum --check --quiet evidence/visual/figures.sha256
~~~

## Garage 转向与横坡

[实际轨迹、高程、横滚和支撑](../../evidence/visual/garage_turn.png) · [图源与几何检查](../../evidence/visual/garage_turn.json) · [五话题逐帧复核](../../evidence/visual/turn_wire.json) · [绘图脚本](turn_plot.py) · [原始消息解码](turn_wire.py)

[本轮](../../evidence/garage/turn32x24_01)使用[预先指定的单个终点](../../evidence/garage/turn_protocol_01/manifest.json)，五话题旁路在 `/mnt/data/scout_research_20261219/garage/turn32x24_01/`。从 95 个实体位姿、570 份原始消息和 1,372 个路径位姿复算 94 次控制。没有启动 ROS、GPU 或仿真。

- 第 1→8、56→59、83→87 帧为原地右转，共 14 个间隔，累计右转 90°。第 8→56、59→83、87→95 帧向前平移，水平里程 2.715290、1.073313 和 0.320000 m。前两段朝向分别为 45° 和 26.565°，相对于 +y 下坡方向均超出 15°，归为斜下坡。最后一段沿 +x 等高横坡。未出现沿坡面最陡方向直下后再横坡的组合。
- 实际高程从 3.169198 m 降至 2.980650 m。末姿横滚 −4.492°、俯仰约 0°、航向约 0°。终点平面位置为 (3.20, 2.40) m。第 95 帧完成 4 cm 平移，导航和结束日志同戳确认到达，没有下一帧静止回读。原生网格的[独立姿态核验](../../evidence/garage/turn_protocol_01/independent/native.json)用于复核，不作规划输入。
- 第 1–3、8–11 帧已执行扫体仅用先验，第 4–7、12–31 帧混合使用，第 32–95 帧全部实测。含余量棱柱的八角点按实测姿态投影，第 79 帧完全离开半径 3 m 的先验圆，后续 16 个完整区间的连续判定来自[同档运动审计](../../evidence/garage/turn_protocol_01/independent/motion.json)。末次移动扫体 494 格，终点静态规划 475 格，均有实测支撑。
- 主订阅第 32 帧出现回调逆序，第 37 帧缺 HT 接收时间，[计时审计](../../evidence/garage/turn_protocol_01/console.log)在 3.7 s 失败，常规 released.json 未生成。[事后进程核验](../../evidence/garage/turn_protocol_01/independent/process_check.json)记录五个进程退出。独立旁路与导航各确认 52,005 格，实测 83.208 m²。主订阅从第 38 帧开始持续少 12 格，绝不使用旁路回填主订阅时间。

从 scout_ws 运行以下命令可复核归档与图源。依赖已有的 draw、frontier_plot、sensor_geometry、garage_hits、grade_run、grade_control 和 ingress_wire 等本目录工具。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/turn_plot.py --recheck
```

## Indoor 前沿探索双臂对照

[两臂轨迹、实测面积与证据范围](../../evidence/visual/frontier_compare.png) · [图源和逐帧核验](../../evidence/visual/frontier_compare.json) · [逐帧控制与同步](../../evidence/visual/frontier_run.json) · [面积与 AUC](../../evidence/visual/frontier_area.json) · [选点与后继](../../evidence/visual/frontier_choices.json)

两组冻结试跑位于 [frontier_nearest_ticks](../../evidence/sim/frontier01/frontier_nearest_ticks) 和 [pair_path_ticks](../../evidence/sim/frontier01/pair_path_ticks)，原始大档在 `/mnt/data/scout_research_20261219/sim77/frontier01/`。两组同场景、同起点、100 ms 步长，均记录 390 帧实体和 389 次导航决定。所有进程已清退。冻结说明见 [frontier_77](../../evidence/sim/frontier_77/README.md)。

- 第 22 帧首次选中不同目标，第 27 帧首次发出不同控制，第 28 帧实姿、点云和累计实测面积首次不同。双段组 v389 末面积 113.7536 m²，最近前沿组 75.1808 m²，AUC 差 716.36864 m²·s。差异不能单独归因于后继检查，因为候选提名和排序也同时变化。
- 双段组 24 项后继提案中 9 项通过核验，7 项进入预算排名，最终 0 项成为选中后继。两组末段都未闭合，前沿组 v331 起执行 59 / 73 个周期，双段组 v314 起执行 76 / 119 个周期。未推演剩余路径。
- 最近前沿组 v321 缺独立 HT 摘要，导航与控制器回执仍在，累计实测 64.0656 m² 按回执计入积分。v390 两组均有实体、里程及点云，双段组还收到独立执行状态，未补面积或导航状态。原档无 HT CDR，摘要相同不证明地图逐格相同。

复算入口仅读取原归档，输出图与核验摘要，不运行 ROS、仿真、规划器或 GPU。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/frontier_plot.py
```

## Indoor 狭口倒车进入与停步

[两轮同窗实迹与狭口截面](../../evidence/visual/door_sensor.png) · [地形图和新回波时序](../../evidence/visual/door_sensor_maps.png) · [图源和逐帧读格](../../evidence/visual/door_sensor.json) · [同步与控制](../../evidence/visual/sensor_run.json) · [有限截面和实测并集](../../evidence/visual/sensor_geometry.json) · [原始路径与选点](../../evidence/visual/sensor_actions.json)

旧轮 [probe01](../../evidence/sim/indoor_door_probe01) 与新轮 [sensor01](../../evidence/sim/indoor_door_sensor01/location.json) 共用场景、终点和 100 ms 仿真时钟。[冻结说明](../../evidence/sim/door_sensor_f1d110d/README.md)记录了软件和二进制差异。原始新轮位于 `/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01`，网格取同级 runner 目录。仅作运动学仿真数据的离线核验，场景三角网格用于事后检查。没有验证轮胎接触动力学。

- 两轮第 721 帧改选不同路线，第 725 帧均跳过近零转动。旧轮前进 6 cm，新轮原地右转 0.12 rad。第 726 帧实体、点云载荷、里程和 HT 首次出现差异。新轮 783 份原始 Path 与导航状态逐条核实，含 12,892 个路径位姿。775 次运动均能追溯到前帧许可。
- 新轮车身第 711–732 帧局部伸入后撤出，第 764 帧再次伸入。第 774–775 帧之间车心倒驶跨过入口。第 776 帧抵达探测中间点，车心越线 4.257 cm，车尾伸入 50.757 cm，车头在入口外 42.243 cm。保持姿态沿 +y 平移至车头贴到出口还差 1.42243 m，此量只描述几何位置。整车没有穿出，距最终目标 1.522104 m，航向差 180°。
- 有限截面连续最小侧隙在第一段伸入时出现。车身约 3.88 cm，规划包络约 1.88 cm。末姿分别为 11.88 和 9.88 cm。连续界按相邻回读的直移或原地转向求取，包含分段弦误差。末姿第 776–784 帧保持相同，其中第 777–784 帧为八个静止间隔的回读。
- 第 724 帧的两张 HT 原文字节相同，均新测到 (45,418)。至第 783 帧此格与 (31,360) 仍未获得有效方向分。原探测方案在 (32,354) 的 s6 降至 0.499612，低于 0.50。第 776–783 帧每次拒绝含五项预算耗尽、两项无候选，原回执没有给出唯一原因。第 784 帧无同戳 HT、导航或独立执行状态，不用前帧补齐。实测面积由 783 张 HT 的 me 并集复算，共 58,158 格、93.0528 m²。

从 scout_ws 根目录只读原始归档并核对三份独立报告，重新生成两图与图源。省略 `--recheck` 时仍校验主要归档摘要并读取原始关键帧。入口为 [sensor_plot.py](sensor_plot.py)，另有 [sensor_run.py](sensor_run.py)、[sensor_geometry.py](sensor_geometry.py) 和 [sensor_actions.py](sensor_actions.py)。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/sensor_plot.py --recheck
```

## Garage 接入修复后的双向闭环

[修复前后实际进度、实姿高程和分叉时刻](../../evidence/visual/grade10_repaired.png) · [同戳第 169 帧原始地图与路径](../../evidence/visual/grade10_repaired_maps.png) · [逐帧数据及图源](../../evidence/visual/grade10_repaired.json) · [实姿、同步和控制](../../evidence/visual/ingress_run.json) · [原始 CDR 和执行选点](../../evidence/visual/ingress_wire.json) · [方向、先验与中央区间](../../evidence/visual/ingress_lane.json)

[修后下坡](../../evidence/garage/grade10_down_ingress_01)和[修后上坡](../../evidence/garage/grade10_up_ingress_01)各运行一次，均与同向修前 probe 对照。[冻结预检](../../evidence/garage/ingress_protocol_01/preflight.json)中的 47 项运行文件仅更换了导航接入模块，另加只读订阅，增加了传输记录负荷。[接入补丁](../../evidence/navigation/grade_candidate/stable/ingress.patch)排除控制器会视为已到位的非零短平移动作，并收紧接入终点的一致性检查。图与数字由两组归档独立复核，逐项比对[原始汇总](../../evidence/garage/ingress_protocol_01/report.json)和[释放记录](../../evidence/garage/ingress_protocol_01/released.json)。修前两组 progress 仅用作 5.76 m 停车参照。

| 修后方向 | 同戳回执 | 实际前进 | 水平 / 三维 | 高程变化 | 整车首次离开本端 3 m 先验 | 末帧累计实测面积 |
| --- | --- | --- | --- | ---: | ---: | ---: |
| 下坡 | 251 / 251 | 250 步 | 10.00 / 10.030812 m | −0.785612 m | 8.9 s | 150.2768 m² |
| 上坡 | 251 / 251 | 250 步 | 10.00 / 10.030812 m | +0.785612 m | 9.1 s | 148.8320 m² |

两轮第 251 帧均有到达回执。每步运动由上一帧授权，平面前进 4 cm，命令坡面距离及三维实迹另算。首帧静态车身的 475 格均用先验。第 2–33 帧运动扫体仍含先验，第 34–251 帧每步 494 格均有实测支撑。末帧当前静态包络为 475 格实测，与上一步的运动扫体分别计数。仅第 1–12 帧计划含先验方向检查。[原生中央 2.56 m 区间](../../evidence/garage/ingress_protocol_01/ingress_opposed.json)的 64 条边均有两向运动回读和完整实测支撑，均有前帧授权方向分。上坡第 76 帧的车心按原始浮点值比 3 m 多约 3.7 × 10⁻¹⁰ m，图中统一标注整车越界时刻。

- 下坡内部接入根在第 162 帧先变化。前 169 帧点云、HT 摘要、里程计、执行命令与实姿一致。第 169 帧旧路径为 86 个姿态，开头 `-R+`。新路径为 83 个姿态，82 个动作均前进。第 170 帧旧版原地微转，新版实体水平前进 4 cm，点云和 HT 随之不同。第 251 帧以后旧版多出的 69 个间隔不作配对。
- 上坡接入根在第 67 帧先变化，路径在第 73 帧首异。旧路径开头 `+R-`，28 个姿态。新路径直接前进，25 个姿态。该帧两版中间目标相同。第 73–91 帧的决策对应第 74–92 帧回执，修前选第 4 点，修后选第 1 点，实际均前进。第 81 帧起出现过不同的中间端点。上坡完整 251 帧的命令、实姿、里程计、点云及 HT 摘要都相同，执行回执中的选点序号有 19 次差异。
- 新组只在第 167–173 帧旁录了[下坡](../../evidence/garage/ingress_protocol_01/down_capture)及[上坡](../../evidence/garage/ingress_protocol_01/up_capture)的五类原始 CDR。每向核对 7 张 HT、410 个 Path 姿态、7 份里程计、7 份导航和 14 份执行状态。第 173 帧决策的下一帧回读取自第 174 帧 JSONL。旧版第 169 帧及上坡第 73 帧只引用原路径摘要、动作串和执行回执。地图按原生坐标移置，格距 4 cm，底色取直测支撑格高程 h，未插补。Path 的 z 固定在发布时的实姿高度，沿坡高程取实体回读。
- 每向第 169 帧原路径均有 2,033 格实测支撑，其中 313 格当帧命中。83 个实际方向读格有效，下坡 s2 最低 0.990131，上坡 s6 最低 0.992413，平移门槛 0.50。原七个缺分方向格分别在第 146–152 帧有分，在第 244–250 帧首次用于实际授权的前缘，逐步回读发生在第 245–251 帧。结论限于该原生坡面的运动学仿真。

在 `scout_ws` 下运行。先生成上面引用的修复前四组汇总，然后执行[修后绘图程序](ingress_plot.py)。完整复核使用[逐帧比对](ingress_run.py)、[消息解码](ingress_wire.py)和[实测方向](ingress_lane.py)，只读归档及本机标定，不运行 ROS、GPU、仿真或规划。仅重绘时可省去 `--recheck`。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/grade_four_plot.py
python3 -B tools/inspect_scout/ingress_plot.py --recheck
sha256sum --check --quiet evidence/visual/figures.sha256
```

## Garage 同版四组坡段试验

[四组实迹、中央区间与到达结果](../../evidence/visual/grade10_four.png) · [下坡交替微转和执行器跳点](../../evidence/visual/grade10_pivot.png) · [图中逐帧数据与封存核对](../../evidence/visual/grade10_four.json) · [控制器选点及回读](../../evidence/visual/grade_control.json) · [原生中段与方向格](../../evidence/visual/grade_pair.json)

四轮的独立核验结果已与[仿真汇总](../../evidence/garage/probe_protocol_01/report.json)比对。四轮均使用[冻结版本](../../evidence/garage/probe_protocol_01/pinned/identity.json)，按[四臂计划](../../evidence/garage/probe_protocol_01/four_arm_plan.json)依次运行。[进程释放记录](../../evidence/garage/probe_protocol_01/released.json)与每轮的进程、命令、时间和文件散列一致。每组独立仿真一次，不能估计跨场景成功率。平面进度采用原生 x = 40 m 中心线上沿目标方向的水平 y 位移。四组原生网格扫体抽样与光束检查均未报告异常。此处复核标定、时序、数量、极值、异常标志及散列，未重算全部几何求交或接触动力学。

| 同版归档 | 末帧 | 水平进度 | 余距 | 第 145 帧 | 首次批准完整路线 | 后续平移及到达 |
| --- | ---: | ---: | ---: | --- | --- | --- |
| [下坡 progress](../../evidence/garage/grade10_down_progress_01) | 320 | 5.76 m | 4.24 m | edge_budget | 无 | 随后 175 个间隔静止，未到达 |
| [下坡 probe](../../evidence/garage/grade10_down_probe_01) | 320 | 6.72 m | 3.28 m | measured_hub | 第 169 帧 | 其后 151 个间隔原地微转，未到达 |
| [上坡 progress](../../evidence/garage/grade10_up_progress_01) | 320 | 5.76 m | 4.24 m | edge_budget | 无 | 随后 175 个间隔静止，未到达 |
| [上坡 probe](../../evidence/garage/grade10_up_probe_01) | 251 | 10.00 m | 约 0 m | measured_hub | 第 169 帧 | 第 170 帧前进，后续共 82 步，第 251 帧收到到达回执 |

[下坡策略对照](../../evidence/garage/probe_protocol_01/down_same_version.json)与[上坡策略对照](../../evidence/garage/probe_protocol_01/up_same_version.json)中，同方向前 145 帧的点云、里程计和 HT 散列一致。第 145 帧规划分开，首次实移差见第 146 帧。两向 probe 均采用 24 步、0.96 m 的实测枢纽前缀，扫体有 931 格实测支撑，25 项方向检查有分，未选择专用的 `direction_probe`。第 145 帧直达终点余段所缺的七个方向分在第 146–152 帧逐项有效，首次有效时相应格的 fresh 均为假，不能当成七次新束命中。上坡实际在第 244–250 帧授权、245–251 帧回读的七步中依次用到这些方向格。下坡没有实驶到这些读格对应的位置。

[progress 双向](../../evidence/garage/probe_protocol_01/progress_opposed.json)与[probe 双向](../../evidence/garage/probe_protocol_01/probe_opposed.json)均按原生 y = 42.72–45.28 m 的共同区间核对。两端起点分别为 (40,39) 和 (40,49) m，各轮只使用本端的半径 3 m 先验。图中米色仅示各自起点的先验在中心线上的投影。固定中央区间内实驶扫体与两个起点圆盘均有净空。两种策略在两向都曾观察到 64 条可检查边，其中 progress 实际双向经过 38 条、1.52 m，probe 经过全部 64 条、2.56 m。若单独按两端净空和双前缘判据扩大统计范围，probe 可匹配 71 条、2.84 m，原生 y = 42.52–45.36 m。两种范围的数值不可互换。

### 为何下坡获得完整路线后没有继续平移

第 169 帧下坡 probe 实体的局部 y 为 6.720000000372564 m，量化后的路网格心 y 为 6.72 m。实姿与格心相差约 3.725642 × 10⁻¹⁰ m，超过冻结版接入函数 10⁻¹⁰ m 的位置判据。该量仅是仿真浮点残差。接入动作串为 `-R+`，后接 82 个 `F`。控制器按原始执行回执与实体位姿核对，首点和下一点另有 Path 摘要，其余路点由冻结版本动作几何展开。

1. 第 169 帧到第 170 帧，执行第 1 个动作，原地转约 −1.152375 µrad。导航复核余段后，动作串变为 `R+` 后接 82 个 `F`。
2. 第 170 帧到第 171 帧，倒行点的位置差小于 10 µm，朝向差小于 1 µrad。按冻结控制器规则跳过该点。执行回执记录选中第 2 个动作，实姿回转约 +1.152375 µrad。
3. 复核旧首段 R 时，实姿与该平移段的航向差超过 1 µrad，余段不符合沿用条件。第 171 帧重新规划后，再次得到相同的接入动作。后续逐帧核对相同条件。

第 169–320 帧共 152 次完整路线回执，每次扫体 2,033 格均为实测支撑，84 项方向分均通过，最小余量 0.340525。第 169–319 帧对应 151 个有回读的决策。按实体相邻姿态计算，76 次负转、75 次正转，三维位移均为零，实际转角与命令最大相差 2.67 × 10⁻¹⁵ rad。末帧无下一步回读。上述跳点、余段不匹配原因来自冻结源码判据的离线复核。实际选点序号、源版本、命令、实体位置和朝向均来自归档。方向得分、预算和控制器执行为不同环节。

### 复现四组对照

在 `scout_ws` 运行。绘图程序调用[封存核对](grade_seal.py)、[实姿及回执](grade_control.py)、[前缘与双向轨迹核对](grade_pair.py)和[四组交叉检查](grade_four.py)。需保留本机原始 9 束抽样所用的标定表和归档，不运行规划器、仿真、ROS 或 GPU。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/grade_four_plot.py
sha256sum --check --quiet evidence/visual/figures.sha256
```

## 第二份真实记录的 667 帧固定轨迹回放

[第 198、199 帧同窗地图与方向读点](../../evidence/visual/real667_compare.png) · [全程实录轨迹与三个可接入窗口](../../evidence/visual/real667_windows.png) · [两图读数](../../evidence/visual/real667_compare.json) · [逐帧回执与原始载荷核对](../../evidence/visual/real667_run.json) · [地图核对](../../evidence/visual/real667_grid.json) · [动作、实姿和读点](../../evidence/visual/real667_path.json)

[长回放](../../evidence/perception/real_second_full.vX2DyW3E)使用原包 `rosbag2_2026_09_01-16_38_58`。674 次扫描中前 7 次不在 ENU 里程计可插值范围。逐一核对原序 8–674 的点云载荷散列、静态变换、点云时刻里程计插值、地图与同戳规划回执。帧号从第一个有效扫描起算。667 帧跨度 66.603837 s，实录车心平面折线长 62.756584 m，首尾净移 3.255303 m。全程无起点先验、控制命令或闭环执行。累计实测面积直接引用导航回执，末帧 697.1248 m²。

| 全程状态 | 帧数 | 帧号，含两端 |
| --- | ---: | --- |
| 车底静态支撑完整 | 30 | 198–200、455–458、541–563 |
| 通过接入 | 28 | 198–200、456–458、542–563 |
| 有效路径 | 1 | 198 |
| 搜索预算耗尽 | 2 | 199–200 |
| 目标姿态支撑不足 | 25 | 456–458、542–563 |
| 接入拒绝 | 639 | 1–197、201–455、459–541、564–667 |

前两行是独立判据。后四行是互斥回执。第 198 帧锁定目标 (−10.60, −6.72) m、航向 63.435°，此后目标不变，实录车心最近距目标 1.558226 m。锁定后 25 次目标支撑不足均报世界格 (−273, −175) 障碍。仅第 1、198、199、667 帧保存了完整 HT CDR，不推断其间何时或为何被否决。与[短回放](../../evidence/perception/real_second.ornxDSXJ)前 64 帧的输入、位姿、地图摘要、规划和缺口总数一致。第 46–64 帧有 24 个格次因监听器优先级变化在历史硬障与当帧质量拒绝间改类，原始分类分别保留。

- 第 198 帧 Path 摘要保有首尾、姿态数及长度。按同版动作几何、当帧实姿、接入和原始动作串展开局部路径，得到 46 姿态、2.165145565 m。仅据当帧信息，三点全局路径中点位置可解为 (−11.52, −7.68) m，候选航向有三种。图中不标注中点航向和未知图边端点。使用次帧信息的附条件推断仅列入 `real667_path.json` 的 `retrospective_only`。
- 两帧原始地图中心沿 x、y 分别移动 −2 格。按世界格重叠区裁出 85 × 85 格同窗，每格 4 cm，底色只显示 s1。图上箭头给出实姿朝向，矩形为 0.97 × 0.74 m 的规划包络，阶梯线是第 198 帧整条路径的扫体边界。原地转向不产生平移。方向读点以格号、方向和门槛去重，s0 从 +x 起，每 45° 逆时针递增。
- 第 199 帧时间增加 99.247932 ms，实录车心移动 0.083370829 m。旧扫体 2,061 格在两帧都具备实测支撑，其中当次新增命中分别 266、249 格。116 项方向检查均有分，次帧 30 项低于门槛，计 28 个地面位置、旧动作 19–30。第 19 动作的两个失分读点分别在车心西北和正北。第 199 帧撤销一条已复核的边，新路径为空，回执为 `hybrid_budget`，没有给出每条新候选边的失败原因。
- [源载荷与位姿](real667_run.py)、[原始 GridMap](real667_grid.py) 和[动作串](real667_path.py)分别复算。[绘图程序](real667_plot.py)按时间戳与格号交叉检查，并与[感知侧复核](../../evidence/perception/real_second_full.vX2DyW3E/withdrawal.json)逐项比对。以下命令以只读方式打开原包，普通重绘可省略 `--recheck` 并使用上述三份缓存。只写 visual 内的图和报告。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/real667_plot.py --recheck
sha256sum --check --quiet evidence/visual/figures.sha256
```

## Garage 历史双向 10 m 坡段

[旧版双向行驶、时间线与第 145 帧条带](../../evidence/visual/grade10_history.png) · [图中数据](../../evidence/visual/grade10_history.json) · [独立条带复核](../../evidence/visual/grade_lane.json)

仅对应 [旧下坡](../../evidence/garage/grade10_down_01) 与 [旧上坡](../../evidence/garage/grade10_up_01)。两轮各 320 帧，目标水平距离 10 m，第 145 帧完成最后一次 4 cm 水平位移，同帧导航首次报告 `edge_budget`。余下 175 个回读间隔均静止。两轮平面各走 5.76 m，三维折线约 5.777748 m，距目标均余 4.24 m。原生 y 在 43.24–44.76 m 区间的 38 条边有实驶双向证据，共 1.52 m。两轮都曾观测符合条件的 64 条边单列。

第 145 帧只保留中心条带和 HT 摘要。直行余段的扫体 2,489 格均有直测支撑。107 个前缘方向读点有 100 个通过、7 个缺分。第 100 步要读取距起点 10.24 m 的首个缺分格。离线仅查直线路径，可核至距起点 9.72 m，未实际下发或执行。方向缺分与搜索预算耗尽分别记载，不能据此归为同一个原因。历史版本不作为新版策略之间的对照组。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/grade_lane.py
python3 -B tools/inspect_scout/grade_plot.py
sha256sum --check --quiet evidence/visual/figures.sha256
```

## 冻结三策略的 39 秒探索试验

[实测面积积分、首次排序分歧与完整轨迹](../../evidence/visual/path_ticks.png) · [图中数据与未执行余段](../../evidence/visual/path_ticks.json) · [三组逐帧核对](../../evidence/visual/ticks_run.json) · [两两候选及分歧明细](../../evidence/visual/ticks_fork.json)

这一组仅使用 [path_ticks.AQnGQM55](../../evidence/sim/path_ticks.AQnGQM55) 的三次独立仿真和 [冻结协议](../../evidence/exploration/path_ticks_study/study.json)。按单步、几何近似、核验后继的顺序各运行一次。在 [仿真对照](../../evidence/sim/path_ticks.AQnGQM55/comparison.json) 与 [候选核算](../../evidence/sim/path_ticks.AQnGQM55/mechanism.json) 之外，从每轮 390 帧实体记录和 389 份控制器回执独立核对动作、位姿、点云散列和路线排序。冻结源码包的 89 个文件与清单逐一核对，安装身份使用归档内的校验记录。

三轮下发的首段、回读运动、位姿、点云散列和面积曲线逐帧相同，图上以一条线表示。单步组旁路缺第 48 帧点云和第 64 帧 HT 摘要，核验组缺第 10 帧点云摘要。三组均无控制器回执缺口。面积按累计唯一实测格数乘以 0.0016 m² 计算，未从原始 HT 重建。第 1–389 帧覆盖 38.8 仿真秒，梯形积分均为 2641.30464 m²·s，第 389 帧均为 113.7536 m²。第 390 帧只计实体回读，未外推面积。每组实驶 15.431556 m，倒车 3.280975 m。第 34 帧最后使用先验支撑，第 103 帧整车首次出 3 m 先验圈。

表中数字为预测去重代理格数和预计控制周期数，每周期 100 ms，包含抵达确认。只统计进入排序的方案。单段为三组实际选择，后两列记录当时可选的最佳两段路线，均未获选。

| 决策帧 | 单段 | 几何近似两段 | 核验两段 | 首段执行结果 |
| ---: | ---: | ---: | ---: | --- |
| 1 | 80 / 21 | 无 | 无 | 第 22 帧抵达 |
| 22 | 267 / 63 | 259 / 72 | 267 / 72 | 第 85 帧抵达 |
| 85 | 133 / 111 | 135 / 148 | 135 / 148 | 第 196 帧抵达 |
| 196 | 255 / 118 | 225 / 111 | 224 / 115 | 第 314 帧抵达 |
| 314 | 202 / 119 | 无 | 无 | 已执行 76 个周期，预算结束 |

第 22 帧三组选项排序首次不同，单步、近似、核验分别排序 4、10、8 条路线。核验组的最佳两段与单段同为 267 格，预计多花 0.9 s。三组共用的候选首段与后继提案在全部五次决策时均相同。各组收到 24 项后继提案，几何近似组有 12 条两段路线进入排序。核验组有 9 条通过运动检查，其中 7 条在 150 周期预算内。没有两段方案胜出，无法据此比较后继兑现率。本试验每组只运行一次，不能估计跨场景效果。旧版两策略对照另列于后文。

在 `scout_ws` 根目录执行以下命令。该脚本调用 [时间及运动核对](ticks_run.py) 与 [候选核对](ticks_fork.py)，对每个已下发首段按实际控制上限展开，逐周期复核实迹。虚线只表示第 314 帧计划在回读结束后剩余的部分，未计入里程。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/ticks_plot.py
sha256sum --check --quiet evidence/visual/figures.sha256
```

## 狭口探测与绕行的同窗核验

[预测、实迹与撤回对照图](../../evidence/visual/door_probe.png) · [两轮同窗核算](../../evidence/visual/door_probe.json) · [探测轮动作与方向检查](../../evidence/visual/probe_actions.json) · [探测轮逐帧证据](../../evidence/visual/door_probe01_run.json) · [绕行轮逐帧证据](../../evidence/visual/door_detour02_run.json)

仅比较 [绕行 02](../../evidence/sim/indoor_door_detour02) 和 [探测 01](../../evidence/sim/indoor_door_probe01)。两轮场景、目标和启动参数相符，记录位置与策略参数不同，源码清单有 6 项差异。共同覆盖 943 个实体回读时刻、942 个决策时刻，前 722 对 HT 与里程计原始数据散列相同。探测轮完整保留 947 帧实体回读、946 对同戳原始数据与回执。绕行轮第 372 帧缺旁路点云摘要。两轮分别有 934、938 次运动，均与上帧许可吻合。最后一帧均仅作静止实体回读。

第 719 帧探测轮计划倒行 0.649443 m，净靠近最终目标 0.641076 m，倒行目标为 (1.28, 15.04) m，航向 −90°。计划生效期间，执行器仅原地转动两次，每次 +0.12 rad。第 721 帧改为前往 (3.84, 14.40) m 的绕行计划。结合[原方案逐动作复核](../../evidence/navigation/probe01_first_steps.json)与归档 HT 复算，第 7 个动作在世界格 (32, 354) 的 s6 读数降到 0.499612，低于 0.50。此项与再向前延伸时 (32, 365) 的 s6 缺分分开统计。导航回执未直接写明改选原因。

第 723 帧两轮转角仅差约 1.51e−14 rad，里程计和点云散列已不同。第 724 帧车心相差 6 cm，HT 首次不同。探测轮第 724–725 帧合计倒行 8.944 cm，车心到达原预测的首个平移终点，许可来自新绕行计划。第 725、726 帧计划开头的正转角小于执行器 1e−6 rad 容差，下一帧实体回读均显示向前平移。第 727 帧回到原 XY，航向改变 26.565°。原计划校验的逆向路径没有整段执行。

[狭口几何](../../evidence/sim/door_preflight/geometry.json)只作事后量距。脚本逐帧将旋转车身和规划包络裁剪到有限狭口。另对可能重叠的每个区间，求直移端点和原地转向时各角点沿 +y 的极值，并验证最大点确实落在狭口横向范围内。绕行轮车身在第 724 至 725 帧之间伸入最深，为 18.4571 cm，采样最深 18.3578 cm。探测轮第 725 帧最深 25.5003 cm。第 731、732 帧分别撤清。两轮车心的全部直线段均与狭口不相交。局部重叠不代表碰撞，车身没有通过狭口。侧余量区间引用原始连续核验。

探测轮第 939 帧复核旧余段的 100 项方向检查，60 项缺分，扫体仍有 1,908 格直测支撑。第 939–946 帧每帧 9 项新尝试均报 `hybrid_budget`，绕行轮第 935–942 帧同样耗尽搜索预算。两轮最终均停在 (3.84, 15.36) m，距目标 2.860489 m，无法由此判定物理上无路。

在 `scout_ws` 下运行以下命令。加 `--recheck` 时重新核验两轮全部原始 CDR 并重建逐帧记录，核对动作模板与运行时源码散列。直接运行不带参数的脚本会检查原始数据摘要后读取缓存。无需 ROS、仿真或 GPU。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/probe_plot.py --recheck
sha256sum --check --quiet evidence/visual/figures.sha256
```

## 两份真实记录的接入拒绝

[双包逐帧对照和典型足迹](../../evidence/visual/real_ingress.png) · [逐格证据及来源摘要](../../evidence/visual/real_ingress.json) · [第二包双订阅复核](../../evidence/perception/real_second.liPC4LnS/dual_audit.json)

两包各自采用首帧坐标系，轨迹来自固定实车回放。按每包 64 帧原始注册表的 SHA-256 和时间戳核对，重建已获支撑、当前质量否决、历史硬障与未知，再用静态规划外廓和格子间的分离轴判据独立复算。有效 HT 评分要求 me、ph、v 有效，ob 为假，8 个方向都有有限分值。仅对实际触发门槛的候选读数标低分。接入拒绝不能证明路径碰撞。

- A 包 `16_40_20` 共 40 帧接入拒绝，39 帧因静态支撑，1 帧因短接入。24 帧通过接入检查，其中 4 帧核准路径。第 16 帧有 475 格未知、26 格有支撑但缺分。第 54 帧静态足迹 502 格全有支撑，10 个候选在起始转向时被拒。5 个读到 s2 为 0.596096，1 个读到 s3 为 0.413137，都低于 0.65。另 4 个遇到静态足迹外的质量否决。
- B 包 `16_38_58` 的 64 帧均在静态支撑检查被拒。第 42 帧 497 格中有 432 格可用，64 格当前质量否决，1 格历史硬障。世界格 (−48, −7) 在第 18 帧首见硬障，第 42 帧已有直测，当前 ob 和 hard 均为假，仍保留历史否决。整段有 29 帧同时出现两类否决。主记录器漏存第 42 帧 HT 摘要，独立订阅保留全部 64 张原始格图。里程计核对使用解析位姿，未要求重构报文字节完全相同。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/real_ingress.py
python3 -B tools/inspect_scout/real_ingress_plot.py
```

## 室内狭口的第二次绕行

[入口附近的实驶轨迹与车身重叠图](../../evidence/visual/door_overlap.png) · [裁剪多边形和原始证据](../../evidence/visual/door_overlap.json) · [逐帧归档复核](../../evidence/visual/door_detour02_run.json)

这一页仅使用 [indoor_door_detour02](../../evidence/sim/indoor_door_detour02)。两幅等比例地图分别取自第 719、935 帧同戳 HT，车心轨迹从第 627 帧画至各图时刻。两个时刻目标停车足迹均有 475 格直测，其中 67 格和 18 格本帧新测。按直测和评分掩码以及全部 8 个方向有限值核对，有效评分分别为 0 格和 71 格。无效不按低分处理。上述格数仅描述观测，不能独立判定拒绝原因。

对 943 个回读姿态构造车身和规划外廓，将旋转矩形裁剪到有限狭口。车身在第 711–730 帧局部伸入，第 719 帧朝向 −90°，车尾伸入 6.757 cm，该时刻开口内截面右侧余量 3.88 cm。第 725 帧车角伸入最深，为 18.358 cm。第 731 帧车身完全退回。规划包络第 710–731 帧局部伸入，最深 21.177 cm。逐帧裁剪结果与 [原始重叠记录](../../evidence/sim/indoor_door_detour02/finite_overlap.json) 一致。车心最近仍距入口 39.743 cm。整车横向投影未持续处于边界内，[正式通过检查](../../evidence/sim/indoor_door_detour02/passage.json) 未确认进入或通过。局部重叠表示车身进入狭口的部分面积，不代表碰撞。

车辆在第 719 帧改选右侧观察点，实驶至 (3.84, 14.40) m。第 935–942 帧连续 8 次未核准路径，第 943 帧静止于 (3.84, 15.36) m，航向 180°，距终点 2.860 m。942 对 HT 与里程计记录均有同戳控制器回执，934 次运动均匹配上一帧许可。第 372 帧独立旁路的点云摘要缺失，实体记录仍有点云载荷散列。第 943 帧没有同戳导航和 HT。全话题均齐全的记录共 941 帧。

在 `scout_ws` 根目录执行以下命令。加 `--recheck` 会重新解压并核验全部 942 对原始 CDR。省略时，脚本会核验已有逐帧报告中的文件摘要，再解码用于制图的两帧。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/door_overlap.py --recheck
sha256sum --check evidence/visual/figures.sha256
```

## 室内狭口的首次绕行

[轨迹、入口与路网端点总图](../../evidence/visual/door_compare.png) · [第 45 帧分叉放大图](../../evidence/visual/door_branch.png) · [总图取值](../../evidence/visual/door_compare.json) · [分叉取值](../../evidence/visual/door_branch.json)

这一组仅比较 [基线 01](../../evidence/sim/indoor_door_baseline01) 和 [绕行 01](../../evidence/sim/indoor_door_detour01)。两轮都没有进入狭口或抵达目标。图上的狭口由墙与落地方块形成，入口为从 (0.6479683, 14.79743) 至 (1.7088, 14.79743) m 的线段，出口沿 +y 方向相隔 1 m。最终目标为 (1.16, 16.36) m，航向 +90°。[几何预检](../../evidence/sim/door_preflight/geometry.json) 仅用于事后定位和量距，未计入地图、直测或导航支撑。静态网格记录不验证轮胎动力学。

| 证据 | 可核验内容 |
| --- | --- |
| [逐帧回读](../../evidence/visual/door_runs.json) | 前 45 帧点云负载哈希相同，原始 HT、里程计 CDR 摘要相同。第 45 帧决策不同，第 46 帧朝向与观测分开。共同记录至第 53 帧，车心 XY 一致。第 56 帧是绕行轮首次离开基线停车位置。两轮源码清单存在五项差异。 |
| [基线复核](../../evidence/sim/indoor_door_baseline01/edges_original.json) | 基线第 45 帧的最终目标足迹 475 格均未知。四次朝向连接尝试的 Hybrid A* 均耗尽预算，部分动作有硬障否决。第 45–52 帧均未核准路径，后续无位移。此结果不证明路径不存在。 |
| [入选端点](../../evidence/visual/door_hubs.json) | 绕行 12 次新选点有 2 个先验边界点、1 个观察绕行枢纽、9 个直测枢纽。图中 A 至 J 仅标后两类，均按获选当时的地图核对直测、有效八向评分、历史扫体未覆盖与历史量化车心距离大于 0.7383058 m。A 至 I 后续有对应实体位姿。J 在 (2.88, 9.60) m，末帧未匹配。没有全路网标记坐标，无法定位全部备选枢纽。 |
| [地图逐帧复核](../../evidence/visual/door_grid.json) · [两帧地图](../../evidence/visual/door_grid.npz) | 按时间重建 469 帧世界格。按原始 HT 更新直测、有效否决与实测并集，以 0.97 × 0.74 m 规划包络独立栅格化每步平移和旋转。以当前直测减去历史执行扫体得到未驶格。每帧与导航计数核对，起点先验单独保留。第 469 帧累计实测 69.2304 m²，当前直测未驶 35,353 格。距入口最近的直测格心仍差 1.03743 m，狭口没有直测支撑。 |

第 45 帧的底图不使用后续观测。绿线为第 45–83 帧实际执行的 1.007214 m 倒车段。扫体 1,230 格中有 80 格用到先验。到达 A 时距最终目标增加 0.157 m，累计实测由 21.6976 增至 30.2480 m²。再下一处路网端点 B 在圈外，其选中段仍用到 3 格先验。从第 117 帧到第 469 帧，执行扫体均由直测支撑，包含历史观测。第 133 帧车心首次在 3 m 圈外，第 157 帧整个车身首次出圈，第 159 帧规划包络首次出圈。

**末段记录存在缺项。** [归档诊断](../../evidence/sim/indoor_door_detour01/archival_diagnosis.json) 和 [通过判据](../../evidence/sim/indoor_door_detour01/verdict.json) 区分了实体回读、原始观测对及导航。绕行轮有 483 条实体回读、470 份原始观测对及 470 份留存的导航报告，运行器另计 477 份。第 470 帧有原始对但没有同戳导航，第 475 帧有导航但缺原始对。12 步缺少可独立匹配的前帧许可。末帧仍在倒车，记录触发归档限制后结束。下表为车身矩形至入口线段的最小欧氏距离，不代表可行路径长度。

| 范围 | 车心位置 / m | 车身距入口 / m |
| --- | --- | ---: |
| 基线第 45 帧首次拒绝 | (0, 1.20) | 13.136 |
| 绕行连续完整观察至第 469 帧 | (2.88, 8.96) | 5.435 |
| 第 469 帧授权动作对应的第 470 帧回读 | (2.88, 9.00) | 5.395 |
| 绕行第 483 帧实体回读 | (2.88, 9.52) | 4.882 |

从 `scout_ws` 根目录运行。脚本只读归档的 CDR 压缩包、轨迹、日志、来源摘要与事后几何记录，不启动仿真、ROS 或 GPU。提取的两张分类栅格使用世界索引 [y, x]，左下为最小索引，类别与边界见 `door_grid.json`。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/door_run.py
python3 -B tools/inspect_scout/door_hubs.py
python3 -B tools/inspect_scout/door_grid.py
python3 -B tools/inspect_scout/door_plot.py
python3 -B tools/inspect_scout/door_branch.py
sha256sum --check evidence/visual/figures.sha256
```

## 原生 Garage 下坡 3.60 m

[打开单页对照图](../../evidence/visual/garage_compare.png) · [图中数据和来源摘要](../../evidence/visual/garage_compare.json) · [三次闭环逐帧核验](../../evidence/visual/garage_runs.json) · [逐束端点与探查格](../../evidence/visual/garage_hits.json)

三次运行目标均为 map 下 (0, 3.60) m，航向 +90°。车辆沿 +y 下坡，俯仰 +4.492°。原生场景坐标比 map 多 (40, 39, 0) m。横轴采用仿真时间，轨迹按每帧仿真实体回读绘制。第一帧只扫描，本帧位移由上一帧路径授权。图中 3.60 m 是水平位移，修后三维行程为 3.611092 m。

| 记录 | 输入与结论 |
| --- | --- |
| [首次闭环 01](../../evidence/garage/nav36_01/result.json) | 第 18 帧车心在 0.68 m，目标足迹出现硬障判定，导航清空路径。后续 142 个间隔没有位移，至 16.0 s 仍差 2.92 m。 |
| [复采闭环 02](../../evidence/garage/nav36_02/result.json) | 20 帧的点云负载摘要、里程计位姿、动作和导航状态与 01 前 20 帧一致。01 缺少完整 HT 哈希，图中原版目标网格取自与 02 匹配的离线结果。 |
| [同输入离线重算](../../evidence/perception/nav36_diagnosis.json) | 原版与修后均使用 02 的 20 帧输入。第 18 帧修后仍保留通往 0.80 m 中间点的 0.12 m 短路径。离线重算没有执行动作。 |
| [修后闭环 03](../../evidence/garage/nav36_03/result.json) | 91/91 帧同步。第 18 帧决策首次不同，第 19 帧车心前进至 0.72 m，点云与旧版分开。第 21 帧取得剩余 2.80 m 完整路径。9.1 s 位姿吻合，导航与结束回执均记录 `at_final_goal`。末条执行器状态为 `tracking`，没有独立的 `reached`。 |

首个拒绝格在目标足迹内，地图坐标 (−0.04, 3.88) m。只读解码复采 02 的 929,807 个回波端点，第 1 帧束 498 和 530 落入该格，原始 z 均值 2.862821 m。第 2–20 帧该格没有新端点。第 18 帧 3 × 3 邻域内的 11 束均在其他格。格内端点数按原始落点计算，不能用 `fresh` 或 `me` 替代。第 17 至 18 帧原版 h 保持 2.844466 m，邻域平面更新使法向残差从 −19.9950 降至 −20.1342 mm，低于 −20 mm 门槛。对称格也被判硬障。修后用首批有效回波初始化，门槛不变，首拒格第 18 帧残差为 −1.2471 mm。仅在 `me & v` 下读取 +y 评分，其余标为无效。

[在线与离线对照](../../evidence/perception/nav36_online_offline.json) 中，原版 HT 与 02 的 20 帧匹配，修后 HT 与 03 的前 18 帧匹配。第 19 帧之后，修后离线结果仍沿用 02 的输入，不能接到 03 的轨迹上。[原生网格核验](../../evidence/garage/nav36_02/refusal_geometry.json) 中，首拒格周围 17 × 17 格地面支撑完整，离地 0.5 mm 到 1 m 区间未发现障碍面。

03 的前 32 步有部分先验支撑，后 58 步全部由直测支撑，含历史观测。车心和带 2 cm 水平余量的倾斜车体包络分别在 7.7 s 和 8.9 s 首次完全越出 3 m 先验圈。图中 475 格指目标静态足迹，末步执行扫体为 494 格。[事后扫体记录](../../evidence/garage/nav36_03/sweep.json) 的 270 个区间和 3,252 个地面采样点均无异常标记。脚本核对已有报告与输入摘要，未重做网格求交。结果仅对应这段单坡面运动学仿真，未验证接触动力学、实车安全性或实时性。

在 `scout_ws` 根目录运行以下命令。脚本调用 [闭环核验](garage_run.py) 和 [点云核验](garage_hits.py)，从 SQLite 只读解析复采包的 CDR，再以 NumPy、Pillow 和系统 Noto Sans CJK 字体重绘。无需启动 ROS、仿真或 GPU。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/garage_plot.py
sha256sum --check evidence/visual/figures.sha256
```

## 冻结版本的 39 秒策略对照

先看 [同窗轨迹、面积与倒车里程](../../evidence/visual/policy_compare.png)，再看 [第 62 帧计划和第 87 帧改选](../../evidence/visual/policy_branch.png)。两图对应 [逐帧对照记录](../../evidence/visual/policy_compare.json) 和 [逐动作展开与执行校验](../../evidence/visual/policy_branch.json)。仅使用 `indoor_explorelongrvizrate39` 与 `indoor_explorelongrvizpair39`。两轮按相同冻结构建独立运行，各有 390 个实体回读和 389 个同戳导航记录。脚本核对 [冻结审计](../../evidence/sim/pair_rate_39s/comparison.json) 的检查结果与各输入 SHA-256。旧长程记录未混入此组。

| 记录 | rate 单站 | pair 前瞻 | pair 减 rate |
| --- | ---: | ---: | ---: |
| 38.9 s 累计实测面积 | 99.7792 m² | 94.4000 m² | −5.3792 m² |
| 39.0 s 总行程 | 15.3513 m | 14.3540 m | −0.9973 m |
| 39.0 s 倒车里程 | 13.4213 m | 3.3008 m | −10.1205 m |
| 39.0 s 绝对转角 | 8.2797 rad | 9.1632 rad | +0.8835 rad |

两轮前 62 帧实体位姿与点云负载哈希相同。6.2 s 第四次目标和首动作首次不同，6.3 s 车头朝向、点云哈希与 HT 摘要分开，7.3 s 车心坐标首次不同。两轮各确认到达 6 个目标。39.0 s 时第七段仍在执行，rate 距目标 5.536 m，pair 已抵达指定位置，方向尚差 4.684°。末帧没有同戳导航或 HT，面积不外推。每种策略仅一次短程实验。

第 62 帧从 (0.96, −0.36) m 出发，按 16 个格点方向独立展开两份计划。去除原地转向，rate 的 67 个平移步和 pair 首段加预测后继的 67 个平移步逐点同位。每个对应步车头相差 180°、挡位相反。rate 实驶 3.475290 m，末次平移倒车到 (2.88, 1.92) m，车头 −135°。pair 首段实驶 0.560 m，按 `next_word` 展开的 2.915290 m 预测后继计划以 +45° 前进抵达相同位置。该后继没有下发。第 87 帧实际改选 (2.36, 2.40) m、−90°，与预测位置相差 0.708 m。核验按实际动作次序逐一对照三段已下发计划、路径摘要、实体子步与到达回执。图中挡位取最后一次平移的方向。

同次候选中的近似后继排序在第 62 帧也选出了 pair 的首段。反事实排序未独立执行，不能将分叉单独归因于精确核验。两轮每一步在 `trajectory.jsonl` 中均有与前一导航戳和版本对应的回执。审计器订阅的附加状态存在少量缺项，详见两份 JSON 中的 `diagnostics` 和 `missing_previous_plan_status`。本组未保存原始逐格袋，无法逐位对照全部网络张量。

从 `scout_ws` 根目录运行以下命令，仅重读已落盘的冻结记录。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/policy_compare.py
python3 -B tools/inspect_scout/policy_branch.py
```

## 室内自主探索

[实驶轨迹、选点与实测面积](../../evidence/visual/long_explore.png) · [逐帧记录](../../evidence/visual/long_explore.json) · [越界几何细节](../../evidence/visual/long_cross.png) · [扫体重算](../../evidence/visual/long_cross.json)

以上数据图均来自 [indoor_explorelongrvizcmu01](../../evidence/sim/indoor_explorelongrvizcmu01)。这是一次无预设目标的 Gazebo 运动学闭环。实体位姿取自 `trajectory.jsonl`，用上一帧规划时间与版本核对实际动作，按当前时戳关联 `audit.jsonl` 的 HT、里程、路径、目标与导航回执。另有两张独立的原生 RViz 截图，截取时最近一次实体记录分别在 [13.4 s](../../evidence/sim/indoor_explorelongrvizcmu01/rviz_1797610513412380873.png) 和 [20.0 s](../../evidence/sim/indoor_explorelongrvizcmu01/rviz_1797610566643351949.png)。界面可能滞后，截图不能精确绑定到对应帧。

- 7 次新决策，6 次实体确认到达。按首次决策版本计数，排除 382 次沿用目标的复核。13 次候选后继尝试中有 8 次通过，5 次未通过的单次原因未记录。第 4–6 次入选方案带后继，下一次均另选目标。没有记录到导航失败或失败回退。实体倒车 3.301 m，计入总行程 14.354 m。
- 第 7 个目标在 38.8 s 到达指定位置。39.0 s 时仍在转向，尚差 4.684°，未收到到达回执。面积截至 38.9 s，由 3.8112 增至 94.4000 m²。最后一次实体采样没有同戳 HT 和导航状态。面积按 `measured_m2` 核对 `measured_cells × 0.04²`，没有原始逐格袋可做长程并集复核。先验本身不计入实测，未假设覆盖率分母。
- 执行扫体按当前观测复核上一步。11.3 s 起所有同步回执均显示全由直测支撑，含保留的历史直测。16.2 s 车心越过起点 3 m 圆，18.3 s 整个 0.93 × 0.70 m 车身包络首次在圆外。此时 0.97 × 0.74 m 导航矩形亦已越界，其静态占用的 511 个格中仍有 16 格跨界。第 201 帧静态足迹格完全离圈，第 202 帧执行扫体格才完全离圈。独立几何重算核对了 389 帧的扫体格数，支撑分类取自导航回执。
- 静态网格事后核验见 [sweep.json](../../evidence/sim/indoor_explorelongrvizcmu01/sweep.json)。车辆定高、平面运动，未验证轮胎动力学或碰撞响应。单轮记录不能证明策略收益。

## 同目标对照与短程探索

| 证据图 | 记录与适用范围 |
| --- | --- |
| [3.20 m 同目标](../../evidence/visual/far_compare.png) · [同帧与末帧原始网格](../../evidence/visual/far_grid.png) | `indoor_farwire01` 和 `indoor_farwirecmu01` 的前 54 帧实体位姿与点云负载哈希相同。第 54 帧 t119 在 (3.00, 0.00) m 格失去 +x 评分，直行方案被拒，最终停在 2.12 m。CMU 到达 3.20 m，车心出圈，车尾仍在圈内。前 32 个运动步用到先验，后 48 步全由直测支撑。停车时 475 格均有保留直测，本帧新测 0 格。不能归因于单一参数。 |
| [1.20 m 同目标](../../evidence/visual/indoor_compare.png) · [重跑网格](../../evidence/visual/indoor_grid.png) | `indoor_a01` 在 0.88 m 停车，首次只保存感知摘要。`indoor_raw01` 到达 1.20 m。两轮都在 3 m 先验内，前 23 帧点云负载哈希相同。 |
| [三次选点](../../evidence/visual/exploration_indoor_explorewire01.png) · [分段新增直测](../../evidence/visual/coverage_indoor_explorewire01.png) | `indoor_explorewire01` 的 79 帧原始 `me` 世界格并集逐帧与导航面积一致。首帧 3.8112 m²，三段新增 24.1808、5.8336、2.6592 m²。末次面积 36.4848 m² 在 7.9 s，8.0 s 确认到达第三目标。未尝试后继规划。 |
| [首次无候选](../../evidence/visual/exploration_indoor_explore01.png) · [室内两目标](../../evidence/visual/exploration_indoor_explore02.png) · [隧道两目标](../../evidence/visual/exploration_tunnel_explore02.png) · [隧道三目标](../../evidence/visual/exploration_tunnel_explorewirecmu01.png) | 各次短程尝试单独归档，保留起点未动和成功段。隧道三目标采用 CMU 配置，与室内三目标所用配置不同。 |

### 从归档复现仿真图

在 `scout_ws` 根目录执行。脚本仅使用现有证据，无需启动 ROS 节点、仿真或 GPU。带原始网格的三条命令需要 ROS 2 Humble 的 Python 消息库与相应运行目录下的 `observations/observations_0.db3`，通过 SQLite 只读反序列化，不复制原始包。`far_plot.py` 依赖 `far_grid.py` 生成的网格核验、`evidence/navigation/*_command_check.json` 和 t119 的 `straight_diagnosis.json`。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/long_explore.py
python3 -B tools/inspect_scout/long_cross.py
python3 -B tools/inspect_scout/indoor_plot.py
for trial in indoor_explore01 indoor_explore02 tunnel_explore02 indoor_explorewire01 tunnel_explorewirecmu01
do
  python3 -B tools/inspect_scout/exploration.py "$trial"
done
source /opt/ros/humble/setup.bash
python3 -B tools/inspect_scout/sim_grid.py
python3 -B tools/inspect_scout/far_grid.py
python3 -B tools/inspect_scout/coverage.py
python3 -B tools/inspect_scout/far_plot.py
sha256sum --check evidence/visual/figures.sha256
```

## 真实 rosbag 固定轨迹回放

先看 [第 35–37 帧撤边与重新规划、全部 64 帧状态](../../evidence/visual/registered_changes.png)，再看 [第 35 帧路网及路径](../../evidence/visual/registered_0035.png)、[同帧高程及八方向评分](../../evidence/visual/registered_ht_0035.png) 和 [第 55 帧的四条入选边](../../evidence/visual/registered_0055.png)。这些图由本地归档数组和导航库的输出绘制。它们只验证固定轨迹条件下的离线建图、规划与复核。车辆没有执行图中规划路径，不能据此推断真实安全通过、到达、闭环或任务成功率。图像也不代表 RViz 的实时显示。

## 数据与判据

- 首包 `rosbag2_2026_09_01-16_35_48` 的 [第 20 帧](../../evidence/visual/perception_0020.png) 有 7,962 个直测支撑格、3,534 个有效八向评分格。原始 v 掩码有 12,186 个格不属于直测支撑。实际起姿附近缺测，导航组首次三张图审计均为 unsafe_ingress，未绘制路线。
- 移动包 `rosbag2_2026_09_01-16_40_20` 的主结果来自 `evidence/perception/registered.jsonl` 与同名目录下第 1 至 64 帧，每帧都含 hard 和 fresh。用 scout_navigation.audit.load_packet 和 Engine('auto', sim_prior=False) 按点云时间单向读入，首次找到方案后固定目标位置为 (1.92, 1.92) m，朝向为 0.463647609 rad。每次规划只使用已输入地图和当前或历史位姿。感知侧归档位姿为点云时刻前后两次里程计插值，原始时间区间见 pose_ns。
- [规划记录](../../evidence/visual/registered.jsonl) 保留成功、失败、实测位姿、接入、动作、可停车头、未驶枢纽、带动作的核准边、旧边复核、源数组及导航模块 SHA-256。图上路网只画核准连接，沿实际动作转移展开。多个朝向或挡位的连接可能投影到同一段 XY。纯转向不增加平移长度。
- [独立核验](../../evidence/visual/registered_check.json) 用按世界格动态扩展的 NumPy 布尔数组复算累计直测、历史否决、已观测、评分和窗口更新。逐帧与导航库的集合实现比对，另与导航组 `evidence/navigation/registered_locked.jsonl` 对照。64 帧均一致，排除耗时，枢纽列表单独对照。此项核验不重新计算感知分数。运动接入和扫体复核调用同一导航库的校验函数，尚无独立物理安全验证。
- 图中 map 沿用 ENU 轴向，原点为各自包的首个 base_footprint。两包原点不同。原生数组 [i,j] 对应 x = cx + (120 − i) × 0.04 m，y = cy + (120 − j) × 0.04 m。图面向右 +x，向上 +y。高程相对首帧原点，色标分段线性。所有栅格按整数倍最近邻显示，无插补。
- 八通道按 +x 起逆时针每 45° 排列，只显示 me 与 v 同时为真、分数有限且处于 [0,1] 的格。0.50 用于描述同格方向差异。HT 图表示感知输出，导航另有整车、朝向及历史否决约束。me 为融合窗口内直测支撑，fresh 为当次新增命中的直测子集。导航将 hard 作为持久否决，质量拒绝也可暂时阻止运动。未知和低分使用不同表示。
- 未驶枢纽沿用本次 Roadmap.refresh 的距离判据。枢纽与每个已接收的量化实测车心距离须大于 hypot(0.485, 0.37) + 0.04/√2 + 0.100001 m，约 0.738 m。导航图对有效评分格沿用同一距离分区，仅供观察覆盖，不能替代整车扫体或实驶证明。路网的 16 个朝向来自 lattice.TH，角间距不恒定。
- 旧版 `moving` 不含 hard/fresh。[单张第 48 帧](../../evidence/visual/single_0048.png) 按一个车心判未驶，蓝色位姿线只用于对照。[抽帧顺序版](../../evidence/visual/sequence_0048.png) 按 1、4、8 至 80 输入，第 48 帧是第 13 张。两版第 48 帧路径相同，目标 (0.08, 4.36, π/2)。新 registered 逐帧锁定目标实验第 48 帧为空路径。两组输入和目标不同。

## 本次逐帧结果

| 帧 | 规划长度 | 姿态数 | 核准并采用的有向边 |
| --- | ---: | ---: | --- |
| 35 | 2.13906 m | 53 | 1 条运动基元连接，1 条 Hybrid A* |
| 37 | 1.72122 m | 44 | 1 条运动基元连接 |
| 38 | 1.81028 m | 48 | 1 条运动基元连接 |
| 55 | 4.59720 m | 107 | 3 条运动基元连接，1 条 Hybrid A* |

另有 40 帧接入未通过、16 帧起止姿态缺乏支撑、3 帧未找到可达枢纽、1 帧搜索预算耗尽。每次失败均确认动作与路径清空。第 36 帧旧首边的原地转向扫体涉及世界格 (−0.16, 1.16) m，该格由 me 变为 ob，hard 为假，不能据此声称出现实体障碍。第 37 帧该格仍被拒绝，规划器从回放给出的新位姿重新找到路径。

## 复现

在 scout_ws 根目录执行。使用 Python 3、NumPy、Pillow 和系统 Noto Sans CJK 字体。全程不启动 ROS、仿真、硬件或 GPU。以下命令从已有日志复核并重绘，保留规划日志。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/verify.py
python3 -B tools/inspect_scout/perception.py
python3 -B tools/inspect_scout/registered.py
python3 -B tools/inspect_scout/changes.py
python3 -B tools/inspect_scout/navigation.py
```

如需从归档 NPZ 重新规划，先运行以下命令，再执行上述复核与绘图。它们使用当前磁盘上的导航实现，重写 visual 下同名 JSONL。在保留历史版本的需求下应先复制已有日志。导航开发并行推进，运行时源码哈希见各行 code_sha256。当前实现变动可能改变结果，制图脚本遇到关键序列变化会报错，需按新证据审查标注。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python3 -B tools/inspect_scout/plan.py registered
python3 -B tools/inspect_scout/plan.py single
python3 -B tools/inspect_scout/plan.py sequence
```
