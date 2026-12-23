# 十月 v41 原生换点对照

[直接打开对照页](../../../evidence/visual/goal09/index.html) · [逐点数据与原图散列](../../../evidence/visual/goal09/sources.json) · [独立读者](../../../tools/inspect_scout/closed_runs/goal09_page.py) · [页面源件](../../../tools/inspect_scout/closed_runs/goal09.html)

两轮均在实录 v41 原生点拖一次，解除自动锁定后重算一次。主安装 09 签发较短路线，独立安装 08 拒发。两轮没有车辆执行。两次目标不同，不能据此评价安装优劣，也不能把计划长度变化用作效率证据。实际记录是旧实录前 41 对 HT 和里程驱动的两次新规划，未重跑上游点云或 HT 推理。原十月包自带的旧 Path 未用作这两次的输出。

| 原始窗口 | 目标 XY，m | 首次或重算 | 状态 |
|---|---|---|---|
| [09 初屏](../../../evidence/visual/goal09/09_before.png) | −0.96, −5.76 | 初算 | 19 姿，1.10335 m |
| [09 换点](../../../evidence/visual/goal09/09_after.png) | −0.57813048, −5.57410574 | 重算 1 | 17 姿，0.67911 m |
| [08 初屏](../../../evidence/visual/goal09/08_before.png) | −0.96, −5.76 | 初算 | 19 姿，1.10335 m |
| [08 换点](../../../evidence/visual/goal09/08_after.png) | −0.63966918, −5.60487509 | 重算 1 | 无核准路线，0 姿 |

## 图、动作和读数

09 两条 Path 以及前后实录轨迹由现场回调重新序列化。读者使用 CDR 小端布局核对所有姿态的 map 头戳，按平面四元数航向与 XY 复核两条路的起点、终点和长度。轨迹 CDR 前后字节相同，41 个姿态逐点与原始里程核对。前 14 个路径姿态完全相同。09 新目标在原路中段附近，预先选定，末段接入为左转、前进 2.29714 cm、右转。此为计划，未执行。08 未留存这两类 CDR，使用原生目标 CDR、现场输出、状态与独立签收，没有重建旧路径。末姿接入的最后一次拒绝包含质量否决的可能，不能推出碰撞。

两份 goal.cdr 都是直接收到的目标消息。图戳和计划戳均为 1793178056064023972 ns，各轮请求戳分别为 1798010602493531882 ns、1798009337342471099 ns。原点拖工具在两场各有一条 Setting goal pose 记录，规划日志各有 41 次初算和第 41 版的一次重算。两份人工目标相隔 6.88024 cm。屏幕向右为 +X、向上为 +Y，车心为 (829, 412) 像素，比例为 65 像素每米。09 与 08 的目标像素分别为 (799, 430) 和 (795, 432)。箭头根部标目标位置，尖端为朝向示意。

四张图片均为原字节副本。三张主图采用统一 CSS 视窗，车身窗以 (720, 349) 为左上角，宽高 183.4 × 120.4 原始像素。细节窗为 (730, 382)，宽高 131 × 86。窗口外比例尺分别对应 20 cm 或整图的 1 m。浏览器放大不会增加原始分辨率。两份初屏状态仅计算耗时不同，原地图视口仍有 5 像素不同。主图使用 09 初屏。原屏 [768, 830) × [408, 447) 像素内，计划色 RGB (255, 248, 225) 在 09 初算、09 重算、08 重算分别有 169、78、0 个像素。此计数只用于检查图层可见性，路程取自原消息与状态。

## 复算与来源

在本机完整证据工作区，从 scout_ws 根目录执行。需 Python 3.10 以上和 Pillow。程序只读归档，不连接 ROS、显示器、GPU 或网络。输出仅限 evidence/visual/goal09。双击查看只需同目录页面与四张原图，返回首页和跨目录复核链接依赖完整工作区。原始包与产物不随 Git 分发。

~~~bash
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/closed_runs/goal09_page.py
(cd evidence/visual/goal09 && sha256sum -c --quiet SHA256SUMS)
~~~

[09 主装签收](../../../evidence/replay/private_release_09/review_01/README.md) · [09 点位预选](../../../evidence/replay/private_goal_09_plan_01/README.md) · [08 独立签收](../../../evidence/replay/private_release_08/review_01/README.md) · [07 等待超时](../../../evidence/replay/private_release_07/timeout_01/README.md) · [此前归档原屏](../../../evidence/visual/rviz_03/index.html)

原件位于 /mnt/data/scout_research_20261219 下的 review02_private_goal_09、review02_private_goal_08 和 oct86.dnbiagm2。读者固定两份退出审计和两份逐点独立签收，校验目标、状态、日志、图像及 09 重序列化消息的 SHA-256。另按原始十月包封存索引校验前 41 对 HT 和里程。08 与 09 两份初图均保留，旧 rviz_03 目录无需重写。
