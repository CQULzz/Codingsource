# 返航同帧实屏与十月实录换点

[打开离线对照页](../../../evidence/visual/rviz_03/index.html) · [核对与打包脚本](../../../tools/inspect_scout/closed_runs/rviz03_page.py) · [原件与散列](../../../evidence/visual/rviz_03/sources.json)

两场返航各有两个关键时刻。每个时刻可直接比较 03 跟车和 02 总览。四对画面共核对 48 对原消息摘要。除文字面板外，另有 52 对显示消息与坐标变换摘要一致。单页有独立进程及连续两次相同的地图视口，整张桌面图不要求每个像素相同。两批仅重放已存仿真消息，未再规划或行车。线宽只为分辨图层，不代表实体尺寸、轨迹偏差或安全余量。

| 场景 | 03 跟车 | 02 总览 | 当帧含义 |
|---|---|---|---|
| 室内 v301 | [跟车原图](../../../evidence/visual/rviz_03/full_indoor_v301.png) | [总览原图](../../../evidence/visual/rviz_03/compact_indoor_v301.png) | 任务 30.0 s，头戳 30.1 s。核准计划长 11.00 m，首动作倒车，距家 10.38 m。 |
| 室内 v380 | [跟车原图](../../../evidence/visual/rviz_03/full_indoor_v380.png) | [总览原图](../../../evidence/visual/rviz_03/compact_indoor_v380.png) | 当图撤销两条边，新 Path 为空。距家 8.67 m。上一拍跟踪回执不允许继续沿旧路行驶。 |
| 隧道 v301 | [跟车原图](../../../evidence/visual/rviz_03/full_tunnel_v301.png) | [总览原图](../../../evidence/visual/rviz_03/compact_tunnel_v301.png) | 首动作前进，计划长 8.16 m，距家 7.61 m。 |
| 隧道 v515 | [跟车原图](../../../evidence/visual/rviz_03/full_tunnel_v515.png) | [总览原图](../../../evidence/visual/rviz_03/compact_tunnel_v515.png) | 任务 51.4 s，头戳 51.5 s。初姿已确认，末次静止，路径只含单姿。 |

[02 失败判定](../../../evidence/replay/private_overview_release_02/diagnosis_01/README.md)保留四个成功总览、一个失败跟车页和三个未运行跟车页。失败尝试第 45 张只能作诊断。旧跟车配置的轨迹线宽为 0.04 m，在室内 v301 上紫色标记命中 0/38。03 的跟车配置只将该线加宽至 0.13 m，命中 38/38。四张跟车图均通过，检查顺序为第 4–5、5–6、5–6、4–5 次。03 的[原审核](../../../evidence/replay/private_overview_release_03/audit_01.json)与[退出记录](../../../evidence/replay/private_overview_release_03/overview03_release_01.json)单列，不能补写 02 为整批通过。

[十月 08 换点前](../../../evidence/visual/rviz_03/goal08_before.png)与[换点后](../../../evidence/visual/rviz_03/goal08_after.png)共用第 41 版实录位姿和图戳 1793178056064023972 ns。目标请求戳为 1798009337342471099 ns。原生 RViz 产生一次请求，人工接管成立。原计划 19 姿，换点重算返回 unsafe_egress，0 姿，无车辆执行。见[独立记录](../../../evidence/replay/private_release_08/goal08_release_01.json)。[07 等待超时](../../../evidence/replay/private_release_07/timeout_01/README.md)只有初屏，无输入、重算或终屏。

## 本机复算和收录

从 scout_ws 运行。脚本只用 Python 3.10 以上标准库。检查本机 evidence/replay 中的七份签收文件，以及 /mnt/data/scout_research_20261219 下的 review02_private_overview_02、review02_private_overview_03、review02_private_goal_07、review02_private_goal_08。核对原件摘要、同戳配对与原生目标消息，在 evidence/visual/rviz_03 生成静态页、12 份 PNG 原字节副本及复核清单。离线页面不需 JavaScript、服务或 ROS。页面与图片同目录，可整目录搬移，跨项目的复核链接需保留本机工作区。

~~~bash
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/closed_runs/rviz03_page.py
(cd evidence/visual/rviz_03 && sha256sum -c --quiet SHA256SUMS)
~~~

另有两套互相独立的闭环图证。[Tunnel 最长可停近段](../../../evidence/visual/tunnel_longest/README.md)用 longest_read.py 和 longest_plot.py。[Indoor Short26](../../../evidence/visual/short26/README.md)用 short26_read.py 和 short26_plot.py。四件工具复用已跟踪的 tail_read.py、plot_common.py，以及上级 sensor_run.py、door_run.py、real667_run.py。原始记录和本机签收文件不随 Git 分发。读者与绘图脚本都不引入 return20_layout.py。两项均可按各自 README 校验已有产物，重读原件仅在需要重建时进行。
