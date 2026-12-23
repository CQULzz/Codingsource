# 已封存任务的离线读者

[六专题入口](../../../evidence/visual/index.html) · [Indoor 两轮同戳对照](../../../evidence/visual/return380_prep/detour_rviz.html) · [Indoor 证据说明](../../../evidence/visual/return380_prep/DETOUR.md) · [Tunnel 尾段三组](../../../evidence/visual/tail_three_prep/README.md)

Git 不含本机 evidence 和 NVMe 原件。浏览演示请保留完整的本机证据目录。程序依赖 Python 3、NumPy、Pillow、Noto Sans CJK 与上级工具目录中的已有离线 CDR 读者。默认本机 NVMe 根为 `/mnt/data/scout_research_20261219/`，按封存原路径核对输入。不得用优化开关关闭断言。无需 ROS、GPU、网络或仿真。下面均从 scout_ws 根目录执行。

## 六法实走、三轮返航与探索交叉对照

- [隧道专题](../../../evidence/visual/index.html#paths)的首图是主安装 237 帧演示。下方的 [Tunnel193 六法总图](../../../evidence/visual/tunnel193_six/six.png)和[转向近景](../../../evidence/visual/tunnel193_six/six_detail.png)来自另批同起点、同目标的六次闭环，各方法一次。[浏览器复算说明](../../../evidence/visual/tunnel193_six/guide.html)将实控拍数 × 0.1 秒和包含启动、等待的整轮墙钟分列。近景图没有分段墙钟。二维均值加入路径简化后，转动由 231 拍降为 41 拍，另查 5,934 对点，后处理读格由 528 增至 75,540 次。保留原 v32 两次静止的到达判据，原档没有独立控制器终锁或六话题终签。
- [six_read.py](six_read.py)复核 sim77_four_v32 和 sim77_planar_pair01 两个原档根、消费端索引及签收，输出 six.json。[six_plot.py](six_plot.py)生成两图和等比例检查。[six_page.py](six_page.py)生成只含本地文字、表格和相对链接的 guide.html。文件位于 [tunnel193_six](../../../evidence/visual/tunnel193_six/README.md)。已有六法 JSON 和两张原图时只执行最后一步即可。
- [三轮返航](../../../evidence/visual/pivot391_prep/README.md)按 [pivot_three_read.py](pivot_three_read.py)、[pivot_three_plot.py](pivot_three_plot.py)、[pivot_three_page.py](pivot_three_page.py) 顺序核对原件，生成实走图、时序凭证和七张原始 RViz 图的对照页。依赖已核两轮缓存 detour_data.json 和 rviz_sources.json。三轮中仅绕行版返抵初姿，原地重观版接管后再次停住。
- [Indoor 391 四组探索](../../../evidence/visual/cross391_prep/README.md)依次用 [cross_read.py](cross_read.py)、[cross_join.py](cross_join.py)、[cross_plot.py](cross_plot.py) 完成逐臂读档、正式联表复核和主图、机制图。选择策略和求解器交叉，区分查询代价和整轮开销。输出目录为 evidence/visual/cross391_prep。

完整重读会刷新对应的可视化输出。仅验收现有文件可直接执行下方的散列校验。

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
for prog in six_read six_plot six_page
do
  taskset -c 8 ionice -c 3 nice -n 19 python3 -B "tools/inspect_scout/closed_runs/$prog.py" || exit 1
done
~~~

## 清单与输出

- [detour_read.py](detour_read.py)核两轮实体、里程、回执、局部与全局 Path、HT 及入口和终止，输出 detour_data.json。原始清单按清退后版本核对。读者逐条比收件索引，逐条解码限于本项用到的消息。签发动作按该拍的 Path 核首步和后继，不把预测当实走。
- [detour_connect.py](detour_connect.py)逐项对照原门图、导航和实际签收，输出 detour_connect.json。[detour_reask.py](detour_reask.py)只核独立重问的封存表，输出 detour_reask.json。[detour_beams.py](detour_beams.py)核预报、原生束号重建与原 HT，输出 detour_beams.json。均不启动额外实验。
- [detour_plot.py](detour_plot.py)以预先绑定的三份 JSON 画轨迹与同窗地图 detour.png、时序和落束核验 detour_detail.png，另输出 detour_check.json。[detour_maps.py](detour_maps.py)从原发布栅格与计划画 detour_maps.png，另存 detour_maps.json。[原图程序](../detour_rviz.py)生成 detour_rviz.html、11 张 rviz_*.png 原件副本和 rviz_sources.json。所有产物位于 `evidence/visual/return380_prep/`。此页还引用已交的 stop_v380.png。
- [tail_read.py](tail_read.py)核 tail01 三份原始消息、日志、实体、独立签收和已发布的逐格归因，产生 tail_data.json。[tail_plot.py](tail_plot.py)产生 tail_three.png 与 tail_check.json。输出位于 `evidence/visual/tail_three_prep/`。两组工具共用 [plot_common.py](plot_common.py)。主图、细节图和尾段图的新工具与原证据目录版本已对照函数，并在内存重绘核实 PNG 字节相同。
- [首页源件](../index.html)与[验收程序](../index_test.mjs)维持六专题，保留旧链接。直接打开任一专题时只加载页面和当前预览图，点击后再打开其余图、播放器或凭证。自检核对首载请求、六法两图及复算表、原图跳转和返回。检查程序只控制其新建的断网、禁 GPU、无界面浏览器，不接管用户已有会话。检测浏览器需要本机 Chrome、Node 和支持该进程沙箱的运行环境。

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
for prog in detour_read detour_connect detour_reask detour_beams detour_plot detour_maps
do
  taskset -c 8 ionice -c 3 nice -n 19 python3 -B "tools/inspect_scout/closed_runs/$prog.py" || exit 1
done
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/detour_rviz.py
for prog in tail_read tail_plot
do
  taskset -c 8 ionice -c 3 nice -n 19 python3 -B "tools/inspect_scout/closed_runs/$prog.py" || exit 1
done
cmp tools/inspect_scout/index.html evidence/visual/index.html
taskset -c 8 ionice -c 3 nice -n 19 node tools/inspect_scout/index_test.mjs --detour
~~~

如果只需核验现存交付，不必重读原始大档。页面检查会刷新截图和浏览器版本记录，重新验全套散列时应使用对应的交付快照。

~~~bash
(cd evidence/visual/return380_prep && sha256sum -c DETOUR.sha256)
(cd evidence/visual/tail_three_prep && sha256sum -c TAIL.sha256)
(cd evidence/visual/cross391_prep && sha256sum -c SHA256SUMS)
(cd evidence/visual/pivot391_prep && sha256sum -c SHA256SUMS)
(cd evidence/visual/tunnel193_six && sha256sum -c SHA256SUMS)
sha256sum -c evidence/visual/tunnel193_six/TOOLS.sha256
sha256sum -c evidence/visual/index.sha256
~~~
