# 隧道 120 秒闭环的可停近段复盘

[第 516 版的支撑边界](../../../evidence/visual/tunnel_longest/boundary.png) · [实走轨迹与覆盖](../../../evidence/visual/tunnel_longest/outcome.png) · [逐版数据与原档说明](../../../evidence/visual/tunnel_longest/README.md) · [探索组独立复核](../../../evidence/exploration/longest_results_01/RESULTS.md)

新旧两轮闭环分别从头运行一次，旧轮用于开发。第 516 版两组实姿和观测相同。旧轮拒发，新轮先签发可停的 107 步并实际倒行。再多一步将多覆盖 19 个当时无直接支撑的格。第 517 版起，两组实姿和后续观测分开。第 685 版新轮再次停下，已发段仍有支撑，未签尾段出现 6 个支撑缺口和 9 个方向读数缺口。

新轮比旧轮多倒行 6.72 米，新增 2 格，合计 0.0032 平方米，面积积分多 0.17856 平方米·秒。实走的先后顺序以原始仿真反馈为准。两场墙钟相差约 396 秒，含宿主负载差异。两个样本不足以证明该方法有普遍优势。单步滚动在最初的几拍也能给出同样首控，本组未另跑该策略的独立闭环。

## 在本机核验或重绘

在 `scout_ws` 根目录执行。只有脚本入库，相关原档、清单和图片只保存在本机。先校验已交付的 29 项文件，不会重跑绘图或仿真。

~~~bash
(cd evidence/visual/tunnel_longest && sha256sum -c SHA256SUMS)
~~~

[读取程序](longest_read.py)按顺序解码新轮的 1,201 组 HT 与里程，核对执行消息、实体、路径、动作和事件。旧轮复核已封存的轨迹、消息和签收结果。点云只比摘要。[绘图程序](longest_plot.py)使用相同坐标比例绘制支撑范围、计划、实走与覆盖。下方第一条重新读取原档并刷新同名数据，第二条从已有数据刷新图片和版面记录。只读核验可跳过两条。需原目录层级、Python 3、NumPy、Pillow 和 Noto Sans CJK 字体。

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/closed_runs/longest_read.py
taskset -c 8 ionice -c 3 nice -n 19 python3 -B tools/inspect_scout/closed_runs/longest_plot.py
~~~
