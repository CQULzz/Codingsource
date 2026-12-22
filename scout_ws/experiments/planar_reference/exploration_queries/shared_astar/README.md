# 同根延续 A* 离线复核

[登记](../../../../evidence/garage/planar_reference_01/exploration_queries_01/shared_astar_01/REGISTERED.md)和[结果](../../../../evidence/garage/planar_reference_01/exploration_queries_01/shared_astar_01/RESULTS.md)对应原 Indoor 五页与旧 Tunnel 一页。核验程序仅使用历史证据和冻结的本机 Python 运动模型。未接 ROS、仿真或控制。以下命令从 scout_ws 执行。

## 校验已封存表格

```bash
J=experiments/planar_reference/exploration_queries/shared_astar
O=evidence/garage/planar_reference_01/exploration_queries_01/shared_astar_01
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
(cd "$J" && sha256sum -c SOURCE.sha256)
(cd "$O" && sha256sum -c RESULTS.sha256)
nice -n 19 /usr/bin/python3 -B "$J/report.py"
nice -n 19 /usr/bin/python3 -B "$J/brief.py"
```

report.py 校验首轮、延续独立结果和配对结果，除计时等非算法字段外逐项一致，重算配对服务、价格、动作、工作量和 CPU。brief.py 重算机读摘要。两项默认均不改已有结果。

## 从全部 40 个切面独立复核

```bash
nice -n 19 /usr/bin/python3 -B "$J/check.py" solo_01
```

此项不重新规划。每页重建同一图层，逐查询核全部完成状态的合法边松弛及中断状态已处理的动作，再重算未完成前沿的最小值，最后复核返回词、费用和终停。支持反复只读核查。首次证书检查结果已保存为 solo_01_audit.json。

## 从相同数值页重新运行

首轮已保存 source_pins.json。无需重置或覆盖，使用新的空标签顺序执行。

```bash
nice -n 19 /usr/bin/python3 -B "$J/limits.py"
nice -n 19 /usr/bin/python3 -B "$J/runner.py" solo solo_02
nice -n 19 /usr/bin/python3 -B "$J/check.py" solo_02 --save
nice -n 19 /usr/bin/python3 -B "$J/runner.py" paired paired_02
```

limits.py 仅复核原 v1 前三个提名的代码边界与 v22 换图。runner.py 的 solo 独立搜索按正式原序依次揭示目标，并写出压缩的标签与动作游标。paired 核时按六种排列分配六页，顺序见登记，先检查原首份 solo 已经封存。各次计时随系统负荷变化，不比较跨次整文件哈希。report.py 和 brief.py 只查阅本次已登记的 01 结果，不会用新运行覆盖它们。
