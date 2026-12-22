# 分数盲态下的八方向几何复核

本机、低优先级、单线程离线核验，输入限于已封订单的两份无评分查询、原场景和静态车模、原登记及完整性清单。根目录的 COLCON_IGNORE 隔离于在线工作空间。几何代码不能给规划器提供原图或可行姿态，分数配对另由外组处理。

按顺序使用 Python 3.10、NumPy 和系统 libgeos_c.so.1。车轮投影、连续覆盖及独立三维 SAT 使用本机 CPU，无 ROS 或 GPU 依赖。需要保留本机 evidence/garage/blind_direction_geometry_01 的预登记、准入和几何输入清单，原网格与 blind 下的无分表在原地址，详见 [复核记录](../../../evidence/garage/blind_direction_geometry_01/RESULTS.md)。源代码和证据分开保存。

```bash
G=experiments/garage/blind_direction_geometry
D=evidence/garage/blind_direction_geometry_01
nice -n 19 /usr/bin/python3 -B "$G/accept.py" | cmp - "$D/ADMISSION.json"
nice -n 19 /usr/bin/python3 -B "$G/run.py"
nice -n 19 /usr/bin/python3 -B "$G/audit.py"
nice -n 19 /usr/bin/python3 -B "$G/export.py"
(cd "$D" && sha256sum -c SEALED.sha256)
```

已有完整块时 run.py 仅复核缓存。冷重算须在独立副本使用新的证据目录，保留登记及准入原件，勿动封存块。初次构建几何块与复用是不同成本。程序锁定两场景、世界坐标、固定标高和非坡地条件。其它地图及非水平车体不可直接启用。没有接触动力学或真实执行结论。
