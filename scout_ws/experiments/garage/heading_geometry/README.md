# 封存方向读点的原生几何复核

仅用于 [已登记的两档旧 Indoor 运动](../../../evidence/garage/heading_geometry_01/REGISTERED.md)。[结果、数据字典和重算命令](../../../evidence/garage/heading_geometry_01/RESULTS.md) 保存在本机独立证据目录。执行前需保留登记的原站点绝对路径、两档原始 CDR、原车 world 和网格、Python 3、NumPy、GEOS C。脚本均为只读输入，不导入 ROS 或导航，不接入在线系统，已有输出逐字节校对。

按 ledger、native、verify、summary 顺序以 nice -n 19 /usr/bin/python3 -B 执行。ledger 直接解登记版本的固定 CDR 布局并重核读点时刻，native 对原始面分高度裁剪计算连续净距，verify 独立核验三维扫体和正驶圆柱，summary 联接四份表。源拍 v 的实走证据到回读 v+1 为止。额外名义探针只有几何含义。
