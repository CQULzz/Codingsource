# Garage 原生坡折单目标诊断

本目录由 Garage 组维护，COLCON_IGNORE 隔离。项目根目录下的 [预登记](../../../evidence/garage/grade_transition_protocol_01/REGISTERED.md)、[启动参数](../../../evidence/garage/grade_transition_protocol_01/plan.json)及[交接](../../../evidence/garage/grade_transition_protocol_01/HANDOFF.md)共同约束本机首次试验。只涉及仿真。原模型以 12 个轮带探针拟合地形并逐毫秒设姿，记录 Gazebo 实体回读。没有标定轮地动力学。

单一目标 map (0, −7, −π/2)。世界共边、原网格、实体回读、车体和轮带几何只供仿真传感器、运动和事后审计使用。导航保留原任务参数与固定半径 3 m 的整格先验。地图原点固定为世界 (40,41) m，z 保留原标高。旧 CPU 回归的坐标已在原世界，旧包分别使用自己的起点。

## 复用和隔离

- instrument.py 按 SHA-256 锁定上级 world.cpp、contact.hpp、bridge.hpp、ros_port.cpp、contact_test.cpp、CMakeLists.txt 和已有 laser.o。在私有 .build/source 仅生成记录器补丁和隔离构建描述，.build/isolated 独立链接，单编译任务。需要现有原始场景、Humble 类型库、Gazebo Classic 私有 SDK、Eigen、原 CPU 射线实现与本机现有 CUDA 链接库。构建不调用 GPU。原插件和全局安装只读。
- deploy.py 按 Git 树 c740e0d25372f1fef7e20a6e6f08c3e76f7876ce 固定 Python 源、启动工厂、执行器、感知与导航。隔离入口只改私有插件、记录、会话、互斥与旁录就绪等待。在 .build/active/observer.patch 核对差异。原安装只提供既有入口、消息和库。
- study.py 在生成参数时只读核五项动作和实际 planner 参数。seal 与 inspect 的工厂会临时绑定 127.0.0.1 空闲端口后立即释放，不启动 LaunchService 或节点。已封存时禁止重建或重封。execute 才会占用独占窗口。close 只复核原丢失的清退回执。没有进程与 PID 证据时不签发。
- trace.hpp 的小端记录固定 80 字节，两个 int64 为类型与模拟纳秒，随后八个 float64 为 x、y、z、roll、pitch、yaw、d、a。0 是沉降后首姿，1 是插件接入的命令，2 是每毫秒实际姿态，3 是本拍射线完成。CPU 测试加 10 标签，substeps.py 拒绝混用、截断、错时、漏步和未闭合。
- capture.py 保留六个公开话题的原始 CDR、独立到达日志及私有无戳拒绝。命令在私有 tracker 成功发布后按原对象序列化，订阅者仍只有控制插件。在线不计算几何，离线按原时戳逐拍核实计划、发布、插件实收、末姿、授权与反馈。订阅器少报与主通道缺档分列，跨话题到达差不解释为算时。
- assess.py 跨项关联。第 v 拍命令戳为 (v−1)×100 ms，原始反馈及规划戳为 v×100 ms。只有 101 个实姿齐备时才调用 ray_audit.py 逐束检查，含不返回束。独立索引仍核查连续前缀后可读的原云。shape_audit.py 在原 DAE 上分列原底盘、四轮上部、0–5 mm 接地带、轮宽支撑、两层 5 mm 底缘棱柱及连续区间。接缝验收采用余量盒的八角投影，有限边横向及离圈投影的保守下界包含相邻步平移和转动界。仅凭到点不判过缝。几何报警和档案完整性独立。
- 原始窗口沿世界 x=40±0.37 m、共边 y=35.71813±1 m。采用已核地板模型，垂距容许 0.5 mm。原云与 HT 格心分别要求相对起点纵向距离大于 3.06 m。me、fresh、me 历史并集、车身由实测或先验支撑的格数各自独立。跨缝格按格心归侧并另列，坡率中位数排除跨缝格。若 HT 丢帧，后续并集只能作为已见下界。支撑和方向读门字段照录，计划指标属当前拍，实移指标属上拍至本拍。未明项目保留空值。

## 从 scout_ws 根目录核查

仅查封存，不建节点，不探测设备。系统 Python、NumPy、SciPy、PyYAML、libgeos_c、原始 DAE、带版本的 ROS 2 消息类型及本机存档需在原位置。

```bash
D=evidence/garage/grade_transition_protocol_01
sha256sum -c "$D/SHA256SUMS"
sha256sum -c "$D/SOURCE.sha256"
cmp "$D/plan.json" "$D/launch_check_03.json"
```

新机器缺少只读依赖时不可沿用这次签名。源码复建顺序为 build_cpu.sh plugin、deploy.py、substeps.py --cpu-regression、各 test_*.py、study.py seal。隔离构建及试验目录已存在时不得重复。CPU 证据中可查分项说明和原始散列。

## 已获独占授权后才可用的现场入口

从 scout_ws 干净前台终端，保留前台 PTY。启动前核调度授权、域 79 与 GPU 独占。子进程独立新会话，标准输入为 DEVNULL。外部中断最多向启动器发一次 SIGINT。首轮任何失败均保留，不清目录重试。只有 execute 会启动本地仿真和节点。

```bash
env -i PATH=/usr/local/bin:/usr/bin:/bin HOME="$HOME" USER="$USER" LANG=C.UTF-8 bash experiments/garage/transition/local.sh execute
```

先检查 window_01/released.json，独立确认进程、锁与设备调度。未有回执而进程已退出时可用同一干净环境将 execute 换为 close。清退仅表示本组进程已退。清退后才运行一次低优先级 CPU 审计。

```bash
env -i PATH=/usr/local/bin:/usr/bin:/bin HOME="$HOME" USER="$USER" LANG=C.UTF-8 nice -n 19 bash experiments/garage/transition/local.sh audit
```

结果写 window_01/assessment.json。chain_complete 是严格交叉一致性，terminal 为末拍核查，geometry 和 padded_section 是几何结论。任何一项都不能代替其他项。首次运行、内部日志和 NVMe 原件不进 Git。
