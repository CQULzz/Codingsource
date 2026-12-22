# 原版 TARE 固定轨迹复现

本目录由 `COLCON_IGNORE` 隔离。仅用于实验，Scout 默认导航、感知和演示入口保持原样。验证范围为本机 ROS 2 Humble ARM64，读取真实 Scout 的一段固定轨迹并收集原版 TARE 的路点与局部路径。没有执行路点、启动 Gazebo 或试图对闭环覆盖表现排名。

## 版本与依赖

- 本地仓库 `/mnt/data/lzz/Scout_project/home/lzz/tare_native_20261110` 对应 [TARE humble-jazzy 提交 b6760adb](https://github.com/caochao39/tare_planner/tree/b6760adb4280b379567c76f4e684ce628e28ef71)。本地检出的工作树包含 3 个改动文件，且其 `or-tools` 链接指向旧机器上的绝对路径。实验读取该提交的 Git 对象，未改动原始工程。
- 使用已有 `/mnt/data/lzz/Orin/workspace/build/sim/tare_r1/build/tare_planner_node`。对应暂存源码的 `src/`、`include/` 和 `config/` 共 43 个文件、以及 `package.xml` 与提交逐字节一致。`CMakeLists.txt` 只在尾部增加另一个可执行目标。二进制 SHA-256 与当时的构建记录 `outputs.json` 一致。本轮复用产物，没有重复编译。
- 规划器链接 `/mnt/data/lzz/Orin/workspace/build/organizer/ortools/root/lib/libortools.so.9.8.3296`、系统 PCL 1.12.1 和 Humble rclcpp。OR-Tools 是上游列出的 [ARM64 Debian 11 发行包](https://github.com/google/or-tools/releases/download/v9.8/or-tools_arm64_debian-11_cpp_v9.8.3296.tar.gz) 对应的本机安装。脚本只检查现有依赖，无下载或安装动作。
- 两个原生 AEDE 地形分析进程来自 `/mnt/data/lzz/Orin/workspace/indoor_arm64/install/native/lib/`。核对了 `terrain_analysis` 和 `terrain_analysis_ext` 的源码与启动配置，均与归档 `cmu_sim_20261110/src` 一致。运行时读取随程序安装的原始 launch XML 参数，扩展地形的 `checkTerrainConn` 使用其默认值 `false`。
- [原生 Indoor 配置](https://github.com/caochao39/tare_planner/blob/b6760adb4280b379567c76f4e684ce628e28ef71/src/tare_planner/config/indoor.yaml) 使用 `kAutoStart=true`、`kCheckTerrainCollision=true`、`kUseTerrainHeight=false`，均由运行时参数服务确认。用于真实 bag 是本次明确选用的配置，尚未针对 Scout 雷达和车体重新标定。

## 如何复核

从 `scout_ws` 运行。第一段只查本地文件、Git 对象和动态依赖，不建立 ROS 通信。已有证据在 [audit.json](../../evidence/tare/audit.json)。

```bash
source /opt/ros/humble/setup.bash
python3 -B experiments/tare/audit.py
python3 -B experiments/tare/audit.py evidence/tare/{upstream15,declared15,real15}
```

以下两次实验应串行运行。标签对应新的本地证据目录，不会覆盖已有结果。默认仅启动原版。每组扫描数必须是 5 的正整数倍，因为 [原生节点](https://github.com/caochao39/tare_planner/blob/b6760adb4280b379567c76f4e684ce628e28ef71/src/tare_planner/src/sensor_coverage_planner/sensor_coverage_planner_ground.cpp) 累积 5 扫才更新关键帧。

```bash
bash experiments/tare/run.bash upstream_repeat --frames 15
bash experiments/tare/run.bash declared_repeat --frames 15 --variant declared
python3 -B experiments/tare/audit.py evidence/tare/{upstream_repeat,declared_repeat}
```

仅本机回环、CycloneDDS、域 81。每次运行把日志、临时文件和 ROS_HOME 留在自己的证据目录，禁用 core dump，限制 BLAS/OpenMP 线程，使用低调度优先级。只运行两个原版地形节点、一个规划器和观测脚本。关键话题均映射至 `/tare_readonly_81/` 下，路点只有审计订阅者。未启动局部跟踪器，未发布任何车控。脚本检查默认 `/way_point` 和 `/cmd_vel` 没有发布者。

## 数据来源与时序

| 原生话题 | 类型 | 本次实际内容 |
| --- | --- | --- |
| `/state_estimation` | Odometry | 扫描时刻的传感器实姿，供 AEDE 地形分析 |
| `/state_estimation_at_scan` | Odometry | 相同位姿与时间戳，子帧改为 `sensor_at_scan`，直接适配原生同步器的里程输出 |
| `/registered_scan` | PointCloud2 | 使用实测 TF 和里程把有限 XYZI 点变换至局部 ENU 的 `map` 坐标系 |
| `/terrain_map`、`/terrain_map_ext` | PointCloud2 | AEDE 根据该点云生成的局部与扩展地形。TARE 使用相对高度强度阈值 0.5 判定碰撞 |
| `/way_point` | PointStamped | 延伸后的前视提示。首次初始化固定向前 12 m，单独记录并排除 |
| `/local_path`、`/global_path` | Path | 局部路径和裁剪后的全局可视化路径 |
| `/runtime_breakdown`、`/runtime`、`/exploration_finish` | Int32MultiArray、Float32、Bool | 耗时分项、运行耗时和完成状态 |

只读打开 `/mnt/data/lzz/Scout_project/home/lzz/rosbag2_2026_09_01-16_40_20`。复用 [Scout 原包配准](../../src/scout_perception/scout_perception/bag.py)，仅读 `/rslidar_points`、`/fixposition/odometry_enu` 和 `/tf_static`。逐帧等到扫描时间被已到达的两条 ENU 里程夹住后再插值，记录夹持时戳。每个周期结束前不会再取下一组点云。使用完整三维雷达外参，地图原点为首个可配准的底盘位置。实测扫描中的有限 XYZI 留下，未给原版增加 HT、先验、去畸变或新的点云过滤。传感器局部线速由前后相邻已接收的传感器位置做向后差分，首帧保持零。原版只以纵向线速超过 ±0.4 m/s 判断前进和倒车。

这里的地形分析属于 TARE 自有上游依赖。Scout 的 CUDA/HT 感知管线未替换，实验没有运行它。TARE 使用每秒一次的墙钟定时器，按输入的扫描戳推送地形。每帧等待两个地形输出，每 5 帧等齐路点、局部与全局路径、耗时和完成标志后继续。记录中的 `prefix_frames` 是该输出被收到前已发送的扫描数。TARE 和地形进程是异步订阅者，无法从外部证明每个规划周期已包含同组最后一张地形图。原生路点和路径使用发布时刻的墙钟，不能把它们的时戳当成扫描时间。此回放可验证算法输入输出，不能推断实时吞吐或车辆安全通过。

## 对照边界

原版 YAML 虽然列出 `kUseFrontier: true`，运行时列举的参数没有这一项。源码中 [PlanningEnv](https://github.com/caochao39/tare_planner/blob/b6760adb4280b379567c76f4e684ce628e28ef71/src/tare_planner/src/planning_env/planning_env.cpp) 和 [ViewPointManager](https://github.com/caochao39/tare_planner/blob/b6760adb4280b379567c76f4e684ce628e28ef71/src/tare_planner/src/viewpoint_manager/viewpoint_manager.cpp) 均尝试读取它。未声明不能推出内部布尔值必然为真或假。

`--variant declared` 使用已存在的 `tare_frontier_bound`，与原版共用规划库，入口只增加一行 `node->declare_parameter<bool>("kUseFrontier", false);`。该版本回读到 YAML 覆盖后的 `true`，独立列为补声明版本。原生局部规划从 `std::random_device` 初始化采样器，且两个地形回调的先后会影响融合。不能以单次差异证明开关改善或损害探索。

后续公平闭环需将原版与补声明版本分别标识。原版路点可能是视线上的延伸目标，不能作为已核验 Scout 运动直接下发。若使用共同导航与执行器，须说明目标接入、失败与重选规则，另列为同执行器探索策略对照。采用 AEDE 原生局部规划与跟踪时，应标为整套系统对照。两者宜分别按实际执行轨迹、同一外部实测覆盖口径、相同传感输入规范和共同仿真时限评价。此次固定轨迹没有这些闭环结论。

## 已知退出故障

所有已记录周期的路径与耗时均在发出结束信号前收到，两个版本的规划器退出码均为 0。两个既有 AEDE 地形程序在收到 SIGINT 后均因 rclcpp guard condition 上下文已经失效而退出为 −6。源码用上一轮 `status` 进入下一轮 `spin_some`，可能在休眠后使用已关闭的上下文。未修改上游程序。脚本保留 `exit.json` 和三个独立日志，`all_clean_shutdown=false` 表示仍有进程退出故障。运行完成只表示已收齐预期观测并回收子进程。
