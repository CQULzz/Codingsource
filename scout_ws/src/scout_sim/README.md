# scout_sim

统一启动入口为 `ros2 launch scout_sim sim.launch.py scene:=indoor`，另一场景为 `scene:=tunnel`。仅限 `ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1`。上层可用 PythonLaunchDescriptionSource include 此文件。上层节点设 `use_sim_time:=true`，仿真发布 `/clock`，每次步进 0.1 s。请勿同时启动两个仿真。默认静止并持续扫描，收到本次仿真路径后才动。

| 接口 | 约定 |
| --- | --- |
| `/scout/points` | sensor_msgs/PointCloud2，可靠、transient_local，深度 1。原始逐束命中已变换到 map，勿重复变换。小端每点 40 B，x/y/z float32，beam_id/offset_ns uint32，origin_x/y/z float32，range float64。每束世界坐标原点随运动变化，发射时间 = header.stamp − 100 ms + offset_ns。无 intensity。 |
| `/scout/odom` | nav_msgs/Odometry，可靠、transient_local，深度 1，map → base_footprint，与点云及动态 TF 同戳，末时刻位姿。起点 x=y=yaw=0，z 为场景底面。 |
| `/scout/path` | nav_msgs/Path，map 米制，四元数为车头方向，允许同位置转向与倒车。可靠、transient_local，深度 1。header.stamp 使用发令时的仿真时间。空路径撤销。 |
| `/scout/execution_status` | std_msgs/String JSON，可靠、transient_local，深度 1，state 取 idle、tracking、reached、rejected、stopped 或 fault。 |

仿真原始话题在每次启动生成的独立命名空间下，`registered_scan` 的坐标系为 map，`state_estimation` 为 map → scout_sim/base_footprint。集成只订阅上表的统一输出。无实车驱动和 /cmd_vel 接口。3 m 起点先验只由导航维护，点云不填充先验。

本包使用 CMU AEDE 的 Gazebo Classic 场景网格和项目已有 Scout 运动学模型。仿真固定车底高度，1 ms 步长，逐束计算运动中的光线与 Gazebo 场景网格的首交点。无轮胎动力、自动碰撞响应或定位噪声。路径安全和扫体风险由上层规划复核。跟踪成功不能单独证明安全通过。

## 与感知、导航联调

建议 include 时传 `sim_sync_nav:=true sim_nav_timeout:=30.0`。第一帧从静止开始。同步模式等待可靠、transient_local、深度 1 的 `/scout/navigation_status` JSON 中的 `stamp_ns` 与当前观测完全一致。每个观测须回复，包括无解或待目标。运动还要求本帧已收到同戳 `/scout/path`，无解发空路径。等待超过 `sim_nav_timeout` 墙秒则撤销路径，只发零位移步获取下一帧。同步时不要隔帧丢弃感知输入。独立模式默认 `sim_sync_nav:=false`，只需一次有效路径。

每次发送后要收到同戳的 /clock、Gazebo 原始里程和点云，并核对实体查询。超过 `sim_feedback_timeout:=3.0` 墙秒没有回执，停止发步，不重发动作。独立模式新路径允许的最大戳差由 `sim_max_path_age:=3.0` 仿真秒控制。`sim_step_period:=0.1` 为两次发步的最小墙秒间隔，增大可限帧，物理步进始终是 0.1 仿真秒。默认 `sim_speed:=0.6` 米每秒，`sim_turn_rate:=1.2` 弧度每秒。

同步启动会检查 `scout_perception` 是否已订阅点云和里程，`scout_planner` 是否已订阅 HT 与里程，并检查同域路径和导航状态发布者数量。RViz 和审计器不能单独触发首帧。上层总入口使用 `sim_nav_timeout:=120.0`，为 Orin 首次 CuPy 编译预留时间。

同步模式只接受布尔回执 `ok: true` 授权下一步，缺失、字符串或数值均拒绝。单段路径执行完毕时 `/scout/execution_status` 发布 `reached`。使用滚动短段导航时，任务成功还须核对 `/scout/navigation_status` 的 `at_final_goal` 和 Gazebo 末姿。自选探索的 `successor` 为当时核验的后继机会，下一次决策可因新观测改变目标。

## 本机构建与复验

在 `scout_ws` 中执行。复用本机离线 Gazebo 11.10.2、项目归档中的模型、光线表和 CUDA sm_87 射线求交。CMake 缓存变量 `SCOUT_WORK` 和 `SCOUT_ARCHIVE` 对应 launch 的 `sim_workspace` 与 `sim_archive`。默认值为 `/mnt/data/lzz/Orin/workspace` 和 `/mnt/data/lzz/Scout_project/home/lzz`。依赖 ROS 2 Humble、nvcc、现有 ARM64 Gazebo 和 gazebo_ros overlay。无需在系统安装 Gazebo。SDK 或档案缺失时，可在单独回放构建中跳过本包。

```bash
source /opt/ros/humble/setup.bash
CCACHE_DISABLE=1 CXX=/usr/bin/g++ colcon build --symlink-install --packages-select scout_sim
source install/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
ros2 launch scout_sim sim.launch.py scene:=indoor
```

另一个终端同样 source 并导出两个环境变量。待初始静止后运行 `ros2 run scout_sim verify_sim.py --scene indoor --output /tmp/indoor.json`。此验收程序会发布一条给定路径，只用于独立仿真，禁止与其他路径发布者同时运行。Tunnel 验收需要重启仿真并将两处场景都改为 `tunnel`。结束使用 Ctrl+C。

总入口需构建全工作空间。示例在一次新运行中保留本次 Gazebo 网格和所有实测位姿。默认启动不落盘。若手工指定 `sim_record_dir`，使用尚不存在的目录。网格仅供运行结束后独立审计，规划器只读实时观测。终端运行时无需显示设备，Gazebo 的 X 窗口警告不影响 CUDA 求交。

```bash
export SCOUT_SIM_EVIDENCE=/tmp/scout_sim_$(date +%s)
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=1.2,0.0,0.0 rviz:=false record:="${SCOUT_SIM_EVIDENCE}.jsonl"
# 结束后离线检查
python3 src/scout_sim/scripts/check_sweep.py "$SCOUT_SIM_EVIDENCE/gazebo_mesh.f64" "$SCOUT_SIM_EVIDENCE/trajectory.jsonl"
```

`check_sweep.py` 使用 0.93 m × 0.70 m 保守包络，在车底以上 5 mm 到 1 m 对连续平移或原地旋转检查三角网格。每轮左中右三个探针以至多 1.5 cm 间距检查地面，允许 2 cm 高差。有效范围限于本模型的定高平面运动。若缺失任一 100 ms 回执则拒绝带时戳的轨迹。可重复添加 `--cell I J` 检查 4 cm 栅格对应的场景几何。

在总入口复验 CMU 变差配置时，分别运行下列命令，每次先结束上一轮，并取消或重新设置前例的 `SCOUT_SIM_EVIDENCE`。两场景都可替换 `scene` 值。工程对照使用 `variance_profile:=t119`。包络完全离开圆形先验要求其距原点的最近点大于 3 m，沿 +x 直行时中心需超过 3.465 m。中心到达 3.2 m 只能验证部分跨界。导航报告的实测支持和几何越界需要分别检查。

```bash
unset SCOUT_SIM_EVIDENCE
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=3.2,0.0,0.0 variance_profile:=cmu rviz:=false
ros2 launch scout_bringup exploration.launch.py scene:=tunnel policy:=pair variance_profile:=cmu rviz:=true
```

## 复用来源

`src/ros_port.cpp` 改自原工程 `Documents/Codex/2026-12-13/a-b-top1-top6-3/outputs/coverage_lab/night/ros_port.cpp`，改用本次启动的独立命名空间。CMake 直接只读编译同目录的 `world.cpp`、`bvh.cu` 和依赖头。场景引用 `TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh`、原工程 `work/night_1215/env` 的世界及传感器标定、`work/scout_review/scout_urdf` 车体。未使用历史行车记录或未来点云。原始资产及许可边界保持不变。

## 选择性保存控制回执

在同步的仿真试验中，同时设置 `SCOUT_SIM_EVIDENCE` 和 `SCOUT_SIM_TRACE_RECEIPTS=1` 可将执行器发步前收到的同戳导航状态保存在本步 Gazebo 回读行的 `source_status`。例如，回读 200 ms 时记录的来源状态是 100 ms 的规划结果。首行没有前一帧许可，值为 null。正常静止、拒绝和跟踪仍按原始状态机处理。此选项只增加轨迹字段，不等待旁路归档，不会授权额外运动。默认关闭。旁路的 HT 原始字节和控制回执应分别统计，未收到的观测不可从动作推算。
