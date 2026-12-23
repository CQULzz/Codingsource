# CMU Garage 坡面运动与逐束反馈

独立实验，`COLCON_IGNORE` 将本目录排除在五包构建之外。限定本机回环、ROS 2 域 79、每次独立 Gazebo master 和私有控制命名空间。无实车接口。仅导航维护固定起点 3 m 先验。仿真不发布网格、坡度标签、可通过性、参考路线或未来观测。

## 来源和接口

- 原档案以 `/mnt/data/lzz/Scout_project/home/lzz` 为根。使用 `TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh/garage/model.sdf` 及其原生 `meshes/garage.dae`，米制、Z 向上。SHA-256 为 `06c6686758fbf31cffdf952ae34b4757ba0230bdca1cfbbfa252a9f3b6ab2b4e`。先前[离线核验](../../evidence/perception/garage_geometry.json)在 x=40 和 50 m 发现约 4.492° 的坡，在 x=45 m 同区间有障碍。这些结论只供仿真验收取样。
- 复用档案 `Documents/Codex/2026-12-13/a-b-top1-top6-3/` 的 `work/scout_review/scout_urdf` 和 `work/night_1215/env/qcap_in_q2/scenario` 中已展开的 Scout 车模及标定光束表。胎心车体系 (±0.249, ±0.29153, 0.16459) m，胎宽 0.11653 m。参考 `outputs/coverage_lab/night/{world.cpp,bridge.hpp,garage_physics.py,garage_lidar.py}`，复用 `bvh.cu` 与 `../spatial/raycast.cpp`。不读取旧轨迹或扫描结果。
- 参考上游 `cmu_sim_20261110/src/vehicle_simulator/src/vehicleSimulator.cpp` 的局部接触平面、随航向转换倾角和高度调整，沿用 [scout_sim](../../src/scout_sim/README.md) 的单步运动、ROS 消息及实体回读。仿真内部以邻近高度层的轮胎支撑求姿，避免把多层车库压成单值高度图。重力轴不旋转，map 原点仅平移起始 XY，保留世界高程。
- `/scout/odom` 和动态 TF 是每 100 ms 末时刻实测的 map → base_footprint，位置为轮胎接地平面上的车底中心，单位四元数含 roll、pitch、yaw，按 Rz Ry Rx。路径仍取 map 的 XY 与朝向。实体核对使用完整位姿。
- `/scout/points` 为同戳 map 系 PointCloud2。每点 40 B，小端，XYZ float32、beam_id 和 offset_ns uint32、origin_x/y/z float32、range float64。每束在末戳 − 100 ms + offset_ns 使用当时车体刚体变换，光心为 p + R o，方向为 R d，取原生碰撞网格首交。感知端使用 `terrain_profile:=local_plane`，无需二次变换。

这是含接触约束的运动学仿真。Gazebo 静态车体位置回读能核验软件实体与传感器一致性。轮胎牵引、滑移、悬架、碰撞冲量、定位误差和实车安全性均不在验证范围。单独运动与真实 GPU 感知导航联调分开验收。

## 在本机运行

以下命令从普通 Bash 终端执行。依赖本机 ROS 2 Humble、Orin CUDA、归档内的离线 Gazebo 11 和标定，以及主项目已经构建的五包。脚本自行加载 overlay，无需在其他域中启动任何节点。构建只写本目录 `.build/`，一次一个编译任务。每个运行目录名必须唯一，不会覆盖已有实验。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
experiments/garage/build.sh
export GARAGE_RUN_NAME="grade_$(date +%Y%m%d_%H%M%S)"
experiments/garage/run.sh navigation slope goal:=0,3.6,1.5707963267948966 max_frames:=160
experiments/garage/verify.sh "evidence/garage/$GARAGE_RUN_NAME"
```

`run.sh` 在本机域 79 创建互斥会话，私有服务和控制话题为 `/scout_sim/run_<随机值>/...`，Gazebo 使用本次独占的 127.0.0.1 端口。启动脚本替换归档中已展开车模的世界引用，实际加载 `model://garage`。没有显示器时保留 X 窗口警告，射线求交仍用 CUDA。每 100 ms 仅允许一次纯平移、原地转向或停车，等待 Gazebo 时间、完整位姿、点云和独立实体查询一致。导航时使用已安装的 `scout_perception` 和 `scout_navigation`，默认 baseline，显式启用 `cmu` 方差和 `local_plane`。按同戳规划回执逐步执行。未获授权时停车，等待新反馈。`max_frames` 是实验观测预算，0 表示不设上限。达到帧数上限仅表示运行结束。验收另查 `result.json` 的 `mission_passed` 和 `first_rejection`。

```bash
# 每条命令独立启动。取消固定名称以便自动生成新目录。
unset GARAGE_RUN_NAME
experiments/garage/run.sh sample slope
experiments/garage/run.sh sample flat
experiments/garage/run.sh probe slope
# 调试采集只录前 20 帧同戳 /scout/points 和 /scout/odom
experiments/garage/run.sh navigation slope goal:=0,3.6,1.5707963267948966 max_frames:=20 record_frames:=20
```

`sample` 从静止开始，随后以两次实测反馈推进短距离。每次写三对消息到 `sample/sample_0.db3`。`probe` 是独立仿真运动测试，按实测进度控制纵向、横坡转向和倒退，不启动规划或感知。`manual` 用于隔离的外部仿真路径接入。`exploration` 复用同域规划器的探索模式，尚未在 Garage 验收。导航接入仅传目标与正常传感输入，仿真原点、几何预检和观察端诊断均不传入算法。

默认 `slope` 起于原生 (40, 39) m 下层，`flat` 起于 (40, 34) m 坡前平地，`upper` 对应与 slope 相同 XY 的上层。可用 `spawn_xyz:=40,39,3.17 spawn_yaw:=1.5707963267948966` 改初始位置与朝向。初始 z 仅作邻近楼层搜索提示。默认 `max_pitch_deg:=25 max_roll_deg:=20 max_support_error_m:=0.02` 是模拟器姿态和四轮支撑约束。感知的局部平面模式仅接受总倾角不超过 15°。每 1 ms 由当前车体切向距离和转角更新，沿重力轴查询 12 个胎面采样点，限于预测高度上下各 0.15 m，迭代拟合姿态并检查局部不连续。车高、滚俯由触地几何决定，不提供强制姿态覆写。每束按相邻 1 ms 回读位姿对 XYZ 与解缠 RPY 插值。

## 由主项目直接启动与 RViz 显示

主项目的 [Garage 入口](../../src/scout_bringup/scout_bringup/garage.py) 用 `IncludeLaunchDescription` 加载本目录的 [garage.launch.py](garage.launch.py)。首次使用前单独运行 `experiments/garage/build.sh`，并确认已安装带此入口的 `scout_bringup`。外层负责 RViz、状态叠加、域 79、本机回环与独立缓存。实验侧加载本地 Gazebo 依赖并创建私有会话，独占已编译插件、执行器、感知、导航和可选记录。两种入口共用 `.build/session.lock`，锁由启动进程持有到退出。无需另外启动规划器、仿真器或控制器。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch scout_bringup garage.launch.py
# 下次运行可用无窗口自动退出模式
ros2 launch scout_bringup garage.launch.py rviz:=false hold:=false
```

外层默认传 `mode:=navigation spawn:=slope goal:=0.0,3.6,1.5707963267948966 max_frames:=160`，按 `rviz` 设置 `show_vehicle` 和默认的 `hold`。实验文件自身的两个显示选项均默认关闭。主项目默认用 `sim_record_dir:=auto` 生成新目录，调用实验文件时需将其展开成尚不存在的具体路径。每次准备启动都会计算源码、插件和原始标定哈希。记录开启时保存 `run.json`、`trajectory.jsonl`、`navigation.jsonl` 和 `finish.log`，可在闭环退出后用 `verify.sh` 核验固定目标直坡试验。若传空目录参数，元数据仅在临时目录中存在，不留永久记录。`server.log` 与 `timing.json` 由 `run.sh` 收集，使用主项目入口时另存控制台日志可交给 [collect_timing.py](collect_timing.py)。

`hold:=true` 在同戳目标到达、帧限用完或独立探针完成后关闭短包并输出 `GARAGE_DONE`，保持世界暂停和末帧发布者存活。此后不推进仿真时间、不发控制步、不增加观测。请在启动终端按 Ctrl+C 退出并释放 GPU。停留期间更改 RViz 目标可能让规划器再次发布同戳状态，执行器不会继续运动。固定目标验收请勿在终态改点。帧限用完须检查 `at_final_goal`，仅凭停留不能认定到达。

| 话题 | 高度与姿态含义 |
| --- | --- |
| `/scout/garage/trajectory` | 各时刻真实 `/scout/odom` 的 map 系 XYZ 与完整单位四元数，原戳保留。RViz 选 Path，Z 偏移设 0。 |
| `/scout/garage/vehicle` | 每帧用已核验的里程计合成 13 个原车可视网格的 map 位姿。RViz 选 MarkerArray。网格用原始 file URI 与 URDF 配色，车轮相对车架刚性固定。 |
| `/scout/points`、`/scout/elevation`、`/scout/ht` | 逐束命中、有限高程样点和高程层 `h` 均为世界高程。有限高程与邻域平面有效均不能单独证明该格有实测支撑。直接支撑看 `me`。局部坡度大小为 `atan(hypot(slope_x,slope_y))`，沿 +y 的有符号坡角为 `atan(slope_y)`。 |
| `/scout/path`、`/scout/global_path`、`/scout/goal` | 规划 XY 与偏航投影，对应 z 为当前车底、车底加 0.16 m、车底加 0.15 m。这些量不预测终点地形。 |
| `/scout/roadmap`、`/scout/exploration_targets`、覆盖栅格 | 路网和候选点在当前车底加 0.13 m 的平面上分层绘制。已观测与未驶栅格分别为车底减 0.02 m、加 0.01 m。 |
| `/scout/trajectory` | 主线历史 XY 统一重铺到最新车底加 0.06 m。Garage 视图改订上方独立的三维轨迹。 |

两条新增显示话题使用 reliable、transient local、深度 1，均保留末帧，且不参与控制。车辆网格和轨迹直接使用 map 坐标。**坐标轴和跟随视图只保证随主入口首次打开的 RViz 可用。** 实测终态停稳后再开第二个窗口，动态 TF 订阅者收不到此前的 `base_footprint`，坐标轴会显示 Warn。要换视角，请在原窗口的 Views 中切换 Garage overhead 与 Slope profile。另开的窗口可用 map 固定帧查看网格与轨迹。停稳后不重复发送旧 TF。传感器外壳模型的位置与逐束标定光心不同。

[离线显示核验](../../evidence/garage/display.json)对已归档 91 帧里程计逐帧进行 ROS CDR 序列化与反序列化，核对了 1,183 个网格位姿和完整历史轨迹，复现 −0.282821 m 高差，第二个并发会话被拒绝。该检查只准备启动动作并选取本机临时端口，未执行任何节点或渲染。复查命令如下。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 python3 -B experiments/garage/check_display.py evidence/garage/nav36_03
```

## 复核与限制

- `build.sh contact` 只编译运行原生网格接地测试。`python3 -B experiments/garage/qualify.py` 检查目标区连续支撑和车体净空。`python3 -B experiments/garage/test_audit_pose.py -v` 包含障碍、悬空、误姿及丢帧反例。以上均不启动 ROS 节点或 GPU。
- 每次运行的 `trajectory.jsonl` 逐帧保存原生 XYZ、局部 map XY、滚俯偏航、里程计与实体四元数、运动命令、授权戳、版本、云哈希和九条实际命中。运动依据上一帧授权，例如第 18 帧的位姿来自第 17 帧授权。首帧只扫描。实时核对全部命中的字段、束号、发射偏移、距离及运动光心范围。
- `verify.sh` 调用 [三维扫体](audit_pose.py) 和 [逐束抽查](audit_beams.py)。扫体检查原生 DAE 中高于接地面 5 mm 至 1 m 的 0.93 × 0.70 m 棱柱，独立按 100 ms 端点插值，轮宽采样核验步距至多 1.5 cm。抽查在单一坡面上从相邻端点重建发射姿态，转向按局部法向固定处理。二者都不能排除未记录子步中的任意运动。坡折可能触发保守几何标记，须另行复核。
- 有短包时，[逐束全量检查](audit_sample.py) 仅适用于静止或单平面匀速平移的录制段，独立解析原生 DAE 和标定，CPU 复算每个首交及未返回束。CPU 与 CUDA 共用旧版三角形求交约定，CPU 只作离线几何校验。转弯录包应使用抽样核验。整个流程没有 CPU 感知替代分支。
- 导航模式的 [只读订阅器](observe.py) 按实测 `me` 并集独立重算累计面积，保存实际消息与第 17、18 帧压缩 HT，另有第 16–20 帧拒绝格邻域诊断。仅采集证据。对照复采可运行 `python3 -B experiments/garage/compare_inputs.py evidence/garage/nav36_01 evidence/garage/nav36_02`，先加载 Humble。[运动核验](audit_navigation.py) 检查单一平面上的每个实测步、同戳授权、拒绝停车、先验与面积，另按 0.97 × 0.74 × 1 m 含余量的倾斜整车投影计算离圈下界。规划路径的 z 由主线取当帧高度，实际 3D 运动以实体回读为准。
- [交接记录](../../evidence/garage/READY_FOR_PERCEPTION.json)、[目标区预检](../../evidence/garage/qualification.json)、[首轮失败](../../evidence/garage/nav36_01/result.json)、[同输入复现](../../evidence/garage/nav36_02/compare.json) 都保存在本机。首次试验使用当时的 `local_plane` 融合实现，修改感知后重跑结果可变。原始资产、权重和大包均不随代码提交。

## 已验收的样本与首次拒绝

[坡面三帧](../../evidence/garage/slope/all_beams.json)与[平地三帧](../../evidence/garage/flat/all_beams.json)共 293,070 束，全部复核命中与未返回集合。两组地表行程均为 0.12 m。坡面下降 9.398 mm，平地高程不变。独立的[接地回归](../../evidence/garage/contact.json)在原生平地与坡面之间积分 12,000 个 1 ms 步，纵向俯仰和横向滚转绝对值均约 4.492°。该回归未使用 Gazebo 或规划器。

第一轮导航在第 18 帧因目标包络内的地图格 (−1, 97) 触发 `goal_hard_obstacle`，实际水平行驶 0.68 m。其后保持停车，未出先验。160 帧 ROS 独立订阅结果与执行、地图和面积核验见 [nav36_01](../../evidence/garage/nav36_01/result.json)。同命令短采重现了第 18 帧拒绝，20 帧点云哈希与同戳实体位姿、动作一致。对 [976,900 条标定光束](../../evidence/garage/nav36_02/all_beams.json) 的离线重算也通过。第一轮未保存完整 HT，短采保留第 17、18 帧完整 HT 压缩 CDR 与 16–20 帧的 17 × 17 格局部快照。记录中 NaN 表示该时刻不准用的方向分数。

[拒绝格独立检查](../../evidence/garage/nav36_02/refusal_geometry.json)显示原生同层有连续支撑，该格只有首帧两束地面回波。第 17 至 18 帧融合高程保持 2.84446645 m，残差从 −19.995 mm 变为 −20.134 mm，越过 20 mm 硬障碍阈值。原始两束平均高度 2.86282086 m。可用下列命令从原始短包和局部 HT 复核。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
OPENBLAS_NUM_THREADS=1 python3 -B experiments/garage/check_refusal.py evidence/garage/nav36_02
```

`timing.json` 记录感知进程日志中的 GPU 配置、独立分配器计数和逐帧计时。建图和 HT 使用同步后的 CUDA event。感知进程的 `pipeline_ms`、`process_publish_ms` 是本地墙钟计时。独立记录器收到点云与导航状态的墙钟差仅描述两个回调，不等于算法端到端延迟。首轮冷启动的首帧回调差约 64.56 s，160 帧中位约 386 ms，其中多数时间车已停车。不能据此声称达到 10 Hz 实时。后续运行生成 `run.json`，用于核对启动参数、源码、动态库和标定的哈希。

[计时核验](collect_timing.py)逐帧核对接收话题、仿真戳、帧号、点数、来源和模型。任何同戳回调未满足 points → HT → navigation_status 的严格次序时，`subscriber_timing.valid` 为 false，整组墙钟统计及逐帧墙钟列均为 null。保留反序原始纳秒戳和有符号差值，不做插补或筛选后重算。CUDA event 计时与回调顺序独立。缺帧、重复帧等输入错误仍会拒算。

## 相同坡上起点的闭环复验

[nav36_03 的控制与到达核验](../../evidence/garage/nav36_03/result.json)使用相同起点、朝向、3.6 m 目标和原门限。感知启动日志为 `empty_cell_initialization=first_valid_batch`。使用干净的 Bash 环境启动，原始执行命令如下。已有实验目录受保护，重跑时请换一个名称。

```bash
cd /home/orin/Documents/ChatGPT/论文
env -i HOME=/home/orin USER=orin PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 GARAGE_RUN_NAME=nav36_03_repeat scout_ws/experiments/garage/run.sh navigation slope goal:=0,3.6,1.5707963267948966 max_frames:=160
scout_ws/experiments/garage/verify.sh scout_ws/evidence/garage/nav36_03_repeat
```

[两个闭环的共同输入前缀](../../evidence/garage/nav36_03/compare.json)为前 18 帧，点云数据哈希、里程计位置与四元数、命令和时间一致。第 18 帧原拒绝格在新运行中残差 −1.247 mm，`hard=0`，s2 为 0.990656。随后两轮根据不同授权实际执行了不同运动。没有重放旧轨迹。

- 91 帧首尾同戳，90 次授权运动。第一帧获得 0.8 m 前缀，方向检查 21 次均用先验。第 21 帧从 y=0.8 m 连到剩余的目标。末时刻 9.1 s，车辆到达 (0, 3.6, π/2)，实际坡面行程 3.61109 m，下降 0.28282 m。
- 实体俯仰 4.492009°，感知发布的直接测量区坡度逐帧中位数再取中位为 4.492034°，下坡沿 +y。固定 17,393 格先验由导航维护。订阅端独立累计 `me` 并集与导航 91 次报告相符，累计实测面积由 2.5344 增至 98.816 m²。末帧 101 个枢纽中 96 个未驶。
- 8.9 s 起含余量的整车棱柱完全离圈，末端距起点下界 3.11649 m。末次运动扫体 494 格、终姿静止包络 475 格均有实测支撑。[独立扫体](../../evidence/garage/nav36_03/sweep.json)的 270 区间与 3,252 个轮宽探针未发现冲突或失撑。[逐束抽查](../../evidence/garage/nav36_03/beams.json)检查了 819 个真实命中，全量检查只适用于先前保留原始点云的短样本。
- [复核后的运行计时](../../evidence/garage/nav36_03/timing_order_review.json)中 GPU 建图中位 128.781 ms、HT 62.521 ms。第 2 帧导航状态回调比 HT 早 127.258134 ms。[旧计时文件](../../evidence/garage/nav36_03/timing.json)保留原记录，其中 556.918 ms 不作为端到端延迟引用。仿真采用锁步推进。此结果只覆盖这一段同层直坡，不能据此断言轮胎动力学安全、算法优于基线或已经具备跨层规划能力。

主项目入口的 [91 帧闭环](../../evidence/garage/main_entry_20261219_011246/result.json)也已到达同一目标。[计时报告](../../evidence/garage/main_entry_20261219_011246/timing.json)核实 GPU 建图中位 124.700 ms，HT 中位 68.845 ms。第 9 帧导航状态回调比点云早 39.977059 ms，第 60、66 帧 HT 回调也先于点云。三次反序均有原始接收时间，墙钟延迟不报告。这些回调次序与同戳传感、路径和执行回执核对分开处理。

## 双向坡段的独立几何预检

[qualify_directions.py](qualify_directions.py) 只在离线读取原生 DAE，核对含 2 cm 余量、法向高度 0.5 mm 至 1 m 的整车包络、连续支撑、多层分离和每段 15,414 个胎宽探针。[预检结果](../../evidence/garage/directions.json)记录 18 个短段组合，13 个通过直行核验，其中 10 个的起终点还通过全朝向原地转向核验。以下参数只描述预检夹具。规划器只接收局部任务目标与正常传感输入。

| 候选 | 仿真 `spawn_xyz` | 仿真 `spawn_yaw` | map 系 `goal` |
| --- | --- | --- | --- |
| 3.6 m 原段上坡 | `40,42.6,2.8863766053` | `-1.5707963267948966` | `0,-3.6,-1.5707963267948966` |
| 3.6 m 横坡向东 | `40,39,3.17` | `0` | `3.6,0,0` |
| 3.6 m 横坡向西 | `43.6,39,3.17` | `3.141592653589793` | `-3.6,0,3.141592653589793` |
| 10 m 下坡 | `40,39,3.17` | `1.5707963267948966` | `0,10,1.5707963267948966` |
| 10 m 原路上坡 | `40,49,2.3835852653` | `-1.5707963267948966` | `0,-10,-1.5707963267948966` |

短段上坡终姿保守离圈余量仅 38.17 mm。由 (40, 39) 直接向西 3.6 m 的负例虽通过胎宽抽查，仍有 6 面碰交和 0.07515 m² 支撑缺口。短段两端的先验圈相交，无法在同一位置比较两次完全离圈的运动。

10 m 配对的端点互换偏差为零，高差 0.785612 m，坡面端点弦长 10.030812 m。若中心在原生 x=40 m，直行 y=42.60–45.40 m 与全朝向 y=42.72–45.28 m 的中段整车均能离开两端先验。后者长 2.56 m，对两端的保守额外余量均至少 33.52 mm。该结论只说明地形几何允许。实际方向比较须重查每步位姿偏离、整车扫体、实测与先验来源、两向均获有效方向评分的共同格。不得用几何值填补 HT 或运动记录。

### 10 m 两向试验约定

[下坡启动预检](../../evidence/garage/preflight_10m_down.json)与[上坡启动预检](../../evidence/garage/preflight_10m_up.json)只生成启动动作、检查原生装配变换、导航目标、先验和方向读取约定。两组的先验分别固定在本组 map 原点，每组 17,393 个完整的 4 cm 格。两组独立建图，启动时不共享任何观测、先验或轨迹。默认 `baseline` 搜索与 `progress` 前缀，姿态与支撑门限不改。每组最多 320 帧，未到目标时按失败或证据不足报告。

预检的重现命令如下。与启动实验共用会话锁，需在域 79 空闲时执行。脚本只选择临时回环端口，不启动节点或 GPU。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
python3 -B experiments/garage/check_direction_launch.py down
python3 -B experiments/garage/check_direction_launch.py up
```

原版已经执行。两条历史命令及当时实载的源码散列见[原版冻结清单](../../evidence/garage/pair10_frozen/manifest.json)。原始目录禁止复写。已关闭的报告可从 `scout_ws` 离线复算。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
D=evidence/garage/grade10_down_01
U=evidence/garage/grade10_up_01
python3 -B experiments/garage/pair_report.py "$D" "$U"
python3 -B experiments/garage/audit_lane.py "$D" "$U"
# 原始两臂均未到达，以下严格验收命令预期返回 1。
python3 -B experiments/garage/audit_direction.py "$D" "$U" --steps
```

独立 [audit_direction.py](audit_direction.py) 复算两个实测姿态之间整车棱柱投影到两端先验的净距，标出进出共同中段的实际时刻、横向偏差、实测支撑和上一帧授权计划使用的方向门。返回 0 表示所查运行通过 10 m 与中段条件，1 表示任务未完成或证据不足，2 表示输入不合法。计划门汇总涵盖整条剩余路径，不能据此指认某个分数导致某一步运动。

可选 `direction_audit:=true` 只影响独立订阅端。[lane.py](lane.py) 把每帧 map 的 x=0 中线高程、坡度、原始 s2/s6 与 x=−9…9 格宽的 8 个掩码写入 `lane.bin`，每帧 8,484 B，绑定 GridMap 和记录本身的 SHA-256。越窗时明确标无效。两次试验在离线用实际起点坐标对齐。上坡为 −y，车头朝上坡读取 s6，朝下坡读取 s2。倒车保留车头方向通道。4 cm 物理边 j→j+1 的同一扫体共有 494 格，下坡前进读 j+12、j+13 的 s2，上坡从 j+1 前进读 j−11、j−12 的 s6，平移阈值均为 0.50。共同中段在下坡图中对应 j=93…156 的 64 条边。单一前缘格的两通道差异不能直接解释为同一段运动的反向差异。

### 原版 10 m 闭环结果

[配对汇总](../../evidence/garage/pair10_report.json)与两臂的[下坡记录](../../evidence/garage/grade10_down_01/result.json)、[上坡记录](../../evidence/garage/grade10_up_01/result.json)均保留在本机。导航模块取自 `2ab26f3`，两臂启动时登记的源码、插件和三项资产散列相同。以下数值都来自各自的传感与运动回执。

| 指标 | 下坡 +y | 上坡 −y |
| --- | ---: | ---: |
| 有效帧数 | 320 | 320 |
| 前进步数 / 拒绝后的静止步数 | 144 / 175 | 144 / 175 |
| 水平进度 / 距目标 | 5.76 / 4.24 m | 5.76 / 4.24 m |
| 三维里程 / 高差 | 5.777748 / −0.452514 m | 5.777748 / +0.452512 m |
| 含余量整车首次离开本起点先验 | 第 89 帧 | 第 91 帧 |
| 公共中段实走的 4 cm 边 | 93–143 | 106–156 |
| CUDA event 建图 / HT 中位数 | 123.340 / 51.193 ms | 122.980 / 54.773 ms |

两臂均未到达，记录器发现的跨话题回调反序分别有 1 帧和 9 帧，因此没有可报告的订阅端墙钟延迟。各自扫体核验和 2,880 束几何抽检通过。每臂前 20 次运动由 `prior_boundary` 授权，随后 124 次运动由 `measured_hub` 授权。该归类包含对路径的再次验证。上坡有短小的连续接入命令，实际没有转向或倒车。

每臂都曾逐边观察到 64 条候选边满足 494 格实测支撑且双向四个前缘都可评分、达到门限。各臂实际只走过其中 51 条。两臂共同实走 38 条，j=106…143，世界 y=43.24–44.76 m，共 1.52 m。各步都核对了前一帧路径和授权、后一帧运动回读及 494 格实测支撑。两份图中对应的双向前缘最低分为 0.990411。授权帧这些前缘格均为 `fresh=0`，沿用仍有效的历史实测。既不能据此声称同一帧所有边都能连通，也不能把 38 条边当作独立重复。

[下坡首拒](../../evidence/garage/grade10_down_01/first_rejection/summary.json)与[上坡首拒](../../evidence/garage/grade10_up_01/first_rejection/summary.json)均在第 145 帧。规划返回 `edge_budget`，连接 36 次、Hybrid 调用 5 次、A* 出队 277 次、搜索 15 次。直线余段的 2,489 个扫体格均有实测支撑且无否决，所需 107 个同向前缘只有 100 个有效。另 7 格位于目标外侧 0.24–0.48 m，对应下坡局部 y 格 +256…+262、上坡 −262…−256，均有实测与有效平面但 `v=0`。从首次拒绝到结束的 176 帧始终缺分，未发现这些格的历史低分锁存。缺分使该直线全程无法通过方向检查。搜索日志只证明本次连接预算耗尽，无法锁定具体失败边或断定增加预算可以到达。原版第 145 帧保留完整 HT 的 CDR 散列、窄带原始记录、状态、搜索和控制摘录，未保留完整 HT 消息。

### 同版前缀方案与离线复查

[四组启动预检](../../evidence/garage/probe_protocol_01/manifest.json)覆盖上下坡各自的 `progress` 与 `probe`。从 `aef7081` 导出三个本地 Python 包及原参数文件到独立证据目录，避免可编辑安装在两臂之间变化。原场景、原权重和已编译插件都只读。运行器只前置这份私有 Python 路径并核对导入。对照[冻结后复核](../../evidence/garage/probe_protocol_01/pinned_checks/summary.json)，修正包路径后四组每组 47 项散列、实际规划器参数和其他预检字段逐项一致。另对原 3.6 m 显示配置与 91 帧实录做了离线回归。此处只证明准备就绪。旧版和新版导航存在源码变动，单独比较旧 `progress` 与新 `probe` 不能隔离前缀策略的影响。默认显示入口保留 3.6 m 目标与 `progress`。

下列命令从 `scout_ws` 执行。第一条仅复查源码和预检资料。后两条是域 79 的独立闭环命令，仅在已协调的 GPU 时段串行使用。首次执行后重跑必须更换 `GARAGE_RUN_NAME`。若需同版普通前缀对照，使用同一私有启动脚本、更换为独立记录名并显式传 `prefix_profile:=progress`。请保持位置参数为 `navigation slope`。位置参数 `probe` 单独运行运动学探针，不启动规划器。

```bash
cd /home/orin/Documents/ChatGPT/论文/scout_ws
P=evidence/garage/probe_protocol_01
python3 -B experiments/garage/check_protocol.py "$P" --pinned
env -i HOME=/home/orin USER=orin PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 \
  GARAGE_RUN_NAME=grade10_down_probe_01 /bin/bash "$P/pinned/run.sh" navigation slope \
  spawn_xyz:=40,39,3.17 spawn_yaw:=1.5707963267948966 goal:=0,10,1.5707963267948966 \
  direction_audit:=true max_frames:=320 prefix_profile:=probe
env -i HOME=/home/orin USER=orin PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 \
  GARAGE_RUN_NAME=grade10_up_probe_01 /bin/bash "$P/pinned/run.sh" navigation slope \
  spawn_xyz:=40,49,2.3835852653 spawn_yaw:=-1.5707963267948966 goal:=0,-10,-1.5707963267948966 \
  direction_audit:=true max_frames:=320 prefix_profile:=probe
```

新方向审计记录器额外归档第 144–146 帧完整 HT 压缩 CDR，限于当天实际收到的消息。帧号仅独立只读订阅端使用。每臂关停后先检查 `finish.log`、各进程退出码和当前 `run.json`，保留原始控制台日志。下面以新下坡记录为例。上坡同时更换两个目录的方向名。仅在首次整理新记录时复制过程日志、生成扫体和拒绝摘录，后续复算只读归档。

```bash
R=evidence/garage/grade10_down_probe_01
A=evidence/garage/grade10_down_01
python3 -B experiments/garage/check_protocol.py "$P" --pinned --run "$R"
cp -n "experiments/garage/.build/$(basename "$R").log" "$R/process.log"
experiments/garage/verify.sh "$R"
OPENBLAS_NUM_THREADS=1 python3 -B experiments/garage/refusal_lane.py "$R" "$R/process.log" > "$R/refusal.json"
OPENBLAS_NUM_THREADS=1 python3 -B experiments/garage/compare_prefix.py "$A" "$R" --steps
```

若使用新同版 `progress` 与 `probe` 作对照，运行 `compare_prefix.py 新普通前缀目录 新探测前缀目录 --anchor "$A" --steps`。历史锚点只在离线指明第 145 帧和原 7 格，不能输入规划器。[对比工具](compare_prefix.py)逐帧比对最初 145 帧的点云数据散列、里程计位姿、命令、HT CDR 散列和路线，分别报告首次变化。v 帧授权的实际动作在 v+1 帧确认。工具分别统计新选前缀、续用旧路径、前进、倒车、转向和停车，记录原缺格首次可评分时间、首次越过旧停车位、完整目标路线和实际到达。

启用 `probe` 时会优先尝试常规 `measured_hub` 或 `prior_boundary`，之后才尝试 `direction_probe`，再尝试 `observation_detour`。只有新选的 `direction_probe` 有对应版本与起姿的 `probe_proof` 且下一帧有实动，才计作探测动作。转向不能计为前进，计划中的返回证明也不能计为实际返回。已获替代前缀时，导航状态可能没有保留先前的搜索失败码。只按原始回执报告可证实的原因。对旧 7 格的读取仅能核验中心线同向整格前进的必要条件，侧移或转向由独立姿态、扫体和授权回执另查。

### 冻结四组实测结果

[同版四组汇总](../../evidence/garage/probe_protocol_01/report.json)和[进程退出记录](../../evidence/garage/probe_protocol_01/released.json)来自串行独立运行。每个方向中，两个配置前 145 帧的点云散列、实姿、控制和 HT CDR 散列相同。第 145 帧首次换路，第 146 帧实体动作首次不同。

| 方向 | 前缀配置 | 结束帧 | 水平进展 | 实测结果 |
|---|---|---:|---:|---|
| 下坡 | progress | 320 | 5.76 m | 第 145 帧连接预算耗尽，停车 175 步 |
| 下坡 | probe | 320 | 6.72 m | 第 169 帧起反复微转，未到达 |
| 上坡 | progress | 320 | 5.76 m | 第 145 帧连接预算耗尽，停车 175 步 |
| 上坡 | probe | 251 | 10.00 m | 250 步前进，终点实姿和全车扫体通过 |

两向 `probe` 都在第 145 帧选用常规 `measured_hub` 前缀并前进 24 步，未触发 `direction_probe` 或 `observation_detour`。原缺分的七个前缘在第 146–152 帧逐个获得有效分数。两个 `progress` 对向共同实走 38 条边，两个 `probe` 对向共同实走 64 条边。后者覆盖两个起点先验之外的 2.56 m 中段，逐步核实 494 格直接支撑和双向前缘。此处四组来自同一坡段。回调反序使端到端计时失效，报告仅使用 CUDA 事件时间。

[下坡接入审计](../../evidence/garage/grade10_down_probe_01/ingress.json)从第 169 帧的实姿开始，位置距格点约 3.73×10⁻¹⁰ m。该差值超过旧接入阈值，又小于执行器的位置容差。旧路径开头为 `-R+`，后续回执共 151 步交替微转，XYZ 始终不动，无运动拒绝。[余段检查](../../evidence/garage/grade10_down_probe_01/stalled_lane.json)核对了 152 帧支撑和方向。上坡同帧的误差约 2.2×10⁻¹⁴ m，直接前进。原始第 169 帧仅存路径摘要、首个后继、动作串、完整 HT 散列与窄带，未保留整条 Path 或整帧 HT 字节。

### 最小接入修复复验

[第二窗口预检](../../evidence/garage/ingress_protocol_01/preflight.json)从同一冻结快照派生。47 项运行源码中只替换 `scout_navigation/engine.py`，逐行核对[接入补丁](../../evidence/navigation/grade_candidate/stable/ingress.patch)。保留单目标、320 帧上限、`prefix_profile:=probe`、所有安全门和 17,393 格固定先验。新增的[独立旁录](capture_ingress.py)只订阅域 79 已有的 `/scout/ht`、`/scout/path`、`/scout/odom`、`/scout/navigation_status` 和 `/scout/execution_status`，只保存第 167–173 帧的 CDR。该订阅会增加传输和记录负荷。修复后的录制不能代替旧版未留存的原始消息。

下列命令在新的专用终端从 `scout_ws` 离线复核。启动前必须能访问原始只读模型、冻结源码和原私有插件。每臂实际启动命令另见预检文件里的 `proposed` 和独立的 `down_launch.bash`、`up_launch.bash`，各运行器拒绝复写现有试验目录。私有快照包含较早的 `scout_bringup`，不支持主入口随后新增的 `grade` 预设。复核结束后关闭该终端，使用新终端加载主安装运行主入口及其测试。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
P="$(realpath evidence/garage/ingress_protocol_01)"
G=experiments/garage
export PYTHONPATH="$P/pinned:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B "$G/prepare_ingress.py" "$P" --imports --sealed
for d in down up; do
    R="evidence/garage/grade10_${d}_ingress_01"
    python3 -B "$G/capture_ingress.py" --verify "$P/${d}_capture" "$R"
    python3 -B "$G/audit_ingress.py" "$R"
done
python3 -B "$G/compare_ingress_study.py"
python3 -B "$G/release_ingress.py" "$P"
python3 -B "$G/ingress_report.py" "$P"
```

[修复后两组汇总](../../evidence/garage/ingress_protocol_01/report.json)与[共同路段检查](../../evidence/garage/ingress_protocol_01/ingress_opposed.json)均已完成。两组各 251 帧、250 次前进，无反复微转或运动拒绝，均到达 10 m 目标，实际三维路程各 10.030812 m。高度变化各约 0.785612 m，方向相反。全车离开本组起点先验后的完整运动区间，下坡 162 个、上坡 160 个，回读与授权扫体均只有实测支撑，方向门均有分数。两起点先验之外共同通过 64 条边，共 2.56 m。每组抽查 2,259 束，五话题窗口各 42 条原始消息逐条对齐。每组都有 7 帧跨话题回调反序，不报告端到端时延。

| 与旧 probe 的逐帧对照 | 虚拟接入格首次差异 | 路径首次差异 | 实体、控制、点云与 HT 首次差异 |
|---|---:|---:|---|
| [下坡](../../evidence/garage/ingress_protocol_01/down_comparison.json) | 162 | 169 | 170 |
| [上坡](../../evidence/garage/ingress_protocol_01/up_comparison.json) | 67 | 73 | 全部 251 帧相同 |

下坡第 162–168 帧两组仍在复核相同的前缀。第 169 帧的入帧位姿、点云和 HT 散列相同，修复组接入动作改为 `F`，第 170 帧前进 4 cm。原上坡第 73 帧已有短接入 `+R-`，修复后改为 `F`，两版实际控制都持续前进。上坡的路径差异没有改变到达结果。此结论只针对同一坡段的这两次复验。

### 单目标转向与横滚试验

[转向预检清单](../../evidence/garage/turn_protocol_01/manifest.json)沿用修复后的私有启动器和 47 项运行文件。实测参数相对修复后下坡组仅改为单个局部目标 `3.2,2.4,0`。仍从世界坐标 (40, 39) 朝正 y 出发，地图保持重力对齐。该目标水平距离 4 m，朝向变化 90°，位移不与 16 个离散平移方向中的任何一个平行。规划器可以自行选取前缀。未指定中间点、姿态序列或路径。

[原生几何资格](../../evidence/garage/turn_protocol_01/geometry.json)只用于独立校验。起点与终点位于同一坡面，原生高差约 −0.18855 m，终点朝正 x 时横滚预计 −4.492°。包含两端的切平面矩形按任意朝向的外接圆扩张，再核对支撑覆盖和三维干涉。终点任意航向的整车离起点 3 m 先验至少 0.31166 m。西侧反例有 10 个相交面，缺少约 0.2765 m² 支撑。上述数值不进入规划器。

除原有闭环、到达、支撑、净空与逐束抽查外，本次只读审计另查实际运动。实测净偏航变化至少 89°，两段平移各至少 0.20 m，行进轴按模 180° 至少相差 15°。同号横滚绝对值至少 3° 的连续平移须达到 0.40 m，每步起终两端都要满足。转向、停车、换挡或方向变化会截断连续段。另按原生坡面检查是否实际先下坡再横坡。原地倾斜和前后微转不能累计成横坡距离。全车离圈只计整个插值扫体均在圈外的完整区间。

复核预检时在新的专用终端从 `scout_ws` 执行下列命令。默认只读，不启动 DDS。两次对比均成功时退出码为零。私有环境仅用于这套试验，主入口及其测试另开新终端。既有 3.6 m 主入口保持原设置。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
G=experiments/garage
P=evidence/garage/turn_protocol_01
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="$PWD/$G/.build/roslogs" ROS_HOME="$PWD/$G/.build/ros"
export PYTHONPATH="$PWD/evidence/garage/ingress_protocol_01/pinned:$PYTHONPATH"
python3 -B "$G/qualify_turn.py" | cmp - "$P/geometry.json"
python3 -B "$G/turn_study.py" | cmp - "$P/manifest.json"
```

仅在协调好的域 79 独占窗口使用 `python3 -B "$G/turn_study.py" --execute`。它拒绝覆盖已有试验。只读观察器先就绪，再由原启动器发起闭环。观察器保存每帧原始 HT、Path、里程计、导航和执行回执，压缩 CDR 置于本机 NVMe，清退回执为 `$P/released.json`。若有缺失，应保留错误与首拒，不能补造。完成后按下列命令独立检查。

```bash
R=evidence/garage/turn32x24_01
C=/mnt/data/scout_research_20261219/garage/turn32x24_01
# 首次整理新试验时生成 sweep.json、beams.json 和 result.json
"$G/verify.sh" "$R"
python3 -B "$G/capture_turn.py" verify "$R" "$C"
python3 -B "$G/audit_turn.py" "$R" --steps
python3 -B "$G/audit_turn_surface.py" "$R"
python3 -B "$G/audit_turn_scores.py" "$R" "$C"
```

当前离线回归包含修复后两向各 7 张真实 HT 和每组 42 份同戳消息，每组 14 个前缘读数均有分。错配方向、将七帧档案当作全程都被拒绝。两向各 7,028 个额外轮宽点均有支撑。旧直行组在[非直行反例核验](../../evidence/garage/turn_protocol_01/straight_negative.json)中因无连续带横滚平移、无两个持续行进轴及无净转向被拒绝。这些回归仅验证独立检查程序。前缘候选由实际动作离线计算，不能认定为规划器内部逐次访问的格子。原始分数、掩码、历史、先验与整条计划的门计数分别报告。

## 独立运动学审计与刚体接触参照

[首次坡上转向](../../evidence/garage/turn_protocol_01/independent/HANDOFF.md)的运动学仿真 95 帧到达，原监视器缺第 37 帧 HT，标准计时和释放单未生成。旁录完整性、进程观察与其[版本边界](../../evidence/garage/turn_protocol_01/independent/PROCESS_VERSION.md)分开保留。

[独立单进程 CPU 参照](ode_reference/README.md)仅在本机用轮轴和接触积分，未接入上述仿真。直行[四组合对照](../../evidence/garage/ode_02/FOUR_ARMS.md)的 24 组都通过核心和终点，近墙六组上坡停车回滑超限。转向[六组参考跟踪](../../evidence/garage/ode_turn_01/HANDOFF.md)均未满足逐条误差门。未用旧地图替代实际偏离后的感知。
