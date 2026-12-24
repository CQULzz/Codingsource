# Scout ROS 2 Humble

[中文交接手册与实测验收](HANDOFF.md)

从仓库根目录执行 `./scout`。构建和启动任务会自动加载 Humble，运行时加载本工作空间，限定 ROS 本机通信，使用 CycloneDDS。离线核验与查看器使用 Python 3 标准库。每次只运行一个任务。无参数时只检查回放配置，不启动节点。原始 ROS 2 入口和分包接口均保留。

## 环境

目标为 Ubuntu 22.04 ARM64、Jetson Orin、Python 3.10、ROS 2 Humble、colcon、CycloneDDS、RViz、grid_map 和 rviz_2d_overlay。新终端不要预先加载其他 Scout 工作空间。构建回放版不要求 Gazebo。完整仿真版还要准备 Gazebo Classic SDK、CUDA 和场景。请先阅读[感知配置](scout_ws/src/scout_perception/README.md#在新目录部署)与[仿真配置](scout_ws/src/scout_sim/README.md)。配置文件中的本机路径可按说明覆盖。

项目包含五个协作包。scout_perception 从点云生成方向地图，scout_navigation 验证整车路径，scout_exploration 选择探索目标，scout_sim 提供仿真和控制，scout_bringup 统一启动与显示。外部 HT 和建图权重、GPU Python 环境、bag、场景、SDK 与本机 evidence 档案不随 Git 分发。回放不发布底盘控制，仿真仅控制虚拟实体。本分支未接实车驱动。

导航构建时会尝试编译可选的 C++17 网格扩展。要启用它，请预先准备 C++17 编译器和与当前 Python 配套的开发头文件（Ubuntu 系统 Python 可用 `g++` 和 `python3-dev`）。默认 `SCOUT_GRID_BACKEND=auto`，启动日志显示 `grid_backend=native` 或 `grid_backend=python`。扩展缺失或仍为缺少新接口的旧版时自动使用 Python。显式设置 `SCOUT_GRID_BACKEND=native` 可在这两种情况下中止，`SCOUT_GRID_BACKEND=python` 可强制回退。升级后重新执行 `./scout build`，仅更新 Python 源码不会重新编译扩展。感知默认 `SCOUT_PERCEPTION_PROFILE=optimized`，可设为 `reference` 对照原始计算。两项都要在启动进程前设置。

## 获取代码和配置资产

```bash
git -c core.autocrlf=false clone -b codex/scout-ros2-20261223 https://github.com/CQULzz/Codingsource.git
cd Codingsource
./scout --help
```

已具备同一轮 Indoor 或 Tunnel 的两份记录时，可直接跳到下方的离线核验和查看步骤。仅运行离线工具时，Linux 上需 Bash、`realpath` 和 `/usr/bin/python3`，无需构建。

先将示例中的外部目录换成本机绝对路径。在同一终端设置以下变量，`HT` 指向 HT 模型，`BAG` 只在十月回放时使用。脚本启动 ROS 前会切入 `scout_ws`，传给启动参数的相对路径会从该目录解析。

```bash
export SCOUT_ASSETS="$(realpath source/home/lzz)"
export SCOUT_MAPPER_WEIGHTS=/data/scout/weights.dat
export SCOUT_GPU_ENV=/opt/scout/py310-venv
export CUDA_PATH=/usr/local/cuda-12.6
HT=/data/scout/student_best_epoch_weights.pth
BAG=/data/scout/rosbag2_2026_10_28-17_00_43
```

完整仿真在首次构建前还要设置以下三项。`SCOUT_ARCHIVE` 指向含场景与车模的外部归档，`SCOUT_WORK` 指向包含 `sim_arm64` 的父目录。SDK 需要 `prefix`、`sysroot`、`ros_overlay/install` 下的 `gazebo_msgs` 和 `gazebo_ros`，以及 `offline_models`。仅有仓库内的脚本或系统 `gzserver` 无法替代它。改换 SDK 后请使用干净构建目录。

```bash
export SCOUT_ARCHIVE=/data/scout/archive
export SCOUT_WORK=/opt/scout/workspace
export CUDA_ROOT="$CUDA_PATH"
```

## 选择构建方式

**四包回放。** 无需 Gazebo。下例用十月录制运行 22 帧并自动退出。删去 `rviz:=false` 可在图形终端观察。十月默认 22 帧，九月默认 48 帧。要播放全部录制，请显式设置 `max_frames:=0`。`hold:=false` 会在回放结束后退出。

```bash
./scout build replay
./scout args
./scout check replay recording:=october weights:="$HT" bag:="$BAG"
./scout replay recording:=october weights:="$HT" bag:="$BAG" max_frames:=22 hold:=false rviz:=false
```

**连续录制回放提速。** 先确认上面的 22 帧通过，再按需启用 `overlap_replay`。下例在上一帧等待规划回执期间预处理下一帧。最多预处理一帧，当前帧拿到同戳回执后才允许发布下一帧的时钟、TF、里程、点云和地图。逐帧处理，默认仍按顺序串行运行。此选项仅限 `sync_nav:=true`、`step:=false`、`step_from:=0` 的录制回放。仿真不接受此参数。

```bash
./scout check replay recording:=october weights:="$HT" bag:="$BAG" sync_nav:=true overlap_replay:=true
./scout replay recording:=october weights:="$HT" bag:="$BAG" sync_nav:=true \
  overlap_replay:=true max_frames:=0 hold:=false rviz:=false
```

回放吞吐量与单帧延迟分别计量。需要核验完整性时，请另存 `record` 和终端日志，按[性能说明](scout_ws/src/scout_navigation/PERFORMANCE.md)检查每个话题和回执。仿真频率以实体回读的实际墙钟为准。

**五包仿真。** 包含回放能力。如需验证一次日志完整的导航，完成下面的预检后转到下一节。在 ARM64 上，即使 `rviz:=false`，启动描述仍会查找 `grid_map_rviz_plugin` 和 `rviz_2d_overlay_plugins`。

```bash
./scout build
./scout args
./scout check navigation scene:=indoor goal:=1.2,0,0 weights:="$HT"
./scout check exploration scene:=indoor policy:=pair weights:="$HT"
```

`./scout check` 不启动节点。导航预检核对已安装的仿真包、参数、HT 路径与指定的 `record` 文件是否已存在。它不验证场景、SDK、`sim_record_dir`、模型推理或实际运动。完整的感知文件核验见[交接手册](HANDOFF.md)。

在图形终端可分别启动以下示例。每次只选一行，按 Ctrl+C 并等待全部进程退出后再启动下一项。定时返航默认关闭，最后一行按仿真时钟触发，不能保证返回成功。

```bash
./scout navigation scene:=indoor goal:=3.2,0,0 weights:="$HT"
./scout exploration scene:=tunnel policy:=pair weights:="$HT"
./scout exploration scene:=indoor policy:=pair_path_ticks return_after_s:=30 return_profile:=detour weights:="$HT"
```

Garage 另需[独立插件和资产](scout_ws/experiments/garage/README.md)。依次执行 `./scout build garage`、`./scout check garage grade:=turn weights:="$HT"` 和 `./scout garage grade:=turn weights:="$HT"`。完整参数和限制见[演示手册](scout_ws/tools/SCOUT_DEMO.md)和[研究记录](scout_ws/README.md)。

## 记录、核验与查看一次导航

以下示例沿用上面的 `HT` 和完整仿真配置。已有记录时跳过第 1 步，把第 2 步和第 3 步中的两个输入路径替换成自己的文件。两份记录必须来自同一轮 0.1 秒步长的 Indoor 或 Tunnel 同步仿真。仅有回放 bag、任务摘要或截屏无法还原仿真实体轨迹。

**1. 生成两份配套记录。** 从仓库根目录执行。`record` 是新文件，`sim_record_dir` 是尚不存在的新目录，两者都使用绝对路径，分别放在同一个新父目录下。请勿预建文件或子目录。`SCOUT_SIM_TRACE_RECEIPTS=1` 让执行器在轨迹中保存对应导航回执。车辆到达后，等轨迹中连续出现静止读回，再按 Ctrl+C 并等待所有进程退出。下一步沿用本终端的 `OUT`。

```bash
OUT="$(mktemp -d "$HOME/scout-nav.XXXXXXXX")"
printf '%s\n' "$OUT"
export SCOUT_SIM_TRACE_RECEIPTS=1
./scout navigation scene:=indoor goal:=1.2,0,0 weights:="$HT" rviz:=false \
  record:="$OUT/nav.jsonl" sim_record_dir:="$OUT/nav"
```

**2. 对照规划与实体读回。** 两个文件须来自同一轮 Indoor 或 Tunnel 仿真。目标为地图坐标 x、y（米）与朝向（弧度）。核验会区分到达中间路点和最终停稳。固定目标用 `--goal` 传入独立的期望值，省略时按记录中的最终目标核对。任务中人为换点不属于这项核验。只有退出码为 0 且 `ok=true` 才算通过。`mission_satisfied=true` 和 `evidence_complete=false` 同时出现时，仍按记录不完整处理。

```bash
./scout audit --mode navigation --events "$OUT/nav.jsonl" \
  --trajectory "$OUT/nav/trajectory.jsonl" --goal 1.2 0 0
```

**3. 生成离线 HTML。** 请指定已有目录下的新 `.html` 文件名，工具拒绝覆盖已有文件或链接。用浏览器打开输出文件即可回放。即使轨迹看起来到达，缺失的观测或签收也不能靠绘图补齐。

```bash
./scout view --events "$OUT/nav.jsonl" --trajectory "$OUT/nav/trajectory.jsonl" \
  --output "$OUT/nav.html"
printf '%s\n' "$OUT/nav.html"
```

这两条离线命令在切换到工作空间之前执行，相对路径以调用命令的目录为准。可在任意目录用脚本的绝对路径调用。它们不加载 ROS、GPU 或 Gazebo。运行 `./scout audit --help` 和 `./scout view --help` 查看参数。

[任务核验](scout_ws/tools/check_mission.py)退出码为 0 表示所选模式的检查通过，1 表示任务条件未满足，2 表示输入无效或证据不完整。输入格式错误时可查看 `error`。若启动时更改过速度上限，请按原值传入 `--sim-speed` 和 `--sim-turn-rate`，默认分别为 0.6 m/s 与 1.2 rad/s。

普通自主探索使用 `--mode exploration`，要求自主到站停稳、换到不同目标后重新平移，并新增实测覆盖。定时返航使用 `--mode return`。这两种模式都不传 `--goal`。返航需先有自主出发，再切换返航并驶回初姿，最后由后续静止读回确认。记录需覆盖全过程。1.2 米导航位于起点 3 米先验内。需要核实 0.97 m × 0.74 m 整车包络在先验外完成至少一个完整平移区间时，追加 `--require-outside-prior`。车心越界不能满足这项要求。

`missing_consumed_versions` 列出已执行区间所缺的关键记录。停机时最后一帧尚未用于下一步，其未齐话题单列在 `unconsumed_tail_missing`。旧轨迹整场未记录 `source_status` 时，核验使用已发布的导航状态。混合两种格式会被拒绝。

[查看器](scout_ws/tools/mission_viewer.py)把本帧计划和本帧收到的上一步回读分开显示。紫色菱形表示与规划状态一致的同戳发布目标，琥珀色圆环表示本帧获准的局部站。局部站需要同戳规划、目标和路径摘要相互吻合。证据缺失或冲突时请查看提示。彩线连接实体回读位置，不能用它还原计划中的所有路点。定时返航时可用“局部站”和“重接整路”事件检查两个中间目标，见[本次 Indoor 返航实例](HANDOFF.md#12-月-24-日-indoor-探索与定时返航)。

查看器用 0.93 m × 0.70 m 车框提示首次整车离圈的回读。`audit --require-outside-prior` 另按 0.97 m × 0.74 m 包络检查完整平移区间。任务核验只比较摘要和实体回读，几何扫掠另按[交接手册](HANDOFF.md)检查。两者都不能证明实车安全。

## 直接调用 ROS 2

```bash
source /opt/ros/humble/setup.bash
source scout_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch scout_bringup scout.launch.py mode:=replay check_only:=true recording:=october weights:="$HT" bag:="$BAG"
```
