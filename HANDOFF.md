# Scout ROS 2 项目交接手册

2026-12-25 更新 · 适用于分支 `codex/scout-ros2-20261223` · [12 月 23 日原始验收代码 bd88929](https://github.com/CQULzz/Codingsource/commit/bd889291353dceea6f6f74265977409d8e0799e2)

**接手第一件事是复现 22 帧回放，再用 Indoor 验证定点导航和返航。** 三项均在配好依赖的 Jetson Orin 上从干净克隆跑过。适用范围为录制数据和仿真。仓库没有实车底盘驱动，回放不发车控命令。此页记录发布版，根目录 README 下半部分为更早的研究原型说明。

[快速启动](ROS2.md) · [GPU 感知耗时、复测与回退](scout_ws/src/scout_perception/PERFORMANCE.md) · [导航提速与 ROS 频率复测](scout_ws/src/scout_navigation/PERFORMANCE.md) · [演示与参数](scout_ws/tools/SCOUT_DEMO.md) · [源码](scout_ws/src) · [实验历史](scout_ws/README.md)

## 1. 确认接手的代码

在新终端执行，避免继承其他工作空间的安装路径。后续命令均从仓库根目录运行。已有克隆时只核对分支和提交，不要覆盖未提交改动。

```bash
git -c core.autocrlf=false clone --single-branch -b codex/scout-ros2-20261223 https://github.com/CQULzz/Codingsource.git
cd Codingsource
git status -sb
git log -1 --oneline
./scout --help
```

原开发机另有独立的 `scout_ws` 研发目录。开发提交号与 GitHub 发布提交号分开管理。交接文档提交之后分支 HEAD 会变化，精确复测可在单独目录克隆上述实测提交。不要混用不同版本的 `build/` 和 `install/`。

## 2. 交接时需要一起准备的资源

目标环境为 Ubuntu 22.04 ARM64、Jetson Orin、Python 3.10、ROS 2 Humble、colcon、CycloneDDS、RViz、grid_map、rviz_2d_overlay。实测感知使用 CuPy 12.3.0、NVIDIA PyTorch 2.4.0a0 和 CUDA 12.6 运行时。仿真需 Gazebo Classic 11 开发环境、C++17、Eigen3、pkg-config 及支持 sm_87 的 CUDA 编译器。

| 资源 | 原机位置或参数 | 换机要点 |
|---|---|---|
| 感知源码与标定 | `SCOUT_ASSETS` 默认 `/mnt/data/lzz/Scout_project/home/lzz` | 可用仓库 `source/home/lzz` 的固定源码。保留原文件和换行，权重与数据另配 |
| HT 与高程权重 | `weights:=` 指向 `student_best_epoch_weights.pth`，`SCOUT_MAPPER_WEIGHTS` 指向 `weights.dat` | 两者都需要，按[感知部署说明](scout_ws/src/scout_perception/README.md)校验 |
| GPU 环境 | `SCOUT_GPU_ENV` 默认 `/mnt/data/lzz/Orin/workspace/build/leader/s02/bv-gpu` | 保留 Python 3.10 环境及对应的 cuDNN、cuSPARSELt 库。感知读 `CUDA_PATH` |
| 十月录制 | `recording:=october` 配合 `bag:=绝对目录` | 原始 `rosbag2_2026_10_28-17_00_43` 目录，包含元数据、数据库和配套标定。默认路径见 [runtime.py](scout_ws/src/scout_perception/scout_perception/runtime.py) |
| 仿真编译 | `SCOUT_WORK` 默认 `/mnt/data/lzz/Orin/workspace`，`CUDA_ROOT` 默认 `/usr/local/cuda` | SCOUT_WORK 指向包含 sim_arm64 的父目录，完整 SDK 需另备。改路径后在新构建目录验证 |
| 场景与车模 | `SCOUT_ARCHIVE` 或 `sim_archive:=` | 需要 CMU AEDE 场景、车体及雷达资源。详见[仿真依赖](scout_ws/src/scout_sim/README.md) |
| 实验档案 | `scout_ws/evidence/` 和原机数据盘 | 大型归档独立移交。仓库中的历史报告链接可能指向本机文件，缺少这些文件不影响源码构建 |

模型、录制、SDK、实验原件与账号凭据不随本次源码发布。换机时先按上表补齐对应任务的依赖。按[运行说明中的配置示例](ROS2.md#获取代码和配置资产)设置环境变量。在同一终端保留 `HT` 和 `BAG`，预检和实跑都显式传入这两个资产的绝对路径。只做仿真时无需准备 `BAG`。

## 3. 构建与预检

以下为完整五包流程。仅做回放时将首行替换为 `./scout build replay`，跳过两项仿真预检。只做仿真时跳过录制预检。

```bash
./scout build
./scout args
./scout check replay recording:=october weights:="$HT" bag:="$BAG"
./scout check navigation scene:=indoor goal:=1.2,0,0 weights:="$HT"
./scout check exploration scene:=indoor policy:=pair_path_ticks return_after_s:=3 weights:="$HT"
```

完整构建应显示五包完成。要复测本轮导航提速，请先准备 `g++` 和匹配 Python 的开发头文件（系统 Python 可用 `python3-dev`），检查启动日志中的 `grid_backend=native` 和 `compute_profile` 为 `optimized`。默认 `SCOUT_GRID_BACKEND=auto`，扩展缺失或仍为缺少新接口的旧版时回退至 Python。要复现性能数据，请在本版源码下重新执行 `./scout build` 并设 `SCOUT_GRID_BACKEND=native`。设为 `python` 可禁用扩展。感知用 `SCOUT_PERCEPTION_PROFILE=reference` 切换参考实现。Garage 额外执行 `./scout build garage` 和 `./scout check garage grade:=turn weights:="$HT"`。预检不启动节点或推理，完整资产核验见[感知部署说明](scout_ws/src/scout_perception/README.md)。

`./scout` 只在自身进程中加载 ROS。要在当前终端运行下列独立文件检查，需显式加载 Humble 和本次安装。按任务选择最后两行中的一行。十月检查默认读取并校验整个数据库，可能需要较长时间。

```bash
source /opt/ros/humble/setup.bash
source scout_ws/install/local_setup.bash
python3 -B -m scout_perception.check_assets --source bag --recording october --weights "$HT" --bag "$BAG"
python3 -B -m scout_perception.check_assets --source sim --weights "$HT"
```

## 4. 三项实跑验收

在同一 Bash 终端依次运行。脚本仅允许本机 ROS 通信，Indoor 和 Tunnel 共用域 77，Garage 用域 79，回放默认域 85，本次回放用 97。避免在同一域并行跑任务。每轮使用新目录，确保磁盘空间足够。以下输出保存在用户主目录，可将第一行改成数据盘目录。请使用绝对路径。`record` 指向新文件，`sim_record_dir` 指向尚未创建的同级目录。请勿把 `record` 放在 `sim_record_dir` 下。新版示例设置 `SCOUT_SIM_TRACE_RECEIPTS=1`，使同步仿真把所用的导航回执写入轨迹。

```bash
OUT="$(mktemp -d "$HOME/scout-acceptance.XXXXXXXX")"
echo "$OUT"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export SCOUT_SIM_TRACE_RECEIPTS=1
./scout replay recording:=october weights:="$HT" bag:="$BAG" domain_id:=97 max_frames:=22 hold:=false rviz:=false record:="$OUT/replay.jsonl"
```

回放应在 22 帧后自行退出。首帧可能因 CUDA 编译等待数十秒。检查日志中 GPU 设备、同戳规划回执和结束帧。下两项需分别在停稳后按 Ctrl+C，等待节点退出再运行下一项。可在另一终端用 `tail -f` 查看对应的 `trajectory.jsonl`，将 `$OUT` 替换为上面打印的路径。

```bash
./scout navigation scene:=indoor goal:=1.2,0,0 weights:="$HT" rviz:=false \
  record:="$OUT/nav.jsonl" sim_record_dir:="$OUT/nav"
```

确认车心位于 (1.2, 0)，航向为 0，导航回执 `at_final_goal=true` 且执行器 `reached`。短段到达单独出现时仍可能未完成最终目标。

```bash
./scout exploration scene:=indoor policy:=pair_path_ticks return_after_s:=3 weights:="$HT" rviz:=false \
  record:="$OUT/return.jsonl" sim_record_dir:="$OUT/return"
```

等车辆离开起点并返回，观察连续静止回读。这里的 3 秒是启动此次返航测试的仿真时间阈值。默认 `return_after_s:=0` 关闭定时返航。正常长程任务按需要另设时限。

**新版本的离线核验入口。** 以下命令沿用上面的 `OUT`，在两场仿真停稳且全部进程退出后执行。将导航记录与同一轮的实体轨迹配对，返航使用另一组文件。需要系统 Python 3，无需启动 ROS。只在新版分支提供这两个入口，旧版验收命令和原机实测数据保留在下方。

```bash
./scout audit --mode navigation --events "$OUT/nav.jsonl" \
  --trajectory "$OUT/nav/trajectory.jsonl" --goal 1.2 0 0
./scout audit --mode return --events "$OUT/return.jsonl" \
  --trajectory "$OUT/return/trajectory.jsonl"
./scout view --events "$OUT/return.jsonl" --trajectory "$OUT/return/trajectory.jsonl" \
  --output "$OUT/return.html"
```

打开 `$OUT/return.html` 查看过程。重复生成时需换用新文件名。返航核验要求有去程、返航切换、回程和停稳的证据。两项短程任务均未驶出 3 米先验，不能加测 `--require-outside-prior` 并据此宣称已在圈外通行。退出码、相对路径和限制见[运行说明](ROS2.md)。核验记录不完整时，请保留原始文件排查。

**两场退出后做离线核查。** 以下命令检查实体轨迹的包络与支撑，打印各话题数量、规划结果和最终位姿。人工停止时可能多收到一帧里程计，核对已执行动作要看前一帧的同戳导航回执。

```bash
for task in nav return; do
  python3 scout_ws/src/scout_sim/scripts/check_sweep.py \
    "$OUT/$task/gazebo_mesh.f64" "$OUT/$task/trajectory.jsonl" || break
done
python3 - "$OUT" <<'PY'
from collections import Counter
import json, pathlib, sys
root = pathlib.Path(sys.argv[1])
for name in ("replay", "nav", "return"):
    rows = [json.loads(s) for s in (root / (name + ".jsonl")).read_text().splitlines()]
    nav = [r["result"] for r in rows if r["topic"] == "navigation_status"]
    print(name, Counter(r["topic"] for r in rows), Counter(n["status"] for n in nav))
    stamps = [n["stamp_ns"] for n in nav]
    assert stamps and stamps == sorted(set(stamps))
    for topic in ("points", "odom", "ht", "path"):
        got = [r["stamp_ns"] for r in rows if r["topic"] == topic]
        assert got[:len(stamps)] == stamps, (name, topic)
    if name == "replay":
        assert len(nav) == 22 and any(n["ok"] for n in nav)
        continue
    poses = [json.loads(s) for s in (root / name / "trajectory.jsonl").read_text().splitlines()]
    by_stamp = {n["stamp_ns"]: n for n in nav}
    for prev, cur in zip(poses, poses[1:]):
        if cur["signed_m"] or cur["turn_rad"]:
            ack = by_stamp[prev["stamp_ns"]]
            assert ack["ok"] and cur["nav_ack_ns"] == prev["stamp_ns"]
            assert cur["source_version"] == ack["version"]
    print(name, poses[-1]["odom_xyyaw"], poses[-1]["state"], nav[-1]["at_final_goal"])
    assert any(abs(p["signed_m"]) > 0 for p in poses)
    assert nav[-1]["at_final_goal"] and poses[-1]["state"] == "reached"
    expected = [1.2, 0, 0] if name == "nav" else poses[0]["odom_xyyaw"]
    assert max(abs(a-b) for a,b in zip(poses[-1]["odom_xyyaw"], expected)) < 0.001
PY
```

## 5. 原机验收基线

### 12 月 25 日导航优化与完整返航

对照 [145305e](https://github.com/CQULzz/Codingsource/commit/145305e6918d717556d843e1160a9efac747b82a)，在同一台 Jetson AGX Orin 上逐次运行，关闭 RViz。保留 HT8 原模型、FP32、4 cm、八方向评分和全部运动检查。两版使用各自的原生扩展。前三帧计入一致性检查，频率从第 4 个样本起按墙钟间隔计算。

| 实测位置 | 上一版 | 本版 | 核验 |
|---|---:|---:|---|
| 十月实录，默认串行回执 | 4.07 Hz | **4.34 Hz** | 358 帧均匹配，处理至回执中位 235.94 → 221.86 ms |
| 十月实录，可选预取回执 | 6.60、6.51 Hz | **6.74、6.73 Hz** | 各 358 帧，运行到文件末尾 |
| Indoor，3 秒切返航 | 3.19 Hz | **3.30 Hz** | 62 个授权区间，2.32 m 后回到初姿 |
| Indoor，30 秒切返航 | 2.44 Hz | **2.80 Hz** | 去程 3.00 Hz、返程 2.67 Hz，745 个授权区间，22.69 m 后回到初姿 |

**实车尚未测试，仿真未达到稳定 10 Hz。** 长程每步平均 357.72 ms，P95 为 454.49 ms。感知计算平均 109.34 ms。导航地图与规划平均合计 115.73 → 79.23 ms，导航日志至下次实体回读约 90.05 ms。预取只适用于连续录制回放。十月实录仅 3 帧得到核准路径，拒绝和搜索耗尽也计入回执频率。

升级时重新构建扩展，确认日志 `grid_backend=native`。`geometry_setup_ms` 是处理回调前生成静态模板的时间，本次串行启动约 500 ms。出现旧扩展缺接口时，`auto` 会切到 Python，`native` 会提示重建。详见[模块占比、最慢区间、退出警告与复测命令](scout_ws/src/scout_navigation/PERFORMANCE.md)。

**验收范围。** 五包构建和启动预检通过。另从待发布的源码导出独立四包回放版，十月前 22 帧回执和受检话题均与旧版匹配。固定输入导航共 504 帧通过地图、路径与消息比对，九月的 P95 略升。长程归档离线重建 745 帧，核对 9,685 个文件的清单与哈希。长程退出时出现一次 `rclpy` 订阅协程警告，发生在停稳并发出 SIGINT 后，五个进程正常退出。全部已执行间隔的回执完整。

配齐外部历史档案与研究仓库历史后，合并回归 560 项通过。另用强制 Python 后端通过 141 项导航检查，启用 C++ 未定义行为检查器通过 54 项网格测试。这些测试有重叠。缺扩展时另核对 12 帧自动回退的结果与消息。单独克隆 GitHub 不含外部档案和权重，先按第 2 至 4 节准备资源并验收。

### 12 月 24 日性能版复测

本轮在 Jetson AGX Orin 上对照 [b304e37](https://github.com/CQULzz/Codingsource/commit/b304e370ce6e356dd4e8389f2de30b90a28c4906)。保持原模型、FP32、4 cm 网格、八向评分、先验范围和运动检查。关闭 RViz。除前三次预热外，频率按实际墙钟间隔计算。预热帧同样检查内容。

| 任务 | b304e37 | 本次实测 | 验收情况 |
|---|---:|---:|---|
| 十月全程回放，默认串行 | 2.35 Hz | **4.07 Hz** | 358 次同戳回执，原始消息处理至回执中位 423.41 → 235.94 ms |
| 十月全程回放，可选预取 | 无此选项 | **6.60、6.51 Hz** | 两轮各 358 帧，逐帧回执和受检话题摘要均与旧版一致 |
| Indoor 闭环，3 秒切返航 | 2.55 Hz | **3.19 Hz** | 63 次实体回读，62 个授权间隔，路程 2.32 m，回原位停稳 |
| Indoor 闭环，30 秒切返航 | 未做此项配对 | **2.44 Hz** | 去程 2.67 Hz，返程 2.31 Hz，22.69 m 后回到初姿，745 个受控间隔审计通过 |

**离 10 Hz 仍有差距。** 长程每步推进 100 ms 仿真时间，实际间隔中位数 399.76 ms，P95 为 514.89 ms。去程到返程，导航地图与路网更新均值从 74.44 增至 103.48 ms，感知计算均值约 113 ms。长程结果仅限本次定高仿真。未测试实车、制动或接触动力学。

[耗时占比和复测命令](scout_ws/src/scout_navigation/PERFORMANCE.md)包含单轮统计、前后对照与回退方法。连续回放可在上面的回放命令中加 `overlap_replay:=true`，并把 `max_frames` 改为 `0`。它只预处理下一帧，不提前发布，默认关闭。不要把回放速度当作仿真或实车控制频率。

感知四组共 525 帧，导航三组共 504 帧，分别通过结果和序列化字节比对。默认回放中，感知计算中位数从 172.83 降到 110.50 ms，导航地图更新和规划合计从 177.96 降到 59.60 ms。感知内部计时与回执端到端计时的差异见[感知配对结果](scout_ws/src/scout_perception/PERFORMANCE.md)。

**构建和回退验证。** 五包工作空间可构建。另从待发布的源码独立构建四包回放版，确认实际加载 ARM64 网格扩展，并用十月前 22 帧核对同戳回执和受检话题。配齐外部历史记录与研究仓库的旧提交后，合并回归 512 项通过，另有 CUDA 测试 33 项通过。强制 Python 后端的 127 项导航检查也通过，与前述回归有重叠。未编译扩展时已用 12 帧验证自动回退与消息一致性。单独克隆 GitHub 不含旧实验数据和研究仓库的全部历史，按上面的三项验收即可先验证部署。

### 12 月 24 日早期同步仿真复测

同步仿真把点云和 HT 发布端的历史深度调为 8，为独立记录器保留更多帧。在改动前的一轮 1.2 m 导航中，实体已经停稳，但审计记录缺少已用版本 21、28 的点云和版本 30 的 HT。`./scout audit` 对这组输入返回 2。执行器回执不能替代缺失的观测。

新版本通过 ROS 2 统一入口复测 Indoor，启用 `SCOUT_SIM_TRACE_RECEIPTS=1`，关闭 RViz。两轮均正常退出，再分别检查任务记录、实体轨迹与场景网格。

| 任务 | 受控区间与结果 | 独立场景检查 |
|---|---|---|
| 定点导航，目标 (1.2, 0, 0) | 32 次实体回读，31 个区间，行驶 1.20 m，最后一次静止读回确认到达 | 91 个扫掠区间、1,104 个地面探针未见异常 |
| 自主探索，默认 `pair` | 23 次实体回读，22 个区间，第 22 次确认停在 (0.8, 0)，第 23 次已向新目标恢复平移 | 64 个扫掠区间、780 个地面探针未见异常 |

本轮只验证了短程到达与换点。两组已执行区间所需的记录均完整，停机时最后一份尚未用于下一步控制的观测可能只有部分话题。两条轨迹都在起点 3 m 先验内。增加历史深度无法保证任意负载下不丢记录。

### 12 月 24 日早期 Indoor 探索与定时返航

本轮使用五包版和同一套外置资源。`return_after_s:=30` 表示从首次观测计时，先探索 30 秒仿真时间，再切换返航。沿用上面的 `HT`，从仓库根目录执行。新建父目录后不预建里面的文件和子目录。

```bash
RUN="$(mktemp -d "$HOME/scout-return30.XXXXXXXX")"
printf '%s\n' "$RUN"
export SCOUT_SIM_TRACE_RECEIPTS=1
./scout exploration scene:=indoor policy:=pair_path_ticks \
  return_after_s:=30 return_profile:=detour rviz:=false weights:="$HT" \
  record:="$RUN/audit.jsonl" sim_record_dir:="$RUN/feedback"
```

在另一个终端观察 `feedback/trajectory.jsonl`。等车辆返抵初姿、连续静止，且对应的导航回执确认最终目标后再按 Ctrl+C。待所有节点正常退出后，在原终端分别运行以下命令。

```bash
./scout audit --mode return --require-outside-prior \
  --events "$RUN/audit.jsonl" --trajectory "$RUN/feedback/trajectory.jsonl"
./scout view --events "$RUN/audit.jsonl" --trajectory "$RUN/feedback/trajectory.jsonl" \
  --output "$RUN/return30.html"
python3 scout_ws/src/scout_sim/scripts/check_sweep.py \
  "$RUN/feedback/gazebo_mesh.f64" "$RUN/feedback/trajectory.jsonl"
```

在浏览器打开 `$RUN/return30.html`，用事件按钮对照本帧计划和刚结束的上一步回读。紫色菱形标出同戳发布目标，返航时是初姿。琥珀色圆环标出获准的局部站。原始记录中可核对 `navigation_status` 的 `result.intermediate_target`、`result.planned_end` 和同戳 Path 末姿。

| 本次记录的规划版本 | 本帧计划 | 本帧收到的上一步回读 |
|---|---|---|
| v380 | 改用局部站 1，坐标 (7.68, −0.96) m | 车心还在 (8.56, −1.36) m |
| v410 | 改用局部站 2，坐标 (6.72, −0.96) m | 车心和朝向已对齐局部站 1 |
| v482 | 重接整路，当前计划直至初姿 | 车心和朝向已对齐局部站 2 |

局部站对齐只说明上一段的末姿，不能据此判断已经停稳或返航完成。已有旧页面时，请用新版 `./scout view` 读取原始配套日志并另选新文件名。

本次由 ROS 2 统一启动入口运行。关闭 RViz，同一时刻只运行一个仿真任务。以下数字来自一次已结束的试验，手动停机时刻会影响尾部帧数。

| 核对项 | 本轮实测 |
|---|---|
| 时间与记录 | 746 次实体回读对应 745 个受控区间，其中探索 300 个、返航 445 个。首末回读相隔 74.5 秒仿真时间，从启动前到进程回收及日志检查完成，实际用时 710.314 秒 |
| 切换与回家 | 第 301 个版本在 (10.20, −1.92, 0) 触发返航，途中到达两个实测枢纽。第 745、746 次回读均在起点静止，位置和朝向在数值精度内回到 (0, 0, 0) |
| 轨迹与覆盖 | 总路程 22.6932 m，返程 10.9027 m，其中倒行 8.6999 m。规划器累计去重实测面积从 3.8112 增至 95.9392 m²，仅靠先验支持的格子不计入 |
| 执行证据 | 745 个已执行区间均有同戳规划回执和所需记录。最后一次回读没有后续控制，缺少本帧的新导航结果等话题，不能多算一次规划 |
| 先验范围 | 按 0.97 m × 0.74 m 包络核验，338 个平移区间全程位于起点 3 m 圆外。计入跨界区间中完全在圈外的部分，圈外平移合计 15.0451 m |
| 场景几何 | 独立网格核验另用 0.93 m × 0.70 m 包络。2,785 个扫掠区间未见异常，33,432 个地面探针无缺失或超阈值 |

本轮首个实体回读间隔为 57.624 秒，包含首次 CUDA 使用和首次选站。单列首个间隔后，其余 744 个相邻回读间隔按主机时间统计，中位数为 822.268 毫秒，P95 为 1,145.429 毫秒。每个间隔推进 100 毫秒仿真时间，本场未达到实时。运行期间同机还有低优先级构建，未单独测量其影响。这些数据只描述本场闭环耗时，不能据此推断设备独占性能或实车频率。

`--require-outside-prior` 只要求至少一个完整平移区间的整车包络位于先验外。此轮仍启用起点先验，不能称为无先验运行。按每版下发的整条规划路径统计，探索阶段有 33 版使用车体先验、12 版使用方向先验，返航阶段分别为 80 版和 88 版。同一版可同时使用两类先验，这些次数也不能当成实际执行步数。以上只验证本场景的一次返航，未测多次成功率、接触动力学或实车安全。

### 12 月 23 日原始验收

| 项目 | 实测结果 | 解释 |
|---|---|---|
| 十月回放 | 22 组同戳结果，3 帧有路径，16 帧 `unsafe_ingress`，3 帧 `no_verified_hub` | 完成数据处理不代表每帧均有可行路线 |
| Indoor 导航 | 33 次实体回读，前进 1.20 m，终态 `reached` | 92 个扫掠区间无异常，1,116 个地面探针无缺失或超阈 |
| Indoor 探索返航 | 去程 1.16 m，总路程 2.32 m，回到 (0, 0, 0)，实测面积 3.8112 → 32.7056 m² | 63 次实体回读，178 个扫掠区间、2,148 个地面探针均通过 |

手动停止时间会影响最后几帧的数量。该短程全程在起点 3 m 先验范围内，不能据此证明无先验探索或长程返航。此次返航仿真步长为 100 ms，实际步间隔中位数约 491 ms，尚未达到实时 10 Hz。三项均未启用 RViz。定高仿真不验证打滑、制动和真实接触动力学。

## 6. 接手后从哪里排查

| 现象 | 检查顺序 |
|---|---|
| 找不到包、参数与文档不同 | 核对分支，在干净终端执行 `./scout args`。追踪[命令入口](scout)和[统一启动逻辑](scout_ws/src/scout_bringup/scout_bringup/scout.py) |
| 预检通过但没有点云或 HT | 检查 `scout_ws/log/ros/`、外置文件哈希、GPU 库和所选录制。先核对 `/scout/points` 与 `/scout/odom`，再核对 `/scout/ht` |
| 有地图却不走 | 查看 `/scout/navigation_status`、`/scout/path` 和 `/scout/execution_status` 的时间戳与拒绝原因。空路径表示撤销。[导航实现](scout_ws/src/scout_navigation/README.md) |
| 探索不再增长或频繁倒车 | 对照实测面积、目标序列和倒车里程，区分停驶与移动但无增量。[探索实现](scout_ws/src/scout_exploration/README.md) |
| Gazebo 启动失败 | 检查 SDK 与场景路径、域 77 占用和前一场是否退出。无界面运行时单独出现渲染窗口警告，需结合轨迹与回执判断 |
| 需要复现展示 | 在图形终端删去 `rviz:=false`，参考[演示手册](scout_ws/tools/SCOUT_DEMO.md)。Garage 有独立[操作说明](scout_ws/experiments/garage/README.md) |

后续优先复测长程返航、统计端到端延迟和逐帧拒绝原因，再评估实车接口。交付实验时同时保存 Git 提交号、启动参数、资产版本、审计 JSONL、实体轨迹及扫掠结果。把大文件留在单独的数据目录，避免把运行凭据、模型和原始录制加入源码提交。
