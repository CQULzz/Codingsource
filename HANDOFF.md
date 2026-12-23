# Scout ROS 2 项目交接手册

2026-12-23 · 适用于分支 `codex/scout-ros2-20261223` · [实测代码 bd88929](https://github.com/CQULzz/Codingsource/commit/bd889291353dceea6f6f74265977409d8e0799e2)

**接手第一件事是复现 22 帧回放，再用 Indoor 验证定点导航和返航。** 三项均在配好依赖的 Jetson Orin 上从干净克隆跑过。适用范围为录制数据和仿真。仓库没有实车底盘驱动，回放不发车控命令。此页记录发布版，根目录 README 下半部分为更早的研究原型说明。

[快速启动](ROS2.md) · [演示与参数](scout_ws/tools/SCOUT_DEMO.md) · [源码](scout_ws/src) · [实验历史](scout_ws/README.md)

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

模型、录制、SDK、实验原件与账号凭据不随本次源码发布。换机时先按上表补齐对应任务的依赖。下列命令按原机默认路径编写，改用外置文件时，预检和运行都传同一组路径。

## 3. 构建与预检

```bash
./scout build
./scout args
./scout check replay recording:=october
./scout check navigation scene:=indoor goal:=1.2,0,0
./scout check exploration scene:=indoor policy:=pair_path_ticks return_after_s:=3
```

完整构建应显示五包完成。只有录制数据时用 `./scout build replay`，跳过仿真任务。Garage 额外执行 `./scout build garage` 和 `./scout check garage grade:=turn`。预检不启动节点或推理，完整资产核验见[感知部署说明](scout_ws/src/scout_perception/README.md)。

## 4. 三项实跑验收

在同一 Bash 终端依次运行。脚本仅允许本机 ROS 通信，Indoor 和 Tunnel 共用域 77，Garage 用域 79，回放默认域 85，本次回放用 97。避免在同一域并行跑任务。每轮使用新目录，确保磁盘空间足够。以下输出保存在用户主目录，可将第一行改成数据盘目录。

```bash
OUT="$(mktemp -d "$HOME/scout-acceptance.XXXXXXXX")"
echo "$OUT"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
./scout replay recording:=october domain_id:=97 max_frames:=22 hold:=false rviz:=false record:="$OUT/replay.jsonl"
```

回放应在 22 帧后自行退出。首帧可能因 CUDA 编译等待数十秒。检查日志中 GPU 设备、同戳规划回执和结束帧。下两项需分别在停稳后按 Ctrl+C，等待节点退出再运行下一项。可在另一终端用 `tail -f` 查看对应的 `trajectory.jsonl`，将 `$OUT` 替换为上面打印的路径。

```bash
./scout navigation scene:=indoor goal:=1.2,0,0 rviz:=false \
  record:="$OUT/nav.jsonl" sim_record_dir:="$OUT/nav"
```

确认车心位于 (1.2, 0)，航向为 0，导航回执 `at_final_goal=true` 且执行器 `reached`。短段到达单独出现时仍可能未完成最终目标。

```bash
./scout exploration scene:=indoor policy:=pair_path_ticks return_after_s:=3 rviz:=false \
  record:="$OUT/return.jsonl" sim_record_dir:="$OUT/return"
```

等车辆离开起点并返回，观察连续静止回读。这里的 3 秒是启动此次返航测试的仿真时间阈值。默认 `return_after_s:=0` 关闭定时返航。正常长程任务按需要另设时限。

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
