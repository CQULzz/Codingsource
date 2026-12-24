# Scout 导航提速与复测

2026-12-24 在同一台 Jetson AGX Orin 上，对照[上一版 bf73a79](https://github.com/CQULzz/Codingsource/commit/bf73a7982aa8d7fa71673635b602863f9ffaf429)。两个版本均使用默认优化版感知、ROS 2 Humble、原始模型及相同启动参数。关闭 RViz，限制 OpenBLAS 和 OpenMP 各用一个线程。未连接实车。

## 实际 ROS 2 频率

| 观察位置 | 旧版 | 新版 | 变化 |
|---|---:|---:|---:|
| 十月实录，感知节点收到同戳导航回执 | 2.61 Hz | 3.42 Hz | +30.9% |
| 十月实录，独立订阅端收到导航状态 | 2.61 Hz | 3.41 Hz | +30.7% |
| Indoor 探索返航，独立订阅端收到导航状态 | 2.29 Hz | 2.62 Hz | +14.5% |
| Indoor 探索返航，Gazebo 实体回读 | 2.29 Hz | 2.62 Hz | +14.1% |

频率按首末墙钟时刻间的间隔数除以经过时间。前三帧只核对结果。十月用第 4 至 22 帧，Indoor 用第 4 至 62 个导航状态及第 4 至 63 个实体回读。每版各跑一次，先旧后新。设备负载和热状态会影响结果，不能把这一次的频率增幅全算在导航上。感知代码本轮未改，十月感知管线耗时中位数仍从 159.35 ms 波动至 140.76 ms，Indoor 从 142.81 ms 到 136.22 ms。当前尚未稳定达到 10 Hz。

| 单帧耗时 | 旧版中位数 | 新版中位数 | 旧版 P95 | 新版 P95 |
|---|---:|---:|---:|---:|
| 十月，从开始处理输入到收到同戳回执 | 289.76 ms | 253.31 ms | 675.63 ms | 417.99 ms |
| 十月，导航建图与规划之和 | 62.76 ms | 56.02 ms | 456.34 ms | 223.44 ms |
| Indoor，导航建图与规划之和 | 123.84 ms | 93.00 ms | 177.99 ms | 101.54 ms |

十月 22 个导航状态、Indoor 62 个导航状态和 63 个实体回读在去除墙钟和耗时字段后逐条一致，含控制器收到的上一版授权、车辆姿态、动作和点云摘要。十月回放没有底盘控制。Indoor 使用 `pair_path_ticks`，首次观测后 3 秒仿真时间切换返航。第 31 帧切换，第 61 帧确认停稳，62 个控制间隔均有同戳授权。总路程 2.32 m，倒行 1.16 m，最终位置与朝向均为零。两轮的第 63 帧均无下一个控制间隔，退出时均未收到该帧导航状态。

两轮返航审计均通过。独立扫体核对每轮 178 个区间、2,148 个地面探针，未出现报警。短程任务全程在 3 m 起始先验圈内，未验证轮地接触动力学。启动、首次 CUDA 编译、退出时间未计入稳态频率。新版 Indoor 预热后仍有单帧导航耗时 428.8 ms，不能按平均频率保证控制期限。

## 相同输入下的导航计算

[配对程序](test/compare_navigation.py)使用两个独立 Engine，按帧交替先后顺序，读取同一组已录制 HT 地图和里程。计时包括 `ingest` 和 `plan`，排除磁盘、解码、感知、ROS 传输和结果比较。每组前三帧参与校验，计时从第四帧开始。下表取安装包复测结果。

| 输入 | 帧数 | 中位数，旧 → 新 | 降幅 | P95，旧 → 新 |
|---|---:|---:|---:|---:|
| 九月实录 16_40_20 | 64 | 138.76 → 85.11 ms | 38.7% | 460.85 → 203.49 ms |
| 十月实录 17_00_43 | 48 | 116.47 → 78.73 ms | 32.4% | 490.76 → 268.93 ms |
| Indoor 固定轨迹 indoor_farwirecmu01 | 82 | 151.65 → 97.34 ms | 35.8% | 193.69 → 109.37 ms |

194 帧全部匹配。比较内容包括非计时状态、完整路径、动作串、接入段、路网候选顺序与边、低分历史、当前版已检查动作及已驶足迹。拒绝也计入，九月与十月分别有 40 帧和 28 帧接入未通过。实录采用自动目标，Indoor 用 `3.2,0,0` 及原仿真先验。这组固定输入只能说明计算差异，无法验证闭环到达或安全性。

## 实现边界

- 按地图版本把局部支撑和直测格分开打包，整车掩码一次检查全部格子。缺少图块按无证据处理。拒绝时按原有顺序恢复首个缺格及原因，每个方向门仍读取当版证据。
- 只提前排除尺寸不符且完全位于图块内部的连续区间。触及图块边缘的片段先合并，随后再判断宽度。保留原有狭口和候选顺序。
- 使用双精度数组计算连续姿态的封闭矩形，转向时先合并覆盖格。保留全部采样角、几何余量和边界容差。跨帧仅复用相对几何及固定动作价格。
- 直线段按步数乘以单步整数纳秒，转向仍逐动作计价后复用。每个候选的碰撞检查、评分、排序及搜索预算保留。分辨率、方向阈值、先验区域和逐帧回执要求均未变。

## 复测

先按[交接手册](../../../HANDOFF.md)准备依赖与数据并在仓库根目录执行 `./scout build`。旧包只从可信的 Git 提交导出到独立临时目录。浅克隆需要先取得上述旧提交。三个输入目录分别存放 `frame_*.npz`、逐帧编号子目录中的 `ht.cdr` 和 `odom.cdr`、已关闭的仿真观测 SQLite 文件。大型记录单独保管。

```bash
source /opt/ros/humble/setup.bash
source scout_ws/install/local_setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
REF=$(mktemp -d)
git archive bf73a7982aa8d7fa71673635b602863f9ffaf429:scout_ws/src/scout_navigation/scout_navigation | tar -x -C "$REF"
TEST=scout_ws/src/scout_navigation/test
python3 -B -m pytest -q "$TEST/test_fast_navigation.py"
python3 -B "$TEST/compare_navigation.py" npz "$SEPTEMBER_NPZ" --reference "$REF" --frames 64
python3 -B "$TEST/compare_navigation.py" cdr "$OCTOBER_FRAMES" --reference "$REF" --frames 48
python3 -B "$TEST/compare_navigation.py" sim "$INDOOR_OBSERVATIONS" --reference "$REF" --goal 3.2,0,0 --frames 82
```

ROS 对照需分别构建旧版和新版，在两个干净终端中依次运行。每次将 `OUT` 设为新的绝对目录，先确认本机测试域空闲。仿真回到起点并确认停稳后，至少保留 63 帧实体回读再按 Ctrl+C。只对比两个版本共同完成的前 62 个控制间隔。

```bash
mkdir -p "$OUT"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 SCOUT_SIM_TRACE_RECEIPTS=1
./scout replay recording:=october domain_id:=97 rviz:=false hold:=false max_frames:=22 \
  record:="$OUT/replay.jsonl" >"$OUT/replay.log" 2>&1
./scout exploration scene:=indoor policy:=pair_path_ticks return_after_s:=3 rviz:=false \
  record:="$OUT/exploration.jsonl" sim_record_dir:="$OUT/exploration-sim"
./scout audit --mode return --events "$OUT/exploration.jsonl" --trajectory "$OUT/exploration-sim/trajectory.jsonl"
python3 -B scout_ws/src/scout_sim/scripts/check_sweep.py "$OUT/exploration-sim/gazebo_mesh.f64" "$OUT/exploration-sim/trajectory.jsonl"
```

在新版仓库中把 `BEFORE` 和 `AFTER` 分别设为上述两轮的输出目录。复测脚本会核对序号、同戳回执和去掉计时字段的结果，遇到差异会中止。

```bash
TEST=scout_ws/src/scout_navigation/test
python3 -B "$TEST/compare_ros_rates.py" replay "$BEFORE" "$AFTER" --frames 22
python3 -B "$TEST/compare_ros_rates.py" exploration "$BEFORE" "$AFTER" --frames 62
```
