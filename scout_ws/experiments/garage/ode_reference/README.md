# Garage 独立 CPU 轮地参照

本目录受上级 `COLCON_IGNORE` 排除。进程在本机单线程低优先级运行，不创建 ROS 节点、Gazebo 服务器或硬件控制接口。车模仅由已核对的 XML 字段静态生成，未加载下载的 SDF 或其中插件。碰撞只读使用本机原生 Garage DAE。历史 HT、原轨迹及几何核验均不能作为新的感知反馈。

## 结果和边界

- [原件来源和未标定参数](../../../evidence/garage/physics_source_01/PLAN.md)列出原车五刚体、惯量、轮轴和受限驱动。侧向接触使用归一化投影轮轴，纵向取切平面内的正交方向。每次运行只初始化一次，后续全由接触、重力和四轮铰链驱动。
- [直行四组合](../../../evidence/garage/ode_02/FOUR_ARMS.md)逐案对照 24 次坡面行驶。共同段严格通过 12/12。近墙段完整通过核心和终点 12/12，严格通过 6/12，六个上坡停车回滑超过 1 mm。固定停止时长对照不改变原验收。历史门分只覆盖 12 cm 的前进边，两车头前缘不同，倒车没有独立门分。
- [转向六臂](../../../evidence/garage/ode_turn_01/HANDOFF.md)的原始目标来自既有运动学仿真。限幅与反馈两种处理对 94 条实发增量做轮地参照，几何 6/6，接触 3/6，逐条跟踪 0/6。没有新导航闭环或新坡面观测。两种等向对照同时改变了摩擦和滑移。
- [原仿真监视器与进程核验边界](../../../evidence/garage/turn_protocol_01/independent/PROCESS_VERSION.md)区分原时点观察和现版源码。缺失的原监视器 HT 接收事件、旧脚本、时间和退出码均不补写。

## 在原机只读复核

从 `scout_ws` 执行。下列命令在新的临时目录生成报告，逐字节比较四组合表、直行汇总、转向核验和切线诊断。只读复核不重新求解 ODE。需要原始本机网格、冻结二进制、模型来源和感知筛查证据保持在协议中登记的路径。源码清单独立保存；不把编译产物和原数据加入版本库。

```bash
set -eu
G="$PWD/experiments/garage/ode_reference"
E="$PWD/evidence/garage"
D="$(mktemp -d)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
nice -n 15 python3 -IBS "$G/table.py" > "$D/FOUR_ARMS.md"
cmp "$D/FOUR_ARMS.md" "$E/ode_02/FOUR_ARMS.md"
nice -n 15 python3 -B "$G/summarize.py" "$E/ode_02" "$D/straight.json"
cmp "$D/straight.json" "$E/ode_02/report.json"
nice -n 15 python3 -B "$G/turn_review.py" "$E/ode_turn_01" "$D/turn.json"
cmp "$D/turn.json" "$E/ode_turn_01/report.json"
nice -n 15 python3 -B "$G/turn_segments.py" "$E/ode_turn_01" "$D/segments.json"
cmp "$D/segments.json" "$E/ode_turn_01/segments.json"
```

## 复现实验的源和依赖

直行使用 `dynamics.cpp`、`build.sh`、`trial.py`、`geometry.py`、`review.py`、`summarize.py` 和 `table.py`。转向另用 `build_turn.py`、`turn_control.py`、`turn_trial.py`、`turn_geometry.py`、`turn_review.py` 和 `turn_segments.py`。构建器逐字复用指定摘要的刚体、碰撞、求解与逐轮反馈源码，生成连续多次调用的 100 ms 接口。两个库都在上级 `.build/ode`。CPU 核依赖原机 GNU C++17、Eigen3、已有的 Gazebo ODE 分支和其相对 sysroot。Python 使用 NumPy 和本机 GEOS，其他本地源码依赖及原始输入摘要见两轮 protocol.json。依赖机器文件不得自动下载或以近似模型替代。

下列为新建复现实验的命令。只在独立副本中构建，避免覆盖封存时的二进制。新协议包含绝对路径和时间，复核应比较数值时序和物理判据。在原机查报告使用上一节。初始两组均已完成，不应为重写原目录而重新执行。

```bash
set -eu
G="$PWD/experiments/garage/ode_reference"
E="$PWD/evidence/garage"
D="$(mktemp -d)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
bash "$G/build.sh"
nice -n 15 python3 -B "$G/trial.py" "$D/straight" prepare
for mode in controls common near
do
  nice -n 15 python3 -B "$G/trial.py" "$D/straight" "$mode"
  nice -n 15 python3 -B "$G/review.py" "$D/straight" "$mode"
done
nice -n 15 python3 -B "$G/summarize.py" "$D/straight" "$D/straight/report.json"
python3 -IBS "$G/build_turn.py"
nice -n 15 python3 -B "$G/turn_trial.py" "$D/turn" prepare
nice -n 15 python3 -B "$G/turn_trial.py" "$D/turn" run
```

`turn_review.py` 的 PROTOCOL 固定为首次转向协议，故上述新试验不会被当作首次数据。若需对新的归档调用同一数值检查，在独立副本中显式登记新协议摘要并保留两个版本。不要更改原始报告中的审计器摘要。

## 未通过的开发版本与数据口径

- `evidence/garage/ode_01` 是初始故障残留。该版把世界速度修正上限设为 0.1，此本机分支连带限制铰链速度。首次网格调用也发生异常退出。仅留下平地两份原始读数和部分源码，不能据此判断坡面通行。第二版改为各刚体接触修正上限 0.1，并显式分配 ODE 线程数据。原始失败保留。
- 直行正式使用 `controls_verified.json`、`common_verified.json` 和 `near_verified.json`。早期 `controls_review.json` 与 `common_review.json` 的吸收功积分漏乘 1/240 秒，原值是正确焦耳值的 240 倍。旧审计程序保存为 `evidence/garage/ode_02/review_before_units.py`。修正只基于原 NPZ 离线重算。新汇总还独立核对每轮梯形角速度与轮轴力矩计算的能量，通行和停车判据不变。
- 轮载与轮轴力矩来自解算约束反馈，滑速取求解后的轮速场在接触点的分量，用法向力加权。低于门限的未加载样本以 NaN 保存。方向、单位与 100 列顺序见各协议。单轮时间平均载荷不代表始终加载，运动学几何通过不代表能保持或停车。静置总载荷相对法向重量约有 1% 数值偏差，原因未单独证实。
