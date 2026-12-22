# Indoor 狭口试验的源码恢复与复核

这里保留 `indoor_door_baseline01`、`indoor_door_detour01`、`indoor_door_detour02` 和 `indoor_door_probe01` 所用的 37 件 Python 和 Bash 源码。保留原来的相对目录，便于复验历史版本。包含点云摘要与执行回执核查、异步原始 CDR 存档、连续扫体与门口有限线段裁剪。源码不含网格、权重、场景、历史回执、图像或压缩包。

## 只复核已有记录

在工作空间根目录执行。要求已安装 ROS 包和本机原始证据。复核程序先将源文件恢复到独立临时目录，仅读取历史记录。各报告均通过标准输出逐字节比较。不会启动 ROS 节点、Gazebo 或 GPU。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for run in detour02 probe01; do
    python3 -B tools/door_recovery/verify.py --run "$run" --mesh "/tmp/scout77dev/trials/indoor_door_$run/feedback/gazebo_mesh.f64"
done
```

不传 `--mesh` 时使用已有几何预检，略过网格重新裁剪与连续重叠检查。提供原网格时，先重算开口几何并比对，再检查包含队列故障试验在内的 11 项归档报告。[绕行复算](../../evidence/replay/checks_1afaf84/detour02.json)和[探测复算](../../evidence/replay/checks_1afaf84/probe01.json)均来自 `5341df9` 的独立五包安装。该复算对比已存记录，不产生新轨迹。

## 恢复历史运行器

`python3 -B tools/door_recovery/recover.py` 只核对工作空间中 `evidence/sim` 的对应源码。增加 `--install` 可补齐缺失文件。遇到不同内容会先中止，既有文件不会被覆盖。历史脚本仅供这四场试验复验。其他策略和新版本请直接使用[当前入口](../../README.md)，另取实验目录。

```bash
python3 -B tools/door_recovery/recover.py --install
bash evidence/sim/door_launch/run.bash --preflight --label repeat01
```

仅恢复源码不能重建当时的含未提交改动的构建。历史绕行模式还读取基线 `cmd.json`、启动参数记录 `detour_args.txt` 以及 `geometry.json`。这些记录保存在本机原位置。缺失时无法逐字节复现该次对照。历史 `postcheck.bash` 会向指定试验目录写入派生报告。复核封存件应使用上面的 `verify.py`。

## 结论边界

第二轮绕行有 943 次实体回读、942 份同戳导航和 942 组可复算原始观测，最后一次静止回读没有配对 HT 与导航。第 711 至 730 次实体回读中，车身的一部分与开口重叠，第 725 次取样穿入最深约 18.358 cm。按连续平移和转向段复核，实际最大深度界于 18.457 与 18.465 cm 之间。车心始终在开口外，未贯通，也未到达所给终姿。历史 `verdict.json` 的进入判据要求车心进入，局部探入量另见[离散裁剪](../../evidence/sim/indoor_door_detour02/finite_overlap.json)及[连续区间](../../evidence/sim/indoor_door_detour02/continuous_overlap.json)。


独立的探测闭环使用 `03cae8c` 快照，脚本位于 [door_followup](sim/door_followup)。[现场清单](../../evidence/sim/door_followup/scripts.sha256)中的 16 个脚本散列全部吻合。该轮第 719 和 720 次决策后均只转向 0.12 rad。第 721 次更新后原路的方向读数降低，改用另一条观察绕行方案。车体在第 711 至 731 次回读时与开口部分重叠，最深 25.500 cm，车心未进，未通过也未抵达。见[实测动作对照](../../evidence/sim/indoor_door_probe01/comparison.json)和[有限开口判定](../../evidence/sim/indoor_door_probe01/gate_review.json)。本目录只保留原始脚本，运行器还需要当时的单独安装与插件，未将它们提交。
