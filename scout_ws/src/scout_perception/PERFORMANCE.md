# Scout 感知性能与回退

默认档位为 `optimized`。在仓库根目录运行以下命令可以临时切回 `reference`，启动日志的 `compute_profile` 字段会显示实际使用的版本。已有终端若导出过该变量，可用 `unset SCOUT_PERCEPTION_PROFILE` 恢复默认设置。

```bash
SCOUT_PERCEPTION_PROFILE=reference ./scout replay recording:=october rviz:=false max_frames:=22 hold:=false
```

## 哪些计算变快了

- 将逐个邻域调用 CuPy 的高程筛选合并为两个 CUDA 内核。第一轮生成完整的拒绝掩码，第二轮再平滑。保留边界规则、对向有效性、FP32 累加顺序和阈值。
- 仿真 T121 只对写入的射线事件赋完整值，保留事件编号及排序。漂移补偿仍按原有配置关闭，诊断所需的内点数由 GPU 并行统计。仿真使用自己的硬障判据，跳过随后会被覆盖的窗口滤波。
- `ph` 和 `me` 各自持有独立的 CPU 数组，复用一次 GPU 回传。模型、权重、分辨率、八方向 FP32 推理和规划门限均保持原设置。

## Orin 上的配对结果

测试使用 Jetson AGX Orin、CUDA 12.6 运行时、CuPy 12.3.0、NVIDIA PyTorch 2.4.0a0。两个版本各自维护地图，按记录顺序读取同一帧，逐帧交替运行先后顺序。两版均使用原始权重。每组前三帧也参与一致性核对，耗时统计从第四帧开始。单位为毫秒，降幅按感知管线的中位数计算。

| 输入 | 核对帧数 | 建图中位数（参考 → 优化） | HT8 中位数（参考 → 优化） | 感知中位数（参考 → 优化） | 感知 P95（参考 → 优化） | 中位耗时降幅 |
|---|---:|---:|---:|---:|---:|---:|
| 九月实录 | 64 | 105.50 → 66.30 | 53.48 → 52.74 | 170.75 → 133.50 | 207.91 → 173.68 | 21.8% |
| 十月实录 | 48 | 89.58 → 54.58 | 49.93 → 48.27 | 149.95 → 115.51 | 169.29 → 133.45 | 23.0% |
| Indoor 仿真 | 83 | 112.45 → 57.63 | 54.35 → 55.30 | 174.23 → 125.43 | 205.97 → 145.79 | 28.0% |
| Garage 坡面仿真 | 20 | 123.87 → 65.80 | 60.04 → 56.30 | 199.25 → 132.49 | 237.40 → 167.73 | 33.5% |

`pipeline_ms` 计量从输入数组进入 `Pipeline.step` 到结果回传、指标计算的墙钟耗时。建图和 HT8 分别使用 CUDA 事件计时，包含该区间的等待。各列中位数不能直接相加。测试排除了文件读取、ROS 消息发布、下游规划和比对本身。不同功耗、热状态和并发负载会影响结果。

[配对脚本](test/compare_profiles.py) 逐字节比较感知输出各字段、四个内部地图数组和实录配准点云。仿真还比较融合返回的统计量和六个射线审计数组。215 帧全部匹配。样本来自九月 `16_40_20` 和十月 `17_00_43` 两份实录，以及 Indoor `indoor_farwirecmu01` 和 Garage `nav36_02` 两份仿真记录。仿真只读同步点云和里程，忽略录制中的旧地图和路径。这里比较相同输入的两个实现，无法推断其他设备、实车或任意地形上的表现。

## ROS 2 实跑

另用默认优化版在本机无界面回放十月前 22 帧，收到 22 条同戳导航回执，最后三帧核准的路径分别含 47、31、34 个姿态。以下为第 4 至 22 帧的累计耗时。第一项从进入感知管线开始计时，后两项从处理本帧原始消息开始计时。

| 计时结束位置 | 中位数（ms） | P95（ms） |
|---|---:|---:|
| 感知管线返回 | 154.520 | 184.571 |
| 感知消息发布完毕 | 184.265 | 216.582 |
| 收到同戳导航回执 | 287.852 | 657.669 |

上述回放使用 [b2a2170](https://github.com/CQULzz/Codingsource/commit/b2a217076befcfb250badfe8aea2140c7745f2f5)，没有车辆控制。此后运行代码仅调整仿真内部的诊断计数。配对结果和下面的仿真复验均包含该调整。

最终版在 Indoor 的 Gazebo 仿真中用 `pair_path_ticks`，以 3 秒仿真时间触发返航。第 31 帧进入返航，第 61 帧确认停稳。共 63 个实体回读，62 个执行间隔均有同戳授权记录。全程 2.32 米，其中倒车 1.16 米，末姿回到原点和原朝向。退出时第 63 帧没有下一步控制，未收到该帧的路径及导航状态。`./scout audit --mode return` 通过。独立几何检查的 178 个扫体区间和 2,148 个地面探针均未报警。该短程测试没有离开 3 米起始先验区域，也没有验证轮地接触动力学。

**实时性仍有差距。** 在上表排除预热后的 203 帧里，优化版仅有 7 帧的感知耗时不超过 100 ms。尚未实现稳定的 10 Hz。

## 从安装目录复测

先按[交接手册](../../../HANDOFF.md)准备外部依赖、模型和数据，在仓库根目录完成 `./scout build`。设置 `SCOUT_ASSETS`、`SCOUT_MAPPER_WEIGHTS` 和 `SCOUT_GPU_ENV` 后，使用与感知节点相同的独立 GPU 环境。示例中的 `HT`、`SEPTEMBER`、`OCTOBER`、`INDOOR_DB`、`GARAGE_DB` 需按本机路径设置。前两份录制参数为原始 bag 目录，后两份为已关闭的 SQLite `.db3` 文件。

```bash
source /opt/ros/humble/setup.bash
source scout_ws/install/local_setup.bash
scout_gpu_python() {
    /usr/bin/python3 -B -c 'import os, sys
from scout_perception.runtime import gpu_env
os.environ.update(gpu_env())
os.execv(sys.executable, [sys.executable, "-B", *sys.argv[1:]])' "$@"
}
test_dir=scout_ws/src/scout_perception/test
scout_gpu_python -m pytest -q "$test_dir/test_quality_cuda.py"
scout_gpu_python "$test_dir/compare_profiles.py" september "$SEPTEMBER" --weights "$HT" --frames 64
scout_gpu_python "$test_dir/compare_profiles.py" october "$OCTOBER" --weights "$HT" --frames 48
scout_gpu_python "$test_dir/compare_profiles.py" indoor "$INDOOR_DB" --weights "$HT" --frames 83
scout_gpu_python "$test_dir/compare_profiles.py" garage "$GARAGE_DB" --weights "$HT" --frames 20
```

脚本按帧输出 JSON，最后一行汇总中位数、均值和 P95。检查遇到首个不一致字段或输入不足时会报错。未安装 CuPy 或无法访问 CUDA 时，质量筛选单测会跳过。正式感知和配对测试需要可用的 GPU。
