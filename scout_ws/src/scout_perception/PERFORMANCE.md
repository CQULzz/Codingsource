# 感知性能与优化档位

本版本将质量筛选和 T121 可见性融合中的冗余 GPU 工作合并，默认使用
SCOUT_PERCEPTION_PROFILE=optimized。reference 保留提交前的计算路径，便于
回归和现场排查：

    SCOUT_PERCEPTION_PROFILE=reference ros2 launch scout_bringup scout.launch.py ...
    SCOUT_PERCEPTION_PROFILE=optimized ros2 launch scout_bringup scout.launch.py ...

优化没有改变模型、权重、FP32 高程图、阈值、邻域顺序或点云事件顺序。程序启动时
会把档位写入感知状态的 compute_profile 字段。没有 CUDA 的环境不会启用 CPU
替代路径，原有部署要求仍然有效。

## Jetson AGX Orin 对照

以下是同一台 Jetson AGX Orin、同一批只读输入、同一进程内两个独立地图历史的逐帧
配对结果。前三帧只用于预热，表中统计剩余帧。每个 packet、实际点云、地图数组、
时间戳和仿真 T121 射线数组均逐字节核对。

| 输入 | 帧数 | 参考中位 / P95 (ms) | 优化中位 / P95 (ms) |
|---|---:|---:|---:|
| Indoor 仿真 | 32 | 183.638 / 201.899 | 127.031 / 139.538 |
| Garage 局部平面仿真 | 20 | 204.596 / 231.675 | 146.989 / 170.640 |
| October 实录 | 48 | 177.566 / 199.315 | 140.840 / 168.435 |
| September 实录 | 64 | 183.096 / 207.068 | 148.482 / 169.652 |

Garage 的输入以及脚本只在本机保存，仓库不包含原始 bag、模型、权重或临时
日志。感知管线仍高于 100 ms，ROS 回调、消息传输和导航调度也未纳入上述配对统计，
因此不能据此宣称整套系统达到 10 Hz。

复现配对检查：

    source /opt/ros/humble/setup.bash
    source scout_ws/install/local_setup.bash
    python3 -B scout_ws/src/scout_perception/test/compare_profiles.py \
      september /path/to/recording --frames 64

正式 CUDA 回归：

    python3 -B -m pytest -q scout_ws/src/scout_perception/test/test_quality_cuda.py

在没有 CUDA/CuPy 的机器上该测试会跳过。遇到现场回退需求时，设置
SCOUT_PERCEPTION_PROFILE=reference，不需要改源码。
