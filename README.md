# Scout 导航与未知环境探索 · 代码资产

本仓库汇集 Scout 的 ROS 2 感知与仿真工程、HT 八方向可通过性推理、任务内 XYθ 建图、稀疏有向路网和探索算法。建议从 [XYθ 离线原型](research/xytheta_prototype/README.md) 入手，沿下表找到真实传感器输入和车辆执行端。

**当前进度**　离线原型已有合成测试与示例。ROS 2 工程来自不同阶段。指定的 CuPy 建图、原权重 HT GPU 推理、新路网规划和 Scout 动作后的新观测尚待在同一系统中连续验证。仓库未附实测数据或模型权重。

## 先看代码

| 要解决的问题 | 建议入口 | 当前用途 |
| --- | --- | --- |
| 如何逐帧读入 ROS 2 bag？ | [逐帧播放器](source/home/lzz/ele_scout_kit_github_20260827/src/ele_scout_kit/scripts/step_bag_player.py) · [已有回放脚本](source/home/lzz/ele_scout_kit_github_20260827/run_august_bag_global_ht_gif.sh) | 点云交付、回执与可视化 |
| 如何用 GPU 生成高程图？ | [工程版 elevation_mapping_cupy_2204](source/home/lzz/cmu_mapper_20261110/src/elevation_mapping_cupy_2204/) · [融合核](source/home/lzz/cmu_mapper_20261110/src/elevation_mapping_cupy_2204/elevation_mapping_cupy/script/elevation_mapping_cupy/deterministic_fusion.py) | 采用项目修改版，含确定性融合 |
| HT 如何给出八方向评分？ | [网络定义](source/home/lzz/HT_Explo_review/tools/ht_cupy_bridge/model.py) · [CuPy 与 HT 桥接](source/home/lzz/HT_Explo_review/tools/ht_cupy_bridge/cupy_to_ht.py) · [ROS 2 节点](source/home/lzz/ele_scout_kit_github_20260827/src/ht_traversability_ros2/) | 需自备匹配权重、CUDA、CuPy 和 PyTorch |
| 如何积累任务地图与提取已扫未驶枢纽？ | [Mission](research/xytheta_prototype/terrain.py) · [Roadmap](research/xytheta_prototype/roadmap.py) | 4 cm 栅格，8 个方向评分，16 个航向档与挡位 |
| 如何从路点连接到可执行动作？ | [路网搜索](research/xytheta_prototype/roadmap.py) · [基元簇与 Hybrid A*](research/navigation/s02/n71/connect.py) · [扫体检查](research/navigation/s02/n85/masks.py) | 快连失败后尝试有界精细搜索，重新检查旧边 |
| 如何选择探索目标？ | [Explorer](research/xytheta_prototype/explore.py) · [策略对照](research/strategy/s02/e91/policy.py) · [新观测触发改令](research/strategy/s02/e111/switch.py) | 支持多种候选规则，真实覆盖收益待验证 |
| 用什么环境运行车辆？ | [CMU AEDE](source/home/lzz/cmu_sim_20261110/) · [Indoor](source/home/lzz/cmu_sim_20261110/src/vehicle_simulator/launch/system_indoor.launch) · [Tunnel](source/home/lzz/cmu_sim_20261110/src/vehicle_simulator/launch/system_tunnel.launch) | 需另备场景模型和仿真依赖 |
| 如何复用已有控制与探索基线？ | [原版 TARE](source/home/lzz/tare_native_20261110/) · [HT 版 TARE](source/home/lzz/HT_Explo_cmu_20261110/src/tare_planner/) · [路径跟踪器](source/home/lzz/HT_Explo_cmu_20261110/src/tare_planner/src/ht_cost/xytheta_follower.cpp) | 原版与改版分别构建，避免同名 ROS 包冲突 |
| 如何衡量探索覆盖？ | [覆盖曲线](research/leader/s02/bs/curves.py) · [计分逻辑](research/sim/s02/p103/raw103.py) | 区分先验、预测收益与实际新增观测 |

## 离线原型

在本仓库根目录下，使用带 NumPy 的 Python 3.10 或更新版本。下列命令仅使用代码构造的合成场景，不连接 ROS、GPU 或车辆。

```bash
python3 -B -m unittest -v research.xytheta_prototype.test_prototype
python3 -B -m research.xytheta_prototype.demo
```

[原型说明](research/xytheta_prototype/README.md)列出了 NPZ 格式、方向通道、世界坐标、位姿、收益与搜索限制。[合成示例记录](research/xytheta_prototype/demo.json)和下图可直接查看。

![合成窄口例中的 XYθ 枢纽与重规划](research/xytheta_prototype/route.png)

## 联调入口与缺口

1. **离线感知**　从一帧真实点云、对应位姿和 TF 开始，核对时间戳、坐标轴、前缘参考点、4 cm 分辨率和八方向通道。将当前帧的高度、支撑、障碍、直测掩码和概率送入 `Mission.ingest_ht`。固定轨迹 bag 可用于回放与规划检查。
2. **导航闭环**　在 AEDE 中绑定当前真实位姿，执行规划给出的首段动作。用动作后的实测姿态与新点云更新地图，再做第二次决策。分岔后的观测须由各自运动产生。仿真起点 3 m 安全先验不计入实测覆盖。
3. **探索验证**　从指定目标扩展到自主选点，比较相同环境、起姿、信息和预算下的到达、安全、有效覆盖与代价。合成示例无法证明真实环境下的性能优势。

[GPU 接入](research/terrain/s02/t119/)、[逐束建图](research/terrain/s02/t121/)、[连续导航服务](research/navigation/s02/n125/)、[仿真主端](research/sim/s02/p115/)和[融合端](research/integration/s02/i148/)保存了阶段性实现。部分模块依赖历史工作区路径、外部回调、特定版本或独立执行环境。它们可用来查阅接口与迁移逻辑，目前没有统一的端到端启动命令。

## 历史脚本的 Python 兼容性

本机 Python 3.10 静态解析发现两处版本差异，保留原源码。[旧 PCD 仿真脚本](source/home/lzz/HT_Explo_cmu_20261110/tools/pcd_sim/run_sim.py#L53) 使用 Python 3.12 支持的嵌套引号语法。[高程融合测试](source/home/lzz/cmu_mapper_20261110/src/elevation_mapping_cupy_2204/elevation_mapping_cupy/script/elevation_mapping_cupy/tests/test_deterministic_fusion.py#L202) 在下标中展开元组，需要 Python 3.11 或更新版本。两处均不在上述 XYθ 离线示例的导入路径中。

## 资产边界

- `source/home/lzz/` 保留已有 ROS 2 工程的相对目录，便于定位跨工程引用。只在所需的独立工作区构建，避免在仓库根目录递归构建全部同名包。
- `research/` 收录算法和集成源码选集。保留已有模块名以兼容 Python 导入。部分历史脚本还引用未收录的旧实验框架。首图草稿位于 [first_map_draft](research/terrain/s02/first_map_draft/)。
- [indoor_arm64](indoor_arm64/) 和 [sim_arm64](sim_arm64/) 保存 Orin 构建与检查脚本，需要原环境变量、依赖与外部资源。脚本里的旧绝对路径需要在新环境中核对。
- 未纳入 rosbag、实测点云、原始地图、模型权重、仿真大模型、编译产物、运行日志、设备凭据、历史对话和评审资料。项目自用的 Fixposition 地址以文档示例地址代替。历史子工程说明中提及的预装依赖和本地文件以本仓库实际内容为准。
- HT 原权重文件名为 `student_best_epoch_weights.pth`。自行从获准的原始来源取得，并按[模型及权重校验值](research/terrain/s02/t119/contract119.py)核对。请勿将权重、原始数据或本机配置提交到仓库。
- 各组件保留原有版权与许可声明。参阅 [Scout Kit 依赖说明](source/home/lzz/ele_scout_kit_github_20260827/THIRD_PARTY.md)、[HT 工程依赖说明](source/home/lzz/HT_Explo_cmu_20261110/THIRD_PARTY.md)及各子目录中的许可证。仓库没有向所有组件统一授予新的许可。
