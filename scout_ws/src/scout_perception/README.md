# Scout GPU 感知

默认使用优化后的 GPU 高程融合、射线处理和质量筛选。HT8 保留原始权重、FP32 和全部方向。启动日志的 `compute_profile` 显示实际档位。[查看感知耗时、逐字节核验与回退](PERFORMANCE.md)。

统一启动入口的 `overlap_replay:=true` 仅适用于连续的同步录制回放。它在当前帧等待导航时预处理一帧，发布仍受同戳回执约束。独立运行本包且没有导航节点时保留默认关闭。用法及限制见[快速启动](../../../ROS2.md)。

## 在新目录部署

构建只需 ROS 2 Humble 和 ament_python 工具链。运行需要另备两份原始权重、GPU 环境和对应模式的数据。权重、录制和运行库均不随此包分发。

从 `scout_ws` 执行下列示例。如果仓库只含该工作空间，另取 [Codingsource 148492c](https://github.com/CQULzz/Codingsource/tree/148492cf03e90329860222953e7e7b20821829c6/source/home/lzz) 的 `source/home/lzz` 作为 `SCOUT_ASSETS`。其中 6 份固定源码和仿真标定均已对照，需保持字节和目录结构，包括原文件换行符。建议克隆时使用 `git -c core.autocrlf=false clone`。上游文件清单与逐项散列在 [upstream.py](scout_perception/upstream.py) 的 `PINS`，无需编译旧 ROS 工程。若同仓库已有 `source/home/lzz`，可直接使用示例的第一条路径。

```bash
export SCOUT_ASSETS="$(realpath ../source/home/lzz)"
export SCOUT_MAPPER_WEIGHTS=/data/scout/weights.dat
export SCOUT_GPU_ENV=/opt/scout/py310-venv
export CUDA_PATH=/usr/local/cuda-12.6
ht=/data/scout/student_best_epoch_weights.pth
bag_dir=/data/scout/rosbag2_2026_09_01-16_40_20
source /opt/ros/humble/setup.bash
colcon build --packages-select scout_perception
source install/setup.bash
python3 -B -m scout_perception.check_assets --source bag --weights "$ht" --bag "$bag_dir"
ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 ros2 launch scout_perception perception.launch.py \
  source:=bag bag:="$bag_dir" weights:="$ht" max_frames:=48 hold:=false
```

按本机位置替换 `/data/scout` 和 `/opt/scout/py310-venv`。上述 `export` 在启动前设置，仅对本终端和它的子进程生效。统一入口也使用 `bag:=`、`weights:=` 及相同环境变量。旧 Orin 完整目录仍可按下方原默认值运行。

- `SCOUT_MAPPER_WEIGHTS` 指向高程辅助卷积权重 `weights.dat`，SHA256 为 `465c88d472cf864ec00c8a84e4b605fca864fefa1d9998e68e4533282b924289`。未指定时沿用 `$SCOUT_ASSETS/cmu_mapper_20261110/src/elevation_mapping_cupy_2204/elevation_mapping_cupy/config/core/weights.dat`。HT 主权重由 `weights:=` 指定，仍验证下方原散列。两者不可互换。
- `SCOUT_GPU_ENV` 可指向 Python 3.10 虚拟环境根或原始 bundle 根。若同时存在，优先采用 `env/lib/python3.10/site-packages`，再取 `lib/python3.10/site-packages`。常规虚拟环境还需确保原生库可由系统加载，必要时把 cuDNN 8 和 cuSPARSELt 的库目录加入 `LD_LIBRARY_PATH`。未更改 GPU 推理或融合算法。
- 九月回放需要原始 `metadata.yaml` 和单个 SQLite 录制，含激光、ENU 里程和静态 TF。十月路径须保留目录名 `rosbag2_2026_10_28-17_00_43`，另含车辆描述。预检加 `--recording october`，启动加 `recording:=october`，两处都传入十月目录。十月预检默认校验整个数据库，可用 `--metadata-only` 略过大文件散列，实际节点仍验证完整摘要。
- 仿真只核感知依赖时运行 `python3 -B -m scout_perception.check_assets --source sim --weights "$ht"`。默认额外核验同一高程工程的 `config/core/core_param.yaml`。此模式不读录制，启动整套仿真还需 [scout_sim](../scout_sim/README.md) 的独立资源和工具链。
- 预检只读文件、SQLite 话题表和 Python 模块或共享库位置。缺失项一起列出并返回非零状态。它不加载 CUDA，不启动 ROS 节点，不检查显卡可用性、二进制兼容性或逐帧配准。独立离线测试可在包根执行 `python3 -m pytest -q test/test_deploy.py`。

## 原始 Orin 环境

在 ROS 2 Humble、Ubuntu 22.04、Python 3.10 的 Jetson AGX Orin 上，从 `scout_ws` 执行以下命令。统一演示入口见工作区 README。独立感知不启动导航或控制。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select scout_perception
source install/setup.bash
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1
export CUPY_CACHE_DIR="$PWD/evidence/perception/cupy_cache"
export CUDA_CACHE_PATH="$PWD/evidence/perception/cuda_cache"
ros2 launch scout_perception perception.launch.py max_frames:=48 hold:=false
```

独立核验同一 GPU 管线并保存逐帧 NPZ。探针没有 ROS 发布和运动指令。使用不同的 `--name` 以保留既有结果。

```bash
mkdir -p evidence/perception
set -o pipefail
src/scout_perception/probe.sh --name run01 --frames 64 --every 1 | tee evidence/perception/run01.jsonl
```

## 输入和依赖

- 默认 `SCOUT_ASSETS=/mnt/data/lzz/Scout_project/home/lzz`。只读使用其下的 `rosbag2_2026_09_01-16_40_20`、`cmu_mapper_20261110/src/elevation_mapping_cupy_2204/elevation_mapping_cupy`、`HT_Explo_review/tools/ht_cupy_bridge`，以及 `ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth`。也可指定 `bag:=...`、`weights:=...`。权重 SHA-256 必须为 `0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4`。
- `SCOUT_GPU_ENV` 默认复用 `/mnt/data/lzz/Orin/workspace/build/leader/s02/bv-gpu` 的 ARM64 本地环境。实测 CUDA 驱动与运行时 12.6，CuPy 12.3.0、NumPy 1.26.4、NVIDIA PyTorch 2.4.0a0+3bcc3cddb5.nv24.07（CUDA 12.2 构建），cuDNN 8、cuSPARSELt 0.6.3.2。该 PyTorch 为 NVIDIA 预发布构建，已用实机验证当前调用的算子。启动描述只在感知进程中加入依赖库，系统自带 Torch 不能替代。需要 CUDA 设备可见和本地 DDS 通信。未迁移到第二台机器验证。
- `upstream.py` 取自 [Codingsource 148492c 的 T119](https://github.com/CQULzz/Codingsource/tree/148492c/research/terrain/s02/t119)，逐项核对本机源码、辅助卷积核和 HT 权重 SHA-256，提取 [指定建图工程](https://github.com/Unmanned-Systems-Lab/elevation_mapping_cupy_2204) 的项目版 XYZ 方法，不加载旧 ROS 插件。配置使用历史 `research/leader/s02/c71/mapper.json`，其中两条历史外部路径加载时剔除。滚动地图同时搬移高程、法线和观测时间。`fusion121.py` 取自同版本 T121，扩展原有确定性融合以支持仿真逐束光心。原始地图许可见 LICENSE.elevation_mapping_cupy。
- 启动时严格载入原权重至 CUDA，核对每个参数的键、形状、类型、设备和数值，关闭 TF32，CuPy 通过 DLPack 将高程上下文交给原模型，一次卷积输出 8×2×241×241，再取第 1 类概率。任一 GPU 条件不满足则报错退出。

## 数据语义

真实回放模式用 SQLite 只读流按录制顺序读取单个 db3 中的 `/rslidar_points`、`/fixposition/odometry_enu` 和 `/tf_static`。已有建图或历史分类消息不会进入推理。仅在点云时间有相邻 ENU 定位且间隔不超过 250 ms 时插值，平移线性插值、旋转球面插值。用录制的静态外参计算从 FP_POI 到 base_footprint 及 rslidar 的变换。map 保持 ENU 方向，平移原点至首次可配准的车底中心。该袋点云没有逐点时间字段，按整帧的传感器姿态处理。过滤车体包围盒内的回波，不填车底。输出同戳 `/clock`、TF、`/scout/points`、`/scout/odom`、`/scout/elevation` 和 `/scout/ht`。点云为 map 系 XYZ，未保留原强度。高程云的 intensity 为高程米值。

`source:=sim` 只接收同戳 map 端点、逐束世界光心和姿态，不二次变换，不覆盖已有点云、时钟、TF 和位姿。仿真固定高度平地规则仅用于 Indoor/Tunnel。传感器不生成起点先验。过期地面不向后继规划器提供直接支撑或分数。只有导航层知道仿真起点先验。

`/scout/ht` 使用可靠、transient local 的标准 GridMap。设置 `sync_nav:=true` 时，HT 发布历史深度为 8，其他情况为 1。统一入口的同步回放以及 Indoor 和 Tunnel 同步仿真均启用该选项。仿真由执行器等待回执，感知不会额外等待。中心对齐 4 cm，边长 241 格。层数组为 Eigen 列主序，`np.asarray(data).reshape(241,241).T` 后索引为世界 −x、−y。方向 s0 至 s7 从 +x 逆时针每 45°，参考点在车体前缘。车头偏移由规划端施加一次。原生诊断 NPZ 保留完整输出张量，ROS 将未满足 `v & ph & ~ob` 的概率置 NaN。

| 层 | 含义 |
| --- | --- |
| h | GPU 融合高程，米 |
| ph、me | 当前窗口通过质量门的实测地面支撑。本版本不外推支撑，因此两者相同 |
| fresh | 当次融合接受过直接回波，且当前仍为实测支撑 |
| v | 51×51 感受野的 HT 上下文有效性，独立于地面支撑 |
| hard | 回放为 5×5 邻域内高差超过 0.18 m 的测得高点。仿真按相对地板高度与逐束命中判断。该分类仍需对照标注验证 |
| ob | 当版统一否决，含硬障碍和质量拒绝，不可全计为物理障碍 |
| expired | 仅仿真。无新候选、上次直接测到的地板高度在 ±0.04 m 内、方差因时间累积超过 0.25 且无高度冲突的失效格，退为未知 |
| s0…s7 | 独立通过概率，不聚合 |

`sync_nav:=true` 时每个回放帧等待同戳 `/scout/navigation_status`，规划失败也构成回执，输入错误会终止。独立运行默认 false。`rate` 限制回放的最高倍率，算力不足时减速。`max_frames:=0` 播到文件末尾，`hold:=true` 保留末帧以便交互。

## 在本机核查

`evidence/perception/ros_real48.log` 记录 16_40_20 的独立 ROS 感知运行。48 帧共核对 1,226,683 个入图回波，世界格心最大单轴残差为 0.020001 m，符合 0.04 m 栅格量化。第 48 帧有 40,890 个有效直接支撑格、40,530 个获准使用八方向分数的格。首帧后 47 帧的中位高程建图及上下文、HT、含数据转换与 ROS 发布耗时分别为 94.76、43.48、170.60 ms，发布 P95 为 203.81 ms。前两项用 CUDA 事件计时，包含流等待。独立发布计时从已配准扫描进入处理函数到 publish 返回，未计下游传输和规划。另一轮含 RViz 的同步启动在 `evidence/replay/sync48.log` 中记录了 48/48 个同戳回执，首帧后从处理开始到规划回执中位 927.50 ms。均未达到 10 Hz 实时。

第一次无编译缓存的回放单帧约 51 s，NVRTC 编译、型号及负载均会影响启动时间。独立 48 帧的 Torch 分配峰值约 50.9 MiB，Torch 保留 112 MiB、CuPy 池最大约 262.7 MiB，不含驱动、上下文和其余进程，不能当作整机显存占用。Jetson 使用共享内存。

`evidence/perception/registered.jsonl` 及 `registered/frame_0001.npz` 至 `frame_0064.npz` 用于同版本联调。`transport_check.json` 核验真实帧 1、30、36、48、64 的 ROS 编解码和高程落点。早期 `moving/` 与根目录的首段 NPZ 缺少 hard 和 fresh，不用于最终时序校验。

单步回放用 `ros2 launch scout_bringup replay.launch.py step:=true`，首帧处理完后暂停。另开同一环境的终端运行 `ROS_DOMAIN_ID=85 ROS_LOCALHOST_ONLY=1 ros2 service call /scout/next_frame std_srvs/srv/Trigger '{}'`。每次服务调用仅推进一帧。统一入口实测证据为 `evidence/perception/step_test.log`，两次调用共确认三个同步帧。

## 仿真方差时钟核查

独立感知入口默认 `variance_profile:=auto`，按数据来源选择标定。真实回放固定为 `t119`，拒绝 `cmu`。仿真默认使用 `cmu`，显式 `variance_profile:=t119` 可复验历史原型每 0.1 s 增加 0.01 的方差更新。CMU 从所用建图工程 `config/core/core_param.yaml` 读取每次 0.0001、每秒 5 次的标定，旧 CMU 的 `tools/elevation_mapping_fixes/trial_core.yaml` 也设置相同数值。两者均分别累计 **仿真时间** 的地图计时和方差计时，不以墙钟或导航回执计数。直接光束高度冲突独立于方差，始终进入 hard。真实回放仍用已验证的 T119 流程。

对已记录的 Indoor 轨迹进行同输入复算的命令如下。它只重算观测，没有发送控制指令。

```bash
src/scout_perception/compare.sh evidence/sim/indoor_raw01/observations/observations_0.db3 > evidence/perception/check_variance.jsonl
```

首轮 `evidence/perception/variance_indoor_raw01.jsonl` 共 32 帧，T119 七种掩码与归档完全一致，两臂 hard 掩码相同，窗口内 495,448 次直接高度冲突均被标为 hard，重复命中单独计数。末帧 T119 和 CMU 的有效 HT 格分别为 3,729 和 13,696，按格心判断的 3 m 外有效格为 1,173 和 6,838。共同有效的 1,372,272 个方向值中，0.50 门有 481 次由拒转许、459 次由许转拒，0.65 门分别为 841 和 612 次。结果仅说明此段固定运动轨迹上的敏感性。长期安全性与闭环成功率需要独立实验。

再对较长的 `indoor_farwire01` 轨迹复算，归档共 64 帧，T119 七种掩码逐格一致，末帧 T119 和 CMU 分别有 50 和 16,996 个有效 HT 格。936,052 次窗口内直接高度冲突无漏标。只有 T119 标为 hard 的 5 个格次及只有 CMU 标为 hard 的 23 个格次均有历史直接冲突，两套地图均在这些位置保留否决。对 CMU 归档复算时须显式指定 `--recorded-profile cmu`。工具拒绝缺点云、仿真时钟跳步、帧缺失及掩码对不上归档的输入，末尾允许多一组未进入感知的同戳位置和点云。

## 按动作发生前的感知记录检验扫体

下列命令在构建导航包、加载工作区后执行。首条只读取归档，不运行建图或规划。第二条在 GPU 上对同一段点云逐帧运行两种建图标定。

```bash
python3 src/scout_perception/test/audit_sweeps.py evidence/sim/indoor_farwirecmu01 --probe 75 0 > evidence/perception/preaction_check.json
src/scout_perception/compare.sh evidence/sim/indoor_farwirecmu01/observations/observations_0.db3 --recorded-profile cmu > evidence/perception/paired_check.jsonl
```

`audit_sweeps.py` 核对仿真回读、ROS 里程计、规划回执及 HT 的时刻和版本，检查平移、反向、转动与回读位置是否相符。若录有原始点云，会逐帧核对 SHA-256，未录制则明确输出 `cloud_hashes_checked=0`。用当前导航几何计算 0.97 m × 0.74 m 保守矩形扫体及前缘方向门，分别读取运动前和到达后的 HT。起点圆按整个闭格是否在半径内判定。每段只用其时刻可见的感知层，未重建导航内部的历史拒绝锁存。它不检验场景网格碰撞，网格检查见仿真包。历史运行中的连续连接器在此次核验期间修复了位移单位，所以离线门重算结果不能替代修复后在线测试。

`evidence/perception/preaction_indoor_farwirecmu01.json` 中有 83 个回读，82 个配对感知和规划帧，尾部多一个停止回读。在 80 个运动动作中，48 个的扫体和方向门都无需先验。累计 39,520 个扫体格次里，早于动作的地图上有 30,329 个直接实测，9,191 个只依赖先验。先验圈外的 3,287 个格次均已直接实测，0 个格次缺支撑或遭否决。160 个方向门里 136 个有实测分数，24 个使用先验。第 62 帧发出的动作开始触及先验外栅格，第 77 帧车心严格越过 3 m。末帧车心在 3.2 m，整车仍未完全脱离起点圆。数量均允许不同动作的重复格，不能解读为观测面积或独立样本数。

对照 `preaction_indoor_farwire01.json` 和 `preaction_indoor_farwirecmu01.json` 的 `probe` 字段，两轮在第 53 帧对世界格 (75, 0) 都有 2,601 个实测上下文格，+x 评分为 0.999884。第 54 帧 T119 的一个上下文格过期，该中心虽有直接支撑却失去评分。CMU 仍有 2,601 格，评分不变。两轮前 54 帧原始点云 SHA-256 一致，第 55 帧运动分叉，后续不同轨迹不可直接做逐帧算法对照。

同一到达轨迹上的 82 帧 GPU 复算见 `evidence/perception/variance_indoor_farwirecmu01.summary.json`。CMU 与归档七种掩码一致。两套标定对 1,164,579 次窗口内直接高度冲突均无漏标。22 个 hard 分类差异格次均有历史实测冲突，当帧两套地图均否决。末帧 CMU 有 18,662 个可评分格，T119 有 3,189 个。检测范围只覆盖规定高度内的直接光束冲突，不能推断漏扫区域或复杂地形的真实碰撞率。

## Garage 坡面独立实验模式

`terrain_profile:=local_plane` 仅在 `source:=sim` 且显式传入时生效。默认仍为 `flat`。真实回放拒绝选择实验模式。已有 Indoor 和 Tunnel 的闭环结果均沿用定高仿真。独立复算只需最终关闭的 SQLite 归档，以下命令没有 ROS 发布、订阅或运动控制。

```bash
src/scout_perception/compare.sh --local-plane evidence/sim/indoor_farwirecmu01/observations/observations_0.db3 > evidence/perception/plane_check.jsonl
```

坡道仿真录制时使用独立的本地域，实际域由仿真组分配。可用 `ros2 bag record -s sqlite3 -o <新目录> /scout/points /scout/odom`，再将上面命令的文件名换成新 db3。两话题均在 map 系且同戳，每 100 ms 一对。点云为单行小端 XYZ 及 origin_x/y/z 六项 float32，所有命中及每束光心均按其发射时刻的三维姿态变换到 map。最多 48,845 个有限命中。里程计给出末时刻 map 到 base_footprint 的 XYZ 和完整四元数。用车底地面投影作为高度参考，map 保持重力对齐。记录含 `/scout/ht` 时会附加对齐比较，归档地图不会输入推理。若只录点云与里程计，需完整成对录制。

- 从本帧车体姿态的 z 轴构造局部地面切平面假设，原始高程与 HT 的高程上下文仍在世界系。未用场景网格、模型标签或未来运动。每个格在 24 cm 半径内用 GPU 两轮最小二乘拟合相对高程，排除自身，要求至少六个实测邻格、次轴标准差至少 3 cm 和拟合均方根误差不超过 8 mm。两轮分别对切面残差 30 mm 和拟合残差 12 mm 筛样。实验限于连续坡面，姿态与局部坡度上限为 15°。遇到坡折、台阶、多层或车姿误差时，切面外推会导致保守拒绝。该限制不能作为车辆实际爬坡能力。
- 用拟合后法向距离检查中心和逐束 XY 处的直接回波。低于 −20 mm 或高于 20 mm 且低于 0.885 m 记为 hard。0.885 至 1 m 的回波作为净空否决。无可靠平面时，偏离车底切面的回波只产生暂时否决。平面不足不能产生直接地面或有效 HT 评分。无直接支撑时推理会明确停止。额外诊断层为 `slope_x`、`slope_y`（世界坐标高程偏导，单位 m/m）、`residual`（沿上法向的格心残差，米）和 `plane_valid`。平面有效不代表中心已实测，仍须读取 `me`、`ob`、`v`。
- 离线输出只对有效评分且梯度对应坡度至少 2° 的格比较最近上坡与下坡朝向，汇总八个上坡方向、分数差和判定分歧。相同前缘格的分差只反映分类器的方向响应。两个运动方向的车心、扫体和可到达性仍要分别核验。
- 初次 Orin 实测见 `evidence/perception/plane_indoor_flat01.jsonl`。82 帧 Indoor 平地归档在原 HT 权重与 CUDA 上重算，原硬障没有一格变为可支撑，全部仍否决。首帧较保守，1,580 个直接地面格、15 个评分格。末帧为 26,720 和 18,661。首帧后的逐帧绝对残差 P95 中位数约 0.251 mm，坡度 P95 中位数约 0.096°。传输核对了四个新增层和原八方向有效掩码。这是平地固定轨迹试验，不能证明坡道可通行。

## Garage 首测修复前的归档对照

[坡面与平地三帧图](../../evidence/perception/garage_profile.png) 和 [逐帧数字](../../evidence/perception/garage_profile.json) 由下列离线命令生成。该图使用修复前的 6 帧传感器记录、GPU 输出和样本 SHA。已有 NPZ 时直接运行最后一条。要复算本节旧结果，用 `a492843` 的感知源码和未占用的目录。当前代码采用下节的首测初始化，重算数值会变化。

```bash
src/scout_perception/compare.sh --local-plane evidence/garage/slope/sample/sample_0.db3 --export "$PWD/evidence/perception/garage_slope01" > evidence/perception/garage_slope01.jsonl
src/scout_perception/compare.sh --local-plane evidence/garage/flat/sample/sample_0.db3 --export "$PWD/evidence/perception/garage_flat01" > evidence/perception/garage_flat01.jsonl
python3 -B src/scout_perception/test/garage_report.py
```

每份归档为连续三个仿真时刻，移动约 0.12 m。坡面第 3 帧 4,664 个直接实测格中 1,273 个可用八方向评分。平地起点同帧为 3,558 和 861。对两组相同的局部坐标窗口 x∈[−1.2, 1.2]、y∈[0.25, 1.5]，分别回归原始点云和 GPU 直接高程 h，无需输入里程计倾角、平面层或通行掩码。前者沿 +y 分别为 −4.492° 和 0°。坡面三个时间点的高程回归为 −4.590°、−4.410°、−4.257°。两种回归共享传感器配准，模型三角网格另由仿真组核验。

坡面末帧 1,096 个有分且估计坡度至少 2° 的前缘格中，局部最大坡降与相反方向在 0.50 处翻转 71 格，70 格距缺失直接支撑不超过 8 cm。固定比较 −y 与 +y 后仅 43 格翻转，其中 33 格仅上坡达标、10 格仅下坡达标，车前 0 格。当前结果提示要核查边缘上下文及局部梯度估计，不能据此声称真实上坡或下坡更加安全。

## Garage 坡面首测偏差与修复

在 3.6 m 下坡目标试验中，车心到达 y=0.68 m 时，第 18 帧判定停车区有硬障。保存的 20 帧原始点云、逐束光心及里程计在 `evidence/garage/nav36_02`。旧程序离线重算的第 17 和 18 帧与在线归档 GridMap 的全部 20 层逐格相等，包括缺测位置。两次闭环是否收到同一组点云与位姿，见 [Garage 对照](../../evidence/garage/nav36_02/compare.json)。

世界格 (−1, 97) 只有第 1 帧收到两束回波，高程均值 2.862821 m。此前空格内的零高程虽无实测，仍按方差 10 参与融合。记单束高度为 z，观测方差为 R。旧算法首帧把世界零点当作有效先验，得到 10z/(10+R)。两束分别计算再求均值为 2.844467 m，与 GPU 记录相符，初值低了 18.35 mm。第 17 和 18 帧格内没有新命中，但周边拟合面有变化，法向残差从 −19.995 mm 到 −20.134 mm，跨过否决门。

自 `0a5ea5a` 起，只有显式仿真 `local_plane` 在没有有效历史时直接以首批通过点级检查的回波均值及平均测量方差初始化。已有历史时仍用原更新。世界高程同时加常数后，首测均值增加同一常数，首测方差取决于回波与光心的高度差，均不再依赖空格的数值。相邻高度与原始光束仍独立检查，20 mm 法向门、失效历史和导航硬障锁存不变。启动日志应给出 `empty_cell_initialization=first_valid_batch`。真实回放和默认平地使用 `legacy`。修复前后，默认预处理的仿真 CUDA 源码、真实上游适配和标定的哈希一致，见 [源码对照](../../evidence/perception/nav36_source_parity.json)。

| 相同输入的第 18 帧 | 原算法 | 首测修复后 |
| --- | ---: | ---: |
| (−1, 97) 法向残差 | −20.134 mm | −1.247 mm |
| +y 有效评分 | 无 | 0.990656 |
| 目标 475 格内硬障 | 2 | 0 |
| 目标 475 格内直接实测 | 468 | 470 |
| 离线规划 | goal_hard_obstacle | revalidated |

[完整复核](../../evidence/perception/nav36_diagnosis.json) 按原反馈逐帧调用导航。修后第 18 帧只续验了通向 y=0.80 m 的中间路径，第 20 帧仍有一个停车格缺测。此对照不能证明已经闭环到达。Indoor 82 帧固定轨迹中，归档硬障漏否决和误作直接支撑均为 0。另将原始点、逐束光心与里程计同时垂移 −4 m 和 +32 m，各 20 帧的有效高程位置、支撑、硬障、否决、更新、平面与评分有效掩码逐格一致。每轮 1,757,640 个共同有效方向分数，在 0.50 与 0.65 均无翻转。浮点值仍会改变。+32 m 组全图最大高程差 27.27 mm，最大分差 0.002355，−4 m 组则为 0.00048 mm 和 0.00000942。这里仅检验两组偏移和两条判定线，没有证明任意输入下数值相等。

在工作区根加载 Humble 与本项目后，以下命令只核验已保存的两组 NPZ、原始消息、线上 GridMap 和对应 JSONL，不使用 GPU，也不向 ROS 发布。

```bash
python3 -B src/scout_perception/test/audit_first_observation.py
```

在独占 GPU 的窗口内可按以下方式重算新版本。示例将结果放入新目录，保留旧证据。`--probe` 参数是 4 cm 世界格整数地址。`--shift-z` 同时调整三类输入的坐标表达，原始 SQLite 始终只读。点云 SHA 取自坐标变换前的原始字节。

```bash
db=evidence/garage/nav36_02/sample/sample_0.db3
out="$(mktemp -d "$PWD/evidence/perception/nav36_check.XXXXXX")"
src/scout_perception/compare.sh --local-plane "$db" --probe -1 97 --export "$out/base" > "$out/base.jsonl"
for shift in -4 32
do
  src/scout_perception/compare.sh --local-plane "$db" --probe -1 97 --shift-z "$shift" --reference "$out/base" > "$out/shift_$shift.jsonl"
done
```

### 同一坡道的闭环复核

在独立运行 [nav36_03](../../evidence/garage/nav36_03/result.json) 中，新版感知接入原闭环。对两个版本各自的在线订阅结果和独立离线重算结果做 [序列化 SHA-256 对照](../../evidence/perception/nav36_online_prefix.json)，旧版 20 帧全部相等，新版在输入相同的前 18 帧全部相等。新版第 19 帧车心已到 0.72 m，旧版停于 0.68 m，此后的观测不能再视作同一输入。以下命令同时核验点云、反馈位姿、动作，以及第 17、18 帧的原始 CDR、栅格布局和每个地图层。

```bash
python3 -B src/scout_perception/test/audit_online_prefix.py
```

新版以 91 帧、90 次运动到达 3.6 m 目标，下降 0.28282 m，第 89 帧整车脱离 3 m 先验圆。第 91 帧停车区 475 格均为实测。独立 [网格扫体](../../evidence/garage/nav36_03/sweep.json) 的 270 段没有触发冲突。该次为连续直坡，未验证折坡、多层切换、牵引打滑或实车。

[计时复核](../../evidence/garage/nav36_03/timing_order_review.json)发现，第 2 帧独立订阅端的导航状态回调比同戳 HT 回调早 127.258134 ms。按[回调顺序检查规则](../../experiments/garage/collect_timing.py)，整场只报告 CUDA 事件计时。含首帧的 91 帧中，高程建图及上下文处理的中位耗时为 128.781 ms，HT 推理为 62.521 ms。[旧计时文件](../../evidence/garage/nav36_03/timing.json)仅保留原始记录，不引用该场的感知流水线墙钟耗时或端到端延迟。仿真逐拍等待同戳回执，仿真时钟的 10 Hz 不能作为实际处理频率。

### 同格分歧与同段通行

用第 18 帧做一个固定时刻的对照。这是 3.6 m 闭环出现决策分叉前最后一个共同观测时刻。检验对象为与 y 轴平行的 4 cm 线段，两次均以车头朝行进方向前进，起终点对调。导航的两套动作模板必须覆盖同样的 494 个闭格。要求整个扫体已实测，两端车心沿 +y 的高程变化对应至少 2° 下坡，四个前缘方向门都有实测有效分数。两向分别读取各自的两个前缘格，取最低分按 0.50 判定。随后用实际 `Mission` 自第 1 帧重放到第 18 帧，逐段检查两向历史门限。全程不发布地图和控制命令。

| 比较对象 | 总数 | 分歧或仅一向放行 |
| --- | ---: | ---: |
| 同一有分前缘格的 ±y 两个方向 | 19,902 | 851 |
| 同段双向前进，按当前帧 | 5,621 | 24 |
| 同段双向前进，含任务历史 | 5,621 | 62 |
| 两端车心均在当前车头以远，含任务历史 | 3,438 | 0 |

[逐段复核](../../evidence/perception/nav36_grade_directions.json) 保留了历史导致的迁移。当前 24 对单向中有 18 对被历史变为双拒，6 对仍为单向。另外 56 对当前已双向达标，因第 3 到 8 帧出现过低分而变为单向。其首次低分时整车扫体都没测全，其中 54 对的首次低分格距缺测不超过 8 cm。直至第 18 帧，这 56 对在扫体测全时均未出现低于 0.50 的对应门。两向分歧全部在当时车后且尚未驶过的区域。没有一个合格扫体完全位于 3 m 先验圈外，本表也未使用先验补齐任何观测。相邻片段重叠，56 对对应 48 个不同的首次低分方向门。

先固定上表和所有分歧段，再离线读原生网格做 [静态几何核验](../../evidence/perception/grade_context_geometry.json)。24 对当帧单向与 56 对历史新增单向共 80 段，两个方向都满足棱柱净空、全矩形支撑和轮胎带检查。没有发现几何上的单向限制。本次到达并不能说明方向分数改善了选路。早期缺测附近的低分有可能在后续限制方向，是否需要随新证据修订要另行对照。没有用几何结果改写传感器、评分或导航锁存。核验未涉及滑移、动力学、转向接入或长期探索效果。

在工作区根执行以下命令。第一条仅需保存的 GPU 输出和已加载的导航包。第二条需要已记录的任务结果、原生 DAE、Garage 的 `qualify_directions.py` 及本地 GEOS。静态脚本只检查已列出的 4 cm 片段，略去 Garage 长程任务所用的终点必须离开起点圆的条件。

```bash
python3 -B src/scout_perception/test/audit_grade_directions.py evidence/perception/nav36_after --frame 18 > evidence/perception/nav36_grade_directions.json
OPENBLAS_NUM_THREADS=1 python3 -B src/scout_perception/test/grade_context_geometry.py
```

### 跨场景的历史低分分层

[离线核验脚本](test/audit_low_history.py) 逐帧只看当时和之前的实测。枚举沿 0°、45°、90°、135° 及相反朝向各自前进一个栅格动作的同段组合，轴向每步 4 cm，对角约 5.66 cm。当前整段必须全实测且两向前缘都有分，先验不参与样本筛选。三种回溯规则始终保留当帧低分。全历史保留任一旧低分，去边缘只排除历次低分都在扫体缺测且读数距缺测不超过 8 cm 的情况，完整历史只保留低分当时整个动作扫体均实测的历史。表中均为重叠的动作对次，方向不对称包括“本来双拒后去掉一侧历史”的情况，因此筛除低分不保证单向数降低。这是方向门分层，没有改动或重跑路径选择。

| 轨迹 | 帧 | 可比动作对次 | 当前单向 | 全历史单向 | 去边缘单向 | 完整历史单向 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [真实注册](../../evidence/perception/low_checked_registered.json) | 64 | 439,683 | 42,436 | 59,799 | 62,211 | 46,410 |
| [Indoor 3.2 m CMU](../../evidence/perception/low_checked_indoor_farwirecmu01.json) | 82 | 2,533,767 | 1,824 | 51,725 | 43,928 | 2,275 |
| [Indoor 3.2 m T119](../../evidence/perception/low_checked_indoor_farwire01.json) | 64 | 317,195 | 4 | 1,657 | 811 | 4 |
| [Indoor 探索](../../evidence/perception/low_checked_indoor_explorewire01.json) | 79 | 172,046 | 4 | 713 | 322 | 4 |
| [Indoor 短程](../../evidence/perception/low_checked_indoor_raw01.json) | 32 | 193,043 | 4 | 1,051 | 516 | 4 |

真实包默认没有仿真低分锁存，表内历史规则都是事后对照。在当前已恢复达标、历史上曾低于 0.50 的 122,377 个单方向动作次中，28,554 次曾在扫体全实测时低分，64,255 次仅在扫体未测全时低分且至少一次远离缺测边缘，29,568 次只在扫体未测全且邻近缺测时低分。Indoor 3.2 m CMU 对应 92,017 次，依次为 559、71,223 和 20,235。仅以某格距缺测边缘的距离，不能判定整车是否已有完整支持。

真实回放只对有同戳 ROS 记录的前 55 帧复原已发布动作。验证每条路径动作串、端点、扫体格数、去重方向门数及最小裕度。基线有 4 条非静止路径、628 次逐动作读门，6 次经过历史低分门。可选 repair 为 5 条、750 次和 11 次。所有命中均为转向 0.65 门，低分出现时扫体有完整实测，发布时均已达标。四组 Indoor 保存的 HT、Path 与状态同戳配对后，已发布路径逐动作 11,046 个读门，包含 3,970 个无当帧分数的先验门。按真实反馈另核 247 个运动步骤，运动前 497 个读门中 303 个无当帧分数，均在先验圆内。两种口径都没有命中过往低分。不能从这些已发布路径推断被历史排除的备选路径，更不能据此认定可以删除历史。

```bash
for run in registered indoor_farwirecmu01 indoor_explorewire01 indoor_farwire01 indoor_raw01
do
  OPENBLAS_NUM_THREADS=1 python3 -B src/scout_perception/test/audit_low_history.py "$run" > "evidence/perception/low_checked_$run.json"
done
```

## 真实包起姿拒绝归因

只读主包 `16_40_20` 的前 64 个同戳原始点云、配套注册变换与 GPU 输出。用已保存的导航输入 SHA、时间和拒绝码逐帧匹配。在每帧实测位姿上重查停车扫体和原有接入候选，未添加安全先验。下表的“接入通过”只描述起姿，不保证连接目标。

| 原因 | 帧号 | 帧数 |
| --- | --- | ---: |
| 车底存在从未实测的格 | 1–25 | 25 |
| 未实测与质量拒绝并存 | 26–31 | 6 |
| 车底均曾实测，当前有质量拒绝 | 39–46 | 8 |
| 停车扫体完整，首个转向被拒 | 54 | 1 |
| 接入通过 | 32–38、47–53、55–64 | 24 |

[原始端点与停车扫体](../../evidence/perception/real_ingress_audit.json) 共发现 12,890 个从未实测的缺口格次。使用截至该帧的全部原始点云，其中 6,313 个没有端点，6,577 个仅有车体过滤区回波。滤除点在车体系的高度为 0.111 至 0.680 m，不能把它们当作地面。另检查分箱边缘 ±20 μm，没有未滤除的潜在端点。首帧的 517 格全部缺测，第 31 帧仍有 17 格从未实测，第 32 帧用当时位姿得到 501/501 格完整直接支撑。早先的车底盲区无法通过积累同一批历史补齐，必须有新观测。这里是固定记录的位姿演变，不能让真实车辆先盲驶 31 帧。

[质量拒绝追溯](../../evidence/perception/real_ingress_conflicts.json) 区分显式硬障、时间方差与直接冲突。64 帧停车扫体未出现 hard，也没有只因历史锁存失去的支撑。10 个不同格累计 40 个质量否决格次。7 个在末次有效回波后经历 22–24 次时间更新，其间没有其他有效区内回波或可能的可见性方差增量。它们只在同时存在未测格的第 26–31 帧阻挡车底。即便修正其时间标定，也不能解决这些帧的全部缺口。

其余三个车底格及一个转向外扩格有独立冲突。上游后验方差不高于最后一批被接受回波的最大测量方差，之后每帧的时间增量不超过 0.01。程序使用全部同格候选回波给出上界，并以连续射线段和放宽后的相交条件排查可见性更新。首次质量拒绝时每格都有高差小于 0.12 m 的已测邻格，可排除孤点过滤。以下上界均小于 0.25，单靠时间项不能解释拒绝。对应回波位于清晰的格内，均通过原始距离及高度检查，但没有形成新的 `fresh`，每个未接受的离群回波会让上游方差增加 0.01。

| 世界格 | 末次直接更新 → 首次质量拒绝 | 仅时间更新的方差上界 | 冲突束数 | 相对保留高程的差值 |
| --- | --- | ---: | ---: | ---: |
| (−3,19) | 11 → 26 | 0.1763 | 9 | −84 至 −70 mm |
| (0,51) | 32 → 39 | 0.1033 | 17 | +60 至 +93 mm |
| (−1,46) | 30 → 44 | 0.1748 | 9 | +100 至 +140 mm |
| (−2,77) | 44 → 52 | 0.1148 | 16 | +79 至 +106 mm |

第 54 帧停车扫体为 502/502 格有效。原算法的 10 个接入候选都在第一步转向被拒。5 个被 (9,98) 的 +y 分数 0.5961 拦下，另 1 个被 (0,95) 的方向 3 分数 0.4131 拦下，均未到旋转的 0.65 门。其余 4 个触及上表最后一格。旧高分和旧位姿都不能代替当下证据。上述冲突可能来自表面变化、遮挡、配准误差或真实障碍，现有记录无法确认物理成因。无人为恢复任何否决格，未重算 GPU 高程或 HT。方差值是依据上游公式给出的界，原归档没有保存具体方差张量。

在工作区根加载 Humble 和安装后运行下列命令。第二条使用第一条的结果，几何审计只读取至相应时刻的传感器记录。每次复核均保留正式导航和感知门限。

```bash
OPENBLAS_NUM_THREADS=1 python3 -B src/scout_perception/test/audit_real_ingress.py > evidence/perception/real_ingress_audit.json
OPENBLAS_NUM_THREADS=1 python3 -B src/scout_perception/test/audit_real_conflicts.py > evidence/perception/real_ingress_conflicts.json
```

## 第二份实测记录的选择

[预检记录](../../evidence/perception/second_bag_preflight.json) 只比较原始传感器主题、坐标链、时间和观测运动，未以评分、通过率或路线选包。优先检查 10 月 28 日跨日期包。它使用不同的车体坐标树，缺少当前读包器要求的三段直接变换，不能照搬 9 月标定。另两份 9 月 1 日包中，16:38:58 的前 64 个有定位包围的点云时段内平面净位移为 2.777 m，16:35:48 为 0.505 m。选择前者做第二次独立录制验证，不能据此主张更换了物理场地。674 个点云中 667 个有时间包围，第 8 个原始点云是首个可用帧，48,018 个有限点。定位括号最大 100 ms。预检仅对入选包首个有效点云解码 XYZ，未运行任何感知模型。

## 方向、参考点与适用范围

[训练及部署源码对照](../../evidence/perception/training_coordinates.json) 保存本机绝对路径、SHA-256、关键行号和八方向偏移。在工作区根加载 Humble 与安装后，运行 `python3 -B src/scout_perception/test/audit_training_coordinates.py` 可逐文件对照归档 Git 对象。归档 [ht_trans 7a95976](https://github.com/CQULzz/ht_trans/tree/7a95976589ad8e4d45d5f3d6b4924dbd9d9a43b6) 中学生权重与部署权重逐字节相同。该归档不含生成此权重的完整训练运行记录。单独的 mini_25 复现实验明确指出早先成功运行所用 all_29 清单缺失，不能将该复现实验的测试结果归于当前模型。

### 标签与通道

本机 `mtramap-scout-ht-collector` 的 `collector_original_adapted.py` 在 8 个基准朝向附近各加入 ±22.5° 的随机扰动，先检查静态姿态，再给出沿车头正向 0.2 m/s 的短程命令。转换器使用前点沿初始偏航的正投影、累计姿态、通过时间和横向偏离形成标签。这里的随机扰动不能解释为整个方向扇区均能通过。已核到的采集代码没有倒车或原地旋转标签。

[学生加载器](https://github.com/CQULzz/ht_trans/blob/7a95976589ad8e4d45d5f3d6b4924dbd9d9a43b6/ht_tra_classification_scout_mapping/utils/dataloader.py#L1285-L1432) 随机选择学生输入方位 φ，按 φ + k×45° 裁出八个方向的教师输入。[蒸馏损失](https://github.com/CQULzz/ht_trans/blob/7a95976589ad8e4d45d5f3d6b4924dbd9d9a43b6/ht_tra_classification_scout_mapping/utils/utils_fit.py#L385-L465) 将第 k 个教师结果与学生第 2k、2k+1 个输出配对。训练图像 x 向右、y 向下，通过旋转及 `np.rot90` 将前向送到行号减小方向。当前地图上 s0 到 s7 相对地图 +x 逆时针等分，每个方向评价一个朝向下的前进线索。网络只有一张高程输入，无挡位、速度和轮胎受力输入。

导航保留原 `configuration` 口径。给定同一车体姿态，前进和倒退都按真实车头偏航读相同的方向与偏移，车体扫过的格仍逐段检查。转向覆盖中间方向档。0.50 平移门和 0.65 旋转门是规划约束。倒车安全性、原转动力学、方向扇区内的最坏情况及非对称实车地形响应均未获训练或单独标定证明。换成相反方向并平移前缘，会查询另一朝向下的前向任务。只换通道还会改变该分数对应的车身中心。两者都不能直接充当同一车辆倒车的真值。

### 三种偏移的区别

以下位置按水平车身、车身长 0.925 m 计算，原标注也对俯仰旋转后的前点做了投影。

| 来源 | 车身中心向前的名义距离 | 用途 |
| --- | ---: | --- |
| 物理车头 | 0.4625 m | 长度的一半 |
| 转换器计算的学生位置 | 0.490784 m | 前点加 0.04√2 m 目标距离的一半 |
| 实际写入的教师像素 | 0.0425 m | 前点减 0.42 m，输出整像素坐标 |
| mapping 训练加载器的学生中心 | 0.4825 m | 在教师坐标上再前移 0.44 m，其中 0.02 m 是超出车头的名义量 |

[转换器第 608 至 675 行](https://github.com/CQULzz/ht_trans/blob/7a95976589ad8e4d45d5f3d6b4924dbd9d9a43b6/ht_tra_classification_scout_mapping/txt_annotation_frontcar_repeatdata_teacher_elefilesave_multiprocess_plane_onelabel_returntime_new.py#L608-L675) 计算两套坐标，标签第 3、4 列实际写教师像素。mapping 版本用 20.52/513 = 0.04 m/像素，将 −0.42 m 再减 0.02 m 得教师相对学生的 −0.44 m。另一个非 mapping 版本的同名加载器按 21/513 m/像素计算，且教师到学生的图像 y 方向符号相反。没有找到能将具体加载器执行记录与该权重唯一绑定的完整清单。

| 地图方位 | 现用和上游 T119 前缘格偏移 | 数组行列偏移 | 有效距离 |
| --- | --- | --- | ---: |
| 0° | (12,0) | (−12,0) | 0.4800 m |
| 45° | (9,9) | (−9,−9) | 0.5091 m |
| 90° | (0,12) | (0,−12) | 0.4800 m |

两个学生名义距离在 4 cm 整格中心上直接投影并四舍五入，八方向均与当前 `T.OFF` 一致。部署读取相较 0.4825 m 的轴向误差为 −2.5 mm，斜向为 +26.6 mm。原始转换先将教师点截断为像素，加载器再四舍五入位移并旋转裁剪。亚格位置、俯仰和角度变化会影响对应关系，不能将上表当成训练逐样本像素完全复原。原独立 ROS 感知包直接发八个输出层，方向重排为恒等，未在输出中额外向车头平移。当前偏移仅由规划端施加一次。

### 有效掩码与窄口

模型结构规定 51×51 感受野，291×291 输入输出中央 241×241 个位置。早期 ROS 节点在推理时按 51² 窗中有限输入比例至少 0.70 判定有效。当前复用的上游 CUDA 桥接 `cuda_ht_context.py` 第 10 至 43 行采用另一项推理约束。以实测地面或有有限高程的障碍为来源，最近距离不超过 0.25 m 的位置需至少占 90%，也就是 2,601 个位置中至多 260 个超距。任何被拒又没有有限障碍高度的输入都能单独否决窗口。两种输入有效率的分母相同，分子定义不同，不能仅比较百分比。网络输出类别中不含这一有效性判据。ROS 端再按实测与障碍条件只发布获准分数。

[Indoor detour02 实录](../../evidence/perception/door02_context.json) 的第 719 帧，距发布边缘至少 31 格的 32,041 个窗口与线上 v 完全一致。半径 25 格指沿坐标轴的 1 m 范围，另留 6 格以查找窗外近邻。窗口有高障碍并不必然失效，有限障碍高度参与网络输入，障碍自身仍不可通行。未测墙后区域或远端缺测可能让支撑数不足。此归档仅保留原始云散列、位姿与线上地图，无法凭它区分物理遮挡、没有光束、入射条件或融合拒绝。

- 前行对照固定 x=26…33 格，沿 +y 从中心 y=357…408 分别前进一步，416 个动作两端查询 y+12、y+13，去重成 424 个 s2 前缘格。全部实测，零障碍，所有窗口超距 264–1,197 格，无过期否决，全部无分。目标 (29,409) 和末端前缘 (29,421) 各有 664 和 1,144 个超距位置。后者有 927 个在 y≥422 格。
- 导航另枚举入口平面内全部正 Δy 的 F/R 平移，包含斜向与两格跨越，并在末端检查停车。472 个动作仅两条倒车通过。它们的车头朝 −y，查 s6 的 y=357、358。x=31 对应 0.9250、0.9135，x=32 对应 0.7072、0.6672。再倒至中心 y=376 后，下一步所需 (32,365,6) 仍差 5 个位置才能达标，门宽投影左侧超距 153 个，右侧 112 个，内部 0 个。其他方向有分不能替代该读数。
- [probe01 的 946 对反馈](../../evidence/perception/door_probe01_receipts.json) 与旧组第 719 帧地图散列相同。第 719、720 帧回执各触发 0.12 rad 转动。第 721 帧 (32,354,6) 从 0.503119 经 0.502820 降至 0.499612，原试探路线与原返回路线同时触发低分，改走其他路线。此处超距仍为 177 个，近邻、地面与障碍掩码未变。窗口内地面高度最大差约 1.4×10⁻⁹ m，12 个障碍格高度变化超过 1 mm，最大 36.6 mm。不能据此独立归因于某个网络输入。到第 876 帧从东侧才使 (32,365,6) 超距数从 265 降至 259，首次获分 0.51974。两组均只有上述 424 格中的 73 格曾获分。第 939 至 946 帧连续八次没有验证通过的前缀，末帧目标及前缘仍各有 568 与 1,083 个位置超距。

### 实际动作的两种方向读法

每个数字来自同戳控制回执下一步真实发生的运动，用动作前地图核查。换读法只作事后对照。平移按 0.50，原转按 0.65。原转无平移方位，因此只列车头。门次包含同一路段上的相邻重复读数。无分时单列缺失，保留原起点先验标记。

| 闭环 | 方向 | 动作数 | 车头达到门限 / 无分 | 有分时最小车头裕度 | 换到运动方向与对应前缘后的达标 / 无分 / 低分 |
| --- | --- | ---: | ---: | ---: | --- |
| [detour02](../../evidence/perception/direction_actions_detour02.json) | 前进 | 164 | 422 / 36 | 0.4866 | 422 / 36 / 0 |
| 同上 | 倒车 | 384 | 795 / 22 | 0.3465 | 781 / 33 / 3 |
| 同上 | 原转 | 386 | 409 / 27 | 0.1014 | 不适用 |
| [probe01](../../evidence/perception/direction_actions_probe01.json) | 前进 | 166 | 427 / 36 | 0.4866 | 427 / 36 / 0 |
| 同上 | 倒车 | 386 | 800 / 22 | 0.3465 | 781 / 38 / 3 |
| 同上 | 原转 | 386 | 409 / 27 | 0.1014 | 不适用 |

两组各另有 8 次静止。车头读法下所有无分门次都位于起点先验范围。仅保留整车实测且完全位于先验外的倒车，分别为 308 和 310 个动作。车头 637 和 642 门次都达标，换位移方向和锚点后各 601 门次达标，33 和 38 门次无分，各 3 门次低分。低分分别集中在第 893–894 与 897–898 帧。若在原前缘像素只换相反通道，各有 31 门次低分。两组路线共享长前缀，差异不构成独立重复，更不能据此推出哪种倒车读法更安全。

在工作区根运行以下只读复核。输出 JSON 可另存到新文件。

```bash
python3 -B src/scout_perception/test/audit_training_coordinates.py
for tag in detour02 probe01
do
    d="evidence/sim/indoor_door_$tag"
    python3 -B src/scout_perception/test/audit_door_context.py "$d"
    python3 -B src/scout_perception/test/audit_direction_actions.py "$d"
done
python3 -B src/scout_perception/test/audit_probe_receipts.py evidence/sim/indoor_door_probe01
```

## 第二包的起姿拒绝与双路核验

对预选独立录制用真实 CUDA、原权重和 `goal:=auto search_profile:=baseline` 逐帧等待导航回执，无先验。第一次 [64 帧回放](../../evidence/perception/real_second.liPC4LnS/independent.json) 在所有时刻均为 `unsafe_ingress`，从未锁定目标。22 帧仅有未测，9 帧未测与质量否决并存，4 帧仅有质量否决，29 帧质量否决与历史硬障并存。主记录器缺第 42 帧 HT，标准验收失败，旧日志保留。[双路核验](../../evidence/perception/real_second.liPC4LnS/dual_audit.json) 用独立监听器保存的 NPZ 重建 64 张 GridMap，序列化散列逐张相同，主记录器实际收到的 63 张摘要一致。原包与独立监听器的位姿矩阵最大绝对差为 8.88×10⁻¹⁶。原始里程 CDR 未留存，使用归档重建仅 13 帧里程散列一致，不能声称里程字节相等。

[逐格历史](../../evidence/perception/real_second.liPC4LnS/hard_history.json) 共追踪车体后来覆盖的 64 个历史硬障格。实录规则按已滤波高程相对 5×5 低邻是否高出 18 cm 检测台阶。线上没有保存内部滤波结果，审计在首次硬障时从同窗已测或硬障格中固定最低的已发布高程作为对照，涉及 30 个不同低邻。第一批硬障的 17、18、28 帧合计引入 49 格，当时车体俯仰有明显波动。首次有同格原始束的 45 格来自车前约 1.83–2.81 m，没有证据将它们直接判为车体自反射。17 帧新增 24 格的高侧原始平均高程中位为 0.249 m，下一帧新增 12 格的低邻已发布高程中位为 −0.133 m。回波与位姿投影均影响变化，本包无逐束时间或独立实测地形，不能唯一归因于定位、运动畸变或障碍移动。

- 两格同一扫描均有未被车体过滤的端点才进行高度比较。所有可能的高低端点差均超过 +18 cm 计为确认，最大差仍不超过 +18 cm 计为与旧正台阶不一致。其余为混合或无同帧证据。首次同时有束的 6 格对平均高度差绝对值均小于 9.26 mm。剔除距分箱边界不足 20 μm 的端点。
- 在最后一次硬障至车体首次覆盖前后界定的时间段内，64 格各有 5–19 次原始扫描、4–19 次新的整格 `fresh`，首次硬障到首次覆盖相隔 1.80–4.60 秒。64 对均有双侧同戳回波，31 个不同时间戳共 334 对次。两格平均高度差绝对值中位 5.44 mm，最大 83.37 mm。该比较在首次车体覆盖时截断，后续帧不参与。
- 从首发至第 64 帧累计 2,811 格次，346 次两格有束且不一致，2,465 次未同时重新观测。车体覆盖时的 446 格次当帧全无同戳对照，最近一次双侧观测距当时 0.50–2.70 秒。当前发布层中 422 格次为实测，24 格次仍由质量否决。只作诊断，不释放锁存。即使假设所有历史硬障都不再独立挡路，29 帧每帧还有 21–93 个其他质量否决格。其余 35 帧也因未测或质量条件受阻。单独改变历史硬障可能恢复完整停车扫体的上限为 0 帧。

复算已有记录只读取本地数据。下列末行需先有前一行双路结果。重新启动回放前须确认本机 GPU 和域 86 未被占用。脚本均在新目录写入结果，无控制器。

```bash
d=evidence/perception/real_second.liPC4LnS
export OPENBLAS_NUM_THREADS=1
python3 -B src/scout_perception/test/check_second_recording.py "$d"
python3 -B src/scout_perception/test/audit_two_listeners.py "$d"
python3 -B src/scout_perception/test/audit_replay_hard_history.py "$d"
```

### 发布历史修复与整包复验

只有 `bag` 且等待同戳规划回执时，HT 发布历史保留 8 张。其余流仍为 1。修复后[独立复验](../../evidence/perception/real_second.ornxDSXJ/summary.json)的前 64 帧，主记录 10 个逐帧主题各收齐 64 条。独立监听与原失败组逐帧的 GridMap 重序列化散列一致，64 帧仍均拒绝接入，未锁定目标。旧的第 42 帧主记录缺失保持原状。

随后在另一新目录重放同一录制的全部 667 张可配准点云。原始点云有 674 张，起始 7 张无合法定位括号。主记录各逐帧主题、GPU 输出、同戳导航回执和独立地图状态均为 667 条，首次锁定后另有 470 条目标消息。参见[主报告](../../evidence/perception/real_second_full.vX2DyW3E/summary.json)、[原包与两个订阅者对账](../../evidence/perception/real_second_full.vX2DyW3E/independent.json)及[事件时间线](../../evidence/perception/real_second_full.vX2DyW3E/timeline.json)。本轮记录全部时戳与 HT 散列，完整地图仅留第 1、198、199、667 帧。传感器跨度 66.604 s，里程计 XY 折线 62.757 m。末帧累计实测 697.1248 m²，已扫未驶 405.0096 m²。感知流水线、HT、处理至同戳回执的中位数分别为 188.301、71.351、662.365 ms，不能用作实车规划吞吐保证。

| 观测版本 | 结果 | 核验要点 |
| --- | --- | --- |
| 637 帧 | 静态车体已有证据缺口 | 仅历史硬障 434 帧，历史硬障与当前质量等并存 150 帧，其余 53 帧。缺口计数按当帧硬障、当帧质量、历史硬障、存续质量、曾测现缺、从未测得的优先序互斥分类。与短包的历史硬障优先口径有别。实录没有发布 expired 层。 |
| 455、541 | 车体当下有支撑，接入未通过 | 最后尝试的报告分别为方向分 0.64361 低于 0.65 和格 (27,−298) 的障碍。二者和上行合计 639 帧 unsafe_ingress。 |
| 198 | 初次接入、锁定、发布路径 | (-10.60,−6.72,1.10715)，46 姿态，长 2.16515 m。 |
| 199、200 | 接入通过，规划超预算 | 第 199 帧重验保留一条边、撤回一条边，路径 46→0 个姿态，全局路点 3→0。两帧均未找到预算内替代路线。 |
| 456–458、542–563 | 可接入，目标停车位无支撑 | 25 帧均在目标停车投影 (-273,−175) 遇到障碍。该格在 198、199 帧均实测且无障碍，稀疏存档不能确定首次变化帧或类型。 |

[复核已撤路线](../../evidence/perception/real_second_full.vX2DyW3E/withdrawal.json)从实测姿态、接入词与动作词重建第一条路径，核对连续起终点、长度和门数。99.248 ms 后，旧扫体的 2,061 格仍全部实测，116 个不同阈值与方向的门中 30 个有分转低，涉及第 19–30 个动作。其中 26 个是 0.50 平移门，4 个是 0.65 转向门。首个失败的转动在 (−11.52,−7.68)，两道门分别由 0.74538、0.81180 降至 0.59260、0.61991。同期原始里程位移 0.08337 m，接入词也发生变化。日志没有每条边的端点，不能唯一归因到某条边，更不能断言物理路面变化。

[停车投影的边界估算](../../evidence/perception/real_second_full.vX2DyW3E/footprint.json)仅使用已核过的归档碰撞几何、实测平面位姿及封闭的 4 cm 网格。四个圆柱车轮底部的母线代表刚体平地近似，不是实测接触斑。按 64 帧前缀、历史否决的永久性、首拒格的字典序和后帧可排除的范围，对仅历史硬障的 434 帧、36,609 格次夹界。8,955 格次可定位，45 帧所有缺口都可定位。至少 246 帧与车轮轮廓重叠，其中至少 91 帧与理想母线重叠。21 帧可排除车轮投影重叠。至少 172 帧与底盘箱重叠。各区域帧数可以重叠，所有边界只用于事后诊断。车底下的未知高度与轮下支撑均不能因归档车辆走过就解除否决。

核验时使用与该轮散列一致的历史导航包。工作区加载 ROS 和项目环境后执行以下命令。旧版未保存完整原始地图序列，不能从统计摘要生成缺失地图。

```bash
d=evidence/perception/real_second_full.vX2DyW3E
p=evidence/perception/real_second.ornxDSXJ
export OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$PWD/$d/nav_03e7c3b/src/scout_navigation:$PYTHONPATH"
python3 -B src/scout_perception/test/stream_second.py verify "$d"
python3 -B src/scout_perception/test/audit_replay_timeline.py "$d"
python3 -B src/scout_perception/test/audit_replay_withdrawal.py "$d"
python3 -B src/scout_perception/test/audit_replay_footprint.py "$d" "$p"
```

如需独立复演，在已协调空闲的域 86 与 GPU 窗口内，从干净终端加载主安装后，按所需长度选用 `bash src/scout_perception/test/second_replay.sh` 或 `bash src/scout_perception/test/full_second_replay.sh`。二者均不带控制器。使用原包实际运动更新车辆位姿，未执行任何规划路径。

[第二份实录的完整原始消息、路线撤销、目标质量否决与重观测反例](ARCHIVE86.md)

[同段双向前驶、平地对照及 Garage 独立接触试验选点](OPPOSITE_TRANSITS.md)

[Garage 两处柱面与 Scout 五个碰撞体的独立静态核验](PRISM_CONTACTS.md)

### Indoor 狭口末动作与地图支持

[完整诊断、归档和复核命令](DOOR_EVIDENCE.md)按同一时刻的地图分开核验整车支撑、方向门与低分历史。原目标前缘在三份完整档和 recovery01 的现存原文中均未获有效方向分。后者旁路缺第 351 和 553 帧，只核当帧。全高度回波网格给出独立的必要支持条件，仅限事前几何选样和事后诊断。

[T119 三次中断及跨数据反例](T119_INTERRUPTS.md)从原始归档重建旧计划的方向门和控制分步，分开看上下文过期、远格超限、有效分跨阈值和地图裁边。告警结果只作离线诊断。

[10 月 28 日真实包输入](OCTOBER_INPUT.md)用同一录制的 TF、URDF、原始 Helios 点云与 ENU 里程核准 358 个头时间，隔离适配器未改主入口。[导航与探索的 HT 接口说明](HT_INTERFACE.md)列出支撑窗口、过期、历史否决及补证条件。
