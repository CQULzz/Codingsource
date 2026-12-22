# 10 月 28 日原始记录的独立输入预检

**结论为 358/358 个点云头可按原始 ENU 时钟配准。** 这是 CPU 输入验收。未运行感知模型、规划器或实车，未据地图表现挑帧。该录制跨日期，不能据此推断物理场地不同。它在旧工程有其他用途，不把这份资料称为从未看过的盲测集。

沿用 [前次选包顺序](test/preflight_recording.py)，先查 10 月 28 日，再考虑 9 月 1 日的其他两个包，要求真实静态标定、原始点云、ENU 定位和最早 64 个配准点云间至少 1 m 平面净移动。前次预检要求直接包含三个指定坐标对，10 月包没有这三对，因而未入选当时的运行。此次预检允许用录制内静态图的逆边、相同刚体的固定关节和四轮几何复核等价路径。没有从 9 月借用任何安装值，没有用地图或后验误差拟合外参。

## 原始证据

本机根路径为 `/mnt/data/lzz/Scout_project/home/lzz/Documents/Codex/2026-12-13/a-b-top1-top6-3`。包目录位于其下 `work/scout_review/oct_motion_v1/rosbag2_2026_10_28-17_00_43`。7,127,310,336 字节的 SQLite 文件以只读、不可变模式打开。按同目录上一级的 `motion_members.json` 和历史 `outputs/coverage_lab/scout/oct_motion.py` 核验[源文件 SHA-256](../../evidence/perception/october_input/raw.sha256)。数据库为 `8fac896f53e448c14205160e2d3772ce29e354516dbc048129fce3b693f8d7e7`。历史 `outputs/coverage_lab/night/oct_chain.py` 同样使用已录制的车架到雷达安装链。没有引入旧假设的 63.5 mm 修正。

[隔离适配器](test/october_input.py)只从四种话题生成感知输入，分别为 `/tf_static`、`/robot_description`、`/rslidar_points`、`/fixposition/odometry_enu`。独立清点其他 TF 只检查是否与静态录制冲突，不用于定位。没有读取包内地图、HT 或路径。完整预检文件 [first.json](../../evidence/perception/october_input/first.json) 的 SHA-256 为 `7c8b9180b0a1a1df6c78b1a5c2b0c6c3899f0643cb1675bf24e8d7bad65c5685`，保留每帧点云载荷散列、时刻、双方到达次序、配准括号、标定矩阵和基座、雷达位置。

### 车体与传感器

同一次录制的 URDF 中 16 个固定关节与 `/tf_static` 的 16 个刚体边逐一相符。另一条静态边是 map→viewer。动态 `/tf` 的 422 条 map→base_link 未替代车体里程计。另一路 `/fixposition/tf` 的 FP_ECEF→FP_POI、FP_POI→FP_POISH 以及 `/fixposition/tf_static` 的三个坐标对都未混入 ENU，未发现重写上述安装边。雷达为录制中的 RS Helios，在 `rs_helios_link` 上以恒等别名 `rslidar` 发云，另一个 `rs_m1_link` 不进入该链。不能从帧名推断设备序列号。

车体参考点 foot 为四轮中轴的名义地面投影。四轮中心在 `scout_chassis_link` 下为 (±0.249, ±0.29153, −0.0702) m，四个水平轴碰撞圆柱半径均为 0.16459 m。轮底面 z 为 −0.23479 m，取四个轮底点的均值。原生 `base_link` 位于后轴位置，它到车架的平移为 (0.249, 0, 0.23479) m。因此 foot 是 `base_link` 前方 0.249 m 的点。此点仅定义刚体局部参考，不把地面强制截平，不估计悬架下沉。

下表的变换把右侧子系的坐标变换至左侧父系。所有表中旋转均为三阶单位矩阵。实测 ENU 位姿的滚转、俯仰与航向均保留。

| 父系 | 子系 | 平移 (x, y, z) m |
| --- | --- | --- |
| scout_chassis_link | sensor_kit_base_link | (0.1725, 0, 0.1162) |
| sensor_kit_base_link | fixposition_link | (0.0280158179045505, 0, 0.308) |
| fixposition_link | FP_POI | (0, 0, 0) |
| sensor_kit_base_link | rs_helios_link | (0, 0, 0.434) |
| rs_helios_link | rslidar | (0, 0, 0) |
| FP_POI | foot | (−0.2005158179045505, 0, −0.65899) |
| foot | rslidar | (0.1725, 0, 0.78499) |
| FP_POI | rslidar | (−0.0280158179045505, 0, 0.126) |

固定链用两条方式闭合，一条直接经 sensor_kit，另一条经推导出的 foot。首个 foot 的绝对 ENU 平移为 (−2.54716545, 12.05392536, −0.71486476) m。以它为平移原点，不旋转 ENU 的坐标轴。此处 z 是车体投影点在本包定位坐标系中的值，不能由该值推断真实地面标高或里程计绝对精度。

### 头时钟和逐点字段

所有值为录制内时钟。使用 `PointCloud2.header.stamp`，里程计为 `FP_ENU0 → FP_POI` 的 `Odometry.header.stamp`。不用 SQLite 记录时刻拟合偏移。同步按实际接收次序等待左右两条定位消息，使用原 `pose_at` 的平移插值和旋转球面插值，限 250 ms。静态 TF 与车型描述在首个点云到达前 1.340651813 s 已齐。全部点云的右侧定位在该点云到达前已收到，最小提前量 2.292 ms。此处只检验两个报文时钟及到达次序，无法独立保证传感器与定位硬件绝对同钟。

| 项目 | 实测 |
| --- | --- |
| 首个可用头时间及括号，ns | 1793178052064368963，位于 [1793178052000000000, 1793178052100000000] |
| 末个可用头时间及括号，ns | 1793178087762458801，位于 [1793178087700000000, 1793178087800000000] |
| 定位频率与头配准率 | 377 条定位，括号全部为 100 ms，358/358 |
| 扫描头间隔最短、中位、最长 | 77.398 / 100.133 / 122.259 ms |
| 记录减头时间的中位数 | 点云 112.694 ms，定位 19.948 ms |
| 首 64 个头时刻的中心净移与折线 | 8.2881 m 与 8.3497 m |
| 全部头时刻的中心净移与折线 | 4.4950 m 与 42.5647 m |
| 点云组织与有限 XYZ | 每帧高 1,800、宽 32，57,600 点，49,482–51,558 个有限点 |

小端 PointCloud2，每点 32 字节，行步长 1,024。x/y/z 为偏移 0、4、8 的 FLOAT32，intensity、return_type 为 12、13 的 UINT8，channel 为 14 的 UINT16，通道 0…31。azimuth、elevation、distance 为 16、20、24 的 FLOAT32，`time_stamp` 为 28 的 UINT32。全部 358 帧该字段最小值为零，单帧最大值范围 77,395,916–122,723,103。把它暂按相对头时间的纳秒解释时，最大偏移减相邻头间隔的中位数为 −1,907 ns、最大为 +465,155 ns。这与扫描内相对时间一致，字段本身不声明物理时钟来源。

**本次沿用单次扫描的头时刻位姿，没有逐点去畸变。** 若将逐点值作为相对纳秒，只有 357/358 帧的末点仍有双侧定位，最后一帧末点超出末次定位 64.779 ms。不得为末点外推或据此改变头时刻选样。后续如验证去畸变，应另行冻结驱动时钟依据和公共有效片段，并保留原 358 帧的主结果。

### 冻结和复核

按原始头时间顺序使用以上全部 358 帧，不挑片段，不跳过定位质量较差或导航失败的帧。代码只在 `test` 下提供与原 `bag.frames` 一致的 `(cloud, base, lidar, origin, bracket)` 五元组。尚未接入主入口。CPU 预检不说明 GPU 成功、闭环到达或现场安全。下列命令只读原包，不启动 ROS 节点。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
o=$(mktemp -d evidence/perception/october_check.XXXXXXXX)
taskset -c 11 nice -n 19 python3 -B src/scout_perception/test/october_input.py "$o/first.json"
taskset -c 11 nice -n 19 python3 -B -m pytest -q -p no:cacheprovider src/scout_perception/test/test_october_input.py
```
