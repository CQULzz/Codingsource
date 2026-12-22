# Scout 自主导航与探索 · 2026-12-22 源码快照

这个目录是 ROS 2 Humble 工作空间。默认入口为 `scout_bringup`，支持实录规划、仿真定点导航和自主探索。**运行需要另备原始模型、CUDA 环境、实录或 CMU AEDE 仿真资源。** 本次只发布源码与说明。文档中指向 `evidence/`、本机数据盘和旧开发提交的引用保留作实验出处，仓库不含这些原件或本机开发历史。

[默认版构建和运行](#默认版构建和运行) · [可选的返航与地图显示补丁](#可选的返航与地图显示补丁) · [已知结果与限制](#已知结果与限制)

## 默认版构建和运行

在目标设备准备 Ubuntu 22.04 ARM64、Python 3.10、ROS 2 Humble、CycloneDDS、colcon、RViz、grid_map 和 rviz_2d_overlay 插件。已用的硬件环境为 Jetson Orin。感知依赖原始 CuPy 高程建图代码、HT 实现和权重、CUDA 12.6、CuPy 与 NVIDIA PyTorch。没有 CPU 感知替代。完整依赖和文件布局见[感知说明](src/scout_perception/README.md)、[十月实录](src/scout_perception/OCTOBER_INPUT.md)、[仿真说明](src/scout_sim/README.md)和[仿真构建文件](src/scout_sim/CMakeLists.txt)。

- `SCOUT_ASSETS` 选择原始资料根目录，`SCOUT_GPU_ENV` 选择项目 GPU 运行环境。构建仿真时还需要本机 Gazebo Classic ARM64 前缀、场景、网格、逐束扫描源码和 CUDA 工具链。仿真 CMake 参数为 `SCOUT_ARCHIVE`、`SCOUT_WORK` 和 `CUDA_ROOT`。换路径时还需对照启动参数 `sim_archive` 和 `sim_workspace`。环境变量、构建参数和仿真启动参数分别生效。
- [导航](src/scout_navigation/README.md)维护带方向的地形证据、稀疏有向路网和运动基元。[探索](src/scout_exploration/README.md)在同一任务地图上选取下一站。实验对照放在 `experiments/`，离线检查和绘图放在 [tools/inspect_scout](tools/inspect_scout/README.md)。部分工具需要原始实验档案与运行时版本。
- 五个 ROS 包保留原有 Proprietary 声明。上游高程建图代码的 [MIT 许可与版权声明](src/scout_perception/LICENSE.elevation_mapping_cupy)随源码保留。外部模型、场景和实录需另行取得。

从仓库根目录在未加载旧工作空间的终端执行。下列命令假定本机已采用源码中约定的依赖布局。只做回放且缺少仿真环境时，构建命令可加 `--packages-skip scout_sim`。

```bash
cd scout_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --parallel-workers 3
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1
```

每次任选一条。实录仅使用既有轨迹，仿真使用本机回环域 77。运行前确认没有远端发现服务或同域控制器。退出时在启动终端按 Ctrl+C，等所有子进程结束后再换场景。

```bash
ros2 launch scout_bringup replay.launch.py recording:=october
ros2 launch scout_bringup navigation.launch.py scene:=indoor goal:=3.2,0.0,0.0
ros2 launch scout_bringup exploration.launch.py scene:=tunnel policy:=pair
```

## 可选的返航与地图显示补丁

[view02.patch](optional/view02.patch)包含 15 个运行文件和 5 个测试文件的差异。它增加实录重选、定时返航、实姿和先验扫体显示，以及配套的探索代码。默认源码没有应用该补丁。启用后 `return_after_s` 默认仍为 0，中继默认关闭。补丁 SHA-256 为 `e101179a5fbeb1e22821369f97c897063f54defe577eb13415952754c7c99145`。

请在干净的独立检出中操作。软链接安装会直接读取源码。关闭已有进程，从仓库根目录执行以下命令，然后在新终端按上节重新构建。

```bash
git apply --check --directory=scout_ws scout_ws/optional/view02.patch
git apply --directory=scout_ws scout_ws/optional/view02.patch
```

构建并加载候选后，在工作空间内任选一条。返航计时从首张与里程匹配的地图开始。0.1 秒连续步进时，第 201 帧开始向首帧实测位置和朝向规划。可在 RViz 中查看紫色初姿、实测面积和仅靠先验支撑的计划格。

```bash
ros2 launch scout_bringup replay.launch.py recording:=october goal:=auto_reselect step:=true step_from:=20 max_frames:=43
ros2 launch scout_bringup exploration.launch.py scene:=indoor policy:=pair_path_ticks return_after_s:=20
ros2 launch scout_bringup exploration.launch.py scene:=tunnel policy:=rate_path_ticks return_after_s:=20
```

单步回放停在第 20 帧后，在另一个已加载相同工作空间的终端执行 `ROS_DOMAIN_ID=85 ros2 service call /scout/next_frame std_srvs/srv/Trigger '{}'`。每调用一次推进一帧。需使用相同的 RMW 和回环设置。

**回退**　结束本次进程。如果应用补丁后没有另外修改这些文件，从仓库根目录反向检查并撤销，再按默认版重新构建。若检查失败，先保留自己的改动。

```bash
git apply --reverse --check --directory=scout_ws scout_ws/optional/view02.patch
git apply --reverse --directory=scout_ws scout_ws/optional/view02.patch
```

## 已知结果与限制

以下结果来自同一套候选运行源码的独立安装。发布时核对了补丁和源文件，未在发布副本上重新运行闭环。

|场景|已观察到的结果|证据边界|
|---|---|---|
|十月实录|GPU 回放 43 帧，两次同帧换点，共 45 次规划。第 23 帧原停车区失去支撑后换点。|换点通过本机话题验证。未验证鼠标拖动，也未执行车辆控制。|
|Indoor 定高仿真|第 103 帧整车离开起点 3 米先验圈，第 201 帧开始返航。倒车 6.76 米，第 370 帧到达初姿，随后 3 次零动作均有实体回读。全程 373 个实姿，网格扫体 1,204 个区间未发现冲突。|仅此场通过 20 仿真秒触发返航的完整验收。实测面积与先验分开计数。|
|Tunnel 定高仿真|第 201 帧切换返航。第 275 帧仍有有效规划，第 276 次实体回读距起点 1.28 米，运行中断。启动日志显示六个节点正常退出。|观察器在清退时遇到 ROS 上下文失效，未生成完整退出与审计记录。最初的中断原因尚未查明，不能计为返航成功或规划失败。|

30 秒触发返航尚未验证。定高仿真没有轮胎动力学与真实碰撞响应，网格检查和采样接地不能证明实车安全。这些开发验证不能证明跨场景性能优势。
