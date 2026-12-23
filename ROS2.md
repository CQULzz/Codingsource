# Scout ROS 2 Humble

[中文交接手册与实测验收](HANDOFF.md)

从仓库根目录执行 `./scout`。脚本自动加载 Humble 和本工作空间，限定 ROS 本机通信，使用 CycloneDDS。每次只运行一个任务。无参数时只检查回放配置，不启动节点。原始 ROS 2 入口和分包接口均保留。

## 环境

目标为 Ubuntu 22.04 ARM64、Jetson Orin、Python 3.10、ROS 2 Humble、colcon、CycloneDDS、RViz、grid_map 和 rviz_2d_overlay。新终端不要预先加载其他 Scout 工作空间。构建回放版不要求 Gazebo。完整仿真版还要准备 Gazebo Classic SDK、CUDA 和场景。请先阅读[感知配置](scout_ws/src/scout_perception/README.md#在新目录部署)与[仿真配置](scout_ws/src/scout_sim/README.md)。配置文件中的本机路径可按说明覆盖。

项目包含五个协作包。scout_perception 从点云生成方向地图，scout_navigation 验证整车路径，scout_exploration 选择探索目标，scout_sim 提供仿真和控制，scout_bringup 统一启动与显示。外部 HT 和建图权重、GPU Python 环境、bag、场景、SDK 与本机 evidence 档案不随 Git 分发。回放不发布底盘控制，仿真仅控制虚拟实体。本分支未接实车驱动。

## 构建和启动

```bash
git -c core.autocrlf=false clone -b codex/scout-ros2-20261223 https://github.com/CQULzz/Codingsource.git
cd Codingsource
./scout build replay
./scout args
./scout check replay recording:=october
./scout replay recording:=october
```

准备好仿真依赖后运行下列命令。各任务分别启动，按 Ctrl+C 退出后再启动下一项。可追加 rviz:=false。Garage 需要额外的独立插件，使用 build garage 会先构建五包再编译该插件。

```bash
./scout build
./scout check navigation scene:=indoor goal:=3.2,0,0
./scout navigation scene:=indoor goal:=3.2,0,0
./scout exploration scene:=tunnel policy:=pair
./scout exploration scene:=indoor return_after_s:=30 return_profile:=detour
./scout build garage
./scout check garage grade:=turn
./scout garage grade:=turn
```

定时返航默认关闭。预检只解析相应参数、路径及输入元数据，不加载模型，也不代表仿真或返航成功。完整参数、数据准备、已知局限见[演示手册](scout_ws/tools/SCOUT_DEMO.md)和[研究记录](scout_ws/README.md)。

## 直接调用 ROS 2

```bash
source /opt/ros/humble/setup.bash
source scout_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch scout_bringup scout.launch.py mode:=replay check_only:=true recording:=october
```
