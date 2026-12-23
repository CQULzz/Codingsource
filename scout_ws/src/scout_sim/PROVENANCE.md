# Scout 仿真插件源码来源

本包复用既有 Scout 研究工程的 `coverage_lab`。原档案内的相对目录为 `Documents/Codex/2026-12-13/a-b-top1-top6-3/outputs/coverage_lab/`。下表的四件文件保留原目录关系、原文和全部原有注释。原工程的 `README.md` 将其列为独立实验工程，并将外部 nav_goal 与 CMU 场景分列。原 `night/build_native.sh` 记录了 world、Bridge 与 ROS 端的编译及链接。未引入该脚本、旧动态库或整套实验目录。

|原工程相对文件|随包路径|原件和副本 SHA-256|
|---|---|---|
|`night/world.cpp`|`src/night/world.cpp`|`258321c68b4182f9b4e7d9019943669147033cf2b34a86496891091fcef49ca0`|
|`night/bridge.hpp`|`src/night/bridge.hpp`|`7504d30f199116885f9d45ae685448e14f212bedd9e119688a5fb8047da27715`|
|`night/bvh.cu`|`src/night/bvh.cu`|`804178c7a8f44f2911736919ffa062733d419fef6c828a302547a0dbb2c16d43`|
|`spatial/raycast.cpp`|`src/spatial/raycast.cpp`|`ffde910cb4a031da93ae1e71a514eb881a41a0183634926adef23f27d084a33a`|

- `world.cpp` 是项目的 Gazebo Classic 世界插件，依赖同目录 `bridge.hpp`、标准库、Gazebo 与 SDFormat。它将实际加载的碰撞网格交给 `scout_gpu_*` 接口，并按每束发射时刻的位姿计算光心。
- `bridge.hpp` 是仅依赖 C++ 标准库的内部命令、回读与点布局定义。包内已有 `src/ros_port.cpp` 也包含此头。它从原 `night/ros_port.cpp` 改写，使用每次启动的独立命名空间。原文件 SHA-256 为 `29423dc2a7978ecdb6eb352cd08dd58da665b80f9a35c45c264aac6429e85295`，未再引入原版。
- `bvh.cu` 使用标准库和 CUDA 头，直接包含 `../spatial/raycast.cpp`。该项目文件实现三角形索引与首交查询，仅依赖标准库。在本插件中由 nvcc 编入一次，不单独链接。CMake 显式跟踪两件文件的更新。
- 保留项目原有权利和包内 `package.xml` 的许可声明。上述四件原文件没有另列署名或独立许可证。本次未添加统一开源授权。依赖的 Gazebo、SDFormat、ROS 2、CUDA、Eigen、CMU AEDE 场景及车辆模型等各自保留原许可。未打包这些依赖的源码、SDK、二进制、场景、光束表、模型、权重或原始数据。

源码复核可在本包目录执行以下命令，与上表逐一对照。

~~~bash
sha256sum src/night/world.cpp src/night/bridge.hpp src/night/bvh.cu src/spatial/raycast.cpp
~~~
