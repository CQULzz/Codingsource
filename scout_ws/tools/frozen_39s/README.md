# Indoor 双策略固定版本复验

这里保存 39 秒试验使用的启动器与复核源码。五个文件与[本机封存目录](../../evidence/sim/pair_rate_39s/README.md)中的同名脚本逐字节一致。输入还需本机保留的源码快照、清单、原场景、GPU 和权重。仅有 Git 检出时不能还原当时所有未提交的改动。当前开发版本可用统一启动入口另做新试验，结果应单独标记。

## 复核已有两条轨迹

从工作空间根目录执行。以下步骤使用新的临时目录，只链接已完成的两条原始记录。无需 ROS 进程、GPU 或仿真。每个脚本在临时目录生成同名 JSON。

```bash
archive="$PWD/evidence/sim/pair_rate_39s"
trial="$(mktemp -d /tmp/scout_audit39.XXXXXXXX)"
study="$trial/pair_rate_39s"
mkdir "$study"
cp tools/frozen_39s/*.py tools/frozen_39s/run.bash "$study/"
cp "$archive"/{sources.sha256,src.tar.gz,base_head.txt} "$study/"
ln -s "$PWD/evidence/sim/indoor_explorelongrvizrate39" "$trial/"
ln -s "$PWD/evidence/sim/indoor_explorelongrvizpair39" "$trial/"
python3 -B "$study/compare.py"
python3 -B "$study/execution_time.py"
python3 -B "$study/tick_contract.py"
python3 -B src/scout_exploration/test/compare_closed_loop.py "$trial" > "$trial/independent.json"
```

## 重跑 Gazebo 和 GPU

另开新终端，工作目录仍为 `scout_ws`。保持本机域 77 无其他仿真，使用同一构建依次启动 rate 和 pair，启用 RViz。脚本检测实体时间到 39 秒后请求正常退出。请保留新目录中的失败记录和所有时间戳。一次试验的最后实体回读可能早于同戳导航回执，面积只取共同完整前缀。控制限于本机 Gazebo。定高车模和检查方法见[仿真说明](../../src/scout_sim/README.md)。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
export CCACHE_DISABLE=1 CXX=/usr/bin/g++ CC=/usr/bin/gcc CMAKE_BUILD_PARALLEL_LEVEL=2
export SCOUT_FROZEN_PREFIX="$(mktemp -d /tmp/scout_build39.XXXXXXXX)"
trial="$(mktemp -d "$PWD/evidence/sim/repeat39.XXXXXXXX")"
study="$trial/pair_rate_39s"
mkdir "$study"
cp tools/frozen_39s/*.py tools/frozen_39s/run.bash "$study/"
cp evidence/sim/pair_rate_39s/{sources.sha256,src.tar.gz,base_head.txt} "$study/"
tar -xzf "$study/src.tar.gz" -C "$SCOUT_FROZEN_PREFIX"
(cd "$SCOUT_FROZEN_PREFIX" && sha256sum --check --quiet "$study/sources.sha256" && colcon build --base-paths src --parallel-workers 2)
bash "$study/run.bash" rate && bash "$study/run.bash" pair
python3 -B "$study/compare.py"
python3 -B "$study/execution_time.py"
python3 -B "$study/tick_contract.py"
```

这组数据只做一次单场景配对。完整回执可核对观测、实体运动、动作计时和扫体。相同的点云哈希及 HT 摘要仍不足以证明每个 GPU 张量都逐位一致。不得将同一条轨迹的逐帧记录当作多次独立试验。
