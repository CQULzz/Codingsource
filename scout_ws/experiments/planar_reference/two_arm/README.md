# Tunnel193 双臂研究入口

在 scout_ws 根目录做无副作用的 CPU 预检。无需加载工作空间。预检不触碰域锁，也不消耗首次名额。

```bash
nice -n 15 /usr/bin/python3 -B experiments/planar_reference/two_arm/pair.py inspect
```

[预注册](../../../evidence/garage/planar_reference_01/two_arm/REGISTERED.md)、[安装封存](../../../evidence/garage/planar_reference_01/two_arm/seal.json)和[交接说明](../../../evidence/garage/planar_reference_01/two_arm/HANDOFF.md)保存在本机。原工程、主安装和原 four77 四个选项均未修改。本目录有 COLCON_IGNORE。运行时只用新副本，禁止将新名字传给旧 v32 启动器。

## 获独占窗口后

以下四步各自执行，不能串成批处理。每次 start 需独立宿主前台 PTY，PID、PGID、SID 和终端前台组一致，文件描述符 0、1、2 同一终端。用宿主新会话直接执行，禁止后台化、管道、重定向、旧 overlay 和跨机器发现。只把新 session 内的子 launch 标准输入接到 /dev/null。保持前台直至监督进程自行退出。先检查调度窗口和其他 GPU 作业，程序只检查已知模拟进程、锁和域发布者。每项 close 均在原监督进程退出后从 scout_ws 另一个宿主终端执行。运行异常时保留现有输出和名额，暂停下臂。

第一步只启动原始二维路线。

```bash
exec /usr/bin/python3 -B experiments/planar_reference/two_arm/pair.py start planar_mean
```

第二步验收第一臂。即使未达也要按原样复核。

```bash
nice -n 15 /usr/bin/python3 -B experiments/planar_reference/two_arm/pair.py close planar_mean
```

第三步须在第一臂 after 凭据已通过且仍获独占窗口时，用新 PTY 启动视线简化臂。

```bash
exec /usr/bin/python3 -B experiments/planar_reference/two_arm/pair.py start planar_mean_ps16
```

第四步独立核第二臂。

```bash
nice -n 15 /usr/bin/python3 -B experiments/planar_reference/two_arm/pair.py close planar_mean_ps16
```

## 代码及复验

- [deploy.py](deploy.py) 核源和研究 ZIP，按逐文件白名单搬迁安装。[measurement.py](measurement.py) 只统计时钟、动作准入和 DP 分支，保留原十个算法文件。
- [admission.py](admission.py) 绑定输入、证据路径、两臂顺序、源码、关停夹具与程序散列。[pair.py](pair.py) 为唯一切换入口。[arm.bash](arm.bash)、[bound.py](bound.py) 和 [preflight.py](preflight.py) 供已登记的前台进程接续，不能独立调用。只有获准的实际 start 才解析 LaunchContext、加入域、运行仿真和取锁。
- [cpu_check.py](cpu_check.py) 从独立安装导入，复用原 CPU 同输入比较器，逐拍止于首控分歧。[costs.py](costs.py) 按同一口径处理离线和在线回执。[qualify.py](qualify.py) 为预封存的旧档及入口资格检查，保留表内所有未核事项。
- 已安装并登记，不再调用 install、seal 或写入已有报告。可选的纯 CPU 重算命令为 `nice -n 15 /usr/bin/python3 -B experiments/planar_reference/two_arm/cpu_check.py --out cpu_recheck01`。需要新的未占用 cpu_ 名称，不触及原封版。原 109 次决定属于两个共享输入的前缀，无法代替闭环。
