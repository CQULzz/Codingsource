# 域 77 采集与仿真源码恢复

本目录收录了 [43 件源码与接口说明](sources.sha256)，并复用 [14 件历史源码](shared.sha256)。不含观测、模型权重、网格、试验结果或编译产物。所有冻结和运行均需具备本地资产及独立时段。本工具只恢复源码，不能单凭仓库恢复原始数据或原独立安装。

## 离线恢复

在工作空间根目录运行。首行只检查随仓库交付的源文件。第二行还核对已有工作区。第三行只补齐缺少的脚本，若既有文件内容冲突则停止，不覆盖文件，不处理符号链接。无需启动 ROS。

```bash
python3 -B tools/sim77_recovery/recover.py --sources-only
python3 -B tools/sim77_recovery/recover.py
python3 -B tools/sim77_recovery/recover.py --install
```

恢复后源码保持原相对路径 `evidence/sim/`。调用脚本时使用恢复后的路径。历史目录 [door_recovery](../door_recovery/README.md) 提供共享文件。恢复器直接核对并按需补齐其中的 14 件依赖。恢复更早的其他狭口试验可另用旧工具。

## 1201 帧和 391 帧试验

[采集契约](sim/tunnel_120_capture/INTERFACE.md)与同目录的其余 16 件文件逐字节匹配冻结目录 `evidence/exploration/tunnel120_study/build_frozen/instrumentation`。请原样保留 INTERFACE.md。源清单包括整个采集目录中的 Python、Bash 和 Markdown 文件。请勿在原目录新增说明或额外源码后沿用旧签名。stage.py 和 stage_planner.py 只在独立快照插入计数锁存和消费记录，不向主工程写入实验代码。

本机的 5 包安装散列前缀 d98dc7e2，桥清单前缀 0b89bbbc。恢复源码后可用下面的两条命令核对既有独立安装。依赖探索组提供的 `evidence/exploration/tunnel120/reference_inputs.json`、`tunnel120_study` 冻结档与解包安装、`evidence/tare/.domain81.lock`、项目内八件 TARE 适配器及原版只读资产。

```bash
bash evidence/sim/registered_77/offline.bash source
bash evidence/sim/registered_77/offline.bash installed
```

重新封装时使用主工作区的 `src/scout_exploration/test/registered_install.py` 与 `tunnel_study.py`。原清单 `evidence/sim/tunnel_120_capture/tare_indoor_rev2.json` 是环境签名，另存本机。可在有完整原件的本地用 `python3 -B evidence/sim/tunnel_120_capture/tare_control.py inspect "$PWD"` 重新核对。请同时核对 Git 基准 a18a827 与 8429d33、探索组的 study_record.py 及对应测试和评分脚本。

运行时只调用已核验的 `build_frozen/instrumentation`。实际场次需可用的 NVMe 专用根 `/mnt/data/scout_research_20261219/sim77`，单场至少 12 GiB 余量，文件锁父目录 `/tmp/scout77dev/study39` 和本机独占 GPU。启动前见本机[执行交接](../../evidence/sim/registered_77/README.md)。Indoor 先用 tare_control.py，再用 indoor391.py，二者的 workspace 都是原 scout_ws，--study 为 study 的绝对路径，--manifest 为同处 tare_indoor.json。每组 391 次观测，只执行 390 个控制间隔。TARE 原生进程留在域 81，启动与清退须另查原生退出码、是否已回收、末回执和封存状态。Tunnel 使用 supervisor.py，rate、approx、pair、frontier 依次各 1201 次观测。未新获时段不启动，也不因异常重开。

## 历史两项

- 狭口使用 door_sensor_f1d110d。依赖 `build/clean_f1d110d` 独立安装和源归档、既有 probe01、预检 JSON、网格和原始运行记录。核对既有证据时使用 [sensor01 说明](../../evidence/sim/indoor_door_sensor01/README.md)。verify_probe_tail.py 只读指定 NVMe 历史原档。postcheck.bash 会向目标目录写报告，勿对原件重复执行。
- 最近前沿与双段对照使用 frontier_77。其独立安装散列前缀 77f6b116，依赖原有 `evidence/exploration/frontier_study`，其中 `build_frozen/sim77.lock` 要在原位置。历史 trial.py 读取 `door_sensor/archive.py`，请与 `door_sensor_f1d110d/archive.py` 分开保留。audit_motion.py 和 topic_audit.py 只读 frontier01 小件和 NVMe 大档。见[逐话题缺帧与复算](../../evidence/sim/frontier01/README.md)。389 份导航原文对象都与控制签收相同，前沿独立 HT 摘要缺 v321。
