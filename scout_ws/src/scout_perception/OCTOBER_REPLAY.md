# 十月实录的隔离回放入口

已在本机域 86 完成独立 ROS 2 与 GPU 回放。[封存记录](/mnt/data/scout_research_20261219/oct86.dnbiagm2/sealed.json)和[主审计](/mnt/data/scout_research_20261219/oct86.dnbiagm2/summary.json)包含 358 帧、358 次同戳确认及 2,148 条原始 CDR。第 20 帧锁定目标，第 20 至 22 帧有获准路径，第 23 帧撤销并清空路径、全局路点和动作。全程 153 帧接入不安全，197 帧缺支撑，3 帧没有通过验证的枢纽，2 帧到达 Hybrid 搜索预算，3 帧通过验证。主安装和原始包保持不变。

[本机离线预检记录](../../evidence/perception/october_input/chain_preflight_02.json)通过。十月 358/358 个头姿态和点云载荷、旧版 85 项签名、九月 667 组共 4,002 条 CDR 和 667 组反序主审计通过，重复和异戳被拒，缺一条不能齐套。记录 SHA-256 为 `d9075981001ca8345b8a3b1dfb28399c252125ac4e2d950bf13af85869fc1982`。首次构建描述因默认日志目录只读中止，空输出 01 保留。第二次指定工作区日志目录。

## 冻结范围

[输入 74b12a3](OCTOBER_INPUT.md) 使用同包固定标定、四轮底点和 ENU 里程计。固定 358 个点云头时刻各配准一次姿态，无逐点去畸变，不按结果改选。补查 [metadata、参数、诊断和日志](../../evidence/perception/october_input/clock_metadata.json)，参数事件 0 条，8,987 条诊断、353 条诊断未知项、289 条日志中仅录制器订阅话题命中检索。未找到独立说明 UINT32 逐点时间参考的驱动配置。

固定使用本机 `evidence/perception/frozen_86_03e7c3b/install`。驱动和导航为 `03e7c3b`，主审计为 `b29fb54`，复核工具为 `0159d3f`。原 CuPy/CUDA 建图、HT 原权重、t119、flat、零仿真先验、baseline、full、自动选点成功后锁定。无控制器、仿真、手动换点或运动指令。原库只读。九月 667 组封存件只用于核对版本与回执格式。

## 复核与重跑

在工作区根目录执行下行可做单核离线预检。它构造启动描述但不执行任何启动动作。逐帧比对原始输入，核对九月六话题存档及主审计，检查缺失、重复、异戳和跨话题反序。

```bash
bash src/scout_perception/test/october_replay.sh preflight
```

确认本机域 86 和 GPU 空闲后，重跑入口是 `bash src/scout_perception/test/october_replay.sh run`。每次在 `/mnt/data/scout_research_20261219/oct86.*` 新建目录，保存输入清单、入口代码、进程参数、设备、六话题 CDR、主审计、生产者与消费者回执。要求本帧消费和两个记录端收齐再进入下一帧。任一缺口不能用旁路回填。完成后以 `sealed.json` 与 `summary.json` 交叉检查。本次 GPU 管线中位耗时 201.56 ms，HT 中位耗时 78.30 ms。相邻帧有关联，不能将 3/358 解释为独立导航任务的成功率。

[进程内记录](test/october_process.py)使用同机单调时钟。释放发生在读盘、头姿态插值、校验和节拍等待之后、XYZ 解码之前。分别记录到导航配对、原决策函数返回、感知端收到同戳状态的时长。CUDA 建图及 HT 由原管线事件单列。保存本帧归档等待，不据独立订阅到达顺序推算时延。不计采集、控制或执行，固定轨迹不能证明真实到达。
