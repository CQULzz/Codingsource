# 横坡保持的独立复核

在 [直行和转向参照](README.md)上只新增 3 个脚本。没有接入主安装。 [12 组恒零结果](../../../evidence/garage/ode_hold_02/HANDOFF.md)显示固定轮速并不能确保横坡保持。原车模、网格、连续积分核、观测范围和未标定限制不变。

从 scout_ws 执行以下命令。只读原始记录，输出到自动创建的临时目录，不初始化 ROS、不重新求解 ODE。核验需要本机原始 GridMap CDR 和已冻结源码、库及输入。

```bash
set -eu
G="$PWD/experiments/garage/ode_reference"
E="$PWD/evidence/garage/ode_hold_02"
D="$(mktemp -d)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
nice -n 15 python3 -B "$G/hold_review.py" "$E" "$D/report.json"
cmp "$D/report.json" "$E/report.json"
nice -n 15 python3 -B "$G/hold_edge.py" "$E" "$D/edge.json"
cmp "$D/edge.json" "$E/edge.json"
```

`hold_study.py` 只做恒零轮速试验。它从 `ode_turn_02/protocol.json` 读入初始位姿、物理参数和摘要。该预案中的 4 个运动改动从未执行，生成静置组无需改动控制器。试验在独立原始目录中先 `prepare`、再 `run`，例如在上述新目录中使用 `nice -n 15 python3 -B "$G/hold_study.py" "$D/new" prepare` 和 `nice -n 15 python3 -B "$G/hold_study.py" "$D/new" run`。脚本拒绝覆盖已有归档。每一封存组只运行了一次，复核请用前面的只读命令。原审计器仅接受原协议摘要。
