# Scout ROS 2 PPT 演示素材清单

本目录用于开题答辩 PPT。素材来自本地已封存的 Scout ROS 2 / Gazebo 闭环记录与 RViz 结果图，未把原始 bag、权重、构建目录或安装目录复制进来。GIF/MP4 使用真实回放截图逐帧保持生成，未插值或伪造轨迹。

## 核心演示文件

| 文件 | 真实来源与场景 | 起止帧/时间 | 实驶距离或路径距离 | 输出规格 | 大小 |
|---|---|---|---:|---|---:|
| `narrow_sim_rviz.gif` | `scout_ws/evidence/replay/mission_display_recovery_02` 狭口/障碍恢复闭环，源帧 v776、v798、v805、v900、v1027、v1055、v1097 | v776→v1097，77.6→109.7 s | 轨迹累计 0.880→10.569 m，区间实驶约 9.689 m | 1100×826，12 fps，98 帧，8.16 s，循环 GIF | 428,136 B |
| `narrow_sim_rviz.mp4` | 与 GIF 相同的真实 RViz 源帧和场景 | v776→v1097，77.6→109.7 s | 同上 | H.264 / yuv420p，1100×826，12 fps，98 帧，8.167 s | 135,538 B |
| `narrow_sim_keyframe.png` | 同一狭口恢复闭环的 v900 RViz 关键帧，显示高程/HT 方向、稀疏路段、车辆与已验证路径 | v900，90.0 s | 轨迹累计 4.972 m，当前局部规划路径 1.480 m | 1100×826 RGB PNG | 210,011 B |

## existing/ 已有高清结果图

| 文件 | 真实来源与场景 | 起止帧/时间 | 实驶距离或路径距离 | 大小 |
|---|---|---|---:|---:|
| `existing/recovery_v776.png` | 狭口恢复 RViz，verified_prefix | v776 / 77.6 s | 轨迹累计 0.880 m | 205,842 B |
| `existing/recovery_v798.png` | 狭口恢复 RViz，观测绕行 | v798 / 79.8 s | 轨迹累计 1.760 m；局部 Path 3.212 m | 211,529 B |
| `existing/recovery_v805.png` | 狭口恢复 RViz，重新验证 | v805 / 80.5 s | 轨迹累计 1.909 m；局部 Path 3.063 m | 216,635 B |
| `existing/recovery_v900.png` | 狭口恢复 RViz，实测枢纽 | v900 / 90.0 s | 轨迹累计 4.972 m；局部 Path 1.480 m | 233,313 B |
| `existing/recovery_v1097.png` | 狭口恢复 RViz，末帧无 verified prefix | v1097 / 109.7 s | 轨迹累计 10.569 m；无新授权路径 | 213,617 B |
| `existing/tunnel_main_01.png` | Tunnel 主闭环全图，已扫未驶区与实际路径 | v1→v237，约 23.7 s 仿真记录 | 总路径 9.112935 m，其中倒行 8.992935 m、正向 0.120 m | 503,450 B |
| `existing/tunnel193_v131.png` | Tunnel193 v131，稀疏路网四段连续连接 | v131→v234 | 四段 0.960+0.960+0.960+1.357645 m，合计 4.237645 m | 449,023 B |
| `existing/slope_rviz_arrival.png` | Garage 斜坡闭环到达截图，同一真实 ROS/Gazebo 记录 | run v1→v91，0→9.1 s；截图无独立帧戳 | 3D 实驶 3.611092 m；目标 (0,3.6,π/2) | 874,643 B |
| `existing/slope_rviz_overhead.png` | Garage 斜坡闭环俯视截图，同一真实记录 | run v1→v91，0→9.1 s；截图无独立帧戳 | 同一记录 3.611092 m | 374,952 B |
| `existing/slope_rviz_slope.png` | Garage 斜坡闭环坡面截图，同一真实记录 | run v1→v91，0→9.1 s；截图无独立帧戳 | 同一记录 3.611092 m；坡度约 4.492° | 889,800 B |
| `existing/slope_v169.png` | 斜坡闭环 RViz 中段 | v169 / 16.9 s | 轨迹累计 6.720 m；局部 Path 3.280 m | 645,255 B |
| `existing/indoor391_hubs.png` | Indoor391 探索枢纽与稀疏/完整格比较 | v22、v85、v196、v314 关键页；冻结前缀至 v314 | 两段中间路点 1.357645 m + 0.920 m；原记录共 391 帧 | 519,789 B |
| `existing/frontier_compare.png` | Indoor391 frontier / pair_path_ticks 真实闭环对照 | v1→v390，0.1→39.0 s | 由实姿累计：frontier 约 13.711 m；pair_path_ticks 约 15.432 m | 487,597 B |

## 真实性与使用边界

- 核心 GIF/MP4 的每个画面都来自已封存的真实 Scout RViz 记录，时间顺序为 v776→v1097；为满足 PPT 播放时长，仅保持原始截图若干帧，没有生成新的车辆状态、点云或路径。
- `existing/` 图片是从 `scout_ws/evidence/` 复制的结果图，来源 JSON 和审计材料仍在本机工作空间，未复制进发布目录。
- Tunnel、斜坡和 Indoor391 图片保留原记录中的“已扫未驶”“先验/实测区分”“静态截图无独立帧戳”等限制。它们适合展示研究过程，不应被表述为硬件安全证明。
- 目录不含 `.db3`、`.mcap`、`.pth`、`.dat`、`build/` 或 `install/`。

## 校验

- 文件总数：17（含本清单与 SHA256SUMS）。
- 当前素材文件总大小：6,599,130 B；包含本清单和校验文件后将重新核对。
- `SHA256SUMS` 为本目录文件的逐文件校验清单。

生成日期：2026-12-25。
