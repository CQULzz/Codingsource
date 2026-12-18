# Scout · 公开工程源码选集

这里收录与上游公开 Git 提交逐文件核对一致的 ROS 2、感知、仿真和导航代码。各目录按原工作区相对路径组织。文件经过筛选，完整工程、构建说明及依赖可从下表的对应上游版本获得。

| 源码目录 | 上游版本 | 收录文件 |
| --- | --- | ---: |
| [cmu_sim_20261110](source/home/lzz/cmu_sim_20261110/) | [HongbiaoZ/autonomous_exploration_development_environment @ 158e67b31](https://github.com/HongbiaoZ/autonomous_exploration_development_environment/tree/158e67b31b644ed1e8b06eb1d7f70e183cc62591) | 78 |
| [ele_scout_kit_github_20260827](source/home/lzz/ele_scout_kit_github_20260827/) | [CQULzz/eletranskit_scout @ cf0b73d7d](https://github.com/CQULzz/eletranskit_scout/tree/cf0b73d7d01b4b6a2718c7ff3124f4b7a3368c36) | 578 |
| [HT_Explo_cmu_20261110](source/home/lzz/HT_Explo_cmu_20261110/) | [CQULzz/HT_Explo @ d613cf200](https://github.com/CQULzz/HT_Explo/tree/d613cf2000202cbeb2c130f6bab26b0ea86e6517) | 704 |
| [HT_Explo_review](source/home/lzz/HT_Explo_review/) | [CQULzz/HT_Explo @ b97d0fad5](https://github.com/CQULzz/HT_Explo/tree/b97d0fad5d15c0c7c37cec0499312f74afe6dd1d) | 107 |
| [tare_native_20261110](source/home/lzz/tare_native_20261110/) | [caochao39/tare_planner @ b6760adb4](https://github.com/caochao39/tare_planner/tree/b6760adb4280b379567c76f4e684ce628e28ef71) | 51 |

## 使用说明

选择需要的工作区单独构建。TARE 原版与 HT 改版有同名包。CMU 仿真需要另备场景模型。部分源码需要上游未随本选集收录的驱动和配置。

只纳入上游存在且内容相同的文件。未收录两项标注专有的 HT、ZT 推理 ROS 包、模型权重、传感器录制、设备配置改动、内部研究代码或本地构建结果。各组件沿用原有版权与许可。
