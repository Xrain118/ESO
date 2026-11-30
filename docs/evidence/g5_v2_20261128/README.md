# G5 v2 完整矩阵证据

合同：[v2.0.0](../../../tools/contracts/t13_torque_response_v2.json)；说明：[验收版本迁移](../../g5_torque_response_v2.md)。

此目录用于独立完整的 1301–1305 × 模式 0–3 矩阵。五个种子归档各含四场实际受力、DDS、原始 ULog、真值、模型、参数、合同及运行清单，不使用旧场替换。`review.json` 保存 v1／v2 逐项对照、44 个力矩事件和安全复核。最终结论只以独立归档复算后生成的 `g5_review.json` 为准。

`source.tar.gz` 保存录制前冻结的分析器和控制源码；`runtime-binaries.tar.gz` 保存实体节点、固件和审计插件 ELF。`freeze.json` 保存内容哈希、固定顺序、前置回归、与阶段 6 的控制源码比较及 T12 继承依据。`validation/` 保留 Python、ROS/C++、历史二十场和根因专项的回归日志。`artifact_index.json` 保存本目录产物大小及 SHA-256。

在已构建本工作区消息类型的环境独立复算：

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 python3 docs/evidence/g5_v2_20261128/replay.py
```

复算会验证实体 ELF、源码和前置日志的哈希，使用归档中的分析器执行完整 20 场，要求每项指标与发布结果完全一致。无需运行 PX4／Gazebo。缺少证据或任一门槛失败将返回非零并保持 G5 未关闭。
