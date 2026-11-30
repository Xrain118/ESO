# 1302／3 力矩撤载诊断证据

[完整结论](../../torque_unload_1302_report.md) · [结果](metrics.json) · [分解图](torque_decomposition.png)

`flights.tar.gz` 包含四场专项的实际受力 CSV、DDS、原始 ULog、真值、模型、参数、运行清单与回放结果；`source.tar.gz` 包含本次工具源码、测试及记录插件 ELF；`runtime-binaries.tar.gz` 保存本次实际使用的节点与固件实体 ELF。固件与阶段 6 相同；节点为同源重编译（[66 个文件对比](source_comparison.json)）。阶段 6 的节点归档条目实际为构建目录符号链接，不能声称保存了历史节点 ELF。原始失败包仍为 [阶段 6／1302](../stage6/t13-1302.tar.gz)。`artifact_index.json` 保存本目录产物 SHA-256。

历史诊断结果明确标记为电机模型估计，四场新结果为实测物理证据。新场没有替换历史矩阵。

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
source install/setup.bash
OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1 python3 docs/evidence/torque_unload_20261128/replay.py
```

需要 Python 支持 `tarfile` 的 `filter='data'`（本次系统 Python 3.10 已含安全更新），以及当前 ROS 工作区消息类型。归档独立复算无需正在运行的 PX4／Gazebo。

新增采集入口：

```bash
cmake -S tools/gz_wrench_audit -B build/wrench_audit
cmake --build build/wrench_audit
python3 tools/record_x500_t13.py "$PX4_BUILD" log/new-torque-audit \
  --seeds 1302 --modes 3 \
  --wrench-audit build/wrench_audit/libpregme_wrench_audit.so
# 使用 package_x500_t13.extract 从该场原始 ULog 提取 truth.npz 后：
PYTHONNOUSERSITE=1 python3 tools/analyze_torque_response.py log/new-torque-audit/1302/3 --require-physics
```

若复现本次诊断二进制，解包本目录 `runtime-binaries.tar.gz` 到独立目录，录制时添加 `--runtime-binaries <目录>`；该选项只覆盖两个 ELF，不代表当前 PX4 启动配置或环境也被归档替换。必须核对模型／参数哈希，运行清单将明确记录来源。符号链接会被拒绝。

无实测 CSV 时，分析工具只能从 ULog 电机命令进行估计（需要可用的 `pyulog`），`--require-physics` 必定拒绝以这种估计通过物理验证。
