# ESO 离线工具

本目录只保存公式参考实现、黄金向量生成、rosbag/ULog 分析和绘图工具。工具不得被 `pregme_control` 链接或在控制回调中调用。

`pregme_reference/eso.py` 实现论文式 (3) 通用变增益 ESO 与式 (7) 位置
ESO；`generate_golden_vectors.py` 生成带哈希清单的位置 M2 黄金向量。
`pregme_reference/attitude.py` 复用同一 ESO 内核实现式 (14) 姿态包装，并按
式 (13) 计算 FRD 已知角加速度；`generate_attitude_golden_vectors.py` 使用带
水印的合成惯量夹具生成独立姿态黄金向量。合成惯量只允许用于结构、符号和
量纲检查，不得据此声明实机力矩幅值或饱和裕量。

`pregme_reference/control.py` 实现式 (8)、(9)、(15)–(21) 的位置/姿态
误差、滑模向量和物理控制力/力矩；`generate_control_golden_vectors.py`
生成三组位置和三组姿态规范算例。参考控制律不含 PX4 归一化、控制分配、
饱和或变化率限制，期望角速度及其导数由调用方显式提供。

`generate_closed_loop_vectors.py` 将冻结的包络、预设轨迹、共享 ESO 与位置/
姿态控制律串成 16 s、100 Hz 的确定性合成闭环，并生成两份时序 CSV 和共同
哈希清单。`plot_reproduction.py` 从这些版本化数据生成四组固定样式的 PNG/SVG
曲线及图形清单。所有曲线带有
`SYNTHETIC M2 FIXTURE — NOT PAPER EXPERIMENT` 和 fixture 水印；这些产物不是
论文实验、SITL、HIL 或实机数据。

在论文版本、公式编号、单位、坐标系和离散方法完成冻结之前，不在此处推测或补写 PreGME 公式。

## 阶段 6 重跑入口

`run_x500_stage6.py BUILD ROOT STAGE` 顺序执行独占 PX4 实例的试验，
`STAGE` 为 `history`、`t12`、`diagnostic` 或 `t13`。每阶段必须使用尚不存在的
`ROOT/STAGE` 目录；任何子进程失败即停止，并保留命令、退出码、日志和录包。

- `history`：重放历史 T12 七场并逐项比较已归档指标；使用隔离系统 Python。
- `t12`：原有七场、七场地面恢复／诊断专项及四场悬停专项，共十八场。
- `diagnostic`：1303／1304 各四模式的八场定位，不计入正式矩阵。
- `t13`：1301–1305 各四模式的独立正式二十场，保持 0.5 s Offboard 超时。

先构建并运行数学／节点回归，再加载 ROS Humble、px4_msgs 和本工作区安装环境。
飞行与 ULog 提取需要 pymavlink／pyulog；离线回放使用
`PYTHONNOUSERSITE=1 /usr/bin/python3`，避免用户 NumPy 与系统 SciPy 冲突。
T13 的 `probe_process.run_pumped` 在等待参数 CLI 时持续处理 ROS 回调，
避免测试探针自身阻塞位置转发。完整步骤与结果见
[阶段 6 报告](../docs/stage6_g5_report.md)。

## 1302／3 力矩撤载专项

`analyze_torque_response.py` 分离冻结 15–90 ms 窗口中的电机反馈与外载响应，避免将闭环净响应小误解释为未撤载。实测采集用 `record_x500_t13.py --wrench-audit <libpregme_wrench_audit.so>`；插件通过 `cmake -S tools/gz_wrench_audit -B build/wrench_audit` 和 `cmake --build build/wrench_audit` 构建。

新增 `external_torque_physics_response` 是附加检查，不覆盖历史 `external_torque_response`。独立执行 `analyze_torque_response.py <flight-directory> --require-physics` 会在缺少实际受力证据或物理验证失败时返回非零。详见 [专项报告](../docs/torque_unload_1302_report.md) 和 [复算说明](../docs/evidence/torque_unload_20261128/README.md)。

## 外部归档管理

`artifacts.py list` 列出历史归档；`artifacts.py verify` 校验仓库外存储。回放前用 `artifacts.py restore --prefix docs/evidence/<目录>` 按需恢复，或显式使用 `--all`。恢复过程验证 SHA-256 并拒绝覆盖不同内容的文件，详见[归档存储与恢复](../docs/artifacts.md)。
