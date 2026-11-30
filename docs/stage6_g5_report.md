# 阶段 6：T12／T13 重跑与 G5 评审

> 归档存储更新（2026-11-30）：录包已迁到仓库外。执行本报告的解包或复算命令前，请按[归档索引与恢复方法](artifacts.md)恢复所需文件；历史指标与结论保持不变。

> 本文及其 19/20、G5 未通过结论是历史记录。后续已按版本化 v2 合同完成全新完整矩阵并关闭 G5，见 [G5 v2 报告](g5_v2_report.md)；本阶段原指标与失败包不改写。

日期：2026-11-27 至 2026-11-28（Asia/Shanghai）。本轮基于 `16e150b` 加阶段 5 工作区改动，使用包含阶段 3 x500 恢复补丁的 PX4 固件。完整源码快照、工作区差异、固件差异及二进制均独立归档，不以 Git HEAD 代替实际运行版本。

**阶段 6 已完成 T12 18/18、定位八场 8/8 和独立正式 T13 二十场重跑；正式 T13 19/20 通过全部检查，G5 未通过，保持未关闭。**

## 冻结范围与判据

- 控制实现、增益、保护阈值、T13 五个种子及四模式配对合同保持阶段 5 状态。正式 `COM_OF_LOSS_T=0.5 s`，不用短超时诊断替代正式工况。
- T12 原有七种工况重飞；另测力矩单边断流、停发后持续故障、降落请求丢失／拒绝／迟到、20 Hz 诊断下的两路单边断流，以及零航向／偏航悬停接管、拒绝和所有权确认超时，共 18 场。
- T13 先独立录制 1303、1304 各四模式，再在新目录独立录制 1301–1305 各四模式。定位八场不计入正式二十场。
- 历史 T12 只按历史合同核对；新 T12 还强制原始 ULog 哈希、真值覆盖、故障到上锁倾角 ≤90°，落地高度差 <0.08 m、速度 <0.2 m/s、倾角 <0.2 rad，以及原生所有权和同拍电机确认。
- T13 保留原自动回放所有检查，另逐场核验完整真值覆盖、归一化四元数下的落地结果、原生分配、电机和 ULog 哈希；模式 3 加查逐拍 ESO 因果配对、重复积分、限幅诊断和锁存后的零输出。四模式的节点、源码、固件、模型、参数及初始状态均须一致。

## 前置回归

| 检查 | 结果 | 退出码 |
|---|---|---:|
| 干净 CMake 重建（4 个 ROS 包） | 通过 | 0 |
| `python3 -m pytest -q test/pregme` | 135 通过 | 0 |
| T13 探针修正后 Python 全套 | 138 通过 | 0 |
| 位置时序故障分类修正后 Python 全套 | 139 通过 | 0 |
| `colcon test`／`colcon test-result --verbose` | 77 项，0 错误／失败／跳过 | 0 |
| 历史 T12 七场 | 7/7，全部指标与原归档逐项相同 | 0 |
| 分类修正后历史 T13 二十场 | 20/20 的各项判定不变，保留原三场失败 | 0 |
| 阶段 3 固件补丁反向检查、构建检查 | 通过 | 0 |

本阶段未增加控制算法单测或修改黄金向量。另新增 `test_parameter_write_keeps_probe_callbacks_running`、`test_parameter_failure_is_not_accepted`、`test_parameter_timeout_stops_the_owned_child` 三项探针回归。既有无输出回归、模式 1 只读候选、模式 3 诊断时间戳和参数哈希测试全部保留。日志见 [colcon](evidence/stage6/validation/colcon-result.log)与[修正后 Python 回归](evidence/stage6/validation/pytest_after_probe_fix.log)。

## T12 重跑结果

**18/18 通过**：原有七种工况、七场地面恢复／诊断专项和四场悬停接管专项。所有新场均通过完整真值覆盖、全窗正立与落地检查。

| 工况 | 历史停发（ms） | 本轮停发（ms） | 锁存至原生分配（ms） | 故障窗峰值倾角（°） |
|---|---:|---:|---:|---:|
| drop_position | 792 | 52 | 28 | 0.293 |
| reset_position | 8 | 8 | 24 | 0.198 |
| saturation | 260 | 260 | 20 | 0.670 |
| envelope | 8 | 8 | 24 | 0.206 |
| drop_thrust | 360 | 72 | 20 | 0.287 |
| actuator_limit | 328 | 328 | 24 | 0.937 |
| limited | 800 | 500 | 24 | 0.303 |
| drop_torque | — | 60 | 28 | 0.167 |
| held_thrust_authority | — | 336 | 16 | 23.777 |
| handover_drop | — | 48 | 608 | 1.485 |
| handover_reject | — | 48 | 608 | 0.903 |
| handover_late | — | 52 | 604 | 0.316 |
| drop_thrust20 | — | 60 | 28 | 0.254 |
| drop_torque20 | — | 60 | 24 | 0.825 |

`limited` 的旧场因位置断流停止；新场按阶段 2 已冻结的持续裁剪合同在 500 ms 停发，两列不代表相同故障起点。新位置断流由阶段 4 的 60 ms ESO 输入配对窗先于旧位置超时门触发。降落请求异常三场依赖 PX4 既有 Offboard 超时回退。

地面十四场共记录 25,484 对研究命令、25,095 个有 DDS 观测的有效研究分配周期；全部观测周期同拍匹配。逐拍因果配对的未来样本、超窗仍有效和重复积分三项均为零。控制公式归一化最大重建误差 2.98e-08，保持原 2×10⁻⁶ 门限。

| 悬停专项 | 输出对数 | 首拍交接间隔（ms） | 最大真值跟踪误差（m） | 结果 |
|---|---:|---:|---:|---|
| hover_hover | 800 | 16 | 0.10222 | 通过 |
| hover_yaw | 800 | 16 | 0.06972 | 通过 |
| hover_reject | 0 | — | — | 通过 |
| hover_timeout | 0 | — | — | 通过 |

两场正向悬停各 800 拍 V2 诊断独立重建通过；首拍指令和电机变化分别满足冻结的变化率界及混控上界。拒绝场四项注入均无研究输出；确认超时场仅曾发送准备心跳，无研究推力／力矩。

[逐场指标与文件哈希](evidence/stage6/t12_metrics.json) · [十八场完整归档](artifacts.md#artifact-83c46e24cea4e817) · [归档独立复算日志](evidence/stage6/validation/t12_archive_replay.log)

## 正式 T13 二十场与 G5 结论

**阶段 6 已完成 T12 18/18、定位八场 8/8 和独立正式 T13 二十场重跑；正式 T13 19/20 通过全部检查，G5 未通过，保持未关闭。**

完整自动回放退出码 `1`，附加复核退出码 `1`。故障至上锁正立 20/20，正立落地 20/20；独立解包后重算二十场的全部指标与发布值完全一致。

| 种子 | 模式 | RMS（m） | 故障峰值倾角（°） | 停发（ms） | 原判据结果 |
|---|---:|---:|---:|---:|---|
| 1301 | 0 | 0.0494 | 0.488 | — | 通过 |
| 1301 | 1 | 0.0497 | 0.280 | — | 通过 |
| 1301 | 2 | 0.0567 | 0.220 | 12 | 通过 |
| 1301 | 3 | 0.0369 | 0.337 | 8 | 通过 |
| 1302 | 0 | 0.0535 | 0.336 | — | 通过 |
| 1302 | 1 | 0.0482 | 0.310 | — | 通过 |
| 1302 | 2 | 0.0573 | 0.262 | 116 | 通过 |
| 1302 | 3 | 0.0365 | 0.302 | 44 | external_torque_response |
| 1303 | 0 | 0.0517 | 13.167 | — | 通过 |
| 1303 | 1 | 0.0573 | 15.777 | — | 通过 |
| 1303 | 2 | 0.0529 | 13.096 | 380 | 通过 |
| 1303 | 3 | 0.0267 | 27.627 | 324 | 通过 |
| 1304 | 0 | 0.0476 | 10.132 | — | 通过 |
| 1304 | 1 | 0.0603 | 13.275 | — | 通过 |
| 1304 | 2 | 0.0599 | 6.100 | 364 | 通过 |
| 1304 | 3 | 0.0359 | 8.212 | 352 | 通过 |
| 1305 | 0 | 0.0464 | 2.609 | — | 通过 |
| 1305 | 1 | 0.0472 | 10.553 | — | 通过 |
| 1305 | 2 | 0.0529 | 8.310 | 460 | 通过 |
| 1305 | 3 | 0.0328 | 2.473 | 492 | 通过 |

[正式四模式统计与曲线](evidence/stage6/t13_report/m8_t13_report.md) · [逐项指标](evidence/stage6/t13_report/evidence/t13/metrics.json) · [机器可读 G5 评审](evidence/stage6/g5_review.json) · [最终源码快照与版本](evidence/stage6/formal_provenance/manifest.json)

正式录包按种子独立归档：[1301](artifacts.md#artifact-1030beb04e744d80) · [1302](artifacts.md#artifact-b4e8d87ba9fa6492) · [1303](artifacts.md#artifact-b9a299429bf51ea6) · [1304](artifacts.md#artifact-8e92637fb9b82a78) · [1305](artifacts.md#artifact-570275ed2d9bc823)。每份包含 DDS、原始 ULog、参数、模型、固件日志与源码／二进制哈希。

### 未关闭项

- 1302／3：external_torque_response；力矩边沿投影比 [0.8472427247610953, 0.013773487699492352]。

未放宽或删除这些断言，未从其它试验抽取单场拼接通过矩阵。G5 保持未通过，M9／HIL 入口不开放。

力矩响应校验使用边沿前后 15–90 ms 的真值角速度斜率投影，窗口包含闭环反馈。现有证据能证明该既定指标未通过，尚不能仅据此区分“载荷撤除时序异常”和“闭环瞬态抵消”。下一步应记录 Gazebo 实际加／撤载生效时刻及独立实际力矩，定位这两种来源；保留当前原判据，修复后重新执行完整矩阵，再评审 G5。

补充的[窗口敏感性诊断](evidence/stage6/torque_edge_diagnosis.json)显示，4–60 ms 与 8–80 ms 窗口的撤载响应比分别为 0.48674 和 0.30236；更短窗口每侧仅有 1 或 2 个真值样本，不足以拟合。该结果仅用于定位，不能替代冻结的 15–90 ms 验收窗口，也不能据此改判通过。见[撤载边沿曲线](evidence/stage6/torque_edge_diagnosis.png)。

2026-11-28 后续专项已完成[力矩撤载根因排查](torque_unload_1302_report.md)：原包的电机动态重建支持闭环抵消，四场独立实测确认完整撤载，扣除实际电机贡献后响应比为 0.958–1.091。新增物理检查保留原净响应判据，历史矩阵与 G5 结论不变。另发现本目录 `runtime-binaries.tar.gz` 的节点条目实际是构建目录符号链接，不是独立的历史节点 ELF；后续报告明确区分同源重编译节点与原固件，并归档了实际使用的实体二进制。

附加复核已完成全部 20 场，各项新增检查通过；复核程序保留原回放失败，故退出码仍为 1。归档解包复算的 20 场完整指标逐项相同，其退出码 0 仅表示复现一致，飞行验收仍为 19/20。所有阶段 6 证据的大小与 SHA-256 见[证据索引](evidence/stage6/artifact_index.json)。

### 复算与回滚

```bash
PYTHONNOUSERSITE=1 python3 docs/evidence/stage6/replay_t12_archive.py
PYTHONNOUSERSITE=1 python3 docs/evidence/stage6/replay_historical_t13.py
PYTHONNOUSERSITE=1 python3 docs/evidence/stage6/replay_formal_archive.py
```

以上命令先加载 ROS、px4_msgs 和工作区安装环境，归档复算无需外部 PX4 检出。回滚阶段 6 工具修正可恢复 `evidence/stage6/source.tar.gz` 中的 T13 探针／分析器；控制源码和二进制从未因阶段 6 修改。回滚重飞须另设目录，不能覆盖本轮证据。

## 运行版本

- 节点 ELF SHA-256：`2bfbcced23a441bd20a0af2fe5daa4a573d96e7c24499169adea2b6bce83df77`。
- PX4 ELF SHA-256：`55a38970fdeea09602d94c360278b0b0b09a04cdfb1e0d3c75056a60ae4e79db`；使用阶段 3 恢复修复固件，区别于历史 T12／T13 的 `de9b36e7…`。本阶段未再修改固件功能。
- T12 十八场源码文件哈希表、节点与固件哈希完全一致；T13 每场另外记录相同维度的运行清单。
- [源码快照](artifacts.md#artifact-bcffbf31e493bc37)、[源码差异](evidence/stage6/source.patch)、[固件差异](evidence/stage6/firmware.patch)、[二进制](artifacts.md#artifact-ecd1e496ee4181b1)、[T12 模型清单](evidence/stage6/t12_model_manifest.json)及[模型快照](artifacts.md#artifact-ebc91760c30a1547)已保存。

## 执行环境修正

首场已完成飞行，但录制脚本末尾回放因用户 NumPy 2.2.6 与系统 SciPy 二进制不兼容而失败。仅将 T12／悬停脚本的离线回放入口改为 `PYTHONNOUSERSITE=1 /usr/bin/python3`，飞行与 ULog 提取继续使用能访问 pymavlink／pyulog 的环境。该场原数据、错误日志和隔离环境复核结果单独保留，正式矩阵从新目录完整重跑；未删除失败尝试、放宽断言或调整控制参数。

## T13 首轮定位与探针修正

首轮 1303／1304 八场均完成采集，原回放为 6/8。1303／3 的撤力矩边沿响应投影比为 −0.111，未满足原 0.1–2.5 判据；其全窗正立、落地与其余检查通过。1304／3 提前发生观测器输入时序保护，后续故障窗峰值倾角 104.483°，违反 ≤90° 门槛，故障分类、事件时刻和预期轴余量不足检查也失败。所有失败保留，见[逐场原判据结果](evidence/stage6/development_diagnostic_metrics.json)、[1303 原始证据](artifacts.md#artifact-fa2fec9bd19f5095)与[1304 原始证据](artifacts.md#artifact-86d6a54b47a91829)。

1304／3 在仿真 36.832 s 开始连续同步写四路参数，四次 CLI 调用期间探针的 `last_observed_px4_us` 不变；研究节点在 36.872 s 因 `observer_input_timing` 锁存，早于 38.832 s 的预定故障加力。[录包到达间隔复核](evidence/stage6/development_relay_gaps.json)显示原始位置流最大间隔 15.956 ms，探针转发流为 57.568 ms；转发消息自带旧采样时刻，单看采样时间序列会把堵塞后的突发补发误认为连续输入。

仅修正 T13 测试探针：使用 `run_pumped` 等待参数 CLI 时继续执行 ROS 回调，保留串行逐路写参、错误传播和超时后回收子进程。载荷、写参顺序、恢复时刻、控制节点二进制、固件和 60 ms 输入保护不变。修正后另跑完整八场定位，首轮失败不并入通过组，也不以多次试飞中挑选单场通过的方式拼接正式矩阵。

### 修正后八场定位

原 T13 判据 **8/8 通过**，附加的真值覆盖、原生分配、ULog 哈希、模式 3 配对／限幅／锁存及两种诊断模式 V2 证据检查也全部通过。1304／3 写参窗口的转发到达间隔最大 13.736 ms，原始位置流为 13.551 ms；未出现写参期间提前退出。

| 种子 | 模式 0 峰值（°） | 模式 1 峰值（°） | 模式 2 峰值（°） | 模式 3 峰值（°） | 全部原判据 |
|---|---:|---:|---:|---:|---|
| 1303 | 14.097 | 14.661 | 16.084 | 30.462 | 4/4 |
| 1304 | 8.018 | 13.934 | 10.924 | 18.900 | 4/4 |

两场模式 3 均在故障后 336 ms 停发。1303／3 撤力矩响应比为 0.11137，1304／3 为 0.19296，均按未变的 0.1–2.5 判据评审；首轮负值仍作为失败保留，不能仅凭本轮通过宣称该测量对所有运行都稳健。八场不计入正式二十场。

[逐场原判据指标](evidence/stage6/diagnostic_metrics.json) · [附加复核](evidence/stage6/diagnostic_review.json) · [1303 归档](artifacts.md#artifact-7f6dbb9db1613d9d) · [1304 归档](artifacts.md#artifact-bbdbaf3b99b1fbe8) · [修正后源码及版本清单](evidence/stage6/t13_provenance/manifest.json)

### 中断与离线故障分类兼容

11 月 27 日启动的正式矩阵在第六场（1302／0）落地过程中中断：五场有完整 `flight.json`，第六场缺少完整结束证据。后续检查确认没有残留仿真实例，节点和固件 ELF 哈希保持不变。该矩阵整体排除出正式二十场，11 月 28 日使用新目录从 1301／3 重新完整录制。中断数据及原分析器结果见[归档](artifacts.md#artifact-eb38fca26b06c6ef)和[逐场指标](evidence/stage6/interrupted_formal_metrics.json)。

中断数据的 1302／3 位置断流由阶段 4 的因果输入窗提前捕获。记录中最后有效配对的输入年龄为 60 ms，下一拍为 64 ms，并产生 `observer_input_timing`、`control_computation` 与锁存标志；旧 T13 分析器只接受旧位置看门狗标志，因此误报 `fault_class`。离线分类现在必须同时满足专用故障位、预定断流之后的锁存、最后有效配对仍在配置窗内及紧随其后的无效拒绝配对。缺任一证据、仍在窗口内或提前退出均不可通过。新增 `test_causal_position_expiry_requires_the_recorded_boundary` 验证正反路径。

此修改不变更飞行实现或时限，也未改变力矩响应、全窗倾角和落地阈值。[历史 T13 二十场回归](evidence/stage6/validation/historical_t13_after_classifier.log)确认所有原判定不变。中断数据的 1301／3 撤力矩响应比 0.07863、1302／3 为 −0.07434，均仍违反 0.1–2.5，不能因分类兼容修正而计为通过。

## 复现入口

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
PYTHONNOUSERSITE=1 colcon build --base-paths src --cmake-clean-first
source install/setup.bash
PYTHONNOUSERSITE=1 python3 -m pytest -q test/pregme
PYTHONNOUSERSITE=1 colcon test --base-paths src
colcon test-result --verbose
export OPENBLAS_NUM_THREADS=1
# PX4_BUILD 必须包含 DDS、T11、T12 和阶段 3 x500 修复。
PYTHONNOUSERSITE=1 python3 tools/run_x500_stage6.py "$PX4_BUILD" log/stage6-new history
python3 tools/run_x500_stage6.py "$PX4_BUILD" log/stage6-new t12
python3 tools/run_x500_stage6.py "$PX4_BUILD" log/stage6-new diagnostic
# 复核定位八场后，另行启动正式二十场。
python3 tools/run_x500_stage6.py "$PX4_BUILD" log/stage6-new t13
```

入口拒绝覆盖已有阶段目录，任何子步骤返回非零均停止。每场保存命令、退出码和时长。原始历史报告和证据仍保留在 `docs/evidence/t12`、`docs/evidence/t13`。
