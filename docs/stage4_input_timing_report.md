# 阶段 4：ESO 输入时间配对验收

> 归档存储更新（2026-11-30）：录包已迁到仓库外。执行本报告的解包或复算命令前，请按[归档索引与恢复方法](artifacts.md)恢复所需文件；历史指标与结论保持不变。

日期：2026-11-27。阶段 1–3 基线为 `5b40c51`；本轮只实施输入配对，不开放悬停接管。阶段 3 指标的 `node_sha256` 是 ELF 可执行文件哈希，原安装／构建节点均匹配，源码差异疑点已澄清，见[源码审计](evidence/stage3/source_audit.json)。

## 实现与边界

- 位置、姿态、分配器输入使用固定 64 项历史，重复或倒序历史不能覆盖已接受样本。控制拍选择不晚于角速度拍的位置和姿态；位置 ESO 再按自身测量时间选择姿态。
- 分配器输入以 `PregmeAllocation.timestamp` 为生效时间。ESO 将过去的积分区间按输入／姿态／角速度变化分段，以前一测量值推进 RK4，然后计算当前创新；发送命令只更新输出限速器。
- 重复位置测量在 60 ms 窗内沿用估计，不重复积分；没有覆盖、乱序测量或超窗将拒发、锁存并沿用阶段 3 降落移交。该 60 ms 窗不改变独立的持续分配残差判据，旧包按旧超时合同回放。
- 完整控制由新角速度消息触发，100 Hz 墙钟定时器负责安全检查；`status_rate_hz` 仅影响状态诊断。`FullControlPairing` 与 `FullControlLimits` 每个控制拍记录，故障边界立即发布状态。
- 初次接管仍要求新鲜的已落地报告。未实现空中初始化、ESO 收敛准入和原生输出连续交接；不声称阶段 4 的悬停部分已完成。

## 最终四场证据

四场采用同一节点二进制和阶段 3 固件二进制，各自保存运行时源码清单、配置、DDS、原始 ULog 及哈希。全窗和落地判据未放宽。

| 工况 | 状态配置 | 指令对数 | 控制拍／仿真秒 | 故障至停发 | 锁存至原生生效 | 全窗峰值倾角 |
|---|---:|---:|---:|---:|---:|---:|
| 推力单边断流 | 100 Hz | 1,907 | 100.00 | 68 ms | 24 ms | 0.33° |
| 力矩单边断流 | 20 Hz | 1,907 | 100.00 | 72 ms | 20 ms | 0.25° |
| 推力单边断流 | 20 Hz | 1,907 | 100.00 | 68 ms | 24 ms | 0.78° |
| 位置断流 | 100 Hz | 1,906 | 100.03 | 60 ms | 24 ms | 0.29° |

合计 7,627 个控制拍，未来配对、超窗仍有效和重复积分三项均为零。推力同工况的控制频率相差 0.0000%，状态帧数从 1,453 降到 360。位置断流从探针注入计时；输入窗从最后选中的测量计时，本场从注入计时为 60 ms，两个计时起点不必重合。两种单边断流均保留了注入后另一半指令到达的证据，分配器未混用旧半拍。四场均停发锁存、全窗保持正立，并满足落地高度、速度、倾角门槛。

[完整指标](evidence/stage4/metrics.json) · [最终录包](artifacts.md#artifact-608650709d0d3ef8) · [开发迭代原始证据](artifacts.md#artifact-1a92313e0158920e) · [兼容性收尾前的四场](artifacts.md#artifact-7e2badd1371fb472)

## 回归与开发中发现的问题

最终 Python 回归 132 项通过，colcon 70 项、零错误／失败／跳过。新增 C++ 测试覆盖 96／104 ms 姿态选择、未来位置缓存、重复位置、输入过期、历史倒序／重复／覆盖丢失，以及区间内命令切换的数值积分。Python 回放测试对未来、过期、重复积分、缺少实际生效回报分别注入错误，均必须拒绝。新增完整控制配置的启动检查。

开发中保留了以下记录：用户 Python 包隔离使地面站缺少 pymavlink；20 Hz 被写成 YAML 整数导致启动类型拒绝；固定墙钟控制受仿真速度影响；首次接管时位置消息比角速度新导致拒绝；结构体改动后的增量构建产物不一致导致节点启动崩溃。最终采用消息驱动、因果位置历史、浮点参数写入和清理重建；启动检查与四场 SITL 均通过。较早通过的墙钟版本也单独保留，未计入最终组。

历史 T12 七场指标逐项相同。原 T13 三场失败签名仍准确复现；阶段 2 三场、阶段 3 三场与四场 T12 恢复专项继续按各自合同回放。完整二十场 T13／G5 留在阶段 6，不能以本轮专项替代。

## 复验与回滚

加载 ROS Humble、匹配的 px4_msgs 后，在仓库根目录清理构建受影响包，防止旧对象与新头文件布局混用：

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
PYTHONNOUSERSITE=1 colcon build --base-paths src --cmake-clean-first
source install/setup.bash
PYTHONNOUSERSITE=1 python3 -m pytest -q test/pregme
PYTHONNOUSERSITE=1 colcon test --base-paths src
colcon test-result --verbose
d=$(mktemp -d)
tar xzf docs/evidence/stage4/x500-stage4.tar.gz -C "$d"
for case in thrust100 torque20 thrust20 position100; do
  PYTHONNOUSERSITE=1 python3 tools/analyze_x500_t12.py --require-recovery "$d/$case" || exit 1
done
```

重飞使用阶段 3 的 x500 SITL 固件，运行 `python3 tools/run_x500_t12.py "$PX4_BUILD" drop_thrust <新目录>`；另将工况换为 `drop_torque`、`drop_position`。20 Hz 对照在命令前设置 `T12_STATUS_RATE_HZ=20.0`。飞行环境需要 pymavlink／pyulog 可见；本机这些依赖位于用户 Python 目录，因此飞行启动时不设 `PYTHONNOUSERSITE`，离线回归时设置它以隔离不兼容 pytest 插件。

回滚在独立检出中使用 `5b40c51` 并清理重建，继续使用阶段 3 固件和阶段 3 证据；不要将阶段 4 录包套用到历史超时判据。
