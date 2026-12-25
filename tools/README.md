# ESO 离线工具

本目录只保存公式参考实现、黄金向量生成、rosbag/ULog 分析和绘图工具。工具不得被 `pregme_control` 链接或在控制回调中调用。

在论文版本、公式编号、单位、坐标系和离散方法完成冻结之前，不在此处推测或补写 PreGME 公式。

## M2 离线参考与回归

[公式追踪表](../docs/formula_traceability.md)定义了论文版本、坐标系和勘误。这里从四旋翼研发提交 `a74384f` 复用数学参考和算例，按本仓冻结参数重新生成清单。论文标称质量与合成惯量只用于公式测试，水印为 `FIXTURE:m2_fixture_v1:964ca70ac47d`。这些结果不能用于确认 Dragonfly 的控制余量、台架性能或实飞安全性。

- `pregme_reference/equations.py` 读取论文参数并校验冻结标志。`envelope.py` 给出包络、预设误差轨迹及解析导数。
- `eso.py` 和 `attitude.py` 共用变增益 ESO 内核。积分时保持前一帧测量与已知输入，再用当前测量求创新。测试从两份各含 1201 个样本的 CSV 再生 C++ 黄金头文件，并与入库版本逐字节比对。
- `control.py` 中的位置控制输出是论文定义的 NED 向量 `T_vec`。式 (15) 仅用于核对论文的固定轴参考姿态，不能据此丢弃倾转平台的横向力。姿态采用四旋翼研发分支的 v2 运动学。给定 `E = R_d^T R`，用 `E^T omega_d` 将期望角速度转入实际 FRD，导数项同步变换。动态参考场景使用 SO(3) 中心差分交叉检查。
- 参考层输出不含 PX4 归一化、分配或饱和限制。期望角速度和角加速度由调用方提供。

在 WSL 仓库根目录执行以下命令。系统 Python 可隔离用户目录中的 NumPy 和系统 Matplotlib 版本冲突。依赖版本见 [requirements.txt](pregme_reference/requirements.txt)。

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest -q test/pregme
```

[测试数据目录](../test/pregme/data)保留两份 ESO 向量、位置控制 v1、姿态控制 v2 和校验清单。四份 CSV 均与 `a74384f` 逐字节一致。姿态控制 v2 原始字节可用 NumPy 2.2.6 再生。使用系统 NumPy 1.21.5 时，动态参考场景的 `qv_dot_2` 相差一个浮点间距（1 ULP）。测试分别核对两版摘要、夹具与数值，不覆盖原始向量。

T06 合成闭环的两份 1601 样本时序和图形在测试临时目录内重建，核对清单、哈希和水印。若需保留曲线，用以下命令将结果写到 `build/m2/`。生成器均作为 Python 模块运行，默认不改动已跟踪的基准文件。

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 -m tools.pregme_reference.generate_closed_loop_vectors
PYTHONNOUSERSITE=1 /usr/bin/python3 -m tools.pregme_reference.plot_reproduction
```

## Dragonfly 专用离线检查

[分配校验脚本](verify_dragonfly_allocation.py)从理想力矩平衡和桌面倾转片段出发，比较伪逆解、静态限幅与六维残差。运行 `python3 tools/verify_dragonfly_allocation.py --case all`，符号和算例见[控制分配推导](../docs/dragonfly_allocation.md)。

[影子回放工具](replay_dragonfly_ulog.py)需要 pyulog、系统 NumPy、PyYAML 和[根目录说明](../README.md)中的 v1.16.2 安装空间。它在本机回环、域 151 创建独立节点，仅读取八种 PX4 数据集与日志元数据，按原发布时间生成测试时钟。不向飞控发送指令，发现额外节点或控制发布者时终止。请使用空闲测试域，不要同时打开另一个该域的回放。

```bash
cd /home/ubuntu/ESO
source /opt/ros/humble/setup.bash
source /home/ubuntu/px4_ros2_ws/install/setup.bash
source install/local_setup.bash
export PYTHONNOUSERSITE=1
u=../Dragonfly/log/drawing_native_acceptance_20261009_2/px4/log/2026-10-09/12_29_48.ulg
python3 tools/replay_dragonfly_ulog.py "$u" --start-s 72.232 --duration-s 8
python3 tools/replay_dragonfly_ulog.py "$u" --start-s 0 --duration-s 152.464
```

仅接受指定 v1.16.2 SITL 提交和匹配的模型参数。输出记录输入数量、双路累计积分、首个有效状态前后的无效帧、连续有效区间、调度延迟及控制输出计数。在观测区间内没有任何有效帧或任一路未积分时脚本返回非零。中途失效需要结合 `invalid_after_first_valid` 和故障计数独立判读。ULog 可能经过降采样，各主题顺序由回放重建，结果不能代表实际 DDS 时延。
