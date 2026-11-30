# M5／T10 x500 DDS 与控制作用验收

> 归档存储更新（2026-11-30）：录包已迁到仓库外。执行本报告的解包或复算命令前，请按[归档索引与恢复方法](artifacts.md)恢复所需文件；历史指标与结论保持不变。

## 范围与证据

使用 PX4 v1.16.2 本地工作树（`54f0455ffc`）、Gazebo Sim 8、ROS 2 Humble 和 `FIXTURE:shadow_x500_v1:84fdfb1ada13`。PX4 与 ROS 共用仿真时钟，`UXRCE_DDS_SYNCT=0`。全程由 PX4 原生位置、姿态和角速度控制驱动标准分配器。模式 1 只读。影子节点记录实际匹配到的三个源样本时间戳，便于区分最近收到的消息和实际参与计算的消息。

本次录制 160.85 s，共 192,437 条 ROS 消息，含 IMU、估计状态、原生推力／力矩、分配残差、四路电机、时钟和 PreGME 状态。Gazebo 位姿、转子关节速度和电机目标速度另存 CSV，仅供离线分析。关闭位姿、关节真值订阅后，两个 ESO 在 5 s 内继续积分 996 次。录包中模式 2 请求和 PreGME 控制输出均为 0。

原始录包、模型快照与配置清单已归档于 [docs/evidence/t10/x500-t10.tar.gz](artifacts.md#artifact-25620e98c88599e4)（归档 SHA-256：`25620e98c88599e4c8ba98caea72c5ee519b11aefdc8652b87e53f4d8c3cbfb1`），离线指标与哈希索引分别为 [docs/evidence/t10/metrics.json](evidence/t10/metrics.json) 与 [docs/evidence/t10/manifest.json](evidence/t10/manifest.json)。SQLite 数据文件 SHA-256 为 `b7bab418d8972fcb0b363235186bd5bdfd1acbfc32887b36c7a94f11508d4eea`。干净检出无需依赖外部 `/home/ubuntu/PX4-Autopilot` 即可解压重算全部指标。

## DDS 时序与坐标

| 校核项 | 实测 |
|---|---|
| DDS 样本间隔 | 从悬停至真值断开结束，监测八路各约 13,600 帧，均无时间回退。姿态流中位间隔 12 ms，其余 8 ms，p99 均为 16 ms |
| 接收到消息时最新仿真时钟减 PX4 发布时间 | p99 为 4–8 ms。这是仿真时钟对齐差，包含时钟采样相位 |
| 位置 ESO 实际匹配样本 | 推力最大滞后 4 ms，姿态最大滞后 12 ms |
| 姿态 ESO 实际匹配样本 | 力矩最大滞后 8 ms，p99 为 0 ms |
| 两路同时有效的影子状态 | 6798／6800，匹配到的全部源样本均不晚于观测样本，均在 60 ms 配对窗内 |
| 位置估计与真值逐轴方向 | NED 去偏置 RMSE 分别为 0.030、0.025、0.022 m，相关系数为 0.991、0.994、0.994 |
| 姿态与 IMU | 转换 ENU／FLU 真值后，FRD→NED 姿态角差 p99 为 0.131 rad。地面静止段 FRD 比力中位数约为 `[-0.0003, 0.0005, -9.7944]` m/s²，水平悬停段中位数约为 `[-0.0014, 0.0004, -9.8004]` m/s²；`accelerometer_integral_dt` 中位数 4.0 ms，相对采样时间偏移 p99 为 0.0 ms，零回退、零削顶 |

离线用 `[n,e,d]=[y,x,-z]` 将 ENU 转成 NED，用 `diag(1,-1,-1)` 转换 FLU／FRD。`sensor_combined.accelerometer_m_s2` 为机体系 FRD 比力 $R^\top(\dot{v}-g e_3)$，静止与水平悬停读数均为约 $-9.80\,\text{m/s}^2$ 的负 Z 比力。位置 ESO 继续维持以 EKF NED 速度为输入的公式，重力作为模型项单独加入；机载节点仅对 `sensor_combined` 做只读诊断记录，该通道断流仅清除诊断有效位，对两路 ESO 估计、状态有效性与安全门无任何影响。重复、倒退、过期及 EKF 重置恢复语义由 C++ 和 ROS 回归覆盖。

## 分配前后推力和力矩

按 `ActuatorMotors.timestamp_sample` 精确匹配分配前的推力和力矩，再用电机消息发布时间寻找最近的分配状态，最大允许时间差 8 ms。共配对 **13,036 帧（99.51%）**。分配器报告的 `unallocated` 是归一化设定值减分配结果，四通道绝对值 p99 最大为 `1.19e-7`。此指标描述本次正常分配工况的归一化残差。

SDF 合成质量为 2.06431 kg，对角惯量约为 `[0.02384, 0.02394, 0.04400]` kg·m²，与影子夹具三个轴的差均小于 0.6%。以四路关节实测角速度乘 SDF 的转速放慢因子，按 `k·ω²` 计算每个转子的推力，再用 FRD 力臂和转子旋向重建物理力矩。使用 PX4 电机指令预测速度时，在悬停点用 `150 + 850u` 对比 Gazebo 输出目标速度，RMSE 为 0.307 rad/s。

| 测量 | 分配前线性换算 | 分配残差扣除后线性换算 | 转子实测重建 |
|---|---:|---:|---:|
| 悬停 FRD Z 推力均值 | −20.251 N | −20.251 N | −20.235 N |
| 两个反向注入段间滚转、俯仰、偏航力矩变化比 | 基准 | 基准 | 1.191、0.985、0.949 |

悬停转子重建推力为重量的 99.96%。本次 HIL 前的仿真校核保留现有 x500 线性配置，供近悬停影子观测使用。滚转力矩变化相对该换算大 19.1%。在动态激励段，用四路电机指令做非线性重建，Z 推力 RMSE 从 0.0431 降至 0.0178 N，滚转力矩从 0.00578 降至 0.00206 N·m，俯仰约为 0.00254 N·m，偏航从 0.000264 降至 0.000092 N·m。这里的电机模型和拟合出的 8 ms 等效转子滞后均针对该 x500 仿真工况。实际分配饱和、实机和大推力范围仍由后续阶段校核。当前节点仍以时间对齐的分配前指令计算 ESO 已知输入，后分配结果保留在离线验收中。

## 两路 ESO 的已知扰动对照

在 Gazebo 对机体施加两段反向世界坐标力和力矩，保持 PX4 原生悬停。下面采用各段最后 8 s 的均值。平动基准为注入力除以 SDF 总质量，姿态基准用真值姿态把世界力矩转入 FRD，再用 SDF 惯量求角加速度。

| 注入段 | 位置基准 → ESO，NED m/s² | 姿态基准 → ESO，FRD rad/s² |
|---|---|---|
| 正向 | `[+0.630, −0.315, +0.194]` → `[+0.671, −0.221, +0.095]` | `[+1.645, −0.928, +0.691]` → `[+1.798, −1.058, +0.723]` |
| 反向 | `[−0.630, +0.315, −0.194]` → `[−0.529, +0.466, −0.140]` | `[−0.977, +1.644, −0.668]` → `[−0.551, +1.707, −0.713]` |

两段的六个轴向符号均与注入一致。平动向量相对误差分别为 19.5% 和 25.9%，姿态为 10.1% 和 21.4%。物理参考幅值表示外加作用，ESO 估计还包含电机模型误差、其他未建模力与观测器暂态。

## 复核步骤

1. 在仓库根运行 `python3 tools/record_x500_t10.py prepare --px4-root /home/ubuntu/PX4-Autopilot --output /tmp/pregme-t10`。以该输出目录作为 PX4 的 `-w` 工作目录，启动默认 `gz_x500` 世界、XRCE Agent、仿真时钟桥接和地面站。覆盖层只添加位姿及关节记录插件，使用 PX4 默认 Gazebo 服务配置的 ApplyLinkWrench。
2. 启动 `pregme_control_node --ros-args --params-file config/shadow_x500.yaml`。在同一隔离 ROS 域将上面列出的 ROS 主题录到 `/tmp/pregme-t10/recording/dds`。在同一 Gazebo 分区运行 `python3 tools/record_x500_t10.py capture --output /tmp/pregme-t10/recording`，待 PX4 降落上锁后停止 rosbag。
3. 加载 ROS、`px4_msgs` 和本工作区后，运行 `PYTHONNOUSERSITE=1 python3 tools/analyze_x500_t10.py --recording /tmp/pregme-t10/recording --px4-root /home/ubuntu/PX4-Autopilot --output /tmp/pregme-t10/recording/metrics.json`。该命令检查时序、坐标、分配配对、悬停尺度和注入方向，失败返回非零。

12 项录包检查、57 项 C++／ROS 测试和 124 项 Python 回归通过。M5／T10 在 x500 SITL 范围完成，模式 2 继续锁定。[PX4 ROS 2 接口](https://docs.px4.io/v1.16/en/ros2/user_guide) · [Gazebo Sim 8 外力接口](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1ApplyLinkWrench.html)
