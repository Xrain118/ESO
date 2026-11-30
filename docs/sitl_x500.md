# PreGME 完整控制 x500 SITL

> 归档存储更新（2026-11-30）：录包已迁到仓库外。执行本报告的解包或复算命令前，请按[归档索引与恢复方法](artifacts.md)恢复所需文件；历史指标与结论保持不变。

模式 3 在 ROS 2 中运行论文的位置律、姿态律和两路 ESO。它向 PX4 发布 FRD 归一化机体 Z 推力和三轴力矩。PX4 在 Offboard 的 `thrust_and_torque` 层关闭原生控制环，通过标准 X 四旋翼分配器产生 `actuator_motors`。模式 0 和 1 保留只读行为。模式 2 的独立配置、PX4 补丁和验收见 [M6／T11](m6_t11_report.md)。

## 模型和归一化

`config/sitl_x500.yaml` 适用于 PX4 v1.16.2 的 `gz_x500`，且启用完整控制需要仿真时钟证明。质量为机身与四个转子质量之和，惯量包含转子相对机身质心的平行轴项。推力比例以悬停点拟合。该模型的推力为 `4·k·(150 + 850u)²`，其中 `k = 8.54858e-6`，`u` 为等量电机指令。令推力为 `mg` 求得悬停指令约 0.728，得到约 27.8 N／单位指令。三轴力矩比例用悬停附近的推力斜率、转子力臂、反扭矩系数和 PX4 标准归一化分配列估算。固定比例只覆盖此仿真机型的工作区间。

先限制总推力和各轴力矩，再按 `min(u, 1-u)` 约束归一化力矩的绝对值之和，给 X 四旋翼的组合指令留出电机余量。各通道以同一个插值比例执行变化率限制，保持组合指令在可达范围内。真实分配失败由 PX4 分配残差判定。阶段 4 后，两路 ESO 使用按 `PregmeAllocation.timestamp` 记录的分配器输入历史，按各自测量时间分段积分；发送指令只更新输出限速器。详见 [时间契约](uorb_contract.md#阶段-4模式-3-eso-时间契约)。

T12 正式验收使用同拍配对固件和 `PX4_PARAM_CA_PGM_PAIR=1`。补丁顺序、七场录包及回放方法见 [M7／T12 验收](m7_t12_report.md)。

## 运行验证

1. 在独立 ROS 域启动 PX4 `gz_x500`、Micro XRCE-DDS Agent、Gazebo 到 ROS 的 `/clock` 单向桥接和 SITL 地面站。PX4 和 ROS 使用同一仿真时间。启动 PX4 时设 `PX4_PARAM_UXRCE_DDS_SYNCT=0`、`PX4_PARAM_COM_OF_LOSS_T=0.5`、`PX4_PARAM_COM_OBL_RC_ACT=4`。无遥控器的隔离仿真可设 `PX4_PARAM_COM_RC_IN_MODE=4`。在 PX4 日志和 DDS 图上确认输出端提供 `vehicle_control_mode`、`vehicle_land_detected` 和标准分配器反馈，输入端接受两类设定值。
2. 加载 ROS、`px4_msgs` 和该工作区的安装空间。在仓库根目录启动节点并把两路测试注入接到探针。

   ```sh
   ros2 run pregme_control pregme_control_node --ros-args --params-file config/sitl_x500.yaml \
     -r /fmu/out/vehicle_local_position:=/pregme_test/position \
     -r /fmu/out/control_allocator_status:=/pregme_test/allocator
   ```

3. 在仿真四旋翼落地并上锁后执行一个场景。探针先检查只有心跳，再请求 Offboard 和解锁。起飞、悬停和横移后会注入一次故障，并验证 PX4 降落和 PreGME 输出锁存。

   ```sh
   python3 tools/verify_sitl_x500.py drop_position
   # 分别在落地上锁后运行另外两场
   python3 tools/verify_sitl_x500.py reset_position
   python3 tools/verify_sitl_x500.py saturation
   ```

探针核对 PX4 四个原生控制标志、四路电机输出、最终跟踪误差与性能包络。节点状态同时提供归一化指令、原始 N／N·m 控制需求、包络余量和分配残差。配置默认模式为 0 且输出关闭。

## 早期模式 3 回归

三个场景均完成起飞、悬停、0.35 m 北向横移和 0.25 rad 偏航，随后完成故障停发与 PX4 自动降落。恢复输入后，模式 3 仍锁存。稳态悬停归一化 Z 推力均为 `-0.728`，四路电机指令约为 0.727–0.729。

| 注入场景 | 最终 NED 误差（m） | PX4 ULog 的四路有效电机记录 |
|---|---:|---:|
| 位置数据断流 | −0.0083，0.0070，0.0058 | 199 |
| EKF 位置重置 | 0.0200，0.0158，−0.0027 | 192 |
| 持续分配残差 | 0.0153，0.0222，0.0045 | 194 |

PX4 ULog 中三个解锁 Offboard 区间都保持分配标志开启，四个原生控制环标志关闭。SITL 配置使用适合 x500 的跟踪增益和 3 Hz 期望姿态导数滤波参数。C++ 公式测试仍使用论文增益核对黄金数据。

## 四模式配对验收

M8／T13 的录包、统计和曲线见[四模式验收报告](m8_t13_report.md)。在 WSL 或 Linux 使用 Gazebo Harmonic、ROS 2 Humble、Micro XRCE-DDS Agent、ROS 时钟桥、该固件对应的 px4_msgs、pymavlink 和 pyulog。先按 [T12 固件说明](m7_t12_report.md) 准备含 DDS、T11 和 T12 三个补丁的 `px4_sitl_default` 构建，保留生成的 `rootfs/gz_env.sh` 和模型目录。

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
colcon build --packages-up-to eso_bringup
source install/setup.bash
export PX4_BUILD=/absolute/path/to/PX4/build/px4_sitl_default
python3 tools/record_x500_t13.py "$PX4_BUILD" log/x500-t13
python3 tools/package_x500_t13.py log/x500-t13 docs/evidence/t13
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/analyze_x500_t13.py log/x500-t13 docs
```

采集器顺序独占本机 PX4 实例 0、DDS UDP 8899、MAVLink UDP 18570 和 ROS 域 79。每场新建参数、模型和日志目录，已有目录会阻止覆盖。每组先运行模式 3，另外三个模式从同组的 `3/flight.json` 读取参考原点。可用 `--seeds` 单独采集一个完整种子组。采集失败时，探针及固件日志保存在该场目录。打包步骤从完整 ULog 导出带原始采样时间的位姿、速度真值、旋翼几何和电机限速参数变更。原始 ULog 保存在本机采集目录。

直接复核已提交证据时，在仓库根目录加载相同 ROS 消息环境并运行以下命令。

```bash
mkdir -p log/t13-replay
for archive in docs/evidence/t13/x500-*.tar.gz; do
  tar -xzf "$archive" -C log/t13-replay
done
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/analyze_x500_t13.py log/t13-replay docs
```

回放强制要求五个种子各有四种模式，缺场或任一检查失败会返回非零退出码。每包使用 PX4 采样时间对齐。工作区新增的 `/eso/pregme/full_trace` 记录模式 3 已提交控制样本的两路 ESO 估计和滑模量，使用独立消息类型以保留历史录包的反序列化兼容性。

正式矩阵将 Offboard 丢失时间固定为 0.5 s。为复核单电机故障的时延诊断，可用独立输出目录运行 `--seeds 1303 --modes 3 --offboard-loss-s 0.1`，打包时指定 `--seeds 1303 --modes 3 --label short-loss`。将这些证据与正式矩阵解包到同一个回放目录，报告会单列诊断结果。
