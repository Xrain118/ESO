# PX4 uORB / uXRCE-DDS 冻结契约

## 输入所有权

| ROS 2 主题 | PX4 消息 | 样本顺序时间 | 陈旧时间 | ESO 用途 |
|---|---|---|---|---|
| `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` | `timestamp_sample` | 稳态接收时间 | NED 位置/速度与四个 EKF reset counter |
| `/fmu/out/vehicle_attitude` | `VehicleAttitude` | `timestamp_sample` | 稳态接收时间 | FRD 到 NED 的 Hamilton 四元数与姿态重置 |
| `/fmu/out/vehicle_angular_velocity` | `VehicleAngularVelocity` | `timestamp_sample` | 稳态接收时间 | FRD 角速度 |
| `/fmu/out/vehicle_status_v1` | `VehicleStatus` v1 | `timestamp` | 稳态接收时间 | 解锁、OFFBOARD、failsafe 和 PX4 时间纪元 |
| `/fmu/out/control_allocator_status` | `ControlAllocatorStatus` | `timestamp` | 稳态接收时间 | 分配达成、残差有限性和电机故障掩码 |
| `/fmu/out/vehicle_local_position_setpoint` | `VehicleLocalPositionSetpoint` | `timestamp` | 稳态接收时间 | PX4 当前 NED 位置/速度/加速度/偏航参考 |
| `/fmu/out/vehicle_thrust_setpoint` | `VehicleThrustSetpoint` | `timestamp_sample` | 稳态接收时间 | 原生归一化 FRD 推力观测 |
| `/fmu/out/vehicle_torque_setpoint` | `VehicleTorqueSetpoint` | `timestamp_sample` | 稳态接收时间 | 原生归一化 FRD 力矩观测 |

PX4 uORB 名为 `vehicle_status`，因消息版本为 1，uXRCE-DDS 在 ROS 2 侧使用 `/fmu/out/vehicle_status_v1`。八路输入均采用 `SensorDataQoS`。Gazebo 真值不属于本契约。

## 时间与重置

- 顺序判断只使用上表 PX4 时间；链路陈旧只使用进程内稳态接收时间。
- 相等时间戳为重复消息，不刷新算法样本和陈旧计时；倒退消息丢弃并撤销许可。
- `VehicleStatus.timestamp` 倒退定义为 PX4 新时间纪元：清空全部流的高水位，等待八路重新有效。
- EKF reset 事件按消息计数，一条消息可同时携带 XY、Z、VXY、VZ 或姿态原因位。
- 模式 2/3 中发生时间或重置故障后不得自动恢复；必须显式切回模式 0/1 再重新申请。

## 输出所有权

ESO 仅允许拥有：

- `/fmu/in/offboard_control_mode`
- `/fmu/in/vehicle_thrust_setpoint`
- `/fmu/in/vehicle_torque_setpoint`

模式 0/1 永不发布上述控制消息。模式 2/3 还必须同时通过算法就绪、输出硬开关、输入、状态、参数、占位参数和重新进入门禁。`actuator_motors` 与 `actuator_servos` 始终由 PX4 分配链所有。

## 占位参数 SITL 许可

占位参数默认禁止进入模式 2/3。SITL 例外同时要求显式许可、`use_sim_time=true`、仿真时钟新鲜单调，以及 PX4 时间与 ROS 仿真时间的初始偏移残差不超过 100 ms。该例外仅用于已许可的 SITL 配置。

## 模式 1 影子观测

位置 ESO 使用 NED 速度，对齐同一时刻或更早的姿态和 PX4 原生推力。姿态 ESO 使用 FRD 角速度，对齐同一时刻或更早的 PX4 原生力矩。两路分别按自己的 `timestamp_sample` 更新，并检查对齐窗和接收超时。原生轨迹参考保留作诊断。切换模式或收到 EKF 重置后重新初始化，单路输入缺失、超时或异常时独立作废该路估计。

`PregmeStatus` 追加两路观测状态、创新、扰动估计、采样时间和 `dt`。位置扰动单位为 m/s²，姿态扰动单位为 rad/s²。状态值沿用 `pregme::EsoStatus`，采样时间为 0 表示该路估计当前无效。更新计数包含两路成功积分，故障计数按通道合并连续故障。状态间隔 `shadow_status_interval_ns` 以稳态时钟测量，用于发布抖动分析。模式 1 载入的参数集由 `fixture_watermark` 标识。

M5 增加三个影子诊断字段。`position_eso_thrust_timestamp_sample`、`position_eso_attitude_timestamp_sample` 和 `attitude_eso_torque_timestamp_sample` 分别记录实际配对使用的源样本时间，单位为 μs。该路估计失效后相应字段清零。SITL 录包实测见 [M5／T10 验收](m5_t10_report.md)。

## M6 增量与总指令

x500 SITL 补丁订阅 `/fmu/in/pregme_correction`。请求的 `timestamp` 取最新分配反馈时间，`timestamp_sample` 取两路 ESO 采样时间的较小值，单位均为 PX4 μs。`session` 标识一次显式进入。PX4 用本地时钟检查请求新鲜度，超时的会话不能通过迟到包重新生效。

`/fmu/out/pregme_allocation` 按原生力矩触发的分配周期记录 `native_*` 与 `final_*`、资格、接受状态和渐变系数。`final_*` 是进入标准分配的归一化总需求。模式 2 ESO 以该反馈的 `timestamp_sample` 作因果配对。实际分配效果和执行器限制仍通过 `control_allocator_status`、`actuator_motors` 校核。参数请求、ROS 已发送增量、PX4 已接受增量以及渐出中的残余补偿可由这三个状态来源区分。详情见 [M6／T11 验收](m6_t11_report.md)。

## M7 完整控制指令对

模式 3 的两条设定值共享 `timestamp` 和 `timestamp_sample`；后者为驱动本次完整控制更新的角速度样本时间。位置 ESO 保留自己的测量时刻。PX4 配对模式要求该时刻单调且在最近 150 ms 内。缺半拍不发布新的分配状态，状态超时撤销模式 3 输出并锁存。七场测试的输入、中间回报及电机消息见 [T12 录包验收](m7_t12_report.md)。
## 阶段 4：模式 3 ESO 时间契约

新增独立话题 `/eso/pregme/full_pairing`（`FullControlPairing`），保持历史消息布局兼容。`timestamp_sample` 仍是输出推力、力矩共用的角速度控制拍；`position_sample` 与 `attitude_sample` 分别记录两路 ESO 消费的测量时间。位置 ESO 仅在新位置样本上积分，重复位置样本在时间窗内沿用估计；重复控制拍不再发布命令。乱序测量、历史不足、窗口外仍无新输入均拒绝控制，重新请求模式前须解除锁存。

姿态历史取不晚于位置测量的最新有效样本，禁止未来姿态；位置 100 ms、姿态 96／104 ms 必选 96 ms。固定 64 项历史在重复／乱序写入时保留原值。`position_orientation_sample` 是测量端点选中的姿态时间，年龄为 `position_sample - position_orientation_sample`。

`*_input_first/last` 是该次积分区间实际使用的首／末分配器输入生效时间，来自 `PregmeAllocation.timestamp`，不是它的请求采样时间 `timestamp_sample`。每个积分区间在分配器输入、姿态或角速度历史变化处切分，逐段使用当时有效值；RK4 保留前一次测量，逐段推进后再计算当前创新。命令发送仅更新输出变化率限制器，不会回填过去的 ESO 积分输入。这里的“生效”指分配器采用的推力／力矩，不代表转子实测转速。

`*_valid`、`*_integrated` 和 `*_dt_s` 标明有效性、是否进行了新积分以及该测量的积分时长。已落地期间重置 ESO，首次离地重新初始化，避免地面接触力作为飞行扰动积累；默认配置仍不放开空中首次接管，显式启用的独立悬停路径见下一节。仅地面首次缺少分配历史时允许零输入初始化，尚未积分；正常飞行必须使用分配器回报。

时间窗默认 60 ms，历史缺口超过窗口即报 `observer_input_timing`。因此新版单边指令断流或位置断流可能先触发该保护，而不是等待旧的 350／800 ms 接收超时。旧证据按原合同回放，新证据必须同时验证停发锁存、无混拍分配、全窗正立与落地。

## 阶段 4 悬停交接诊断（SITL 显式启用）

`/eso/pregme/hover_handover` 使用新增 `eso_interfaces/HoverHandover`，不改变旧消息的布局。每次节点检查发布快照；`timestamp_sample` 重复表示同一角速度样本，不代表 ESO 再积分。`phase`：0 预热、1 准入就绪、2 已发心跳等待 allocation-only、3 已接管、4 请求被拒、5 退出锁存。`denial_flags` 按位表示禁用 1、非原生悬停所有权 2、输入过期 4、原生指令／分配不配对 8、非悬停参考 16、ESO 未收敛 32、运动超界 64、连续窗口未满 128。

`position_sample`／`attitude_sample` 和有效位、创新向量对应预热 ESO；`converged_since` 是连续准入窗口的起点。`native_sample`、`native_publication`、`allocation_timestamp` 和 `native_command` 对应最后一对完整的原生指令及实际分配反馈；向量顺序是 FRD 力矩 xyz、正总推力。交接成功后这些字段保留实际限速器种子，`reference_position`／`reference_yaw` 保留冻结悬停参考。三个交接事件时间分别记录准入、首次研究心跳和首对输出。实际首拍限速验收以记录的推力／力矩发布时间为准，而不以诊断消息到达次序代替。

详细阈值、适用范围和复验步骤见 [stage4_hover_handover_report.md](stage4_hover_handover_report.md)。默认配置不启用该路径。
