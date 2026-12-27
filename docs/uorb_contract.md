# PX4 uORB / uXRCE-DDS 冻结契约

下表及主动控制章节对应原 v1.16.2 SITL 基线。v1.18.0 C1 的八路业务输入中，位置和飞控状态分别使用 `vehicle_local_position_v1` 和 `vehicle_status_v4`。分配器消息也有字段变更。详见 [C1 只读接口、时序及测试](m9_c1_a.md)。

## v1.18 只读时间检查

[M9-C2-J](m9_c2_j.md) 在主机候选版增加只读辅助订阅 `/fmu/out/timesync_status`，不改变八路数据字段或输出接口。缺少合格的 DDS 对时证据、时间基准发生跳变或证据超时时，撤销输入有效性。重新对时后丢弃早于本轮对时起点的旧样本。接收端先检查转换到 Agent 时间域的源戳和发布戳，再检查高水位。位置、姿态、角速度、参考、推力和力矩用 `state_timeout_ms`，分配器用 `allocator_timeout_ms`，飞控状态用 750 ms。各路还保留单调接收超时。超龄后对应 `validity_flags` 清零，旧回显可能保留作诊断。读端应同时检查有效位和故障位。此实现尚未部署到板端。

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

## 时间与重置（v1.16.2）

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

## 阶段 5：扩展控制诊断与模式 1 影子候选（`FullControlTraceV2`）

为保持历史 `.db3` 录包反序列化兼容，`PregmeStatus` 与 `/eso/pregme/full_trace`（`FullControlTrace`）的字段布局保持不变：

- **模式 3 下的 `PregmeStatus` 观测器字段**：活动模式 3（及悬停接管预热期）将实际参与当拍计算的 `ObserverPairing` 写入既有的 `position_eso_*` 与 `attitude_eso_*` 字段。`position_eso_timestamp_sample` 与 `attitude_eso_timestamp_sample` 分别记录两路测量样本时刻（单位 μs，无效时为 0）；`position_eso_thrust_timestamp_sample`、`attitude_eso_torque_timestamp_sample` 记录区间末次生效分配输入时刻，`position_eso_attitude_timestamp_sample` 记录位置测量对齐的姿态样本时刻。
- **扩展逐拍诊断 `/eso/pregme/full_trace_v2`（`FullControlTraceV2`）**：仅当存在订阅者时发布。包含 `mode`（`1` 为影子只读候选，`3` 为完整控制）、`candidate_valid`、`sent`、步长 `dt_s`、经过时间 `elapsed_s`、对齐后的状态与参考、两路 ESO 完整状态 `h`/创新/扰动与因果配对窗口、位置与姿态包络上界及余量、预设误差轨迹 $(\beta,\dot{\beta},\ddot{\beta})$、期望四元数及滤波角速度/角加速度、相对姿态误差 $(\tilde{q}_v,\dot{\tilde{q}}_v)$、滑模向量、物理需求、归一化原始/候选推力与力矩、裁剪位、持续裁剪位、故障位及机载比力快照。回放端由 `tools/analyze_full_trace.py` 提供版本化读取：存在 `full_trace_v2` 时逐拍重算全部控制律方程；旧包自动回退读取 `full_trace`。
- **模式 1 只读候选规则**：模式 1 使用独立于模式 3 的 `FullController` 实例，消费 `/fmu/out/vehicle_local_position_setpoint` 参考与 `ShadowObserver`（或回退观测器）的两路扰动估计，仅执行只读候选评估（`sent` 恒为 `false`，三个 `/fmu/in/*` 飞控控制话题与 `/fmu/in/pregme_correction` 发布计数恒为 `0`）。当参考缺失、含非有限值或超时，或发生模式切换、时间纪元切换、估计器重置、包络越界时，立即重置候选跟踪初值并置 `candidate_valid=false`，但两路 ESO 继续按自身速度/角速度与原生推力/力矩独立积分。

## 阶段 5：`sensor_combined` 机载比力诊断契约

| ROS 2 主题 | PX4 消息 | 样本时刻换算 | 陈旧判定 | 用途与闭环隔离边界 |
|---|---|---|---|---|
| `/fmu/out/sensor_combined` | `SensorCombined` | `timestamp + accelerometer_timestamp_relative`（μs） | 稳态接收时间（`state_timeout_ms`） | **仅机载只读诊断**；记录校准后 FRD 比力、积分窗与削顶标志，不参与闭环 |

- **公式边界不变**：位置 ESO 维持以 `VehicleLocalPosition` 的 NED 速度 $v$ 为测量、重力 $g n$（$g=9.80665\,\text{m/s}^2$）与机体总推力为已知输入的式 (6)–(7) 实现，不把 `sensor_combined` 线加速度接入位置 ESO 积分链。
- **坐标系、单位与重力符号**：`accelerometer_m_s2` 为校准后的机体系 FRD 比力 $f_{\text{FRD}} = R^\top (\dot{v}_{\text{NED}} - g e_3)$，单位 $\text{m/s}^2$。机体水平静止或稳态悬停（$\dot{v}_{\text{NED}} \approx 0, R \approx I$）时，地面支撑力或旋翼推力沿机体 $-Z$（向上），理论读数为 $[0, 0, -g] \approx [0, 0, -9.80665]\,\text{m/s}^2$（Z 分量为负）。
- **采样时刻与滤波/积分延迟**：加速度样本时刻由 `int64(timestamp) + int64(accelerometer_timestamp_relative)` 给出；当 `accelerometer_timestamp_relative == RELATIVE_TIMESTAMP_INVALID`（`2147483647`）、计算结果非正、样本时间戳不单调或数值非有限时，拒收该帧。`accelerometer_integral_dt`（μs，x500 SITL 典型值 `4000` μs 即 4 ms 预积分窗）表征传感器采样积分窗口，链路延迟另含 PX4 抗混叠/低通滤波与 DDS 发布相位（T10 实测 `clock - timestamp` p99 为 4 ms）。
- **断流与异常预期影响**：该话题不属于八路 `SafetyGate` 门禁输入。断流、超时、时间戳异常或非有限值仅使诊断快照中的 `imu_valid=false`（`imu_sample=0`、比力清零），**对两路 ESO 状态/扰动估计、`PregmeStatus.fault_flags`、活动模式及飞控输出均无任何影响**。

## M9-D0 独立 v1.18 硬件影子目标

仅适用于 `PREGME_D0_SHADOW=ON`。固定八路业务话题沿用 [C1 表](m9_c1_a.md)，外加 `/fmu/out/timesync_status`，全部使用 SensorDataQoS。拒绝重映射。唯一业务发布是 50 Hz 的 `/eso/pregme/status`，使用既有 PregmeStatus 布局。关闭 rosout 和参数事件发布，保留模式参数服务。无控制候选、比力订阅或接管接口。

Mode 0 基础五路由位置、姿态、角速度、飞控状态、分配器组成。Mode 1 另需原生推力和力矩。参考仅回显，缺失或非有限清除其有效位，时间异常仍触发统一保护。飞控状态上限 750 ms，分配器 250 ms，参考 200 ms，其他通道 Mode 0 为 200 ms、Mode 1 取硬件时龄上限（不超过 200 ms）。继承 C2-J 的 DDS 建信、时间段下界和双时钟剩余预算。有效期内飞控状态戳回退时重新等待两条合格对时。

仅在门控有效时写观察历史。位置取不晚于速度样本的最新姿态和推力，角速度取不晚于它的最新力矩。对已选历史和上拍保持的测量、已知输入分别复核年龄。诊断配对戳指向当前端点选择，RK4 沿用上拍保持值。输入失效、失信、EKF 重置、配对或积分失败时两路同时清空。输出诊断不携带旧估计。切换模式还撤销所有输入有效位，保留时间高水位以防重复。字段解释见 [P1 参数字典](parameter_dictionary.md) 和 [D0 报告](m9_d0_shadow_report.md)。
